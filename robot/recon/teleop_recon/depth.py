"""Depth frames as the build fuses them (ADR 0040 amendment 2): rectified to a pinhole by nearest neighbour, the
calibrated bias applied, range-limited, edges and speckles dropped, never hole-filled, and weighted per pixel.

    rectified d -> s * d + a -> [d_min, d_max] -> edge filter -> speckle filter (only if the soft filter was off)
    weight = incidence(cos between the surface normal and the ray, floor 0.1) * edge(distance to a dropped pixel)
"""
import numpy as np
import torch
import torch.nn.functional as Fn
import cv2

from .device import DEV
from .prim import NARROW_FX, WIDE_FX, in_line
from .recording import load_many

EDGE_ABS = 0.020   # a jump larger than max(20 mm, 2 % of depth) ...
EDGE_REL = 0.02
EDGE_RAD = 1       # ... drops the pixels within 1 px of it
D_MIN, D_MAX = 0.15, 3.0


def rect_target(intr, kind):
    """(K, w, h) of the pinhole a depth stream is rectified to. A wide-angle stream with a strong distortion model
    (the Femto Bolt's WFOV binned 512x512) goes to a pinhole with 0.8x the focal length on a 1.125x grid (the swarm's
    f 200 on 576x576); anything else keeps its own K and size."""
    if max(np.abs(intr.dist[:2]).max(), np.abs(intr.dist[4:8]).max()) > 0.05:
        f = round(0.8 * float(intr.K[0, 0]) / 10.0) * 10.0
        w, h = int(round(1.125 * intr.w)), int(round(1.125 * intr.h))
        return np.array([[f, 0, (w - 1) / 2], [0, f, (h - 1) / 2], [0, 0, 1.0]]), w, h
    return intr.K.copy(), intr.w, intr.h


class DepthRect:
    """Nearest-neighbour rectification of one depth stream; pixels where the distortion model does not invert are
    invalid (undistort round trip error >= 1e-3)."""

    def __init__(self, intr, kind):
        self.K, self.w, self.h = rect_target(intr, kind)
        Kr, dist = intr.K, intr.dist
        mx, my = cv2.initUndistortRectifyMap(Kr, dist, None, self.K, (self.w, self.h), cv2.CV_32FC1)
        valid = (mx > -0.5) & (mx < intr.w - 0.5) & (my > -0.5) & (my < intr.h - 0.5)
        if np.abs(dist).max() > 0:
            x = (np.arange(self.w) - self.K[0, 2]) / self.K[0, 0]
            y = (np.arange(self.h) - self.K[1, 2]) / self.K[1, 1]
            X, Y = np.meshgrid(x, y)
            P = np.dstack([X, Y, np.ones_like(X)]).reshape(-1, 1, 3)
            uv = cv2.projectPoints(P, np.zeros(3), np.zeros(3), Kr, dist)[0].reshape(-1, 1, 2)
            und = cv2.undistortPoints(uv.astype(np.float64), Kr, dist, None, None, None,
                                      (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 40, 1e-9)).reshape(self.h, self.w, 2)
            valid &= np.hypot(und[..., 0] - X, und[..., 1] - Y) < 1e-3
        xi = np.clip(np.rint(mx), 0, intr.w - 1).astype(np.int64)
        yi = np.clip(np.rint(my), 0, intr.h - 1).astype(np.int64)
        self.idx = torch.as_tensor((yi * intr.w + xi).ravel(), device=DEV)
        self.valid = torch.as_tensor(valid.ravel(), device=DEV, dtype=torch.float32)
        self.raw_wh = (intr.w, intr.h)

    def __call__(self, raw_mm):
        """raw (B, H, W) uint16/int mm -> (B, h, w) float metres (0 = none)."""
        raw = torch.as_tensor(np.asarray(raw_mm).astype(np.float32), device=DEV) if not torch.is_tensor(raw_mm) else raw_mm
        B = raw.shape[0]
        flat = raw.reshape(B, -1).to(torch.float32) * 0.001
        return (flat[:, self.idx] * self.valid).reshape(B, self.h, self.w)


def speckle(d_m, max_size_px, max_diff_m=0.016):
    """Drop connected blobs of similar depth smaller than max_size_px (the device's soft filter, run on the host when it
    was off at capture). d_m (B, h, w) torch metres."""
    def one(f):
        mm = np.clip(np.rint(f * 1000), 0, 32000).astype(np.int16)
        cv2.filterSpeckles(mm, 0, int(max_size_px), int(round(max_diff_m * 1000)))
        return np.where(mm > 0, f, 0)
    out = load_many(d_m.cpu().numpy(), one)
    return torch.as_tensor(np.stack(out), device=d_m.device, dtype=d_m.dtype)


def edge_drop(d, rad=EDGE_RAD, jump_abs=EDGE_ABS, jump_rel=EDGE_REL, fx=NARROW_FX):
    """d (B, h, w): pixels within rad px of a depth jump above max(jump_abs, jump_rel * depth), or of a hole, zeroed.
    Holes stay holes (no filling). fx: the picture's focal length: in the wide mode in_line tells the edges instead: for
    finding matches, not for the surface things are measured on (it keeps flying pixels there, and loses dark things' noisy ones)."""
    if fx < WIDE_FX:
        return torch.where(in_line(d, fx), d, torch.zeros_like(d))
    k = 2 * rad + 1
    big = torch.where(d > 0, d, torch.full_like(d, 1e3))
    mx = Fn.max_pool2d(d[:, None], k, 1, rad)[:, 0]
    mn = -Fn.max_pool2d(-big[:, None], k, 1, rad)[:, 0]
    thr = torch.clamp(jump_rel * d, min=jump_abs)
    # a hole next to a pixel does not count as a jump (mn = 1e3 there would drop every border pixel); only real jumps
    mn = torch.where(mn > 100, d, mn)
    jump = (mx - mn) > thr
    return torch.where(jump, torch.zeros_like(d), d)


def normals_cam(d, K):
    """Camera-frame unit normals (B, h, w, 3) from depth by central differences (0 where undefined)."""
    B, h, w = d.shape
    v, u = torch.meshgrid(torch.arange(h, device=d.device, dtype=d.dtype), torch.arange(w, device=d.device, dtype=d.dtype),
                          indexing="ij")
    X = torch.stack([(u - K[0, 2]) / K[0, 0] * d, (v - K[1, 2]) / K[1, 1] * d, d], -1)
    dx = torch.zeros_like(X)
    dy = torch.zeros_like(X)
    dx[:, :, 1:-1] = X[:, :, 2:] - X[:, :, :-2]
    dy[:, 1:-1] = X[:, 2:] - X[:, :-2]
    n = torch.cross(dx, dy, dim=-1)
    ok = (d > 0)
    ok[:, :, 1:-1] &= (d[:, :, 2:] > 0) & (d[:, :, :-2] > 0)
    ok[:, 1:-1] &= (d[:, 2:] > 0) & (d[:, :-2] > 0)
    ok[:, :, [0, -1]] = False
    ok[:, [0, -1]] = False
    n = n / n.norm(dim=-1, keepdim=True).clamp(min=1e-12)
    n = torch.where((n[..., 2:] > 0), -n, n)  # face the camera
    return torch.where(ok[..., None], n, torch.zeros_like(n)), X


def weights(d, K, edge_px=4, inc_floor=0.1):
    """Per-pixel fusion weights (B, h, w): incidence * distance-to-edge (0.25 at a dropped pixel's neighbour, 1 at
    edge_px and beyond); 0 where there is no depth."""
    n, X = normals_cam(d, K)
    ray = X / X.norm(dim=-1, keepdim=True).clamp(min=1e-9)
    cos = (-(n * ray).sum(-1)).clamp(min=0)
    inc = torch.where(n.abs().sum(-1) > 0, cos.clamp(min=inc_floor), torch.full_like(cos, inc_floor))
    bad = (d <= 0).float()[:, None]
    dist = torch.zeros_like(d)
    cur = bad
    for k in range(edge_px):
        cur = Fn.max_pool2d(cur, 3, 1, 1)
        dist += (1 - cur[:, 0])
    edge = (0.25 + 0.75 * dist / edge_px).clamp(max=1.0)
    return torch.where(d > 0, inc * edge, torch.zeros_like(d))


def process(raw, rect, scale=1.0, offset=0.0, soft_filter_on=True, d_min=D_MIN, d_max=D_MAX, fx=NARROW_FX):
    """raw (B, H, W) mm -> (depth (B, h, w) metres, weight (B, h, w)). fx: edge_drop's."""
    d = rect(raw)
    d = torch.where(d > 0, scale * d + offset, d)
    d = torch.where((d >= d_min) & (d <= d_max), d, torch.zeros_like(d))
    d = edge_drop(d, fx=fx)
    if not soft_filter_on:
        d = speckle(d, max_size_px=max(40, int(480 * rect.w * rect.h / (1024 * 768))))
    return d, weights(d, rect.K)


def interference_gate(t_a, t_b, min_sep=0.013, max_drop=0.5):
    """Frames of camera A whose exposure (global timestamp) lies within min_sep of one of camera B's: the two Femtos'
    IR illuminators interfere then. Returns (keep mask for A, rule): 'timestamp' if the rule drops at most max_drop of
    the frames, else 'deviation' (keep all here; deviation_gate decides)."""
    t_a, t_b = np.asarray(t_a), np.asarray(t_b)
    if len(t_b) == 0:
        return np.ones(len(t_a), bool), "single"
    j = np.clip(np.searchsorted(t_b, t_a), 1, len(t_b) - 1)
    sep = np.minimum(np.abs(t_a - t_b[j - 1]), np.abs(t_a - t_b[j]))
    keep = sep >= min_sep
    if 1 - keep.mean() <= max_drop:
        return keep, "timestamp"
    return np.ones(len(t_a), bool), "deviation"


def deviation_gate(d, robot, k=3.0):
    """Frames (B, h, w) whose static (non-robot) pixels deviate from the per-pixel median over all frames more than
    usual: fraction of pixels off by more than max(15 mm, 2 %) above median + k * MAD of that fraction. Returns
    (keep (B,) numpy bool, fraction (B,))."""
    x = torch.where((d > 0) & ~robot, d, torch.full_like(d, float("nan")))
    step = max(1, d.shape[0] // 120)
    med = torch.nanmedian(x[::step], 0).values
    dev = (x - med).abs() > torch.clamp(0.02 * med, min=0.015)
    ok = torch.isfinite(x) & torch.isfinite(med)
    frac = (dev & ok).sum((1, 2)).float() / ok.sum((1, 2)).clamp(min=1).float()
    f = frac.cpu().numpy()
    m = np.median(f)
    mad = np.median(np.abs(f - m)) + 1e-4
    return f <= m + k * 1.4826 * mad, f
