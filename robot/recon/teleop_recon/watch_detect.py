"""Scene watch, the detector: whether the scene in front of the fixed Femtos still matches the offered scan
(docs/recon-scan-watch.md, ADR 0040 amendment 3).

Two comparisons per camera, both on undistorted colour at a working resolution, with the robot masked out:

1. scan check (``ScanCheck``): the live frame against the scan rendered from the camera's calibrated pose (colour,
   depth and part id from ``evaluate.SceneRaster``). It is coarse, because a scan's texture is not a photograph,
   and it answers two questions: at startup, whether an offered scan still matches (D4); continuously, whether the
   view matches the scan at all ("new place"), or matches with a global shift (the camera moved).
2. live watch (``CameraWatch``): the live frame against a live reference. The live reference is a robot-free
   median of the first frames after the scan was checked, kept up to date for slow lighting drift. It is sensitive,
   and the scan's own texture defects never show in it. A blob whose pixels stay different from the reference, and
   stay the same as each other (a person, a hand and the arm keep moving), for long enough is a change. The scan's
   part ids at those pixels say which parts changed.

The per-pixel difference ``dissimilarity()`` is built to ignore what the brief lists:
- auto-exposure and lighting: zero-mean normalised cross-correlation in small windows (gain and offset invariant),
  and chromaticity after a global white balance, never raw intensity;
- small camera shake: the best correlation over shifts of up to ``shift`` px, after a global shift estimate;
- specular highlights: saturated pixels are left out;
- the arm and its cable: the posed URDF rendered at the frame's joint readings, grown, plus a wider near-arm zone in
  which no new change starts;
- people: a person segmenter when one is available (torchvision's DeepLabV3, pretrained, never trained here), and
  in any case the stability rule above.

Everything here is numpy/OpenCV except the renders, which use the recon package's torch rasteriser.
"""
from __future__ import annotations

import math
import os
from dataclasses import dataclass, field, replace
from typing import Dict, List, Optional, Sequence

import cv2
import numpy as np

from .calib_io import apply_registration

# ----------------------------------------------------------------------------------------------------- parameters
@dataclass
class WatchConfig:
    work_w: int = 640               # live watch resolution (the Femtos' 1280x720 halved)
    check_w: int = 320              # scan check resolution
    win: int = 7                    # NCC window (px, odd)
    shift: int = 2                  # local shift tolerance (px at the working resolution)
    max_global_shift: int = 12      # global shift search (px at the working resolution)
    flat_sigma: float = 3.0         # local grey std (0..255) under which a window is flat
    chroma_thr: float = 0.035       # chromaticity distance that counts fully as different
    d_thr: float = 0.5              # a pixel is different when its dissimilarity exceeds this
    open_px: int = 2                # opening radius: thin lines (shadow edges, seams) are dropped
    min_blob_frac: float = 0.0012   # a change blob covers at least this share of the view (about 280 px at 640x360)
    persist_s: float = 4.0          # a blob counts once its pixels have stayed different (and stable) this long
    stable_thr: float = 0.35        # live-to-live dissimilarity under which a pixel counts as stable
    robot_grow_m: float = 0.015     # robot mask growth (robotmask.GROW_M)
    robot_margin_px: int = 8        # plus this, for calibration and timing error (12-15: arm outline 3-5 px at 1280)
    near_arm_m: float = 0.08        # no change starts within this distance of the arm (its cable, its shadow) ...
    near_base_m: float = 0.20       # ... or of the chassis and turntable (the cable bundle lies around them)
    mask_scale_cpu: float = 0.5     # the CPU rasteriser renders the robot at this fraction of the working size and
                                    # widens the margin by the lost pixels (5 poses a frame cost 1 s at full size);
                                    # nvdiffrast renders at full size
    ref_lum_tol: float = 0.10       # live reference frames agree in mean brightness within this share (auto-exposure)
    saturated: int = 250            # a pixel with any channel at or above this is a highlight
    ref_frames: int = 5             # live reference: robot-free median of this many frames ...
    ref_span_s: float = 2.0         # ... spread over at least this long
    ref_alpha: float = 0.05         # slow update of the reference where nothing changed
    # scan check (geometry: the scan's outlines against the live frame's edges)
    edge_tol_px: int = 2             # a scan edge is supported by a live edge within this many px (check resolution)
    min_outline_px: int = 40         # a part is judged in a view only with at least this many visible outline px
    part_support_min: float = 0.35   # an object part is changed when less of its outline than this is supported ...
    part_support_rel: float = 1.25   # ... or less than this times the view's chance level (live edge density)
    new_place_rel: float = 1.1       # a view matches the scan when its edges are supported this much above chance,
                                     # with the best shift inside the search (12-03/12-15 real views: matching
                                     # 1.17-2.03, another scene 0.44-1.04 or at the search's edge)
    max_chance: float = 0.8          # a check whose live edges are this dense (a dark, noisy frame) is inconclusive
    camera_moved_px: float = 6.0     # the outlines' best shift moving this far (working px) from its startup value
    # where changes count: the workspace (scan surface within this of the arm's yaw axis, base frame)
    workspace_r_m: float = 1.0
    workspace_z_m: tuple = (-0.3, 0.8)
    people: str = "auto"             # "auto": DeepLabV3 when torchvision and its weights are at hand; "download"; "off"


# ------------------------------------------------------------------------------------------------------ image ops
def gray(img):
    return cv2.cvtColor(img, cv2.COLOR_RGB2GRAY).astype(np.float32)


def chroma(img):
    f = img.astype(np.float32) + 1.0
    s = f.sum(2, keepdims=True)
    return (f[..., :2] / s).astype(np.float32)


def box(x, win):
    return cv2.boxFilter(x, cv2.CV_32F, (win, win), normalize=True, borderType=cv2.BORDER_REFLECT)


def shift_img(x, dx, dy):
    """x shifted by (dx, dy) px, edges replicated."""
    if dx == 0 and dy == 0:
        return x
    M = np.float32([[1, 0, dx], [0, 1, dy]])
    return cv2.warpAffine(x, M, (x.shape[1], x.shape[0]), flags=cv2.INTER_NEAREST, borderMode=cv2.BORDER_REPLICATE)


def local_stats(x, win):
    m = box(x, win)
    v = np.maximum(box(x * x, win) - m * m, 0.0)
    return m, v


def ncc_max(a, b, win, shift):
    """Per pixel, the best zero-mean NCC of a's window against b's within +-shift px; and both local stds (b's at the
    best shift)."""
    ma, va = local_stats(a, win)
    best = np.full(a.shape, -1.0, np.float32)
    sb_best = np.zeros(a.shape, np.float32)
    for dy in range(-shift, shift + 1):
        for dx in range(-shift, shift + 1):
            bs = shift_img(b, dx, dy)
            mb, vb = local_stats(bs, win)
            cov = box(a * bs, win) - ma * mb
            r = cov / np.sqrt(va * vb + 1e-3)
            better = r > best
            best = np.where(better, r, best)
            sb_best = np.where(better, np.sqrt(vb), sb_best)
    return best, np.sqrt(va), sb_best


def white_balance(live, ref, valid):
    """Per-channel gains that bring live's colour to ref's, from the medians over valid pixels."""
    if valid.sum() < 100:
        return np.ones(3, np.float32)
    lv = live[valid].astype(np.float32)
    rv = ref[valid].astype(np.float32)
    g = (np.median(rv, 0) + 1.0) / (np.median(lv, 0) + 1.0)
    return (g / g.mean()).astype(np.float32)


def dissimilarity(live, ref, valid, cfg: WatchConfig, win=None, shift=None, extra=None):
    """Per-pixel dissimilarity in [0, 1] of two RGB uint8 images of one view; 0 outside valid.

    Textured in both: 1 - best NCC (gain/offset invariant, shift tolerant). Textured in one only (an edge appeared
    or vanished): the contrast ratio decides. Flat in both: the chromaticity distance after a global white balance.
    Intensity alone never counts (exposure, shadows)."""
    win = win or cfg.win
    shift = cfg.shift if shift is None else shift
    a, b = gray(live), gray(ref)
    r, sa, sb = ncc_max(a, b, win, shift)
    flat = cfg.flat_sigma
    ta, tb = sa > flat, sb > flat
    d_struct = np.clip(1.0 - r, 0.0, 1.0)
    ratio = np.minimum(sa, sb) / np.maximum(np.maximum(sa, sb), 1e-3)
    # only a strong edge against a nearly flat window counts (a blown or blurred patch keeps some contrast)
    d_one = np.clip((0.25 - ratio) / 0.15, 0.0, 1.0) * np.clip((np.maximum(sa, sb) - 2 * flat) / (2 * flat), 0.0, 1.0)
    g = white_balance(live, ref, valid)
    lb = np.clip(live.astype(np.float32) * g, 0, 255)
    ca, cb = chroma(lb), chroma(ref)
    dc = np.sqrt(((box(ca, win) - box(cb, win)) ** 2).sum(2))
    # chromaticity is noisy where it is dark
    dark = np.minimum(box(a, win), box(b, win)) < 25.0
    d_chroma = np.where(dark, 0.0, np.clip(dc / cfg.chroma_thr, 0.0, 1.0))
    d = np.where(ta & tb, np.maximum(d_struct, d_chroma), np.where(ta | tb, np.maximum(d_one, d_chroma), d_chroma))
    d = np.where(valid, d, 0.0).astype(np.float32)
    if extra is not None:
        extra.update(ncc=r, sa=sa, sb=sb, textured=ta & tb)
    return d


def global_shift(live, ref, valid, max_shift):
    """(dx, dy, response): the shift that best maps ref onto live, by phase correlation of the gradient magnitudes
    over valid pixels; (0, 0, 0) when it is unreliable."""
    def edges(x):
        g = gray(x)
        gx = cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=3)
        gy = cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=3)
        m = np.sqrt(gx * gx + gy * gy)
        return np.where(valid, m, 0.0).astype(np.float32)
    win = cv2.createHanningWindow((live.shape[1], live.shape[0]), cv2.CV_32F)
    (dx, dy), resp = cv2.phaseCorrelate(edges(ref), edges(live), win)
    if abs(dx) > max_shift or abs(dy) > max_shift:
        return 0.0, 0.0, 0.0
    return float(dx), float(dy), float(resp)


def open_close(mask, r):
    m = mask.astype(np.uint8)
    if r > 0:
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, k)
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, k)
    return m.astype(bool)


def dilate_px(mask, r):
    if r <= 0:
        return mask.astype(bool)
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))
    return cv2.dilate(mask.astype(np.uint8), k).astype(bool)


@dataclass
class Blob:
    cam: str
    area_frac: float
    bbox: tuple                  # x0, y0, x1, y1 in working px
    since: float                 # time its oldest pixel started differing
    parts: List[int] = field(default_factory=list)     # scan part indices, most pixels first
    region: str = ""             # e.g. "upper left"

    def as_dict(self):
        return dict(cam=self.cam, area_frac=round(self.area_frac, 4), bbox=list(map(int, self.bbox)),
                    since=round(self.since, 2), parts=self.parts, region=self.region)


def region_name(bbox, w, h):
    cx, cy = (bbox[0] + bbox[2]) / 2 / w, (bbox[1] + bbox[3]) / 2 / h
    v = "upper" if cy < 1 / 3 else ("lower" if cy > 2 / 3 else "middle")
    u = "left" if cx < 1 / 3 else ("right" if cx > 2 / 3 else "centre")
    return "centre" if (v, u) == ("middle", "centre") else f"{v} {u}"


def blobs_of(mask, cam, since_map, pid, min_area, parts_meta, min_part_share=0.15):
    """Connected components of mask with at least min_area px, as Blobs with the scan parts they cover."""
    h, w = mask.shape
    n, lab, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)
    out = []
    for i in range(1, n):
        x, y, bw, bh, area = stats[i]
        if area < min_area:
            continue
        m = lab == i
        b = Blob(cam, area / (h * w), (x, y, x + bw, y + bh), float(since_map[m].min()))
        b.region = region_name(b.bbox, w, h)
        if pid is not None:
            ids, counts = np.unique(pid[dilate_px(m, 3)], return_counts=True)
            keep = ids >= 0
            ids, counts = ids[keep], counts[keep]
            order = np.argsort(-counts)
            tot = max(int(counts.sum()), 1)
            objs = [int(ids[k]) for k in order if parts_meta[int(ids[k])]["object"] and counts[k] / tot >= min_part_share]
            others = [int(ids[k]) for k in order if not parts_meta[int(ids[k])]["object"] and counts[k] / tot >= 0.3]
            b.parts = objs + others
        out.append(b)
    out.sort(key=lambda b: -b.area_frac)
    return out


def parts_meta_of(parts):
    """[{name, label, object}] per scan part (scan_file part order). An object by its kind: the build names it by colour and
    shape ("teal_box"); by an object_N name in a scan without kinds."""
    out = []
    for p in parts:
        name = p["name"] if isinstance(p, dict) else p.name
        label = p["label"] if isinstance(p, dict) else p.label
        kind = p.get("kind") if isinstance(p, dict) else None
        out.append(dict(name=name, label=label, object=kind == "object" if kind else name.startswith("object")))
    return out


def part_phrase(meta, i):
    m = meta[i]
    if m["object"]:
        return m["name"].replace("_", " ")
    return {"support": "the table", "scene": "the background"}.get(m["name"], m["name"])


# ------------------------------------------------------------------------------------------------------- people
class PeopleMasker:
    """Pixels of people, by torchvision's DeepLabV3-MobileNetV3 (VOC classes; person = 15), pretrained. Only when
    torchvision is installed and its weights are already in the torch hub cache, unless allow_download; otherwise
    ``available`` is False and the stability rule is the only defence."""

    PERSON = 15

    def __init__(self, mode="auto", allow_download=False, device="auto"):
        self.available, self.why = False, "off"
        allow_download = allow_download or mode == "download"   # "download": fetch the pretrained weights once
        if mode == "off":
            return
        try:
            import torch
            from torchvision.models.segmentation import deeplabv3_mobilenet_v3_large, DeepLabV3_MobileNet_V3_Large_Weights
            w = DeepLabV3_MobileNet_V3_Large_Weights.DEFAULT
            cache = os.path.join(torch.hub.get_dir(), "checkpoints", os.path.basename(w.url))
            if not os.path.exists(cache) and not allow_download:
                self.why = f"no cached weights ({cache}); people rely on the stability rule"
                return
            self.torch = torch
            if device == "auto":                  # the GPU when torch has one (the RTX 4060 with a CUDA torch)
                device = "cuda" if torch.cuda.is_available() else "cpu"
            self.model = deeplabv3_mobilenet_v3_large(weights=w).eval().to(device)
            self.device = device
            self.mean = torch.tensor([0.485, 0.456, 0.406], device=device)[:, None, None]
            self.std = torch.tensor([0.229, 0.224, 0.225], device=device)[:, None, None]
            self.available, self.why = True, f"deeplabv3_mobilenet_v3_large on {device}"
        except Exception as e:  # torchvision missing or too old
            self.why = f"no person segmenter ({type(e).__name__}); people rely on the stability rule"

    def __call__(self, img):
        if not self.available:
            return np.zeros(img.shape[:2], bool)
        t = self.torch
        with t.no_grad():
            x = t.as_tensor(img, device=self.device).permute(2, 0, 1).float() / 255.0
            x = ((x - self.mean) / self.std)[None]
            out = self.model(x)["out"][0]
            return (out.argmax(0) == self.PERSON).cpu().numpy()


# ------------------------------------------------------------------------------------------------------ cameras
class CamGeom:
    """One fixed camera at a working resolution: undistortion map, pinhole K, base-to-colour pose."""

    def __init__(self, cam_id, intr, T_color_base, work_w):
        from .calib_io import Intr  # noqa: F401  (intr is a calib_io.Intr)
        from .inputs import ColorRect
        self.id = cam_id
        self.w = int(work_w)
        self.h = int(round(intr.h * work_w / intr.w))
        self.intr = intr.scaled(self.w, self.h)
        self.K = self.intr.K
        self.rect = ColorRect(self.intr)
        self.T = np.asarray(T_color_base, float)
        self.inside = cv2.erode(self.rect.inside.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)

    def prepare(self, rgb):
        """A raw colour frame (any size of the sensor's mode) -> undistorted RGB uint8 at the working size."""
        if rgb.shape[1] != self.w:
            rgb = cv2.resize(rgb, (self.w, self.h), interpolation=cv2.INTER_AREA)
        return self.rect(rgb)


class RobotMasker:
    """The robot's pixels in a fixed camera: the posed URDF at every joint reading given, rendered at the camera's
    working resolution, unioned, grown by GROW_M at the robot's depth plus a margin; and a wider near-arm zone."""

    def __init__(self, robot, cfg: WatchConfig):
        from . import robotmask as rm
        self.rm = rm
        self.rr = rm.RobotRaster(robot)
        from .urdf import LINKS
        self.base = rm.RobotRaster(robot, exclude=[l for l in LINKS if l not in ("base_link", "turntable")])
        self.cfg = cfg
        self._base_cache = {}

    def forget_poses(self):
        """The cameras' poses changed: what is cached per camera no longer holds."""
        self._base_cache.clear()

    def base_zone(self, geom: CamGeom, q):
        """The chassis and turntable, grown by near_base_m: the cable bundle lies around them. Cached per camera and
        turntable angle (to the degree)."""
        import torch
        key = (geom.id, geom.w, int(round(math.degrees(float(q[0])))))
        z = self._base_cache.get(key)
        if z is None:
            d = self.base.depth(np.asarray(q, float)[None], geom.T[None], geom.K, geom.w, geom.h)[0].cpu().numpy()
            hit = np.isfinite(d)
            z = hit
            if hit.any():
                r = int(math.ceil(self.cfg.near_base_m * float(geom.K[0, 0]) / max(float(np.median(d[hit])), 0.2)))
                z = dilate_px(hit, r)
            if len(self._base_cache) > 64:
                self._base_cache.clear()
            self._base_cache[key] = z
        return z

    def __call__(self, geom: CamGeom, qs, scene_depth=None):
        import torch
        qs = np.atleast_2d(np.asarray(qs, float))
        T = np.repeat(geom.T[None], len(qs), 0)
        sc = self.cfg.mask_scale_cpu if self.rm.raster.backend() == "torch" else 1.0
        extra = 0
        if 0 < sc < 1:
            w2, h2 = max(1, int(round(geom.w * sc))), max(1, int(round(geom.h * sc)))
            sx, sy = w2 / geom.w, h2 / geom.h
            K2 = np.array(geom.K, float).copy()
            K2[0, 0] *= sx
            K2[1, 1] *= sy
            K2[0, 2] = (K2[0, 2] + 0.5) * sx - 0.5
            K2[1, 2] = (K2[1, 2] + 0.5) * sy - 0.5
            d = torch.min(self.rr.depth(qs, T, K2, w2, h2), 0).values.cpu().numpy().astype(np.float32)
            d = cv2.resize(d, (geom.w, geom.h), interpolation=cv2.INTER_NEAREST)
            extra = int(math.ceil(1.0 / min(sx, sy))) + 1
        else:
            d = torch.min(self.rr.depth(qs, T, geom.K, geom.w, geom.h), 0).values.cpu().numpy()
        hit = np.isfinite(d)
        if scene_depth is not None:
            # a robot pixel well behind the scan's surface is hidden: the scene pixel is still valid there
            hidden = (scene_depth > 0) & (d > scene_depth + 0.05)
            hit &= ~hidden
        base = self.base_zone(geom, qs[len(qs) // 2]) if self.cfg.near_base_m > 0 else np.zeros_like(hit)
        if not hit.any():
            return hit, base
        z = float(np.median(d[hit]))
        f = float(geom.K[0, 0])
        grow = int(math.ceil(self.cfg.robot_grow_m * f / max(z, 0.2))) + self.cfg.robot_margin_px + extra
        near = int(math.ceil(self.cfg.near_arm_m * f / max(z, 0.2))) + extra
        return dilate_px(hit, grow), dilate_px(hit, near) | base


# ------------------------------------------------------------------------------------------------------ scan check
@dataclass
class CheckResult:
    cam: str
    match: float                # outline support over chance: >= new_place_rel when the view matches the scan
    support: float              # share of the scan's visible outline pixels with a live edge within edge_tol_px (best shift)
    chance: float               # share of valid pixels with a live edge within edge_tol_px (support by luck)
    shift: tuple                # global (dx, dy) in working px that best aligns the scan's outlines with live edges
    shift_resp: float           # support gained by that shift over no shift
    changed_parts: List[int]
    part_support: Dict[int, float]
    valid_frac: float
    at_edge: bool = False       # the best shift is at the search's limit: the outlines align nowhere inside it

    def as_dict(self):
        return dict(cam=self.cam, match=round(self.match, 3), support=round(self.support, 3),
                    chance=round(self.chance, 3), shift=[round(self.shift[0], 1), round(self.shift[1], 1)],
                    shift_resp=round(self.shift_resp, 3), changed_parts=self.changed_parts,
                    part_support={str(k): round(v, 3) for k, v in self.part_support.items()},
                    valid_frac=round(self.valid_frac, 3), at_edge=self.at_edge)


class ScanView:
    """The scan rendered from one camera at the check and the working resolutions, and its outlines at the check
    resolution: part boundaries and depth steps, each outline pixel owned by the nearer side."""

    def __init__(self, raster, geom_work: CamGeom, geom_check: CamGeom):
        self.work = raster.render(geom_work.T, geom_work.K, geom_work.w, geom_work.h)    # depth, pid, colour
        self.check = raster.render(geom_check.T, geom_check.K, geom_check.w, geom_check.h)
        self.outline, self.owner = scan_outlines(*self.check[:2])


def scan_outlines(dep, pid, step_rel=0.04):
    """(outline mask, owning part id) of a scan render: pixels where the part id changes or the depth steps by more
    than step_rel of itself, owned by the nearer of the two sides; the image border is not an outline."""
    h, w = pid.shape
    z = np.where(dep > 0, dep, np.inf)
    outline = np.zeros((h, w), bool)
    owner = np.full((h, w), -1, np.int32)
    for dy, dx in ((0, 1), (1, 0), (1, 1), (1, -1)):
        a = (slice(0, h - dy), slice(max(0, -dx), w - max(0, dx)))
        b = (slice(dy, h), slice(max(0, dx), w - max(0, -dx)))
        pa, pb, za, zb = pid[a], pid[b], z[a], z[b]
        with np.errstate(invalid="ignore"):
            edge = (pa != pb) | (np.abs(za - zb) > step_rel * np.minimum(za, zb))
        edge &= (pa >= 0) | (pb >= 0)
        a_near = za <= zb
        oa = edge & a_near & (pa >= 0)
        ob = edge & ~a_near & (pb >= 0)
        outline[a] |= oa
        owner[a] = np.where(oa, pa, owner[a])
        outline[b] |= ob
        owner[b] = np.where(ob, pb, owner[b])
    return outline, owner


def live_edges(img):
    """Canny edges of an RGB frame, thresholds from its median gradient (exposure invariant)."""
    g = cv2.GaussianBlur(cv2.cvtColor(img, cv2.COLOR_RGB2GRAY), (3, 3), 0)
    gx = cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=3)
    m = float(np.median(np.sqrt(gx * gx + gy * gy)))
    lo = max(10.0, 1.0 * m)
    return cv2.Canny(g, lo, 2.5 * lo) > 0


def scan_check(cam, live_c, rob_c, sv: ScanView, geom_c: CamGeom, meta, cfg: WatchConfig, people=None, t=0.0):
    """One frame at the check resolution against the scan's geometry. A scan's texture is not a photograph (baked
    light, blur, holes), but its outlines (where one part meets another, where depth steps) are where the live frame
    has edges if the object is still there. Per object part: the share of its outline with a live edge nearby."""
    dep, pid, _ = sv.check
    h, w = pid.shape
    valid = geom_c.inside & ~dilate_px(rob_c, 2) & (live_c.max(2) < cfg.saturated)
    if people is not None:
        valid &= ~dilate_px(people, 3)
    edges = live_edges(live_c) & geom_c.inside
    dist = cv2.distanceTransform((~edges).astype(np.uint8), cv2.DIST_L2, 3)
    near = dist <= cfg.edge_tol_px
    chance = float(near[valid].mean()) if valid.sum() > 200 else 1.0
    # the global shift that best aligns the outlines with the live edges (the camera moved, or shook)
    ys, xs = np.nonzero(sv.outline & valid)
    owners = sv.owner[ys, xs]
    ms = max(1, cfg.max_global_shift // 2)
    best, best_s, s0 = -1.0, (0, 0), 0.0
    if chance > cfg.max_chance:
        return None
    if len(ys) >= cfg.min_outline_px:
        for dy in range(-ms, ms + 1):
            for dx in range(-ms, ms + 1):
                y2, x2 = np.clip(ys + dy, 0, h - 1), np.clip(xs + dx, 0, w - 1)
                sc = float(near[y2, x2].mean())
                if dx == 0 and dy == 0:
                    s0 = sc
                if sc > best + 1e-9 or (abs(sc - best) <= 1e-9 and abs(dx) + abs(dy) < abs(best_s[0]) + abs(best_s[1])):
                    best, best_s = sc, (dx, dy)
    # supports at the best shift: a calibration a few px off must not read as a change (the camera moving is
    # judged against the startup shift, Detector.verdict)
    support = max(best, 0.0)
    match = support / max(chance, 0.02)
    k = cfg.work_w / cfg.check_w
    shift = (best_s[0] * k, best_s[1] * k)
    sup = near[np.clip(ys + best_s[1], 0, h - 1), np.clip(xs + best_s[0], 0, w - 1)]
    part_support, changed = {}, []
    for i, m in enumerate(meta):
        if not m["object"]:
            continue
        sel = owners == i
        if sel.sum() < cfg.min_outline_px:
            continue
        ps = float(sup[sel].mean())
        part_support[i] = ps
        if ps < cfg.part_support_min or ps < cfg.part_support_rel * chance:
            changed.append(i)
    changed.sort(key=lambda i: part_support[i])
    at_edge = len(ys) >= cfg.min_outline_px and max(abs(best_s[0]), abs(best_s[1])) >= ms
    return CheckResult(cam, match, support, chance, shift, max(best - s0, 0.0) if len(ys) else 0.0, changed, part_support,
                       float(valid.mean()), at_edge)


def workspace_roi(depth, geom: CamGeom, cfg: WatchConfig):
    """Pixels whose scan surface lies in the workspace: within workspace_r_m of the base frame's z axis (the arm's
    yaw axis) and inside workspace_z_m. The far background (people walking past, windows) never counts."""
    h, w = depth.shape
    v, u = np.mgrid[0:h, 0:w].astype(np.float64)
    K = geom.K
    z = depth.astype(np.float64)
    pc = np.stack([(u + 0.5 - K[0, 2]) / K[0, 0] * z, (v + 0.5 - K[1, 2]) / K[1, 1] * z, z], -1)
    Tbc = np.linalg.inv(geom.T)
    pb = pc @ Tbc[:3, :3].T + Tbc[:3, 3]
    r = np.hypot(pb[..., 0], pb[..., 1])
    return (depth > 0) & (r <= cfg.workspace_r_m) & (pb[..., 2] >= cfg.workspace_z_m[0]) & (pb[..., 2] <= cfg.workspace_z_m[1])


# ------------------------------------------------------------------------------------------------------ live watch
@dataclass
class CamState:
    cam: str
    t: float
    ready: bool                     # the live reference exists
    blobs: List[Blob]               # persistent change blobs
    candidate_frac: float           # share of the view differing now (persistent or not)
    shift: tuple
    valid_frac: float
    lighting: bool = False          # most of the view changed at once: re-reference, no event

    def as_dict(self):
        return dict(cam=self.cam, t=round(self.t, 2), ready=self.ready, blobs=[b.as_dict() for b in self.blobs],
                    candidate_frac=round(self.candidate_frac, 4), shift=[round(self.shift[0], 1), round(self.shift[1], 1)],
                    valid_frac=round(self.valid_frac, 3), lighting=self.lighting)


class CameraWatch:
    """The live watch of one camera: live reference, per-pixel persistence and stability."""

    def __init__(self, geom: CamGeom, cfg: WatchConfig, pid=None, meta=None, roi=None):
        self.g, self.cfg, self.pid, self.meta, self.roi = geom, cfg, pid, meta, roi
        h, w = geom.h, geom.w
        self.ref = None
        self.ref_known = np.zeros((h, w), bool)
        self.collect = []           # (t, img, free mask) while building the reference
        self.since = np.full((h, w), np.inf, np.float32)   # time each pixel started differing (inf: it does not)
        self.prev = None
        self.prev_t = None
        self.fill_count = np.zeros((h, w), np.int16)
        self.ref_sat = np.zeros((h, w), bool)

    def _update_sat(self):
        # a highlight in the reference: a blown patch has no texture to compare, and its rim moves with the light
        self.ref_sat = dilate_px(self.ref.max(2) >= self.cfg.saturated - 10, 3)

    def reset(self):
        self.__init__(self.g, self.cfg, self.pid, self.meta, self.roi)

    def _build_ref(self, t, img, free):
        lum = float(gray(img)[free].mean()) if free.sum() > 100 else 0.0
        self.collect.append((t, img, free, lum))
        # auto-exposure settles over the first seconds: keep only frames as bright as the newest one
        tol = self.cfg.ref_lum_tol
        while len(self.collect) > 1 and abs(self.collect[0][3] - lum) > tol * max(lum, 1.0):
            self.collect.pop(0)
        if len(self.collect) < self.cfg.ref_frames or t - self.collect[0][0] < self.cfg.ref_span_s:
            return False
        stack = np.stack([c[1] for c in self.collect]).astype(np.float32)
        fm = np.stack([c[2] for c in self.collect])
        stack_m = np.where(fm[..., None], stack, np.nan)
        with np.errstate(all="ignore"):
            import warnings
            with warnings.catch_warnings():
                warnings.simplefilter("ignore", RuntimeWarning)
                med = np.nanmedian(stack_m, 0)
        known = fm.sum(0) >= 2
        self.ref = np.where(known[..., None], np.nan_to_num(med), 0).astype(np.uint8)
        self.ref_known = known
        self._update_sat()
        self.collect = []
        return True

    def update(self, t, img, robot, near_arm, people=None):
        """img: prepared (undistorted, working size) RGB; robot/near_arm: masks. Returns CamState."""
        cfg = self.cfg
        free = self.g.inside & ~robot & (img.max(2) < cfg.saturated)
        if people is not None:
            free &= ~dilate_px(people, 6)
        if self.ref is None:
            ready = self._build_ref(t, img, free)
            self.prev, self.prev_t = img, t
            return CamState(self.g.id, t, ready, [], 0.0, (0.0, 0.0), float(free.mean()))
        valid = free & self.ref_known & ~self.ref_sat
        if self.roi is not None:
            valid &= self.roi
        dx, dy, resp = global_shift(img, self.ref, valid, cfg.max_global_shift)
        ref = self.ref
        if resp > 0.1 and (abs(dx) >= 1.0 or abs(dy) >= 1.0):
            ref = shift_img(self.ref, int(round(dx)), int(round(dy)))
        d = dissimilarity(img, ref, valid, cfg)
        cand = open_close((d > cfg.d_thr) & valid, cfg.open_px)
        cand_frac = float(cand.sum() / max(valid.sum(), 1))
        # stability: the pixel looks now as it did in the previous frame (people, hands and the arm move)
        stable = np.ones_like(cand)
        if self.prev is not None:
            ds = dissimilarity(img, self.prev, valid, cfg)
            stable = ds < cfg.stable_thr
        lighting = cand_frac > 0.6
        if lighting:
            # most of the view at once: lighting, or the camera itself; start the reference over
            self.since[:] = np.inf
            self.ref = None
            self.collect = []
            self.prev, self.prev_t = img, t
            return CamState(self.g.id, t, False, [], cand_frac, (dx, dy), float(valid.mean()), lighting=True)
        grow = cand & stable & ~near_arm
        keep = cand & stable & np.isfinite(self.since)      # an ongoing change continues next to the arm too
        new = grow & ~np.isfinite(self.since)
        upd = np.where(new, t, self.since)
        upd = np.where(grow | keep, upd, np.inf)
        # pixels hidden now (the robot, a person, a highlight) keep their state: we cannot see them
        self.since = np.where(valid, upd, self.since).astype(np.float32)
        persistent = np.isfinite(self.since) & (t - self.since >= cfg.persist_s)
        persistent = open_close(persistent, 1)
        blobs = blobs_of(persistent, self.g.id, self.since, self.pid, cfg.min_blob_frac * persistent.size, self.meta or [])
        # reference upkeep: slow blend where nothing differs; fill pixels never seen robot-free
        calm = valid & ~cand & ~np.isfinite(self.since)
        if calm.any():
            a = cfg.ref_alpha
            blend = (self.ref.astype(np.float32) * (1 - a) + img.astype(np.float32) * a).astype(np.uint8)
            self.ref = np.where(calm[..., None], blend, self.ref)
            self._update_sat()
        unk = free & ~self.ref_known
        self.fill_count = np.where(unk & stable, self.fill_count + 1, 0).astype(np.int16)
        filled = self.fill_count >= 3
        if filled.any():
            self.ref = np.where(filled[..., None], img, self.ref)
            self.ref_known |= filled
            self._update_sat()
        self.prev, self.prev_t = img, t
        return CamState(self.g.id, t, True, blobs, cand_frac, (dx, dy), float(valid.mean()))


# ------------------------------------------------------------------------------------------------------ the detector
@dataclass
class Verdict:
    """What the detector says at time t, before the policy's persistence and arm rules."""
    t: float
    state: str                          # "starting", "unchanged", "changed", "new_place"
    changed_parts: List[int] = field(default_factory=list)
    text: str = ""
    score: float = 0.0                  # largest change's share of its view, or 1 - match for new place
    since: Optional[float] = None       # when the oldest reported change began
    camera_moved: str = ""
    scan_checked: bool = False          # the offered scan was compared (D4)
    scan_changed: Optional[bool] = None # the startup check's answer
    cams: Dict[str, dict] = field(default_factory=dict)


class Detector:
    """Feeds frames of every fixed camera; keeps the scan check and the live watch per camera.

    rig: calib_io.Rig; robot: urdf.Robot (with the calibration's offsets); scan: a DecodedScan or None (then no part
    ids and no scan check: the twin's evaluation runs that way). rig holds the calibration's own poses; a scan is
    compared from the poses it was built with (set_scan)."""

    def __init__(self, rig, robot, scan=None, cfg: WatchConfig = None, people: PeopleMasker = None, log=print,
                 cameras=None):
        self.cfg = cfg or WatchConfig()
        self.log = log
        self.robot_mask = RobotMasker(robot, self.cfg) if robot is not None else None
        self.people = people or PeopleMasker("off")
        self.fixed = {cid: cam for cid, cam in rig.cameras.items()
                      if cam.fixed and cam.color is not None and not (cameras and cid not in cameras)}
        if not self.fixed:
            raise ValueError("the calibration has no fixed colour camera to watch")
        self.set_scan(scan)

    # -- the offered scan
    def set_scan(self, scan, sha=None):
        self.sha = sha
        self.meta = None
        self.views = {}
        # the build corrects the cameras' poses and records it in the scan: always from the calibration's own poses, so
        # that one scan's corrections don't stay for the next
        used = {cid: replace(cam) for cid, cam in self.fixed.items()}
        if scan is not None:
            apply_registration(used, (getattr(scan, "manifest", None) or {}).get("registration"))
        self.cams = {cid: dict(work=CamGeom(cid, cam.color, cam.T_color_base(), self.cfg.work_w),
                               check=CamGeom(cid, cam.color, cam.T_color_base(), self.cfg.check_w))
                     for cid, cam in used.items()}
        if self.robot_mask is not None:
            self.robot_mask.forget_poses()
        if scan is not None:
            from .evaluate import decode_parts, SceneRaster
            parts = decode_parts(scan)
            self.meta = parts_meta_of(parts)
            raster = SceneRaster(parts)
            for cid, g in self.cams.items():
                self.views[cid] = ScanView(raster, g["work"], g["check"])
        self.watch = {cid: CameraWatch(g["work"], self.cfg, self.views[cid].work[1] if cid in self.views else None,
                                       self.meta, workspace_roi(self.views[cid].work[0], g["work"], self.cfg)
                                       if cid in self.views else None) for cid, g in self.cams.items()}
        self.base_shift = {}                                   # outlines' startup shift per camera (working px)
        self.checks = {cid: [] for cid in self.cams}          # recent CheckResults
        self.check_answer = None                               # D4: None until enough checks, then bool
        self.check_parts = []
        self.last_check_t = {cid: -1e9 for cid in self.cams}
        self.state_cams = {}
        self.new_place_since = None

    # -- one frame
    def feed(self, cam_id, t, rgb, qs):
        """rgb: a raw colour frame of camera cam_id at time t (s, any clock shared with the policy); qs: joint readings
        (n, 6) around t (urdf.MOTORS order, radians), or None when unknown (then nothing is masked: avoid)."""
        if cam_id not in self.cams:
            return None
        g = self.cams[cam_id]
        img = g["work"].prepare(rgb)
        sv = self.views.get(cam_id)
        if self.robot_mask is not None and qs is not None and len(qs):
            rob, near = self.robot_mask(g["work"], qs, sv.work[0] if sv else None)
        else:
            rob = near = np.zeros((g["work"].h, g["work"].w), bool)
        ppl = self.people(img) if self.people.available else None
        st = self.watch[cam_id].update(t, img, rob, near, ppl)
        self.state_cams[cam_id] = st
        # scan check: every frame until the startup answer, then every 5 s
        if sv is not None and (self.check_answer is None or t - self.last_check_t[cam_id] >= 5.0):
            gc = g["check"]
            live_c = cv2.resize(img, (gc.w, gc.h), interpolation=cv2.INTER_AREA)
            rob_c = cv2.resize(rob.astype(np.uint8), (gc.w, gc.h), interpolation=cv2.INTER_NEAREST).astype(bool)
            ppl_c = None if ppl is None else cv2.resize(ppl.astype(np.uint8), (gc.w, gc.h),
                                                        interpolation=cv2.INTER_NEAREST).astype(bool)
            cr = scan_check(cam_id, live_c, rob_c, sv, gc, self.meta, self.cfg, ppl_c, t)
            if cr is not None:
                self.checks[cam_id] = (self.checks[cam_id] + [cr])[-6:]
                self.last_check_t[cam_id] = t
                self._decide_check()
        return st

    def _decide_check(self):
        """D4: once every camera has 3 checks, the scan is changed when a part is changed in at least 2 of a camera's
        last 3 checks (a person crossing once does not count)."""
        if any(len(v) < 3 for v in self.checks.values()):
            return
        parts = {}
        for cid, v in self.checks.items():
            last = v[-3:]
            for cr in last:
                for p in cr.changed_parts:
                    parts.setdefault(p, set()).add((cid, id(cr)))
        changed = []
        for p, hits in parts.items():
            per_cam = {}
            for cid, _ in hits:
                per_cam[cid] = per_cam.get(cid, 0) + 1
            if max(per_cam.values()) >= 2:
                changed.append(p)
        if self.check_answer is None:
            self.check_answer = bool(changed)
            self.check_parts = changed
            for cid, v in self.checks.items():
                self.base_shift[cid] = tuple(np.median(np.array([cr.shift for cr in v[-3:]]), 0))
            self.log(f"[watch] scan check: {'changed ' + str(changed) if changed else 'unchanged'}")

    # -- the verdict
    def verdict(self, t):
        cfg = self.cfg
        cams = {cid: (st.as_dict() if st else {}) for cid, st in self.state_cams.items()}
        for cid, v in self.checks.items():
            if v:
                cams.setdefault(cid, {})["check"] = v[-1].as_dict()
        # new place / camera moved, from the scan checks (needs a scan)
        moved, mism = "", []
        for cid, v in self.checks.items():
            if len(v) < 3:
                continue
            last = v[-3:]
            if all(cr.match < cfg.new_place_rel or cr.at_edge for cr in last):
                mism.append(cid)
            b = self.base_shift.get(cid, (0.0, 0.0))
            sh = [math.hypot(cr.shift[0] - b[0], cr.shift[1] - b[1]) for cr in last]
            if len(sh) == 3 and min(sh) >= cfg.camera_moved_px and cid not in mism:
                moved = moved or cid
        if self.views and mism and len(mism) == len(self.cams):
            self.new_place_since = self.new_place_since or t
            return Verdict(t, "new_place", text="the views don't match the scan: a new place, scan needed",
                           score=1.0, since=self.new_place_since,
                           scan_checked=True, scan_changed=True, cams=cams)
        self.new_place_since = None
        if moved:
            return Verdict(t, "new_place", text=f"{moved} Femto moved: recalibrate", camera_moved=moved,
                           scan_checked=True, scan_changed=True, cams=cams)
        if mism:
            moved = mism[0]
            return Verdict(t, "new_place", text=f"{moved} Femto's view doesn't match the scan: recalibrate",
                           camera_moved=moved, scan_checked=True, scan_changed=True, cams=cams)
        blobs = [b for st in self.state_cams.values() if st for b in st.blobs]
        ready = all(st is not None and st.ready for st in (self.state_cams.get(c) for c in self.cams))
        checked = (not self.views) or self.check_answer is not None
        parts, texts, score, since = [], [], 0.0, None
        if self.check_answer:
            parts += self.check_parts
        for b in blobs:
            for p in b.parts:
                if p not in parts:
                    parts.append(p)
            score = max(score, b.area_frac)
            since = b.since if since is None else min(since, b.since)
        obj_parts = [p for p in parts if self.meta and self.meta[p]["object"]][:4]
        if obj_parts:
            texts.append(", ".join(part_phrase(self.meta, p) for p in obj_parts) + " changed")
        elif blobs:
            texts.append("; ".join(f"{b.cam} view {b.region}" for b in blobs[:2]) + " changed")
        elif self.check_answer:
            texts.append("the scene differs from the scan")
        changed = bool(blobs) or bool(self.check_answer)
        if not ready or not checked:
            st = "starting" if not changed else "changed"
        else:
            st = "changed" if changed else "unchanged"
        return Verdict(t, st, changed_parts=obj_parts, text=" ".join(texts)[:62], score=score, since=since,
                       scan_checked=checked, scan_changed=self.check_answer, cams=cams)
