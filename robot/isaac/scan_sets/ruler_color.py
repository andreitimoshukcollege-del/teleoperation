"""The ruler's colour half: what a colour camera makes of a scene, the same script for real and made-up recordings.

Everything is measured in the pictures as they lie in the files (JPEG, the lens not taken out); brightness is JPEG's own
luma, 0 to 255; "light" is that number with the sRGB curve taken off, which nobody promises to be the camera's curve.

fixed(...)  one fixed camera's recording: regions (the table, each known thing's top and sides, the wall behind) from the
            depth picture and the known shapes; whatever moves (the arm) is left out pixel by pixel
arm(...)    the camera on the arm: its stands (noise, edges), its moves (blur against speed), the rim's darkness from one
            surface seen in many places of the picture
matching(...)  what the scan's own code finds: points matched left to right (pair.py) and arm to fixed (armfix.py)

The statistics are functions of pictures alone and are checked on made-up ones (tests/test_ruler_color.py).
"""
from __future__ import annotations

import csv
import glob
import json
import os
from concurrent.futures import ThreadPoolExecutor

import cv2
import numpy as np

from . import ruler
from .rig import inv, recon_path
from .ruler import Figures

FRAMES = 80                        # of a recording, spread evenly
ERODE_PX = 6
LEVELS = (20, 50, 80, 110, 140, 170, 200, 235)     # brightness bins of the noise
FLAT = 6.0                         # a pixel's 5 x 5 surroundings differ by less than this in the still picture
MIDDLE, CORNER = 0.4, 0.65         # of the half diagonal
CURVE = ((15, 40), (40, 90), (130, 170), (170, 215))
SPOT = 250                         # burnt out over this
LIN = np.where(np.arange(256) / 255 <= 0.04045, np.arange(256) / 255 / 12.92, ((np.arange(256) / 255 + 0.055) / 1.055) ** 2.4)


def light(g):
    """sRGB numbers 0..255 (any shape, broken ones too) as linear light 0..1."""
    return np.interp(g, np.arange(256), LIN)


# ------------------------------------------------------------------------------------------------------------- reading
class Reel:
    """A colour stream: its times and its JPEG files as they are."""

    def __init__(self, t, parts):
        self.t, self.parts = np.asarray(t, float), parts

    def __len__(self):
        return len(self.parts)

    def raw(self, i):
        p, at, n = self.parts[i]
        with open(p, "rb") as f:
            f.seek(at)
            return f.read(n)

    def grey(self, i):
        return cv2.imdecode(np.frombuffer(self.raw(i), np.uint8), cv2.IMREAD_GRAYSCALE)

    def rgb(self, i):
        return cv2.imdecode(np.frombuffer(self.raw(i), np.uint8), cv2.IMREAD_COLOR)[..., ::-1]

    def many(self, idx, how):
        with ThreadPoolExecutor(6) as pool:
            return np.stack(list(pool.map(how, idx)))


def reel(path):
    """A recording's camera folder (index_color.csv, color/), or a take (camera.jlog)."""
    if os.path.exists(os.path.join(path, "camera.jlog")):
        recon_path()
        from teleop_recon.recording import read_camerahost

        st = read_camerahost(path)[0]
        return Reel(st.t, st.paths)
    with open(os.path.join(path, "index_color.csv"), encoding="utf-8") as f:
        rows = [r for r in csv.DictReader(f) if r.get("file") and os.path.exists(os.path.join(path, r["file"]))]
    return Reel([(int(r.get("global_ts_us") or 0) or int(r.get("system_ts_us") or 0) or int(r.get("host_mono_ns") or 0) / 1000) / 1e6 for r in rows], [(os.path.join(path, r["file"]), 0, -1) for r in rows])


def radius(shape):
    """Distance from the picture's middle, 1 in the corners."""
    h, w = shape
    y, x = np.mgrid[0:h, 0:w]
    return np.hypot(x - (w - 1) / 2, y - (h - 1) / 2) / np.hypot((w - 1) / 2, (h - 1) / 2)


# ---------------------------------------------------------------------------------------------------- the picture's own
class Still:
    """What a run of pictures of one still view says: the mean picture, and the noise in time where nothing moved."""

    def __init__(self, F, G):                        # uint8 (n, h, w, 3) RGB, (n, h, w) luma
        self.n, self.F, self.G = len(F), F, G
        self.mean, self.grey = F.mean(0, dtype=np.float32), G.mean(0, dtype=np.float32)
        small = np.stack([cv2.resize(g, None, fx=1 / 16, fy=1 / 16, interpolation=cv2.INTER_AREA) for g in G]).astype(np.float32)
        ref = np.median(small, 0)
        k = ref > 20
        gain = np.median(small[:, k] / ref[k], 1) if k.any() else np.ones(len(G))     # the whole picture's exposure
        s = small / gain[:, None, None] - ref
        m = (np.abs(s).max(0) > 6).astype(np.uint8)
        self.moved = cv2.resize(cv2.dilate(m, np.ones((3, 3), np.uint8)), G.shape[2:0:-1], interpolation=cv2.INTER_NEAREST) > 0
        k = np.ones((5, 5), np.uint8)
        soft = cv2.blur(self.grey, (3, 3))
        self.flat = (cv2.dilate(soft, k) - cv2.erode(soft, k) < FLAT) & ~self.moved

    def noise(self, f):
        """In time, after what changes slowly over the picture (light, exposure) is taken out."""
        if self.n < 6:
            return
        flat = self.flat & (self.mean.max(-1) < 245)
        at = [(0, 1), (0, 2), (0, 4), (0, 8), (1, 0), (2, 0)]
        S, C, L, own, slow, same = 0.0, 0.0, np.zeros(len(at)), np.zeros(len(at)), 0.0, []
        for i in range(self.n):
            d = np.dstack([self.F[i], self.G[i]]).astype(np.float32) - np.dstack([self.mean, self.grey])
            low = cv2.blur(d, (31, 31))
            slow = slow + low[..., 3] ** 2
            d -= low
            S = S + d ** 2
            q = d[flat]
            C = C + q[:, :3].T @ q[:, :3]
            g = np.where(flat, d[..., 3], 0)
            for j, (dy, dx) in enumerate(at):
                a, b = g[: g.shape[0] - dy, : g.shape[1] - dx], g[dy:, dx:]
                both = flat[: g.shape[0] - dy, : g.shape[1] - dx] & flat[dy:, dx:]
                L[j] += (a * b).sum()
                own[j] += ((a * a)[both].sum() + (b * b)[both].sum()) / 2
            if i:
                e = (self.G[i] == self.G[i - 1]) & ~self.moved
                h, w = (x // 8 * 8 for x in e.shape)
                b = e[:h, :w].reshape(h // 8, 8, w // 8, 8)
                m = self.moved[:h, :w].reshape(h // 8, 8, w // 8, 8).any((1, 3))
                same.append(b.all((1, 3))[~m].mean())
        S = S / (self.n - 1)
        self.sd2 = S
        for a, b in zip(LEVELS, LEVELS[1:]):
            q = flat & (self.grey >= a) & (self.grey < b)
            f.put(f"noise|brightness {a} to {b}", np.sqrt(S[q, 3].mean()) if q.any() else None, q.sum(), "of 255", 1500)
        n = int(flat.sum())
        for k, c in enumerate("RGB"):
            f.put(f"noise, one colour|{c}", np.sqrt(S[flat, k].mean()) if n else None, n, "of 255", 1500)
        for (dy, dx), x, o in zip(at, L, own):
            f.put(f"noise hangs together|{dx or dy} px {'across' if dx else 'down'}", x / o if o else None, n, "", 3000)
        s = np.sqrt(np.diag(C))
        for i, j, c in ((0, 1, "R and G"), (1, 2, "G and B"), (0, 2, "R and B")):
            f.put(f"noise hangs together|{c}", C[i, j] / (s[i] * s[j]) if n else None, n, "", 3000)
        f.put("noise, slow waves", np.sqrt(np.mean((slow / (self.n - 1))[flat])) if n else None, n, "of 255", 3000)
        f.put("JPEG|blocks unchanged from picture to picture", 100 * np.mean(same) if same else None, n, "%", 3000)

    def blocks(self, f):
        """Steps at the borders of JPEG's 8 x 8 blocks over those inside, in single pictures where the surface is flat."""
        for ax, name in ((1, "across"), (0, "down")):
            on = off = nn = 0.0
            for g in self.G[:: max(1, self.n // 12)]:
                d = np.abs(np.diff(g.astype(np.float32), axis=ax))
                m = self.flat[:, 1:] & self.flat[:, :-1] if ax else self.flat[1:] & self.flat[:-1]
                k = np.arange(d.shape[ax]) % 8 == 7
                k = np.broadcast_to(k if ax else k[:, None], d.shape)
                on, off, nn = on + d[m & k].sum() / max((m & k).sum(), 1), off + d[m & ~k].sum() / max((m & ~k).sum(), 1), m.sum()
            f.put(f"JPEG|steps at block borders, {name}", on / off if off else None, nn, "x", 3000)

    def texture(self, f, mask=None):
        """How the fine detail (under 4 px) of the still picture compares with the coarser (4 to 16 px)."""
        m = ~self.moved if mask is None else mask & ~self.moved
        b = [self.grey] + [cv2.GaussianBlur(self.grey, (0, 0), s) for s in (1.0, 4.0)]
        a, c = (b[0] - b[1])[m], (b[1] - b[2])[m]
        f.put("fine detail over coarse" + ("" if mask is None else "|table"), a.std() / max(c.std(), 1e-6) if m.any() else None, m.sum(), "", 3000)


# -------------------------------------------------------------------------------------------------------------- edges
def edges(grey, mask=None, chroma=None, step=25.0, reach=8, longest=400):
    """Straight edges between two even surfaces in a picture (float luma): dicts with the width 10-90 % in px, its
    profile z, at (x, y), normal, r, step, length; with chroma (h, w, 2) also the width of the colour's edge if it has one."""
    h, w = grey.shape
    found = cv2.createLineSegmentDetector(cv2.LSD_REFINE_STD).detect(np.clip(grey, 0, 255).astype(np.uint8))[0]
    out = []
    if found is None:
        return out
    L = found.reshape(-1, 4)
    n = np.hypot(L[:, 2] - L[:, 0], L[:, 3] - L[:, 1])
    img = grey.astype(np.float32)
    for x0, y0, x1, y1 in L[np.argsort(-n)[:longest]]:
        a, b = np.array([x0, y0], float), np.array([x1, y1], float)
        l = np.linalg.norm(b - a)
        if l < 22:
            break
        t = (b - a) / l
        q = a + np.arange(3, l - 3, 1.0)[:, None] * t       # what lies far enough from the picture's border
        q = q[(q > reach + 1.5).all(1) & (q < [w - reach - 2.5, h - reach - 2.5]).all(1)]
        if len(q) < 16:
            continue
        a, b, l = q[0], q[-1], float(len(q) - 1)
        nrm = np.array([-t[1], t[0]])
        mid = (a + b) / 2
        lo, hi = np.minimum(a, b) - reach - 1, np.maximum(a, b) + reach + 1
        if lo.min() < 0 or hi[0] >= w - 1 or hi[1] >= h - 1 or mask is not None and not mask[int(mid[1]), int(mid[0])]:
            continue
        # the edge's place slice by slice, then a line through it: straight to a sixth of a pixel, or not used
        s, o = np.arange(1.5, l - 1, 3.0), np.arange(-4, 4.01, 0.25)
        P = a + s[:, None, None] * t + o[None, :, None] * nrm
        p = cv2.remap(img, P[..., 0].astype(np.float32), P[..., 1].astype(np.float32), cv2.INTER_LINEAR)
        g = np.abs(np.diff(cv2.blur(p, (3, 1)), axis=1))
        g[g < 0.3 * g.max(1, keepdims=True)] = 0
        c = (g * (o[1:] + o[:-1]) / 2).sum(1) / np.maximum(g.sum(1), 1e-6)
        k = np.abs(c - np.median(c)) < 1.0
        if k.sum() < 5 or k.mean() < 0.8:
            continue
        q = np.polyfit(s[k], c[k], 1)
        if np.std(c[k] - np.polyval(q, s[k])) > 0.17 or abs(q[0]) > 0.1:
            continue
        a2 = a + q[1] * nrm
        t2 = t + q[0] * nrm
        t2 /= np.linalg.norm(t2)
        n2 = np.array([-t2[1], t2[0]])
        x, y = np.meshgrid(np.arange(int(lo[0]), int(hi[0]) + 2), np.arange(int(lo[1]), int(hi[1]) + 2))
        d, along = (x - a2[0]) * n2[0] + (y - a2[1]) * n2[1], (x - a2[0]) * t2[0] + (y - a2[1]) * t2[1]
        k = (np.abs(d) < reach) & (along > 0) & (along < l)
        got = profile(d[k], img[y[k], x[k]], reach)
        if got is None or got["step"] < step:
            continue
        e = dict(got, at=(a + b) / 2, normal=n2, length=l, r=float(np.hypot(*(mid - [(w - 1) / 2, (h - 1) / 2])) / np.hypot((w - 1) / 2, (h - 1) / 2)), pixels=int(k.sum()))
        if chroma is not None:
            cw = [profile(d[k], chroma[y[k], x[k], j], reach) for j in (0, 1)]
            cw = [c for c in cw if c is not None and c["step"] > 14]
            e["chroma"] = max(cw, key=lambda c: c["step"])["width"] if cw else None
        out.append(e)
    return out


AROUND = np.arange(-7, 7.01, 0.25)


def profile(d, v, reach=8, cell=0.25):
    """Of values v at distances d from an edge: dict(width, step, z: the profile from 0 to 1 at AROUND), or None if it is no
    clean step."""
    i = np.floor((d + reach) / cell).astype(int)
    n = np.bincount(i, minlength=int(2 * reach / cell))
    c = -reach + cell * (np.arange(len(n)) + 0.5)
    ok = n > 0
    if ok.mean() < 0.7:                      # along the pixels' rows: the places between them were never seen
        return None
    p = np.interp(c, c[ok], (np.bincount(i, v, minlength=len(n)) / np.maximum(n, 1))[ok])
    p = np.convolve(np.pad(p, 1, mode="edge"), (0.25, 0.5, 0.25), "valid")
    if p[c > 4].mean() < p[c < -4].mean():
        p = p[::-1]
    A, B = p[(c < -4) & (c > -7)], p[(c > 4) & (c < 7)]
    lo, hi = np.median(A), np.median(B)
    s = hi - lo
    if s <= 0 or max(np.ptp(A), np.ptp(B)) > 0.12 * s + 2:
        return None
    z = (p - lo) / s
    near = np.abs(c) < 4
    m = int(np.argmin(np.where(near, np.abs(z - 0.5), 9)))
    down, up = np.flatnonzero(z[: m + 1] <= 0.1), np.flatnonzero(z[m:] >= 0.9)
    if not len(down) or not len(up):
        return None
    i, j = down[-1], m + up[0]
    x0 = c[i] + cell * (0.1 - z[i]) / max(z[i + 1] - z[i], 1e-6)
    x1 = c[j] - cell * (z[j] - 0.9) / max(z[j] - z[j - 1], 1e-6)
    return dict(width=float(x1 - x0), step=float(s), z=np.interp(0.5 * (x0 + x1) + AROUND, c, z))


def edge_figures(E, f, name="edge width"):
    """The sharpest quarter's rim: what the camera can do, where the thing's own edge is sharp."""
    def put(what, k):
        k = [e for e in k]
        w = np.array([e["width"] for e in k])
        if not len(w):
            return
        px = sum(e["pixels"] for e in k)
        few = px / len(w) * 8                      # eight edges
        f.put(f"{name}, sharpest quarter|{what}", np.quantile(w, 0.25), px, "px", few)
        f.put(f"{name}, half of them|{what}", np.median(w), px, "px", few)
        s = w <= np.median(w)                      # their profiles laid over each other: one edge's surface is never even
        z = np.median(np.array([e["z"] for e in k])[s], 0)
        f.put(f"edge goes over|{what}", 100 * (z[z.size // 2:-12].max() - np.median(z[-12:])), px * s.mean(), "%", few)
        f.put(f"edge goes under|{what}", 100 * (np.median(z[:12]) - z[12: z.size // 2].min()), px * s.mean(), "%", few)
    put("all", E)
    put("middle", [e for e in E if e["r"] < MIDDLE])
    put("corners", [e for e in E if e["r"] > CORNER])
    put("upright edges", [e for e in E if abs(e["normal"][0]) > 0.87])
    put("level edges", [e for e in E if abs(e["normal"][1]) > 0.87])
    for what, k in (("upright edges", [e for e in E if abs(e["normal"][0]) > 0.87]), ("level edges", [e for e in E if abs(e["normal"][1]) > 0.87])):
        c = [e["chroma"] for e in k if e.get("chroma")]
        if c:
            f.put(f"colour's edge width|{what}", np.median(c), sum(e["pixels"] for e in k if e.get("chroma")), "px", 8 * np.mean([e["pixels"] for e in k]))


def chroma(rgb):
    y = rgb @ np.array([0.299, 0.587, 0.114], np.float32)
    return np.dstack([(rgb[..., 2] - y) * 0.564, (rgb[..., 0] - y) * 0.713])


# ------------------------------------------------------------------------------------------------------------- regions
def regions(recording, side, calib, shapes=None, frames=24):
    """({name: mask}, colour camera, rays, z) of a fixed camera's colour picture: what the depth picture says is there, and the
    known shapes where the depth agrees with them within 20 mm."""
    d, c = ruler.read_camera(calib, recording, side), ruler.read_camera(calib, recording, side, "color")
    v = ruler.View(d, ruler.read_pictures(os.path.join(recording, side, "depth"), frames))
    w, h = c.size
    T = inv(c.T_parent_cam)
    ok = v.valid
    X = v.P[ok] @ T[:3, :3].T + T[:3, 3]
    uv = np.round(c.project(X) / 2).astype(int)              # on half the pixels: the depth picture is coarser
    k = (uv[:, 0] >= 0) & (uv[:, 1] >= 0) & (uv[:, 0] < w // 2) & (uv[:, 1] < h // 2) & (X[:, 2] > 0.1)
    z = np.full((h // 2, w // 2), 9.0, np.float32)
    np.minimum.at(z, (uv[k, 1], uv[k, 0]), X[k, 2].astype(np.float32))
    z = cv2.erode(z, np.ones((3, 3), np.uint8))
    z = cv2.resize(cv2.medianBlur(z, 3), (w, h), interpolation=cv2.INTER_NEAREST)
    r = np.nan_to_num(c.rays())
    D = r @ c.T_parent_cam[:3, :3].T
    P = c.T_parent_cam[:3, 3] + D * z[..., None]
    seen = z < 8
    out = {}
    thing = np.zeros((h, w), bool)
    if shapes is not None:
        zc, g, N = shapes.cast(c.T_parent_cam[:3, 3], D)
        near = seen & (np.abs(zc / 1000 - z) < 0.020)
        for i, s in shapes.things():
            m = g == i
            thing |= cv2.dilate(m.astype(np.uint8), np.ones((9, 9), np.uint8)) > 0
            up = N @ np.array([0, 0, 1.0]) > 0.8
            out[f"{s.name}, top"], out[f"{s.name}, sides"] = m & near & up, m & near & ~up
    for j, (_, _, n, dd) in enumerate(v.surfaces):
        m = seen & (np.abs(P @ n - dd) < (0.008 if j == 0 else 0.02)) & ~thing
        if j == 0:
            out["table"] = m
        elif abs(n[2]) < 0.3:
            out["wall"] = out.get("wall", False) | m
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * ERODE_PX + 1,) * 2)
    fill = lambda m: cv2.morphologyEx(np.asarray(m, np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    return {n: cv2.erode(fill(m), k) > 0 for n, m in out.items()}, c, D, v


def by_region(S, masks, f):
    b = S.mean.max(-1) > SPOT
    hsv = cv2.cvtColor((S.mean / 255).astype(np.float32), cv2.COLOR_RGB2HSV)
    for name, m in masks.items():
        m = m & ~S.moved
        n = int(m.sum())
        if n < 100:
            continue
        p, g = S.mean[m], S.grey[m]
        for k, c in enumerate("RGB"):
            f.put(f"mean {c}|{name}", p[:, k].mean(), n, "of 255")
        f.put(f"brightness|{name}", g.mean(), n, "of 255")
        f.put(f"spread|{name}", g.std(), n, "of 255")
        f.put(f"saturation|{name}", 100 * hsv[..., 1][m].mean(), n, "%")
        f.put(f"burnt out|{name}", 100 * b[m].mean(), n, "%")
        f.put(f"black|{name}", 100 * (g < 5).mean(), n, "%")
        if name != "wall" and (m & b).sum() >= 4:
            k, lab, st, _ = cv2.connectedComponentsWithStats((m & b).astype(np.uint8))
            big = st[1:, 4].max()
            ring = (cv2.dilate((m & b).astype(np.uint8), np.ones((9, 9), np.uint8)) > 0) & m & ~b
            f.put(f"glints, largest|{name}", big, n, "px")
            f.put(f"glints, brightness around them|{name}", S.grey[ring].mean() if ring.any() else None, n, "of 255")


def darkening(values, r, group, frame):
    """Share of light lost at r = 0.5 and 0.9 of the half diagonal: log light = place + frame + a r^2 + b r^4, from the same
    patches (group) seen in many places of many pictures (frame). A camera that stands still cannot tell its lens's
    darkness from the lamps', so a fixed one has no such figure."""
    L = np.log(np.maximum(values, 1e-5))
    A = np.stack([r ** 2, r ** 4], 1)
    g, f = np.unique(group, return_inverse=True)[1], np.unique(frame, return_inverse=True)[1]

    def centred(M):                              # patch and frame means taken out in turn
        M = M.astype(float).copy()
        for _ in range(60):
            for i in (g, f):
                M -= (np.stack([np.bincount(i, c) for c in M.T], 1) / np.bincount(i)[:, None])[i]
        return M
    B, b = centred(A), centred(L[:, None])[:, 0]
    k = np.ones(len(b), bool)
    for _ in range(4):
        c = np.linalg.lstsq(B[k], b[k], rcond=None)[0]
        e = b - B @ c
        k = np.abs(e) < 3 * np.median(np.abs(e)) * 1.48 + 1e-9
    return tuple(100 * (1 - np.exp(c[0] * q ** 2 + c[1] * q ** 4)) for q in (0.5, 0.9))


def settled(luma, t):
    """The first picture after which the brightness stays within 3 % of what the second half has: automatic exposure starts
    anywhere. The arm's own moves change it less than that in a fixed camera."""
    end = np.median(luma[len(luma) // 2:])
    off = np.flatnonzero(np.abs(luma / end - 1) > 0.03)
    off = off[off < len(luma) // 2]
    return int(off[-1]) + 1 if len(off) else 0


def curve(still, flat, others, f):
    """The same still places (their mean picture) in single pictures of another exposure: how many times brighter each level
    got, over what the middle levels got. 1 everywhere if the curve is sRGB's."""
    A = cv2.blur(still, (5, 5))
    rows, n = [], int(flat.sum())
    for o in others:
        B = cv2.blur(o.astype(np.float32), (5, 5))
        ok = flat & (B > 8) & (B < 235)
        q = light(B) / np.maximum(light(A), 1e-4)
        mid = ok & (A > 90) & (A < 130)
        if mid.sum() < 500:
            continue
        k = np.median(q[mid])
        if abs(np.log(k)) < 0.18 or abs(np.log(k)) > 1.0:
            continue
        # as the bend of the curve for one doubling of the light, so that brighter and darker pictures say the same
        row = []
        for lo, hi in CURVE:                         # a level of which some is burnt out or black by now says nothing
            m = flat & (A > lo) & (A <= hi)
            row.append(np.log(np.median(q[m]) / k) / np.log(k) if m.sum() > 300 and ok[m].mean() > 0.95 else np.nan)
        rows.append(row)
    for (lo, hi), v in zip(CURVE, np.array(rows).T if rows else []):
        if np.isfinite(v).any():
            f.put(f"contrast curve, slope over the middle's|brightness {lo} to {hi}", 1 + np.nanmedian(v), n, "x", 3000)


# -------------------------------------------------------------------------------------------------------- printed board
_board = None


def board_corners(grey):
    """(ids, corners (n, 2), board points (n, 3)) or None."""
    global _board
    if _board is None:
        from .ruler_arm import board_file

        d = json.load(open(board_file(), encoding="utf-8"))
        b = cv2.aruco.CharucoBoard((d["squares_x"], d["squares_y"]), d["square_m"], d["marker_m"], cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, d["dictionary"])))
        b.setLegacyPattern(d["legacy_pattern"])
        p = cv2.aruco.DetectorParameters()
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        _board = d, b, p
    d, b, p = _board
    c, i, _, _ = cv2.aruco.CharucoDetector(b, detectorParams=p).detectBoard(grey)
    if i is None or len(i) < 16:
        return None
    return i.ravel(), c.reshape(-1, 2).astype(float), b.getChessboardCorners()[i.ravel()].astype(float)


def board_flat(grey, got, K, dist, mm=1.0):
    """The board laid out flat, one pixel a millimetre, as light; the radius of each of its pixels in the picture; or None."""
    d = _board[0]
    ok, r, t = cv2.solvePnP(got[2], got[1], K, dist, flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        return None
    s = 1000 * d["square_m"]
    w, h = int(d["squares_x"] * s), int(d["squares_y"] * s)
    X, Y = np.meshgrid((np.arange(w) + 0.5) / 1000, (np.arange(h) + 0.5) / 1000)
    uv = cv2.projectPoints(np.stack([X, Y, 0 * X], -1).reshape(-1, 3), r, t, K, dist)[0].reshape(h, w, 2).astype(np.float32)
    H, W = grey.shape
    p = cv2.remap(grey.astype(np.float32), uv[..., 0], uv[..., 1], cv2.INTER_LINEAR, borderValue=np.nan)
    R = np.hypot(uv[..., 0] - (W - 1) / 2, uv[..., 1] - (H - 1) / 2) / np.hypot((W - 1) / 2, (H - 1) / 2)
    return p, R


def squares(p, R):
    """[(black?, column, row, brightness, radius)] of the board's squares; white: the brightest tenth of a square."""
    d = _board[0]
    s = int(1000 * d["square_m"])
    out = []
    for j in range(d["squares_y"]):
        for i in range(d["squares_x"]):
            q = p[j * s:(j + 1) * s, i * s:(i + 1) * s]
            if not np.isfinite(q).all():
                continue
            m = s // 4
            mid = q[m:-m, m:-m]
            black = np.quantile(q[2:-2, 2:-2], 0.9) < 0.5 * np.nanquantile(p, 0.9)
            out.append((black, i, j, float(np.median(mid) if black else np.quantile(q, 0.95)), float(R[j * s + s // 2, i * s + s // 2])))
    return out


def board_contrast(sq, f):
    b, w = [x for x in sq if x[0]], [x for x in sq if not x[0]]
    if len(b) < 8 or len(w) < 8:
        return
    B, W = np.array([x[3] for x in b]), np.array([x[3] for x in w])
    n = 200 * len(sq)
    f.put("printed board|black", np.median(B), n, "of 255")
    f.put("printed board|white", np.median(W), n, "of 255")
    f.put("printed board|white over black, as light", np.median(light(W)) / np.median(light(B)), n, "x")


# ------------------------------------------------------------------------------------------------------- a fixed camera
def fixed(recording, side, calib, shapes=None, halves=True, look=None):
    """(Figures, [two halves], what pair() needs) of one fixed camera."""
    R = reel(os.path.join(recording, side))
    luma = R.many(range(len(R)), lambda i: R.grey(i)[::8, ::8].mean())
    start = settled(luma, R.t)
    idx = np.unique(np.linspace(start, len(R) - 1, min(FRAMES, len(R) - start)).round().astype(int))
    F, G = R.many(idx, R.rgb), R.many(idx, R.grey)
    if glob.glob(os.path.join(recording, side, "depth", "*.png")):
        masks, cam, D, view = regions(recording, side, calib, shapes)
    else:                                            # colour alone: only the picture as a whole
        masks, cam, view = {}, ruler.read_camera(calib, recording, side, "color"), None

    def one(k):
        f = Figures()
        S = Still(F[k], G[k])
        size = np.array([R.parts[i][2] if R.parts[i][2] > 0 else os.path.getsize(R.parts[i][0]) for i in idx[k]])
        px = S.grey.size
        f.put("JPEG|kilobytes a picture", size.mean() / 1000, px, "kB")
        for j, c in enumerate("RGB"):
            f.put(f"mean {c}|whole picture", S.mean[..., j].mean(), px, "of 255")
        by_region(S, dict(masks, **{"whole picture": np.ones_like(S.moved)}), f)
        t = masks.get("table", np.zeros_like(S.moved)) & ~S.moved
        if t.sum() > 3000:
            p = S.mean[t].mean(0)
            f.put("white balance on the table|R over G", light(p[0]) / light(p[1]), t.sum(), "x")
            f.put("white balance on the table|B over G", light(p[2]) / light(p[1]), t.sum(), "x")
            q = np.array([light(x[t][::11].mean(0)) for x in F[k]])
            f.put("wanders over the recording|table's light", 100 * q[:, 1].std() / q[:, 1].mean(), t.sum(), "%")
            f.put("wanders over the recording|R over G", 100 * (q[:, 0] / q[:, 1]).std() / (q[:, 0] / q[:, 1]).mean(), t.sum(), "%")
        S.noise(f)
        S.blocks(f)
        S.texture(f)
        if t.any():
            S.texture(f, t)
        E = edges(S.grey, ~S.moved, chroma(S.mean))
        edge_figures(E, f)
        got = [board_corners(g) for g in G[k][:40]]
        if got[0] is not None and sum(g is not None for g in got) > 10:
            C = {}
            for g in got:
                if g is not None:
                    for i, c in zip(g[0], g[1]):
                        C.setdefault(i, []).append(c)
            s = [np.std(c, 0, ddof=1) for c in C.values() if len(c) > 10]
            f.put("printed board|corners scatter from picture to picture", np.sqrt(np.mean(np.square(s))) if s else None, 200 * len(s), "px")
            b = board_corners(np.clip(S.grey + 0.5, 0, 255).astype(np.uint8))
            p = b and board_flat(S.grey, b, cam.K, cam.dist)
            if p:
                board_contrast(squares(*p), f)
        return f, S, E
    n = len(F) // 2
    f, S, E = one(slice(None))
    px = S.grey.size
    f.put("exposure settles after", R.t[start] - R.t[0], px, "s")
    f.put("exposure settles, the brightest picture on the way", luma[:max(start, 1)].max(), px, "of 255")
    f.put("exposure settles, the darkest picture on the way", luma[:max(start, 1)].min(), px, "of 255")
    curve(S.grey, S.flat, [R.grey(i) for i in range(start)], f)
    H = [one(s)[0] for s in (slice(0, n), slice(n, 2 * n))] if halves and n >= 6 else []
    if look:
        draw(look, S, masks, E)
    return f, H, dict(S=S, masks=masks, camera=cam, view=view)


def between(A, B, f):
    """The same patches of the table seen by both cameras at the same time: colour, and where one of them sees a mirror."""
    P, V = [], []
    n, d, _ = A["view"].table
    x, y = np.meshgrid(np.arange(0.05, 0.75, 0.012), np.arange(-0.5, 0.5, 0.012))
    X = np.stack([x, y, (d - n[0] * x - n[1] * y) / n[2]], -1).reshape(-1, 3)
    for q in (A, B):
        T, c, (h, w) = inv(q["camera"].T_parent_cam), q["camera"], q["S"].grey.shape
        Y = X @ T[:3, :3].T + T[:3, 3]
        u = np.round(c.project(Y)).astype(int)
        ok = (Y[:, 2] > 0.1) & (u[:, 0] >= 0) & (u[:, 1] >= 0) & (u[:, 0] < w) & (u[:, 1] < h)
        u = np.where(ok[:, None], u, 0)
        ok &= q["masks"]["table"][u[:, 1], u[:, 0]] & ~q["S"].moved[u[:, 1], u[:, 0]]
        P.append(ok)
        V.append(light(cv2.blur(q["S"].mean, (5, 5)))[u[:, 1], u[:, 0]])
    k = P[0] & P[1]
    if k.sum() < 60:
        return
    q = V[0][k] / np.maximum(V[1][k], 1e-4)
    m = int(k.sum()) * 25
    for j, c in enumerate("RGB"):
        f.put(f"left over right, the same table|{c}", np.median(q[:, j]), m, "x")
    q = q[:, 1] / np.median(q[:, 1])
    f.put("left over right, the same table|patches differ by", 100 * np.std(np.log(q)), m, "%")
    f.put("mirrors a lamp or window|brightest patch in the left", np.quantile(q, 0.98), m, "x")
    f.put("mirrors a lamp or window|brightest patch in the right", 1 / np.quantile(q, 0.02), m, "x")


def draw(path, S, masks, E):
    """The mean picture with the regions' outlines and the edges used, cropped to the table and the known things."""
    im = S.mean.astype(np.uint8).copy()
    keep = np.zeros(im.shape[:2], bool)
    for i, (n, m) in enumerate(masks.items()):
        if n == "wall":
            continue
        keep |= m
        c = cv2.findContours(m.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
        cv2.drawContours(im, c, -1, [(255, 60, 60), (60, 255, 60), (80, 120, 255), (255, 255, 0), (255, 0, 255), (0, 255, 255)][i % 6], 1)
    for e in E:
        t = np.array([-e["normal"][1], e["normal"][0]]) * e["length"] / 2
        cv2.line(im, *(tuple(int(v) for v in np.round(e["at"] + s * t)) for s in (-1, 1)), (255, 140, 0), 1)
    y, x = np.nonzero(keep)
    if len(y):
        cv2.imwrite(path, im[y.min():y.max() + 1, x.min():x.max() + 1, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 88])


# ------------------------------------------------------------------------------------------------- the camera on the arm
def runs(small, least=8):
    """[(first, last)] frames in which the arm stands: neighbouring pictures (n, h, w) differ as little as ever."""
    d = np.array([np.abs(a - b).mean() for a, b in zip(small[1:], small)])
    still = d < 1.6 * np.quantile(d, 0.05) + 0.05
    out, i = [], 0
    while i < len(still):
        j = i
        while j < len(still) and still[j]:
            j += 1
        if j - i >= least:
            out.append((i, j))
        i = j + 1
    return out


def arm(path, halves=True, poses=None, table=None, K=None, dist=None, look=None):
    """(Figures, [two halves]) of the arm's colour stream: a take, or a recording's front/. poses (n, 4, 4) of its pictures
    and the table's plane, where they are known, let the table tell how dark the rim is; else the printed board does."""
    R = reel(path)
    small = R.many(range(len(R)), lambda i: cv2.resize(R.grey(i), (160, 90), interpolation=cv2.INTER_AREA).astype(np.float32))
    size = np.array([len(R.raw(i)) for i in range(0, len(R), 5)])

    def one(first, last):
        f = Figures()
        s = small[first:last]
        n = s.size * 16
        rgb = R.many(np.linspace(first, last - 1, 40).round().astype(int), R.rgb).astype(np.float32)
        f.put("JPEG|kilobytes a picture", size[first // 5:max(last // 5, first // 5 + 1)].mean() / 1000, n, "kB")
        for j, c in enumerate("RGB"):
            f.put(f"mean {c}|whole picture", rgb[..., j].mean(), n, "of 255")
        f.put("brightness|whole picture", s.mean(), n, "of 255")
        f.put("burnt out|whole picture", 100 * (rgb.max(-1) > SPOT).mean(), n, "%")
        f.put("black|whole picture", 100 * (rgb.mean(-1) < 5).mean(), n, "%")
        m = s.mean((1, 2))
        f.put("wanders over the recording|whole picture's brightness", m.std(), n, "of 255")
        f.put("wanders over the recording|middle third's brightness", s[:, 30:60, 53:107].mean((1, 2)).std(), n, "of 255")
        stands(R, [(first + a, first + b) for a, b in runs(s)], f)
        blur(R, first, last, f)
        rim(R, first, last, f, poses, table, K, dist)
        return f
    n = len(R) // 2
    return one(0, len(R)), [one(0, n), one(n, 2 * n)] if halves else []


def stands(R, found, f, most=8, long=40):
    """Noise, blocks and edges while the arm stands, over its longest stands together."""
    each, E = [], []
    for a, b in sorted(found, key=lambda x: x[0] - x[1])[:most]:
        i = np.arange(a, min(b, a + long))
        S = Still(R.many(i, R.rgb), R.many(i, R.grey))
        g = Figures()
        S.noise(g)
        S.blocks(g)
        S.texture(g)
        each.append(g)
        E += edges(S.grey, ~S.moved, chroma(S.mean))
    for k in dict.fromkeys(k for g in each for k in g):
        x = [g[k] for g in each if k in g]
        w = np.array([e["n"] for e in x], float)
        square = k.startswith("noise|") or k.startswith("noise, ")
        v = np.array([e["v"] for e in x])
        f.put(k, np.sqrt((w * v ** 2).sum() / w.sum()) if square else (w * v).sum() / w.sum(), w.sum(), x[0]["unit"], x[0]["few"])
    edge_figures(E, f)


def blur(R, first, last, f, most=160):
    """Edge width in single pictures against how fast the edge moves across itself (px/s, from the pictures before and after):
    width^2 = still^2 + (2.56 speed x exposure)^2 / 12."""
    pick = np.unique(np.linspace(first + 1, last - 2, min(most, last - first - 2)).round().astype(int))
    crit = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01)

    def one(i):
        g0, g1, g2 = R.grey(i - 1), R.grey(i), R.grey(i + 1)
        E = edges(g1.astype(np.float32), None, None, step=40, longest=80)
        dt = R.t[i + 1] - R.t[i - 1]
        if not E or not 0 < dt < 0.5:
            return []
        p = np.array([e["at"] for e in E], np.float32)[:, None]
        a, oa, _ = cv2.calcOpticalFlowPyrLK(g1, g0, p, None, winSize=(21, 21), maxLevel=4, criteria=crit)
        b, ob, _ = cv2.calcOpticalFlowPyrLK(g1, g2, p, None, winSize=(21, 21), maxLevel=4, criteria=crit)
        ma, mb = (((q - p)[:, 0] * np.array([e["normal"] for e in E])).sum(1) for q in (a, b))
        ok = (oa[:, 0] > 0) & (ob[:, 0] > 0) & (np.abs(ma + mb) < 2 + 0.3 * np.abs(mb - ma))     # there and back agree
        full = np.linalg.norm((b - a)[:, 0], axis=1)
        return [(abs(y - x) / dt, w / dt, e["width"], e["pixels"]) for x, y, w, e, k in zip(ma, mb, full, E, ok) if k]
    with ThreadPoolExecutor(6) as pool:
        Q = [x for r in pool.map(one, pick) for x in r]
    if len(Q) < 60:
        return
    v, whole, w, px = np.array(Q).T
    wide = R.grey(first).shape[1] / 640.0
    for lo, hi in ((0, 10), (10, 30), (30, 60), (60, 120), (120, 300)):
        k = (v >= lo * wide) & (v < hi * wide)
        f.put(f"edge width in motion, sharpest quarter|{lo} to {hi} px/s at 640", np.quantile(w[k], 0.25) if k.any() else None, px[k].sum(), "px", 25 * px.mean())
    f.put("exposure time|from the blur", 1000 * exposure(v, w), px.sum(), "ms", 60 * px.mean())


def exposure(v, w):
    """Seconds: slope of the sharpest quarter's width^2 over speed^2, in bins of equal number."""
    o = np.argsort(v)
    b = np.array_split(o, max(6, min(12, len(v) // 40)))
    x, y = np.array([np.median(v[i]) ** 2 for i in b]), np.array([np.quantile(w[i], 0.25) ** 2 for i in b])
    s = np.array([len(i) for i in b]) / (y + 1) ** 2
    A = np.stack([x, np.ones_like(x)], 1) * np.sqrt(s)[:, None]
    c = np.linalg.lstsq(A, y * np.sqrt(s), rcond=None)[0]
    return float(np.sqrt(max(c[0], 0) * 12) / 2.563)


def rim(R, first, last, f, poses, table, K, dist, most=250):
    """How much darker the picture gets outwards, from places seen in many parts of it."""
    pick = np.unique(np.linspace(first, last - 1, min(most, last - first)).round().astype(int))
    if K is None:
        return
    if poses is not None:
        pick = pick[np.isfinite(poses[pick]).all((1, 2))]
    if poses is None:
        def one(i):
            g = R.grey(i)
            got = board_corners(g)
            p = got and board_flat(g, got, K, dist)
            if not p:
                return None
            return light(p[0]), p[1], squares(*p)
        with ThreadPoolExecutor(6) as pool:
            Q = [x for x in pool.map(one, pick) if x]
        if len(Q) < 25:
            return
        s, rows = int(1000 * _board[0]["square_m"]), []
        for i, (p, r, sq) in enumerate(Q):
            for a in range(p.shape[0] // s - 1):
                for b in range(p.shape[1] // s - 1):        # two by two squares always hold as much black as white
                    q = p[a * s:(a + 2) * s, b * s:(b + 2) * s]
                    if np.isfinite(q).all():
                        rows.append((q.mean(), r[(a + 1) * s, (b + 1) * s], a * 100 + b, i))
        v, r, g, fr = np.array(rows).T
        n = len(rows) * 500
        board_contrast([x for q in Q for x in q[2]], f)
        name = "darker outwards, the printed board"
        bright, dark = [], []                               # the curve: contrast of the board where it is bright and dark
        for _, _, sq in Q:
            b, w = [x[3] for x in sq if x[0]], [x[3] for x in sq if not x[0]]
            if len(b) > 5 and len(w) > 5:
                bright.append((np.median(w), light(np.median(w)) / light(np.median(b))))
        if len(bright) > 40:
            q = np.array(bright)
            q = q[np.argsort(q[:, 0])]
            k = len(q) // 4
            f.put("printed board|white over black, darkest quarter over brightest", np.median(q[:k, 1]) / np.median(q[-k:, 1]), n, "x")
            f.put("printed board|white, brightest quarter less darkest", np.median(q[-k:, 0]) - np.median(q[:k, 0]), n, "of 255")
    else:
        from .rig import Camera
        cam = Camera("arm_color", R.grey(first).shape[::-1], K, dist, "itself", np.eye(4))
        nn, d = table
        x, y = np.meshgrid(np.arange(0.12, 0.65, 0.015), np.arange(-0.4, 0.4, 0.015))
        X = np.stack([x, y, (d - nn[0] * x - nn[1] * y) / nn[2]], -1).reshape(-1, 3)

        def one(i):
            T = inv(poses[i])
            g = R.grey(i).astype(np.float32)
            Y = X @ T[:3, :3].T + T[:3, 3]
            ok = Y[:, 2] > 0.08
            u = np.where(ok[:, None], cam.project(np.where(ok[:, None], Y, 1.0)), -9).round().astype(int)
            h, w = g.shape
            k = np.flatnonzero(ok & (u[:, 0] > 6) & (u[:, 1] > 6) & (u[:, 0] < w - 7) & (u[:, 1] < h - 7))
            m = cv2.blur(g, (9, 9))
            even = cv2.dilate(cv2.blur(g, (3, 3)), np.ones((9, 9), np.uint8)) - cv2.erode(cv2.blur(g, (3, 3)), np.ones((9, 9), np.uint8))
            u = u[k]
            e = even[u[:, 1], u[:, 0]] < 10
            u, k = u[e], k[e]
            return np.stack([light(m[u[:, 1], u[:, 0]]), radius(g.shape)[u[:, 1], u[:, 0]], k, np.full(len(k), i)], 1)
        with ThreadPoolExecutor(6) as pool:
            v, r, g, fr = np.concatenate(list(pool.map(one, pick))).T
        c = np.bincount(g.astype(int))
        k = c[g.astype(int)] >= 12
        v, r, g, fr = v[k], r[k], g[k], fr[k]
        if len(v) < 2000:
            return
        n, name = len(v) * 81, "darker outwards, the table"
        f.put("brightness|table", np.mean(np.interp(v, LIN, np.arange(256))), n, "of 255")
        f.put("spread|table", np.std(np.interp(v, LIN, np.arange(256))), n, "of 255")
    a, b = darkening(v, r, g, fr)
    f.put(f"{name}|half way out", a, n, "%")
    f.put(f"{name}|near the corners", b if np.quantile(r, 0.98) > 0.75 else None, n, "%")


# ------------------------------------------------------------------------------------------------------- the scan's view
def matching(recordings, calib, takes, out):
    """{"pair": Figures, "arm": Figures}: the scan's own steps up to the arm camera's check, unchanged, and what they matched."""
    recon_path()
    from teleop_recon import armfix, pair
    from teleop_recon.build import Build

    f, g, kept, last, ev = Figures(), Figures(), [], {}, {}
    old_m, old_e = pair.matches, armfix.evidence

    def matches(A, B, *a):
        m = old_m(A, B, *a)
        kept.append(len(m[0]))
        last.update(A=A, B=B, a=a)
        return m

    def evidence(keys, Ts, feats, plates, radius_px):
        r = old_e(keys, Ts, feats, plates, radius_px)
        ev.update(e=r, n=len(keys), feats=feats)
        return r
    pair.matches, armfix.evidence = matches, evidence
    try:
        b = Build(recordings, calib, os.path.join(out, "x.tscan"), takes_root=takes, allow_failed_calib=True, room=False, log=lambda *a: None)
        b.load(), b.plates()
        cf = {c.cam.id: c for c in b.frames if c.fixed and len(c.color_t) and c.rec == b.frames[0].rec}
        fixed_ids = sorted(b.plate)
        r = b.measure_pair(fixed_ids)
        px = 1000000
        for i, n in enumerate(kept[:5]):
            f.put(f"points matched left to right|round {i + 1}", n, px, "", 1)
        f.put("points matched left to right|share that fits together", 100 * r["inlier_share"] if "inlier_share" in r else None, px, "%", 1)
        f.put("points matched left to right|miss after the correction", r.get("miss_px", (None, None))[1], px, "px", 1)
        for i, side in enumerate(fixed_ids):
            G = last["AB"[i]]["g"]
            c = cv2.goodFeaturesToTrack(G, 3000, 0.0005, 4, mask=(last["AB"[i]]["z"] > 0).astype(np.uint8), blockSize=5)
            f.put(f"corners offered|{side}", 0 if c is None else len(c), px, "", 1)
        single = []
        if last and len(fixed_ids) == 2:
            A, B = last["A"], last["B"]
            for i in (3, 30, 55):
                ga, gb = (cv2.cvtColor(cf[s].color([i])[0], cv2.COLOR_RGB2GRAY) for s in fixed_ids)
                single.append(len(old_m(dict(A, g=ga), dict(B, g=gb), *last["a"])[0]))
            f.put("points matched left to right|single pictures", np.median(single), px, "", 1)
        f.info = {k: v for k, v in r.items() if k in ("status", "why", "rotation_deg", "shift_mm")}
        if any(not c.fixed for c in b.frames):
            b.pair(), b.register(), b.fuse(), b.keyframes(), b.mesh(), b.arm_fix()
            s = b.scores.get("arm_camera", {})
            e = ev.get("e", {})
            g.put("arm to fixed|pictures with matches", 100 * len(e) / max(ev.get("n", 0), 1), px, "%", 1)
            for side in fixed_ids:
                n = [len(x[side][0]) for x in e.values() if side in x]
                g.put(f"arm to fixed|points a picture, {side}", np.median(n) if n else 0, px, "", 1)
                g.put(f"arm to fixed|pictures that match, {side}", len(n), px, "", 1)
            n = [0 if q is None else len(q[0]) for q in ev.get("feats", [])]
            g.put("arm to fixed|SIFT points a picture", np.median(n) if n else 0, px, "", 1)
            g.put("arm to fixed|off after the correction", s.get("residual_mm", s.get("raw_mm")), px, "mm", 1)
            g.info = {k: v for k, v in s.items() if k in ("state", "why", "raw_mm", "yaw_deg", "shoulder_deg", "frames")}
    finally:
        pair.matches, armfix.evidence = old_m, old_e
    return {"pair": f, "arm": g}


# ------------------------------------------------------------------------------------------------------------- measure
def arm_poses(recording, calib_path, takes, offsets=(0.0, 0.0), truth=None):
    """Poses of all of a take's pictures (nan where the joints were not known) by the joints and the calibration, with the base's and the shoulder's readings off by
    offsets (degrees); of a made-up one, the true ones."""
    recon_path()
    from teleop_recon import calib_io
    from teleop_recon.inputs import load_frames
    from teleop_recon.urdf import Robot

    rig = calib_io.load_rig(calib_path, allow_failed=True)
    cf = next(c for c in load_frames([recording], rig, None, takes, None, lambda *a: None) if not c.fixed and len(c.color_t))
    if truth:
        z = np.load(os.path.join(truth, "frames.npz"))
        mine = np.char.find(z["front_color_name"].astype(str), "front.rgb.frames") >= 0
        T = z["front_color_T_base_cam"][mine]
        i = np.abs(z["front_color_t"][mine][None] - cf.color_t[:, None]).argmin(1)
        T = T[i]
    else:
        cf.qc = cf.qc.copy()
        cf.qc[:, :2] += np.radians(offsets)
        T = np.linalg.inv(cf.T_color_base(Robot(calib_io.REPO_URDF, rig.offsets_rad), np.arange(len(cf.color_t))))
    at = {tuple(p): i for i, p in enumerate(reel(recording).parts)}
    out = np.full((len(at), 4, 4), np.nan)
    out[[at[tuple(p)] for p in cf.color_paths]] = T
    return out


def arm_lens(calib, recording, size):
    """(K, distortion) of the arm's colour camera in pictures of this size: the recording's own, or the calibration's,
    whose smaller pictures show the same view."""
    try:
        s, K, d = ruler.lens(recording, "front", "color")
    except (TypeError, OSError, KeyError):
        c = calib["cameras"]["wrist"]["streams"]["color"]
        k = c["K"]
        s, K, d = (c["width"], c["height"]), np.array([[k[0], 0, k[2]], [0, k[1], k[3]], [0, 0, 1.0]]), np.array(c["distortion"]["coeffs"], float)
    q = size[0] / s[0]
    return np.array([[q, 0, q / 2 - 0.5], [0, q, q / 2 - 0.5], [0, 0, 1]]) @ K, d


def measure(recording, calib, shapes=None, halves=True, sides=("left", "right"), look=None):
    """The colour table of a recording's fixed cameras, in the ruler's form."""
    out, H, kept = {}, [{}, {}], {}
    for s in sides:
        if not glob.glob(os.path.join(recording, s, "color", "*.jpg")):
            continue
        out[s], h, kept[s] = fixed(recording, s, calib, shapes, halves, look and f"{look}-{s}.jpg")
        for i, x in enumerate(h):
            H[i][s] = x
    if not out:
        raise ValueError(f"no colour pictures in {recording}")
    if len(kept) == 2 and all(k["view"] for k in kept.values()):
        out["pair"] = Figures()
        between(kept["left"], kept["right"], out["pair"])
    size = next(iter(kept.values()))["S"].grey.shape[::-1]
    return table(recording, size, out, H if H[0] else [])


def measure_arm(path, calib_path, still=None, off=(0, 0), truth=None, halves=True):
    """The colour table of the camera on the arm: a take (camera.jlog), or a recording with front/."""
    take = os.path.exists(os.path.join(path, "camera.jlog"))
    calib = json.load(open(calib_path, encoding="utf-8"))
    poses = plane = None
    size = reel(path if take else os.path.join(path, "front")).grey(0).shape[::-1]
    K, dist = arm_lens(calib, None if take else path, size)
    if take and still:                               # where the pictures were taken from, and where the table is
        poses = arm_poses(path, calib_path, os.path.dirname(os.path.abspath(path)), off, truth)
        n, d, _ = ruler.View(ruler.read_camera(calib, still, "left"), ruler.read_pictures(os.path.join(still, "left", "depth"), 12)).table
        plane = (n, d)
    f, H = arm(path if take else os.path.join(path, "front"), halves, poses, plane, K, dist)
    return table(path, size, {"arm": f}, [{"arm": h} for h in H])


def table(recording, size, figures, halves=()):
    t = {"format": "teleop-scan-ruler", "version": 1, "recording": os.path.basename(os.path.normpath(recording)), "size": list(map(int, size)), "figures": figures}
    if halves:
        t["halves"] = list(halves)
    return t
