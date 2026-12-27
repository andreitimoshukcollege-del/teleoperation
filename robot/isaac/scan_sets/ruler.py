"""The ruler: measures what cameras do in a recording and gives the same table of numbers for a real one and a made-up one.

This file is the frame: it reads a recording and its cameras (:class:`View`: the pictures over time as one, the surfaces in
it, its table), the known shapes (:class:`Shapes`: reference models of real objects, or a made-up recording's truth; behind
that point the code is the same), and compares tables. The statistics are modules (``MODULES``): ``measure(views, shapes)``
gives ``{side: Figures}``; "pair" stands for what only both cameras together show.

A figure's name is "what|where"; it holds a value, a unit, the number of pixels behind it, how many it needs to count, and
where a true size enters, how well that is known (pm).
"""

from __future__ import annotations

import glob
import importlib
import json
import os
from concurrent.futures import ThreadPoolExecutor
from functools import cached_property

import cv2
import numpy as np

from .rig import Camera, inv, recon_path

MODULES = ("scan_sets.ruler_femto",)
FEW = 300                # pixels a figure needs
ARM_MM = 25.0            # a reading this much nearer than its pixel's median is the moving arm
STEP_MM, STEP_PX = 15.0, 6   # an edge, and how far from one a pixel is away from edges
MAX_FRAMES = 300         # of a long recording, spread evenly


class Figures(dict):
    def put(self, name, value, n, unit, few=FEW, pm=None, digits=3):
        if value is None or not np.isfinite(value) or n == 0:
            return
        self[name] = dict(v=round(float(value), digits), n=int(n), few=int(few), unit=unit)
        if pm is not None:
            self[name]["pm"] = round(float(pm), 2)


# ------------------------------------------------------------------------------------------------------------- reading
def read_pictures(folder, limit=MAX_FRAMES):
    files = sorted(glob.glob(os.path.join(folder, "*.png")))
    if len(files) > limit:
        files = [files[i] for i in np.linspace(0, len(files) - 1, limit).round().astype(int)]
    if not files:
        return None
    with ThreadPoolExecutor(6) as pool:
        return np.stack(list(pool.map(lambda f: cv2.imread(f, cv2.IMREAD_UNCHANGED), files)))


def lens(recording, side, stream):
    """(size, K, dist) as the camera itself reported them."""
    s = json.load(open(os.path.join(recording, side, "calibration.json")))["streams"][stream]
    i, d = s["intrinsic"], s["distortion"]
    return ((s["width"], s["height"]), np.array([[i["fx"], 0, i["cx"]], [0, i["fy"], i["cy"]], [0, 0, 1.0]]),
            np.array([d[k] for k in ("k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6")], float))


def read_camera(calib, recording, side, stream="depth"):
    """A fixed camera: lens and place from a calibration (teleop-recon-calib) or a truth.json. A calibration made in the
    depth camera's other mode gives the place only; the lens is then the recording's own."""
    name = f"{side}_{stream}"
    if calib.get("format") == "teleop-scan-truth":
        c = calib["cameras"][side]
        c = c.get(stream) or {k: c[k] for k in ("K", "distortion", "size", "bias") if k in c}
        T, K, dist, size = c.get("T_base_cam", calib["cameras"][side].get(f"T_base_{stream}")), c["K"], c["distortion"], c.get("size")
        s, bias = {}, c.get("bias", (1.0, 0.0))
    else:
        s = calib["cameras"][side]["streams"][stream]
        T, K, dist, size = s["pose"]["T_base_cam"], s["K"], s["distortion"], (s["width"], s["height"])
        b = s.get("depth_bias") or {"s": 1.0, "a_m": 0.0}
        bias = (b["s"], b["a_m"])
    T = np.vstack([np.asarray(T, float).reshape(-1, 4)[:3], [0, 0, 0, 1]])
    dist = np.asarray(dist["coeffs"] if isinstance(dist, dict) else dist, float)
    K = np.asarray(K, float)
    K = np.array([[K[0], 0, K[2]], [0, K[1], K[3]], [0, 0, 1.0]]) if K.size == 4 else K.reshape(3, 3)
    try:
        own = lens(recording, side, stream)
    except (OSError, KeyError):
        own = None
    if own and (size is None or tuple(size) != own[0]):
        size, K, dist = own
    return Camera(name, tuple(size), K, dist, "base", T, tuple(bias))


# --------------------------------------------------------------------------------------------------------------- planes
def fit_plane(P):
    """(n, d) with P @ n = d, least squares."""
    c = P.mean(0)
    n = np.linalg.eigh((P - c).T @ (P - c))[1][:, 0]
    return n, float(n @ c)


def find_plane(P, N, weight, seed=0, tol=0.010, turn=0.95, tries=300):
    """The plane that holds the most surface among points with normals: (n, d, inliers), or None."""
    r = np.random.default_rng(seed)
    if len(P) < 200:
        return None
    k = r.choice(len(P), min(len(P), 6000), replace=False)
    p, m, w = P[k], N[k], weight[k]
    best, got = 0, None
    for i in r.choice(len(p), min(tries, len(p)), replace=False):
        s = w[(np.abs((p - p[i]) @ m[i]) < 2 * tol) & (m @ m[i] > turn)].sum()
        if s > best:
            best, got = s, (m[i], float(m[i] @ p[i]))
    n, d = got
    for t in (2 * tol, 1.5 * tol, tol, tol, tol):
        on = (np.abs(P @ n - d) < t) & (N @ n > turn)
        if on.sum() < 100:
            return None
        n2, d = fit_plane(P[on])
        n, d = (n2, d) if n2 @ n > 0 else (-n2, -d)
    return n, d, (np.abs(P @ n - d) < tol) & (N @ n > turn)


# --------------------------------------------------------------------------------------------------------------- a view
class View:
    """One fixed depth camera's recording. Millimetres in pictures, metres in space; points in the base frame."""

    def __init__(self, camera: Camera, frames, ir=None):
        self.camera, self.T = camera, camera.T_parent_cam
        self.frames, self.h, self.w = frames, *frames.shape[1:]
        r = camera.rays()
        self.lens_ok = np.isfinite(r[..., 0])
        self.rays = np.nan_to_num(r)
        self.dirs = self.rays @ self.T[:3, :3].T      # in base, per metre of depth
        self.C = self.T[:3, 3]
        self.ir_raw = None if ir is None else np.median(ir, 0).astype(np.float32)
        self._time()

    def part(self, which):
        """The same view from one half of its frames (0 or 1)."""
        n = len(self.frames) // 2
        v = View(self.camera, self.frames[:n] if which == 0 else self.frames[n:2 * n])
        v.ir_raw = self.ir_raw
        return v

    def _time(self):
        """What the frames say together: median, still (mean of the readings near it), spread, share of readings; the arm
        and disturbed frames left out."""
        F = self.frames
        n = len(F)
        seen = F > 0
        A = np.where(seen, F, np.nan).astype(np.float32)
        med = np.zeros((self.h, self.w), np.float32)
        with np.errstate(all="ignore"):
            import warnings
            warnings.simplefilter("ignore", RuntimeWarning)
            for i in range(0, self.h, 32):
                med[i:i + 32] = np.nanmedian(A[:, i:i + 32], 0)
        arm = seen & (F < np.nan_to_num(med) - ARM_MM)
        if arm.mean() > 1e-3:       # its rim and shadow too; never where only noise jumps
            big = np.stack([cv2.morphologyEx(a.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) for a in arm])
            arm = np.stack([cv2.dilate(a, np.ones((17, 17), np.uint8)) for a in big]) > 0
        # of what is left: spread, then frames that are unlike the others, then all again without them
        D = np.where(seen & ~arm, A - med, np.nan)
        solid = (seen | arm).mean(0) > 0.95
        solid &= (med < 1600)
        c = np.clip(D[:, solid], -ARM_MM, ARM_MM)
        with np.errstate(all="ignore"):
            sd = np.maximum(np.nanstd(c, 0), 0.5)
            rms = np.sqrt(np.nanmean(c ** 2, 1))
            wild = np.nanmean(np.abs(c) > 4 * sd, 1)
        gone = (~seen & ~arm)[:, solid].mean(1)
        self.frame_rms, self.frame_wild, self.frame_gone = rms, wild, gone
        self.disturbed = (rms > 1.15 * np.median(rms)) | (wild > np.median(wild) + 0.003) | (gone > np.median(gone) + 0.005)
        if self.disturbed.sum() > 0.3 * n:
            self.disturbed[:] = False           # then it is not a few frames that are unlike the others
        k = ~self.disturbed
        D, free = D[k], ~arm[k]
        with np.errstate(all="ignore"):
            sd = np.nanstd(D, 0)
            near = np.abs(D) <= np.maximum(4 * sd, 2)
            sd = np.nanstd(np.where(near, D, np.nan), 0)
            wild = np.abs(D) > np.maximum(4 * sd, 2)
            got = np.isfinite(D)
            self.wild = (wild.sum(0) / np.maximum(got.sum(0), 1)).astype(np.float32)
            self.still = np.nan_to_num(med + np.nanmean(np.where(near, D, np.nan), 0))
        self.count = free.sum(0)
        self.share = got.sum(0) / np.maximum(self.count, 1)
        on = (self.share >= 0.5) & (self.count >= 5) & self.lens_ok
        self.median, self.still, self.sd = np.where(on, np.nan_to_num(med), 0), np.where(on, self.still, 0), np.where(on, sd, np.nan)
        self.dev = D                            # frames (without disturbed ones) minus median, not a number where nothing or the arm
        self.valid = on

    # --- what the picture shows
    @cached_property
    def lit(self):
        """The part of the sensor the light reaches: the hull of the pixels that ever read."""
        m = cv2.morphologyEx((self.frames[::max(1, len(self.frames) // 60)] > 0).any(0).astype(np.uint8), cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        c = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
        out = np.zeros_like(m)
        if c:
            cv2.fillConvexPoly(out, cv2.convexHull(np.vstack(c)), 1)
        return (out > 0) & self.lens_ok

    @cached_property
    def _filled(self):
        """(still picture with every hole given its nearest reading, index of that reading's pixel)"""
        lab = cv2.distanceTransformWithLabels((~self.valid).astype(np.uint8), cv2.DIST_L2, 5, labelType=cv2.DIST_LABEL_PIXEL)[1]
        at = np.zeros(lab.max() + 1, int)
        at[lab[self.valid]] = np.flatnonzero(self.valid)
        return self.still.ravel()[at[lab]], at[lab]

    @cached_property
    def away(self):
        """Away from edges, in the light. A hole across which the surface jumps belongs to an edge, all of it."""
        z = self._filled[0]
        e = np.zeros(z.shape, bool)
        lim = np.maximum(STEP_MM, 0.01 * z)
        for a, ax in ((np.abs(np.diff(z, 2, axis=0)), 0), (np.abs(np.diff(z, 2, axis=1)), 1)):
            s = (slice(1, -1), slice(None)) if ax == 0 else (slice(None), slice(1, -1))
            e[s] |= a > lim[s]
        n, lab = cv2.connectedComponents((~self.valid & self.lit).astype(np.uint8))
        bad = np.unique(lab[e])
        hole = np.isin(lab, bad[bad > 0])
        near = cv2.distanceTransform((~(e | ~self.lit)).astype(np.uint8), cv2.DIST_L2, 5) <= STEP_PX
        return ~near & ~hole & self.lit

    @cached_property
    def P(self):
        return self.C + self.dirs * (self.still / 1000.0)[..., None]

    @cached_property
    def N(self):
        """Normals of the surface, towards the camera, from a window of 9 pixels; holes have their nearest reading's."""
        z = self._filled[0] / 1000.0
        P = cv2.blur((self.dirs * z[..., None]), (3, 3), borderType=cv2.BORDER_REPLICATE)
        k = 4
        Q = np.pad(P, ((k, k), (k, k), (0, 0)), mode="edge")
        du, dv = Q[k:-k, 2 * k:] - Q[k:-k, :-2 * k], Q[2 * k:, k:-k] - Q[:-2 * k, k:-k]
        N = np.cross(du, dv)
        N /= np.maximum(np.linalg.norm(N, axis=-1, keepdims=True), 1e-12)
        N[(N * self.dirs).sum(-1) > 0] *= -1
        return N.reshape(-1, 3)[self._filled[1]]

    def cos_to(self, N):
        return np.abs((self.dirs * N).sum(-1)) / np.linalg.norm(self.dirs, axis=-1)

    @cached_property
    def angle(self):
        """Degrees between ray and normal: a plane's where one was found; a hole's is that of the surface next to it."""
        c = self.cos_to(self.N)
        for _, m, n, _ in self.surfaces:
            c = np.where(m.ravel()[self._filled[1]], self.cos_to(n), c)
        return np.degrees(np.arccos(np.clip(c, 0, 1)))

    @cached_property
    def area(self):
        """Square metres of surface per pixel."""
        z, f = self._filled[0] / 1000.0, self.camera.K
        x, y = self.rays[..., 0], self.rays[..., 1]
        dx, dy = np.gradient(x, axis=1), np.gradient(y, axis=0)
        ray = np.sqrt(1 + x * x + y * y)
        return z * z * np.abs(dx * dy) / np.maximum(self.cos_to(self.N), 0.05) / ray

    @cached_property
    def table(self):
        """(n, d, mask): the largest level plane near the camera, n up."""
        z = self.still
        on = self.valid & self.away & (z < 2000) & (self.N[..., 2] > np.cos(np.radians(25)))
        on &= (self.P[..., 2] > -0.55) & (self.P[..., 2] < 0.15)
        got = find_plane(self.P[on], self.N[on], self.area[on])
        if got is None:
            raise ValueError(f"{self.camera.name}: no table found")
        n, d, _ = got
        m = self.valid & (np.abs(self.P @ n - d) < 0.012) & (self.N @ n > 0.94)
        k, lab, st, _ = cv2.connectedComponentsWithStats(cv2.morphologyEx(m.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)))
        keep = [i for i in range(1, k) if st[i, 4] > 300]
        return n, d, np.isin(lab, keep)

    @cached_property
    def surfaces(self):
        """[(name, mask, n, d)]: the table, and up to 5 other planes (walls, floor, boxes, doors) within 2.6 m."""
        n, d, m = self.table
        out = [("table", m, n, d)]
        left = self.valid & self.away & ~m & (self.still < 2600)
        for i in range(5):
            if left.sum() < 1500:
                break
            got = find_plane(self.P[left], self.N[left], self.area[left], seed=i + 1)
            if got is None:
                break
            k = np.zeros(m.shape, bool)
            k[left] = got[2]
            left &= ~k
            c, lab, st, _ = cv2.connectedComponentsWithStats(k.astype(np.uint8))
            k = np.isin(lab, [j for j in range(1, c) if st[j, 4] > 400])
            if k.sum() > 1000:
                out.append(("other", k, got[0], got[1]))
        return out

    @cached_property
    def ir(self):
        """Infrared brightness times range squared, against the same on the table: 1 = as bright as the table there."""
        if self.ir_raw is None:
            return None
        r = np.linalg.norm(self.dirs, axis=-1) * self._filled[0] / 1000.0
        b = self.ir_raw * r * r
        return b / np.median(b[self.table[2] & self.away])

    def table_z(self):
        """The measured table plane's depth in every pixel, mm; 0 where the ray does not meet it."""
        n, d, _ = self.table
        with np.errstate(all="ignore"):
            z = (d - self.C @ n) / (self.dirs @ n)
        return np.where((z > 0) & (z < 10) & self.lens_ok, 1000 * z, 0)

    def crop_rays(self, u0, v0, w, h, over):
        """Rays (base frame, per metre of depth) through a grid `over` times finer than the pixels, around their centres."""
        c = self.camera
        u = u0 - 0.5 + (np.arange(w * over) + 0.5) / over
        v = v0 - 0.5 + (np.arange(h * over) + 0.5) / over
        U, V = np.meshgrid(u, v)
        x, y = c.undistort((U - c.K[0, 2]) / c.K[0, 0], (V - c.K[1, 2]) / c.K[1, 1])
        return np.nan_to_num(np.stack([x, y, np.ones_like(x)], -1)) @ self.T[:3, :3].T


# -------------------------------------------------------------------------------------------------------- known shapes
class Shape:
    def __init__(self, name, V, F, solid=True, pm=0.0, size_pm=0.0):
        self.name, self.V, self.F, self.solid = name, np.asarray(V, float), np.asarray(F, int), solid
        self.pm, self.size_pm = pm, size_pm      # how well its place and its height are known, metres
        self.rests_on = None

    def tall(self, up):
        """Its height, metres, at right angles to its own top: a base a degree off the table's would add its tilt."""
        t = self.V[self.F]
        c = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
        a = np.linalg.norm(c, axis=1)
        top = c @ up > 0.99 * a
        n = c[top].sum(0) if a[top].sum() > 0.02 * a.sum() else np.asarray(up, float)
        return float(np.ptp(self.V @ (n / np.linalg.norm(n))))


class Shapes:
    """What is known to stand there: things (solid=True) and, for a made-up scene, the still surroundings."""

    def __init__(self, shapes, up=(0, 0, 1.0)):
        import open3d as o3d

        self.o3d, self.all = o3d, list(shapes)
        self.scene = o3d.t.geometry.RaycastingScene()
        for s in self.all:
            self.scene.add_triangles(o3d.core.Tensor(s.V.astype(np.float32)), o3d.core.Tensor(s.F.astype(np.uint32)))
        self.up = np.asarray(up, float)
        self._rests()

    def things(self):
        return [(i, s) for i, s in enumerate(self.all) if s.solid]

    def _rests(self):
        """Which thing each stands on: the one whose top is at its foot, under it; else the table."""
        T = [s for s in self.all if s.solid]
        for s in T:
            h = s.V @ self.up
            foot = s.V[h < h.min() + 0.004]
            best = None
            for o in T:
                if o is s:
                    continue
                top = (o.V @ self.up).max()
                lo, hi = o.V.min(0), o.V.max(0)
                over = (s.V[:, :2].min(0) < hi[:2]).all() and (s.V[:, :2].max(0) > lo[:2]).all()
                over &= bool(((foot[:, :2] > lo[:2]) & (foot[:, :2] < hi[:2])).all(1).any() or (foot[:, :2].mean(0) > lo[:2]).all() and (foot[:, :2].mean(0) < hi[:2]).all())
                gap = abs(top - h.min())
                if over and gap < 0.020 and top > (o.V @ self.up).min() + 0.005 and h.max() > top and (best is None or gap < best[0]):
                    best = (gap, o)
            s.rests_on = best[1] if best else None

    def height(self, s):
        """(metres its top is above the table, how well that is known): its own height and those of all under it."""
        h, v = 0.0, 0.0
        while s is not None:
            h, v, s = h + s.tall(self.up), v + s.size_pm ** 2, s.rests_on
        return h, np.sqrt(v)

    def cast(self, C, dirs):
        """(depth in mm, 0 none; shape's number, -1 none; normal towards the camera) for rays from C, per metre of depth."""
        r = np.concatenate([np.broadcast_to(C, dirs.shape), dirs], -1).astype(np.float32)
        hit = self.scene.cast_rays(self.o3d.core.Tensor(r))
        z = hit["t_hit"].numpy()
        g = hit["geometry_ids"].numpy().astype(np.int64)
        N = hit["primitive_normals"].numpy().astype(float)
        N[(N * dirs).sum(-1) > 0] *= -1
        ok = np.isfinite(z)
        return np.where(ok, 1000.0 * z, 0), np.where(ok, g, -1), N


def colour_poses(calib):
    return [np.vstack([np.asarray(calib["cameras"][s]["streams"]["color"]["pose"]["T_base_cam"], float)[:3], [0, 0, 0, 1]]) for s in ("left", "right")]


def reference_shapes(folder, scene, calib, placed_with=None):
    """The measured models of real objects, at their places in a scene. Those were found with one calibration; when the
    cameras are now said to stand elsewhere, the objects are carried along."""
    recon_path()
    from teleop_recon.meshcheck import load_references

    refs, used = load_references(folder, scene)
    if not refs:
        raise ValueError(f"no reference objects for scene {scene} in {folder}")
    placed_with, moves = placed_with or used, {}
    if os.path.exists(placed_with):
        old, new = colour_poses(json.load(open(placed_with))), colour_poses(calib)
        moves = {s: b @ inv(a) for s, a, b in zip(("left", "right"), old, new)}
    out = []
    for r in refs:
        e = next((e for e in r.d["scenes"][scene] if e["calib"] == used), r.d["scenes"][scene][0])
        # an object goes with the cameras whose pictures placed it; one placed half way between two stays half way
        M = np.mean([m for s, m in moves.items() if s in e.get("px", moves)] or [np.eye(4)], 0)
        U, _, W = np.linalg.svd(M[:3, :3])
        c = r.V.mean(0) / 1000.0
        V = (r.V / 1000.0 - c) @ (U @ W).T + M[:3, :3] @ c + M[:3, 3]
        up = np.abs(r.T[:3, :3].T @ [0, 0, 1.0])                 # which of its own sizes stands upright
        pm = r.d.get("pm_mm", {})
        p = pm.get("thickness", pm.get("height", 1.5)) if up[2] > 0.7 or "standing_height" not in pm else pm["standing_height"]
        out.append(Shape(r.name, V, r.F, pm=e.get("pm_mm", 3.0) / 1000.0, size_pm=p / 1000.0))
    return Shapes(out)


def truth_shapes(folder):
    """A made-up recording's truth/: objects and surroundings, exact."""
    out = []
    for kind in ("objects", "static"):
        for f in sorted(glob.glob(os.path.join(folder, kind, "*.npz"))):
            m = np.load(f)
            out.append(Shape(os.path.basename(f)[:-4], m["V"], m["F"], solid=kind == "objects"))
    return Shapes(out)


# ------------------------------------------------------------------------------------------------------------- measure
def measure(recording, calib, shapes=None, halves=True, sides=("left", "right"), places=True):
    """The table of one recording. places=False: the calibration does not say where the cameras stood that day."""
    views = {}
    for s in sides:
        frames = read_pictures(os.path.join(recording, s, "depth"))
        if frames is not None:
            views[s] = View(read_camera(calib, recording, s), frames, read_pictures(os.path.join(recording, s, "ir")))
    if not views:
        raise ValueError(f"no depth pictures in {recording}")
    v = next(iter(views.values()))
    out = {"format": "teleop-scan-ruler", "version": 1, "recording": os.path.basename(os.path.normpath(recording)),
           "size": [v.w, v.h], "frames": {s: len(x.frames) for s, x in views.items()}, "figures": figures(views, shapes, places)}
    if halves:
        out["halves"] = [figures({s: x.part(i) for s, x in views.items()}, shapes, places) for i in (0, 1)]
    return out, views


def figures(views, shapes, places=True):
    out = {}
    for m in MODULES:
        for side, f in importlib.import_module(m).measure(views, shapes, places).items():
            out.setdefault(side, Figures()).update(f)
    return out


# ------------------------------------------------------------------------------------------------------------- compare
def good(f):
    return f is not None and f["n"] >= f["few"]


def yardstick(tables):
    """How much real recordings differ, per picture size and figure: median |difference| between the two cameras of one
    recording, between two recordings of one camera on one day, between two days, and between the two halves of one recording."""
    out = {}
    for size in sorted({"x".join(map(str, t["size"])) for t in tables}):
        T = [t for t in tables if "x".join(map(str, t["size"])) == size]
        names = sorted({k for t in T for f in t["figures"].values() for k in f})
        o = out[size] = {}
        for k in names:
            get = lambda t, s, g="figures": (t[g] if g == "figures" else t["halves"][g]).get(s, {}).get(k)
            cams, days, halves, evening = [], [], [], []
            for i, t in enumerate(T):
                a, b = get(t, "left"), get(t, "right")
                if good(a) and good(b):
                    cams.append(abs(a["v"] - b["v"]))
                for s in t["figures"]:
                    if t.get("halves"):
                        a, b = get(t, s, 0), get(t, s, 1)
                        if good(a) and good(b):
                            halves.append(abs(a["v"] - b["v"]))
                    for u in T[i + 1:]:
                        a, b = get(t, s), get(u, s)
                        if good(a) and good(b):
                            (days if u["recording"][:8] != t["recording"][:8] else evening).append(abs(a["v"] - b["v"]))
            e = {n: round(float(np.median(x)), 3) for n, x in (("cameras", cams), ("evening", evening), ("days", days), ("halves", halves)) if x}
            if not e:
                continue
            e.update(pairs=[len(cams), len(days), len(halves)], unit=next(f[k]["unit"] for t in T for f in t["figures"].values() if k in f))
            most = max(e.get("cameras", 0), e.get("days", 0), e.get("evening", 0))
            e["weak"] = bool("halves" in e and ("cameras" in e or "days" in e or "evening" in e) and e["halves"] > 0.5 * most)
            o[k] = e
    return out


def compare(a, b, yard=None, limits=None, sides=None):
    """[(side, figure, a, b, difference, yardstick, limit, verdict)] for every figure of either table, a being the real one.
    A limit is the largest of {"abs": x, "rel": share of a, "yardsticks": how often what two real recordings differ}, plus how
    surely the truth is known with "pm"; it goes by the figure's full name or by what stands before its "|"."""
    size = "x".join(map(str, a["size"]))
    yard = (yard or {}).get(size, {})
    rows = []
    for s in sides or [s for s in ("left", "right", "pair", "arm") if s in a["figures"] or s in b["figures"]]:
        sa, sb = s.split(":") if ":" in s else (s, s)
        A, B = a["figures"].get(sa, {}), b["figures"].get(sb, {})
        for k in list(A) + [k for k in B if k not in A]:
            f, g = A.get(k), B.get(k)
            y = yard.get(k, {})
            y = max((y[n] for n in ("cameras", "days", "evening") if n in y), default=None)
            l = (limits or {}).get(k, (limits or {}).get(k.split("|")[0]))
            va, vb = f and f["v"], g and g["v"]
            lim = [l[n] * x for n, x in (("abs", 1), ("rel", va and abs(va)), ("yardsticks", y)) if l and n in l and x is not None]
            lim = max(lim) + (f or {}).get("pm", 0) * l.get("pm", False) if lim else None
            if not (good(f) and good(g)):
                rows.append((s, k, va, vb, None, y, lim, "too few"))
                continue
            d = vb - va
            rows.append((s, k, va, vb, round(d, 3), y, lim, "" if lim is None else "pass" if abs(d) <= lim else "MISS"))
    return rows


def show(rows, everything=True):
    f = lambda x: "-" if x is None else f"{x:.3g}" if abs(x) < 100 else f"{x:.0f}"
    print(f"{'camera':8}{'figure':52}{'a':>9}{'b':>9}{'b - a':>9}{'yardst.':>9}{'limit':>9}  ")
    for s, k, *v, verdict in rows:
        if everything or verdict != "too few":
            print(f"{s:8}{k:52}" + "".join(f"{f(x):>9}" for x in v) + "  " + verdict)
