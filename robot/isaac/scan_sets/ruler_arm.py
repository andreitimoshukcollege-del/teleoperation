"""The ruler's half for a depth camera that rides on the arm (Orbbec DaBai DCW: structured light, a projector between
two infrared cameras).

Nothing here asks where the arm was. A recording is cut into *stands*: runs of frames in which the camera does not move (the
reading changes by no more than QUIET_MM from frame to frame, median over the picture). Every stand is a View of its own with
the camera at the origin; its "table" is the largest plane near the camera, level or not. The figures of the stands are joined,
each with the weight of its pixels. What hangs in front of the camera in every picture (its own gripper and that one's shadow)
is left out.

The projector and the second camera stand to the right of the camera whose picture the depth is, so a near thing throws two
shadows on what is behind it, both to its left: one half as far away as the other, the further one BASE_M * f * (1/near - 1/far)
pixels away. A thin thing (a finger, a cable) leaves three separate holes, a wide thing one of the further shadow's width. A
smooth surface seen head on leaves two holes, where it mirrors the projector into either camera. The fingers of a gripper in
the picture show it: over a table at changing distance their shadows move as something 18-21 mm and 43 mm to the right throws
them. Edges are therefore told apart by the side of the near thing they are on, as the picture shows it.
"""

from __future__ import annotations

import csv
import glob
import json
import os
from concurrent.futures import ThreadPoolExecutor

import cv2
import numpy as np
from scipy.spatial import cKDTree

from . import ruler_femto as rf
from .rig import Camera
from .ruler import Figures, View, find_plane, lens

DIST = (0.2, 0.3, 0.4, 0.5, 0.7, 1.0, 1.5)
STEPS = (10, 40, 100, 300)
SIDES = ("left", "right", "upper", "lower")
BASE_M = 0.0415           # from the first infrared camera to the second; the projector is half way
QUIET_MM, SLOW_MM = 1.0, 10.0      # change from frame to frame: standing; moving slowly
LEAST, MOST = 8, 40       # frames of a stand
SAME_MM = 4.0             # a stand whose readings differ less from an earlier one's is the same place again
MARGIN = 24               # px at the left and right rim, which the projector does not reach at every distance
GAP = 64                  # px: the widest hole looked across
GREY = (0, 30, 60, 100, 150, 200, 256)
FROM_EDGE = (0, 2, 4, 8, 12, 20, 40)


# ------------------------------------------------------------------------------------------------------------- reading
def index(folder, stream):
    """(times in s, files) of a stream, by the clock the recorder gave it."""
    p = os.path.join(folder, f"index_{stream}.csv")
    if not os.path.exists(p):
        return None
    rows = [r for r in csv.DictReader(open(p, encoding="utf-8")) if r.get("file")]
    return np.array([int(r["system_ts_us"]) for r in rows]) / 1e6, [os.path.join(folder, r["file"]) for r in rows]


def read(folder):
    t, files = index(folder, "depth") or (None, sorted(glob.glob(os.path.join(folder, "depth", "*.png"))))
    with ThreadPoolExecutor(8) as pool:
        return t, np.stack(list(pool.map(lambda f: cv2.imread(f, cv2.IMREAD_UNCHANGED), files)))


def cameras(calib, folder=None):
    """(depth camera at the origin, colour camera or None, T_color_depth) from a calibration or a truth.json. What the
    calibration lacks (it may know the colour stream alone, or a smaller one) is the recording's own."""
    def own(stream):
        try:
            return lens(os.path.dirname(os.path.abspath(folder)), os.path.basename(os.path.abspath(folder)), stream)
        except (TypeError, OSError, KeyError):
            return None

    c = calib["cameras"]["wrist"]
    if calib.get("format") == "teleop-scan-truth":
        d, k = c["depth"], c.get("color")
        size, K, dist, bias = d["size"], np.array(d["K"], float), d["distortion"], d.get("depth_bias", (1.0, 0.0))
        T = np.linalg.inv(np.array(k["T_link"], float)) @ np.array(d["T_link"], float) if k else None
        ck = k and (k["size"], np.array(k["K"], float), k["distortion"])
    else:
        d, k = c["streams"].get("depth"), c["streams"].get("color")
        four = lambda K: np.array([[K[0], 0, K[2]], [0, K[1], K[3]], [0, 0, 1.0]])
        size, K, dist = ((d["width"], d["height"]), four(d["K"]), d["distortion"]["coeffs"]) if d else own("depth")
        b = (d or {}).get("depth_bias") or {"s": 1.0, "a_m": 0.0}
        bias = (b["s"], b["a_m"])
        T = np.array(c["T_color_depth"], float) if "T_color_depth" in c else None
        ck = k and ((k["width"], k["height"]), four(k["K"]), k["distortion"]["coeffs"])
        o = own("color")
        ck = o if o and (not ck or o[0][0] > ck[0][0]) else ck
    eye = np.eye(4)
    if T is not None and T.shape == (3, 4):
        T = np.vstack([T, [0, 0, 0, 1]])
    depth = Camera("arm_depth", tuple(size), K, np.array(dist, float), "itself", eye, tuple(bias))
    colour = Camera("arm_color", tuple(ck[0]), ck[1], np.array(ck[2], float), "itself", eye, (1.0, 0.0)) if ck and T is not None else None
    return depth, colour, T


# -------------------------------------------------------------------------------------------------------------- stands
def changes(frames):
    """Median |change| of the readings up to 1.5 m from each frame to the next, mm; infinite where too little is seen."""
    z = frames[:, ::4, ::4].astype(np.float32)
    ok = (z > 0) & (z < 1500)
    return np.array([np.median(np.abs(a - b)[m]) if m.mean() > 0.2 else np.inf for a, b, m in zip(z[1:], z, ok[1:] & ok[:-1])])


def stands(frames, step=None):
    """[(first, last + 1)]: where the camera stands, each place once."""
    step = changes(frames) if step is None else step
    q = np.r_[False, step <= QUIET_MM, False]
    a = np.flatnonzero(q[1:] & ~q[:-1])
    b = np.flatnonzero(~q[1:] & q[:-1]) + 1
    out, seen = [], []
    for i, j in zip(a, b):
        i, j = i + 1, j - 1                        # the first and last may still be settling
        if j - i < LEAST:
            continue
        j = min(j, i + MOST)
        third = max(2, (j - i) // 3)
        z = lambda x: np.median(frames[x, ::4, ::4], 0).astype(np.float32)
        m, p, r = z(slice(i, j)), z(slice(i, i + third)), z(slice(j - third, j))
        ok = (p > 0) & (r > 0)
        if not ok.any() or np.median(np.abs(p - r)[ok]) > QUIET_MM:
            continue                               # creeps
        if any(np.percentile(np.abs(m - x)[(m > 0) & (x > 0)], 75) < SAME_MM for x in seen if ((m > 0) & (x > 0)).any()):
            continue
        seen.append(m)
        out.append((i, j))
    return out


def in_front(frames):
    """Pixels that something carried along hides, with its shadow: large, at the picture's upper or lower rim, unread in most
    pictures."""
    k, last = [], None                             # one picture of each place, or a long stay shows the room as carried along
    for z in frames[:: max(1, len(frames) // 300)]:
        near = (z[::4, ::4] > 0) & (z[::4, ::4] < 1500)
        if near.mean() < 0.2:
            continue
        x = z[::4, ::4].astype(np.float32)
        if last is not None and (both := near & (last > 0)).any() and np.median(np.abs(x - last)[both]) < 5:
            continue
        k.append(z)
        last = x
    if len(k) < 5:
        return np.zeros(frames.shape[1:], bool)
    k = np.stack(k)
    m = cv2.morphologyEx(((k == 0).mean(0) > 0.25).astype(np.uint8), cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    n, lab, st, _ = cv2.connectedComponentsWithStats(m)
    keep = [i for i in range(1, n) if st[i, 4] > 0.01 * m.size and (st[i, 1] == 0 or st[i, 1] + st[i, 3] == m.shape[0]) and st[i, 3] < 0.9 * m.shape[0]]
    return cv2.dilate(np.isin(lab, keep).astype(np.uint8), np.ones((13, 13), np.uint8)) > 0


class Stand(View):
    """The camera at one place. `grey` is the colour picture's brightness where each depth pixel looks, `picture` the colour
    picture itself."""

    def __init__(self, camera, frames, own=None, picture=None, colour=None, T=None):
        self.own = np.zeros(frames.shape[1:], bool) if own is None else own
        self.picture, self.colour, self.T_color = picture, colour, T
        super().__init__(camera, frames)
        self.sd = self.sd * np.sqrt(len(frames) / max(len(frames) - 1, 1))      # few frames
        m = np.zeros(self.valid.shape, np.uint8)
        m[~self.valid] = 1
        m[self.own] = 0
        n, lab = cv2.connectedComponents(m)
        touch = np.unique(lab[cv2.dilate(self.own.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0])
        close = cv2.dilate(self.own.astype(np.uint8), np.ones((61, 61), np.uint8)) > 0
        self.lit = self.lit & ~self.own & ~(close & np.isin(lab, touch[touch > 0]))       # what is left of the gripper's shadow
        self.lit[:, :MARGIN] = self.lit[:, -MARGIN:] = False

    @property
    def table(self):
        if not hasattr(self, "_table"):
            on = self.valid & self.away & (self.still < 800)
            got = find_plane(self.P[on], self.N[on], self.area[on])
            if got is None:
                raise ValueError("no plane near the camera")
            n, d, _ = got
            m = self.valid & (np.abs(self.P @ n - d) < 0.012) & (self.N @ n > 0.94)
            k, lab, st, _ = cv2.connectedComponentsWithStats(cv2.morphologyEx(m.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)))
            self._table = n, d, np.isin(lab, [i for i in range(1, k) if st[i, 4] > 300])
        return self._table

    def to_colour(self, r, c, z_mm):
        """Where the point a depth pixel sees at z_mm is in the colour picture."""
        P = self.rays[r, c] * (np.asarray(z_mm) / 1000.0)[..., None]
        return self.colour.project(P @ self.T_color[:3, :3].T + self.T_color[:3, 3])

    @property
    def grey(self):
        if self.picture is None:
            return None
        if not hasattr(self, "_grey"):
            r, c = np.indices(self.valid.shape)
            uv = self.to_colour(r, c, self._filled[0]).astype(np.float32)
            g = cv2.blur(cv2.cvtColor(self.picture, cv2.COLOR_BGR2GRAY).astype(np.float32), (3, 3))
            self._grey = cv2.remap(g, uv[..., 0], uv[..., 1], cv2.INTER_LINEAR, borderValue=-1)
        return self._grey


# ------------------------------------------------------------------------------------------------------------- measure
def measure(folder, calib, halves=True, singles=10):
    """The table of one recording (its folder with depth/ and, for some figures, color/), and its stands."""
    camera, colour, T = cameras(calib, folder)
    t, frames = read(folder)
    step = changes(frames)
    own = in_front(frames)
    got = index(folder, "color") if colour is not None else None
    views = []
    for a, b in stands(frames, step):
        pic = None
        if got and t is not None:
            pic = cv2.imread(got[1][int(np.argmin(np.abs(got[0] - t[(a + b) // 2])))])
            if pic is not None and pic.shape[1] != colour.size[0]:
                pic = cv2.resize(pic, colour.size, interpolation=cv2.INTER_AREA)
        v = Stand(camera, frames[a:b], own, pic, colour, T)
        try:
            v.table
        except ValueError:
            continue
        v.first = a
        views.append(v)
    whole = Figures()
    sizes(frames, whole)
    whole.put("frames|standing %", 100 * np.mean(step <= QUIET_MM), len(step), "%", 1)
    whole.put("frames|places where it stands", len(views), len(frames), "", 1)
    single(camera, frames, step, own, whole, singles)
    each = [of_stand(v) for v in views]
    out = {"format": "teleop-scan-ruler", "version": 1, "recording": os.path.basename(os.path.dirname(os.path.abspath(folder))),
           "size": list(camera.size), "frames": {"arm": len(frames)}, "figures": {"arm": Figures({**whole, **joined(each, views)})}}
    if halves:
        out["halves"] = [{"arm": joined(each[i::2], views[i::2])} for i in (0, 1)]
    return out, views


def of_stand(v):
    """(figures to be joined by their pixels, edges to be joined before they are counted)"""
    f = Figures()
    rf.noise(v, f, DIST)
    rf.uneven(v, f, DIST)
    rf.missing(v, f, DIST)
    mirror(v, f)
    by_grey(v, f)
    slant(v, f)
    for k in [k for k in f if k.startswith(("disturbed", "lit part", "noise|readings"))]:
        del f[k]
    e = crossings(np.where(v.lit, v.median, 0), ~v.lit, v.camera.K[0, 0])
    e["grown"] = outline(v, e)
    round_edges(v, e, f)
    return f, e


def joined(each, views):
    f = Figures()
    if not each:
        return f
    for k in sorted({k for x, _ in each for k in x}):
        g = [x[k] for x, _ in each if k in x]
        n = np.array([x["n"] for x in g], float)
        f.put(k, np.average([x["v"] for x in g], weights=n), n.sum(), g[0]["unit"], g[0]["few"])
    edges({k: np.concatenate([e[k] for _, e in each]) for k in each[0][1]}, f)
    held(views, f)
    return f


def sizes(frames, f):
    """The step from one value to the next that occurs, by distance: how coarse the sensor counts."""
    c = np.bincount(frames[::3].ravel(), minlength=5001)[:5001].astype(float)
    c[0] = 0
    for a, b in zip(DIST[:-1] + (1.5, 2.0, 3.0), DIST[1:] + (2.0, 3.0, 4.0)):
        k = c[int(1000 * a):int(1000 * b)]
        if k.sum() > 2e4:
            around = cv2.blur(k[:, None], (1, 61))[:, 0]
            f.put(f"step of the values|{a:g}-{b:g} m", (there := around > 0.05 * around.max()).sum() / max((k > 0.2 * around)[there].sum(), 1), k.sum(), "mm")


def single(camera, frames, step, own, f, many):
    """What one picture shows, standing and moving slowly: what the scan gets, which never sees a place 20 times."""
    for name, q in (("standing", step <= QUIET_MM), ("moving slowly", (step > QUIET_MM) & (step <= SLOW_MM))):
        at = np.flatnonzero(q) + 1
        got = []
        for i in at[np.unique(np.linspace(0, len(at) - 1, many).astype(int))] if len(at) else ():
            v, g = Stand(camera, np.repeat(frames[i:i + 1], 5, 0), own), Figures()
            try:
                rf.uneven(v, g, DIST)
            except ValueError:
                continue
            rf.missing(v, g, DIST)
            got.append(g)
        for k, new in (("uneven|table, 30 mm patches", "uneven, 30 mm patches"), ("missing|away from edges, to 2.5 m %", "missing away from edges %")):
            g = [x[k] for x in got if k in x]
            if g:
                f.put(f"one picture|{new}, {name}", np.median([x["v"] for x in g]), sum(x["n"] for x in g), g[0]["unit"])


# ------------------------------------------------------------------------------------------- where readings are missing
def mirror(v, f):
    """Missing by the angle between the surface and the one that would mirror the projector into either infrared camera."""
    P = v.dirs * (v._filled[0] / 1000.0)[..., None]
    N = v.N.copy()
    for _, m, n, _ in v.surfaces:
        N = np.where(m.ravel()[v._filled[1]][..., None], n, N)
    unit = lambda a: a / np.maximum(np.linalg.norm(a, axis=-1, keepdims=True), 1e-9)
    to = lambda x: unit(np.array([x, 0, 0]) - P)
    a = np.minimum(*(np.degrees(np.arccos(np.clip((unit(to(BASE_M / 2) + to(x)) * N).sum(-1), -1, 1))) for x in (0.0, BASE_M)))
    m = v.lit & v.away & (v._filled[0] < 1500)
    for n, b in rf.bins((0, 2, 4, 6, 10, 15, 25, 40), a, unit=" deg"):
        q = m & b
        f.put(f"missing|off the mirror direction by {n} %", 100 * (1 - v.share[q]).mean() if q.any() else None, q.sum(), "%")


def by_grey(v, f):
    """By the colour picture's brightness (of 255): missing; and on one plane, how much further the brighter parts read."""
    g = v.grey
    if g is None:
        return
    m = v.lit & v.away & (v._filled[0] < 1500) & (g >= 0)
    for n, b in rf.bins(GREY, g):
        q = m & b
        f.put(f"missing|colour picture {n} %", 100 * (1 - v.share[q]).mean() if q.any() else None, q.sum(), "%")
    n, d, t = v.table
    k = t & v.away & (g > 5)
    sel, p, r, num = rf.patches(v.P[k], v.area[k], n, 0.03)
    if num:
        L = np.log2(g[k][sel])
        c = np.bincount(p)
        L = L - (np.bincount(p, L) / c)[p]
        q = (np.sqrt(np.bincount(p, L * L, num) / c) > 0.35)[p]
        if q.sum() > 50:
            f.put("wrong distance|per factor 2 in the colour picture, one plane", -(r[q] * L[q]).sum() / (L[q] ** 2).sum(), q.sum(), "mm")


def slant(v, f):
    """The table's plane against itself over the whole picture: how the reading bends towards the picture's rim. + = too far."""
    n, d, t = v.table
    k = t & v.away
    e = -1000 * (v.P[k] @ n - d)
    r = np.hypot(v.rays[..., 0], v.rays[..., 1])[k]
    for b, q in rf.bins((0, 0.2, 0.4, 0.6, 0.8, 1.1), r):
        f.put(f"bent plane|{b} from the picture's middle", e[q].mean() if q.any() else None, q.sum(), "mm")


# --------------------------------------------------------------------------------------------------------------- edges
def crossings(z, closed, f_px):
    """The ways from one steady surface to another nearer or further one along rows and columns (as ruler_femto.transitions),
    with the side of the near thing they are on: a dict of arrays. `closed`: pixels no way may lead over."""
    out = []
    for across in (True, False):
        img, shut = (z.astype(np.float64), closed) if across else (z.T.astype(np.float64), closed.T)
        v = img > 0
        w = img.shape[1]
        tol = np.maximum(4.0, 0.012 * img[:, 1:-1])
        st = np.zeros_like(v)
        st[:, 1:-1] = v[:, 1:-1] & v[:, :-2] & v[:, 2:] & (np.abs(img[:, 1:-1] - img[:, :-2]) <= tol) & (np.abs(img[:, 1:-1] - img[:, 2:]) <= tol)
        r, c = np.nonzero(st)
        same = (r[1:] == r[:-1]) & (c[1:] - c[:-1] <= GAP) & (c[1:] - c[:-1] > 1)
        r, p, q = r[:-1][same], c[:-1][same], c[1:][same]
        a, b, g = img[r, p], img[r, q], q - p
        back, on = np.maximum(p - 4, 0), np.minimum(q + 4, w - 1)
        # both surfaces must go on for a few pixels, and their slopes are taken into account
        whole = (img[r, back] > 0) & (img[r, on] > 0)
        sa, sb = (a - img[r, back]) / np.maximum(p - back, 1), (img[r, on] - b) / np.maximum(on - q, 1)
        lim = 0.012 * np.minimum(a, b)
        whole &= (np.abs(sa) < lim) & (np.abs(sb) < lim)
        jump = (b - sb * g / 2) - (a + sa * g / 2)
        count = np.cumsum(shut, 1)
        whole &= count[r, q] == count[r, p]
        keep = whole & (np.abs(jump) > STEPS[0]) & (np.abs(b - a) > STEPS[0]) & (np.sign(jump) == np.sign(b - a)) & (np.minimum(a, b) < 1000)
        r, p, q, a, b, g, jump = (x[keep] for x in (r, p, q, a, b, g, jump))
        lo, hi = np.minimum(a, b), np.maximum(a, b)
        margin = np.minimum(10, 0.25 * (hi - lo))
        none, fly = np.zeros(len(r)), np.zeros(len(r))
        for k in range(1, GAP):
            i = np.flatnonzero(k < g)
            x = img[r[i], p[i] + k]
            none[i] += x == 0
            fly[i] += (x > lo[i] + margin[i]) & (x < hi[i] - margin[i])
        # the last pixels on both sides that still read as their surface: steady ones have two such neighbours
        sign, i, j = np.sign(b - a), p.copy(), q.copy()
        for _ in range(6):
            x = img[r, np.minimum(i + 1, w - 1)]
            i += (i + 1 < q) & (x > 0) & (sign * (x - a) < margin)
            x = img[r, np.maximum(j - 1, 0)]
            j -= (j - 1 > i) & (x > 0) & (sign * (b - x) < margin)
        p, q = i, j
        first = b > a                      # the near thing is on the left or above: this is its right or lower side
        side = np.where(first, 1, 0) if across else np.where(first, 3, 2)
        near, far = np.where(first, p, q), np.where(first, q, p)
        rc = (lambda k: np.stack([r, k], 1)) if across else (lambda k: np.stack([k, r], 1))
        out.append(dict(side=side, jump=np.abs(jump), gap=q - p - 1.0, none=none, fly=fly, near=rc(near), far=rc(far), near_mm=lo, far_mm=hi,
                        shadow=BASE_M * f_px * 1000 * (1 / lo - 1 / hi)))
    return {k: np.concatenate([o[k] for o in out]) for k in out[0]}


def edges(e, f):
    for i, s in enumerate(SIDES):
        on = e["side"] == i
        for n, b in rf.bins(STEPS, e["jump"], unit=" mm"):
            q = on & b
            if not q.any():
                continue
            for what in ("gap", "none", "fly"):
                name = {"gap": "hole", "none": "of it missing", "fly": "in between"}[what]
                f.put(f"edge|{name} at {s} sides, {n}", e[what][q].mean(), q.sum(), "px", 100)
            if i < 2:
                f.put(f"edge|shadow foreseen at {s} sides, {n}", e["shadow"][q].mean(), q.sum(), "px", 100)
        if i < 2 and on.sum() > 100 and np.std(e["shadow"][on]) > 1:
            x, y = e["shadow"][on], e["none"][on]
            k = np.ones(len(x), bool)
            for _ in range(4):             # without the ways that lead over something else
                m = np.polyfit(x[k], y[k], 1)
                res = np.abs(y - np.polyval(m, x))
                k = res < max(3 * np.median(res[k]), 2)
            f.put(f"shadow|hole per px foreseen, {s} sides", m[0], k.sum(), "px/px", 100)
            f.put(f"shadow|hole beside it, {s} sides", m[1], k.sum(), "px", 100)
    g = {}
    for i, s in enumerate(SIDES):
        q = (e["side"] == i) & np.isfinite(e["grown"])
        if q.any():
            g[s] = np.median(e["grown"][q]), q.sum()
            f.put(f"outline|{s} sides grow by", *g[s], "px", 100)
    for a, b, way in (("left", "right", "to the right"), ("upper", "lower", "down")):
        if a in g and b in g:
            n = min(g[a][1], g[b][1])
            f.put(f"outline|grows by, {a} and {b} sides", (g[a][0] + g[b][0]) / 2, n, "px", 100)
            f.put(f"outline|moved {way}", (g[b][0] - g[a][0]) / 2, n, "px", 100)


def outline(v, e, reach=10):
    """Per crossing: pixels by which the near side is read beyond its outline in the colour picture (the strongest change of
    brightness there), not a number where the picture shows none that stands out."""
    out = np.full(len(e["side"]), np.nan)
    if v.picture is None or not len(out):
        return out
    g = cv2.GaussianBlur(cv2.cvtColor(v.picture, cv2.COLOR_BGR2GRAY).astype(np.float32), (0, 0), 1.0)
    outward = np.array([[0, -1], [0, 1], [-1, 0], [1, 0]])[e["side"]]
    t = np.arange(-reach - 0.5, reach + 1, 0.5)
    at = e["near"][:, None] + 0.5 * outward[:, None] + t[None, :, None] * outward[:, None]     # t = 0: the near side's rim
    K = v.camera.K
    x, y = v.camera.undistort((at[..., 1] - K[0, 2]) / K[0, 0], (at[..., 0] - K[1, 2]) / K[1, 1])
    P = np.stack([x, y, np.ones_like(x)], -1) * (e["near_mm"] / 1000.0)[:, None, None]
    uv = v.colour.project(P.reshape(-1, 3) @ v.T_color[:3, :3].T + v.T_color[:3, 3]).reshape(P.shape[:2] + (2,)).astype(np.float32)
    s = np.concatenate([cv2.remap(g, a[..., 0], a[..., 1], cv2.INTER_LINEAR, borderValue=np.nan) for a in np.array_split(uv, len(uv) // 30000 + 1)])
    d = np.abs(s[:, 2:] - s[:, :-2])          # per depth pixel
    ts = t[1:-1]
    ok = np.isfinite(d).all(1) & (e["jump"] > 15)
    d = np.nan_to_num(d)
    k = d.argmax(1)
    peak = d.max(1)
    other = np.where(np.abs(ts[None] - ts[k][:, None]) > 2.5, d, 0).max(1)
    ok &= (peak > 12) & (peak > 1.6 * other) & (np.abs(ts[k]) < reach - 1)
    out[ok] = -ts[k][ok]
    return out


def round_edges(v, e, f):
    """How a plane's reading bends towards its own rim, and that of the plane behind towards where it comes out from behind a
    near thing; against its middle, mm along its normal, + = too far."""
    if not len(e["side"]):
        return
    for name, m, n, d in v.surfaces:
        m = m & v.lit
        for what, rc in (("near", e["near"]), ("far", e["far"])):
            on = m[rc[:, 0], rc[:, 1]] | cv2.dilate(m.astype(np.uint8), np.ones((5, 5), np.uint8))[rc[:, 0], rc[:, 1]].astype(bool)
            on &= np.abs(v.P[rc[:, 0], rc[:, 1]] @ n - d) < 0.012
            if on.sum() < 30:
                continue
            # everything of this plane's readings, the rim too, that is not another surface
            q = v.valid & v.lit & (np.abs(v.P @ n - d) < 0.010)
            q &= cv2.dilate(m.astype(np.uint8), np.ones((15, 15), np.uint8)) > 0
            res = -1000 * (v.P[q] @ n - d)
            dist = 1000 * cKDTree(v.P[rc[on][:, 0], rc[on][:, 1]]).query(v.P[q], distance_upper_bound=0.08)[0]
            ring = (dist > 25) & (dist < 60)
            if ring.sum() < 200:
                continue
            # against the same plane further in, tilt and all
            Q = v.P[q]
            A = np.c_[np.ones(ring.sum()), (Q[ring] - Q[ring].mean(0))[:, :2]]
            c = np.linalg.lstsq(A, res[ring], rcond=None)[0]
            res = res - np.c_[np.ones(len(Q)), (Q - Q[ring].mean(0))[:, :2]] @ c
            for b, t in rf.bins(FROM_EDGE[:-1], dist):
                if t.any():
                    f.put(f"near an edge|{'the near side' if what == 'near' else 'what is behind'}, {b} mm from it", np.median(res[t]), t.sum(), "mm")


# ------------------------------------------------------------------------------------- fixed to pixels or to the surface
def residual(v):
    """The table against planes of 100 mm, mm, smoothed over 5 pixels; not a number elsewhere."""
    if not hasattr(v, "_res"):
        n, d, t = v.table
        k = t & v.away
        sel, p, r, num = rf.patches(v.P[k], v.area[k], n, 0.10)
        a, w = np.zeros(v.valid.shape, np.float32), np.zeros(v.valid.shape, np.float32)
        if num:
            at = tuple(x[sel] for x in np.nonzero(k))
            a[at], w[at] = np.clip(r, -8, 8), 1
        a, w = cv2.blur(a, (5, 5)), cv2.blur(w, (5, 5))
        v._res = np.where(w > 0.6, a / np.maximum(w, 1e-3), np.nan)
    return v._res


def alike(a, b):
    k = np.isfinite(a) & np.isfinite(b)
    if k.sum() < 5000:
        return None
    a, b = a[k] - a[k].mean(), b[k] - b[k].mean()
    return (a * b).sum() / np.sqrt((a * a).sum() * (b * b).sum()), int(k.sum())


def held(views, f):
    """Is the unevenness the same in the same pixels at another place, or at the same point of a printed board?"""
    R = [residual(v) for v in views]
    px, on = [], []
    B = [board(v) for v in views]
    for i in range(len(views)):
        for j in range(i):
            c = alike(R[i], R[j])
            if c:
                px.append(c)
            if B[i] is not None and B[j] is not None:
                a, b = (on_board(v, r, T) for v, r, T in ((views[i], R[i], B[i]), (views[j], R[j], B[j])))
                far = np.linalg.norm(a[1] - b[1], axis=-1) > 25      # px: else the pixels are the same too
                c = alike(np.where(far, a[0], np.nan), b[0])
                if c:
                    on.append(c)
    for name, c in (("in the same pixels", px), ("at the same point of the surface", on)):
        if c:
            c = np.array(c)
            f.put(f"uneven|same from another place, {name}", np.average(c[:, 0], weights=c[:, 1]), c[:, 1].sum(), "corr")
    against_board(views, B, f)


# ------------------------------------------------------------------------------------------------------ a printed board
def board_file():
    return os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "femto", "charuco-board.json")


def board(v):
    """T_depth_board of the printed board in the colour picture, or None: its corners there, not the depth, say where it is."""
    if v.picture is None:
        return None
    d = json.load(open(board_file(), encoding="utf-8"))
    b = cv2.aruco.CharucoBoard((d["squares_x"], d["squares_y"]), d["square_m"], d["marker_m"], cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, d["dictionary"])))
    b.setLegacyPattern(d["legacy_pattern"])
    p = cv2.aruco.DetectorParameters()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    c, i, _, _ = cv2.aruco.CharucoDetector(b, detectorParams=p).detectBoard(cv2.cvtColor(v.picture, cv2.COLOR_BGR2GRAY))
    if i is None or len(i) < 20:
        return None
    X = b.getChessboardCorners()[i.ravel()].astype(np.float64)
    K, dist = v.colour.K, np.asarray(v.colour.dist, float)
    ok, r, t = cv2.solvePnP(X, c.astype(np.float64), K, dist, flags=cv2.SOLVEPNP_IPPE)
    if ok:
        r, t = cv2.solvePnPRefineLM(X, c.astype(np.float64), K, dist, r, t)
    e = np.linalg.norm(cv2.projectPoints(X, r, t, K, dist)[0][:, 0] - c.reshape(-1, 2), axis=1)
    if not ok or np.median(e) > 0.6:
        return None
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = cv2.Rodrigues(r)[0], t.ravel()
    v.board_px, v.board_size = float(np.sqrt((e ** 2).mean())), (d["squares_x"] * d["square_m"], d["squares_y"] * d["square_m"])
    return np.linalg.inv(v.T_color) @ T


def on_board(v, r, T, half=0.25, cell=0.002):
    """A picture r of the depth camera laid out on the board's plane, 250 mm around its middle: (values, their pixels)."""
    x = np.arange(-half, half, cell)
    X, Y = np.meshgrid(x + v.board_size[0] / 2, x + v.board_size[1] / 2)
    P = np.stack([X, Y, np.zeros_like(X)], -1) @ T[:3, :3].T + T[:3, 3]
    uv = v.camera.project(P.reshape(-1, 3)).reshape(X.shape + (2,)).astype(np.float32)
    return cv2.remap(r.astype(np.float32), uv[..., 0], uv[..., 1], cv2.INTER_NEAREST, borderValue=np.nan), uv


def against_board(views, B, f):
    """Read depth, the told bias taken out and as read, against the board's plane as its corners give it. + = too far."""
    E, Z, R, A, W, px = [], [], [], [], [], []
    for v, T in zip(views, B):
        if T is None:
            continue
        n = T[:3, 2] if T[2, 2] < 0 else -T[:3, 2]
        with np.errstate(all="ignore"):
            z = (n @ T[:3, 3]) / (v.rays @ n)
        X = (v.rays * z[..., None] - T[:3, 3]) @ T[:3, :3]
        q = v.valid & v.lit & v.away & (X[..., 0] > 0.005) & (X[..., 1] > 0.005) & (X[..., 0] < v.board_size[0] - 0.005) & (X[..., 1] < v.board_size[1] - 0.005)
        q &= np.abs(v.still - 1000 * z) < 20          # nothing that lies on it
        if q.sum() < 2000:
            continue
        s, a = v.camera.bias
        E.append(np.stack([v.still[q] - 1000 * z[q], s * v.still[q] + 1000 * a - 1000 * z[q]], 1))
        Z.append(z[q])
        R.append(np.hypot(v.rays[..., 0], v.rays[..., 1])[q])
        A.append(v.cos_to(n)[q])
        W.append(v.grey[q])
        px.append(v.board_px)
    if not E:
        return
    n = sum(map(len, E))
    f.put("printed board|corners off their places", np.median(px), n, "px")
    means = np.array([np.median(e, 0) for e in E])
    for i, how in enumerate(("as read", "told bias taken out")):
        f.put(f"printed board|depth too far, {how}", np.median(means[:, i]), n, "mm")
    f.put("printed board|depth too far, spread over places", means[:, 1].std(ddof=1) if len(E) > 2 else None, n, "mm")
    e = np.concatenate([x[:, 1] - np.median(x[:, 1]) for x in E])        # within one picture
    for x, edges_, unit, what in ((np.concatenate(Z), DIST, " m", ""), (np.concatenate(R), (0, 0.2, 0.4, 0.6, 0.8), "", " from the picture's middle"),
                                  (np.degrees(np.arccos(np.concatenate(A))), rf.ANGLE, " deg", "")):
        for b, q in rf.bins(edges_, x, unit=unit):
            f.put(f"printed board|within a picture, {b}{what}", np.median(e[q]) if q.any() else None, q.sum(), "mm")
