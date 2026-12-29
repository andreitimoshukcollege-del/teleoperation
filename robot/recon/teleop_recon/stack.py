"""A stack of flat things lying on each other at different angles (books), found and fitted level by level.

objects.platform_split takes what stands on a platform off it, but a platform that is itself several things stays one
block: the height map shows only its highest surface. Here the fixed cameras' raw depth around the platform says whether
it is several:

- covers: level surfaces lower than its top that stick out from under it (COVER_MIN_M2 of points facing up, at one height);
- per cover an upright box, top down: its top is the cover's height, its base the next cover's (the support for the
  lowest), its outline the rectangle that holds the cover's points, passes through the side faces' points between the two
  heights and leaves out every lower surface a camera sees (that is free space at this height). Edges nobody sees come
  from the other levels' sizes, a weak prior the points overrule;
- it is a stack only when neighbouring levels are turned against each other (TURN_MIN_DEG): a step or a lid of one object
  runs parallel to it, and books piled flush show no cover. Those stay one part, as before.

The depth's outlines are 3 to 9 mm off (its edges are soft, and what shows of a lower book is a narrow strip), so refine()
then moves and resizes all levels together until their outlines, each hidden by the levels above, fit SAM's masks in the
fixed cameras' pictures. The masks can be wrong the same way twice, so the result has to pass a measure they have no part
in: the pictures' own edges along the levels' outlines.

The levels then are objects of their own (seeds), each with its own masks: SAM asked for the part of it that shows, and
that part itself where SAM takes the whole stack for it. Outlines are in the support's (u, v) (geom.plane_basis).
"""
import math

import numpy as np
from scipy import ndimage
from scipy.optimize import least_squares, minimize
from scipy.spatial import cKDTree

from . import objects as ob
from .geom import plane_basis

FLAT_NZ = 0.94          # a point faces up when its normal is within 20 deg of the support's ...
SIDE_NZ = 0.5           # ... and lies on a side face when it is more than 60 deg from it
NORMAL_K = 14           # neighbours of a point's normal
COVER_BAND = 0.004      # a cover: points facing up within this of one height ...
COVER_MIN_M2 = 0.0004   # ... on 4 cm^2 or more, connected
COVER_GAP = 0.010       # covers are at least this far apart (and the lowest this far above the support)
TURN_MIN_DEG = 8.0      # neighbouring levels turned less than this against each other are one object's step or lid
EDGE_NEAR = 0.006       # a side point (or the border of a lower surface) within this of an edge has seen it ...
EDGE_MIN_M = 0.02       # ... when such points cover this much of its length
UNDER_MIN = 0.5         # a level carries the one above: under at least this share of it
SIDE_MAX_M = 0.004      # a level's side points lie this near its outline (median), or it is not a box
OUT_MAX = 0.15          # at most this share of its cover outside the outline, or of lower surfaces inside it
SIZE_SIGMA = 0.25       # the prior on an outline's sides: the other levels', log scale
CELL = 0.005
EDGE_R = 0.003          # a level's vertical edges' radius and its top and bottom edges' (hard covers: small, not measured)
EDGE_RT = 0.001
MASK_AGREE = 0.6        # a level's SAM mask is taken when its IoU with the level's visible part is at least this, and
MASK_GROW_PX = 6        # ... only so far around that part: SAM likes the whole stack, or the one book on top of it
REFINE_STEP = np.array([0.005, 0.005, 0.005, 0.005, math.radians(2), 0.003])   # edges +a -a +b -b, yaw, top: a usual error
REFINE_MAX = 4.0        # ... and at most this many of them
REFINE_PRIOR = 0.002    # weight of (error / usual error)^2 beside the masks' mean 1 - IoU
REFINE_GAIN = 0.1       # taken when that 1 - IoU falls by at least this share of it, and the edges get no weaker
REFINE_PX = 150         # a level's mask smaller than this in a view says nothing
CORNERS = np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]])       # an outline's, in corners()'s order
_ARC = np.array([[[sx * math.cos(t), sy * math.sin(t)] for t in np.linspace(0, math.pi / 2, 4)]
                 for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1))])   # a rounded corner's directions, in corners()'s order
EDGE_FULL = 12.0        # grey levels per pixel across an outline that count as a full edge


def normals(P, k=NORMAL_K):
    """|n . up| needs only the normals' direction: (n, 3) unit normals of points P by their k neighbours' plane."""
    _, i = cKDTree(P).query(P, k=min(k, len(P)))
    X = P[i] - P[i].mean(1, keepdims=True)
    return np.linalg.eigh(np.einsum("nki,nkj->nij", X, X))[1][:, :, 0]


class Slab:
    """One level: an upright box, outline (cx, cy, yaw, a, b) (half sides a <= b) in the support's (u, v), between the
    heights base and top; seen: per edge (+a, -a, +b, -b) whether a camera saw it."""

    def __init__(self, p, top, base):
        cx, cy, yaw, a, b = (float(x) for x in p)
        if a > b:
            a, b, yaw = b, a, yaw + math.pi / 2
        self.p = np.array([cx, cy, (yaw + math.pi / 2) % math.pi - math.pi / 2, a, b])
        self.top, self.base = float(top), float(base)
        self.round = 0.0        # its corners' radius as a share of a, where more than an edge's (levels.fit: a tin's)
        self.seen, self.side_med, self.cover_out, self.free_in = (False,) * 4, 0.0, 0.0, 0.0

    def local(self, q):
        c, s = math.cos(self.p[2]), math.sin(self.p[2])
        d = q - self.p[:2]
        return np.stack([c * d[:, 0] + s * d[:, 1], c * d[:, 1] - s * d[:, 0]], 1)

    def sdf(self, q):
        return _sdf(self.p, q)

    def axes(self):
        """(2, 2): the outline's own axes in (u, v), one a row."""
        c, s = math.cos(self.p[2]), math.sin(self.p[2])
        return np.array([[c, s], [-s, c]])

    def corners(self, grow=0.0):
        c, s = math.cos(self.p[2]), math.sin(self.p[2])
        k = CORNERS * (self.p[3:] + grow)
        return self.p[:2] + k @ np.array([[c, s], [-s, c]])

    def __repr__(self):
        return (f"{2000 * self.p[3]:.0f} x {2000 * self.p[4]:.0f} mm, yaw {math.degrees(self.p[2]):.1f}, "
                f"{1000 * self.base:.0f}-{1000 * self.top:.0f} mm")


def _sdf(p, q):
    c, s = math.cos(p[2]), math.sin(p[2])
    d = q - p[:2]
    x = np.abs(c * d[:, 0] + s * d[:, 1]) - p[3]
    y = np.abs(c * d[:, 1] - s * d[:, 0]) - p[4]
    return np.hypot(np.maximum(x, 0), np.maximum(y, 0)) + np.minimum(np.maximum(x, y), 0)


def turn_deg(a, b):
    """The angle between two outlines, 0 .. 45 deg (a rectangle looks the same after a quarter turn)."""
    d = math.degrees(a.p[2] - b.p[2]) % 90
    return min(d, 90 - d)


def covers(q, h, top):
    """The heights below top (m, highest first) at which points facing up (q (n, 2), h) show a cover."""
    out = []
    left = (h > COVER_GAP) & (h < top - COVER_GAP)
    ij = np.floor(q / CELL).astype(int)
    ij -= ij.min(0) if len(ij) else 0

    def area(L):
        g = np.zeros(ij.max(0) + 1, bool)
        k = left & (np.abs(h - L) <= COVER_BAND)
        g[ij[k, 0], ij[k, 1]] = True
        lab, n = ndimage.label(g, structure=np.ones((3, 3)))
        return np.bincount(lab.ravel())[1:].max() * CELL ** 2 if n else 0.0
    while left.any():
        lv = np.arange(COVER_GAP, top, 0.001)
        A = [area(L) for L in lv]
        j = int(np.argmax(A))
        if A[j] < COVER_MIN_M2:
            break
        L = float(np.median(h[left & (np.abs(h - lv[j]) <= COVER_BAND)]))
        out.append(L)
        left &= np.abs(h - L) > COVER_GAP
    return sorted(out, reverse=True)


def _thin(q, cell=0.003):
    """One point per cell: near and far surfaces count by area, not by a camera's pixels."""
    if not len(q):
        return q
    return q[np.unique(np.floor(q / cell).astype(int), axis=0, return_index=True)[1]]


def fit_outline(cover, side, free, size=None, start=()):
    """(cx, cy, yaw, a, b) holding the cover's points, through the side points, without the free ones (each (n, 2)).
    size: (a, b) the prior's half sides; start: yaws to begin from besides the regular ones."""
    cover, side, free = _thin(cover), _thin(side, 0.002), _thin(free)
    body = np.concatenate([cover, side])
    if len(body) < 20:
        return None
    if len(free):
        free = free[np.linalg.norm(free - np.median(body, 0), axis=1) < 0.35]

    def res(p, cover, side, free):
        nb = len(cover) + len(side)
        r = [_robust(np.maximum(_sdf(p, cover) - 0.001, 0) / 0.002, len(cover)), _robust(_sdf(p, side) / 0.002, len(side)),
             # a lower surface seen inside the outline counts like a point of the body as far off (not by its share of
             # the free points: most of those are table far away)
             _robust(np.maximum(-_sdf(p, free) - 0.001, 0) / 0.002, nb)]
        if size is not None:
            r.append(0.2 * np.log(np.maximum(np.sort(np.abs(p[3:])), 1e-3) / size) / SIZE_SIGMA)
        else:
            r.append(p[3:])            # no size known: no larger than the points ask for
        return np.concatenate(r)

    def solve(p0, pts, nfev):
        return least_squares(res, p0, args=pts, x_scale=(0.01, 0.01, 0.05, 0.01, 0.01), max_nfev=nfev)
    few = [x[::max(1, len(x) // 250)] for x in (cover, side)]
    few.append(free[::max(1, len(free) // 600)])
    got = []
    for yaw in list(np.radians(np.arange(0, 90, 10))) + list(start):
        c, s = math.cos(yaw), math.sin(yaw)
        l = np.stack([c * body[:, 0] + s * body[:, 1], c * body[:, 1] - s * body[:, 0]], 1)
        lo, hi = np.percentile(l, 1, 0), np.percentile(l, 99, 0)
        m, e = (lo + hi) / 2, np.maximum((hi - lo) / 2, 0.01)
        got.append(solve((c * m[0] - s * m[1], s * m[0] + c * m[1], yaw, e[0], e[1]), few, 15))
    got = [f for f in sorted(got, key=lambda f: f.cost)[:3]]
    got = [f for f in (solve(f.x, (cover, side, free), 25) for f in got) if min(f.x[3:]) > 0.005]
    return min(got, key=lambda f: f.cost).x if got else None


def _robust(x, n, k=2.0):
    """Residuals of n points whose squares add up to their mean Cauchy loss."""
    return k * np.sqrt(np.log1p((x / k) ** 2) / max(n, 1))


def _judge(s, cover, side, free):
    """Fill in how well slab s explains its points and which of its edges they show."""
    if len(side):
        s.side_med = float(np.median(np.abs(s.sdf(side))))
    s.cover_out = float((s.sdf(cover) > EDGE_NEAR).mean()) if len(cover) else 1.0
    f = s.sdf(_thin(free)) if len(free) else np.zeros(0)
    # lower surfaces inside, against the outline's own area: 0.15 of it seen through is no box
    s.free_in = float((f < -EDGE_NEAR).sum() * 0.003 ** 2 / (4 * s.p[3] * s.p[4]))
    a, b = s.p[3:]
    l = s.local(np.concatenate([side, cover]) if len(side) else cover)
    seen = []
    for ax, sg in ((0, 1), (0, -1), (1, 1), (1, -1)):
        off, along, half = sg * l[:, ax] - s.p[3 + ax], l[:, 1 - ax], s.p[4 - ax]
        k = (np.abs(off) < EDGE_NEAR) & (np.abs(along) < half)
        seen.append(bool(len(np.unique(np.floor(along[k] / CELL))) * CELL >= min(EDGE_MIN_M, half)))
    s.seen = tuple(seen)


def _why_not(s, above):
    """Why slab s is no level of a stack under the slab above (None for the top one), or None when it is one."""
    if not (any(s.seen[:2]) and any(s.seen[2:])):
        return "no corner of it seen"
    if s.side_med > SIDE_MAX_M:
        return f"its sides are {s.side_med * 1000:.1f} mm off a box"
    if s.cover_out > OUT_MAX or s.free_in > OUT_MAX:
        return f"no box: {s.cover_out:.0%} of its cover outside, {s.free_in:.0%} of it seen through"
    if above is not None:
        g = np.linspace(-0.95, 0.95, 15)
        X, Y = np.meshgrid(g * above.p[3], g * above.p[4])
        c, si = math.cos(above.p[2]), math.sin(above.p[2])
        q = above.p[:2] + np.stack([c * X.ravel() - si * Y.ravel(), si * X.ravel() + c * Y.ravel()], 1)
        under = float((s.sdf(q) < 0).mean())
        if under < UNDER_MIN:
            return f"beside the one above, not under it ({under:.0%})"
    return None


def around(P, plane, top, over):
    """The points around a platform: (u, v), heights, and which are near it, face up, lie on its sides; None: too few."""
    n, d = plane
    u, v = plane_basis(n)
    P = np.asarray(P, float)
    near = np.ones(len(P), bool) if over is None else over(P)
    if near.sum() < 100:
        return None
    c = np.median(P[near], 0)
    k = np.linalg.norm(P - c, axis=1) < 0.5
    P, near = P[k], near[k]
    q, h = np.stack([P @ u, P @ v], 1), P @ n + d
    k = h < top + COVER_GAP
    P, near, q, h = P[k], near[k], q[k], h[k]
    nz = np.abs(normals(P) @ n)
    flat, side = nz > FLAT_NZ, near & (nz < SIDE_NZ)
    return q, h, near, flat, side


def block(near_it, top):
    """(Slab, (q, h)): the platform as one upright box, its outline that of its top cover, and the points on its side
    faces, (u, v) and heights; None without an outline. near_it: around()'s."""
    q, h, near, flat, side = near_it
    p = fit_outline(q[flat & near & (np.abs(h - top) < 1.5 * COVER_BAND)],
                    q[side & (h > top - 0.02) & (h < top - 0.002)], q[flat & (h < top - 2 * COVER_BAND)])
    return None if p is None else (Slab(p, top, 0.0), (q[side], h[side]))


def split(P, plane, top, over=None, log=print, near_it=None):
    """[Slab], highest first, when the platform with its surface top m above plane (n, d) is a stack of several things,
    else []. P (n, 3): the fixed cameras' raw depth points, base frame, those of the table around it included; over:
    fn(P) -> bool, the points near the platform (its footprint and a margin): only they are its covers and sides; near_it:
    around()'s answer to the same, when it is there already."""
    got = near_it or around(P, plane, top, over)
    if got is None:
        return []
    q, h, near, flat, side = got
    lv = covers(q[flat & near], h[flat & near], top)
    while lv:
        out, bad = [], None
        hs = [top] + lv + [0.0]
        for i, (T, B) in enumerate(zip(hs[:-1], hs[1:])):
            cov = q[flat & near & (np.abs(h - T) <= 1.5 * COVER_BAND)]
            sd = q[side & (h > B + 0.002) & (h < T - 0.002)]
            fr = q[flat & (h < T - 2 * COVER_BAND)]
            # the prior: the mean size of the levels whose four edges are seen, else of the level above
            full = [s for s in out if all(s.seen)] or out[-1:]
            size = np.exp(np.mean([np.log(s.p[3:]) for s in full], 0)) if full else None
            p = fit_outline(cov, sd, fr, size, [s.p[2] for s in out])
            if p is None:
                bad = (i, "no outline")
                break
            s = Slab(p, T, B)
            _judge(s, cov, sd, fr)
            why = _why_not(s, out[-1] if out else None)
            log(f"      level at {T * 100:.1f} cm: {s}; edges seen {sum(s.seen)}, sides {s.side_med * 1000:.1f} mm off, "
                f"cover outside {s.cover_out:.0%}, seen through {s.free_in:.0%}{': ' + why if why else ''}")
            if why:
                bad = (i, why)
                break
            out.append(s)
        if bad is None:
            turn = [turn_deg(a, b) for a, b in zip(out, out[1:])]
            if max(turn) < TURN_MIN_DEG:
                log(f"      one part: its levels are parallel ({max(turn):.1f} deg)")
                return []
            return out
        if bad[0] == 0:
            return []
        lv.pop(bad[0] - 1)        # that height is no level of its own: the one above reaches down past it
    return []


def filled(q, shape):
    """(h, w) bool: the pixels whose centre lies in the convex outline q (k, 2), its points in order. (OpenCV's fill takes
    every pixel the outline touches: half a pixel more all round, and a box fitted with it comes out that much too small.)"""
    H, W = shape
    i = int(q[:, 1].argmin())
    q = np.roll(q, -i, 0)
    j = int(q[:, 1].argmax())
    y, x = np.arange(H), np.arange(W, dtype=np.int32)
    a = np.interp(y, q[:j + 1, 1], q[:j + 1, 0], np.inf, np.inf)
    b = np.interp(y, np.r_[q[j:, 1], q[0, 1]][::-1], np.r_[q[j:, 0], q[0, 0]][::-1], np.inf, np.inf)
    on = np.isfinite(a) & np.isfinite(b)
    lo, hi = np.ceil(np.minimum(a, b)[on]).astype(np.int32), np.floor(np.maximum(a, b)[on]).astype(np.int32)
    out = np.zeros((H, W), bool)
    out[on] = (x >= lo[:, None]) & (x <= hi[:, None])
    return out


class Picture:
    """What one fixed camera's picture says about a stack: v (K, T, img, valid, scene_depth, w, h), cut to the stack's
    surroundings; good: its valid pixels where nothing stands on the stack (the fused surface higher than its top, hidden:
    the other objects' masks); masks: the levels' SAM masks, None until segmented."""

    def __init__(self, v, slabs, plane, hidden=None, pad=60):
        import cv2
        self.K, self.T, self.plane = np.array(v["K"], float), np.asarray(v["T"], float), plane
        q = np.concatenate(self.hulls(slabs))
        x0, y0 = np.maximum(np.floor(q.min(0)).astype(int) - pad, 0)
        x1, y1 = np.minimum(np.ceil(q.max(0)).astype(int) + pad, (v["w"], v["h"]))
        self.cut = np.s_[y0:max(y1, y0), x0:max(x1, x0)]
        self.good = np.asarray(v["valid"], bool)[self.cut].copy()
        if hidden is not None:
            self.good &= ~hidden[self.cut]
        self.masks = None
        self.empty = self.good.sum() < REFINE_PX
        if self.empty:
            return
        z = v["scene_depth"][self.cut]
        yy, xx = np.indices(z.shape)
        ray = np.stack([(xx + x0 - self.K[0, 2]) / self.K[0, 0], (yy + y0 - self.K[1, 2]) / self.K[1, 1], np.ones(z.shape)], -1)
        n, d = plane
        nc = self.T[:3, :3] @ n
        h = z * (ray @ nc) + d - nc @ self.T[:3, 3]
        self.good &= ~((z > 0) & (h > slabs[0].top + 0.012))
        self.K[:2, 2] -= (x0, y0)
        self.img = np.ascontiguousarray(v["img"][self.cut])
        img = cv2.GaussianBlur(self.img.astype(np.float32), (0, 0), 1.2)
        self.grad = np.concatenate([cv2.Sobel(img, cv2.CV_32F, 1, 0), cv2.Sobel(img, cv2.CV_32F, 0, 1)], -1) / 8
        self.inner = cv2.erode(self.good.astype(np.uint8), np.ones((7, 7), np.uint8)) > 0

    def hulls(self, slabs):
        """[(k, 2)] per level: its outline in the picture, of the same rounded box that shape() gives (a sharp box's is
        larger: fitted with that, the level comes out too small)."""
        import cv2
        n, d = self.plane
        u, v = plane_basis(n)
        out = []
        for s in slabs:
            r = max(EDGE_R, s.round * s.p[3])
            arc, X = _ARC @ s.axes(), []
            q = s.corners(-r)[:, None] + r * arc
            rt = min(EDGE_RT, (s.top - s.base) / 2)
            for t in (0.0, math.pi / 4, math.pi / 2):          # around the top and bottom edges
                r = (q - rt * (1 - math.sin(t)) * arc).reshape(-1, 2)
                X += [r[:, :1] * u + r[:, 1:] * v + (h - d) * n
                      for h in (s.base + rt * (1 - math.cos(t)), s.top - rt * (1 - math.cos(t)))]
            Y = np.concatenate(X) @ self.T[:3, :3].T + self.T[:3, 3]
            x = Y[:, :2] / np.maximum(Y[:, 2:], 1e-3) * self.K[[0, 1], [0, 1]] + self.K[:2, 2]
            out.append(cv2.convexHull(x.astype(np.float32))[:, 0])
        return out

    def shows(self, slabs):
        """[(h, w) bool] per level, highest first: the good pixels that show it. The camera looks down on the stack, so a
        level is hidden by those above it and by no other."""
        over, out = np.zeros(self.good.shape, bool), []
        for q in self.hulls(slabs):
            m = filled(q, self.good.shape)
            out.append(m & ~over & self.good)
            over |= m
        return out

    def misfit(self, slabs):
        """[1 - IoU] of the levels' visible parts with their masks."""
        return [1 - (m & r).sum() / max((m | r).sum(), 1) for m, r in zip(self.shows(slabs), self.masks)
                if r.sum() >= REFINE_PX]

    def edges(self, slabs):
        """[0 .. 1] how strong the picture's edge is at each pixel of the levels' visible outlines, across them."""
        import cv2
        H, W = self.good.shape
        hulls, out = self.hulls(slabs), []
        for i, q in enumerate(hulls):
            e = np.roll(q, -1, 0) - q
            l = np.linalg.norm(e, axis=1)
            k = np.repeat(np.arange(len(q)), l.astype(int))
            t = np.concatenate([(np.arange(int(x)) + 0.5) / x for x in l if x >= 1] or [np.zeros(0)])
            X, N = q[k] + t[:, None] * e[k], np.stack([-e[k, 1], e[k, 0]], 1) / np.maximum(l[k, None], 1e-6)
            j = np.round(X).astype(int)
            ok = (j >= 0).all(1) & (j[:, 0] < W) & (j[:, 1] < H)
            ok[ok] = self.inner[j[ok, 1], j[ok, 0]]
            for o in hulls[:i]:
                ok[ok] = [cv2.pointPolygonTest(o, (float(x), float(y)), False) < 0 for x, y in X[ok]]
            g = self.grad[j[ok, 1], j[ok, 0]].reshape(-1, 2, 3)
            out.append(np.minimum(np.abs(np.einsum("ndc,nd->nc", g, N[ok])).max(1) / EDGE_FULL, 1) if ok.any() else np.zeros(0))
        return out


def refine(slabs, pics, log=print):
    """The levels moved, turned, resized and lifted together (each still lying on the next) so that they fit the pictures'
    masks; slabs themselves when that gains less than REFINE_GAIN or the pictures' edges then lie less well on them."""
    pics = [p for p in pics if not p.empty and p.masks is not None]

    def moved(x):
        out = []
        for s, y in zip(slabs, x.reshape(len(slabs), 6) * REFINE_STEP):
            # edge by edge, not centre and size: a picture often shows one edge of two, and that one moves alone
            yaw, da, db = s.p[2] + y[4], (y[0] - y[1]) / 2, (y[2] - y[3]) / 2
            c, si = math.cos(yaw), math.sin(yaw)
            out.append(Slab((s.p[0] + c * da - si * db, s.p[1] + si * da + c * db, yaw, max(s.p[3] + (y[0] + y[1]) / 2, 0.005),
                             max(s.p[4] + (y[2] + y[3]) / 2, 0.005)), s.top + y[5], s.base))
        for a, b in zip(out, out[1:]):
            a.base = b.top
        return out

    def misfit(ls):
        m = [x for p in pics for x in p.misfit(ls)]
        return float(np.mean(m)) if m else None

    def edges(ls):
        e = [x for p in pics for x in p.edges(ls) if len(x) >= 20]
        return float(np.mean([x.mean() for x in e])) if e else 0.0
    m0 = misfit(slabs)
    if not m0:
        return slabs
    f = minimize(lambda x: misfit(moved(x)) + REFINE_PRIOR * float(np.mean(x ** 2)), np.zeros(6 * len(slabs)),
                 method="Powell", bounds=[(-REFINE_MAX, REFINE_MAX)] * (6 * len(slabs)),
                 options=dict(maxiter=4, xtol=0.03, ftol=1e-3, maxfev=1500))
    new = moved(f.x)
    m1, e0, e1 = misfit(new), edges(slabs), edges(new)
    ok = m1 <= (1 - REFINE_GAIN) * m0 and e1 >= e0 and all(a.top > a.base + 0.003 for a in new)
    log(f"      levels against the pictures: masks {1 - m0:.3f} -> {1 - m1:.3f}, edges {e0:.2f} -> {e1:.2f}: "
        f"{'taken' if ok else 'left as they were'}")
    if not ok:
        return slabs
    for a, b in zip(new, slabs):
        a.seen, a.side_med, a.cover_out, a.free_in = b.seen, b.side_med, b.cover_out, b.free_in
        log(f"      {b} -> {a}")
    return new


def seeds(s, slabs, others):
    """The levels as objects.Seed, highest first: the highest keeps s's id and what stands on it (others: the other
    seeds; theirs are updated in place), the lower ones get the ids after every other seed's. Each stands on the next,
    the lowest where s stood; it also takes what s's footprint holds outside every outline (the fused surface's smear)."""
    n, d = s.plane
    u, v = plane_basis(n)
    g, i0 = s.grid, s.cells[1]
    r = int(math.ceil(max(1.5 * x.p[4] for x in slabs) / g))
    old = np.pad(s.cells[0], r)
    i0 = i0 - r
    I, J = np.indices(old.shape)
    c = (np.stack([I.ravel() + i0[0], J.ravel() + i0[1]], 1) + 0.5) * g
    inside = [(x.sdf(c) < 0).reshape(old.shape) for x in slabs]
    inside[-1] = inside[-1] | (old & ~np.any(inside, 0))
    out = []
    k = max([s.id] + [o.id for o in others]) + 1
    for i, x in enumerate(slabs):
        P = s.P[(s.h > x.base) & ((s.h <= x.top + ob.PLATFORM_BAND) if i == 0 else (s.h <= x.top))]
        if len(P) < 30:             # hardly any fused surface of it: its own corners stand in
            q = np.concatenate([x.corners(-f * x.p[3]) for f in np.linspace(0, 0.9, 10)])
            P = np.concatenate([P, q[:, :1] * u + q[:, 1:] * v + (x.top - d) * n])
        a = ob.Seed(s.id if i == 0 else k + i - 1, P, (inside[i], i0), (n, d - x.base), g)
        a.slab, a.height = x, x.top - x.base
        out.append(a)
    for i, a in enumerate(out):
        a.on, a.level = (out[i + 1] if i + 1 < len(out) else s.on), s.level + len(out) - 1 - i
    out[0].platform, out[0].top_m = s.platform, (out[0].height if s.platform else None)
    for o in others:
        w, up = o, False
        while w.on is not None and not up:
            up, w = w.on is s, w.on
        if up:
            o.level += len(out) - 1
    for o in others:
        if o.on is s:
            o.on = out[0]
    return out


def shape(s, Tbp):
    """(res, hyp) of a level's box in the frame Tbp (prim.plane_frame of its plane), as prim.Fitter.fit gives them."""
    import torch
    from .prim import Hyps, t32
    n, d = s.plane
    u, v = plane_basis(n)
    x = s.slab
    a, b, h = x.p[3], x.p[4], s.height
    c = x.p[0] * u + x.p[1] * v - d * n
    ax = math.cos(x.p[2]) * u + math.sin(x.p[2]) * v
    Tpb = np.linalg.inv(Tbp)
    c, ax = Tpb[:3, :3] @ c + Tpb[:3, 3], Tpb[:3, :3] @ ax
    lg = lambda r, m: math.log(min(r / m, 0.95) / (1 - min(r / m, 0.95)))
    raw = [c[0], c[1], math.atan2(ax[1], ax[0]), math.log(a), math.log(b), math.log(h), lg(max(EDGE_R, x.round * a), a),
           lg(EDGE_RT, min(a, h / 2))]
    hyp = Hyps(["rbox"], t32(np.array([raw])))
    with torch.no_grad():
        sp = hyp.shape_params()
    return dict(best=0, kinds=["rbox"], dims=[[a, b, h]], raw=[raw], shape=sp, Tbp=Tbp), hyp


def visible(rd, scene, valid, tol=0.012):
    """[(h, w) bool] per level: the pixels that show it, from the levels' rendered depths rd [(h, w), 0 none]: nearest of
    them, not behind the fused surface (scene, 0 none) by more than tol (what stands on or before it), on valid pixels."""
    z = np.where(np.stack(rd) > 0, np.stack(rd), np.inf)
    m = z.min(0)
    free = np.isfinite(m) & valid & ((scene <= 0) | (m < scene + tol))
    return [free & (z[i] <= m) for i in range(len(rd))]


def prompt(vis, k, pad=4):
    """(box, points, labels) for SAM from the levels' visible parts: positives well inside level k's (its two largest
    pieces), a negative well inside each other's; None when less than 80 px of it show."""
    import cv2

    def deep(m, most):
        n, lab, st, _ = cv2.connectedComponentsWithStats(m.astype(np.uint8))
        pts = []
        for j in sorted(range(1, n), key=lambda j: -st[j, 4])[:most]:
            if st[j, 4] >= 80:
                dt = cv2.distanceTransform(np.pad((lab == j).astype(np.uint8), 1), cv2.DIST_L2, 3)
                y, x = np.unravel_index(int(np.argmax(dt)), dt.shape)
                pts.append([float(x - 1), float(y - 1)])
        return pts
    pos = deep(vis[k], 2)
    if not pos:
        return None
    neg = [p for j, m in enumerate(vis) if j != k for p in deep(m, 1)]
    y, x = np.nonzero(vis[k])
    h, w = vis[k].shape
    box = [float(max(0, x.min() - pad)), float(max(0, y.min() - pad)), float(min(w - 1, x.max() + pad)),
           float(min(h - 1, y.max() + pad))]
    return box, pos + neg, [1] * len(pos) + [0] * len(neg)


def level_mask(sam, vis, k):
    """(mask, IoU, whether SAM's was taken) for level k: SAM's mask around the level's visible part and off the others'
    when it agrees with it, else the visible part itself."""
    import cv2
    grown = cv2.dilate(vis[k].astype(np.uint8), np.ones((2 * MASK_GROW_PX + 1,) * 2, np.uint8)) > 0
    m = sam & grown
    for j, o in enumerate(vis):
        if j != k:
            m &= ~(cv2.erode(o.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0)
    iou = float((m & vis[k]).sum() / max((m | vis[k]).sum(), 1))
    return (m, iou, True) if iou >= MASK_AGREE else (vis[k], iou, False)
