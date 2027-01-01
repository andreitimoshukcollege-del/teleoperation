"""Hollow things: a mug, a bowl, an open box. One part each, open at the top.

A camera above the table sees a hollow thing's near wall from outside and its far wall from inside, over the near rim, and
the 5 mm height map (objects.clusters) keeps the two walls apart: two seeds, each with half the thing. Here

- ring() asks the depth whether a seed, or two together, are a rim around an opening: tops at one level, all of them near
  the outline's edge, all round it, and inside it nothing as high but surface *seen* well below. A pixel without depth
  proves nothing: a dark lid has none either;
- whole() asks SAM whether two seeds are one thing: clicked on one of them, does its mask hold the other too?
- join() makes one seed of the two. Its outside is fitted like any other object's, from the depth that shows the outside:
  a ray that comes in through the opening ends on the inside, which would pull the far wall inwards;
- open_up() takes the inside out of that outside, whichever kind it is, and the held-out depth decides between the two.
"""
import itertools

import cv2
import numpy as np
from scipy import ndimage
from scipy.spatial import ConvexHull, cKDTree

from . import depthcheck, heldout, hull, objects as ob, sharp, turned
from .geom import plane_basis

LEVEL_M = 0.010       # two walls' tops are one rim within this: the depth's error on two faces (some mm each)
RIM_M = 0.012         # the rim: this far down from the top. Two faces' tops and a flared or rounded rim, in the depth's noise
LOW_M = 0.005         # a rim is read up to this much too low, never too high: a thin edge fills no depth pixel
MOUTH_M = 0.015       # ... and this far in from the outline, which the farthest points give: a wall (WALL_M) and a depth pixel (4 mm)
DEEP_M = 0.020        # inside is seen at least this far below the rim. A flat top that reads too far (gloss) does so by 6-16 mm
DEEP_SHARE = 0.25     # ... over this share of the opening: the cameras look in at a slant, and see half of a deep mug's inside
HIGH_SHARE = 0.15     # ... and no more than this share of it is as high as the rim: flying pixels, a rim bent inwards. Two
                      # boxes' tops fill most of it (two unlike ones side by side in the recordings: 0.35)
ROUND_SHARE = 0.6     # the rim is seen along this share of the outline (0.84 to 1.0 in the recordings; two cameras can miss the thin
                      # tops of a box's other two walls: 0.67). An outline round a bowl and a box has gaps at both sides (0.51 to 0.56)
STANDS = (0.4, 0.8)   # ... and a surface stands under it, between these shares of its height,
STAND_SHARE = 0.4     # along this share of it (0.67 to 1.0 in the recordings): a cable's loop in the air has none,
LEAN_M = 0.025        # ... at most this far in from the rim: a bowl's wall leans
FEET = (1.0, 0.75, 0.5)      # a hollow thing's foot, as a share of its rim's width: a tray's, a tub's, a bowl's
WHOLE_SHARE = 0.8     # one thing: the mask of a click on one wall holds this share of the other wall's visible points
WALL_M = (0.002, 0.012)       # the wall's thickness, and the floor's: thinner is lost in the mesh, thicker is no wall any more (RIM_M)
OFF_WALL_M = 0.008    # the floor is measured this far off the wall's inner face, whose own depth reads some mm too near
VOXEL_M = 0.0015
MAX_VOXELS = 3_000_000
MOST_PARTS = 4        # an open box's walls
MIN_PX = 60           # pixels that measure the wall or the floor
ARM_FROM = (0.15, 0.6)       # the arm's pictures from this far (m) say something here (armdepth.TALL_FROM), ...
ARM_FRAMES = 60       # ... so many of them, spread over all: more say the same
ARM_ROUND = 0.05      # ... each with its heights over the plane seen this far around the thing in the same picture (armdepth.height)
ARM_VOTES = 3         # ... and this many must have seen the same (armdepth.MIN_VOTES)
ARM_TOP = 84          # the rim is as high as this percentile of theirs: a stereo pair rounds a thin rim off, by 1-15 mm, never up
ARM_HOLDS = 0.6       # the arm's outlines hold a body when this much of their borders is on it: a handle takes up to a third
HANDLE_M2 = 0.0010      # a handle's footprint outside the rim and what the depth smears round it (0-4 cm2 on the known tables;
                        # the least that something else had there: 18)
SECTORS = 12          # a picture says how high the rim is when it shows two thirds of these


class Ring:
    """The outline (convex, in the plane's own axes) of a rim, and how rays pass it. level: the rim's height as the
    fused surface has it, which rounds a thin wall's top off; top: as the raw depth saw it (ring())."""

    def __init__(self, P, plane, level):
        self.n, self.d = np.asarray(plane[0], float), float(plane[1])
        self.axes, self.level, self.top = np.stack(plane_basis(self.n), 1), float(level), float(level)
        c = cv2.convexHull((P @ self.axes).astype(np.float32))[:, 0].astype(float)
        e = np.roll(c, -1, 0) - c
        k = np.linalg.norm(e, axis=1) > 1e-6
        self.c, e = c[k], e[k]
        self.e = np.stack([-e[:, 1], e[:, 0]], 1) / np.linalg.norm(e, axis=1)[:, None]
        if len(self.c) and ((c.mean(0) - self.c) * self.e).sum(1).mean() < 0:
            self.e = -self.e

    def inner(self, uv):
        """How far inside the outline (m) the points (n, 2) lie, negative outside."""
        return ((np.asarray(uv)[:, None] - self.c[None]) * self.e[None]).sum(2).min(1)

    def height(self, X):
        return X @ self.n + self.d

    def crossing(self, C, X):
        """(where the rays from C to the points X (n, 3) cross the rim's level (n, 2), which X are below the rim)."""
        h, hc = self.height(X), float(self.height(C))
        below = (h < self.level - RIM_M) & (hc > self.level)
        t = np.where(below, (self.level - h) / np.where(below, hc - h, 1.0), 0.0)
        return (X + t[:, None] * (C - X)) @ self.axes, below

    def inside(self, C, X, by=0.0):
        """Whether the rays from C to X come in through the opening, by (m) inside the outline."""
        q, below = self.crossing(C, X)
        return below & (self.inner(q) > by)

    def deep(self, look):
        """Where the rays of a look (camera centre, points) that end well below the rim cross its level (n, 2)."""
        q, below = self.crossing(*look)
        return q[below & (self.height(look[1]) < self.level - DEEP_M)]


def arm_looks(kept, r):
    """[(camera centre, points (n, 3))] as looks, of the arm's pictures (armdepth.keep) round the rim r. Each one's heights are
    over the plane seen beside the thing in the same picture: the arm's pose is not in them."""
    (K, frames), out = kept, []
    lo, hi = r.c.min(0), r.c.max(0)
    mid, half = (lo + hi) / 2, np.linalg.norm(hi - lo) / 2 + ARM_ROUND
    c = np.r_[mid, r.level / 2 - r.d]
    c = c[:2] @ r.axes.T + c[2] * r.n
    near = [(M, x) for M, x in frames if ARM_FROM[0] < (M[:3, :3] @ c + M[:3, 3])[2] < ARM_FROM[1]]
    for M, x in near[::max(1, -(-len(near) // ARM_FRAMES))]:
        q = M[:3, :3] @ c + M[:3, 3]
        px, at = K[0, 0] * half / (q[2] - min(half, q[2] / 2)), [K[0, 0] * q[0] / q[2] + K[0, 2], K[1, 1] * q[1] / q[2] + K[1, 2]]
        (u0, v0), (u1, v1) = np.maximum(np.subtract(at, px), 0).astype(int), np.maximum(np.add(at, px), 0).astype(int)
        v, u = np.nonzero(x[v0:v1:2, u0:u1:2])
        v, u = v0 + 2 * v, u0 + 2 * u
        z = x[v, u].astype(float)
        X = (np.stack([(u - K[0, 2]) / K[0, 0] * z, (v - K[1, 2]) / K[1, 1] * z, z], 1) - M[:3, 3]) @ M[:3, :3]
        X = X[np.linalg.norm(X @ r.axes - mid, axis=1) < half]
        h, uv = r.height(X), X @ r.axes
        flat = (r.inner(uv) < -MOUTH_M) & (abs(h) < RIM_M)
        if flat.sum() < MIN_PX or (np.ptp(uv[flat], axis=0) < hi - lo).any():
            continue
        A, w = np.c_[uv - mid, np.ones(len(uv))], np.ones(flat.sum())
        for _ in range(5):                                         # the plane, what lies on it left out
            p = np.linalg.lstsq(A[flat] * w[:, None], h[flat] * w, rcond=None)[0]
            w = np.sqrt(np.clip(1 - ((h[flat] - A[flat] @ p) / 0.006) ** 2, 0, None)) + 1e-6
        out.append((-M[:3, :3].T @ M[:3, 3] - p[2] * r.n, X - (A @ p)[:, None] * r.n))
    return out


def arm_top(r, looks):
    """The rim's height by the arm's looks, None where too few show it all round."""
    got, mid = [], (r.c.min(0) + r.c.max(0)) / 2
    for _, X in looks:
        h, uv = r.height(X), X @ r.axes
        k = (r.inner(uv) > -RIM_M) & (abs(h - r.level) < 2 * RIM_M)
        a = np.floor(np.arctan2(*(uv[k] - mid).T) / (2 * np.pi / SECTORS)).astype(int)
        top = [np.percentile(h[k][a == i], 95) for i in np.unique(a) if (a == i).sum() >= 5]
        if len(top) >= SECTORS * 2 / 3:
            got.append(np.median(top))
    return float(np.percentile(got, ARM_TOP)) if len(got) >= ARM_VOTES else None


def arm_saw_into(r, looks):
    """Whether the arm's looks show a surface well below the rim, in DEEP_SHARE of its opening."""
    lo, hi = r.c.min(0), r.c.max(0)
    size = np.ceil((hi - lo) / ob.GRID).astype(int)
    n = np.zeros(size, int)
    for x in looks:
        ij = np.unique(((r.deep(x) - lo) / ob.GRID).astype(int), axis=0)        # inside the outline, or no such ray
        ij = ij[((ij >= 0) & (ij < size)).all(1)]
        n[ij[:, 0], ij[:, 1]] += 1
    g = np.stack(np.meshgrid(*(np.arange(k) for k in size), indexing="ij"), -1).reshape(-1, 2) * ob.GRID + ob.GRID / 2 + lo
    mouth = (r.inner(g) > MOUTH_M).reshape(size)
    return (n[mouth] >= ARM_VOTES).sum() >= DEEP_SHARE * max(1, mouth.sum())


def ring(seeds, looks, grid=ob.GRID, arm=None):
    """(Ring, figures) of one seed or two together; figures["why"] is empty when they are a rim around an opening. looks:
    [(camera centre, its raw depth points (n, 3))]; arm: the arm's pictures (armdepth.keep), which look in from above."""
    hs = [s.height for s in seeds]
    level = max(hs)
    f = dict(tops_mm=round((max(hs) - min(hs)) * 1000, 1), why="")
    if max(hs) - min(hs) > LEVEL_M:
        return None, dict(f, why="tops at two levels")
    P = np.concatenate([np.concatenate([s.P, s.Q]) for s in seeds])
    top = P[P @ seeds[0].plane[0] + seeds[0].plane[1] > level - RIM_M]
    if level < DEEP_M + RIM_M or len(top) < 10:
        return None, dict(f, why="too low")
    r = Ring(top, seeds[0].plane, level)
    lo, hi = r.c.min(0), r.c.max(0)
    g = np.stack(np.meshgrid(*(np.arange(a, b, grid) + grid / 2 for a, b in zip(lo, hi)), indexing="ij"), -1)
    mouth = (r.inner(g.reshape(-1, 2)) > MOUTH_M).reshape(g.shape[:2])
    f["mouth_cm2"] = round(float(mouth.sum()) * grid * grid * 1e4, 1)
    if mouth.sum() * grid * grid < ob.MIN_AREA:
        return None, dict(f, why="no room for an opening")

    def cells(uv):
        m = np.zeros(mouth.shape, bool)
        ij = np.floor((uv - lo) / grid).astype(int)
        ij = ij[((ij >= 0) & (ij < mouth.shape)).all(1)]
        m[ij[:, 0], ij[:, 1]] = True
        return m & mouth
    a = np.concatenate([np.linspace(p, q, max(2, int(np.linalg.norm(q - p) / grid)), endpoint=False)
                        for p, q in zip(r.c, np.roll(r.c, -1, 0))])
    # by the raw depth, whosever it is: the fused surface smears a rim inwards
    raw = np.concatenate([X[r.height(X) > level - RIM_M] for _, X in looks])
    for _, X in looks:
        h = r.height(X)
        h = h[(abs(h - level) < RIM_M) & (r.inner(X @ r.axes) > -MOUTH_M)]
        r.top = max(r.top, float(np.percentile(h, 98)) if len(h) >= MIN_PX else 0.0)
    near = lambda X, m: round(float((cKDTree(X @ r.axes).query(a)[0] < m).mean()), 2) if len(X) else 0.0
    f.update(high=round(float(cells(raw @ r.axes).sum() / mouth.sum()), 2), deep=0.0, round=near(top, RIM_M))
    above = arm_looks(arm, r) if arm and f["high"] <= HIGH_SHARE and f["round"] >= ROUND_SHARE else []
    under = np.concatenate([X[(r.height(X) > STANDS[0] * level) & (r.height(X) < STANDS[1] * level)] for _, X in looks + above])
    f["stands"] = near(under, LEAN_M)
    if f["high"] <= HIGH_SHARE and f["round"] >= ROUND_SHARE and f["stands"] >= STAND_SHARE:
        deep = np.zeros(mouth.shape, bool)
        for x in looks:
            deep |= cells(r.deep(x))
        deep |= sum((cells(q) for q in map(r.deep, above)), np.zeros(mouth.shape, int)) >= ARM_VOTES
        f["deep"] = round(float(deep.sum() / mouth.sum()), 2)
    f["why"] = ("something as high as the rim inside it" if f["high"] > HIGH_SHARE else
                "no rim all round" if f["round"] < ROUND_SHARE else
                "no wall under its rim" if f["stands"] < STAND_SHARE else
                "no surface seen well below the rim" if f["deep"] < DEEP_SHARE else "")
    return r, f


def whole(sam, parts, views, log=None):
    """Whether the pictures show the seeds parts as one thing. In every view that sees two or more of them SAM is clicked
    on each one's top (sharp.segment: enlarged, points alone. A box round all of them would allow any two things as one
    mask), and a mask that holds another part links the two. One thing: linked in every fixed camera, and in
    most of all views. Where no picture shows any of them (a thing at the edge of the table) the depth alone decides."""
    says, shown = [], False
    for v in sorted(views, key=lambda v: not v["plate"]):
        seen = [p[s.id] for s in parts if s.id in (p := ob.prompts([s], v["K"], v["T"], v["w"], v["h"], v["scene_depth"],
                                                                 valid=np.asarray(v["valid"], bool)))]
        shown |= bool(seen)
        if len(seen) < 2:
            continue
        b = np.array([q[0] for q in seen])
        box = [*b[:, :2].min(0), *b[:, 2:].max(0)]
        m, _ = sharp.segment(sam, v["img"], [(box, q[1], q[2]) for q in seen], whole=True, boxes=False)
        px = [q[3].astype(int) for q in seen]
        links = np.array([[a[x[:, 1], x[:, 0]].mean() >= WHOLE_SHARE for x in px] for a in m])
        says.append((bool(v["plate"]), connected(links)))
        if says[-1] == (True, False):      # one fixed camera's no is enough
            break
    if log:
        log(f"    seeds {[s.id for s in parts]}: one thing in {sum(o for _, o in says)} of {len(says)} views "
            f"({sum(o for p, o in says if p)} of {sum(p for p, _ in says)} fixed)")
    if not says:
        return not shown
    return says[-1] != (True, False) and sum(o for _, o in says) > len(says) / 2


def connected(links):
    a = links | links.T | np.eye(len(links), dtype=bool)
    for _ in links:
        a = a @ a
    return bool(a.all())


def narrow_top(s):
    """Whether the top of seed s can be a wall's: none of it lies farther than MOUTH_M from its edge. A solid thing's top is
    no part of a rim, and on a table with 15 things most groups of four need no closer look. Not asked of one alone: the
    fused surface can smear a small cup's opening shut, and the raw depth says more."""
    P = np.concatenate([s.P, s.Q])
    ij = np.floor(P[P @ s.plane[0] + s.plane[1] > s.height - RIM_M] @ np.stack(plane_basis(s.plane[0]), 1) / s.grid).astype(int)
    ij -= ij.min(0) - 1
    m = np.zeros(ij.max(0) + 2, bool)
    m[ij[:, 0], ij[:, 1]] = True
    return ndimage.distance_transform_edt(m).max() * s.grid <= MOUTH_M


def find(seeds, looks, sam, views, walls=(), log=print, arm=None):
    """[(parts, Ring)] of the hollow things among the seeds, those of most parts first: a box's walls can be four seeds.
    walls: the clusters too thin or small for objects of their own (objects.clusters); they may be all of it."""
    seeds = [*(s for s in seeds if not s.platform), *walls]
    narrow = [s for s in seeds if narrow_top(s)]
    found, used = [], set()
    for k in range(MOST_PARTS, 0, -1):
        for g in itertools.combinations(narrow if k > 1 else seeds, k):
            ids, hs = {s.id for s in g}, [s.height for s in g]
            if max(hs) - min(hs) > LEVEL_M or ids & used or any(s.on is not g[0].on for s in g):
                continue
            r, f = ring(g, looks, arm=arm)
            if "high" in f:
                log(f"    seeds {sorted(ids)} as a hollow thing: {f}")
            if f["why"]:
                continue
            if k > 1 and not whole(sam, g, views, log):
                continue
            found.append((g, r))
            used |= ids
    return found


def join(parts, r):
    """One seed of the parts of a hollow thing, its footprint all that the rim surrounds. It has the first one's id."""
    a, g = parts[0], parts[0].grid
    lo = np.min([s.cells[1] for s in parts] + [np.floor(r.c.min(0) / g).astype(int) - 2], 0)
    hi = np.max([s.cells[1] + s.cells[0].shape for s in parts] + [np.floor(r.c.max(0) / g).astype(int) + 3], 0)
    ij = np.stack(np.meshgrid(*(np.arange(p, q) for p, q in zip(lo, hi)), indexing="ij"), -1)
    foot = (r.inner((ij.reshape(-1, 2) + 0.5) * g) > 0).reshape(ij.shape[:2])
    core = foot.copy()
    for s in parts:
        at = tuple(slice(o, o + n) for o, n in zip(s.cells[1] - lo, s.cells[0].shape))
        foot[at] |= s.cells[0]
        core[at] |= s.core_cells
    out = ob.Seed(a.id, np.concatenate([s.P for s in parts]), (foot, lo), a.plane, g)
    out.core_cells, out.level, out.on, out.ring = core, a.level, a.on, r
    return out


def holds(s):
    """Whether the rim of seed s goes round all of it but a handle. It was found at the highest tops alone: where more of the
    footprint lies outside it, beyond what the fused surface smears round a foot (objects.SPLIT_REACH), it may be one
    thing's among several, a cup's in a heap or beside a low box; divide.split tells."""
    d = s.ring.inner((np.argwhere(s.cells[0]) + s.cells[1] + 0.5) * s.grid)
    out = (d < -ob.SPLIT_REACH).sum()
    return out <= (d > 0).sum() and out * s.grid ** 2 <= HANDLE_M2


def surrounds(r, s):
    """Whether most of what was measured of seed s lies within the rim r, or as near to it as holds() counts for it."""
    return bool((r.inner(s.Q @ np.stack(ob.plane_basis(s.plane[0]), 1)) >= -ob.SPLIT_REACH).mean() > 0.5)


def outside(dep, r):
    """The depth entries [(PinView, depth, object mask, clean)] without what shows the inside: no depth there."""
    out = []
    for view, depth, om, clean in dep:
        y, x = np.nonzero(depth > 0)
        w = r.inside(view.C, view.backproject(x + 0.0, y + 0.0, depth[y, x]))
        a = np.zeros(depth.shape, bool)
        a[y[w], x[w]] = True
        out.append((view, np.where(a, 0, depth), om & ~a, clean & ~a))
    return out


def own_mask(seed, view, depth):
    """(h, w) bool: the depth pixels on the seed itself, for a camera whose picture ends before it and has no mask of it."""
    y, x = np.nonzero(depth > 0)
    out = np.zeros(depth.shape, bool)
    X = view.backproject(x + 0.0, y + 0.0, depth[y, x])
    h = seed.ring.height(X)
    w = (h > ob.DEPTH_MIN_H) & (h < seed.height + ob.DEPTH_TOP_PAD) & seed.footprint_fn(ob.DEPTH_PAD)(X)
    out[y[w], x[w]] = True
    return out


def open_up(mesh, r, looks, within=None):
    """((V, F), text): the closed mesh with its inside taken out, open at the top; (None, why not). The inner wall follows
    the outside at one distance and the floor lies at one height, both as the depth seen through the opening gives them.
    within: a second closed mesh, the outside is what both hold."""
    import open3d as o3d
    V, F = mesh
    B = np.concatenate([r.axes, r.n[:, None]], 1)                 # the plane's axes and up; a point's height is z + d
    W = V @ B + [0, 0, r.d]
    lo, hi = W.min(0), W.max(0)
    hi[2] = np.clip(hi[2], r.top, r.top + LOW_M)   # the rim is its top: the outlines alone can run on far above it
    size = hi - lo
    vox = max(VOXEL_M, float((np.prod(size + 8 * VOXEL_M) / MAX_VOXELS) ** (1 / 3)))
    lo = lo - 3.5 * vox
    ax = [np.arange(n) * vox + o for n, o in zip(np.ceil((size + 7 * vox) / vox).astype(int) + 1, lo)]
    G = np.stack(np.meshgrid(*ax, indexing="ij"), -1).astype(np.float32)
    out = np.full(G.shape[:3], np.inf, np.float32)
    for v, f in [(W, F)] + ([(within[0] @ B + [0, 0, r.d], within[1])] if within is not None else []):
        sc = o3d.t.geometry.RaycastingScene()
        sc.add_triangles(o3d.core.Tensor(v.astype(np.float32)), o3d.core.Tensor(f.astype(np.uint32)))
        out = np.minimum(out, -sc.compute_signed_distance(o3d.core.Tensor(G), nsamples=3).numpy())       # inside > 0
    # near its top the outside is the widest slice of the rim, straight up: a fitted solid rounds off or domes there
    z, solid = ax[2], out > 0
    band = np.flatnonzero((z > hi[2] - RIM_M) & (z < hi[2]))
    k = band[np.argmax(solid[:, :, band].sum((0, 1)))]
    side = solid.copy()
    side[:, :, k:] = solid[:, :, k:k + 1]
    first = int(np.argmax(solid.any((0, 1))))
    side[:, :, :first + 1] = solid[:, :, first + 1:first + 2]      # ... and goes on below, so that the floor is no wall
    e = ndimage.distance_transform_edt(np.pad(side, ((0, 0), (0, 0), (20, 20)), mode="edge"))[:, :, 20:-20]
    o = ndimage.distance_transform_edt(~side)
    wall = np.where(side, e - 0.5, 0.5 - o) * vox                  # how far inside the side walls
    out[:, :, k:] = np.minimum(wall, hi[2] - G[..., 2])[:, :, k:]
    d, h = [], []
    for C, X in looks:
        X = X[r.inside(C, X)] @ B + [0, 0, r.d]
        X = X[((X > lo) & (X < lo + vox * (np.array(side.shape) - 1))).all(1)]
        d.append(ndimage.map_coordinates(wall, ((X - lo) / vox).T, order=1))
        h.append(X[:, 2])
    d, h = np.concatenate(d), np.concatenate(h)
    up = h > hi[2] / 2                                             # the wall alone reaches up there
    t = float(np.clip(np.median(d[up]), *WALL_M)) if up.sum() >= MIN_PX else None
    low = ~up & (d > (t or WALL_M[1]) + OFF_WALL_M)
    f = float(np.median(h[low])) if low.sum() >= MIN_PX else None
    if t is None and f is None:
        return None, "neither its wall nor its floor is seen from inside"
    seen = f"wall {{}} mm ({int(up.sum())} px), floor {{}} mm ({int(low.sum())} px)"
    t = WALL_M[0] if t is None else t                              # what was not seen: the thinnest
    f = max(f, WALL_M[0]) if f is not None else t
    if f > hi[2] - DEEP_M:
        return None, "its floor is as high as its rim"
    body = np.minimum(out, np.maximum(t - wall, f - G[..., 2]))
    Vn, Fn = hull.surface_nets(body, 0.0)
    if not len(Fn):
        return None, "nothing left of it"
    return ((Vn * vox + lo - [0, 0, r.d]) @ B.T, np.ascontiguousarray(Fn)), (
        seen.format(round(t * 1000, 1), round(f * 1000, 1)))


def light(V, F):
    """The mesh in the triangles an object may have."""
    import open3d as o3d
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(V), o3d.utility.Vector3iVector(F))
    if len(F) > hull.MAX_TRIS:
        m = m.simplify_quadric_decimation(hull.MAX_TRIS)
    m.remove_degenerate_triangles()
    m.remove_unreferenced_vertices()
    return np.asarray(m.vertices), np.asarray(m.triangles).astype(np.int64)


def carried_down(r, foot):
    """(V, F) of the rim's outline carried down to the plane in a round, foot of its width there."""
    z = np.linspace(0, r.top, 7)
    k = foot + (1 - foot) * np.sin(z / r.top * np.pi / 2)
    mid = (r.c.min(0) + r.c.max(0)) / 2
    uv = mid + k[:, None, None] * (r.c - mid)
    P = uv @ r.axes.T + (z - r.d)[:, None, None] * r.n
    P = P.reshape(-1, 3)
    return P, ConvexHull(P).simplices.astype(np.int64)            # not turned one way: open_up does not need it


def inner_wall(r, looks):
    """What each camera sees of the inner wall: through the opening, in the upper half, where no floor is."""
    return [(C, X[r.inside(C, X) & (r.height(X) > r.top / 2)]) for C, X in looks]


def by_arm(new, old):
    """Whether the shares (near, deep, arm) say that the arm's outlines show the turned body new and no cameras speak for old
    instead: the arm holds it, and more than old; its depth is as good; and all three together are no worse."""
    over = lambda q: np.mean([np.mean(a) for a in q if len(a)])
    return (np.mean(new[2]) > max(np.mean(old[2]), ARM_HOLDS) and over(new) > over(old) and
            min(new[1], default=1) >= min([turned.ROUND_SHARE, *old[1]]))


def finish(s, r, looks, scores, inputs=None, arm=None, held=None):
    """Changes the fit's result r of the hollow seed s: its outside opened, where scores (depthcheck.scores on the whole
    held-out depth) likes that better than what the fit chose, by the judge's own margin. The outside is the fitted solid,
    the visual hull, or the rim carried down (a bowl's narrow foot is no solid the fit knows), the best one by that depth.
    The visual hull bounds the last: at a rim the depth's flying points lie some mm outside, the outlines do not. The text
    for the log. inputs (Build.fit_inputs): where the outlines and the depth don't bear out the fitted solid, a round thing's
    outside is a turned body too, and that one is taken where all of them bear it out, else unless the depth likes another
    better by the judge's margin: it alone has the outlines behind it, and this depth reads glossy things too far. arm
    (armdepth.keep): its pictures measure the wall and the floor too, and a thing they saw into is not left filled.
    held (mesh -> mesh): with its handle on, as the outlines have it; the shapes are weighed against each other so."""
    above = arm_looks(arm, s.ring) if arm else []
    s.ring.top = max(s.ring.top, arm_top(s.ring, above) or 0.0)
    seen_in = arm_saw_into(s.ring, above)
    looks_in = looks + above
    d, o = r.get("depth_check") or {}, (r.get("fixed_iou") or {}).get("shape") or {}
    lost = not r.get("accepted") and ({"shape", "hull"} <= set(d) and d["shape"]["err_mm"] > d["hull"]["err_mm"]
                                      or min(o.values(), default=1.0) < heldout.IOU_MIN)    # refused as a solid: no outside either
    fitted, hm = heldout.shape_mesh(r["res"], r["hyp"], n=28) if r.get("res") and not lost else None, r.get("hull")
    filled = fitted if r.get("accepted") else hm
    if filled is None:
        return "hollow, but it has no outside to open"
    opened = {k: open_up(m, s.ring, looks_in) for k, m in (("the fitted solid", fitted), ("the visual hull", hm)) if m is not None}
    opened.update({f"the rim down to a foot of {f:.0%}": open_up(carried_down(s.ring, f), s.ring, looks_in, hm) for f in FEET})
    borne = inputs is None or r.get("accepted") and turned.is_round(*turned.shares(*fitted, *inputs[:2]))
    if not borne and (b := turned.fit(s.P, *inputs, inside=inner_wall(s.ring, looks))) and turned.is_round(*b[1:3], weak=True):
        opened["the turned body"] = open_up(b[0], s.ring, looks_in)
    texts = {k: t for k, (m, t) in opened.items()}
    opened = {k: m for k, (m, _) in opened.items() if m is not None}
    err = {k: round(v["err_mm"], 2) for k, v in scores(dict(opened, filled=filled)).items()}
    best = min((k for k in opened if k in err), key=err.get, default=None)
    if "the turned body" in err and (err["the turned body"] < err[best] + depthcheck.MARGIN_M * 1000
                                     or turned.is_round(*turned.shares(*b[0], *inputs[:2]))):
        best = "the turned body"
    if best and inputs is not None and (a := turned.with_arm(s.P, *inputs)):
        outside = b[0] if best == "the turned body" else {"the fitted solid": fitted, "the visual hull": hm}.get(best) or carried_down(
            s.ring, next(f for f in FEET if f"{f:.0%}" in best))
        m, texts["the turned body by the arm"] = open_up(a[0], s.ring, looks_in)
        if m is not None:
            new, old = [(*turned.shares(*x, *inputs[:2]), turned.arm_shares(*x, inputs[0])) for x in ((held or (lambda x: x))(a[0]), outside)]
            if by_arm(new, old):
                best = "the turned body by the arm"
                opened[best], err[best] = m, round(scores({"x": m}).get("x", {}).get("err_mm", np.nan), 2)
    if best is None or "filled" not in err:
        return f"hollow, left filled: {texts}, held-out depth (mm) {err}"
    text = f"{texts[best]}; outside: {best}; held-out depth (mm) {err}"
    if not seen_in and err[best] + ("the turned body" not in best) * depthcheck.MARGIN_M * 1000 > err["filled"]:
        return f"hollow, left filled: {text}"
    if "the turned body" in best:
        opened[best] = open_up(turned.with_edge((a if "arm" in best else b)[0], inputs[0], inputs[2]), s.ring, looks_in)[0] or opened[best]
    r.update(accepted=False, keep="hull", union=True, hull=light(*opened[best]), describe=f"hollow, {text}",
             why="open at the top")
    return r["describe"]
