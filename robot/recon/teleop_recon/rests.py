"""What a thing rests on.

The height map finds things on a flat level: what rises over it in the same cluster is taken to stand on it
(objects.platform_split), and what divide.py tells apart stands on what reaches under it. A thing close beside a board or a
bowl passes both, its lower part is never looked for, and every shape made of it ends in the air at the level's height.
beside() asks where the level itself was seen: a thing whose middle is not over it cannot stand on it, unless it hides that
part of the level itself. Then the base's own side goes on straight under it (goes_on), and it stays where it is."""
import cv2
import numpy as np
from scipy import ndimage

from . import objects as ob

SIDE_M = 0.004          # a point this high over what bears a thing is the thing's
LOW_M = 0.02            # the depth of the table itself lies no lower than this
FLAT_M = 0.006          # a base's points this near the level are its top (objects.PLATFORM_BAND)
CLEAR_M = 0.008         # ... but not within this of the thing: its own lower side
SEEN = 40               # the top was seen: so many points of it
OFF_M = 0.005           # the thing's middle lies this far outside the top ...
OVER = 1 / 3            # ... with no more than this share of the thing over it
LOWER = 10              # and so many depth points under it, or within a cell of it, lie lower than the level: no base there
BAND_M, STEP_M = 0.004, 0.005       # a base's upright side is a line in plan, so wide; looked at in steps so long
STRIP_M = 0.0052        # less height than this between SIDE_M and FLAT_M shows too little of a side to follow it (a level measures
                        # 1 to 2 mm high: at 4 mm, things flush with a base of 13 mm were taken for things beside it)
SIDE, GOES_ON = 6, 4    # so many steps of it beside the thing, and so many under the thing: it stands on that base


def _at(X, plane, s):
    """The cells (n, 2) of the points X in the grid of seed s, from its corner."""
    u, v = ob.plane_basis(plane[0])
    return np.floor(np.stack([X @ u, X @ v], 1) / s.grid).astype(int) - s.cells[1]


def goes_on(A, B):
    """Whether a straight side in plan among the points A (n, 2) goes on among the points B: a base's own under what stands on it,
    flush with its edge or over it. Things that are only side by side have none, unless their faces are aligned."""
    if not len(A) or not len(B):
        return False
    X = np.concatenate([A, B])
    for w in np.arange(0, np.pi, np.pi / 90):
        c, t = X @ [np.cos(w), np.sin(w)], X @ [-np.sin(w), np.cos(w)]
        t = np.floor((t - t.min()) / STEP_M).astype(int)
        for part in (0, 0.5):
            k = np.floor((c - c.min()) / BAND_M + part).astype(int)
            a, b = np.zeros((2, k.max() + 1, t.max() + 1), bool)
            a[k[:len(A)], t[:len(A)]] = b[k[len(A):], t[len(A):]] = True
            near = np.pad(a | b, ((0, 0), (1, 1)))
            near = (near[:, :-2] | near[:, 1:-1] | near[:, 2:])         # a gap of two steps is none
            run, n = ndimage.label(near, [[0, 0, 0], [1, 1, 1], [0, 0, 0]])
            if ((np.bincount(run[a], minlength=n + 1) >= SIDE) & (np.bincount(run[b], minlength=n + 1) >= GOES_ON)).any():
                return True
    return False


def under(s, raw):
    """None where seed s stands on s.on, or the depth does not say; else (which of some points are over or under s and not the
    other's, its raw points under the level, how far (m) its middle lies outside the top of that). raw: the fixed cameras' depth points, the table's too."""
    b, plane, pad = s.on, s.plane, 60
    core = np.pad(s.core_cells, pad)
    P = b.P[abs(b.P @ plane[0] + plane[1]) < FLAT_M]
    size, off = core.shape, ndimage.distance_transform_edt(~core) * s.grid
    top = np.zeros(size, np.uint8)
    ij = _at(P, plane, s) + pad
    ij = ij[((ij >= 0) & (ij < size)).all(1)]
    ij = ij[off[tuple(ij.T)] > CLEAR_M]
    top[tuple(ij.T)] = 1
    opened = ndimage.binary_opening(top)            # single points are flying ones
    top = opened if opened.any() else top
    if len(ij) < SEEN or not core.any() or b.plane[1] - plane[1] < SIDE_M + FLAT_M + STRIP_M:
        return None
    hull = np.zeros(size, np.uint8)
    cv2.fillConvexPoly(hull, cv2.convexHull(np.argwhere(top)[:, ::-1].astype(np.int32)), 1)
    out = ndimage.distance_transform_edt(hull == 0) * s.grid
    i, j = np.argwhere(core).mean(0).round().astype(int)
    if out[i, j] < OFF_M or hull[core].mean() > OVER:
        return None

    def its(X):
        ij = _at(X, plane, s) + pad
        ok = ((ij >= 0) & (ij < size)).all(1)
        ok[ok] = (off[tuple(ij[ok].T)] <= CLEAR_M) & (hull[tuple(ij[ok].T)] == 0)
        return ok
    low = lambda X: X[(X @ plane[0] + plane[1] < -FLAT_M) & (X @ b.plane[0] + b.plane[1] > SIDE_M / 2)]
    Q = raw[its(raw) & (raw @ plane[0] + plane[1] < -FLAT_M)]
    if len(low(np.concatenate([b.P[its(b.P)], Q]))) < LOWER:
        return None
    plan, A = np.stack(ob.plane_basis(plane[0]), 1), low(np.concatenate([b.P, b.Q, Q]))
    k = its(A)
    return None if goes_on(A[~k] @ plan, A[k] @ plan) else (its, Q, out[i, j])


def _made(s, P, cells, plane, Q):
    """Seed s made again of these points and cells, on this plane."""
    a = ob.Seed(s.id, P, cells, plane, s.grid)
    a.add_measured(Q)
    for k in ("P", "h", "top", "centre", "height", "core", "cells", "core_cells", "plane", "Q"):
        setattr(s, k, getattr(a, k))


def _without(b, its):
    """Seed b without the points and cells that are its()."""
    (c, i0), (n, d), P, Q = b.cells, b.plane, b.P[~its(b.P)], b.Q
    u, v = ob.plane_basis(n)
    I, J = np.nonzero(c)
    X = ((I + i0[0] + 0.5) * b.grid)[:, None] * u + ((J + i0[1] + 0.5) * b.grid)[:, None] * v - d * n
    c, gone = c.copy(), its(X)
    c[I[gone], J[gone]] = False
    if c.any() and len(P):
        _made(b, P, (c, i0), b.plane, Q[~its(Q)] if len(Q) else Q)


def beside(seeds, raw, log=print):
    """The numbers of the seeds that stand beside what they were taken to stand on: put down on what that one stands on, with
    the points under the old level, and what bears nothing any more is no platform."""
    moved = []
    kept = lambda b: hasattr(b, "name")     # a re-scan's kept part (keep.as_seed): its level is its highest point, no flat top's
    for s in sorted(seeds, key=lambda s: s.level):
        while s.on is not None and not kept(s.on) and all(getattr(a, "slab", None) is None and not a.colour_only for a in (s, s.on)) and (got := under(s, raw)):
            b, (its, Q, off) = s.on, got
            up, side = float(b.plane[1] - s.plane[1]), lambda X: X[X @ b.plane[0] + b.plane[1] > SIDE_M]
            P = b.P[its(b.P) & (b.P @ s.plane[0] + s.plane[1] < -FLAT_M)]
            if any(o is b for o in seeds):
                _without(b, its)
            _made(s, np.concatenate([s.P, side(P)]), s.cells, b.plane, np.concatenate([s.Q, side(Q)]))
            s.on, s.level, s.top_m = b.on, b.level, s.top_m and s.top_m + up
            if any(o is b for o in seeds) and not any(o.on is b for o in seeds):
                b.platform, b.top_m = False, None
            log(f"    object {s.id} stands beside object {b.id}, not on it: its middle is {off * 1000:.0f} mm outside the top "
                f"seen of that, {len(P) + len(Q)} points lie lower there; put down by {up * 1000:.0f} mm")
            moved.append(s.id)
    for s in sorted(seeds, key=lambda s: s.level) if moved else ():
        s.level = 0 if s.on is None else s.on.level + 1
    return set(moved)


def levels_down(seeds, shown, log=print):
    """The numbers of the stack levels whose lower neighbour becomes no part, because no fixed camera shows it (shown): they
    reach down to what that one lies on, instead of ending in the air over it."""
    moved = []
    slab = lambda s: getattr(s, "slab", None) is not None
    for s in sorted(filter(slab, seeds), key=lambda s: s.level):
        while shown(s) and slab(b := s.on) and not shown(b):
            up = float(b.plane[1] - s.plane[1])
            s.plane, s.height, s.h, s.slab.base = b.plane, s.height + up, s.h + up, b.slab.base
            s.on, s.level, s.top_m = b.on, b.level, s.top_m and s.top_m + up
            log(f"    object {s.id} is a level over object {b.id}, which no fixed camera shows: it reaches down, {up * 1000:.0f} mm")
            moved.append(s.id)
    return moved
