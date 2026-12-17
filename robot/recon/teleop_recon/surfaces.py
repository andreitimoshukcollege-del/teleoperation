"""Support surfaces: planes fitted to the fused surface (ADR 0040 amendment 3 item 1).

Planes are found by sequential RANSAC (seeded) on the TSDF mesh's vertices with normal agreement. The primary support
surface is the largest roughly horizontal plane by inlier area within the arm's reach; the workspace box is cropped
by height above it. A support part is the plane's observed 1 cm cells (measured), plus the holes they enclose and the
objects' footprints (completed).
"""
import numpy as np
from scipy import ndimage

from .geom import plane_basis

REACH_M = 0.55           # horizontal distance from the base axis that counts as "within reach"
HORIZONTAL_COS = np.cos(np.radians(25))
CELL = 0.01
CONVEX_SOLIDITY = 0.75   # a support region at least this share of its convex hull is completed to the hull (a table's
                         # edge notched where a cable, the robot or a column hid it); a less convex one is kept as seen


SEE_THROUGH_M = 0.03     # a measured point this far below the support: the camera saw through the plane there ...
SEE_THROUGH_HITS = 3     # ... and a cell crossed this often is free (not completed: past the table's edge)
GRID_MARGIN_M = 0.25     # the support grid reaches this far past the plane's inliers
RECT_FILL = 0.85          # ... and one filling at least this share of its minimum-area rectangle becomes that rectangle
                         # (a table: straight edges and square corners rather than the hull of what the cameras saw)


def fit_lsq(P):
    c = P.mean(0)
    _, _, vt = np.linalg.svd(P - c, full_matrices=False)
    n = vt[2]
    if n[2] < 0:
        n = -n
    return n, -float(n @ c)


def ransac_planes(P, N, rng, max_planes=6, tol=0.006, min_inliers=2000, iters=400, normal_cos=0.85, sample=200_000):
    """[(n, d, inlier mask over P)] largest first; n oriented +z-ish (or toward +x for vertical planes)."""
    idx_all = np.arange(len(P))
    if len(P) > sample:
        idx_all = np.sort(rng.choice(len(P), sample, replace=False))
    Ps, Ns = P[idx_all], N[idx_all]
    free = np.ones(len(Ps), bool)
    out = []
    scale = len(P) / max(len(Ps), 1)
    for _ in range(max_planes):
        cand = np.flatnonzero(free)
        if len(cand) * scale < min_inliers:
            break
        best, bn, bd = 0, None, None
        for _ in range(iters):
            i = rng.choice(cand, 3, replace=False)
            n = np.cross(Ps[i[1]] - Ps[i[0]], Ps[i[2]] - Ps[i[0]])
            nn = np.linalg.norm(n)
            if nn < 1e-9:
                continue
            n /= nn
            d = -n @ Ps[i[0]]
            inl = free & (np.abs(Ps @ n + d) < tol) & (np.abs(Ns @ n) > normal_cos)
            c = int(inl.sum())
            if c > best:
                best, bn, bd = c, n, d
        if bn is None or best * scale < min_inliers:
            break
        inl = free & (np.abs(Ps @ bn + bd) < tol) & (np.abs(Ns @ bn) > normal_cos)
        n, d = fit_lsq(Ps[inl])
        if abs(n[2]) < 0.5 and n[0] < 0:
            n, d = -n, -d
        full = (np.abs(P @ n + d) < tol) & (np.abs(N @ n) > normal_cos)
        out.append((n, d, full))
        free &= ~((np.abs(Ps @ n + d) < tol * 1.5))
    return out


def cell_area(P, n, cell=CELL):
    if len(P) == 0:
        return 0.0
    u, v = plane_basis(n)
    ij = np.floor(np.stack([P @ u, P @ v], 1) / cell).astype(np.int64)
    return len(np.unique(ij, axis=0)) * cell * cell


def primary_support(planes, P, reach=REACH_M):
    """Index of the primary support plane: horizontal, largest inlier area within reach of the base axis."""
    best, bi = 0.0, None
    r = np.hypot(P[:, 0], P[:, 1])
    for k, (n, d, inl) in enumerate(planes):
        if n[2] < HORIZONTAL_COS:
            continue
        a = cell_area(P[inl & (r < reach)], n)
        if a > best:
            best, bi = a, k
    return bi, best


def height(P, n, d):
    return P @ n + d


class Support:
    """A plane part: observed cells and the completed ones, as a grid mesh on the plane."""

    def __init__(self, name, n, d, P_inliers, box_mask_fn=None, cell=CELL):
        self.name, self.n, self.d, self.cell = name, np.asarray(n, float), float(d), cell
        self.u, self.v = plane_basis(self.n)
        self.o = -self.d * self.n
        uv = np.stack([(P_inliers - self.o) @ self.u, (P_inliers - self.o) @ self.v], 1)
        # a margin around what was seen: room for a hidden corner the rectangle completion brings back
        m = int(np.ceil(GRID_MARGIN_M / cell))
        self.ij0 = np.floor(uv.min(0) / cell).astype(int) - m
        ij1 = np.floor(uv.max(0) / cell).astype(int) + m + 1
        self.shape = tuple(ij1 - self.ij0)
        ij = np.floor(uv / cell).astype(int) - self.ij0
        cnt = np.zeros(self.shape, int)
        np.add.at(cnt, (ij[:, 0], ij[:, 1]), 1)
        self.observed = cnt >= 2
        self.box_mask_fn = box_mask_fn
        self.completed = np.zeros(self.shape, bool)
        self.free = np.zeros(self.shape, bool)

    def see_through(self, C, P, below_m=SEE_THROUGH_M, min_hits=SEE_THROUGH_HITS):
        """Mark the cells a camera saw through: P (n, 3) measured points from a camera at C (3,); a point more than
        below_m under the plane means its ray crossed the plane where there is no surface (past a table's edge).
        Cells crossed at least min_hits times (over all calls) are free: never completed."""
        C, P = np.asarray(C, float), np.asarray(P, float)
        hc, hp = C @ self.n + self.d, P @ self.n + self.d
        sel = (hp < -below_m) & (hc > 0)
        if not sel.any():
            return
        t = hc / (hc - hp[sel])
        X = C + t[:, None] * (P[sel] - C)
        uv = np.stack([(X - self.o) @ self.u, (X - self.o) @ self.v], 1)
        ij = np.floor(uv / self.cell).astype(int) - self.ij0
        ok = (ij[:, 0] >= 0) & (ij[:, 0] < self.shape[0]) & (ij[:, 1] >= 0) & (ij[:, 1] < self.shape[1])
        if not hasattr(self, "_hits"):
            self._hits = np.zeros(self.shape, int)
        np.add.at(self._hits, (ij[ok, 0], ij[ok, 1]), 1)
        self.free = self._hits >= min_hits

    def cell_centres(self):
        I, J = np.meshgrid(np.arange(self.shape[0]), np.arange(self.shape[1]), indexing="ij")
        uu, vv = (I + self.ij0[0] + 0.5) * self.cell, (J + self.ij0[1] + 0.5) * self.cell
        return self.o + uu[..., None] * self.u + vv[..., None] * self.v

    def finish(self, footprints=()):
        """Keep the largest observed region; holes it encloses and object footprints on it become completed."""
        obs = ndimage.binary_opening(self.observed, iterations=1) | self.observed & ndimage.binary_erosion(self.observed)
        lab, nl = ndimage.label(obs)
        if nl:
            ar = np.bincount(lab.ravel())
            ar[0] = 0
            keep = lab == ar.argmax()
            # other regions over 2 % of the main one stay too (a table seen in two pieces)
            for k in np.flatnonzero(ar > 0.02 * ar.max()):
                keep |= lab == k
            self.observed &= keep
        foot = np.zeros(self.shape, bool)
        C = self.cell_centres()
        for fp in footprints:
            foot |= fp(C)
        region = ndimage.binary_fill_holes(ndimage.binary_closing(self.observed | foot, iterations=2))
        hull = convex_fill(region)
        self.solidity = float(region.sum() / max(1, hull.sum()))
        if self.solidity >= CONVEX_SOLIDITY:
            region = hull
        box = self.box_mask_fn(C) if self.box_mask_fn is not None else np.ones(self.shape, bool)
        region &= box
        rect, self.rect_fill = rect_fill(region)
        self.rectangular = bool(self.rect_fill >= RECT_FILL)
        if self.rectangular:
            region = (region | rect) & box
        self.observed &= region
        self.completed = region & ~self.observed & ~self.free

    def mesh(self):
        """Grid mesh of the kept cells: V (n,3), F (m,3) CCW seen from +n, vertex class (0 measured, 1 completed)."""
        cells = self.observed | self.completed
        I, J = np.nonzero(cells)
        vid = -np.ones((self.shape[0] + 1, self.shape[1] + 1), np.int64)
        corners = np.unique(np.concatenate([np.stack([I + a, J + b], 1) for a in (0, 1) for b in (0, 1)]), axis=0)
        vid[corners[:, 0], corners[:, 1]] = np.arange(len(corners))
        uu = (corners[:, 0] + self.ij0[0]) * self.cell
        vv = (corners[:, 1] + self.ij0[1]) * self.cell
        V = self.o + uu[:, None] * self.u + vv[:, None] * self.v
        a, b, c, d = vid[I, J], vid[I + 1, J], vid[I + 1, J + 1], vid[I, J + 1]
        F = np.concatenate([np.stack([a, b, c], 1), np.stack([a, c, d], 1)])
        if (np.cross(self.u, self.v) @ self.n) < 0:
            F = F[:, [0, 2, 1]]
        # a vertex is measured if any cell touching it is observed
        obs = np.zeros((self.shape[0] + 1, self.shape[1] + 1), bool)
        for di in (0, 1):
            for dj in (0, 1):
                obs[I + di, J + dj] |= self.observed[I, J]
        cls = np.where(obs[corners[:, 0], corners[:, 1]], 0, 1).astype(np.uint8)
        return smooth_boundary(V, F), F, cls

    def contains(self, P, tol=0.008):
        """Points on the kept part of the plane (within tol of it, over a kept cell)."""
        h = P @ self.n + self.d
        uv = np.stack([(P - self.o) @ self.u, (P - self.o) @ self.v], 1)
        ij = np.floor(uv / self.cell).astype(int) - self.ij0
        ok = (ij[:, 0] >= 0) & (ij[:, 0] < self.shape[0]) & (ij[:, 1] >= 0) & (ij[:, 1] < self.shape[1])
        cells = self.observed | self.completed
        res = np.zeros(len(P), bool)
        res[ok] = cells[ij[ok, 0], ij[ok, 1]]
        return res & (np.abs(h) < tol)


def rect_fill(mask):
    """The minimum-area rectangle around a boolean grid's True cells, as a grid (cell centres inside it), and the
    share of it the cells fill."""
    import cv2
    ij = np.argwhere(mask)
    if len(ij) < 3:
        return mask.copy(), 0.0
    box = cv2.boxPoints(cv2.minAreaRect(ij.astype(np.float32)))      # corners, in (i, j)
    c = box.mean(0)
    e1, e2 = box[1] - box[0], box[3] - box[0]
    l1, l2 = np.linalg.norm(e1), np.linalg.norm(e2)
    if l1 < 1 or l2 < 1:
        return mask.copy(), 0.0
    I, J = np.meshgrid(np.arange(mask.shape[0]), np.arange(mask.shape[1]), indexing="ij")
    X = np.stack([I, J], -1) - c
    a = np.abs(X @ (e1 / l1)) <= l1 / 2 + 0.01
    b = np.abs(X @ (e2 / l2)) <= l2 / 2 + 0.01
    rect = a & b
    return rect, float(mask.sum() / max(1, rect.sum()))


def convex_fill(mask):
    """The convex hull of a boolean grid's True cells, as a grid (cell centres inside the hull)."""
    ij = np.argwhere(mask)
    if len(ij) < 3:
        return mask.copy()
    from scipy.spatial import ConvexHull, QhullError
    try:
        h = ConvexHull(ij + 0.0)
    except QhullError:
        return mask.copy()
    I, J = np.meshgrid(np.arange(mask.shape[0]), np.arange(mask.shape[1]), indexing="ij")
    X = np.stack([I.ravel(), J.ravel()], 1) + 0.0
    inside = np.all(X @ h.equations[:, :2].T + h.equations[:, 2] <= 0.5, axis=1)
    return inside.reshape(mask.shape) | mask


def smooth_boundary(V, F, iters=10, lam=0.5, mu=-0.53):
    """Taubin smoothing of a flat grid mesh's boundary loops only (each boundary vertex towards the mean of its two
    boundary neighbours): the cells' stair steps along an edge the grid does not follow become a straight edge, and
    corners keep most of their shape. Vertices stay in the plane (they move towards points in it)."""
    V = np.array(V, float)
    E = np.sort(np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]), 1)
    u, c = np.unique(E, axis=0, return_counts=True)
    B = u[c == 1]
    if not len(B):
        return V
    deg = np.bincount(B.ravel(), minlength=len(V))
    ok = deg == 2
    for _ in range(iters):
        for f in (lam, mu):
            acc = np.zeros_like(V)
            np.add.at(acc, B[:, 0], V[B[:, 1]])
            np.add.at(acc, B[:, 1], V[B[:, 0]])
            avg = acc / np.maximum(deg, 1)[:, None]
            V[ok] += f * (avg[ok] - V[ok])
    return V
