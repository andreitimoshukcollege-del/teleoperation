"""Handles: what stands out of a round thing's wall, a mug's handle.

The fits know bodies, and a handle is lost in each of them. Here one is added to a finished round part where two witnesses
show it: the outlines of two pictures from two sides hold the same narrow piece of space beside the body, and more pictures
do so than show nothing there. Where the depth shows it too (a narrow cluster of the fused surface beside the wall that is
nobody else's), that says how thick it is. The depth alone is not enough: beside every step it has flying points. Nothing
is added because a thing is a mug.

The arm's pictures lie some mm beside each other, as much as a handle is thick, so each outline is first laid onto the body.
"""
import numpy as np
import torch
from scipy import ndimage
from scipy.sparse.csgraph import connected_components
from scipy.spatial import ConvexHull, cKDTree

from . import hull, turned

NEAR_M = 0.004        # the fused surface of a wall lies this near it (turned.ROUND_M); what is farther out may be a handle
OUT_M = 0.016         # ... and is one only where it reaches this far: beside a step up to 9 px have a wrong depth or none, 1.3 mm each
FAR_M = 0.045         # ... and no farther: two fingers and the handle itself
LINK_M = 0.007        # two fused points of one thing: twice the fused surface's grid (3 mm) and a bit
GAP_M = 0.012         # the same strip can part a handle from its wall
FLOOR_M = 0.010       # the plane's own points, and a cable on it, are below this
MIN_POINTS = 25       # a finger's breadth (20 mm) by 11 mm of surface on that grid
MIN_M = 0.010         # what the outlines hold is at least this long and high: less is their noise
SPAN = 0.25           # a handle takes this much of the body's height: one hand's hold, no flying points in a row
ROUND_M = 0.0055      # a round part: its outline from above is this near a circle (NEAR_M, and the 1.5 mm grid an opened one is made on)
OWN_PX = 3.5          # outside the body's outline: outlines are up to 1.8 px too large, and lie on the body to turned.ROUND_PX
ON_BODY = 0.5         # an outline is laid onto the body when most of its border is on it; the rest may be the handle
PICTURES = 2          # so many pictures' outlines hold the handle, ...
HELD = 0.6            # ... more than half of those that would show it: 2 of 3
SIDES = 30            # ... and two of them look from directions this far apart (degrees): one shadow, or one thing behind it, is not in both
THICK_M = (0.004, 0.030)      # thinner is lost, thicker is no handle of a thing one hand holds (two outlines leave it up to half too thick)
VOXEL_M = 0.0025


class Round:
    """A round part (V base) in its plane's frame: the axis (uv), radius R, height top; body: the same as a turned.Body."""

    def __init__(self, V, Tbp):
        self.T = np.asarray(Tbp, float)
        X = self.local(V)
        c = X[ConvexHull(X[:, :2]).vertices, :2]
        g = np.r_[0, np.cumsum(np.linalg.norm(np.roll(c, -1, 0) - c, axis=1))]
        c = np.stack([np.interp(np.linspace(0, g[-1], 90, endpoint=False), g, np.r_[a, a[0]]) for a in c.T], 1)
        A = np.c_[2 * c, np.ones(len(c))]
        x = np.linalg.lstsq(A, (c ** 2).sum(1), rcond=None)[0]
        self.mid, self.R, self.top = x[:2], float(np.sqrt(x[2] + x[:2] @ x[:2])), float(X[:, 2].max())
        self.miss = float(abs(np.linalg.norm(c - self.mid, axis=1) - self.R).max())
        rho, z = np.linalg.norm(X[:, :2] - self.mid, axis=1), np.linspace(X[:, 2].min(), self.top, turned.K)
        r = np.array([rho[abs(X[:, 2] - a) <= (z[1] - z[0]) / 2 + 1e-9].max(initial=0) for a in z])
        r = np.interp(z, z[r > 0], r[r > 0])
        self.body = turned.Body(torch.as_tensor(np.r_[self.mid, (z[0] + z[-1]) / 2, 0, 0, z[-1] - z[0], r])[None],
                                torch.tensor([[[0, 0, 1.0], [1, 0, 0], [0, 1, 0]]], dtype=torch.float64))

    def local(self, V):
        return (np.asarray(V, float) - self.T[:3, 3]) @ self.T[:3, :3]


def standing_out(b, Q, others):
    """[(points (n, 3) (base), which way (uv), how far across that way its middle lies, how thick, how far out)] of what may be a handle
    among the fused points Q beside the round part b. others: [(n, 3)] the neighbours' points."""
    X = b.local(Q)
    off = np.linalg.norm(X[:, :2] - b.mid, axis=1) - b.R
    k = (off > NEAR_M) & (off < b.R) & (X[:, 2] > FLOOR_M) & (X[:, 2] < b.top + NEAR_M)
    for o in others:
        if len(o) and k.any():
            k[k] &= cKDTree(o).query(Q[k], distance_upper_bound=LINK_M)[0] > LINK_M
    i, out = np.flatnonzero(k), []
    if len(i) < MIN_POINTS:
        return out
    t = cKDTree(Q[i])
    _, lab = connected_components(t.sparse_distance_matrix(t, LINK_M), directed=False)
    for c in np.flatnonzero(np.bincount(lab) >= MIN_POINTS):
        j = i[lab == c]
        far = off[j] > OUT_M
        if far.sum() < MIN_POINTS:
            continue
        u = X[j[far], :2].mean(0) - b.mid
        u /= np.linalg.norm(u)
        Y = np.stack([(X[j, :2] - b.mid) @ u, (X[j, :2] - b.mid) @ [-u[1], u[0]], X[j, 2]], 1)
        wide = np.ptp(np.percentile(Y[far, 1], [20, 80]))
        if off[j].min() < GAP_M and THICK_M[0] < wide < THICK_M[1] and np.ptp(np.percentile(Y[far, 2], [3, 97])) > SPAN * b.top:
            out.append((Q[j], u, float(np.median(Y[far, 1])), float(wide), float(np.percentile(Y[far, 0], 97))))
    return out


def lay_on(b, sil):
    """[(PinView, mask, ignore, camera, camera <- plane, shift (px))] of the outlines whose border fits the body once shifted."""
    out = []
    for v, m, ign in sil:
        o = turned.outline(m, ign)
        if o is None:
            continue
        p, C, T, s = o[0][o[1] == 0], torch.as_tensor(v.K + 0.0), torch.as_tensor(v.T @ b.T), torch.zeros(2, dtype=torch.float64)
        f = lambda s: b.body.seen_off(p + s, C, T)[0][0] + 0.5
        for _ in range(8):
            e = f(s)
            J = torch.stack([(f(s + torch.tensor(q, dtype=torch.float64)) - e) / 0.5 for q in ([0.5, 0.0], [0.0, 0.5])], 1)
            w = 1 / (1 + (e / 2) ** 2)
            s = (s + torch.linalg.lstsq(J * w[:, None], -e * w).solution.clamp(-3, 3)).clamp(-9, 9)
        if s.abs().max() < 9 and float((f(s).abs() < turned.ROUND_PX).double().mean()) >= ON_BODY:
            out.append((v, m, ign, C, T, s))
    return out


def held(b, laid, P):
    """((pictures, n) whether an outline holds the points P (plane frame), (pictures, n) whether it can say so: they lie beside
    the body there, and nothing hides them). Only for the points that PICTURES outlines hold, the body's own part included."""
    X, at = torch.as_tensor(P), []
    for v, m, ign, C, T, s in laid:
        q = (X @ T[:3, :3].T + T[:3, 3]) @ C.T
        q = q[:, :2] / q[:, 2:]
        x, y = np.rint((q - s).numpy()).astype(int).T
        ok = (x >= 0) & (y >= 0) & (x < v.w) & (y < v.h)
        x, y = x.clip(0, v.w - 1), y.clip(0, v.h - 1)
        at.append((q, ok & ~ign[y, x], ok & m[y, x], C, T))
    some = np.sum([a[2] for a in at], 0) >= PICTURES              # the rest is quickly out: seen_off takes the time
    can = np.array([a[1] & some for a in at])
    for c, (q, _, _, C, T) in zip(can, at):
        if c.any():
            c[c] = (b.body.seen_off(q[c], C, T)[0][0] > OWN_PX).numpy()
    return can & [a[2] for a in at], can


def by_outlines(b, laid, X, seen):
    """Which of the points X (plane frame) two witnesses hold: PICTURES outlines and HELD of those that would show it, two of
    them SIDES apart or the depth with them (seen: its points, plane frame)."""
    inn, can = held(b, laid, X)
    ways = torch.stack([-T[:3, :3].T @ T[:3, 3] for *_, T, _ in laid]).numpy() - [*b.mid, b.top / 2]
    ways /= np.linalg.norm(ways, axis=1)[:, None]
    two = cKDTree(seen).query(X, distance_upper_bound=LINK_M)[0] < LINK_M if len(seen) else np.zeros(len(X), bool)
    for i, k in zip(*np.nonzero(np.triu(ways @ ways.T < np.cos(np.radians(SIDES))))):
        two |= inn[i] & inn[k]
    return two & (inn.sum(0) >= PICTURES) & (inn.sum(0) >= HELD * can.sum(0))


def figures(b, Y):
    """(how far out, thick, high (m), whether that is a handle) of the points Y (out of the axis, across, up)."""
    out, thick, high = np.percentile(Y[:, 0], 97) - b.R, np.ptp(np.percentile(Y[:, 1], [10, 90])) + VOXEL_M, np.ptp(np.percentile(Y[:, 2], [3, 97]))
    return out, thick, high, (out > OUT_M and THICK_M[0] < thick < THICK_M[1] and high > SPAN * b.top and Y[:, 0].min() - b.R < GAP_M + 2 * VOXEL_M)     # the opening takes a grid step at each end


def handle(mesh, Q, others, sil, Tbp):
    """((V, F), text): the round part's mesh with its handle; (None, why not). Q: the fused surface's points, others: the
    neighbours', sil: [(PinView, mask, ignore)], all in base, Tbp base <- plane frame."""
    b = Round(mesh[0], Tbp)
    if b.miss > ROUND_M or len(laid := lay_on(b, sil)) < PICTURES:
        return None, ""
    side = np.arange(-b.R - FAR_M, b.R + FAR_M, VOXEL_M)
    G = np.stack(np.meshgrid(side, side, np.arange(FLOOR_M, b.top, VOXEL_M), indexing="ij"), -1)
    rho = np.linalg.norm(G[..., :2], axis=3)
    full = (rho > b.R + NEAR_M) & (rho < b.R + FAR_M)
    seen = standing_out(b, Q, others)
    full[full] = by_outlines(b, laid, G[full] + [*b.mid, 0], np.concatenate([b.local(s[0]) for s in seen] or [np.zeros((0, 3))]))
    lab, n = ndimage.label(ndimage.binary_opening(full))
    found = []
    for k in np.flatnonzero(np.bincount(lab.ravel(), minlength=n + 1)[1:] * VOXEL_M ** 3 > THICK_M[0] * MIN_M ** 2) + 1:
        X = G[lab == k]
        u = X[:, :2].mean(0) / np.linalg.norm(X[:, :2].mean(0))
        for _, w, at, thick, out in seen:                         # the depth says better which way, how thick, how far
            if w @ u > 0.9:
                u, X = w, X[(abs(X[:, :2] @ [-w[1], w[0]] - at) < thick / 2) & (X[:, :2] @ w < out)]
        Y = np.stack([X[:, :2] @ u, X[:, :2] @ [-u[1], u[0]], X[:, 2]], 1)
        if len(Y) and figures(b, Y)[3]:
            found.append((len(Y), Y, u))
    if not found:
        return None, ""
    _, Y, u = max(found, key=lambda x: x[0])
    lo = np.r_[b.R - 2 * NEAR_M, Y[:, 1:].min(0)] - VOXEL_M       # the same in a grid of its own, joined to the wall
    ijk = np.rint((Y - lo) / VOXEL_M).astype(int)
    full = np.zeros(ijk.max(0) + 2, bool)
    full[tuple(ijk.T)] = True
    full = ndimage.binary_closing(np.pad(full, 2))[2:-2, 2:-2, 2:-2]
    first = np.argmax(full, 0)                                    # as near the wall as the strip that no outline tells joins it
    full |= (np.arange(len(full))[:, None, None] < first) & (np.arange(len(full))[:, None, None] > 0) & (first * VOXEL_M < 2 * NEAR_M + GAP_M + 3 * VOXEL_M)
    V, F = hull.surface_nets(ndimage.gaussian_filter(np.pad(full, 2).astype(np.float32), 0.6) - 0.5, 0.0)
    V = (V - 2) * VOXEL_M + lo
    V = np.c_[b.mid + V[:, :1] * u + V[:, 1:2] * [-u[1], u[0]], V[:, 2]] @ b.T[:3, :3].T + b.T[:3, 3]
    text = "handle: {:.0f} mm out, {:.0f} thick, {:.0f} high".format(*(1000 * x for x in figures(b, Y)[:3]))
    return (np.vstack([mesh[0], V]), np.vstack([mesh[1], np.asarray(F, np.int64) + len(mesh[0])])), text
