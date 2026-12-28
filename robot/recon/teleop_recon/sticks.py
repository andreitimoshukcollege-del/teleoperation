"""Handles: what stands out of a round thing's wall, a mug's handle.

The fits know bodies, and a handle is lost in each of them. Here one is added to a finished round part where two
witnesses show it: the depth (a narrow cluster of the fused surface beside the wall that is nobody else's), and the
outlines of at least two pictures, which hold those same points outside the body's own outline. Neither is enough alone:
beside every step the depth has flying points, and an outline takes in a cable or a shadow behind the thing. Nothing is
added because a thing is a mug.

The arm's pictures lie some mm beside each other, as much as a handle is thick, so each outline is first laid onto the body.
"""
import cv2
import numpy as np
import torch
from scipy import ndimage
from scipy.spatial import ConvexHull, cKDTree

from . import hull, turned

NEAR_M = 0.004        # the fused surface of a wall lies this near it (turned.ROUND_M); what is farther out may be a handle
OUT_M = 0.016         # ... and is one only where it reaches this far: beside a step up to 9 px have a wrong depth or none, 1.3 mm each
LINK_M = 0.007        # two fused points of one thing: twice the fused surface's grid (3 mm) and a bit
GAP_M = 0.012         # the same strip can part a handle from its wall
FLOOR_M = 0.010       # the plane's own points, and a cable on it, are below this
MIN_POINTS = 25       # a finger's breadth (20 mm) by 11 mm of surface on that grid
SPAN = 0.25           # a handle takes this much of the body's height: one hand's hold, no flying points in a row
ROUND_M = 0.0055      # a round part: its outline from above is this near a circle (NEAR_M, and the 1.5 mm grid an opened one is made on)
OWN_PX = 3.5          # outside the body's outline: outlines are up to 1.8 px too large, and lie on the body to turned.ROUND_PX
ON_BODY = 0.5         # an outline is laid onto the body when most of its border is on it; the rest may be the handle
SHOWN = 0.3           # a picture has a say when it shows this much of the handle beside the body
PICTURES = 2          # so many pictures' outlines hold the handle, and more than do not
THICK_M = (0.004, 0.025)      # thinner is lost in the fused surface, thicker is no handle of a thing one hand holds
VOXEL_M = 0.002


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
    """[(points (n, 3): out of the axis, across, up; the same (base); which reach far out; which way; figures)] of the clusters of the fused points Q
    that stand out of the round part b. others: [(n, 3)] the neighbours' points."""
    X = b.local(Q)
    off = np.linalg.norm(X[:, :2] - b.mid, axis=1) - b.R
    k = (off > NEAR_M) & (off < b.R) & (X[:, 2] > FLOOR_M) & (X[:, 2] < b.top + NEAR_M)
    for o in others:
        if len(o) and k.any():
            k[k] &= cKDTree(o).query(Q[k], distance_upper_bound=LINK_M)[0] > LINK_M
    i, out = np.flatnonzero(k), []
    if len(i) < MIN_POINTS:
        return out
    from scipy.sparse.csgraph import connected_components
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
        lo, hi = np.percentile(Y[far], 3, 0), np.percentile(Y[far], 97, 0)
        out.append((Y, Q[j], far, u, dict(n=int(far.sum()), gap=off[j].min(), reach=hi[0] - b.R, wide=np.ptp(np.percentile(Y[far, 1], [20, 80])),
                                          low=lo[2], high=hi[2])))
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
    the body there, and nothing hides them)."""
    X, inn, can = torch.as_tensor(P), [], []
    for v, m, ign, C, T, s in laid:
        q = (X @ T[:3, :3].T + T[:3, 3]) @ C.T
        q = q[:, :2] / q[:, 2:]
        x, y = np.rint((q - s).numpy()).astype(int).T
        ok = (b.body.seen_off(q, C, T)[0][0] > OWN_PX).numpy() & (x >= 0) & (y >= 0) & (x < v.w) & (y < v.h)
        ok[ok] &= ~ign[y[ok], x[ok]]
        can.append(ok)
        inn.append(np.where(ok, m[y.clip(0, v.h - 1), x.clip(0, v.w - 1)], False))
    return np.array(inn).reshape(-1, len(P)), np.array(can).reshape(-1, len(P))


def piece(b, laid, Y, far, u, wide):
    """(V, F) (plane frame) of a handle: the depth's points Y from the side, closed, as thick as they spread, less what the outlines do not hold."""
    l0, g = np.median(Y[far, 1]), VOXEL_M
    lo = np.array([b.R - NEAR_M, l0 - wide / 2, 0]) - 2 * g
    n = np.ceil((np.array([np.percentile(Y[far, 0], 97), l0 + wide / 2, Y[:, 2].max()]) - lo) / g).astype(int) + 3
    on = abs(Y[:, 1] - l0) < wide / 2 + g
    ij = np.floor((Y[on][:, [0, 2]] - lo[[0, 2]]) / g).astype(int)
    ij = ij[((ij >= 0) & (ij < n[[0, 2]] - 2)).all(1)]
    side = np.zeros(n[[0, 2]], np.uint8)
    side[ij[:, 0], ij[:, 1]] = 1
    side = cv2.morphologyEx(side, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))        # the fused surface's own gaps
    first = np.argmax(side, 0)                                      # what comes as near the wall as the strip without depth joins it
    side[(np.arange(n[0])[:, None] < first) & (first * g < GAP_M) & (np.arange(n[0])[:, None] > 1)] = 1
    G = np.stack(np.meshgrid(*(np.arange(k) * g + a + g / 2 for k, a in zip(n, lo)), indexing="ij"), -1).reshape(-1, 3)
    w = np.array([-u[1], u[0]])
    inn, can = held(b, laid, np.c_[b.mid + G[:, :1] * u + G[:, 1:2] * w, G[:, 2]])
    full = (side[:, None] > 0) & (abs(G[:, 1] - l0) < wide / 2).reshape(n) & (inn.sum(0) >= 0.5 * can.sum(0)).reshape(n)
    lab, k = ndimage.label(full)
    if not k:
        return None
    full = lab == np.bincount(lab[lab > 0]).argmax()
    V, F = hull.surface_nets(ndimage.gaussian_filter(np.pad(full, 2).astype(np.float32), 0.6) - 0.5, 0.0)
    V = (V - 1.5) * g + lo
    return np.c_[b.mid + V[:, :1] * u + V[:, 1:2] * w, V[:, 2]], np.asarray(F, np.int64)


def handle(mesh, Q, others, sil, Tbp):
    """((V, F), text): the round part's mesh with its handle; (None, why not). Q: the fused surface's points, others: the
    neighbours', sil: [(PinView, mask, ignore)], all in base, Tbp base <- plane frame."""
    b = Round(mesh[0], Tbp)
    if b.miss > ROUND_M:
        return None, ""
    found = [c for c in standing_out(b, Q, others) if c[4]["gap"] < GAP_M and THICK_M[0] < c[4]["wide"] < THICK_M[1]
             and c[4]["high"] - c[4]["low"] > SPAN * b.top]
    if not found:
        return None, ""
    laid, best, said = lay_on(b, sil), None, []
    for Y, P, far, u, f in found:
        inn, can = held(b, laid, b.local(P[far]) - np.r_[u, 0] * NEAR_M)         # the fused surface ends some mm too far out
        k = can.mean(1) > SHOWN
        yes = inn[k].sum(1) > 0.5 * can[k].sum(1)
        said.append(f"{f['reach'] * 1000:.0f} mm out, {f['wide'] * 1000:.0f} thick, in {yes.sum()} of {len(yes)} outlines")
        if yes.sum() >= PICTURES and 2 * yes.sum() > len(yes) and (best is None or f["n"] > best[4]["n"]):
            best = (Y, far, u, f["wide"], f)
    m = best and piece(b, laid, *best[:4])
    if not m:
        return None, "no handle: " + "; ".join(said)
    V, F = mesh
    return (np.vstack([V, m[0] @ b.T[:3, :3].T + b.T[:3, 3]]), np.vstack([F, m[1] + len(V)])), "handle: " + "; ".join(said)
