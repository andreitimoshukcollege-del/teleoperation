"""A ball: three numbers, where on its plane it touches and its radius.

The pole of a ball lies on no outline of a camera that looks down on it, so the free radii of a turned body (turned.py)
end as low there as their smoothness likes, 1 to 4 mm under a 70 mm ball's top even from faultless pictures. A ball's
height is its width, and that is in every outline. It is taken where it costs about what the free body does: what the
cameras' places or a shadow in an outline cost, they cost both.
"""
import numpy as np
from scipy.optimize import least_squares

from . import turned

FAR_M = 0.025          # how much too far a camera may read it: three numbers can't hide in that what free radii could
LEAST = 0.5            # so much of one outline's border is on it, and turned.ROUND_SHARE of each camera's depth
COSTS = 1.6            # ... and it costs at most so many times the free body's: six of eight balls 1.5 and less, the two
#                        others keep the free body; an egg 5 % off mostly 2 to 7, less where a shadow hides what it is


def fit(P, sil, dep, Tbp):
    """((V base, F), near, deep, text, cost) of the ball on its plane, as turned.fit gives them; None without an outline."""
    Tpb = np.linalg.inv(Tbp)
    pics = [(o[0].numpy(), o[1].numpy(), v.K, v.T @ Tbp) for v, m, ign in sil
            if v.group != "wrist" and (o := turned.outline(m, ign)) is not None]
    Q = P @ Tpb[:3, :3].T + Tpb[:3, 3]
    Q = Q[Q[:, 2] > 0.004]
    if not pics or len(Q) < turned.MIN_POINTS:
        return None
    points = [(C @ Tpb[:3, :3].T + Tpb[:3, 3], X @ Tpb[:3, :3].T + Tpb[:3, 3]) for C, X in turned.on_it(dep)]
    points = points or [(-pics[-1][3][:3, :3].T @ pics[-1][3][:3, 3], Q)]       # too small for a camera's own depth
    points = [(X, (C - X) / np.linalg.norm(C - X, axis=1, keepdims=True)) for C, X in points]
    W = turned.WAYS.numpy()

    def off(x):
        """(px of each outline's pixels beyond the ball's outline, mm of each camera's depth beyond it); x in mm"""
        c, out = np.array([x[0], x[1], x[2]]) / 1000, []
        for px, _, K, T in pics:
            e = T[:3, :3] @ c + T[:3, 3]
            A = K @ (x[2] ** 2 / 1e6 * np.eye(3) - np.outer(e, e)) @ K.T        # its outline, as the lines that touch it
            b = W @ A[:2, 2]
            h = (b - np.sqrt(np.maximum(b * b - A[2, 2] * ((W @ A[:2, :2]) * W).sum(1), 0))) / A[2, 2]
            out.append((px @ W.T - h).max(1) + 0.5)
        return out, [np.linalg.norm(X + a / 1000 * D - c, axis=1) * 1000 - x[2] for a, (X, D) in zip(x[3:], points)]

    def left(x):
        out, deep = off(x)
        out = [np.where(part == 0, d, np.where(part == 1, np.maximum(d - 0.5, 0), np.minimum(d - 0.5, 0))) / turned.SIL_PX
               for d, (_, part, *_) in zip(out, pics)]
        return np.concatenate([*out, *(d / 1000 / turned.DEPTH_M * (150 / len(d)) ** 0.5 for d in deep), x[3:] / 1000 / turned.FAR_SIGMA_M])
    lo, hi = np.percentile(Q, [1, 99], axis=0) * 1000
    got = min((least_squares(left, [*(lo[:2] + hi[:2]) / 2, max(r, 6), *[3.0] * len(points)], loss="cauchy", f_scale=2, max_nfev=60,
                             bounds=([-np.inf, -np.inf, 5] + [-1e-9] * len(points), [np.inf] * 3 + [FAR_M * 1000] * len(points)))
               for r in (hi[2] / 2, np.mean(hi[:2] - lo[:2]) / 2)), key=lambda g: g.cost)
    x, (out, deep) = got.x, off(got.x)
    near = [float((abs(d[part == 0]) < turned.ROUND_PX).mean()) for d, (_, part, *_) in zip(out, pics)]
    deep = [float((abs(d) < turned.ROUND_M * 1000).mean()) for d in deep]
    return mesh(x[:3] / 1000, Tbp), near, deep, (f"a ball of {2 * x[2]:.1f} mm; on its outlines {np.round(near, 2)}, on its depth "
                                                 f"{np.round(deep, 2)}, too far by {np.round(x[3:], 1)} mm"), 2 * got.cost


def found(P, sil, dep, Tbp):
    """fit()'s ball where the object is one, or None."""
    got = fit(P, sil, dep, Tbp)
    if got is None or max(got[1]) < LEAST or min(got[2]) < turned.ROUND_SHARE:
        return None
    turned.fit(P, sil, dep, Tbp, costs=(free := []))
    return got if got[4] <= COSTS * free[0] else None


def mesh(x, Tbp, rings=turned.K - 1):
    """(V base, F) of the ball of radius x[2] that touches its plane at x[:2]: so many rings of turned.SIDES,
    an odd number so that one is its widest, and the poles."""
    W = turned.WAYS.numpy()
    n, i = len(W), np.arange(len(W))
    V = np.concatenate([np.c_[np.sin(t) * W, np.full(n, -np.cos(t))] for t in np.linspace(0, np.pi, rings + 2)[1:-1]] + [[[0, 0, -1.0], [0, 0, 1]]])
    j, top = (i + 1) % n, (rings - 1) * n
    F = [f + k * n for k in range(rings - 1) for f in (np.c_[i, j, j + n], np.c_[i, j + n, i + n])]
    F += [np.c_[j, i, np.full(n, top + n)], np.c_[i + top, j + top, np.full(n, top + n + 1)]]
    return (V * x[2] + [x[0], x[1], x[2]]) @ Tbp[:3, :3].T + Tbp[:3, 3], np.concatenate(F)
