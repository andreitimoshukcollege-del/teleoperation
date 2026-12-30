"""The same thing made twice: a part that lies inside another part.

Two bodies can't fill the same space, so where more than half of a part's body lies inside another part, both are the same
thing. It happens where a cluster was divided (divide.py, objects.split_regions, stack.py) and one piece's outline then took
in the whole thing all the same: a mallet's handle was a part, and lay inside the mallet. Only the parts as they are made
show it: an outline that holds another one can also be of what stands behind it, and a raw surface has its form only here.

What stands on a thing or in it stays: a bin's body is its walls, and the room they hold is no part of it. Two different
things sink into each other by the errors of their shapes: by 0.17 of the smaller one and less on 29 known tables and the
lab's five scenes, but for one pair of boxes at 0.39. The things made twice that this finds have 0.76 and more; two of them
have 0.35 and 0.42, and stay.
"""
import numpy as np

SAME = 0.5          # more of a part's body than this lies inside another: one thing
STEP_M = 0.003      # the smaller body is asked at points this far apart, at most MOST of them
MOST = 40000


def _scene(part):
    import open3d as o3d
    s = o3d.t.geometry.RaycastingScene()
    s.add_triangles(o3d.core.Tensor(np.asarray(part["V"], np.float32)), o3d.core.Tensor(np.asarray(part["F"], np.uint32)))
    return s


def _inside(s, X):
    """Which points X lie in the body: most of three rays upward cross its surface an odd number of times. Upward, for a raw
    surface is open below."""
    import open3d as o3d
    n = np.zeros(len(X), int)
    for d in ((0.0, 0.0, 1.0), (0.05, 0.02, 1.0), (-0.03, 0.05, 1.0)):
        n += s.count_intersections(o3d.core.Tensor(np.concatenate([X, np.tile(d, (len(X), 1))], 1).astype(np.float32))).numpy() % 2
    return n >= 2


def share(a, b):
    """The share of part a's body that lies inside part b (parts: dicts with V, F)."""
    lo, hi = a["V"].min(0), a["V"].max(0)
    if (np.maximum(lo, b["V"].min(0)) >= np.minimum(hi, b["V"].max(0))).any():
        return 0.0
    step = max(STEP_M, float(np.prod(np.maximum(hi - lo, STEP_M)) / MOST) ** (1 / 3))
    X = np.stack(np.meshgrid(*[np.arange(l + min(step, h - l) / 2, h, step) for l, h in zip(lo, hi)], indexing="ij"), -1).reshape(-1, 3)
    X = X[_inside(_scene(a), X)]
    return float(_inside(_scene(b), X).mean()) if len(X) else 0.0


def find(parts):
    """[(name of the part to leave out, name of the one that is the same thing, the share inside)] of these parts."""
    got = sorted(((share(a, b), a["name"], b["name"]) for a in parts for b in parts if a is not b), key=lambda x: (-x[0], x[1], x[2]))
    out = {}
    for s, a, b in got:
        if s > SAME and a not in out and b not in out:
            out[a] = (b, s)
    return [(a, b, s) for a, (b, s) in out.items()]
