"""The sheen of a room's soft light: what a satin surface shows of the lamps, the windows and the walls around it.

A scene's ``light.sheen`` is a list of round soft lights far away, [azimuth deg, elevation deg, width deg (one sigma), strength] in the
base frame. A surface throws back Fresnel's share of them (0.04 at right angles, all of it at a glancing look), the wider the rougher
it is; that comes on top of its own colour. ``fit`` finds the strengths from pictures of a plain table.
"""
from __future__ import annotations

import numpy as np

WIDTH = 15.0
# by ``shapes.GLOSS``: how much wider than on the satin table (degrees, added in squares), how much of the sheen is left
ROUGH = {"matt": (25.0, 0.35), "satin": (0.0, 1.0), "glossy": (0.0, 1.0), "mirror": (0.0, 1.0)}


def grid():
    """25 directions over the table: three rings of eight and the zenith."""
    return [[45.0 * i + 22.5 * (j % 2), e, WIDTH] for j, e in enumerate((12.0, 35.0, 60.0)) for i in range(8)] + [[0.0, 90.0, WIDTH]]


def _towards(az, el):
    a, e = np.radians(az), np.radians(el)
    return np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)], np.float32)


def fresnel(cos):
    return 0.04 + 0.96 * (1 - np.clip(cos, 0, 1)) ** 5


def lobes(N, toward, lights, rough_deg=0.0):
    """(n, len(lights)): what each light of strength 1 adds. N, toward (n, 3): unit normals, unit directions to the camera."""
    cos = (N * toward).sum(-1)
    R = 2 * cos[..., None] * N - toward
    s2 = np.array([np.radians(x[2]) ** 2 for x in lights], np.float32)
    w2 = s2 + np.float32(np.radians(rough_deg) ** 2)
    D = np.stack([_towards(x[0], x[1]) for x in lights], 1)
    return np.exp((R @ D - 1) / w2) * (s2 / w2) * fresnel(cos)[..., None]


def sheen(N, toward, lights, gloss=None):
    """(...) float32, the light added to a picture. gloss: an index into ``arm_dcw.GLOSS`` a point, None: satin."""
    from .arm_dcw import GLOSS

    lit = np.abs(N).sum(-1) > 0.5
    out = np.zeros(N.shape[:-1], np.float32)
    if not len(lights):                     # an evening whose table mirrors none
        return out
    strength = np.array([x[3] for x in lights], np.float32)
    for i, name in enumerate(GLOSS):
        m = lit & (gloss == i) if gloss is not None else lit & (name == "satin")
        if m.any():
            wide, share = ROUGH[name]
            out[m] = share * (lobes(N[m].astype(np.float32), toward[m].astype(np.float32), lights, wide) @ strength)
    return out


def hats(x, y, across, along):
    """(n, len(across) * len(along)): how much of each knot of a grid a place has, one in all; for light that changes slowly over a table."""
    one = lambda v, at: np.stack([np.interp(v, at, e) for e in np.eye(len(at))], -1)
    return (one(x, across)[..., :, None] * one(y, along)[..., None, :]).reshape(*np.shape(x), len(across) * len(along))


def fit(views, own=1.0, lights=None, turns=4, tied=None, grid_shape=None):
    """views: [(N (n, 3), toward (n, 3), the light seen there (n,), up to the view's own factor)], all of one plain surface whose own
    light is ``own``. tied: {view: (another view, its own factor over that one's)}, where that is known. A fourth entry of the views, their
    ``hats`` on a grid of ``grid_shape``: the light that falls on the surface is not the same everywhere, ``own`` is its mean.
    Returns (lights with strengths, each view's factor, the median error as a share, the own light at each knot or None)."""
    from scipy.optimize import nnls

    lights, tied = lights or grid(), tied or {}
    nl, nv, nb = len(lights), len(views), int(np.prod(grid_shape)) if grid_shape else 1
    A, seen = [], []
    of = [tied.get(i, (i, 1.0)) for i in range(nv)]                # whose factor a view has, times what
    unit = [f / np.median(views[j][2]) for j, f in of]
    for v, (j, _), u in zip(views, of, unit):
        a = np.zeros((len(v[2]), nl + nv + nb))
        a[:, :nl] = lobes(v[0], v[1], lights)
        a[:, nl + j] = -v[2] * u
        a[:, nl + nv:] = v[3] if grid_shape else 1.0
        A.append(a), seen.append(np.full(len(v[2]), 1 / np.sqrt(len(v[2]))))
    A, w = np.vstack(A), np.concatenate(seen)
    seen = A[:, nl:nl + nv].copy()
    more = [1e-3 * own * np.eye(nl + nv + nb)[:nl]]                 # no strength where nothing asks for one
    mean = np.zeros((1, nl + nv + nb))
    mean[0, nl + nv:] = (w[:, None] ** 2 * A[:, nl + nv:]).sum(0) / nv
    more.append(30 * mean)
    if grid_shape:                                                  # and neighbours alike
        I = np.arange(nb).reshape(grid_shape)
        pairs = np.vstack([np.stack([I[1:].ravel(), I[:-1].ravel()], 1), np.stack([I[:, 1:].ravel(), I[:, :-1].ravel()], 1)])
        d = np.zeros((len(pairs), nl + nv + nb))
        d[np.arange(len(d)), nl + nv + pairs[:, 0]], d[np.arange(len(d)), nl + nv + pairs[:, 1]] = 0.02, -0.02
        more.append(d)
    more = np.vstack(more)
    aim = np.zeros(len(more))
    aim[nl] = 30 * own
    keep = np.ones(len(A), bool)
    for _ in range(turns):
        a = np.vstack([A[keep] * w[keep, None], more])
        q, small = np.linalg.qr(a)
        x = nnls(small, q[-len(aim):].T @ aim)[0]
        model = A[:, :nl] @ x[:nl] + A[:, nl + nv:] @ x[nl + nv:]
        off = np.abs(-(seen @ x[nl:nl + nv]) / np.maximum(model, 1e-9) - 1)
        keep = off < max(0.10, 2.5 * np.median(off))                # marks, shadows and cables are not the plain surface
    return ([[*l, float(s)] for l, s in zip(lights, x) if s > 0], [float(x[nl + j] * u) for (j, _), u in zip(of, unit)],
            float(np.median(off[keep])), x[nl + nv:] if grid_shape else None)
