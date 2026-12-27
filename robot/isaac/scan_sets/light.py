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
    strength = np.array([x[3] for x in lights], np.float32)
    for i, name in enumerate(GLOSS):
        m = lit & (gloss == i) if gloss is not None else lit & (name == "satin")
        if m.any():
            wide, share = ROUGH[name]
            out[m] = share * (lobes(N[m].astype(np.float32), toward[m].astype(np.float32), lights, wide) @ strength)
    return out


def fit(views, own=1.0, lights=None, turns=4):
    """views: [(N (n, 3), toward (n, 3), the light seen there (n,), up to the view's own factor)], all of one plain surface whose own
    light is ``own``. Returns (lights with strengths, each view's factor, the median error as a share)."""
    from scipy.optimize import nnls

    lights = lights or grid()
    A, b, who, seen = [], [], [], []
    for i, (N, t, y) in enumerate(views):
        a = np.zeros((len(y), len(lights) + len(views)))
        a[:, :len(lights)] = lobes(N, t, lights)
        a[:, len(lights) + i] = -y / np.median(y)
        w = 1 / np.sqrt(len(y))
        A.append(a * w), b.append(np.full(len(y), -own) * w), seen.append(y / np.median(y))
    A, b, seen, who = np.vstack(A), np.concatenate(b), np.concatenate(seen), np.repeat(np.arange(len(views)), [len(v[2]) for v in views])
    keep = np.ones(len(b), bool)
    for _ in range(turns):
        calm = 1e-3 * own * np.eye(A.shape[1])[:len(lights)]        # no strength where nothing asks for one
        x = nnls(np.vstack([A[keep], calm]), np.r_[b[keep], np.zeros(len(lights))])[0]
        k = x[len(lights):][who]
        model = np.concatenate([lobes(N, t, lights) @ x[:len(lights)] + own for N, t, _ in views])
        off = np.abs(k * seen / model - 1)
        keep = off < max(0.10, 2.5 * np.median(off))                # marks, shadows and cables are not the plain surface
    return ([[*l, float(s)] for l, s in zip(lights, x) if s > 0], [float(a / np.median(v[2])) for a, v in zip(x[len(lights):], views)],
            float(np.median(off[keep])))
