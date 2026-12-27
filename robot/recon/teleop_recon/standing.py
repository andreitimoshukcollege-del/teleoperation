"""Things on a platform that the depth cameras hardly see (glossy or thin white plastic, dark things), found in the two
fixed cameras' pictures: SAM is asked wherever nothing measured says that the platform's own top is there, and a mask
of one camera and a mask of the other are a thing where a body standing on the top fills both.

What is printed on the top, a shadow or a stain lies in it: then a body no higher than FLAT_M fills both masks as well,
and it is no thing, and neither mask is another thing's: in a row of equal prints, one's mask and the next one's in the
other camera are a body that stands up. A reflection is at another place in each camera, and no body fills both.

The body is only what the two cones share, larger than the thing: a seed with its two masks (Build.find_standing), whose
shape the solids must find (solids.two) or it is no part.
"""
import cv2
import numpy as np

from . import objects as ob, sharp
from .geom import plane_basis

STEP_M = 0.01         # a question every 10 mm of the top: half the least height of an object (objects.MIN_HEIGHT)
VOXEL_M = 0.003
HIGH_M = 0.1          # bodies up to this high
FLAT_M = ob.PLATFORM_BAND
FILL = 0.85           # of each mask's pixels, what the body must fill
BY_FLAT = 0.7         # ... and what a flat one may
SURE = 0.8            # SAM's own estimate
MAX_AREA = ob.MASK_SPLIT_MAX_FOOT      # small things: a large one has depth enough somewhere
BATCH = 32            # questions at once (the GPU's memory)
MOST = 4              # things on one platform, the best filled first: each is a solids search of seconds
OTHERS = 0.3          # a mask with more of it on known objects' masks is theirs


def grid(s, top, step, heights, pad=0.0):
    """(points (n, 3), heights) over seed s's footprint, heights above its level top (m)."""
    n, d = s.plane
    u, v = plane_basis(n)
    lo, hi = (f(np.stack([s.P @ u, s.P @ v], 1), 0) for f in (np.min, np.max))
    A, B, H = np.meshgrid(np.arange(lo[0], hi[0], step), np.arange(lo[1], hi[1], step), heights, indexing="ij")
    X = A.reshape(-1, 1) * u + B.reshape(-1, 1) * v + (top - d + H.reshape(-1, 1)) * n
    k = s.footprint_fn(pad)(X)
    return X[k], H.ravel()[k]


def pixels(X, v):
    """(x, y, inside) of points X in view v, whole pixels."""
    Pc = X @ v["T"][:3, :3].T + v["T"][:3, 3]
    uv = np.rint(Pc[:, :2] / Pc[:, 2:] * np.diag(v["K"])[:2] + v["K"][:2, 2]).astype(int)
    ok = (Pc[:, 2] > 0.05) & (uv >= 0).all(1) & (uv < (v["w"], v["h"])).all(1)
    return np.where(ok, uv[:, 0], 0), np.where(ok, uv[:, 1], 0), ok


def ask(sam, v, X, seen, others):
    """SAM's masks in view v at the points X of the top, where neither the depth (seen: pixels at which it finds the
    top) nor a known object is: small ones, off the known objects, each once, the surest first."""
    x, y, ok = pixels(X, v)
    good = np.asarray(v["valid"], bool)
    ok &= good[y, x] & ~seen[y, x] & ~others[y, x]
    if not ok.any():
        return []
    p, keep = np.stack([x, y], 1)[ok].astype(float), {}
    p = [([*p.min(0), *p.max(0)], [c.tolist()], [1]) for c in p]
    got = [sharp.segment(sam, v["img"], p[i:i + BATCH], whole=True, boxes=False, keep=keep)
           for i in range(0, len(p), BATCH)]
    m, q = (np.concatenate(a) for a in zip(*got))
    mm = np.median(np.linalg.norm(X @ v["T"][:3, :3].T + v["T"][:3, 3], axis=1)) / v["K"][0, 0]        # m a pixel
    out = []
    for i in np.argsort(-q, kind="stable"):
        a, n = m[i] & good, (m[i] & good).sum()
        if q[i] >= SURE and ob.MIN_AREA / 2 <= n * mm ** 2 <= MAX_AREA and (a & others).sum() <= OTHERS * n and \
                not any((a & b).sum() > 0.7 * (a | b).sum() for b in out):
            out.append(a & ~others)
    return out


def pairs(masks, views, others, X, h):
    """[(body (n, 3), the mask of each view)] of the things: masks: the two views' lists; X, h: the voxels
    over the top. Voxels a view cannot see (the robot, a known object before them) are not held against a body."""
    if not len(X):
        return []
    at = [pixels(X, v) for v in views]
    r = [int(np.ceil(VOXEL_M * v["K"][0, 0] / np.median((X @ v["T"][:3, :3].T + v["T"][:3, 3])[:, 2]))) for v in views]
    maybe = [~ok | ~np.asarray(v["valid"], bool)[y, x] | o[y, x] for v, o, (x, y, ok) in zip(views, others, at)]
    holds = [[m[y, x] & ok for m in ms] for ms, (x, y, ok) in zip(masks, at)]

    def fill(k, i, body):
        x, y, _ = at[i]
        p = np.zeros(masks[i][k[i]].shape, np.uint8)
        p[y[body], x[body]] = 1
        m = masks[i][k[i]]
        return (m & (cv2.dilate(p, np.ones((2 * r[i] + 1,) * 2, np.uint8)) > 0)).sum() / m.sum()
    found, prints = [], []
    for a in range(len(holds[0])):
        for b in range(len(holds[1])):
            k, one, two = (a, b), holds[0][a], holds[1][b]
            body = (one | maybe[0]) & (two | maybe[1]) & (one | two)
            low = body & (h <= FLAT_M)
            flat = min(fill(k, i, low) for i in (0, 1)) if low.any() else 0.0
            if flat >= BY_FLAT:
                prints.append((flat, k))
            if not body.any() or np.percentile(h[body], 98) < ob.MIN_HEIGHT or h[body].min() > ob.TOUCH:
                continue
            f = min(fill(k, i, body) for i in (0, 1))
            found.append((f, flat, k, body))
    out, used = [], set()
    for _, k in sorted(prints, reverse=True):
        if not used & (ab := {(0, k[0]), (1, k[1])}):
            used |= ab
    for f, flat, k, body in sorted(found, key=lambda x: -x[0]):
        if f >= FILL and not used & {(0, k[0]), (1, k[1])}:
            used |= {(0, k[0]), (1, k[1])}
            out.append((X[body], (masks[0][k[0]], masks[1][k[1]]), f, flat))
    return out


def shown(P, v):
    """(h, w) bool: view v's pixels at which the depth's points P are; they are up to 5 px apart in a plate."""
    out = np.zeros((v["h"], v["w"]), np.uint8)
    x, y, ok = pixels(P, v)
    out[y[ok], x[ok]] = 1
    return cv2.morphologyEx(out, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8)) > 0


def seed(body, s, k, top):
    """The thing's objects.Seed, number k, on seed s: the body's voxels stand in for the fused surface's points."""
    n, d = s.plane
    u, v = plane_basis(n)
    ij = np.floor(np.stack([body @ u, body @ v], 1) / s.grid).astype(int)
    i0 = ij.min(0) - 2
    cells = np.zeros(tuple(np.ptp(ij, 0) + 5), bool)
    cells[tuple((ij - i0).T)] = True
    o = ob.Seed(k, body, (cells, i0), (n, d - top), s.grid)
    o.level, o.on, o.colour_only = s.level + 1, s, True
    return o
