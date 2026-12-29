"""The sizes of things lying flush on each other (divide.flush), all of a stack fitted together to SAM's sure outlines.

Each joint lies on the sides of two things, and which side it is seen on decides its height: read on one of them alone it
is as wrong as the other stands out. So all levels' edges and joints are solved at once (Gauss-Newton), until
what each level shows in the fixed cameras' pictures, hidden by those above it, is what the outlines give it."""
import math

import cv2
import numpy as np
from scipy import ndimage

from .stack import Slab

HOLDS, STRAY, OWN = 0.5, 0.33, 0.7  # an outline is those levels' of whose depth points it holds this share, when it holds at
                                # most this one of any other's, and when at least this share of its own is theirs
SOFT_PX = (5.0, 2.5, 1.2)       # how wide the borders are, one round after the other: first they pull from afar
EDGE, LIKE, YAW, TOP = 0.015, 0.006, math.radians(3), 0.008  # usual errors: of the start's edges, of one level's against
                                # the next one's, of a turn, of a height
TRUST = 0.16                    # what one pixel along a border weighs
SAME = 0.75                     # the levels show an outline when this share (IoU) of it is right


def outlines(slabs, p, e, whole):
    """[(levels, mask)] in picture p (stack.Picture): what of it which levels show together. e: divide.eyes' measures there
    with SAM's sure outlines (found, box); whole: the stack's own outline."""
    h, w, out = e["h"], e["area"] * e["on"], {}
    at = np.stack([(h > s.base) & ((h < s.top) | (i == 0)) for i, s in enumerate(slabs)]) * w
    (y0, x0), (l, t, r, b), (H, W) = (p.cut[0].start, p.cut[1].start), e["box"], p.good.shape
    for m, a, _ in e["found"]:
        n = at @ m / np.maximum(at.sum(1), 1e-12)
        if (w @ m) < OWN * (e["area"] @ m) or not n.max() > HOLDS or ((n > STRAY) & (n < HOLDS)).any() \
                or at[n > HOLDS].sum(0) @ m < OWN * (w @ m):
            continue
        x = ((np.arange(W) + x0 + 0.5 - l) / (r - l) * a.shape[1] - 0.5).astype(np.float32)
        y = ((np.arange(H) + y0 + 0.5 - t) / (b - t) * a.shape[0] - 0.5).astype(np.float32)
        m = (cv2.remap(a.cpu().numpy().astype(np.float32), *np.meshgrid(x, y), cv2.INTER_LINEAR, borderValue=-9) > 0) & p.good
        k = tuple(np.flatnonzero(n > HOLDS))
        if m.sum() > (out[k].sum() if k in out else 60):
            out[k] = m
    one = [out.get((i,)) for i in range(len(slabs))]
    if all(m is not None for m in one):         # what none of them holds (a book's board beside its pages) is the nearest's
        near = np.argmin([ndimage.distance_transform_edt(~m) for m in one], 0)
        whole = np.any([whole & p.good, *out.values()], 0)
        return [((i,), whole & (near == i)) for i in range(len(one))]
    return list(out.items())


def _moved(slabs, x):
    """The levels with x: how far each one's edges +a -a +b -b lie outward, its turn, and its top."""
    out = []
    for s, y in zip(slabs, x.reshape(-1, 6)):
        q = Slab(np.r_[0, 0, s.p[2] + y[4], np.maximum(s.p[3:] + (y[[0, 2]] + y[[1, 3]]) / 2, 0.005)], s.top + y[5], s.base)
        c, si = math.cos(s.p[2] + y[4]), math.sin(s.p[2] + y[4])
        q.p[:2] = s.p[:2] + np.array([c, si]) * (y[0] - y[1]) / 2 + np.array([-si, c]) * (y[2] - y[3]) / 2
        out.append(q)
    for q, under in zip(out, out[1:]):
        q.base = min(under.top, q.top - 0.003)
    return out


def _shown(p, slabs, X, w):
    """(levels, n): how much of each of the pixels X (n, 2) shows each level, the borders w px wide."""
    free, out = 1.0, []
    for q in p.hulls(slabs):
        q = cv2.approxPolyDP(q[:, None], 0.25, True)[:, 0].astype(float)
        e = np.roll(q, -1, 0) - q
        n = np.stack([e[:, 1], -e[:, 0]], 1) / np.maximum(np.linalg.norm(e, axis=1), 1e-9)[:, None]
        n *= np.sign(((q - q.mean(0)) * n).sum() or 1)
        o = 1 / (1 + np.exp(np.clip((X @ n.T - (n * q).sum(1)).max(1) * 2 / w, -40, 40)))
        out.append(o * free)
        free = free * (1 - o)
    return np.array(out)


def fit(slabs, seen, log=print):
    """The levels (highest first) that show what seen [(picture, its outlines)] says. None when no outline tells one of them
    from another (or from the whole stack): then its height is a guess. None too when they do not come to lie on every one."""
    told = {tuple(i in k for _, o in seen for k, _ in o if len(k) < len(slabs)) for i in range(len(slabs))}
    if sum(map(any, told)) < len(slabs):
        return None
    N, x = 6 * len(slabs), np.zeros(6 * len(slabs))
    I = np.eye(N)
    like = (I[6:] - I[:-6]) / np.tile([LIKE] * 4 + [YAW, 9], len(slabs) - 1)[:, None]
    prior = np.concatenate([I / np.tile([EDGE] * 4 + [YAW, TOP], len(slabs))[:, None], like])
    step, most = np.tile([0.001] * 4 + [0.01, 0.001], len(slabs)), np.tile([0.008] * 4 + [0.1, 0.006], len(slabs))
    for w in SOFT_PX:
        for _ in range(3):
            A, b, now = [prior], [-prior @ x], _moved(slabs, x)
            for p, o in seen:
                near = np.zeros(p.good.shape, np.uint8)
                cv2.polylines(near, [np.round(q).astype(np.int32) for q in p.hulls(now)], True, 1, int(6 * w) | 1)
                y, u = np.nonzero((near > 0) & p.good)
                X = np.stack([u, y], 1).astype(float)
                r = _shown(p, now, X, w)
                J = np.stack([(_shown(p, _moved(slabs, x + d), X, w) - r) / d.sum() for d in I * step])
                for k, m in o:
                    A.append((TRUST / w) ** 0.5 * J[:, list(k)].sum(1).T)
                    b.append((TRUST / w) ** 0.5 * (cv2.GaussianBlur(m.astype(np.float32), (0, 0), 0.85 * w)[y, u] - r[list(k)].sum(0)))
            A, b = np.concatenate(A), np.concatenate(b)
            d = np.linalg.solve(A.T @ A, A.T @ b)
            x = x + d * min(1, (most / np.maximum(np.abs(d), 1e-12)).min())
    new = _moved(slabs, x)
    a, b = (min((r & m).sum() / (r | m).sum() for p, o in seen for g in [p.shows(z)] for k, m in o
                for r in [np.any([g[j] for j in k], 0)]) for z in (slabs, new))
    ok = b > max(a, SAME) and all(s.top - s.base > 0.008 for s in new)
    log(f"      levels against SAM's outlines: {a:.3f} -> {b:.3f}: {new if ok else 'left'}")
    return new if ok else None
