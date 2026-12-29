"""The sizes of things lying flush on each other (divide.flush), all of a stack fitted together to SAM's sure outlines.

Each joint lies on the sides of two things, and which side it is seen on decides its height: read on one of them alone it
is as wrong as the other stands out. So all levels' edges, their joints and the ground under them are solved at once
(Gauss-Newton), until what each level shows in the fixed cameras' pictures, hidden by those above it, is what the outlines
give it. The outlines' borders are soft, first over several pixels, then over one: a border pulls from afar, and in the
end lies between two pixels."""
import math

import cv2
import numpy as np
from scipy import ndimage

from .stack import Slab

HOLDS, STRAY = 0.5, 0.2         # an outline is one level's when it holds this share of the points at its heights,
                                # at most this share of its own at another's, and is not on something else by more
SOFT_PX = (5.0, 2.5, 1.2, 1.2)  # how wide the borders are, one round after the other
SD = dict(edge=0.015, like=0.006, yaw=math.radians(3), top=0.008, ground=0.003, px=1.0)  # usual errors: of the start's edges,
                                # of one level's against the next one's, turns, heights, the ground's, a camera's place
TRUST = 0.16                    # what one pixel along a border weighs


def outlines(slabs, p, e, whole):
    """[(levels, mask)] in picture p (stack.Picture): what of it the levels show together. e: divide.eyes' measures there
    with SAM's sure outlines (found, box); whole: the stack's own outline."""
    N, h, w = len(slabs), e["h"], e["area"] * e["on"]
    at = np.stack([(h > s.base) & ((h < s.top) | (i == 0)) for i, s in enumerate(slabs)]) * w
    one, (y0, x0), (H, W) = {}, (p.cut[0].start, p.cut[1].start), p.good.shape
    for m, a, _ in e["found"]:
        n = at @ m
        k = int(n.argmax())
        if n[k] < HOLDS * at[k].sum() or n[k] < (1 - STRAY) * (e["area"] @ m) or not n[k]:
            continue
        a, (l, t, r, b) = a.cpu().numpy().astype(np.float32), e["box"]
        x, y = ((np.arange(W) + x0 + 0.5 - l) / (r - l) * a.shape[1] - 0.5), ((np.arange(H) + y0 + 0.5 - t) / (b - t) * a.shape[0] - 0.5)
        m = (cv2.remap(a, *np.meshgrid(x.astype(np.float32), y.astype(np.float32)), cv2.INTER_LINEAR, borderValue=-9) > 0) & p.good
        if m.sum() > (one[k].sum() if k in one else 60):
            one[k] = m
    if not one:
        return []
    whole = np.any([whole & p.good, *one.values()], 0)
    if len(one) == N:           # what no outline holds (a book's board beside its pages) goes to the nearest
        near = np.argmin([ndimage.distance_transform_edt(~one[i]) for i in range(N)], 0)
        return [([i], whole & (near == i)) for i in range(N)]
    return [([i], m) for i, m in one.items()] + [(list(range(N)), whole)]


def _moved(slabs, x):
    """The levels with x: per level how far its edges +a -a +b -b lie outward and its turn, then the tops, then the ground."""
    N, out = len(slabs), []
    z = [s.top + t for s, t in zip(slabs, x[5 * N:])] + [slabs[-1].base + x[6 * N]]
    for i, (s, y) in enumerate(zip(slabs, x[:5 * N].reshape(N, 5))):
        q = Slab(np.r_[0, 0, s.p[2] + y[4], np.maximum(s.p[3:] + (y[[0, 2]] + y[[1, 3]]) / 2, 0.005)], z[i], min(z[i + 1], z[i] - 0.003))
        c, si = math.cos(s.p[2] + y[4]), math.sin(s.p[2] + y[4])
        q.p[:2] = s.p[:2] + np.array([c, si]) * (y[0] - y[1]) / 2 + np.array([-si, c]) * (y[2] - y[3]) / 2
        q.round = s.round
        out.append(q)
    return out


def _shown(p, slabs, X, w, off):
    """(levels, n): how much of each of the pixels X (n, 2) shows each level, the borders w px wide."""
    free, out = 1.0, []
    for q in p.hulls(slabs):
        q = cv2.approxPolyDP(q[:, None] + np.float32(off), 0.25, True)[:, 0].astype(float)
        e = np.roll(q, -1, 0) - q
        n = np.stack([e[:, 1], -e[:, 0]], 1) / np.maximum(np.linalg.norm(e, axis=1), 1e-9)[:, None]
        n *= np.sign(((q - q.mean(0)) * n).sum() or 1)
        o = 1 / (1 + np.exp(np.clip((X @ n.T - (n * q).sum(1)).max(1) * 2 / w, -40, 40)))
        out.append(o * free)
        free = free * (1 - o)
    return np.array(out)


def fit(slabs, seen, log=print):
    """The levels (highest first) that show what seen [(picture, its outlines)] says; None when nothing does, or when they
    then lie no better on it than before."""
    seen = [(p, o) for p, o in seen if o]
    if not seen:
        return None
    N, V = len(slabs), len(seen)
    L, x = 6 * N + 1, np.zeros(6 * N + 1 + 2 * V)
    I, i = np.eye(len(x)), np.arange(5 * N)
    edge = np.where(i % 5 < 4, SD["edge"], SD["yaw"])
    like = (I[5:5 * N] - I[:5 * N - 5]) / np.where(i[5:] % 5 < 4, SD["like"], SD["yaw"])[:, None]
    prior = np.concatenate([I / np.r_[edge, [SD["top"]] * N, SD["ground"], [SD["px"]] * 2 * V][:, None], like])
    step = np.r_[np.where(i % 5 < 4, 0.001, 0.01), [0.001] * (N + 1), [0.5] * 2 * V]
    most = np.r_[np.where(i % 5 < 4, 0.008, 0.1), [0.006] * (N + 1), [3.0] * 2 * V]

    def wrong(ls):
        return float(np.mean([1 - (r & m).sum() / max((r | m).sum(), 1) for p, o in seen for s in [p.shows(ls)] for k, m in o
                              for r in [np.any([s[j] for j in k], 0)]]))
    for w in SOFT_PX:
        soft = [[cv2.GaussianBlur(m.astype(np.float32), (0, 0), 0.85 * w) for _, m in o] for _, o in seen]
        for _ in range(3):
            A, b = [prior], [-prior @ x]
            for v, (p, o) in enumerate(seen):
                f, near = L + 2 * v, np.zeros(p.good.shape, np.uint8)
                for q in p.hulls(_moved(slabs, x)):
                    cv2.polylines(near, [np.round(q + np.float32(x[f:f + 2])).astype(np.int32)], True, 1, int(6 * w) | 1)
                X = np.argwhere((near > 0) & p.good)
                X = X[X.sum(1) % 2 == 0] if w > 2 else X
                show = lambda x: _shown(p, _moved(slabs, x), X[:, ::-1].astype(float), w, x[f:f + 2])
                now, J = show(x), np.zeros((len(x), N, len(X)))
                for j in [*range(L), f, f + 1]:
                    J[j] = (show(x + step[j] * I[j]) - now) / step[j]
                t = TRUST ** 0.5 * math.sqrt((2 if w > 2 else 1) / w)
                for (k, _), m in zip(o, soft[v]):
                    A.append(t * J[:, k].sum(1).T)
                    b.append(t * (m[X[:, 0], X[:, 1]] - now[k].sum(0)))
            A, b = np.concatenate(A), np.concatenate(b)
            d = np.linalg.solve(A.T @ A, A.T @ b)
            x = x + d * min(1, (most / np.maximum(np.abs(d), 1e-12)).min())
    new = _moved(slabs, x)
    a, b = wrong(slabs), wrong(new)
    ok = b < a and all(s.top - s.base > 0.008 for s in new)
    log(f"      levels against SAM's outlines: {1 - a:.3f} -> {1 - b:.3f}: {'taken' if ok else 'left'}")
    for s, q in zip(slabs, new):
        log(f"      {s} -> {q}")
    return new if ok else None
