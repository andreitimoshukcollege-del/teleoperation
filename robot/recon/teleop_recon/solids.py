"""An object that is no single box, as a union of a few solids (ADR 0040 amendment 10): rounded boxes and balls, fitted
together to its masks and the fixed cameras' depth, and taken instead of its visual hull where the pictures allow it.

fit_union(), what the build calls:
1. solve(): the hull's inside is shared out among MOST points far from each other, STARTS times, each share a box, and
   all solids are refined at once. Then one is left out or two are joined, down to a single one; balls are tried for
   boxes, and directions, planes, centre lines and sizes that nearly agree are made to agree. What is kept has the least
   score: the mean distance of its outlines from the masks' (mm) + COST for each free number. So one solid more, a box
   where a ball would do, or two faces nearly in one plane must each earn their numbers.
2. held(): every size of a solid is measured by the outlines, or the union is refused: its length would be a guess.
3. Its lowest point is set on what the object stands on, if it is near it.
4. judge(): no worse than the hull in views left out of both, and in the fixed cameras nothing missing and nothing too
   much. A union in more than one piece is refused, and so is a single box: that is the box fit's to find.
With fewer than four outlines (a re-scan has the two fixed cameras' only) none can be left out: two() then takes the
place of 2 and 4. The union must fit both fixed cameras as closely as judge() asks, and none of SEARCHES searches, each
from other starts, may have found another shape that fits as well.
No camera is exactly where the calibration has it: each arm frame may move by a small pose correction, each fixed
camera's outline by some tenths of a pixel to a few pixels, each depth camera's points along its rays, all at a cost.
Millimetres, base axes, origin at the hull's middle. A step refines many candidates in one batch: the GPU waits for
Python most of the time, so many cost little more than one."""
import itertools

import cv2
import numpy as np
import torch
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

from . import heldout, hull
from .device import DEV, t32

COST = 0.05          # mm of mean outline distance that one more free number has to buy
MOST, STARTS = 6, 8  # solids to begin with, and how many ways of sharing the hull among them
ARM_AGREE = 0.7      # an arm frame whose mask fits the hull worse than this, wherever it is moved, has a bad mask
ARM_MM, ARM_RAD, FIXED_PX = 4.0, 0.02, 1.5      # a camera's correction of this size costs PRIOR
PRIOR = 0.02
SAMPLES = 1500       # pixels looked at per view
SHIFT_PX = 4         # judge: a fixed camera's outline may lie this far off, for the solids and the hull alike
STAND_MM = 4.0       # farther than this from what it stands on, the union is another object
PROBE_MM, HELD = 4.0, 0.05      # held(): of what the outlines lose by a size this far off, at least HELD must remain
LEAST_MM = 0.05      # ... and they must lose this much (mean over the views), or what remains is held against it
PATCH_MM, RIM_MM = 6.5, 1.3     # judge: the thickest patch in a fixed camera that only the solids or only the mask may
# cover, and the mean width of all such rims. Measured with the TRUE shapes of simulated tables where a mask is good
# (IoU over .93, 124 outlines): 94 and 96 of 100 lie within, half at 2.9 and 0.5; unions that are wrong had rims of 1.8 and more
FAR_MM, FORM_MM = 10.0, 0.25    # judge: the left-out depth's form may fit the solids so much worse than the hull
RIVAL, APART_MM = 2 * COST, 3.0  # two: another shape with a score this near counts, and may lie this far off (95 %)
SEARCHES, PACE = 8, 0.7         # ... of so many searches and inmost()'s, each with so much of the steps
THIN_MM = 1.2        # the least half size a solid may have
ROUND_PX = 1.5        # the blur (px) at which the outlines are fitted (refine): a rounding below it leaves no trace
MOST_SKIN = 25000    # mm2 of a box round the union, up to which its mesh keeps the grid asked for
SIGNS = np.array(list(itertools.product((-1, 1), repeat=3)), float)                                 # a box's corners
EDGES = np.array([(i, j) for i in range(8) for j in range(i) if (SIGNS[i] != SIGNS[j]).sum() == 1])
TURNS = np.array([p for q in itertools.permutations(range(3)) for p in np.eye(3)[list(q)] * SIGNS[:, :, None]
                  if np.linalg.det(p) > 0])                                                         # a cube's 24 turns


def rot(w):
    """Rotations by the vectors w (rad; good for the small turns of a fit), without matrix_exp, which is slow."""
    v = w[..., None] / 2
    o, (x, y, z) = torch.zeros_like(w[..., 0]), v[..., 0].unbind(-1)
    cross, sq = torch.stack([o, -z, y, z, o, -x, -y, x, o], -1).reshape(w.shape[:-1] + (3, 3)), v.mT @ v
    return ((1 - sq) * torch.eye(3, device=w.device) + 2 * v @ v.mT + 2 * cross) / (1 + sq)


def inner(m, px=1):
    return cv2.erode(m.astype(np.uint8), np.ones((2 * px + 1,) * 2, np.uint8)) > 0


class Looks:
    """What the solids are fitted to: SAMPLES pixels of each mask, most near its edge, and the depth's points."""
    def __init__(self, sil, dep, mesh, plane):
        self.C, g = mesh[0].mean(0), np.random.default_rng(0)
        self.sil = [x for x in sil if x[1].sum() >= heldout.MIN_HELD_PX and
                    (x[0].group != "wrist" or hull._wrist_shift(mesh, *x)[1] >= ARM_AGREE)]
        self.fixed = np.array([x[0].group != "wrist" for x in self.sil], bool)
        self.n, self.h = np.asarray(plane[0], float), float(plane[0] @ self.C + plane[1]) * 1000    # height: X @ n + h
        rows = []
        for v, m, ign in self.sil:
            T = (v.T[:3, :3] @ self.C + v.T[:3, 3]) * 1000
            mm = T[2] / v.K[0, 0]                                                                   # of one pixel
            d = np.where(m, *(cv2.distanceTransform(a.astype(np.uint8), cv2.DIST_L2, 5) for a in (m, ~m)))
            p = np.where(d <= 6, 1.0, np.where(d * mm < 25, 1 / 36, 0)) * ~(ign & ~m)
            i = g.choice(p.size, SAMPLES, p=p.ravel() / p.sum())
            y, x = np.unravel_index(i, p.shape)
            weight = p.sum() / SAMPLES / p[y, x] * mm / (m & ~inner(m)).sum()     # wrong pixels -> mm of outline
            rows.append((np.stack([x, y], 1), m[y, x], weight, v.T[:3, :3], T, v.K[[0, 1, 0, 1], [0, 1, 2, 2]]))
        self.P, self.M, self.W, self.R, self.T, self.K = (t32(np.stack(a)) for a in zip(*rows))
        self.w = np.where(self.fixed, 1.0, min(0.25, 1 / max((~self.fixed).sum(), 1)))   # the arm's all together: one
        self.depth, X, D, J = [x[0].group for x in dep], [np.zeros((0, 3))], [np.zeros((0, 3))], []
        for k, (v, d, m, ok) in enumerate(dep):
            y, x = np.nonzero(inner(m > 0) & ok & (d > 0))
            i = g.permutation(len(x))[:600]
            q, J = v.backproject(x[i], y[i], d[y[i], x[i]]), J + [k] * len(i)
            X, D = X + [(q - self.C) * 1000], D + [(q - v.C) / np.linalg.norm(q - v.C, axis=1, keepdims=True)]
        self.X, self.D, self.J = np.concatenate(X), np.concatenate(D), np.array(J, int)
        # outlines without depth: an edge rounded by 1 mm in a small box and by 5 mm in one 4 mm larger fit them alike,
        # so no edge is rounder than the outlines themselves are sharp
        self.round = np.inf if len(self.J) else ROUND_PX * float((self.T[:, 2] / self.K[:, 0]).min())
        self.of = np.array([[x[0].group == self.depth[j] for j in self.J] for x in self.sil], bool)     # whose points


class Solids:
    """c, e (K, 3) centres and half extents, r (K,) edge rounding, R (K, 3, 3). group: solids of one group turn
    together; ball: those that are balls; A: rows a with a @ x() = 0, what is made to agree;
    one_r: all edges have one rounding; at: the views' corrections (turn, move, pixels)."""
    def __init__(self, c, e, r, R, group=None, ball=(), A=None, one_r=False, at=None):
        self.c, self.e, self.r, self.R, self.K = c, e, r, R, len(r)
        self.group, self.ball, self.one_r, self.at = list(group or range(self.K)), set(ball), one_r, at
        self.A, self.loss, self.miss = np.zeros((0, 6 * self.K)) if A is None else A, np.inf, None

    def but(self, **k):
        return Solids(**{**{a: getattr(self, a) for a in "c e r R group ball A one_r at".split()}, **k})

    def x(self):
        """(K, 6): each solid's centre along its own axes, and its half extents."""
        return np.c_[np.einsum("kji,kj->ki", self.R, self.c), self.e]

    @property
    def score(self):
        boxes = set(range(self.K)) - self.ball
        return self.loss + COST * (6 * self.K - np.linalg.matrix_rank(self.A) + 3 * len({self.group[k] for k in boxes})
                                   + (len(boxes) > 0 if self.one_r else len(boxes)))

    @property
    def flat(self):
        """A solid as thin as it may be: no size, a sheet that covers a mask's fault, or a part not found."""
        return self.e.min() < THIN_MM + 0.05

    def distance(self, X):
        """(n,) mm of points X outside the union (inside: < 0)."""
        q = np.abs(np.einsum("knj,kji->kni", X[None] - self.c[:, None], self.R)) - (self.e - self.r[:, None])[:, None]
        return (np.linalg.norm(q.clip(0), axis=-1) + q.max(-1).clip(max=0) - self.r[:, None]).min(0)

    def lowest(self, L):
        """mm above what the object stands on."""
        up = np.einsum("kji,j->ki", self.R, L.n)
        return float((self.c @ L.n + L.h - (np.abs(up) * (self.e - self.r[:, None])).sum(1) - self.r).min())


def outlines(c, e, r, R, turn, move, L, P):
    """(B, K, views, n): how far (px) each pixel P lies outside a solid's outline (inside: < 0)."""
    see = lambda A: (A[:, :, None] @ turn.mT + move) @ L.R.mT + L.T[:, None]
    q = see(c[:, :, None] + (L.signs * (e - r[..., None])[:, :, None]) @ R.mT)
    uv = q[..., :2] / q[..., 2:].clamp(min=20) * L.K[:, None, :2] + L.K[:, None, 2:]                # its core's corners
    a = uv[..., EDGES[:, 0], :]
    ab = uv[..., EDGES[:, 1], :] - a
    nr = torch.stack([ab[..., 1], -ab[..., 0]], -1) / (ab.norm(dim=-1, keepdim=True) + 1e-3)
    with torch.no_grad():                                           # the four to six edges of its outline
        s = (nr[..., None, :] * (uv[..., None, :, :] - a[..., None, :])).sum(-1)
        up, dn = s.amax(-1), -s.amin(-1)
        off, k = torch.minimum(up, dn).topk(6, -1, largest=False)
        sign = torch.where(up <= dn, 1.0, -1.0).gather(-1, k)[..., None]
    a, ab, nr = (x.gather(-2, k[..., None].expand(k.shape + (2,))) for x in (a, ab, nr))
    d = P[:, None, :, None] - a[..., None, :]                                          # (B, K, views, 6, n, 2)
    ins = (d @ (nr * sign)[..., None])[..., 0].masked_fill(off[..., None] > 0.05, -np.inf).amax(-2)
    u = ((d @ ab[..., None])[..., 0] / ((ab * ab).sum(-1, keepdim=True) + 1e-3)).clamp(0, 1)
    out = (d - u[..., None] * ab[..., None, :]).pow(2).sum(-1).amin(-2).add(1e-9).sqrt()
    px = L.K[:, 0] / see(c[:, :, None])[..., 0, 2].clamp(min=20)
    return torch.where(ins > 0, out, ins) - (r[..., None] * px)[..., None]


def refine(ms, L, steps, blur=1.5, n=400, drop=None, hold=None):
    """The candidates ms refined in one batch (Adam on the outlines, the depth and the corrections' cost), each with its
    loss (mm) and its miss per view. For each candidate, drop: which views it does not see, hold: a combination of its
    numbers x() that stays as it is; a fixed camera's depth goes with its view."""
    B, K, V = len(ms), max(m.K for m in ms), len(L.sil)
    pad = [list(range(m.K)) + [0] * (K - m.K) for m in ms]                      # its first solid again: the same union
    tied, free = [], []
    for i, (m, p) in enumerate(zip(ms, pad)):
        A = np.zeros((len(m.A) + 6 * (K - m.K), 6 * K))
        A[:len(m.A), :6 * m.K] = m.A
        for j in range(6 * (K - m.K)):
            A[len(m.A) + j, [j % 6, 6 * m.K + j]] = 1, -1
        tied.append(np.eye(6 * K) - np.linalg.pinv(A) @ A)
        A = A if hold is None else np.r_[A, np.r_[hold[i], np.zeros(6 * (K - m.K))][None] @ tied[-1]]
        free.append(np.eye(6 * K) - np.linalg.pinv(A) @ A)
    tied, free, c, e, r, R0 = map(lambda a: t32(np.stack(a)), (
        tied, free, *([getattr(m, k)[p] for m, p in zip(ms, pad)] for k in "cerR")))
    index = lambda a: torch.as_tensor(np.array(a), device=DEV)
    group = index([[m.group[k] for k in p] for m, p in zip(ms, pad)])
    ball = index([[k in m.ball for k in p] for m, p in zip(ms, pad)])
    edge = index([[min(set(range(m.K)) - m.ball, default=0) if m.one_r else k for k in p] for m, p in zip(ms, pad)])
    at = [t32(np.stack([np.zeros((V, k)) if m.at is None else m.at[i] for m in ms])) for i, k in enumerate((3, 3, 2))]
    first = [torch.cat([(R0.mT @ c[..., None])[..., 0], e], -1), r.clamp(min=0.1).log(), torch.zeros_like(c), *at,
             torch.zeros(B, max(len(L.depth), 1), device=DEV)]
    shape, size = [a.shape for a in first], [a[0].numel() for a in first]
    rate = t32(np.repeat([0.6, 0.08, 0.02, 0.003, 0.3, 0.1, 0.1], size))
    x0, z = torch.cat([a.reshape(B, -1) for a in first], 1), torch.zeros(B, sum(size), device=DEV, requires_grad=True)
    opt = torch.optim.Adam([z], lr=1.0, betas=(0.85, 0.98), eps=1e-6)
    arm, w = t32(~L.fixed)[:, None], t32(L.w * (np.ones((B, V)) if drop is None else ~np.array(drop)))
    X, D, J, up = t32(L.X), t32(L.D), index(L.J), t32(L.n)
    has = np.ones((B, len(L.J))) if drop is None else ~(np.array(drop) @ L.of)
    has = t32(has / has.sum(1, keepdims=True).clip(1))
    L.signs = t32(SIGNS)

    def terms(z, blur, i):
        x, r_, turn, a, b, px, far = (q.view(s) for q, s in zip((x0 + z * rate).split(size, 1), shape))
        dx = x - x0[:, :6 * K].view(x.shape)
        c, e = ((x - dx).reshape(B, 1, -1) @ tied + dx.reshape(B, 1, -1) @ free).reshape(B, K, 6).split(3, -1)
        e, R = e.clamp(min=THIN_MM), R0 @ rot(turn).gather(1, group[..., None, None].expand(-1, -1, 3, 3))
        r = e.amin(-1) * torch.where(ball, 0.995, (r_.gather(1, edge).exp().clamp(max=L.round)
                                                   / e.amin(-1)).clamp(max=0.98))
        c, a, b, px = (R @ c[..., None])[..., 0], a * arm, b * arm, px * (1 - arm)
        out = outlines(c, e, r, R, rot(a)[:, None], b[:, None, :, None], L, L.P[:, i] + px[:, :, None]).amin(1)
        s = torch.sigmoid(-out / blur) - L.M[:, i]
        miss = ((s.abs() if blur < 0.5 else 2 * s ** 2) * L.W[:, i]).sum(-1) * SAMPLES / out.shape[-1]
        miss = miss + PRIOR * sum((q / s).pow(2).sum(-1) for q, s in ((a, ARM_RAD), (b, ARM_MM), (px, FIXED_PX)))
        loss = (miss * w).sum(-1) / w.sum(-1)
        if len(J):
            q = ((X + far[:, J, None] * D)[:, None] - c[:, :, None]) @ R
            q = q.abs() - (e - r[..., None])[:, :, None]
            d = (q.clamp(min=0).pow(2).sum(-1).add(1e-9).sqrt() + q.amax(-1).clamp(max=0) - r[..., None]).amin(1).abs()
            loss = loss + 0.15 * (5 * d / (d + 5) * has).sum(-1) + 0.001 * far.pow(2).sum(-1)
        low = c @ up + L.h - ((R.mT @ up).abs() * (e - r[..., None])).sum(-1) - r
        return loss + 0.1 * (-low - 1.5).clamp(min=0).amax(1), miss, (c, e, r, R, a, b, px)
    look = index(np.random.default_rng(0).integers(0, SAMPLES, (max(steps, 1), n)))
    for k in range(steps):
        f = k / steps
        opt.param_groups[0]["lr"] = min(1, 0.05 ** (2 * f - 1), (k + 1) / 5)
        opt.zero_grad()
        terms(z, blur * (0.5 / blur) ** min(1, 1.4 * f), look[k])[0].sum().backward()
        opt.step()
    with torch.no_grad():
        loss, miss, q = terms(z, 0.3, slice(None))
    loss, miss, (c, e, r, R, *at) = loss.cpu().numpy(), miss.cpu().numpy(), (a.cpu().numpy().astype(float) for a in q)
    out = [m.but(**{k: a[i, :m.K] for k, a in zip("cerR", (c, e, r, R))}, at=[a[i] for a in at])
           for i, m in enumerate(ms)]
    for i, m in enumerate(out):
        m.loss, m.miss = float(loss[i]), miss[i]
    return out


def box_round(P, up=None):
    """(c, e, r, R): the smallest box round points P, among those along their main axes turned about one of these; up:
    one side is along it."""
    C = np.cov(P.T) + 1e-6 * np.eye(3)
    if up is not None:
        N = np.eye(3) - np.outer(up, up)
        C = N @ C @ N + 1e9 * np.outer(up, up)
    _, Q = np.linalg.eigh(C)
    fits = []
    for a, g in itertools.product(np.eye(3)[0 if up is None else 2:], np.radians(np.arange(0, 90, 15))):
        R = Q * np.sign(np.linalg.det(Q)) @ cv2.Rodrigues(a * g)[0]
        lo, hi = np.percentile(P @ R, (3, 97), axis=0)
        fits.append((R @ (lo + hi) / 2, np.maximum((hi - lo) / 2, 2), 0.15 * max((hi - lo).min() / 2, 2), R))
    return min(fits, key=lambda f: np.prod(f[1]))


def starts(P, seed=0, up=None):
    """Points P shared out among MOST of them far from each other, each share a box (up: box_round): STARTS times."""
    g, out = np.random.default_rng(seed), []
    for _ in range(STARTS):
        q = P[g.integers(len(P))][None]
        while len(q) < MOST:
            d = np.linalg.norm(P[:, None] - q, axis=-1).min(1) ** 4
            q = np.r_[q, P[g.choice(len(P), p=d / d.sum())][None]]
        d = np.linalg.norm(P[:, None] - q, axis=-1)
        own = [P[d.argmin(1) == k] for k in range(MOST)]
        out.append(Solids(*map(np.array, zip(*(box_round(p if len(p) > 7 else P[d[:, k].argsort()[:12]], up)
                                               for k, p in enumerate(own))))))
    return out


def inmost(P, deep):
    """MOST solids to begin with where points P, so deep (mm) inside the hull, have a body with arms: the largest ball
    that fits, and bars from its middle to the point that is farthest from all there is so far, each in turn."""
    o, r = P[deep.argmax()], deep.max()
    d, out = np.linalg.norm(P - o, axis=1), [(o, np.full(3, r), 0.9 * r, np.eye(3))]
    far = d - r
    while len(out) < MOST:
        t = P[far.argmax()] - o
        n = np.linalg.norm(t)
        off = np.linalg.norm(P - o - np.clip((P - o) @ t / n, 0, n)[:, None] * t / n, axis=1)
        w = max(np.median(deep[(off < 3) & (d >= min(r, n))]), 2)               # as deep as the hull is along the bar
        R = np.linalg.svd(t[None])[2].T
        out.append((o + t / 2, np.array([n / 2, w, w]), 0.15 * w, R * [np.linalg.det(R), 1, 1]))
        far = np.minimum(far, off - w)
    return Solids(*map(np.array, zip(*out)))


def fewer(m):
    """m with one solid less: each left out, and each pair made one (the longer drawn out over the other)."""
    out = []
    for i, j in itertools.product(range(m.K), repeat=2):
        q = [a.copy() for a in (m.c, m.e, m.r, m.R)]
        if i != j:
            if m.e[j].max() < m.e[i].max():
                continue
            R, u = m.R[j], m.R[j].T @ (m.c[i] - m.c[j])
            a, reach = np.abs(u).argmax(), m.e[i] @ np.abs(m.R[i].T @ R)
            lo, hi = min(-m.e[j, a], u[a] - reach[a]), max(m.e[j, a], u[a] + reach[a])
            q[0][j] += R @ np.where(np.arange(3) == a, (lo + hi) / 2, u / 2)
            q[1][j, a] = (hi - lo) / 2
        out.append(Solids(*(np.delete(a, i, 0) for a in q), at=m.at))
    return out


def balls(m):
    """m with one box more made a ball: each in turn."""
    out = []
    for k in sorted(set(range(m.K)) - m.ball):
        A, e = np.zeros((2, 6 * m.K)), m.e.copy()
        A[[0, 0, 1, 1], 6 * k + np.array([3, 4, 4, 5])], e[k] = (1, -1, 1, -1), 1.25 * np.prod(m.e[k]) ** (1 / 3)
        out.append(m.but(e=e, ball=m.ball | {k}, A=np.r_[m.A, A]))
    return out


def snap(m, dist, angle):
    """m with directions (within angle, degrees), planes, centre lines and sizes that nearly agree made to agree, the
    nearest first, as long as all of it together moves nothing by more than dist (mm)."""
    e, R, group, lead = m.e.copy(), m.R.copy(), [0] * m.K, []
    for i in sorted(range(m.K), key=lambda i: (i in m.ball, -np.prod(e[i]))):
        for g, j in enumerate(lead):
            Q = R[i] @ TURNS
            k = int((R[j] * Q).sum((1, 2)).argmax())
            if i in m.ball or (R[j] * Q[k]).sum() > 1 + 2 * np.cos(np.radians(angle)):
                group[i], R[i], e[i] = g, R[j], np.abs(TURNS[k].T @ e[i])
                break
        else:
            group[i] = len(lead)
            lead.append(i)
    m = m.but(e=e, R=R, group=group, one_r=True)
    x, rows = m.x().ravel(), []
    for i, j in itertools.combinations_with_replacement(range(m.K), 2):
        if group[i] != group[j]:
            continue
        soft = i in m.ball or j in m.ball                                       # a ball shares centre lines only
        for a, b in itertools.product(range(3), repeat=2):
            pairs = [({3: 1}, 0.5)] if (i, a) < (j, b) and not soft else []     # sizes; then centres, and faces
            if i != j and a == b:
                pairs += [({0: 1}, 0), ({0: 1, 3: 1}, 0), ({0: 1, 3: -1}, 0)][:1 if soft else 3]
            for q, late in pairs:
                v = np.zeros(6 * m.K)
                for o, s in q.items():
                    v[6 * i + o + a] += s
                    v[6 * j + o + b] -= s
                rows.append((abs(v @ x) + late, len(rows), v))
    for gap, _, v in sorted(rows, key=lambda q: q[:2]):
        N = np.r_[m.A, v[None]]
        if gap < dist and np.abs(np.linalg.pinv(N) @ (N @ x)).max() < 0.75 * dist:
            m.A = N
    return m


def grid(P, h, pad=0.0):
    """Points h apart over the box round P and pad around it, (nx, ny, nz, 3)."""
    axes = (np.arange(a - pad, b + pad, h) for a, b in zip(P.min(0), P.max(0)))
    return np.stack(np.meshgrid(*axes, indexing="ij"), -1)


def each(parts, L, steps, blur, keep):
    """The candidates of several searches refined in one batch; after a quarter of the steps only the best so many of
    each search go on."""
    def split(ms):
        ms = iter(ms)
        return [list(itertools.islice(ms, len(p))) for p in parts]
    if max(map(len, parts)) > keep:
        parts = split(refine(sum(parts, []), L, steps // 4, blur))
        parts, steps = [sorted(p, key=lambda m: m.loss)[:keep] for p in parts], steps - steps // 4
    return split(refine(sum(parts, []), L, steps, blur))


def solve(mesh, L, seeds=(0,), pace=1.0):
    """For each seed the union of solids with the least score that a search from the hull's mesh comes to; the seed None
    is the one search that starts from inmost()."""
    G, least = grid((mesh[0] - L.C) * 1000, 2.0).reshape(-1, 3), lambda ms: min(ms, key=lambda m: m.score)
    last = lambda ms: min(ms, key=lambda m: (len(L.sil) < 4 and m.flat, m.score))
    P, n = G[away(mesh, L, G, True)], lambda steps: round(pace * steps)
    # the hull of two outlines has their rays for sides: a thing without depth starts from boxes that stand upright
    up = None if len(L.J) else L.n / np.linalg.norm(L.n)
    first = [[inmost(P, away(mesh, L, P))] if s is None else starts(P, s, up) for s in seeds]
    found = [[least(q)] for q in each(first, L, n(90), 2.5, 3)]
    while more := [f for f in found if f[-1].K > 1 and f[-1].score < least(f).score + 0.8]:
        for f, q in zip(more, each([fewer(f[-1]) for f in more], L, n(60), 1.5, 5)):
            f.append(least(q))
    grow = found = [[m for m in f if m.score < least(f).score + 0.5] for f in found]
    while any(grow := [[m for m in g if len(m.ball) < m.K] for g in grow]):     # all of them in one batch
        tried, k = each([[q for m in g for q in balls(m)] for g in grow], L, n(80), 1.5, 6), [[] for _ in seeds]
        for g, t, new in zip(grow, tried, k):
            for m in g:
                q = least([q for q in t if q.K == m.K and q.ball > m.ball] or [m])
                new += [q] if q.score < m.score else []
        grow, found = k, [f + new for f, new in zip(found, k)]
    m = refine([last(f) for f in found], L, 100, 0.8)
    # without depth the outlines are all there is, and half sizes 3 mm apart are 8 px in them: no tie
    ties = ((3, 20), (2, 12), (1, 8))[0 if len(L.J) else 1:]
    tidy = refine([snap(a, *d) for a in m for d in ties], L, 80, 1.0)
    k = len(ties)
    return [last([a] + tidy[k * i:k * i + k]) for i, a in enumerate(m)]


def away(mesh, L, X, inside=False, to=False):
    """mm of points X from a mesh (V m, F), or which lie inside it, or the points of the mesh nearest to them (to)."""
    import open3d as o3d
    s = o3d.t.geometry.RaycastingScene()
    s.add_triangles(*map(o3d.core.Tensor, (((mesh[0] - L.C) * 1000).astype(np.float32), mesh[1].astype(np.uint32))))
    X = o3d.core.Tensor(X.astype(np.float32))
    if to:
        return s.compute_closest_points(X)["points"].numpy()
    return s.compute_occupancy(X).numpy() > 0 if inside else s.compute_distance(X).numpy()


def joined(m, gap=3.0):
    """m without a seam where a solid's end only just meets another solid's side: the end is drawn on into it."""
    x, e = m.x()[:, :3], m.e.copy()
    for i, j in itertools.permutations(range(m.K), 2):
        d = m.R[i].T @ (m.c[j] - m.c[i])
        a, wide = np.abs(d).argmax(), m.e[j] - m.e[i] - np.abs(d)
        far = -wide[a] - 2 * m.e[i, a]                                          # between the two faces
        side = np.linalg.norm(np.delete(m.e[i] + np.abs(d), a))                 # of a ball it goes in where it fits
        deep = m.r[j] if j not in m.ball else m.r[j] - np.sqrt(max(m.r[j] ** 2 - side ** 2, 0))
        if m.group[i] == m.group[j] and i not in m.ball and abs(far) < gap and np.delete(wide, a).min() > -1 and (
                j not in m.ball or side < m.r[j]):
            more = (far + min(gap + m.r[i] + deep, m.e[j, a])) / 2
            x[i, a], e[i, a] = x[i, a] + np.sign(d[a]) * more, e[i, a] + more
    return m.but(c=np.einsum("kij,kj->ki", m.R, x), e=e)


def mesh_of(m, L, h=1.0):
    """(V base m, F) of the union: its distance's zero on a grid of h mm (a large one's coarser, by the skin of the box
    round it), the corners then moved onto it."""
    m = joined(m)
    q = (m.c[:, None] + np.einsum("nj,kj,kij->kni", SIGNS, m.e, m.R)).reshape(-1, 3)
    a, b, c = np.ptp(q, axis=0)
    h = max(h, np.sqrt(2 * (a * b + b * c + c * a) / MOST_SKIN))
    m = m.but(r=np.maximum(m.r, np.minimum(0.9 * m.e.min(1), h)))               # an edge as sharp as the grid can show
    G = grid(q, h, 2.6 * h)
    V, F = hull.surface_nets(-m.distance(G.reshape(-1, 3)).reshape(G.shape[:3]), 0.0)
    V = V * h + G[0, 0, 0]
    for _ in range(3):
        g = np.stack([m.distance(V + d) - m.distance(V - d) for d in 0.05 * np.eye(3)], -1) / 0.1
        V = V - 0.9 * np.clip(m.distance(V), -h, h)[:, None] * g
    return V / 1000 + L.C, np.ascontiguousarray(F)


def level(m, L, high):
    """(m, which of its sizes): its top set at the height high (mm) that the arm camera's depth measured, for all solids that
    reach it; the outlines of a low thing seen from the side hold its height least. As it is without high, where the top
    is no face, or where the two are too far apart to be one surface."""
    up = np.einsum("kji,j->ki", m.R, L.n)
    k, a = np.arange(m.K), abs(up).argmax(1)
    top = m.c @ L.n + L.h + m.e[k, a]
    of = np.flatnonzero(top > top.max() - STAND_MM)
    if high is None or abs(high - top.max()) > 2 * STAND_MM or set(of) & m.ball or abs(up[of, a[of]]).min() < 0.996:
        return m, ()
    c, e = m.c.copy(), m.e.copy()
    c[of], e[of, a[of]] = c[of] + (high - top.max()) / 2 * L.n, e[of, a[of]] + (high - top.max()) / 2
    return m.but(c=c, e=e.clip(THIN_MM)), tuple(6 * of + 3 + a[of])


def buried(m):
    """(m, ends) for held(): the ends (solid, axis, side) that are hidden in the other solids, all but a rim that a probe
    could move, or stand against them or come out flush with them. Each is put into the middle of all the places where
    it is hidden, so that held() finds the same wherever the search had put it; what was tied to it is so no more."""
    flat, ends = np.stack(np.meshgrid(*[np.linspace(-1, 1, 7)] * 2, indexing="ij"), -1).reshape(-1, 2), []
    for k, a, s in itertools.product(sorted(set(range(m.K)) - m.ball) if m.K > 1 else (), range(3), (1, -1)):
        rest = np.arange(m.K) != k
        rest = Solids(m.c[rest], m.e[rest], m.r[rest], m.R[rest])
        end = np.insert(flat, a, s, 1) * (m.e[k] - m.r[k] * (np.arange(3) != a))
        hid = lambda t: rest.distance(m.c[k] + (end + s * t * np.eye(3)[a]) @ m.R[k].T).max() < PROBE_MM / 2
        if not hid(0):
            continue
        on, back = (next(t for t in itertools.count(1) if not hid(u * t) or t > 2 * m.e[k, a]) - 1 for u in (1, -1))
        if back + THIN_MM > 2 * m.e[k, a]:                                      # all of it is hidden
            continue
        d, t = np.zeros((2, m.K, 3)), (on - back) / 2                           # of the middle and the half size
        d[0, k, a], d[1, k, a] = s / 2, 1 / 2
        m = m.but(c=m.c + t * np.einsum("kij,kj->ki", m.R, d[0]), e=m.e + t * d[1],
                  A=m.A[abs(m.A @ np.concatenate(d, 1).ravel()) < 1e-6])
        ends.append((k, a, s))
    return m, ends


def held(m, L, known=()):
    """(size, share): the size of a solid (mm) that the outlines hold least. Each is made PROBE_MM longer and shorter,
    and everything else, the cameras' corrections too, is fitted again around it: share is how much of what the
    outlines had lost is lost still. A length that only goes deeper into another solid counts for nothing, nor do the sizes known by other means."""
    m, ends = buried(m)
    N, x, size, probes, hold = np.eye(6 * m.K) - np.linalg.pinv(m.A) @ m.A, m.x().ravel(), [], [], []
    for i in (i for i in np.flatnonzero(np.arange(6 * m.K) % 6 > 2) if i not in known):
        d = N[i] / N[i, i]                                                      # with all that is tied to it
        for s in (0.5, -0.5) if not any(np.allclose(d, h) for h in hold) else ():
            c, e = np.split((x + s * PROBE_MM * d).reshape(-1, 6), 2, 1)
            probes.append(m.but(c=np.einsum("kij,kj->ki", m.R, c), e=e.clip(THIN_MM)))
            size, hold = size + [2 * x[i]], hold + [d]
    m, *raw = refine([m] + probes, L, 0)
    m, *probes = refine([m] + probes, L, 60, 0.8, hold=[np.zeros(6 * m.K)] + hold)
    face = np.array([q for q in itertools.product(np.linspace(-1, 1, 5), repeat=3) if np.abs(q).max() == 1])
    seen = np.array([[all(q[a] != s for j, a, s in ends if j == k) for q in face] for k in range(m.K)])
    skin = lambda m: (m.c[:, None] + np.einsum("nj,kj,kij->kni", face, m.e, m.R))[seen]
    cost = [max(float((p.miss - m.miss) @ L.w / max((q.miss - m.miss) @ L.w, LEAST_MM * L.w.sum())), 0.0)
            if max(m.distance(skin(p)).max(), p.distance(skin(m)).max()) > PROBE_MM / 4 else np.inf
            for p, q in zip(probes, raw)]
    return min(zip(cost, size))[::-1]


def form(M, L, group):
    """mm between the form of a camera's depth and the mesh M: its points are first moved to where they fit best, all
    alike: along their rays, as this depth may read 5 to 12 mm too far, and across them, as two cameras may put the same
    thing 8 mm apart (2026-12-15); its outline may move as well. So it tells a part that is missing or too much, but no
    size and no place. Beyond FAR_MM a point is only wrong, not how wrong."""
    X, D = L.X[L.J == L.depth.index(group)], L.D[L.J == L.depth.index(group)]
    across, best = np.linalg.svd(D.mean(0)[None])[2][1:], []
    g = np.array(list(itertools.product(range(-16, 17, 4), range(-8, 9, 4), range(-8, 9, 4))), float)
    tries = X + g[:, :1, None] * D + (g[:, 1:] @ across)[:, None]
    X = tries[np.minimum(away(M, L, tries), FAR_MM).mean(1).argmin()]
    for _ in range(8):
        to = away(M, L, X, to=True) - X
        d = np.linalg.norm(to, axis=1)
        n, near = to / np.maximum(d, 1e-6)[:, None], d < FAR_MM
        best.append(np.minimum(d, FAR_MM).mean())
        X = X + np.linalg.solve(n[near].T @ n[near] + (0.02 * near.sum() + 1e-6) * np.eye(3), n[near].T @ d[near])
    return min(best)


def stray(M, L, k):
    """(overlap, mm, mm) of the mesh M with the outline of view k, moved by some pixels to where they agree best,
    neither counted where a neighbour hides it: the width of the thickest patch that only one of the two covers, and
    how far apart the outlines are on average. A wrong edge is a thin rim; a part that is missing or too much, or a
    hole filled up, is thick, however large the rest."""
    v, mask, ign = L.sil[k]
    seen = heldout.silhouette(*M, v)
    _, iou, t = heldout.iou_shift(seen, mask, ign, SHIFT_PX if L.fixed[k] else heldout.SHIFT_MAX_PX)
    seen = cv2.warpAffine(seen.astype(np.uint8), np.float32([[1, 0, t[0]], [0, 1, t[1]]]), seen.shape[::-1]) > 0
    mm, only = (v.T[2, :3] @ L.C + v.T[2, 3]) * 1000 / v.K[0, 0], [a & ~ign for a in (seen & ~mask, mask & ~seen)]
    px = max(cv2.distanceTransform(np.pad(a, 1).astype(np.uint8), cv2.DIST_L2, 5).max() for a in only)
    return iou, 2 * float(px) * mm, np.sum(only) * mm / (mask & ~inner(mask)).sum()


def pieces(F):
    """How many pieces the triangles F come in."""
    return connected_components(coo_matrix((np.ones(F.size), (F.ravel(), np.roll(F, 1, 1).ravel()))))[0]


def judge(m, L, mesh, carve):
    """(taken?, why) for m against the hull mesh; carve(left out names) -> the hull's mesh without those views, or None:
    then there is nothing to compare, and the views count for neither. Without a view, and a fixed camera's depth with
    it, m is only fitted again from where it is, not found again: this tells a wrong shape, not a lucky start."""
    f, w = np.flatnonzero(L.fixed), np.flatnonzero(~L.fixed)
    folds = [q for q in [*f[:, None], *(w[k::3] for k in range(3))] if len(q)]
    got, far = [], []
    for q, out in zip(refine([m] * len(folds), L, 80, drop=[np.isin(np.arange(len(L.sil)), q) for q in folds]), folds):
        both = mesh_of(q, L, 2.0), carve({L.sil[k][0].name for k in out})
        if both[1] is None:
            continue
        got += [[stray(M, L, k)[0] for M in both] for k in out]
        far += [[form(M, L, k) for M in both] for k in {L.sil[k][0].group for k in out} & {L.depth[j] for j in L.J}]
    if not far:
        return False, "no fixed camera's outline and depth can be left out: nothing to judge it by"
    (a, b), (da, db) = np.mean(got, 0), max(far, key=lambda q: q[0] - q[1])
    M = mesh_of(m, L)
    (fa, ta, rim), (fb, *_) = (np.array([stray(q, L, k) for k in f]).T for q in (M, mesh))
    ok = (a >= b and np.median(got, 0)[0] >= heldout.IOU_MIN and max(ta) <= PATCH_MM and max(rim) <= RIM_MM
          and da <= db + FORM_MM)
    return bool(ok), (f"left-out views {a:.3f}, the hull {b:.3f}; fixed cameras {np.mean(fa):.3f}, the hull "
                      f"{np.mean(fb):.3f}, thickest patch {max(ta):.1f} mm, rim {max(rim):.2f} mm; left-out depth's "
                      f"form {da:.1f} mm, the hull {db:.1f}")


def two(m, others, L):
    """(taken?, why) for m where too few outlines exist to leave some out: how it fits the fixed cameras' masks, and how
    far the shapes of other searches that fit as well are from it: what the outlines do not hold differs there."""
    ta, rim = np.array([stray(mesh_of(m, L), L, k)[1:] for k in np.flatnonzero(L.fixed)]).max(0)
    mm = lambda A, B: np.r_[away(A, L, (B[0] - L.C) * 1000), away(B, L, (A[0] - L.C) * 1000)]
    A, rivals = mesh_of(m, L, 2.0), [o for o in others if o.score < m.score + RIVAL]
    apart = max((np.percentile(mm(A, mesh_of(o, L, 2.0)), 95) for o in rivals), default=0.0)
    return bool(ta <= PATCH_MM and rim <= RIM_MM and apart <= APART_MM), (
        f"fixed cameras' thickest patch {ta:.1f} mm, rim {rim:.2f} mm; {len(rivals)} of {len(others)} other searches "
        f"fit as well, up to {apart:.1f} mm off")


def describe(m):
    size = [" x ".join(f"{a:.1f}" for a in sorted(2 * e)) for e in m.e]
    return " + ".join(f"ball {2 * m.e[k, 0]:.1f}" if k in m.ball else "box " + size[k] for k in range(m.K)) + " mm"


def search(mesh, L, start=0):
    """The unions of solids found for a hull's mesh, one of each search."""
    return solve(mesh, L, [*range(start, start + SEARCHES), None], PACE) if len(L.sil) < 4 else solve(mesh, L, [start])


def fit_union(mesh, sil, dep, plane, carve, start=0, high=None, keep=None):
    """(mesh, why): the union of solids to put in the place of an object's hull mesh (V m, F), or None and the reason.
    sil, dep: as hull.carve takes them; plane (n, d): what the object stands on; carve(names of views) -> the hull
    without these, or None; start: the seed of the random starts; high: its height (m) by the arm's depth;
    keep: a list that gets what was found, taken or not. Everything runs from fixed seeds."""
    L = Looks(sil, dep, mesh, plane)
    few = len(L.sil) < 4
    if few and L.fixed.sum() < 2:
        return None, f"{len(L.sil)} outlines, too few to leave some out"
    found = search(mesh, L, start)
    if keep is not None:
        keep += found
    found = [m for m in found if not (few and m.flat)]
    if not found:
        return None, "every search ends with a solid as thin as it may be"
    m, *others = sorted(found, key=lambda m: m.score)
    if m.K == 1 and not m.ball:
        return None, f"{describe(m)}: a single box, which is the box fit's to find"
    what, low = describe(m), m.lowest(L)
    if pieces(mesh_of(m, L, 2.0)[1]) > 1:
        return None, f"{what}: not in one piece"
    if abs(low) > STAND_MM:
        return None, f"{what}: its lowest point {low:+.1f} mm from what it stands on"
    if few:
        ok, why = two(m, others, L)
        return mesh_of(m.but(c=m.c - low * L.n), L) if ok else None, f"{what}, set {-low:+.1f} mm; {why}"
    m = m.but(c=m.c - low * L.n)
    top, known = level(m, L, high and 1000 * high)
    size, share = held(m, L, known)     # of the union where the outlines fit best: with another top they would trade
    if known:                           # its error for the other sizes
        m, what = top, what + f", {1000 * high:.1f} mm high by the arm's depth"
    if share < HELD:
        return None, f"{what}: the outlines do not hold its size {size:.1f} mm ({share:.3f} of {HELD})"
    ok, why = judge(m, L, mesh, carve)
    return mesh_of(m, L) if ok else None, f"{what}, set {-low:+.1f} mm; size held {share:.2f}; {why}"


def fit_and_screen(mesh, sil, dep, plane, carve, screen, high=None):
    """fit_union(), screen() where it is taken (the arm frames whose masks are bad, as the box fit has them), and all it found."""
    found = []
    got, why = fit_union(mesh, sil, dep, plane, carve, high=high, keep=found)
    return got, why, [] if got is None else screen(), found
