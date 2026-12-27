"""The sizes of a stack's levels from their own lines in the fixed cameras' pictures (after stack.refine), for hardcover
books: a page side shows a bright band of paper between two dark boards, and the band's two borders hold the book's height
and place without its mask, its cover's depth or the table's.

Three steps, in rounds that look ever nearer:
- pages(): a side a camera sees, laid flat: does it show the band, and where are its borders;
- the sides of each level's outline (creases.read), a spine's as round as it is;
- one fit of all levels to all lines, the cameras shifted and turned a little, the table's height a guess like others.
A width or a length its lines do not hold stays the masks'. Without any pages, or with lines that do not meet, all do."""
import math

import cv2
import numpy as np
from scipy import ndimage

from . import creases, stack
from .geom import plane_basis

ROUNDS_MM = (5.0, 3.0, 2.0)     # a line is looked for this near its place: the masks' size error, then less
BOARD_M, BOARD_SD = 0.0030, 0.0004      # binder's board is 2 to 3 mm, and its cloth and end paper half a millimetre
INSET_M, INSET_SD = 0.003, 0.001        # ... and stands 3 mm over the pages (the binders' usual square, 1/8 inch)
ARCH, ARCH_SD = 0.15, 0.08      # a spine's arch out of its boards, by the book's thickness: 0 flat, 0.29 the binders' third of a circle
GAP_M, GAP_SD = 0.0005, 0.0007          # books lie on each other with a little air
TABLE_SD = 0.003                        # the support's height by the depth cameras (glossy: 3 mm off)
EDGE_SD, HEIGHT_SD = 0.006, 0.004       # the masks' outline and the depth's heights: what no line says stays there
PAPER = 1.5                     # the band's darkest channel against what lies above and below it, in linear light ...
BAND = 0.25                     # the band is at least this share of a book's height: two boards, and what the lower one hides
PAPER_SHARE = 0.8               # ... over this share of its length,
RIPPLE = 0.15                   # ... as even as paper along it (0.01 to 0.03; a title's letters 0.5)
FLAT_M = 0.0005                 # a face laid flat: this much of its height a row
STEEP_PX = 0.3                  # a face is read when 1 mm of its height is this many pixels
END_M = 0.008                   # the lines' ends are left out: corners are round, and pages end before the boards
PRINT_PX = 8                    # a title's letters are 5 mm high or so, 4 to 7 pixels here
MIN_PX = 12                     # a shorter piece of a line says too little of its place and turn
LINE_PX = 0.5                   # a line's own error (blur, calibration inside one picture)
SIDE_PX = 1.0                   # an outline's: what lies behind it is not known
USUAL_SD, INSET_MIN_M = 2.0, 0.0015     # boards or an overhang this far from the usual, or hardly any, are no hardcover's
MAX_THICK_M = 0.005             # a thickness changes less than this,
MAX_CHANGE_M, MAX_SD_M, MAX_MISS_PX = 0.012, 0.003, 1.0    # a size changes less than this (the masks are 2 to 5 mm off) and is known
                                # this well (else the masks' size is as good), and no line misses its edge by more than a pixel
SIDES = ((1, 0), (-1, 0), (0, 1), (0, -1))      # an outline's sides by their normal: +a -a +b -b


class Eye:
    """One picture's camera, shifted by off (px) and turned by turn (rad) about the point c."""
    def __init__(self, pic, c, off=(0.0, 0.0), turn=(0.0, 0.0, 0.0)):
        R, t = pic.T[:3, :3], pic.T[:3, 3]
        self.R = cv2.Rodrigues(np.array(turn, float))[0] @ R
        self.t = R @ c + t - self.R @ c
        self.f, self.c, self.C = pic.K[[0, 1], [0, 1]], pic.K[:2, 2] + off, -self.R.T @ self.t

    def px(self, X):
        Y = X @ self.R.T + self.t
        return Y[..., :2] / Y[..., 2:] * self.f + self.c


class Book:
    """A level: y = (edges +a -a +b -b moved out, yaw, top, base) from slab s; frame: (u, v, n, d)."""
    def __init__(self, s, y, frame):
        u, v, n, d = frame
        yaw = s.p[2] + y[4]
        c, si = math.cos(yaw), math.sin(yaw)
        self.half = s.p[3:] + [(y[0] + y[1]) / 2, (y[2] + y[3]) / 2]
        m = np.array([(y[0] - y[1]) / 2, (y[2] - y[3]) / 2])
        self.p = np.r_[s.p[:2] + [c * m[0] - si * m[1], si * m[0] + c * m[1]], yaw, self.half]
        self.top, self.base = s.top + y[5], s.base + y[6]
        self.ax, self.n = np.array([c * u + si * v, c * v - si * u]), n
        self.o = self.p[0] * u + self.p[1] * v - d * n

    def side(self, k, z, inset=0.0, ends=(END_M, END_M)):
        """The two ends of the line along side k, inset from it, at height z."""
        i = 0 if SIDES[k][0] else 1
        out, along = sum(SIDES[k]) * self.ax[i], self.ax[1 - i]
        o = self.o + out * (self.half[i] - inset) + z * self.n
        h = self.half[1 - i]
        return o + np.outer([-h + min(ends[0], h / 2), h - min(ends[1], h / 2)], along)

    def faces(self, k, eye):
        X = self.side(k, self.top)
        return (eye.C - X[0]) @ self.out(k) > 0

    def out(self, k):
        return SIDES[k][0] * self.ax[0] + SIDES[k][1] * self.ax[1]

    def outline(self, k, eye, arch=0.0):
        """Side k's line in the outline of a picture that looks down on it: the lower edge of a side that faces it, the
        upper one of a side that does not; arch: how far the side stands out in the middle of its height (half an ellipse)."""
        o, h = self.out(k), (self.top - self.base) / 2
        X = self.side(k, self.base + h, arch)
        w = np.cross(X[1] - X[0], X.mean(0) - eye.C)
        w *= np.sign(w @ (o - self.n if self.faces(k, eye) else o + self.n))
        a, b = arch * (w @ o), h * (w @ self.n)         # the point of the ellipse that the view's plane touches
        return X + (arch * a * o + h * b * self.n) / math.hypot(a, b)


def pages(I, ok, eye, b, k):
    """Side k of book b laid flat, its length by its height, from I (linear light): the heights (m) of the lower and the
    upper border of its band of pages, or None: no band, hidden, or seen too flat."""
    h = np.arange(b.base - 0.007, b.top + 0.007, FLAT_M)
    A = b.side(k, 0.0)
    X = A[0] + np.linspace(0, 1, 100)[None, :, None] * (A[1] - A[0]) + h[:, None, None] * b.n
    p, scale = eye.px(X).astype(np.float32), steep(b, k, eye)
    if scale < STEEP_PX:
        return None
    see = cv2.remap(ok, p[..., 0], p[..., 1], cv2.INTER_NEAREST, borderValue=0) > 0
    m = np.where(see, cv2.remap(I.min(2), p[..., 0], p[..., 1], cv2.INTER_LINEAR), np.nan)
    m = m[:, see[14:-14].mean(0) > 0.8]          # the columns whose own height is seen
    if m.shape[1] < 10:
        return None
    f = np.array([np.median(r[~np.isnan(r)]) if (~np.isnan(r)).sum() > 5 else np.nan for r in m])
    f = np.interp(h, h[~np.isnan(f)], f[~np.isnan(f)])
    g = np.gradient(ndimage.gaussian_filter1d(f, 2))
    near = lambda f: [i for i in range(4, len(h) - 4) if f[i] > 0 and f[i] == f[i - 3:i + 4].max()]
    t, best, r = b.top - b.base, (0.0, None), int((0.002 + 0.002 / scale) / FLAT_M)
    low = lambda a: np.where(np.isnan(a).all(0), np.nan, np.nan_to_num(a, nan=9.0).min(0))
    for i in near(g):
        for j in near(-g):
            if not BAND * t < h[j] - h[i] < t or g[i] - g[j] <= best[0]:
                continue
            dark, q = np.maximum(low(m[max(i - r, 0):i]), low(m[j + 1:j + 1 + r])), (j - i) // 4
            c = np.nanmedian(m[i + q:j - q + 1], 0)
            even = np.median(np.abs(c - ndimage.gaussian_filter1d(c, 4))) <= RIPPLE * np.median(c)
            sees = ~np.isnan(dark)              # both borders in sight
            if even and sees.sum() >= 10 and (c > PAPER * dark)[sees].mean() >= PAPER_SHARE:
                best = g[i] - g[j], (h[i], h[j])
    return best[1]


def clip(ok, p):
    """The longest seen piece of the line p (2, 2), its two ends; None when it is shorter than MIN_PX."""
    L = np.linalg.norm(p[1] - p[0])
    q = (p[0] + np.linspace(0, 1, int(L) + 2)[:, None] * (p[1] - p[0])).astype(np.float32)
    lab, m = ndimage.label(cv2.remap(ok, q[None, :, 0], q[None, :, 1], cv2.INTER_NEAREST, borderValue=0)[0])
    if not m:
        return None
    i = np.flatnonzero(lab == 1 + np.bincount(lab)[1:].argmax())
    return q[[i[0], i[-1]]].astype(float) if len(i) >= MIN_PX else None


def printed(I, p, mid, deep):
    """The step at the line p is one side of a bar, dark again within deep px on the inside (mid: the level's middle):
    a row of letters or a stripe, not the outline."""
    n, _, L = creases.normal(p)
    x = np.sign((p.mean(0) - mid) @ n) * np.arange(-deep, 4.0)
    a = np.median(creases.across(I, p, np.arange(2, L - 2, 1.0), x), 0)
    step = a[deep - 2] - a[-1]
    return bool(((a[:deep - 2] - a[-1]) @ step).min() < 0.3 * (step @ step))


def steep(b, k, eye):
    """How many pixels, across its length, 1 mm of the height of b's side k is in the picture."""
    p = eye.px(np.stack([b.side(k, b.base), b.side(k, b.top)]))
    return float(np.abs((p[1] - p[0]) @ creases.normal(p[0])[0]).mean() / (b.top - b.base) / 1000)


def fit(slabs, pics, log=print):
    """dict(slabs: the levels (highest first) with the sizes their lines in pics (stack.Picture) say, or as they were, and why;
    and what was read: lines, miss (px), sd (m: width, length, thickness), band, spine, shared: board, inset, spine's round)."""
    n, d = pics[0].plane
    frame = (*plane_basis(n), n, d)
    N, V = len(slabs), len(pics)
    I = [(p.img.astype(np.float32) / 255) ** 2.2 for p in pics]
    c = Book(slabs[0], np.zeros(7), frame).o + slabs[0].base * n
    # per level: its four sides, yaw, top, base; then board, inset, spine; then per camera: shift, turn
    step = np.r_[np.tile([.001] * 4 + [.01, .001, .001], N), .001, .001, .05, np.tile([1, 1, .01, .01, .01], V)]
    prior = np.r_[np.tile([EDGE_SD] * 4 + [0.05, HEIGHT_SD, HEIGHT_SD], N), BOARD_SD, INSET_SD, ARCH_SD,
                  np.tile([creases.SHIFT_PX] * 2 + [creases.TURN] * 3, V)]
    x, lines, spine = np.zeros(len(step)), [], [None] * N

    def parts(x):
        bs = [Book(s, x[7 * i:7 * i + 7], frame) for i, s in enumerate(slabs)]
        e = x[7 * N + 3:].reshape(V, 5)
        return bs, np.array([BOARD_M, INSET_M, ARCH]) + x[7 * N:7 * N + 3], [Eye(p, c, y[:2], y[2:5]) for p, y in zip(pics, e)]

    def at(bs, sh, eyes, l):
        v, i, k, what = l[:4]
        b, (board, inset, arch) = bs[i], sh
        if what == "low":
            X = b.side(k, b.base + board, inset)
        elif what == "high":
            X = b.side(k, b.top - board)
        else:
            X = b.outline(k, eyes[v], max(arch, 0.0) * (b.top - b.base) if spine[i] == k else 0.0)
        return eyes[v].px(X)

    def off(x):
        q = parts(x)
        P = [at(*q, l) for l in lines]
        return np.array([(l[4] - p[0]) @ creases.normal(p)[0] for l, p in zip(lines, P)]).reshape(-1, 2)

    def solve(x, free=1.0, rounds=2):
        """Gauss-Newton with soft weights -> x and its covariance; a line moves with its own level and camera only."""
        r = np.arange(N)
        gaps = np.zeros((N, len(x)))
        gaps[r, 7 * r + 6] = 1
        gaps[r[:-1], 7 * r[:-1] + 12] = -1
        rest = np.array([s.base - t.top - GAP_M for s, t in zip(slabs, slabs[1:])] + [slabs[-1].base])
        gs = np.r_[[GAP_SD] * (N - 1), TABLE_SD]
        col = np.array([[7 * l[1] + j for j in range(7)] + [7 * N + j for j in range(3)] + [7 * N + 3 + 5 * l[0] + j
                        for j in range(5)] for l in lines], int).reshape(-1, 15)
        first = np.r_[[7 * r + j for j in range(7)]].tolist() + [[7 * N + j] for j in range(3)] + \
            [[7 * N + 3 + 5 * v + j for v in range(V)] for j in range(5)]
        sig = np.array([l[5] for l in lines])[:, None]
        for _ in range(rounds):
            e, J = off(x), np.zeros((len(lines), 2, len(x)))
            for g, c_ in enumerate(first):
                y = x.copy()
                y[c_] += step[c_]
                J[np.arange(len(lines)), :, col[:, g]] = (off(y) - e) / step[c_[0]]
            w = (1 + (e / sig) ** 2) ** -0.25 / sig         # a line far off pulls evenly, not by its square
            A = np.concatenate([(J * w[..., None]).reshape(-1, len(x)), np.diag(1 / prior), gaps / gs[:, None]]) * free
            b = np.concatenate([(e * w).ravel(), x / prior, (rest + gaps @ x) / gs])
            C = np.linalg.pinv(A.T @ A)
            x = x - C @ (A.T @ b)
        return x, C

    for mm in ROUNDS_MM:
        bs, sh, eyes = parts(x)
        got, band = [], {}
        clear = []                          # per picture and level: where nothing over it hides it
        for v, p in enumerate(pics):
            over, z = np.zeros(p.good.shape, np.uint8), []
            for b in bs:
                z.append(cv2.erode((p.good & (over == 0)).astype(np.uint8), np.ones((5, 5), np.uint8)))
                q = np.concatenate([b.side(k, h, 0, (0, 0)) for k in range(4) for h in (b.base, b.top)])
                cv2.fillConvexPoly(over, cv2.convexHull(eyes[v].px(q).astype(np.float32)).astype(np.int32), 1)
            clear.append(z)
        for v in range(V):
            for i, b in enumerate(bs):
                for k in range(4):
                    if b.faces(k, eyes[v]) and (q := pages(I[v], clear[v][i], eyes[v], b, k)) is not None:
                        band[v, i, k] = q
        for i, b in enumerate(bs):        # the spine: the long side across from pages, or the one seen that shows none
            paper = {q[2] for q in band if q[1] == i}
            bare = [k for k in (0, 1) if 1 - k in paper or any(b.faces(k, e) and steep(b, k, e) >= STEEP_PX for e in eyes)]
            bare = [k for k in bare if k not in paper]
            spine[i] = bare[0] if len(bare) == 1 and paper else None
        for v, e in enumerate(eyes):
            near = lambda b: mm / 1000 * e.f[0] / np.linalg.norm(b.o - e.C)
            for i, b in enumerate(bs):
                for k in range(4):
                    todo = []
                    if (v, i, k) in band:
                        for what, h, s in zip(("low", "high"), band[v, i, k], (1, -1)):
                            p = e.px(b.side(k, h))
                            up = (e.px(b.side(k, h + 0.001)) - p).mean(0) @ creases.normal(p)[0]
                            todo.append((what, p, 2.5, s * (1 if up > 0 else -1), LINE_PX))
                    elif not b.faces(k, e) or spine[i] == k or steep(b, k, e) < STEEP_PX:
                        w = near(b)
                        if b.faces(k, e) and spine[i] != k:           # seen flat: its two edges lie side by side
                            w = min(w, creases.GAP * steep(b, k, e) * 1000 * (b.top - b.base))
                        if w >= 1:
                            todo.append(("side", at(bs, sh, eyes, (v, i, k, "side")), w, 0, SIDE_PX))
                    for what, p, w, s, sig in todo:
                        p = clip(clear[v][i], p)
                        if p is None:
                            continue
                        r = creases.read(I[v], clear[v][i], p, w, s)
                        if r is None or r[0] is None:
                            continue
                        p = p + r[0][:, None] * creases.normal(p)[0]
                        if what != "side" or not b.faces(k, e) or not printed(I[v], p, e.px(b.o), max(int(min(PRINT_PX, 600 * steep(b, k, e) * (b.top - b.base))), 3)):
                            got.append((v, i, k, what, p, sig, r[1]))
        lines = got
        x, C = solve(x)
    M = np.zeros((3 * N, len(x)))
    for i in range(N):
        M[3 * i, 7 * i:7 * i + 2] = M[3 * i + 1, 7 * i + 2:7 * i + 4] = M[3 * i + 2, 7 * i + 5] = 1
        M[3 * i + 2, 7 * i + 6] = -1
    n0, free = len(lines), np.ones(len(x))
    for _ in range(4):
        x, C = solve(x * free, free)
        sd = np.where(np.abs(M) @ free > 0, np.sqrt(np.diag(M @ C @ M.T)), np.inf).reshape(N, 3)
        miss = np.abs(off(x)).mean(1)
        few = np.argwhere((sd[:, :2] > MAX_SD_M) & np.isfinite(sd[:, :2]))
        if not len(few) and miss.max(initial=0) <= MAX_MISS_PX:
            break
        for i, j in few:                # a width or a length too few lines say stays the masks'
            free[7 * i + 2 * j:7 * i + 2 * j + 2] = 0
        lines = [l for l, m in zip(lines, miss) if m <= MAX_MISS_PX]
    bs, sh, eyes = parts(x)
    grow = (M @ x).reshape(N, 3)
    why = next((w for bad, w in (
        (not band, "no pages seen"),
        (not free.reshape(-1)[:7 * N].all() and not any(free[7 * i:7 * i + 4].all() for i in range(N)), "too few lines"),
        (sd[:, 2].max() > MAX_SD_M, f"a height known to {1000 * sd[:, 2].max():.1f} mm only"),
        (miss.max(initial=0) > MAX_MISS_PX or len(lines) < 0.8 * n0, f"{n0 - len(lines)} of {n0} lines are not where they belong"),
        (abs(sh[0] - BOARD_M) > USUAL_SD * BOARD_SD or abs(sh[1] - INSET_M) > USUAL_SD * INSET_SD or sh[1] < INSET_MIN_M,
         f"no hardcovers: boards {1000 * sh[0]:.1f} mm, {1000 * sh[1]:.1f} over the pages"),
        (np.abs(grow).max() > MAX_CHANGE_M or np.abs(grow[:, 2]).max() > MAX_THICK_M, "a size far from the masks'")) if bad), "")
    new = [stack.Slab(b.p, b.top, b.base) for b in bs]
    for a, b in zip(new, slabs):
        a.seen, a.side_med, a.cover_out, a.free_in = b.seen, b.side_med, b.cover_out, b.free_in
    log(f"      levels from their own lines: {len(lines)} lines, {len(band)} bands of pages, miss {np.mean(miss):.2f} px (worst "
        f"{miss.max(initial=0):.2f}), "
        f"sizes within {1000 * sd[sd <= MAX_SD_M].max(initial=0):.1f} mm, {(sd[:, :2] > MAX_SD_M).sum()} of {2 * N} sides too little seen: {'left as they were, ' + why if why else 'taken'}")
    if not why:
        for a, b in zip(new, slabs):
            log(f"      {b} -> {a}")
    return dict(slabs=slabs if why else new, new=new, why=why, books=bs, lines=lines, miss=miss, sd=sd, free=free, shared=sh, spine=spine,
                band=band, cams=x[7 * N + 3:].reshape(V, 5), at=lambda l: at(bs, sh, eyes, l))
