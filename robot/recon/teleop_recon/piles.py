"""The joints of a pile whose things lie (almost) parallel: hardcover books, found in the fixed cameras' pictures.

stack.split tells a pile from one thing by levels turned against each other. A pile pushed together has none, and its
depth is one block's. Its side faces laid flat in the pictures show what a block does not have:

- bars: a book's pages are a bright, colourless, straight bar along its face, between its boards. Two of them, one above
  the other with a narrow band between, are two books, or one thing with a band or a line around it;
- pokes: what tells them apart. The boards stick out past the pages, so where the pile's outline is seen against what is
  behind it, the band goes on past the bar's end and beside the bar's end is background. A tape, a stripe or a lid's gap
  ends with its box, and a label's surroundings are the box's own colour.

Every joint needs its own poke, and the bars have to account for the whole height: in doubt it stays one part. The levels'
outlines and heights then come from the bars' lines and ends in the pictures and the raw depth of the side faces together.
Lengths are mm in here."""
import math

import cv2
import numpy as np
from scipy.optimize import least_squares

from . import stack
from .geom import plane_basis

MM = 0.5                # a flat picture's cell: about a pixel of the fixed cameras at the table
FACING = 0.2            # a face is read when it looks at the camera at least this much (cosine; below, 5 mm are 1 px)
PAD = 25.0              # what a flat picture shows beside the face
BAR_LONG = 0.5          # a bar runs along at least this share of the face ...
BAR_H = (4.0, 70.0)     # ... is this high ...
BAR_FIT = 0.8           # ... with edges this straight, in this share of its columns
BAR_CONTRAST = 20       # grey levels between it and the strips above and below it
BAND = (1.5, 20.0)      # the band between two bars: two boards (1.5 to 4 mm each), the gap, and the upper pages' shade
REST = 14.0             # the lowest bar begins, and the highest ends, this near the table and the top: a board, and the
                        # error of a height read on the block's face when the book's own lies up to 10 mm from it
BOARD_AT = 1.0, 2.0, 3.0        # a board is looked for in strips 1.5 mm high, this far above and below the pages
POKE_MIN = 2.4          # a board sticks out past the pages by this much: over twice the end's error (1 mm)
BOARD, INSET = (2.5, 0.7), (3.0, 1.5)       # hard covers: thickness, and overhang past the pages (usual value, spread)
SHADE = 4.0             # px a bar may begin below its upper board for 1 px of any other line: the board shades the pages
LEVEL_SIGMA = np.array([8.0, 8.0, 1.0, 8.0, 8.0])      # a level against the block: middle, turn (deg), half sides;
TOP_SURE = 0.4          # ... the highest one, whose own cover gave the block's outline, that much of it
REACH = 12.0, 32.0      # a level's end is looked for from this far inside the block's edge to this far outside it ...
RIM_SPREAD = 3.0        # ... is one upright edge: all along its height in one place, within this ...
END_PX = 1.0            # ... and is that sure


class _Face:
    """Side face e of the block (corner e to e + 1) laid flat out of view v: img, ok, and per end whether the thing's
    outline is there (free) or another face the camera sees."""

    def __init__(self, v, q, e, plane, top):
        n, d = plane
        self.v, self.e, self.n = v, e, n
        self.K, self.T = np.asarray(v["K"], float), np.asarray(v["T"], float)
        self.g = _facing(q, e, plane, self.T)
        self.free = _facing(q, e - 1, plane, self.T) < 0.05, _facing(q, e + 1, plane, self.T) < 0.05
        self.A, B = _on_table(q[e], plane), _on_table(q[(e + 1) % 4], plane)
        self.L = float(np.linalg.norm(B - self.A)) * 1000
        self.ax, self.h1 = (B - self.A) * 1000 / self.L, top * 1000 + 12
        yy, xx = np.indices((int((self.h1 + PAD) / MM), int((self.L + 2 * PAD) / MM)))
        self.good = np.asarray(v["valid"], bool)
        if v.get("hidden") is not None:
            self.good = self.good & ~v["hidden"]
        self.img, self.ok = self.see(np.stack([xx, yy], -1))

    def see(self, c):
        """The view's colours at cells c of the flat picture, and where they may be used."""
        x = self.px(c).astype(np.float32)
        return (cv2.remap(np.ascontiguousarray(self.v["img"]), x[..., 0], x[..., 1], cv2.INTER_LINEAR).astype(np.float32),
                cv2.remap(self.good.astype(np.uint8), x[..., 0], x[..., 1], cv2.INTER_NEAREST) > 0)

    def px(self, c):
        """Cells (x, y) of the flat picture in the view's pixels."""
        s, h = (np.asarray(c)[..., :1] * MM - PAD) / 1000, (self.h1 - np.asarray(c)[..., 1:] * MM) / 1000
        return _project(self.A + s * self.ax + h * self.n, self.K, self.T)

    def height(self, y):
        return self.h1 - y * MM

    def strip(self, line, o0, o1, x):
        """The mean colour at columns x between o0 and o1 below a line, and where all of it may be used."""
        o = np.arange(o0, o1 + 0.01, MM)[:, None] / MM
        X, Y = np.repeat(x[None], len(o), 0).astype(np.float32), (np.polyval(line, x)[None] + o).astype(np.float32)
        return (cv2.remap(self.img, X, Y, cv2.INTER_LINEAR).mean(0),
                (cv2.remap(self.ok.astype(np.uint8), X, Y, cv2.INTER_NEAREST) > 0).all(0))


def _project(X, K, T):
    Y = X @ T[:3, :3].T + T[:3, 3]
    return Y[..., :2] / Y[..., 2:] * K[[0, 1], [0, 1]] + K[:2, 2]


def _on_table(q, plane):
    u, v = plane_basis(plane[0])
    return q[0] * u + q[1] * v - plane[1] * plane[0]


def _facing(q, e, plane, T):
    A, B = _on_table(q[e % 4], plane), _on_table(q[(e + 1) % 4], plane)
    o, g = np.cross(B - A, plane[0]), -T[:3, :3].T @ T[:3, 3] - (A + B) / 2
    return float(g @ o / np.linalg.norm(o) / np.linalg.norm(g))


def _line(x, y, tol):
    """A line through most of the points, and the share of them within tol of it."""
    k = np.ones(len(x), bool)
    for _ in range(6):
        if k.sum() < 10:
            return np.zeros(2), 0.0
        p = np.polyfit(x[k], y[k], 1)
        r = np.abs(np.polyval(p, x) - y)
        k = r < max(tol, min(2 * np.median(r), 4 * tol))
    return p, float((r < tol).mean())


def bars(f):
    """The bars of pages in flat face f, highest first: dicts x0, x1 (ends), top, bot (lines), T, B (their rows)."""
    lo, hi = f.img.min(2), f.img.max(2)
    use, out, best = (hi - lo < 0.3 * hi + 6) & f.ok, [], []
    for t in range(56, 236, 6):
        n, lab, st, _ = cv2.connectedComponentsWithStats(((lo > t) & use).astype(np.uint8), connectivity=4)
        for j in range(1, n):
            x, y, w, h, a = st[j]
            if w * MM < BAR_LONG * f.L or h * MM < BAR_H[0] or a * MM < BAR_LONG * f.L * BAR_H[0] / MM:
                continue
            c = lab[y:y + h, x:x + w] == j
            cols = np.flatnonzero(c.sum(0) >= BAR_H[0] / MM)
            if len(cols) * MM < BAR_LONG * f.L:
                continue
            c, xs = c[:, cols], x + cols
            tp, bt = y + c.argmax(0), y + h - 1 - c[::-1].argmax(0)
            # what may not be used can cut the bar off along a stretch: there its end is not the bar's edge, and says nothing
            ct, cb = ~f.ok[np.maximum(tp - 2, 0), xs], ~f.ok[np.minimum(bt + 2, len(f.ok) - 1), xs]
            (p, s), (q, r) = _line(xs[~ct], tp[~ct], BAR_FIT / MM), _line(xs[~cb], bt[~cb], BAR_FIT / MM)
            if min(s, r) < BAR_FIT or max(abs(p[0]), abs(q[0])) > 0.09 or abs(p[0] - q[0]) > 0.035:
                continue
            on = xs[(ct | (np.abs(np.polyval(p, xs) - tp) < 1.2 / MM)) & (cb | (np.abs(np.polyval(q, xs) - bt) < 1.2 / MM))]
            if (on[-1] - on[0]) * MM < BAR_LONG * f.L:
                continue
            m = (on[0] + on[-1]) / 2
            b = dict(x0=on[0], x1=on[-1], top=p, bot=q, T=np.polyval(p, m), B=np.polyval(q, m))
            xs = np.linspace(on[0] + 4, on[-1] - 4, 60)
            up, down, *ins = (np.median(f.strip(l, o, o, xs)[0].min(1))
                              for l, o in ((p, -1.8), (q, 1.8), (p, 2.0), (q, -2.0)))
            if BAR_H[0] <= (b["B"] - b["T"]) * MM <= BAR_H[1] and np.mean(ins) - max(up, down) >= BAR_CONTRAST:
                out.append((abs(t - (np.mean(ins) + max(up, down)) / 2), len(out), b))
    for _, _, b in sorted(out, key=lambda o: o[:2]):   # of one bar at several thresholds the one half way up its edges
        if all(min(b["B"], q["B"]) - max(b["T"], q["T"]) < 0.3 * min(b["B"] - b["T"], q["B"] - q["T"]) for q in best):
            best.append(b)
    return sorted(best, key=lambda b: b["T"])


def pokes(f, b, B=()):
    """How far the boards (above, below) stick out past bar b's ends where only background is beside it; 0: not seen to.
    B: the face's bars. Looked for all over the band to the next one: a board can be as dark there as the background."""
    best = [0.0, 0.0]
    room = (min([(b["T"] - a["B"]) * MM for a in B if a["B"] < b["T"]], default=0),
            min([(a["T"] - b["B"]) * MM for a in B if a["T"] > b["B"]], default=0))
    for side in (0, 1):
        if not f.free[side]:
            continue
        o = np.arange(-6, 12.01, MM)
        x = b["x0"] - o / MM if side == 0 else b["x1"] + o / MM
        inside, h = (x >= 0) & (x <= f.img.shape[1] - 1), (b["B"] - b["T"]) * MM

        def upto(ok):
            bad = np.flatnonzero(~(ok & inside))
            return bad[0] if len(bad) else len(o)
        pages, ok = f.strip(b["top"], 0.3 * h, 0.7 * h, x)
        n = upto(ok)
        if o[n - 1] < 3:
            continue
        g = np.abs(pages[4:] - pages[:-4]).max(1)
        w = np.abs(o[2:-2]) <= 2.5
        end = o[2:-2][w][g[w].argmax()]
        for i, l, d in ((i, l, d) for i, l in enumerate((b["top"], b["bot"])) for d in BOARD_AT if d == 1 or d + 2.5 < room[i]):
            board, ok = f.strip(l, *sorted((d * (2 * i - 1), (d + 1.5) * (2 * i - 1))), x)
            m = min(n, upto(ok))
            if o[m - 1] < 3:
                continue
            own = np.median(board[(o > end - 4) & (o < end - 0.5)], 0)
            tol = 0.25 * np.abs(np.median(pages[o < -2], 0) - own).max()
            off = np.flatnonzero((np.abs(board - own).max(1) >= tol)[:m] & (o[:m] > end))
            stop = o[off[0]] if len(off) else o[m - 1]
            z = (o >= end + 1.25) & (o <= stop - 0.5)
            if stop - end >= POKE_MIN and np.abs(pages[z] - board[z]).max(1).mean() > max(tol, 14):
                best[i] = max(best[i], float(stop - end))
    return best


def rim(v, q, k, plane, top, lo, hi):
    """Where view v sees the thing end at its upright edge k (corner q[k]) between heights lo and hi: a face square to the
    view through that edge, and the end's column in it; row by row where the plain ground beside it turns into something
    else, and as a back is round, its furthest place. None: not on the outline, hidden, or no plain ground."""
    T = np.asarray(v["T"], float)
    if (_facing(q, k - 1, plane, T) > 0) == (_facing(q, k, plane, T) > 0):
        return None
    u, w = plane_basis(plane[0])
    g = -T[:3, :3].T @ T[:3, 3]
    g = np.array([g @ u, g @ w]) - q[k]
    a = np.array([-g[1], g[0]]) / np.linalg.norm(g) * 0.05
    a = a if a @ (q.mean(0) - q[k]) > 0 else -a                     # inwards
    f = _Face(v, [q[k], q[k] + a, q[k] + a - g, q[k] - g], 0, plane, top)
    y = np.arange(f.h1 - hi + 0.25 * (hi - lo), f.h1 - lo - 0.25 * (hi - lo), MM) / MM
    x = (PAD + np.arange(-REACH[1], REACH[0], MM)) / MM
    I, ok = f.see(np.stack(np.meshgrid(x, y), -1))
    if not ok.all():
        return None
    n = int(5 / MM)
    D, at = np.abs(I - np.median(I[:, :n], 1, keepdims=True)).max(2), []
    for d in D:
        j = np.flatnonzero(d >= BAR_CONTRAST)
        if len(j) and j[0] > n:
            e = j[0] + int(np.argmin(np.diff(d[j[0]:], append=-1) > 0))         # the first of what is there, in full
            i = np.flatnonzero(d[:e + 1] < d[e] / 2)[-1]
            at.append(i + (d[e] / 2 - d[i]) / max(d[i + 1] - d[i], 1e-6))
    # the end of what lies below or beside it runs aslant through these rows
    if (len(at) < 0.8 * len(y) or np.percentile(D[:, :n], 90) > BAR_CONTRAST / 2
            or np.subtract(*np.percentile(at, (90, 10))) > RIM_SPREAD / MM):
        return None
    f.e = k
    return f, float(x[0] + np.percentile(at, 20))


def _piled(f, B):
    """Whether bars B of face f are books on each other from the table to the top."""
    band = [(b["T"] - a["B"]) * MM for a, b in zip(B, B[1:])]
    return (len(B) > 1 and all(BAND[0] <= x <= BAND[1] for x in band) and abs(f.height(B[-1]["B"])) <= REST
            and 0 <= f.h1 - 12 - f.height(B[0]["T"]) <= REST)         # higher up it is a bright cover, seen over its edge


class _Fit:
    """Levels under block (Slab) from bars: seen [(face, bar, level)]; side (q, h): the side faces' depth points, m."""

    def __init__(self, block, count, plane, side):
        self.block, self.n, self.plane, self.side = block, count, plane, side
        self.ends = []              # (face, column, level): rim's, where a view sees a level end
        self.x, self.sigma = None, LEVEL_SIGMA * np.r_[TOP_SURE, np.ones(count - 1)][:, None]

    def levels(self, x):
        """[(cx, cy, yaw, a, b)] (m, rad), heights of the tops and the table (mm), board, inset."""
        y = x[:5 * self.n].reshape(-1, 5) * self.sigma
        p = np.repeat(self.block.p[None], self.n, 0)
        p[:, :2] += y[:, :2] @ self.block.axes() / 1000
        p[:, 2] += np.radians(y[:, 2])
        p[:, 3:] += y[:, 3:] / 1000
        h = x[5 * self.n:6 * self.n]
        return p, np.r_[h, 0.0], BOARD[0] + BOARD[1] * x[6 * self.n], INSET[0] + INSET[1] * x[6 * self.n + 1]

    def edge(self, f, p, z, inset, shift):
        """Face f's edge of outline p, that much inside it and at height z, in the view: its two ends."""
        c, s = math.cos(p[2]), math.sin(p[2])
        k = stack.CORNERS[[f.e, (f.e + 1) % 4]] * (p[3:] - inset / 1000)
        q = p[:2] + k @ np.array([[c, s], [-s, c]])
        return _project(np.stack([_on_table(a, self.plane) for a in q]) + z / 1000 * f.n, f.K, f.T) + shift

    def off(self, x, f, b, i, cams):
        """Bar b's distance (px) from level i's pages: along its lower edge, its upper edge, and at its two ends."""
        p, h, board, inset = self.levels(x)
        shift = 2 * x[6 * self.n + 2 + 2 * cams.index(f.v["name"]):][:2] if f.v["name"] in cams else 0
        out = []
        for line, z, s in ((b["bot"], h[i + 1] + board, inset), (b["top"], h[i] - board, 0)):
            m = self.edge(f, p[i], z, s, shift)
            t = (m[1] - m[0]) / np.linalg.norm(m[1] - m[0])
            q = f.px([(c, np.polyval(line, c)) for c in np.linspace(b["x0"], b["x1"], 3)]) - m[0]
            r = q[:, 0] * t[1] - q[:, 1] * t[0]             # > 0: the bar's line lies above the model's
            out += list(r if s else np.where(r < 0, r / SHADE, r))
        m = self.edge(f, p[i], (h[i] + h[i + 1]) / 2, inset, shift)
        t = (m[1] - m[0]) / np.linalg.norm(m[1] - m[0])
        q = f.px([(c, (np.polyval(b["top"], c) + np.polyval(b["bot"], c)) / 2) for c in (b["x0"], b["x1"])])
        return np.array(out), np.sum((q - m) * t, 1)

    def beside(self, x, f, c, i, cams):
        """How far (px) the end that rim found lies from level i's upright edge, across it."""
        p, h, *_ = self.levels(x)
        z, shift = (h[i] + h[i + 1]) / 2, 2 * x[6 * self.n + 2 + 2 * cams.index(f.v["name"]):][:2]
        a, b = f.px([(c, (f.h1 - z) / MM), (c + 1, (f.h1 - z) / MM)])
        return (self.edge(f, p[i], z, 0, shift)[:1] - a) @ (b - a) / np.linalg.norm(b - a)

    def solve(self, seen, h0):
        cams = sorted({f.v["name"] for f, *_ in seen + self.ends})
        x0 = np.r_[np.zeros(5 * self.n), h0, np.zeros(2 + 2 * len(cams))] if self.x is None else \
            np.r_[self.x[:6 * self.n + 2], np.zeros(2 * len(cams))]
        # the side points of each level's own height, clear of the joints: which edge they lie on, and where
        pts, (_, h, _, _) = [], self.levels(x0)
        for i in range(self.n):
            q = self.side[0][(self.side[1] * 1000 > h[i + 1] + 4) & (self.side[1] * 1000 < h[i] - 4)]
            l = self.block.local(q)
            for ax, sg in ((0, 1), (0, -1), (1, 1), (1, -1)):
                half = self.block.p[3:]
                k = (np.abs(sg * l[:, ax] - half[ax]) < 0.015) & (np.abs(l[:, 1 - ax]) < 0.8 * half[1 - ax])
                if k.sum() >= 40:
                    pts.append((i, ax, sg, np.median(q[k], 0)))

        def res(x):
            p, h, _, inset = self.levels(x)
            r = [x[:5 * self.n], (h[:1] - h0[:1]) / 2.5, x[6 * self.n:], np.maximum(np.diff(h) + 6, 0)]
            for f, b, i in seen:
                a, e = self.off(x, f, b, i, cams)
                r += [a, _soft(e / 4)]
            r += [_soft(self.beside(x, *e, cams) / END_PX) for e in self.ends]
            for i, ax, sg, q in pts:                # the pages' face and the boards' edges: half the inset inside
                c, s = math.cos(p[i, 2]), math.sin(p[i, 2])
                u = np.array([[c, s], [-s, c]])[ax] @ (q - p[i, :2])
                r.append(_soft(np.array([(sg * u - p[i, 3 + ax]) * 1000 + inset / 2]) / 3))
            return np.concatenate(r)
        scale = np.r_[np.ones(5 * self.n), np.full(self.n, 3.0), np.ones(2 + 2 * len(cams))]
        self.x = least_squares(res, x0, x_scale=scale, max_nfev=40).x
        return cams


def _soft(r):
    return np.sign(r) * np.sqrt(2 * (np.sqrt(1 + r * r) - 1))


def find(near_it, plane, top, views, log=print):
    """[Slab], highest first, when the platform with its surface top m above plane is a pile of books lying parallel,
    else []. near_it: stack.around's points; views: the fixed cameras' (name, K, T, img, valid, hidden)."""
    got = stack.block(near_it, top) if near_it else None
    if got is None:
        return []
    block, side = got
    q = block.corners()
    faces = [_Face(v, q, e, plane, top) for v in views for e in range(4)
             if _facing(q, e, plane, np.asarray(v["T"], float)) > FACING]
    seen = [(f, [b for b in bars(f) if f.height(b["B"]) > -5]) for f in faces]     # lower ones lie on the table before it
    for f0, B in sorted(seen, key=lambda s: (-len(s[1]), -s[0].g)):
        if not _piled(f0, B):
            continue
        fit, use = _Fit(block, len(B), plane, side), [(f0, b, i) for i, b in enumerate(B)]
        h0 = np.r_[top * 1000, [(f0.height(a["B"]) + f0.height(b["T"])) / 2 for a, b in zip(B, B[1:])]]
        cams = fit.solve(use, h0)
        for f, C in seen:
            for b in C if f is not f0 else ():
                near = [np.abs(fit.off(fit.x, f, b, i, cams)[0]).max() for i in range(fit.n)]
                if min(near) < 6:
                    use.append((f, b, int(np.argmin(near))))
        # the depth says little of how far the pile goes on where no camera looks at its end: the backs say it
        h = fit.levels(fit.x)[1]
        for v in views:
            for k in range(4):
                for i in {*range(fit.n)} - {j for o, _, j in use if o.v is v and k in (o.e, (o.e + 1) % 4)}:
                    fit.ends += [(*r, i) for r in [rim(v, q, k, plane, top, h[i + 1], h[i])] if r]
        fit.solve(use, h0)
        out = np.zeros(len(B) - 1)
        for f, b, i in use:
            a = pokes(f, b, dict((id(o), C) for o, C in seen)[id(f)])
            for j, x in ((i - 1, a[0]), (i, a[1])):
                if 0 <= j < len(out):
                    out[j] = max(out[j], x)
        log(f"      {len(B)} bars of pages in {f0.v['name']}, {len(use)} in all; boards stick out "
            f"{', '.join(f'{x:.1f}' for x in out)} mm at the joints")
        if out.min() < POKE_MIN:
            continue
        p, h, board, inset = fit.levels(fit.x)
        slabs = [stack.Slab(a, t / 1000, b / 1000) for a, t, b in zip(p, h, h[1:])]
        if min(s.top - s.base for s in slabs) < 0.006:
            continue
        for s in slabs:
            log(f"      level {s}")
        return slabs
    return []
