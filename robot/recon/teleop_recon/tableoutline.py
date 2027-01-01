"""Where the drawn table ends: its cells (surfaces.Support), cut and filled along the straight sides that were found (tablesides), and
with one straight cut at the workspace box where nobody saw a side, or past it where a thing stands there. Only the drawn table and what
is told about it come from here: what stands on the table, and what is table, is still decided on the support's own cells.

Everything happens on the plane, in the support's own axes (m). The plane is a grid of cells; the lines of the sides and of the box
split every cell they cross, so the pieces fit together without a gap, and each piece is table or is not."""
from collections import namedtuple

import numpy as np
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

from . import surfaces as sf
from . import tablesides as ts

MAX_SD_M = 0.010                # a side less sure than this (one sigma) counts as not found
STEP_M = 0.005                  # places along a side
BAND_M = (0.015, 0.025, 0.035)  # this far inside its line a side is asked whether the table goes on along it
GAP_M = 0.05                    # it goes on over holes up to this, and may have been seen this far past a corner
THROUGH_M = 0.03                # a camera looked through the plane over this much of the way: no table there
CORNER_COS = 0.87               # sides nearer to parallel than this have no corner
AHEAD_M = (0.030, 0.040, 0.050)  # ... and this far past it, whether the table was measured there: the line then runs into another part of it
FILL_M = 0.50                   # what the cells lack up to a side is filled this deep at most
OVER_M = 0.06                   # past a side everything goes this far, and further as long as the cells go on
HOLE_CELLS = 20                 # cells (cm2) in one piece that a camera looked through: a real hole
RAY_M = 1.0                     # past the box the table is closed by a side no further on than this
WIDE_M = 0.15                   # ... or by a border that was measured over at least this much of its edge
NEAR = 2                        # cells: a border point, or a place looked through, this near an edge measured it
SHORT_M = 0.05                  # stretches of an edge shorter than this take their neighbours' label
PIECE_SHARE = 0.02              # of the largest piece: smaller ones go (as in Support.finish)
RIM_M = 0.020                   # the table goes on this far past the foot of a thing that stands at a cut of ours or past it
FOOT_M = 0.010                  # a thing's foot: what of it is this near its lowest place
STANDS_M = 0.015                # ... which is no higher over the plane than this
ON_LINE_M = 2e-5                # a corner this near a line lies on it
CHAIN_M = 0.0015                # how far the told outline may lie off the drawn edge where it isn't straight

Line = namedtuple("Line", "m c")                # the places p with p @ m = c; m points to the outside
Outline = namedtuple("Outline", "V F cls inside outline")
Strip = namedtuple("Strip", "edge lines sides name")
# the table past one edge of the box, under a thing: lines around it (the far one first), the found sides among them (side, end)
# V, F, cls: the whole table as Support.mesh gives it. inside: per face, in the workspace box. outline: see ``told``.


class _Side:
    """A found side on the plane: from t0 to t1 along w (m from p) the table ends on it."""

    def __init__(self, s, to_uv):
        self.of, self.p, q = s, to_uv(s.a), to_uv(s.b)
        self.length = float(np.linalg.norm(q - self.p))
        self.w = (q - self.p) / self.length
        self.m = np.array([self.w[1], -self.w[0]])
        if self.m @ (to_uv(s.a + s.out) - self.p) < 0:
            self.m = -self.m
        self.t = [min([0.0] + [a for a, _ in s.seen]), max([self.length] + [b for _, b in s.seen])]
        self.corner = [False, False]
        self.known = list(self.t)               # as far as it was seen, or nearly: past it, it only runs straight on

    def st(self, X):
        return (X - self.p) @ self.m, (X - self.p) @ self.w

    def at(self, t, s=0.0):
        return self.p + np.multiply.outer(t, self.w) + np.multiply.outer(s, self.m)

    def line(self):
        return Line(self.m, float(self.p @ self.m))


class _Plane:
    """The cells: S the support's, T what a fixed camera measured on the plane, free what one looked through, rest border points."""

    def __init__(self, sp, eyes, sides, rest, far):
        self.sp, self.cell = sp, sp.cell
        X = [np.array([sp.ij0, sp.ij0 + sp.shape]) * sp.cell] + [s.at(np.array(s.t)) for s in sides] + ([far] if len(far) else [])
        lo, hi = np.concatenate(X).min(0) - FILL_M, np.concatenate(X).max(0) + FILL_M
        self.ij0 = np.floor(lo / self.cell).astype(int)
        self.shape = tuple(np.ceil(hi / self.cell).astype(int) - self.ij0)
        at = tuple(slice(a, a + k) for a, k in zip(sp.ij0 - self.ij0, sp.shape))
        self.observed, self.S, free = (np.zeros(self.shape, bool) for _ in range(3))
        self.observed[at], self.S[at], free[at] = sp.observed, sp.observed | sp.completed, sp.free
        on, through = np.zeros(self.shape, int), np.zeros(self.shape, int)
        for e in eyes:
            uv, up = e.cross() if getattr(e, "up", None) is None else (e.X, e.up)
            for count, k in ((on, np.abs(up) < ts.ON_M), (through, up < -sf.SEE_THROUGH_M)):
                ij, ok = self.index(uv[k])
                np.add.at(count, tuple(ij[ok].T), 1)
        self.T = on >= 2
        self.free = (free | (through >= sf.SEE_THROUGH_HITS)) & ~self.S
        lab, k = ndimage.label(self.free)
        self.hole = np.r_[False, np.bincount(lab.ravel(), minlength=k + 1)[1:] >= HOLE_CELLS][lab]
        near = np.zeros(self.shape, bool)
        ij, ok = self.index(rest)
        near[tuple(ij[ok].T)] = True
        self.border = near
        self.rest = ndimage.binary_dilation(near, np.ones((3, 3)), iterations=NEAR)

    def index(self, uv):
        ij = np.floor(np.asarray(uv) / self.cell).astype(int) - self.ij0
        return ij, ((ij >= 0) & (ij < self.shape)).all(-1)

    def get(self, mask, uv):
        ij, ok = self.index(uv)
        out = np.zeros(ok.shape, bool)
        out[ok] = mask[tuple(ij[ok].T)]
        return out


def _runs(k):
    """[from, to) of the stretches of True."""
    e = np.flatnonzero(np.diff(np.r_[0, np.asarray(k, int), 0]))
    return e.reshape(-1, 2)


def _way(g, side, end, far=RAY_M):
    """What lies along a side's line past one of its ends: (distances, table just inside it, looked through there, table past it)."""
    t = np.arange(STEP_M / 2, far, STEP_M)
    P = side.at((side.t[1] + t) if end else (side.t[0] - t))
    X = P[:, None] - np.multiply.outer(np.array(BAND_M), side.m)
    table, free = (g.get(m, X).sum(1) >= 2 for m in (g.S | g.T, g.free))
    return t, table, free & ~table, g.get(g.T, P[:, None] + np.multiply.outer(np.array(AHEAD_M), side.m)).sum(1) >= 2


def _join(g, sides):
    """Lengthens every side: to the corner with the next one where nobody looked through the plane on the way, else as far as the
    table itself goes on along it."""
    way = {(i, e): _way(g, s, e) for i, s in enumerate(sides) for e in (0, 1)}
    clear = {}
    for k, (t, _, free, _) in way.items():
        run = [t[a] for a, b in _runs(free) if (b - a) * STEP_M >= THROUGH_M]
        clear[k] = run[0] if run else t[-1]
    pairs = []
    for i, a in enumerate(sides):
        for j in range(i + 1, len(sides)):
            b = sides[j]
            if abs(a.m @ b.m) > CORNER_COS:
                continue
            X = np.linalg.solve(np.array([a.m, b.m]), [a.line().c, b.line().c])
            for ea in (0, 1):
                for eb in (0, 1):
                    wa, wb = (s.w if e else -s.w for s, e in ((a, ea), (b, eb)))
                    if (wa @ b.m) * (wb @ a.m) <= 0:                     # out over both, or back into both (the inner corner of an L)
                        continue
                    gaps = [(s.st(X)[1] - s.t[1]) if e else (s.t[0] - s.st(X)[1]) for s, e in ((a, ea), (b, eb))]
                    if all(-GAP_M <= x <= clear[k] + THROUGH_M for x, k in zip(gaps, ((i, ea), (j, eb)))):
                        pairs.append((sum(np.abs(gaps)), i, ea, j, eb, X))
    for _, i, ea, j, eb, X in sorted(pairs, key=lambda p: p[:5]):
        if not (sides[i].corner[ea] or sides[j].corner[eb]):
            for k, e in ((i, ea), (j, eb)):
                sides[k].t[e], sides[k].corner[e] = float(sides[k].st(X)[1]), True
    for (i, e), (t, table, _, ahead) in way.items():
        if not sides[i].corner[e]:
            last, run = 0.0, [t[a] for a, b in _runs(ahead) if (b - a) * STEP_M >= THROUGH_M]
            for d, on in zip(t, table):
                if d - last > GAP_M or d > min([clear[i, e]] + run):
                    break
                last = d if on else last
            sides[i].t[e] += last if e else -last
    for s in sides:
        s.known = list(s.t)


def _run_on(g, sides, edges):
    """A side's end without a corner runs straight on to the box's edge, where a cut of ours ends the table: a table's side is one line.
    Only where the table itself goes on beside it all the way, and nothing says that the line ends before: no place a camera looked
    through, no table past the line (the other arm of an L), no border measured further in (a round corner), no other side."""
    d = np.arange(g.cell / 2, GAP_M, g.cell)
    for i, s in enumerate(sides):
        for e, w in ((0, -s.w), (1, s.w)):
            P = s.at(np.array(s.t[e]))
            way = [(l.c - P @ l.m) / (w @ l.m) for l in edges if w @ l.m > 0.2]
            if s.corner[e] or not way or min(way) <= g.cell:
                continue
            t, _, free, ahead = _way(g, s, e, min(way))
            X = (P + np.multiply.outer(t, w))[:, None] - np.multiply.outer(d, s.m)
            on, border = g.get(g.S | g.T, X), g.get(g.border, X[:, d > BAND_M[0]]).any(1)
            lacks = ~on.any(1)
            met = [q for j, q in enumerate(sides) if j != i and q.m @ w > 0.2 and -q.st(P)[0] / (q.m @ w) < min(way)
                   and q.t[0] <= q.st(P - q.st(P)[0] / (q.m @ w) * w)[1] <= q.t[1]]
            if (met or g.get(g.hole, X).any() or border.sum() * STEP_M >= SHORT_M
                    or any((b - a) * STEP_M > GAP_M for a, b in _runs(lacks)) or lacks[-2:].all()
                    or any((b - a) * STEP_M >= THROUGH_M for k in (free, ahead) for a, b in _runs(k))):
                continue
            s.t[e] += min(way) if e else -min(way)


def _split(g, lines, lo, hi):
    """The grid's cells lo to hi (index), split by all lines: corners (n, 2), pieces [(k, corners)] by number of corners, and each
    piece's cell. A line meets a cell's edge in one corner, whichever cell asks, so neighbours share it."""
    I, J = np.meshgrid(np.arange(lo[0], hi[0]), np.arange(lo[1], hi[1]), indexing="ij")
    I, J, wide = I.ravel(), J.ravel(), hi[1] - lo[1] + 1
    ci, cj = np.meshgrid(np.arange(lo[0], hi[0] + 1), np.arange(lo[1], hi[1] + 1), indexing="ij")
    V = (np.stack([ci.ravel(), cj.ravel()], 1) + g.ij0) * g.cell
    vid = lambda i, j: (i - lo[0]) * wide + j - lo[1]
    Q = np.stack([vid(I, J), vid(I + 1, J), vid(I + 1, J + 1), vid(I, J + 1)], 1)
    side = np.stack([np.where(np.abs(V @ m - c) <= ON_LINE_M, 0, np.sign(V @ m - c)) for m, c in lines]) if lines else np.zeros((0, len(V)))
    cross = np.zeros(len(Q), bool)
    for s in side:
        cross |= (s[Q].min(1) < 0) & (s[Q].max(1) > 0)
    P, cut = [tuple(v) for v in V], {}
    pieces, cells = [], []
    for q, i, j in zip(Q[cross].tolist(), I[cross], J[cross]):
        parts = [q]
        for k, (m, c) in enumerate(lines):
            nxt = []
            for poly in parts:
                h = [P[v][0] * m[0] + P[v][1] * m[1] - c for v in poly]
                h = [0.0 if abs(x) <= ON_LINE_M else x for x in h]
                if min(h) >= 0 or max(h) <= 0:
                    nxt.append(poly)
                    continue
                a, b = [], []
                for x, y, hx, hy in zip(poly, poly[1:] + poly[:1], h, h[1:] + h[:1]):
                    a += [x] if hx <= 0 else []
                    b += [x] if hx >= 0 else []
                    if hx * hy < 0:
                        key = (min(x, y), max(x, y), k)
                        if key not in cut:
                            u, w, hu, hw = (x, y, hx, hy) if x < y else (y, x, hy, hx)
                            f = hu / (hu - hw)
                            cut[key] = len(P)
                            P.append(tuple(P[u][n] + f * (P[w][n] - P[u][n]) for n in (0, 1)))
                        a.append(cut[key])
                        b.append(cut[key])
                nxt += [a, b]
            parts = nxt
        pieces += parts
        cells += [(i, j)] * len(parts)
    by = [(4, Q[~cross], np.stack([I, J], 1)[~cross])]
    for n in sorted({len(p) for p in pieces}):
        k = [x for x, p in enumerate(pieces) if len(p) == n]
        by.append((n, np.array([pieces[x] for x in k]), np.array([cells[x] for x in k])))
    return np.array(P), by


def _reach(X, m, sides):
    """How far from the places X the table goes on along m (out of the box) to the found side that ends it (inf: none does). A side nearly
    along m ends it only where it runs on to a corner."""
    best = np.full(len(X), np.inf)
    for s in sides:
        f = float(m @ s.m)
        if f > 0.2 or f > 1e-4 and s.corner[int(m @ s.w > 0)]:
            r = -s.st(X)[0] / f
            t = s.st(X + r[:, None] * m)[1]
            best = np.where((r >= 0) & (r <= RAY_M) & (t >= s.t[0]) & (t <= s.t[1]), np.minimum(best, r), best)
    return best


def _closed(g, X, m, sides):
    """Whether a found side ends the table there, and no camera looked through the plane on the way to it."""
    best, r = _reach(X, m, sides), np.arange(0, RAY_M, g.cell)
    return np.isfinite(best) & ((g.get(g.hole, X[:, None] + r[None, :, None] * m) & (r < best[:, None])).sum(1) < 3)


def _measured_past(g, edges, past, table, X, sides):
    """Which of the cells X past one edge of the box are table up to a border that was measured (no straight side, so none was found):
    whole strips out from the box's edge, side by side over at least WIDE_M, so that the table still ends there on straight cuts."""
    out, h, r = np.zeros(len(X), bool), past(X), np.arange(g.cell / 2, RAY_M, g.cell)
    for k, (m, c) in enumerate(edges):
        at = np.flatnonzero((h[:, k] > 0) & ((h > 0).sum(1) == 1))
        if not len(at):
            continue
        w = np.array([-m[1], m[0]])
        strip = np.floor(X[at] @ w / g.cell).astype(int)
        lo = strip.min()
        Y = np.multiply.outer(np.full(strip.max() + 1 - lo, c + 1e-6), m) + np.multiply.outer((np.arange(lo, strip.max() + 1) + 0.5) * g.cell, w)
        ok = (past(Y) <= 1e-5).all(1)                                    # the strip begins at this edge itself
        on = g.get(table, Y[:, None] + r[None, :, None] * m)
        deep = np.where(on.all(1), 0, np.argmin(on, 1)).astype(float)
        border = g.get(g.rest, Y + np.maximum(deep - 1, 0)[:, None] * g.cell * m) & (deep > 0) & ok
        wide = ndimage.binary_closing(np.pad(border, 5), iterations=2)[5:-5]
        wide = ndimage.binary_opening(wide, np.ones(int(WIDE_M / g.cell)))
        for a, b in _runs(wide):                                         # the border's own noise is a cell or two
            x = np.arange(a, b)
            x = np.interp(x, x[border[a:b]], deep[a:b][border[a:b]])
            deep[a:b] = ndimage.uniform_filter1d(ndimage.median_filter(x, 9, mode="nearest"), 5, mode="nearest") * g.cell
        closed = np.all([_closed(g, Y + q * g.cell * w, m, sides) for q in (-0.49, 0.49)], 0)
        for a, b in _runs(wide & ~closed):                               # what a found side leaves of it is a strip too, or a tooth
            if (b - a) * g.cell < SHORT_M:
                wide[a:b] = False
        out[at] = wide[strip - lo] & (h[at, k] < deep[strip - lo])
    return out


def _pieces(F, n):
    """(which connected piece each face belongs to, over shared edges; how many)."""
    E = np.sort(np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]), 1)
    key, f = E[:, 0] * n + E[:, 1], np.tile(np.arange(len(F)), 3)
    o = np.argsort(key, kind="stable")
    k = np.flatnonzero(key[o][1:] == key[o][:-1])
    c, lab = connected_components(coo_matrix((np.ones(len(k)), (f[o][k], f[o][k + 1])), shape=(len(F),) * 2), directed=False)
    return lab, c


def _area(V, F):
    a, b = V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]
    return (a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]) / 2


def _rim(F, n):
    """The edges only one face has, the face to their left."""
    E = np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]])
    key = E.min(1) * n + E.max(1)
    _, at, c = np.unique(key, return_index=True, return_counts=True)
    return E[at[c == 1]]


def _strips(g, V, E, label, found, edges, feet):
    """Where the table goes on past a cut of ours because a thing stands there: [Strip]. feet: {name: places (n, 2) of its foot}. Straight
    over the whole cut, as far as the farthest thing asks; not where a camera looked through the plane, and then only beside that."""
    out = []
    for k, (m, c) in enumerate(edges):
        w, on = np.array([-m[1], m[0]]), label == CUT - k
        ends = np.sort((V[E[on]] @ w), 1)
        ends = ends[np.argsort(ends[:, 0])]
        for part in np.split(ends, np.flatnonzero(ends[1:, 0] > np.maximum.accumulate(ends[:, 1])[:-1] + 1e-4) + 1) if len(ends) else ():
            span = (part[0, 0], part[:, 1].max())
            if span[1] - span[0] < SHORT_M:
                continue
            bound = [_bound(c * m + x * w, sign * w, m, found, edges) for x, sign in zip(span, (-1, 1))]
            within = lambda X: np.all([X @ l.m - l.c < ON_LINE_M for l, _ in bound], 0)
            asks = []
            for name, X in feet.items():
                X = X[within(X)]
                far = (X @ m - c).max() if len(X) else -np.inf
                if far > -RIM_M:
                    asks.append((far, name, (X @ w).min(), (X @ w).max()))
            if not asks:
                continue
            r = np.arange(STEP_M / 2, max(asks)[0] + RIM_M, STEP_M)
            x = np.arange(span[0] - len(r) * STEP_M, span[1] + len(r) * STEP_M, STEP_M) + STEP_M / 2
            X = np.multiply.outer(x, w)[:, None] + np.multiply.outer(c + r, m)
            inside = within(X)
            through = g.get(g.hole, X) & inside
            first = np.where(through.any(1), r[np.argmax(through, 1)] - STEP_M / 2, np.inf)
            taken = np.zeros(len(x), bool)
            for far, name, a, b in sorted(asks, key=lambda q: -q[0]):
                under = (x > a - STEP_M) & (x < b + STEP_M)
                deep = min(far + RIM_M, first[under].min())
                if deep < max(far, ON_LINE_M) or taken[under].any():
                    continue
                free = (first >= deep - 1e-9) & inside[:, r < deep].any(1) & ~taken
                i, j = next(q for q in _runs(free) if under[q[0]:q[1]].any())
                lines, sides = [Line(m, c + deep)], []
                whole = np.flatnonzero(inside[:, r < deep].any(1))
                for (l, side), sign, q, last in zip(bound, (-1, 1), (x[i] - STEP_M / 2, x[j - 1] + STEP_M / 2), (i == whole[0], j - 1 == whole[-1])):
                    lines.append(l if last else Line(sign * w, sign * q))
                    sides += [side] if last and side else []
                taken[i:j] = True
                out.append(Strip(k, lines, sides, name))
    return out


def _bound(P, w, m, found, edges):
    """The line that ends a cut of ours at P, w along the cut to the outside, m out of the box: (Line, (found side, its end) or None)."""
    for i, s in enumerate(found):
        if abs(s.st(P)[0]) < 1e-4 and s.m @ w > 0.2 and abs(s.w @ m) > 0.2:
            return s.line(), (i, int(s.w @ m > 0))
    for l in edges:
        if abs(P @ l.m - l.c) < 1e-4 and l.m @ w > 0.9:
            return l, None
    return Line(w, float(P @ w)), None


class Table:
    """What ``make`` gets, kept, so that a thing that is known only later can still ask for the table under it."""

    def __init__(self, sp, eyes=(), sides=(), rest=None, box=None):
        self.sp, self.eyes, self.box = sp, eyes, box
        self.to_uv = lambda X: np.stack([(np.asarray(X, float) - sp.o) @ sp.u, (np.asarray(X, float) - sp.o) @ sp.v], -1)
        self.rest = self.to_uv(np.asarray(rest if rest is not None else np.zeros((0, 3)), float).reshape(-1, 3))
        self.sides = [s for s in sides if s.sd <= MAX_SD_M]
        self.g = self.plane(self.rest)
        self.feet, self.strips = {}, []
        self.now, self.cut = _make(self) if self.g.S.any() else (None, None)

    def plane(self, far):
        """The cells, as far as the sides and these places go."""
        return _Plane(self.sp, self.eyes, [_Side(s, self.to_uv) for s in self.sides], self.rest, far)

    def under(self, things):
        """The Outline with these things, {name: its vertices}, on the table beside those it was told of before. The same object
        as before (``now``) when none of them stands at a cut of ours or past it."""
        if self.now is None:
            return None
        sp, feet = self.sp, dict(self.feet)
        for name, V in things.items():
            h = np.asarray(V, float).reshape(-1, 3) @ sp.n + sp.d
            if len(h) and h.min() < STANDS_M:
                feet[name] = self.to_uv(np.asarray(V, float).reshape(-1, 3)[h < h.min() + FOOT_M])
        strips = _strips(self.g, *self.cut, feet)
        if strips and not self.g.index(np.concatenate(list(feet.values())))[1].all():
            self.g = self.plane(np.concatenate([self.rest, *feet.values()]))     # a thing further out than the cells go
            strips = _strips(self.g, *self.cut, feet)
        same = [(s.edge, s.name, s.lines[0].c) for s in strips] == [(s.edge, s.name, s.lines[0].c) for s in self.strips]
        if not same:
            self.now = _make(self, strips)[0]
        self.feet, self.strips = feet, strips
        return self.now


def make(sp, eyes=(), sides=(), rest=None, box=None, things=None):
    """The table's Outline. sp: the finished Support. eyes: tablesides.Eye of the fixed cameras. sides, rest: from tablesides.find.
    box: ((x from, to), (y from, to)) of the workspace in the base frame. things: {name: vertices} of what stands on the table."""
    return Table(sp, eyes, sides, rest, box).under(things or {})


def _make(tab, strips=()):
    """(the Outline, what _strips asks about it: its rim's places, edges and labels, the found sides, the box's edges)"""
    sp, g, box, found = tab.sp, tab.g, tab.box, [_Side(s, tab.to_uv) for s in tab.sides]
    _join(g, found)
    edges = []
    for axis, (lo, hi) in enumerate(box or ()):                           # base x (or y) is o + uv @ m
        m = np.array([sp.u[axis], sp.v[axis]])
        k = np.linalg.norm(m)
        edges += [Line(-m / k, (sp.o[axis] - lo) / k), Line(m / k, (hi - sp.o[axis]) / k)]
    _run_on(g, found, edges)
    past = lambda X: np.stack([X @ m - c for m, c in edges], -1) if edges else np.full((len(X), 1), -1.0)
    for z in strips:
        for i, e in z.sides:
            s, far = found[i], z.lines[0]
            s.t[e] = float((far.c - s.p @ far.m) / (s.w @ far.m))
    # a side that ends past the box without a corner: the table ends there on one straight cut, square to the box
    cuts = []
    for s in found:
        for e in (0, 1):
            X = s.at(np.array(s.t[e]))
            if not s.corner[e] and not any(abs(X @ l.m - l.c) <= ON_LINE_M for l in edges + [z.lines[0] for z in strips]):
                cuts += [Line(np.array([m[1], -m[0]]), float(X @ [m[1], -m[0]])) for m, c in edges if X @ m - c > ON_LINE_M and m @ s.m > 0.2]
    straight = edges + cuts
    why, only = {}, {}                                                   # of a strip's line, by its number: what the file says of it, and the strip
    for z in strips:
        for l in z.lines:
            why[len(straight)], only[len(straight)] = f"carried on under {z.name}", z
            straight = straight + [l]
    at_strip = lambda X, z: (X @ edges[z.edge].m > edges[z.edge].c - ON_LINE_M) & np.all([X @ l.m < l.c + ON_LINE_M for l in z.lines], 0)
    lines = []
    for l in [s.line() for s in found] + straight:
        lines += [] if any(_same(l, q) for q in lines) else [l]

    I, J = np.meshgrid(*(np.arange(k) for k in g.shape), indexing="ij")
    out = past((np.stack([I.ravel(), J.ravel()], 1) + g.ij0 + 0.5) * g.cell).max(1).reshape(g.shape) > 0        # cells past the box
    S = g.S & ~out
    lab, _ = ndimage.label(~S)
    S |= (lab > 0) & ~np.isin(lab, np.unique(np.r_[lab[0], lab[-1], lab[:, 0], lab[:, -1], lab[g.hole]]))
    # past the box: what was measured there up to a border that was measured too
    table, M = ndimage.binary_closing(g.S | g.T, iterations=3) & ~g.hole, np.zeros(g.shape, bool)
    if g.rest.any() and out.any():
        at = np.argwhere(out & table)
        X = (at + g.ij0 + 0.5) * g.cell
        M[tuple(at[_measured_past(g, edges, past, table, X, found)].T)] = True
        M |= ndimage.binary_dilation(M) & S

    S |= out & ndimage.binary_dilation(S)                                # cells the box's edge goes through
    reach = np.argwhere(S | M)
    ends = np.array([g.index(s.at(np.array(t)))[0] for s in found for t in s.t] + [g.index(X)[0] for z in strips for X in _corners(z, edges)]).reshape(-1, 2)
    lo = np.maximum(np.minimum(reach.min(0), ends.min(0) if len(ends) else reach.min(0)) - 2, 0)
    hi = np.minimum(np.maximum(reach.max(0), ends.max(0) if len(ends) else reach.max(0)) + 3, g.shape)
    V, by = _split(g, lines, lo, hi)
    C = np.concatenate([V[q].mean(1) for _, q, _ in by if len(q)])
    cell = np.concatenate([c for _, q, c in by if len(q)])
    F = np.concatenate([np.stack([q[:, 0], q[:, k], q[:, k + 1]], 1) for n, q, _ in by if len(q) for k in range(1, n - 1)])
    start = np.cumsum([0] + [len(q) for _, q, _ in by])
    of = np.concatenate([np.arange(len(q)) + a for (n, q, _), a in zip(by, start) if len(q) for _ in range(1, n - 1)])

    ij = tuple(cell.T)
    h = past(C)
    inside = h.max(1) < 0
    keep = np.where(inside, S[ij], M[ij])
    P = np.flatnonzero(~inside)
    ok = np.ones(len(P), bool)
    for k, (m, _) in enumerate(edges):
        b = h[P, k] > 0
        ok[b] &= _closed(g, C[P[b]], m, found)
    keep[P] |= ok & bool(found)
    for z in strips:                                                     # a side that faces the same way ends it
        under = (h[:, z.edge] > 0) & np.all([C @ l.m < l.c for l in z.lines], 0) & ~g.hole[ij]
        for s in found:
            if s.m @ edges[z.edge].m > 0.2:
                a, b = s.st(C)
                under &= ~((a > 0) & (b > s.t[0]) & (b < s.t[1]))
        keep |= under
    gone, joins = np.zeros(len(C), bool), ndimage.binary_dilation(M)
    for s in found:
        t = np.arange(s.t[0] + STEP_M / 2, s.t[1], STEP_M)
        if not len(t):
            continue
        d = np.arange(g.cell / 2, FILL_M, g.cell)
        X = s.at(t)[:, None] - d[None, :, None] * s.m
        on = g.get(S | M, X)
        first = np.where(on.any(1), np.argmax(on, 1), -1)
        hole = np.array([g.get(g.hole, X[k, :max(f, 0)]).sum() >= 3 for k, f in enumerate(first)])
        depth = np.where((first >= 0) & ~hole, (first + 1.5) * g.cell, 0.0)
        X = s.at(t)[:, None] + (OVER_M + d)[None, :, None] * s.m
        on = g.get(S | g.T | M, X)
        over = OVER_M + np.where(on.all(1), len(d), np.argmin(on, 1)) * g.cell
        a, b = s.st(C)
        along = (b > s.t[0]) & (b < s.t[1])
        k = np.clip(((b - s.t[0]) / STEP_M).astype(int), 0, len(t) - 1)
        near = g.get(joins, s.at(t, -np.maximum(first + 0.5, 0) * g.cell)) & (first < 3)     # past the box only to join what was measured there
        keep |= along & (inside | near[k]) & (a < 0) & (-a < depth[k])
        gone |= along & (a > 0) & (a < over[k])
    for i, a in enumerate(found):                                        # what lies past both sides of a corner, near it
        for b in found[i + 1:]:
            for ea in (0, 1):
                for eb in (0, 1):
                    X, Y = a.at(np.array(a.t[ea])), b.at(np.array(b.t[eb]))
                    if a.corner[ea] and b.corner[eb] and np.linalg.norm(X - Y) < 1e-6 and (a.w if ea else -a.w) @ b.m > 0:
                        gone |= (a.st(C)[0] > 0) & (b.st(C)[0] > 0) & (np.linalg.norm(C - X, axis=1) < 2 * OVER_M)
    keep &= ~gone

    # holes nobody looked through are filled, scraps go, and what hangs on nothing in the box
    size = _area(V, F)
    rest_, k = _pieces(F[~keep[of]], len(V))
    if k:
        o = of[~keep[of]]
        bad = gone[o] | g.hole[tuple(cell[o].T)] | (cell[o] == lo).any(1) | (cell[o] == np.array(hi) - 1).any(1)
        keep[o[~np.isin(rest_, np.unique(rest_[bad]))]] = True
    f = keep[of]
    F, of, size = F[f], of[f], size[f]
    lab, k = _pieces(F, len(V))
    big, home = np.bincount(lab, size, k), np.bincount(lab, size * inside[of], k)
    f = ((home > 0) & (big > PIECE_SHARE * big.max()))[lab]
    F, of = F[f], of[f]
    used, F = np.unique(F, return_inverse=True)
    V, F = V[used], F.reshape(-1, 3)
    seen = np.zeros(len(V), bool)
    look = np.where(inside, g.observed[ij], g.observed[ij] | g.T[ij])
    seen[F[look[of]]] = True

    E = _rim(F, len(V))
    loops = _loops(E)
    label = _settled(V, E, _labels(g, V, E, found, straight, {k: at_strip((V[E[:, 0]] + V[E[:, 1]]) / 2, z) for k, z in only.items()}), loops)
    fixed = np.zeros(len(V), bool)
    fixed[E[label != MEASURED]] = True
    for l in [s.line() for s in found] + edges + cuts:
        fixed |= np.abs(V @ l.m - l.c) <= ON_LINE_M
    for z in strips:
        fixed |= at_strip(V, z) & np.any([np.abs(V @ l.m - l.c) <= ON_LINE_M for l in z.lines], 0)
    loose = np.zeros(len(V), bool)
    loose[E] = True
    V2 = _smooth(V, F, E, loose & ~fixed, past)
    table = told(V2, E, label, loops, found, sp, why)
    W = sp.o + V2[:, :1] * sp.u + V2[:, 1:] * sp.v
    if np.cross(sp.u, sp.v) @ sp.n < 0:
        F = F[:, [0, 2, 1]]
    return Outline(W, F, np.where(seen, 0, 1).astype(np.uint8), inside[of], table), (V2, E, label, found, edges)


def _same(a, b):
    return abs(a.m @ b.m) > 1 - 1e-9 and abs(a.c - b.c * np.sign(a.m @ b.m)) < ON_LINE_M


def _corners(z, edges):
    return [np.linalg.solve(np.array([a.m, b.m]), [a.c, b.c]) for a in (z.lines[0], edges[z.edge]) for b in z.lines[1:]]


MEASURED, NOT_SEEN, CUT = -1, -2, -3        # an edge's label; from 0 on: the found side it lies on. CUT - k: not seen, on the k-th straight cut
ON = -1000                                  # ON - k: not seen, where the k-th found side only runs straight on


def _labels(g, V, E, found, straight, only):
    """What each edge of the rim is. only: {straight line: the edges it counts for}, of a line that is not one everywhere."""
    A, B = V[E[:, 0]], V[E[:, 1]]
    X, w = (A + B) / 2, B - A
    out = np.stack([w[:, 1], -w[:, 0]], 1) / np.maximum(np.linalg.norm(w, axis=1), 1e-12)[:, None]
    label = np.full(len(E), NOT_SEEN)
    label[g.get(g.rest, X) | np.any([g.get(g.free, X + r * g.cell * out) for r in (0.5, 1, NEAR)], 0)] = MEASURED
    for k, l in enumerate(straight):
        on = (np.abs(A @ l.m - l.c) <= 2 * ON_LINE_M) & (np.abs(B @ l.m - l.c) <= 2 * ON_LINE_M)
        label[on & only.get(k, True)] = CUT - k
    for i, s in enumerate(found):
        a, b = s.st(A), s.st(B)
        on = (np.abs(a[0]) <= 2 * ON_LINE_M) & (np.abs(b[0]) <= 2 * ON_LINE_M) & (out @ s.m > 0.5)
        label[on & (np.minimum(a[1], b[1]) >= s.t[0] - g.cell) & (np.maximum(a[1], b[1]) <= s.t[1] + g.cell)] = i
        t = s.st(X)[1]
        label[(label == i) & ((t < s.known[0] - g.cell) & (s.t[0] < s.known[0]) | (t > s.known[1] + g.cell) & (s.t[1] > s.known[1]))] = ON - i
    return label


def _from_a_turn(loop, label):
    """(the loop from an edge on whose label is not that of the one before it, its labels)"""
    L = label[loop]
    turn = np.flatnonzero(L != np.roll(L, 1))
    k = int(turn[0]) if len(turn) else 0
    return np.roll(loop, -k), np.roll(L, -k)


def _settled(V, E, label, loops):
    """The labels, short stretches among the edges that are on no line taking their neighbours'."""
    size, label = np.linalg.norm(V[E[:, 1]] - V[E[:, 0]], axis=1), label.copy()
    for loop in loops:
        loop, L = _from_a_turn(loop, label)
        for _ in range(20):
            cut = np.r_[0, np.flatnonzero(np.diff(L)) + 1, len(L)]
            short = [(size[loop[a:b]].sum(), a, b) for a, b in zip(cut[:-1], cut[1:])
                     if CUT < L[a] < 0 and size[loop[a:b]].sum() < SHORT_M and CUT < L[a - 1] < 0 and CUT < L[b % len(L)] < 0 and L[a - 1] != L[a]]
            if not short:
                break
            _, a, b = min(short)
            L[a:b] = L[a - 1]
        label[loop] = L
    return label


def _smooth(V, F, E, loose, past):
    """The cells' stairs along a measured edge become a smooth one; what lies on a line stays, and so
    does what would turn a face over or cross the box's edge."""
    out = V.copy()
    n = np.bincount(E.ravel(), minlength=len(V))
    loose = loose & (n == 2)
    for _ in range(40):                                                  # over about 4 cm: that is how rough a border's depth is
        s = np.zeros_like(V)
        np.add.at(s, E[:, 0], out[E[:, 1]])
        np.add.at(s, E[:, 1], out[E[:, 0]])
        out[loose] += 0.5 * (s[loose] / 2 - out[loose])
    back = (np.sign(past(V)) != np.sign(past(out))).any(1) & loose
    out[back] = V[back]
    for _ in range(20):
        bad = _area(out, F) < 0.02 * _area(V, F)
        if not bad.any():
            break
        k = np.unique(F[bad])
        out[k] = (out[k] + V[k]) / 2
    return out


def _loops(E):
    """The rim's edges in order, one list of edge numbers per loop."""
    nxt = {}
    for k, (a, _) in enumerate(E.tolist()):
        nxt.setdefault(a, []).append(k)
    loops, used = [], np.zeros(len(E), bool)
    for k in range(len(E)):
        loop = []
        while not used[k]:
            used[k] = True
            loop.append(k)
            k = next((x for x in nxt[int(E[k, 1])] if not used[x]), k)
        if loop:
            loops.append(loop)
    return loops


def _chain(P, tol):
    """The places of an open chain that keep it within tol (Douglas and Peucker)."""
    keep, todo = {0, len(P) - 1}, [(0, len(P) - 1)]
    while todo:
        a, b = todo.pop()
        if b - a < 2:
            continue
        w = P[b] - P[a]
        L = np.linalg.norm(w)
        X = P[a + 1:b] - P[a]
        d = np.abs(X[:, 0] * w[1] - X[:, 1] * w[0]) / L if L > 1e-9 else np.linalg.norm(X, axis=1)
        k = int(np.argmax(d))
        if d[k] > tol:
            keep.add(a + 1 + k)
            todo += [(a, a + 1 + k), (a + 1 + k, b)]
    return sorted(keep)


def told(V, E, label, loops, found, sp, why):
    """The outline for the scan file: straight pieces in order, the table to their left seen from above, the largest loop first; a piece
    that does not begin where the one before it ends begins the next loop (another piece of table, or a hole)."""
    out = []
    area = lambda l: float((V[E[l, 0], 0] * V[E[l, 1], 1] - V[E[l, 0], 1] * V[E[l, 1], 0]).sum() / 2)
    at = lambda p: np.round(sp.o + p[0] * sp.u + p[1] * sp.v, 5).tolist()
    for loop in sorted(loops, key=lambda l: -abs(area(l))):
        if abs(area(loop)) < 1e-5:
            continue
        loop, L = _from_a_turn(loop, label)
        cut = np.r_[0, np.flatnonzero(np.diff(L)) + 1, len(L)]
        for a, b in zip(cut[:-1], cut[1:]):
            P = V[np.r_[E[loop[a:b], 0], E[loop[b - 1], 1]]]
            if L[a] >= 0:
                s = found[L[a]]
                x, y = sorted(float(s.st(p)[1]) for p in (P[0], P[-1]))
                seen = sum(max(0.0, min(y, q) - max(x, p)) for p, q in s.of.seen)
                out.append({"kind": "found", "from": at(P[0]), "to": at(P[-1]), "seen_m": round(seen, 3),
                            "by": {c: "colour" if v.get("colour") else "depth" for c, v in s.of.by.items()}, "sd_mm": round(1000 * float(s.of.sd), 2)})
                off = [v["off"] for v in s.of.by.values() if "off" in v]
                apart = getattr(s.of, "apart", None)
                if len(off) > 1:                                         # what two cameras say of one side
                    out[-1]["apart_mm"] = round(1000 * float(max(off) - min(off) if apart is None else apart), 2)
                continue
            keep = [0, len(P) - 1] if L[a] <= CUT else _chain(P, CHAIN_M)
            kind = "measured" if L[a] == MEASURED else "not_seen"
            for p, q in zip(keep[:-1], keep[1:]):
                n = float(np.linalg.norm(P[q] - P[p]))
                out.append({"kind": kind, "from": at(P[p]), "to": at(P[q]), "seen_m": round(n, 3) if kind == "measured" else 0.0, "by": {}, "sd_mm": None})
                reason = "straight on from the found side" if L[a] <= ON else why.get(CUT - L[a])
                if reason:
                    out[-1]["why"] = reason
    return out


def parts(o):
    """((V, F, cls) in the box, (V, F, cls) past it or None): two meshes; the one past it reaches one cell under the other."""
    near = np.isin(o.F, np.unique(o.F[~o.inside])).any(1) if (~o.inside).any() else np.zeros(len(o.F), bool)
    out = []
    for f in (o.inside, ~o.inside | near):
        used, F = np.unique(o.F[f], return_inverse=True)
        out.append((o.V[used], F.reshape(-1, 3), o.cls[used]))
    return out[0], out[1] if (~o.inside).any() else None
