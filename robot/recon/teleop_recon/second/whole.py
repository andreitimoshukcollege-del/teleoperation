"""Which thing a cut-out of the scan is, whole, in every picture.

The scan's own cut-out of a doubted part is often only a piece of the thing, or holds two. Here the mask network (ask.py) says what
belongs together, and the pictures vote on it in space, in cells of CELL_M that the cameras' own depth fills:

1. In each picture the largest of the network's answers counts that stays on what stands above the table, holds most of the cut-out's
   own points and takes in no other part that already explains its pictures; the scan's own cut-out counts as one more answer. The
   body is the cells that most pictures seeing them give to it, connected with the cut-out's own points. A cell that two bodies claim
   goes to the one with more votes; a body that lies in a larger one, which most pictures give it to, is a piece of that one.
2. With the bodies known the network is asked again, and the vote repeated. In each picture the outline is the answer or the scan's
   own cut-out, whichever agrees better with the body; the body's own pixels where neither does.

    w = Whole(case)
    w.first = segment(ask.first(w), False)
    w.second = segment(ask.second(w), True)
    body = w.again(i); w.outlines(i, body)
"""
from dataclasses import dataclass
from functools import cached_property

import cv2
import numpy as np
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

from .case import seen_from, surface, V
from .explain import DOUBTFUL
from .state import DEPTH_UNITS

N = 256                             # the pictures are looked at on a grid of N x N, the mask network's own
CELL_M = 0.005
CORNER, CELLS = np.array([-.5, -1., -.2]), np.array([400, 400, 200])      # the space the cells fill, base frame (m)
TABLE_M = 0.004                     # lower than this over the table is the table
GAP_M = 0.0125                      # cells of one body lie no further apart
ON_PART_M = 0.006                   # a cell this near to a part's surface is the part's

HOLDS, GROUND, OTHERS, SURE = .4, .12, .1, .5       # an answer counts that holds this share of the own points, with no more of the
                                                    # table and of other parts than these, and that the network is this sure of
TOGETHER = 1e-6                     # an answer to all points at once counts only where no single point's does
OWN_SURE = .9                       # how sure the scan's own cut-out is
MOST = .5                           # a cell is the body's when this share of the pictures seeing it say so
SAME = .5                           # two bodies with this share of all their cells in common are one body found twice
INSIDE, PIECE = .85, .6             # a body is a piece of a larger one: this share of it lies there, with this share of the votes

NO_DEPTH = .5                       # a pixel without depth beside the body counts half
AGREES, SPILLS = .8, .08            # a second answer counts that holds this share of the body, with no more beside it than this
LARGER = 1.15                       # ... and is no larger than this many times the body without loss
KEEP = .05                          # the scan's own cut-out stays unless an answer agrees better by this


def unpack(shape, bits):
    return np.unpackbits(bits, count=int(np.prod(shape))).reshape(shape).astype(bool)


def pieces(P, gap):
    """Which connected piece each of the points P lies in, numbered; connected: no further apart than gap (m)."""
    pairs = cKDTree(P).query_pairs(gap, output_type="ndarray")
    return connected_components(coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(len(P),) * 2), directed=False)[1]


def closed(m):
    """m without bites and holes, up to 5 % of its size."""
    e = max(2, int(round(.05 * m.sum() ** .5)))
    return ndimage.binary_fill_holes(_close(m, e))


def _close(m, px):
    return cv2.morphologyEx(m.astype(np.uint8), cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * px + 1,) * 2)) > 0


def tidy(m):
    """m without specks and pin holes: anything under 2 % of it."""
    a = .02 * m.sum()
    for on in (True, False):
        _, label, stats, _ = cv2.connectedComponentsWithStats((m if on else ~m).astype(np.uint8), connectivity=4 if on else 8)
        bad = np.nonzero(stats[:, 4] < a)[0]
        bad = bad[bad > 0]
        if len(bad):
            m = m & ~np.isin(label, bad) if on else m | np.isin(label, bad)
    return m


def full_size(m, view):
    return cv2.resize(m.astype(np.uint8), (view["w"], view["h"]), interpolation=cv2.INTER_NEAREST) > 0


def own_depth(case, view):
    """What the camera that took a picture measured itself, as that picture sees it, in the state's units (0 where nothing): of a
    fixed camera its median depth, of the arm's the depth frame taken nearest in place and turn. Without either the scan's own
    surface."""
    T, near = np.asarray(view["T"], float), [(v, d) for v, d in case.fixed if v.group == view["group"]]
    if not near and case.armd:
        C = V(view["K"], T).C
        off = [np.linalg.norm(v.C - C) + .3 * np.arccos(np.clip((np.trace(v.T[:3, :3] @ T[:3, :3].T) - 1) / 2, -1, 1))
               for v, _ in case.armd]
        near = [case.armd[int(np.argmin(off))]]
    if near:
        z = seen_from(view["K"], T, view["w"], view["h"], surface(*near[0])).astype(np.float32)
    elif view["depth_png"] is not None:
        return cv2.imdecode(np.frombuffer(view["depth_png"], np.uint8), -1)
    else:
        z = np.zeros((view["h"], view["w"]), np.float32)
    return np.rint(z * DEPTH_UNITS).astype(np.uint16)


@dataclass
class Fit:
    """A mask of a body in one picture: how much of the body it holds, how much of it lies beside, what else counts for it."""
    mask: np.ndarray
    held: float
    beside: float
    extra: float
    answer: bool                    # the network's; else the scan's own cut-out
    agree: float = .8               # how far the best of the other kind is the same mask

    @property
    def worth(self):
        return self.held - self.beside + self.extra


@dataclass
class Outline:
    """The outline of a body in one picture, the pixels that say nothing of it (ignore), and how well it agrees with the body."""
    mask: np.ndarray
    ignore: np.ndarray
    held: float
    beside: float


class Whole:
    """
    views       {picture's name: K, T, w, h, jpg, valid, z: its own camera's depth, in the state's units}
    xyz         (n, 3) the cells something stands in
    own         {cut-out: the cells of its points}; things above the table that are no cut-out have numbers from LOOSE on
    ids         the cut-outs with enough points
    first, second   the network's answers (ask.py), to be set before bodies, and before again() and outlines()
    """
    LOOSE = 1000

    def __init__(self, case):
        self.case, self.first, self.second, self._second = case, None, None, {}
        self.views = {n: dict(K=np.asarray(v["K"], float), T=np.asarray(v["T"], float), w=v["w"], h=v["h"], jpg=bytes(v["jpg"]),
                              valid=np.asarray(v["valid"], bool), z=own_depth(case, v)) for n, v in case.views.items()}
        self.n, self.d = np.asarray(case.plane[0], float), float(case.plane[1])
        self._fill()
        self.own, tree = {}, cKDTree(self.xyz)
        for s in case.seeds:
            j = np.zeros(0, int)
            if len(s.P) >= 20:
                j = np.unique(tree.query(s.P[::max(1, len(s.P) // 4000)], distance_upper_bound=.006)[1])
            self.own[s.id] = j[j < len(self.xyz)]
        self.ids = [i for i, j in self.own.items() if len(j) >= 5]
        self._loose()

    # ------------------------------------------------------------------------------------------ cells
    def _fill(self):
        """The cells, and which of them each picture's grid shows (lab; -1: the table, or no depth)."""
        self.has, cell, used = {}, {}, []           # has: where a picture has depth
        for n, v in self.views.items():
            z = self.small(n, v["z"]) / DEPTH_UNITS
            X, Y = np.meshgrid(*self._grid(v))
            K = v["K"]
            P = np.stack([(X - K[0, 2]) / K[0, 0] * z, (Y - K[1, 2]) / K[1, 1] * z, z], -1)
            P = (P - v["T"][:3, 3]) @ v["T"][:3, :3]
            h, q = self.high(P), ((P - CORNER) / CELL_M).astype(int)
            ok = (z > 0) & ((q >= 0) & (q < CELLS)).all(-1) & (h > -.02) & (h < .6)
            c = np.where(ok, np.ravel_multi_index(np.clip(q, 0, CELLS - 1).transpose(2, 0, 1), CELLS), -1)
            self.has[n], cell[n] = ok, np.where(h > TABLE_M, c, -1)
            used.append(np.unique(cell[n][cell[n] >= 0]))
        cells, self.count = np.unique(np.concatenate(used), return_counts=True)
        self.xyz = np.stack(np.unravel_index(cells, CELLS), 1) * CELL_M + CORNER + CELL_M / 2
        self.lab = {n: np.where(c >= 0, np.searchsorted(cells, c), -1) for n, c in cell.items()}

    @staticmethod
    def _grid(view):
        return [((np.arange(N) + .5) * view[k] / N).astype(int) for k in ("w", "h")]

    def small(self, n, m):
        """A picture's map m on the grid."""
        x, y = self._grid(self.views[n])
        return m[np.ix_(y, x)]

    def high(self, P):
        return P @ self.n + self.d

    def marked(self, cells):
        f = np.zeros(len(self.xyz), bool)
        f[cells] = True
        return f

    def on(self, n, f):
        """Where picture n shows the cells f."""
        lab = self.lab[n]
        o = lab >= 0
        r = np.zeros_like(o)
        r[o] = f[lab[o]]
        return r

    def _loose(self):
        """What stands above the table and belongs to no cut-out: pieces of 60 cells or more, seen by two pictures. They are asked about
        too, so that no body takes them in."""
        P = [s.P for s in self.case.seeds if len(s.P) >= 20]
        if not P:
            return
        P = np.concatenate(P)
        d = cKDTree(P).query(self.xyz, distance_upper_bound=.009)[0]
        f = ~np.isfinite(d) & (self.count >= 2) & (self.high(self.xyz) > .007)
        for g in self.explained.values():
            f &= ~g
        k = np.nonzero(f)[0]
        if len(k) < 60:
            return
        c = pieces(self.xyz[k], .0088)
        size, lo, hi = np.bincount(c), P.min(0) - .05, P.max(0) + .05
        for a, j in enumerate([j for j in np.argsort(-size) if size[j] >= 60][:15]):
            q = k[c == j]
            if ((self.xyz[q] > lo) & (self.xyz[q] < hi)).all(1).mean() > .5:
                self.own[self.LOOSE + a] = q

    @cached_property
    def explained(self):
        """{cut-out: the cells on the surface of its part}, of the parts that explain their pictures."""
        out = {}
        for i, x in self.case.scores.items():
            if x is None or x > DOUBTFUL or i not in self.case.name:
                continue
            P, F = self.case.parts[self.case.name[i]]
            T = P[F]
            a = np.linalg.norm(np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]), axis=1)
            r = np.random.default_rng(0)
            k = r.choice(len(F), 20000, p=a / a.sum())
            u, v = r.random((2, 20000))
            f = u + v > 1
            u[f], v[f] = 1 - u[f], 1 - v[f]
            Q = T[k, 0] + u[:, None] * (T[k, 1] - T[k, 0]) + v[:, None] * (T[k, 2] - T[k, 0])
            out[i] = np.isfinite(cKDTree(Q).query(self.xyz, distance_upper_bound=ON_PART_M)[0])
        return out

    # ------------------------------------------------------------------------------------------ the first vote
    def _counts(self, n, m):
        """(cells picture n sees, cells it gives to the mask m)."""
        lab = self.lab[n]
        o = lab >= 0
        al = np.bincount(lab[o], minlength=len(self.xyz))
        return al > 0, (np.bincount(lab[o & m], minlength=len(self.xyz)) >= .5 * np.maximum(al, 1)) & (al > 0)

    def _choice(self, n, i, answers, own, others):
        """The answer of picture n that counts for cut-out i, None without one."""
        mine, theirs, has, o, best = self.on(n, own), self.on(n, others), self.has[n], self.lab[n] >= 0, None
        if mine.sum() < 6:
            return None
        for masks, sure, weight in answers:
            for m, q in zip(masks, sure):
                a = (m & has).sum()
                if (a < 10 or q < SURE or (m & mine).sum() / mine.sum() < HOLDS
                        or (m & has & ~o).sum() / a > GROUND or (m & theirs).sum() / a > OTHERS):
                    continue
                w = (m & o).sum() * q * weight
                if best is None or w > best[0]:
                    best = w, m
        return best and best[1]

    def _vote(self, i):
        """(the cells of cut-out i's body, for every cell the share of the pictures seeing it that give it to i)."""
        own, others = self.marked(self.own[i]), np.zeros(len(self.xyz), bool)
        for k, g in self.explained.items():
            if k != i:
                others |= g & ~own
        see, yes, some = np.zeros(len(own)), np.zeros(len(own)), False
        old = {v.name: m for v, m, _ in self.case.inputs.get(i, []) if v.name in self.views}
        for n, answers in self.first.items():           # a picture that shows no cut-out was not asked and has no vote
            L = [(unpack(shape, bits), q, TOGETHER if kind == "all" else 1) for k, kind, shape, bits, q in answers if k == i]
            if n in old:
                L.append(([self.small(n, old[n])], [OWN_SURE], 1))
            m = self._choice(n, i, L, own, others)
            if m is not None:
                a, b = self._counts(n, m)
                see, yes, some = see + a, yes + b, True
        share = yes / np.maximum(see, 1)
        f = (yes >= MOST * np.maximum(see, 1)) & (see > 0) | own & (see == 0)
        if not some or not f.any():
            return own, np.zeros(len(own))
        return self._joined(f, own) if (f & own).any() else f, share

    def _joined(self, f, own):
        """f without the pieces that hold less than a tenth of the own cells in it."""
        k = np.nonzero(f)[0]
        if len(k) == 0:
            return f
        c = pieces(self.xyz[k], GAP_M)
        w = np.bincount(c, weights=own[k].astype(float))
        g = f.copy()
        g[k[(w < .1 * max(1, w.sum()))[c]]] = False
        return g

    @staticmethod
    def same(f, g):
        return (f & g).sum() >= SAME * (f | g).sum()

    @cached_property
    def bodies(self):
        """{cut-out or loose thing: its cells}, all of them settled with each other."""
        F, share = {}, {}
        for i in self.own:
            if len(self.own[i]) >= 5:
                F[i], share[i] = self._vote(i)
        piece = {}                                      # {a body: the larger one it is a piece of}
        for i, f in F.items():
            L = [(g.sum(), j) for j, g in F.items() if j != i and g.sum() > f.sum() * 1.05 and (f & g).sum() >= INSIDE * f.sum()
                 and np.mean(share[j][f & g]) >= PIECE]
            if L:
                piece[i] = max(L)[1]
        G = {i: f.copy() for i, f in F.items()}
        for i, f in F.items():                          # a cell two bodies claim goes to the one with more votes
            for j, g in F.items():
                x = (f & g).sum()
                if i == j or piece.get(i) == j or piece.get(j) == i or x < .05 * min(f.sum(), g.sum()) or self.same(f, g):
                    continue
                G[i] &= ~(g & (share[j] > share[i]))
            G[i] = self._joined(G[i], self.marked(self.own[i]))
            if G[i].sum() < 20:
                G[i] = f
        for i in F:
            j = i
            for _ in range(4):                          # a piece of a piece
                j = piece.get(j, j)
            if j != i:
                G[i] = G[j].copy()
        out = {}
        for i, f in G.items():                          # the own points belong to a body, unless another one has the better claim
            one = [j for j, g in G.items() if j == i or self.same(f, g)]
            q = self.marked(np.concatenate([self.own[j] for j in one]))
            for j, g in G.items():
                if j not in one:
                    q &= ~g
            out[i] = f | q
        return out

    # ------------------------------------------------------------------------------------------ the second vote
    def _lies(self, n, f):
        """Where the body f lies in picture n: its cells by the picture's own depth, and those the others know where it has none."""
        v, r = self.views[n], self.on(n, f)
        P = self.xyz[f] @ v["T"][:3, :3].T + v["T"][:3, 3]
        P = P[P[:, 2] > .05]
        z, pixel = P[:, 2], np.array([v["w"], v["h"]]) / N
        u = ((P[:, :2] / z[:, None] * np.diag(v["K"])[:2] + v["K"][:2, 2]) / pixel).astype(int)
        k = ((u >= 0) & (u < N)).all(1)
        u, z = u[k], z[k]
        if len(z) == 0:
            return r
        e = np.zeros_like(r)
        e[u[:, 1], u[:, 0]] = True
        w = min(max(1, int(np.ceil(CELL_M * v["K"][0, 0] / np.median(z) / pixel[0]))), 15)
        e = ndimage.binary_dilation(e, np.ones((w, w)))
        return ndimage.binary_closing(np.pad(r | (e & ~self.has[n]), 2), np.ones((3, 3)))[2:-2, 2:-2]

    def _agreement(self, n, m, f, ground=True):
        """(share of the body f that the mask m holds in picture n, share of m beside it). ground False: the table under a mask isn't
        held against it."""
        r, g = self._lies(n, f), self.small(n, m)
        d = np.where(self.has[n], 1., NO_DEPTH) if ground else (self.lab[n] >= 0) * 1.
        e = ndimage.binary_erosion(g, np.ones((3, 3)))
        e = e if e.sum() > 20 else g
        beside = (d * (e & ~ndimage.binary_dilation(r, np.ones((3, 3))))).sum()
        return (g & r).sum() / max(1, r.sum()), beside / max(1, (d * e).sum() if ground else e.sum())

    def _answers(self, i, n):
        """The second answers for cut-out i in picture n, as masks of the picture's size.
        Only the last cut-out's are kept: they are large."""
        if i not in self._second:
            self._second = {i: {}}
        kept = self._second[i]
        if n not in kept:
            v, kept[n] = self.views[n], []
            for k, _, shape, bits, _, (y, x) in self.second.get(n, []):
                for m in unpack(shape, bits) if k == i else ():
                    M = np.zeros((v["h"], v["w"]), bool)
                    M[y:y + shape[1], x:x + shape[2]] = m
                    kept[n].append(M)
        return kept[n]

    def _own_masks(self, i, n):
        """The scan's own cut-out in picture n, and joined with those of the cut-outs that are the same body."""
        f, inputs = self.bodies[i], self.case.inputs
        one = [i, *(j for j, g in self.bodies.items() if j != i and j in inputs and self.same(g, f))]
        L = {j: [m for v, m, _ in inputs.get(j, []) if v.name == n] for j in one}
        mine, every = L[i], [m for x in L.values() for m in x]
        return mine + ([np.any(every, 0)] if len(every) > 1 or (every and not mine) else [])

    def _best(self, i, n, f):
        """The Fit that agrees best with the body f in picture n, None without any."""
        L, size = [], self._lies(n, f).sum() / N / N
        for m in self._answers(i, n):
            held, beside = self._agreement(n, m, f)
            if held >= AGREES and beside <= SPILLS:
                L.append(Fit(m, held, beside, -max(0, m.mean() / max(size, 1e-6) - LARGER), True))
        for m in self._own_masks(i, n):
            L.append(Fit(closed(m), *self._agreement(n, m, f, False), KEEP, False))
        if not L:
            return None
        b = max(L, key=lambda a: a.worth)
        b.agree = max([(a.mask & b.mask).sum() / max(1, (a.mask | b.mask).sum()) for a in L if a.answer != b.answer], default=.8)
        return b

    def again(self, i):
        """The body of cut-out i after the vote with the second answers."""
        f = self.bodies[i]
        see, yes, k = np.zeros(len(f)), np.zeros(len(f)), 0
        for n in self.views:
            b = self._best(i, n, f)
            if b is None or b.held < .6 or b.beside > .3:
                continue
            a, c = self._counts(n, self.small(n, b.mask))
            see, yes, k = see + a, yes + c, k + 1
        if k < 2:
            return f
        g = self._joined((yes >= MOST * np.maximum(see, 1)) & (see > 0), f)
        return g if g.sum() >= .5 * f.sum() else f

    def outlines(self, i, f):
        """{picture's name: Outline} of the body f of cut-out i, for the pictures that show it."""
        out, old = {}, {v.name: g for v, _, g in self.case.inputs[i]}
        for n, v in self.views.items():
            r = self.on(n, f)
            if r.sum() < 25:
                continue
            b = self._best(i, n, f)
            good = b is not None and (b.answer or b.held - b.beside >= .6)
            if good:
                m = tidy(b.mask & v["valid"])
            else:                                       # the body's own pixels
                m = full_size(r, v)
                m = tidy(_close(m, max(3, int(.06 * m.sum() ** .5)))) & v["valid"]
            if m.sum() < 100:
                continue
            z = self.small(n, v["z"]) / DEPTH_UNITS     # what stands in front, or beside it at its own distance, may hide it
            front = (self.lab[n] >= 0) & ~ndimage.binary_dilation(r, np.ones((3, 3))) & (z < np.median(z[r]) + .02)
            ignore = full_size(front, v) | ~v["valid"]
            if n in old:
                ignore |= old[n]
            if good:
                held, beside = b.held * b.agree ** 2, b.beside - min(0, b.extra)
            else:
                held, beside = .6 * self._agreement(n, m, f)[0], 0
            out[n] = Outline(m, ignore & ~m, held, beside)
        return out
