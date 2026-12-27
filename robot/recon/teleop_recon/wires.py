"""Wires as round tubes: lines found in the colour pictures (wirelines.py) -> 3D centre lines with a radius.

No depth camera sees a black 5 mm cable, so path, height and thickness come from the lines alone. Where a line stands in one
picture, each of its points can lie anywhere on its ray; the height at which the other pictures have a line too is the wire's.
One fit then moves every curve and the arm camera's poses (a few mm wrong) until each picture's lines run through the drawn
curves; the fixed cameras stay where they are. A wire seen from two directions is measured, seen from one only it is laid on
the table (assumed), and what a single picture shows is no wire. Seams, shadows and printed lines are fitted too, since they
hold the arm's pictures in place, and then left out.

What hangs in the air is another matter (hanging): a coloured strand there is often seen by one fixed camera only, but that
camera's own depth picture shows it, narrow and in front of everything around it. Its line says where it runs across the
picture, the depth how far away. These wires get a fit of their own, so nothing about the others changes.

All in the table's own frame: x, y on it, z the height over it, metres.
No random numbers, no clock."""
import traceback

import cv2
import numpy as np
from scipy.interpolate import BSpline
from scipy.linalg import block_diag
from scipy.ndimage import gaussian_filter1d
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra
from scipy.spatial import cKDTree

from . import wirelay
from .wirelay import runs

HS = np.r_[np.arange(0.001, 0.02, 0.001), np.arange(0.02, 0.06, 0.002), np.arange(0.06, 0.15, 0.003)]    # heights looked at
STEP, KNOT = 0.003, 0.0175      # a curve's samples and its control points, along it
SIGMA = 0.0007                  # how well a line's place is known
GAP, SHORTEST = 0.04, 0.04      # a bridged gap, the shortest wire
NEAR = 0.8                      # what is looked at lies no further from the robot's base
SEAM = 0.2                      # what is straight for so long is none
THINNEST, THICKEST = 0.003, 0.016   # diameters: print, pen lines and the rims of flat things look thinner
SEARCH, ARMREF = 14, 8          # arm frames asked for a height; that give lines of their own
SURE = 0.15                     # what a found pose may still move, of POSE
PAGE = 60.0                     # grey levels a page or tape on the table differs from it
COLOUR, ALIKE = 70.0, 1.8       # two lines of one wire differ by less: RGB, their contrasts' ratio
HIGH = 0.025                    # a wire of unsure height is laid on the table if the rest of it is lower, else left out
MOST, POINTS = 600, 150000      # control points of all curves, lines' points of all pictures: more is a patterned cloth
DEEP = 0.003                    # how well a fixed camera's depth picture knows how far a wire is
NARROW, WINDOW = 0.015, 0.0625  # nearer by so much than all around it, in a window so wide (of the focal length): hangs free
HUE = 0.07                      # two hues differ by more, as shares of the brightness
UNSURE = 0.1                    # the pull of a line without a depth of its own on a wire that hangs
THICK = 0.010                   # what hangs and is thicker is a leg, a bar or several strands side by side
LIE = 0.002                     # a wire lies on the table unless its lines say no
POSE = np.array([0.005] * 3 + [np.radians(0.5)] * 3)    # how far off an arm frame's pose is; what all share: 0.4 of it


def _unit(t):
    return t / np.maximum(np.linalg.norm(t, axis=-1, keepdims=True), 1e-9)


class View:
    """One picture: its lines' points, and for every pixel the nearest of them."""

    def __init__(self, name, p, lines, things, to_table, arm, air=False):
        self.name, self.arm, self.K = name, arm, np.asarray(p["K"], float)
        self.T0 = self.T = np.asarray(p["T"], float) @ to_table
        grown = lambda m, n: cv2.dilate(np.asarray(m, np.uint8), np.ones((n, n), np.uint8)) > 0
        self.free = np.asarray(p["valid"]) > 0
        self.h, self.w = self.free.shape
        thing = np.any([np.asarray(m["mask"]) > 0 for m in things.values()] + [self.free & False], 0)
        self.free = self.free & ~thing & (~grown(p["still"], 5) if arm else True)
        n = np.array([len(l["xy"]) for l in lines], int)
        lines = [{"full": l["w"], **l} for l in lines]
        xy, wd, full, c, rgb = (np.concatenate([np.zeros((0,) + s)] + [np.reshape(l[k], (-1, *s)) for l in lines]).astype(float)
                                for k, s in (("xy", (2,)), ("w", ()), ("full", ()), ("c", ()), ("rgb", (3,))))
        (q, g), of = self.rays(xy), np.repeat(np.arange(len(n)), n)
        x, y = np.clip(np.round(xy).astype(int), 0, [self.w - 1, self.h - 1]).T
        ok = ~grown(thing, 7)[y, x]                                         # not an object's own edge or pattern
        near = (g[:, 2] > 0) & (np.linalg.norm(q[:, :2], axis=1) < NEAR) | air      # how far what hangs is, its depth says
        wide = np.split(wd * np.linalg.norm(q - self.C, axis=1) / self.K[0, 0], np.cumsum(n)[:-1])
        k = np.bincount(of, ok, len(n))
        good = (k >= np.maximum(5, 0.4 * n)) & (np.bincount(of, near, len(n)) > 0.2 * n)
        k = ok & (good & [len(x) > 0 and (air or np.median(x) < THICKEST) for x in wide])[of]
        self.xy, self.c = xy[k], c[k]
        self.wd, self.full = (np.sqrt(np.maximum(w ** 2 - 1.5 ** 2, (w / 2) ** 2)) for w in (wd[k], full[k]))    # px, unblurred
        self.look = np.c_[rgb[k], self.c]                                   # colour, and contrast to what is beside it
        self.piece = of = np.unique(of[k], return_inverse=True)[1]
        k = np.arange(len(of))
        self.ends = np.searchsorted(of, of), np.searchsorted(of, of, "right") - 1
        self.mid = np.zeros(len(of), bool)                                  # in the middle between both rims, for sure
        if air and p.get("img") is not None:
            for a in np.unique(self.ends[0]):
                self._strand(np.asarray(p["img"], np.float32), slice(a, self.ends[1][a] + 1))
        self.t = _unit(self.xy[np.minimum(k + 3, self.ends[1])] - self.xy[np.maximum(k - 3, self.ends[0])])
        self.seam = self.page = np.zeros(len(of), bool)                     # page: what is beside it is no table
        if p.get("img") is not None and len(of):
            i = 10 * np.argwhere(self.free[::10, ::10])
            q, g = self.rays(i[:, ::-1])
            i = i[(g[:, 2] > 0) & (np.linalg.norm(q[:, :2], axis=1) < NEAR)]
            grey = np.median(np.asarray(p["img"])[i[:, 0], i[:, 1]].mean(1)) if len(i) else np.nan
            self.page = np.abs(self.look[:, :3].mean(1) - self.c - grey) > PAGE
        if len(of):
            m = np.ones((self.h // 2 + 1, self.w // 2 + 1), np.uint8)
            x, y = np.clip(np.round(self.xy / 2).astype(int), 0, [m.shape[1] - 1, m.shape[0] - 1]).T
            m[y, x] = 0
            lab = cv2.distanceTransformWithLabels(m, cv2.DIST_L2, 5, labelType=cv2.DIST_LABEL_PIXEL)[1]
            to = np.zeros(lab.max() + 1, np.int64)
            to[lab[y, x]] = k
            self.near = to[lab]

    def _strand(self, img, k):
        """A thick strand is lit on one side and dark on the other, and its line then runs along one half of it. Its hue is the
        same all across: the line k goes to the middle of that, and is as wide."""
        xy, n = self.xy[k], int(self.K[0, 0] / 60) * 2
        t = _unit(np.gradient(gaussian_filter1d(xy, 2.0, axis=0, mode="nearest"), axis=0))
        at = (xy[:, None] + np.arange(-n, n + 1)[None, :, None] / 2 * np.c_[-t[:, 1], t[:, 0]][:, None]).astype(np.float32)
        c = cv2.remap(img, at[..., 0], at[..., 1], cv2.INTER_LINEAR)
        c = gaussian_filter1d(c, 2.0, axis=0, mode="nearest")
        step = np.linalg.norm(np.gradient(c, axis=1), axis=2)
        c = np.diff(c, axis=2) / (c.sum(-1, keepdims=True) + 30)
        d, e = np.linalg.norm(c - c[:, n - 1:n + 2].mean(1, keepdims=True), axis=2), []
        for x, g in ((d[:, n::-1], step[:, n::-1]), (d[:, n:], step[:, n:])):   # a rim: the step near where the hue ends
            i = (x > 0.5 * x.max(1, keepdims=True)).argmax(1)
            g = np.where(np.abs(np.arange(n + 1) - i[:, None]) < 7, g ** 2, 0)
            e.append(np.where(x.max(1) > HUE, g @ np.arange(n + 1) / np.maximum(g.sum(1), 1e-6) / 2, np.nan))
        both = np.isfinite(e[0] + e[1])
        if both.sum() > max(4, 0.25 * len(xy)):
            wide = np.median((e[0] + e[1])[both])
            if wide > np.median(self.wd[k]):
                mid = np.array([wide / 2 - e[0], e[1] - wide / 2])          # what either rim says
                one = np.isfinite(mid).any(0)
                off = np.interp(np.arange(len(xy)), np.flatnonzero(one), np.nanmean(mid[:, one], 0))
                off = gaussian_filter1d(np.clip(off, -wide / 2, wide / 2), 4.0, mode="nearest")
                self.xy[k] += off[:, None] * np.c_[-t[:, 1], t[:, 0]]
                self.wd[k] = self.full[k] = np.sqrt(max(wide ** 2 - 1.5 ** 2, 1.0))
                self.mid[k] = True

    @property
    def C(self):
        return -self.T[:3, :3].T @ self.T[:3, 3]

    def project(self, X):
        """Points X in the picture: (pixels, depth)."""
        q = X @ self.T[:3, :3].T + self.T[:3, 3]
        z = np.maximum(q[:, 2], 1e-3)
        return q[:, :2] / z[:, None] * self.K[[0, 1], [0, 1]] + self.K[:2, 2], z

    def sees(self, X):
        """Where neither the robot nor an object is in front of what the picture shows there."""
        i = np.clip(np.round(self.project(X)[0]).astype(int), 0, [self.w - 1, self.h - 1])
        return self.free[i[:, 1], i[:, 0]]

    def rays(self, uv):
        """The pixels' places on the table, and how they move per metre of height."""
        r = np.c_[(uv - self.K[:2, 2]) / self.K[[0, 1], [0, 1]], np.ones(len(uv))] @ self.T[:3, :3]
        g = r / np.minimum(r[:, 2:], -1e-3)
        return self.C - self.C[2] * g, g

    def ask(self, X, D=None, look=None):
        """For points X (and the wire's direction D there): is the place free to see, the distance to the nearest line in m
        (across it), that line's point, the signed offset across in px, and m per px. A line that runs another way, or looks
        another, counts as far."""
        uv, z = self.project(X)
        i = np.round(uv).astype(np.int64)
        see = (z > 0.05) & ((i > 2) & (i < [self.w - 3, self.h - 3])).all(1)
        i[~see] = 0
        see &= self.free[i[:, 1], i[:, 0]]
        mm, j, far = z / self.K[0, 0], self.near[i[:, 1] // 2, i[:, 0] // 2], np.zeros(len(X), bool)
        e, t = uv - self.xy[j], self.t[j]
        off, along = e[:, 1] * t[:, 0] - e[:, 0] * t[:, 1], np.abs((e * t).sum(1))
        if D is not None:
            q = self.project(X + D * 0.002)[0] - uv
            l = np.linalg.norm(q, axis=1)
            far = (np.abs(q[:, 0] * t[:, 1] - q[:, 1] * t[:, 0]) > 0.5 * l) & (l * mm > 0.0007)
        if look is not None:
            a = self.look[j]
            far |= np.linalg.norm(a[:, :3] - look[:, :3], axis=1) > COLOUR
            if look.shape[1] > 3:
                ratio = look[:, 3] / np.where(np.abs(a[:, 3]) < 1, 1, a[:, 3])
                far |= (ratio < 1 / ALIKE) | (ratio > ALIKE)
        return see, np.where(far, 1.0, np.where(along < 4, np.abs(off), np.hypot(off, along)) * mm), j, off, mm


class Depth:
    """A fixed camera's own depth picture."""

    def __init__(self, K, T, z):
        self.K, self.T, self.z = np.asarray(K, float), np.asarray(T, float), np.asarray(z, np.float32)

    def narrow(self):
        """All its points over the table, and which of them are of something narrow and nearer than all around it."""
        k = np.ones((int(WINDOW * self.K[0, 0]) | 1,) * 2, np.uint8)
        far = cv2.dilate(self.z, k)
        far = cv2.erode(np.where(far > 0, far, 99), k)                      # holes take no part
        y, x = np.nonzero(self.z > 0)
        X = np.c_[(x - self.K[0, 2]) / self.K[0, 0], (y - self.K[1, 2]) / self.K[1, 1], np.ones(len(x))] * self.z[y, x][:, None]
        X = (X - self.T[:3, 3]) @ self.T[:3, :3]
        k = X[:, 2] > 0.012
        return X[k], ((far > self.z + NARROW) & (far < 99))[y, x][k]

    def _at(self, X):
        """The points' distances, and the 3 x 3 readings round each."""
        q = X @ self.T[:3, :3].T + self.T[:3, 3]
        i = np.round(q[:, :2] / np.maximum(q[:, 2:], 0.05) * self.K[[0, 1], [0, 1]] + self.K[:2, 2]).astype(int)
        i = np.clip(i, -2, [self.z.shape[1] + 1, self.z.shape[0] + 1]) + 3
        return q[:, 2], np.lib.stride_tricks.sliding_window_view(np.pad(self.z, 4), (3, 3))[i[:, 1], i[:, 0]].reshape(-1, 9)

    def through(self, X):
        """Where the camera looks through the points at something behind them: nothing is there."""
        z, near = self._at(X)
        return ((near > 0).sum(1) > 4) & (np.where(near > 0, near, 9.0).min(1) > z + 0.03)

    def free(self, P, r):
        """Where a wire of radius r along P stands free: on both sides, from its rim to 15 mm off, the camera measures mostly
        something else than what goes on at the wire's distance. Along a thing's edge one side goes on; a strand beside it ends."""
        q = P @ self.T[:3, :3].T + self.T[:3, 3]
        t = _unit(np.gradient(q[:, :2] / q[:, 2:], axis=0))
        side = np.c_[-t[:, 1], t[:, 0], 0 * q[:, 2]] @ self.T[:3, :3]
        there = []
        for o in np.linspace(r + 0.001, 0.015, 6):
            z, near = zip(*(self._at(P + s * o * side) for s in (-1, 1)))
            there.append([np.abs(n[:, 4] - y) < NARROW for y, n in zip(z, near)])
        return (np.mean(there, 0) < 0.5).all(0)

    def off(self, P, r):
        """How much further from the camera than the surface measured there says the axis of a wire of radius r is, at the
        points P: metres, NaN where nothing is measured within 15 mm. At a wire's rim the camera mixes it with what is behind
        it, so the nearer readings count."""
        z, near = self._at(P)
        e = (z - r)[:, None] - near
        e = np.sort(np.where((near > 0) & (np.abs(e) < 0.015), -e, 9.0), 1)     # the nearest first
        n = (e < 9).sum(1)
        return np.where(n > 2, -e[np.arange(len(e)), n // 4], np.nan)


def _length(P):
    return np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]


def _direction(P):
    k = np.arange(len(P))
    return _unit(P[np.minimum(k + 1, len(P) - 1)] - P[np.maximum(k - 1, 0)])


def _beside(P, Q, parallel=0.7, near=0.0045, k=2):
    """Which points of the curve P run beside the curve Q, at nearly its height. k 3: near in space, not on the table."""
    d, j = cKDTree(Q[:, :k]).query(P[:, :k])
    along = np.abs((_direction(P)[:, :k] * _direction(Q)[j][:, :k]).sum(1)) > parallel
    return (d < near) & (np.abs(P[:, 2] - Q[j][:, 2]) < 0.015) & along


def _path(cost, move):
    """The cheapest way down the rows of cost: its column in each. move: what a step from one column to another costs."""
    for k in range(1, len(cost)):
        cost[k] += (cost[k - 1] + move).min(1)
    best = [int(cost[-1].argmin())]
    for row in cost[-2::-1]:
        best.append(int((row + move[best[-1]]).argmin()))
    return best[::-1]


def heights(ref, views, cap, todo=True):
    """The lines of one picture as pieces of 3D curves: for each point the height where the other pictures have a line too,
    smooth along the line, low where nothing decides. Only what another fixed camera or several arm frames confirm is
    returned: [(P, look, width m)]."""
    (q, g), pts, n = ref.rays(ref.xy), [], len(HS)
    for a, b in runs((g[:, 2] > 0) & ~ref.seam & todo):                     # the line's points about 3 mm apart
        for i in np.split(np.arange(a, b), np.flatnonzero(np.diff(ref.piece[a:b])) + 1):
            s = _length(q[i, :2])
            if s[-1] > 0.012:
                pts.append(i[np.unique(np.searchsorted(s, np.arange(0, s[-1], STEP)))])
    if not pts:
        return []
    ix, cuts = np.concatenate(pts), np.cumsum([len(p) for p in pts])[:-1]
    D = np.concatenate([_direction(q[p] * [1, 1, 0]) for p in pts])
    q, g, look = q[ix], g[ix], ref.look[ix]
    X = (q[:, None] + g[:, None] * HS[None, :, None]).reshape(-1, 3)
    fixed, arm = ([v for v in views if v.arm == a and v is not ref] for a in (False, True))
    arm = sorted(arm, key=lambda v: -v.ask(q + g * 0.005)[0].sum())[:SEARCH]        # those that show most of it
    ask = lambda v: v.ask(X, np.repeat(D, n, 0), np.repeat(look, n, 0))[:2]
    cost = 1.5 * np.tile(np.minimum(HS, 0.1), len(ix))
    for see, d in map(ask, fixed):
        cost += np.where(see, np.minimum(d / cap, 1.0), 0.8)
    if arm:
        see, d = map(np.array, zip(*map(ask, arm)))
        d = np.sort(np.where(see, np.minimum(d / cap, 1.0), 2.0), 0)
        k = np.ceil(0.7 * see.sum(0)).astype(int)                           # the best 70 % of those that look there
        cost += np.where(k > 1, 1.5 * np.cumsum(d, 0)[np.maximum(k - 1, 0), np.arange(len(X))] / np.maximum(k, 1), 1.2)
    move, best, cost = 20.0 * np.abs(HS[:, None] - HS), [], cost.reshape(-1, n)     # per metre up or down
    for c in np.split(cost, cuts):
        best += _path(c, move)
    h, ok, out = HS[best], np.zeros(len(ix), bool), []
    P = q + g * h[:, None]
    for v in fixed:
        see, d = v.ask(P, None, look)[:2]
        ok |= see & (d < 0.5 * cap)
    if arm:
        see, d = map(np.array, zip(*(v.ask(P, None, look)[:2] for v in arm)))
        hit = (see & (d < 0.6 * cap)).sum(0)
        ok |= hit >= np.maximum(2, 0.4 * see.sum(0))
    width = ref.wd[ix] * ref.project(P)[1] / ref.K[0, 0]
    for i in np.split(np.arange(len(ix)), cuts):
        for k in (i[a:b] for a, b in runs(ok[i], 3) if b - a > 4):
            z = np.convolve(np.pad(h[k], 2, mode="edge"), np.ones(5) / 5, "valid")
            out.append((q[k] + g[k] * z[:, None], look[k], width[k]))
    return out


def follow(v, X, own, slim):
    """The lines of picture v along which the measured points X hang in front of the rest, as pieces of 3D curves: one smooth
    path of distances through the points each line runs over, cut where it would have to jump to another strand. A line that
    does not know its rims goes to the middle of what the picture's own camera measured at that distance (own: which of X).
    A path that begins on something narrow (slim: which of X) goes on where the wire comes to others."""
    uv, z = v.project(X)
    i = np.clip(np.round(uv).astype(int), 0, [v.w - 1, v.h - 1])
    k = slim | (np.abs(uv - v.xy[v.near[i[:, 1] // 2, i[:, 0] // 2]]).max(1) < 4)
    uv, z, slim, own = uv[k], z[k], slim[k], own[k] & slim[k]
    band, zb = uv[own], z[own]
    d, j = cKDTree(v.xy).query(uv, k=3, distance_upper_bound=2.0)
    a, b = np.nonzero(np.isfinite(d))
    j, z, out, cell, slim = j[a, b], z[a], [], 0.004, slim[a]
    for p in np.flatnonzero(np.bincount(v.piece[j], slim) >= 10):
        i, k = np.flatnonzero(v.piece == p), np.flatnonzero(v.piece[j] == p)
        at, zk, first = j[k] - i[0], z[k], slim[k]
        low, n = zk.min() - 2 * cell, int(np.ptp(zk) / cell) + 5
        x = (zk - low) / cell
        c = np.zeros((len(i), n))
        for o in (0, 1):                                                    # each reading shared by the two cells beside it
            np.add.at(c, (at, x.astype(int) + o), (1 - np.abs(x - x.astype(int) - o)) * np.where(first, 1, 0.3))
        c = 1 - np.minimum(c, 2) / 2
        step = np.abs(np.arange(n)[:, None] - np.arange(n))
        move = np.where(step < 2, 0.1 * step, 0.4 * step)
        best = np.array(_path(c, move))
        k = np.abs(zk - low - cell * best[at]) < 0.008
        strong = np.bincount(at[k & first], minlength=len(i))
        k &= first | (strong[at] == 0)                                      # the rest only where nothing narrow is
        n, s = (np.bincount(at[k], w, len(i)) for w in (None, zk[k]))
        for a, b in (r for m in np.split(np.arange(len(i)), np.flatnonzero(np.abs(np.diff(best)) > 2) + 1)
                     for r in ((m[0] + a, m[0] + b) for a, b in runs(n[m] > 0, 6))):
            if np.count_nonzero(strong[a:b]) < max(8, 0.5 * (b - a)):
                continue
            g = np.exp(-0.5 * (np.subtract.outer(np.arange(a, b), np.arange(a, b)) / 4.0) ** 2)
            q, r = i[a:b], THICK / 2 * v.K[0, 0] / zk.min()
            across, off = v.t[q][:, ::-1] * [-1, 1], np.zeros(b - a)
            d, to = cKDTree(v.xy[q]).query(band, distance_upper_bound=2 * r)
            m = np.flatnonzero(np.isfinite(d))
            to = to[m]
            e = ((band[m] - v.xy[q][to]) * across[to]).sum(1)
            near = np.abs(zb[m] - low - cell * best[a:b][to]) < 0.008
            for _ in range(3):
                m = near & (np.abs(e - off[to]) < r)
                n0, n1, n2 = (g @ np.bincount(to[m], x, b - a) for x in (None, e[m], e[m] ** 2))
                off = np.where(n0 > 0.5, n1 / np.maximum(n0, 0.5), off)
            if (n0 > 0.5).any():                                            # as wide as an even band spread like that
                wide = np.median(np.sqrt(12 * np.maximum(n2 / np.maximum(n0, 0.5) - off ** 2, 0))[n0 > 0.5])
                known = v.mid[q[0]] and wide < 1.6 * np.median(v.wd[q])
                v.xy[q] += off[:, None] * across * (0.5 if known else 1.0)
                if not known:
                    v.wd[q] = v.full[q] = wide
            far, r = g @ s[a:b] / (g @ n[a:b]), v.wd[i[a:b]] / v.K[0, 0] / 2
            far = far * (1 + r)                                             # the wire's axis, not its front
            P = np.c_[(v.xy[i[a:b]] - v.K[:2, 2]) / v.K[[0, 1], [0, 1]], np.ones(b - a)] * far[:, None]
            out.append(((P - v.T[:3, 3]) @ v.T[:3, :3], v.look[i[a:b], :3], 2 * r * far))
    return out


def hanging(views, depth, inside, say):
    """The wires that hang where a fixed camera's own depth shows them: its lines tell the path across the picture, the depth
    how far. -> as solve's wires, in the table's frame."""
    X, slim, of = map(np.concatenate, zip(*((X, k, 0 * k + n) for n, (X, k) in enumerate(d.narrow() for d in depth))))
    k = inside(X)
    for n, v in enumerate(views):                                           # not the robot, no object
        k[of == n] &= v.sees(X[of == n])
    k[slim] &= ~np.any([d.through(X[slim]) for d in depth], 0)
    X, slim, of, views = X[k], slim[k], of[k], [v for v in views if len(v.xy)]
    curves = join([c for n, v in enumerate(views) for c in follow(v, *(x[slim | (of == n)] for x in (X, of == n, slim)))],
                  k=3, wide=THICK)
    if not curves or sum(_length(c[0])[-1] / KNOT + 3 for c in curves) > MOST:
        return []
    for rounds in (5, 6):
        fit = Fit(curves, views, depth=depth)
        fit.run(rounds, (0.005, 0.003))
        if rounds == 5:
            now = zip(fit.split(fit.all()[0]), fit.split(fit.look), fit.rad)
            curves = join([(P, l, 0 * P[:, 0] + 2 * r) for P, l, r in now], k=3, wide=THICK)
    out = []
    for P, j, s in zip(fit.split(fit.all()[0]), _judge(fit), fit.split(fit.sd())):
        ok = j["ok"] & j["two"] & inside(P)
        edge = np.any([~d.free(P, j["r"]) & np.isfinite(d.off(P, j["r"])) for d in depth], 0)
        for a, b in runs(ok, int(GAP / STEP)):
            w = dict(j, P=P[a:b], cls=np.where(ok, 0, 1)[a:b], sd=s[a:b, 1],
                     views=[v.name for v, h in zip(views, j["hit"]) if h[a:b].mean() > 0.2])
            L = _length(w["P"])[-1]
            why = "thick" if 2 * w["r"] > THICK else "short" if L < SHORTEST else "sparse" if ok[a:b].mean() < 0.7 else \
                "edge" if edge[a:b].mean() > 0.5 else None
            w["r"] = max(w["r"], THINNEST / 2)                              # no print hangs: it is a wire
            say("hanging:", why, "len", round(L * 1000), "d", round(2000 * w["r"], 1), "h", np.round(np.percentile(
                w["P"][:, 2], [0, 50, 100]) * 1000), "cls", np.bincount(w["cls"]), "at", np.round(w["P"][[0, -1]], 2).tolist())
            if why is None:
                out.append(w)
    return tie(out, views, depth, say)


def _hue(c):
    c = np.asarray(c, float)[..., :3]
    return np.diff(c) / (c.sum(-1, keepdims=True) + 30)


def ways(v, E):
    """The ways along the lines of picture v that lead from the end of one hanging wire to that of another (E: place, direction
    outwards, colour, radius), where each has no other way to go: [(end, end, pixels)]. A line may go on in another one, as when
    a strand crosses it, if they are of one hue, point at each other and the wire would neither bend sharply nor to and fro."""
    n, (a, b), i = len(v.xy), v.ends, np.arange(len(v.xy))
    of, xy = np.r_[v.piece, v.piece], np.r_[v.xy, v.xy]                     # each point twice: passed one way and the other
    mid = lambda x: np.array([np.median(x[v.piece == p], 0) for p in range(of.max() + 1)])[of]
    wd, hue, done, left = mid(v.wd), mid(_hue(v.look)), np.r_[i - a, b - i], np.r_[b - i, i - a]
    to = lambda o: xy[np.r_[np.clip(i + o, a, b), np.clip(i - o, a, b)]]
    come, go = _unit(xy - to(-5)), _unit(to(5) - xy)
    angle = lambda s, t: np.arctan2(s[..., 0] * t[..., 1] - s[..., 1] * t[..., 0], (s * t).sum(-1))
    x, y = (np.flatnonzero(np.isin(k, (0, 3, 6)) & (m > 2)) for k, m in ((left, done), (done, left)))
    d, k = cKDTree(xy[y]).query(xy[x], k=min(60, len(y)), distance_upper_bound=5 * wd.max())
    k0, k1 = np.nonzero(np.isfinite(d))
    l, x, y = d[k0, k1], x[k0], y[k[k0, k1]]
    turn = np.array([angle(_unit(to(-5) - to(-10))[x], come[x]), angle(come[x], xy[y] - xy[x]), angle(xy[y] - xy[x], go[y]),
                     angle(go[y], _unit(to(10) - to(5))[y])])
    wide = np.maximum(wd[x], wd[y])
    bad = np.abs(turn).sum(0) + l / wide / 4
    ok = (of[x] != of[y]) & (l < 5 * np.minimum(wd[x], wd[y])) & (np.abs(turn[1:3]).max(0) < 0.9)
    ok &= (np.abs(turn[1] + turn[2]) < (l + 5) / 3 / wide) & ((turn.min(0) > -0.3) | (turn.max(0) < 0.3))
    ok &= np.linalg.norm(hue[x] - hue[y], axis=1) < 1.5 * HUE
    for k in (of[x] + (x < n) * n, of[y] + (y < n) * n):  # a line takes a clearly better way on
        best = np.full(2 * n, np.inf)
        np.minimum.at(best, k[ok], bad[ok])
        ok = ok & (bad < best[k] + 0.8)
    f = i[i < b]
    s = np.linalg.norm(v.xy[f + 1] - v.xy[f], axis=1)
    G = coo_matrix((np.r_[s, s, l[ok]] + 1e-3, (np.r_[f, f + 1 + n, x[ok]], np.r_[f + 1, f + n, y[ok]])), (2 * n, 2 * n)).tocsr()
    q, z = v.project(E[:, :3])
    t, w, found = _unit(v.project(E[:, :3] + 0.01 * E[:, 3:6])[0] - q), 2 * E[:, 9] / z * v.K[0, 0], {}
    at = (np.linalg.norm(xy - q[:, None], axis=2) < np.maximum(0.6 * w, 3)[:, None]) & (np.abs(np.log(wd / w[:, None])) < 0.6)
    at &= np.linalg.norm(hue - _hue(E[:, 6:9])[:, None], axis=2) < HUE
    for e in np.flatnonzero((at & (t @ go.T > 0.8)).any(1)):
        far, back, _ = dijkstra(G, indices=np.flatnonzero(at[e] & (go @ t[e] > 0.8)), return_predecessors=True, min_only=True)
        for h in range(len(E)):
            k = np.flatnonzero(at[h] & (come @ t[h] < -0.8) & np.isfinite(far))
            if h != e and len(k):
                way = [k[far[k].argmin()]]
                while back[way[-1]] >= 0:
                    way.append(back[way[-1]])
                found[e, h] = xy[way[::-1]]
    many = np.bincount(np.array(list(found), int).ravel(), minlength=len(E))
    return [(e, h, w) for (e, h), w in found.items() if e < h and many[e] == many[h] == 2 and (h, e) in found
            and _length(w)[-1] * min(z[e], z[h]) < 0.6 * v.K[0, 0]]         # tie asks for less than 0.4 m of wire


def bridge(v, P, Q, way, others):
    """The wire from P's end to Q's start along the pixels `way` of picture v. How far away it is there no depth says: that
    changes as evenly along the way as it can, from what P and Q say, and so that the line another picture has of it fits.
    -> its points, for which of them another picture says how far away they are (its line there does not run along the ray),
    and how much of it such a picture should show and does not."""
    (p, zp), (q, zq) = v.project(P[-20:]), v.project(Q[:20])
    L = _length(np.r_[p, way, q])
    s, a, b = np.arange(0, L[-1]), L[:len(p)], L[-len(q):]
    uv = gaussian_filter1d(np.stack([np.interp(s, L, c) for c in np.r_[p, way, q].T], 1), 4.0, axis=0, mode="nearest")
    ray = np.c_[(uv - v.K[:2, 2]) / v.K[[0, 1], [0, 1]], np.ones(len(uv))]
    place = lambda z: (ray * z[:, None] - v.T[:3, 3]) @ v.T[:3, :3]
    known, bent = (s <= a[-1]) | (s >= b[0]), 100 * np.diff(np.eye(len(s)), 2, axis=0)
    N, y = bent.T @ bent + np.diag(known * 1.0), known * np.interp(s, np.r_[a, b], np.r_[zp, zq])
    z, on, was = np.linalg.solve(N, y), known, None
    while was is None or (on & ~was).any():  # it follows such a line from the ends on, not from the middle
        A, c, was, on, seen, sure = N, y, on if was is None else on | was, known, known & False, known & False
        for u in others:
            (o, zo), o1 = u.project(place(z)), u.project(place(z + 0.001))[0]
            seen |= ((o > 0) & (o < [u.w - 1, u.h - 1])).all(1) & u.sees(place(z))
            if len(u.xy):
                (d, j), m = cKDTree(u.xy).query(o, k=np.arange(1, min(12, len(u.xy)) + 1)), _length(o)
                d = np.where(np.abs((u.t[j] * _unit(np.gradient(o, axis=0))[:, None]).sum(-1)) > 0.8, d, 99)
                near = (np.convolve(was, np.ones(25), "same") > 0) | (np.abs(np.subtract.outer(m, m[was])).min(1) < 12)  # in v or u
                j, k = j[np.arange(len(s)), d.argmin(1)], ~known & (d.min(1) < 6) & near
                f = np.c_[-u.t[j, 1], u.t[j, 0]] * (zo / u.K[0, 0])[:, None]                       # across its line there, metres
                g = k * (f * (o1 - o)).sum(1) * 1000
                A, c, on, sure = A + np.diag(g ** 2), c + g * ((f * (u.xy[j] - o)).sum(1) + g * z), on | k, sure | (np.abs(g) > 0.3)
        z = np.linalg.solve(A, c)
    X = place(z)[~known]
    L, lost = _length(X), (seen & ~on)[~known].mean()
    g = np.arange(STEP / 2, L[-1], STEP)
    return np.stack([np.interp(g, L, c) for c in X.T], 1), sure[~known][np.searchsorted(L, g)], lost


def tie(out, views, depth, say):
    """The hanging wires `out`; where no depth says what is between the ends of two but a picture shows one wire, they are one."""
    E = np.array([np.r_[P[-1], _unit(P[-1] - P[-7]), w["colour"], w["r"]] for w in out for P in (w["P"][::-1], w["P"])])
    for v, e, h, way in ((v, *x) for v in views if len(E) and len(v.xy) for x in ways(v, E)):
        g, f, a, b = out[e // 2], out[h // 2], e % 2 * 2 - 1, 1 - h % 2 * 2
        X, sure, lost = bridge(v, g["P"][::a], f["P"][::b], way, [u for u in views if u is not v])
        put = lambda n, x: np.r_[g[n][::a], x, f[n][::b]]
        w = dict(P=put("P", X), cls=put("cls", np.where(sure, 0, 2)), sd=put("sd", np.where(sure, 1, 3) * DEEP),
                 views=sorted({*g["views"], *f["views"], v.name}),
                 **{n: np.average([g[n], f[n]], 0, [len(g["P"]), len(f["P"])]) for n in ("r", "colour")})
        t = _direction(gaussian_filter1d(w["P"], 2.0, axis=0, mode="nearest"))
        bend, thin = np.linalg.norm(t[4:] - t[:-4], axis=1).max() / 4 / STEP, max(d.through(X).mean() for d in depth)
        good = g is not f and len(X) * STEP < 0.4 and lost < 0.1 and sure.mean() > 0.33 and bend < 1 / 0.012 and thin < 0.05
        say("hanging: one wire" if good else "hanging: not one", v.name, "mm", len(X) * STEP * 1000, "assumed",
            (~sure).sum() * STEP * 1000, "not seen", round(lost, 2), "radius", round(1000 / bend), "through", round(thin, 2))
        if good:
            return tie([x for x in out if x is not g and x is not f] + [w], views, depth, say)
    return out


def seams(views):
    """What runs straight for SEAM or more on the table in one picture and is there in others too: a seam, a page's edge. It
    lies on the table, which tells the arm frames' heights. -> [(P, look, width)]; its points are marked in the views."""
    out, flat, long = [], [], []
    for v in views:                                                         # of every line's points: place, direction
        q, i = v.rays(v.xy)[0][:, :2], np.arange(len(v.xy))
        d = _unit(q[np.minimum(i + 6, v.ends[1])] - q[np.maximum(i - 6, v.ends[0])])
        flat.append((q, d, np.linalg.norm(q, axis=1) < NEAR))
        for i in np.split(i, np.flatnonzero(np.diff(v.piece)) + 1):
            c = cv2.approxPolyDP((q[i] * 1000).astype(np.float32), 1.5, False)[:, 0] / 1000
            long += [(v.arm, -np.linalg.norm(b - a), *a, *b) for a, b in zip(c[:-1], c[1:])]
    for arm, l, *a in sorted(x for x in long if x[1] < -SEAM):              # the fixed cameras' first, the longest first
        m, t = np.array(a[:2]), (np.array(a[2:]) - a[:2]) / -l
        on = [(np.abs((q - m) @ [-t[1], t[0]]) < (0.008 if v.arm else 0.004)) & (np.abs(d @ t) > np.cos(np.radians(2))) & ok
              for v, (q, d, ok) in zip(views, flat)]
        seen = [k for k, o in enumerate(on) if o.any() and np.ptp(flat[k][0][o] @ t) > SEAM * 0.8]
        P = np.c_[m + np.linspace(0, -l, 60)[:, None] * t, np.zeros(60)]
        if len(seen) < 2 + arm:
            continue
        for v, o in zip(views, on):                                         # in every picture, also where little of it shows
            v.seam = v.seam | o
        if any(_beside(o[0], P, 0.99, 0.006).any() for o in out):           # the same once more
            continue
        q = np.concatenate([flat[k][0][on[k]] for k in seen])
        m, t = q.mean(0), np.linalg.svd(q - q.mean(0), full_matrices=False)[2][0]
        P = m + np.linspace(*np.percentile((q - m) @ t, [2, 98]), 150)[:, None] * t
        out.append((np.c_[P, np.zeros(150)], np.full((150, 4), np.nan), np.zeros(150)))
    return out


def _even(*c):
    """A curve (P, look, width) sampled every STEP."""
    s = _length(c[0])
    t = np.linspace(0, s[-1], max(2, int(np.ceil(s[-1] / STEP)) + 1))
    return tuple(np.stack([np.interp(t, s, x) for x in v.reshape(len(v), -1).T], 1) for v in c)


def join(*curves, k=2, wide=0.0025):
    """Curves that run beside one of an earlier list, or a longer one, are that wire once more; ends that point at each other
    over a short gap are one wire. Of a hanging wire (k 3) a short rest counts too: it can be the middle that joins two ends."""
    out = []
    for c in (_even(*c) for some in curves for c in sorted(some, key=lambda c: -_length(c[0])[-1])):
        new = ~np.any([_beside(c[0], o[0], 0.7, 0.007, k) for o in out] + [np.zeros(len(c[0]), bool)], 0)
        out += [tuple(v[a:b] for v in c) for a, b in runs(new, 2) if b - a > (2 if k == 3 else 4)]
    end = lambda P, look, w: np.r_[P[-1], _unit(P[-1] - P[-7:][0]), np.median(look[-8:, :3], 0), np.median(w[-8:])]
    while len(out) > 1:
        both = [tuple(v[::k] for v in c) for c in out for k in (-1, 1)]
        E, own = np.array([end(*c) for c in both]), np.arange(len(both)) // 2      # an end: place, direction, colour, width
        g = E[None, :, :3] - E[:, None, :3]                                 # from end a to end b
        l, turn, ahead = np.linalg.norm(g, axis=2), E[:, 3:6] @ E[:, 3:6].T, np.einsum("ak,abk->ab", E[:, 3:6], g)
        ok = (own[:, None] < own) & (l <= GAP) & (turn <= -0.75) & (np.abs(E[:, 9:] - E[:, 9]) <= wide)
        ok &= np.linalg.norm(E[None, :, 6:9] - E[:, None, 6:9], axis=2) <= COLOUR
        ok &= (l <= 0.006) | (np.minimum(ahead, ahead.T) >= 0.8 * l)
        if wide > 0.0025:                                                   # where several could go on, none is known to
            n = (ok | ok.T).sum(1)
            ok &= (n[:, None] == 1) & (n == 1)
        if not ok.any():
            break
        a, b = np.unravel_index(np.where(ok, l + 0.02 * (1 + turn), 9.0).argmin(), l.shape)
        new = _even(*(np.concatenate([x, y[::-1]]) for x, y in zip(both[a], both[b])))
        out = [c for k, c in enumerate(out) if k not in (a // 2, b // 2)] + [new]
    return out


def _turn(p, c):
    """The small motion p (3 m, 3 rad) about the point c."""
    M = np.eye(4)
    M[:3, :3] = cv2.Rodrigues(p[3:])[0]
    M[:3, 3] = c - M[:3, :3] @ c + p[:3]
    return M


class Fit:
    """All curves (cubic B-splines) and the arm frames' poses in one least-squares fit, distances across the lines only."""

    def __init__(self, curves, views, seams=(), depth=()):
        self.depth = depth
        self.views, self.arm, self.n = views, [v for v in views if v.arm], len(seams)   # the first n curves lie on the table
        W, I, C, look, bend, diff, N = [], [], [], [], [], [], 0
        for P, l, w in list(seams) + list(curves):
            L = _length(P)
            m = max(1, int(round(L[-1] / KNOT)))
            t = np.r_[[0.0] * 3, np.linspace(0, L[-1], m + 1), [L[-1]] * 3]
            at = lambda x: BSpline.design_matrix(np.clip(x, 0, L[-1] * (1 - 1e-9)), t, 3)
            A, D = at(L).toarray(), np.diff(np.eye(m + 3), 2, axis=0)
            B = at(np.linspace(0, L[-1], max(4, int(L[-1] / STEP) + 1)))
            I.append(B.indices.reshape(-1, 4) + N)                          # a sample: 4 control points and their weights
            W.append(B.data.reshape(-1, 4))
            C.append(np.linalg.solve(A.T @ A + 0.01 * D.T @ D + 1e-9 * np.eye(m + 3), A.T @ P))
            i = np.linspace(0, len(l) - 1, len(W[-1])).round().astype(int)
            look.append(gaussian_filter1d(l, 4.0, axis=0, mode="nearest")[i] if depth else np.tile(np.median(l, 0), (len(i), 1)))
            bend.append(np.kron(D.T @ D, np.diag([1 / 0.006 ** 2, 1 / 0.006 ** 2, 1 / 0.004 ** 2])))
            diff.append(np.diff(np.eye(m + 3), axis=0))
            N += m + 3
        self.rad = np.array([np.median(w) / 2 for _, _, w in list(seams) + list(curves)])
        self.I, self.W, self.c, self.look = map(np.concatenate, (I, W, C, look))
        self.bend, self.D1, self.cuts = block_diag(*bend), block_diag(*diff), np.cumsum([len(w) for w in W])[:-1]
        self.own, self.of = (np.repeat(np.arange(len(W)), [len(x) for x in y]) for y in (W, C))
        self.rest = np.linalg.norm(self.D1 @ self.c, axis=1)
        self.lay(self.own < self.n)
        # in the arm frames: one motion of all and one of each, both about the table under the camera
        self.p, self.p0, self.sure = np.zeros((len(self.arm) + 1, 6)), 0.0, np.ones(len(self.arm) + 1)
        self.piv = np.array([[0.2, 0, 0]] + [[*v.C[:2], 0] for v in self.arm])

    def lay(self, low):
        """Puts the curves on the table where these of their samples are to lie there."""
        self.flat = np.bincount(self.I.ravel(), (self.W * (np.asarray(low, float)[:, None] - 0.5)).ravel()) > 0

    def split(self, x):
        return np.split(x, self.cuts)

    def all(self):
        """Every sample's place and direction."""
        P = np.einsum("ij,ija->ia", self.W, self.c[self.I])
        return P, np.concatenate([_direction(p) for p in self.split(P)])

    def run(self, rounds, reach):
        """reach: how far off a line may be to pull, m, for the first and the last round."""
        N = 3 * len(self.c)
        n, to = N + self.p.size, lambda i, m: (m * i[:, :, None] + np.arange(m)).reshape(len(i), m * i.shape[1])
        for q in range(rounds):
            far = reach[0] + (reach[1] - reach[0]) * min(1.0, q / max(1, rounds - 2))
            (P, D), self.seen, rows = self.all(), {}, []
            held = np.arange(len(self.rad)) < self.n                        # a fixed camera sees it: these move the arm's poses
            for v in self.views:
                see, d, j, off, mm = v.ask(P, D, self.look)
                k = np.flatnonzero(see & (d < far))
                self.seen[v.name] = len(k)
                X, r = P[k] @ v.T[:3, :3].T + v.T[:3, 3], off[k] * mm[k] / SIGMA
                w = np.sqrt((1.0 if v.arm else 4.0) / (1 + (r / 2.0) ** 2))
                if self.depth:                                              # a line beside it that its camera has no depth for
                    w = np.where(np.isfinite(self.depth[self.views.index(v)].off(P[k], self.rad[self.own[k]])), w, UNSURE * w)
                nu = v.t[j[k]][:, ::-1] * [-1, 1] * v.K[[0, 1], [0, 1]] / X[:, 2:]
                g = np.c_[nu, -(nu * X[:, :2]).sum(1) / X[:, 2]] @ v.T[:3, :3] * (mm[k] / SIGMA * w)[:, None]
                b = np.array([0, self.arm.index(v) + 1 if v.arm else 0])
                Q = np.concatenate([-np.c_[g, np.cross(P[k] - self.piv[x], g)] for x in b], 1) * v.arm
                rows.append((k, r * w, np.c_[to(self.I[k], 3), N + to(np.tile(b, (len(k), 1)), 6)],
                             np.c_[(self.W[k][:, :, None] * g[:, None]).reshape(-1, 12), Q]))
                if not v.arm:
                    held |= np.bincount(self.own[k], minlength=len(held)) > 5
            for v in self.depth:                                            # the measured surface, along that camera's rays
                e = v.off(P, self.rad[self.own])
                k = np.flatnonzero(np.isfinite(e))
                w = 1 / DEEP / np.sqrt(1 + (e[k] / DEEP / 4) ** 2)
                rows.append((k, e[k] * w, np.c_[to(self.I[k], 3), N + np.tile(np.arange(6), (len(k), 2))], np.c_[
                    (self.W[k][:, :, None] * (v.T[2, :3] * w[:, None])[:, None]).reshape(-1, 12), np.zeros((len(k), 12))]))
            k, r, i, J = (np.concatenate(x) for x in zip(*rows))
            J[:, 12:] *= (held[self.own[k]] | (not held[self.n:].any()))[:, None]
            A = np.bincount((i[:, :, None] * n + i[:, None]).ravel(), (J[:, :, None] * J[:, None]).ravel(), n * n).reshape(n, n)
            y = -np.bincount(i.ravel(), (J * r[:, None]).ravel(), n)
            t = self.D1 @ self.c                                            # no wire folds up or stretches unseen
            l = np.maximum(np.linalg.norm(t, axis=1), 1e-6)
            G = (self.D1[:, :, None] * t[:, None] / l[:, None, None] / 0.002).reshape(-1, N)
            over, z, u = self.c[:, 2] - self.rad[self.of], np.arange(2, N, 3), np.arange(N, n)
            w = np.where(self.flat, 1 / 0.0003 ** 2, np.where(over < 0, 1 / 0.0004 ** 2, 1 / (LIE ** 2 + over ** 2)))
            A[:N, :N] += self.bend + G.T @ G
            y[:N] -= self.bend @ self.c.ravel() + G.T @ ((l - self.rest) / 0.002)
            A[z, z] += w
            y[z] -= w * over
            w = (1 / (POSE * (np.r_[0.4, np.ones(len(self.arm))] * self.sure)[:, None]) ** 2).ravel()
            A[u, u] += w
            y[u] -= (self.p - self.p0).ravel() * w
            self.A = A.copy()                                               # how sure: here the arm's poses are unsure too
            self.A[u, u] += np.tile(1 / (POSE * 0.3) ** 2, len(self.p)) - w
            A[range(N), range(N)] += 1 / 0.003 ** 2                         # along the wire nothing holds a control point
            dx = np.linalg.solve(A, y).reshape(-1, 3)
            self.c = self.c + np.clip(dx[:len(self.c)], -0.02, 0.02)
            self.p = np.clip(self.p + dx[len(self.c):].reshape(-1, 6), -3 * POSE, 3 * POSE)
            for f, v in enumerate(self.arm, 1):
                v.T = v.T0 @ np.linalg.inv(_turn(self.p[0], self.piv[0]) @ _turn(self.p[f], self.piv[f]))

    def sd(self):
        """Of every sample, m: (its height, its place across the wire). Neighbours do not count as independent; the fixed
        cameras' own error is in it."""
        n, D, i = self.c.size, self.all()[1], (3 * self.I[:, :, None] + np.arange(3))
        V = np.linalg.inv(self.A + np.diag(np.r_[np.full(n, 1 / 0.02 ** 2), np.zeros(self.p.size)]))
        v = np.einsum("ip,ipaqb,iq->iab", self.W, V[i[:, :, :, None, None], i[:, None, None]], self.W, optimize=True)
        across = np.einsum("iaa->i", v) - np.einsum("ia,iab,ib->i", D, v, D)
        return np.sqrt(6 * np.maximum(np.c_[v[:, 2, 2], across], 0) + 0.0005 ** 2)


def _judge(fit):
    """What the pictures say: of every sample if enough of them show it and from two directions, of every curve its radius
    and colour."""
    (P, D), seen, out = fit.all(), [], []
    for v in fit.views:
        s, d, j, _, mm = v.ask(P, D, fit.look)
        h = s & (d < 0.003)
        seen.append((h, s, _unit(v.C - P), np.where(h[:, None], np.c_[v.full[j] * mm, v.look[j, :3]], np.nan), v.page[j] & h))
    hit, see, ray, x, page = map(np.array, zip(*seen))
    deep = np.any([h & (np.abs(v.off(P, fit.rad[fit.own])) < 0.008) for v, h in zip(fit.depth, hit)] + [hit[0] & False], 0)
    arm = np.array([v.arm for v in fit.views])
    na = hit[arm].sum(0)
    ok = (hit[~arm].sum(0) > 0) & (hit.sum(0) > 1) | (na > 2) & (na > 0.3 * see[arm].sum(0))
    two = np.any((np.einsum("aik,bik->abi", ray, ray) < np.cos(np.radians(12))) & hit[:, None] & hit[None], (0, 1))
    # two pictures only, and further up or down one's rays the other has a line as well: which belongs to which nobody knows
    pair, n, more = hit.sum(0) == 2, len(HS), np.zeros(len(P), bool)
    for v, h in ((v, h) for v, h in zip(fit.views, hit) if not v.arm):
        for u, g in ((u, g) for u, g in zip(fit.views, hit) if not u.arm and u is not v):
            k = np.flatnonzero(pair & h & g)
            up = HS - P[k, 2:]
            X = P[k, None] + (P[k] - v.C)[:, None] * (up / (P[k, 2:] - v.C[2]))[:, :, None]
            s, d, j, *_ = u.ask(X.reshape(-1, 3), np.repeat(D[k], n, 0), np.repeat(fit.look[k], n, 0))
            other = u.piece[j].reshape(-1, n) != u.piece[u.ask(P[k])[2]][:, None]
            more[k] |= ((s & (d < 0.003)).reshape(-1, n) & (np.abs(up) > 0.008) & other).any(1)
    ok, two = ok | deep, two | deep                                         # its own depth is as good as a second picture
    for i in fit.split(np.arange(len(P))):
        two[i] &= deep[i] | (np.convolve(np.pad(more[i], 10, mode="edge"), np.ones(21) / 21, "valid") < 0.5)
        h = hit[:, i]
        new = dict(ok=ok[i], two=two[i], hit=h, see=see[:, i], r=0.0005, colour=np.zeros(3),
                   page=page[:, i].sum(0) > 0.5 * np.maximum(h.sum(0), 1))
        if h.any():
            y = np.nanmedian(x[:, i].reshape(-1, 4), 0)
            new.update(r=float(y[0]) / 2, colour=y[1:])
        out.append(new)
    return out


def _no_wire(w, W, seam=()):
    """Why the curve w (P, r, page, share: of the arm's pictures that look there, those that show it) is no wire of W, or
    None."""
    P, r = w["P"], w["r"]
    L, top = _length(P)[-1], np.percentile(P[:, 2], 90) - r
    if 2 * r < THINNEST:
        return "thin"
    if L > 1.25 * STEP * len(P):                                            # longer than its lines: two wires taken for one
        return "stretched"
    if P[:, 2].min() > r + 0.01:                                            # in the air all along: nothing holds it
        return "afloat"
    page = w["page"].mean() > 0.7
    if page and top < 0.01:
        return "print"
    if L < 2 * SHORTEST:
        return "short"
    if w["share"] < (0.6 if page else 0.4):                                 # by chance; among print that takes less
        return "seldom"
    if P[:, 2].max() < r + 0.015 and any(_beside(P, f[0]).mean() > 0.8 for f in seam):
        return "seam"
    return "shadow" if _shadow(w, W) else None


def _shadow(w, W):
    """Is the curve w the shadow of a standing curve of W, for one direction of light: nearly all of w, or all that the
    standing part throws (a shadow joined to the wire's own lying ends)?"""
    P, U = w["P"], np.stack(np.meshgrid(*[np.arange(-2.0, 2.01, 0.1)] * 2), -1).reshape(-1, 2)
    U, a = U[np.linalg.norm(U, axis=1) > 0.15], P[np.linspace(0, len(P) - 1, min(60, len(P))).astype(int), :2]
    for o in W if np.percentile(P[:, 2], 90) <= w["r"] + 0.004 else ():
        up = np.maximum(o["P"][:, 2] - o["r"], 0)
        if o is w or up.max() < 0.006:
            continue
        k = np.linspace(0, len(up) - 1, min(80, len(up))).astype(int)
        d = np.linalg.norm(a[:, None] - (o["P"][k, :2] + up[k, None] * U[:, None])[:, None], axis=3) < 0.004
        if max(d.any(2).mean(1).max(), d.any(1)[:, up[k] > 0.006].mean(1).max()) >= 0.8:     # (light, w's, o's points)
            return True
    return False


def _table(n, d):
    """The table's axes: base = M q."""
    ex, M = _unit(np.cross([0, 1, 0], n)), np.eye(4)
    M[:3, :3], M[:3, 3] = np.stack([ex, np.cross(n, ex), n], 1), -d * n
    return M


def _plain(w, i, M):
    """The curve w as solve gives it back."""
    return dict(id=i, P=np.round(w["P"] @ M[:3, :3].T + M[:3, 3], 5).tolist(), r=round(w["r"], 5), cls=w["cls"].tolist(),
                views=w["views"], sd=np.round(w["sd"] * 1000, 1).tolist(), colour=np.round(w["colour"]).astype(int).tolist())


def _solve(state, lines, log=None):
    """state: the build's state in front of the fit (plate and keys, both with img; plane, masks, V). lines: {view: [{"xy", "w",
    "full", "c", "rgb"}]}. -> {"wires": [{"id", "P", "r", "cls" (0 measured, 1 a bridged gap, 2 assumed), "sd", "colour",
    "views"}], base frame, m (sd: mm),
    "poses": {arm frame: T_cam_base as the fit moved it, where enough of its lines say so}}."""
    say, get, none = log or (lambda *a: None), lambda k, no: no if state.get(k) is None else state[k], dict(wires=[], poses={})
    n, d = np.asarray(state["plane"][0], float), float(state["plane"][1])
    M = _table(n, d)
    plate = [(c + " plate", p) for c, p in sorted(state["plate"].items())]
    keys = [k for k in get("keys", []) if k.get("pose_ok") is not False] or get("keys", [])
    views = [View(name, p, lines.get(name, []), get("masks", {}).get(name, {}), M, "still" in p)
             for name, p in plate + [(k["name"], k) for k in keys]]
    views, lying, fit = [v for v in views if len(v.xy)], [], None
    V = (np.asarray(get("V", np.zeros((0, 3))), float).reshape(-1, 3) - M[:3, 3]) @ M[:3, :3]
    V = V[np.abs(V[:, 2]) < 0.01, :2].astype(np.float32)                    # the table as the scan has it, and 1 cm beside it
    inside = lambda P: np.array([len(V) < 3 or cv2.pointPolygonTest(hull, p, True) > -0.01 for p in P[:, :2].tolist()], bool)
    hull = cv2.convexHull(V) if len(V) else V
    many = lambda *curves: sum(_length(c[0])[-1] / KNOT + 3 for some in curves for c in some) > MOST
    if sum(len(v.xy) for v in views) > POINTS:
        say("too many lines: a pattern, no wires")
        return none
    if all(p.get("img") is not None for _, p in plate):                     # lying: what the arm's pictures share on the table
        depth = {c + " plate": (np.asarray(K), T @ M, z) for c, (K, T, z) in get("median", {}).items()}
        views, lying = wirelay.settle(views, {c: p["img"] for c, p in plate}, depth, say)
    fixed, arm = [v for v in views if not v.arm], [v for v in views if v.arm]
    if len(views) < 2:
        return none
    flat = seams(views)
    for S, _, _ in flat:
        lying = [tuple(v[a:b] for v in c) for c in lying for a, b in runs(~_beside(c[0], S, 0.95)) if b - a > 4]

    def begin(curves, p):
        fit = Fit(curves, views, flat)
        P, fit.p = fit.all()[0], fit.p + p
        low = np.any([_beside(P, c[0]) for c in lying] + [fit.own < fit.n], 0)
        fit.lay(low)
        return fit, low
    p = 0.0
    for cap, rounds, reach in ((0.008, 6, (0.010, 0.004)), (0.005, 5, (0.006, 0.003))):     # the arm's poses
        curves = [c for v in fixed for c in heights(v, views, cap)]
        if many(flat, lying, curves):
            say("too many curves: a pattern, no wires")
            return none
        curves = join(lying, curves)
        if (curves or flat) and arm:
            fit = begin(curves, p)[0]
            fit.run(rounds, reach)
            p = fit.p
            say("pose", cap, len(curves), np.round(p[0, :3] * 1000, 1), np.round(np.degrees(p[0, 3:]), 2))
    left, pose = list(arm), fit
    for _ in range(ARMREF):                                                 # what no fixed camera shows: from the arm frame
        best = (SHORTEST, None, None)                                       # that shows most of it
        for v in left:
            todo, z = ~v.seam, v.project(v.rays(v.xy)[0])[1]
            if curves:
                uv, z = v.project(np.concatenate([c[0] for c in curves]))
                d, k = cKDTree(uv).query(v.xy)
                todo &= d * z[k] / v.K[0, 0] > 0.005
            m = np.bincount(v.piece[todo], minlength=v.piece.max() + 1) * np.median(z) / v.K[0, 0] * 2
            best = max(best, (m[m > 0.02].sum(), v, todo), key=lambda x: x[0])
        if best[1] is None:
            break
        left.remove(best[1])
        more = heights(best[1], views, cap, best[2])
        if many(flat, curves, more):
            break
        curves = join(curves, more)
    if not curves:
        return none
    for rounds in (4, 6):                                                   # twice: once fitted, more ends meet
        fit, low = begin(curves, p)
        if pose:                                                            # the poses found stay from here on
            fit.p0, fit.sure = p, np.where(np.r_[99, [pose.seen[v.name] for v in arm]] > 30, SURE, 1.0)
        fit.run(rounds, (0.005, 0.003))
        if rounds == 4:
            now = list(zip(fit.split(fit.all()[0]), fit.split(fit.look), fit.rad))[fit.n:]
            curves = join([(P, l, 0 * P[:, 0] + 2 * r) for P, l, r in now])
    J, s1, lay = _judge(fit), fit.split(fit.sd()), fit.split(low.copy())
    for i, (j, s, P) in list(enumerate(zip(J, s1, fit.split(fit.all()[0]))))[fit.n:]:   # no height to be had: on the table
        known = j["two"] & (s[:, 0] < 0.003)                                # an unsure height: as the sure parts of the wire
        lay[i] = lay[i] | ~j["two"] | ~known & (np.median(P[known if known.any() else slice(None), 2]) < HIGH)
        fit.rad[i] = j["r"]
    fit.lay(np.concatenate(lay))
    fit.run(4, (0.004, 0.003))
    W, out, back = [], [], np.linalg.inv(M)
    now = zip(fit.split(fit.all()[0]), _judge(fit), s1, fit.split(fit.sd()), lay, fit.split(low))
    for P, j, s1, s, lay, on in list(now)[fit.n:]:
        lay = lay | ~j["two"]
        ok = j["ok"] & inside(P) & (lay | (np.minimum(s1, s)[:, 0] < 0.003))    # up in the air, nobody knows how high
        P[:, 2] = np.maximum(P[:, 2], j["r"])
        cls = np.where(~ok, 1, np.where(lay & ~(on & j["two"]) | (s[:, 1] > 0.003), 2, 0))
        i, k = np.arange(len(P)), int(0.012 / STEP)
        turn = ((P - P[np.maximum(i - k, 0)]) * (P[np.minimum(i + k, i[-1])] - P)).sum(1) < 0
        whole = [m for m in np.split(i, np.flatnonzero(turn)) if len(m)]    # no wire turns back on itself: cut there
        for a, b in [(m[0] + a, m[0] + b) for m in whole for a, b in runs(ok[m], int(GAP / STEP))]:
            hit, k = j["hit"][:, a:b].mean(1) > 0.2, a + np.flatnonzero(cls[a:b] == 0)
            if _length(P[a:b])[-1] < SHORTEST or (cls[a:b] == 0).sum() * STEP < SHORTEST / 2:   # assumed: a measured one's rest
                continue
            shown, looked = (j[x][len(fixed):, k].sum(0) for x in ("hit", "see"))
            W.append(dict(j, P=P[a:b], share=shown.sum() / looked.sum() if looked.any() else 1.0, cls=cls[a:b],
                          page=j["page"][a:b], sd=np.where(cls == 2, s1[:, 1], s[:, 1])[a:b],
                          views=[v.name for v, h in zip(views, hit) if h]))
    for w in W:
        why = _no_wire(w, W, flat)
        say(why, "len", round(_length(w["P"])[-1] * 1000), "d", round(2000 * w["r"], 1), "h",
            np.round(np.percentile(w["P"][:, 2], [0, 50, 100]) * 1000, 1), "cls", np.bincount(w["cls"], minlength=3),
            "at", np.round(w["P"][[0, -1], :2], 2).tolist(), len(w["views"]))
        if why is None:
            out.append(_plain(w, len(out), M))
    return dict(wires=out, poses={v.name: (v.T @ back).round(7).tolist() for v in arm if fit.seen[v.name] > 30})


def solve(state, lines, log=None):
    """_solve's answer for what lies on the table or stands in several pictures, and the wires that hang beside it. Where these
    fail the others stay, and "failed" says why."""
    say, out = log or (lambda *a: None), _solve(state, lines, log)
    try:
        _add_hanging(out, state, lines, say)
    except Exception as ex:
        say(traceback.format_exc())
        out["failed"] = f"{type(ex).__name__}: {ex}; the scan has none that hang in the air"
    return out


def _add_hanging(out, state, lines, say):
    n, d = np.asarray(state["plane"][0], float), float(state["plane"][1])
    M, V = _table(n, d), np.asarray(state.get("V", np.zeros((0, 3))), float).reshape(-1, 3)
    if not state.get("median") or not len(V):
        return
    inside = lambda P, lo=V.min(0)[:2], hi=V.max(0)[:2]: ((lambda B: (B > lo) & (B < hi))(P @ M[:2, :3].T + M[:2, 3])).all(1)
    views = [View(c + " plate", p, lines.get(c + " plate", []), (state.get("masks") or {}).get(c + " plate", {}), M, False, True)
             for c, p in sorted(state["plate"].items())]
    none = lambda p: (p["K"], p["T"], np.zeros((1, 1)))                     # a camera that gave a picture and no depth
    depth = [Depth(K, T @ M, z) for K, T, z in (state["median"].get(c) or none(p) for c, p in sorted(state["plate"].items()))]
    both = sorted(zip(views, depth), key=lambda b: not len(b[0].xy))        # those without a line last
    there = [(np.array(w["P"]) - M[:3, 3]) @ M[:3, :3] for w in out["wires"]]
    for w in hanging(*map(list, zip(*both)), inside, say):                  # a standing wire is found twice: once is enough
        new = ~np.any([_beside(w["P"], P, 0.7, 0.007, 3) for P in there] + [np.zeros(len(w["P"]), bool)], 0)
        for a, b in runs(new, 2):
            if _length(w["P"][a:b])[-1] >= SHORTEST:
                out["wires"].append(_plain(dict(w, **{k: w[k][a:b] for k in ("P", "cls", "sd")}), len(out["wires"]), M))


def tube(P, r, sides=10):
    """A closed tube round the centre line P: (vertices, triangles seen anticlockwise from outside)."""
    P = np.asarray(P, float)
    P = P[np.r_[True, np.linalg.norm(np.diff(P, axis=0), axis=1) > 1e-7]]
    t = _direction(P)
    U = [np.cross(t[0], np.eye(3)[np.abs(t[0]).argmin()])]
    for k in t:                                                             # carried along without turning about the wire
        U.append(_unit(U[-1] - (U[-1] @ k) * k))
    U, a, e = np.array(U[1:]), np.arange(sides) * 2 * np.pi / sides, np.arange(sides)
    N = np.cos(a)[:, None] * U[:, None] + np.sin(a)[:, None] * np.cross(t, U)[:, None]
    f, m, k = (e + 1) % sides, (len(P) - 1) * sides, len(P) * sides         # k, k + 1: the ends' middles
    F = [np.r_[np.c_[i + e, i + f, i + f + sides], np.c_[i + e, i + f + sides, i + e + sides]] for i in range(0, m, sides)]
    return (np.r_[(P[:, None] + r * N).reshape(-1, 3), P[:1], P[-1:]],
            np.concatenate(F + [np.c_[0 * e + k, f, e], np.c_[0 * e + k + 1, m + e, m + f]]))
