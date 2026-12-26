"""Wires as round tubes: lines found in the colour pictures (wirelines.py) -> 3D centre lines with a radius.

No depth camera sees a black 5 mm cable, so path, height and thickness come from the lines alone. Where a line stands in one
picture, each of its points can lie anywhere on its ray; the height at which the other pictures have a line too is the wire's.
One fit then moves every curve and the arm camera's poses (a few mm wrong) until each picture's lines run through the drawn
curves; the fixed cameras stay where they are. A wire seen from two directions is measured, seen from one only it is laid on
the table (assumed), and what a single picture shows is no wire. Seams, shadows and printed lines are fitted too, since they
hold the arm's pictures in place, and then left out. All in the table's own frame: x, y on it, z the height over it, metres.
No random numbers, no clock."""
import cv2
import numpy as np
from scipy.interpolate import BSpline
from scipy.sparse import block_diag, csr_matrix, hstack
from scipy.spatial import cKDTree

from . import wirelay
from .wirelay import runs

HS = np.r_[np.arange(0.001, 0.02, 0.001), np.arange(0.02, 0.06, 0.002), np.arange(0.06, 0.15, 0.003)]    # heights looked at
STEP, KNOT = 0.003, 0.0175      # a curve's samples and its control points, along it
SIGMA = 0.0007                  # how well a line's place is known
GAP, SHORTEST = 0.03, 0.04      # a bridged gap, the shortest wire
NEAR = 0.8                      # what is looked at lies no further from the robot's base
SEAM = 0.2                      # what is straight for so long is none
THINNEST, THICKEST = 0.0021, 0.016  # diameters: print and pen lines are thinner
BLUR = 1.5                      # px: a picture's own blur, as a width, is in every line's width
APART = np.cos(np.radians(12))  # two directions
SEARCH = 14                     # arm frames asked for a height
ARMREF, SURE = 8, 0.15          # arm frames that give lines of their own; what a pose may still move then
PAGE = 60.0                     # grey levels a page or tape on the table differs from it
COLOUR, ALIKE = 70.0, 1.8       # two lines of one wire differ by less: RGB, their contrasts' ratio
HIGH = 0.025                    # a wire of unsure height is laid on the table if the rest of it is lower, else left out
LIE = 0.002                     # a wire lies on the table unless its lines say no
POSE = np.array([0.005] * 3 + [np.radians(0.5)] * 3)    # how far off an arm frame's pose is; what all share: 0.4 of it
LIMIT = np.array([0.015] * 3 + [np.radians(1.5)] * 3)   # no arm pose is further off
UNSURE = 0.3                    # and still is when the fit is done


def _pixel(K, T, X):
    """Points X in the picture of a camera: (pixels, depth)."""
    q = X @ T[:3, :3].T + T[:3, 3]
    z = np.maximum(q[:, 2], 1e-3)
    return q[:, :2] / z[:, None] * K[[0, 1], [0, 1]] + K[:2, 2], z


def _unit(t):
    return t / np.maximum(np.linalg.norm(t, axis=1, keepdims=True), 1e-9)


class View:
    """One picture: its lines' points, and for every pixel the nearest of them."""

    def __init__(self, name, p, lines, things, to_table, arm):
        self.name, self.arm, self.K = name, arm, np.asarray(p["K"], float)
        self.T0 = self.T = np.asarray(p["T"], float) @ to_table
        grown = lambda m, n: cv2.dilate((np.asarray(m) > 0).astype(np.uint8), np.ones((n, n), np.uint8)) > 0
        self.free = np.asarray(p["valid"]) > 0
        self.h, self.w = self.free.shape
        thing = np.any([np.asarray(m["mask"]) > 0 for m in things.values()] + [~self.free & False], 0)
        self.free = self.free & ~thing & (~grown(p["still"], 5) if arm else True)
        n = [len(l["xy"]) for l in lines]
        xy, wd, c, rgb = (np.concatenate([np.asarray(l[k], float).reshape((-1,) + s) for l in lines] + [np.zeros((0,) + s)])
                          for k, s in (("xy", (2,)), ("w", ()), ("c", ()), ("rgb", (3,))))
        q, g = self.rays(xy)
        i = np.clip(np.round(xy).astype(int), 0, [self.w - 1, self.h - 1])  # not an object's own edge or pattern:
        ok, of = ~grown(thing, 7)[i[:, 1], i[:, 0]], np.repeat(np.arange(len(n)), n)
        near = (g[:, 2] > 0) & (np.linalg.norm(q[:, :2], axis=1) < NEAR)
        wide = np.split(wd * np.linalg.norm(q - self.C, axis=1) / self.K[0, 0], np.cumsum(n)[:-1])
        k = np.bincount(of, ok, len(n))
        good = (k >= 5) & (k >= 0.4 * np.array(n)) & (np.bincount(of, near, len(n)) > 0.2 * np.array(n))
        k = ok & (good & [np.median(x) < THICKEST if len(x) else False for x in wide])[of]
        self.xy, self.c, wd = xy[k], c[k], wd[k]
        self.look = np.c_[rgb[k], self.c]                                   # colour, and contrast to what is beside it
        self.wd = np.sqrt(np.maximum(wd ** 2 - BLUR ** 2, (wd / 2) ** 2))
        self.piece = of = np.unique(of[k], return_inverse=True)[1]
        k = np.arange(len(of))
        self.t = _unit(self.xy[np.minimum(k + 3, np.searchsorted(of, of, "right") - 1)]
                       - self.xy[np.maximum(k - 3, np.searchsorted(of, of))])
        self.seam = np.zeros(len(of), bool)
        self.page = np.zeros(len(of), bool)                                 # beside it: much lighter or darker than the table
        if p.get("img") is not None and len(of):
            i = 10 * np.argwhere(self.free[::10, ::10])
            q, g = self.rays(i[:, ::-1].astype(float))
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

    @property
    def C(self):
        return -self.T[:3, :3].T @ self.T[:3, 3]

    def project(self, X):
        return _pixel(self.K, self.T, X)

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
        mm = z / self.K[0, 0]
        j = self.near[i[:, 1] // 2, i[:, 0] // 2]
        e, t = uv - self.xy[j], self.t[j]
        off, along = e[:, 1] * t[:, 0] - e[:, 0] * t[:, 1], np.abs((e * t).sum(1))
        far = np.zeros(len(X), bool)
        if D is not None:
            q = self.project(X + D * 0.002)[0] - uv
            l = np.linalg.norm(q, axis=1)
            far = (np.abs(q[:, 0] * t[:, 1] - q[:, 1] * t[:, 0]) > 0.5 * l) & (l * mm > 0.0007)
        if look is not None:
            a = self.look[j]
            ratio = look[:, 3] / np.where(np.abs(a[:, 3]) < 1, 1, a[:, 3])
            far |= (np.linalg.norm(a[:, :3] - look[:, :3], axis=1) > COLOUR) | (ratio < 1 / ALIKE) | (ratio > ALIKE)
        return see, np.where(far, 1.0, np.where(along < 4, np.abs(off), np.hypot(off, along)) * mm), j, off, mm


def _length(P):
    return np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]


def _direction(P):
    k = np.arange(len(P))
    return _unit(P[np.minimum(k + 1, len(P) - 1)] - P[np.maximum(k - 1, 0)])


def _outline(V):
    """A test for points: over the table as the scan has it, inside the outline of its vertices V or 1 cm beside it."""
    q = V[np.abs(V[:, 2]) < 0.01, :2].astype(np.float32)
    if len(q) < 3:
        return lambda P: np.ones(len(P), bool)
    c = cv2.convexHull(q)
    return lambda P: np.array([cv2.pointPolygonTest(c, (float(x), float(y)), True) > -0.01 for x, y in P[:, :2]], bool)


def _beside(P, Q, parallel=0.7):
    """Which points of the curve P run beside the curve Q, at nearly its height."""
    d, j = cKDTree(Q[:, :2]).query(P[:, :2])
    along = np.abs((_direction(P)[:, :2] * _direction(Q)[j][:, :2]).sum(1)) > parallel
    return (d < 0.0045) & (np.abs(P[:, 2] - Q[j][:, 2]) < 0.015) & along


def _unfold(P):
    """[start, end) of the pieces of P between turns by more than a right angle within 15 mm: no wire does that."""
    D = _direction(P)
    cut = [0] + [(a + b) // 2 + 2 for a, b in runs((D[5:] * D[:-5]).sum(1) < 0)] + [len(P)]
    return list(zip(cut[:-1], cut[1:]))


def heights(ref, views, cap, inside, todo=True):
    """The lines of one picture as pieces of 3D curves: for each point the height where the other pictures have a line too,
    smooth along the line, low where nothing decides. Only what another fixed camera or several arm frames confirm is
    returned: [(P, look, width m)]."""
    q, g = ref.rays(ref.xy)
    use = (g[:, 2] > 0) & ~ref.seam & np.any([inside(q + g * h) for h in (0, HS[-1] / 2, HS[-1])], 0) & todo
    pts = []                                                                # [indices of the line's points], about 3 mm apart
    for i in np.split(np.arange(len(q)), np.flatnonzero(np.diff(ref.piece)) + 1):
        for a, b in runs(use[i], 4):
            s = _length(q[i[a:b], :2])
            if s[-1] > 0.012:
                pts.append(i[a:b][np.unique(np.searchsorted(s, np.arange(0, s[-1], STEP)))])
    if not pts:
        return []
    ix, D = np.concatenate(pts), np.concatenate([_direction(q[p] * [1, 1, 0]) for p in pts])
    q, g, look, n = q[ix], g[ix], ref.look[ix], len(HS)
    X = (q[:, None] + g[:, None] * HS[None, :, None]).reshape(-1, 3)
    others = [[v for v in views if v.arm == arm and v is not ref] for arm in (False, True)]
    others[1] = sorted(others[1], key=lambda v: -v.ask(q + g * 0.005)[0].sum())[:SEARCH]        # those that show most of it
    ask = lambda v: v.ask(X, np.repeat(D, n, 0), np.repeat(look, n, 0))[:2]
    cost = 1.5 * np.tile(np.minimum(HS, 0.1), len(ix))
    for see, d in map(ask, others[0]):
        cost += np.where(see, np.minimum(d / cap, 1.0), 0.8)
    if others[1]:
        see, d = (np.array(a) for a in zip(*map(ask, others[1])))
        d = np.sort(np.where(see, np.minimum(d / cap, 1.0), 2.0), 0)
        k = np.ceil(0.7 * see.sum(0)).astype(int)                           # the best 70 % of those that look there
        m = np.cumsum(d, 0)[np.maximum(k - 1, 0), np.arange(len(X))] / np.maximum(k, 1)
        cost += np.where(k > 1, 1.5 * m, 1.2)
    move, best, cost = 20.0 * np.abs(HS[:, None] - HS), [], cost.reshape(-1, n)     # per metre up or down
    for c in np.split(cost, np.cumsum([len(p) for p in pts])[:-1]):
        for k in range(1, len(c)):
            c[k] += (c[k - 1] + move).min(1)
        b = [int(c[-1].argmin())]
        for k in range(len(c) - 2, -1, -1):
            b.append(int((c[k] + move[b[-1]]).argmin()))
        best += b[::-1]
    h = HS[best]
    P = q + g * h[:, None]
    near = [[v.ask(P, None, look)[:2] for v in o] for o in others]
    ok = np.any([see & (d < 0.5 * cap) for see, d in near[0]] + [np.zeros(len(P), bool)], 0)
    if near[1]:
        see, d = (np.array(a) for a in zip(*near[1]))
        hit = (see & (d < 0.6 * cap)).sum(0)
        ok |= (hit >= 2) & (hit >= 0.4 * see.sum(0))
    ok &= inside(P)
    width, out = ref.wd[ix] * ref.project(P)[1] / ref.K[0, 0], []
    for i in np.split(np.arange(len(ix)), np.cumsum([len(p) for p in pts])[:-1]):
        for a, b in runs(ok[i], 3):
            k = i[a:b]
            if len(k) > 3 and _length(P[k, :2])[-1] > 0.012:
                z = np.convolve(np.pad(h[k], 2, mode="edge"), np.ones(5) / 5, "valid")
                out.append((q[k] + g[k] * z[:, None], look[k], width[k]))
    return out


class Line:
    """The straight line through points q on the table."""

    def __init__(self, q):
        self.m = q.mean(0)
        self.t = np.linalg.svd(q - self.m, full_matrices=False)[2][0]

    def along(self, q):
        return (q - self.m) @ self.t

    def off(self, q):
        return np.abs((q - self.m) @ [-self.t[1], self.t[0]]).max()


def seams(views):
    """Lines that run straight for SEAM or more on the table, in the same place in several pictures: a seam, a page's edge. They
    lie on the table, which tells the arm frames' heights. -> [(P, look, width)]; their points are marked in the views."""
    found, out = [], []                                                     # (length, view, its points, places, Line)
    for v in views:
        q, g = v.rays(v.xy)
        ok, q, bits = np.flatnonzero((g[:, 2] > 0) & (np.linalg.norm(q[:, :2], axis=1) < NEAR)), q[:, :2], []
        for i in np.split(ok, np.flatnonzero(np.diff(v.piece[ok])) + 1):
            if len(i) < 5:
                continue
            c = cv2.approxPolyDP((q[i] * 1000).astype(np.float32), 1.0, False)[:, 0] / 1000
            k = np.unique([np.linalg.norm(q[i] - x, axis=1).argmin() for x in c])
            bits += [i[a:b + 1] for a, b in zip(k[:-1], k[1:]) if np.linalg.norm(q[i[b]] - q[i[a]]) > 0.02]
        bits.sort(key=lambda i: -np.linalg.norm(q[i[-1]] - q[i[0]]))
        while bits:
            I, k = bits.pop(0), 0
            l = Line(q[I])
            while k < len(bits):                                            # what lies on the same line is it once more
                i, a, b = np.r_[I, bits[k]], l.along(q[I]), l.along(q[bits[k]])
                gap = max(b.min() - a.max(), a.min() - b.max(), 0)
                k += 1
                if l.off(q[i[len(I):]]) < 0.001 + 0.01 * gap and Line(q[i]).off(q[i]) < 0.0015:
                    bits.pop(k - 1)
                    I, l, k = i, Line(q[i]), 0
            a = np.sort(l.along(q[I]))
            if np.ptp(a) > 0.05 and np.minimum(np.diff(a), 0.01).sum() > 0.7 * np.ptp(a):
                found.append((np.ptp(a), v, I, q[I], l))
    found.sort(key=lambda f: (f[1].arm, -f[0]))
    while found:
        f = found.pop(0)
        l = f[4]
        same = [f] + [o for o in found if l.off(o[3]) < 0.008 and abs(o[4].t @ l.t) > np.cos(np.radians(2))]
        if f[0] < SEAM or len({o[1].name for o in same}) < (3 if f[1].arm else 2):
            continue
        found = [o for o in found if not any(o is x for x in same)]
        a = np.concatenate([l.along(o[3]) for o in same])
        P = l.m + np.linspace(a.min(), a.max(), int(np.ptp(a) / STEP) + 2)[:, None] * l.t
        out.append((np.c_[P, np.zeros(len(P))], np.full((len(P), 4), np.nan), np.zeros(len(P))))
        for o in same:
            o[1].seam[o[2]] = True
    return out


def _even(*c):
    """A curve (P, look, width) sampled every STEP."""
    s = _length(c[0])
    t = np.linspace(0, s[-1], max(2, int(np.ceil(s[-1] / STEP)) + 1))
    return tuple(np.stack([np.interp(t, s, x) for x in v.reshape(len(v), -1).T], 1) for v in c)


def join(*curves):
    """Curves that run beside one of an earlier list, or a longer one, are that wire once more; ends that point at each other
    over a short gap are one wire."""
    out = []
    for c in (_even(*c) for some in curves for c in sorted(some, key=lambda c: -_length(c[0])[-1])):
        keep = ~np.any([_beside(c[0], o[0]) for o in out] + [np.zeros(len(c[0]), bool)], 0)
        out += [tuple(v[a:b] for v in c) for a, b in runs(keep, 2) if (b - a) * STEP > 0.012]

    def end(P, look, w):                                                    # of its last end: place, direction, colour, width
        return np.r_[P[-1], _unit(P[-1:] - P[-7:][:1])[0], np.median(look[-8:, :3], 0), np.median(w[-8:])]
    while len(out) > 1:
        both = [[tuple(v[::-1] for v in c), c] for c in out]
        E, own = np.array([end(*c) for b in both for c in b]), np.arange(2 * len(out)) // 2
        g = E[None, :, :3] - E[:, None, :3]                                 # from end a to end b
        l, turn, ahead = np.linalg.norm(g, axis=2), E[:, 3:6] @ E[:, 3:6].T, np.einsum("ak,abk->ab", E[:, 3:6], g)
        wide = np.where(np.maximum(E[:, 2:3], E[:, 2]) < 0.004, np.minimum(E[:, 9:], E[:, 9]), 0)    # lying: a shadow widens it
        ok = (own[:, None] < own) & (l <= GAP) & (turn <= -0.75) & (np.abs(E[:, 9:] - E[:, 9]) <= np.maximum(0.0025, wide))
        ok &= np.linalg.norm(E[None, :, 6:9] - E[:, None, 6:9], axis=2) <= COLOUR
        ok &= (l <= 0.006) | (np.minimum(ahead, ahead.T) >= 0.8 * l)
        if not ok.any():
            break
        a, b = np.unravel_index(np.where(ok, l + 0.02 * (1 + turn), 9.0).argmin(), l.shape)
        new = _even(*(np.concatenate([x, y[::-1]]) for x, y in zip(both[a // 2][a % 2], both[b // 2][b % 2])))
        out = [c for k, c in enumerate(out) if k not in (a // 2, b // 2)] + [new]
    return [tuple(v[a:b] for v in c) for c in out for a, b in _unfold(c[0]) if b - a > 4]


def _turn(p, c):
    """The small motion p (3 m, 3 rad) about the point c."""
    M = np.eye(4)
    M[:3, :3] = cv2.Rodrigues(np.asarray(p[3:], float))[0]
    M[:3, 3] = c - M[:3, :3] @ c + p[:3]
    return M


class Fit:
    """All curves (cubic B-splines) and the arm frames' poses in one least-squares fit, distances across the lines only."""

    def __init__(self, curves, views, seams=()):
        self.views, self.arm, self.n = views, [v for v in views if v.arm], len(seams)   # the first n curves lie on the table
        B, C, rad, look = [], [], [], []
        for P, l, w in list(seams) + list(curves):
            L = _length(P)
            m = max(1, int(round(L[-1] / KNOT)))
            t = np.r_[[0.0] * 3, np.linspace(0, L[-1], m + 1), [L[-1]] * 3]
            at = lambda x: BSpline.design_matrix(np.clip(x, 0, L[-1] * (1 - 1e-9)), t, 3).toarray()
            A, D2 = at(L), np.diff(np.eye(m + 3), 2, axis=0) * 0.1
            B.append(at(np.linspace(0, L[-1], max(4, int(L[-1] / STEP) + 1))))
            C.append(np.linalg.solve(A.T @ A + D2.T @ D2 + 1e-9 * np.eye(m + 3), A.T @ P))
            rad.append(np.median(w) / 2)
            look.append(np.tile(np.median(l, 0), (len(B[-1]), 1)))
        diff = lambda k: block_diag([np.diff(np.eye(len(c)), k, axis=0) for c in C], "csr")
        self.B, self.c, self.look, self.rad = block_diag(B, "csr"), np.concatenate(C), np.concatenate(look), np.array(rad)
        self.at = np.cumsum([0] + [len(b) for b in B])                      # where each curve's samples begin
        self.own, self.of = (np.repeat(np.arange(len(B)), [len(x) for x in y]) for y in (B, C))
        self.D1, D2 = diff(1), diff(2)
        self.rest = np.linalg.norm(self.D1 @ self.c, axis=1)
        self.bend = block_diag([D2.T @ D2 / s ** 2 for s in (0.006, 0.006, 0.004)], "csr")
        self.lay(self.own < self.n)
        # in the arm frames: one motion of all and one of each, both about the table under the camera
        self.p, self.p0, self.sure = np.zeros((len(self.arm) + 1, 6)), 0.0, np.ones(len(self.arm) + 1)
        self.piv = np.array([[0.2, 0.0, 0.0]] + [[v.C[0], v.C[1], 0] for v in self.arm])

    def lay(self, low):
        """Puts the curves on the table where these of their samples are to lie there."""
        self.flat = self.B.T @ low.astype(float) > 0.5 * np.maximum(np.asarray(self.B.sum(0)).ravel(), 1e-9)

    def split(self, x):
        return np.split(x, self.at[1:-1])

    def points(self):
        return self.split(self.B @ self.c)

    def directions(self):
        return np.concatenate([_direction(p) for p in self.points()])

    def run(self, rounds, reach):
        """reach: how far off a line may be to pull, m, for the first and the last round."""
        N, m = len(self.c), self.p.size
        for q in range(rounds):
            far = reach[0] + (reach[1] - reach[0]) * min(1.0, q / max(1, rounds - 2))
            P, D, self.seen, rows = self.B @ self.c, self.directions(), {}, []
            held = np.arange(len(self.rad)) < self.n                        # a fixed camera sees it: these move the arm's poses
            for v in self.views:
                see, d, j, off, mm = v.ask(P, D, self.look)
                ok = self.seen[v.name] = see & (d < far)
                k = np.flatnonzero(ok)
                X, r = P[k] @ v.T[:3, :3].T + v.T[:3, 3], off[k] * mm[k] / SIGMA
                w = np.sqrt((1.0 if v.arm else 4.0) / (1 + (r / 2.0) ** 2))
                nu = v.t[j[k]][:, ::-1] * [-1, 1] * v.K[[0, 1], [0, 1]] / X[:, 2:]
                g = np.c_[nu, -(nu * X[:, :2]).sum(1) / X[:, 2]] @ v.T[:3, :3] * (mm[k] / SIGMA * w)[:, None]
                at = (0, self.arm.index(v) + 1 if v.arm else 0)
                Q = np.concatenate([-np.c_[g, np.cross(P[k] - self.piv[b], g)] for b in at], 1) * v.arm
                rows.append((k, g, r * w, Q, np.tile(np.concatenate([6 * b + np.arange(6) for b in at]), (len(k), 1))))
                if not v.arm:
                    held |= np.bincount(self.own[k], minlength=len(held)) > 5
            k, g, res, Q, at = (np.concatenate(x) for x in zip(*rows))
            S = [self.B[k].multiply(g[:, a:a + 1]) for a in range(3)]
            J, *F = (hstack(S + [csr_matrix(((Q * x).ravel(), at.ravel(), np.arange(len(k) + 1) * 12), (len(k), m))], "csr")
                    for x in ((held[self.own[k]] | (not held[self.n:].any()))[:, None], 1)[:1 + (q == rounds - 1)])
            J.eliminate_zeros()
            u, z, x = np.arange(3 * N, 3 * N + m), np.arange(2 * N, 3 * N), np.arange(3 * N)
            A, b = (J.T @ J).toarray(), -J.T @ res
            t = self.D1 @ self.c                                            # no wire folds up or stretches unseen
            l = np.maximum(np.linalg.norm(t, axis=1), 1e-6)
            G = hstack([self.D1.multiply(t[:, a:a + 1] / l[:, None] / 0.002) for a in range(3)], "csr")
            A[:3 * N, :3 * N] += (self.bend + G.T @ G).toarray()
            b[:3 * N] -= self.bend @ self.c.T.ravel() + G.T @ ((l - self.rest) / 0.002)
            over = self.c[:, 2] - self.rad[self.of]
            w = np.where(self.flat, 1 / 0.0003 ** 2, np.where(over < 0, 1 / 0.0004 ** 2, 1 / (LIE ** 2 + over ** 2)))
            A[z, z] += w
            b[z] -= w * over
            w = (1 / (POSE * np.r_[0.4, np.ones(len(self.arm))][:, None] * self.sure[:, None]) ** 2).ravel()
            if q == rounds - 1:                                             # how sure: here the arm's poses are unsure too
                self.A = A + (F[0].T @ F[0] - J.T @ J).toarray()
                self.A[u, u] += np.tile(1 / (POSE * UNSURE) ** 2, len(self.p))
            A[u, u] += w
            b[u] -= (self.p - self.p0).ravel() * w
            A[x, x] += 1 / 0.003 ** 2                                       # along the wire nothing holds a control point
            dx = self.solve(A, b)[0]
            self.c = self.c + np.clip(dx[:3 * N].reshape(3, -1).T, -0.02, 0.02)
            self.p = np.clip(self.p + dx[3 * N:].reshape(-1, 6), -LIMIT, LIMIT)
            for f, v in enumerate(self.arm, 1):
                v.T = v.T0 @ np.linalg.inv(_turn(self.p[0], self.piv[0]) @ _turn(self.p[f], self.piv[f]))

    def solve(self, A, b):
        """A x = b, curve by curve: only the poses tie one curve to another. -> (x, [of each curve: its unknowns, the inverse of
        its part of A, that times what ties it to the poses], the poses' part without the curves)."""
        n, parts = 3 * len(self.c), []
        S, y, x = A[n:, n:].copy(), b[n:].copy(), np.zeros(len(b))
        for k in range(len(self.rad)):
            i = np.flatnonzero(np.tile(self.of == k, 3))
            V = np.linalg.inv(A[np.ix_(i, i)])
            parts.append((i, V, V @ A[i, n:]))
            S -= A[i, n:].T @ parts[-1][2]
            y -= parts[-1][2].T @ b[i]
        x[n:] = np.linalg.solve(S, y)
        for i, V, C in parts:
            x[i] = V @ b[i] - C @ x[n:]
        return x, parts, S

    def sd(self):
        """Of every sample, m: (its height, its place across the wire). Neighbours do not count as independent; the fixed
        cameras' own error is in it."""
        n, D, out = 3 * len(self.c), self.split(self.directions()), []
        A = self.A + np.diag(np.r_[np.full(n, 1 / 0.02 ** 2), np.zeros(self.p.size)])
        _, parts, S = self.solve(A, np.zeros(len(A)))
        for k, ((i, V, C), D) in enumerate(zip(parts, D)):
            B = self.B[self.at[k]:self.at[k + 1]][:, i[:len(i) // 3]].toarray()
            V = (V + C @ np.linalg.solve(S, C.T)).reshape(3, B.shape[1], 3, -1)
            v = np.einsum("ij,ajbk,ik->iab", B, V, B, optimize=True)
            out.append(np.stack([v[:, 2, 2], np.einsum("iaa->i", v) - np.einsum("ia,iab,ib->i", D, v, D)], 1))
        return np.sqrt(6 * np.maximum(np.concatenate(out), 0) + 0.0005 ** 2)


def _judge(fit, dist=0.003):
    """What the pictures say: of every sample if enough of them show it and from two directions, of every curve its radius,
    contrast and colour."""
    P, D, seen = fit.B @ fit.c, fit.directions(), []
    for v in fit.views:
        s, d, j, _, mm = v.ask(P, D, fit.look)
        x = np.where((s & (d < dist))[:, None], np.c_[v.wd[j] * mm, np.abs(v.c[j]), v.look[j, :3]], np.nan)
        seen.append((s & (d < dist), s, _unit(v.C - P), x, v.page[j] & s & (d < dist)))
    hit, see, ray, x, page = (np.array(a) for a in zip(*seen))
    arm = np.array([v.arm for v in fit.views])
    na, some = hit[arm].sum(0), hit.any(0)
    ok = (hit[~arm].sum(0) > 0) & (hit.sum(0) > 1) | (na > 2) & (na > 0.3 * see[arm].sum(0))
    two = np.any((np.einsum("aik,bik->abi", ray, ray) < APART) & hit[:, None] & hit[None], (0, 1))
    faint = np.full(len(P), np.nan)
    faint[some] = np.nanmedian(x[:, some, 1], 0)
    out = []
    for a, b in zip(fit.at[:-1], fit.at[1:]):
        h, y = hit[:, a:b], x[:, a:b]
        n = h.sum(1)
        new = dict(ok=ok[a:b], two=two[a:b], hit=h, faint=faint[a:b], page=page[:, a:b].sum(0) > 0.5 * np.maximum(h.sum(0), 1),
                   r=0.0, contrast=0.0, colour=np.zeros(3))
        if n.max(initial=0) >= 3:                                           # one reading a picture: a glint thins it
            r = np.median([np.nanmedian(y[k, :, 0]) for k in np.flatnonzero(n >= max(3, 0.25 * n.max()))]) / 2
            new.update(r=float(r), contrast=float(np.nanmedian(y[:, :, 1])), colour=np.nanmedian(y[:, :, 2:].reshape(-1, 3), 0))
        out.append(new)
    return out


def _no_wire(w, W, seam=()):
    """Why the curve w of W (dicts with P, r, page) is none of the wires, or None."""
    P, r, q = w["P"], w["r"], w["P"][:, :2]
    L, top = _length(P)[-1], np.percentile(P[:, 2], 90) - r
    if 2 * r < THINNEST:
        return "thin"
    if w["page"].mean() > 0.7 and (top < 0.01 or P[:, 2].min() > r + 0.01):     # or afloat, with nothing that holds it
        return "print"
    if min(P[0, 2], P[-1, 2]) > r + 0.015 and (L < 2 * SHORTEST or len(w["views"]) < 6 and not w["fixed"]):
        return "afloat"
    if P[:, 2].max() > r + 0.015:
        return None
    l = Line(q)                                                             # with what lies on the same line: a seam, an edge
    a = [q] + [x for x in [o["P"][:, :2] for o in W] + [f[0][:, :2] for f in seam]
               if l.off(x) < 0.004 + 0.01 * np.abs(l.along(x)).max()]
    if any(_beside(P, f[0]).mean() > 0.8 for f in seam) or (
            L > 0.03 and l.off(q) < max(0.001, 0.006 * L) and np.ptp(l.along(np.concatenate(a))) > SEAM):
        return "straight"
    return None


def _shadow(w, W):
    """Which samples of the curve w are the shadow of a standing curve of W, for one direction of light: fainter than what
    throws it, and nearly all of w or all that the standing part throws (a shadow joined to the wire's own lying ends)."""
    P, none = w["P"], np.zeros(len(w["P"]), bool)
    g = np.arange(-2.0, 2.01, 0.1)
    U = np.stack(np.meshgrid(g, g), -1).reshape(-1, 2)
    U = U[np.linalg.norm(U, axis=1) > 0.15]
    a = P[np.linspace(0, len(P) - 1, min(60, len(P))).astype(int), :2]
    for o in W if np.percentile(P[:, 2], 90) <= w["r"] + 0.004 else ():
        up = np.maximum(o["P"][:, 2] - o["r"], 0)
        if o is w or up.max() < 0.006:
            continue
        k = np.linspace(0, len(up) - 1, min(80, len(up))).astype(int)
        c = o["P"][k, :2] + up[k, None] * U[:, None]
        d = np.linalg.norm(a[:, None] - c[:, None], axis=3) < 0.004         # (light's direction, w's points, the shadow's)
        for x, part in ((d.any(2).mean(1), up[k] >= 0), (d.any(1)[:, up[k] > 0.006].mean(1), up[k] > 0.003)):
            hit = cKDTree(c[x.argmax()][part]).query(P[:, :2])[0] < 0.004
            if x.max() >= 0.8 and hit.any() and np.nanmedian(w["faint"][hit]) < 0.95 * o["contrast"]:
                return hit
    return none


def solve(state, lines, log=None):
    """state: the build's state in front of the fit (plate, keys, plane, masks). lines: {view: [{"xy", "w", "c", "rgb"}]}. ->
    {"wires": [{"id", "P", "r", "cls" (0 measured, 1 a bridged gap, 2 assumed), "sd", "colour", "views"}], base frame, m (sd:
    mm), "poses": {arm frame: T_cam_base as the fit moved it, where enough of its lines say so}}."""
    say, get = log or (lambda *a: None), lambda k, none: none if state.get(k) is None else state[k]
    n, d = np.asarray(state["plane"][0], float), float(state["plane"][1])
    ex = _unit(np.cross([[0, 1, 0]], n))[0]
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = np.stack([ex, np.cross(n, ex), n], 1), -d * n     # the table's axes: base = M q
    masks, plate = get("masks", {}), sorted(state["plate"].items())
    keys = [k for k in get("keys", []) if k.get("pose_ok") is not False] or get("keys", [])
    views = [View(name, p, lines.get(name, []), masks.get(name, {}), M, arm) for name, p, arm in
             [(c + " plate", p, False) for c, p in plate] + [(k["name"], k, True) for k in keys]]
    views = [v for v in views if len(v.xy)]
    inside = _outline((np.asarray(get("V", np.zeros((0, 3))), float).reshape(-1, 3) - M[:3, 3]) @ M[:3, :3])
    img, lying = {c + " plate": p.get("img") for c, p in plate}, []
    if all(i is not None for i in img.values()):
        views, lying = wirelay.settle(views, img, say)                      # lying: what the arm's pictures share on the table
    fixed, arm = [v for v in views if not v.arm], [v for v in views if v.arm]
    if len(views) < 2:
        return dict(wires=[], poses={})
    fit, flat = None, seams(views)
    for S, _, _ in flat:
        lying = [tuple(v[a:b] for v in c) for c in lying for a, b in runs(~_beside(c[0], S, 0.95)) if b - a > 4]

    def begin(curves):
        fit = Fit(curves, views, flat)
        low = np.concatenate([np.any([_beside(P, c[0]) for c in lying] + [np.full(len(P), i < fit.n)], 0)
                              for i, P in enumerate(fit.points())])
        fit.lay(low)
        return fit, low
    for cap, rounds, reach in ((0.008, 6, (0.010, 0.004)), (0.005, 5, (0.006, 0.003))):     # the arm's poses
        curves = join(lying, [c for v in fixed for c in heights(v, views, cap, inside)])
        if (curves or flat) and arm:
            p, fit = fit.p if fit else 0.0, begin(curves)[0]
            fit.p = fit.p + p
            fit.run(rounds, reach)
            say("pose", cap, len(curves), np.round(fit.p[0, :3] * 1000, 1), np.round(np.degrees(fit.p[0, 3:]), 2))
    left = list(arm)
    for _ in range(ARMREF):                                                 # what no fixed camera shows: from the arm frame
        best = (SHORTEST, None, None)                                       # that shows most of it
        for v in left:
            todo, q = ~v.seam, v.rays(v.xy)[0]
            if curves:
                uv, z = v.project(np.concatenate([c[0] for c in curves]))
                d, k = cKDTree(uv).query(v.xy)
                todo &= d * z[k] / v.K[0, 0] > 0.005
            m = np.bincount(v.piece[todo], minlength=v.piece.max() + 1) * np.median(v.project(q)[1]) / v.K[0, 0] * 2
            best = max(best, (m[m > 0.02].sum(), v, todo), key=lambda x: x[0])
        if best[1] is None:
            break
        left.remove(best[1])
        curves = join(curves, heights(best[1], views, cap, inside, best[2]))
    if not curves:
        return dict(wires=[], poses={})
    pose = fit
    for rounds in (4, 6):                                                   # twice: once fitted, more ends meet
        fit, low = begin(curves)
        if pose:                                                            # the poses found stay from here on
            fit.p = fit.p0 = pose.p
            fit.sure = np.where(np.r_[99, [pose.seen[v.name].sum() for v in arm]] > 30, SURE, 1.0)
        fit.run(rounds, (0.005, 0.003))
        if rounds == 4:
            curves = join([(P, l, np.full(len(P), 2 * r))
                           for P, l, r in zip(fit.points(), fit.split(fit.look), fit.rad)][fit.n:])
    J, s1, lay = _judge(fit), fit.split(fit.sd()), fit.split(low.copy())
    for i, (j, s, P) in list(enumerate(zip(J, s1, fit.points())))[fit.n:]:  # where the height can't be had: on the table
        known = j["two"] & (s[:, 0] < 0.003)                                # an unsure height: as the sure parts of the wire
        lay[i] = lay[i] | ~j["two"] | ~known & (np.median(P[known if known.any() else slice(None), 2]) < HIGH)
        fit.rad[i] = max(j["r"], 0.0005)
    fit.lay(np.concatenate(lay))
    fit.run(4, (0.004, 0.003))
    W = []
    for P, j, s1, s, lay, on in list(zip(fit.points(), _judge(fit), s1, fit.split(fit.sd()), lay, fit.split(low)))[fit.n:]:
        lay = lay | ~j["two"]
        ok = j["ok"] & inside(P) & (lay | (np.minimum(s1, s)[:, 0] < 0.003))    # up in the air, nobody knows how high
        for a, b in ((a + c, a + d) for a, b in runs(ok, int(GAP / STEP)) for c, d in _unfold(P[a:b])):
            cls = np.where(~ok, 1, np.where(lay & ~(on & j["two"]), 2, 0))[a:b]
            P[a:b, 2] = np.maximum(P[a:b, 2], j["r"])
            known = (cls == 0) & (s[a:b, 1] < 0.004)
            cls[(cls == 0) & (s[a:b, 1] > 0.003)] = 2                       # its place is no better known than an assumed one's
            if _length(P[a:b])[-1] >= SHORTEST and known.sum() * STEP >= SHORTEST / 2:     # assumed: only a measured one's rest
                W.append(dict(j, P=P[a:b], fixed=j["hit"][:len(fixed), a:b].mean(1).max(initial=0) > 0.2, cls=cls,
                              sd=np.where(cls == 2, s1[a:b, 1], s[a:b, 1]), faint=j["faint"][a:b],
                              page=j["page"][a:b], views=[v.name for v, h in zip(views, j["hit"][:, a:b]) if h.mean() > 0.2]))
    dark = [_shadow(w, W) for w in W]
    for w, k in zip(list(W), dark):                                         # a shadow joined to a wire is cut out of it
        if 0 < k.mean() <= 0.8:
            W += [dict(w, **{q: w[q][a:b] for q in ("P", "cls", "sd", "faint", "page")})
                  for a, b in runs(~k) if (b - a) * STEP >= SHORTEST]
    out, back = [], np.linalg.inv(M)
    for i, w in enumerate(W):
        why = "shadow" if i < len(dark) and dark[i].any() else _no_wire(w, W, flat)
        say(why, "len", round(_length(w["P"])[-1] * 1000), "d", round(2000 * w["r"], 1), "c", round(w["contrast"]), "h",
            np.round(np.percentile(w["P"][:, 2], [0, 50, 100]) * 1000, 1), "cls", np.bincount(w["cls"], minlength=3),
            "at", np.round(w["P"][[0, -1], :2], 2).tolist(), len(w["views"]))
        if why is None:
            out.append(dict(id=len(out), P=np.round(w["P"] @ M[:3, :3].T + M[:3, 3], 5).tolist(), r=round(w["r"], 5),
                            cls=w["cls"].tolist(), views=w["views"], sd=np.round(w["sd"] * 1000, 1).tolist(),
                            colour=np.round(w["colour"]).astype(int).tolist()))
    sure = fit.sure[1:] < 1 if pose else []
    return dict(wires=out, poses={v.name: (v.T @ back).round(7).tolist() for v, k in zip(arm, sure) if k})


def tube(P, r, sides=10):
    """A closed tube round the centre line P: (vertices, triangles seen anticlockwise from outside)."""
    P = np.asarray(P, float)
    P = P[np.r_[True, np.linalg.norm(np.diff(P, axis=0), axis=1) > 1e-7]]
    t = _direction(P)
    U = [np.cross(t[0], np.eye(3)[np.abs(t[0]).argmin()])]
    for k in t:                                                             # carried along without turning about the wire
        U.append(_unit((U[-1] - (U[-1] @ k) * k)[None])[0])
    U, a, e = np.array(U[1:]), np.arange(sides) * 2 * np.pi / sides, np.arange(sides)
    N = np.cos(a)[:, None] * U[:, None] + np.sin(a)[:, None] * np.cross(t, U)[:, None]
    f, m, k = (e + 1) % sides, (len(P) - 1) * sides, len(P) * sides         # k, k + 1: the ends' middles
    F = [np.r_[np.c_[i + e, i + f, i + f + sides], np.c_[i + e, i + f + sides, i + e + sides]] for i in range(0, m, sides)]
    return (np.r_[(P[:, None] + r * N).reshape(-1, 3), P[:1], P[-1:]],
            np.concatenate(F + [np.c_[0 * e + k, f, e], np.c_[0 * e + k + 1, m + e, m + f]]))
