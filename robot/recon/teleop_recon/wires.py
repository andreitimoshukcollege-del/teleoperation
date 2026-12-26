"""Wires as round tubes: lines found in the colour pictures (wirelines.py) -> 3D centre lines with a radius.

No depth camera sees a black 5 mm cable, so path, height and thickness come from the lines alone. Where a line stands in a fixed
camera's picture, each of its points can lie anywhere on its ray; the height at which the other pictures have a line too is the
wire's. One fit then moves every wire's curve and the arm camera's poses (a few mm wrong, a common part and one of each frame)
until each picture's lines run through the drawn curves; the fixed cameras stay where they are. A wire seen from two directions
is measured; seen from one only it is laid on the table (assumed), and what a single picture shows is no wire. Lines on the
table that are none - shadows, seams, printed lines, a disk's rim - are fitted too, since they hold the arm's pictures in
place, and then left out. Everything inside is in the table's own frame: x, y on it, z the height over it, metres. No random
numbers, no clock."""
import cv2
import numpy as np
from scipy.interpolate import BSpline
from scipy.sparse import csr_matrix
from scipy.spatial import cKDTree

from . import wirelay

TOP = 0.15                      # no wire is looked for higher than this over the table
HS = np.r_[np.arange(0.001, 0.02, 0.001), np.arange(0.02, 0.06, 0.002), np.arange(0.06, TOP + 1e-9, 0.003)]
STEP, KNOT = 0.003, 0.0175      # a curve's samples and its control points, along it
SIGMA = 0.0007                  # how well a line's place is known
GAP, SHORTEST = 0.03, 0.04      # a bridged gap, the shortest wire
NEAR = 0.8                      # what is looked at lies no further from the robot's base
SEAM = 0.2                      # what is straight for so long is none
THINNEST = 0.0021               # diameter: print and pen lines are thinner
THICKEST = 0.016
BLUR = 1.5                      # px: a picture's own blur, as a width, is in every line's width
APART = np.cos(np.radians(12))  # two directions
ARMREF, SURE = 8, 0.15          # arm frames that give lines of their own; what a pose may still move then
SHOWS = 20.0                    # a line of this contrast is found in a fixed camera's picture
PAGE = 60.0                     # grey levels a page or tape on the table differs from it
ALIKE = 1.8                     # and their contrasts by less than this factor
COLOUR = 70.0                   # two lines of one wire differ by less (RGB)
HIGH = 0.025  # where its height is not sure a wire is laid on the table if the rest of it is lower, else left out
LIE = 0.002                     # a wire lies on the table unless its lines say no
POSE = np.array([0.005] * 3 + [np.radians(0.5)] * 3)    # how far off an arm frame's pose is; what all share: 0.4 of it
UNSURE = 0.3                    # and still is when the fit is done
LIMIT = np.array([0.015] * 3 + [np.radians(1.5)] * 3)   # no arm pose is further off
SEARCH = 14                     # arm frames asked for a height


def _pixel(K, T, X):
    """Points X in the picture of a camera: (pixels, depth)."""
    q = X @ T[:3, :3].T + T[:3, 3]
    z = np.maximum(q[:, 2], 1e-3)
    return np.stack([K[0, 0] * q[:, 0] / z + K[0, 2], K[1, 1] * q[:, 1] / z + K[1, 2]], 1), z


class View:
    """One picture: its lines' points, and for every pixel the nearest of them."""

    def __init__(self, name, p, lines, masks, to_table, arm, depth=None):
        self.name, self.arm, self.K = name, arm, np.asarray(p["K"], float)
        self.T0 = self.T = np.asarray(p["T"], float) @ to_table
        self.free = np.asarray(p["valid"]) > 0
        self.depth = depth and (np.asarray(depth[0], float), np.asarray(depth[1], float) @ to_table, np.asarray(depth[2]))
        if arm:
            self.free &= cv2.dilate((np.asarray(p["still"]) > 0).astype(np.uint8), np.ones((5, 5), np.uint8)) == 0
        self.h, self.w = self.free.shape
        thing = np.zeros((self.h, self.w), np.uint8)
        for m in masks.values():
            thing |= (np.asarray(m["mask"]) > 0).astype(np.uint8)
        wide = cv2.dilate(thing, np.ones((7, 7), np.uint8)) > 0
        self.free &= thing == 0
        n = np.array([len(l["xy"]) for l in lines], int)
        of = np.repeat(np.arange(len(n)), n)                                # each point's line
        xy, wd, c, rgb = (np.concatenate([np.asarray(l[k], float).reshape((-1,) + s) for l in lines] + [np.zeros((0,) + s)])
                          for k, s in (("xy", (2,)), ("w", ()), ("c", ()), ("rgb", (3,))))
        q, g = self.rays(xy)
        at = np.cumsum(np.r_[0, n])
        mid = lambda x: np.array([np.median(x[a:b]) if b > a else 0 for a, b in zip(at[:-1], at[1:])])
        share = lambda x: np.bincount(of, x, len(n)) / np.maximum(n, 1)
        wide_m = mid(wd) * mid(np.linalg.norm(q - self.C, axis=1)) / self.K[0, 0]     # as thick as it would be on the table
        i = np.clip(np.round(xy).astype(int), 0, [self.w - 1, self.h - 1])
        on = wide[i[:, 1], i[:, 0]]                                         # an object's own edge or pattern
        table = share((g[:, 2] > 0) & (np.linalg.norm(q[:, :2], axis=1) < NEAR)) > 0.2
        good = (n >= 5) & (wide_m < THICKEST) & (share(on) <= 0.6) & (share(~on) * n >= 5) & table
        k = good[of] & ~on
        self.xy, self.c, self.rgb, of, wd = xy[k], c[k], rgb[k], of[k], wd[k]
        self.wd = np.sqrt(np.maximum(wd ** 2 - BLUR ** 2, (wd / 2) ** 2))
        self.piece = np.unique(of, return_inverse=True)[1]
        k = np.arange(len(of))
        first = np.searchsorted(of, of)
        t = self.xy[np.minimum(k + 3, np.searchsorted(of, of, "right") - 1)] - self.xy[np.maximum(k - 3, first)]
        self.t = t / np.maximum(np.linalg.norm(t, axis=1, keepdims=True), 1e-9)
        self.page = np.zeros(len(self.c), bool)  # beside the line: much lighter or darker than the table
        if p.get("img") is not None and len(self.c):
            i = 10 * np.argwhere(self.free[::10, ::10])
            q, g = self.rays(i[:, ::-1].astype(float))
            i = i[(g[:, 2] > 0) & (np.abs(q[:, :2] - [0.2, 0]) < 0.5).all(1)]
            if len(i):
                grey = np.median(np.asarray(p["img"])[i[:, 0], i[:, 1]].mean(1))
                self.page = np.abs(self.rgb.mean(1) - self.c - grey) > PAGE
        self.seam = np.zeros(len(self.c), bool)
        self.look = np.c_[self.rgb, self.c]                                  # colour, and contrast to what is beside it
        self.near = None
        if len(self.c):
            m = np.ones((self.h // 2 + 1, self.w // 2 + 1), np.uint8)
            i = np.clip(np.round(self.xy / 2).astype(int), 0, [m.shape[1] - 1, m.shape[0] - 1])
            m[i[:, 1], i[:, 0]] = 0
            _, lab = cv2.distanceTransformWithLabels(m, cv2.DIST_L2, 5, labelType=cv2.DIST_LABEL_PIXEL)
            to = np.zeros(lab.max() + 1, np.int64)
            to[lab[i[:, 1], i[:, 0]]] = np.arange(len(i))
            self.near = to[lab]

    @property
    def C(self):
        return -self.T[:3, :3].T @ self.T[:3, 3]

    def clear(self, X):
        """Where this camera's own depth says that nothing stands in front of the points X."""
        if self.depth is None:
            return np.zeros(len(X), bool)
        K, T, img = self.depth
        uv, z = _pixel(K, T, X)
        i = np.round(uv).astype(int)
        ok = (i >= 0).all(1) & (i < [img.shape[1], img.shape[0]]).all(1)
        d = img[np.where(ok, i[:, 1], 0), np.where(ok, i[:, 0], 0)]
        return ok & (d > z - 0.02)

    def project(self, X):
        return _pixel(self.K, self.T, X)

    def rays(self, uv):
        """The pixels' places on the table, and how they move per metre of height."""
        r = np.c_[(uv - self.K[:2, 2]) / self.K[[0, 1], [0, 1]], np.ones(len(uv))] @ self.T[:3, :3]
        C, down = self.C, np.minimum(r[:, 2], -1e-3)
        g = r / down[:, None]
        return C - C[2] * g, g

    def ask(self, X, D=None, look=None):
        """For points X (and the wire's direction D there): is the place free to see, the distance to the nearest line in m
        (across it), that line's point, the signed offset across in px, and m per px. A line that runs another way, or looks
        another, counts as far."""
        uv, z = self.project(X)
        i = np.round(uv).astype(np.int64)
        see = (z > 0.05) & (i[:, 0] > 2) & (i[:, 1] > 2) & (i[:, 0] < self.w - 3) & (i[:, 1] < self.h - 3)
        i[~see] = 0
        see &= self.free[i[:, 1], i[:, 0]]
        mm = z / self.K[0, 0]
        if self.near is None:
            return see, np.full(len(X), 1.0), np.zeros(len(X), int), np.zeros(len(X)), mm
        j = self.near[i[:, 1] // 2, i[:, 0] // 2]
        e, t = uv - self.xy[j], self.t[j]
        off, along = e[:, 1] * t[:, 0] - e[:, 0] * t[:, 1], np.abs((e * t).sum(1))
        dist = np.where(along < 4, np.abs(off), np.hypot(off, along)) * mm
        if D is not None:
            q = self.project(X + D * 0.002)[0] - uv
            l = np.linalg.norm(q, axis=1)
            sin = np.abs(q[:, 0] * t[:, 1] - q[:, 1] * t[:, 0]) / np.maximum(l, 1e-9)
            dist = np.where((sin > 0.5) & (l * mm > 0.0007), 1.0, dist)
        if look is not None:
            a, b = self.look[j], look
            ratio = b[:, 3] / np.where(np.abs(a[:, 3]) < 1, 1, a[:, 3])
            other = np.linalg.norm(a[:, :3] - b[:, :3], axis=1) > COLOUR
            dist = np.where(other | (ratio < 1 / ALIKE) | (ratio > ALIKE), 1.0, dist)
        return see, dist, j, off, mm


def _runs(ok, gap=0):
    """[start, end) of the stretches where ok holds; holes of up to gap entries are taken in."""
    i = np.flatnonzero(ok)
    if not len(i):
        return []
    cut = np.flatnonzero(np.diff(i) > gap + 1)
    return list(zip(np.r_[i[0], i[cut + 1]], np.r_[i[cut], i[-1]] + 1))


def _length(P):
    return np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]


def _direction(P):
    k = np.arange(len(P))
    t = P[np.minimum(k + 1, len(P) - 1)] - P[np.maximum(k - 1, 0)] if len(P) > 1 else np.ones((1, 3))
    return t / np.maximum(np.sqrt((t * t).sum(1, keepdims=True)), 1e-9)


def _sample(P, step, *more):
    s = _length(P)
    t = np.linspace(0, s[-1], max(2, int(np.ceil(s[-1] / step)) + 1))
    f = lambda v: np.stack([np.interp(t, s, v[:, k]) for k in range(v.shape[1])], 1)
    return (f(P),) + tuple(f(m) for m in more)


def _outline(V, d=0.01):
    """The table as the scan has it: a test for points, inside the outline of its vertices V or d m beside it."""
    q = V[np.abs(V[:, 2]) < 0.01, :2]
    if len(q) < 3:
        return lambda P: np.ones(len(P), bool)
    c = cv2.convexHull(q.astype(np.float32))[:, 0].astype(float)
    t = np.roll(c, -1, 0) - c
    n = np.stack([-t[:, 1], t[:, 0]], 1) / np.maximum(np.linalg.norm(t, axis=1, keepdims=True), 1e-9)
    n *= np.sign(((c.mean(0) - c) * n).sum(1))[:, None]
    return lambda P: (P[:, :2] @ n.T - (c * n).sum(1) > -d).all(1)


def _beside(P, Q, parallel=0.7):
    """Which points of the curve P run beside the curve Q, at nearly its height."""
    d, j = cKDTree(Q[:, :2]).query(P[:, :2])
    along = np.abs((_direction(P)[:, :2] * _direction(Q)[j][:, :2]).sum(1)) > parallel
    return (d < 0.0045) & (np.abs(P[:, 2] - Q[j][:, 2]) < 0.015) & along


def _unfold(P):
    """[start, end) of the pieces of P between the places where it turns by more than a right angle within 15 mm: no wire
    does."""
    D = _direction(P)
    cut = [0] + [(a + b) // 2 + 2 for a, b in _runs((D[5:] * D[:-5]).sum(1) < 0)] + [len(P)]
    return list(zip(cut[:-1], cut[1:]))


def heights(ref, views, cap, inside, todo=None):
    """The lines of one picture as pieces of 3D curves: for each point the height where the other pictures have a line too,
    smooth along the line, low where nothing decides. Only what another fixed camera or several arm frames confirm is returned:
    [(P, rgb, width m)]."""
    pts = []                                                                # [indices of the line's points], about 3 mm apart
    for p in np.unique(ref.piece):
        i = np.flatnonzero(ref.piece == p)
        q, g = ref.rays(ref.xy[i])
        ok = (g[:, 2] > 0) & ~ref.seam[i] & np.any([inside(q + g * h) for h in np.linspace(0, TOP, 5)], 0)
        if todo is not None:
            ok &= todo[i]
        for a, b in _runs(ok, 4):
            s = _length(q[a:b, :2])
            if s[-1] > 0.012:
                pts.append(i[a:b][np.unique(np.searchsorted(s, np.arange(0, s[-1], STEP)))])
    if not pts:
        return []
    ix = np.concatenate(pts)
    q, g = ref.rays(ref.xy[ix])
    end = np.cumsum([len(p) for p in pts])
    D = np.concatenate([_direction(q[e - len(p):e] * [1, 1, 0]) for p, e in zip(pts, end)])
    X = (q[:, None] + g[:, None] * HS[None, :, None]).reshape(-1, 3)
    DD = np.repeat(D, len(HS), 0)
    look = np.repeat(ref.look[ix], len(HS), 0)
    fixed = [v for v in views if not v.arm and v is not ref]
    arm = [v for v in views if v.arm and v is not ref and v.near is not None]
    if len(arm) > SEARCH:                                                   # those that show most of these lines
        n = np.array([v.ask(q + g * 0.005)[0].sum() for v in arm])
        arm = [arm[k] for k in sorted(np.argsort(-n, kind="stable")[:SEARCH])]

    def one(v):
        see, d = v.ask(X, DD, look)[:2]
        return see, np.minimum(d / cap, 1.0)
    cost = np.zeros(len(X))
    for v in fixed:
        see, d = one(v)
        cost += np.where(see, d, 0.8)
    if arm:
        A = [one(v) for v in arm]
        see, d = np.array([a[0] for a in A]), np.array([a[1] for a in A])
        d = np.sort(np.where(see, d, 2.0), 0)                               # the best 70 % of those that look there
        k = np.ceil(0.7 * see.sum(0)).astype(int)
        m = np.cumsum(d, 0)[np.maximum(k - 1, 0), np.arange(len(X))] / np.maximum(k, 1)
        cost += np.where(k > 1, 1.5 * m, 1.2)
    cost = cost.reshape(-1, len(HS)) + 1.5 * np.minimum(HS, 0.1)
    lam, best = 20.0, np.zeros(len(ix), int)                                # per metre up or down
    for p, e in zip(pts, end):
        c = cost[e - len(p):e].copy()
        for k in range(1, len(c)):
            up = np.minimum.accumulate(c[k - 1] - lam * HS) + lam * HS
            dn = np.minimum.accumulate((c[k - 1] + lam * HS)[::-1])[::-1] - lam * HS
            c[k] += np.minimum(up, dn)
        b = int(c[-1].argmin())
        best[e - 1] = b
        for k in range(len(c) - 2, -1, -1):
            b = int((c[k] + lam * np.abs(HS - HS[b])).argmin())
            best[e - len(p) + k] = b
    P = q + g * HS[best][:, None]
    near = lambda v: v.ask(P, None, ref.look[ix])[:2]
    ok = np.zeros(len(P), bool)
    for v in fixed:
        see, d = near(v)
        ok |= see & (d < 0.5 * cap)
    if arm:
        see, d = (np.array(a) for a in zip(*(near(v) for v in arm)))
        hit = (see & (d < 0.6 * cap)).sum(0)
        ok |= (hit >= 2) & (hit >= 0.4 * see.sum(0))
    ok &= inside(P)
    out = []
    width = ref.wd[ix] * ref.project(P)[1] / ref.K[0, 0]
    for p, e in zip(pts, end):
        for a, b in _runs(ok[e - len(p):e], 3):
            a, b = a + e - len(p), b + e - len(p)
            if b - a > 3 and np.linalg.norm(np.diff(P[a:b, :2], axis=0), axis=1).sum() > 0.012:
                w = np.ones(5) / 5
                h = np.convolve(np.pad(HS[best[a:b]], 2, mode="edge"), w, "valid")
                out.append((q[a:b] + g[a:b] * h[:, None], ref.look[ix[a:b]], width[a:b]))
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
    """Lines that run straight for SEAM or more on the table, in the same place in several pictures: a seam, the edge of a page.
    They lie on the table, which tells the arm frames' heights. -> [(P, look, width)], and their points are taken out of the
    views."""
    found = []  # (length, view, its points, places on the table, Line)
    for v in views:
        q, g = v.rays(v.xy)
        bits = []
        for p in np.unique(v.piece):
            i = np.flatnonzero((v.piece == p) & (g[:, 2] > 0) & (np.linalg.norm(q[:, :2], axis=1) < NEAR))
            if len(i) < 5:
                continue
            c = cv2.approxPolyDP((q[i, :2] * 1000).astype(np.float32), 1.0, False)[:, 0] / 1000
            k = np.unique([np.linalg.norm(q[i, :2] - x, axis=1).argmin() for x in c])
            bits += [i[a:b + 1] for a, b in zip(k[:-1], k[1:]) if np.linalg.norm(q[i[b], :2] - q[i[a], :2]) > 0.02]
        bits.sort(key=lambda i: -np.linalg.norm(q[i[-1], :2] - q[i[0], :2]))
        while bits:
            I, k = bits.pop(0), 0
            l = Line(q[I, :2])
            while k < len(bits):                                            # what lies on the same line is it once more
                i = bits[k]
                a, b = l.along(q[I, :2]), l.along(q[i, :2])
                gap = max(b.min() - a.max(), a.min() - b.max(), 0)
                k += 1
                if l.off(q[i, :2]) < 0.001 + 0.01 * gap:
                    more = Line(q[np.r_[I, i], :2])
                    if more.off(q[np.r_[I, i], :2]) < 0.0015:
                        I, l = np.r_[I, i], more
                        bits.pop(k - 1)
                        k = 0
            a = np.sort(l.along(q[I, :2]))
            if np.ptp(a) > 0.05 and np.minimum(np.diff(a), 0.01).sum() > 0.7 * np.ptp(a):
                found.append((np.ptp(a), v, I, q[I, :2], l))
    out = []
    found.sort(key=lambda f: (f[1].arm, -f[0]))
    while found:
        f = found.pop(0)
        if f[0] < SEAM:
            continue
        l = f[4]
        same = [f] + [o for o in found if l.off(o[3]) < 0.008 and abs(o[4].t @ l.t) > np.cos(np.radians(2))]
        if len({o[1].name for o in same}) < (3 if f[1].arm else 2):
            continue
        found = [o for o in found if not any(o is x for x in same)]
        a = np.concatenate([l.along(o[3]) for o in same])
        P = l.m + np.linspace(a.min(), a.max(), int(np.ptp(a) / STEP) + 2)[:, None] * l.t
        out.append((np.c_[P, np.zeros(len(P))], np.full((len(P), 4), np.nan), np.zeros(len(P))))
        for o in same:
            o[1].seam[o[2]] = True
    return out


def join(*curves):
    """Curves that run beside one of an earlier list, or a longer one, are that wire once more; ends that point at each other
    over a short gap are one wire."""
    out = []
    for P, rgb, w in (c for some in curves for c in sorted(some, key=lambda c: -_length(c[0])[-1])):
        P, rgb, w = _sample(P, STEP, rgb, w.reshape(-1, 1))
        keep = np.ones(len(P), bool)
        for Q, _, _ in out:
            keep &= ~_beside(P, Q)
        for a, b in _runs(keep, 2):
            if (b - a) * STEP > 0.012:
                out.append((P[a:b], rgb[a:b], w[a:b]))
    def ends(c):  # of both ends: place, direction outwards, colour, width
        P, rgb, w = c
        k, e = min(len(P) - 1, 6), []
        for a, b, near in ((0, k, slice(0, 8)), (-1, -1 - k, slice(-8, None))):
            t = P[a] - P[b]
            e.append(np.r_[P[a], t / max(np.linalg.norm(t), 1e-9), np.median(rgb[near, :3], 0), np.median(w[near])])
        return e
    E = np.array([e for c in out for e in ends(c)]).reshape(-1, 10)
    while len(out) > 1:
        g = E[None, :, :3] - E[:, None, :3]                                 # from end a to end b
        l, t, own = np.linalg.norm(g, axis=2), E[:, 3:6], np.arange(len(E)) // 2
        turn = t @ t.T
        ahead = np.einsum("ak,abk->ab", t, g)
        ok = (own[:, None] < own) & (l <= GAP) & (turn <= -0.75)
        ok &= np.linalg.norm(E[None, :, 6:9] - E[:, None, 6:9], axis=2) <= COLOUR
        wide = np.where(np.maximum(E[:, 2:3], E[:, 2]) < 0.004, np.minimum(E[:, 9:], E[:, 9]), 0)     # lying: a shadow widens it
        ok &= (np.abs(E[:, 9:] - E[:, 9]) <= np.maximum(0.0025, wide)) & ((l <= 0.006) | (np.minimum(ahead, ahead.T) >= 0.8 * l))
        if not ok.any():
            break
        a, b = np.unravel_index(np.where(ok, l + 0.02 * (1 + turn), 9.0).argmin(), l.shape)
        (i, e), (j, f) = divmod(int(a), 2), divmod(int(b), 2)
        A, B = ([v[::-1] for v in out[i]] if e == 0 else out[i]), ([v[::-1] for v in out[j]] if f == 1 else out[j])
        P, rgb, w = (np.concatenate(v) for v in zip(A, B))
        k = np.r_[True, np.linalg.norm(np.diff(P, axis=0), axis=1) > 1e-6]
        out = [c for k, c in enumerate(out) if k not in (i, j)] + [_sample(P[k], STEP, rgb[k], w[k])]
        E = np.r_[E[(own != i) & (own != j)], ends(out[-1])]
    return [tuple(v[a:b] for v in c) for c in out for a, b in _unfold(c[0]) if b - a > 4]


def _turn(p, c):
    """The small motion p (3 m, 3 rad) about the point c."""
    M = np.eye(4)
    M[:3, :3] = cv2.Rodrigues(np.asarray(p[3:], float))[0]
    M[:3, 3] = c - M[:3, :3] @ c + p[:3]
    return M


class Fit:
    """All curves and the arm frames' poses in one least-squares fit, distances across the lines only."""

    def __init__(self, curves, views, seams=()):
        self.views, self.arm = views, [v for v in views if v.arm]
        self.S, self.cp, self.rad, self.look = [], [], [], []
        self.n = len(seams)                                                 # the first curves: they lie on the table, for sure
        for P, look, w in list(seams) + list(curves):
            L = _length(P)
            m = max(1, int(round(L[-1] / KNOT)))
            t = np.r_[[0.0] * 3, np.linspace(0, L[-1], m + 1), [L[-1]] * 3]
            s = np.linspace(0, L[-1], max(4, int(L[-1] / STEP) + 1))
            B = lambda x: BSpline.design_matrix(np.clip(x, 0, L[-1] * (1 - 1e-9)), t, 3).toarray()
            A, D2 = B(L), np.diff(np.eye(m + 3), 2, axis=0) * 0.1
            self.S.append(B(s))
            self.cp.append(np.linalg.solve(A.T @ A + D2.T @ D2 + 1e-9 * np.eye(m + 3), A.T @ P))
            self.rad.append(float(np.median(w)) / 2)
            self.look.append(np.tile(np.median(look, 0), (len(s), 1)))
        self.rest = [np.linalg.norm(np.diff(c, axis=0), axis=1) for c in self.cp]
        self.at = np.cumsum([0] + [len(c) for c in self.cp])
        self.flat = [np.full(len(c), i < self.n) for i, c in enumerate(self.cp)]
        # in the arm frames: one motion of all and one of each, both about the table under the camera
        self.p, self.p0, self.sure = np.zeros((len(self.arm) + 1, 6)), 0.0, np.ones(len(self.arm) + 1)
        self.piv = np.array([[0.2, 0.0, 0.0]] + [[v.C[0], v.C[1], 0] for v in self.arm])

    def lay(self, i, low):
        """Puts curve i on the table where its samples are to lie there."""
        self.flat[i] = (self.S[i].T @ low) / np.maximum(self.S[i].sum(0), 1e-9) > 0.5

    def points(self):
        return [B @ c for B, c in zip(self.S, self.cp)]

    def run(self, rounds, reach):
        """reach: how far off a line may be to pull, m, for the first and the last round."""
        n3 = 3 * self.at[-1]
        N = n3 + self.p.size
        first, last = reach
        own, look = np.repeat(np.arange(len(self.S)), [len(B) for B in self.S]), np.concatenate(self.look)
        idx = [np.argsort(-B, 1, kind="stable")[:, :4] for B in self.S]     # the four control points that move a sample
        val = np.concatenate([np.take_along_axis(B, i, 1) for B, i in zip(self.S, idx)])
        idx = np.concatenate(idx) + self.at[own][:, None]
        for q in range(rounds):
            far = first + (last - first) * min(1.0, q / max(1, rounds - 2))
            Ps = self.points()
            P, D = np.concatenate(Ps), np.concatenate([_direction(p) for p in Ps])
            rows, cols, vals, free, res = [], [], [], [], []
            self.seen, count = {}, 0
            held = np.arange(len(Ps)) < self.n  # a fixed camera sees it too: only these move the arm's poses
            for v in self.views:
                see, d, j, off, mm = v.ask(P, D, look)
                ok = see & (d < far)
                self.seen[v.name] = ok
                k = np.flatnonzero(ok)
                if not len(k):
                    continue
                if not v.arm:
                    held |= np.bincount(own[k], minlength=len(Ps)) > 5
                X = P[k] @ v.T[:3, :3].T + v.T[:3, 3]
                nu = np.stack([-v.t[j[k]][:, 1], v.t[j[k]][:, 0]], 1)
                Jz = np.stack([nu[:, 0] * v.K[0, 0] / X[:, 2], nu[:, 1] * v.K[1, 1] / X[:, 2],
                               -(nu[:, 0] * v.K[0, 0] * X[:, 0] + nu[:, 1] * v.K[1, 1] * X[:, 1]) / X[:, 2] ** 2], 1)
                g = Jz @ v.T[:3, :3] * (mm[k] / SIGMA)[:, None]
                r = off[k] * mm[k] / SIGMA
                w = np.sqrt((1.0 if v.arm else 4.0) / (1 + (r / 2.0) ** 2))
                c = [3 * idx[k][:, a, None] + np.arange(3) for a in range(4)]
                x = [val[k][:, a, None] * g for a in range(4)]
                m = [np.ones((len(k), 12), bool)]
                if v.arm:
                    f = self.arm.index(v) + 1
                    for b in (0, f):
                        c.append(np.tile(n3 + 6 * b + np.arange(6), (len(k), 1)))
                        x.append(-np.c_[g, np.cross(P[k] - self.piv[b], g)])
                        m.append(np.repeat((held[own[k]] | (not held[self.n:].any()))[:, None], 6, 1))
                c, x = np.concatenate(c, 1), np.concatenate(x, 1) * w[:, None]
                n = np.repeat(np.arange(count, count + len(k)), c.shape[1])
                m = np.concatenate(m, 1)
                for a, b in ((rows, n), (cols, c.ravel()), (vals, x.ravel()), (free, m.ravel()), (res, r * w)):
                    a.append(b)
                count += len(k)
            A, b, all_ = np.zeros((N, N)), np.zeros(N), np.zeros((N, N))
            if count:
                rows, cols, vals, free = (np.concatenate(x) for x in (rows, cols, vals, free))
                J, F = (csr_matrix((vals * f, (rows, cols)), (count, N)) for f in (free, 1.0))
                A += (J.T @ J).toarray()
                if q == rounds - 1:
                    all_ = (F.T @ F).toarray() - A
                b -= J.T @ np.concatenate(res)
            for i, c in enumerate(self.cp):
                a, m = self.at[i], len(c)
                D2 = np.diff(np.eye(m), 2, axis=0)
                for k, s in ((0, 0.006), (1, 0.006), (2, 0.004)):
                    u = 3 * (a + np.arange(m)) + k
                    A[np.ix_(u, u)] += D2.T @ D2 / s ** 2
                    b[u] -= D2.T @ (D2 @ c[:, k]) / s ** 2
                t = np.diff(c, axis=0)  # no piece of a wire folds up or stretches where no line says so
                l = np.maximum(np.linalg.norm(t, axis=1), 1e-6)
                G = np.zeros((m - 1, m, 3))
                k = np.arange(m - 1)
                G[k, k], G[k, k + 1] = -t / l[:, None], t / l[:, None]
                G = G.reshape(m - 1, -1) / 0.002
                A[3 * a:3 * (a + m), 3 * a:3 * (a + m)] += G.T @ G
                b[3 * a:3 * (a + m)] -= G.T @ ((l - self.rest[i]) / 0.002)
                u = 3 * (a + np.arange(m)) + 2
                over = c[:, 2] - self.rad[i]
                w = np.where(over < 0, 1 / 0.0004 ** 2, 1 / LIE ** 2 / (1 + (over / LIE) ** 2))
                w = np.where(self.flat[i], 1 / 0.0003 ** 2, w)
                A[u, u] += w
                b[u] -= w * over
            sp = POSE * np.r_[0.4, np.ones(len(self.p) - 1)][:, None]
            u = np.arange(n3, N)
            sp = np.broadcast_to(1 / (sp * self.sure[:, None]) ** 2, self.p.shape)
            A[u, u] += sp.ravel()
            b[u] -= ((self.p - self.p0) * sp).ravel()
            self.A = A + all_  # how sure: here the arm's poses are as unsure as they are
            self.A[u, u] += (1 / (POSE * UNSURE) ** 2 - sp).ravel()
            A[np.arange(n3), np.arange(n3)] += 1 / 0.003 ** 2                # along the wire nothing holds a control point
            dx = np.linalg.solve(A, b)
            self.cp = [c + np.clip(dx[3 * a:3 * (a + len(c))].reshape(-1, 3), -0.02, 0.02) for a, c in zip(self.at, self.cp)]
            self.p = np.clip(self.p + dx[n3:].reshape(-1, 6), -LIMIT, LIMIT)
            M0 = np.linalg.inv(_turn(self.p[0], self.piv[0]))
            for f, v in enumerate(self.arm):
                v.T = v.T0 @ np.linalg.inv(_turn(self.p[f + 1], self.piv[f + 1])) @ M0

    def sd(self):
        """Of every sample, m: (its height, its place across the wire). Neighbours do not count as independent; the fixed
        cameras' own error is in it."""
        V = np.linalg.inv(self.A + np.diag(np.r_[np.full(3 * self.at[-1], 1 / 0.02 ** 2), np.zeros(self.p.size)]))
        out = []
        for a, B, P in zip(self.at, self.S, self.points()):
            m, D = B.shape[1], _direction(P)
            v = V[3 * a:3 * (a + m), 3 * a:3 * (a + m)].reshape(m, 3, m, 3)
            v = np.einsum("ij,jakb,ik->iab", B, v, B, optimize=True)
            v = np.stack([v[:, 2, 2], np.einsum("iaa->i", v) - np.einsum("ia,iab,ib->i", D, v, D)], 1)
            out.append(np.sqrt(6 * np.maximum(v, 0) + 0.0005 ** 2))
        return out


def _judge(fit, dist=0.003):
    """Of every sample of every curve: enough pictures show it, from two directions; and per curve what the pictures say of
    it."""
    P = np.concatenate(fit.points())
    D = np.concatenate([_direction(p) for p in fit.points()])
    seen = []
    for v in fit.views:
        s, d, j, _, mm = v.ask(P, D, np.concatenate(fit.look))
        ok = s & (d < dist)
        r = v.C - P
        n = len(v.wd)
        of = lambda x: np.where(ok, x[j] if n else 0, np.nan)
        seen.append((ok, s, r / np.linalg.norm(r, axis=1, keepdims=True), of(v.wd) * mm, of(np.abs(v.c)),
                     np.stack([of(c) for c in v.rgb.T], 1), of(v.page) == 1))
    hit, see, ray, wide, contrast, rgb, page = (np.array(x) for x in zip(*seen))
    arm = np.array([v.arm for v in fit.views])
    na = hit[arm].sum(0)
    ok = (hit[~arm].sum(0) > 0) & (hit.sum(0) > 1) | (na > 2) & (na > 0.3 * see[arm].sum(0))
    cos = np.einsum("aik,bik->iab", ray, ray)
    both = np.einsum("ai,bi->iab", hit, hit)
    two = (both & (cos < APART)).any((1, 2))
    at = np.cumsum([0] + [len(B) for B in fit.S])
    faint = np.full(len(P), np.nan)
    faint[hit.any(0)] = np.nanmedian(contrast[:, hit.any(0)], 0)
    miss = np.zeros(len(P), bool)  # a fixed camera looks there, would see such a line and has none
    for v in fit.views:
        if not v.arm:
            s, d, _, _, mm = v.ask(P)
            w = 2 * np.repeat(fit.rad, np.diff(at)) / mm
            miss |= s & (d > 0.005) & (np.nan_to_num(faint) * np.minimum(1, w / 3) > SHOWS) & v.clear(P)
    miss &= ~hit[~arm].any(0)
    out = []
    for a, b in zip(at[:-1], at[1:]):
        h = hit[:, a:b]
        ok[a:b] &= ~(cv2.blur(miss[a:b].astype(np.float32).reshape(-1, 1), (1, 9)).ravel() > 0.6)
        if h.sum(1).max(initial=0) >= 3:
            some = h.sum(1) >= max(3, 0.25 * h.sum(1).max())  # one reading a picture: a glint thins it, a shadow widens it
            r = float(np.median([np.median(wide[k, a:b][h[k]]) for k in np.flatnonzero(some)])) / 2
            c, col = float(np.nanmedian(contrast[:, a:b])), np.nanmedian(rgb[:, a:b].reshape(-1, 3), 0)
        else:
            r, c, col = 0.0, 0.0, np.zeros(3)
        out.append(dict(ok=ok[a:b], two=two[a:b], hit=h, r=r, contrast=c, faint=faint[a:b], colour=col,
                        page=page[:, a:b].sum(0) > 0.5 * np.maximum(h.sum(0), 1)))
    return out


def _no_wire(i, W, seam=()):
    """Why curve i of W (dicts with P, r, contrast) is none of the wires, or None."""
    w = W[i]
    P, r = w["P"], w["r"]
    L = _length(P)[-1]
    if 2 * r < THINNEST:
        return "thin"
    top = np.percentile(P[:, 2], 90) - r
    if w["page"].mean() > 0.7 and (top < 0.01 or P[:, 2].min() > r + 0.01):     # or afloat, with nothing that holds it
        return "print"
    if P[:, 2].max() > r + 0.015:
        return None
    if any(_beside(P, f[0]).mean() > 0.8 for f in seam):
        return "straight"
    l = Line(P[:, :2])
    if l.off(P[:, :2]) < max(0.001, 0.006 * L) and L > 0.03:  # with what lies on the same straight line: a seam, an edge
        Q = [o["P"][:, :2] for o in W if o is not w] + [f[0][:, :2] for f in seam]
        a = [l.along(q) for q in [P[:, :2]] + [q for q in Q if l.off(q) < 0.004 + 0.01 * np.abs(l.along(q)).max()]]
        if np.ptp(np.concatenate(a)) > SEAM:
            return "straight"
    if top > 0.004:
        return None
    q = P[:, :2]
    x = np.linalg.lstsq(np.c_[2 * q, np.ones(len(q))], (q ** 2).sum(1), rcond=None)[0]
    R = np.sqrt(max(x[2] + x[0] ** 2 + x[1] ** 2, 1e-12))
    on = lambda q: np.percentile(np.abs(np.linalg.norm(q - x[:2], axis=1) - R), 90) < 0.0012
    if R < 0.15 and L > 0.7 * R and on(q):  # with what lies on the same circle more than half of it: a disk's rim
        q = np.concatenate([o["P"][:, :2] for o in W if on(o["P"][:, :2])]) - x[:2]
        if len(np.unique(np.degrees(np.arctan2(q[:, 1], q[:, 0])) // 10)) > 20:
            return "circle"
    return None


def _shadow(i, W):
    """Which samples of curve i are the shadow of a standing curve of W, for one direction of light: fainter than what throws
    it, and either nearly all of curve i or all that the standing part throws (a shadow joined to the wire's own lying ends)."""
    w, none = W[i], np.zeros(len(W[i]["P"]), bool)
    P = w["P"]
    if np.percentile(P[:, 2], 90) > w["r"] + 0.004:
        return none
    g = np.arange(-2.0, 2.01, 0.1)
    U = np.stack(np.meshgrid(g, g), -1).reshape(-1, 2)
    U = U[np.linalg.norm(U, axis=1) > 0.15]
    a = P[np.linspace(0, len(P) - 1, min(60, len(P))).astype(int), :2]
    for o in W:
        up = np.maximum(o["P"][:, 2] - o["r"], 0)
        if o is w or up.max() < 0.006:
            continue
        k = np.linspace(0, len(up) - 1, min(80, len(up))).astype(int)
        c = o["P"][k][None, :, :2] + up[k][None, :, None] * U[:, None]
        d = np.linalg.norm(a[None, :, None] - c[:, None], axis=3)  # (light's direction, this curve's points, the shadow's)
        own, all_ = (d.min(2) < 0.004).mean(1), (d.min(1)[:, up[k] > 0.006] < 0.004).mean(1)
        for x in (own, all_):
            b = int(x.argmax())
            if x[b] < 0.8:
                continue
            S = c[b] if x is own else c[b][up[k] > 0.003]
            hit = cKDTree(S).query(P[:, :2])[0] < 0.004
            if hit.any() and np.nanmedian(w["faint"][hit]) < 0.95 * o["contrast"]:
                return hit
    return none


def solve(state, lines, log=None):
    """state: the build's state in front of the fit (plate, keys, plane, masks). lines: {view: [{"xy", "w", "c", "rgb"}]}. ->
    {"wires": [{"id", "P", "r", "cls" (0 measured, 1 a bridged gap, 2 assumed), "sd", "colour", "views"}], base frame, m (sd:
    mm), "poses": {arm frame: T_cam_base as the fit moved it, where enough of its lines say so}}."""
    say = log or (lambda *a: None)
    n, d = np.asarray(state["plane"][0], float), float(state["plane"][1])
    ex = np.cross([0, 1, 0], n)
    ex /= np.linalg.norm(ex)
    R, O = np.stack([ex, np.cross(n, ex), n], 1), -d * n                    # table's axes as columns; base = R q + O
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = R, O
    masks = state.get("masks") or {}
    keys = state.get("keys") or []
    if any(k.get("pose_ok") is not False for k in keys):
        keys = [k for k in keys if k.get("pose_ok") is not False]
    depth = state.get("median") or {}
    pictures = [(c + " plate", p, False, depth.get(c)) for c, p in sorted(state["plate"].items())]
    pictures += [(k["name"], k, True, None) for k in keys]
    views = [View(name, p, lines.get(name, []), masks.get(name, {}), M, arm, d) for name, p, arm, d in pictures]
    views = [v for v in views if len(v.xy)]
    V = np.asarray(state["V"], float) if state.get("V") is not None else np.zeros((0, 3))
    inside = _outline((V.reshape(-1, 3) - O) @ R)
    img, lying = {c + " plate": p.get("img") for c, p in state["plate"].items()}, []
    if all(i is not None for i in img.values()):
        views, lying = wirelay.settle(views, img, say)
    fixed, arm = [v for v in views if not v.arm], [v for v in views if v.arm]
    if len(views) < 2:
        return dict(wires=[], poses={})
    fit, flat = None, seams(views)
    for S, _, _ in flat:                                                    # what the arm's pictures share, without the seams
        lying = [tuple(v[a:b] for v in c) for c in lying for a, b in _runs(~_beside(c[0], S, 0.95)) if b - a > 4]
    say("seams", [(np.round(P[[0, -1], :2], 3).tolist()) for P, _, _ in flat])
    # the arm's poses, from what a fixed camera sees too
    def begin(curves):                                                      # what the arm's pictures share lies on the table
        fit = Fit(curves, views, flat)
        low = [np.any([_beside(P, c[0]) for c in lying], 0) if lying else np.zeros(len(P), bool) for P in fit.points()]
        for i in range(fit.n, len(low)):
            fit.lay(i, low[i])
        return fit, low
    for cap, rounds, reach in ((0.008, 6, (0.010, 0.004)), (0.005, 5, (0.006, 0.003))):
        curves = join(lying, [c for v in fixed for c in heights(v, views, cap, inside)])
        say("fixed", cap, len(curves), [round(_length(c[0])[-1] * 1000) for c in curves])
        if (curves or flat) and arm:
            p = fit.p if fit else 0.0
            fit, _ = begin(curves)
            fit.p = fit.p + p
            fit.run(rounds, reach)
            say("pose", np.round(fit.p[0, :3] * 1000, 1), np.round(np.degrees(fit.p[0, 3:]), 2))
    tried = set()
    for _ in range(ARMREF):  # what no fixed camera shows: from the arm frame that shows most of it
        left = {}
        for v in arm:
            if v.name in tried:
                continue
            q, g = v.rays(v.xy)
            todo = ~v.seam
            if curves:
                uv, z = v.project(np.concatenate([c[0] for c in curves]))
                d, k = cKDTree(uv).query(v.xy)
                todo &= d * z[k] / v.K[0, 0] > 0.005
            m = np.bincount(v.piece[todo], np.ones(todo.sum()), v.piece.max() + 1) * np.median(v.project(q)[1]) / v.K[0, 0] * 2
            left[v.name] = (m[m > 0.02].sum(), v, todo)
        k = max(left, key=lambda x: left[x][0]) if left else None
        if k is None or left[k][0] < SHORTEST:
            break
        tried.add(k)
        new = heights(left[k][1], views, cap, inside, left[k][2])
        say("  arm", k[:9], round(left[k][0], 3), len(new))
        curves = join(curves, new)
    if not curves:
        return dict(wires=[], poses={})
    pose, (fit, low) = fit, begin(curves)
    if pose:  # the poses found stay: what only the arm sees says little of where it is
        fit.p = fit.p0 = pose.p
        fit.sure = np.where(np.r_[99, [pose.seen[v.name].sum() for v in arm]] > 30, SURE, 1.0)
    fit.run(6, (0.005, 0.003))
    J, sd = _judge(fit), fit.sd()
    lays = []
    for i, (j, s, B) in list(enumerate(zip(J, sd, fit.S)))[fit.n:]:  # where the height can't be had: on the table
        P, r = B @ fit.cp[i], max(j["r"], 0.0005)
        known = j["two"] & (s[:, 0] < 0.003)  # an unsure height says nothing: the sure parts of the wire do
        lay = low[i] | ~j["two"] | ~known & (np.median(P[known if known.any() else slice(None), 2]) < HIGH)
        fit.rad[i] = r
        fit.lay(i, lay)
        lays.append(lay)
    fit.run(4, (0.004, 0.003))
    J, sd2 = _judge(fit), fit.sd()
    W = []
    for P, j, s1, s, lay, on in zip(fit.points()[fit.n:], J[fit.n:], sd[fit.n:], sd2[fit.n:], lays, low[fit.n:]):
        lay = lay | ~j["two"]
        j["ok"] &= inside(P) & (lay | (np.minimum(s1, s)[:, 0] < 0.003))       # up in the air, nobody knows how high
        for a, b in ((a + c, a + d) for a, b in _runs(j["ok"], int(GAP / STEP)) for c, d in _unfold(P[a:b])):
            cls = np.where(~j["ok"][a:b], 1, np.where((lay & ~(on & j["two"]))[a:b], 2, 0))
            P[a:b, 2] = np.maximum(P[a:b, 2], j["r"])
            known = (cls == 0) & (s[a:b, 1] < 0.004)
            cls[(cls == 0) & (s[a:b, 1] > 0.003)] = 2                       # its place is no better known than an assumed one's
            # assumed: only the rest of a measured one
            if _length(P[a:b])[-1] >= SHORTEST and known.sum() * STEP >= SHORTEST / 2:
                W.append(dict(P=P[a:b], r=j["r"], cls=cls, sd=np.where(cls == 2, s1[a:b, 1], s[a:b, 1]), contrast=j["contrast"],
                              faint=j["faint"][a:b], page=j["page"][a:b], colour=j["colour"],
                              views=[v.name for v, h in zip(views, j["hit"][:, a:b]) if h.mean() > 0.2]))
    dark = [_shadow(i, W) for i in range(len(W))]
    for w, k in zip(list(W), dark):                                         # a shadow joined to a wire is cut out of it
        if 0 < k.mean() <= 0.8:
            W += [dict(w, **{q: w[q][a:b] for q in ("P", "cls", "sd", "faint", "page")})
                  for a, b in _runs(~k) if (b - a) * STEP >= SHORTEST]
    why = [_no_wire(i, W, flat) if i >= len(dark) or not dark[i].any() else "shadow" for i in range(len(W))]
    for w, y in zip(W, why):
        say(y, "len", round(_length(w["P"])[-1] * 1000), "d", round(2000 * w["r"], 1), "c", round(w["contrast"]), "h",
            np.round(np.percentile(w["P"][:, 2], [0, 50, 100]) * 1000, 1), "cls", np.bincount(w["cls"], minlength=3),
            "at", np.round(w["P"][[0, -1], :2], 2).tolist(), len(w["views"]))
    out = [dict(id=i, P=np.round(w["P"] @ R.T + O, 5).tolist(), r=round(w["r"], 5), cls=w["cls"].tolist(), views=w["views"],
                sd=np.round(w["sd"] * 1000, 1).tolist(), colour=np.round(w["colour"]).astype(int).tolist())
           for i, w in enumerate(w for w, y in zip(W, why) if y is None)]
    back, sure = np.linalg.inv(M), dict(zip([v.name for v in arm], fit.sure[1:] < 1)) if pose else {}
    return dict(wires=out, poses={v.name: (v.T @ back).round(7).tolist() for v in arm if sure.get(v.name)})


def tube(P, r, sides=10):
    """A closed tube round the centre line P: (vertices, triangles seen anticlockwise from outside)."""
    P = np.asarray(P, float)
    P = P[np.r_[True, np.linalg.norm(np.diff(P, axis=0), axis=1) > 1e-7]]
    t = _direction(P)
    u = np.cross(t[0], np.eye(3)[np.abs(t[0]).argmin()])
    U = []
    for k in t:                                                             # carried along without turning about the wire
        u = u - (u @ k) * k
        u = u / np.linalg.norm(u)
        U.append(u)
    U = np.array(U)
    a = np.arange(sides) * 2 * np.pi / sides
    N = np.cos(a)[None, :, None] * U[:, None] + np.sin(a)[None, :, None] * np.cross(t, U)[:, None]
    V = np.r_[(P[:, None] + r * N).reshape(-1, 3), P[:1], P[-1:]]
    i, j = (x.ravel() for x in np.meshgrid(np.arange(len(P) - 1), np.arange(sides), indexing="ij"))
    A, B, e, k, m = i * sides + j, i * sides + (j + 1) % sides, np.arange(sides), len(V) - 2, (len(P) - 1) * sides
    f = (e + 1) % sides
    F = np.r_[np.c_[A, B, B + sides], np.c_[A, B + sides, A + sides], np.c_[0 * e + k, f, e],
              np.c_[0 * e + k + 1, m + e, m + f]]
    return V, F
