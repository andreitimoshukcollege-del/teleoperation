"""The arm camera's pictures laid on each other along the table, by their lines.

The arm camera's poses come from the joints and can be a few cm wrong, each picture's another way: a cable on the table then
lies side by side with itself, and no two pictures agree on its height. What lies on the table (cables, seams, tape) keeps its
shape from picture to picture, so each is shifted and turned along the table until its lines run on those of most others; then
all together, until the lines they share run on the strips in the fixed cameras' pictures, where the depth of those shows the
table itself. What stands over the table falls elsewhere in every picture and finds no partner. The shared lines are given back
too: the wires that lie, and the seams. A picture that sees one straight line only can still slide along it. All in the table's
own frame (x, y on it, metres), motions are (x, y, degrees). No random numbers, no clock."""
import cv2
import numpy as np
from scipy.ndimage import maximum_filter
from scipy.spatial import cKDTree

LO, HI = np.array([-0.3, -0.7]), np.array([0.9, 0.7])       # the part of the table looked at: the scan and 14 cm round it
CELL, BINS = 0.002, 12          # the maps: m; directions of a line, 15 degrees each (it counts in those beside too)
STEP = 0.004                    # m between a line's points on the table
LOW = 0.002                     # m: the height the lines are taken at, half a cable
AGREE = 0.40                    # of the lines two others have too, chance taken off: more, and the poses are good enough
SHARED = 3                      # a line in so many pictures lies on the table
ENOUGH = 0.10                   # m of such lines a picture needs to be placed
BARE = 0.012                    # m: a fixed camera's depth so near the table's is the table
CLEAR = 0.80                    # the next best place, 12 mm or more off, may fit the fixed cameras at most this well
FAR = 0.056                     # m a picture may be off
ROUNDS = ((0.006, FAR, 0.004, np.arange(-5, 5.1), 1, 2),        # beside: within so many m; looked for: how far, in steps, turns
          (0.006, 0.024, 0.004, np.arange(-2, 2.1), 2, 1),      # ...; how many must have a line there; every so many'th point
          (0.004, 0.012, 0.002, np.arange(-1, 1.1, 0.5), 6, 1),  # six: or a few keep a second copy of a line
          (0.002, 0.006, 0.002, np.arange(-0.6, 0.7, 0.3), 6, 1))


def _turned(m, q, c):
    """Points q turned by m[2] (degrees) about c and shifted by m[:2]."""
    a = np.radians(m[2])
    return (q - c) @ np.array([[np.cos(a), np.sin(a)], [-np.sin(a), np.cos(a)]]) + c + m[:2]


def motion(m, c):
    """The same as a 4x4 matrix in the table's frame."""
    M = np.eye(4)
    M[:2, :2] = _turned((0, 0, m[2]), np.eye(2), 0).T
    M[:2, 3] = c - M[:2, :2] @ c + m[:2]
    return M


def runs(ok, gap=0):
    """[start, end) of the stretches where ok holds; holes of up to gap entries are taken in."""
    i = np.flatnonzero(ok)
    cut = np.flatnonzero(np.diff(i) > gap + 1)
    return list(zip(np.r_[i[:1], i[cut + 1]], np.r_[i[cut], i[-1:]] + 1))


class _Map:
    """How many pictures have a line of this direction beside this place of the table."""

    def __init__(self, wide):
        self.w, self.h = np.ceil((HI - LO) / CELL).astype(int)
        self.n = np.zeros(BINS * self.w * self.h, np.float32)
        r = int(round(wide / CELL))
        y, x = np.mgrid[-r:r + 1, -r:r + 1]
        self.disc = np.stack([x, y], -1)[x * x + y * y <= r * r + 1]

    def at(self, q, b):
        i = np.round((q - LO) / CELL).astype(np.int64)
        ok = ((i > 1) & (i < [self.w - 2, self.h - 2])).all(-1)
        return (b * self.h + np.where(ok, i[..., 1], 0)) * self.w + np.where(ok, i[..., 0], 0), ok

    def add(self, v, by=1):
        q = (_turned(v["m"], v["q"], v["c"])[:, None] + self.disc[None] * CELL).reshape(-1, 2)
        k, ok = zip(*(self.at(q, np.repeat((v["b"] + s) % BINS, len(self.disc))) for s in (-1, 0, 1)))
        self.n[np.unique(np.concatenate(k)[np.concatenate(ok)])] += by

    def show(self, v, img, depth=None):
        """How much of a strip in each direction a fixed camera's picture has there. Only where its depth (K, T, metres) shows
        the table itself: what is in the air falls elsewhere on the table than it is."""
        def laid(im, K, T, how=cv2.INTER_LINEAR):
            to = K @ np.c_[T[:3, :2] * CELL, T[:3, :3] @ [*LO, LOW] + T[:3, 3]]
            return cv2.warpPerspective(np.asarray(im, np.float32), to, (self.w, self.h), flags=how | cv2.WARP_INVERSE_MAP), to
        ok = cv2.erode((laid(v.free, v.K, v.T0)[0] > 0.99).astype(np.uint8), np.ones((9, 9), np.uint8))
        if depth is not None:
            z, (_, _, by) = laid(depth[2], *depth[:2], cv2.INTER_NEAREST)
            y, x = np.mgrid[:self.h, :self.w]
            ok &= cv2.erode((np.abs(z - by[0] * x - by[1] * y - by[2]) < BARE).astype(np.uint8), np.ones((5, 5), np.uint8))
        g = cv2.GaussianBlur(laid(np.asarray(img, np.float32).mean(2), v.K, v.T0)[0], (0, 0), 1.2)
        xx, yy, xy = (cv2.Sobel(g, cv2.CV_32F, *k, ksize=1, scale=by) for *k, by in ((2, 0, 1), (0, 2, 1), (1, 1, 0.25)))
        a = (np.arange(BINS)[:, None, None] + 0.5) * np.pi / BINS
        got = np.abs(np.cos(a) ** 2 * xx + 2 * np.sin(a) * np.cos(a) * xy + np.sin(a) ** 2 * yy) * 0.12
        self.n = np.maximum(self.n, (np.minimum(got, 1) * ok).ravel())

    def place(self, v, reach, step, turns, enough, every=1, least=0.5):
        """Moves picture v to where most metres of its lines have enough others beside them; gives the six best places."""
        s = np.arange(-reach, reach + step / 2, step)
        s = np.stack(np.meshgrid(s, s), -1).reshape(-1, 2)
        o = np.round(s / CELL).astype(np.int64) @ [1, self.w]
        q, b, l = v["q"][::every], v["b"][::every], v["l"][::every]
        first = np.flatnonzero(np.r_[True, np.diff(l) != 0])
        size, m, r = np.diff(np.r_[first, len(l)]), [], []
        for a in turns:
            i, ok = self.at(_turned((*v["m"][:2], v["m"][2] + a), q, v["c"]), b)
            n = np.minimum(self.n[(i[None] + o[:, None]) % len(self.n)], enough) * ok[None] / enough
            part = np.add.reduceat(n, first, axis=1) / size                 # by the line: chance finds pieces only
            r.append((np.maximum(part - least, 0) * size).sum(1) / (1 - least) * STEP * every)
            m.append(np.c_[v["m"][:2] + s, np.full(len(s), v["m"][2] + a)])
        m, r = np.concatenate(m), np.concatenate(r)
        top = np.flatnonzero(r == maximum_filter(r.reshape(len(turns), int(len(s) ** 0.5), -1), 3).ravel())
        near = r - 0.008 * ((m[:, :2] ** 2).sum(1) / 0.02 ** 2 + (m[:, 2] / 2) ** 2)            # better near than far
        k = int(near.argmax())
        v["calm"] = np.abs(m[k] - v["m"])[:2].max() < reach - step / 2      # one still on its way has found no place
        v["m"], v["r"], v["near"] = m[k], float(r[k]), float(near[k])
        return m[top[np.argsort(-r[top], kind="stable")[:6]]]


def _together(V):
    """Draws each picture's lines onto the mean of the others' beside them, by least squares, and gives back the lines that
    enough pictures share, each once: [(its points' numbers among all the pictures', in order, their places, across)]."""
    own = np.repeat(np.arange(len(V)), [len(v["q"]) for v in V])
    for k in range(7):
        P = np.concatenate([_turned(v["m"], v["q"], v["c"]) for v in V])
        N = np.concatenate([_turned((0, 0, v["m"][2]), v["n"], 0) for v in V])
        F = np.c_[P, np.c_[N[:, 0] ** 2 - N[:, 1] ** 2, 2 * N[:, 0] * N[:, 1]] * 0.012]     # near: beside, alike in direction
        d, j = cKDTree(F).query(F, k=40, distance_upper_bound=0.004)
        ok = np.isfinite(d)
        j, who = np.where(ok, j, 0), np.zeros((len(P), len(V)), bool)
        who[np.nonzero(ok)[0], own[j[ok]]] = True
        other, many = ok & (own[j] != own[:, None]), who.sum(1)
        to = (((P[j] - P[:, None]) * N[:, None]).sum(2) * other).sum(1) / np.maximum(other.sum(1), 1)
        for i, v in enumerate(V if k < 6 else []):
            u = (own == i) & (many >= SHARED)
            A = np.c_[N[u], ((P[u] - v["c"] - v["m"][:2]) * np.c_[N[u, 1], -N[u, 0]]).sum(1)]
            w = 1 / (1 + (to[u] / 0.0015) ** 2)
            x = np.linalg.solve((A.T * w) @ A + np.diag([1.0, 1.0, 0.01]), (A.T * w) @ to[u])
            v["m"] = v["m"] + [*x[:2], np.degrees(x[2])]
    line = own * 100000 + np.concatenate([v["l"] for v in V])
    each = [i[a:b] for i in np.split(np.arange(len(P)), np.flatnonzero(np.diff(line)) + 1)
            for a, b in runs(many[i] >= SHARED, 2)]
    have, out = np.full((1, 4), 9.0), []
    for i in sorted(each, key=lambda i: -len(i)):
        for a, b in runs(cKDTree(have).query(F[i])[0] > 0.006, 1):
            if b - a >= 5:
                k = i[a:b]
                have = np.r_[have, F[k]]
                out.append((k, P[k] + N[k] * to[k, None], N[k]))
    return out


def _bins(n):
    return np.floor(np.degrees(np.arctan2(n[:, 1], n[:, 0])) % 180 / (180 / BINS)).astype(np.int64) % BINS


def _flat(v):
    """The lines of picture v (wires.View) as they fall on the table: q points, STEP apart, n across, b its bin, l which line,
    i which of the picture's points."""
    q, g = v.rays(v.xy)
    q = q[:, :2] + g[:, :2] * LOW
    ok, x = (g[:, 2] > 0) & ((q > LO + FAR) & (q < HI - FAR)).all(1), [np.zeros((0, 6))]
    for p in np.unique(v.piece[ok]):
        i = np.flatnonzero((v.piece == p) & ok)
        s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(q[i], axis=0), axis=1))]
        if len(i) > 3 and s[-1] > 0.012:
            j = np.unique(np.searchsorted(s, np.arange(0, s[-1], STEP)))
            t = q[i[np.minimum(j + 3, len(i) - 1)]] - q[i[np.maximum(j - 3, 0)]]
            t /= np.maximum(np.linalg.norm(t, axis=1, keepdims=True), 1e-9)
            x.append(np.c_[q[i[j]], -t[:, 1], t[:, 0], 0 * j + p, i[j]])
    x = np.concatenate(x)
    return dict(v=v, q=x[:, :2], n=x[:, 2:4], b=_bins(x[:, 2:4]), l=x[:, 4].astype(int), i=x[:, 5].astype(int),
                m=np.zeros(3), c=x[:, :2].mean(0) if len(x) else np.zeros(2))


def settle(views, img, depth, log=None):
    """The solver's pictures (wires.View) with the arm camera's poses put right where they are too wrong for its fit -> (the
    pictures to use, the lines on the table that at least SHARED of them agree on, as curves [(P (n, 3), look (n, 4), width
    (n,), m)]). A picture that found no place is left out then, and all of the arm's are where the lines they share have no
    clear place in the fixed cameras' pictures: their common error is as large. Poses good enough stay, giving nothing."""
    say, V, fixed = log or (lambda *a: None), [_flat(v) for v in views if v.arm], [v for v in views if not v.arm]
    V = sorted((v for v in V if len(v["q"]) * STEP >= ENOUGH), key=lambda v: -len(v["q"]))
    if len(V) < SHARED:                                                     # nobody can tell whether their poses are right
        return fixed, []
    table = _Map(0.004)
    for v in V:
        table.add(v)
    on = lambda own, *by: np.mean(np.concatenate([np.clip((table.n[table.at(v["q"] + s, v["b"])[0]] - own) / 2, 0, 1)
                                                  for v in V for s in by]))
    chance = on(0, (0.024, 0), (-0.024, 0), (0, 0.024), (0, -0.024))        # so many lie on two others' beside their place
    agree = (on(1, (0, 0)) - chance) / (1 - chance)
    say(f"  the arm camera's poses: {agree:.2f} of the lines on two others', chance ({chance:.2f}) taken off")
    if agree > AGREE:
        return views, []
    for k, (wide, *how, many, every) in enumerate(ROUNDS):
        table = _Map(wide)
        for v in V if k else []:
            table.add(v)
        for v in V:                                                         # each against all the others, as they lie by now
            if k:
                table.add(v, -1)
            table.place(v, *how, min(many, (len(V) + 1) // 2), every)
            table.add(v)
    good = [v for v in V if v["calm"] and v["r"] >= ENOUGH]
    lines = _together(good) if len(good) >= SHARED else []
    if not lines:
        return fixed, []
    table = _Map(0.004)                                                     # what the fixed cameras see there
    for v in fixed:
        table.show(v, img[v.name], depth.get(v.name))
    q, n = (np.concatenate([x[k] for x in lines]) for k in (1, 2))
    c, piece = q.mean(0), np.concatenate([1000 * k + np.arange(len(x[0])) // 12 for k, x in enumerate(lines)])
    back = -np.mean([[*_turned(v["m"], c[None], v["c"])[0] - c, v["m"][2]] for v in good], 0)     # as the poses had it
    all_ = dict(q=q, b=_bins(n), l=piece, c=c, m=back)
    tops = [dict(all_, m=m) for m in table.place(all_, FAR, 0.004, np.arange(-5, 5.1), 1, least=0.3)]
    calm = all_["calm"]
    for x in tops:                                                          # each looked at closer, then compared
        table.place(x, 0.006, 0.002, np.arange(-1.5, 1.6, 0.5), 1, least=0.3)
    all_ = max(tops, key=lambda x: x["near"])
    other = max([x["r"] for x in tops if np.hypot(*(x["m"] - all_["m"])[:2]) > 0.012], default=0.0)
    say(f"  {len(good)} of {len(V)} pictures laid on each other, {len(q) * STEP:.1f} m of lines shared; the fixed cameras' "
        f"pictures: {all_['r']:.2f} m fit, elsewhere {other:.2f}; all {1000 * all_['m'][0]:.0f} {1000 * all_['m'][1]:.0f} mm "
        f"{all_['m'][2]:+.1f} deg, calm {calm}")
    if other > CLEAR * all_["r"] or not calm or all_["r"] < ENOUGH:
        return fixed, []
    G, curves = motion(all_["m"], c), []
    for v in good:
        v["v"].T0 = v["v"].T = v["v"].T0 @ np.linalg.inv(G @ motion(v["m"], v["c"]))
    of, i = [v["v"] for v in good for _ in v["q"]], np.concatenate([v["i"] for v in good])
    for at, P, _ in lines:
        P = np.c_[P, np.full(len(P), LOW)] @ G[:3, :3].T + G[:3, 3]
        curves.append((P, np.array([of[u].look[i[u]] for u in at]), np.array(
            [of[u].wd[i[u]] * of[u].project(p[None])[1][0] / of[u].K[0, 0] for u, p in zip(at, P)])))
    return fixed + [v["v"] for v in good], curves
