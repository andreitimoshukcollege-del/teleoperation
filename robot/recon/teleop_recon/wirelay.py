"""The arm camera's pictures laid on each other along the table, by their lines.

The arm camera's poses come from the joints and can be a few cm wrong, each picture's another way: a cable on the table then
lies side by side with itself, and no two pictures agree on its height. What lies on the table (cables, seams, tape) keeps its
shape from picture to picture, so each picture is shifted and turned along the table until its lines run on those of the others;
then all together, until the lines they share stand out in the fixed cameras' pictures too, which stay where they are. Lines of
what stands over the table fall elsewhere in every picture and find no partner. The shared lines are given back too: they are
the wires that lie, and the seams. A picture that sees one straight line only can still slide along it.
Everything is in the table's own frame (x, y on it, metres), motions are (x, y, degrees). No random numbers, no clock."""
import cv2
import numpy as np
from scipy.spatial import cKDTree

CELL = 0.002                    # m, of the maps
BINS = 12                       # directions of a line, 15 degrees each; a line counts in its own and the two beside it
FAR, TURN = 0.056, 5.0          # how far off a frame is looked for: m, degrees
STEP = 0.004                    # between a line's points on the table
SHARED = 3                      # a line in the pictures of so many frames lies on the table
ENOUGH = 0.10                   # m of such lines a frame needs to be placed
CLEAR = 0.7                     # all together: the next best place, APART from it, shows at most this part of the lines
APART = 0.012                   # m between two places
LOW = 0.002                     # the height the lines are taken at: half a cable
NEED = 0.015                    # m; poses less wrong than this (_wrong) stay as they are: the wires' own fit copes with them


def _turned(m, q, c):
    """Points q turned by m[2] (degrees) about c and shifted by m[:2]."""
    a = np.radians(m[2])
    return (q - c) @ np.array([[np.cos(a), np.sin(a)], [-np.sin(a), np.cos(a)]]) + c + m[:2]


def motion(m, c):
    """The same as a 4x4 matrix in the table's frame."""
    a, M = np.radians(m[2]), np.eye(4)
    M[:2, :2] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]
    M[:2, 3] = c - M[:2, :2] @ c + m[:2]
    return M


class _Map:
    """How many pictures have a line of this direction through this cell of the table."""

    def __init__(self, lo, hi, wide):
        self.lo = np.asarray(lo, float) - FAR - 0.05
        self.w, self.h = (int(np.ceil(v / CELL)) for v in np.asarray(hi, float) + FAR + 0.05 - self.lo)
        self.n = np.zeros(BINS * self.w * self.h, np.int16)
        r = int(round(wide / CELL))
        y, x = np.mgrid[-r:r + 1, -r:r + 1]
        self.disc = np.stack([x, y], -1)[x * x + y * y <= r * r + 1]

    def cells(self, q, b):
        i = np.round((q - self.lo) / CELL).astype(np.int64)
        ok = ((i > 1) & (i < [self.w - 2, self.h - 2])).all(-1)
        return (b * self.h + np.where(ok, i[..., 1], 0)) * self.w + np.where(ok, i[..., 0], 0), ok

    def lines(self, q, b):
        q = (q[:, None] + self.disc[None] * CELL).reshape(-1, 2)
        k, ok = zip(*(self.cells(q, np.repeat((b + s) % BINS, len(self.disc))) for s in (-1, 0, 1)))
        return np.unique(np.concatenate(k)[np.concatenate(ok)])


def _place(table, v, reach, step, turns, enough, every=1):
    """The motion of picture v near its present one with the most agreement, how much that is (m of line)."""
    s = np.arange(-reach, reach + step / 2, step)
    s = np.stack(np.meshgrid(s, s), -1).reshape(-1, 2)
    o = np.round(s / CELL).astype(np.int64) @ [1, table.w]
    q, b, l = v["q"][::every], v["b"][::every], v["l"][::every]
    first = np.flatnonzero(np.r_[True, np.diff(l) != 0])
    size = np.diff(np.r_[first, len(l)])
    m, r = [], []
    for a in turns:
        i, ok = table.cells(_turned((*v["m"][:2], v["m"][2] + a), q, v["c"]), b)
        n = np.minimum(table.n[(i[None] + o[:, None]) % len(table.n)], enough) * ok[None] / enough
        part = np.add.reduceat(n, first, axis=1) / size                     # by the line: chance finds pieces only
        r.append((np.maximum(part - 0.5, 0) * size).sum(1) * 2 * STEP * every)
        m.append(np.c_[v["m"][:2] + s, np.full(len(s), v["m"][2] + a)])
    m, r = np.concatenate(m), np.concatenate(r)
    k = int((r - 0.008 * ((m[:, :2] ** 2).sum(1) / 0.02 ** 2 + (m[:, 2] / 2) ** 2)).argmax())
    return m[k], float(r[k])


def runs(ok, gap=0):
    """[start, end) of the stretches where ok holds; holes of up to gap entries are taken in."""
    i = np.flatnonzero(ok)
    cut = np.flatnonzero(np.diff(i) > gap + 1)
    return list(zip(np.r_[i[:1], i[cut + 1]], np.r_[i[cut], i[-1:]] + 1))


def _now(v):
    """Picture v's points and the directions across its lines, moved."""
    t = v["t"] / np.maximum(np.linalg.norm(v["t"], axis=1, keepdims=True), 1e-9)
    return _turned(v["m"], v["q"], v["c"]), _turned((0, 0, v["m"][2]), np.c_[-t[:, 1], t[:, 0]], np.zeros(2))


def _wrong(V):
    """How wrong the pictures' poses are against each other: what four of five of them move less than, across their lines."""
    mid = np.concatenate([v["q"] for v in V]).mean(0)
    all_ = np.median([_turned(v["m"], mid[None], v["c"])[0] - mid for v in V], 0)
    return np.percentile([np.median(np.abs(((p - v["q"] - all_) * n).sum(1))) for v, (p, n) in ((v, _now(v)) for v in V)], 80)


def _together(good, rounds=6):
    """Draws each picture's lines onto the mean of the others' beside them, by least squares, and gives back the lines that
    enough pictures share, each once: [(k (n,) its points among all the pictures', in order, place, direction across, mean of
    the contrast's signs, in how many pictures)]."""
    own = np.repeat(np.arange(len(good)), [len(v["q"]) for v in good])
    for k in range(rounds + 1):
        P, N = (np.concatenate(x) for x in zip(*(_now(v) for v in good)))
        F = np.c_[P, np.c_[N[:, 0] ** 2 - N[:, 1] ** 2, 2 * N[:, 0] * N[:, 1]] * 0.012]     # near: beside, alike in direction
        d, j = cKDTree(F).query(F, k=40, distance_upper_bound=0.006 if k < 3 else 0.004)
        ok = np.isfinite(d)
        j = np.where(ok, j, 0)
        other = ok & (own[j] != own[:, None])
        to = (((P[j] - P[:, None]) * N[:, None]).sum(2) * other).sum(1) / np.maximum(other.sum(1), 1)
        o = np.sort(np.where(other, own[j], -1), 1)
        many = ((np.diff(o, axis=1) > 0) & (o[:, 1:] >= 0)).sum(1) + (o[:, 0] >= 0) + 1
        if k == rounds:
            break
        for i, v in enumerate(good):
            u = np.flatnonzero((own == i) & (many >= SHARED))
            if len(u) * STEP < ENOUGH / 2:
                continue
            c = v["c"] + v["m"][:2]
            A = np.c_[N[u], ((P[u] - c) * np.c_[N[u, 1], -N[u, 0]]).sum(1)]
            w = 1 / (1 + (to[u] / 0.0015) ** 2)
            x = np.linalg.solve((A * w[:, None]).T @ A + np.diag([1.0, 1.0, 0.01]), (A * w[:, None]).T @ to[u])
            v["m"] = v["m"] + np.r_[x[:2], np.degrees(x[2])]
    sign = (np.sign(np.concatenate([v["contrast"] for v in good]))[j] * ok).sum(1) / np.maximum(ok.sum(1), 1)
    line = np.concatenate([v["l"] for v in good])
    each = [i[a:b] for i in np.split(np.arange(len(P)), np.flatnonzero(np.diff(own * 100000 + line)) + 1)
            for a, b in runs(many[i] >= SHARED, 2)]
    have, out = np.zeros((0, 4)), []
    for i in sorted(each, key=lambda i: -len(i)):
        new = cKDTree(have).query(F[i])[0] > 0.006 if len(have) else np.ones(len(i), bool)
        for a, b in runs(new, 1):
            if b - a >= 5:
                u = i[a:b]
                have = np.r_[have, F[u]]
                out.append((u, P[u] + N[u] * to[u, None], N[u], sign[u], many[u]))
    return out


def _seen(v, P, N, c):
    """How well lines at P (..., 2; across: N) stand out in a fixed camera's picture there, 0 .. 1; a line that is darker than
    the table in all of the arm's pictures (c near -1) or brighter (near 1) must be so here, another (a seam) may be either."""
    A, b = v["K"] @ v["T"][:3, :2], v["K"] @ (v["T"][:3, 2] * LOW + v["T"][:3, 3])
    p, n = P @ A.T + b, (P + N * 0.002) @ A.T + b
    z = np.maximum(p[..., 2:], 1e-3)
    p, n = p[..., :2] / z, n[..., :2] / np.maximum(n[..., 2:], 1e-3)
    n = (n - p) / np.maximum(np.linalg.norm(n - p, axis=-1, keepdims=True), 1e-6) * v["beside"]
    g, see = [], z[..., 0] > 0.05
    for s in (0, -1, 1):
        i = np.round(p + s * n).astype(np.int64)
        ok = ((i >= 0) & (i < v["grey"].shape[::-1])).all(-1)
        i = np.where(ok, i[..., 1] * v["grey"].shape[1] + i[..., 0], 0)
        see &= ok & v["free"].ravel()[i]
        g.append(v["grey"].ravel()[i])
    dark, light = np.minimum(g[1], g[2]) - g[0], g[0] - np.maximum(g[1], g[2])
    out = np.where(c < -0.6, dark, np.where(c > 0.6, light, np.maximum(dark, light)))
    return np.where(see, np.clip(out / 12, 0, 1), 0)


def _tie(lines, start, fixed):
    """Where all together stand out best in the fixed cameras' pictures: (motion about the lines' middle, how much of them
    stands out there, how much at the best place elsewhere)."""
    P, N, C, W = (np.concatenate([x[k][::2] for x in lines]) for k in (1, 2, 3, 4))
    W = W - SHARED + 1.0
    mid = P.mean(0)
    b = np.floor((np.degrees(np.arctan2(N[:, 1], N[:, 0])) % 180) / 30).astype(int)
    piece = np.unique(np.round(P / 0.03).astype(int) @ [1, 1000] * 10 + b, return_inverse=True)[1].ravel()
    o = np.argsort(piece, kind="stable")
    P, N, C, W, first = P[o], N[o], C[o], W[o], np.flatnonzero(np.r_[True, np.diff(piece[o]) != 0])
    size = np.add.reduceat(W, first)

    def look(at, reach, step, turns):
        """Motions round `at`; how much of the lines stands out there; how much of it in pieces of 3 cm that mostly do."""
        g = np.arange(-reach, reach + step / 2, step)
        g = at[:2] + np.stack(np.meshgrid(g, g), -1).reshape(-1, 2)
        m, r, h = [], [], []
        for a in at[2] + turns:
            p, n = _turned((0, 0, a), P, mid) + g[:, None], _turned((0, 0, a), N, np.zeros(2))
            e = [_seen(v, p, n, C) * W for v in fixed]
            m.append(np.c_[g, np.full(len(g), a)])
            r.append(sum(x.sum(1) for x in e) / W.sum())
            h.append(sum(np.maximum(np.add.reduceat(x, first, axis=1) - 0.5 * size, 0).sum(1) for x in e) * 2 / W.sum())
        m = np.concatenate(m)
        far = 0.02 * (((m[:, :2] - start[:2]) ** 2).sum(1) / 0.03 ** 2 + ((m[:, 2] - start[2]) / 3) ** 2)
        return m, np.concatenate(r) - far, np.concatenate(h) - far

    m, r, _ = look(start, FAR, 0.004, np.arange(-TURN, TURN + 0.1))
    best = []
    while len(best) < 6:                                                    # the six best places, looked at closely
        k = int(r.argmax())
        r[np.hypot(*(m[:, :2] - m[k, :2]).T) <= APART] = -np.inf
        n, _, h = look(m[k], 0.006, 0.001, np.arange(-1, 1.1, 0.5))
        best.append((float(h.max()), *n[int(h.argmax())]))
    best.sort(reverse=True)
    at = np.array(best[0][1:])
    return at, best[0][0], max([p[0] for p in best if np.hypot(*(p[1:3] - at[:2])) > APART] + [0.0])


def lay(views, fixed, log=None):
    """views: the arm's pictures, [dict(name, q (n, 2) its lines' points as they fall on the table, m, one every STEP, t (n, 2)
    the line's direction there, l (n,) which line, ascending, c (n,) its contrast)]; fixed: the fixed cameras', [dict(grey
    (h, w), free (h, w) bool, K, T (camera from table), beside (px))].
    -> ({name: 4x4 motion} for the pictures that found their place, None where the poses need no help or nothing can be said;
    is all of it tied to the fixed cameras?; the lines they share, [([(name, point) of each point], place (n, 2))])."""
    say = log or (lambda *a: None)
    V = [dict(v, i=np.arange(len(v["q"]))) for v in views if len(v["q"]) * STEP >= ENOUGH]
    if len(V) < SHARED:
        return None, False, []
    q = np.concatenate([v["q"] for v in V])
    lo, hi = np.percentile(q, 2, axis=0) - 0.05, np.percentile(q, 98, axis=0) + 0.05
    for v in V:
        ok = ((v["q"] > lo) & (v["q"] < hi)).all(1)
        q, t, l, c, i = (v[k][ok] for k in "qtlci")
        b = np.floor((np.degrees(np.arctan2(t[:, 1], t[:, 0])) % 180) / (180 / BINS)).astype(np.int64) % BINS
        v.update(q=q, t=t, l=l, contrast=c, i=i, b=b, c=q.mean(0) if len(q) else q, m=np.zeros(3))
    V = sorted((v for v in V if len(v["q"]) * STEP >= ENOUGH), key=lambda v: -len(v["q"]))
    for k, (wide, reach, step, turns, every) in enumerate(((0.006, FAR, 0.004, np.arange(-TURN, TURN + 0.1), 2),
                                                           (0.006, 0.024, 0.004, np.arange(-2, 2.1), 1),
                                                           (0.004, 0.012, 0.002, np.arange(-1, 1.1, 0.5), 1),
                                                           (0.002, 0.006, 0.002, np.arange(-0.6, 0.7, 0.3), 1))):
        table = _Map(lo, hi, wide)
        for v in V if k else []:
            v["at"] = table.lines(_turned(v["m"], v["q"], v["c"]), v["b"])
            table.n[v["at"]] += 1
        for i, v in enumerate(V):                                           # each against all the others, as they lie by now
            if k:
                table.n[v["at"]] -= 1
            if k or i:
                was = v["m"]
                v["m"], v["r"] = _place(table, v, reach, step, turns, min(SHARED, 1 + k) if k else 1, every)
                v["calm"] = np.abs(v["m"] - was)[:2].max() < reach - step / 2       # one still on its way has found no place
            v["at"] = table.lines(_turned(v["m"], v["q"], v["c"]), v["b"])
            table.n[v["at"]] += 1
        if k == 1:
            wrong = _wrong(V)
            say(f"  the arm camera's poses are {1000 * wrong:.0f} mm off against each other")
            if wrong < NEED:
                return None, False, []
    good = [v for v in V if v["calm"] and v["r"] >= ENOUGH]
    lines = _together(good) if len(good) >= SHARED else []
    metres = sum(len(x[0]) for x in lines) * STEP
    say(f"  {len(good)} of {len(views)} pictures laid on each other, {metres:.1f} m of lines shared")
    if not lines:
        return {}, False, []
    mid = np.concatenate([x[1][::2] for x in lines]).mean(0)
    at = -np.r_[np.mean([_turned(v["m"], mid[None], v["c"])[0] - mid for v in good], 0), np.mean([v["m"][2] for v in good])]
    tied = False                                                            # else the mean of their poses stays where it is
    if fixed:
        to, most, rest = _tie(lines, at, fixed)
        tied = most >= 0.05 and rest <= CLEAR * most
        say(f"  {np.round((to - at)[:2] * 1000)} mm, {to[2] - at[2]:+.1f} deg beside the fixed cameras' pictures: {most:.2f} "
            f"of their lines stand out there, elsewhere {rest:.2f}: {'put right' if tied else 'left out'}")
        at = to if tied else at
    G = motion(at, mid)
    name = np.concatenate([np.full(len(v["i"]), n) for n, v in enumerate(good)])
    point = np.concatenate([v["i"] for v in good])
    return ({v["name"]: G @ motion(v["m"], v["c"]) for v in good}, tied,
            [([(good[name[u]]["name"], int(point[u])) for u in x[0]], _turned(at, x[1], mid)) for x in lines])


def settle(views, img, log=None):
    """The solver's pictures (wires.View; img: {name: the fixed cameras' colour pictures}) with the arm camera's poses put right
    where they are too wrong for its fit -> (the pictures to use, the lines on the table that at least SHARED of them agree on,
    as curves [(P (n, 3), look (n, 4), width (n,), m)]). A picture that found no place is left out then, and all of the arm's
    are where nothing ties them to the fixed cameras: their common error is as large. Poses good enough stay, giving nothing."""
    say = log or (lambda *a: None)
    given, fixed, by = [], [v for v in views if not v.arm], {v.name: v for v in views}
    for v in views:
        if not v.arm or not len(v.xy):
            continue
        q, g = v.rays(v.xy)
        q = q[:, :2] + g[:, :2] * LOW
        ok = (g[:, 2] > 0) & (np.linalg.norm(g[:, :2], axis=1) < 2.5) & (np.abs(q - [0.2, 0]) < 1).all(1)
        x = []
        for p in np.unique(v.piece[ok]):
            i = np.flatnonzero((v.piece == p) & ok)
            s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(q[i], axis=0), axis=1))]
            if len(i) > 3 and s[-1] > 0.012:
                j = np.unique(np.searchsorted(s, np.arange(0, s[-1], STEP)))
                t = q[i[np.minimum(j + 3, len(i) - 1)]] - q[i[np.maximum(j - 3, 0)]]
                x.append((q[i[j]], t, np.full(len(j), p), v.c[i[j]], i[j]))
        if x:
            given.append(dict(zip("qtlcp", (np.concatenate(k) for k in zip(*x))), name=v.name))
    grey = [cv2.GaussianBlur(np.asarray(img[v.name], np.float32).mean(2), (0, 0), 0.7) for v in fixed]
    moved, tied, lines = lay(given, [dict(grey=g, free=v.free, K=v.K, T=v.T0, beside=4.0) for g, v in zip(grey, fixed)], say)
    if moved is None:
        return views, []
    if not tied:
        return fixed, []
    for k, M in moved.items():
        by[k].T0 = by[k].T = by[k].T0 @ np.linalg.inv(M)
    point, curves = {g["name"]: g["p"] for g in given}, []
    for at, P in lines:
        P = np.c_[P, np.full(len(P), LOW)]
        j = [(by[k], point[k][i]) for k, i in at]
        width = [v.wd[i] * v.project(p[None])[1][0] / v.K[0, 0] for (v, i), p in zip(j, P)]
        curves.append((P, np.array([v.look[i] for v, i in j]), np.array(width)))
    return [v for v in views if not v.arm or v.name in moved], curves
