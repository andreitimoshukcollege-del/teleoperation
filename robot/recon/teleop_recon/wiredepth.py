"""How far away the wires of a picture are (ADR 0040): each line of a fixed picture gets one distance at every point.

A line says where a wire runs across its picture, never how far away. For every point 640 distances are priced at once: what lines
the other fixed picture and the arm's pictures show there, the depth camera's own points on a coloured wire, what lies behind it,
and how thick it would be; the cheapest smooth course through them is the line's (one dynamic programme over all lines together).
Then the pictures are asked again: what a course of the other picture already explains is no longer evidence for a line behind it."""
import re
from concurrent.futures import ThreadPoolExecutor

import cv2
import numpy as np
from scipy.linalg import solveh_banded
from scipy.ndimage import gaussian_filter1d
from scipy.spatial import cKDTree

STEPS = 640
INVERSE = np.linspace(1 / 1.75, 1 / 0.3, STEPS).astype(np.float32)     # distances looked at: even steps in what a picture resolves
AWAY = 1 / INVERSE
JUMPS = np.arange(-7, 8)         # steps a course may change by from point to point
FAR = 1.7                       # m from a fixed camera: nothing of the scan is there
EVEN = 4.0                      # px between two points of a course
ROUNDS = 4
WINDOW = 5                      # px: the depth camera's readings are up to 4 apart in the larger picture
TABLE = 0.9                     # m from a fixed camera: nearer the table's plane is the table, farther often the room past its edge
THING_PX = 60 * 60              # a smaller patch before the table that no mesh has is a false reading (a glossy table mirrors the far room)
PATCH_PX, LINE_PX = 35, 6       # so far beside a line its readings are compared (a bundle is narrower), and so far from every line no wire is
THREADS = 4
SAME_M = 0.012                  # two pictures' courses are one wire's when their distances differ by less
THIN_M, THICK_M = 0.003, 0.010  # a wire is hardly thinner, nor thicker
FILL = 0.88                     # a line is so much wider than its wire: the picture's blur
CLOSE_PX = 25                   # what is narrower and nearer than all round it is no surface but the wire, or nonsense beside it


def unit(t):
    return t / np.maximum(np.linalg.norm(t, axis=-1, keepdims=True), 1e-9)


def along(P):
    """(n,): how far along the line each of its points is."""
    return np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]


def runs(m, least=1, gap=1):
    """The stretches where m is true, as index arrays; holes of up to gap - 1 points count as true."""
    k = np.flatnonzero(m)
    parts = [np.arange(a[0], a[-1] + 1) for a in np.split(k, np.flatnonzero(np.diff(k) > gap) + 1) if len(a)]
    return [a for a in parts if len(a) >= least]


def coloured(rgb):
    """How blue a colour is, as a share of its brightness: over 0.12 a wire's own colour, not the light's."""
    c = np.asarray(rgb, float)
    return (c[..., 2] - c[..., 0]) / np.maximum(c.sum(-1), 1)


def at(im, q):
    """The picture's values at the points q (n, 2), its edge's outside."""
    i = np.clip(np.round(q).astype(int), 0, (im.shape[1] - 1, im.shape[0] - 1))
    return im[i[:, 1], i[:, 0]]


def normals(q):
    t = unit(np.gradient(q, axis=0))
    return np.stack([-t[:, 1], t[:, 0]], 1)


def two_sides(p, q, r):
    """How unlike a line's two sides are in a picture (img, valid), 3 to 6 px beyond its edge (r px from its middle, q (n, 2));
    only where both can be seen."""
    n, a = normals(q), np.arange(3, 7)
    side = [q[:, None] + s * (r[:, None] + a)[..., None] * n[:, None] for s in (-1, 1)]
    look = [cv2.remap(np.float32(im), *np.moveaxis(np.float32(np.stack(side)), -1, 0).reshape(2, 2 * len(q), 4), cv2.INTER_LINEAR)
            .reshape(2, len(q), 4, -1) for im in (p["img"], p["valid"])]
    return np.linalg.norm(np.diff(look[0].mean(2), axis=0)[0], axis=1)[(look[1] > 0.9).all((0, 2, 3))]


def even(l, step=EVEN):
    """A line with points `step` px apart."""
    q, s = l["xy"], along(l["xy"]) + 1e-9 * np.arange(len(l["xy"]))
    t = np.linspace(0, s[-1], max(int(round(s[-1] / step)) + 1, 4))
    q = gaussian_filter1d(q, 1.5, axis=0, mode="nearest") if len(q) > 8 else q
    f = lambda v: np.stack([np.interp(t, s, c) for c in np.asarray(v, float).T], 1) if np.ndim(v) > 1 else np.interp(t, s, v)
    return dict(l, xy=f(q), w=gaussian_filter1d(f(l["w"]), 2), rgb=f(l["rgb"]), s=f(l["s"]), seen=f(l["seen"] * 1.0) > 0.5,
                blue=coloured(np.median(l["rgb"], 0)) > 0.12)


# ------------------------------------------------------------------------------------------------------------ the pictures
class Picture:
    """One picture: where it is and, for every pixel, the nearest coloured and the nearest other line."""

    def __init__(self, name, p, lines, T=None):
        self.name, self.K, self.w, self.h = name, np.asarray(p["K"], np.float32), p["w"], p["h"]
        self.valid, self.surface = np.asarray(p["valid"]) > 0, None
        self.place(p["T"] if T is None else T)
        self.show(lines)

    def place(self, T):
        self.T = np.asarray(T, np.float32)
        self.C = -np.asarray(T, float)[:3, :3].T @ np.asarray(T, float)[:3, 3]

    def show(self, lines):
        """The lines that count in this picture: per kind (coloured, other) the distance to the nearest in px, which point of
        them that is, and each point's (direction, width, place)."""
        self.lines, self.near = [l for l in lines if len(l["xy"]) > 3], []
        tone = [coloured(np.median(l["rgb"], 0)) for l in self.lines]
        for want in (True, False):                              # one between the two is both
            data, im = [np.zeros((1, 5))], np.full((self.h, self.w), 255, np.uint8)
            for l, b in zip(self.lines, tone):
                if b > 0.09 if want else b < 0.16:
                    q = np.asarray(l["xy"], float)
                    k = np.linspace(0, len(q) - 1, len(q) * max(2, int(np.ceil(2 * along(q)[-1] / (len(q) - 1)))))
                    rows = np.c_[unit(np.gradient(gaussian_filter1d(q, 2, axis=0), axis=0)), l["w"], q]
                    data.append(np.stack([np.interp(k, np.arange(len(q)), r) for r in rows.T], 1))
            data = np.concatenate(data).astype(np.float32)
            i = np.round(data[1:, 3:]).astype(int)
            ok = (i >= 0).all(1) & (i[:, 0] < self.w) & (i[:, 1] < self.h)
            if not ok.any():
                self.near.append((np.full(im.shape, 99, np.float32), np.zeros(im.shape, np.int32), data))
                continue
            im[i[ok, 1], i[ok, 0]] = 0
            d, lab = cv2.distanceTransformWithLabels(im, cv2.DIST_L2, 5, labelType=cv2.DIST_LABEL_PIXEL)
            own = lab[i[ok, 1], i[ok, 0]]
            of = np.zeros(own.max() + 1, np.int32)
            of[own] = 1 + np.flatnonzero(ok)
            self.near.append((d, lab, data[of]))

    def uv(self, X):
        """Pixels and distances of points in space."""
        Y = X @ self.T[:3, :3].T + self.T[:3, 3]
        return (Y @ self.K.T)[..., :2] / np.maximum(Y[..., 2:], 0.02), Y[..., 2]

    def rays(self, q):
        """What one metre straight ahead is along each pixel's ray."""
        return np.c_[(q - self.K[[0, 1], [2, 2]]) / self.K[[0, 1], [0, 1]], np.ones(len(q))] @ self.T[:3, :3]

    def look(self, X, blue, edge=3, line=True):
        """How far (m) from each point the nearest line of its kind passes, whether the picture can show the point, its pixel,
        that line's (direction, width, place) if `line`, and the point's distance."""
        q, z = self.uv(X)
        x, y = (np.rint(np.clip(q[..., i], -9, 9999)).astype(np.int32) for i in (0, 1))
        ok = (z > 0.05) & (x >= edge) & (y >= edge) & (x < self.w - edge) & (y < self.h - edge)
        i = np.where(ok, y * self.w + x, 0)
        ok &= self.valid.ravel()[i]
        if self.surface is not None:
            ok &= z < self.surface.ravel()[i] + 0.012
        d, which, data = self.near[0 if blue else 1]
        return d.ravel()[i] * z / self.K[0, 0], ok, q, data[which.ravel()[i]] if line else None, z


def _drawn(V, F, p):
    """(h, w): how far the mesh is at every pixel, 9 where it is not: small triangles, the farthest first."""
    K, T, t, s = p["K"], p["T"], np.asarray(V, float)[np.asarray(F)], np.full((p["h"], p["w"]), 9, np.float32)
    for _ in range(12):
        e = np.linalg.norm(t[:, [1, 2, 0]] - t, axis=2)
        big = e.max(1) > 0.012
        if not big.any():
            break
        b, k, i = t[big], e[big].argmax(1), np.arange(big.sum())
        a, c, r = b[i, k], b[i, (k + 1) % 3], b[i, (k + 2) % 3]
        t = np.concatenate([t[~big], np.stack([a, (a + c) / 2, r], 1), np.stack([(a + c) / 2, c, r], 1)])
    Y = t @ T[:3, :3].T + T[:3, 3]
    Y = Y[(Y[..., 2] > 0.1).all(1)]
    q, z = (Y @ K.T)[..., :2] / Y[..., 2:], Y[..., 2].mean(1)
    k = np.argsort(-z, kind="stable")
    k = k[(np.abs(q[k]) < 4000).all((1, 2))]
    for t, far in zip(np.round(8 * q[k]).astype(np.int32), z[k].tolist()):
        cv2.fillConvexPoly(s, t, far, 8, 3)
    return s


def fixed(state, side, lines):
    """A fixed camera's Picture with what lies behind its lines: `behind`, `surface` where a wire's own depth is still in it,
    `things` the nearest of it within 30 px (9: only the far room is there), `points`, the depth camera's, and `back`: `behind`,
    but nearer where a thing that no mesh has shows between the points, for these lie up to WINDOW - 1 px apart there."""
    p = state["plate"][side]
    v, (n, d), (h, w) = Picture(side, p, lines), state["plane"], np.asarray(p["valid"]).shape
    s = _drawn(state["V"], state["F"], dict(p, K=np.asarray(p["K"], float), T=np.asarray(p["T"], float)))
    K, T, m = state["median"][side]
    b, a = np.nonzero(np.isfinite(m) & (m > 0.2))
    X = (np.c_[(a - K[0, 2]) / K[0, 0] * m[b, a], (b - K[1, 2]) / K[1, 1] * m[b, a], m[b, a]] - T[:3, 3]) @ T[:3, :3]
    q, z = v.uv(X)
    ok = (q >= 0).all(1) & (q[:, 0] < w) & (q[:, 1] < h) & (z > 0.2)
    v.points = cKDTree(q[ok]), z[ok]
    i = np.minimum(np.round(q[ok]).astype(int), (w - 1, h - 1))
    dm = np.zeros((h, w), np.float32)
    np.maximum.at(dm, (i[:, 1], i[:, 0]), z[ok].astype(np.float32))
    dm, full = (np.where(dm > 0, dm, cv2.dilate(dm, np.ones((k, k), np.uint8))) for k in (3, WINDOW))
    clear = cv2.erode(np.asarray(p["valid"]).astype(np.uint8), np.ones((CLOSE_PX, CLOSE_PX), np.uint8)) > 0
    v.clear = cv2.erode(clear.astype(np.uint8), np.ones((CLOSE_PX, CLOSE_PX), np.uint8)) > 0      # and so far it may be too small
    robot = (s >= 9) & ~clear                                               # its own depth, a little past its outline too
    full, s = (np.where(s < 9, s, np.where(m > 0, m, 9)) for m in (full, dm))
    x, y = np.meshgrid(np.arange(w), np.arange(h))
    r = v.rays(np.c_[x.ravel(), y.ravel()]) @ n
    table = (-(v.C @ n + d) / np.minimum(r, -1e-6)).reshape(h, w)
    surface = lambda s: np.where((table < FAR) & (s > FAR), table, s).astype(np.float32)
    v.surface = surface(s)
    v.behind, full = (cv2.morphologyEx(surface(np.where(robot, 9, m)), cv2.MORPH_CLOSE,
                                       cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (CLOSE_PX, CLOSE_PX))) for m in (s, full))
    near = (v.behind < TABLE) & (full < v.behind - 0.03)                    # far things fold back to half a metre: no room there
    _, patch, size, _ = cv2.connectedComponentsWithStats(near.astype(np.uint8))
    v.back = np.where(near & (size[patch, 4] > THING_PX), full, v.behind)
    v.first, v.surface = v.surface, v.behind
    v.things = cv2.erode(np.where(v.behind < FAR, v.behind, 9), np.ones((61, 61), np.uint8))
    return v


def arm(state, found, apart=0.004, turned=2.0):
    """The arm camera's pictures, one of every few that show the same."""
    out, at_ = [], []
    for k in state.get("arm") or []:
        T = np.asarray(k["T"], float)
        C = -T[:3, :3].T @ T[:3, 3]
        if k["name"] in found and all(np.linalg.norm(C - c) > apart or np.trace(T[:3, :3] @ R.T) < 1 + 2 * np.cos(np.radians(turned))
                                      for c, R in at_):
            out.append(k)
            at_.append((C, T[:3, :3].astype(np.float32)))
    with ThreadPoolExecutor(THREADS) as pool:
        return list(pool.map(lambda k: Picture(k["name"], k, found[k["name"]]), out))


# ------------------------------------------------------------------------------------------------------- what each distance costs
def _groups(lines):
    """The lines of each kind, their points in one array, and where each line's begin."""
    for blue in (True, False):
        o = [l for l in lines if l["blue"] == blue]
        if o:
            yield blue, o, np.concatenate([l["xy"] for l in o]), np.cumsum([0] + [len(l["xy"]) for l in o])


def ask_arm(lines, v, pictures, cap=0.003):
    """What the arm's pictures say about every point at every distance: how far their lines are, 0 to 1, and how many can show
    it. It does not change from round to round."""
    for blue, o, q, k in _groups(lines):
        X = v.C.astype(np.float32) + v.rays(q).astype(np.float32)[:, None] * AWAY[None, :, None]

        def ask(some):
            A, N = np.zeros((2,) + X.shape[:2], np.float32)
            for p in some:
                e, ok = p.look(X, blue, line=False)[:2]
                A += np.where(ok, np.minimum(e / cap, 1) ** 2, 0)
                N += ok
            return A, N
        with ThreadPoolExecutor(THREADS) as pool:                           # shared out the same way however many there are
            A, N = map(sum, zip(*pool.map(ask, [pictures[i::8] for i in range(8)])))
        A /= np.maximum(N, 1)
        for l, a, b in zip(o, k[:-1], k[1:]):
            l["arm"], l["arms"] = A[a:b], N[a:b]


def _patch(q, z, v):
    """Whether a line's readings z, at the pixels q, are of a patch: most of them the depth camera has beside all lines, too, in
    front of what is there. A glossy table gives it such false ones; a wire is narrow, and so are a few side by side."""
    p, far = v.points[0].data, v.points[1]
    odd = (at(np.minimum(v.near[0][0], v.near[1][0]), p) > LINE_PX) & (at(v.behind, p) < TABLE)
    same = [(np.abs(far[c] - m) < 0.03) & (far[c] < at(v.back, p[c]) - 0.05) for c, m in
            ((np.array(c, int)[odd[c]], m) for c, m in zip(v.points[0].query_ball_point(q, PATCH_PX), z))]
    return len(z) and np.mean([len(s) > 3 and s.mean() > 0.5 for s in same]) > 0.5


def own_depth(l, v):
    """The depth camera's points on the line itself (which point of the line, distance): in front of what lies beside the line,
    and beside a thing of the scan, for it folds far things back to half a metre. A thin black wire in the air gives it nothing,
    or nonsense: there only what is just in front of the surface counts."""
    q, nn = l["xy"], normals(l["xy"])
    beside = np.max([at(v.behind, q + k * nn * (0.5 * l["w"][:, None] + e)) for k in (-1, 1) for e in (6, 10, 15)], 0)
    near = at(v.things, q) - 0.35
    if np.median(l["rgb"], 0).max() < 75 and not l["blue"]:
        near = np.maximum(near, beside - 0.05)
    got = v.points[0].query_ball_point(q, np.maximum(0.5 * l["w"], 1.8))
    i, z = np.repeat(np.arange(len(q)), [len(c) for c in got]), v.points[1][np.concatenate(got).astype(int)]
    ok = (z < beside[i] - 0.012) & (z > near[i])
    if v.lines and _patch(q[i[ok]], z[ok], v):
        ok[:] = False
    return i[ok], z[ok] * (1 + 0.5 * FILL * l["w"][i[ok]] / v.K[0, 0])               # the wire's middle lies behind its surface


def _stays(l, v, other):
    """What _price needs of a line and does not change from round to round: the other picture's part of the cost, whether that one
    can show the point, its pixel there; the cost of the thickness and of what lies behind; what is added behind that, and where
    the depth camera has points on the line; and (point, step, cost for each of JUMPS) where a course has to run along a line of
    the other picture."""
    q, w, f, nn = l["xy"], l["w"][:, None], v.K[0, 0], normals(l["xy"])
    X = v.C.astype(np.float32) + v.rays(q).astype(np.float32)[:, None] * AWAY[None, :, None]
    mid, r = at(v.behind, q), 1 - np.clip(w[:, 0] / f / 2, 0, 0.006)
    S = np.stack([at(v.behind, q + k * nn * (0.5 * w + e)) for k in (-1, 1) for e in (2, 5, 9)] + [mid], 1)
    limit = np.sort(S, 1)[:, -2]                                            # no wire lies behind what is behind it
    limit = np.where(mid < FAR, np.minimum(limit, mid + 0.012), limit) * r
    rest = np.where(S.min(1) < FAR, S.min(1), np.nan) * r

    e, ok, there, g, z = other.look(X, l["blue"])
    O = np.where(ok, np.minimum(e / 0.0025, 1) ** 2, 0.45)
    if not l["blue"]:                                                       # the widths have to agree, too
        ratio = np.abs(np.log(np.maximum(g[..., 2] * z / other.K[0, 0], 1e-5) / (w * AWAY / f)))
        O = np.where(ok, np.maximum(O, np.clip((ratio - 0.4) / 0.4, 0, 1)), O)
    pixel = np.clip(np.rint(there).astype(int), 0, (other.w - 1, other.h - 1)) @ [1, other.w]

    wide = FILL * w * AWAY / f
    U = 0.18 * np.nan_to_num(np.minimum(np.abs(rest[:, None] - AWAY) / 0.08, 1))
    U += (0.5 if l["blue"] else 0.3) * np.clip((THIN_M - wide) / 0.0008, 0, 1)
    U += 0.5 * np.clip((np.median(wide, 0) - THICK_M) / 0.003, 0, 1)
    behind = np.where(AWAY > limit[:, None] + 0.002, 3 + 20 * (AWAY - limit[:, None]), 0)
    (i, far), own = l["own"], 0
    if len(i):
        G = np.zeros(U.shape, np.float32)
        np.add.at(G, i, np.exp(-((AWAY - far[:, None]) / 0.007) ** 2).astype(np.float32))
        G = G + np.r_[G[1:], G[-1:]] + np.r_[G[:1], G[:-1]]
        yes = np.minimum(G / 2.5, 1)
        # many points say yes to all within 13 mm: of that the middle is preferred, if they lie in front of the surface behind
        top = np.stack([np.flatnonzero(k)[G[:, k].argmax(1)] for k in np.abs(AWAY[:, None] - AWAY) < 0.022], 1)
        peak = np.where(AWAY[top] < mid[:, None] - 0.012, np.take_along_axis(G, top, 1), 0)
        off = 0.25 * (peak.max(1) > 2.5)[:, None] * (1 - np.where(peak > 0, G / np.maximum(peak, 2.5), yes))
        own = (1.0 if l["blue"] or np.median(l["rgb"], 0).max() >= 75 else 0.5) * (1 - yes + off) * np.isin(np.arange(len(q)), i)[:, None]

    p, k = np.nonzero((ok & (e < 0.004))[1:])                               # a course runs along the other picture's line
    from_ = np.clip(k[:, None] + JUMPS, 0, STEPS - 1)
    t, g = there[p + 1, k][:, None] - there[p[:, None], from_], g[p + 1, k][:, None, :2]
    long = np.sqrt((t ** 2).sum(-1))
    c = np.abs((t * g).sum(-1)) / np.maximum(long, 1e-6)
    turn = 1.33 * 0.8 * np.clip((0.9 - c) / 0.3, 0, 1) * (long > 0.7)
    return dict(O=O.astype(np.float32), ok=ok, pixel=pixel, U=U.astype(np.float32), behind=behind.astype(np.float32), own=np.float32(own),
                limit=np.where(l["seen"], limit, 9), turn=(p + 1, k, turn.astype(np.float32)))


def _price(l, taken):
    """Of every point at every distance the cost, and the other fixed picture's part of it."""
    s, sure = l["stays"], np.minimum(l["arms"] / 3, 1)
    O = s["O"]
    if taken is not None:                                                   # another wire is in front of it there
        i = taken.ravel()[s["pixel"]]
        O = np.where(s["ok"] & (i >= 0) & (i != l["id"]), np.minimum(O, np.float32(0.55)), O)
    U = l["arm"] * sure + 0.45 * (1 - sure) + 0.8 * O + s["U"]
    if l["beside"] is not None:
        U += 0.35 * np.nan_to_num(np.minimum(np.abs(l["beside"][:, None] - AWAY) / 0.04, 1))
    if l.get("told") is not None:
        U += np.nan_to_num(1 - np.exp(-((AWAY - l["told"][:, None]) / 0.007) ** 2))
    U = np.where(s["behind"] > 0, s["behind"], U)
    U[~l["seen"]] = 0.3
    return U + s["own"], O


def courses(lines, v, other, taken=None):
    """Every line with its cheapest smooth course: "z", "X", and what the arm's and the other fixed picture say to it."""
    if not lines:
        return []
    for l in lines:
        l["stays"] = l.get("stays") or _stays(l, v, other)
    R, f, st = [_price(l, taken) for l in lines], v.K[0, 0], INVERSE[1] - INVERSE[0]
    size = np.array([len(l["xy"]) for l in lines])
    order, reach = np.argsort(-size, kind="stable"), JUMPS[-1]
    C, back = np.zeros((len(lines), STEPS), np.float32), np.zeros((len(lines), size.max(), STEPS), np.int8)
    bend = (0.053 * (JUMPS[:, None] * st * AWAY) ** 2).astype(np.float32)
    for r, k in enumerate(order):
        C[r] = R[k][0][0]
    turn = [np.concatenate(x) for x in zip(*((lines[k]["stays"]["turn"][0], np.full(len(lines[k]["stays"]["turn"][0]), r)) + lines[k]["stays"]["turn"][1:]
                                             for r, k in enumerate(order)))]
    o = np.argsort(turn[0], kind="stable")
    turn, of = [x[o] for x in turn[1:]], np.searchsorted(turn[0][o], np.arange(size.max() + 1))
    for i in range(1, size.max()):                                          # all lines step by step together
        a = order[size[order] > i]
        n, now = len(a), np.stack([R[k][0][i] for k in a])
        ds = np.array([np.linalg.norm(lines[k]["xy"][i] - lines[k]["xy"][i - 1]) for k in a], np.float32) / f
        wide, near, best = np.pad(C[:n], ((0, 0), (reach, reach)), constant_values=1e9), slice(of[i], of[i + 1]), None
        for j, b in enumerate(bend):
            S = wide[:, j:j + STEPS] + b / ds[:, None] ** 2
            S[turn[0][near], turn[1][near]] += turn[2][near, j]
            if best is None:
                best = S
            else:
                back[:n, i][S < best] = j
                np.minimum(best, S, out=best)
        C[:n] = best + now
    out = [None] * len(lines)
    for r, k in enumerate(order):
        l, (U, O), n, ok = lines[k], R[k], size[k], lines[k]["stays"]["ok"]
        p = np.full(n, C[r].argmin())
        for i in range(n - 1, 0, -1):
            p[i - 1] = p[i] + JUMPS[back[r, i, p[i]]]
        z = _finer(U, AWAY[p].astype(float), l["stays"]["limit"], st)
        i, j = np.arange(n), np.abs(AWAY - z[:, None]).argmin(1)
        out[k] = dict(l, z=z, X=v.C + v.rays(l["xy"]) * z[:, None], says_arm=np.where(l["arms"][i, j] >= 2, l["arm"][i, j], np.nan),
                      says_other=np.where(ok[i, j], O[i, j], np.nan))
    return out


def _finer(U, z, limit, st):
    """A course between the steps: near it the cheapest distance of every point, weighed by how much it says, and smoothed."""
    n = len(z)
    i, D = np.arange(n), np.diff(np.eye(n), 2, axis=0)
    A = 14 * D.T @ D
    A = np.stack([np.r_[np.zeros(k), A.diagonal(k)] for k in (2, 1, 0)])       # upper bands, for solveh_banded
    for it in range(8):
        near = np.abs(AWAY - z[:, None]) < (0.010 if it < 4 else 0.006)
        V = np.where(near, U, 99)
        j, says = np.clip(V.argmin(1), 1, STEPS - 2), np.where(near, U, -9).max(1) - V.min(1)
        a, b, c = U[i, j - 1], U[i, j], U[i, j + 1]
        off = np.where(a - 2 * b + c > 1e-6, np.clip(0.5 * (a - c) / np.maximum(a - 2 * b + c, 1e-6), -0.5, 0.5), 0)
        y = np.where(says < 0.02, z, 1 / (INVERSE[j] + off * st))
        w = (0.02 + np.clip(says, 0, 1)) / (1 + ((y - z) / 0.004) ** 2)
        z = np.minimum(solveh_banded(A + [[0], [0], [1]] * w, w * y), limit)
    return z


# ------------------------------------------------------------------------------------------------------------- who sees whom
def _meet(R, S, v):
    """For every point of the courses R which course of S, v's own, is the same wire, and which of its points (-1: none)."""
    P, z, w = (np.concatenate([l[k] for l in S]) for k in ("xy", "z", "w"))
    which = np.repeat(np.arange(len(S)), [len(l["z"]) for l in S])
    t = np.concatenate([unit(np.gradient(l["xy"], axis=0)) for l in S])
    first, tree = np.searchsorted(which, np.arange(len(S))), cKDTree(P)
    for r in R:
        q, far = v.uv(r["X"])
        d, k = tree.query(q, k=8, distance_upper_bound=14)
        ok = k < len(P)
        k = np.where(ok, k, 0)
        ok &= (d < 0.5 * w[k] + 3) & (np.abs((unit(np.gradient(q, axis=0))[:, None] * t[k]).sum(-1)) > 0.8)
        dz, i = np.where(ok, np.abs(far[:, None] - z[k]), 9), np.arange(len(q))
        b = dz.argmin(1)
        hit, k = dz[i, b] < SAME_M, k[i, b]
        r["with"], r["where"] = np.where(hit, which[k], -1), np.where(hit, k - first[which[k]], -1)


def _told(R, S, v):
    """The distance ("told") that the other picture's courses S give the lines of v, R: one that its own readings bear out and
    that runs along a line here is that line, whatever the line's course says so far, unless one of the two has another partner."""
    def partner(r, n, A):
        """Which course of A each point of r is one wire with, as that one says, too (-1: none)."""
        there = lambda j, t: slice(max(t - 3, 0), t + 4)
        return np.array([j if j >= 0 and (np.abs(A[j]["where"][there(j, t)] - k)[A[j]["with"][there(j, t)] == n] < 9).any() else -1
                         for k, (j, t) in enumerate(zip(r["with"], r["where"]))])
    mine = [partner(r, n, S) for n, r in enumerate(R)]
    for r in R:
        r["told"] = np.full(len(r["z"]), np.nan)
    if not S or not np.concatenate([s["read"] for s in S]).any():
        return
    of, blue = np.concatenate([np.full(s["read"].sum(), n) for n, s in enumerate(S)]), np.array([s["blue"] for s in S])
    his = np.concatenate([partner(s, n, R)[s["read"]] for n, s in enumerate(S)])
    X, t = (np.concatenate([f(s)[s["read"]] for s in S]) for f in (lambda s: s["X"], lambda s: unit(np.gradient(s["X"], axis=0))))
    q, z = v.uv(X)
    t, tree = unit(v.uv(X + 0.002 * t)[0] - q), cKDTree(q)
    for n, r in enumerate(R):
        d, k = tree.query(r["xy"], k=8, distance_upper_bound=14)
        g, m = np.minimum(k, len(q) - 1), mine[n][:, None]
        ok = (d < 0.5 * r["w"][:, None] + 3) & (np.abs((unit(np.gradient(r["xy"], axis=0))[:, None] * t[g]).sum(-1)) > 0.8)
        ok &= blue[of[g]] == r["blue"]                                      # a grey wire tells a blue one nothing
        d = np.where(ok & ((his[g] < 0) | (his[g] == n)) & ((m < 0) | (m == of[g])), d, 99)
        b = d.argmin(1), np.arange(len(d))
        r["told"] = np.where(d[b[::-1]] < 99, z[g[b[::-1]]], np.nan)


def _taken(S, R, v):
    """v's picture with every stretch of its courses S that one of the other picture's, R, explains, drawn with that one's id."""
    m, by = np.full((v.h, v.w), -1, np.int32), [{} for _ in S]
    for r in R:
        n = np.bincount(r["with"][r["with"] >= 0], minlength=len(S))
        for j, t in zip(r["with"], r["where"]):
            for u in range(t - 1, t + 2) if j >= 0 else ():
                by[j].setdefault(u, {})[r["id"]] = n[j]
    for l, of in zip(S, by):
        q = np.round(l["xy"]).astype(int).tolist()
        for u in sorted(u for u in of if 0 <= u < len(q) - 1):
            cv2.line(m, q[u], q[u + 1], int(max(of[u], key=of[u].get)), max(int(l["w"][u]) + 2, 3))
    return m


def _known(r):
    """Which points' distances a second witness bears out: the arm's pictures, the other fixed picture, or the depth camera's
    points from three places of the line."""
    (i, far), n, own = r["own"], len(r["z"]), np.zeros(len(r["z"]))
    own[np.unique(i[np.abs(far - r["z"][i]) < 0.009])] = 1
    own = np.convolve(own, np.ones(9))[4:4 + n] >= 3
    r["read"] = own
    ok = (r["says_arm"] < 0.35) | (r["with"] >= 0) | own
    return np.convolve(ok & r["seen"], np.ones(5))[2:2 + n] >= 3


def _beside(l, v, sure):
    """How far the measured coloured strands are that run beside a coloured line: a bundle stays together."""
    if not l["blue"] or not sure:
        return None
    sure = [v.uv(X) for X in sure]
    q, z = np.concatenate([s[0] for s in sure]), np.concatenate([s[1] for s in sure])
    return np.array([np.median(z[c]) if len(c) else np.nan for c in cKDTree(q).query_ball_point(l["xy"], 24)])


def _move(pictures, R, rounds=8):
    """One small movement for all pictures of one pass of the arm, so that their lines run through the courses both fixed
    pictures agree on: what the arm's joints get wrong is the same all along a pass."""
    use = [np.nan_to_num(r["says_other"], nan=1) < 0.3 for r in R]
    use = [u & r["seen"] for u, r in zip(use, R)]
    R = [(r, u) for r, u in zip(R, use) if u.mean() > 0.5]
    if not R or len(pictures) < 2:
        return
    X, t = [np.concatenate([r["X"][u] for r, u in R if r["blue"] == b] + [np.zeros((0, 3))]) for b in (True, False)], np.zeros(6)
    c = np.concatenate(X).mean(0)
    for it in range(rounds):
        J, e = [], []
        for v in pictures[::2]:
            for blue, Y in zip((True, False), X):
                if not len(Y):
                    continue
                Y = Y + t[:3] + np.cross(t[3:], Y - c)
                off, ok, q, g, z = v.look(Y, blue)
                ok &= off < (0.008 if it < 4 else 0.004)
                a = np.stack([-g[:, 1], g[:, 0]], 1)[ok]
                e.append(((q - g[:, 3:])[ok] * a).sum(1) * z[ok] / v.K[0, 0])
                a = a @ v.T[:2, :3]
                J.append(np.c_[a, np.cross(Y[ok] - c, a)])
        J, e = np.concatenate(J), np.concatenate(e)
        if len(e) < 30:
            break
        w, stay = (1 / (1 + (e / 0.0015) ** 2))[:, None], 0.03 * len(e) * np.diag([1, 1, 1, 0.02, 0.02, 0.02])
        t = t - np.linalg.solve((J * w).T @ J + stay, (J * w).T @ e + stay @ t)
    E = np.eye(4)
    E[:3, :3] = cv2.Rodrigues(t[3:])[0]
    E[:3, 3] = c - E[:3, :3] @ c + t[:3]
    for v in pictures:
        v.place(v.T.astype(float) @ E)


def onto(p, lines, W):
    """A picture p (name, valid, K, T, w, h) of the arm moved a little, by itself, so that the finished wires W run through its
    lines: its place, or None where it shows too little of them or they fit no better."""
    v, T, X, E = Picture(p["name"], p, lines), np.asarray(p["T"], float), [], np.eye(4)
    for blue in (True, False):
        P = [np.asarray(w["P"], float) for w in W if (coloured(np.median(w["colour"], 0)) > 0.12) == blue]
        if P:
            X.append((blue, np.concatenate(P), np.concatenate([unit(np.gradient(q, axis=0)) for q in P])))
    c = np.concatenate([Y for _, Y, _ in X]).mean(0)

    def miss(reach):
        """How far (px) each point passes the line beside it that runs its way, how that changes, and how many it shows."""
        v.place(T @ E)
        e, J, n = [], [], 0
        for blue, Y, t in X:
            _, ok, q, g, z = v.look(Y, blue)
            d = unit(v.uv(Y + 0.002 * t)[0] - q)
            n += ok.sum()
            ok &= (np.linalg.norm(q - g[:, 3:], axis=1) < reach) & (np.abs((g[:, :2] * d).sum(1)) > 0.9)
            a = np.stack([-g[ok, 1], g[ok, 0]], 1)
            e.append(((q - g[:, 3:])[ok] * a).sum(1))
            a = (np.c_[a * v.K[0, 0], -(a * (q[ok] - v.K[:2, 2])).sum(1)] / z[ok, None]) @ T[:3, :3]
            J.append(np.c_[a, np.cross((Y @ E[:3, :3].T + E[:3, 3])[ok] - c, a)])
        return np.concatenate(e), np.concatenate(J), n
    e, _, n = miss(3)
    if n < 40:
        return None
    before, x = (np.abs(e) < 2.5).sum() / n, np.zeros(6)
    stay = 4 * np.diag([1 / 0.008 ** 2] * 3 + [1 / np.radians(1.2) ** 2] * 3)
    for reach in np.repeat((26, 14, 8, 5), 6):
        e, J, n = miss(reach)
        if len(e) < 30:
            return None
        J_ = J * (1 / (1 + (4 * e / reach) ** 2) ** 2)[:, None]
        x = x - np.linalg.solve(J_.T @ J + stay, J_.T @ e + stay @ x)
        E[:3, :3] = cv2.Rodrigues(x[3:])[0]
        E[:3, 3] = c - E[:3, :3] @ c + x[:3]
    e, _, n = miss(3)
    return T @ E if n >= 40 and (np.abs(e) < 2.5).sum() / n > before else None


def measure(lines, views, pictures, say=lambda *a: None):
    """[the courses of each fixed picture]. lines: per picture of `views` its lines, "id" in each; they are changed."""
    for ls, v in zip(lines, views):
        v.show(ls)
        for l in ls:
            l.update(own=own_depth(l, v), beside=None, arm=np.zeros((len(l["xy"]), STEPS), np.float32))
            l["arms"] = l["arm"]
    if pictures:
        R = [r for i in (0, 1) for r in courses(lines[i], views[i], views[1 - i])]
        number = [int((re.findall(r"\d+", v.name) or [0])[-1]) for v in pictures]
        ends = [0] + [i for i in range(1, len(number)) if not 0 <= number[i] - number[i - 1] <= 300] + [len(number)]
        for a, b in zip(ends[:-1], ends[1:]):
            _move(pictures[a:b], R)
    for ls, v in zip(lines, views):
        ask_arm(ls, v, pictures)
    taken = [None, None]
    for _ in range(ROUNDS):
        R = [courses(lines[i], views[i], views[1 - i], taken[1 - i]) for i in (0, 1)]
        for i in (0, 1):
            if R[1 - i]:
                _meet(R[i], R[1 - i], views[1 - i])
            else:
                for r in R[i]:
                    r["with"] = r["where"] = np.full(len(r["z"]), -1)
            for r in R[i]:
                r["known"] = _known(r)
        taken = [_taken(R[i], R[1 - i], views[i]) for i in (0, 1)]
        sure = [r["X"][k] for i in (0, 1) for r in R[i]
                if r["blue"] for k in runs(r["known"], 6)]
        for i in (0, 1):
            _told(R[i], R[1 - i], views[i])
            for l, r in zip(lines[i], R[i]):
                l["told"] = r["told"]
                l["beside"] = _beside(l, views[i], sure) if r["known"].mean() < 0.8 else None
    say(f"{len(R[0])} + {len(R[1])} chains of lines, their distance borne out at "
        + " and ".join(f"{np.mean(np.concatenate([r['known'] for r in s] + [[False]])):.2f}" for s in R))
    return R
