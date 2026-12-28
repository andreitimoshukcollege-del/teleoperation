"""Wires as round tubes: lines found in the colour pictures (wirelines.py) -> whole cables in space (ADR 0040).

No depth camera sees a black 5 mm cable, but both fixed cameras' colour pictures do. A line there that is a wire is a wire;
only its distance is unknown. So first every line is judged by its look and by what a segmentation model answers when asked for
the thing under it, and lines that go on in each other are joined: long cables are easier to judge, and to place, than pieces.
Then each gets its distance (wiredepth.py), what both pictures show becomes one piece, and the pieces' ends are paired once
more, in space. What no second witness places is `assumed`: straight on between two measured stretches, else down onto what
lies behind it; an end that never gets down there keeps its distance. Whole cables are judged again, and those that stay are
moved a little until they run through their lines in every picture.

The weights of the two judgements (LOOK, NEAR, STAY) are fitted on scenes with traced wires, for lines with the model's answers
and without. No random numbers, no clock."""
import numpy as np
from scipy.ndimage import binary_closing, binary_dilation, gaussian_filter1d, median_filter
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

from .wirelie import lying, on_table
from .wiredepth import FAR, FILL, along, arm, at, coloured, even, fixed, measure, normals, onto, own_depth, runs, unit

# weights begin
LOOK = {True: (16.87, 1.23, -0.5992, -2.892, -0.4814, 0.2676, -0.4441, 1.472, 2.175, 2.363, -0.6872),
        False: (0.0307, 1.13, -0.7335, 1.295, -0.6786, 0.8228)}
NEAR = {True: (-0.098, 0.983, 0.2327, 0.0606),
        False: (0.0512, 0.9854, 0.4557, 0.3447)}
STAY = {True: (-12.42, 1.548, 2.27, -1.493, 3.73),
        False: (-6.334, 1.046, 1.036, -1.601, 1.733)}
# weights end
STRETCH = 40                    # points of a line that are judged together
BESIDE_PX = 45                  # wires come in bundles: what stands so near says something, too
USUAL = 0.7                     # m from a camera: there a wire is as wide as the look expects it
RIGID, KINK = 2.0, 1.5          # a cable's least bending radius, in thicknesses; turned by so much (radians) over that, a wire is cut
WAY_PX, WAY_MOST = 2.0, 130.0   # the step and the longest way of a join between two finished wires' ends
BAND_PX, AGAINST = 12, 0.15     # how far beside the smooth way it may run, and the part of what is seen of it that may deny it
BLIND = 1.0                     # so far (radians) a join may turn where nothing shows it: on behind a thing, not back again
LOOSE = 1.05                    # the dearest such join
UNLIKE = -1.5                   # a line less likely than this (log odds) joins no chain
GAP_PX, GAP_M = 70.0, 0.08      # the widest gap between two ends that go on in each other
INTO_M, INTO = 0.03, 0.6        # an end so near another wire, and so much towards it (cosine), goes there
DEEP_M, BY_M = 0.04, 0.015      # how wrong an assumed distance may be there; and so near beside another it is there already
EMPTY_M = 0.015                 # m of what is only assumed that a picture may show empty
OWN_M = 0.05                    # and in a finished cable, if that picture shows the rest of it: its lines have shorter gaps of their own
ROOM_M = 1.15                   # from the nearer camera: what is only assumed goes no further
SEEN_PX = 4                     # so far around a point a depth camera's readings are of what is there
ON_M = 0.01                     # m: what is so near the table's plane, over or under it, lies on the table
HOLE = 16                       # points (6 cm): so far apart a cable on the table is on it between them too
EDGE_M = 0.35                   # m: the edge of a sheet, a ruler or a box is seldom longer
STUB = 0.065                    # m: a shorter tube whose distance nothing bears out is left out
STEP = 0.004                    # m between a cable's points
SHORT = 0.2                     # m: an unknown stretch between two known ones is straight up to this length
LEAST_R, MOST_R = 0.0012, 0.0045
BEND, STAY_M = 0.0005, (0.006, 0.02, 0.02)      # the last fit: how freely a cable bends, how far its points move, by class
LIT = 0.8                       # what a wire shows on the average, of its lit side


# ------------------------------------------------------------------------------------------------------ is this line a wire
def stretches(lines):
    """[(line, first point, end)]: the parts of a picture's lines that are judged, and asked the model for, one by one."""
    out = []
    for i, l in enumerate(lines):
        n = len(l["xy"])
        c = np.linspace(0, n, max(1, int(round(n / STRETCH))) + 1).astype(int)
        out += [(i, a, b) for a, b in zip(c[:-1], c[1:]) if b - a >= 6]
    return out


def look(l, a, b, sam=None):
    """What a stretch shows: how blue and how bright, how wide, how bent, and of the model's masks from one, three and four
    points how large they are, how wide beside the line, and how much of them is the line."""
    c, w, q = np.median(l["rgb"][a:b], 0).astype(float), np.log(max(np.median(l["w"][a:b]) * l.get("near", 1), 1)), np.asarray(l["xy"][a:b], float)
    n = q[-1] - q[0]
    bend = np.abs((q - q[0]) @ [-n[1], n[0]]).max() / max(np.hypot(*n), 1e-6)
    x = [np.clip(c[2] - c[:2].mean(), -20, 60) / 20, np.clip(c.mean(), 0, 160) / 50, w, w * w, np.log1p(bend)]
    return np.array(x + ([] if sam is None else list(sam["f"])))


def beside(lines, S, z):
    """(stretches, 3): its own log odds, and what the stretches of other lines around it say for and against."""
    who = np.concatenate([np.full(len(range(a, b, 3)), k) for k, (i, a, b) in enumerate(S)])
    line, says = np.array([i for i, _, _ in S])[who], np.clip(z, -3, 3)[who]
    tree, out = cKDTree(np.concatenate([lines[i]["xy"][a:b:3] for i, a, b in S])), []
    for (i, a, b), own in zip(S, z):
        k = np.concatenate(tree.query_ball_point(lines[i]["xy"][a:b:6], BESIDE_PX)).astype(int)
        o = says[k[line[k] != i]]
        out.append((np.clip(own, -6, 6), np.maximum(o, 0).sum() / (len(o) + 6), np.minimum(o, 0).sum() / (len(o) + 6)))
    return np.array(out)


def judge(lines, sam=None):
    """Per line the log odds at every point that it is a wire."""
    S, z = stretches(lines), [np.full(len(l["xy"]), -1.0) for l in lines]
    if S:
        X = np.array([look(lines[i], a, b, sam and sam[k]) for k, (i, a, b) in enumerate(S)])
        weigh = lambda w, x: w[0] + x @ np.array(w[1:])
        for (i, a, b), v in zip(S, weigh(NEAR[bool(sam)], beside(lines, S, weigh(LOOK[bool(sam)], X)))):
            z[i][a:b] = v
    return z


# ---------------------------------------------------------------------------------------------------- lines joined in a picture
def _ends(q, m=8):
    """[(place, outward direction)] of a line's two ends."""
    k = min(m, len(q) - 1)
    return [(q[0], unit(q[0] - q[k])), (q[-1], unit(q[-1] - q[-1 - k]))]


def goes_on(A, ta, B, tb, reach, off, few, thick):
    """What it costs that an end at A, outward ta, goes on in the one at B: the gap, the turn, and what is left of the turn when
    an arc has taken its part. None if it cannot; few: a gap so small has no direction."""
    g, tb = B - A, -tb
    d = np.linalg.norm(g)
    u, turn = g / max(d, 1e-9), np.degrees(np.arccos(np.clip(ta @ tb, -1, 1)))
    bow = np.radians(turn) / 2                                              # an even arc's ends point so far off the gap
    if (d > reach or 2 * bow > 1.22 + d / (RIGID * thick) or (d > few and min(ta @ u, tb @ u) < min(0.6, np.cos(bow + 0.2)))
            or (d <= few and ta @ g < -few)):
        return None
    left = 2 * np.degrees(np.arccos(np.clip(unit(ta + tb) @ u, -1, 1))) if d > few else 0
    side = max(max(np.linalg.norm(g - (g @ t) * t) for t in (ta, tb)) - d * np.sin(bow), 0)
    return 0.5 * d / reach + 0.3 * turn / 60 + 0.35 * left / 40 + 0.4 * side / off


def pair(costs, loose, sure=0):
    """The ends that belong together {end: end}, the cheapest pair first; costs [(cost, end, end)], none dearer than `loose`. An
    end that would go on nearly as well in another one, by less than `sure`, stays an end: two that stop are better than a jump."""
    M = {}
    for k, a, b in sorted(costs):
        if k < loose and a not in M and b not in M:
            other = [y if x in (a, b) else x for q, x, y in costs if q < k + sure and ((x in (a, b)) != (y in (a, b)))]
            M[a], M[b] = (b, a) if all(M.get(e) for e in other) else (None, None)
    return {a: b for a, b in M.items() if b}


def walk(n, M):
    """[[(piece, the end it is entered at)]] of n pieces with their ends paired."""
    seen, out = set(), []
    for i, e in [(i, e) for i in range(n) for e in (0, 1) if (i, e) not in M] + [(i, 0) for i in range(n)]:
        o = []
        while i is not None and i not in seen:
            seen.add(i)
            o.append((i, e))
            i, e = M.get((i, 1 - e), (None, None))
        if o:
            out.append(o)
    return out


def curve(p0, t0, p1, t1, step):
    """Points about `step` apart between two places, leaving in the direction t0 and arriving in t1."""
    g = np.linalg.norm(p1 - p0)
    m = int(g / step)
    t = (np.arange(m) + 1.0) / (m + 1)
    H = [2 * t ** 3 - 3 * t ** 2 + 1, t ** 3 - 2 * t ** 2 + t, -2 * t ** 3 + 3 * t ** 2, t ** 3 - t ** 2]
    return np.stack(H, 1) @ np.stack([p0, t0 * g, p1, t1 * g])


def _same_thing(P, lines, sam):
    """(n, n): the share of a piece's points in the mask the model draws from another one, the better of both ways."""
    n, A = len(P), np.zeros((len(P), len(P)))
    first, q = np.cumsum([0] + [len(p["xy"]) for p in P]), np.concatenate([p["xy"] for p in P])
    for (i, a, b), r in zip(stretches(lines), sam):
        own = [k for k, p in enumerate(P) if p["line"] == i]
        if not own or r["mask"] is None:
            continue
        m = np.unpackbits(r["mask"]).reshape(256, 256)
        u = ((q - r["tile"]) * r["scale"]).astype(int)
        ok = ((u >= 0) & (u < 256)).all(1)
        on = np.where(ok, m[np.clip(u[:, 1], 0, 255), np.clip(u[:, 0], 0, 255)], 0)
        many = np.add.reduceat(ok * 1, first[:-1])
        A[own] = np.maximum(A[own], np.where(many >= 5, np.add.reduceat(on * 1.0, first[:-1]) / np.maximum(many, 1), 0))
    np.fill_diagonal(A, 0)
    return np.maximum(A, A.T)


def chains(lines, sam=None):
    """A picture's lines that may be wires, those that go on in each other as one: xy, w, rgb, s (log odds), seen."""
    P, z = [], judge(lines, sam)
    for i, l in enumerate(lines):
        n = len(z[i])
        if n >= 7 and z[i].mean() > UNLIKE:
            P.append(dict(xy=np.asarray(l["xy"], float), w=np.asarray(l["w"], float), rgb=np.asarray(l["rgb"], float), line=i,
                          s=np.full(n, z[i].mean()), seen=np.ones(n, bool)))
    if not P:
        return []
    same = _same_thing(P, lines, sam) if sam else None
    E, w, c = [_ends(p["xy"]) for p in P], [np.median(p["w"]) for p in P], [np.median(p["rgb"], 0) for p in P]
    q, who = np.concatenate([p["xy"] for p in P]), np.repeat(np.arange(len(P)), [len(p["xy"]) for p in P])
    tree, places, costs = cKDTree(q), cKDTree([e[0] for k in E for e in k]), []
    deep = [np.ptp(m) / (m.max() + 5) for m in (np.median(p["rgb"][::1 - 2 * e][:8], 0) for p in P for e in (0, 1))]   # of a hue, or grey
    for x, y in sorted(places.query_pairs(GAP_PX)):
        (i, a), (j, b) = divmod(x, 2), divmod(y, 2)
        A, B = E[i][a], E[j][b]
        k = goes_on(*A, *B, GAP_PX, 25.0, 6.0, (w[i] + w[j]) / 2) if i != j and not (min(deep[x], deep[y]) < 0.25 and max(deep[x], deep[y]) > 0.5) else None
        if k is None:
            continue
        d, hidden = np.linalg.norm(B[0] - A[0]), 0
        if d > 8:                                                           # a gap under another line is no gap
            m = A[0] + (B[0] - A[0]) * np.linspace(0.1, 0.9, 7)[:, None]
            hidden = np.mean([any(who[u] not in (i, j) and np.linalg.norm(q[u] - x) < 0.7 * w[who[u]] + 2 for u in us)
                              for x, us in zip(m, tree.query_ball_point(m, 0.7 * max(w) + 2))])
        k += 0.5 * abs(np.log(w[i] / w[j])) + 0.6 * np.linalg.norm(c[i] - c[j]) / 80 + 0.35 * (1 - hidden) * min(d / 25, 1)
        costs.append((k - (0.55 * (same[i, j] - 0.35) if same is not None else 0), (i, a), (j, b)))
    out = []
    for ch in walk(len(P), pair(costs, 1.0)):
        o = None
        for i, e in ch:
            p = {k: P[i][k][::-1] if e else P[i][k] for k in ("xy", "w", "rgb", "s", "seen")}
            o = p if o is None else _joined(o, p, 2.0)
        if np.clip(o["s"], -3, 3).mean() > UNLIKE / 2 and len(o["xy"]) >= 12:
            out.append(o)
    return [even(o) for o in out]


def _tinted(c):
    """Whether each of the lit colours c has a clear hue: in the shade it needs more of it."""
    much, top = np.ptp(c, axis=1), c.max(1)
    return (much > np.maximum(0.3 * top, 40)) | (much > np.maximum(0.45 * top, 20))


def alike(c):
    """(n, n): whether two of the colours c are of one kind of cable, of one hue or both black or both white: the light alone
    makes the rest of the difference. In the shade a cable keeps its hue, and a black one shows a little of what is around it."""
    c = np.minimum(np.asarray(c) / LIT, 255)
    hue, top, lit = unit(c - c.mean(1, keepdims=True) + 1e-9), c.max(1) > 128, _tinted(c)
    return (lit[:, None] == lit) & np.where(lit, hue @ hue.T > 0.95, top[:, None] == top)


def _own(w):
    """The colour of a cable: the lighter half of what is measured of it. The rest is in the shade, or took on that of its ends."""
    c = w["rgb"][w["cls"] == 0] if (w["cls"] == 0).any() else w["rgb"]
    return np.median(c[c.sum(1) >= np.median(c.sum(1))], 0)


def _joined(p, q, step):
    """Two pieces of one picture as one, the gap between them filled in the picture and marked as not seen."""
    A, B = _ends(p["xy"])[1], _ends(q["xy"])[0]
    mid = curve(A[0], A[1], B[0], -B[1], step)
    m, o = len(mid), dict(p)
    for k in (k for k in p if isinstance(p[k], np.ndarray) and len(p[k]) == len(p["xy"])):
        a, b = p[k], q[k]
        x = mid if k == "xy" else np.zeros(m, a.dtype) if k in ("seen", "known", "bundled", "s") else np.linspace(a[-1], b[0], m)
        o[k] = np.concatenate([a, x.reshape((m,) + a.shape[1:]), b])
    return o


# ------------------------------------------------------------------------------------------------ both pictures' courses as pieces
KEEP = ("xy", "w", "rgb", "s", "seen", "z", "X", "known", "bundled")


def _part(p, k):
    return dict({f: p[f][k] for f in KEEP}, view=p["view"], first=p.get("first", 0) + k[0])


def pieces(R):
    """(pieces, [(piece, end, piece, end) that certainly go on in each other]). A stretch whose partner in the other picture is
    in already is that piece, not a second one; and one that leaves another in its middle cuts it there."""
    P, leads, of = [], [], [[np.full(len(r["z"]), -1) for r in rs] for rs in R]
    todo = sorted(((v, i) for v in (0, 1) for i in range(len(R[v]))),
                  key=lambda k: -R[k[0]][k[1]]["known"].sum() - 0.05 * len(R[k[0]][k[1]]["z"]))
    for v, i in todo:
        r = dict(R[v][i], view=v)
        r["bundled"] = np.zeros(len(r["z"]), bool) if r["beside"] is None else np.isfinite(r["beside"]) & ~r["known"]
        there = np.array([of[1 - v][j][t] if j >= 0 else -1 for j, t in zip(r["with"], r["where"])])
        double = np.zeros(len(there), bool)
        for k in runs(there >= 0, 1, 5):
            double[k] = True
        for k in runs(~double, 5):
            n = len(P)
            P.append(_part(r, k))
            of[v][i][k] = n
            for e, u, st in ((0, k[0] - 1, -1), (1, k[-1] + 1, 1)):
                g = [x for x in range(u, u + 7 * st, st) if 0 <= x < len(there) and there[x] >= 0]
                if g:
                    a, b = g[0], g[-1]
                    way = np.sign(int(r["where"][b]) - int(r["where"][a])) if there[a] == there[b] else 0
                    leads.append((n, e, there[a], r["where"][a] - P[there[a]]["first"], way))
    cuts, where, out, sure = {}, {}, [], []
    for n, e, q, i, way in leads:
        if 6 < i < len(P[q]["z"]) - 6:
            cuts.setdefault(q, []).append(int(i))
    for n, p in enumerate(P):
        c = [0]
        for x in sorted(cuts.get(n, [])):
            if x - c[-1] > 6:
                c.append(x)
        c.append(len(p["z"]))
        where[n] = [(a, b, len(out) + k) for k, (a, b) in enumerate(zip(c[:-1], c[1:]))]
        sure += [(x[2], 1, x[2] + 1, 0) for x in where[n][:-1]]
        out += [_part(p, np.arange(a, b)) for a, b in zip(c[:-1], c[1:])]
    for n, e, q, i, way in leads:
        best = min(((abs(i - u), k, x) for a, b, k in where[q] for x, u in ((0, a), (1, b - 1))
                    if abs(i - u) <= 7 and (way == 0 or (way > 0) == (x == 0))), default=None)
        if best:
            sure.append((where[n][-e][2], e, best[1], best[2]))
    return out, sure


def _known_end(p, e, m=8):
    k = p["known"][::-1][:m] if e else p["known"][:m]
    return k.mean() >= 0.5 and k[:4].any()


def link(P, sure, views):
    """Which end of a piece goes on in which other: in space where both are known, else in a picture that shows both."""
    ends = [(i, e) for i in range(len(P)) for e in (0, 1)]
    known = np.array([_known_end(P[i], e) for i, e in ends])
    X, T = (np.array([_ends(P[i]["X"])[e][k] for i, e in ends]) for k in (0, 1))
    thick, tone = [np.median(p["w"] * p["z"]) for p in P], [np.median(p["rgb"], 0) for p in P]
    sure, costs = {tuple(sorted(((a, x), (b, y)))) for a, x, b, y in sure}, {}
    Q = []
    for v, cam in enumerate(views):                                         # every end as this picture shows it
        q, t = cam.uv(X)[0], cam.uv(X - 0.02 * T)[0]
        t = unit(q - t)
        for k, (i, e) in enumerate(ends):
            if P[i]["view"] == v:
                q[k], t[k] = _ends(P[i]["xy"])[e]
            elif not known[k]:
                q[k] = np.nan
        Q.append((q, t))
    for a in range(len(ends)):
        (i, x), near = ends[a], np.zeros(len(ends), bool)
        for q, _ in Q:
            near |= np.linalg.norm(q - q[a], axis=1) <= GAP_PX
        near |= known & known[a] & (np.linalg.norm(X - X[a], axis=1) <= GAP_M)
        near |= [(ends[a], e) in sure for e in ends]
        for b in np.flatnonzero(near[a + 1:]) + a + 1:
            j, y = ends[b]
            if i == j and along(P[i]["X"])[-1] < 0.1:
                continue
            k, lead = None, (ends[a], ends[b]) in sure
            if known[a] and known[b]:
                k = goes_on(X[a], T[a], X[b], T[b], GAP_M, 0.025, 0.006, (thick[i] + thick[j]) / 2)
                if k is not None:
                    k += 0.35 * abs(np.log(thick[i] / thick[j]))
                    if not lead:                                            # the way between them has to show a line, or be hidden
                        Y = curve(X[a], T[a], X[b], -T[b], 0.006)
                        k += 0.35 * (1 - _shown(Y, views)) * min(len(Y) / 4, 1) if len(Y) else 0
            else:
                for v in sorted({P[i]["view"] if not known[a] else P[j]["view"], P[j]["view"] if not known[b] else P[i]["view"]}):
                    q, t = Q[v]
                    if np.isfinite(q[[a, b]]).all():
                        k = goes_on(q[a], t[a], q[b], t[b], GAP_PX, 25.0, 6.0, (np.median(P[i]["w"]) + np.median(P[j]["w"])) / 2) or k
            if k is None and not lead:
                continue
            k = (0.45 if k is None else k) + 0.6 * np.linalg.norm(tone[i] - tone[j]) / 80 - 0.5 * lead
            if i != j or k <= 0.3:
                costs[ends[a], ends[b]] = k
    return pair([(k, a, b) for (a, b), k in costs.items()], 0.9)


def _shown(X, views):
    """The share of points where a fixed picture shows some line: the cable itself, or one that hides it."""
    return np.mean(np.any([at(np.minimum(v.near[0][0], v.near[1][0]), v.uv(X)[0]) < 4 for v in views], 0))


# ---------------------------------------------------------------------- the distance of what one picture shows
def _estimate(p, v, plane, first=None, last=None, steep=1.0):
    """The distances of a piece where they are not known. Between two near known ends straight on; else as far back as what lies
    behind it, but no steeper than `steep`: it comes down from a known end onto the surface and crosses a gap between two
    things. An end that never gets down there keeps its distance; one whose last few points lie over the edge of a much nearer
    thing goes on behind it."""
    known, n, f = p["known"] | p["bundled"], len(p["z"]), v.K[0, 0]
    back = np.where(at(v.back, p["xy"]) < FAR, at(v.back, p["xy"]), np.nan)
    k = np.flatnonzero(known)
    for far, end in ((p["z"][k[0]], slice(None, k[0])), (p["z"][k[-1]], slice(k[-1] + 1, None))) if len(k) else ((np.nanmedian(back), slice(None)),):
        near = back[end] < far - 0.1
        back[end] = np.where(near & (near.sum() < 10), np.nan, back[end])
    ok = np.isfinite(back)
    back = np.interp(np.arange(n), np.flatnonzero(ok), back[ok]) if ok.sum() > 1 else np.full(n, np.median(p["z"]))
    back = median_filter(back, 5, mode="nearest") - np.clip(p["w"] * np.where(known, p["z"], 0.6) / f / 2, 0.001, 0.004)
    z = np.where(known, p["z"], back)
    if first is not None and not known[:3].any():
        z[0], known[0] = first, True
    if last is not None and not known[-3:].any():
        z[-1], known[-1] = last, True
    s = along(p["xy"]) * np.median(z) / f
    table = np.abs((v.C + v.rays(p["xy"]) * back[:, None]) @ plane[0] + plane[1]) < 0.015
    run = np.abs(np.diff(back)) * (table.mean() > 0.9)                      # the table, seen at a slant, may run away faster
    climb = np.r_[0, np.cumsum(np.clip(run, steep * np.diff(s), 2 * steep * np.diff(s)))]
    y = (z[None] + np.abs(climb[:, None] - climb[None])).min(1)
    for k in runs(~known):
        i, j = k[0] - 1, k[-1] + 1
        if i >= 0 and j < n:
            if s[j] - s[i] < SHORT:
                y[k] = np.minimum(np.interp(s[k], s[[i, j]], z[[i, j]]), back[k])
        elif i >= 0 or j < n:
            e = i if i >= 0 else j
            d = np.abs(s[k] - s[e])
            if not (back[k] <= z[e] + np.abs(climb[k] - climb[e])).any():
                o = np.flatnonzero(known & (np.abs(s - s[e]) < 0.06))
                rise = np.clip(np.polyfit(np.abs(s[o] - s[e]), z[o], 1)[0], -0.7, 0.7) if len(o) > 5 else 0
                y[k] = np.minimum(z[e] - rise * 0.05 * (1 - np.exp(-d / 0.05)), back[k])
    y, limit = np.where(known, z, y), np.where(known, np.maximum(back, z), back)
    D, w, out = np.diff(np.eye(n), 2, axis=0), np.where(known, 1, 0.05), y
    for _ in range(4):
        u = w / (1 + ((y - out) / 0.01) ** 2)
        out = np.minimum(np.linalg.solve(np.diag(u) + 3 * D.T @ D, u * y), limit)
    return out


def assemble(P, ways, views, plane):
    """Whole cables: X, cls, rgb, d (thickness), and what the choice asks for: look, px, room, far."""
    out = []
    for way in ways:
        S = []
        for i, e in way:
            p = {k: v[::-1] if e and k in KEEP else v for k, v in P[i].items()}
            if S and S[-1]["view"] == p["view"] and not (_known_end(S[-1], 1) and _known_end(p, 0)):
                S[-1] = _joined(S[-1], p, 4.0)
            else:
                S.append(p)
        for k, p in enumerate(S):
            v, z = views[p["view"]], [None, None]
            for e, o in ((0, S[k - 1] if k else None), (1, S[k + 1] if k + 1 < len(S) else None)):
                if o is not None and _known_end(o, 1 - e):
                    z[e] = float(v.uv(_ends(o["X"])[1 - e][0][None])[1][0])
            p["z"] = _estimate(p, v, plane, *z)
            p["X"], p["cls"] = v.C + v.rays(p["xy"]) * p["z"][:, None], np.where(p["known"], 0, 2)
        X, cls, rgb = S[0]["X"], S[0]["cls"], S[0]["rgb"]
        for p in S[1:]:
            mid = curve(X[-1], unit(X[-1] - X[-min(7, len(X))]), p["X"][0], unit(p["X"][min(6, len(p["X"]) - 1)] - p["X"][0]), STEP)
            m = len(mid)
            sure = m * STEP < GAP_M and cls[-1] == 0 and p["cls"][0] == 0
            X, cls = np.concatenate([X, mid, p["X"]]), np.concatenate([cls, np.full(m, 1 if sure else 2), p["cls"]])
            rgb = np.concatenate([rgb, np.linspace(rgb[-1], p["rgb"][0], m).reshape(m, 3), p["rgb"]])
        all_ = [P[i] for i, _ in way]
        near = np.flatnonzero((cls < 2) | (np.min([np.linalg.norm(X - v.C, axis=1) for v in views], 0) < ROOM_M))
        if len(near) > 4:                                                   # an assumed end that goes off into the room is cut there
            X, cls, rgb = (a[near[0]:near[-1] + 1] for a in (X, cls, rgb))
        room = [(at(views[p["view"]].things, p["xy"]) > FAR) & ~p["known"] & ~p["bundled"] for p in all_]
        out.append(dict(_evenly(X, cls, rgb), views={p["view"] for p in S}, px=2 * sum(len(p["z"]) for p in all_),
                        look=np.concatenate([np.clip(p["s"], -3, 3) for p in all_]).mean(), room=np.concatenate(room).mean(),
                        far=np.median(np.concatenate([p["z"] for p in S])),
                        d=np.median(np.concatenate([p["w"] * p["z"] / views[p["view"]].K[0, 0] for p in S]))))
    return out


def _evenly(X, cls, rgb):
    k = np.r_[True, np.linalg.norm(np.diff(X, axis=0), axis=1) > 5e-4]
    X, cls, rgb = X[k], cls[k], rgb[k]
    s = along(X)
    t = np.linspace(0, s[-1], max(int(s[-1] / STEP) + 1, 3))
    f = lambda v: np.stack([np.interp(t, s, c) for c in v.T], 1)
    return dict(X=gaussian_filter1d(f(X), 1.5, axis=0, mode="nearest"), rgb=f(rgb), cls=cls[np.clip(np.searchsorted(s, t), 0, len(s) - 1)])


def cable_look(w):
    """What the choice asks of a whole cable: its look, its length in the pictures, and whether it is too thick for one."""
    return np.array([w["look"], np.log(w["px"]), max(1000 * w["d"] - 8.5, 0) / 3, w["bundle"]])


def _bundles(W, P, ways):
    """Each cable's "bundle": the share of it beside which another, sure one of the same colour runs in the same picture. In a
    bundle the model draws all strands as one thing, so none of them looks like a wire by itself."""
    sure = [w["look"] > 1.5 and w["px"] > 40 for w in W]
    for k, w in enumerate(W):
        on = []
        for p in (P[i] for i, _ in ways[k]):
            o = [P[i] for j, way in enumerate(ways) if j != k and sure[j] for i, _ in way if P[i]["view"] == p["view"]
                 and np.linalg.norm(np.median(P[i]["rgb"], 0) - np.median(p["rgb"], 0)) < 50]
            on.append(cKDTree(np.concatenate([x["xy"] for x in o])).query(p["xy"])[0] < BESIDE_PX if o else np.zeros(len(p["xy"])))
        w["bundle"] = np.concatenate(on).mean()


def stays(w, sam, by=0.0):
    if w["room"] > 0.7 or w["far"] > 1.35:                                  # the room behind the scan
        return False
    c = STAY[bool(sam)]
    return c[0] + cable_look(w) @ np.array(c[1:]) > by


def borne(w, sam, views):
    """Whether something bears out a short cable that is hardly measured and that one picture shows, not surely: other wires beside
    it, or a depth camera that looks past it. Else it is as well an edge or a print, for such a line lies in what is behind it."""
    if len(w["views"]) > 1 or (w["cls"] == 0).sum() * STEP > EMPTY_M or w["bundle"] > 0.5 or along(w["X"])[-1] > EDGE_M or stays(w, sam, 2.0):
        return True
    v = views[min(w["views"])]
    q, z = v.uv(w["X"])
    past = [np.median(v.points[1][k]) - a for k, a in zip(v.points[0].query_ball_point(q, SEEN_PX), z) if k]
    return len(past) > len(q) / 2 and np.median(past) > 0.03


def _kin(W, sam):
    """A cable of the clear hue and the width of one that surely stays is one of them: its "bundle" is whole, wherever it runs.
    Beside other things the model often draws it wider than it is. A grey or black one gets nothing: a shadow is dark, too."""
    for w in W:
        w["sure"] = stays(w, sam, 2.0)
    sure = [w for w in W if w["sure"]]
    for w in W:
        near = [w] + [o for o in sure if abs(np.log(w["d"] / o["d"])) < 0.35]
        own = np.array([_own(o) for o in near])
        if _tinted(np.minimum(own[:1] / LIT, 255))[0] and alike(own)[0, 1:].any():
            w["bundle"] = 1.0


# ------------------------------------------------------------------------------------------------------------------- the last fit
class _Lines:
    """All points of a picture's lines."""

    def __init__(self, v, lines, weight):
        L = [l for l in lines if len(l["xy"]) > 3]
        self.v, self.weight, self.q = v, weight, np.concatenate([np.asarray(l["xy"], float) for l in L] + [np.full((1, 2), -1e4)])
        self.t = np.concatenate([unit(np.gradient(np.asarray(l["xy"], float), axis=0)) for l in L] + [np.zeros((1, 2))])
        self.rgb = np.concatenate([np.asarray(l["rgb"], float) for l in L] + [np.zeros((1, 3))])
        self.tree, self.low, self.high = cKDTree(self.q), self.q[:-1].min(0, initial=1e9), self.q[:-1].max(0, initial=-1e9)

    def pull(self, X, rgb, reach):
        """Per point of a cable: how far off (px) the line it lies on is, the direction in space that moves it there, the weight.
        None where none has a line near."""
        v, i = self.v, np.arange(len(X))
        u, z = v.uv(X)
        if not ((z > 0.08) & (u > self.low - reach).all(1) & (u < self.high + reach).all(1)).any():
            return None
        d, k = self.tree.query(u, k=6, distance_upper_bound=reach)
        ok = k < len(self.q)
        k = np.where(ok, k, 0)
        ok &= np.abs((unit(np.gradient(u, axis=0))[:, None] * self.t[k]).sum(-1)) > 0.85
        ok &= (np.linalg.norm(self.rgb[k] - rgb[:, None], axis=-1) < 60) & (z > 0.08)[:, None]
        b = np.where(ok, d, 99).argmin(1)
        hit, k = ok[i, b], k[i, b]
        if v.surface is not None:
            hit = hit & (z < at(v.first, u) + 0.03)
        nn = np.stack([-self.t[k, 1], self.t[k, 0]], 1)
        e = ((self.q[k] - u) * nn).sum(1)
        c = (u - v.K[[0, 1], [2, 2]]) / v.K[[0, 1], [0, 1]]
        J = np.c_[nn * v.K[[0, 1], [0, 1]], -(nn * v.K[[0, 1], [0, 1]] * c).sum(1)] / z[:, None] @ v.T[:3, :3]
        return e, J, self.weight * hit * (1 - np.minimum(np.abs(e) / reach, 1) ** 2) ** 2


def settle(w, pictures):
    """A cable moved a little so that it runs through its line in every picture that shows it."""
    X0, n = w["X"], len(w["X"])
    X, i, D = X0.copy(), np.arange(n), np.diff(np.eye(n), 2, axis=0)
    S, stay = D.T @ D / BEND ** 2, 1 / np.array(STAY_M)[w["cls"]] ** 2
    for it in range(5):
        H, g = np.zeros((n, 3, 3)), stay[:, None] * (X0 - X) - S @ X
        for e, J, a in filter(None, (p.pull(X, w["rgb"], 6.4 if it < 2 else 4.0) for p in pictures)):
            H += a[:, None, None] * J[:, :, None] * J[:, None]
            g += (a * e)[:, None] * J
        A = np.zeros((3 * n, 3 * n))
        for a in range(3):
            A[a::3, a::3] += S + np.diag(stay)
            for b in range(3):
                A[3 * i + a, 3 * i + b] += H[:, a, b]
        X = X + np.linalg.solve(A, g.ravel()).reshape(n, 3)
    w["X"] = X


# ------------------------------------------------------------------------------------------------------- one wire, one tube
def alone(W, views):
    """Every wire once: where two run within each other the one less sure ends, unless one picture shows them as two lines; and
    where two only cross they are moved apart."""
    order = sorted(range(len(W)), key=lambda k: -(W[k]["cls"] == 0).sum() - 0.1 * len(W[k]["cls"]))
    out = []
    for k in order:
        w = W[k]
        keep = np.ones(len(w["X"]), bool)
        for o in out:
            d, i = cKDTree(o["X"]).query(w["X"])
            r = FILL * (w["d"] + o["d"]) / 2
            close = d < 0.6 * r
            if not close.any():
                continue
            t, u = unit(np.gradient(w["X"], axis=0)), unit(np.gradient(o["X"], axis=0))[i]
            same = close & (np.abs((t * u).sum(1)) > 0.8)
            for v in views:                                                 # two lines side by side are two wires
                gap = np.linalg.norm(v.uv(w["X"])[0] - v.uv(o["X"][i])[0], axis=1)
                same &= gap < 0.6 * r * v.K[0, 0] / np.maximum(v.uv(w["X"])[1], 0.1)
            for a in runs(same, 3, 3):
                keep[a] = False
            for a in runs(close & ~same):
                m = a[d[a].argmin()]
                g = w["X"][m] - o["X"][i[m]]
                k = np.cross(t[m], u[m])                                    # away from both, not along one of them
                g = unit(k) * (1 if g @ k >= 0 else -1) if np.linalg.norm(k) > 0.5 else unit(g)
                far = np.abs(along(w["X"]) - along(w["X"])[m])
                w["X"] = w["X"] + (r - d[m]) * np.exp(-(far / 0.012) ** 2)[:, None] * g
        for a in runs(keep, 5):
            out.append(dict(w, X=w["X"][a], cls=w["cls"][a], rgb=w["rgb"][a]))
    return out


def _sees(X, views, table=None):
    """Per fixed picture which of the points X it sees, and at which of these it shows some line. The robot's outline can be
    too small: with `table`, its plane, a point on the table close to it is seen only where the depth camera has readings."""
    for v in views:
        q, z = v.uv(X)
        sees = at(v.valid, q).astype(bool) & (q > 2).all(1) & (q < [v.w - 3, v.h - 3]).all(1) & (z < at(v.first, q) + 0.02)
        if table:
            sees &= at(v.clear, q) | (v.points[0].query(q)[0] < SEEN_PX) | (np.abs(X @ table[0] + table[1]) > ON_M)
        yield sees, sees & (at(np.minimum(v.near[0][0], v.near[1][0]), q) < 5)


def _empty(X, views, least=EMPTY_M, table=None):
    """Per point of X whether it is in a stretch, longer than `least`, that a fixed picture sees and where it shows no line."""
    bare = np.zeros(len(X), bool)
    for sees, line in _sees(X, views, table):
        for k in runs(sees & ~line):
            bare[k] |= len(k) * STEP > least
    return bare


def _through(w, views):
    """Per point of a cable whether it is in a stretch, longer than EMPTY_M, that is not measured and that a depth camera looks
    through: all it has there lies behind. A cable of a clear hue gives it readings; a black or pale one's silence says nothing."""
    out = np.zeros(len(w["X"]), bool)
    if coloured(_own(w)) > 0.12:
        for v in views:
            q, z = v.uv(w["X"])
            got = [v.points[1][k] - f for k, f in zip(v.points[0].query_ball_point(q, SEEN_PX), z)]
            bare = np.array([len(g) > 3 and g.min() > DEEP_M / 2 and np.median(g) > 0.03 for g in got])
            for k in runs(bare & (w["cls"] > 0) & at(v.valid, q).astype(bool), int(EMPTY_M / STEP) + 1):
                out[k] = True
    return out


def _parted(w, views):
    """(The points of the cable w, whether one goes over from one cable to another there): what is assumed between two measured
    stretches, no longer than GAP_M, mostly a line in one fixed picture and empty in the other. That line is one side's: this one
    goes on in it, as its own distance does, as far as no picture shows it empty."""
    X, cut, bare, line = w["X"].copy(), np.zeros(len(w["X"]), bool), _empty(w["X"], views), [a for _, a in _sees(w["X"], views)]
    for k in runs(w["cls"] == 2):
        n = [a[k].mean() for a in line]
        if k[0] < 8 or k[-1] > len(X) - 9 or len(k) * STEP > GAP_M or not bare[k].any() or not 0.5 < max(n) < 0.9:
            continue
        cut[k], v, best = True, views[int(np.argmax(n))], (k[:0], X[:0])
        for k, on in ((k, np.arange(k[0] - 8, k[0])), (k[::-1], np.arange(k[-1] + 8, k[-1], -1))):
            q, z = v.uv(w["X"][np.r_[on, k]])
            s = along(q)
            Y = v.C + v.rays(q[8:]) * (z[7] + (s[8:] - s[7]) * np.polyfit(s[:8], z[:8], 1)[0])[:, None]
            n = min(int(np.cumprod(~_empty(Y, views, STEP)).sum()), len(k) - 1)
            if n > len(best[0]):
                best = k[:n], Y[:n]
        cut[best[0]], X[best[0]] = False, best[1]
    return X, cut


def once(W, views):
    """W without the double finds: a wire found on the table (it has no "views") may be what a fixed picture showed, too. Of the
    two the better known one stays, and what the other shows alone."""
    order, out = sorted(range(len(W)), key=lambda k: -(W[k]["cls"] == 0).sum() - 0.1 * len(W[k]["cls"])), []

    def beside_(q, u, reach):
        d, i = cKDTree(u).query(q)
        return (d < reach) & (np.abs((unit(np.gradient(q, axis=0)) * unit(np.gradient(u, axis=0))[i]).sum(1)) > 0.8)
    for w in (W[k] for k in order):
        theirs = np.zeros(len(w["X"]), bool)
        for o in (o for o in out if not (o["views"] and w["views"])):
            theirs |= beside_(w["X"], o["X"], 0.012)
            for v in (views[i] for i in w["views"]):                        # an assumed distance says nothing: as the picture has it
                (q, z), (u, _) = v.uv(w["X"]), v.uv(o["X"])
                theirs |= beside_(q, u, 0.012 * v.K[0, 0] / np.maximum(z, 0.1)) & (w["cls"] == 2)
        if theirs.mean() > 0.5:
            a = max(runs(~theirs, 3, 2), key=len, default=[])
            if len(a) * STEP < STUB:
                continue
            w = dict(w, **{n: w[n][a[0]:a[-1] + 1] for n in ("X", "cls", "rgb")})
        out.append(w)
    return out


def tight(X, r, turn=1.0):
    """Per point of the evenly spaced X whether it bends there more tightly than with the radius r."""
    m = max(int(round(r / np.linalg.norm(np.diff(X, axis=0), axis=1).mean())), 1)
    t = unit(X[m:] - X[:-m])
    out = np.zeros(len(X), bool)
    out[m:len(X) - m] = (t[m:] * t[:-m]).sum(1) < np.cos(turn)
    return out


def _beside(X, guess, empty, own=False):
    """The guessed places of X a picture shows to be empty, and a bit of up to 2 cm beside them that turns there: it led there. What
    only the cable's `own` pictures show empty goes where more than OWN_M of it turns: a straight guess is where the rest leads."""
    out = guess & empty
    for a in runs(guess & own, int(OWN_M / STEP) + 1):
        out[a] = True
    out = binary_dilation(out, np.ones(3), 5, guess)
    for a in runs(out & ~empty, 1):
        t = unit(np.diff(X[max(a[0] - 2, 0):a[-1] + 3], axis=0))
        out[a] = (t @ t.T).min() < np.cos(BLIND)
    return out


def _turn(q):
    """How far the line q in a picture turns in all (radians), between any two of its places."""
    return np.ptp(np.unwrap(np.arctan2(*np.gradient(q, axis=0).T)))


def _way_of(q):
    """(tree, directions) of the points of the lines q, and some far away, so that there are any."""
    return (cKDTree(np.concatenate(q + [np.full((9, 2), -1e4)])),
            np.concatenate([unit(np.gradient(x, axis=0)) for x in q] + [np.zeros((9, 2))]))


def _way(v, q, z, wide, rgb, others):
    """The way a cable takes in a fixed picture near the smooth one q (a point every WAY_PX), and how many of its points speak
    against it: neither is it hidden there, nor has the picture its colour between two sides that have it less."""
    n, by = len(q), np.arange(-BAND_PX, BAND_PX + 1)
    t = unit(np.gradient(q, axis=0))
    N = np.c_[-t[:, 1], t[:, 0]]
    Q = q[:, None] + by[:, None] * N[:, None]
    u = Q.reshape(-1, 2)
    inside = ((u > 2) & (u < [v.w - 3, v.h - 3])).all(1)
    d, k = v.over[0].query(u, k=4)
    cross = np.abs((v.over[1][k] * np.repeat(t, len(by), 0)[:, None]).sum(-1)) < 0.8
    hidden = (~inside | ~at(v.valid, u).astype(bool) | (at(v.first, u) < np.repeat(z, len(by)) - 0.02)
              | (cross & (d < v.over[2][k] + 2)).any(1))
    I, like = at(v.img, u).astype(float), []
    for s in (-1, 1):
        b = u + s * (wide / 2 + 2.5) * np.repeat(N, len(by), 0)
        S, hidden = at(v.img, b).astype(float), hidden | ~at(v.valid, b).astype(bool)
        g = rgb - S
        like.append(((I - S) * g).sum(1) / np.maximum((g ** 2).sum(1), 400))
    bad = np.where(hidden, 0, np.clip(1 - np.min(like, 0) / 0.4, 0, 1)).reshape(n, -1)
    far = np.abs(by)
    C, back = np.where(far > 0, 99.0, 0), []
    for b in bad:                                                           # the cheapest way through the band
        o = np.stack([np.r_[99.0, C[:-1] + 0.1], C, np.r_[C[1:] + 0.1, 99.0]])
        back.append(o.argmin(0) - 1)
        C = o.min(0) + b + 0.002 * far
    k = [BAND_PX]
    for o in back[:0:-1]:
        k.append(k[-1] + o[k[-1]])
    k = np.array(k[::-1])
    i = np.arange(n)
    d, m = others[0].query(Q[i, k], k=3)                                    # another cable along there: the picture shows that one
    other = ((d < wide) & (np.abs((others[1][m] * t[:, None]).sum(-1)) > 0.8)).any(1)
    return (gaussian_filter1d(Q[i, k], 2, axis=0, mode="nearest"), (bad[i, k] > 0.5).sum(),
            (hidden.reshape(n, -1)[i, k] | other).sum(), hidden.reshape(n, -1)[i, k])


def joined(W, views):
    """W with the ends joined that are one cable's: of one kind and width, with a way between them in a picture that bends no
    tighter than a cable does and that is hidden or has the cable's own look. Past the edge of all pictures nothing is known.
    Among W may be each "bit" of a line, measured but too short or dark to stay by itself: then only these are joined on."""
    costs, E, d = [], [(k, e) for k in range(len(W)) for e in (0, 1)], np.log([w["d"] for w in W])
    kin, bit = alike([_own(w) for w in W]) if W else [], [w.get("bit", False) for w in W]
    for v in (v for v in views if v.valid.any()):
        U = [v.uv(w["X"]) for w in W]
        for n, (i, x) in enumerate(E):
            for j, y in E[n + 1:]:
                (p, zp), (q, zq) = [[f[::1 if e else -1] for f in U[k]] for k, e in ((i, x), (j, y))]
                if (i == j or not kin[i, j] or any(bit) and not (bit[i] or bit[j])
                        or not 4 < np.linalg.norm(p[-1] - q[-1]) < WAY_MOST or min(zp[-1], zq[-1]) < 0.1):
                    continue
                wide = [np.exp(d[k]) * v.K[0, 0] / z[-1] for k, z in ((i, zp), (j, zq))]
                unlike = abs(np.log(wide[0] / wide[1]))
                c = np.r_[p[-1:], curve(p[-1], _ends(p)[1][1], q[-1], -_ends(q)[1][1], WAY_PX), q[-1:]]
                if unlike > 0.7 or along(c)[-1] > min(WAY_MOST, 3 * along(p)[-1], 3 * along(q)[-1]) or len(c) < 4:
                    continue
                z = np.linspace(zp[-1], zq[-1], len(c))
                others = _way_of([u for k, (u, _) in enumerate(U) if k not in (i, j)])
                c, bad, hid, dark = _way(v, c, z, max(wide), np.median(np.concatenate([W[i]["rgb"], W[j]["rgb"]]), 0), others)
                whole = np.concatenate([p[-12:], c, q[::-1][:12]])
                s = along(whole)
                whole = np.stack([np.interp(np.arange(0, s[-1], WAY_PX), s, f) for f in whole.T], 1)
                if bad * WAY_PX > max(3, AGAINST * WAY_PX * (len(c) - hid)) or tight(whole, RIGID * np.mean(wide)).any():
                    continue
                if any(_turn(c[a]) > BLIND for a in runs(dark, 3)):
                    continue
                k = (0.3 * len(c) + 0.7 * hid) * WAY_PX / WAY_MOST + bad / len(c) + 0.6 * (hid / len(c)) ** 2 + 0.3 * unlike
                costs.append((k, (i, x), (j, y), v.C + v.rays(c) * z[:, None]))
    within = lambda X: np.any([((q > 6) & (q < [v.w - 7, v.h - 7])).all(1) for q, v in ((v.uv(X)[0], v) for v in views)], 0).all()
    ahead = {(k, e): _ends(W[k]["X"])[e] for k, e in E}
    costs = sorted((c for c in costs if along(c[3])[-1] < 2 * GAP_M and within(np.concatenate([c[3]] + [(p + 0.015 * t)[None] for p, t in map(ahead.get, c[1:3])]))),
                   key=lambda c: c[0])
    M, out = pair([c[:3] for c in costs], LOOSE, 0.1), []
    ways = {e: Y for k, a, b, X in costs[::-1] if M.get(a) == b for e, Y in ((a, X), (b, X[::-1]))}
    for ch in walk(len(W), M):
        parts = []
        for i, e in ch:
            w, back = W[i], slice(None, None, -1 if e else 1)
            parts.append([w[n][back] for n in ("X", "cls", "rgb")])
            if (i, e) != ch[-1]:
                Y = ways[i, 1 - e][1:-1]
                parts.append([Y, np.full(len(Y), 2), np.tile(parts[-1][2][-1], (len(Y), 1))])
        o = [W[i] for i, _ in ch]
        out.append(o[0] if len(ch) == 1 else dict(_evenly(*map(np.concatenate, zip(*parts))), views=set().union(*(w["views"] for w in o)), sure=any(w.get("sure") for w in o),
                                                  bit=all(w.get("bit") for w in o), d=np.average([w["d"] for w in o], weights=[len(w["X"]) for w in o])))
    return out


def into(W, views):
    """W with every end that runs up to another wire of its kind close by drawn on to it, to run along it from there: cables end
    in a bundle, not beside it."""
    W, d = list(W), np.log([w["d"] for w in W])
    kin = alike([_own(w) for w in W]) & (np.abs(d[:, None] - d) < 0.35) if W else []
    for k, w in enumerate(W):
        for e in (1, 0):
            p, t = _ends(w["X"])[e]
            O = [o["X"] for i, o in enumerate(W) if i != k and kin[k, i]]
            if not O or along(w["X"])[-1] < STUB:
                break
            Z, on = np.concatenate(O), np.concatenate([unit(np.gradient(o, axis=0)) for o in O])
            tip = np.concatenate([np.r_[1, np.zeros(len(o) - 2), 1] for o in O])
            g, u = Z - p, t
            for v in (views[i] for i in w.get("views", ()) if w["cls"][-e] == 2):   # its distance is assumed: as the picture has it
                r = unit(p - v.C)
                g, u = np.where(np.abs(g @ r) < DEEP_M, 1, 9)[:, None] * (g - (g @ r)[:, None] * r), unit(t - (t @ r) * r)
            d = np.linalg.norm(g, axis=1)
            ahead = g @ u > INTO * d
            m = np.where(ahead, d, 9).argmin()
            on = on[m] * np.sign(on[m] @ t)
            if (not ahead[m] or d[m] > INTO_M or np.where(ahead | (tip[m] > 0), 9, d).min() < BY_M
                    or np.linalg.norm(Z - p, axis=1).min() < 0.008):
                continue
            X, back = w["X"], slice(None, None, -1 if e else 1)
            for v in (views[i] for i in w.get("views", ()) if w["cls"][-e] == 2):   # and what is assumed of it takes the other's distance
                f = np.cumprod(w["cls"][back] == 2)
                f = f * (1 - (not f.all()) * np.cumsum(f) / (f.sum() + 1))
                X = X + f[back, None] * unit(X - v.C) * ((Z[m] - _ends(X)[e][0]) @ unit(p - v.C))
            p, t = _ends(X)[e]
            Y = np.r_[curve(p, t, Z[m], on, STEP), Z[m:m + 1]]
            whole = np.r_[X[-15:] if e else X[14::-1], Y]
            if _empty(Y, views).any() or tight(whole, RIGID * w["d"]).any():
                continue
            ends = [X, Y], [w["cls"], np.full(len(Y), 2)], [w["rgb"], np.tile(w["rgb"][-e], (len(Y), 1))]
            w = dict(w, **{n: np.concatenate(v if e else [v[1][::-1], v[0]]) for n, v in zip(("X", "cls", "rgb"), ends)})
        W[k] = w
    return W


def missed(W, R, views, plane, sam):
    """What a fixed picture shows as a wire and no cable runs along, as cables of their own: the choice took each of its pieces for
    itself and left it. Its distance is that of the cable it goes on in, or runs beside, or of what lies behind it."""
    out = []
    for i, v in enumerate(views):
        for r in sorted(R[i], key=lambda r: -len(r["z"])):
            A = W + out
            if not A:
                return out
            uz = [v.uv(w["X"]) for w in A]
            q, z = (np.concatenate([x[k] for x in uz]) for k in (0, 1))
            t, rgb = np.concatenate([unit(np.gradient(x[0], axis=0)) for x in uz]), np.concatenate([w["rgb"] for w in A])
            d, k = cKDTree(q).query(r["xy"], k=min(8, len(q)))
            along_ = np.abs((unit(np.gradient(r["xy"], axis=0))[:, None] * t[k]).sum(-1)) > 0.8
            on = np.where(along_, d, 99)
            there, near = on.min(1) < np.maximum(0.5 * r["w"], 3), k[np.arange(len(k)), on.argmin(1)]
            off = np.abs(((q[k[:, 0]] - r["xy"]) * t[k[:, 0]]).sum(1))
            side = along_[:, 0] & (off < 0.5 * d[:, 0])                     # past another's end, or across it, is not beside it
            by = ~there & side & (d[:, 0] < BESIDE_PX) & (np.linalg.norm(rgb[k[:, 0]] - r["rgb"], axis=1) < 50)
            two = (r["with"] >= 0) | (r["says_arm"] < 0.35)     # a line's own depth alone may be that of what is behind it
            sure = r["known"] & (np.convolve(two, np.ones(STRETCH + 1))[STRETCH // 2:][:len(two)] > 0)
            p = dict(r, view=i, known=sure | there, bundled=by & ~sure,
                     z=np.where(there, z[near], np.where(by & ~sure, z[k[:, 0]], r["z"])))
            for a in runs(~there, 4, 8):
                gap = there[:a[0]].any() and there[a[-1]:].any()            # between two parts that stand it is a wire, however short
                a = np.arange(max(a[0] - 1, 0), min(a[-1] + 2, len(there)))
                w, = assemble([_part(p, a)], [[(0, 0)]], views, plane)
                w["bundle"] = by[a].mean()
                size = along(w["X"])[-1]
                if (gap and size < SHORT or size > STUB and stays(w, sam) and borne(w, sam, views)) and not _empty(w["X"], views).any():
                    out.append(w)
    return out


def _reason(w, e, others, views):
    """Why a wire ends there, for the log."""
    X = w["X"][-1 if e else 0]
    t = unit(X - w["X"][-min(6, len(w["X"])) if e else min(5, len(w["X"]) - 1)])
    if others is not None and others.query(X)[0] < 0.012:
        return "at another wire"
    for v in (views[i] for i in sorted(w["views"])):
        q, z = v.uv(np.array([X, X + 0.015 * t]))
        i = np.round(q).astype(int)
        if (i < 6).any() or (i[:, 0] >= v.w - 6).any() or (i[:, 1] >= v.h - 6).any():
            return "at the picture's edge"
        if not at(v.valid, q).all():
            return "behind the robot"
        if at(v.first, q[1:])[0] < z[1] - 0.02:
            return "behind a thing"
        if abs(at(v.behind, q[:1])[0] - z[0]) < 0.015:
            return "at a surface"
    return "in the air"


def _near(lines, v):
    """The lines with "near": how much narrower one close to the camera would be at the distance the look is fitted for, where
    the depth camera has the distance of most of it (of a coloured one: a thin black or pale one gives it nonsense)."""
    out = []
    for l in lines:
        l = dict(l, xy=np.asarray(l["xy"], float), blue=coloured(np.median(l["rgb"], 0)) > 0.12)
        i, z = own_depth(l, v)
        out.append(dict(l, near=min(np.median(z) / USUAL, 1) if l["blue"] and len(np.unique(i)) > 0.6 * len(l["xy"]) else 1))
    return out


# ------------------------------------------------------------------------------------------------------------------------ all of it
def cables(state, found, say=lambda *a: None):
    """(all cables with what the choice asks of them, the fixed pictures, the lists of lines of all pictures, the arm's lines on
    the table, what is known of each line)"""
    names, sam = [s for s in ("right", "left") if s in state["plate"]], state.get("sam") or {}
    lines = [found.get(s + " plate", []) for s in names]
    views = [fixed(state, s, []) for s in names]
    C = [chains(_near(l, v), sam.get(s + " plate")) for s, l, v in zip(names, lines, views)]
    if len(names) == 1:                                                     # one camera: a second one that shows nothing
        p = state["plate"][names[0]]
        blind = dict(p, valid=np.zeros_like(np.asarray(p["valid"])))
        views.append(fixed(dict(state, plate={names[0]: blind}), names[0], []))
        C.append([])
    for i, l in enumerate(C[0] + C[1]):
        l["id"] = i
    for v, s, c in zip(views, names, C):
        v.over = _way_of([l["xy"] for l in c]) + (np.concatenate([l["w"] / 2 for l in c] + [np.zeros(9)]),)
        v.img = state["plate"][s]["img"]
    pictures = arm(state, found)
    f = views[0].K[0, 0]                                                    # as wide as it would be in a fixed picture
    odds = lambda l, thick: (lambda x: LOOK[False][0] + x @ np.array(LOOK[False][1:]))(
        look(dict(l, w=np.full(len(l["xy"]), thick / FILL * f / USUAL)), 0, len(l["xy"])))
    flat = on_table(pictures, state["plane"], odds)
    if not C[0] + C[1]:
        return [], views, [], flat, [[], []]
    R = measure(C, views, pictures, say)
    P, sure = pieces(R)
    ways = walk(len(P), link(P, sure, views))
    W = assemble(P, ways, views, state["plane"])
    _bundles(W, P, ways)
    say(f"{len(P)} pieces, {len(W)} cables")
    return W, views, [_Lines(v, c, 1.0) for v, c in zip(views, C)] + [_Lines(v, v.lines, 0.15) for v in pictures], flat, R


def _middle(x, by):
    """The median of the rows x, each of the weight `by`."""
    o = np.argsort(x, 0)
    return np.take_along_axis(x, o, 0)[(np.cumsum(by[o], 0) >= by.sum() / 2).argmax(0), np.arange(x.shape[1])]


def kinds(W):
    """[(colour, width)] of W: cables of one kind, of one hue or both black or both white, differ by the light alone and get one
    colour, and one width where theirs is within a quarter of it, or up to half more for a clear hue: its strands side by side look
    wider, but black cables come in many widths. The long and well measured ones say which."""
    if not W:
        return []
    c, d = np.minimum([np.median(w["rgb"], 0) / LIT for w in W], 255), np.array([[w["d"]] for w in W])
    sure = np.array([len(w["X"]) * (0.2 + np.mean(w["cls"] == 0)) for w in W])
    kind = connected_components(alike([_own(w) for w in W]))[1]
    for k in set(kind):
        k = np.flatnonzero(kind == k)
        c[k], m = _middle(c[k], sure[k]), _middle(d[k], sure[k])
        most = 1.5 if _tinted(_own(W[k[0]])[None] / LIT)[0] else 1.25
        d[k] = np.where((d[k] > 0.75 * m) & (d[k] < most * m), m, d[k])
    return list(zip(c, d[:, 0]))


def _laid(X, r, views, plane):
    """The cable X, its axis moved up to its radius r over the table: on the line of sight of a fixed picture that shows it."""
    h, up, G = X @ plane[0] + plane[1], np.zeros(len(X)), np.tile(plane[0], (len(X), 1))
    for v in views[::-1]:
        q, s = v.uv(X - h[:, None] * plane[0])[0], unit(v.C - X)
        under = (v.C + v.rays(q) * at(v.behind, q)[:, None]) @ plane[0] + plane[1]
        on = binary_closing(np.pad((np.abs(under) < 0.006) & (h > -ON_M), HOLE), np.ones(HOLE))[HOLE:-HOLE]
        on &= (h < r) & (h > -ON_M)                                         # the table under it, not past its edge
        up, slant = np.where(on, r - h, up), np.maximum(s @ plane[0], 0.2)[:, None]
        G = np.where((on & at(v.valid, v.uv(X)[0]).astype(bool))[:, None] & (slant > 0.2), s / slant, G)
    return X + np.maximum(up, gaussian_filter1d(up, 3, mode="nearest"))[:, None] * gaussian_filter1d(G, 3, axis=0, mode="nearest")


def solve(state, found, log=lambda *a: None):
    """{"wires": [...], "poses": {}}; state: the build's, with "arm" the arm's pictures if they were placed and "sam" {picture:
    the model's answers for stretches(its lines)} if it was asked; found: {picture: its lines}."""
    W, views, pictures, flat, R = cables(state, found, log)
    _kin(W, state.get("sam"))
    good = [stays(w, state.get("sam")) and borne(w, state.get("sam"), views) for w in W]
    bits = [dict(w, bit=True) for w, y in zip(W, good) if not y and w["room"] < 0.7 and len(w["X"]) * STEP < GAP_M and (w["cls"] == 0).all()]
    W = [w for w, y in zip(W, good) if y]
    for w in W:
        settle(w, pictures)
    W = [w for w in alone(W, views) if along(w["X"])[-1] > (0.04 if (w["cls"] == 0).sum() * STEP > 0.03 else STUB)]
    shown = lambda w: [dict(w, **{n: w[n][k] for n in ("X", "cls", "rgb")}) for k in runs(~_empty(w["X"], views), int(STUB / STEP))]
    W = [p for w in W for p in ([w] if (w["cls"] == 0).any() else shown(w))]
    n, d = state["plane"]
    for w in lying(*flat, (n, d), [w["X"] for w in W if np.median(w["X"] @ n + d) > 0.03]):
        W += shown(dict(_evenly(w["X"], np.zeros(len(w["X"]), int), np.tile(w["rgb"], (len(w["X"]), 1))), d=w["d"], views=set()))
    W += missed(W, R, views, state["plane"], state.get("sam"))
    W = joined(once(W, views), views)
    if bits:                                                                # a bit goes on only with a cable that surely stays
        W = [w for w in joined([w for w in W if w.get("sure")] + bits, views) if not w.get("bit")] + [w for w in W if not w.get("sure")]
    whole = [(dict(w, X=X), ~(tight(w["X"], RIGID * w["d"], KINK) | through | over
                              | _beside(w["X"], (w["cls"] == 2) & ~through, _empty(w["X"], views, STUB, (n, d)),
                                        _empty(w["X"], [views[i] for i in w["views"]], OWN_M, (n, d)))))
             for w in into(W, views) for (X, over), through in [(_parted(w, views), _through(w, views))]]
    W = [dict(w, **{n: w[n][k] for n in ("X", "cls", "rgb")}) for w, k in whole for k in runs(k, 10)]
    out = []
    for k, (w, (colour, width)) in enumerate(zip(W, kinds(W))):
        r = float(np.clip(FILL * width / 2, LEAST_R, MOST_R))
        if len(w["views"]) == 1:                                            # one picture put its middle half its OWN width behind what it measured
            v = views[min(w["views"])]
            w["X"] = w["X"] + unit(w["X"] - v.C) * (0.5 * FILL * (width - w["d"]) * gaussian_filter1d(1.0 * (w["cls"] == 0), 3, mode="nearest"))[:, None]
        w["X"] = _laid(w["X"], r, views, state["plane"])
        others = [o["X"] for i, o in enumerate(W) if i != k]
        others = cKDTree(np.concatenate(others)) if others else None
        out.append(dict(id=k, P=w["X"].tolist(), r=r, cls=w["cls"].tolist(),
                        sd=np.array([0.002, 0.005, 0.02])[w["cls"]].tolist(), colour=np.tile(colour, (len(w["X"]), 1)).tolist(),
                        views=sorted(["right plate", "left plate"][v] for v in w["views"]), sure=bool(w.get("sure"))))
        log(f"wire {k}: {1000 * along(w['X'])[-1]:.0f} mm, {np.mean(w['cls'] == 0):.0%} measured, ends "
            + " and ".join(_reason(w, e, others, views) for e in (0, 1)))
    log(f"{len(out)} wires, {sum(along(np.array(w['P']))[-1] for w in out):.2f} m")
    return dict(wires=out, poses={})


# ------------------------------------------------------------------------------------------------------------------------- the tube
def tube(P, r, sides=10):
    """A closed tube round the centre line P: (vertices, triangles seen anticlockwise from outside)."""
    P = np.asarray(P, float)
    P = P[np.r_[True, np.linalg.norm(np.diff(P, axis=0), axis=1) > 1e-7]]
    t = unit(np.gradient(P, axis=0))
    U = [np.cross(t[0], np.eye(3)[np.abs(t[0]).argmin()])]
    for k in t:                                                             # carried along without turning about the wire
        U.append(unit(U[-1] - (U[-1] @ k) * k))
    U, a, e = np.array(U[1:]), np.arange(sides) * 2 * np.pi / sides, np.arange(sides)
    N = np.cos(a)[:, None] * U[:, None] + np.sin(a)[:, None] * np.cross(t, U)[:, None]
    f, m, k = (e + 1) % sides, (len(P) - 1) * sides, len(P) * sides         # k, k + 1: the ends' middles
    F = [np.r_[np.c_[i + e, i + f, i + f + sides], np.c_[i + e, i + f + sides, i + e + sides]] for i in range(0, m, sides)]
    return (np.r_[(P[:, None] + r * N).reshape(-1, 3), P[:1], P[-1:]],
            np.concatenate(F + [np.c_[0 * e + k, f, e], np.c_[0 * e + k + 1, m + e, m + f]]))
