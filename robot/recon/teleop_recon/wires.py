"""Wires as round tubes: lines found in the colour pictures (wirelines.py) -> whole cables in space (ADR 0040).

No depth camera sees a black 5 mm cable, but both fixed cameras' colour pictures do. A line there that is a wire is a wire;
only its distance is unknown. So first every line is judged by its look and by what a segmentation model answers when asked for
the thing under it, and lines that go on in each other are joined: long cables are easier to judge, and to place, than pieces.
Then each gets its distance (wiredepth.py), what both pictures show becomes one piece, and the pieces' ends are paired once
more, in space. What no second witness places is `assumed`: straight on between two measured stretches, else down onto what
lies behind it. Whole cables are judged again, and those that stay are moved a little until they run through their lines in
every picture.

The weights of the two judgements (LOOK, NEAR, STAY) are fitted on scenes with traced wires, for lines with the model's answers
and without. No random numbers, no clock."""
import numpy as np
from scipy.ndimage import gaussian_filter1d, median_filter
from scipy.spatial import cKDTree

from .wirelie import lying, on_table
from .wiredepth import FAR, FILL, along, arm, at, even, fixed, measure, normals, runs, unit

# weights begin
LOOK = {True: (16.87, 1.23, -0.5992, -2.892, -0.4814, 0.2676, -0.4441, 1.472, 2.175, 2.363, -0.6872),
        False: (0.0307, 1.13, -0.7335, 1.295, -0.6786, 0.8228)}
NEAR = {True: (-0.098, 0.983, 0.2327, 0.0606),
        False: (0.0512, 0.9854, 0.4557, 0.3447)}
STAY = {True: (-12.02, 1.325, 2.273, -0.631, 3.777),
        False: (-6.171, 1.089, 0.9991, -2.01, 2.195)}
# weights end
STRETCH = 40                    # points of a line that are judged together
BESIDE_PX = 45                  # wires come in bundles: what stands so near says something, too
UNLIKE = -1.5                   # a line less likely than this (log odds) joins no chain
GAP_PX, GAP_M = 70.0, 0.08      # the widest gap between two ends that go on in each other
SHARP_PX, SHARP = 24.0, 125.0   # and the gap and the turn (degrees) where neither end fits anything else
TURN = 70.0                     # degrees between them at most
ROOM_M = 1.15                   # from the nearer camera: what is only assumed goes no further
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
    c, w, q = np.median(l["rgb"][a:b], 0).astype(float), np.log(max(np.median(l["w"][a:b]), 1)), np.asarray(l["xy"][a:b], float)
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
def _kinks(q, turn=36.0, reach=6):
    """Where a line jumps onto another strand: it turns sharply within a few px."""
    s = along(q)
    t = np.arange(0, s[-1], 1.0)
    if len(t) < 4 * reach:
        return []
    y = gaussian_filter1d(np.stack([np.interp(t, s, c) for c in q.T], 1), 1.5, axis=0)
    a, b, out = unit(y[reach:-reach] - y[:-2 * reach]), unit(y[2 * reach:] - y[reach:-reach]), []
    c = np.degrees(np.arccos(np.clip((a * b).sum(1), -1, 1)))
    for k in np.argsort(-c, kind="stable"):
        if c[k] < turn:
            break
        if all(abs(t[k + reach] - o) > 2 * reach for o in out):
            out.append(t[k + reach])
    return sorted(np.searchsorted(s, out).tolist())


def _ends(q, m=8):
    """[(place, outward direction)] of a line's two ends."""
    k = min(m, len(q) - 1)
    return [(q[0], unit(q[0] - q[k])), (q[-1], unit(q[-1] - q[-1 - k]))]


def goes_on(A, ta, B, tb, reach, off, few):
    """What it costs that an end at A, outward ta, goes on in the one at B: the gap, the turn, and what is left of the turn when
    an arc has taken its part. None if it cannot; few: a gap so small has no direction."""
    g, tb = B - A, -tb
    d = np.linalg.norm(g)
    u, turn = g / max(d, 1e-9), np.degrees(np.arccos(np.clip(ta @ tb, -1, 1)))
    if d > reach or turn > TURN or (d > few and min(ta @ u, tb @ u) < 0.6) or (d <= few and ta @ g < -few):
        return None
    left = 2 * np.degrees(np.arccos(np.clip(unit(ta + tb) @ u, -1, 1))) if d > few else 0
    side = max(np.linalg.norm(g - (g @ t) * t) for t in (ta, tb))
    return 0.5 * d / reach + 0.45 * turn / 60 + 0.35 * left / 40 + 0.4 * side / off


def pair(costs, loose):
    """The cheapest pairing of ends {end: end}; costs [(cost, end, end)], an end left alone costs loose / 2. Greedy, then every
    exchange of two pairs that makes it cheaper."""
    cost, M = {}, {}
    for k, a, b in sorted(costs):
        cost[a, b] = cost[b, a] = k
        if k < loose and a not in M and b not in M:
            M[a], M[b] = b, a
    better = True
    while better:
        better = False
        for (a, b), k in cost.items():
            if M.get(a) == b:
                continue
            x, y = M.get(a), M.get(b)
            old = (cost[a, x] if x else loose / 2) + (cost[b, y] if y else loose / 2)
            rest = cost.get((x, y), loose) if x and y else loose
            new = k + (min(rest, loose) if x and y else loose / 2 * bool(x or y))
            if new < old - 1e-6:
                for e in (a, b, x, y):
                    M.pop(e, None)
                M[a], M[b] = b, a
                if rest < loose:
                    M[x], M[y] = y, x
                better = True
    return M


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
    return np.stack([2 * t ** 3 - 3 * t ** 2 + 1, t ** 3 - 2 * t ** 2 + t, -2 * t ** 3 + 3 * t ** 2, t ** 3 - t ** 2], 1) @ np.stack(
        [p0, t0 * g, p1, t1 * g])


def _same_thing(P, lines, sam):
    """(n, n): the share of a piece's points in the mask the model draws from another one, the better of both ways."""
    n, A = len(P), np.zeros((len(P), len(P)))
    first, q = np.cumsum([0] + [len(p["xy"]) for p in P]), np.concatenate([p["xy"] for p in P])
    for (i, a, b), r in zip(stretches(lines), sam):
        own = [k for k, p in enumerate(P) if p["line"] == i and min(b, p["at"][-1] + 1) - max(a, p["at"][0]) >= 5]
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
        c = [0] + _kinks(np.asarray(l["xy"], float)) + [len(l["xy"])]
        for a, b in zip(c[:-1], c[1:]):
            if b - a >= 7 and z[i][a:b].mean() > UNLIKE:
                P.append(dict(xy=np.asarray(l["xy"][a:b], float), w=np.asarray(l["w"][a:b], float), line=i, at=np.arange(a, b),
                              rgb=np.asarray(l["rgb"][a:b], float), s=np.full(b - a, z[i][a:b].mean()), seen=np.ones(b - a, bool)))
    if not P:
        return []
    same = _same_thing(P, lines, sam) if sam else None
    E, w, c = [_ends(p["xy"]) for p in P], [np.median(p["w"]) for p in P], [np.median(p["rgb"], 0) for p in P]
    q, who = np.concatenate([p["xy"] for p in P]), np.repeat(np.arange(len(P)), [len(p["xy"]) for p in P])
    tree, places, costs = cKDTree(q), cKDTree([e[0] for k in E for e in k]), []
    for x, y in sorted(places.query_pairs(GAP_PX)):
        (i, a), (j, b) = divmod(x, 2), divmod(y, 2)
        A, B = E[i][a], E[j][b]
        k = goes_on(*A, *B, GAP_PX, 25.0, 6.0) if i != j else None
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
        if np.clip(o["s"], -3, 3).sum() > 0 and len(o["xy"]) >= 12:
            out.append(o)
    return [even(o) for o in (_second(out) if out else out)]


def _second(P):
    """Chains whose free ends fit nothing else than each other: a sharp turn over a small gap, where the colour and the width
    agree."""
    while True:
        E, w, c = [_ends(p["xy"], 12) for p in P], [np.median(p["w"]) for p in P], [np.median(p["rgb"], 0) for p in P]
        fits = {}
        for a, b in sorted(cKDTree([e[0] for k in E for e in k]).query_pairs(SHARP_PX)):
            (i, x), (j, y) = divmod(a, 2), divmod(b, 2)
            (A, s), (B, t) = E[i][x], E[j][y]
            if (i != j and abs(np.log(w[i] / w[j])) < 0.35 and np.linalg.norm(c[i] - c[j]) < 40
                    and min(s @ (B - A), t @ (A - B)) > -6 and -s @ t > np.cos(np.radians(SHARP))):
                fits.setdefault(a, []).append(b)
                fits.setdefault(b, []).append(a)
        one = next(((a, f[0]) for a, f in sorted(fits.items()) if len(f) == 1 and len(fits[f[0]]) == 1), None)
        if one is None:
            return P
        (i, x), (j, y) = divmod(one[0], 2), divmod(one[1], 2)
        turned = lambda p, back: {k: v[::-1] if back and isinstance(v, np.ndarray) else v for k, v in p.items()}
        P = [p for k, p in enumerate(P) if k not in (i, j)] + [_joined(turned(P[i], x == 0), turned(P[j], y == 1), 2.0)]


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
                k = goes_on(X[a], T[a], X[b], T[b], GAP_M, 0.025, 0.006)
                if k is not None:
                    k += 0.35 * abs(np.log(thick[i] / thick[j]))
                    if not lead:                                            # the way between them has to show a line, or be hidden
                        Y = curve(X[a], T[a], X[b], -T[b], 0.006)
                        k += 0.35 * (1 - _shown(Y, views)) * min(len(Y) / 4, 1) if len(Y) else 0
            else:
                for v in sorted({P[i]["view"] if not known[a] else P[j]["view"], P[j]["view"] if not known[b] else P[i]["view"]}):
                    q, t = Q[v]
                    if np.isfinite(q[[a, b]]).all():
                        k = goes_on(q[a], t[a], q[b], t[b], GAP_PX, 25.0, 6.0) or k
            if k is None and not lead:
                continue
            k = (0.45 if k is None else k) + 0.6 * np.linalg.norm(tone[i] - tone[j]) / 80 - 0.5 * lead
            if i != j or k <= 0.3:
                costs[ends[a], ends[b]] = k
    return pair([(k, a, b) for (a, b), k in costs.items()], 0.9)


def _shown(X, views):
    """The share of points where a fixed picture shows some line: the cable itself, or one that hides it."""
    return np.mean(np.any([at(np.minimum(v.near[0][0], v.near[1][0]), v.uv(X)[0]) < 4 for v in views], 0))


# ----------------------------------------------------------------------------------------------- the distance of what one picture shows
def _estimate(p, v, plane, first=None, last=None, steep=1.0):
    """The distances of a piece where they are not known. Between two near known ends straight on; else as far back as what lies
    behind it, but no steeper than `steep`: it comes down from a known end onto the surface and crosses a gap between two
    things. An end that never gets down there keeps its distance."""
    known, n, f = p["known"] | p["bundled"], len(p["z"]), v.K[0, 0]
    back = np.where(at(v.behind, p["xy"]) < FAR, at(v.behind, p["xy"]), np.nan)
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
        room = [(at(views[p["view"]].things, p["xy"]) > FAR) & ~p["known"] for p in all_]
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


def stays(w, sam):
    if w["room"] > 0.7 or w["far"] > 1.35:                                  # the room behind the scan
        return False
    c = STAY[bool(sam)]
    return c[0] + cable_look(w) @ np.array(c[1:]) > 0


# ------------------------------------------------------------------------------------------------------------------- the last fit
class _Lines:
    """All points of a picture's lines."""

    def __init__(self, v, lines, weight):
        L = [l for l in lines if len(l["xy"]) > 3]
        self.v, self.weight, self.q = v, weight, np.concatenate([np.asarray(l["xy"], float) for l in L] + [np.full((1, 2), -1e4)])
        self.t = np.concatenate([unit(np.gradient(np.asarray(l["xy"], float), axis=0)) for l in L] + [np.zeros((1, 2))])
        self.rgb = np.concatenate([np.asarray(l["rgb"], float) for l in L] + [np.zeros((1, 3))])
        self.tree = cKDTree(self.q)

    def pull(self, X, rgb, reach):
        """Per point of a cable: how far off (px) the line it lies on is, the direction in space that moves it there, the weight."""
        v, i = self.v, np.arange(len(X))
        u, z = v.uv(X)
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
        for p in pictures:
            e, J, a = p.pull(X, w["rgb"], 6.4 if it < 2 else 4.0)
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
                g = unit(g) if np.linalg.norm(g) > 1e-5 else unit(np.cross(t[m], u[m]))
                far = np.abs(along(w["X"]) - along(w["X"])[m])
                w["X"] = w["X"] + (r - d[m]) * np.exp(-(far / 0.012) ** 2)[:, None] * g
        for a in runs(keep, 5):
            out.append(dict(w, X=w["X"][a], cls=w["cls"][a], rgb=w["rgb"][a]))
    return out


def _denied(X, views):
    """Whether a fixed picture that shows a good part of a wire found on the table has no line there."""
    for v in views:
        q, z = v.uv(X)
        sees = at(v.valid, q).astype(bool) & (q > 2).all(1) & (q < [v.w - 3, v.h - 3]).all(1) & (z < at(v.first, q) + 0.02)
        if sees.mean() > 0.2 and (at(np.minimum(v.near[0][0], v.near[1][0]), q)[sees] < 5).mean() < 0.4:
            return True
    return False


def _lengthened(w, W):
    """w with the wires of W whose ends go on in its own; those leave W."""
    for e in (1, 0):
        A, best = _ends(w["X"])[e], (1.0, None, None)
        for k, o in enumerate(W):
            for f, B in enumerate(_ends(o["X"])):
                c = goes_on(*A, *B, GAP_M, 0.025, 0.006)
                if c is not None and np.linalg.norm(np.median(w["rgb"], 0) - np.median(o["rgb"], 0)) < 60 and c < best[0]:
                    best = c, k, f
        if best[1] is None:
            continue
        o = W.pop(best[1])
        turned = lambda p, back: [p[k][::-1] if back else p[k] for k in ("X", "cls", "rgb")]
        ends = turned(w, e == 0), turned(o, best[2] == 1)                   # up to the gap, and on from it
        w = dict(_evenly(*(np.concatenate(k) for k in zip(*ends))), d=max(w, o, key=lambda p: len(p["X"]))["d"],
                 views=w["views"] | o["views"])
    return w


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


# ------------------------------------------------------------------------------------------------------------------------ all of it
def cables(state, found, say=lambda *a: None):
    """(all cables with what the choice asks of them, the fixed pictures, the lists of lines of all pictures, the arm's lines on
    the table)"""
    names, sam = [s for s in ("right", "left") if s in state["plate"]], state.get("sam") or {}
    lines = [found.get(s + " plate", []) for s in names]
    C = [chains(l, sam.get(s + " plate")) for s, l in zip(names, lines)]
    views = [fixed(state, s, c) for s, c in zip(names, C)]
    if len(names) == 1:                                                     # one camera: a second one that shows nothing
        p = state["plate"][names[0]]
        blind = dict(p, valid=np.zeros_like(np.asarray(p["valid"])))
        views.append(fixed(dict(state, plate={names[0]: blind}), names[0], []))
        C.append([])
    for i, l in enumerate(C[0] + C[1]):
        l["id"] = i
    pictures = arm(state, found)
    f = views[0].K[0, 0]                                                    # as wide as it would be in a fixed picture
    odds = lambda l, thick: (lambda x: LOOK[False][0] + x @ np.array(LOOK[False][1:]))(
        look(dict(l, w=np.full(len(l["xy"]), thick / FILL * f / 0.7)), 0, len(l["xy"])))
    flat = on_table(pictures, state["plane"], odds)
    if not C[0] + C[1]:
        return [], views, [], flat
    R = measure(C, views, pictures, say)
    P, sure = pieces(R)
    ways = walk(len(P), link(P, sure, views))
    W = assemble(P, ways, views, state["plane"])
    _bundles(W, P, ways)
    say(f"{len(P)} pieces, {len(W)} cables")
    return W, views, [_Lines(v, c, 1.0) for v, c in zip(views, C)] + [_Lines(v, v.lines, 0.15) for v in pictures], flat


def solve(state, found, log=lambda *a: None):
    """{"wires": [...], "poses": {}}; state: the build's, with "arm" the arm's pictures if they were placed and "sam" {picture:
    the model's answers for stretches(its lines)} if it was asked; found: {picture: its lines}."""
    W, views, pictures, flat = cables(state, found, log)
    W = [w for w in W if stays(w, state.get("sam"))]
    for w in W:
        settle(w, pictures)
    W = [w for w in alone(W, views) if along(w["X"])[-1] > (0.04 if (w["cls"] == 0).sum() * STEP > 0.03 else STUB)]
    n, d = state["plane"]
    for w in lying(*flat, (n, d), [w["X"] for w in W]):
        if _denied(w["X"], views):
            continue
        w = dict(_evenly(w["X"], np.zeros(len(w["X"]), int), np.tile(w["rgb"], (len(w["X"]), 1))), d=w["d"], views=set())
        W.append(_lengthened(w, W))
    out = []
    for k, w in enumerate(W):
        colour, others = np.minimum(np.median(w["rgb"], 0) / LIT, 255), [o["X"] for i, o in enumerate(W) if i != k]
        others = cKDTree(np.concatenate(others)) if others else None
        out.append(dict(id=k, P=w["X"].tolist(), r=float(np.clip(FILL * w["d"] / 2, LEAST_R, MOST_R)), cls=w["cls"].tolist(),
                        sd=np.array([0.002, 0.005, 0.02])[w["cls"]].tolist(), colour=np.tile(colour, (len(w["X"]), 1)).tolist(),
                        views=sorted(["right plate", "left plate"][v] for v in w["views"])))
        log(f"wire {k}: {1000 * along(w['X'])[-1]:.0f} mm, {np.mean(w['cls'] == 0):.0%} measured, ends "
            + " and ".join(_reason(w, e, others, views) for e in (0, 1)))
    log(f"{len(out)} wires, {sum(along(np.array(w['P']))[-1] for w in out):.2f} m")
    return dict(wires=out, poses={})


# ------------------------------------------------------------------------------------------------------------------------- the tube
def _direction(P):
    k = np.arange(len(P))
    return unit(P[np.minimum(k + 1, len(P) - 1)] - P[np.maximum(k - 1, 0)])


def tube(P, r, sides=10):
    """A closed tube round the centre line P: (vertices, triangles seen anticlockwise from outside)."""
    P = np.asarray(P, float)
    P = P[np.r_[True, np.linalg.norm(np.diff(P, axis=0), axis=1) > 1e-7]]
    t = _direction(P)
    U = [np.cross(t[0], np.eye(3)[np.abs(t[0]).argmin()])]
    for k in t:                                                             # carried along without turning about the wire
        U.append(unit(U[-1] - (U[-1] @ k) * k))
    U, a, e = np.array(U[1:]), np.arange(sides) * 2 * np.pi / sides, np.arange(sides)
    N = np.cos(a)[:, None] * U[:, None] + np.sin(a)[:, None] * np.cross(t, U)[:, None]
    f, m, k = (e + 1) % sides, (len(P) - 1) * sides, len(P) * sides         # k, k + 1: the ends' middles
    F = [np.r_[np.c_[i + e, i + f, i + f + sides], np.c_[i + e, i + f + sides, i + e + sides]] for i in range(0, m, sides)]
    return (np.r_[(P[:, None] + r * N).reshape(-1, 3), P[:1], P[-1:]],
            np.concatenate(F + [np.c_[0 * e + k, f, e], np.c_[0 * e + k + 1, m + e, m + f]]))
