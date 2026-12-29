"""A re-scan takes over the last full scan's cables that its own pictures show unchanged (ADR 0040): the arm's sweep shows a full scan
cables that a still of the fixed cameras does not solve. Those cameras stand still, so a cable that lies as it lay looks the same at the
same pixels, whatever its line says of its place in space. Moved ones are dropped whole: a wrong cable weighs more than a missing one."""
import collections
import itertools
import json
import os

import cv2
import numpy as np
from scipy.ndimage import gaussian_filter1d, maximum_filter1d, uniform_filter1d
from scipy.spatial import cKDTree

from .geom import project
from .wiredepth import at, normals, runs
from .wirestep import _along

VERSION, STEP, SIDE = 3, 0.004, np.arange(-8, 9)    # of the file (it is in its name); m between a cable's points; the pixels across it
WINDOW, SEEN, CONTRAST, FIT = 21, 0.33, 6, 0.97     # points compared together; the part both must show; flatter (grey levels) says nothing; the same
MOVED_M, BETWEEN, BESIDE = 0.02, 50, 20             # so much changed: it has moved; unseen points kept between two unchanged stretches, beside one
APART_M, LINE_PX, LEAST, STILL_PX = 0.012, 3, 8, 0.3        # nearer in space two are the same cable; on one line in a picture; points of a piece; shifted
GAP_M, HOLE_M = 0.1, 0.02                           # a whole cable goes on over so much that was not stored, or not taken over
SHORT_M, ALONE_M = 0.05, 0.2                        # longer is a stretch with a loose end; one of several with two


def _pictures(plate, depth):
    """Of each fixed camera its grey picture, what of it can be used, K, T, and its depth picture (K, T, m), by their names in the file."""
    return {f"{c} {i}": x for c in depth for i, x in enumerate((
        cv2.cvtColor(np.uint8(plate[c]["img"]), cv2.COLOR_RGB2GRAY), np.uint8(plate[c]["valid"]), plate[c]["K"], plate[c]["T"], *depth[c]))}


def _across(grey, ok, K, T, near_K, near_T, near, P):
    """(n, 17): a picture's grey levels (float32) across each point of P; -1 where it does not show them all or a thing hides P (near: with an edge of 1)."""
    (q, _), (i, z) = project(K, T, P), project(near_K, near_T, P)
    X = np.float32(q[:, None] + SIDE[:, None] * normals(gaussian_filter1d(q, 2, axis=0, mode="nearest"))[:, None])
    seen = cv2.remap(ok, X, None, cv2.INTER_NEAREST).all(1) & ~(((d := at(near, i + 1)) > 0) & (d < z - 0.03))
    return np.where(seen[:, None], cv2.remap(grey, X, None, cv2.INTER_LINEAR), -1)


def shifted(old, new):
    """By how many pixels a camera's picture has moved; 0, it stands: a third of its corners are where they were, whatever moved on the table."""
    blur = lambda x: cv2.blur(x, (25, 25))              # what is left without it is the same in any light
    a, b = (np.uint8(np.clip(128 + 40 * x / (np.sqrt(blur(x * x)) + 3), 0, 255)) for x in (g - blur(g) for g in np.float32([old[0], new[0]])))
    p = cv2.goodFeaturesToTrack(a, 200, 0.01, 12, mask=cv2.erode(old[1] & new[1], np.ones((15, 15))))
    q, found, _ = cv2.calcOpticalFlowPyrLK(a, b, p := np.zeros((1, 1, 2), np.float32) if p is None else p, None)
    far = np.where(found[:, 0], np.linalg.norm(q - p, axis=2)[:, 0], np.inf)
    return 0 if (far < STILL_PX).sum() > max(len(p) / 3, 7) else np.median(far)


def _part(w, a, **more):
    """The points a of a cable, as a cable."""
    return {**w, **{n: [w[n][i] for i in a] for n in ("P", "cls", "sd", "colour")}, **more}


def save(path, wires, ok, plate, depth):
    """A full scan's cables where they may be kept (ok: per wire (n,) bool), and the fixed cameras' pictures (depth: {camera: (K, T, m)})."""
    keep = []
    for w, a in ((w, a) for w, k in zip(wires, ok) for a in runs(k, 3)):
        P, i, _ = _along(np.array(w["P"], float)[a], STEP)
        keep.append(_part(w, a[i.round().astype(int)], P=P.tolist()))
    os.makedirs(os.path.dirname(path), exist_ok=True)
    np.savez(tmp := f"{path}.{os.getpid()}.npz", wires=json.dumps(keep), **_pictures(plate, depth))
    os.replace(tmp, path)


def confirm(old, new):
    """Which points of a cable still lie there, from the cameras' pictures across it (cameras, n, 17): (cameras, n) those that a
    camera shows unchanged, (n,) those to keep, those that one shows changed. Brighter or darker light changes nothing."""
    w = ((old >= 0) & (new >= 0)).all(-1) * 1.0
    k = uniform_filter1d(w, WINDOW, axis=1, mode="constant")
    mean = lambda x: uniform_filter1d(w * x.mean(-1), WINDOW, axis=1, mode="constant") / np.maximum(k, 1e-9)
    a, b, ab = mean(old ** 2) - mean(old) ** 2, mean(new ** 2) - mean(new) ** 2, mean(old * new) - mean(old) * mean(new)
    asked, fits = (k > SEEN) & (a > CONTRAST ** 2), ab >= FIT * np.sqrt(np.maximum(a * b, 1e-3))
    same = asked & fits & ~(no := (asked & ~fits).any(0)) & (STEP * no.sum() < MOVED_M)
    keep = maximum_filter1d(same.any(0), 2 * BESIDE + 1, mode="constant")
    for a in runs(same.any(0), gap=BETWEEN):
        keep[a] = True
    return same, keep & ~no, no


def whole(says):
    """Whether a cable, of whose pieces confirm() says this, lies as it lay, its hidden parts too: seen unchanged somewhere and changed nowhere."""
    same, _, no = (np.concatenate(x, -1) for x in zip(*says))
    return same.any() and not no.any()


def coming(old, new):
    """Which points of a whole() cable come along: all but where a camera sees now what nothing can compare, as something stood before it at the
    full scan. That is no hidden part: confirm() says of it. What is APART_M away beyond a hole is the same cable."""
    then, now = (old >= 0).all(-1), (new >= 0).all(-1)
    keep = confirm(old, new)[1] | (then & now).any(0) | ~now.any(0)
    for a in runs(keep, gap=round(APART_M / STEP)):
        keep[a] = True
    return keep


def _joined(pieces):
    """A whole cable's pieces, straight on where less than GAP_M between two of them was not stored."""
    out = pieces[:1]
    for b in pieces[1:]:
        a, d = out[-1], np.subtract(b["P"][0], out[-1]["P"][-1])
        n = int(np.linalg.norm(d) / STEP)
        if n * STEP > GAP_M:
            out.append(b)
            continue
        out[-1] = {**a, "P": [*a["P"], *(a["P"][-1] + d * np.arange(1, n + 1)[:, None] / (n + 1)).tolist(), *b["P"]], "cls": [*a["cls"], *[2] * n, *b["cls"]],
                   **{k: [*a[k], *a[k][-1:] * n, *b[k]] for k in ("sd", "colour")}}
    return out


def _onto(w, end, Q, plate):
    """The points of a cable whose cut end (0, -1) is brought to the points Q, where another goes on: the nearest that is beside it, or on its line in a picture
    that shows it, along whose rays it moves, as a guess is wrong in depth; less and less up to its next measured point. As it is if that is too steep."""
    P, cls = np.array(w["P"], float)[::1 + 2 * end], np.array(w["cls"])[::1 + 2 * end]
    d, best = np.linalg.norm(Q - P[0], axis=1), (np.inf,)
    for c, v in plate.items():
        q, p = (project(v["K"], v["T"], x)[0] for x in (Q, P[:1]))
        i = np.where((f"{c} plate" in w["views"]) & (np.linalg.norm(q - p, axis=1) < 2 * LINE_PX) | (d < 2 * APART_M), d, np.inf).argmin()
        best = min(best, (d[i], i, np.linalg.inv(v["T"])[:3, 3]), key=lambda x: x[0])
    n = min(max([*np.flatnonzero(cls == 0), len(P)][0], LEAST), len(P))
    if best[0] < n * STEP / 2:
        x, to, C = np.clip(np.arange(len(P)) / n, 0, 1), Q[best[1]], best[2]
        k, far = (1 - x * x * (3 - 2 * x))[:, None], np.linalg.norm(to - C) / np.linalg.norm(P[0] - C)
        P = C + (P - C) * (1 + (far - 1) * k) + k * (to - C - (P[0] - C) * far)
    return P[::1 + 2 * end].tolist()


def _line(view, Q):
    """The points Q in a picture, to ask what is near them."""
    return cKDTree(project(view["K"], view["T"], Q)[0])


def _twice(view, P, line, near):
    """The stretches of P that run on a _line() in a picture, but not beside `near` (a tree) in space: both show one cable, so one is a wrong guess at it.
    Without their two last points: what is LINE_PX past the end of the line counts as on it, and would be missing between the two."""
    on = line.query(project(view["K"], view["T"], P)[0])[0] < LINE_PX
    on[on] = near.query(P[on])[0] > APART_M
    return [a[1:-1] for a in runs(on, LEAST, gap=4)]


def take(path, new, plate, depth, say):
    """A re-scan's cables: its own, `new`, and where it has none the kept ones: whole ones, of others the unchanged stretches. A cable stands
    once: where an own one runs on such a stretch's line in its picture, but elsewhere in space, its own goes, unless both cameras measured it there; else that
    stretch is not taken, nor is a short one with a loose end. Where one ends because the other goes on, they meet."""
    old = np.load(path)
    cameras = {c: [[x[f"{c} {i}"] for i in range(7)] for x in (old, _pictures(plate, depth))] for c in depth}
    cameras = {c: [(np.float32(grey), *x, np.pad(near, 1)) for grey, *x, near in v] for c, v in cameras.items()}      # once: every cable is asked for
    for c, px in [(c, shifted(*x)) for c, x in cameras.items()]:
        if px and cameras.pop(c):
            say(f"  wires: {c}: the camera has moved since the full scan, by about {px:.1f} px: its picture is not asked")
    across = lambda P: [np.array([_across(*x[k], P) for x in cameras.values()] or [np.full((len(P), len(SIDE)), -1)]) for k in (0, 1)]
    cloud, length = lambda parts: np.concatenate([*parts, np.full((1, 3), 1e3)]), lambda wires: STEP * sum(len(w["P"]) for w in wires)
    got = []       # (cable, points, same (cameras, n), keep (n,), whether all of it lies as it lay)
    for _, g in itertools.groupby(json.loads(str(old["wires"])), lambda w: w["id"]):
        g = list(g)
        seen = [across(np.array(w["P"])) for w in g]
        if all_of_it := whole(says := [confirm(*x) for x in seen]):
            if len(g) > len(g := _joined(g)):
                seen = [across(np.array(w["P"])) for w in g]
            says = [(np.ones(o.shape[:2], bool), coming(o, n)) for o, n in seen]
        got += [(w, np.array(w["P"]), *x[:2], all_of_it) for w, x in zip(g, says)]

    def missing(own):
        """Per kept cable: its stretches that lie as they lay and have none of these near."""
        tree = cKDTree(cloud(_along(np.array(o["P"], float), STEP / 2)[0] for o in own))
        return [runs(keep & (tree.query(P)[0] > max(APART_M, 2.5 * w["r"])), LEAST) for w, P, _, keep, _ in got]

    parts = collections.Counter(g[0]["id"] for g in got)
    laid = cKDTree(cloud(g[1][g[3]] for g in got))       # beside `laid` an own one is right, whatever else runs on its line

    def beside(cutting):
        """The own ones without what is a wrong guess at these stretches of the kept ones, their cut ends, and what of the kept ones is then taken over."""
        own, cut, took, fresh = [], [], [], itertools.count(max([o["id"] for o in new], default=-1) + 1)
        lines = {c: _line(plate[c], cloud(P[a][same[k][a]] for (_, P, same, *_), g in zip(got, cutting) for a in g)) for k, c in enumerate(cameras)}
        for o in new:
            P, bad = np.array(o["P"], float), np.zeros(len(o["P"]), bool)
            for a in (a for c, x in lines.items() if f"{c} plate" in o["views"] for a in _twice(plate[c], P, x, laid)):
                bad[a] |= len(o["views"]) < 2 or np.mean(np.array(o["cls"])[a] > 0) > 0.5
            for i, a in enumerate(runs(~bad, 2 * LEAST if bad.any() else 1)):
                own.append(_part(o, a, id=next(fresh) if i else o["id"]))
                cut += [(own[-1], e) for e, c in ((0, a[0] > 0), (-1, a[-1] < len(P) - 1)) if c]
        lines = {c: cloud(np.array(o["P"]) for o in own if f"{c} plate" in o["views"]) for c in depth}
        lines = {c: (_line(plate[c], Q), cKDTree(Q)) for c, Q in lines.items()}
        for (w, P, *_), g in zip(got, missing(own)):
            there = np.isin(np.arange(len(P)), np.concatenate([*g, []]))
            for a in (a for c, x in lines.items() for a in _twice(plate[c], P, *x)):
                there[a] = False
            others = cKDTree(cloud([np.array(o["P"]) for o in own] + [v[1][a] for v, t in zip(got, took) for a in t]))
            took.append([])
            for a in runs(there, LEAST):
                loose = others.query(P[a[[0, -1]]])[0] > 2 * APART_M
                if len(a) * STEP > (ALONE_M if loose.all() and parts[w["id"]] > 1 else SHORT_M if loose.all() or (loose & (a[[0, -1]] != [0, len(P) - 1])).any() else 0):
                    took[-1].append(a)
        return own, cut, took, fresh

    cutting, again = missing(new), True
    while again:            # what cuts an own one, but is not taken over itself, cuts no more: ever less does
        own, cut, took, fresh = beside(cutting)
        again = False
        for k, (g, t) in enumerate(zip(cutting, took)):
            cuts, stands = (np.isin(np.arange(len(got[k][1])), np.concatenate([*x, []])) for x in (g, t))
            if gone := runs(cuts & ~stands, LEAST):
                cuts[np.concatenate(gone)], again = False, True
                cutting[k] = runs(cuts)
    out, mine = [], []
    for k, (w, P, _, _, all_of_it) in enumerate(got):
        others = cKDTree(cloud([np.array(o["P"])[[0, -1]] for o in own] + [v[1][a[[0, -1]]] for i, (v, t) in enumerate(zip(got, took)) if i != k for a in t]))
        there = np.isin(np.arange(len(P)), np.concatenate([*took[k], []]))
        for a in runs(~there, gap=1) if all_of_it else ():          # a short hole where no other cable ends is none, whatever crosses it
            ends = a[[0, -1]] + [-1, 1]
            if len(a) * STEP <= HOLE_M and 0 <= ends[0] and ends[1] < len(P) and others.query(P[ends[0]:ends[1] + 1])[0].min() > 2 * APART_M:
                there[a] = True
        for a in runs(there):
            out.append(_part(w, a, id=next(fresh), kept=True))
            mine += [(out[-1], e) for e, x in ((0, a[0] > 0), (-1, a[-1] < len(P) - 1)) if x]
    for wires, to in ((mine, own), (cut, out)):
        Q = cloud(_along(np.array(w["P"], float), STEP / 4)[0] for w in to)
        for w, end in wires:
            w["P"] = _onto(w, end, Q, plate)
    say(f"  wires: of the full scan's {len(got)} cables {STEP * sum(g[3].sum() for g in got):.2f} of {length(g[0] for g in got):.2f} m lie as they lay; "
        f"{len(out)} stretches ({length(out):.2f} m) taken over, {length(new) - length(own):.2f} m of its own dropped as wrong guesses at them")
    return own + out
