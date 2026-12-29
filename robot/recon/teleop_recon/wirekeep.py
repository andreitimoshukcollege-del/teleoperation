"""A re-scan takes over the last full scan's cables that its own pictures show unchanged (ADR 0040).

The arm's sweep shows a full scan cables that the still of the fixed cameras alone does not solve. It keeps them for the re-scans, with
the picture across them: those cameras stand still, so a cable that lies as it lay looks the same at the same pixels, whatever its line
says of its place in space. Moved ones are dropped whole: a wrong cable weighs more than a missing one."""
import json
import os

import cv2
import numpy as np
from scipy.ndimage import gaussian_filter1d, maximum_filter1d, uniform_filter1d
from scipy.spatial import cKDTree

from .geom import project
from .wiredepth import along, at, normals, runs
from .wirestep import _along

VERSION = 2                             # of the file (it is in its name) and of what may be taken from it
STEP, SIDE = 0.004, np.arange(-8, 9)    # m between a cable's points; the pixels across it
WINDOW, SEEN = 21, 0.33                 # points (8 cm) compared together, and the part of them that both pictures must show
CONTRAST, FIT = 6, 0.97                 # a flatter picture (grey levels) says nothing; so well an unchanged one fits the old one
MOVED_M, BESIDE_M, SURE_M = 0.02, 0.08, 0.06    # changed: it has moved; so far beside what is unchanged the unseen comes along; so much must be
APART_M, LINE_PX, LEAST_M = 0.012, 3, 0.03      # nearer to an own cable it is the same; so near in a picture on its line; a shorter piece is none


def _across(p, depth, P):
    """(n, 17): the grey levels of the picture p across each point of P; -1 where it does not show them all, or within 12 mm a thing hides P."""
    (q, _), (near, z) = project(p["K"], p["T"], P), project(*depth[:2], P)
    X = np.float32(q[:, None] + SIDE[:, None] * normals(gaussian_filter1d(q, 2, axis=0, mode="nearest"))[:, None])
    grey, d = cv2.remap(cv2.cvtColor(np.float32(p["img"]), cv2.COLOR_RGB2GRAY), X, None, cv2.INTER_LINEAR), at(np.pad(depth[2], 1), near + 1)
    seen = cv2.remap(np.uint8(p["valid"]), X, None, cv2.INTER_NEAREST).all(1) & ~maximum_filter1d((d > 0) & (d < z - 0.03), 7)
    return np.where(seen[:, None], grey.round(), -1).astype(int)


def save(path, wires, ok, plate, depth):
    """A full scan's cables where they may be kept (ok: per wire (n,) bool), and the fixed cameras' pictures across them.
    depth: {camera: (K, T, its depth picture)}."""
    keep = []
    for w, a in ((w, a) for w, k in zip(wires, ok) for a in runs(k, 3)):
        P, i, length = _along(np.array(w["P"], float)[a], STEP)
        if length > LEAST_M:
            keep.append(dict(w, P=P.tolist(), **{n: [w[n][a[j]] for j in i.round().astype(int)] for n in ("cls", "sd", "colour")},
                             across=[_across(plate[c], depth[c], P).tolist() for c in sorted(depth)]))
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(f"{path}.{os.getpid()}.tmp", "w") as f:
        json.dump(keep, f)
    os.replace(f.name, path)


def confirm(old, new):
    """Which points of a cable still lie there, from the cameras' pictures across it (cameras, n, 17): (cameras, n) those that a
    camera shows unchanged, (n,) those to keep. Brighter or darker light changes nothing."""
    w = ((old >= 0) & (new >= 0)).all(-1) * 1.0
    k = uniform_filter1d(w, WINDOW, axis=1, mode="constant")
    mean = lambda x: uniform_filter1d(w * x.mean(-1), WINDOW, axis=1, mode="constant") / np.maximum(k, 1e-9)
    a, b, ab = mean(old ** 2) - mean(old) ** 2, mean(new ** 2) - mean(new) ** 2, mean(old * new) - mean(old) * mean(new)
    asked, fits = (k > SEEN) & (a > CONTRAST ** 2), ab >= FIT * np.sqrt(np.maximum(a * b, 1e-3))
    no = (asked & ~fits).any(0)
    same, i, n = asked & fits & ~no & (STEP * no.sum() < MOVED_M), np.arange(len(no)), BESIDE_M / STEP
    keep = same.any(0)
    for a in runs(~keep & ~no) if keep.any() else ():
        before, after = a[0] > 0 and same[:, a[0] - 1].any(), a[-1] + 1 < len(no) and same[:, a[-1] + 1].any()
        keep[a] = before & after | before & (i[a] < a[0] + n) | after & (i[a] > a[-1] - n)
    for a in runs(keep):
        keep[a] = same[:, a].any(0).sum() >= min(SURE_M / STEP, 0.8 * len(a))
    return same, keep


def take(path, new, plate, depth, say):
    """A re-scan's cables: its own, `new`, and the kept ones' unchanged stretches where it has none. A cable it was not sure of that runs
    on an unchanged one's line in the picture it is from, but elsewhere in space, was a wrong guess at that one: it goes."""
    out, got, wrong = [], [], set()
    with open(path) as f:
        old = json.load(f)
    for w in old:
        P = np.array(w["P"])
        got.append((w, P, *confirm(np.array(w.pop("across")), np.array([_across(plate[c], depth[c], P) for c in sorted(depth)]))))
    for c, X in ((c, P[s & keep]) for _, P, same, keep in got for c, s in zip(sorted(depth), same) if (s & keep).any()):
        line = cKDTree(project(plate[c]["K"], plate[c]["T"], X)[0])
        for o in (o for o in new if not o["sure"] and f"{c} plate" in o["views"]):
            P = np.array(o["P"])
            px, i = line.query(project(plate[c]["K"], plate[c]["T"], P)[0])
            if ((px < LINE_PX) & (np.linalg.norm(X[i] - P, axis=1) > APART_M)).mean() > 0.8:
                wrong.add(o["id"])
    new = [o for o in new if o["id"] not in wrong]
    tree = cKDTree(np.concatenate([_along(np.array(o["P"], float), STEP / 2)[0] for o in new] + [np.full((1, 3), 1e3)]))
    for w, P, _, keep in got:
        for a in runs(keep & (tree.query(P)[0] > max(APART_M, 2.5 * w["r"]))):
            if along(P[a])[-1] > LEAST_M:
                out.append(dict(w, id=max([o["id"] for o in new + out], default=-1) + 1, kept=True, **{n: [w[n][i] for i in a] for n in ("P", "cls", "sd", "colour")}))
    say(f"  wires: of the full scan's {len(got)} ({STEP * sum(len(g[1]) for g in got):.2f} m) {STEP * sum(g[3].sum() for g in got):.2f} m lie as they lay; "
        f"{len(out)} stretches ({STEP * sum(len(w['P']) for w in out):.2f} m) taken over, {len(wrong)} of its own dropped as wrong guesses at them")
    return new + out
