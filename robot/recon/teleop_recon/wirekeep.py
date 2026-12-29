"""A re-scan takes over the last full scan's cables that its own pictures show unchanged (ADR 0040): the arm's sweep shows a full scan
cables that a still of the fixed cameras does not solve. Those cameras stand still, so a cable that lies as it lay looks the same at the
same pixels, whatever its line says of its place in space. Moved ones are dropped whole: a wrong cable weighs more than a missing one."""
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
APART_M, LINE_PX, LEAST, STILL_PX = 0.012, 3, 8, 0.3        # nearer to an own cable it is the same; on its line in a picture; points of a piece; shifted


def _pictures(plate, depth):
    """Of each fixed camera its grey picture, what of it can be used, K, T, and its depth picture (K, T, m), by their names in the file."""
    return {f"{c} {i}": x for c in depth for i, x in enumerate((
        cv2.cvtColor(np.uint8(plate[c]["img"]), cv2.COLOR_RGB2GRAY), np.uint8(plate[c]["valid"]), plate[c]["K"], plate[c]["T"], *depth[c]))}


def _across(grey, ok, K, T, near_K, near_T, near, P):
    """(n, 17): a picture's grey levels across each point of P; -1 where it does not show them all or a thing hides P."""
    (q, _), (i, z) = project(K, T, P), project(near_K, near_T, P)
    X = np.float32(q[:, None] + SIDE[:, None] * normals(gaussian_filter1d(q, 2, axis=0, mode="nearest"))[:, None])
    seen = cv2.remap(ok, X, None, cv2.INTER_NEAREST).all(1) & ~(((d := at(np.pad(near, 1), i + 1)) > 0) & (d < z - 0.03))
    return np.where(seen[:, None], cv2.remap(np.float32(grey), X, None, cv2.INTER_LINEAR), -1)


def shifted(old, new):
    """By how many pixels a camera's picture has moved; 0, it stands: a third of its corners are where they were, whatever moved on the table."""
    blur = lambda x: cv2.blur(x, (25, 25))              # what is left without it is the same in any light
    a, b = (np.uint8(np.clip(128 + 40 * x / (np.sqrt(blur(x * x)) + 3), 0, 255)) for x in (g - blur(g) for g in np.float32([old[0], new[0]])))
    p = cv2.goodFeaturesToTrack(a, 200, 0.01, 12, mask=cv2.erode(old[1] & new[1], np.ones((15, 15))))
    q, found, _ = cv2.calcOpticalFlowPyrLK(a, b, p := np.zeros((1, 1, 2), np.float32) if p is None else p, None)
    far = np.where(found[:, 0], np.linalg.norm(q - p, axis=2)[:, 0], np.inf)
    return 0 if (far < STILL_PX).sum() > max(len(p) / 3, 7) else np.median(far)


def save(path, wires, ok, plate, depth):
    """A full scan's cables where they may be kept (ok: per wire (n,) bool), and the fixed cameras' pictures (depth: {camera: (K, T, m)})."""
    keep = []
    for w, a in ((w, a) for w, k in zip(wires, ok) for a in runs(k, 3)):
        P, i, _ = _along(np.array(w["P"], float)[a], STEP)
        keep.append(dict(w, P=P.tolist(), **{n: [w[n][a[j]] for j in i.round().astype(int)] for n in ("cls", "sd", "colour")}))
    os.makedirs(os.path.dirname(path), exist_ok=True)
    np.savez(tmp := f"{path}.{os.getpid()}.npz", wires=json.dumps(keep), **_pictures(plate, depth))
    os.replace(tmp, path)


def confirm(old, new):
    """Which points of a cable still lie there, from the cameras' pictures across it (cameras, n, 17): (cameras, n) those that a
    camera shows unchanged, (n,) those to keep. Brighter or darker light changes nothing."""
    w = ((old >= 0) & (new >= 0)).all(-1) * 1.0
    k = uniform_filter1d(w, WINDOW, axis=1, mode="constant")
    mean = lambda x: uniform_filter1d(w * x.mean(-1), WINDOW, axis=1, mode="constant") / np.maximum(k, 1e-9)
    a, b, ab = mean(old ** 2) - mean(old) ** 2, mean(new ** 2) - mean(new) ** 2, mean(old * new) - mean(old) * mean(new)
    asked, fits = (k > SEEN) & (a > CONTRAST ** 2), ab >= FIT * np.sqrt(np.maximum(a * b, 1e-3))
    same = asked & fits & ~(no := (asked & ~fits).any(0)) & (STEP * no.sum() < MOVED_M)
    keep = maximum_filter1d(same.any(0), 2 * BESIDE + 1, mode="constant")
    for a in runs(same.any(0), gap=BETWEEN):
        keep[a] = True
    return same, keep & ~no


def take(path, new, plate, depth, say):
    """A re-scan's cables: its own, `new`, and the kept ones' unchanged stretches where it has none. One of its own that it was not sure of
    goes when it runs on an unchanged one's line in the picture it is from, but elsewhere in space: a wrong guess at that one."""
    out, wrong, old = [], set(), np.load(path)
    cameras = {c: [[x[f"{c} {i}"] for i in range(7)] for x in (old, _pictures(plate, depth))] for c in depth}
    for c, px in [(c, shifted(*x)) for c, x in cameras.items()]:
        if px and cameras.pop(c):
            say(f"  wires: {c}: the camera has moved since the full scan, by about {px:.1f} px: its picture is not asked")
    across = lambda P: (np.array([_across(*x[k], P) for x in cameras.values()] or [np.full((len(P), len(SIDE)), -1)]) for k in (0, 1))
    got = [(w, P, *confirm(*across(P))) for w in json.loads(str(old["wires"])) for P in [np.array(w["P"])]]
    for c, X in ((c, P[s & keep]) for _, P, same, keep in got for c, s in zip(cameras, same) if (s & keep).any()):
        line = cKDTree(project(plate[c]["K"], plate[c]["T"], X)[0])
        for o in (o for o in new if not o["sure"] and f"{c} plate" in o["views"]):
            px, i = line.query(project(plate[c]["K"], plate[c]["T"], np.array(o["P"]))[0])
            if ((px < LINE_PX) & (np.linalg.norm(X[i] - o["P"], axis=1) > APART_M)).mean() > 0.8:
                wrong.add(o["id"])
    new = [o for o in new if o["id"] not in wrong]
    tree = cKDTree(np.concatenate([_along(np.array(o["P"], float), STEP / 2)[0] for o in new] + [np.full((1, 3), 1e3)]))
    for w, a in ((w, a) for w, P, _, keep in got for a in runs(keep & (tree.query(P)[0] > max(APART_M, 2.5 * w["r"])), LEAST)):
        out.append(dict(w, id=max([o["id"] for o in new + out], default=-1) + 1, kept=True, **{n: [w[n][i] for i in a] for n in ("P", "cls", "sd", "colour")}))
    say(f"  wires: of the full scan's {len(got)} cables {STEP * sum(g[3].sum() for g in got):.2f} of {STEP * sum(len(g[1]) for g in got):.2f} m lie as they lay; "
        f"{len(out)} stretches ({STEP * sum(len(w['P']) for w in out):.2f} m) taken over, {len(wrong)} of its own dropped as wrong guesses at them")
    return new + out
