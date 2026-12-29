"""A re-scan takes over the last full scan's cables that its own pictures confirm (ADR 0040).

The arm's sweep shows a full scan cables that the fixed cameras' still alone does not solve. It leaves them beside the pair result
(Build.pair), and the session's re-scans, which have the same poses, ask of each whether it still lies there. One picture does not
tell how far away a line is, so only what both confirm, or one of a cable on the table, holds a stretch. A doubt drops it: a wrong
cable weighs more than a missing one."""
import json
import os
import time

import numpy as np
from scipy.ndimage import uniform_filter1d
from scipy.spatial import cKDTree

from .wiredepth import along, coloured, fixed, runs, unit
from .wirestep import _along

VERSION = 1                     # of the file, and of what may be taken from it
STEP = 0.004                    # m between a cable's points
SHOWN_PX, HIT_PX = 3, 2         # so near a line the full scan's own picture showed the cable; so near one a picture confirms it, ...
ALONG = np.cos(np.radians(25))  # ... if the line runs along it
WINDOW, SHARE = 21, 0.6         # points (8 cm) that are judged together, and the part of them that lines must confirm
SURE_M, HELD_M = 0.06, 0.08     # so much of a stretch is confirmed, so much held in space (of a shorter one 80 %), or it is not taken
TABLE_M = -0.0015, 0.003        # a cable's underside over the table, if it lies there
CLAIM_PX, CLAIM_M = 3, 0.006    # a line so near a cable of the re-scan's own is that one's, not an old one's this far from it
ASIDE_M, BETTER = (0.005, 0.01, 0.02, 0.035, 0.05), 0.1     # a cable that fits so much better this far aside has moved
APART_M, LEAST_M = 0.012, 0.03  # nearer to a new cable the old one is the same; a shorter stretch is none


def _cut(w, a, P=None):
    return dict(w, P=np.array(w["P"] if P is None else P)[a].tolist(), **{n: [w[n][i] for i in a] for n in ("cls", "sd", "colour")})


def pictures(state):
    """{fixed camera: its wiredepth.Picture, without lines yet}: half a second, so Build.give_wires has it done beside the fit"""
    return {c: fixed(state, c, []) for c in sorted(state["plate"])}


def shown(views, lines):
    """[each of the `pictures` with these lines (wirestep.Step.lines)]"""
    for c, v in views.items():
        v.show(lines[f"{c} plate"])
    return list(views.values())


def _marks(views, w, P, px):
    """(views, ..., n) per point of P (..., n, 3): 1 a line of the cable's kind runs along it there, -1 the picture shows the place
    without one, 0 it does not show it."""
    out, blue = [], bool(coloured(np.median(w["colour"], 0)) > 0.12)
    for v in views:
        d, seen, q, line, z = v.look(P, blue)
        t = np.gradient(q, axis=-2)
        on = (np.abs((unit(t) * line[..., :2]).sum(-1)) > ALONG) | (np.linalg.norm(t, axis=-1) < 1)     # end-on it has no direction
        out.append(np.where(seen, np.where(on & (d * v.K[0, 0] <= px * z), 1, -1), 0))
    return np.array(out)


def save(path, wires, moves, views, ok=None):
    """Writes a full scan's cables, with what its own pictures (views(), as `shown`) show of them; without any the file goes:
    an earlier table's must not come back. ok: per wire (n,) bool, which of its points may be kept."""
    if os.path.exists(path):
        os.remove(path)
    keep = [_cut(w, a) for k, w in enumerate(wires) for a in runs(np.ones(len(w["P"]), bool) if ok is None else ok[k], 3)]
    keep = [w for w in keep if along(np.array(w["P"]))[-1] >= LEAST_M]
    if keep:
        views = views()
        for k, w in enumerate(keep):
            P, at, _ = _along(np.array(w["P"], float), STEP)
            keep[k] = dict(_cut(w, at.round().astype(int)), P=P.tolist(), shown=(_marks(views, w, P, SHOWN_PX) > 0).tolist())
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(f"{path}.{os.getpid()}.tmp", "w") as f:
            json.dump(dict(version=VERSION, moves=moves, wires=keep), f)
        os.replace(f.name, path)


def load(path, moves):
    """The last full scan's cables; an error if the fixed cameras' poses were others."""
    with open(path) as f:
        r = json.load(f)
    if r["version"] != VERSION or r["moves"] != moves:
        raise ValueError("they are of other camera poses or another version")
    return r["wires"]


def confirm(w, views, plane, own):
    """(n,) bool: which points of a kept cable still lie there; None if it has moved. Where the full scan's own picture showed no
    line, a picture without one says nothing. What no picture shows comes along beside what they confirm; what one denies never
    does. own: a tree of the points of the re-scan's own cables, or None."""
    P, (up, d), shown = np.array(w["P"]), plane, np.array(w["shown"])[:, None]
    x, few = unit(np.cross(up, np.eye(3)[np.abs(up).argmin()])), lambda a, m: min(m / STEP, 0.8 * len(a))
    ways = [np.cos(a) * x + np.sin(a) * np.cross(up, x) for a in np.arange(8) * np.pi / 4] + [g * unit(v.C - P.mean(0)) for v in views for g in (1, -1)]
    m = _marks(views, w, P + np.array([0 * x, ASIDE_M[0] * up, -ASIDE_M[0] * up] + [s * u for s in ASIDE_M for u in ways])[:, None], HIT_PX)
    fits = ((m > 0) & shown).sum((0, 2)) / np.maximum(((m != 0) & shown).sum((0, 2)), 1)
    m = np.where((m[:, 0] > 0) | shown[:, 0], m[:, 0], 0)
    for c, v in enumerate(views if own else []):
        px, i = cKDTree(v.uv(own.data)[0]).query(v.uv(P)[0])
        m[c][(m[c] > 0) & (px < CLAIM_PX) & (np.linalg.norm(own.data[i] - P, axis=1) > CLAIM_M)] = -1
    seen, hit = (uniform_filter1d(1.0 * k, WINDOW, axis=1, mode="constant") for k in (m != 0, m > 0))
    asked, yes, h = seen > 0.33, hit >= SHARE * seen, P @ up + d - w["r"]
    sure, keep = (asked & yes).any(0), np.zeros(len(P), bool)
    held = (asked & yes).all(0) | (sure & (h > TABLE_M[0]) & (h < TABLE_M[1]))
    for a in runs(~(asked & ~yes).any(0)):
        keep[a] = sure[a].sum() >= few(a, SURE_M) and held[a].sum() >= few(a, HELD_M)
    return None if keep.any() and fits.max() > fits[0] + BETTER else keep


def take(path, moves, new, views, plane, say):
    """The stretches a re-scan takes over, beside its own cables `new`: those that are confirmed and that none of `new` has."""
    t, old, views, out = time.perf_counter(), load(path, moves), views(), []
    own = cKDTree(np.concatenate([_along(np.array(w["P"], float), STEP / 2)[0] for w in new])) if new else None
    got = [confirm(w, views, plane, own) for w in old]
    for w, k in ((w, k) for w, k in zip(old, got) if k is not None):
        P = np.array(w["P"])
        for a in runs(k & (own.query(P)[0] > max(APART_M, 2.5 * w["r"])) if own else k):
            if along(P[a])[-1] > LEAST_M:
                out.append(dict(_cut(w, a), id=max([o["id"] for o in [*new, *out]], default=-1) + 1, kept=True))
                del out[-1]["shown"]
    m = lambda n: f"{STEP * n:.2f} m"
    say(f"  wires: the full scan's {len(old)} ({m(sum(len(w['P']) for w in old))}): {m(sum(k.sum() for k in got if k is not None))} confirmed, "
        f"{sum(k is None for k in got)} moved; {len(out)} stretches ({m(sum(len(w['P']) for w in out))}) taken over, {time.perf_counter() - t:.2f} s")
    return out
