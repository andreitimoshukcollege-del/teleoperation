"""The pictures for the shape network: one or two of every part the scan doubts, each with the whole thing's mask.

    made, masks, belongs = pictures(case, segment, folder)

The thing is found whole in every picture first (whole.py, with the mask network's answers, ask.py). Two pictures of it go to the
shape network: the best one, and the one that shows most of what the first doesn't."""
import re
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
from scipy.ndimage import distance_transform_edt

from . import ask
from .state import DEPTH_UNITS
from .whole import Whole

SAFE = re.compile(r"[A-Za-z0-9_][A-Za-z0-9_.-]*")
SEEN_M = 0.010          # a picture shows a point when its own depth agrees by this
OFF_M = 0.05            # depth in the mask this far outside the thing's own is something else's
HOLE_PX = 6             # holes in the depth of the thing are filled up to this far from what was measured


@dataclass(eq=False)
class Sight:
    """One picture of a thing."""
    name: str
    mask: np.ndarray
    px: int
    cut: bool               # the picture's edge cuts it off
    hit: np.ndarray         # which of the thing's points fall into the mask,
    sees: np.ndarray        # ... and which of them this picture shows
    z: np.ndarray           # how far the points are from the camera
    look: np.ndarray        # the direction it is seen in
    q: float                # how good it is


def sights(w, outlines, f):
    """The Sight of every picture with an outline (whole.Whole.outlines) of the body f."""
    P, out = w.xyz[f], []
    P = P[np.random.default_rng(0).permutation(len(P))[:3000]]
    for n, o in outlines.items():
        v, m, (h, wide) = w.views[n], o.mask, o.mask.shape
        ys, xs = np.nonzero(m)
        cut = ys.min() <= 2 or xs.min() <= 2 or ys.max() >= h - 3 or xs.max() >= wide - 3
        rim = (cv2.dilate(m.astype(np.uint8), np.ones((9, 9), np.uint8)) > 0) & ~m
        hidden = float((rim & o.ignore).sum() / max(1, rim.sum()))
        q = P @ v["T"][:3, :3].T + v["T"][:3, 3]
        z = q[:, 2]
        i = np.rint(q[:, :2] / q[:, 2:3] * np.diag(v["K"])[:2] + v["K"][:2, 2]).astype(int)
        ok = (z > .05) & (i >= 0).all(1) & (i[:, 0] < wide) & (i[:, 1] < h)
        hit = np.zeros(len(P), bool)
        hit[ok] = m[i[ok, 1], i[ok, 0]]
        d, sees, k = v["z"] / DEPTH_UNITS, hit.copy(), i[hit]
        sees[hit] = abs(d[k[:, 1], k[:, 0]] - z[hit]) < SEEN_M
        look = P.mean(0) + v["T"][:3, :3].T @ v["T"][:3, 3]
        px = int(m.sum())
        good = ((1 - hidden) * min(1, px ** .5 / 150) * hit.mean() * min(1, .2 + 1.6 * float((d[m] > 0).mean()))
                * max(0, o.held - o.beside) ** 2)
        out.append(Sight(n, m, px, bool(cut), hit, sees, z, look / np.linalg.norm(look), good))
    return out


def two(L):
    """The best picture, and the one that shows most of what the first doesn't; fewer where there are fewer."""
    L = [k for k in L if not k.cut and k.px >= 900] or L
    if not L:
        return []
    a = max(L, key=lambda k: k.q)
    rest = [k for k in L if k is not a]

    def adds(k):
        return k.q * ((k.sees & ~a.sees).mean() + .25 * np.linalg.norm(np.cross(k.look, a.look)))
    return [a] + ([max(rest, key=adds)] if rest else [])


def write(view, sight, path):
    """The network's input: image (h, w, 3 uint8), mask (h, w bool), pointmap (h, w, 3 float32: the camera's frame with x left,
    y up, z forward, m, NaN where unknown), T_base_cam (4 x 4, x right, y down)."""
    z, m, K = view["z"] / np.float32(DEPTH_UNITS), sight.mask, view["K"]
    own = sight.z[sight.hit]
    if len(own) > 50:
        z = np.where(m & (z > 0) & ((z < np.percentile(own, 1) - OFF_M) | (z > np.percentile(own, 99) + OFF_M)), 0, z)
    full = z.copy()
    for where in (m, ~m):                       # a hole takes the nearest depth of its own side of the outline
        ok = where & (z > 0)
        ok = ok if ok.any() else z > 0
        if ok.any():
            i = distance_transform_edt(~ok, return_distances=False, return_indices=True)
            hole = where & (z <= 0)
            full[hole] = z[i[0][hole], i[1][hole]]
    full[m & (distance_transform_edt(~(m & (z > 0))) > HOLE_PX)] = np.nan
    y, x = np.mgrid[:z.shape[0], :z.shape[1]].astype(np.float32)
    points = np.stack([-(x - K[0, 2]) / K[0, 0] * full, -(y - K[1, 2]) / K[1, 1] * full, full], -1).astype(np.float32)
    np.savez_compressed(path, image=cv2.imdecode(np.frombuffer(view["jpg"], np.uint8), 1)[..., ::-1].copy(), mask=m, pointmap=points,
                        T_base_cam=np.linalg.inv(view["T"]))


def pictures(case, segment, folder):
    """Writes <part>__1.npz and <part>__2.npz of every doubted part into folder. segment(questions, full): ask.py.

    made     {part name: [names of its files without .npz]}; a part that no picture shows well enough has none and is left out
    masks    {seed id: [(picture's name, mask, ignore)]} of every cut-out with enough points, doubted or not
    belongs  {seed id: [seed ids that are one body with it, itself among them]}
    """
    for n in case.doubted:                      # before anything is asked: a part's name becomes a file's
        if not SAFE.fullmatch(n):
            raise ValueError(f"the part name {n!r} can't be a file name")
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    w = Whole(case)
    w.first = segment(ask.first(w), False)
    w.second = segment(ask.second(w), True)
    doubted, bodies, masks, made = set(case.doubted), {}, {}, {}
    for i in w.ids:
        f = bodies[i] = w.again(i)
        outlines = w.outlines(i, f)
        masks[i] = [(n, o.mask, o.ignore) for n, o in outlines.items()]
        name = case.name.get(i)
        if name in doubted:
            chosen = two(sights(w, outlines, f))
            for k, s in enumerate(chosen, 1):
                write(w.views[s.name], s, folder / f"{name}__{k}.npz")
            if chosen:
                made[name] = [f"{name}__{k}" for k in range(1, len(chosen) + 1)]
    return made, masks, {i: [j for j, g in bodies.items() if w.same(f, g)] for i, f in bodies.items()}
