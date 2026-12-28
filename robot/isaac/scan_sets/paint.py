#!/usr/bin/env python3
"""A real table as an asset: its measured things and the scan's own surroundings, painted with the real pictures' colours.

    paint.py VIEWS.pkl --scene 1220 --references DIR --calib CALIB.json --out FOLDER [--cables WIRES.json --description COPY.json]

VIEWS.pkl is what one build of the scan painted from: views (name, img, valid, K, T, plate, w, h) and its finished parts (name, V, F,
UV, tex) and plane. Every picture is first taken back to linear light through its camera's curve and white balance (``colour``), so
that ``sensors`` can light it again; then the scan's own Atlas and bake lay it on OUR shapes. One file a thing goes to FOLDER
(``save``): scene.py reads them as assets "real/<folder>/<thing>", from $SCAN_REAL. Pictures of a room are private: no FOLDER belongs in
the repository.
"""
from __future__ import annotations

import argparse
import json
import os
import pickle
import sys
import warnings

import cv2
import numpy as np

if __name__ == "__main__":
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from scan_sets import colour, known, light as light_mod, ruler  # noqa: E402
from scan_sets.rig import recon_path  # noqa: E402

LUMA = np.float32([0.299, 0.587, 0.114])
LEVEL = {"1220": 0.4665}                # the light of that dim evening (description: light.level); any other day 1
SWEEP = {"1220": ("real-20261220", "nfov_unbinned"), "1203": ("real-20261203", "wfov_binned")}     # whose times, and the Femtos' depth mode
DIM = {"1220": 1}                       # ... and how dim it was in the cameras' own words (light.dim); 3 December's is not measured
STOPS = {"1203": 0.9}                   # 3 December's pictures are that much brighter than the automatic exposure of this room gives (first copy: 105 of 144 on the table)
THING_M, TABLE_M = 0.0006, 0.001        # a texel's size
ARM = {"1203": {"arm_soft_px": 2.5, "arm_grain": 1.0}}      # that evening the arm camera was out of focus (edges 6.5 px wide at 1280) and its grain three times 18 December's

PAINTED = ((-0.75, -0.95), (None, None))        # the part of the table that gets a picture, up to its two free edges
SLOW_M = 0.10                           # what changes slower than this over the table is light, not paint
HOUSING_M = 0.25                            # nothing real stands closer to a fixed camera's lens
ATLAS_PX = 8192
AROUND_PX = 16
KNOTS = 8                                   # of the light that falls on the table, each way
CALM = {"table": (0.10, 0.25), "teal_box": (0.15, 0.35)}       # paint this near to the light around it is damped to FAINT, from there on kept
FAINT = 1 / 3
FINE_M = 0.004                              # what is finer than this on the table stays: scratches, seams and dirt, which a line finder trips over
SEEN_M = 0.004                              # where on the table a fixed camera looks is kept in squares of this
FACE_M = 0.012                              # the robot's faces this near to each other look alike
DARKEST = 12                                # of 255: the robot's black in the pictures
PLATE_BIAS = 0.3                            # the arm's near pictures before the fixed cameras' far ones
SAME_M = 0.006                          # a mark on the table is one that a second camera shows too, this near to the same place
OWN = 0.01                              # what is weaker than this (a share of the light) cannot be told from a camera's own grain
SHARP_M = 0.0015                            # finer than this is made sharper
CORRECT_M = 0.03                            # real over simulated is smoothed over this much
NEAR_M = 0.008                          # the scan's own parts are cut away this near to what we have a better shape of
EDGE_PX = {True: 2, False: 4}           # fixed cameras, arm: no colour is taken this near to a thing's edge


# --- a camera's picture back to light --------------------------------------------------------------------------------------

def to_light(which, img, dim=1.0, lit=None):
    """(h, w, 3) float32, the light that made the picture, up to one factor: ``colour.picture`` the other way round, without its
    blur and noise. lit: which pixels count for the picture's mean. Returns (light, the same as a function of single colours)."""
    n, (lut, top) = colour.numbers(which), colour.table(which)
    back = np.interp(np.arange(256), np.maximum.accumulate(lut) + 1e-6 * np.arange(len(lut)), np.linspace(0, top, len(lut))).astype(np.float32)
    x = back[img]
    a, b = n["rim"]
    if a or b:
        r2 = colour._radius2(*img.shape[:2])[..., None]
        x = x / (1 - a * r2 - b * r2 * r2)
    mean = np.maximum(x[lit].mean(0) if lit is not None else x.reshape(-1, 3).mean(0), 1e-4)
    lean = np.array(n["lean"][0]) + (np.array(n["lean"][1]) - n["lean"][0]) * min(max(dim, 0), 1.5)
    lean = np.array([lean[0], 1.0, lean[1]])
    ratio = (mean / mean[1] / lean) ** (1 / (1 - n["balance"]))         # the light's own mean, green = 1
    c = ratio ** -n["balance"] * lean
    c = (c / (c @ LUMA)).astype(np.float32)
    stray = (n["veil"] * (mean / c) / (1 + n["veil"])).astype(np.float32)
    undo = lambda v: np.maximum(back[np.asarray(v)] / c - stray, 0)
    return np.maximum(x / c - stray, 0), undo


def as_picture(light):
    return np.clip(np.rint(colour.srgb(np.clip(light, 0, 1))), 0, 255).astype(np.uint8)


# --- files ------------------------------------------------------------------------------------------------------------------

def save(folder, name, body, T, parts, far=0.0, **info):
    """body: "object" or "static". parts: [(V in the thing's frame, F, UV (m, 3, 2), picture, ir or None[, how many times brighter than its picture])]."""
    os.makedirs(folder, exist_ok=True)
    d = {"T": T, "far": far, "info": json.dumps({"body": body, "kind": "other", **info})}
    for i, (V, F, UV, picture, ir, *bright) in enumerate(parts):
        d.update({f"V{i}": np.asarray(V, float), f"F{i}": np.asarray(F, np.int32), f"UV{i}": np.asarray(UV, np.float32), f"picture{i}": picture,
                  f"ir{i}": np.nan if ir is None else ir, **({f"bright{i}": bright[0]} if bright else {})})
    np.savez_compressed(os.path.join(folder, name + ".npz"), **d)


# --- shapes -----------------------------------------------------------------------------------------------------------------

def plate(lo, hi, step=0.25):
    """A level rectangle at z = 0, facing up."""
    x, y = (np.linspace(lo[i], hi[i], int(np.ceil((hi[i] - lo[i]) / step)) + 1) for i in (0, 1))
    V = np.stack([*(a.ravel() for a in np.meshgrid(x, y, indexing="ij")), np.zeros(len(x) * len(y))], 1)
    i, j = (a.ravel() for a in np.meshgrid(np.arange(len(x) - 1), np.arange(len(y) - 1), indexing="ij"))
    a, m = i * len(y) + j, len(y)
    return V, np.vstack([np.stack([a, a + m, a + m + 1], 1), np.stack([a, a + m + 1, a + 1], 1)])


def frame(n, d):
    """T_base_table: z = 0 the plane P @ n = d, n up."""
    x = np.cross([0, 1.0, 0], n)
    x /= np.linalg.norm(x)
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = np.stack([x, np.cross(n, x), n], 1), np.asarray(n) * d
    return T


def cut(V, F, T_table, lo, hi, points):
    """Which faces of a part of the scan stay: none lying on the table (its scraps), none on what we have a better shape of (points)."""
    from scipy.spatial import cKDTree

    P = (V - T_table[:3, 3]) @ T_table[:3, :3]
    on = (np.abs(P[:, 2] + 0.01) < 0.018) & (P[:, 0] > lo[0]) & (P[:, 0] < hi[0] + 0.015) & (P[:, 1] > lo[1]) & (P[:, 1] < hi[1] + 0.015)
    near = cKDTree(points).query(V, distance_upper_bound=NEAR_M)[0] < NEAR_M if len(points) else np.zeros(len(V), bool)
    return ~(on | near)[F].all(1)


# --- painting ----------------------------------------------------------------------------------------------------------------

def even(light, known_, mine, texel_m, by=None):
    """The table's picture (linear) without what changes slowly over it: that is light. What no view saw gets the middle colour.
    by: which picture each texel is from; where two meet nothing fine is kept, that line is ours."""
    from scipy.ndimage import distance_transform_edt

    mid = np.median(light[known_], 0)
    k = max(int(round(0.004 / texel_m)), 1)
    near = distance_transform_edt(~known_, return_distances=False, return_indices=True)
    full = light[near[0], near[1]]
    grey = full @ LUMA
    small = cv2.resize(grey, None, fx=1 / k, fy=1 / k, interpolation=cv2.INTER_AREA)
    top = 4 * float(mid @ LUMA)
    slow = cv2.medianBlur(np.clip(small / top * 255, 0, 255).astype(np.uint8), 2 * int(SLOW_M / 2 / (k * texel_m)) + 1).astype(np.float32) / 255 * top
    slow = cv2.resize(cv2.GaussianBlur(slow, (0, 0), 4), grey.shape[::-1], interpolation=cv2.INTER_LINEAR)
    full = (full / np.maximum(slow, 1e-4)[..., None] * float(mid @ LUMA)).astype(np.float32)
    fine = full - cv2.GaussianBlur(full, (0, 0), FINE_M / texel_m)
    if by is not None:
        by = by.astype(np.float32)
        away = distance_transform_edt(cv2.dilate(by, np.ones((3, 3))) == cv2.erode(by, np.ones((3, 3)))) * texel_m
        fine *= np.clip(away / FINE_M - 1, 0, 1)[..., None].astype(np.float32)
    out = calm(full - fine, mid, *CALM["table"], 0.002 / texel_m) + fine
    soft = cv2.GaussianBlur((known_ | ~mine).astype(np.float32), (0, 0), 0.006 / texel_m)
    w = np.where(known_, np.clip(2 * soft - 1, 0, 1), 0)[..., None]
    return w * out + (1 - w) * mid


def off_mean(g, known_, px):
    """A picture over what lies px around it, - 1; 0 where nothing is known."""
    q, k = np.where(known_, g, 0).astype(np.float32), known_.astype(np.float32)
    around = cv2.GaussianBlur(q, (0, 0), px) / np.maximum(cv2.GaussianBlur(k, (0, 0), px), 1e-3)
    return np.where(known_, q / np.maximum(around, 1e-6) - 1, 0).astype(np.float32)


def confirmed(own, others, step):
    """How much of the painted table's marks to keep, 0..1: own (h, w) is how far the paint is off its surroundings, others the same
    from each camera (left, right, the middle of the arm's pictures), nan where one did not look. Every camera's grain, gloss and
    JPEG, and what stands on the table without being in our list, is in one of them alone: a mark is what two show."""
    k = np.ones((2 * int(round(SAME_M / step)) + 1,) * 2)
    sign, seen = np.sign(own), []
    for o in others:                        # the strongest of the same sign close by
        x = np.where(np.isnan(o), 0, o).astype(np.float32)
        seen.append(np.where(own > 0, cv2.dilate(x, k), cv2.dilate(-x, k)))
    second = np.sort(np.stack(seen), 0)[-2]      # one of them painted it: the second strongest is the other's word
    keep = np.clip(np.maximum(second - OWN, 0) / np.maximum(sign * own, 1e-4), 0, 1)
    return cv2.GaussianBlur(keep.astype(np.float32), (0, 0), 0.002 / step)


def calm(light, mid, faint, clear_, px):
    """Paint with its false steps damped: what is within faint (a share) of the light mid to FAINT of it, its colour with it; what is
    more than clear_ away stays. Told by the light around a texel, px wide."""
    q = light / np.maximum(mid, 1e-5)
    off = np.abs(cv2.GaussianBlur((q @ LUMA).astype(np.float32), (0, 0), px) - 1)
    t = np.clip((off - faint) / (clear_ - faint), 0, 1)
    return (mid * (1 + (q - 1) * (FAINT + (1 - FAINT) * t * t * (3 - 2 * t))[..., None])).astype(np.float32)


def broad(X, values, wide, at):
    """values (n, c) at the places X, smoothed over wide, at other places."""
    from scipy.spatial import cKDTree

    g = np.unique(np.floor(X / (wide / 2)).astype(int), axis=0, return_inverse=True)[1].ravel()
    n = np.bincount(g)
    mean = lambda a: np.stack([np.bincount(g, a[:, j]) / n for j in range(a.shape[1])], 1)
    Y, v = mean(X), mean(values)
    d, i = cKDTree(Y).query(at, k=min(48, len(Y)))
    d, i = d.reshape(len(at), -1), i.reshape(len(at), -1)
    w = np.exp(-(d ** 2 - d[:, :1] ** 2) / (2 * wide ** 2)) * n[i]
    return np.einsum("nk,nkc->nc", w, v[i]) / w.sum(1, keepdims=True)


def one_colour(light, X, mine, seen, wide=0.005, most=0.3):
    """The picture (linear) of a thing of one colour: that colour, with the light and dark over wide and more, at most +-most."""
    c = np.median(light[seen], 0)
    out = light.copy()
    out[mine] = c * np.clip(broad(X[seen], (light[seen] @ LUMA)[:, None] / float(c @ LUMA), wide, X[mine]), 1 - most, 1 + most)
    return out


def again(part, plates):
    """A finished part of the scan with its picture taken back to light: each texel from the plate it was painted from, the one that
    shows its colour there; a filled one by the plates' own curve. plates: [(view, light, undo, gain)]."""
    from teleop_recon import raster

    tex = part["tex"]
    h, w = tex.shape[:2]
    P, cov = (a.cpu().numpy() for a in raster.rasterize_uv(part["UV"], part["F"], part["V"], w, h))
    out = np.mean([undo(tex) if tex.ndim == 1 else np.stack([undo(np.repeat(tex[..., i:i + 1], 3, -1))[..., i] for i in range(3)], -1)
                   for _, _, undo, _ in plates], 0)
    best = np.full((h, w), 14.0)
    for v, light, _, gain in plates:
        X = P @ v["T"][:3, :3].T + v["T"][:3, 3]
        z = np.maximum(X[..., 2], 1e-6)
        x, y = ((v["K"][i, i] * X[..., i] / z + v["K"][i, 2]).astype(np.float32) for i in (0, 1))
        ok = cov & (X[..., 2] > 0.05) & (x > 1) & (y > 1) & (x < v["w"] - 2) & (y < v["h"] - 2)
        seen = cv2.remap(v["img"], x, y, cv2.INTER_LINEAR).astype(np.float32)
        off = np.minimum(np.abs(seen * gain - tex).max(-1), np.abs(seen - tex).max(-1))
        take = ok & (off < best)
        out[take], best[take] = cv2.remap(light, x, y, cv2.INTER_LINEAR)[take], off[take]
    return out.astype(np.float32)


def soft_light(V, F, UV, size, eye):
    """(h, w): what ``sensors.linear``'s soft light makes of each texel's own face as seen from about eye: divided by it, a wall comes
    out as bright as it was, rough or not."""
    from scipy.ndimage import distance_transform_edt
    from teleop_recon import raster, texture as tx

    N = tx.face_normals(V, F)
    N = N * np.where(((eye - V[F].mean(1)) * N).sum(1, keepdims=True) < 0, -1, 1)
    n, cov = (a.cpu().numpy() for a in raster.rasterize_uv(np.asarray(UV)[F].reshape(-1, 2), np.arange(3 * len(F)).reshape(-1, 3), np.repeat(N, 3, 0), size[1], size[0]))
    near = distance_transform_edt(~cov, return_distances=False, return_indices=True)
    return 0.62 + 0.38 * n[near[0], near[1]][..., 2]


def paint(dump, S, wires, edges, level=1.0, sheen=True, ratios=None, sharp=0.0, log=print, far=None, rest=None):
    """{name: (kind, T, parts, far, info)}: everything of the table and its room, painted, for ``save``; and what it did.
    far: {thing: mm further than the table it reads}; rest: the robot's bodies, poses and first pictures (``at_rest``)."""
    recon_path()
    from teleop_recon import texture as tx

    n, d = (np.asarray(a, float) for a in dump["plane"])
    foot = np.concatenate([s.V for _, s in S.things()]) @ n
    d = d if abs(foot.min() - d) < abs(foot.min() + d) else -d
    T = frame(n, d)
    log(f"table: height {1e3 * d:.1f} mm along its normal {np.round(n, 4)}; the lowest thing stands {1e3 * (foot.min() - d):+.1f} mm above")
    lo, hi = np.array(PAINTED[0]), np.array(edges)
    Vt, Ft = plate(lo, hi)
    things = [dict(name="table", V=Vt @ T[:3, :3].T + T[:3, 3], F=Ft, texel=TABLE_M, basis=None, s=None)]
    things += [dict(name=s.name, V=s.V, F=s.F, texel=THING_M, basis=None, s=s) for _, s in S.things()]
    lines = [(np.asarray(w["P"], float), float(w["r"])) for w in wires]
    tubes = [_tube(P, r) for P, r in lines]
    better = np.vstack([_dense(p["V"], p["F"]) for p in things[1:]] + [V for V, _ in tubes])
    room = [p for p in dump["parts"] if p["name"] in ("backdrop", "floor") or p["name"].startswith(("rig_", "surroundings_"))]
    for p in room:
        p["V"] = np.asarray(p["V"], float)
        keep = cut(p["V"], p["F"], T, (-1.3, -1.3), hi, better)
        log(f"{p['name']}: {keep.sum()} of {len(keep)} faces kept")
        p["F"] = np.asarray(p["F"])[keep]
        for v in dump["views"]:
            if v["plate"]:                  # a camera does not see its own housing
                p["F"] = p["F"][clear(p["V"], p["F"], np.asarray(v["T"], float))]
    room = [p for p in room if len(p["F"])]

    # the pictures: back to light, each with the table's middle light set to one value; who is where in them
    out_, tube_ = tx.Outlines(things), tx.Outlines([dict(V=V, F=F) for V, F in tubes]) if tubes else None
    want = float(colour.unsrgb(255 * np.array(known.COLOUR["table"])) @ LUMA)
    views, plates, scales, plain, depths = [], [], {}, [], []
    for v in dump["views"]:
        which = v["group"] if v["plate"] else "arm"
        lit = np.asarray(v["valid"], bool)
        light, undo = to_light(which, v["img"], lit=v["img"].max(-1) > 0)
        who, z = out_.draw(v)
        depths.append(z)
        table = lit & (cv2.erode((who == 0).astype(np.uint8), np.ones((9, 9))) > 0)
        k = want / float(np.median(light[table] @ LUMA)) if table.sum() > 4000 else None
        scales[v["name"]] = k
        views.append([v, which, light, undo, who, k])
        plain.append(table & (z > 0) if tube_ is None else table & (cv2.dilate(tube_.draw(v)[1], np.ones((9, 9))) == 0))
    for g in ("left", "right", "arm"):
        ks = [x[5] for x in views if x[1] == g and x[5]]
        for x in views:
            if x[1] == g and not x[5]:
                x[5] = float(np.median(ks)) if ks else 1.0
    lights, own_, off, fall = [], want, None, np.ones(KNOTS * KNOTS)
    knots = [np.linspace(a, b, KNOTS) for a, b in zip(PAINTED[0], edges)]
    fall_at = lambda X: light_mod.hats(X[..., 0], X[..., 1], *knots)

    def on_table(v, D):                     # where the rays D (base frame) of a view meet the table, in the table's frame
        c = -v["T"][:3, :3].T @ v["T"][:3, 3]
        X = c + D * ((d - c @ n) / (D @ n))[:, None]
        return (X - T[:3, 3]) @ T[:3, :3]

    beside = {}
    if sheen:                               # the table's own grey and the lights in it, from both fixed cameras and ten of the arm's
        r = np.random.default_rng(0)
        use = [i for i, x in enumerate(views) if x[0]["plate"]]
        use += sorted((i for i, x in enumerate(views) if not x[0]["plate"] and x[0]["pose_ok"] and plain[i].sum() > 20000), key=lambda i: -plain[i].sum())[:10]
        seen = []
        for i in use:
            v, y = views[i][0], cv2.blur(views[i][2] @ LUMA, (5, 5))
            p = np.argwhere(plain[i])
            p = p[r.choice(len(p), min(len(p), 4000), False)]
            D = np.stack([(p[:, 1] - v["K"][0, 2]) / v["K"][0, 0], (p[:, 0] - v["K"][1, 2]) / v["K"][1, 1], np.ones(len(p))], 1) @ v["T"][:3, :3]
            seen.append((np.repeat(n[None], len(p), 0), -D / np.linalg.norm(D, axis=1, keepdims=True), y[p[:, 0], p[:, 1]], fall_at(on_table(v, D))))
        tied = {}
        if len(plates_ := [i for i in use if views[i][0]["plate"]]) == 2:
            tied[1] = (0, both(*(views[i] for i in plates_), [_dense(p["V"], p["F"], 0.003) for p in things[1:]]))
            log(f"the second fixed camera's light has to be taken {tied[1][1]:.2f} times the first's: the things both see say so")
        lights, k, off, fall = light_mod.fit(seen, tied=tied, grid_shape=(KNOTS, KNOTS))
        mid = float(np.median(np.concatenate([h @ fall + light_mod.sheen(N, t, lights) for N, t, _, h in seen[:2]])))
        own_ = want / mid                   # the whole stays as bright as it was
        lights = [[*x[:3], round(x[3] * own_, 4)] for x in lights]
        for i, x in zip(use, k):
            views[i][5] = x * own_
        for i, x in enumerate(views):
            if (i not in use or x[0]["plate"]) and plain[i].sum() > 4000:       # the others by the light that is known now
                v = x[0]
                p = np.argwhere(plain[i])[::50]
                D = np.stack([(p[:, 1] - v["K"][0, 2]) / v["K"][0, 0], (p[:, 0] - v["K"][1, 2]) / v["K"][1, 1], np.ones(len(p))], 1) @ v["T"][:3, :3]
                s = own_ * (fall_at(on_table(v, D)) @ fall) + light_mod.sheen(np.repeat(n[None], len(p), 0), -D / np.linalg.norm(D, axis=1, keepdims=True), lights)
                as_table = float(np.median(s / np.maximum(x[2][p[:, 0], p[:, 1]] @ LUMA, 1e-4)))
                if v["plate"]:              # the room as bright beside the copy's table as it was beside the real one, whatever the fit left out
                    beside[v["name"]] = as_table / x[5]
                    log(f"{v['name']}: the room's light is taken {as_table / x[5]:.2f} times, to stand to the table as it did")
                else:
                    x[5] = as_table
        log(f"sheen: {len(lights)} lights from {len(use)} pictures, median error {100 * off:.1f} %, the table's own part {own_ / want:.2f} of its light")
    baked, laid = [], {"left": [], "right": [], "arm": []}
    grid = np.stack(np.meshgrid(*(np.arange(a, b, SEEN_M / 2) + SEEN_M / 4 for a, b in zip(lo, hi)), indexing="ij"), -1)      # places on the table

    def lay(v, g, free):                    # the picture g (h, w) at those places, off its surroundings; nan where the table is not seen
        X = np.concatenate([grid, np.zeros(grid.shape[:2] + (1,))], -1) @ T[:3, :3].T + T[:3, 3]
        q = X @ v["T"][:3, :3].T + v["T"][:3, 3]
        z = np.where(q[..., 2] > 0.02, q[..., 2], np.inf)
        u, w_ = ((q[..., i] / z * v["K"][i, i] + v["K"][i, 2]).astype(np.float32) for i in (0, 1))
        ok = (cv2.remap(free.astype(np.uint8), u, w_, cv2.INTER_NEAREST, borderValue=0) > 0) & np.isfinite(z)
        return np.where(ok, off_mean(cv2.remap(g.astype(np.float32), u, w_, cv2.INTER_LINEAR), ok, 0.03 / (SEEN_M / 2)), np.nan).astype(np.float32)

    looked = np.zeros([int(np.ceil((b - a) / SEEN_M)) for a, b in zip(lo, hi)], np.uint8)      # squares of the table a fixed camera sees

    def square(v, m):
        y, x = np.nonzero(m)
        D = np.stack([(x - v["K"][0, 2]) / v["K"][0, 0], (y - v["K"][1, 2]) / v["K"][1, 1], np.ones(len(x))], 1) @ v["T"][:3, :3]
        i = np.floor((on_table(v, D)[:, :2] - lo) / SEEN_M).astype(int)
        ok = ((i >= 0) & (i < looked.shape)).all(1)
        return (y[ok], x[ok]), tuple(i[ok].T)

    for (v, which, light, undo, who, k), free in sorted(zip(views, plain), key=lambda x: not x[0][0]["plate"]):
        if v["plate"]:
            looked[square(v, free)[1]] = 1
        px = 2 * EDGE_PX[bool(v["plate"])] + 1
        lab = np.where(who > 0, who, -1).astype(np.int16)
        a = (lab + 2).astype(np.uint8)
        lab[cv2.dilate(a, np.ones((px, px))) != cv2.erode(a, np.ones((px, px)))] = -2
        if not v["plate"]:                  # the arm's pictures sit a few pixels off: none of a thing's picture onto the table
            m = np.ones((2 * AROUND_PX + 1,) * 2)
            lab[(who <= 0) & (cv2.dilate((who > 0).astype(np.uint8), m) > 0)] = -2
            lab[(who > 0) & (cv2.dilate(np.where(who > 0, who, 0).astype(np.uint8), m) != cv2.erode(np.where(who > 0, who, 255).astype(np.uint8), m))] = -2     # nor onto the thing beside it
            at, i = square(v, who == 0)     # nor where a fixed camera looks: two cameras' paint side by side makes steps
            at = tuple(a[grown[i] > 0] for a in at)
            lab[at] = -2
        hide = None
        if tube_ is not None:
            z = tube_.draw(v)[1]
            z = np.where(z > 0, z, 1e3).astype(np.float32)
            z = cv2.erode(z, np.ones((px + 2, px + 2)))
            hide = np.where(z < 1e2, z, np.inf)
        light_, light = light, light * k
        if lights:                          # the table without its sheen; the things lose theirs below, by their own normals
            t = who == 0
            y, x = np.nonzero(t)
            D = np.stack([(x - v["K"][0, 2]) / v["K"][0, 0], (y - v["K"][1, 2]) / v["K"][1, 1], np.ones(len(x))], 1) @ v["T"][:3, :3]
            s = light_mod.sheen(np.repeat(n[None], len(x), 0), -D / np.linalg.norm(D, axis=1, keepdims=True), lights)
            light = light.copy()
            light[t] *= (own_ / (own_ * (fall_at(on_table(v, D)) @ fall) + s))[:, None]
        if (v["plate"] or v["pose_ok"]) and free.sum() > 4000:
            laid[which].append(lay(v, light @ LUMA, free))
        pic = as_picture(light)
        baked.append(tx.View(v["name"], pic, v["valid"], v["K"], v["T"], v["plate"], lab, last=not v["plate"] and v["pose_ok"] is None, hide=hide))
        if v["plate"]:
            grown = cv2.dilate(looked, np.ones((7, 7)))
            k *= beside.get(v["name"], 1.0)
            plates.append((v, light_ * k, lambda c, u=undo, k=k: u(c) * k, np.float32(dump["gains"]["plate_gains"].get(v["name"], (1, 1, 1)))))
    order = sorted(views, key=lambda x: not x[0]["plate"])
    atlas = tx.Atlas([{k: p[k] for k in ("name", "V", "F", "texel", "basis")} for p in things], max_side=ATLAS_PX)
    rgb, cls, info = tx.bake(atlas, baked, [(p["V"], p["F"]) for p in things + room], object_parts=list(range(1, len(things))), support_parts=[0], plate_bias=PLATE_BIAS, log=log)
    tpos, tnrm, part, _, cov = (a.cpu().numpy() for a in atlas.texels())
    log(f"atlas {atlas.W} x {atlas.H}, texels {atlas.scale:.2f} x as big as asked")

    top = level * 1.15                      # what ``sensors.linear`` multiplies a level surface's colour with (soft light only)
    out, seen = {}, {}
    for i, p in enumerate(things):
        x0, y0, bw, bh = atlas.blocks[i]
        b = slice(y0, y0 + bh), slice(x0, x0 + bw)
        mine = cov[b] & (part[b] == i)
        ok = mine & (cls[b] < 128)
        seen[p["name"]] = round(float(ok.sum() / mine.sum()), 3)
        pic, texel = rgb[b], p["texel"] * atlas.scale
        if i:
            base = (n, float((p["V"] @ n).min()))
            fn = tx.solids_fill if p["name"].endswith(("_ball", "_t")) else tx.object_fill
            pic = fn(pic, ok, tpos[b], tnrm[b], mine, *(() if fn is tx.solids_fill else (base, texel)))[0]
            light = colour.unsrgb(pic)
            if lights:                      # without the sheen the view that painted it saw there
                by = info["use_map"][b]
                for k, x in enumerate(order):
                    m = ok & (by == k)
                    if m.any():
                        t = -x[0]["T"][:3, :3].T @ x[0]["T"][:3, 3] - tpos[b][m]
                        s = light_mod.sheen(tnrm[b][m], t / np.linalg.norm(t, axis=1, keepdims=True), lights)[:, None]
                        light[m] = np.maximum(light[m] - s, 0.4 * light[m])
            light = light / (0.62 + 0.38 * np.where(mine, tnrm[b][..., 2], 0.5))[..., None]
        else:
            light = even(colour.unsrgb(pic).astype(np.float32), ok, mine, texel, info["use_map"][b])
            at = np.clip(((tpos[b] - T[:3, 3]) @ T[:3, :3])[..., :2] - lo, 0, None) / (SEEN_M / 2)
            j = np.minimum(at.astype(int), np.array(grid.shape[:2]) - 1)
            j, n_ = (j[..., 0] * grid.shape[1] + j[..., 1])[mine], grid.shape[0] * grid.shape[1]
            many = np.bincount(j, minlength=n_)
            mean = (np.bincount(j, (light @ LUMA)[mine], n_) / np.maximum(many, 1)).reshape(grid.shape[:2])
            with np.errstate(all="ignore"), warnings.catch_warnings():
                warnings.simplefilter("ignore")
                words = [np.where((~np.isnan(x)).sum(0) >= (3 if g == "arm" else 1), np.nanmedian(x, 0), np.nan) for g, x in ((g, np.stack(x)) for g, x in laid.items() if x)]
            keep = confirmed(off_mean(mean, many.reshape(grid.shape[:2]) > 0, 0.03 / (SEEN_M / 2)), words, SEEN_M / 2)
            log(f"table: marks that {len(words)} cameras can confirm; kept of the paint's unevenness {100 * float((np.abs(mean / np.median(mean[mean > 0]) - 1) * keep)[mean > 0].sum() / np.abs(mean / np.median(mean[mean > 0]) - 1)[mean > 0].sum()):.0f} %")
            mid_ = np.median(light[ok], 0)
            k_ = cv2.remap(keep, at[..., 1].astype(np.float32) - 0.5, at[..., 0].astype(np.float32) - 0.5, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)[..., None]
            light = (mid_ + (light - mid_) * k_).astype(np.float32) * (own_ / float(np.median(colour.unsrgb(pic)[ok], 0) @ LUMA))
            light[mine] *= (fall_at((tpos[b][mine] - T[:3, 3]) @ T[:3, :3]) @ fall)[:, None].astype(np.float32)      # a scene's light falls evenly: what does not is painted
        one = p["name"] in known.PLAIN
        if one:
            light = one_colour(light, tpos[b], mine, ok)
        elif p["name"] in CALM and i:       # against the light around on the same side of it
            X, y = np.concatenate([tpos[b], 0.05 * tnrm[b]], -1), light @ LUMA
            near = ok & (np.abs(y / np.median(y[ok]) - 1) < 0.35)
            around = np.full_like(light, 1e-3)
            around[mine] = broad(X[near], light[near], 0.02, X[mine])
            light = np.where(mine[..., None], calm(light, around, *CALM[p["name"]], 0.0015 / texel), light)
        elif sharp and i:
            light = crisp(light, sharp, SHARP_M / texel)
        for r in ratios or ():
            if p["name"] in r:
                at, by = np.split(r[p["name"]].astype(float), 2, 1)
                light = light * np.exp(np.median(by, 0)) if one else correct(light, tpos[b], mine, at, by)
        pic = as_picture(light / top)
        o = atlas.out[i]                    # its faces stand in the order of its charts, not in the thing's own
        _, UV = atlas.crop(i, rgb)
        c = p["V"].mean(0) if i else np.zeros(3)
        To = np.eye(4)
        To[:3, 3] = c
        if i:
            size = [round(1e3 * float(x), 1) for x in np.ptp(p["V"], 0)]
            on = p["s"].rests_on.name if p["s"].rests_on else "table"
            out[p["name"]] = ("object", To, [(p["V"] - c, o["src_vert"][o["F"]], UV[o["F"]], pic, known.IR.get(p["name"]))], (far or known.FAR).get(p["name"], 0.0),
                              {"class": p["name"], "rests_on": on, "size_mm": size})
        else:
            mid = as_picture(np.median(light[ok], 0)[None, None] / top).reshape(1, 1, 3)
            under = known.box("under", (-1.3, -1.3, -0.03), (*hi, -0.0004), "table").parts[0]
            out["table"] = ("static", T, [(Vt, o["src_vert"][o["F"]], UV[o["F"]], pic, known.IR["table"]), (under.V, under.F, np.zeros((len(under.F), 3, 2)), mid, known.IR["table"])], 0.0,
                            {"kind": "table", "outline_m": [[-1.3, -1.3], [hi[0], -1.3], [hi[0], hi[1]], [-1.3, hi[1]]], "look": "painted"})
    eyes = np.mean([-v["T"][:3, :3].T @ v["T"][:3, 3] for v, *_ in plates], 0)
    for p in room:
        light = again(p, plates)
        light = light / top / soft_light(p["V"], p["F"], p["UV"], light.shape[:2], eyes)[..., None]
        k = float(np.clip(np.percentile(light.max(-1), 99.9), 1, 8))        # a white wall in a brighter light than the table's
        log(f"{p['name']}: {k:.2f} times as bright as its picture; {100 * (light.max(-1) >= 1).mean():.2f} % of the texels over white before, {100 * (light.max(-1) >= k).mean():.2f} % now")
        out[p["name"]] = ("static", np.eye(4), [(p["V"], p["F"], p["UV"][p["F"]], as_picture(light / k), None, k)], 0.0,
                          {"kind": "floor" if p["name"] == "floor" else "other"})
    said = {"seen": seen, "scale": {k: v and round(v, 3) for k, v in scales.items()}, "plate_gains": info["plate_gains"], "arm_gains": info["gains"], "sheen": lights, "sheen_error": off, "light_on_table": np.round(fall, 2).tolist()}
    if rest:
        said["robot"] = {}
        out["robot"] = robot(*rest, [([*x[:5], x[5] * beside.get(x[0]["name"], 1.0)], z) for x, z in zip(views, depths) if x[0]["plate"]], lights, top, said["robot"])
    left = plates[0][2]
    cables = []
    for w in wires:
        c = left(np.clip(np.rint(np.asarray(w["colour"])), 0, 255).astype(int)) / top / 0.8
        cables.append((w, [round(float(x) / 255, 3) for x in colour.srgb(np.clip(c, 0, 1))]))
    return out, cables, said


def at_rest(day, seed=1):
    """(the robot's bodies, {link: pose}, {"left": first picture of the still recording and its camera, "right": ...}), from $DATA."""
    from scan_sets import errors, rig as rig_mod, scene, timeline

    E = errors.draw(f"real-{day}", seed)
    rig, s = E.true_rig(rig_mod.load_rig(day, "nfov_unbinned")), timeline.real_timeline(E, seed, arm_depth=False)
    first = {g: (cv2.imread(s["still", g + "_color"].source[0])[..., ::-1], rig[g + "_color"]) for g in ("left", "right")}
    return scene.robot_bodies(rig), scene.link_poses(s["still", "left_color"].q[0]), first


def robot(bodies, link_T, first, plates, lights, top, said):
    """{"<link>-<part>": (faces, 3) uint8}: the mean colour of the pixels that show each face; one nobody sees has the middle colour of
    its part. plates: [(entry of ``paint``'s views, its depths of the things)]; their pictures are black where the robot is."""
    from scipy.spatial import cKDTree

    from scan_sets.rays import _Mesh, _tensor

    m = _Mesh(bodies)
    seen, _ = m.scene(link_T)
    total, count, darkest = np.zeros((len(m.F), 3)), np.zeros(len(m.F)), []
    for (v, which, light, _, _, k), z in plates:
        raw, cam = first[v["group"]]
        raw = cv2.undistort(raw, cam.K, cam.dist, None, np.asarray(v["K"], float))
        new, undo = to_light(which, raw)
        ok = (raw.max(-1) < 245) & np.asarray(v["valid"], bool) & (v["img"].max(-1) > 8)
        k = k * float(np.median(light[ok] @ LUMA) / np.median(new[ok] @ LUMA))
        h, w = z.shape
        y, x = np.mgrid[:h, :w]
        D = np.stack([(x - v["K"][0, 2]) / v["K"][0, 0], (y - v["K"][1, 2]) / v["K"][1, 1], np.ones((h, w))], -1) @ v["T"][:3, :3]
        hit = seen.cast_rays(_tensor(np.concatenate([np.broadcast_to(-v["T"][:3, :3].T @ v["T"][:3, 3], D.shape), D], -1)))
        t, face, N = hit["t_hit"].numpy(), hit["primitive_ids"].numpy().astype(np.int64), hit["primitive_normals"].numpy()
        on = np.isfinite(t) & ((z <= 0) | (t < z))
        lab = np.where(on, m.mat[np.where(on, face, 0)] + 1, 0).astype(np.uint8)
        on &= (cv2.erode(lab, np.ones((3, 3))) == cv2.dilate(lab, np.ones((3, 3))))
        N, to = N[on], -D[on] / np.linalg.norm(D[on], axis=1, keepdims=True)
        N = N * np.sign((N * to).sum(1, keepdims=True))
        c = new[on] * k
        if lights:
            c = np.maximum(c - light_mod.sheen(N, to, lights)[:, None], 0.4 * c)
        c = c / (0.62 + 0.38 * N[:, 2:]) / top
        i = lab[on] - 1                         # white on a part that is not: a cable or a label before it, not its own
        y = c @ LUMA
        white = (np.ptp(c, 1) < 0.35 * c.max(1)) & (y > 3 * np.array([np.median(y[i == j]) if (i == j).any() else 0 for j in range(m.mat.max() + 1)])[i])
        face, c = face[on][~white], c[~white]
        total += np.stack([np.bincount(face, c[:, i], len(total)) for i in range(3)], 1)
        count += np.bincount(face, minlength=len(count))
        darkest.append(float(undo(np.full(3, DARKEST)) @ LUMA) * k / top)
    A, B, C = (m.V[m.F[:, i]] for i in range(3))
    N = np.cross(B - A, C - A)
    X = np.concatenate([(A + B + C) / 3, 0.03 * N / np.maximum(np.linalg.norm(N, axis=1, keepdims=True), 1e-12)], 1)
    colour_ = total / np.maximum(count, 1)[:, None]
    for i in range(m.mat.max() + 1):            # a flat side is many faces: each takes the pixels of those around it that look its way
        got = np.flatnonzero((m.mat == i) & (count > 0))
        if len(got):
            d, j = cKDTree(X[got]).query(X[got], k=min(48, len(got)))
            w = np.exp(-(d.reshape(len(got), -1) / FACE_M) ** 2 / 2) * count[got][j.reshape(len(got), -1)]
            colour_[got] = np.einsum("nk,nkc->nc", w, (total[got] / count[got][:, None])[j.reshape(len(got), -1)]) / w.sum(1, keepdims=True)
    out = {}
    for b, p, i in ((b, p, j) for j, (b, p) in enumerate((b, p) for b in bodies for p in b.parts)):
        mine = m.mat == i
        got = mine & (count > 0)
        colour_[mine & ~got] = np.median(colour_[got], 0) if got.sum() > 5 else colour.unsrgb(255 * np.array(p.material.colour))
        out[p.material.name] = as_picture(np.maximum(colour_[mine], min(darkest)))
    said.update(faces_seen=round(float((count > 0).mean()), 3), darkest=[round(x, 4) for x in darkest])
    return out


def lend(asset, rig, own_rig):
    """The faces' colours of the robot of another day (asset, painted with ``rig``) for the robot of ``own_rig``: the model is cut
    around the arm camera, so with a camera elsewhere it has a few other faces, and each takes the colour of the nearest."""
    from scipy.spatial import cKDTree

    from scan_sets import scene

    mid = lambda p: p.V[p.F].mean(1)
    lent = {p.material.name: p for b in scene.robot_bodies(rig) for p in b.parts}
    out = {}
    with np.load(scene._real_file(asset, "robot")) as f:
        for p in (p for b in scene.robot_bodies(own_rig) for p in b.parts):
            q = lent[p.material.name]
            if len(f[p.material.name]) != len(q.F):
                raise ValueError(f"{asset} is of another robot model: {p.material.name}")
            out[p.material.name] = f[p.material.name][cKDTree(mid(q)).query(mid(p))[1]]
    return out


def both(a, b, shapes):
    """How many times b's light has to be taken to make what both pictures show of the things as bright as in a: a dull thing is as
    bright from everywhere, and the brighter half of what is seen shows the least of the sheen. a, b: entries of ``paint``'s views."""
    out = []
    for i, V in enumerate(shapes, 1):
        ok, y = np.ones(len(V), bool), []
        for v, _, light, _, who, _ in (a, b):
            X = V @ v["T"][:3, :3].T + v["T"][:3, 3]
            x, z = X @ v["K"].T, X[:, 2]
            j, k = (np.clip(np.rint(x[:, m] / np.maximum(z, 1e-6)).astype(int), 0, top - 1) for m, top in ((0, v["w"]), (1, v["h"])))
            inner = cv2.erode((who == i).astype(np.uint8), np.ones((9, 9))) > 0
            depth = np.full(who.shape, np.inf)          # the nearest of the thing's own points around a pixel
            np.minimum.at(depth, (k, j), z)
            depth = cv2.erode(depth.astype(np.float32), np.ones((9, 9)))
            ok &= (z > 0.05) & inner[k, j] & (z < depth[k, j] + 0.006)
            y.append(cv2.blur(light @ LUMA, (5, 5))[k, j])
        out.append(np.stack(y, 1)[ok])
    y = np.vstack(out)
    y = y[y[:, 0] >= np.median(y[:, 0])] if len(y) else y
    return float(np.median(y[:, 0] / np.maximum(y[:, 1], 1e-5))) if len(y) > 50 else 1.0


def clear(V, F, T_cam_base, near_m=HOUSING_M, apart_m=0.04):
    """Which faces do not stand right before a camera's lens or its other lens up to apart_m beside it, over a wider angle than
    its pictures have."""
    import open3d as o3d

    keep, x, a = np.ones(len(F), bool), np.tan(np.radians(np.linspace(-50, 50, 90))), np.linspace(-apart_m, apart_m, 5)
    D = np.stack([*np.meshgrid(x, x), np.ones((90, 90))], -1).reshape(-1, 3) @ T_cam_base[:3, :3]
    at = (np.stack([*np.meshgrid(a, a), np.zeros((5, 5))], -1).reshape(-1, 3) - T_cam_base[:3, 3]) @ T_cam_base[:3, :3]
    rays = np.concatenate([np.repeat(at, len(D), 0), np.tile(D, (len(at), 1))], 1).astype(np.float32)
    while keep.any():
        scene, left = o3d.t.geometry.RaycastingScene(), np.flatnonzero(keep)
        scene.add_triangles(np.asarray(V, np.float32), np.asarray(F)[keep].astype(np.uint32))
        hit = scene.cast_rays(o3d.core.Tensor(rays))
        near = hit["t_hit"].numpy() < near_m
        if not near.any():
            break
        keep[left[np.unique(hit["primitive_ids"].numpy()[near])]] = False
    return keep


def correct(light, P, mine, points, ratio, wide_m=CORRECT_M):
    """A thing's picture (linear) times what real / simulated was at the points around each texel, smoothed over wide_m.
    P (h, w, 3), points (n, 3): places in the base frame; ratio (n, 3): in logarithms."""
    from scipy.spatial import cKDTree

    d, i = cKDTree(points).query(P[mine], k=min(32, len(points)))
    w = np.exp(-(d.reshape(len(i), -1) / wide_m) ** 2 * 2) + 1e-12
    r = np.einsum("nk,nkc->nc", w, ratio[i.reshape(len(i), -1)]) / w.sum(1, keepdims=True)
    fade = np.exp(-np.maximum(d.reshape(len(i), -1)[:, :1] - wide_m, 0) / wide_m)      # far from every one: as it was
    out = light.copy()
    out[mine] = light[mine] * np.exp(r * fade)
    return out


def crisp(light, sharp, px):
    """The picture with its fine detail (finer than px texels) sharp times stronger: what the lens and the baking took."""
    lg = np.log(np.maximum(light, 1e-4)).astype(np.float32)
    d = lg - cv2.GaussianBlur(lg, (0, 0), px)
    return np.exp(lg + sharp * np.clip(d, -0.5, 0.5))


def _dense(V, F, step=0.006):
    """Points over a mesh, about step apart."""
    A, B, C = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    k = np.clip(np.ceil(np.maximum(np.linalg.norm(B - A, axis=1), np.linalg.norm(C - A, axis=1)) / step), 1, 80).astype(int)
    out = [V]
    for m in np.unique(k):
        i, j = (a.ravel() for a in np.meshgrid(np.arange(m + 1), np.arange(m + 1)))
        i, j = i[i + j <= m] / m, j[i + j <= m] / m
        s = k == m
        out.append((A[s][:, None] + i[None, :, None] * (B - A)[s][:, None] + j[None, :, None] * (C - A)[s][:, None]).reshape(-1, 3))
    return np.vstack(out)


def _tube(P, r):
    from scan_sets import shapes

    p = shapes.cable([2e3 * r], {}, np.random.default_rng(0), P.tolist())[0]
    return p.V, p.F


def thin(P, off_m=0.0004):
    """Fewer points of a line, none of the others farther than off_m from it (Douglas and Peucker)."""
    P, keep, todo = np.asarray(P, float), {0, len(P) - 1}, [(0, len(P) - 1)]
    while todo:
        a, b = todo.pop()
        if b - a < 2:
            continue
        t = P[b] - P[a]
        x = P[a + 1:b] - P[a]
        e = np.linalg.norm(x - np.clip(x @ t / max(t @ t, 1e-12), 0, 1)[:, None] * t, axis=1)
        if e.max() > off_m or b - a > 12:
            m = a + 1 + int(e.argmax()) if e.max() > off_m else (a + b) // 2
            keep.add(m)
            todo += [(a, m), (m, b)]
    return P[sorted(keep)]


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("views")
    p.add_argument("--scene", choices=sorted(known.SCENES), required=True)
    p.add_argument("--references", required=True)
    p.add_argument("--calib", required=True, help="the calibration the build of the views ended with")
    p.add_argument("--cables", help="the wires as lines: {'wires': [{id, P, r, colour}]}")
    p.add_argument("--out", required=True)
    p.add_argument("--description", help="write the description of the copy here")
    p.add_argument("--ratios", nargs="*", default=[], help="real / simulated of the copies before this one: .npz, {thing: (n, 6) place and log ratio}")
    p.add_argument("--sharp", type=float, default=0.0, help="how much stronger the paint's fine detail is made")
    p.add_argument("--even-light", action="store_true", help="no sheen: the table as bright from everywhere")
    p.add_argument("--robot", action="store_true", help="the robot's colours too, from the first pictures of the still recording in $DATA")
    p.add_argument("--robot-of", help="the robot as painted on another day, for one without a still: real/<name>")
    a = p.parse_args()
    with open(a.views, "rb") as f:
        dump = pickle.load(f)
    with open(a.calib, encoding="utf-8") as f:
        S = ruler.reference_shapes(a.references, a.scene, json.load(f))
    wires = json.load(open(a.cables, encoding="utf-8"))["wires"] if a.cables else []
    out, cables, said = paint(dump, S, wires, known.SCENES[a.scene]["edges"], LEVEL.get(a.scene, 1.0), sheen=not a.even_light, ratios=[dict(np.load(r)) for r in a.ratios], sharp=a.sharp,
                              far=known.FAR_EACH.get(a.scene), rest=at_rest(a.scene) if a.robot else None)
    lib = "real/" + os.path.basename(os.path.normpath(a.out))
    look = out.pop("robot", None)
    if a.robot_of:
        from scan_sets import errors, rig

        true = lambda day, mode: errors.draw(f"real-{day}", 1).true_rig(rig.load_rig(day, mode))
        look = lend(f"real/{a.robot_of}/robot", rig.load_rig(a.robot_of), true(a.scene, SWEEP[a.scene][1]))
    if look:
        os.makedirs(a.out, exist_ok=True)
        np.savez_compressed(os.path.join(a.out, "robot.npz"), **look)
    for name, (kind, T, parts, far, info) in out.items():
        save(a.out, name, kind, T, parts, far, **info)
    entry = lambda name: {"name": "seen-floor" if name == "floor" else name, "asset": f"{lib}/{name}"}
    d = {"scene": f"copy-{a.scene}", "set": "copies", "seed": 1, "sweep": SWEEP[a.scene][0], "femto_mode": SWEEP[a.scene][1], "cameras": {"places": a.scene},
         "errors": f"real-{a.scene}", "table": {"asset": f"{lib}/table"}, "light": {"lamp_share": 0, "level": LEVEL.get(a.scene, 1.0), "white": [1, 1], **({"dim": DIM[a.scene]} if a.scene in DIM else {}), **ARM.get(a.scene, {}), **({"exposure_stops": STOPS[a.scene]} if a.scene in STOPS else {}), **({"sheen": said["sheen"]} if said["sheen"] else {})},
         "room": {"floor_below_m": 1.2, "things": [entry(n) for n, x in out.items() if x[0] == "static" and n != "table"] + [
             {"name": f"cable-{w['id']}", "asset": "made/cable", "size_mm": [round(2e3 * w["r"], 2)], "kind": "cable",
              "look": {"kind": "plain", "colour": c, "gloss": "satin"}, "path_m": np.round(thin(w["P"]), 4).tolist()} for w, c in cables]},
         "objects": [entry(n) for n, x in out.items() if x[0] == "object"]}
    if look:
        d["robot"] = {"asset": f"{lib}/robot"}
    if a.description:
        from scan_sets import scene

        with open(a.description, "w", encoding="utf-8") as f:
            f.write(scene.as_text(d))
    print("RESULT", json.dumps(said, default=float))


if __name__ == "__main__":
    main()
