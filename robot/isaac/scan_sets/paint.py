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

import cv2
import numpy as np

if __name__ == "__main__":
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from scan_sets import colour, known, light as light_mod, ruler  # noqa: E402
from scan_sets.rig import recon_path  # noqa: E402

LUMA = np.float32([0.299, 0.587, 0.114])
LEVEL = 0.4665                          # the light of that dim evening (description: light.level)
THING_M, TABLE_M = 0.0006, 0.001        # a texel's size
PAINTED = ((-0.75, -0.95), (None, None))        # the part of the table that gets a picture, up to its two free edges
SLOW_M = 0.10                           # what changes slower than this over the table is light, not paint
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
    """body: "object" or "static". parts: [(V in the thing's frame, F, UV (m, 3, 2), picture, ir or None)]."""
    os.makedirs(folder, exist_ok=True)
    d = {"T": T, "far": far, "info": json.dumps({"body": body, "kind": "other", **info})}
    for i, (V, F, UV, picture, ir) in enumerate(parts):
        d.update({f"V{i}": np.asarray(V, float), f"F{i}": np.asarray(F, np.int32), f"UV{i}": np.asarray(UV, np.float32), f"picture{i}": picture,
                  f"ir{i}": np.nan if ir is None else ir})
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

def even(light, known_, mine, texel_m):
    """The table's picture (linear) without what changes slowly over it: that is light. What no view saw gets the middle colour."""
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
    out = full / np.maximum(slow, 1e-4)[..., None] * float(mid @ LUMA)
    soft = cv2.GaussianBlur((known_ | ~mine).astype(np.float32), (0, 0), 0.006 / texel_m)
    w = np.where(known_, np.clip(2 * soft - 1, 0, 1), 0)[..., None]
    return w * out + (1 - w) * mid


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


def paint(dump, S, wires, edges, level=LEVEL, sheen=True, log=print):
    """{name: (kind, T, parts, far, info)}: everything of the table and its room, painted, for ``save``; and what it did."""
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
    room = [p for p in room if len(p["F"])]

    # the pictures: back to light, each with the table's middle light set to one value; who is where in them
    out_, tube_ = tx.Outlines(things), tx.Outlines([dict(V=V, F=F) for V, F in tubes]) if tubes else None
    want = float(colour.unsrgb(255 * np.array(known.COLOUR["table"])) @ LUMA)
    views, plates, scales, plain = [], [], {}, []
    for v in dump["views"]:
        which = v["group"] if v["plate"] else "arm"
        lit = np.asarray(v["valid"], bool)
        light, undo = to_light(which, v["img"], lit=v["img"].max(-1) > 0)
        who, z = out_.draw(v)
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
    lights, own_, off = [], want, None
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
            seen.append((np.repeat(n[None], len(p), 0), -D / np.linalg.norm(D, axis=1, keepdims=True), y[p[:, 0], p[:, 1]]))
        lights, k, off = light_mod.fit(seen)
        mid = float(np.median(np.concatenate([1 + light_mod.sheen(N, t, lights) for N, t, _ in seen[:2]])))
        own_ = want / mid                   # the whole stays as bright as it was
        lights = [[*x[:3], round(x[3] * own_, 4)] for x in lights]
        for i, x in zip(use, k):
            views[i][5] = x * own_
        for i, x in enumerate(views):
            if i not in use and plain[i].sum() > 4000:      # the others by the light that is known now
                v = x[0]
                p = np.argwhere(plain[i])[::50]
                D = np.stack([(p[:, 1] - v["K"][0, 2]) / v["K"][0, 0], (p[:, 0] - v["K"][1, 2]) / v["K"][1, 1], np.ones(len(p))], 1) @ v["T"][:3, :3]
                s = own_ + light_mod.sheen(np.repeat(n[None], len(p), 0), -D / np.linalg.norm(D, axis=1, keepdims=True), lights)
                x[5] = float(np.median(s / np.maximum(x[2][p[:, 0], p[:, 1]] @ LUMA, 1e-4)))
        log(f"sheen: {len(lights)} lights from {len(use)} pictures, median error {100 * off:.1f} %, the table's own part {own_ / want:.2f} of its light")
    baked = []
    for v, which, light, undo, who, k in views:
        px = 2 * EDGE_PX[bool(v["plate"])] + 1
        lab = np.where(who > 0, who, -1).astype(np.int16)
        a = (lab + 2).astype(np.uint8)
        lab[cv2.dilate(a, np.ones((px, px))) != cv2.erode(a, np.ones((px, px)))] = -2
        hide = None
        if tube_ is not None:
            z = tube_.draw(v)[1]
            z = np.where(z > 0, z, 1e3).astype(np.float32)
            z = cv2.erode(z, np.ones((px + 2, px + 2)))
            hide = np.where(z < 1e2, z, np.inf)
        pic = as_picture(light * k)
        baked.append(tx.View(v["name"], pic, v["valid"], v["K"], v["T"], v["plate"], lab, last=not v["plate"] and v["pose_ok"] is None, hide=hide))
        if v["plate"]:
            plates.append((v, light * k, lambda c, u=undo, k=k: u(c) * k, 1.0))
    atlas = tx.Atlas([{k: p[k] for k in ("name", "V", "F", "texel", "basis")} for p in things], max_side=4096)
    rgb, cls, info = tx.bake(atlas, baked, [(p["V"], p["F"]) for p in things + room], object_parts=list(range(1, len(things))), support_parts=[0], log=log)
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
                for k, x in enumerate(views):
                    m = ok & (by == k)
                    if m.any():
                        t = -x[0]["T"][:3, :3].T @ x[0]["T"][:3, 3] - tpos[b][m]
                        s = light_mod.sheen(tnrm[b][m], t / np.linalg.norm(t, axis=1, keepdims=True), lights)[:, None]
                        light[m] = np.maximum(light[m] - s, 0.4 * light[m])
            light = light / (0.62 + 0.38 * np.where(mine, tnrm[b][..., 2], 0.5))[..., None]
        else:
            light = even(colour.unsrgb(pic).astype(np.float32), ok, mine, texel) * (own_ / float(np.median(colour.unsrgb(pic)[ok], 0) @ LUMA))
        pic = as_picture(light / top)
        o = atlas.out[i]
        _, UV = atlas.crop(i, rgb)
        c = p["V"].mean(0) if i else np.zeros(3)
        To = np.eye(4)
        To[:3, 3] = c
        if i:
            size = [round(1e3 * float(x), 1) for x in np.ptp(p["V"], 0)]
            on = p["s"].rests_on.name if p["s"].rests_on else "table"
            out[p["name"]] = ("object", To, [(p["V"] - c, p["F"], UV[o["F"]], pic, known.IR.get(p["name"]))], known.FAR.get(p["name"], 0.0),
                              {"class": p["name"], "rests_on": on, "size_mm": size})
        else:
            mid = as_picture(np.median(light[ok], 0)[None, None] / top).reshape(1, 1, 3)
            under = known.box("under", (-1.3, -1.3, -0.03), (*hi, -0.0004), "table").parts[0]
            out["table"] = ("static", T, [(Vt, Ft, UV[o["F"]], pic, known.IR["table"]), (under.V, under.F, np.zeros((len(under.F), 3, 2)), mid, known.IR["table"])], 0.0,
                            {"kind": "table", "outline_m": [[-1.3, -1.3], [hi[0], -1.3], [hi[0], hi[1]], [-1.3, hi[1]]], "look": "painted"})
    soft = lambda N: (0.62 + 0.38 * N)
    for p in room:
        light = again(p, plates)
        N = tx.face_normals(p["V"], p["F"])
        # one light for a whole part: a scanned surface's own normals are too rough to divide by
        out[p["name"]] = ("static", np.eye(4), [(p["V"], p["F"], p["UV"][p["F"]], as_picture(light / top / soft(float(np.mean(np.abs(N[:, 2]))))), None)], 0.0,
                          {"kind": "floor" if p["name"] == "floor" else "other"})
    said = {"seen": seen, "scale": {k: v and round(v, 3) for k, v in scales.items()}, "plate_gains": info["plate_gains"], "arm_gains": info["gains"], "sheen": lights, "sheen_error": off}
    left = plates[0][2]
    cables = []
    for w in wires:
        c = left(np.clip(np.rint(np.asarray(w["colour"])), 0, 255).astype(int)) / top / 0.8
        cables.append((w, [round(float(x) / 255, 3) for x in colour.srgb(np.clip(c, 0, 1))]))
    return out, cables, said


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
    p.add_argument("--even-light", action="store_true", help="no sheen: the table as bright from everywhere")
    a = p.parse_args()
    with open(a.views, "rb") as f:
        dump = pickle.load(f)
    with open(a.calib, encoding="utf-8") as f:
        S = ruler.reference_shapes(a.references, a.scene, json.load(f))
    wires = json.load(open(a.cables, encoding="utf-8"))["wires"] if a.cables else []
    out, cables, said = paint(dump, S, wires, known.SCENES[a.scene]["edges"], sheen=not a.even_light)
    for name, (kind, T, parts, far, info) in out.items():
        save(a.out, name, kind, T, parts, far, **info)
    lib = "real/" + os.path.basename(os.path.normpath(a.out))
    entry = lambda name: {"name": name, "asset": f"{lib}/{name}"}
    d = {"scene": f"copy-{a.scene}", "set": "copies", "seed": 1, "sweep": "real-20261220", "femto_mode": "nfov_unbinned", "cameras": {"places": a.scene},
         "errors": f"real-{a.scene}", "table": {"asset": f"{lib}/table"}, "light": {"lamp_share": 0, "level": LEVEL, **({"sheen": said["sheen"]} if said["sheen"] else {})},
         "room": {"floor_below_m": 1.2, "things": [entry(n) for n, x in out.items() if x[0] == "static" and n != "table"] + [
             {"name": f"cable-{w['id']}", "asset": "made/cable", "size_mm": [round(2e3 * w["r"], 2)], "kind": "cable",
              "look": {"kind": "plain", "colour": c, "gloss": "satin"}, "path_m": np.round(thin(w["P"]), 4).tolist()} for w, c in cables]},
         "objects": [entry(n) for n, x in out.items() if x[0] == "object"]}
    if a.description:
        from scan_sets import scene

        with open(a.description, "w", encoding="utf-8") as f:
            f.write(scene.as_text(d))
    print("RESULT", json.dumps(said, default=float))


if __name__ == "__main__":
    main()
