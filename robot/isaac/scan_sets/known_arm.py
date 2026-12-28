#!/usr/bin/env python3
"""A made-up recording of the arm's camera at the stands of a real one: the same table, printed board, near things and gripper
from the same places, so that ``scan_ruler.py measure --arm`` tells how far the made-up sensor (arm_dcw.py) is from the device.
Like ``known.py`` it knows single things and the lab; the sensor does not.

    known_arm.py --real RECORDING/front --calib CALIB.json --out FOLDER [--seed 1] [--exact] [--frames 20] [--gripper] [--cable]

writes FOLDER/front (depth/, index_depth.csv, index_color.csv with the real colour pictures) and FOLDER/calib.json, the
calibration to measure it with: the real one's lenses, the device's own depth without a told correction. A second run with
another --seed is another draw.

Where the camera stood over the table: the printed board where the colour picture shows it, else the plane the depth shows
(then its place sideways is not known and is drawn). What rises more than RISE_MM over the table is put where the real picture reads it.
"""
from __future__ import annotations

import argparse
import copy
import csv
import json
import multiprocessing as mp
import os
import sys

import cv2
import numpy as np

if __name__ == "__main__":
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from scan_sets import arm_dcw, ruler_arm as ra, sensors  # noqa: E402
from scan_sets.rays import Layers  # noqa: E402

RISE_MM = 10.0
READS_FAR_MM = 0.6                 # by the board's corners: the plane the depth shows lies so much too far
SLOW = (3.0, 6.0, 9.0)             # mm further away, after each stand: the camera moving slowly
# the gripper of 3 December as the camera sees it: rods (x1 y1 z1, x2 y2 z2, radius), metres in the camera's frame
GRIPPER = [((-0.024, -0.080, 0.088), (-0.018, -0.002, 0.088), 0.0045), ((0.058, -0.080, 0.088), (0.052, -0.002, 0.088), 0.0045),
           ((-0.050, -0.066, 0.088), (0.085, -0.066, 0.088), 0.022)]
CABLE_MM = 5.0


def plain(calib):
    """The calibration without a told correction of the depth."""
    c = copy.deepcopy(calib)
    c["cameras"]["wrist"]["streams"].get("depth", {}).pop("depth_bias", None)
    return c


def stands(real, calib):
    """[dict] per stand of the real recording: the table's plane, the board's place, what is near, its colour picture's file."""
    _, views = ra.measure(real, calib, halves=False, singles=1)
    t, _ = ra.index(real, "depth")
    tc, files = ra.index(real, "color")
    out = []
    for i, v in enumerate(views):
        n, d, _ = v.table
        T = ra.board(v)
        if T is not None:
            n, d = T[:3, 2], T[:3, 2] @ T[:3, 3]
            n, d = (n, d) if d < 0 else (-n, -d)
        else:
            n, d = (n, d) if d < 0 else (-n, -d)
            d += READS_FAR_MM * 1e-3 * abs(n[2])
        near = v.valid & v.lit & (v.P @ n - d > RISE_MM * 1e-3)
        near = cv2.morphologyEx(near.astype(np.uint8), cv2.MORPH_OPEN, np.ones((7, 7), np.uint8))
        k, lab, st, _ = cv2.connectedComponentsWithStats(near)
        near = np.isin(lab, [j for j in range(1, k) if st[j, 4] > 400])
        k = np.ones((5, 5), np.uint8)
        z = np.where(near, v.still, 0).astype(np.float32)
        z = np.where(near, z, cv2.dilate(z, k)) / 1000                            # the rim it lost
        out.append(dict(n=n, d=d, board=T, size=getattr(v, "board_size", None), near=z, still=v.still, own=v.own, lit=v.lit,
                        color=files[int(np.argmin(np.abs(tc - t[v.first + len(v.frames) // 2])))]))
    return out


def frame_of(s, r):
    """T_table_cam: the board's frame, or one on the plane with its place drawn."""
    if s["board"] is not None:
        return np.linalg.inv(s["board"])
    z = s["n"]
    x = np.cross([0, 1.0, 0], z)
    x /= np.linalg.norm(x)
    T = np.eye(4)
    T[:3, :3] = np.stack([x, np.cross(z, x), z])
    T[:3, 3] = [*r.uniform(-0.3, 0.3, 2), -s["d"]]
    return T


def rods(rays, things):
    """Distance along the view (z) of the nearest rod, 0 where none: each stands across the view as a flat strip."""
    z = np.zeros(rays.shape[:2], np.float32)
    for a, b, rad in things:
        a, b = np.array(a), np.array(b)
        p = rays * a[2]
        ab = (b - a)[:2]
        t = np.clip(((p[..., :2] - a[:2]) @ ab) / (ab @ ab), 0, 1)
        on = np.linalg.norm(p[..., :2] - a[:2] - t[..., None] * ab, axis=-1) < rad
        z[on & ((z == 0) | (z > a[2]))] = a[2]
    return z


def look(s, camera, rays, up_mm=0.0, gripper=False, cable=None):
    """(Layers, body names' gloss as arm_dcw wants it) of one stand: 0 the table, 1 the board's paper, 2 near things, 3 the gripper."""
    n, d = s["n"], s["d"] - up_mm * 1e-3 * abs(s["n"][2])
    z = np.where(rays @ n < -1e-3, d / (rays @ n), 0).astype(np.float32)
    N = np.broadcast_to(np.asarray(n, np.float32), rays.shape).copy()
    body = np.zeros(z.shape, np.int16)
    P = rays * z[..., None]
    if s["board"] is not None:
        X = (P - s["board"][:3, 3]) @ s["board"][:3, :3]
        a, b = s["size"]
        body[(X[..., 0] > -0.015) & (X[..., 1] > -0.015) & (X[..., 0] < a + 0.015) & (X[..., 1] < b + 0.015)] = 1
    if cable is not None:
        mid = np.array([0, 0, d / n[2]])
        x = np.cross(n, [0, 1.0, 0])
        x /= np.linalg.norm(x)
        X = (P - mid) @ np.stack([x, np.cross(n, x)], 1)
        c, w, at = np.cos(cable), np.sin(cable), 0.04
        away = np.abs(X[..., 0] * w + X[..., 1] * c - at - 0.02 * np.sin(12 * (X[..., 0] * c - X[..., 1] * w)))
        h = CABLE_MM * 1e-3
        on = away < h / 2
        z[on] -= ((h / 2 + np.sqrt(np.maximum((h / 2) ** 2 - away[on] ** 2, 0))) * abs(n[2])).astype(np.float32)
    near = (s["near"] > 0) & ((z == 0) | (s["near"] < z))
    if near.any():
        q = s["near"] + np.float32(up_mm * 1e-3)
        Q = rays * cv2.blur(q, (7, 7))[..., None] / np.maximum(cv2.blur((q > 0).astype(np.float32), (7, 7)), 1e-3)[..., None]
        m = np.cross(np.gradient(Q, axis=1), np.gradient(Q, axis=0))
        m /= np.maximum(np.linalg.norm(m, axis=-1, keepdims=True), 1e-12)
        m *= np.where((m * rays).sum(-1, keepdims=True) > 0, -1, 1)
        z[near], N[near], body[near] = q[near], m[near], 2
    if gripper:
        g = rods(rays, GRIPPER)
        z[g > 0], N[g > 0], body[g > 0] = g[g > 0], (0, 0, -1), 3
    c = np.abs((N * rays).sum(-1)) / np.linalg.norm(rays, axis=-1)
    return Layers(z, c.astype(np.float32), body, np.zeros_like(body), np.zeros(z.shape + (3,), np.uint8), np.full(z.shape, 0.3, np.float32),
                  np.zeros(z.shape + (2,), np.float32), N)


OWN = {"gloss": np.array([[1], [0], [0], [1], [1]], np.int8)}
G = {}


def _one(i):
    cv2.setNumThreads(1)
    s, a, camera, rays = G["stands"][i], G["a"], G["camera"], G["rays"]
    r = np.random.default_rng([a.seed, i, 7])
    T = frame_of(s, r)
    turn = r.uniform(0, np.pi) if a.cable else None
    for k in range(a.frames + len(SLOW)):
        up = 0.0 if k < a.frames else SLOW[k - a.frames]
        if k == 0 or up:
            L = look(s, camera, rays, up, a.gripper, turn)
            Tk = T.copy()
            Tk[:3, 3] += up * 1e-3 * abs(s["n"][2]) * (T[:3, :3] @ s["n"])
            L.normal = L.normal @ T[:3, :3].T.astype(np.float32)
        f = i * (a.frames + len(SLOW)) + k
        im = sensors.perfect_depth(L, camera) if a.exact else arm_dcw.depth(L, camera, Tk, a.seed, f, OWN)
        cv2.imwrite(os.path.join(a.out, "front", "depth", f"{f:06d}.png"), im)
    return i


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--real", required=True)
    p.add_argument("--calib", required=True)
    p.add_argument("--out", required=True)
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--frames", type=int, default=20)
    p.add_argument("--procs", type=int, default=8)
    p.add_argument("--exact", action="store_true", help="the exact depth, to hold the copy against the real pictures")
    p.add_argument("--gripper", action="store_true")
    p.add_argument("--cable", action="store_true")
    p.add_argument("--stands", help="keep the real recording's stands in this file, and read them from it when it is there")
    make(p.parse_args())


def make(a):
    cv2.setNumThreads(1)              # OpenCV's threads do not survive the fork below
    with open(a.calib, encoding="utf-8") as f:
        calib = plain(json.load(f))
    if a.stands and os.path.exists(a.stands):
        S = list(np.load(a.stands, allow_pickle=True)["stands"])
    else:
        S = stands(a.real, calib)
        if a.stands:
            np.savez_compressed(a.stands, stands=np.array(S, object))
    camera, colour, _ = ra.cameras(calib, a.real)
    os.makedirs(os.path.join(a.out, "front", "depth"), exist_ok=True)
    c = calib["cameras"]["wrist"]
    for name, x in (("depth", camera), ("color", colour)):       # the lenses the real one was measured with: some stand beside the recording
        c["streams"].setdefault(name, {}).update({"width": int(x.size[0]), "height": int(x.size[1]), "K": [float(x.K[i]) for i in ((0, 0), (1, 1), (0, 2), (1, 2))],
                                                  "distortion": {"coeffs": [float(k) for k in x.dist]}})
    with open(os.path.join(a.out, "calib.json"), "w", encoding="utf-8") as f:
        json.dump(calib, f)
    G.update(stands=S, a=a, camera=camera, rays=np.nan_to_num(camera.rays()).astype(np.float32))
    with mp.get_context("fork").Pool(a.procs) as pool:
        list(pool.imap_unordered(_one, range(len(S)), 1))
    each = a.frames + len(SLOW)
    for stream, rows in (("depth", [(k * 200000, f"depth/{k:06d}.png") for k in range(each * len(S))]),
                         ("color", [((i * each + a.frames // 2) * 200000, os.path.abspath(s["color"])) for i, s in enumerate(S)])):
        with open(os.path.join(a.out, "front", f"index_{stream}.csv"), "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["system_ts_us", "file"])
            w.writerows(rows)
    return S


if __name__ == "__main__":
    main()
