#!/usr/bin/env python3
"""The lab's table as it stood on three days, as ``scene.Body`` objects: what our real recordings show, to hold the made-up
cameras against the real ones. The only place that knows single objects, days and the room.

    known.py 1220 --references DIR --calib CALIB.json --real RECORDING --out FOLDER [--placed CALIB.json] [--joints FILE] [--frames 100] [--exact] [--beside]

writes FOLDER/left, FOLDER/right (depth/, ir/, calibration.json) as ``femto_record`` does: ``scan_ruler.py measure`` then reads
it with the same calibration and references as the real one. The references are the measured models of the eight things
(teleop_recon.meshcheck), kept outside the repository: the folder comes as an argument or in $KNOWN_THINGS.

What is there: the things at their measured places; the table with its two free edges, tilted as both
cameras saw it with that day's calibration; the robot at its joints; the floor, the walls behind the two free edges, and
the larger things standing about. Not there: cables, tripods, chairs, the shelves' contents; ``--beside`` puts what the real
depth pictures show in front of all this into the same camera's view, as far away and as bright as it was read there.
"""
from __future__ import annotations

import argparse
import json
import os
import sys

import numpy as np

if __name__ == "__main__":
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from scan_sets import rig as rig_mod, ruler, scene  # noqa: E402
from scan_sets.shapes import Material, Part  # noqa: E402

# brightness at 850 nm, the table 0.12: medians of 20 and 15 December's infrared pictures, both cameras (femto.json, "lamp")
PLAIN = ("purple_ball", "white_t")      # of one colour all over
IR = {"table": 0.12, "floor": 0.65, "wall": 1.0, "book_bottom": 0.42, "book_middle": 0.55, "book_top": 0.8, "purple_ball": 0.95,
      "teal_box": 0.7, "white_t": 1.0, "robot": 0.16}
# how many mm further than the table each reads, the same recordings, the mean of the two cameras
FAR = {"purple_ball": 13.5, "teal_box": 7.0, "white_t": 15.0, "book_top": 3.0, "book_middle": 2.5, "book_bottom": 2.0,
       "cube": 7.0, "parcel": 3.0}        # these two by their kind, not measured
# the same for one evening and each camera, [left, right], which do not read the things alike: what ``femto`` has to add for its
# pictures of the painted copy to read as the real ones did (it adds 1 to 4 mm by itself, where light bounces)
FAR_EACH = {"1220": {"purple_ball": [10.5, 5.7], "teal_box": [8.0, -3.4], "white_t": [8.2, 11.9], "book_top": [-3.7, -3.1],
                     "book_middle": [-1.3, -5.5], "book_bottom": [-1.5, -4.1]},
            "1203": {"parcel": [-9.0, -8.0], "teal_box": [-2.0, -5.0]}}
# 1203: where each camera's depth alone puts the thing, against its place in the copy. The cardboard box's reference stood 31 mm
# too far from the cameras by both depths, about 20 by the right picture, and 8 mm below the table: the copy has it 23 mm nearer.
COLOUR = {"table": (0.30, 0.32, 0.33), "floor": (0.6, 0.6, 0.58), "wall": (0.75, 0.73, 0.68)}
# table: heights (m, base frame) at x, y = (0, 0) and its slopes, the mean of the two cameras; edges: x and y where it ends
SCENES = {
    "1220": {"table": (-0.1843, 0.0106, 0.0269), "edges": (0.700, 0.495)},
    "1215": {"table": (-0.1868, -0.0217, -0.0148), "edges": (0.735, 0.483)},
    "1203": {"table": (-0.1921, -0.0234, -0.0173), "edges": (0.735, 0.483)},
}
FLOOR_BELOW = 0.965
WALLS = {"x": 2.37, "y": 1.86}


def box(name, lo, hi, what, T=None):
    """A box between two corners, metres, as a still body."""
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    V = np.array([[(lo, hi)[i][0], (lo, hi)[j][1], (lo, hi)[k][2]] for i in (0, 1) for j in (0, 1) for k in (0, 1)])
    F = np.array([[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1], [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]])
    m = Material(name, COLOUR.get(what, (0.6, 0.6, 0.6)), ir=IR[what])
    return scene.Body(name, "static", [Part(V, F, None, m)], np.eye(4) if T is None else T, info={"kind": what if what in scene.STATIC_KINDS else "other"})


def table_plane(name):
    """(n, d) of the table's top: P @ n = d, n up."""
    z, sx, sy = SCENES[name]["table"]
    n = np.array([-sx, -sy, 1.0])
    k = np.linalg.norm(n)
    return n / k, z / k


def bodies(name, references, calib, placed=None):
    """The scene's bodies, without the robot. calib: the calibration (a dict) the pictures are read with."""
    n, d = table_plane(name)
    x = np.cross([0, 1.0, 0], n)
    x /= np.linalg.norm(x)
    T = np.eye(4)                       # the table's own frame: z = 0 its top
    T[:3, :3], T[:3, 3] = np.stack([x, np.cross(n, x), n], 1), n * d
    ex, ey = SCENES[name]["edges"]
    out = [box("table", (-1.3, -1.3, -0.03), (ex, ey, 0), "table", T), box("floor", (-4, -4, -FLOOR_BELOW - 0.05), (4, 4, -FLOOR_BELOW), "floor", T),
           box("wall-x", (WALLS["x"], -4, -FLOOR_BELOW), (WALLS["x"] + 0.05, 4, 2), "wall", T),
           box("wall-y", (-4, WALLS["y"], -FLOOR_BELOW), (4, WALLS["y"] + 0.05, 2), "wall", T)]
    S = ruler.reference_shapes(references, name, calib, placed)
    for _, s in S.things():             # where they were measured, not stacked anew: that lifted the upper ones by up to 14 mm
        c = s.V.mean(0)
        To = np.eye(4)
        To[:3, 3] = c
        m = Material(s.name, (0.5, 0.5, 0.5), ir=IR.get(s.name, 0.6))
        out.append(scene.Body(s.name, "object", [Part(s.V - c, s.F, None, m)], To, info={"rests_on": s.rests_on.name if s.rests_on else "table"}))
    return out


def layers(name, references, calib, real, placed=None, joints=None):
    """{"left": (camera, Layers, rays), "right": ...} of the scene with the robot as it stood in the recording ``real``:
    the readings in its joints.txt, or in the file ``joints``, corrected by the calibration's offsets."""
    from scan_sets import timeline
    from scan_sets.rays import World

    cams = {s: ruler.read_camera(calib, real, s) for s in ("left", "right")}
    joints = joints or os.path.join(real, "joints.txt")
    robot = scene.robot_bodies(rig_mod.load_rig()) if os.path.exists(joints) else []
    for b in robot:
        for p in b.parts:
            p.material.ir = IR.get("robot", 0.5)
    w = World(bodies(name, references, calib, placed) + robot)
    wrong = calib.get("joint_offsets_deg", {})
    link_T = scene.link_poses(timeline.read_still(joints) + np.radians([wrong.get(str(m), 0.0) for m in timeline.MOTORS])) if robot else None
    out = {}
    for s, c in cams.items():
        r = c.rays()
        out[s] = (c, w.cast(c, c.T_parent_cam, link_T, r), r)
    return out, w


def beside(L, camera, rays, real, side):
    """The view with what the recording ``real`` shows more than 30 mm in front of everything known: poles, cables, panels.
    Only for the camera that saw it, and only where 3 by 3 pixels or more hang together: thinner strips are edges of known things."""
    import dataclasses

    import cv2

    from scan_sets import femto

    d = ruler.read_pictures(os.path.join(real, side, "depth"), 30).astype(np.float32)
    ir = ruler.read_pictures(os.path.join(real, side, "ir"), 30)
    if ir is None:
        raise ValueError(f"{real}: no infrared pictures, so how bright its things are is not known")
    seen = (d > 0).mean(0) > 0.5
    z = np.where(seen, np.nanmedian(np.where(d > 0, d, np.nan), 0), 0) / 1000
    near = seen & ((L.z <= 0) | (z < L.z - 0.03)) & (z < 2.5)
    k, lab = cv2.connectedComponents(near.astype(np.uint8), connectivity=8)
    core = cv2.morphologyEx(near.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0
    near = np.isin(lab, np.flatnonzero(np.bincount(lab[core], minlength=k) >= 25)) & near
    pick = lambda a, new: np.where(near.reshape(near.shape + (1,) * (a.ndim - 2)), new, a).astype(a.dtype)
    L = dataclasses.replace(L, z=pick(L.z, z), cos=pick(L.cos, 1), body=pick(L.body, -1), part=pick(L.part, 0),
                            ir=pick(L.ir, 1), normal=np.where(near[..., None], 0, L.normal))
    return dataclasses.replace(L, ir=pick(L.ir, np.clip(np.median(ir, 0) / np.maximum(femto.light(L, camera, rays), 1), 0.02, 20)))


def own(world):
    """The known things' materials, as ``femto.things`` draws them for others."""
    n = max(len(b.parts) for b in world.bodies) + 1
    far = np.zeros((len(world.bodies) + 1, n, 2), np.float32)
    for i, b in enumerate(world.bodies):
        far[i] = FAR.get(b.name, 0.0)
    return {"gain": np.ones_like(far[..., 0]), "far": far}


def write(out, views, world, frames=100, seed=1, exact=False):
    """The recording's files, as far as the ruler reads them."""
    import cv2

    from scan_sets import sensors

    mats = own(world)
    for side, (c, L, r) in views.items():
        for d in ("depth", "ir"):
            os.makedirs(os.path.join(out, side, d))
        a = (L, c, seed)
        for k in range(frames):
            todo = {"depth": sensors.perfect_depth(L, c) if exact else sensors.femto_depth(*a, k, r, mats)}
            if k % 5 == 0:
                todo["ir"] = sensors.femto_ir(*a, k, r, mats)
            for d, picture in todo.items():
                cv2.imwrite(os.path.join(out, side, d, f"{k:06d}.png"), picture)
        lens = {"width": c.size[0], "height": c.size[1], "fps": 5, "intrinsic": {"fx": c.K[0, 0], "fy": c.K[1, 1], "cx": c.K[0, 2], "cy": c.K[1, 2]},
                "distortion": dict(zip(("k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6"), map(float, c.dist)))}
        with open(os.path.join(out, side, "calibration.json"), "w", encoding="utf-8") as f:
            json.dump({"serial": f"sim-{side}", "simulated": True, "streams": {"depth": lens, "ir": lens}}, f, indent=1)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("scene", choices=sorted(SCENES))
    p.add_argument("--references", default=os.environ.get("KNOWN_THINGS"))
    p.add_argument("--calib", required=True)
    p.add_argument("--placed", help="the calibration the references' places were measured with, when another")
    p.add_argument("--real", required=True, help="the real recording: its lenses and the arm's joints")
    p.add_argument("--joints", help="a joints.txt from elsewhere, for a recording without one")
    p.add_argument("--out", required=True)
    p.add_argument("--frames", type=int, default=100)
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--exact", action="store_true")
    p.add_argument("--beside", action="store_true", help="with what the real recording shows in front of the known things")
    a = p.parse_args()
    if not a.references:
        p.error("--references or $KNOWN_THINGS")
    with open(a.calib, encoding="utf-8") as f:
        calib = json.load(f)
    views, world = layers(a.scene, a.references, calib, a.real, a.placed, a.joints)
    if a.beside:
        views = {s: (c, beside(L, c, r, a.real, s), r) for s, (c, L, r) in views.items()}
    write(a.out, views, world, a.frames, a.seed, a.exact)


if __name__ == "__main__":
    main()
