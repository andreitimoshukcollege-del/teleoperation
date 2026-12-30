#!/usr/bin/env python3
"""The second table's own scan file: the scan as it would be if every thing stood where it truly stands, with other weights and friction.

    second_table_scan.py <scan.tscan> --set <folder of the simulated table> --out table.tscan --json table.json [--seed N] [--same] [--calib FILE]

The scan was built from the simulated table's pictures, and its things stand a few millimetres and degrees beside the true ones. Here every part
that is a body of the simulated table is put at that body's true place (x, y and the turn about the vertical; the height stays the scan's,
because the physics stands on the scan's table), and a part that is no body of it is left out: it isn't there. Mass and friction of every thing,
and the table's friction, are multiplied by a factor between a half and two, even in the logarithm, from the seed; --same leaves them as they
are. The names stay. A body the scan missed is not in the file; the pictures show it, standing still.
The shapes stay the scan's: its errors of shape are not in how the things slide here.

table.json says all of it: the seed, per part the body, the shift and the factors, or "absent".
Which part is which body is found by teleop_recon.truthcheck; runs in the scan's own Python.
"""
import argparse
import copy
import hashlib
import json
import math
import os
import random
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
LIMIT = 2.0                                     # the largest factor; the smallest is its inverse
BEYOND_MM, BEYOND_DEG = 60.0, 45.0              # a part further than this from its body: said aloud, the match may be wrong


class NoSecondTable(ValueError):
    """What cannot be made, and why."""


def factor(seed, what):
    """2^-1 to 2^1, even in the logarithm. Each has a stream of its own, so that one more thing changes no other's."""
    return LIMIT ** random.Random(f"second table {seed} {what}").uniform(-1, 1)


def flat(T):
    """T (4, 4) as a turn about z and a shift in x and y; also the height and the lean that were left out (m, degrees)."""
    a = math.atan2(T[1, 0], T[0, 0])
    F = np.eye(4)
    F[:2, :2] = [[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]]
    F[:2, 3] = T[:2, 3]
    return F, float(np.degrees(np.arccos(np.clip(T[2, 2], -1, 1))))


def about(T, at):
    """The same turn as ``flat``, with the shift it makes at the point ``at``: a lean about a far origin is no shift there."""
    F, lean = flat(T)
    goes = T[:3, :3] @ at + T[:3, 3]
    F[:2, 3] = goes[:2] - F[:2, :2] @ at[:2]
    return F, float(goes[2] - at[2]), lean


def middle(positions):
    p = np.asarray(positions, float).reshape(-1, 3)
    return (p.min(0) + p.max(0)) / 2


def shifted_block(block, S, old, new):
    """A part's physics block after the part went by S; its numbers count from the middle of the part's bounding box, before and after."""
    R, t = S[:3, :3], S[:3, 3]
    b = copy.deepcopy(block)

    def point(p):
        return [round(float(v), 7) for v in R @ (np.asarray(p, float) + old) + t - new]

    def way(p):
        return [round(float(v), 9) for v in R @ np.asarray(p, float)]
    if "com" in b:
        b["com"] = point(b["com"])
    if "start" in b:
        b["start"] = way(b["start"])
    for p in b.get("pieces", []):
        if "box" in p:
            p["box"]["center"], p["box"]["axes"] = point(p["box"]["center"]), [way(a) for a in p["box"]["axes"]]
        if "hull" in p:
            p["hull"] = [point(q) for q in p["hull"]]
    return b


def make(scan, places, seed, same):
    """(Scan, table): scan: a DecodedScan; places: {part: (body, S in the base frame)} of the things that are really there."""
    from teleop_recon import scan_file

    man = copy.deepcopy(scan.manifest)
    meta, physics = man.get("part_meta") or {}, man.get("physics")
    if not physics:
        raise NoSecondTable("the scan has no physics blocks")
    of = (lambda what: 1.0) if same else (lambda what: factor(seed, what))
    usual = physics["friction"]
    table = dict(format="teleop-second-table", version=1, seed=seed, same=bool(same), table=dict(friction_factor=of("table friction")), parts={}, notes=[])
    parts = []
    for p in scan.parts:
        m = meta.get(p.name) or {}
        block = m.get("physics")
        if m.get("kind") != "object":
            parts.append(p)
            continue
        if p.name not in places:
            table["parts"][p.name] = "absent"
            meta.pop(p.name)
            continue
        body, T = places[p.name]
        old = middle(p.positions)
        S, up, lean = about(np.asarray(T, float), old)
        X = np.asarray(p.positions, float).reshape(-1, 3) @ S[:3, :3].T + S[:3, 3]
        q = copy.copy(p)
        q.positions, q.normals = X, np.asarray(p.normals, float).reshape(-1, 3) @ S[:3, :3].T
        parts.append(q)
        new = middle(X.astype(np.float32))
        mass, friction = of(f"mass {p.name}"), of(f"friction {p.name}")
        goes = S[:3, :3] @ old + S[:3, 3] - old
        table["parts"][p.name] = dict(body=body, mass_factor=mass, friction_factor=friction,
                                      shift_mm=[round(1000 * float(v), 3) for v in goes[:2]], turn_deg=round(math.degrees(math.atan2(S[1, 0], S[0, 0])), 3),
                                      left_out=dict(up_mm=round(1000 * up, 3), lean_deg=round(lean, 3)), T_true_scan=S.round(9).tolist())
        if block:
            b = shifted_block(block, S, old, new)
            if b.get("mass_kg"):
                b["mass_kg"] = float(b["mass_kg"]) * mass
                table["parts"][p.name]["mass_kg"] = b["mass_kg"]
            own = b.get("friction") or usual
            b["friction"] = {k: float(own[k]) * friction for k in ("static", "dynamic") if k in own}
            table["parts"][p.name]["friction"] = b["friction"]
            m["physics"] = b
    for k in ("static", "dynamic"):
        usual[k] = float(usual[k]) * table["table"]["friction_factor"]
    table["table"]["friction"] = {k: usual[k] for k in ("static", "dynamic")}
    gone = {n for n, v in table["parts"].items() if v == "absent"}
    for n, m in meta.items():
        on = (m.get("physics") or {}).get("stands_on")
        lost = sorted(gone & set([on] if isinstance(on, str) else on or []))
        if lost:
            table["notes"].append(f"{n} stood on {', '.join(lost)}, which is not there: it falls")
            m["physics"].pop("stands_on")
    man["part_meta"] = meta
    ids = [p.name for p in parts]
    for n, v in table["parts"].items():
        if v != "absent":
            v["id"] = ids.index(n) + 1
            v["T_ref"] = [round(float(x), 7) for x in middle(np.asarray(parts[v["id"] - 1].positions, np.float32))]
    table["arm"] = dict(stiffness_factor=1.0, speed_scale_factor=1.0,
                        why="the bridge's own fitted values: scan_host.sh hands no --stiffness and no --speed-scale on, so the second arm answers like the first")
    for k in ("format", "version", "parts"):
        man.pop(k, None)
    return scan_file.Scan(scan.scan_id, scan.built_utc_ms, scan.captured_utc_ms, scan.joints, parts, environment=scan.environment, frame=scan.frame, manifest=man), table


def places_of(path, folder, calib=None):
    """({part: (body, T in the base frame, m)}, [bodies the scan missed], notes): by the check of a scan against its table's truth."""
    from teleop_recon import calib_io, truthcheck as tc
    from teleop_recon.geom import inv

    truth_folder = next((f for f in (os.path.join(folder, "truth"), folder) if os.path.exists(os.path.join(f, "truth.json"))), None)
    if truth_folder is None:
        raise NoSecondTable(f"no truth.json in {folder} or {folder}/truth: not a simulated table")
    calib = calib or next((f for f in (os.path.join(os.path.dirname(os.path.abspath(path)), "calib.json"), os.path.join(folder, "calib.json")) if os.path.exists(f)), None)
    if calib is None:
        raise NoSecondTable("no calib.json beside the scan or in the set: name the calibration the scan was built with (--calib)")
    rig = calib_io.load_rig(calib, urdf=None, allow_failed=True)
    truth = tc.Truth(truth_folder, rig)
    parts, man = tc.load_parts(path, truth.L)
    M, moves = tc.camera_move(rig, man, truth)
    res, (pieces, _) = tc.score(truth, parts, M, moves)
    by, L, out, missed, notes = {p.name: p for p in pieces}, truth.L, {}, [], []
    for o, r in zip(truth.objects, res["objects"]):
        if r["part"] is None:
            missed.append(o.name)
            continue
        if r["part"] in out:
            notes.append(f"{o.name} is in the same part as {out[r['part']][0]} ({r['part']}): drawn standing still")
            missed.append(o.name)
            continue
        D, _, turned = tc.own_move(by[r["part"]], o)
        # a round body looks the same after any turn, a square one after a quarter: of its equal places the least turned one
        D = tc.turn(turned - math.degrees(math.atan2(D[1, 0], D[0, 0])), np.r_[o.P[:, :2].mean(0), 0]) @ D
        T = inv(L) @ D @ M @ L
        T[:3, 3] /= 1000
        out[r["part"]] = (o.name, T)
        w = r.get("own_move") or {}
        if w.get("sideways_mm", 0) > BEYOND_MM or abs(w.get("yaw_deg", 0)) > BEYOND_DEG:
            notes.append(f"{r['part']} is {w['sideways_mm']:.0f} mm and {w['yaw_deg']:.0f} deg from {o.name}: is it that body at all?")
    return out, missed, notes


def sha(path):
    with open(path, "rb") as f:
        return hashlib.sha256(f.read()).hexdigest()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scan"), ap.add_argument("--set", required=True), ap.add_argument("--out", required=True), ap.add_argument("--json", required=True)
    ap.add_argument("--seed", type=int, default=1), ap.add_argument("--same", action="store_true"), ap.add_argument("--calib")
    a = ap.parse_args(argv)
    sys.path.insert(0, os.path.join(HERE, "..", "recon"))
    from teleop_recon import scan_file

    try:
        places, missed, notes = places_of(a.scan, a.set, a.calib)
        if not places:
            raise NoSecondTable("no part of the scan is a body of that set: is it the set the scan was built from?")
        scan, table = make(scan_file.load(a.scan), places, a.seed, a.same)
    except (NoSecondTable, OSError, KeyError) as e:
        print(f"second table: {type(e).__name__}: {e}", file=sys.stderr)
        return 2
    scan_file.save(a.out, scan)
    table.update(missed=missed, notes=table["notes"] + notes, scan_sha256=sha(a.scan), table_sha256=sha(a.out))
    with open(a.json, "w", encoding="utf-8") as f:
        json.dump(table, f, indent=1)
    there = {n: v for n, v in table["parts"].items() if v != "absent"}
    print(f"{len(there)} things at their true places; absent (the scan made them up): {', '.join(n for n in table['parts'] if n not in there) or 'none'}; "
          f"missed by the scan, standing still in the pictures: {', '.join(missed) or 'none'}")
    for n, v in there.items():
        print(f"  {n:<20} is {v['body']:<14} {math.hypot(*v['shift_mm']):5.1f} mm {v['turn_deg']:6.1f} deg  mass x{v['mass_factor']:.2f}  friction x{v['friction_factor']:.2f}")
    for n in table["notes"]:
        print("  note: " + n)
    return 0


if __name__ == "__main__":
    sys.exit(main())
