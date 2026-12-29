#!/usr/bin/env python3
"""Make simulated recordings of the table scan from scene descriptions (package ``scan_sets``).

    scan_set.py make <description.json> [...] --out '$SETS' [--perfect] [--name other-name] [--procs 8] [--no-arm-depth]
                     [--generator $(git rev-parse --short HEAD)] [--as-measured] [--part 1/3]
    scan_set.py gaps <description.json>            can it stand like this, how near the arm comes to each object, how low where

    scan_set.py move practice-65 [...] --count 2 --seed 2912     the same tables after things were moved (``scan_sets/moves.py``)

``make`` writes <out>/<set>/<scene>/ (rec/, takes/, calib.json, truth/, look/) and refuses a scene that is there already,
one in which something sinks into something, floats or would fall (--as-measured, for a copy of a real table: only says so),
and one in which the arm comes within 10 mm of an object. --perfect: no errors told, no sensor errors (to check the geometry).
Runs in the scan's own Python (Open3D, OpenCV); no Isaac. The last line is ``RESULT {...}``.
"""
import argparse
import hashlib
import json
import multiprocessing as mp
import os
import sys
import time

for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")          # the processes share the cores between them
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import numpy as np  # noqa: E402

from scan_sets import arm_dcw, colour, compose, errors as errors_mod, evening, femto, mixed, moves, rig as rig_mod, scene, sensors, timeline, truth, writer  # noqa: E402

SEEDS = {"still": 100000, "sweep2": 200000, "sweep3": 300000}       # added to a picture's number: no two recordings share their noise
IR_EVERY = 5                                # femto_record keeps every 5th infrared picture
J = {}                                      # the scene in hand, handed to the worker processes by fork


def _world():
    if "world" not in J:
        import cv2

        cv2.setNumThreads(1)
        from scan_sets.rays import World

        J["world"], J["rays"] = World(J["bodies"] + J["robot"]), {}
    return J["world"]


def _rays(name):
    if name not in J["rays"]:
        J["rays"][name] = J["rig"][name].rays()
    return J["rays"][name]


def _cast(key, k, last={}):
    """Layers of one picture; pictures of a fixed camera with the arm at rest are cast once."""
    s, w = J["stream"][key], _world()
    cam, q = J["rig"][s.camera], s.q[k]
    at = (key, q.tobytes())
    if last.get("at") != at:
        lamp = J["light"]["lamp"] if s.camera.endswith("color") else None
        last["at"], last["layers"] = at, w.cast(cam, rig_mod.camera_poses(cam, q)[0], scene.link_poses(q), _rays(s.camera), lamp)
    return cam, last["layers"]


def _fine(key, k, last={}):
    """The looks into the pixels of a colour picture that have an edge (``rays.World.fine``), kept as in ``_cast``."""
    cam, L = _cast(key, k)
    if last.get("of") is not L:
        q = J["stream"][key].q[k]
        last["fine"], last["of"] = _world().fine(cam, rig_mod.camera_poses(cam, q)[0], L, scene.link_poses(q), _rays(cam.name), J["light"]["lamp"]), L
    return last["fine"]


def _frame(key, k):
    """What a depth picture's noise is drawn by; a later recording of the same table has its own."""
    k += SEEDS.get(key[0], 0)
    return f"{J['again']}{k}" if J["again"] else k


def _picture(key, k):
    cam, L = _cast(key, k)
    seed, name = J["seed"], f"{J['again']}{key[0]} {cam.name}"
    r = sensors.frame_rng(seed, name, k)
    if cam.name.endswith("color"):
        s = J["stream"][key]
        i, j = max(k - 1, 0), min(k + 1, len(s.t) - 1)
        moves = None
        if cam.name == "arm_color" and s.t[j] > s.t[i] and not J["perfect"]:
            moves = (L.z, _rays(cam.name), cam.K, *(rig_mod.camera_poses(cam, s.q[x])[0] for x in (i, j)), s.t[j] - s.t[i])
        before = [sensors.frame_rng(seed, name, b) for b in range(k - 1, max(k - 3, -1), -1)]
        at, near, D = _fine(key, k)
        toward = gloss = None
        fine = (at, near)
        if J["light"].get("sheen"):
            to = lambda d: -d / np.maximum(np.linalg.norm(d, axis=-1, keepdims=True), 1e-9)
            toward = to(np.nan_to_num(_rays(cam.name)) @ rig_mod.camera_poses(cam, s.q[k])[0][:3, :3].T)
            if "arm_own" not in J:
                J["arm_own"] = arm_dcw.things(_world())
            own = J["arm_own"]["gloss"]
            gloss, fine = own[L.body, L.part], (at, near, to(D), own[near.body, near.part])
        return sensors.colour(L, cam, r, J["light"], J["perfect"], before, seed, name, float(s.t[k] - s.t[0]), moves, toward, gloss, fine)
    if J["perfect"]:
        return sensors.perfect_depth(L, cam)
    if cam.name == "arm_depth":
        if "arm_own" not in J:
            J["arm_own"] = arm_dcw.things(_world())
        T = rig_mod.camera_poses(cam, J["stream"][key].q[k])[0]
        return sensors.arm_depth(L, cam, T, seed, _frame(key, k), J["arm_own"])
    if "own" not in J:
        J["own"] = femto.things(_world(), seed)
    a = (L, cam, seed, _frame(key, k), _rays(cam.name), J["own"])
    if k % IR_EVERY == 0 and "writer" in J:
        J["writer"].put_ir(*key, k, sensors.femto_ir(*a))
    return sensors.femto_depth(*a)


def _job(job):
    kind, *a = job
    if kind == "pictures":
        key, ks = a
        for k in ks:
            J["writer"].put(*key, k, _picture(key, k))
        return None
    if kind == "gaps":
        return truth.arm_gaps(J["bodies"], J["robot"], a[0])
    if kind == "points":
        b = next(b for b in J["bodies"] if b.name == a[0])
        return truth.surface_points(b, J["seed"])
    if kind == "sees":
        name, Q, P, N = a
        cam = J["rig"][name]
        _world()
        return truth.sees(J["world"], cam, [(T, scene.link_poses(q)) for T, q in zip(rig_mod.camera_poses(cam, Q), Q)], P, N, _rays(name))
    if kind == "touch":
        return truth.touching([b for b in J["bodies"] if b.kind == "object"], a[0])
    if kind == "before":
        q = J["stream"]["still", "left_depth"].q[0]
        was, seen = moves.before(J["d"]["again"]["base"], J["robot"], J["rig"], q)
        return {n: b.T for n, b in was.items()}, seen
    if kind == "look":
        return _look(*a)
    raise ValueError(kind)


def _look(path, colour_key, depth_key):
    """One small picture: a camera's colour above its depth, in the middle of a recording."""
    import cv2

    rows = []
    for key in (colour_key, depth_key):
        if key in J["stream"]:
            im = _picture(key, len(J["stream"][key].t) // 2)
            if im.ndim == 2:
                v = np.clip((im - 150.0) / 1500, 0, 1)
                im = np.where(im[..., None] > 0, cv2.applyColorMap((255 * (1 - v)).astype(np.uint8), cv2.COLORMAP_TURBO)[..., ::-1], 0).astype(np.uint8)
            rows.append(cv2.resize(im, (480, round(480 * im.shape[0] / im.shape[1])), interpolation=cv2.INTER_AREA))
    cv2.imwrite(path, np.vstack(rows)[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, 88])


def _setup(a, path):
    d = scene.load(path)
    if a.name:
        d["scene"] = a.name
    if a.perfect:
        d["errors"] = "none"
    seed = int(d["seed"])
    evening.put({} if a.perfect else evening.of(d))
    E = errors_mod.draw(d.get("errors", "1220"), seed)
    c = d.get("cameras", {})
    rig = rig_mod.load_rig(c.get("places", "1220"), d.get("femto_mode", "nfov_unbinned"), c.get("move_mm", 0.0), c.get("turn_deg", 0.0), seed)
    rig = E.true_rig(rig)
    again = f"{d['scene']} " if "again" in d else ""
    whole = timeline.real_timeline(E, seed, d.get("sweep", "real-20261220"), arm_depth=not a.no_arm_depth, thin=a.thin, again=again)
    streams = {k: s for k, s in whole.items() if k[0] == "still"} if again else whole
    J.clear()
    J.update(d=d, seed=seed, errors=E, rig=rig, stream=streams, whole=whole, again=again, bodies=scene.build(d, seed), robot=scene.robot_bodies(rig, d.get("robot", {}).get("asset")), perfect=a.perfect,
             light={"lamp": [0.9, 0.9, 1.6], **d.get("light", {})})
    return d


def _all_q(step=0.1):
    """The arm's true joints about every ``step`` s of all recordings."""
    out = []
    for key, s in J["stream"].items():
        o = np.argsort(s.t)
        t, q = s.t[o], s.q[o]
        if key[1] in ("left_depth", "arm_color"):
            out.append(q[np.unique(np.searchsorted(t, np.arange(t[0], t[-1], step)))])
    q = np.vstack(out)
    return q[np.unique(np.round(q, 3), axis=0, return_index=True)[1]]


def _gaps(pool, n):
    near = {}
    for g in pool.map(_job, [("gaps", q) for q in np.array_split(_all_q(), 4 * n)], 1):
        for k, v in g.items():
            near[k] = min(near.get(k, v), v, key=lambda x: x[0])
    return near


def _model(name):
    """A sensor's file of numbers with its hash, for truth.json."""
    with open(os.path.join(os.path.dirname(os.path.abspath(sensors.__file__)), name), "rb") as f:
        return f"scan_sets/{name}@{hashlib.sha256(f.read()).hexdigest()}"


def make(a, path):
    t0 = time.time()
    d = _setup(a, path)
    folder = os.path.join(os.path.expandvars(a.out), d["set"], d["scene"])
    part, parts = (int(x) for x in a.part.split("/"))
    if os.path.exists(os.path.join(folder, "calib.json")) or os.path.exists(folder) != (part > 1):
        raise SystemExit(f"{folder} is there already: a scene is never changed in place" if part == 1 else f"{folder}: no part {part} can follow what is there")
    if faults := compose.check(J["bodies"]):
        print(("as measured: " if a.as_measured else "this cannot stand like this: ") + "; ".join(faults), flush=True)
        if not a.as_measured:
            raise SystemExit(1)
    os.makedirs(os.path.join(folder, "look"), exist_ok=part > 1)
    J["writer"] = writer.Writer(folder, J["rig"], J["whole"], J["errors"], d.get("femto_mode", "nfov_unbinned"), d.get("sweep", "real-20261220"),
                                only=["still"] if J["again"] else None)
    names = [b.name for b in J["bodies"] if b.kind == "object"]
    wires = {b.name: truth.cable_points(b) for b in J["bodies"] if b.info.get("kind") == "cable"}
    with mp.get_context("fork").Pool(a.procs) as pool:
        gaps = _gaps(pool, a.procs)
        bad = {k: v for k, v in gaps.items() if v[0] < truth.MIN_GAP_M}
        if bad:
            print("as measured: " * a.as_measured + "the arm would come too near: " + "; ".join(f"{k} {1e3 * g:.0f} mm at joints {q} deg" for k, (g, q) in bad.items())
                  + f" ({1e3 * truth.MIN_GAP_M:.0f} mm wanted): move, turn or shrink it", flush=True)
            if not a.as_measured:
                raise SystemExit(1)
        t1 = time.time()
        jobs = [("pictures", key, list(ks)) for key, s in J["stream"].items() for ks in np.array_split(np.arange(len(s.t)), max(1, len(s.t) // 12))]
        jobs.sort(key=lambda j: (j[1][0] != "still", j[1]))
        for _ in pool.imap_unordered(_job, jobs[part - 1::parts], 1):
            pass
        if part < parts:
            return {"scene": f"{d['set']}/{d['scene']}", "part": a.part, "seconds": round(time.time() - t0, 1)}
        t2 = time.time()
        points = dict(zip(names, pool.map(_job, [("points", n) for n in names], 1)))
        asked = {**points, **wires}
        seen = {}
        if asked:
            P, N = (np.vstack([v[i] for v in asked.values()]) for i in (0, 1))
            jobs = []
            for unit, cam, many in (("left", "left_depth", 48), ("right", "right_depth", 48), ("arm", "arm_color" if a.no_arm_depth else "arm_depth", 160)):
                if not any(key[1] == cam for key in J["stream"]):
                    continue                    # a still alone has no picture of the arm's
                Q = np.vstack([s.q[np.unique(np.linspace(0, len(s.q) - 1, many if key[0] != "still" else 1).astype(int))]
                               for key, s in J["stream"].items() if key[1] == cam])[::max(1, sum(key[1] == cam and key[0] != "still" for key in J["stream"]))]
                jobs += [(unit, ("sees", cam, q, P, N)) for q in np.array_split(Q, 4 if unit != "arm" else 8)]
            bits = np.zeros(len(P), np.uint8)
            for (unit, _), s in zip(jobs, pool.map(_job, [j for _, j in jobs], 1)):
                bits |= s.astype(np.uint8) * truth.BIT[unit]
            seen = dict(zip(asked, np.split(bits, np.cumsum([len(v[0]) for v in asked.values()])[:-1])))
            seen.update({n: np.bitwise_or.reduce(seen[n].reshape(-1, 8), axis=1) for n in wires})
        touch = pool.apply(_job, (("touch", {n: points[n][0] for n in names}),))
        was = pool.apply(_job, (("before",),)) if J["again"] else None
        arm_c = next((k for k in J["stream"] if k[1] == "arm_color"), None)
        pool.map(_job, [("look", os.path.join(folder, "look", f"{n}.jpg"), c, z) for n, c, z in
                        [(f"{r}-{s}", (r, f"{s}_color"), (r, f"{s}_depth")) for r in ("still", "sweep") if (r, "left_color") in J["stream"] for s in ("left", "right")]
                        + ([("sweep-arm", arm_c, ("sweep", "arm_depth"))] if arm_c else [])], 1)
    J["writer"].close()
    models = dict.fromkeys(("femto", "wrist", "colour"), "exact") if a.perfect else {"femto": _model("femto.json"), "wrist": _model("arm-dcw.json"),
                                                                                     **{f"colour_{k}": _model(v) for k, v in colour.FILES.items()}}
    T = truth.write(os.path.join(folder, "truth"), d, J["bodies"], J["rig"], J["errors"], points, seen, touch, models, gaps, a.generator)
    if was:
        old = {b.name: b for b in scene.build(d["again"]["base"], pictures=False) if b.kind == "object"}
        moves.write(os.path.join(folder, "truth"), d["again"], {b.name: b for b in J["bodies"] if b.kind == "object"}, old, was[1], {o["name"]: o["seen"] for o in T["objects"]})
    size = sum(os.path.getsize(os.path.join(p, f)) for p, _, fs in os.walk(folder) for f in fs)
    return {"scene": f"{d['set']}/{d['scene']}", "seconds": round(time.time() - t0, 1), "gaps_s": round(t1 - t0, 1), "pictures_s": round(t2 - t1, 1),
            "pictures": sum(len(s.t) for s in J["stream"].values()), "MB": round(size / 1e6, 1),
            "objects": {o["name"]: {"size_mm": o["size_mm"], "seen": o["seen"], "fair": o["fair"], "arm_gap_mm": o["arm_gap_mm"]} for o in T["objects"]}}


def _parked(d):
    """The true cameras, the robot and the joints of a table's still (for ``moves.draw``)."""
    E = errors_mod.draw(d.get("errors", "1220"), int(d["seed"]))
    c = d.get("cameras", {})
    rig = E.true_rig(rig_mod.load_rig(c.get("places", "1220"), d.get("femto_mode", "nfov_unbinned"), c.get("move_mm", 0.0), c.get("turn_deg", 0.0), int(d["seed"])))
    streams = timeline.real_timeline(E, int(d["seed"]), d.get("sweep", "real-20261220"), arm_depth=False)
    return rig, scene.robot_bodies(rig, d.get("robot", {}).get("asset")), streams["still", "left_depth"].q[0]


def gaps(a, path):
    _setup(a, path)
    print("stands" if not (faults := compose.check(J["bodies"])) else "CANNOT STAND: " + "; ".join(faults))
    with mp.get_context("fork").Pool(a.procs) as pool:
        near = _gaps(pool, a.procs)
    low = {}
    pts = {b.link: b.points()[::7] for b in J["robot"] if b.link != "base_link"}
    for q in _all_q(0.3):
        T = scene.link_poses(q)
        P = np.vstack([p @ T[n][:3, :3].T + T[n][:3, 3] for n, p in pts.items()])
        for x, y, z in P[(P[:, 2] < 0.05)]:
            c = (round(x, 1), round(y, 1))
            low[c] = min(low.get(c, 9.0), z)
    xs, ys = np.arange(-2, 6) / 10, np.arange(-5, 6) / 10
    print("lowest arm over the table (mm), x across", *[f"{x:5.1f}" for x in xs])
    for y in ys[::-1]:
        print(f"y {y:5.1f}", " " * 32, *[f"{1e3 * (low[c] - scene.TABLE_Z):5.0f}" if (c := (round(x, 1), round(y, 1))) in low else "    ." for x in xs])
    return {k: [round(1e3 * v[0], 1) if np.isfinite(v[0]) else None, v[1]] for k, v in near.items()}


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("command", choices=("make", "gaps", "mix", "move"))
    p.add_argument("scenes", nargs="+")
    p.add_argument("--out", default=os.environ.get("SETS", "."))
    p.add_argument("--name", default="")
    p.add_argument("--perfect", action="store_true")
    p.add_argument("--no-arm-depth", action="store_true")
    p.add_argument("--procs", type=int, default=8)
    p.add_argument("--thin", type=int, default=1)
    p.add_argument("--part", default="1/1", help="2/3: the second third of the pictures, for a recording too long for one run; the last part writes the rest")
    p.add_argument("--as-measured", action="store_true", help="a copy of a real table: say what sinks or floats by a millimetre, and make it")
    p.add_argument("--count", type=int, default=6, help="mix: how many tables, from the one named on; move: how many recordings of each")
    p.add_argument("--seed", type=int, default=0, help="mix: the group's seed; each table's own stands in its description")
    p.add_argument("--evenings", action="store_true", help="mix: every table an evening of its own (evening.json), rich in print, plain or between, some with cables")
    p.add_argument("--flush", action="store_true", help="mix, twelve tables, with --evenings: nearly flush stacks of three, flush pairs and flat letters on some")
    p.add_argument("--into", default="", help="mix, move: the folder for the descriptions, instead of scan_sets/scenes")
    p.add_argument("--generator", default="", help="the code's git hash, for truth.json, where there is no git")
    a = p.parse_args()
    here = os.path.join(os.path.dirname(os.path.abspath(__file__)), "scan_sets", "scenes")
    if a.command == "mix":
        if a.flush and not a.evenings:
            p.error("--flush goes with --evenings")
        for d in mixed.tables(a.scenes[0], a.count, a.seed, a.evenings, a.flush):
            with open(os.path.join(a.into or here, d["scene"] + ".json"), "x", encoding="utf-8") as f:
                f.write(scene.as_text(d))
            print(d["scene"], d["femto_mode"], d["errors"], json.dumps(d["cameras"]), len(d["objects"]), "things")
        return
    paths = [s if os.path.exists(s) else os.path.join(here, s if s.endswith(".json") else s + ".json") for s in map(os.path.expandvars, a.scenes)]
    if a.command == "move":
        for d in moves.draw([scene.load(path) for path in paths], a.count, a.seed, _parked):
            with open(os.path.join(a.into or here, d["scene"] + ".json"), "x", encoding="utf-8") as f:
                f.write(moves.as_text(d))
            print(d["scene"], ", ".join(c["what"] for c in d["changes"]), flush=True)
        return
    for path in paths:
        print("RESULT", json.dumps({"make": make, "gaps": gaps}[a.command](a, path)), flush=True)


if __name__ == "__main__":
    main()
