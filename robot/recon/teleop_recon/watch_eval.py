"""Scene watch, the headless evaluation (docs/recon-scan-watch.md "Evaluation", docs/metrics.md section 11).

python -m teleop_recon watch eval --out DIR [--case ...]

Cases, each replayed through the detector (and the policy, for its events) as fast as it goes:

- negative: real recordings in which nothing in the workspace changed. Every changed or new-place event is a false
  positive; the figure is events per hour of watched time (after the live reference exists).
- offer: an offered scan of another scene (or another camera placement) against real frames. The startup check (D4)
  must say changed or new place; the figure is the time from the first frame to that answer.
- twin: Isaac twin takes (scan-free: live watch only, the take's own camera records as calibration). A knock is an
  object that moved more than knock_m or turned more than knock_deg from its pose when the live reference was made,
  by robothost.jlog's WO records. A knock is judged when at least judge_s of the take is left after it and the
  gripper spent at least away_s of that farther than away_m from where it was at the knock (decided before the
  verdicts are looked at). Detection delay = first changed verdict at or after the knock (less a second, the WO
  records' period) minus the knock; a miss is a judged knock with no detection; detections of unjudged knocks are
  counted apart. A false positive is a change event starting before any object moved more than gray_m / gray_deg.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional

import numpy as np

KNOCK_M, KNOCK_DEG = 0.03, 30.0
GRAY_M, GRAY_DEG = 0.01, 10.0       # moves between these and a knock count neither way
JUDGE_S = 10.0                      # a knock needs this much take left after it to be judged ...
AWAY_M = 0.15                       # ... and the gripper this far from where it was at the knock ...
AWAY_S = 6.0                        # ... for this long of it (no change starts next to the arm: watch_detect)
PEOPLE = "auto"                     # the person segmenter's mode for every replay (--people)
PARKED_X = 10.0                     # WO poses beyond this x are parked objects (the twin keeps them at x ~17 m)


# ------------------------------------------------------------------------------------------------------ helpers
def robot_for_rig(rig):
    """The urdf.Robot a rig's frames are masked with (as build.load: the twin keeps the URDF fingers)."""
    from .urdf import Robot, REPO_URDF, GRIPPER_MODEL
    from . import twin
    w = rig.wrist()
    tw = rig.meta.get("robot") == twin.ROBOT
    return Robot(REPO_URDF, rig.offsets_rad, X_depth=w.T_link_depth if w and not tw else None,
                 T_link_color=w.T_link_color if w else None, color_K=w.color.K if w else None,
                 color_size=(w.color.w, w.color.h) if w else None, gripper_model=None if tw else GRIPPER_MODEL)


def quat_angle_deg(a, b):
    """Angle (degrees) of the rotation between unit quaternions a and b (w, x, y, z)."""
    d = abs(float(np.dot(np.asarray(a, float), np.asarray(b, float))))
    return math.degrees(2.0 * math.acos(min(1.0, d)))


def object_poses(take):
    """{object id: [(t s, (x, y, z, qw, qx, qy, qz))]} from the take's robothost.jlog WO records (sensed time on
    CLOCK_MONOTONIC, the twin frames' clock); parked objects left out."""
    path = os.path.join(take, "robothost.jlog")
    tps, out = 1e9, {}
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            if line.startswith("JSES|"):
                tps = float(line.split("|")[3])
            elif line.startswith("WO|"):
                p = line.rstrip("\n").split("|")
                if len(p) < 5:
                    continue
                t = int(p[2]) / tps                 # WO|t|sensed|revision|...: the sensed time
                for it in p[4].split(";"):
                    v = it.split(":")
                    if len(v) < 8:
                        continue
                    pose = tuple(float(x) for x in v[1:8])
                    if pose[0] > PARKED_X:
                        continue
                    out.setdefault(int(v[0]), []).append((t, pose))
    for v in out.values():
        v.sort(key=lambda r: r[0])
    return out


def moves_since(poses, t_ref):
    """[(t, object id, metres, degrees)] of every WO record after t_ref, against each object's pose at t_ref."""
    out = []
    for oid, ps in poses.items():
        before = [p for t, p in ps if t <= t_ref]
        ref = before[-1] if before else ps[0][1]
        for t, p in ps:
            if t <= t_ref:
                continue
            out.append((t, oid, float(np.linalg.norm(np.subtract(p[:3], ref[:3]))), quat_angle_deg(p[3:], ref[3:])))
    out.sort()
    return out


@dataclass
class Run:
    """One replay through the detector: the verdict at every frame, the times the reference and check were ready."""
    name: str
    verdicts: List[tuple] = field(default_factory=list)     # (t, state, parts, text)
    t_first: Optional[float] = None
    t_ready: Optional[float] = None
    t_last: Optional[float] = None
    t_checked: Optional[float] = None
    scan_changed: Optional[bool] = None
    frames: int = 0
    seconds: float = 0.0
    joints: List[tuple] = field(default_factory=list)      # (t, q (6,)) the newest joint reading at each frame
    starts: Dict[str, tuple] = field(default_factory=dict)  # recording -> (replay time of first frame, its own time)
    policy: dict = field(default_factory=dict)              # policy_summary


def replay(name, recordings, rig, scan=None, takes_root=None, cfg=None, log=print, cameras=None, policy_cfg=None):
    """The recordings through the detector and, beside it, the re-scan policy as `watch replay --sim-auto` runs it
    (RobotHost stand-in with auto re-scan on and the scan offered; re-scans logged, not run)."""
    from .watch_detect import Detector, WatchConfig, PeopleMasker
    from .watch_sources import ReplaySource, Frame
    from .watch_cli import Loop
    from .watch_link import DryRescan
    from .watch_policy import Policy, PolicyConfig
    cfg = cfg or WatchConfig(people=PEOPLE)
    det = Detector(rig, robot_for_rig(rig), scan, cfg, PeopleMasker(cfg.people), log=lambda *a: None,
                   cameras=cameras)
    src = ReplaySource(recordings, rig, takes_root, log=lambda *a: None, cameras=cameras)
    run = Run(name, starts=dict(src.starts))
    sha = "offered" if scan is not None else "live-only"
    rh = lambda now: ({"v": 1, "auto_rescan": True, "offer_sha256": sha, "pipeline_state": "delivered"}, 0.0)
    loop = Loop(det, Policy(policy_cfg or PolicyConfig()), lambda doc: None, rh, DryRescan(lambda *a: None), sha,
                None, lambda *a: None)
    t0 = time.time()
    fed = []
    for it in src:
        loop.feed(it)
        fed.append(it.t)
        if not isinstance(it, Frame):
            continue
        v = loop.verdict
        run.frames += 1
        run.t_first = it.t if run.t_first is None else run.t_first
        run.t_last = it.t
        if run.t_ready is None and v.state != "starting":
            run.t_ready = it.t
        if run.t_checked is None and v.scan_checked and det.views:
            run.t_checked, run.scan_changed = it.t, v.scan_changed
        run.verdicts.append((it.t, v.state, list(v.changed_parts), v.text))
        if it.qs is not None and len(it.qs):
            run.joints.append((it.t, np.asarray(it.qs[-1], float)))
    run.seconds = time.time() - t0
    run.policy = policy_summary(loop, fed)
    return run


def policy_summary(loop, fed=()):
    """What the policy did over a replay: countdowns, their cancels by reason, auto re-scans, and the longest gap
    between watch.json writes while input came (D3: at most heartbeat_s). A replay concatenates recordings, so the
    source itself has holes (minutes between a still and a sweep); live, the loop ticks on its own clock through
    them. A write gap is counted less the longest hole in the input inside it (less the tick period), and the
    longest such hole is reported beside it as max_input_hole_s."""
    writes = [t for t, _ in loop.writes]
    fed = np.sort(np.asarray(fed, float))
    holes = np.diff(fed) if len(fed) > 1 else np.zeros(0)
    gaps = []
    for a, b in zip(writes, writes[1:]):
        lo, hi = np.searchsorted(fed, a), np.searchsorted(fed, b, side="right")
        inside = np.diff(np.concatenate([[a], fed[lo:hi], [b]]))
        hole = float(inside.max()) if len(inside) else 0.0
        gaps.append((b - a) - max(0.0, hole - loop.tick_every_s))
    starts = sum(1 for _, d in loop.writes if "auto_rescan_in_s" in d and d["auto_rescan_in_s"] ==
                 int(math.ceil(loop.policy.cfg.countdown_s)))
    why = {}
    for _, w in loop.policy.cancelled:
        why[w] = why.get(w, 0) + 1
    return dict(writes=len(writes), max_write_gap_s=round(max(gaps), 2) if gaps else None,
                max_input_hole_s=round(float(holes.max()), 2) if len(holes) else None,
                countdowns=starts, cancelled=why, triggers=[[round(t, 2), w] for t, w in loop.triggers])


def events(run, states=("changed", "new_place")):
    """[(t start, t end, state, text)] stretches of verdicts in states, after the reference was ready."""
    out, cur = [], None
    for t, st, parts, text in run.verdicts:
        if run.t_ready is None or t < run.t_ready:
            continue
        if st in states:
            if cur is None:
                cur = [t, t, st, text]
            cur[1] = t
        elif cur is not None:
            out.append(tuple(cur))
            cur = None
    if cur is not None:
        out.append(tuple(cur))
    return out


# ------------------------------------------------------------------------------------------------------ cases
def eval_negative(name, recordings, calib, scan_path=None, takes_root=None, allow_failed=True, log=print):
    from . import calib_io, scan_file
    from .urdf import REPO_URDF
    rig = calib_io.load_rig(calib, REPO_URDF, allow_failed)
    scan = scan_file.load(scan_path) if scan_path else None
    run = replay(name, recordings, rig, scan, takes_root, log=log)
    ev = events(run)
    watched = max((run.t_last or 0) - (run.t_ready or run.t_last or 0), 0.0)
    return dict(case=name, kind="negative", frames=run.frames, watched_s=round(watched, 1),
                false_positives=len(ev), fp_per_hour=round(len(ev) / max(watched, 1e-9) * 3600, 2) if watched else None,
                scan_changed=run.scan_changed, events=[[round(e[0], 1), round(e[1], 1), e[2], e[3]] for e in ev],
                policy=run.policy, compute_s=round(run.seconds, 1))


def eval_offer(name, recordings, calib, scan_path, takes_root=None, allow_failed=True, log=print):
    from . import calib_io, scan_file
    from .urdf import REPO_URDF
    rig = calib_io.load_rig(calib, REPO_URDF, allow_failed)
    run = replay(name, recordings, rig, scan_file.load(scan_path), takes_root, log=log)
    first_np = next((t for t, st, *_ in run.verdicts if st in ("changed", "new_place")), None)
    states = sorted({st for _, st, *_ in run.verdicts})
    return dict(case=name, kind="offer", frames=run.frames, scan_changed=run.scan_changed,
                answer_delay_s=None if run.t_checked is None else round(run.t_checked - run.t_first, 1),
                first_event_delay_s=None if first_np is None else round(first_np - run.t_first, 1),
                last_verdict=run.verdicts[-1][1:] if run.verdicts else None, states=states,
                detected=bool(run.scan_changed), policy=run.policy, compute_s=round(run.seconds, 1))


def arm_away_s(robot, joints, t0, t1):
    """Seconds in [t0, t1] the gripper spent farther than AWAY_M from where it was at t0, the knock: the arm was at
    the object then, and an object's pose (its body's origin) says little about where its surface is."""
    grip = lambda q: robot.link_transforms(q)["gripper_link"][:3, 3]
    at = [q for t, q in joints if t <= t0]
    if not at:
        return 0.0
    g0 = grip(at[-1])
    away, prev = 0.0, None
    for t, q in joints:
        if t < t0 or t > t1:
            continue
        far = np.linalg.norm(grip(q) - g0) > AWAY_M
        if prev is not None and far:
            away += t - prev
        prev = t
    return away


def eval_twin_take(take, log=print, cameras=("third-left", "third-right")):
    from . import calib_io, twin
    from .urdf import REPO_URDF
    C = twin.twin_calib(take, list(cameras))
    rig = calib_io.rig_from_dict(C, REPO_URDF, True)
    run = replay(os.path.basename(take), [take], rig, None, None, log=log, cameras=list(cameras))
    off, first = run.starts[take]
    poses = {k: [(t - first + off, p) for t, p in v] for k, v in object_poses(take).items()}   # onto replay time
    t_ref = run.t_ready if run.t_ready is not None else (run.t_last or 0)
    mv = moves_since(poses, t_ref)
    knock = next((m for m in mv if m[2] > KNOCK_M or m[3] > KNOCK_DEG), None)
    gray = next((m for m in mv if m[2] > GRAY_M or m[3] > GRAY_DEG), None)
    pre = [m for m in poses_moves_before(poses, t_ref)]
    ev = events(run, ("changed",))
    res = dict(take=os.path.basename(take), frames=run.frames, t_ready=None if run.t_ready is None else
               round(run.t_ready - run.t_first, 1), length_s=round((run.t_last or 0) - (run.t_first or 0), 1),
               knocked_before_ref=bool(pre), policy=run.policy, compute_s=round(run.seconds, 1))
    if knock is not None:
        tk = knock[0]
        # WO records come about once a second: a verdict up to a second before the record counts
        t_det = next((t for t, st, *_ in run.verdicts if st == "changed" and t >= tk - 1.0), None)
        left = (run.t_last or 0) - tk
        p_after = poses[knock[1]][-1][1][:3]          # where the object came to rest
        away = arm_away_s(robot_for_rig(rig), run.joints, tk, run.t_last or tk)
        res.update(knock=dict(t=round(tk - run.t_first, 1), object=knock[1], m=round(knock[2], 3),
                              deg=round(knock[3], 1), left_s=round(left, 1), arm_away_s=round(away, 1),
                              rest_xyz=[round(float(x), 3) for x in p_after]))
        # judged or not is decided before looking at the verdicts, so detections and misses are counted alike
        judged = left >= JUDGE_S and away >= AWAY_S
        if t_det is not None:
            res["delay_s"] = round(max(t_det - tk, 0.0), 1)
        if judged:
            res["outcome"] = "detected" if t_det is not None else "missed"
        else:
            res["outcome"] = "unjudged" if left < JUDGE_S else "arm_near"
    t_clean_end = gray[0] if gray is not None else (run.t_last or 0)
    fps = [e for e in ev if e[0] < t_clean_end]
    res.update(clean_s=round(max(t_clean_end - t_ref, 0.0), 1), false_positives=len(fps),
               fp_events=[[round(e[0] - run.t_first, 1), round(e[1] - run.t_first, 1), e[3]] for e in fps])
    if run.t_ready is None:
        res["outcome"] = "no_reference"
    return res


def poses_moves_before(poses, t_ref):
    """Objects that moved more than a knock before t_ref (the take starts with a knock the watch cannot see)."""
    out = []
    for oid, ps in poses.items():
        if not ps:
            continue
        p0 = ps[0][1]
        for t, p in ps:
            if t > t_ref:
                break
            if np.linalg.norm(np.subtract(p[:3], p0[:3])) > KNOCK_M or quat_angle_deg(p[3:], p0[3:]) > KNOCK_DEG:
                out.append((t, oid))
                break
    return out


def summarize_twin(rows):
    knocks = [r for r in rows if "knock" in r and not r.get("knocked_before_ref") and r.get("outcome") != "no_reference"]
    det = [r for r in knocks if r["outcome"] == "detected"]
    miss = [r for r in knocks if r["outcome"] == "missed"]
    unj = [r for r in knocks if r["outcome"] == "unjudged"]
    near = [r for r in knocks if r["outcome"] == "arm_near"]
    clean_s = sum(r["clean_s"] for r in rows if r.get("outcome") != "no_reference")
    fp = sum(r["false_positives"] for r in rows if r.get("outcome") != "no_reference")
    d = np.array([r["delay_s"] for r in det]) if det else np.zeros(0)
    return dict(takes=len(rows), knocks_judged=len(det) + len(miss), detected=len(det), missed=len(miss),
                unjudged_short=len(unj), arm_stayed_near=len(near),
                unjudged_detected_anyway=sum("delay_s" in r for r in unj + near), no_reference=sum(r.get("outcome") == "no_reference" for r in rows),
                knocked_before_ref=sum(bool(r.get("knocked_before_ref")) for r in rows),
                delay_median_s=round(float(np.median(d)), 1) if len(d) else None,
                delay_p90_s=round(float(np.percentile(d, 90)), 1) if len(d) else None,
                clean_watched_s=round(clean_s, 1), false_positives=fp,
                fp_per_hour=round(fp / clean_s * 3600, 2) if clean_s > 0 else None,
                policy_triggers=sum(len((r.get("policy") or {}).get("triggers") or []) for r in rows),
                policy_countdowns=sum((r.get("policy") or {}).get("countdowns") or 0 for r in rows),
                max_write_gap_s=max([(r.get("policy") or {}).get("max_write_gap_s") or 0 for r in rows] or [0]))


# ------------------------------------------------------------------------------------------------------ CLI
def main(argv=None):
    ap = argparse.ArgumentParser(prog="python -m teleop_recon watch eval", description=__doc__.splitlines()[0])
    ap.add_argument("--out", required=True, help="results folder (eval.json, one line per case)")
    ap.add_argument("--negative", nargs="+", action="append", default=[], metavar="ARG",
                    help="NAME CALIB SCAN|- TAKES_ROOT|- REC [REC ...]")
    ap.add_argument("--offer", nargs="+", action="append", default=[], metavar="ARG",
                    help="NAME CALIB SCAN TAKES_ROOT|- REC [REC ...]")
    ap.add_argument("--twin-takes", nargs="*", default=[], help="twin take folders")
    ap.add_argument("--twin-list", help="a file of twin take folders, one per line")
    ap.add_argument("--limit", type=int, default=0, help="at most this many twin takes")
    ap.add_argument("--people", choices=["auto", "download", "off"], default="auto",
                    help="the person segmenter (as watch live's --people)")
    a = ap.parse_args(argv)
    global PEOPLE
    PEOPLE = a.people
    os.makedirs(a.out, exist_ok=True)
    out_path = os.path.join(a.out, "eval.json")
    res = dict(negative=[], offer=[], twin=[], people=a.people, started_utc=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()))
    dash = lambda x: None if x == "-" else x

    def save():
        with open(out_path + ".tmp", "w") as f:
            json.dump(res, f, indent=1)
        os.replace(out_path + ".tmp", out_path)

    for n in a.negative:
        if len(n) < 5:
            ap.error("--negative NAME CALIB SCAN|- TAKES_ROOT|- REC [REC ...]")
        r = eval_negative(n[0], n[4:], n[1], dash(n[2]), dash(n[3]))
        print(json.dumps({k: v for k, v in r.items() if k != "events"}), flush=True)
        res["negative"].append(r)
        save()
    for n in a.offer:
        if len(n) < 5:
            ap.error("--offer NAME CALIB SCAN TAKES_ROOT|- REC [REC ...]")
        r = eval_offer(n[0], n[4:], n[1], n[2], dash(n[3]))
        print(json.dumps(r), flush=True)
        res["offer"].append(r)
        save()
    takes = list(a.twin_takes)
    if a.twin_list:
        takes += [l.strip() for l in open(a.twin_list) if l.strip()]
    if a.limit:
        takes = takes[:a.limit]
    for k, take in enumerate(takes):
        try:
            r = eval_twin_take(take)
        except Exception as e:  # a broken take is reported, not fatal
            r = dict(take=os.path.basename(take), outcome="error", error=f"{type(e).__name__}: {e}")
        print(f"[{k + 1}/{len(takes)}] " + json.dumps({k2: v for k2, v in r.items() if k2 != "fp_events"}), flush=True)
        res["twin"].append(r)
        if (k + 1) % 5 == 0:
            res["twin_summary"] = summarize_twin([x for x in res["twin"] if x.get("outcome") != "error"])
            save()
    if takes:
        res["twin_summary"] = summarize_twin([x for x in res["twin"] if x.get("outcome") != "error"])
        print(json.dumps(res["twin_summary"]), flush=True)
    res["finished_utc"] = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())
    save()
    return 0


if __name__ == "__main__":
    sys.exit(main())
