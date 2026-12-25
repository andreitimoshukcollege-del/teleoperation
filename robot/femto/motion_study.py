#!/usr/bin/env python3
"""Sets femtod's motion thresholds from recordings (docs/femtod-protocol.md section 5, docs/adr/0040 amendment 5
item 2): scores every depth frame of a still scene and of recordings with the arm moving, labels each scored pair by
what the arm really did between its two frames, and reports the scores' distributions and the error rates of
candidate thresholds on both sides.

  label   one recording -> a CSV row per scored depth frame and camera. Needs the recon library (teleop_recon: the
          calibration, the joint log, the robot model and its renderer), so run it in the recon env with --code
          pointing at a checkout's robot/recon.
  report  the CSVs -> distributions, candidate thresholds, the error rates on both sides and the smallest arm motion
          the check catches. numpy only.

Labels, per pair (frame i, its partner j about motion_lag_s earlier, motion_check.partner):
  tip_mm      how far the gripper tip moved between the two frames' joint readings (the joint log, interpolated);
  joint_deg   the largest joint change between them;
  vis_frac    the fraction of grid pixels whose rendered robot depth changed by more than motion_pixel_mm between the
              two poses (robot appearing or leaving a pixel counts): the arm's motion as this camera can see it;
  robot_frac  the fraction of grid pixels the robot covers at frame i.
  far_frac    the fraction of the pair's valid grid pixels that changed by more than motion_pixel_mm with both depths
              beyond far_mm (default 1100): a change behind the robot and the table, such as a person walking in the
              background. The arm appearing in front of the background keeps the near depth, so it does not count.
A recording with no joint log (a still: femto_record's joints.txt) labels every pair 0.

Scores are motion_check.pair_scores on the raw depth PNGs, exactly as femtod computes them."""
import argparse
import csv
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import motion_check as mc  # noqa: E402

FIELDS = ["recording", "camera", "i", "j", "t_s", "dt_s", "mean_mm", "changed_frac", "n", "tip_mm", "joint_deg",
          "vis_frac", "robot_frac", "tip_speed_mps", "far_frac"]


# --------------------------------------------------------------------------------------------------------- label
def far_changed(a, b, pixel_mm=mc.PIXEL_MM, far_mm=1100):
    """The fraction of pixels valid in both (already-gridded) frames that changed by more than pixel_mm with the nearer
    of the two depths beyond far_mm. None when no pixel is valid in both."""
    a = np.asarray(a, np.int64)
    b = np.asarray(b, np.int64)
    v = (a > 0) & (b > 0)
    n = int(v.sum())
    if n == 0:
        return None
    ch = v & (np.abs(a - b) > pixel_mm) & (np.minimum(a, b) > far_mm)
    return float(ch.sum()) / n


def label(recording, calib, jlog=None, code=None, cameras=None, lag_s=mc.LAG_S, fps=None, grid=mc.GRID,
          pixel_mm=mc.PIXEL_MM, far_mm=1100, allow_failed=True, log=print):
    """[row dict] for every scored depth frame of the recording's fixed cameras."""
    if code:
        sys.path.insert(0, code)
    from teleop_recon import calib_io, recording as rc, robotmask as rm
    from teleop_recon.inputs import load_frames
    from teleop_recon.urdf import Robot, REPO_URDF

    rig = calib_io.load_rig(calib, REPO_URDF, allow_failed)
    robot = Robot(REPO_URDF, rig.offsets_rad)
    rr = rm.RobotRaster(robot)
    frames = load_frames([recording], rig, [jlog] if jlog else None, None, cameras, log)
    rows = []
    for cf in frames:
        if not cf.fixed or not len(cf.depth_t):
            continue
        cam = cf.cam
        t = np.asarray(cf.depth_t, float)
        rate = fps or 1.0 / float(np.median(np.diff(t)))
        grids = [rc.read_depth(p)[0::grid, 0::grid].astype(np.int32) for p in cf.depth_paths]
        tj = t + cam.t_depth
        const = isinstance(cf.joints, rc.ConstJoints)
        if const:
            tip = np.zeros((len(t), 3))
            vis_px = None
        else:
            q = cf.joints(tj)
            tip = np.stack([robot.link_transforms(qq)["gripper_link"][:3, 3] for qq in q])
            Td = np.repeat(cam.T_depth_base()[None], len(t), 0)
            rob = []
            for s in range(0, len(t), 32):
                d = rr.depth(cf.qd[s:s + 32], Td[s:s + 32], cf.rect.K, cf.rect.w, cf.rect.h)
                rob.append(d[:, 0::grid, 0::grid].cpu().numpy())
            rob = np.concatenate(rob)
        spd = np.zeros(len(t)) if const else rm.tip_speed(robot, cf.joints, tj)
        for i in range(len(t)):
            j = mc.partner(i, t, rate, lag_s)
            if j is None:
                continue
            m, f, n = mc.pair_scores(grids[i], grids[j], grid=1, pixel_mm=pixel_mm)
            far = far_changed(grids[i], grids[j], pixel_mm, far_mm)
            if const:
                tip_mm = joint_deg = vis = robf = 0.0
            else:
                a, b = rob[i], rob[j]
                fa, fb = np.isfinite(a), np.isfinite(b)
                ch = (fa != fb) | (fa & fb & (np.abs(np.where(fa, a, 0) - np.where(fb, b, 0)) > pixel_mm / 1000.0))
                vis = float(ch.mean())
                robf = float(fa.mean())
                tip_mm = float(np.linalg.norm(tip[i] - tip[j]) * 1000)
                joint_deg = float(np.degrees(np.abs(cf.qd[i] - cf.qd[j]).max()))
            rows.append(dict(recording=os.path.basename(recording.rstrip("/")), camera=cam.id, i=i, j=j,
                             t_s=round(float(t[i] - t[0]), 4), dt_s=round(float(t[i] - t[j]), 4),
                             mean_mm=None if m is None else round(m, 4),
                             changed_frac=None if f is None else round(f, 6), n=n, tip_mm=round(tip_mm, 3),
                             joint_deg=round(joint_deg, 4), vis_frac=round(vis, 6), robot_frac=round(robf, 6),
                             tip_speed_mps=round(float(spd[i]), 5), far_frac=None if far is None else round(far, 6)))
        log(f"  {cam.id}: {sum(r['camera'] == cam.id for r in rows)} scored pairs of {len(t)} frames at {rate:.2f} fps")
    return rows


def write_csv(rows, path):
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, FIELDS)
        w.writeheader()
        for r in rows:
            w.writerow({k: ("" if r[k] is None else r[k]) for k in FIELDS})


def read_csv(path):
    out = []
    with open(path, encoding="utf-8") as f:
        for r in csv.DictReader(f):
            d = dict(r)
            for k in FIELDS[2:]:
                d[k] = None if r[k] == "" else float(r[k])
            out.append(d)
    return out


# -------------------------------------------------------------------------------------------------------- report
STILL_TIP_MM = 0.5        # a pair whose tip moved less than this, with no visible robot change, is "still" (the joint
STILL_VIS = 0.0           # readings' own noise moves the tip by a few tenths of a mm)
TIP_BINS = [(0.5, 2), (2, 5), (5, 10), (10, 20), (20, 50), (50, 100), (100, 1e9)]
VIS_BINS = [(0, 0.001), (0.001, 0.002), (0.002, 0.005), (0.005, 0.01), (0.01, 0.02), (0.02, 0.05), (0.05, 1.0)]
MEAN_GRID = [0.6, 0.8, 1.0, 1.2, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0]
FRAC_GRID = [0.001, 0.002, 0.003, 0.005, 0.0075, 0.01, 0.015, 0.02, 0.03]
PCT = [50, 90, 99, 99.9, 100]


def pct(x):
    x = np.asarray([v for v in x if v is not None], float)
    if not len(x):
        return {}
    return {f"p{p:g}": round(float(np.percentile(x, p)), 5) for p in PCT} | {"n": int(len(x))}


def moves_arr(rows, tm, tf):
    """Boolean per row: the pair moves at these thresholds (a missing score never moves)."""
    return np.array([mc.moves(r["mean_mm"], r["changed_frac"], tm, tf) for r in rows], bool)


MAX_FAR_FRAC = 0.005      # a labelled pair whose background (far_frac) changed more than this is "background": the
                          # 12-15 still scene's far_frac peaks at 0.0032 (flicker at far depth edges; report: still_far_frac)


def classify(rows, max_far=MAX_FAR_FRAC):
    """'background' (something behind the robot changed, such as a person walking: neither class), 'still' (no arm
    motion), 'moving' (the tip moved and the camera sees the robot change) or 'hidden' (the tip moved and the camera
    does not see the robot change: out of view or behind something; neither class)."""
    out = []
    for r in rows:
        if r.get("far_frac") is not None and r["far_frac"] > max_far:
            out.append("background")
        elif r["tip_mm"] < STILL_TIP_MM and r["vis_frac"] <= STILL_VIS:
            out.append("still")
        elif r["vis_frac"] > 0:
            out.append("moving")
        else:
            out.append("hidden")
    return out


def run_reject(p, n):
    """The chance a still run of n frames holds at least one falsely moving frame, at per-frame rate p (independent)."""
    return 1.0 - (1.0 - p) ** n


def report(sets, n_still=(20, 30), max_far=MAX_FAR_FRAC):
    """sets: {name: (rows, kind)} with kind 'still' (a still scene: every pair is still) or 'labelled' (classify).
    Returns per set and camera the score distributions per class; a threshold table with the false-move rate on the
    still scenes ('scene') and on the labelled recordings' still pairs ('paused': the arm stopped between moves), the
    miss rate on the moving pairs, by tip motion and by visible change; and a recommendation."""
    out = {"sets": {}, "thresholds": [], "max_far_frac": max_far}
    scene, paused, moving, far_still = [], [], [], []
    for name, (rows, kind) in sets.items():
        cls = ["still"] * len(rows) if kind == "still" else classify(rows, max_far)
        if kind == "still":
            far_still += [r["far_frac"] for r in rows if r.get("far_frac") is not None]
        per = {}
        for cam in sorted({r["camera"] for r in rows}):
            idx = [k for k, r in enumerate(rows) if r["camera"] == cam]
            d = {"classes": {c: sum(1 for k in idx if cls[k] == c) for c in ("still", "moving", "hidden", "background")}}
            for c in ("still", "moving", "hidden", "background"):
                rr_ = [rows[k] for k in idx if cls[k] == c]
                if rr_:
                    d[c] = {"mean_mm": pct(r["mean_mm"] for r in rr_), "changed_frac": pct(r["changed_frac"] for r in rr_)}
            mv = [rows[k] for k in idx if cls[k] == "moving"]
            if mv:
                d["moving_by_tip_mm"] = {f"{a:g}-{b:g}": {"n": len(s), "mean_mm_p50": pct(r["mean_mm"] for r in s).get("p50"),
                                                          "changed_frac_p50": pct(r["changed_frac"] for r in s).get("p50"),
                                                          "changed_frac_p10": pct10(r["changed_frac"] for r in s),
                                                          "vis_frac_p50": pct(r["vis_frac"] for r in s).get("p50")}
                                         for a, b in TIP_BINS for s in [[r for r in mv if a <= r["tip_mm"] < b]] if s}
            per[cam] = d
        out["sets"][name] = per
        (scene if kind == "still" else paused).extend(r for r, c in zip(rows, cls) if c == "still")
        moving += [r for r, c in zip(rows, cls) if c == "moving"]
    out["still_far_frac"] = pct(far_still)
    for tm in MEAN_GRID:
        for tf in FRAC_GRID:
            ps = float(moves_arr(scene, tm, tf).mean()) if scene else float("nan")
            pp = float(moves_arr(paused, tm, tf).mean()) if paused else None
            mv = moves_arr(moving, tm, tf) if moving else np.zeros(0, bool)
            row = {"mean_mm": tm, "changed_frac": tf, "scene_false_move": round(ps, 5),
                   "paused_false_move": None if pp is None else round(pp, 5),
                   "moving_missed": round(float(1 - mv.mean()), 5) if len(mv) else None}
            for n in n_still:
                row[f"scene_run{n}_rejected"] = round(run_reject(ps, n), 4)
            for a, b in TIP_BINS:
                s = [k for k, r in enumerate(moving) if a <= r["tip_mm"] < b]
                row[f"caught_tip_{a:g}-{b:g}"] = round(float(mv[s].mean()), 4) if s else None
            for a, b in VIS_BINS:
                s = [k for k, r in enumerate(moving) if a <= r["vis_frac"] < b]
                row[f"caught_vis_{a:g}-{b:g}"] = round(float(mv[s].mean()), 4) if s else None
            out["thresholds"].append(row)
    out["any_camera"] = any_camera(sets, max_far)
    out["counts"] = {"scene_still": len(scene), "paused": len(paused), "moving": len(moving)}
    out["scene_max"] = {k: max((r[k] for r in scene if r[k] is not None), default=None)
                        for k in ("mean_mm", "changed_frac")}
    out["recommend"] = recommend(out)
    return out


def any_camera(sets, max_far=MAX_FAR_FRAC, cands=((3.0, 0.005), (2.5, 0.003), (3.0, 0.0075), (3.0, 0.01))):
    """The check with the cameras together: a moment moves when any camera's pair moves. Each labelled recording's
    first camera's pairs are matched to every other camera's nearest pair (within 0.1 s); a matched moment counts as
    moving when the tip moved and some camera saw the robot change, and is left out when any camera's background
    changed. Caught fractions by tip motion, per candidate (mean_mm, changed_frac)."""
    out = {}
    for tm, tf in cands:
        hit = {f"{a:g}-{b:g}": [] for a, b in TIP_BINS}
        scene_fm = []
        for name, (rows, kind) in sets.items():
            cams = sorted({r["camera"] for r in rows})
            by = {c: [r for r in rows if r["camera"] == c] for c in cams}
            ts = {c: np.array([r["t_s"] for r in by[c]]) for c in cams}
            for r0 in by[cams[0]]:
                grp = [r0]
                for c in cams[1:]:
                    if len(ts[c]):
                        k = int(np.argmin(np.abs(ts[c] - r0["t_s"])))
                        if abs(ts[c][k] - r0["t_s"]) <= 0.1:
                            grp.append(by[c][k])
                if len(grp) < len(cams):
                    continue
                mv = any(mc.moves(r["mean_mm"], r["changed_frac"], tm, tf) for r in grp)
                if kind == "still":
                    scene_fm.append(mv)
                    continue
                if any(r.get("far_frac") is not None and r["far_frac"] > max_far for r in grp):
                    continue
                if r0["tip_mm"] < STILL_TIP_MM or not any(r["vis_frac"] > 0 for r in grp):
                    continue
                for a, b in TIP_BINS:
                    if a <= r0["tip_mm"] < b:
                        hit[f"{a:g}-{b:g}"].append(mv)
        out[f"{tm:g}/{tf:g}"] = {"scene_false_move": round(float(np.mean(scene_fm)), 5) if scene_fm else None,
                                 "scene_moments": len(scene_fm),
                                 "caught_by_tip_mm": {k: (round(float(np.mean(v)), 4), len(v)) for k, v in hit.items() if v}}
    return out


def pct10(x):
    x = np.asarray([v for v in x if v is not None], float)
    return round(float(np.percentile(x, 10)), 5) if len(x) else None


def recommend(rep, margin=1.25):
    """The thresholds at least `margin` times the still scenes' largest scores (so no still-scene pair moves, with room
    for a noisier scene) that miss the fewest moving pairs; ties go to the larger thresholds."""
    mx = rep["scene_max"]
    if mx["mean_mm"] is None:
        return None
    ok = [r for r in rep["thresholds"] if r["mean_mm"] >= margin * mx["mean_mm"] and
          r["changed_frac"] >= margin * mx["changed_frac"] and r["moving_missed"] is not None]
    if not ok:
        return None
    return min(ok, key=lambda r: (r["moving_missed"], -r["mean_mm"], -r["changed_frac"]))


def smallest_caught(rep, tm, tf, rate=0.95):
    """The smallest tip-displacement bin (over the lag) in which at least `rate` of the moving pairs are caught."""
    row = next(r for r in rep["thresholds"] if r["mean_mm"] == tm and r["changed_frac"] == tf)
    for a, b in TIP_BINS:
        v = row.get(f"caught_tip_{a:g}-{b:g}")
        if v is not None and v >= rate:
            return f"{a:g}-{b:g} mm"
    return None


# ---------------------------------------------------------------------------------------------------------- main
def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    a = sub.add_parser("label")
    a.add_argument("--recording", required=True)
    a.add_argument("--calib", required=True)
    a.add_argument("--jlog", help="the take's robothost.jlog (else found beside the recording, else joints.txt)")
    a.add_argument("--code", help="a checkout's robot/recon, put first on sys.path")
    a.add_argument("--cameras", nargs="*")
    a.add_argument("--lag-s", type=float, default=mc.LAG_S)
    a.add_argument("--fps", type=float)
    a.add_argument("--out", required=True)
    r = sub.add_parser("report")
    r.add_argument("--still", nargs="*", default=[], help="CSVs of still scenes: every pair counts as still")
    r.add_argument("--labelled", nargs="*", default=[], help="CSVs classified by their labels")
    r.add_argument("--json", required=True)
    args = ap.parse_args(argv)
    if args.cmd == "label":
        rows = label(args.recording, args.calib, args.jlog, args.code, args.cameras, args.lag_s, args.fps)
        write_csv(rows, args.out)
        print(f"{len(rows)} rows -> {args.out}")
        return 0
    sets = {os.path.basename(p): (read_csv(p), "still") for p in args.still}
    sets |= {os.path.basename(p): (read_csv(p), "labelled") for p in args.labelled}
    if not sets:
        print("report: no CSVs given", file=sys.stderr)
        return 2
    rep = report(sets)
    with open(args.json, "w", encoding="utf-8") as f:
        json.dump(rep, f, indent=1)
    best = rep["recommend"]
    print(json.dumps({"counts": rep["counts"], "scene_max": rep["scene_max"], "still_far_frac": rep["still_far_frac"],
                      "recommend": best}, indent=1))
    if best:
        print("smallest tip motion caught 95%:", smallest_caught(rep, best["mean_mm"], best["changed_frac"]))
    print("any camera:", json.dumps(rep["any_camera"], indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
