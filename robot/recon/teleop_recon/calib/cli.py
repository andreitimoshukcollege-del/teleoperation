"""python -m teleop_recon calibrate: the scan's per-session calibration (docs/adr/0040 amendment 3, step S0).

  python -m teleop_recon calibrate --recording DIR --take DIR [--last FILE] [--robot FILE] --out FILE

--recording  a `just femto-record` folder of the session's sweep (left/, right/, and front/ when the wrist depth was
             recorded through the SDK)
--take       the take recorded with it (robothost.jlog; camera.jlog for the CameraHost wrist colour). Default: the
             recording folder itself
--last       the previous session's calibration: its Femto poses are checked first and, failing that, are the warm start
--robot      the robot calibration (joint offsets, wrist mount, device intrinsics); default the packaged
             teleop_recon/calib/data/jetrover-robot.json

The Femto poses are checked against the arm's outline and refitted when they fail. The wrist mount and the joint offsets
are only checked, never refitted: a failure means the robot changed, and the scan stops (exit 3). Writes --out in every
case (its `pass` says whether a scan may use it). When both Femtos pass, their tables are compared (femto_pair.py): "apart"
counts as a failed Femto; "not shown" is a note, never a statement that they agree (`just femto-board-check` can show that).
Exit 0 = pass, 2 = a Femto failed its checks or the two are apart, 3 = the wrist failed,
4 = the wrist could not be checked (inconclusive: colour only, or a mount axis the scene cannot see), 1 = an error. Nothing here talks to the robot.
robot/recon/CALIBRATION.md is the file's specification.
"""
import argparse
import os
import subprocess
import sys
import time

import numpy as np

from . import schema

HERE = os.path.dirname(os.path.abspath(__file__))
ROBOT_DEFAULT = os.path.join(HERE, "data", "jetrover-robot.json")
# The CameraHost wrist colour's time offset (joints = frame's sensed stamp + offset) when this session's own measurement
# could not run: the 2026-12-15 sweep's (CALIBRATION.md, Time).
CAMERAHOST_OFFSET_DEFAULT_S = 0.040
EXIT_FEMTO, EXIT_WRIST, EXIT_WRIST_UNCHECKED = 2, 3, 4


def _git():
    try:
        return subprocess.run(["git", "-C", HERE, "rev-parse", "HEAD"], capture_output=True, text=True,
                              timeout=5).stdout.strip() or None
    except Exception:
        return None


def _femto_camera(robot_cam, A, checks, fit):
    """The robot file's device-level camera with the session's pose A = T_base_depth."""
    from .geom import inv
    cam = {k: v for k, v in robot_cam.items()}
    Tcd = np.asarray(cam["T_color_depth"], float)
    st = {n: dict(s) for n, s in cam["streams"].items()}
    st["depth"]["pose"] = schema.pose_base(A)
    st["color"]["pose"] = schema.pose_base(A @ inv(Tcd))
    cam["streams"], cam["checks"], cam["fit"] = st, checks, fit
    return cam


def _depth_mode_of_recording(robot_cam, dev, cid, log=print):
    """The robot file holds one depth mode's device intrinsics (512x512, wfov_binned, 2026-12-03); a recording in another
    mode (a different size: nfov_unbinned is 640x576) carries its own in its calibration.json. Use the recording's K and
    distortion then, and keep the rest (depth bias, time offset, T_color_depth: one physical sensor in every mode)."""
    sd, rd = robot_cam["streams"]["depth"], (dev or {}).get("depth")
    if not rd or (int(sd["width"]), int(sd["height"])) == (int(rd["width"]), int(rd["height"])):
        return robot_cam
    log(f"[{cid}] depth {rd['width']}x{rd['height']} recorded, {sd['width']}x{sd['height']} in the robot file: "
        f"the recording's device intrinsics for this mode")
    cam = dict(robot_cam)
    cam["streams"] = {n: dict(s) for n, s in robot_cam["streams"].items()}
    nd = cam["streams"]["depth"]
    nd["width"], nd["height"] = int(rd["width"]), int(rd["height"])
    nd["K"] = [float(v) for v in rd["K4"]]
    nd["distortion"] = {"model": "opencv8", "coeffs": [float(v) for v in rd["dist"]]}
    return cam


def _last_pose(last, cid, serial):
    if last is None:
        return None
    c = last.get("cameras", {}).get(cid)
    if not c or c.get("serial") != serial:
        return None
    p = c["streams"].get("depth", {}).get("pose")
    return None if not p or p.get("frame") != "base" else np.asarray(p["T_base_cam"], float)


def _passes(checks):
    return all(c["pass"] for c in checks.values())


def calibrate_femto(rec, cid, robot_cam, holds, rb, offsets, A_last, log):
    from . import femto
    t0 = time.time()
    data = femto.FemtoData(rec, cid, robot_cam, holds, rb, offsets, log=log)
    model = femto.ArmModel(rb, offsets)
    tried = []
    if A_last is not None:
        ch = femto.check_camera(data, model, A_last, log=log)
        if _passes(ch):
            return A_last, ch, {"method": "checked", "seconds": round(time.time() - t0, 1), "start": "last"}, data
        log(f"[{cid}] the last session's pose fails its checks: refitting from it")
        try:
            A, folds, info = femto.fit_camera(data, model, A_start=A_last, log=log)
        except femto.FitFailed as e:
            # Moved too far for the arm to be found from there (the right Femto on 2026-12-20, after both were moved):
            # start cold, as with no last pose. The calibration used to stop here.
            log(f"[{cid}] refitting from the last pose found no arm ({e}): starting cold")
        else:
            ch = femto.check_camera(data, model, A, folds, log=log)
            tried.append((A, ch, dict(info, method="refit-warm")))
            if _passes(ch):
                tried = tried[-1:]
    if not tried or not _passes(tried[-1][1]):
        A, folds, info = femto.fit_camera(data, model, log=log)
        ch = femto.check_camera(data, model, A, folds, log=log)
        tried.append((A, ch, dict(info, method="refit-cold")))
    A, ch, info = min(tried, key=lambda r: (not _passes(r[1]), r[1]["arm_outline_px"]["value"] or 1e9))
    fit = {"method": info["method"], "seconds": round(time.time() - t0, 1), "holds": len(data.hold_depth),
           "start": info.get("start"), "inliers_5mm": info.get("inliers_5mm")}
    return A, ch, fit, data


def calibrate_wrist(rec, take, robot_doc, holds, rb, offsets, femto_datas, femto_poses, log):
    """Returns (wrist camera dict, checks, notes)."""
    from .geom import inv
    cam = {k: v for k, v in robot_doc["cameras"]["wrist"].items()}
    st = {n: dict(s) for n, s in cam["streams"].items()}
    notes = []
    if "front" in rec.cameras and femto_datas:          # wrist depth through the SDK: register it to the Femtos' scene
        from . import wrist
        wd = wrist.WristData(rec, cam, holds, rb, offsets, log=log)
        checks = wrist.check_wrist(wd, femto_datas, femto_poses, log=log)
        method = "checked"
    elif "front" in rec.cameras:                       # no Femtos: the support plane
        from . import wrist
        wd = wrist.WristData(rec, cam, holds, rb, offsets, log=log)
        checks = wrist.check_wrist_plane(wd, rb.support_z(), log=log)
        method = "checked"
    elif os.path.isfile(os.path.join(take, "camera.jlog")):   # CameraHost colour only
        from . import wrist_color as WC
        from .recording import CameraHostFrames
        frames = CameraHostFrames(take)
        wc = WC.WristColor(frames, cam, rb, offsets, rec.joints, CAMERAHOST_OFFSET_DEFAULT_S)
        sc = st["color"]
        time_kw = {"time_clock": "camerahost_sensed_ns", "time_offset_s": CAMERAHOST_OFFSET_DEFAULT_S,
                   "time_method": "default: the 2026-12-15 sweep's measurement (+0.040 s, spread 0.015 s, 17 moves)"}
        off, spread, tdet = WC.motion_time_offset(frames, rec.joints, holds)
        if off is not None:
            wc.off = off
            time_kw = {"time_clock": "camerahost_sensed_ns", "time_offset_s": off, "time_spread_s": spread,
                       "time_method": f"image motion (consecutive-frame difference) against joint speed, normalized "
                                      f"cross-correlation per move; median of {tdet['moves']} moves, spread = IQR/2"}
            log(f"[wrist] CameraHost time offset {off:+.3f} s (spread {spread:.3f} s, {tdet['moves']} moves)")
        else:
            log(f"[wrist] CameraHost time offset not measured ({tdet}); default {CAMERAHOST_OFFSET_DEFAULT_S:+.3f} s")
        he = WC.HandEye(wc, holds, log=log)
        checks, det = he.check(wc.X)
        det["time"] = tdet
        for c in checks.values():
            c["detail"] = {"what": c.get("detail"), **det}
        if det.get("inconclusive"):
            notes.append("wrist mount: colour only, the hand-eye rotation check is inconclusive; the carried mount is "
                         "used. Record the wrist depth (front) for a real check")
        st["color"] = schema.stream(frames.width, frames.height, wc.K4, sc["distortion"]["coeffs"], sc["pose"],
                                    source="camerahost", **time_kw)
        st.pop("depth", None)
        notes.append("wrist colour from CameraHost (no wrist depth); its K is the SDK 1280x720 K scaled to "
                     f"{frames.width}x{frames.height}")
        method = "checked"
    else:
        checks = {"wrist_data": schema.check(None, None, False, "", "no wrist depth in the recording and no camera.jlog "
                                                                    "in the take: the wrist mount was not checked")}
        method = "carried"
    cam["streams"], cam["checks"], cam["fit"] = st, checks, {"method": method}
    return cam, checks, notes


def _overlays(data, rb, offsets, A, cid, out_dir, n=6):
    """Pictures to look at: n check frames with the arm outline at the chosen pose."""
    from . import femto
    os.makedirs(out_dir, exist_ok=True)
    model = femto.ArmModel(rb, offsets)
    fr = data.check_frames
    for i in np.linspace(0, len(fr) - 1, min(n, len(fr))).astype(int):
        femto.overlay(data, model, A, int(fr[i]), os.path.join(out_dir, f"{cid}_{int(fr[i]):04d}.jpg"))


def compare_femtos(a, take, cams, log):
    """femto_pair's result for the calibration just written to a.out, as the file's `femto_pair`; None with one Femto."""
    from . import femto_pair as fp
    ids = [c for c in ("left", "right") if c in cams]
    if len(ids) < 2:
        return None
    if not all(_passes(cams[c]["checks"]) for c in ids):
        r = {"result": fp.NOT_SHOWN, "why": "not compared, as a Femto failed its own checks"}
    else:
        try:
            r = fp.measure(fp.clouds([a.recording], a.out, jlogs=[os.path.join(take, "robothost.jlog")]))
        except Exception as e:  # the calibration itself stands; the file and the output say that this was not checked
            r = {"result": fp.NOT_SHOWN, "why": f"the comparison did not run ({type(e).__name__}: {e})"}
    for line in fp.lines(r):
        log(line)
    return r


def run(a, log=print):
    from . import urdf
    from .recording import Recording
    t0 = time.time()
    started = schema.utc_now()
    robot_doc = schema.read(a.robot)
    if schema.sha256_file(a.urdf) != robot_doc["urdf_sha256"]:
        raise SystemExit(f"{a.urdf} is not the URDF {a.robot} was fitted with (sha256 differs): refusing")
    last = schema.read(a.last) if a.last else None
    offsets = schema.offsets_rad_by_slot(robot_doc)
    X_depth = robot_doc["cameras"]["wrist"]["streams"]["depth"]["pose"]["T_link_cam"]
    rb = urdf.Robot(a.urdf, X_depth=np.asarray(X_depth, float)).decimate(0.0015)
    take = a.take or a.recording
    rec = Recording(a.recording, take)
    holds = rec.holds()
    log(f"[calibrate] {len(holds)} holds in the take")
    cams, fdatas, poses, notes = {}, [], {}, []
    for cid in rec.femtos():
        rcam = robot_doc["cameras"].get(cid)
        serial = rec.cameras[cid].dev["serial"]
        if rcam is None or rcam.get("serial") != serial:
            raise SystemExit(f"{cid}: serial {serial} has no device calibration in {a.robot}")
        rcam = _depth_mode_of_recording(rcam, rec.cameras[cid].dev, cid, log)
        A, ch, fit, data = calibrate_femto(rec, cid, rcam, holds, rb, offsets, _last_pose(last, cid, serial), log)
        cams[cid] = _femto_camera(rcam, A, ch, fit)
        if a.overlays:
            _overlays(data, rb, offsets, A, cid, a.overlays)
        if _passes(ch):
            fdatas.append(data)
            poses[cid] = A
        else:
            log(f"[{cid}] FAILED its checks: " + ", ".join(f"{k} {v['value']}" for k, v in ch.items() if not v["pass"]))
    if not fdatas and rec.femtos():
        notes.append("no Femto passed: the wrist was checked against neither")
    wcam, wchecks, wnotes = calibrate_wrist(rec, take, robot_doc, holds, rb, offsets, fdatas, poses, log)
    cams["wrist"] = wcam
    notes += wnotes
    doc = schema.calibration(
        "jetrover", robot_doc["urdf_sha256"], robot_doc["joint_offsets_deg"], cams,
        source={"recording": os.path.abspath(a.recording), "take": os.path.abspath(take),
                "last": os.path.abspath(a.last) if a.last else None, "robot": os.path.abspath(a.robot)},
        fit={"tool": "teleop_recon calibrate", "git": _git(), "seconds": round(time.time() - t0, 1),
             "started_utc": started},
        notes=notes or None)
    schema.write(doc, a.out)
    pair = compare_femtos(a, take, cams, log)
    if pair is not None:
        doc["femto_pair"] = pair
        doc["pass"] = schema.overall_pass(doc)
        schema.write(doc, a.out)
    apart = schema.femtos_apart(doc)
    log(f"[calibrate] wrote {a.out}: pass {doc['pass']}, {time.time() - t0:.0f} s")
    femtos_ok = all(_passes(cams[c]["checks"]) for c in rec.femtos()) and not apart
    if apart:
        log(f"[calibrate] STOP: each Femto passed against the arm, but they are apart: {pair['why']}.")
    inconclusive = any(isinstance(v.get("detail"), dict) and v["detail"].get("inconclusive") for v in wchecks.values())
    if not _passes(wchecks) and inconclusive:
        why = next((v["detail"].get("why") for v in wchecks.values()
                    if isinstance(v.get("detail"), dict) and v["detail"].get("why")), None)
        log("[calibrate] WRIST NOT CHECKED: the check was inconclusive"
            + (f" ({why})" if why else " (colour only: the hand-eye rotation spread is too large)")
            + ". Nothing it could see was wrong; the carried mount and offsets are in the file. Record the wrist depth "
              "(front) over holds that view the scene from several directions to check them.")
        return EXIT_WRIST_UNCHECKED if femtos_ok else EXIT_FEMTO
    if not _passes(wchecks):
        bad = ", ".join(f"{k} = {v['value']} (limit {v['threshold']})" for k, v in wchecks.items() if not v["pass"])
        log(f"[calibrate] STOP: the wrist check failed ({bad}). The wrist camera has moved or a joint offset is wrong "
            "(a replaced servo?). The scan cannot use this session; a full robot calibration is a separate session "
            "(docs/adr/0040 amendment 3).")
        return EXIT_WRIST
    if apart:
        return EXIT_FEMTO
    if not doc["pass"]:
        log("[calibrate] STOP: a Femto failed its checks after refitting (see the file's checks).")
        return EXIT_FEMTO
    return 0


def main(argv=None):
    from . import urdf
    ap = argparse.ArgumentParser(prog="python -m teleop_recon calibrate", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--recording", required=True)
    ap.add_argument("--take")
    ap.add_argument("--last")
    ap.add_argument("--robot", default=ROBOT_DEFAULT)
    ap.add_argument("--urdf", default=urdf.URDF)
    ap.add_argument("--out", required=True)
    ap.add_argument("--overlays", help="write overlay pictures (arm outline at each Femto's pose) to this folder")
    a = ap.parse_args(argv)
    try:
        return run(a)
    except SystemExit:
        raise
    except Exception as e:  # a clear one-line failure, non-zero
        print(f"[calibrate] ERROR: {type(e).__name__}: {e}", file=sys.stderr)
        raise


if __name__ == "__main__":
    sys.exit(main())
