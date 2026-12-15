"""The 2026-12-03 calibration as a teleop-recon-calib v1 file (until S0-calib's calibration replaces it).

Femto Bolts and joint offsets: calib2 ALL_kc (one depth pose per Femto, tied across the three recordings; depth bias
d -> s d + a; a fitted colour correction dT_color on the rigid part of the factory depth-to-colour transform; the
calibrated colour K is applied to images undistorted with the factory K). Wrist DaBai: calib3 W3 (ALL_kc's X_depth,
W3's dT_color on the factory depth-to-colour, factory intrinsics, colour lag 0.0792 s and depth lag 0.17 s on the SDK
clock). Femto frames match the joint states 40 ms after their exposure.

    python -m teleop_recon calib-from-1203 --all-kc ALL_kc.json --wrist W3.json --recording REC_DIR --out calib.json
"""
import json
import numpy as np

from .calib_io import factory_T_color_depth
from .geom import inv

FEMTO_JOINT_LAG = 0.040


def _rigid_tcd(c):
    """Row 0 of the Femto's factory depth_to_color has a scale (its norm); calib2 divides it out."""
    T = factory_T_color_depth(c).copy()
    s = float(np.linalg.norm(T[0, :3]))
    T[0, :] /= s
    T[3, :] = [0, 0, 0, 1]
    return T


def _kd(c, stream):
    s = c["streams"][stream]
    i, d = s["intrinsic"], s["distortion"]
    return ([i["fx"], i["fy"], i["cx"], i["cy"]], [d.get(k, 0.0) for k in ("k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6")],
            int(s["width"]), int(s["height"]))


def build(all_kc, wrist, factory, femto_index=1, wrist_cam="front", femto_cams=("left", "right")):
    """all_kc, wrist: parsed ALL_kc.json and W3.json; factory: {cam: calibration.json dict} of one recording."""
    cams = {}
    for cam in femto_cams:
        f = all_kc["femto"][cam]
        T_db = np.array(f["T_depth_base"][femto_index] if np.ndim(f["T_depth_base"]) == 3 else f["T_depth_base"], float)
        Tcd = np.array(f["dT_color"], float) @ _rigid_tcd(factory[cam])
        Kf, distf, w, h = _kd(factory[cam], "color")
        Kd, distd, wd, hd = _kd(factory[cam], "depth")
        Kc = np.array(f["K_color_eff"], float)
        cams[cam] = {"kind": "femto", "width": w, "height": h, "K": [Kc[0, 0], Kc[1, 1], Kc[0, 2], Kc[1, 2]],
                     "K_raw": Kf, "distortion": distf,
                     "pose": {"frame": "base_link", "T_base_cam": inv(Tcd @ T_db).tolist()},
                     "T_color_depth": Tcd.tolist(),
                     "depth": {"width": wd, "height": hd, "K": Kd, "distortion": distd, "scale": float(f["depth_s"]),
                               "offset_m": float(f["depth_a_m"])},
                     "time_offset_s": FEMTO_JOINT_LAG, "depth_time_offset_s": FEMTO_JOINT_LAG}
    X = np.array(wrist.get("X_depth", all_kc["wrist"]["X_depth"]), float)
    Tcd = np.array(wrist["dT_color"], float) @ factory_T_color_depth(factory[wrist_cam])
    Kf, distf, w, h = _kd(factory[wrist_cam], "color")
    Kd, distd, wd, hd = _kd(factory[wrist_cam], "depth")
    cams["wrist"] = {"kind": "wrist", "width": w, "height": h, "K": Kf, "distortion": distf,
                     "pose": {"link": "wrist_link", "T_link_cam": (X @ inv(Tcd)).tolist()},
                     "T_color_depth": Tcd.tolist(),
                     "depth": {"width": wd, "height": hd, "K": Kd, "distortion": distd,
                               "scale": float(all_kc["wrist"].get("depth_s", 1.0)),
                               "offset_m": float(all_kc["wrist"].get("depth_a_m", 0.0))},
                     "time_offset_s": -float(wrist["lag"]), "depth_time_offset_s": -float(wrist.get("lag_depth", 0.17)),
                     "recording_dir": wrist_cam}
    off = [float(x) for x in all_kc["joint_offsets_deg"]] + [0.0] * 4
    return {"format": "teleop-recon-calib", "version": 1, "robot": "jetrover", "urdf_sha256": None,
            "joint_offsets_deg": {"1": off[0], "2": off[1], "3": off[2], "4": off[3], "5": 0.0, "10": 0.0},
            "cameras": cams,
            "source": {"adapter": "teleop_recon.calib_1203", "femto": "calib2 ALL_kc", "wrist": "calib3 W3",
                       "femto_index": femto_index},
            "fit": {"note": "2026-12-03 recon swarm calibrations, converted; see calib_1203.py"}}


def main(args):
    import os
    fac = {}
    for cam in ("left", "right", "front"):
        p = os.path.join(args.recording, cam, "calibration.json")
        if os.path.exists(p):
            fac[cam] = json.load(open(p))
    C = build(json.load(open(args.all_kc)), json.load(open(args.wrist)), fac)
    if args.urdf:
        import hashlib
        C["urdf_sha256"] = hashlib.sha256(open(args.urdf, "rb").read()).hexdigest()
    with open(args.out, "w") as f:
        json.dump(C, f, indent=1)
    print("wrote", args.out)
