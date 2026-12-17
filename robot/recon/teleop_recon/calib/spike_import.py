"""Convert the 2026-12 spike's full calibration (calib2 ALL_kc + calib3 W3) into a teleop-recon-calib file.

    python -m teleop_recon.calib.spike_import --allkc ALL_kc.json --w3 W3.json --recording REC_DIR --out FILE [--with-poses]

Without --with-poses it writes the robot calibration file (no Femto pose, every camera "default"): what
teleop_recon/calib/data/jetrover-robot.json holds. With --with-poses the Femto poses of ALL_kc are kept too (the
2026-12-03 reference the validation compares against, and a --last for a warm start on 12-03).

The spike's models, as written here:
  Femto: T_color_base = dT_color @ Tcd_rigid @ T_depth_base, Tcd_rigid = the factory depth_to_color with row 0 divided by
         its norm s; colour K = K_color_eff (factory fx * s, then calib2's dK); factory colour distortion.
  Wrist: depth T_link_depth = X_depth (ALL_kc); colour T_color_depth = dT_color(W3) @ factory depth_to_color.
"""
import argparse
import json
import os

import numpy as np

from . import schema
from .recording import read_device_calibration, factory_T_color_depth, rigid_T_color_depth
from .geom import inv

URDF_DEFAULT = os.path.join(os.path.dirname(__file__), "..", "..", "..", "jetrover", "urdf", "jetrover.urdf")
FEMTO_TIME_OFFSET_S = 0.040    # the Femto frames match the joint states at frame time + 40 ms (2026-12-01)
WRIST_COLOR_OFFSET_S = -0.0792  # calib3 W3, on the DaBai SDK clock (system_ts_us)
WRIST_DEPTH_OFFSET_S = -0.17    # calib3's default on the SDK clock (ALL_kc's 0.181 s was on the host arrival clock)


def _K4(K):
    K = np.asarray(K, float)
    return [K[0, 0], K[1, 1], K[0, 2], K[1, 2]]


def build(allkc, w3, rec_dir, urdf, with_poses, rec_index=0):
    jo = allkc["joint_offsets_deg"]
    offsets = {"1": jo[0], "2": jo[1], "3": jo[2], "4": jo[3], "5": 0.0, "10": 0.0}
    cams = {}
    for cid in ("left", "right"):
        dev = read_device_calibration(os.path.join(rec_dir, cid, "calibration.json"))
        f = allkc["femto"][cid]
        Tcd = np.asarray(f["dT_color"], float) @ rigid_T_color_depth(dev)[0]
        T_depth_base = np.asarray(f["T_depth_base"][rec_index], float)
        pose_d = schema.pose_base(inv(T_depth_base)) if with_poses else None
        pose_c = schema.pose_base(inv(Tcd @ T_depth_base)) if with_poses else None
        c, d = dev["color"], dev["depth"]
        streams = {
            "color": schema.stream(c["width"], c["height"], _K4(f["K_color_eff"]), c["dist"], pose_c,
                                   "global_ts_us", FEMTO_TIME_OFFSET_S),
            "depth": schema.stream(d["width"], d["height"], _K4(d["K"]), d["dist"], pose_d, "global_ts_us",
                                   FEMTO_TIME_OFFSET_S, depth_bias={"s": f["depth_s"], "a_m": f["depth_a_m"]}),
        }
        cams[cid] = schema.camera("femto", dev["serial"], streams, Tcd,
                                  fit={"method": "checked" if with_poses else "default",
                                       "from": "calib2 ALL_kc" + (f" T_depth_base[{rec_index}]" if with_poses else "")})
    dev = read_device_calibration(os.path.join(rec_dir, "front", "calibration.json"))
    wk = allkc["wrist"]
    X = np.asarray(wk["X_depth"], float)
    Tcd_w = np.asarray(w3["dT_color"], float) @ factory_T_color_depth(dev)
    T_link_color = X @ inv(Tcd_w)
    intr = w3["intr"]
    c, d = dev["color"], dev["depth"]
    streams = {
        "color": schema.stream(c["width"], c["height"], [intr["fx"], intr["fy"], intr["cx"], intr["cy"]],
                               [intr["k1"], intr["k2"], intr["p1"], intr["p2"], intr.get("k3", 0.0), 0, 0, 0],
                               schema.pose_link("wrist_link", T_link_color), "system_ts_us", WRIST_COLOR_OFFSET_S),
        "depth": schema.stream(d["width"], d["height"], _K4(d["K"]), d["dist"], schema.pose_link("wrist_link", X),
                               "system_ts_us", WRIST_DEPTH_OFFSET_S, depth_bias={"s": wk["depth_s"], "a_m": wk["depth_a_m"]}),
    }
    cams["wrist"] = schema.camera("wrist", dev["serial"], streams, Tcd_w,
                                  fit={"method": "default", "from": "calib2 ALL_kc X_depth, calib3 W3 dT_color"})
    return schema.calibration(
        "jetrover", schema.sha256_file(urdf), offsets, cams,
        source={"recording": None, "take": None, "last": None, "robot": None,
                "spike": {"allkc": allkc.get("name"), "w3": w3.get("init"), "device_calibration_from": os.path.basename(rec_dir.rstrip("/"))}},
        fit={"tool": "teleop_recon.calib.spike_import"},
        notes=["2026-12-03 full calibration (recon-swarm calib2 ALL_kc, calib3 W3); calib4 confirmed W4 = W3"])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--allkc", required=True)
    ap.add_argument("--w3", required=True)
    ap.add_argument("--recording", required=True, help="a femto-record folder of the same cameras (for factory values, serials)")
    ap.add_argument("--urdf", default=URDF_DEFAULT)
    ap.add_argument("--out", required=True)
    ap.add_argument("--with-poses", action="store_true")
    ap.add_argument("--rec-index", type=int, default=0)
    a = ap.parse_args(argv)
    doc = build(json.load(open(a.allkc)), json.load(open(a.w3)), a.recording, a.urdf, a.with_poses, a.rec_index)
    schema.write(doc, a.out)
    print(f"wrote {a.out}")


if __name__ == "__main__":
    main()
