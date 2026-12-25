"""The calibration reader (robot/recon/CALIBRATION.md, version 1) and the input readers the 2026-12-15 data needs:
CameraHost colour inside a take, and joints.txt for a recording made with the arm still."""
import json
import os

import cv2
import numpy as np
import pytest

from teleop_recon import calib_io
from teleop_recon.calib_io import CalibError, Intr, load_rig, rig_from_dict, stream_dict
from teleop_recon.geom import inv, look_at
from teleop_recon.recording import ConstJoints, read_camerahost, read_color


def _calib(pass_=True, wrist=True):
    ci = Intr(K=[740.0, 740.0, 639.5, 359.5], dist=np.zeros(8), w=1280, h=720)
    di = Intr(K=[252.0, 252.0, 255.5, 255.5], dist=[0.5, 0.1, 0, 0, 0.01, 0.8, 0.2, 0.03], w=512, h=512)
    T_base_cam = inv(look_at([0.3, 0.9, 0.5], [0.3, 0.0, -0.19]))
    T_cd = np.eye(4)
    T_cd[:3, 3] = [-0.032, 0.0, 0.002]
    cams = {"left": {"kind": "femto", "serial": "X1", "T_color_depth": T_cd.tolist(),
                     "streams": {"color": stream_dict(ci, {"frame": "base", "T_base_cam": T_base_cam.tolist()},
                                                      "global_ts_us", 0.04),
                                 "depth": stream_dict(di, None, "global_ts_us", 0.04, (1.002, -0.003))},
                     "checks": {"arm_outline_px": 1.9}},
            "unposed": {"kind": "femto", "streams": {"color": stream_dict(ci, None, "global_ts_us", 0.0)}}}
    if wrist:
        wi = Intr(K=[460.0, 460.0, 319.5, 179.5], dist=np.zeros(8), w=640, h=360)
        T_link_cam = np.eye(4)
        T_link_cam[:3, 3] = [0.05, 0.0, 0.03]
        cams["front"] = {"kind": "wrist", "streams": {"color": stream_dict(
            wi, {"frame": "link", "link": "wrist_link", "T_link_cam": T_link_cam.tolist()}, "camerahost_sensed_ns", -0.02)}}
    return {"format": "teleop-recon-calib", "version": 1, "created_utc": "2026-12-15T00:00:00Z", "robot": "jetrover",
            "urdf_sha256": calib_io.sha256_file(calib_io.REPO_URDF), "pass": pass_,
            "joint_offsets_deg": {"1": 2.0, "2": -7.0, "3": 0.0, "4": -0.5}, "cameras": cams}


def test_rig_reads_the_schema():
    rig = rig_from_dict(_calib())
    assert set(rig.cameras) == {"left", "front"} and rig.skipped == ["unposed"]
    L = rig.cameras["left"]
    assert L.fixed and L.clock_color == "global" and abs(L.t_depth - 0.04) < 1e-12
    assert abs(L.depth_scale - 1.002) < 1e-12 and abs(L.depth_offset_m + 0.003) < 1e-12
    assert np.allclose(L.T_depth_base(), inv(L.T_color_depth) @ L.T_color_base())
    W = rig.wrist()
    assert W.id == "front" and W.depth is None and W.clock_color == "capture" and W.link == "wrist_link"
    assert np.allclose(np.degrees(rig.offsets_rad), [2.0, -7.0, 0.0, -0.5, 0, 0])
    T_bl = np.eye(4)
    T_bl[:3, 3] = [0.1, 0.2, 0.3]
    assert np.allclose(inv(W.T_color_base(T_bl))[:3, 3], [0.15, 0.2, 0.33])


def test_rig_refuses():
    with pytest.raises(CalibError, match="did not pass"):
        rig_from_dict(_calib(pass_=False))
    assert rig_from_dict(_calib(pass_=False), allow_failed=True).meta["pass"] is False
    c = _calib()
    c["urdf_sha256"] = "0" * 64
    with pytest.raises(CalibError, match="another URDF"):
        rig_from_dict(c)
    c = _calib()
    c["joint_offsets_deg"]["7"] = 1.0
    with pytest.raises(CalibError, match="unknown motor"):
        rig_from_dict(c)
    c = _calib()
    c["cameras"]["left"]["streams"]["color"]["pose"]["T_base_cam"][0][0] = 2.0
    with pytest.raises(CalibError, match="rigid"):
        rig_from_dict(c)
    c = _calib()
    c["format"] = "something-else"
    with pytest.raises(CalibError):
        rig_from_dict(c)


def test_the_scan_builds_after_an_inconclusive_wrist_check():
    """calibrate's exit 4 is a note (docs/recon-scan-delivery.md), but the wrist's unchecked figures make the file's `pass`
    false, and the build refuses such a file without --allow-failed-calib: recon-run.sh has to pass it for 4 as for 2."""
    with pytest.raises(CalibError, match="allow-failed-calib"):
        rig_from_dict(_calib(pass_=False))
    assert rig_from_dict(_calib(pass_=False), allow_failed=True)
    script = open(os.path.join(os.path.dirname(__file__), "..", "recon-run.sh")).read()
    cases = script.split("case $crc in", 1)[1].split("esac", 1)[0].splitlines()
    for code in ("2)", "4)"):
        line = next(x for x in cases if x.strip().startswith(code))
        assert "--allow-failed-calib" in line, line


def test_load_rig_file(tmp_path):
    p = tmp_path / "calib.json"
    p.write_text(json.dumps(_calib(wrist=False)))
    rig = load_rig(str(p))
    assert rig.wrist() is None and list(rig.cameras) == ["left"]


def test_camerahost_frames(tmp_path):
    take = tmp_path / "take001"
    (take / "camera").mkdir(parents=True)
    blobs, off, rows = [], 0, []
    for k in range(3):
        img = np.full((36, 64, 3), 40 * k + 20, np.uint8)
        ok, buf = cv2.imencode(".jpg", img)
        b = buf.tobytes()
        blobs.append(b)
        rows.append(f"VF|{1000 + k}|{k}|{(5 + k) * 1_000_000_000 + 33_000_000}|0|front.rgb:{off}:{len(b)}")
        off += len(b)
    (take / "camera" / "front.rgb.frames").write_bytes(b"".join(blobs))
    (take / "camera.jlog").write_text("JSES|1|camera|1000000000|CLOCK_MONOTONIC|x\nCM|front|64|36\n" + "\n".join(rows) + "\n")
    st, size = read_camerahost(str(take))
    assert size == (64, 36) and len(st) == 3
    assert np.allclose(st.t, [5.033, 6.033, 7.033])
    im = read_color(st.paths[2])
    assert im.shape == (36, 64, 3) and abs(int(im[10, 10, 0]) - 100) <= 3
    assert read_camerahost(str(tmp_path)) is None


def test_const_joints(tmp_path):
    p = tmp_path / "joints.txt"
    p.write_text("robot: x\n motor   sensed      last       min       max\n"
                 "     1      yes   -0.0293   -0.0335   -0.0251\n     2      yes    1.5623    1.5623    1.5665\n"
                 "     3      yes   -1.4032   -1.4116   -1.3991\n     4      yes   -1.8975   -1.8975   -1.8891\n"
                 "     5      yes    0.0963    0.0963    0.0963\n    10      yes    0.9868    0.9868    0.9868\n")
    J = ConstJoints(str(p))
    q = J(np.array([0.0, 1e6]))
    assert q.shape == (2, 6) and np.allclose(q[1], [-0.0293, 1.5623, -1.4032, -1.8975, 0.0963, 0.9868])
    assert J.covered(np.arange(4)).all() and (J.speed(np.arange(3)) == 0).all()


def test_failed_checks_lists_only_the_checks_that_did_not_pass():
    from teleop_recon.build import failed_checks
    checks = {"left": {"arm_outline_px": dict(value=4.83, threshold=3.0, compare="<=", unit="px", **{"pass": False}),
                       "arm_depth_mm": dict(value=5.8, threshold=8.0, compare="<=", unit="mm", **{"pass": True})},
              "right": {"arm_depth_mm": dict(value=9.37, threshold=8.0, compare="<=", unit="mm", **{"pass": False})},
              "wrist": {}}
    f = failed_checks(checks)
    assert [(c["camera"], c["check"], c["value"]) for c in f] == [("left", "arm_outline_px", 4.83),
                                                                    ("right", "arm_depth_mm", 9.37)]
    assert failed_checks(None) == []
