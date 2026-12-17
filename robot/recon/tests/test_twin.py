"""The Isaac twin's view takes as build input (twin.py): the calibration written from the take's own camera records,
and the frames and joints read from its sidecars and VQ records."""
import json
import os

import cv2
import numpy as np

from teleop_recon import twin
from teleop_recon.calib_io import load_rig
from teleop_recon.geom import inv
from teleop_recon.inputs import load_frames

TPS = 1_000_000_000


def _take(tmp_path, n=6):
    take = tmp_path / "20261201T000000Z-take1"
    side = take / "isaac"
    side.mkdir(parents=True)
    files = {}

    def put(stream, data):
        f = files.setdefault(stream, open(side / f"{stream}.frames", "wb"))
        off = f.tell()
        f.write(data)
        return f"{stream}:{off}:{len(data)}"

    cm = ["CM|left|64|36|50.0|50.0|32.0|18.0|0.02|6.0|1.0|0.5|0.4|1|0|0|0||rgb;depth;mask|base",
          "CM|wrist|64|36|40.0|40.0|32.0|18.0|0.01|6.0|0.1|0.0|0.05|0.5|-0.5|0.5|0.5|wrist_link|rgb;depth|mount"]
    lines, depth = [], {}
    for k in range(n):
        if k == 2:
            lines.append("VW|7|view0|64|36|45.0|45.0|32.0|18.0|0.05|6.0|0.9|0.0|0.8|1|0|0|0|rgb;depth;mask|static|"
                         "1:2:3|1.0||")
            lines.append("VW|8|view1|64|36|45.0|45.0|32.0|18.0|0.05|6.0|0.9|0.0|0.8|1|0|0|0|rgb;depth|moving|"
                         "1:2:3|1.0||")
        ss = 5 * TPS + k * TPS // 10
        parts = []
        for cam in ("left", "wrist") + (("view0", "view1") if k >= 2 else ()):
            rgb = np.full((36, 64, 3), 20 * k, np.uint8)
            d = np.full((36, 64), 1000 + k, np.uint16)
            parts.append(put(f"{cam}.rgb", cv2.imencode(".png", rgb)[1].tobytes()))
            parts.append(put(f"{cam}.depth", cv2.imencode(".png", d)[1].tobytes()))
        lines.append(f"VF|{ss + 1000}|{k}|{ss}||" + ";".join(parts))
        lines.append(f"VQ|{k}|{ss}|base_yaw:{0.1 * k};distal:-1.0;gripper:0.002;gripper_mirror:0.002;proximal:0.2;"
                     f"roll:0.0;wrist:0.3")
    for f in files.values():
        f.close()
    (take / "isaac.jlog").write_text("JSES|1|isaac|1000000000|CLOCK_MONOTONIC|take1\n" + "\n".join(cm + lines) + "\n")
    return str(take)


def test_calibration_from_the_takes_camera_records(tmp_path):
    take = _take(tmp_path)
    out = str(tmp_path / "calib.json")
    C = twin.write_twin_calib(take, out)
    assert set(C["cameras"]) == {"left", "wrist", "view0"}
    assert any("view1" in s and "moving" in s for s in C["notes"])
    rig = load_rig(out)
    L, W = rig.cameras["left"], rig.wrist()
    assert L.fixed and W.id == "wrist" and W.link == "wrist_link" and L.depth is not None
    # USD camera at identity looks down -z with +y up: OpenCV's camera sees base -z as forward, base +y as up (-v)
    T_cb = L.T_color_base()
    P = np.array([1.0 + 0.1, 0.5 + 0.2, 0.4 - 1.0, 1.0])
    c = (T_cb @ P)[:3]
    u, v = (L.color.K @ c / c[2])[:2]
    assert abs(u - (31.5 + 50.0 * 0.1)) < 1e-9 and abs(v - (17.5 - 50.0 * 0.2)) < 1e-9
    assert np.allclose(L.T_depth_base(), T_cb)
    assert rig.meta["robot"] == twin.ROBOT and rig.meta["pass"] is True
    assert np.allclose(rig.offsets_rad, 0)


def test_frames_and_joints_from_the_take(tmp_path):
    take = _take(tmp_path)
    out = str(tmp_path / "calib.json")
    twin.write_twin_calib(take, out)
    rig = load_rig(out)
    frames = {cf.cam.id: cf for cf in load_frames([take], rig, log=lambda *a: None)}
    assert set(frames) == {"left", "wrist", "view0"}
    L, W, V = frames["left"], frames["wrist"], frames["view0"]
    assert len(L.depth_t) == 6 and len(L.color_t) == 6 and len(V.depth_t) == 4   # the view only after its record
    assert np.allclose(np.diff(L.depth_t), 0.1) and abs(L.depth_t[0] - 5.0) < 1e-12
    assert not L.interferes and L.soft_filter_on and L.color_source == "twin"
    d = L.raw_depth([0, 5])
    assert d.dtype == np.uint16 and (d[0] == 1000).all() and (d[1] == 1005).all()
    im = W.color([3])[0]
    assert im.shape == (36, 64, 3) and (im == 60).all()
    assert np.allclose(W.qc[:, 0], 0.1 * np.arange(6)) and np.allclose(W.qc[:, 5], 0.002)
    assert np.allclose(W.qd[:, 1:4], [0.2, -1.0, 0.3])
    assert W.wall_off_color is None   # no session.json in the synthetic take
