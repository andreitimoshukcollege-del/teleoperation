"""The calibration file's schema (robot/recon/CALIBRATION.md): round trip and validation. CPU, no OpenCV."""
import json

import numpy as np
import pytest

from teleop_recon.calib import schema


def _doc():
    T = np.eye(4)
    T[:3, 3] = (0.5, -0.2, 0.4)
    d8 = [0.0] * 8
    fem = schema.camera("femto", "CL8", {
        "color": schema.stream(1280, 720, [600, 600, 640, 360], d8, schema.pose_base(T), "global_ts_us", 0.04),
        "depth": schema.stream(640, 576, [500, 500, 320, 288], d8, schema.pose_base(T), "global_ts_us", 0.04,
                               depth_bias={"s": 1.0, "a_m": 0.0})}, np.eye(4),
        checks={"outline_px": schema.check(1.8, 3.0, True, "px")}, fit={"method": "refit-cold"})
    wr = schema.camera("wrist", "AY3", {
        "color": schema.stream(640, 360, [358.2, 358.2, 318.7, 177.2], d8, schema.pose_link("wrist_link", T),
                               "camerahost_sensed_ns", 0.03, source="camerahost", time_spread_s=0.02,
                               time_method="image motion")}, np.eye(4),
        checks={"wrist_handeye_rot_deg": schema.check(None, 1.5, False, "deg", "inconclusive")}, fit={"method": "checked"})
    return schema.calibration("jetrover", "0" * 64, {m: 0.0 for m in schema.MOTOR_IDS}, {"left": fem, "wrist": wr})


def test_round_trip(tmp_path):
    doc = _doc()
    p = tmp_path / "c.json"
    schema.write(doc, str(p))
    back = schema.read(str(p))
    assert back["cameras"]["wrist"]["streams"]["color"]["time"] == {
        "clock": "camerahost_sensed_ns", "offset_s": 0.03, "spread_s": 0.02, "method": "image motion"}
    assert back["cameras"]["wrist"]["streams"]["color"]["source"] == "camerahost"
    assert back["pass"] is False          # one failing check fails the file
    assert np.allclose(back["cameras"]["left"]["streams"]["depth"]["pose"]["T_base_cam"], _doc()["cameras"]["left"]["streams"]["depth"]["pose"]["T_base_cam"])


def test_pass_only_when_every_check_passes():
    doc = _doc()
    doc["cameras"]["wrist"]["checks"]["wrist_handeye_rot_deg"]["pass"] = True
    assert schema.overall_pass(doc)


@pytest.mark.parametrize("break_it", [
    lambda d: d.update(format="other"),
    lambda d: d["cameras"]["left"].update(kind="phone"),
    lambda d: d["cameras"]["left"]["streams"]["color"]["time"].update(clock="wall"),
    lambda d: d["cameras"]["wrist"]["streams"]["color"].update(source="usb"),
    lambda d: d["cameras"]["left"]["streams"]["color"].update(K=[1, 2, 3]),
    lambda d: d["cameras"]["left"]["streams"]["color"]["pose"].update(T_base_cam=np.eye(3).tolist()),
])
def test_validation_rejects(break_it, tmp_path):
    doc = json.loads(json.dumps(_doc()))
    break_it(doc)
    with pytest.raises(schema.CalibError):
        schema.validate(doc)


def test_offsets_by_slot():
    doc = _doc()
    doc["joint_offsets_deg"]["2"] = -7.174
    off = schema.offsets_rad_by_slot(doc)
    assert off[1] == pytest.approx(np.radians(-7.174))
