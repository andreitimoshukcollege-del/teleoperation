"""The scan's joint records: offset_deg from the calibration, profile_zero_deg from the robot profile in force when the
readings were taken. The headset takes each joint's effective zero as profile_zero - offset, so a profile zero written
as 0 shows the whole profile zero as an offset (12-15-new4: proximal +44.1 deg where the real figure was +7.2)."""
import json
import math
import os
from types import SimpleNamespace

import pytest

from teleop_recon.build import REPO_PROFILE, Build, profile_zeros
from teleop_recon.urdf import MOTORS

CAPTURE_PROXIMAL_RAD = -0.64494798      # jetrover.json's proximal zeroOffsetRadians on 2026-12-03 and 2026-12-15


def _profile(tmp_path, proximal_rad=CAPTURE_PROXIMAL_RAD):
    joints = [{"motorId": 1, "role": "BaseYaw"}, {"motorId": 2, "role": "Proximal", "zeroOffsetRadians": proximal_rad},
              {"motorId": 3, "role": "Distal"}, {"motorId": 4, "role": "WristPitch"}, {"motorId": 10, "role": "Gripper"},
              {"motorId": 5, "role": "WristRoll"}]
    p = tmp_path / "profile.json"
    p.write_text(json.dumps({"name": "test", "joints": joints}))
    return str(p)


def _joints(zeros, offsets):
    return Build.joints(SimpleNamespace(profile_zeros=zeros, rig=SimpleNamespace(offsets_deg_by_motor=offsets)))


def test_joint_records_carry_the_capture_profile_zero(tmp_path):
    offsets = {"2": 7.2, "3": -1.5}
    rec = {j["motor_id"]: j for j in _joints(profile_zeros(_profile(tmp_path)), offsets)}
    assert sorted(rec) == sorted(MOTORS)
    assert rec[2]["profile_zero_deg"] == pytest.approx(-36.953, abs=1e-3)
    assert rec[2]["offset_deg"] == pytest.approx(7.2)      # the calibration's offset, untouched by the profile
    assert rec[3]["offset_deg"] == pytest.approx(-1.5)
    assert all(rec[m]["profile_zero_deg"] == 0.0 for m in MOTORS if m != 2)


def test_default_profile_is_the_repos_and_is_read():
    assert os.path.isfile(REPO_PROFILE), REPO_PROFILE
    want = {int(j["motorId"]): math.degrees(j.get("zeroOffsetRadians", 0.0))
            for j in json.load(open(REPO_PROFILE))["joints"]}
    got = profile_zeros(REPO_PROFILE)
    assert got == pytest.approx(want)
    assert set(MOTORS) <= set(got)
    assert got[2] != 0.0                                   # the proximal joint has a zero offset in the repo profile


def test_missing_profile_is_an_error_not_zeros(tmp_path):
    with pytest.raises(FileNotFoundError):
        profile_zeros(str(tmp_path / "absent.json"))
    with pytest.raises(FileNotFoundError):                 # before any recording or calibration is read
        Build([str(tmp_path / "rec")], str(tmp_path / "calib.json"), str(tmp_path / "out"),
              profile=str(tmp_path / "absent.json"))
