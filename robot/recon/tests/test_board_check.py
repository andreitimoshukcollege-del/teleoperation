"""femto-board-check on rendered boards: what it measures, and that nothing it cannot measure passes."""
import json
import os

import cv2
import numpy as np
import pytest

from teleop_recon.calib import board_check as bc, schema
from teleop_recon.calib.geom import inv, look_at, rodrigues

W, H = 1280, 720
K4 = [745.0, 745.0, 640.0, 360.0]
K = np.array([[K4[0], 0, K4[2]], [0, K4[1], K4[3]], [0, 0, 1.0]])
POSES = {"left": inv(look_at((-0.22, 0.57, 0.35), (0.35, 0.0, -0.15))), "right": inv(look_at((0.92, -0.57, 0.35), (0.35, 0.0, -0.15)))}
# Tilted little: from under about 20 to 25 deg above its surface a Femto does not find this board
PLACES = [((0.36, 0.0, -0.19), (0, 0, 0)), ((0.33, 0.06, -0.05), (8, 0, 25)), ((0.40, -0.06, -0.10), (0, -8, -10))]


def turn(deg, axis, about):
    T = np.eye(4)
    T[:3, :3] = rodrigues(np.radians(deg) * np.eye(3)["xyz".index(axis)])
    T[:3, 3] = about - T[:3, :3] @ about
    return T


def board_pose(centre, rot_deg):
    T = np.eye(4)
    T[:3, :3] = rodrigues(np.radians(np.asarray(rot_deg, float))) @ np.diag([1.0, -1.0, -1.0])   # the printed side up
    T[:3, 3] = np.asarray(centre) - T[:3, :3] @ [0.098, 0.126, 0]
    return T


def picture(T_cam_board):
    """The board as a camera sees it (None: not there), on grey."""
    out = np.full((H, W), 110, np.uint8)
    if T_cam_board is not None:
        s = 3000.0                                            # printed pixels per metre
        art = bc.load_board().generateImage((int(0.196 * s), int(0.252 * s)))
        P = K @ T_cam_board[:3][:, [0, 1, 3]] @ np.array([[1 / s, 0, 0], [0, 1 / s, 0], [0, 0, 1.0]])
        big = cv2.warpPerspective(art, np.diag([3.0, 3.0, 1.0]) @ P, (3 * W, 3 * H), flags=cv2.INTER_AREA, borderValue=110)
        out = cv2.resize(big, (W, H), interpolation=cv2.INTER_AREA)
    return out


def depth_picture(T_cam_board):
    """uint16 mm, as the Femto writes it: the board's plane, wide enough for the board."""
    u, v = np.meshgrid(np.arange(W), np.arange(H))
    ray = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones(u.shape)], -1)
    n = T_cam_board[:3, 2]
    z = (n @ T_cam_board[:3, 3]) / (ray @ n)
    return np.where((z > 0.2) & (z < 3), np.round(1000 * z), 0).astype(np.uint16)


def session(root, places=PLACES, hidden=(), moved=None, depth=True):
    """femto-record folders of the places. hidden: (place, camera) without a board; moved: (place, T) shifts the board
    between the two cameras' pictures."""
    recs = []
    rng = np.random.default_rng(0)
    for i, p in enumerate(places):
        rec = os.path.join(root, f"20260101T00000{i}Z-board{i + 1}")
        for c, A in POSES.items():
            os.makedirs(os.path.join(rec, c, "color"))
            json.dump({"serial": "SYN" + c}, open(os.path.join(rec, c, "calibration.json"), "w"))
            B = board_pose(*p)
            if moved and moved[0] == i and c == "right":
                B = moved[1] @ B
            im = picture(None if (i, c) in hidden else inv(A) @ B)
            if depth:
                os.makedirs(os.path.join(rec, c, "depth"))
                cv2.imwrite(os.path.join(rec, c, "depth", "000000.png"), depth_picture(inv(A) @ B))
            for f in range(3):
                cv2.imwrite(os.path.join(rec, c, "color", f"{f:06d}.jpg"), np.clip(im + rng.normal(0, 2, im.shape), 0, 255).astype(np.uint8))
        recs.append(rec)
    return recs


def calibration(path, right=np.eye(4)):
    """The true poses, the right one moved by `right` (base -> base)."""
    cams = {}
    for c, A in POSES.items():
        pose = schema.pose_base((right if c == "right" else np.eye(4)) @ A)
        st = schema.stream(W, H, K4, [0.0] * 8, pose, "global_ts_us", 0.0)
        cams[c] = schema.camera("femto", "SYN" + c, {"color": st, "depth": dict(st, depth_bias={"s": 1.0, "a_m": 0.0})}, np.eye(4))
    schema.write(schema.calibration("jetrover", "0" * 64, {m: 0.0 for m in schema.MOTOR_IDS}, cams, fit={"tool": "synthetic"}), path)
    return path


@pytest.fixture(scope="module")
def recs(tmp_path_factory):
    return session(str(tmp_path_factory.mktemp("boards")))


def run(recs, tmp_path, right=np.eye(4), extra=()):
    out = str(tmp_path / "result.json")
    code = bc.main(["--calib", calibration(str(tmp_path / "calib.json"), right), "--out", out, *extra, *recs])
    return code, json.load(open(out))["places"] if os.path.exists(out) else None


def test_right_poses_pass(recs, tmp_path):
    code, places = run(recs, tmp_path)
    assert code == 0 and len(places) == 3
    for p in places.values():
        assert p["calibration"][0] < 0.3 and p["calibration"][1] < 3
        assert p["leave_one_out"][0] < 0.3 and p["leave_one_out"][1] < 3


@pytest.mark.parametrize("axis", "xyz")
@pytest.mark.parametrize("deg", (2.0, 4.0))
def test_a_turned_femto_fails_by_its_angle_about_every_axis(recs, tmp_path, axis, deg):
    code, places = run(recs, tmp_path, turn(deg, axis, np.array([0.35, 0.0, -0.19])))
    assert code == bc.EXIT_FAIL
    for p in places.values():
        assert abs(p["calibration"][0] - deg) < 0.3
        assert p["leave_one_out"][0] < 0.3            # the boards still agree with each other: only the calibration is wrong


def test_a_shifted_femto_fails_by_its_distance(recs, tmp_path):
    T = np.eye(4)
    T[0, 3] = 0.015
    code, places = run(recs, tmp_path, T)
    assert code == bc.EXIT_FAIL and all(abs(p["calibration"][1] - 15) < 2 for p in places.values())


def test_a_board_not_found_in_one_femto_is_not_a_pass(tmp_path, capsys):
    code, places = run(session(str(tmp_path / "s"), hidden={(1, "left")}), tmp_path)
    assert code == bc.EXIT_CANNOT_TELL and "not found in both" in capsys.readouterr().out
    assert "calibration" not in places["20260101T000001Z-board2"]


def test_a_wrong_board_file_fails_and_says_the_size(recs, tmp_path, capsys):
    spec = json.load(open(bc.BOARD_DEFAULT))
    spec.update(square_m=0.0333, marker_m=0.025)            # the 28 mm board, said to be a larger one
    other = str(tmp_path / "larger.json")
    json.dump(spec, open(other, "w"))
    code, places = run(recs, tmp_path, extra=("--board", other))
    out = capsys.readouterr().out
    assert code == bc.EXIT_FAIL and "squares measure 28.0 mm" in out and "squares of 33.3 mm" in out and "larger.json" in out
    assert all(abs(p[c]["size_ratio"] - 0.028 / 0.0333) < 0.01 for p in places.values() for c in bc.CAMERAS)


def test_a_board_whose_size_is_not_measured_is_not_a_pass(tmp_path, capsys):
    code, _ = run(session(str(tmp_path / "s"), depth=False), tmp_path)
    assert code == bc.EXIT_CANNOT_TELL and "size is not checked" in capsys.readouterr().out


def test_one_place_is_not_a_pass(recs, tmp_path):
    assert run(recs[:1], tmp_path)[0] == bc.EXIT_CANNOT_TELL


def test_a_board_that_moved_between_the_femtos_fails_leave_one_out(tmp_path):
    code, places = run(session(str(tmp_path / "s"), moved=(2, turn(3.0, "z", np.array([0.40, -0.06, -0.10])))), tmp_path)
    assert code == bc.EXIT_FAIL and places["20260101T000002Z-board3"]["leave_one_out"][0] > 1


def test_another_femto_or_a_missing_folder_is_an_error(recs, tmp_path):
    cal = calibration(str(tmp_path / "calib.json"))
    doc = json.load(open(cal))
    doc["cameras"]["left"]["serial"] = "OTHER"
    json.dump(doc, open(cal, "w"))
    assert bc.main(["--calib", cal, *recs]) == 1
    assert bc.main(["--calib", calibration(cal), str(tmp_path / "none")]) == 1
