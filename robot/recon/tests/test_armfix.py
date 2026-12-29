"""The arm camera's common pose correction (armfix.py) on a painted table with two boxes: two fixed cameras with exact
poses, and a camera on a two-joint arm whose readings are off by a known yaw and shoulder angle."""
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

import synth
from teleop_recon import armfix, build, raster
from teleop_recon.calib_io import CamCal, Intr
from teleop_recon.geom import inv, look_at, rot
from teleop_recon.prim import PinView

ERR = np.radians([3.8, 4.5])                 # what must be added to the readings
KA, WA, HA = np.array([[260.0, 0, 159.5], [0, 260.0, 119.5], [0, 0, 1]]), 320, 240
KF, WF, HF = np.array([[420.0, 0, 239.5], [0, 420.0, 179.5], [0, 0, 1]]), 480, 360
KD, WD, HD = np.array([[140.0, 0, 79.5], [0, 140.0, 59.5], [0, 0, 1]]), 160, 120
INSIDE = lambda P: (P[:, 0] > 0.1) & (P[:, 0] < 0.7) & (np.abs(P[:, 1]) < 0.4)


class Arm:
    def link_transforms(self, q):
        T = np.eye(4)
        T[:3, :3] = rot((0, 0, 1), q[0]) @ rot((0, 1, 0), q[1])
        return {"tip": T}


def scene(paint=None):
    parts = [synth.plane(), synth.box((0.40, 0.03, synth.TABLE_Z), (0.16, 0.12, 0.06), yaw=0.3),
             synth.box((0.38, 0.17, synth.TABLE_Z), (0.05, 0.06, 0.04))]
    n, Vs, Fs = 0, [], []
    for V, F in parts:
        Vs.append(V), Fs.append(F + n)
        n += len(V)
    rng = np.random.default_rng(3)
    tex = cv2.GaussianBlur(rng.integers(0, 255, (400, 400, 3)).astype(np.uint8), (0, 0), 1.6)
    return np.vstack(Vs), np.vstack(Fs), cv2.normalize(tex, None, 0, 255, cv2.NORM_MINMAX) if paint is None else paint


def picture(sc, T, K, w, h):
    V, F, tex = sc
    d = raster.render(V, F, T, K, w, h)[0][0].cpu().numpy()
    v, u = np.nonzero(d > 0)
    P = armfix.lift(K, T, np.stack([u, v], 1), d[v, u])
    m = np.zeros((h, w, 2), np.float32)
    m[v, u] = np.stack([(P[:, 0] + 0.1) / 0.0025, (P[:, 1] + 0.5 + 0.5 * P[:, 2]) / 0.0025], 1)     # 2.5 mm a spot
    im = cv2.remap(tex, m[..., 0], m[..., 1], cv2.INTER_LINEAR)
    im[d <= 0] = 0
    return im, d


def fixed(sc, eye, shift=(0, 0, 0)):
    """A fixed camera's Plate; shift: how far (m, or a 4x4 movement) its calibration puts it from where it is."""
    T = look_at(eye, (0.40, 0.05, synth.TABLE_Z))
    med = picture(sc, T, KD, WD, HD)[1].astype(np.float32)
    im = picture(sc, T, KF, WF, HF)[0]
    M = np.eye(4) if np.ndim(shift) == 1 else np.asarray(shift)
    M[:3, 3] += shift if np.ndim(shift) == 1 else 0
    Tc = T @ inv(M)
    return armfix.Plate(dict(img=im, valid=np.ones((HF, WF), bool), K=KF, T=Tc, w=WF, h=HF),
                        PinView("d", "d", KD, Tc, WD, HD), med, INSIDE)


def arm_frames(sc, err=ERR, n=8, wrong=None):
    robot = Arm()
    Tl = inv(look_at((0.22, 0.0, 0.18), (0.42, 0.05, synth.TABLE_Z)))
    cam = CamCal("wrist", "w", Intr(KA, np.zeros(5), WA, HA), np.eye(4), link="tip", T_link_color=Tl)
    keys = []
    for j in range(n):
        q = np.array([-0.12 + 0.24 * j / (n - 1), 0.06 * np.sin(2.0 * j), 0, 0, 0, 0])
        true = armfix.moved(q, err + (np.radians([5.0, 0]) if j == wrong else 0))
        im = picture(sc, cam.T_color_base(robot.link_transforms(true)["tip"]), KA, WA, HA)[0]
        keys.append(dict(name=f"wrist k{j:02d}", img=im, valid=np.ones((HA, WA), bool), K=KA, w=WA, h=HA, q=q, cam=cam,
                         joint_speed=0.0, T=cam.T_color_base(robot.link_transforms(q)["tip"])))
    return robot, keys


@pytest.fixture(scope="module")
def painted():
    return scene()


@pytest.fixture(scope="module")
def plates(painted):
    return dict(left=fixed(painted, (0.1, 0.45, 0.30)), right=fixed(painted, (0.1, -0.40, 0.30)))


def test_common_error_is_found_and_a_wrong_and_a_fast_frame_are_marked(painted, plates):
    robot, keys = arm_frames(painted, wrong=5)
    keys[2]["joint_speed"] = np.radians(80)
    read = [k["T"].copy() for k in keys]
    s = armfix.correct(keys, plates, robot)
    assert s["state"] == "corrected" and s["raw_mm"] > 15
    assert abs(s["yaw_deg"] - 3.8) < 0.4 and abs(s["shoulder_deg"] - 4.5) < 0.4
    assert s["held_out_mm"] < 3
    assert [k["pose_ok"] for k in keys] == [True, True, False, True, True, False, True, True]
    assert keys[5]["pose_residual_mm"] > armfix.BAD_MM and keys[2]["pose_residual_mm"] is None
    again = keys[0]["cam"].T_color_base(robot.link_transforms(keys[0]["q"])["tip"])
    assert np.allclose(keys[0]["T"], again) and not np.allclose(keys[0]["T"], read[0], atol=1e-3)


def test_right_poses_stay_as_read(painted, plates):
    robot, keys = arm_frames(painted, err=np.zeros(2), n=5)
    read = [k["T"].copy() for k in keys]
    s = armfix.correct(keys, plates, robot)
    assert s["state"] == "right as read" and s["raw_mm"] < 3
    assert all(k["pose_ok"] is True and np.array_equal(k["T"], t) for k, t in zip(keys, read))


def test_a_frame_with_nothing_to_match_gets_the_correction_unchecked(painted, plates):
    robot, keys = arm_frames(painted)
    keys[3]["img"] = np.full_like(keys[3]["img"], 90)
    read = keys[3]["T"].copy()
    assert armfix.correct(keys, plates, robot)["state"] == "corrected"
    assert keys[3]["pose_ok"] is None and not np.allclose(keys[3]["T"], read, atol=1e-3)


def test_a_frame_without_joint_readings_is_used_for_nothing(painted, plates):
    robot, keys = arm_frames(painted)
    keys[4]["q"], keys[4]["T"] = np.full(6, np.nan), np.full((4, 4), np.nan)
    s = armfix.correct(keys, plates, robot)
    assert s["state"] == "corrected" and s["without_joints"] == 1
    assert keys[4]["pose_ok"] is False and all(k["pose_ok"] for j, k in enumerate(keys) if j != 4)


def test_a_correction_that_halves_the_error_is_taken(painted, plates, monkeypatch):
    robot, keys = arm_frames(painted)
    monkeypatch.setattr(armfix, "held_out", lambda robot, keys, ev: {
        j: 0.45 * armfix.error_mm(robot, keys[j], ev[j], np.zeros(2)) for j in ev})
    monkeypatch.setattr(armfix, "GOOD_MM", 30.0)
    assert armfix.correct(keys, plates, robot)["state"] == "corrected"


def test_one_spot_is_one_objects_size():
    rng = np.random.default_rng(1)
    cover = rng.uniform([0.30, -0.06, -0.1], [0.40, 0.11, -0.1], (95, 3))         # 2026-12-20: the top book's cover
    far = np.array([[0.55, 0.30, -0.18]])
    ev = lambda n: {0: dict(left=(None, cover[:50])), 1: dict(left=(None, cover[50:]), right=(None, np.repeat(far, n, 0)))}
    assert armfix.one_spot(ev(5)) is True and armfix.one_spot(ev(30)) is False


@pytest.mark.parametrize("radius,one", [(0.12, False), (1.0, True)])
def test_a_correction_resting_on_one_spot_says_so(painted, plates, monkeypatch, radius, one):
    monkeypatch.setattr(armfix, "SPOT_M", radius)
    robot, keys = arm_frames(painted)
    lines = []
    s = armfix.correct(keys, plates, robot, log=lines.append)
    assert s["state"] == "corrected" and s["one_spot"] is one and ("one spot" in lines[-1]) is one


@pytest.mark.parametrize("case", ["plain", "apart", "one blind"])
def test_left_out_without_evidence_or_with_fixed_cameras_apart(painted, plates, case):
    sc = scene(np.full((400, 400, 3), 120, np.uint8)) if case == "plain" else painted
    robot, keys = arm_frames(sc)
    if case == "apart":
        plates = dict(plates, right=fixed(painted, (0.1, -0.40, 0.30), shift=(0.03, 0.02, 0.0)))
    if case == "one blind":        # the other one agrees with itself, right or wrong
        plates = dict(plates, right=fixed(scene(np.full((400, 400, 3), 120, np.uint8)), (0.1, -0.40, 0.30)))
    read = [k["T"].copy() for k in keys]
    s = armfix.correct(keys, plates, robot)
    assert s["state"] == "left out" and s["why"]
    assert all(k["pose_ok"] is False and np.array_equal(k["T"], t) for k, t in zip(keys, read))


def test_a_frame_is_as_wrong_as_the_fixed_camera_it_agrees_with_least():
    robot, cam = Arm(), CamCal("wrist", "w", Intr(KA, np.zeros(5), WA, HA), np.eye(4), link="tip", T_link_color=np.eye(4))
    X = np.array([[0.0, 0, 1], [0.1, 0, 1], [0, 0.1, 1]])
    uv = X[:, :2] * 260 + [159.5, 119.5]
    k = dict(K=KA, q=np.zeros(6), cam=cam)
    assert abs(armfix.error_mm(robot, k, dict(left=(uv, X), right=(uv + [2.6, 0], X)), np.zeros(2)) - 10) < 1e-6


def test_a_frame_no_pose_can_be_computed_from_is_no_evidence(painted, plates, monkeypatch):
    def fails(*a, **kw):
        raise cv2.error("degenerate")
    robot, keys = arm_frames(painted, n=4)
    monkeypatch.setattr(armfix.cv2, "solvePnPRansac", fails)
    assert armfix.correct(keys, plates, robot)["state"] == "left out"


def bare(keys, mode="wrist+fixed"):
    b = build.Build.__new__(build.Build)
    b.keys, b.plate, b.median_depth, b.mode, b.scores, b.debug, b.log = keys, {}, {}, mode, {}, None, print
    b.calib_notes = []
    b.rig, b.frames, b.plane, b.robot = SimpleNamespace(meta={}), [], (np.array([0, 0, 1.0]), -synth.TABLE_Z), None
    return b


def test_build_uses_no_wrong_frame_and_is_a_fixed_build_without_any(monkeypatch):
    k = lambda ok: dict(name="wrist", img=None, valid=None, K=None, T=None, w=1, h=1, pose_ok=ok)
    b = bare([k(True), k(False), k(None)])
    assert [v["pose_ok"] for v in b.views()] == [True, None]
    b = bare([k(None), k(None)])
    b.plate, b.median_depth = {"left": {}}, {"left": (None, None)}
    monkeypatch.setattr(armfix, "Plate", lambda *a: None)
    monkeypatch.setattr(armfix, "correct", lambda keys, *a, **kw: [x.update(pose_ok=False) for x in keys] and dict(state="left out", why="x"))
    b.arm_fix()
    assert b.mode == "fixed" and b.scores["arm_camera"]["state"] == "left out"
    assert len(b.calib_notes) == 1
    b.plate = {}
    assert b.views() == []


def test_build_notes_a_correction_resting_on_one_object(monkeypatch):
    b = bare([dict(name="wrist", pose_ok=True, T=None)])
    b.plate, b.median_depth = {"left": {}}, {"left": (None, None)}
    b._key_valid = lambda k: None
    monkeypatch.setattr(armfix, "Plate", lambda *a: None)
    monkeypatch.setattr(armfix, "correct", lambda *a, **kw: dict(state="corrected", one_spot=True))
    b.arm_fix()
    assert len(b.calib_notes) == 1 and "one spot" in b.calib_notes[0]


@pytest.mark.parametrize("later", [(), ("depth that was refused",)])
def test_pictures_that_contradict_the_fixed_cameras_after_their_own_solve_go_back(monkeypatch, later):
    """armplace's places are judged like all others; where they fail, the one correction of the joints is tried as without them."""
    b = bare([dict(name="wrist", pose_ok=True, T="read", valid="read")])
    b.plate, b.median_depth, b._key_valid = {"left": {}}, {"left": (None, None)}, lambda k: k["T"]
    b.arm_later = later
    monkeypatch.setattr(armfix, "Plate", lambda *a: None)
    b.keys_from_pictures = lambda plates: [k.update(T="moved", move=1, depth_ok=True) for k in b.keys] and setattr(b, "arm_line", [dict(scores={"tied": 9})]) is None
    asked = []
    monkeypatch.setattr(armfix, "correct", lambda keys, *a, by, **kw: asked.append((by, dict(keys[0]))) or dict(state=states.pop(0), why="x"))
    states = ["left out", "corrected"]
    b.log = lambda x: None
    b.arm_fix()
    assert [(by, k["T"], "move" in k) for by, k in asked] == [("pictures", "moved", True), ("depth", "read", False)]
    assert b.scores["arm_camera"]["state"] == "corrected" and b.arm_line is None and b.keys[0]["valid"] == "read"
    states = ["right as read"]
    b.arm_fix()
    assert b.scores["arm_camera"]["by_pictures"] == {"tied": 9} and b.keys[0]["T"] == "moved"


def test_no_arm_frames_nothing_happens(monkeypatch):
    monkeypatch.setattr(armfix, "correct", lambda *a, **kw: pytest.fail("ran"))
    b = bare([], "fixed")
    b.plate, b.median_depth = {"left": {}}, {"left": (None, None)}
    b.arm_fix()
    assert b.mode == "fixed" and b.scores == {}
