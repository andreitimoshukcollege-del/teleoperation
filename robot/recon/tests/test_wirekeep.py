"""What a re-scan takes over of the last full scan's cables (wirekeep.py), on a drawn table with two cameras."""
import glob
import json
import os

import cv2
import numpy as np
import pytest

from teleop_recon import wirekeep as wk
from teleop_recon.build import Build
from teleop_recon.prim import PinView
from teleop_recon.wiredepth import along

W, H = 480, 320
K = np.array([[600.0, 0, W / 2], [0, 600.0, H / 2], [0, 0, 1]])
V, F = np.array([[-0.6, -0.6, 0], [0.6, -0.6, 0], [0.6, 0.6, 0], [-0.6, 0.6, 0.0]]), np.array([[0, 1, 2], [0, 2, 3]])
X = np.linspace(-0.2, 0.2, 101)
FLAT = np.c_[X, 0.05 * np.sin(8 * X), 0 * X + 0.003]        # a cable on the table
OWN = np.c_[X, 0 * X - 0.15, 0 * X + 0.003]                 # another, 15 cm away, that the re-scan finds itself


def camera(x, y):
    C = np.array([x, y, 0.6])
    z = -C / np.linalg.norm(C)
    right = np.cross(z, [0, 0, 1.0])
    right /= np.linalg.norm(right)
    R = np.array([right, np.cross(z, right), z])
    return np.r_[np.c_[R, -R @ C], [[0, 0, 0, 1]]]


CAMERAS = dict(left=camera(0.1, 0.5), right=camera(0.1, -0.5))


def cable(P, k=0, **more):
    return dict(dict(id=k, P=np.round(P, 6).tolist(), r=0.003, cls=[0] * len(P), sd=[0.001] * len(P), colour=[[40, 40, 45]] * len(P),
                     views=[], sure=True), **more)


def drawn(img, P, T, grey=42):
    Y = P @ T[:3, :3].T + T[:3, 3]
    q = (Y @ K.T)[:, :2] / Y[:, 2:]
    cv2.polylines(img, [np.int32(np.round(q * 16))], False, (grey,) * 3, 4, cv2.LINE_AA, 4)


class Said:
    arm, missing, lost = [], [], []

    def __init__(self, found):
        self.found = found

    def give(self, state, places):
        pass

    def take(self, places):
        if self.found is None:
            raise RuntimeError("its process died")
        return dict(wires=[dict(w) for w in self.found]), []


def scan(tmp_path, found, seen, full=False, right=None, before=None, light=1, shift=0, calib="a"):
    """A build whose own cables are `found` and whose pictures show the cables `seen`, the right one those of `right`, if given, from cameras `shift` m aside;
    before: (its corners, metres in front of the table) of a plate that hides part of it. Returns it with the cables of its scan."""
    b, at = Build.__new__(Build), np.stack(np.meshgrid(np.arange(W), np.arange(H)), -1)
    b.plate, b.median_depth = {}, {}
    for c, T in CAMERAS.items():
        C, ray = -T[:3, :3].T @ T[:3, 3], np.concatenate([(at - K[:2, 2]) / 600, np.ones((H, W, 1))], 2) @ T[:3, :3]
        z, img = -C[2] / np.minimum(ray[..., 2], -1e-6), np.full((H, W, 3), 160, np.uint8)
        for P in seen if c == "left" or right is None else right:
            drawn(img, P, T)
        if before is not None:
            m = before(C + z[..., None] * ray)
            img[m], z = 160, np.where(m, z - 0.1, z)
        v = dict(img=np.uint8(img * light), valid=np.ones((H, W), bool))
        b.plate[c] = dict(v, K=K, T=T + shift * np.eye(4)[:1].T @ np.eye(4)[3:], w=W, h=H, bare=v)
        b.median_depth[c] = PinView(f"{c} depth", c, K, b.plate[c]["T"], W, H), np.where(z < 2, z, 0).astype(np.float32)
    b.plane, b.V, b.F, b.debug = (np.array([0, 0, 1.0]), 0.0), V, F, str(tmp_path)
    b.keys, b.arm_pictures, b.arm_line, b.wires = [], "pictures" if full else None, [dict(line=None)], True
    b.scores, b.warnings, b.said, b.registration = {}, [], [], {}
    b.log = b.said.append
    b.pair_dir, b.calib_path = str(tmp_path / "pair"), str(tmp_path / f"{calib}.json")
    (tmp_path / f"{calib}.json").write_text(calib)
    b.views = lambda: []
    b.wire_step = Said(found)
    b.give_wires()
    b.take_wires()
    return b, (b.wire_file["wires"] if b.tubes else [])


def over(wires):
    return [w for w in wires if w.get("kept")]


def length(wires):
    return sum(along(np.array(w["P"]))[-1] for w in wires)


def stored(tmp_path):
    """The kept cables' file."""
    f, = glob.glob(str(tmp_path / "pair" / "*"))
    return f


def test_a_cable_that_still_lies_there_is_taken_over_and_named(tmp_path):
    scan(tmp_path, [cable(FLAT), cable(OWN, 1)], [FLAT, OWN], full=True)
    b, wires = scan(tmp_path, [cable(OWN)], [FLAT, OWN])
    assert len(wires) == 2 and length(over(wires)) == pytest.approx(length([cable(FLAT)]), rel=0.03)
    assert b.scores["wires"]["taken_over_m"] > 0.4 and [w.get("taken_over") for w in b.wire_part["meta"]["wires"]] == [None, True]
    assert json.load(open(tmp_path / "wires.json"))["wires"][1]["kept"] and any("taken over" in s for s in b.said) and not b.warnings


@pytest.mark.parametrize("to", [(0, 0.015, 0), (0, -0.05, 0)])
def test_a_cable_that_has_moved_is_not(tmp_path, to):
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    assert not over(scan(tmp_path, [cable(OWN)], [FLAT + to, OWN])[1])


def test_a_cable_most_of_which_lies_1_cm_aside_has_moved_all_of_it(tmp_path):
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    now = FLAT + np.c_[0 * X, 0.01 * np.clip((X + 0.08) / 0.04, 0, 1), 0 * X]
    assert not over(scan(tmp_path, [cable(OWN)], [now, OWN])[1])


@pytest.mark.parametrize("light, n", [(0.8, 1), (1.2, 1)])
def test_other_light_changes_nothing(tmp_path, light, n):
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    assert len(over(scan(tmp_path, [cable(OWN)], [FLAT, OWN], light=light)[1])) == n


def test_a_cable_that_one_camera_shows_moved_is_not_whatever_the_other_shows(tmp_path):
    """One in the air that has moved towards a camera looks the same to it."""
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    assert not over(scan(tmp_path, [cable(OWN)], [FLAT, OWN], right=[FLAT + [0, 0.02, 0], OWN])[1])


def test_a_cable_that_no_picture_shows_is_not(tmp_path):
    scan(tmp_path, [cable(FLAT)], [], full=True)
    assert not over(scan(tmp_path, [cable(OWN)], [OWN])[1])


@pytest.mark.parametrize("wide, stays", [(0.05, 0.4), (2, 0.29)])
@pytest.mark.parametrize("still", [True, False])
def test_what_a_thing_hides_comes_along_beside_what_is_unchanged(tmp_path, wide, stays, still):
    """All of it between two such stretches, 8 cm of it beyond the last one; also if the thing is gone since."""
    before = lambda G: (G[..., 0] > 0) & (G[..., 0] < wide)
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True, before=before)
    got = over(scan(tmp_path, [cable(OWN)], [FLAT, OWN], before=before if still else None)[1])
    assert len(got) == 1 and np.ptp(np.array(got[0]["P"])[:, 0]) == pytest.approx(stays, abs=0.02)


def test_a_stretch_too_faint_to_judge_comes_along_beside_what_is_unchanged(tmp_path):
    scan(tmp_path, [cable(FLAT)], [FLAT[X < 0.1]], full=True)
    got = over(scan(tmp_path, [cable(OWN)], [FLAT[X < 0.1], OWN])[1])
    assert len(got) == 1 and max(p[0] for p in got[0]["P"]) > 0.15


def test_a_guess_at_a_kept_cable_that_is_elsewhere_in_space_goes(tmp_path):
    C = -CAMERAS["left"][:3, :3].T @ CAMERAS["left"][:3, 3]
    guess = C + (FLAT - C) * 0.9
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    ask = lambda **a: [w["id"] for w in scan(tmp_path, [cable(OWN), cable(guess, 7, **a)], [FLAT, OWN])[1] if not w.get("kept")]
    assert ask(sure=False, views=["left plate"]) == [0]
    assert ask(sure=False, views=["right plate"]) == ask(sure=True, views=["left plate"]) == [0, 7]


def test_no_cable_stands_twice_and_the_scans_own_stay_as_they_are(tmp_path):
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    own = [cable(FLAT[X < 0] + [0, 0.004, 0]), cable(OWN, 1)]
    wires = scan(tmp_path, own, [FLAT, OWN])[1]
    assert wires[:2] == own and len(wires) == 3 and wires[2]["id"] == 2
    assert np.array(wires[2]["P"])[:, 0].min() > -0.03


@pytest.mark.parametrize("other", [dict(calib="b"), dict(shift=0.005)])
def test_nothing_is_taken_over_from_other_camera_poses(tmp_path, other):
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    assert not over(scan(tmp_path, [cable(OWN)], [FLAT, OWN], **other)[1])


def test_a_full_scan_without_cables_leaves_none_of_an_earlier_one(tmp_path):
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    assert json.load(open(stored(tmp_path)))
    scan(tmp_path, [], [FLAT], full=True)
    assert not json.load(open(stored(tmp_path)))


def test_a_cable_that_a_depth_camera_looks_through_is_not_kept(tmp_path):
    P = FLAT + [0, 0, 0.1]
    scan(tmp_path, [cable(FLAT), cable(P, 1, colour=[[30, 60, 160]] * len(P))], [FLAT, P], full=True)
    assert [w["id"] for w in json.load(open(stored(tmp_path)))] == [0]


def test_a_rescan_keeps_nothing_for_the_next(tmp_path):
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    before = open(stored(tmp_path)).read()
    scan(tmp_path, [cable(OWN)], [FLAT, OWN])
    assert open(stored(tmp_path)).read() == before


@pytest.mark.parametrize("text", ["{", "[{}]"])
def test_a_broken_file_costs_the_rescan_nothing_but_a_warning(tmp_path, text):
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    open(stored(tmp_path), "w").write(text)
    b, wires = scan(tmp_path, [cable(OWN)], [FLAT, OWN])
    assert wires == [cable(OWN)] and len(b.warnings) == 1


def test_a_file_of_an_earlier_version_is_not_read(tmp_path):
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    os.rename(stored(tmp_path), stored(tmp_path).replace(f"-v{wk.VERSION}", "-v1"))
    b, wires = scan(tmp_path, [cable(OWN)], [FLAT, OWN])
    assert wires == [cable(OWN)] and not b.warnings
