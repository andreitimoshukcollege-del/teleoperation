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


SPECKS = np.random.default_rng(0).uniform((-0.4, -0.35, 0), (0.4, 0.35, 0), (400, 3))      # on the table, clear of the cables
SPECKS = SPECKS[(np.abs(SPECKS[:, 1] - 0.05 * np.sin(8 * SPECKS[:, 0])) > 0.04) & (np.abs(SPECKS[:, 1] + 0.15) > 0.04)]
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


def scan(tmp_path, found, seen, full=False, right=None, before=None, light=None, shift=0, calib="a", bump=None, robot=None):
    """A build whose own cables are `found` and whose pictures show the cables `seen`, the right one those of `right`, if given, from cameras `shift` m aside;
    before: where a plate 10 cm nearer hides the table; robot: where the robot does; light: what it makes of linear light, by pixel (x, y);
    bump: {camera: how its picture has moved (2, 3)}. Returns it with the cables of its scan."""
    b, at = Build.__new__(Build), np.stack(np.meshgrid(np.arange(W), np.arange(H)), -1)
    b.plate, b.median_depth = {}, {}
    for c, T in CAMERAS.items():
        C, ray = -T[:3, :3].T @ T[:3, 3], np.concatenate([(at - K[:2, 2]) / 600, np.ones((H, W, 1))], 2) @ T[:3, :3]
        z, img = -C[2] / np.minimum(ray[..., 2], -1e-6), np.full((H, W, 3), 160, np.uint8)
        for k, P in enumerate(SPECKS):
            drawn(img, P + [[0, 0, 0], [0.004, 0.002, 0]], T, 60 + k % 60)
        for P in seen if c == "left" or right is None else right:
            drawn(img, P, T)
        if before is not None:
            m = before(C + z[..., None] * ray)
            img[m], z = 160, np.where(m, z - 0.1, z)
        if light:
            img = np.uint8(255 * np.clip(light(at / W)[..., None] * (img / 255) ** 2.2, 0, 1) ** (1 / 2.2))
        if bump and c in bump:
            img = cv2.warpAffine(img, np.float32(bump[c]), (W, H), borderMode=cv2.BORDER_REPLICATE)
        v = dict(img=img, valid=np.ones((H, W), bool) if robot is None else ~robot(C + z[..., None] * ray))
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


def kept(tmp_path):
    return json.loads(str(np.load(stored(tmp_path))["wires"]))


def test_a_cable_that_still_lies_there_is_taken_over_and_named(tmp_path):
    scan(tmp_path, [cable(FLAT), cable(OWN, 1)], [FLAT, OWN], full=True)
    b, wires = scan(tmp_path, [cable(OWN)], [FLAT, OWN])
    assert len(wires) == 2 and length(over(wires)) == pytest.approx(length([cable(FLAT)]), rel=0.03)
    assert [w.get("taken_over") for w in b.wire_part["meta"]["wires"]] == [None, True]
    assert type(b.scores["wires"]["taken_over_m"]) is float and b.scores["wires"]["taken_over_m"] > 0
    assert json.load(open(tmp_path / "wires.json"))["wires"][1]["kept"] and any("taken over" in s for s in b.said) and not b.warnings


@pytest.mark.parametrize("to", [(0, 0.015, 0), (0, -0.05, 0)])
def test_a_cable_that_has_moved_is_not(tmp_path, to):
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    assert not over(scan(tmp_path, [cable(OWN)], [FLAT + to, OWN])[1])


def test_a_cable_most_of_which_lies_1_cm_aside_has_moved_all_of_it(tmp_path):
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    now = FLAT + np.c_[0 * X, 0.01 * np.clip((X + 0.08) / 0.04, 0, 1), 0 * X]
    assert not over(scan(tmp_path, [cable(OWN)], [now, OWN])[1])


LIGHTS = dict(twice=lambda q: 0 * q[..., 0] + 2, half=lambda q: 0 * q[..., 0] + 0.5,
              lamp_off=lambda q: 1 - 0.6 * q[..., 0], shadow=lambda q: 1 - 0.4 / (1 + np.exp((0.55 - q[..., 0]) / 0.01)))


@pytest.mark.parametrize("light", LIGHTS)
def test_other_light_changes_nothing(tmp_path, light):
    """Exposed a step more or less, a lamp off (darker to one side). A shadow's edge across the cable may cost it, but no light makes a
    moved one or a standing camera anything else."""
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    b, wires = scan(tmp_path, [cable(OWN)], [FLAT, OWN], light=LIGHTS[light])
    assert (light == "shadow" or length(over(wires)) > 0.35) and not any("has moved" in s for s in b.said)
    assert not over(scan(tmp_path, [cable(OWN)], [FLAT + [0, 0.015, 0], OWN], light=LIGHTS[light])[1])


def along_the_cable(c, px):
    """The picture of camera c moved that far the way STRAIGHT runs in it."""
    (a, b), _ = wk.project(K, CAMERAS[c], STRAIGHT[[0, -1]])
    return np.c_[np.eye(2), px * (b - a) / np.linalg.norm(b - a)]


STRAIGHT = np.c_[X, 0 * X, 0 * X + 0.003]
TURNED = cv2.getRotationMatrix2D((W / 2, H / 2), 0.25, 1)


@pytest.mark.parametrize("bump", [{c: along_the_cable(c, 2) for c in CAMERAS}, {c: TURNED for c in CAMERAS}])
def test_a_camera_that_was_bumped_confirms_nothing(tmp_path, bump):
    """Not even a cable along which its picture has moved, which looks as it did."""
    scan(tmp_path, [cable(STRAIGHT)], [STRAIGHT], full=True)
    b, wires = scan(tmp_path, [cable(OWN)], [STRAIGHT, OWN], bump=bump)
    assert not over(wires) and sum("the camera has moved since the full scan" in s for s in b.said) == 2 and not b.warnings


def test_a_camera_that_was_bumped_denies_nothing(tmp_path):
    scan(tmp_path, [cable(STRAIGHT)], [STRAIGHT], full=True)
    b, wires = scan(tmp_path, [cable(OWN)], [STRAIGHT, OWN], bump=dict(left=[[1, 0, 0], [0, 1, 4]]))
    assert len(over(wires)) == 1 and any("left: the camera has moved since the full scan, by about 4.0 px" in s for s in b.said)


def test_things_moved_on_the_table_are_no_bumped_camera(tmp_path):
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    b, wires = scan(tmp_path, [cable(OWN)], [FLAT, OWN], before=lambda G: (G[..., 1] > 0.09) | (G[..., 0] < -0.25))
    assert over(wires) and not any("has moved" in s for s in b.said)


@pytest.mark.parametrize("wide", [0.12, 0.28])
@pytest.mark.parametrize("then", [True, False])
def test_the_robot_before_a_cable_hides_nothing_of_it_if_the_rest_is_unchanged(tmp_path, wide, then):
    """However much of it the robot hides now. If it stood there at the full scan and is gone, a hole of 12 cm is bridged, one of 28 is not.
    Nothing comes along if a visible part has moved."""
    robot = lambda G: np.abs(G[..., 0]) < wide / 2
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True, robot=robot if then else None)
    ask = lambda P: over(scan(tmp_path, [cable(OWN)], [P, OWN], robot=None if then else robot)[1])
    all_of_it, got = not then or wide < 0.2, ask(FLAT)
    assert len(got) == 1 + (not all_of_it) and (length(got) == pytest.approx(length([cable(FLAT)]), rel=0.03)) == all_of_it
    assert not ask(FLAT + [0, 0.015, 0]) and not ask(FLAT + np.c_[0 * X, 0.02 * np.clip(X / 0.15, 0, 1), 0 * X])


def test_a_cable_that_one_camera_shows_moved_is_not_whatever_the_other_shows(tmp_path):
    """One in the air that has moved towards a camera looks the same to it."""
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    assert not over(scan(tmp_path, [cable(OWN)], [FLAT, OWN], right=[FLAT + [0, 0.02, 0], OWN])[1])


def test_a_cable_that_no_picture_shows_is_not(tmp_path):
    scan(tmp_path, [cable(FLAT)], [], full=True)
    assert not over(scan(tmp_path, [cable(OWN)], [OWN])[1])


@pytest.mark.parametrize("wide", [0.05, 2])
@pytest.mark.parametrize("still", [True, False])
def test_what_a_thing_hides_comes_along_with_what_is_unchanged(tmp_path, wide, still):
    """Between two such stretches or beyond the last one; beyond it only 8 cm if the thing is gone since."""
    before = lambda G: (G[..., 0] > 0) & (G[..., 0] < wide)
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True, before=before)
    got = over(scan(tmp_path, [cable(OWN)], [FLAT, OWN], before=before if still else None)[1])
    assert len(got) == 1 and np.ptp(np.array(got[0]["P"])[:, 0]) == pytest.approx(0.4 if still or wide < 1 else 0.29, abs=0.01)


def test_of_a_cable_that_changed_somewhere_no_more_comes_along_than_20_cm_between_and_8_cm_beside():
    """What two cameras' pictures say of 300 points: 8 mm changed, the last 80 cm hidden; the same in whichever of its pieces."""
    old = np.random.default_rng(0).uniform(0, 200, (2, 300, 17))
    new = np.where(np.arange(300)[:, None] < 100, old, -1)
    same, keep, no = wk.confirm(old, new)
    assert wk.whole([(same, keep, no)]) and np.flatnonzero(keep).max() < 130
    no[50:52] = True
    assert not wk.whole([(same, keep, no)]) and not wk.whole([(same[:, 60:], keep[60:], no[60:]), (same[:, :60], keep[:60], no[:60])])


def test_a_cable_all_of_which_is_hidden_is_not_taken(tmp_path):
    """Nothing says that it still lies there."""
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    assert not over(scan(tmp_path, [cable(OWN)], [OWN], robot=lambda G: G[..., 1] > -0.1)[1])


@pytest.mark.parametrize("to, stretches", [(-0.16, 0), (-0.13, 1)])
def test_a_short_stretch_with_a_loose_end_is_not_taken(tmp_path, to, stretches):
    """On the rest of its line in the left picture runs an own one that both cameras measured, 6 cm nearer: 4 cm beside it are left out, 7 cm not."""
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    assert len(over(scan(tmp_path, [cable(nearer(FLAT[X > to]), 7, views=BOTH)], [FLAT])[1])) == stretches


@pytest.mark.parametrize("to, stretches", [(-0.03, 1), (0.03, 2)])
def test_a_piece_of_a_cable_that_hangs_loose_at_both_ends_is_not_taken(tmp_path, to, stretches):
    """17 cm are left out, 23 cm not; the other piece, and one that is all the full scan has of its cable, stand alone in the full scan too."""
    long = np.c_[np.linspace(-0.2, 0.4, 151), 0 * np.arange(151), 0 * np.arange(151) + 0.003]
    pieces = [cable(long[long[:, 0] < to]), cable(long[long[:, 0] > to + 0.12])]
    for full, n in ((pieces, stretches), (pieces[:1], 1)):
        scan(tmp_path, full, [long], full=True)
        assert len(over(scan(tmp_path, [cable(OWN)], [long, OWN])[1])) == n
    scan(tmp_path, pieces, [long], full=True)
    assert len(over(scan(tmp_path, [cable(long[:30] - [0.133, 0, 0])], [long])[1])) == 2         # an own one ends 17 mm before it


def test_an_own_one_gives_way_to_no_piece_that_is_left_out(tmp_path):
    """One 17 cm long that would hang loose at both ends, on whose line in the left picture it runs, as a guess 6 cm nearer: it stays whole."""
    long = np.c_[np.linspace(-0.2, 0.4, 151), 0 * np.arange(151), 0 * np.arange(151) + 0.003]
    scan(tmp_path, [cable(long[long[:, 0] < -0.03]), cable(long[long[:, 0] > 0.09])], [long], full=True)
    own = cable(nearer(long[(long[:, 0] > -0.17) & (long[:, 0] < -0.06)]), 7, views=BOTH[:1])
    wires = scan(tmp_path, [own], [long])[1]
    assert own in wires and len(over(wires)) == 1


def test_what_stood_before_a_cable_at_the_full_scan_and_is_gone_hides_nothing(tmp_path):
    """A camera sees there now: no more comes along than beside what is unchanged, also if the rest is."""
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True, robot=lambda G: G[..., 0] > 0)
    got = over(scan(tmp_path, [cable(OWN)], [FLAT, OWN])[1])
    assert len(got) == 1 and 0.05 < max(p[0] for p in got[0]["P"]) < 0.1


def test_a_hole_of_8_mm_in_what_comes_along_is_none():
    """Of 300 points, the last 100 of which are hidden now, two are open now that were not at the full scan, and far from what is unchanged."""
    old = np.random.default_rng(0).uniform(0, 200, (1, 300, 17))
    for n, whole in ((2, True), (3, False)):
        new = np.where((np.arange(300) < 100)[:, None] | (np.arange(300) // n == 150 // n)[:, None], old, -1)
        assert wk.coming(np.where(np.arange(300)[:, None] < 100, old, -1), new).all() == whole


def test_what_both_pictures_show_but_too_flat_to_compare_comes_along():
    old = np.where(np.arange(300)[:, None] < 100, np.random.default_rng(0).uniform(0, 200, (1, 300, 17)), 90)
    assert wk.coming(old, old).all() and not wk.confirm(old, old)[1].all()


@pytest.mark.parametrize("a, b, other, stretches", [(0.11, 0.13, 0, 1), (0.1, 0.13, 0, 2), (0.11, 0.13, 1, 2)])
def test_a_kept_cable_goes_on_over_a_short_hole_where_no_other_cable_is(tmp_path, a, b, other, stretches):
    """The robot stood before x > 0 at the full scan, and does now but for x = a to b. The other one ends 2 cm beside the hole."""
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True, robot=lambda G: G[..., 0] > 0)
    own = [cable(OWN)] + [cable([[0.12, 0.05 * np.sin(8 * 0.12) + y, 0.003] for y in np.arange(0.02, 0.1, 0.004)], 7)] * other
    got = over(scan(tmp_path, own, [FLAT, OWN], robot=lambda G: (G[..., 0] > 0) & ((G[..., 0] < a) | (G[..., 0] > b)))[1])
    assert len(got) == stretches and max(w["P"][-1][0] for w in got) > 0.19
    assert stretches > 1 or len(got[0]["P"]) > 95 and np.linalg.norm(np.diff(got[0]["P"], axis=0), axis=1).max() < 0.006


@pytest.mark.parametrize("to, stretches", [(0.06, 1), (0.01, 2)])
def test_a_kept_cable_is_not_cut_where_an_own_one_crosses_it(tmp_path, to, stretches):
    """8 mm over it, straight across: only what ends there is what goes on there. It isn't bent towards what crosses it."""
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    x = np.arange(-0.06, to, 0.0015)
    own = cable(np.c_[x, 0.05 * np.sin(8 * x) - 2 * x, 0 * x + 0.011], 7, views=BOTH)
    wires = scan(tmp_path, [own], [FLAT])[1]
    assert own in wires and len(got := over(wires)) == stretches
    assert stretches > 1 or np.linalg.norm(np.array(got[0]["P"])[:, None] - FLAT, axis=2).min(1).max() < 0.003 and len(got[0]["P"]) > 95


def test_a_stretch_too_faint_to_judge_comes_along_beside_what_is_unchanged(tmp_path):
    scan(tmp_path, [cable(FLAT)], [FLAT[X < 0.1]], full=True)
    got = over(scan(tmp_path, [cable(OWN)], [FLAT[X < 0.1], OWN])[1])
    assert len(got) == 1 and max(p[0] for p in got[0]["P"]) > 0.15


@pytest.mark.parametrize("wide, stretches", [(0.07, 1), (0.16, 0)])
def test_a_whole_cable_goes_straight_on_where_a_short_piece_was_not_stored(tmp_path, wide, stretches):
    """And says that it is a guess there. Over more it does not, and its two pieces of 12 cm would hang loose."""
    scan(tmp_path, [cable(FLAT[X < -wide / 2]), cable(FLAT[X > wide / 2])], [FLAT], full=True)
    got = over(scan(tmp_path, [cable(OWN)], [FLAT, OWN])[1])
    assert len(got) == stretches
    for w in got:
        assert np.linalg.norm(np.diff(w["P"], axis=0), axis=1).max() < 0.006 and len({len(w[k]) for k in ("P", "cls", "sd", "colour")}) == 1
        assert 0 < np.abs(np.array(w["P"])[np.array(w["cls"]) > 0][:, 0]).max() < wide / 2


def nearer(P):
    """What the left picture shows as P, a tenth of the way nearer to it."""
    C = -CAMERAS["left"][:3, :3].T @ CAMERAS["left"][:3, 3]
    return C + (P - C) * 0.9


BOTH = ["left plate", "right plate"]


@pytest.mark.parametrize("own, stays, taken", [(dict(views=BOTH[:1]), False, 1), (dict(views=BOTH, cls=[2] * 101), False, 1), (dict(views=BOTH), True, 0), (dict(views=BOTH[1:]), True, 1)])
def test_two_cables_on_one_line_of_a_picture_are_one_and_only_one_stands(tmp_path, own, stays, taken):
    """The own one if both cameras measured it, else the kept one, though every sixth point lies 12 mm aside. One that only the other picture shows is another cable."""
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    guess = nearer(FLAT + np.c_[0 * X, 0.012 * (np.arange(len(X)) % 6 == 0), 0 * X])
    wires = scan(tmp_path, [cable(OWN), cable(guess, 7, **own)], [FLAT, OWN])[1]
    assert [w["id"] for w in wires if not w.get("kept")] == [0] + [7] * stays
    assert len(over(wires)) == taken and all(len(w["P"]) > 95 for w in wires)


@pytest.mark.parametrize("a, b, ids", [(-1, -0.1, [7, 8]), (-1, 0.12, [7, 8]), (-1, 0.17, [8]), (-0.1, 0.1, [7, 8, 9])])
def test_only_the_stretch_that_is_a_wrong_guess_goes_and_what_is_too_short_beside_it(tmp_path, a, b, ids):
    """An own cable runs on the kept one's line from x = a to b and leaves it there."""
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    P = nearer(FLAT + np.c_[0 * X, 2 * np.maximum(np.maximum(X - b, a - X), 0), 0 * X])
    wires = scan(tmp_path, [cable(P, 7, views=BOTH[:1])], [FLAT])[1]
    assert [w["id"] for w in wires] == ids and len(over(wires)) == 1 and len(over(wires)[0]["P"]) > 95
    rests, outside = len(ids) - 1, ((X < a) | (X > b)).sum()
    assert outside * (rests > 0) + rests / 2 <= sum(len(w["P"]) for w in wires[:-1]) <= (outside + 2) * (rests > 0)       # up to the place itself: no gap


def test_the_kept_one_goes_on_where_an_own_one_ends(tmp_path):
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    wires = scan(tmp_path, [cable(nearer(FLAT[X < 0]), 7, views=BOTH)], [FLAT])[1]
    assert [w["id"] for w in wires] == [7, 8] and np.array(over(wires)[0]["P"])[:, 0].min() < -0.002      # a step of 4 mm further it would be 0


@pytest.mark.parametrize("guess, meets", [(2, True), (0, False)])
def test_an_own_one_cut_for_a_kept_one_meets_it_unless_it_was_measured_there(tmp_path, guess, meets):
    """It leaves the kept one's line in the left picture at x = -0.1, 6 cm nearer to that camera; its far end stays where it is."""
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    P = nearer(FLAT + np.c_[0 * X, 2 * np.maximum(X + 0.1, 0), 0 * X])
    rest, = [np.array(w["P"]) for w in scan(tmp_path, [cable(P, 7, views=BOTH[:1], cls=[guess] * 101)], [FLAT])[1] if not w.get("kept")]
    near = np.linalg.norm(rest[:, None] - FLAT, axis=2).min(1)
    assert (near[0] < 0.004) == meets and np.linalg.norm(np.diff(rest, axis=0), axis=1).max() < 0.02 and rest[-1] == pytest.approx(P[-1], abs=1e-3)


def test_a_kept_one_that_ends_where_an_own_one_runs_meets_it(tmp_path):
    """8 mm beside it; from the own one's end on it goes over to its own place, and the own one stays as it is."""
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    own = cable(FLAT[X < 0] + [0, 0.008, 0], views=BOTH)
    wires = scan(tmp_path, [own], [FLAT])[1]
    P = np.array(over(wires)[0]["P"])
    assert wires[0] == own and np.linalg.norm(np.array(own["P"]) - P[0], axis=1).min() < 0.002
    assert np.abs(P[10:, 1] - 0.05 * np.sin(8 * P[10:, 0])).max() < 0.001


def test_an_own_one_gives_way_only_to_a_stretch_that_is_taken_over(tmp_path):
    """The re-scan has the kept cable itself, so nothing would stand in the place of what it drops of another on that line."""
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    other = nearer(FLAT + np.c_[0 * X, 2 * np.maximum(np.maximum(X - 0.05, -0.05 - X), 0), 0 * X])
    wires = scan(tmp_path, [cable(FLAT, 3, views=BOTH), cable(other, 7, views=BOTH[:1])], [FLAT])[1]
    assert [(w["id"], len(w["P"])) for w in wires] == [(3, len(X)), (7, len(X))]


def test_an_own_one_beside_a_kept_cable_stays_whatever_runs_on_its_line(tmp_path):
    """The full scan had two cables on one line of the left picture; the re-scan finds the one on the table."""
    scan(tmp_path, [cable(FLAT), cable(nearer(FLAT), 1)], [FLAT], full=True)
    wires = scan(tmp_path, [cable(FLAT, 3, views=BOTH[:1])], [FLAT])[1]
    assert [(w["id"], len(w["P"])) for w in wires] == [(3, len(X))]


def test_cables_that_cross_in_a_picture_stay_whole(tmp_path):
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    own = [cable(np.c_[0 * X, X, 0 * X + 0.08], 0, views=BOTH[:1])]
    wires = scan(tmp_path, own, [FLAT])[1]
    assert wires[:1] == own and len(over(wires)) == 1 and len(over(wires)[0]["P"]) > 95


def test_no_cable_stands_twice_and_the_scans_own_stay_as_they_are(tmp_path):
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    own = [cable(FLAT[X < 0] + [0, 0.004, 0], views=BOTH[:1]), cable(OWN, 1)]
    wires = scan(tmp_path, own, [FLAT, OWN])[1]
    assert wires[:2] == own and len(wires) == 3 and wires[2]["id"] == 2
    assert np.array(wires[2]["P"])[:, 0].min() > -0.03


@pytest.mark.parametrize("other", [dict(calib="b"), dict(shift=0.005)])
def test_nothing_is_taken_over_from_other_camera_poses(tmp_path, other):
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    assert not over(scan(tmp_path, [cable(OWN)], [FLAT, OWN], **other)[1])


def test_a_full_scan_without_cables_leaves_none_of_an_earlier_one(tmp_path):
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    assert kept(tmp_path)
    scan(tmp_path, [], [FLAT], full=True)
    assert not kept(tmp_path)


def test_a_cable_that_a_depth_camera_looks_through_is_not_kept(tmp_path):
    P = FLAT + [0, 0, 0.1]
    scan(tmp_path, [cable(FLAT), cable(P, 1, colour=[[30, 60, 160]] * len(P))], [FLAT, P], full=True)
    assert [w["id"] for w in kept(tmp_path)] == [0]


def test_a_cable_moved_out_of_a_thing_built_later_is_kept_as_it_stands_then(tmp_path):
    b, _ = scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    b.wires_out_of = lambda parts, wires: [dict(w, P=nearer(np.array(w["P"])).tolist()) for w in wires]      # 6 cm higher
    b.wires_again([])
    assert np.array(kept(tmp_path)[0]["P"])[:, 2] == pytest.approx(nearer(FLAT)[0, 2]) and not b.warnings


def test_a_rescan_keeps_nothing_for_the_next(tmp_path):
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    before = open(stored(tmp_path), "rb").read()
    scan(tmp_path, [cable(OWN)], [FLAT, OWN])
    assert open(stored(tmp_path), "rb").read() == before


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
