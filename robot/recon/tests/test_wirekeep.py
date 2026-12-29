"""What a re-scan takes over of the last full scan's cables (wirekeep.py), on a drawn table with two cameras."""
import glob
import json

import numpy as np
import pytest

from teleop_recon import wirekeep as wk, wirestep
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


def lines(P, T):
    Y = P @ T[:3, :3].T + T[:3, 3]
    q = (Y @ K.T)[:, :2] / Y[:, 2:]
    s = along(q)
    q = np.stack([np.interp(np.arange(0, s[-1]), s, a) for a in q.T], 1)
    return dict(xy=q, w=np.full(len(q), 4.0), rgb=np.full((len(q), 3), 42.0))


class Said:
    arm, missing, lost = [], [], []

    def __init__(self, found, seen, right):
        self.found = found
        self.lines = {f"{c} plate": [lines(P, T) for P in (seen if c == "left" or right is None else right)] for c, T in CAMERAS.items()}

    def give(self, state, places):
        pass

    def take(self, places):
        if self.found is None:
            raise RuntimeError("its process died")
        return dict(wires=[dict(w) for w in self.found]), []


def scan(tmp_path, found, seen, full=False, right=None, hidden=None, moves=None, calib="a"):
    """A build whose own cables are `found` and whose pictures show the lines of the cables `seen`; what `hidden` holds of the
    table no picture shows; the right one shows those of `right`, if given. Returns it with the cables of its scan."""
    b, at = Build.__new__(Build), np.stack(np.meshgrid(np.arange(W), np.arange(H)), -1)
    b.plate, b.median_depth = {}, {}
    for c, T in CAMERAS.items():
        C, ray = -T[:3, :3].T @ T[:3, 3], np.concatenate([(at - K[:2, 2]) / 600, np.ones((H, W, 1))], 2) @ T[:3, :3]
        z = -C[2] / np.minimum(ray[..., 2], -1e-6)
        G = C + z[..., None] * ray
        see = np.ones((H, W), bool) if hidden is None else ~hidden(G)
        v = dict(img=np.full((H, W, 3), 160, np.uint8), valid=see)
        b.plate[c] = dict(v, K=K, T=T, w=W, h=H, bare=v)
        b.median_depth[c] = PinView(f"{c} depth", c, K, T, W, H), np.where(z < 2, z, 0).astype(np.float32)
    b.plane, b.V, b.F, b.debug = (np.array([0, 0, 1.0]), 0.0), V, F, str(tmp_path)
    b.keys, b.arm_pictures, b.arm_line, b.wires = [], "pictures" if full else None, [dict(line=None)], True
    b.scores, b.warnings, b.said, b.registration = {}, [], [], dict(pair=dict(moves=moves or {}))
    b.log = b.said.append
    b.pair_dir, b.calib_path = str(tmp_path / "pair"), str(tmp_path / f"{calib}.json")
    (tmp_path / f"{calib}.json").write_text(calib)
    b.views = lambda: []
    b.wire_step = Said(found, seen, right)
    b.give_wires()
    b.take_wires()
    b.kept_wires()
    return b, (b.wire_file["wires"] if b.tubes else [])


def over(wires):
    return [w for w in wires if w.get("kept")]


def length(wires):
    return sum(along(np.array(w["P"]))[-1] for w in wires)


def stored(tmp_path):
    return glob.glob(str(tmp_path / "pair" / "*"))


def test_a_cable_that_still_lies_there_is_taken_over_and_named(tmp_path):
    scan(tmp_path, [cable(FLAT), cable(OWN, 1)], [FLAT, OWN], full=True)
    b, wires = scan(tmp_path, [cable(OWN)], [FLAT, OWN])
    assert len(wires) == 2 and length(over(wires)) == pytest.approx(length([cable(FLAT)]), rel=0.03)
    assert b.scores["wires"]["taken_over"]["number"] == 1 and [w.get("taken_over") for w in b.wire_part["meta"]["wires"]] == [None, True]
    assert json.load(open(tmp_path / "wires.json"))["wires"][1]["kept"] and any("taken over" in s for s in b.said) and not b.warnings


@pytest.mark.parametrize("to", [(0, 0.015, 0), (0, -0.05, 0)])
def test_a_cable_that_has_moved_is_not(tmp_path, to):
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    assert not over(scan(tmp_path, [cable(OWN)], [FLAT + to, OWN])[1])


def test_a_cable_most_of_which_lies_1_cm_aside_has_moved_all_of_it(tmp_path):
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    now = FLAT + np.c_[0 * X, 0.01 * np.clip((X + 0.08) / 0.04, 0, 1), 0 * X]
    assert not over(scan(tmp_path, [cable(OWN)], [now, OWN])[1])


@pytest.mark.parametrize("up, n", [(0, 1), (0.05, 0)])
def test_a_cable_that_one_camera_shows_is_taken_over_only_if_it_lies_on_the_table(tmp_path, up, n):
    """One picture does not tell how far away a line is: one in the air that has moved towards the camera looks the same."""
    P = FLAT + [0, 0, up]
    scan(tmp_path, [cable(P)], [P], full=True, right=[OWN])
    assert len(over(scan(tmp_path, [cable(OWN)], [P, OWN], right=[OWN])[1])) == n


def test_a_line_that_is_an_own_cables_confirms_no_other(tmp_path):
    """The cable of the table hangs now, 2 cm nearer to the one camera that shows it: its line is where it was."""
    C = -CAMERAS["left"][:3, :3].T @ CAMERAS["left"][:3, 3]
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True, right=[OWN])
    assert not over(scan(tmp_path, [cable(C + (FLAT - C) * 0.97)], [FLAT], right=[OWN])[1])


def test_a_hidden_stretch_beside_a_confirmed_one_comes_along(tmp_path):
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    wires = scan(tmp_path, [cable(OWN)], [FLAT[X < 0.07], OWN], hidden=lambda G: G[..., 0] > 0.06)[1]
    assert length(over(wires)) == pytest.approx(length([cable(FLAT)]), rel=0.03)


def test_a_denied_stretch_does_not(tmp_path):
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    got = over(scan(tmp_path, [cable(OWN)], [FLAT[X < 0.05], OWN])[1])
    assert len(got) == 1 and -0.21 < got[0]["P"][0][0] < -0.19 and 0.02 < got[0]["P"][-1][0] < 0.08


def test_no_cable_stands_twice_and_the_scans_own_stay_as_they_are(tmp_path):
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    own = [cable(FLAT[X < 0] + [0, 0.004, 0]), cable(OWN, 1)]
    wires = scan(tmp_path, own, [FLAT, OWN])[1]
    assert wires[:2] == own and len(wires) == 3 and wires[2]["id"] == 2
    assert np.array(wires[2]["P"])[:, 0].min() > -0.03


@pytest.mark.parametrize("other", [dict(calib="b"), dict(moves=dict(left=[[1, 0]]))])
def test_nothing_is_taken_over_from_other_camera_poses(tmp_path, other):
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    assert not over(scan(tmp_path, [cable(OWN)], [FLAT, OWN], **other)[1])


@pytest.mark.parametrize("found", [[], None])
def test_a_full_scan_without_cables_leaves_none_of_an_earlier_one(tmp_path, found):
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    assert len(stored(tmp_path)) == 1
    scan(tmp_path, found, [FLAT], full=True)
    assert not stored(tmp_path)


def test_a_rescan_keeps_nothing_for_the_next(tmp_path):
    scan(tmp_path, [cable(OWN)], [OWN])
    assert not stored(tmp_path)
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    before = open(stored(tmp_path)[0]).read()
    scan(tmp_path, [cable(OWN)], [FLAT, OWN])
    assert open(stored(tmp_path)[0]).read() == before and len(stored(tmp_path)) == 1


@pytest.mark.parametrize("text", ["{", '{"version": 1}'])
def test_a_broken_file_costs_the_rescan_nothing(tmp_path, text):
    scan(tmp_path, [cable(FLAT)], [FLAT], full=True)
    open(stored(tmp_path)[0], "w").write(text)
    b, wires = scan(tmp_path, [cable(OWN)], [FLAT, OWN])
    assert wires == [cable(OWN)] and len(b.warnings) <= 1


def test_only_what_may_be_kept_is(tmp_path):
    b = scan(tmp_path, [cable(FLAT)], [FLAT], full=True)[0]
    path, views = stored(tmp_path)[0], lambda: wk.shown(wk.pictures(wirestep.state_of(b)), b.wire_lines)
    wk.save(path, b.wire_file["wires"], {}, views, ok=[(X < 0.1) | (X > 0.185)])
    kept = wk.load(path, {})
    assert len(kept) == 1 and max(p[0] for p in kept[0]["P"]) < 0.101
