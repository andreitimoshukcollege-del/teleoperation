"""Where the arm camera stood (armplace.py) on a painted table with two boxes: a sweep of a two-joint arm whose readings are
off by a known yaw and shoulder angle, and which besides bends slowly by mm and tenths of a degree."""
import copy
from types import SimpleNamespace

import numpy as np
import pytest
import torch

import synth
from teleop_recon import armplace as ap, build
from teleop_recon.geom import inv, look_at, rot
from test_armfix import HA, KA, WA, bare, fixed, picture, scene

ERR = np.radians([2.5, -3.5])                               # what must be added to the readings
SECONDS, N = 15.0, 40
GRIPPER = np.random.default_rng(5).integers(0, 255, (HA // 24 + 2, WA // 3 // 8 + 1, 3)).astype(np.uint8).repeat(8, 0).repeat(8, 1)[:-(-HA // 3), :WA // 3]
ABOUT = np.array([0.40, 0.0, synth.TABLE_Z])
TIP_CAM = inv(look_at((0.22, 0.0, 0.18), (0.42, 0.05, synth.TABLE_Z)))


def place(q):
    T = np.tile(np.eye(4), (len(q), 1, 1))
    for t, x in zip(T, q):
        t[:3, :3] = rot((0, 0, 1), x[0]) @ rot((0, 1, 0), x[1])
    return T @ TIP_CAM


def readings(t):
    s = np.asarray(t) / SECONDS
    q = np.zeros((len(s), 6))
    q[:, 0], q[:, 1] = 0.20 * np.sin(2 * np.pi * s), 0.05 * np.sin(4 * np.pi * s)
    return q


def true(t):
    """The bend moves what is seen at ABOUT by up to 6 mm and turns it by up to 0.8 deg."""
    s = np.asarray(t) / SECONDS
    x = np.stack([0.006 * np.sin(4 * s), 0.004 * np.cos(5 * s), 0.003 * np.sin(6 * s), 0.005 * np.sin(5 * s), 0 * s, 0.014 * np.cos(4 * s)], 1)
    return ap.moves(ap.t64(x), ap.t64(ABOUT)).cpu().numpy() @ place(ap.shift(readings(t), ERR))


class Sweep(ap.Pictures):
    """The pictures' own class, with made-up pictures in place of the recordings."""

    def __init__(self, sc, t, look=lambda t, im: im):
        self.t, self.q, self.rec, self.speed = t, readings(t), np.zeros(len(t), int), np.zeros(len(t))
        self.place, self.K, self.ok, self.wh, self.ahead = place, KA, np.ones((HA, WA), bool), (WA, HA), None
        self.im = [look(a, picture(sc, inv(W), KA, WA, HA)[0]) for a, W in zip(t, true(t))]

    def load(self, which):
        """... with a speckled gripper in the corner, which stays there."""
        out = np.stack([self.im[k] for k in which])
        out[:, -HA // 3:, :WA // 3] = GRIPPER
        return out


def off(W, t):
    """(mm where the camera looks at the table, deg) from the true places."""
    A, c = true(t), []
    for a, w in zip(A, W):
        x = a[:3, 3] + a[:3, 2] * (synth.TABLE_Z - a[2, 3]) / a[2, 2]
        c.append(np.linalg.norm((w @ inv(a) - np.eye(4)) @ np.r_[x, 1]))
    R = np.einsum("nji,njk->nik", A[:, :3, :3], W[:, :3, :3])
    return 1000 * np.array(c), np.degrees(np.arccos(np.clip((np.trace(R, axis1=1, axis2=2) - 1) / 2, -1, 1)))


def depth_of(t, focal=None):
    """Depth frames at the times t: (frames, their equations), which pull every frame to its true place, x, y, height and
    turn to 1 mm and 0.2 deg, the tilt no better than 1 deg, and the lens to that focal length."""
    A, S = true(t), np.diag(np.r_[[1e-3] * 3, np.radians([1.0, 1.0, 0.2]), 1e-3 if focal else 1.0, 1.0] ** -2.0)

    def more(W, lens, scale, c):
        M = A @ np.linalg.inv(W)
        x = np.zeros((len(t), 8))
        x[:, 3:6] = np.stack([M[:, 2, 1] - M[:, 1, 2], M[:, 0, 2] - M[:, 2, 0], M[:, 1, 0] - M[:, 0, 1]], 1) / 2
        x[:, :3], x[:, 6] = M[:, :3, :3] @ c + M[:, :3, 3] - c, focal - lens[0] if focal else 0
        return np.tile(S, (len(t), 1, 1)), -x @ S
    return SimpleNamespace(q=readings(t), t=t, rec=np.zeros(len(t), int), place=place), more


PLANE = np.array([0, 0, 1.0]), -synth.TABLE_Z
T = np.linspace(0, SECONDS, N)
EYES = dict(left=(0.1, 0.45, 0.30), right=(0.1, -0.40, 0.30))


@pytest.fixture(scope="module", autouse=True)
def fewer_points():
    """Small pictures: these many are enough, and quicker."""
    with pytest.MonkeyPatch.context() as m:
        m.setattr(ap, "POINTS", 500)
        yield


@pytest.fixture(scope="module")
def sc():
    return scene()


@pytest.fixture(scope="module")
def plates(sc):
    return {k: fixed(sc, e) for k, e in EYES.items()}


@pytest.fixture(scope="module")
def found(sc, plates):
    pics = Sweep(sc, T).begin()
    return pics, ap.line_up(PLANE, pics, plates)


def test_a_bent_sweep_is_found_again_also_between_its_pictures(found):
    _, r = found
    assert r["why"] is None
    s = r["scores"]
    assert abs(s["base_deg"] - 2.5) < 1.5 and abs(s["shoulder_deg"] + 3.5) < 1.5
    for t in (T, (T[1:] + T[:-1]) / 2):
        raw, (mm, deg) = off(place(readings(t)), t), off(r["place"](readings(t), t, np.zeros(len(t), int), place), t)
        print(np.quantile(raw, [.5, .9], axis=1), "->", np.quantile(mm, [.5, .9]), np.quantile(deg, [.5, .9]))
        assert np.median(raw[0]) > 12 and np.quantile(mm, 0.9) < 2 and np.quantile(deg, 0.9) < 0.3


def test_between_two_pictures_the_camera_is_on_the_way():
    """Also not by a picture of another recording that has the same time."""
    x = np.zeros((4, 6))
    x[1, 0], x[2:, 0] = 0.008, 0.5
    line = ap.Line(t=np.array([0.0, 4, 0, 4]), rec=np.array([0, 0, 1, 1]), x=x, p=np.zeros(4), c=ap.t64(ABOUT))
    t = np.array([0.0, 1, 2, 4, 9])
    W = line.place(readings(t), t, np.zeros(5, int), place)
    assert np.allclose(W[:, 0, 3] - place(readings(t))[:, 0, 3], [0, 0.002, 0.004, 0.008, 0.008], atol=1e-9)


def test_a_picture_places_itself_and_says_how_well(found):
    pics, r = found
    got = r["line"].pictures(pics, np.arange(0, N, 4))
    mm, deg = off(np.stack([g["W"] for g in got]), T[::4])
    print(np.quantile(mm, [.5, .9]), np.quantile(deg, [.5, .9]), [(g["points"], round(g["mm"], 2), round(g["deg"], 2)) for g in got[::6]])
    assert np.quantile(mm, 0.9) < 2 and np.quantile(deg, 0.9) < 0.3
    assert np.mean([d < 2 * g["deg"] for d, g in zip(deg, got)]) >= 0.9 and min(g["points"] for g in got) > 30
    assert np.median([g["mm"] for g in got]) < 10
    sel = pics.taken()[0]                                               # the solve's own pictures are placed already
    own = r["line"].own()
    assert len(own) == len(sel) and np.quantile(off(np.stack([g["W"] for g in own]), T[sel])[0], 0.9) < 2


def test_a_scan_without_the_arms_depth_puts_its_pictures_there(found, monkeypatch):
    """... where every fixed camera shares points with them: one alone agrees with itself also where it stands wrong."""
    pics, r = found
    cf, cam = SimpleNamespace(rec="a", color_t=T, t_color_used=0.0, fixed=False), SimpleNamespace(link=0, T_color_base=lambda X: X)
    pics.cfs, at = [cf], np.arange(1, N, 6)
    b = bare([dict(cf=cf, cam=cam, i=i, q=q, T=inv(W)) for i, q, W in zip(at, readings(T[at]), place(readings(T[at])))])
    b.frames, b.plane, b.arm_pictures = [cf], PLANE, pics
    b.robot, b._key_valid = SimpleNamespace(link_transforms=lambda q: [inv(place(q[None])[0])]), lambda k: None
    read = [k["T"] for k in b.keys]
    for bad in (dict(why="x", scores={}), dict(r, scores=dict(r["scores"], tied_to=dict(left=30, right=2)))):
        monkeypatch.setattr(ap, "line_up", lambda *a: bad)
        assert not b.keys_from_pictures({}) and all(k["T"] is x for k, x in zip(b.keys, read)) and b.arm_line is None
    monkeypatch.setattr(ap, "line_up", lambda *a: r)
    assert b.keys_from_pictures({}) and all(k["depth_ok"] for k in b.keys)
    mm, deg = off(np.stack([inv(k["T"]) for k in b.keys]), T[at])
    assert np.median(off(place(readings(T[at])), T[at])[0]) > 12 and np.quantile(mm, 0.9) < 2 and np.quantile(deg, 0.9) < 0.3


def test_without_the_arms_depth_the_pictures_are_read_from_the_start(monkeypatch):
    fixed, arm, b = SimpleNamespace(fixed=True, color_t=[0]), SimpleNamespace(fixed=False, color_t=[0]), bare([])
    b.rig, b.robot, b.warnings, made = SimpleNamespace(meta={}), None, [], []
    monkeypatch.setattr(ap, "Pictures", lambda cfs, *a: SimpleNamespace(begin=lambda: made.append(cfs) or "read"))
    for frames, robot in (([arm], ""), ([fixed], ""), ([fixed, arm], build.ROBOT_TWIN)):    # nothing to tie them to; the twin's places are exact
        b.frames, b.rig.meta["robot"] = frames, robot
        b.arm_begin()
    assert not made and b.arm_pictures is None
    b.frames, b.rig.meta["robot"] = [fixed, arm], ""
    b.arm_begin()
    assert made == [[arm]] and b.arm_pictures == "read"
    b.frames, b.arm_later = [fixed, arm, SimpleNamespace(fixed=False, color_t=[0])], [arm]      # those that go with the depth
    b.arm_begin()
    assert made[1:] == [[arm]]
    monkeypatch.setattr(ap, "Pictures", lambda *a: 1 / 0)
    b.arm_begin()
    assert len(b.warnings) == 1


def test_the_same_pictures_give_the_same_places(found, plates):
    pics, r = found
    again = ap.line_up(PLANE, pics, plates)
    assert np.abs(again["line"].x - r["line"].x).max() < 1e-7        # (threads add up in another order)


def test_depth_moves_what_no_picture_reaches(sc, plates):
    """The lamp goes out for the last 6 s."""
    dark = Sweep(sc, T, lambda t, im: im if t < 9 else np.full_like(im, 90)).begin()
    td = np.linspace(0, SECONDS, 40)
    late, rec = td > 10.5, np.zeros(40, int)
    q = readings(td)
    alone = ap.line_up(PLANE, dark, plates)
    fr, more = depth_of(td)
    both = ap.line_up(PLANE, dark, plates, fr, more)
    mm = [off(r["place"](q, td, rec, place), td)[0][late] for r in (alone, both)]
    print([np.quantile(x, [.5, .9]) for x in mm], both["checked"][late].mean(), both["lens"])
    assert np.median(mm[0]) > 3 and np.quantile(mm[1], 0.9) < 2 and both["checked"].mean() > 0.9
    W = alone["place"](q, td, rec, place)
    assert not alone["line"].sure(W, td, rec)[late].any()     # and without the depth it does not claim to know


def test_depth_alone_is_enough():
    td = np.linspace(0, SECONDS, 60)
    fr, more = depth_of(td)
    r = ap.line_up(PLANE, None, None, fr, more)
    mm = off(r["place"](fr.q, td, fr.rec, place), td)[0]
    assert r["why"] is None and np.quantile(mm, 0.9) < 2.5 and r["checked"].mean() > 0.8


@pytest.mark.parametrize("asked, used", [(-0.015, -0.015), (0.04, 0.0)])
def test_no_lens_is_that_far_off(found, plates, asked, used):
    """Far more than a lens can be off means that something else is wrong: it is held, and all is solved again."""
    td = np.linspace(0, SECONDS, 60)
    fr, more = depth_of(td, asked)
    r = ap.line_up(PLANE, found[0], plates, fr, more)
    assert r["why"] is None and np.quantile(off(r["place"](fr.q, td, fr.rec, place), td)[0], 0.9) < 2.5
    assert abs(r["lens"][0] - used) < 1e-3 and r["scores"].get("focal_asked_pct", 0) == (0 if used else 4)


def test_fixed_cameras_that_contradict_each_other_are_noticed(sc, found, plates):
    r = ap.line_up(PLANE, found[0], dict(plates, right=fixed(sc, EYES["right"], shift=(0.02, 0.012, 0))))
    assert "contradict" in r["why"] and "line" not in r and r["scores"]["fixed_apart_mm"] > 15


@pytest.fixture(scope="module")
def cloth():
    """The same things on a worn chequered cloth, whose pattern comes again every 30 mm; the boxes keep their looks."""
    own, x = scene()[2], np.indices((400, 400)) // 6 % 2
    tex = 0.7 * (90 * x[0] + 60 * x[1] + 75)[..., None] + 0.3 * own
    tex[185:250, 160:240] = own[185:250, 160:240]
    return scene(np.clip(tex, 0, 255).astype(np.uint8))


@pytest.mark.parametrize("wrong", [None, "shifted", "turned"])
def test_on_a_chequered_cloth_only_a_real_contradiction_is_one(cloth, wrong):
    M = np.eye(4)
    if wrong == "shifted":
        M[:2, 3] = 0.021, 0.013
    if wrong == "turned":                                   # where it stands
        M[:3, :3] = rot((0, 0, 1), np.radians(1.5))
        M[:3, 3] = EYES["right"] - M[:3, :3] @ EYES["right"]
    r = ap.line_up(PLANE, Sweep(cloth, T).begin(), dict(left=fixed(cloth, EYES["left"]), right=fixed(cloth, EYES["right"], M)))
    print(r["why"], r["scores"])
    if wrong:
        assert "contradict" in r["why"]
    else:
        assert r["why"] is None and np.quantile(off(r["place"](readings(T), T, np.zeros(N, int), place), T)[0], 0.9) < 3


def test_a_few_false_points_far_from_all_others_do_not_make_a_contradiction():
    """Two cameras that see two sides of the table: some points of the one are found again, wrongly, in the other's part."""
    rng, W, K = np.random.default_rng(0), ap.t64(true(T)), ap.t64(KA)
    def ties(cam, n, y, wrong=0.0):
        X = np.c_[rng.uniform(0.3, 0.5, n), rng.uniform(*y, n), np.full(n, synth.TABLE_Z)]
        P = np.tile(np.arange(N), (n, 1)).T.ravel()
        X = np.tile(X, (N, 1))
        C = np.linalg.inv(true(T))[P]
        q = np.einsum("nij,nj->ni", C[:, :3, :3], X + [wrong, 0, 0]) + C[:, :3, 3]
        uv = q[:, :2] / q[:, 2:] * KA[0, 0] + KA[:2, 2]
        return [torch.as_tensor(x, device=ap.DEV) for x in (P, uv, X, np.full(len(P), cam))]
    join = lambda *t: [torch.cat(x) for x in zip(*t)]
    few = join(ties(0, 40, (0.05, 0.3)), ties(1, 12, (-0.3, -0.2)), ties(1, 4, (0.25, 0.3), 0.02))
    many = join(ties(0, 40, (0.05, 0.3)), ties(1, 40, (-0.3, -0.2)))
    c = ap.t64(ABOUT)
    assert ap.apart([few, many], W, K, c, 2) < 0.001 < 0.01 < ap.apart([few, few], W, K, c, 2)


def test_a_small_turn_between_the_fixed_cameras_is_no_contradiction(sc, found, plates):
    """2.5 degrees about the table's middle: things a hand's breadth from it are 5 mm apart, as on made-up tables with a good
    calibration."""
    M, at = np.eye(4), np.array([0.40, 0.05, synth.TABLE_Z])
    M[:3, :3] = rot((0, 1, 0), np.radians(2.5))
    M[:3, 3] = at - M[:3, :3] @ at
    r = ap.line_up(PLANE, found[0], dict(plates, right=fixed(sc, EYES["right"], M)))
    assert r["why"] is None and 2 < r["scores"]["fixed_apart_mm"] < 15


def test_a_fixed_camera_that_stands_elsewhere_is_found(sc, found, plates):
    """Told 2.5 deg and 25 mm wrong between the two: both cameras' movements are asked for with the pictures' own."""
    M, at = np.eye(4), np.array([0.40, 0.05, synth.TABLE_Z])
    M[:3, :3] = rot((0.6, 0, 0.8), np.radians(2.5))
    M[:3, 3] = at - M[:3, :3] @ at + [0.02, -0.015, 0]
    r = ap.line_up(PLANE, found[0], dict(plates, right=fixed(sc, EYES["right"], M)), free=True)
    D = inv(inv(r["moves"]["left"]) @ r["moves"]["right"]) @ inv(M)
    left = np.linalg.norm(D[:3, :3] @ at + D[:3, 3] - at), np.degrees(np.arccos((np.trace(D[:3, :3]) - 1) / 2))
    print(r["scores"], left, np.sqrt(np.diag(r["cov"])))
    assert r["why"] is None and left[0] < 0.004 and left[1] < 0.6


def test_a_fixed_camera_that_shares_nothing_is_not_placed(sc, found, plates):
    """... whatever the other one shares: how far the two are apart is then unknown."""
    p = dict(plates, right=copy.copy(plates["right"]))
    p["right"].p = dict(p["right"].p, img=np.zeros_like(p["right"].p["img"]))
    assert "shares too few" in ap.line_up(PLANE, found[0], p, free=True)["why"]


@pytest.mark.parametrize("what", ["none", "one", "dark", "alike", "away"])
def test_too_little_to_go_by_is_refused(sc, plates, what):
    t = {"none": T[:0], "one": T[:1]}.get(what, T[:8])
    look = {"dark": lambda t, im: im * 0, "alike": lambda t, im: np.broadcast_to(np.indices((HA, WA)).sum(0)[..., None] // 8 % 2 * 200, im.shape).astype(np.uint8)}
    pics = Sweep(sc, t, look.get(what, lambda t, im: im))
    if what == "away":                                      # it looks at the ceiling
        pics.place = lambda q: place(q) @ np.diag([1.0, -1, -1, 1])
        pics.im = [np.random.default_rng(k).integers(0, 255, (HA, WA, 3)).astype(np.uint8) for k in range(len(t))]
    r = ap.line_up(PLANE, pics, plates)
    assert r["why"] and "line" not in r
