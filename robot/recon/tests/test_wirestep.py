"""The wire step (wirestep.py) with stand-ins for the wire code: its process, its tubes, and what they hide in the pictures."""
import json
import os
import pickle
import signal
import subprocess
import sys
import threading
import time
import types
import weakref
from concurrent.futures import CancelledError, Future, ThreadPoolExecutor

import numpy as np
import pytest
import torch

from teleop_recon import armplace, export, room, sam, scan_file, surroundings, texture as tx, wires as real, wirestep as ws
from teleop_recon.build import Build
from teleop_recon.prim import PinView

W, H, Z = 120, 80, 0.5
K = np.array([[200.0, 0, W / 2], [0, 200.0, H / 2], [0, 0, 1]])
UP = np.array([0.0, 0.0, -1.0])                 # the camera at the origin looks down on a table at Z
LINES = """
import numpy as np
def find(img, ok, zoom): return [dict(sum=int(img[ok].sum()), xy=np.c_[np.arange(9.), np.full(9, 5.)])]
"""
GOOD = """
import numpy as np
def solve(state, lines, log):
    log("asked"); print("noise on stdout")
    assert state["plate"]["left"]["T"][3][3] == 1
    n = sum(v[0]["sum"] for v in lines.values()) + (state["sam"] or {}).get("left plate", 0)
    w = dict(sum=n, P=[[-.1, 0, .47], [.1, 0, .47]], r=.004, cls=[0, 0], colour=[40, 40, 45], sd=[1, 1], views=sorted(lines))
    return dict(wires=[w])
def onto(p, lines, W): return p["T"] if lines and W else None
"""


def tube(P, r, sides):
    """A round tube along +x or anything near it, as wires.tube gives it."""
    a = np.arange(sides) * 2 * np.pi / sides
    n, s = len(P), sides
    ring = np.stack([0 * a, np.cos(a), np.sin(a)], 1) * r
    i, j = (x.ravel() for x in np.meshgrid(np.arange(n - 1), np.arange(s), indexing="ij"))
    A, B, e = i * s + j, i * s + (j + 1) % s, np.arange(s)
    F = np.r_[np.c_[A, B, B + s], np.c_[A, B + s, A + s], np.c_[np.full(s, n * s), (e + 1) % s, e],
              np.c_[np.full(s, n * s + 1), (n - 1) * s + e, (n - 1) * s + (e + 1) % s]]
    return np.r_[(P[:, None] + ring).reshape(-1, 3), P[:1], P[-1:]], F


@pytest.fixture(autouse=True)
def wire_code(monkeypatch):
    monkeypatch.setitem(sys.modules, "teleop_recon.wires", types.SimpleNamespace(
        tube=tube, **{n: getattr(real, n) for n in ("KINK", "RIGID", "STEP", "STUB", "tight")}))


def wire(**more):
    x = np.linspace(-0.1, 0.1, 21)
    return dict(dict(P=np.c_[x, 0 * x, 0 * x + Z - 0.004].tolist(), r=0.004, cls=[0] * 21, colour=[40, 40, 45]), **more)


def tubes(poses={}, **more):
    return ws.Tubes([wire(**more)], UP, poses)


def build(tmp_path, monkeypatch, solve):
    """A build that stands before its fit, with the wire step already at work with this wire code."""
    (tmp_path / "standin_lines.py").write_text(LINES)
    (tmp_path / "standin_wires.py").write_text(solve)
    monkeypatch.syspath_prepend(str(tmp_path))
    b = standing(tmp_path)
    b.wire_step = ws.Step("standin_wires", "standin_lines")
    b.show_wires()
    b.wire_step.look([(k["name"], k["img"], k["valid"], 1) for k in b.keys])
    return b


def standing(tmp_path):
    """A build that stands before its fit."""
    b = Build.__new__(Build)
    v = dict(img=np.full((H, W, 3), 2, np.uint8), valid=np.ones((H, W), bool), K=K, T=np.eye(4), w=W, h=H)
    plate = dict(v, bare=dict(img=v["img"], valid=v["valid"]), img=np.zeros((H, W, 3), np.uint8), valid=np.zeros((H, W), bool))
    b.plate, b.keys = dict(left=plate), [dict(v, name=n, still=None, pose_ok=p, pose_residual_mm=e)
                                     for n, p, e in (("k1", True, 1.5), ("k2", False, 9.0))]
    b.median_depth = dict(left=[PinView("left depth", "left", K, np.eye(4), W, H), np.full((H, W), Z, np.float32)])
    b.plane, b.debug = (UP, Z), str(tmp_path)
    b.V, b.F = np.array([[-0.15, -0.1, Z], [0.15, -0.1, Z], [0, 0.1, Z]]), np.array([[0, 2, 1]])
    b.scores, b.warnings, b.log = {}, [], lambda *a: None
    return b


def running(pid):
    try:
        return open(f"/proc/{pid}/stat").read().rsplit(")", 1)[1].split()[0] != "Z"
    except OSError:
        return False


def test_the_wire_code_gets_the_fixed_cameras_depth(tmp_path, monkeypatch):
    b = build(tmp_path, monkeypatch, GOOD)
    s = pickle.loads(pickle.dumps(ws.state_of(b)))
    k, T, depth = s["median"]["left"]
    assert (np.asarray(k) == K).all() and np.shape(T) == (4, 4) and depth.shape == (H, W) and (depth == np.float32(Z)).all()
    b.median_depth = {}
    s = ws.state_of(b)
    assert s["median"] == {}


def test_the_wires_see_what_lies_beside_the_robot(tmp_path, monkeypatch):
    b = build(tmp_path, monkeypatch, GOOD)                              # bare: the plate filled in close to the robot
    assert not b.plate["left"]["valid"].any() and ws.state_of(b)["plate"]["left"]["valid"].all()


def test_the_process_answers_with_what_the_build_gave_it(tmp_path, monkeypatch):
    b = build(tmp_path, monkeypatch, GOOD)
    b.plate["left"]["bare"]["img"][:] = 9                                   # the build goes on with its pictures
    b.give_wires()
    assert b.wire_step.process.wait(30) == 0                            # it works before anyone waits for it
    b.take_wires()
    w = json.load(open(tmp_path / "wires.json"))["wires"][0]
    assert w["sum"] == 3 * 2 * 3 * H * W and w["views"] == ["k1", "k2", "left plate"]
    assert b.scores["wires"] == dict(number=1, length_m=dict(measured=0.2, completed=0.0, assumed=0.0)) and not b.warnings


FULL = torch.OutOfMemoryError("CUDA out of memory. Tried to allocate 824.00 MiB")
# as the wire code is without the model's answers: no wire is sure
UNSURE = GOOD.replace("views=sorted(lines))", "views=sorted(lines), sure=bool(state['sam']), id=0)")


@pytest.mark.parametrize("fails, asked, warning", [
    ([], (1, 1), None), ([FULL], (1, 2), None), ([FULL] * 3, (1, 4), None), ([FULL] * 99, (1, 1 + ws.TRIES), "the graphics card was full"),
    ([ZeroDivisionError("oh")], (1, 1), "a step failed"), ([FULL, ZeroDivisionError("oh")], (1, 2), "a step failed")])
def test_the_model_is_asked_about_the_fixed_pictures_lines_while_the_build_goes_on(tmp_path, monkeypatch, fails, asked, warning):
    calls, fails = [], list(fails)

    class Sam:
        def lines(self, img, lines):
            assert img is b.plate["left"]["bare"]["img"] and [l["sum"] for l in lines] == [2 * 3 * H * W]
            calls.append(1)
            if fails:
                raise fails.pop(0)
            return 7
    monkeypatch.setattr(sam, "Sam", Sam)
    monkeypatch.setattr(ws, "PAUSE_S", 0)
    b, ahead = build(tmp_path, monkeypatch, UNSURE), sam.Ahead()
    b.wire_step.ask(ahead, {"left plate": b.plate["left"]["bare"]["img"]})
    ahead.encode([])
    ahead.give([])
    b.give_wires()
    b.wire_step.given.result(30)
    before = len(calls)                                                 # a full card is asked again only after the fits
    b.take_wires()
    assert (before, len(calls)) == asked, b.warnings
    assert len(b.warnings) == (warning is not None), b.warnings
    w = json.load(open(tmp_path / "wires.json"))
    if warning is None:
        assert w["wires"][0]["sum"] == 3 * 2 * 3 * H * W + 7
    else:                                                               # without an answer it goes on, and says so
        assert b.tubes is None and not w["wires"] and len(w["out"]) == 1
        assert warning in b.warnings[0] and "cables are missing" in b.warnings[0] and "Error" not in b.warnings[0]


def test_what_a_failed_question_held_on_the_card_is_free_before_the_next(tmp_path, monkeypatch):
    class Encoding:
        pass
    held = []

    class Sam:
        def lines(self, img, lines):
            if held:
                assert held[0]() is None
                return 7
            encoding = Encoding()
            held.append(weakref.ref(encoding))
            raise torch.OutOfMemoryError("CUDA out of memory")
    monkeypatch.setattr(sam, "Sam", Sam)
    b, ahead = build(tmp_path, monkeypatch, UNSURE), sam.Ahead()
    b.wire_step.ask(ahead, {"left plate": b.plate["left"]["bare"]["img"]})
    ahead.give([])
    b.give_wires()
    b.take_wires()
    assert held and b.scores["wires"]["number"] == 1 and not b.warnings


def test_a_build_that_ends_while_it_waits_for_the_card_leaves_no_process(tmp_path, monkeypatch):
    b, full = build(tmp_path, monkeypatch, GOOD), Future()
    full.set_exception(FULL)
    p, b.wire_step.asked, b.wire_step._answers = b.wire_step.process, full, lambda sam: full.result()
    monkeypatch.setattr(sam, "Sam", lambda: None)

    def ctrl_c(s):
        raise KeyboardInterrupt
    b.give_wires()
    b.wire_step.given.result(30)
    monkeypatch.setattr(ws, "time", types.SimpleNamespace(sleep=ctrl_c, monotonic=time.monotonic))
    with pytest.raises(KeyboardInterrupt):
        b.take_wires()
    assert p.poll() is not None


def test_the_arms_pictures_are_placed_for_the_wires(tmp_path, monkeypatch):
    b, cf, T = build(tmp_path, monkeypatch, GOOD), types.SimpleNamespace(), np.eye(4)
    T[0, 3] = 0.05
    for i, k in enumerate(b.keys):
        k.update(cf=cf, i=5 * i, still=np.zeros((H, W), bool))
    b.arm_pictures = types.SimpleNamespace(
        ahead=types.SimpleNamespace(result=lambda: (np.array([1, 2]), None)),
        cfs=[cf], rec=np.zeros(3, int), frame=[0, 3, 5], q=np.zeros((3, 5)), t=np.arange(3.0), speed=np.zeros(3),
        place=lambda q: np.tile(np.eye(4), (len(q), 1, 1)), along=np.zeros((2, H, W, 3), np.uint8),
        load=lambda which: pytest.fail("they were read once"))
    line = types.SimpleNamespace(pictures=lambda pics, which: [dict(W=T, points=p) for p in (9, 0)][:len(which)],
                                 own=lambda: [dict(W=T, points=9)] * 2)
    monkeypatch.setattr(armplace, "line_up", lambda *a: pytest.fail("they were solved before"))
    b.arm_line = (dict(line=line),)
    b.place_wires()
    b.give_wires()
    b.take_wires()
    assert [(k["name"], k["paint"], k["T"][0, 3]) for k in b.wire_arm] == [("k1", True, -0.05), ("sweep 1", False, -0.05), ("sweep 2", False, -0.05)]
    assert all(np.allclose(k["lines"], [[x, 5, 1, 0] for x in (0, 4, 8)]) for k in b.wire_arm)      # for storable()


def test_what_a_picture_denies_is_not_handed_on_and_a_cable_hidden_from_most_is():
    """Four guessed cables on a table 0.5 m under everything: a depth camera looks through one, the arm's pictures show no line at the second,
    a lid hides the third from most of them (the rest stand under it, too few to deny it), and the fourth, like the first, has its line."""
    x = np.linspace(-0.1, 0.1, 51)
    wires = [wire(P=np.c_[x, 0 * x + y, 0 * x + Z - 0.004], cls=[2] * 51) for y in (-0.12, -0.04, 0.04, 0.12)]
    depth = np.full((160, 160), Z)
    depth[20:45] = Z + 0.1
    k = np.array([[200.0, 0, 80], [0, 200.0, 80], [0, 0, 1]])
    lines = np.float32([[u, 80 + side * 200 * 0.12 / 0.496, 1, 0] for side in (-1, 1) for u in range(20, 140, 4)])
    under = np.eye(4)
    under[2, 3] = -0.31
    arm = [dict(K=k, T=T, w=160, h=160, valid=np.ones((160, 160), bool), lines=lines) for T in [under] * 6 + [np.eye(4)] * 14]
    lid = np.array([[-0.2, 0.0, 0.3], [0.2, 0.0, 0.3], [0.2, 0.04, 0.3], [-0.2, 0.04, 0.3]])
    kept = ws.storable(wires, dict(left=(k, np.eye(4), depth)), arm, [("lid", lid, [[0, 1, 2], [0, 2, 3]])])
    assert [m.mean() for m in kept] == [0, 0, 1, 1]


@pytest.mark.parametrize("again", [True, False])
def test_the_arms_pictures_are_placed_again_after_the_fits_when_the_card_was_full(tmp_path, monkeypatch, again):
    b, places = build(tmp_path, monkeypatch, GOOD), Future()
    places.set_exception(FULL)
    b.wire_places, b.arm_pictures, b.arm_line = places, "pics", (dict(line="line"),)
    place = dict(name="k1", paint=True, T=np.eye(4))

    def placed(*a):
        assert a == ("pics", "line")
        if not again:
            raise FULL
        return [place]
    b.placed = placed
    monkeypatch.setattr(ws, "PAUSE_S", 0)
    b.give_wires()
    b.take_wires()
    assert len(b.wire_arm) == again and b.scores["wires"]["number"] == 1        # the fixed pictures alone still tell of wires
    assert again == (not b.warnings) and all("the arm camera stood" in w for w in b.warnings)


def test_the_build_goes_on_while_the_pictures_are_placed(tmp_path, monkeypatch):
    b, slow = build(tmp_path, monkeypatch, GOOD), Future()
    b.wire_places = slow
    b.give_wires()                                                      # it does not wait here
    b.plate["left"]["T"][:] = 0                                         # and what the build changes now is not the wires'
    slow.set_result([])
    b.take_wires()
    assert b.scores["wires"]["number"] == 1 and not b.warnings


def test_where_nothing_confirmed_the_arm_camera_the_fixed_pictures_alone_bear_witness(tmp_path, monkeypatch):
    (tmp_path / "standin_lines.py").write_text(LINES)
    (tmp_path / "standin_wires.py").write_text(GOOD)
    monkeypatch.syspath_prepend(str(tmp_path))
    b, said = standing(tmp_path), []
    b.wire_step, b.log = ws.Step("standin_wires", "standin_lines"), said.append
    b.arm_pictures = object()                                           # read, but never looked at
    monkeypatch.setattr(armplace, "line_up", lambda *a: pytest.fail("nobody uses its answer"))
    b.scores["arm_camera"] = dict(state="corrected")                    # by one constant error of the joints: not enough for a wire
    b.show_wires()
    b.place_wires()
    b.give_wires()
    assert b.wire_places is None                                        # nothing to wait for
    b.take_wires()
    w = json.load(open(tmp_path / "wires.json"))["wires"][0]
    assert w["views"] == ["left plate"] and list(b.wire_arm) == [] and not b.warnings
    assert sum("fixed cameras' pictures alone" in str(x) for x in said) == 1


class Said:
    """A wire step with its answer ready."""
    def __init__(self, wires, **more):
        self.take, self.arm, self.missing, self.lost = lambda places: (dict(more, wires=wires), []), [], [], []


def taken(tmp_path, *wires, X=np.array([[0, 0, Z - 0.004]]), **more):
    b = standing(tmp_path)
    b.wire_step = Said(list(wires), **more)
    return b, b.take_wires(X)


@pytest.mark.parametrize("bad", [dict(P=[[0, 0, 0.4]], cls=[0]), dict(P=[[0, 0, float("nan")]] * 21), dict(r=0.02),
                                 dict(r=float("nan")), dict(r=0.0001), dict(colour=[0, 0, float("inf")]), dict(cls=[3] * 21),
                                 dict(P=[[9, 0, Z]] * 21), dict(P=wire()["P"][:-1] + [[0, 0, float("nan")]])])
def test_a_wire_that_cannot_be_is_left_out_and_the_others_stay(tmp_path, bad):
    b, near = taken(tmp_path, wire(), wire(**bad), wire())
    assert b.scores["wires"]["number"] == 2 and len(b.warnings) == 1 and near.all()


COVER = (np.array([[x, y, Z - 0.01] for x, y in ((-0.08, -0.05), (0.08, -0.05), (0.08, 0.05), (-0.08, 0.05))]), np.array([[0, 1, 2], [0, 2, 3]]))


@pytest.mark.parametrize("x, y, stands", [((-0.07, 0.07), (0.05, 0.05), False),         # the cover's edge
                                          ((-0.12, 0.12), (-0.02, 0.03), True),         # a cable across it, past both its edges
                                          ((-0.05, 0.05), (-0.01, 0.01), True),         # one that lies on it with both its ends
                                          ((-0.03, 0.14), (0.05, 0.05), True)])         # one along its edge that goes on over the table
def test_the_edge_of_a_thing_is_no_wire_but_a_cable_on_it_is(tmp_path, x, y, stands):
    b = standing(tmp_path)
    b.plate["left"]["bare"]["img"][15:65, 25:95] = 200
    P = np.c_[np.linspace(*x, 21), np.linspace(*y, 21), np.full(21, Z - 0.01)]
    b.wire_step = Said([wire(P=P.tolist(), id=0, views=["left plate"], sure=True)])
    b.take_wires(parts=[dict(name="object_0", V=COVER[0], F=COVER[1], meta=dict(kind="object"))])
    w = json.load(open(tmp_path / "wires.json"))
    assert (b.tubes is not None) == stands == ("wires" in b.scores) and (len(w["wires"]), len(w["out"])) == (stands, not stands)
    assert not b.warnings and all("object_0" in o["why"] for o in w["out"])


def test_poor_wires_stand_only_beside_a_sure_one_of_some_length(tmp_path):
    long, short = (np.c_[np.linspace(-m / 2, m / 2, 21), np.zeros(21), np.full(21, Z - 0.004)].tolist() for m in (0.12, 0.04))
    for sure, P, n in ((False, long, None), (True, short, None), (True, long, 2)):
        b, _ = taken(tmp_path, wire(id=0, sure=False), wire(id=1, sure=sure, P=P))
        assert (b.scores.get("wires") or {}).get("number") == n and not b.warnings


def test_things_that_cannot_be_drawn_cost_no_wire(tmp_path):
    b = standing(tmp_path)
    b.wire_step = Said([wire(id=0, sure=False)])
    b.take_wires(parts=[dict(name="object_0", V=None, F=None, meta=dict(kind="object"))])
    assert len(b.warnings) == 1 and b.scores.get("wires", {}).get("number") == 1, b.warnings


def through(tmp_path, lo, hi, z=0.47, shown=False, gap=0, cls=2, kind="obstacle", later=None):
    """A wire along x that is guessed between its measured ends and runs through a box from lo to hi: (its places before, the
    wires after, how far each of their places is inside the box). later(build, box): the box is not there yet for take_wires."""
    b, n = standing(tmp_path), 61
    b.plate["left"]["bare"]["img"][39:42] = 200 if shown else 2
    b.plate["left"]["bare"]["img"][:, W // 2:W // 2 + gap] = 2
    P = np.c_[np.linspace(-0.12, 0.12, n), np.zeros(n), np.full(n, z)]
    b.wire_step = Said([wire(P=P.tolist(), id=0, r=0.002, cls=[0] * 6 + [cls] * (n - 12) + [0] * 6, sd=list(range(n)), colour=[[200] * 3] * n)])
    V = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
    F = np.array([[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1], [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]])
    box = [dict(name="object_0", V=V, F=F, meta=dict(kind=kind))]
    b.take_wires(parts=() if later else box)
    if later:
        later(b, box)
    assert not b.warnings
    got = json.load(open(tmp_path / "wires.json"))["wires"]
    return P, got, [np.minimum(np.array(w["P"]) - lo, hi - np.array(w["P"])).min(1) for w in got]


@pytest.mark.parametrize("kind, gap", [("object", 0), ("obstacle", 0), ("object", 12)])         # px where something hides it
def test_a_guess_that_a_picture_shows_runs_before_the_thing_and_stays_in_the_picture(tmp_path, kind, gap):
    P, (w,), (deep,) = through(tmp_path, (-0.03, -0.05, 0.44), (0.03, 0.05, 0.5), shown=True, kind=kind, gap=gap)
    X = np.array(w["P"])
    assert -0.003 < deep.max() < 0 and np.allclose(X[:, :2] / X[:, 2:], P[:, :2] / P[:, 2:]) and X[30, 2] < 0.4385
    assert (X[:6] == P[:6]).all() and (X[-6:] == P[-6:]).all() and not real.tight(X, 0.008).any()


@pytest.mark.parametrize("lo, hi, z", [((-0.03, -0.05, 0.40), (0.03, 0.01, 0.5), 0.47),     # beside it
                                       ((-0.03, -0.05, 0.47), (0.03, 0.05, 0.5), 0.49)])    # over it: not below, though that is nearer
def test_a_guess_that_no_picture_shows_goes_round_the_thing_where_that_is_near(tmp_path, lo, hi, z):
    P, (w,), (deep,) = through(tmp_path, lo, hi, z)
    X = np.array(w["P"])
    assert deep.max() < 0 and np.linalg.norm(X - P, axis=1).max() < 0.03 and X[:, 2].max() < z + 0.003
    assert (X[:6] == P[:6]).all() and (X[-6:] == P[-6:]).all() and not real.tight(X, 0.008).any()


@pytest.mark.parametrize("x, n", [(0.0, 2), (0.06, 1)])                 # the second leaves a piece of 3 cm: too short to stand
def test_a_guess_ends_at_a_thing_it_would_have_to_go_far_round(tmp_path, x, n):
    P, got, deep = through(tmp_path, (x - 0.03, -0.2, 0.3), (x + 0.03, 0.2, 0.5))
    assert len(got) == n and max(d.max() for d in deep) <= ws.TOUCH_M
    for w in got:
        assert len(w["P"]) == len(w["cls"]) == len(w["colour"]) and np.allclose(w["P"], P[w["sd"]])


@pytest.mark.parametrize("kept, high, n", [(True, 0.464, 1), (False, 0.464, 0), (True, 0.3, 0)])
def test_a_short_piece_of_the_last_full_scan_stands_if_it_is_only_moved(kept, high, n):
    """Its own one has given way to it. 4 cm, 6 mm deep in a thing; not if a part of it is cut off."""
    P = np.c_[np.linspace(-0.02, 0.02, 11), np.zeros(11), np.full(11, 0.47)]
    V = np.array([[x, y, z] for x in (-0.005, 0.2) for y in (-0.2, 0.2) for z in (high, 0.5)])
    F = np.array([[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1], [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]])
    w = wire(P=P.tolist(), id=0, r=0.002, cls=[2] * 11, sd=[0.001] * 11, colour=[[200] * 3] * 11, views=[], **dict(kept=True) if kept else {})
    said = []
    got = ws.kept_out([w], [("object_0", V, F)], {}, UP, said.append)
    assert len(got) == n and len(said) == 1 and all(len(g["P"]) == 11 and g["P"] != w["P"] for g in got) and (" 0 cut" in said[0]) == (high > 0.4)


@pytest.mark.parametrize("cls, top", [(0, 0.44), (2, 0.4675)])          # measured; guessed, but no deeper than one that lies on it
def test_what_is_measured_and_what_lies_on_a_thing_stays(tmp_path, cls, top):
    P, (w,), _ = through(tmp_path, (-0.03, -0.05, top), (0.03, 0.05, 0.5), cls=cls)
    assert w["P"] == P.tolist() and len(w["cls"]) == len(P)


@pytest.mark.parametrize("y, moves", [(0, True), (0.06, False)])        # in the wire's way, and beside it
def test_a_guess_is_kept_out_of_what_is_built_only_with_the_surroundings(tmp_path, monkeypatch, y, moves):
    def texture(b, box):
        first, hidden = b.wire_part, b.tubes.hidden
        monkeypatch.setattr(room, "Room", lambda *a, **k: types.SimpleNamespace(
            measure=lambda: None, floor_h=0, centre=0, R=0, meshes=[], parts=lambda: [], info={}))
        monkeypatch.setattr(surroundings, "Surroundings", lambda *a, **k: types.SimpleNamespace(parts=lambda: box, info={}))
        b.seeds, b.results, b.room, b.surroundings, b.view_list = [], {}, True, True, None
        b.support = types.SimpleNamespace(n=UP, d=Z)
        out = b.texture([dict(name="scene", V=b.V, F=b.F, texel=0.004, basis=None, label="", cls=np.zeros(3, np.uint8), meta=dict(kind="scene"))])
        assert [p["name"] for p in out] == ["scene", "object_0", "wires"] and b.tubes.hidden is hidden
        assert (out[-1] is not first) == moves == (out[-1]["V"][:, 2].min() < 0.44)
    P, (w,), (deep,) = through(tmp_path, (-0.03, y - 0.05, 0.44), (0.03, y + 0.05, 0.5), shown=True, kind="object", later=texture)
    assert deep.max() < 0 and (w["P"] != P.tolist()) == moves


def test_a_wire_that_leaves_the_scene_is_cut_where_it_does(tmp_path):
    P = np.array(wire()["P"])
    P[17:, 0] += 5
    P[3, 1] = -5
    b, _ = taken(tmp_path, wire(P=P.tolist(), sd=list(range(21)), colour=[[k, 0, 0] for k in range(21)]))
    w = b.tubes.wires[0]
    assert not b.warnings and np.allclose(w["C"][[0, -1]], P[[4, 16]]) and w["colour"][[0, -1], 0].tolist() == [4, 16]


def test_a_pose_far_from_the_builds_is_not_taken(tmp_path):
    def moved(x=0.0, deg=0.0):
        a, T = np.radians(deg), np.eye(4)
        T[:2, :2], T[0, 3] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]], x
        return T.tolist()
    for T, good in ((moved(0.006, 1), 1), (moved(0.02), 0), (moved(0, 2), 0), (moved(float("nan")), 0)):
        b, _ = taken(tmp_path, wire(), poses=dict(k1=T))
        assert len(b.tubes.poses) == good and len(b.warnings) == 1 - good


@pytest.mark.parametrize("what", ["part", "hide", "__init__"])
def test_a_mistake_in_the_wires_leaves_the_scan_as_without_them(tmp_path, monkeypatch, what):
    def wrong(*a, **k):
        raise IndexError("a mistake")
    monkeypatch.setattr(ws.Tubes, what, wrong)
    b, near = taken(tmp_path, wire())
    assert b.tubes is None and not b.scores and not near.any() and len(b.warnings) == 1


def test_the_tube_stands_in_the_scan_in_place_of_what_the_depth_cameras_saw_of_it(tmp_path, monkeypatch):
    g = np.arange(-30, 31) * 0.004                                      # the measured scene: a sheet the wire lies on
    V = np.stack([*(q.ravel() for q in np.meshgrid(g, g)), np.full(61 * 61, Z)], 1)
    i = (np.arange(60)[:, None] * 61 + np.arange(60)).ravel()
    F = np.r_[np.c_[i, i + 61, i + 1], np.c_[i + 1, i + 61, i + 62]]
    left = []
    for wires in ([], [wire()]):
        b = standing(tmp_path)
        b.V, b.F, b.h, b.seeds, b.results, b.support, b.rng = V, F, 0 * V[:, 0], [], {}, None, np.random.default_rng(0)
        b.robot_footprint, b.room, b.debug, b.surroundings, b.view_list = (lambda: None), False, None, False, None
        b.wire_step = Said(wires)
        parts = b.parts_geometry()
        left.append(b.scores["scene_cleanup"]["faces_in"])
        assert [p["name"] for p in b.texture(parts)] == ["scene"] + ["wires"] * len(wires)
    assert left == [len(F), len(F) - tubes().near(V[F].mean(1)).sum()] and left[1] < left[0] - 100


@pytest.mark.parametrize("solve", ["def solve(*a): return dict(wires=[])",
                                   "import os\ndef solve(*a): os._exit(3)",             # it dies at work,
                                   "import os\nos._exit(3)",                            # or before it was given anything,
                                   "def solve(*a): raise ValueError('no')",             # or says why,
                                   "import nothing_like_it",
                                   "def solve(*a): return dict(wires=[dict(P=[[0, 0, 0]], r=.003, cls=[0], colour=[0, 0, 0])])",
                                   "import time\ndef solve(*a): time.sleep(600)"])      # or never answers
def test_a_build_goes_on_without_wires(tmp_path, monkeypatch, solve):
    b = build(tmp_path, monkeypatch, solve)
    monkeypatch.setattr(ws.Step.take, "__defaults__", (6.0,))
    p = b.wire_step.process
    if solve.endswith("_exit(3)") and "def" not in solve:
        p.wait(20)
    t = time.monotonic()
    b.give_wires()
    b.take_wires()
    assert time.monotonic() - t < 15 and p.poll() is not None
    assert b.tubes is None and not b.scores and len(b.warnings) == (solve != "def solve(*a): return dict(wires=[])")


def test_the_process_ends_with_a_build_that_never_takes_its_answer(tmp_path, monkeypatch):
    pid = build(tmp_path, monkeypatch, GOOD).wire_step.process.pid       # the build is gone here
    with pytest.raises(ProcessLookupError):
        os.kill(pid, 0)


@pytest.mark.parametrize("assumed", [7, 21])
def test_the_tube_part_survives_the_scan_file_and_is_never_a_ghost(tmp_path, assumed):
    p = tubes(cls=[0] * (21 - assumed) + [2] * assumed).part()
    assert np.abs(np.hypot(p["V"][:-2, 1], p["V"][:-2, 2] - (Z - 0.004)) - 0.004).max() < 1e-9
    export.write(str(tmp_path / "scan"), [p], [], {}, "t", 1765000000000, "synthetic", log=lambda *a: None)
    q = scan_file.load(str(tmp_path / "scan")).parts[0]
    assert q.name == "wires" and np.allclose(np.reshape(q.positions, (-1, 3)), p["V"], atol=1e-6)
    assert set(bytes(q.classes)) == ({0, 2} if assumed < 21 else {2})
    assert q.tag == "mixed" and np.isnan(q.texel_completed_share)       # the headset takes neither for a ghost
    rows = np.clip(((1 - p["UV"][:, 1]) * ws.SHADES).astype(int), 0, ws.SHADES - 1)
    top, under = p["N"] @ UP > 0.9, p["N"] @ UP < -0.9
    assert p["tex"][rows[top], 0].mean() > 1.5 * p["tex"][rows[under], 0].mean()       # it looks round


def test_a_bend_stays_round_and_many_wires_stay_small():
    a = np.linspace(0, np.pi, 40)
    C = tubes(P=np.c_[0.01 * np.cos(a), 0.01 * np.sin(a), 0 * a + Z], cls=[0] * 40).wires[0]["C"]
    assert np.hypot(*(C[1:] + C[:-1])[:, :2].T / 2).min() > 0.0095
    many = ws.Tubes([wire(P=np.array(wire()["P"]) * [30, 1, 1])] * 10, UP).part()
    assert 25000 < len(many["F"]) <= 30000


def test_near_is_the_wire_and_nothing_else():
    X = np.array([[0, 0.0075, Z - 0.004], [0, 0.0085, Z - 0.004], [0.107, 0, Z - 0.004], [0.109, 0, Z - 0.004]])
    assert tubes().near(X).tolist() == [True, False, True, False]


def bake(hide, z=Z, **kinds):
    """The colours a camera paints on a rectangle at depth z that fills its picture, in which a dark band is the wire's."""
    x, y = np.array([-0.24, 0.24, 0.24, -0.24]) * z, np.array([-0.16, -0.16, 0.16, 0.16]) * z
    V, F = np.stack([x, y, np.full(4, z)], 1), np.array([[0, 2, 1], [0, 3, 2]])
    at = tx.Atlas([dict(name="it", V=V, F=F, texel=0.002, basis=None)], max_side=512)
    img = np.full((H, W, 3), 200, np.uint8)
    img[37:44, 22:98] = 20
    view = tx.View("left plate", img, np.ones((H, W), bool), K, np.eye(4), True, hide=hide)
    rgb, cls = (q.numpy(force=True) if hasattr(q, "numpy") else q
                for q in tx.bake(at, [view], [(V, F)], border_px=1, log=lambda *a: None, **kinds)[:2])
    return rgb.reshape(-1, 3)[cls.ravel() == 0]


def test_a_wire_is_painted_on_nothing_behind_it_and_what_is_before_it_keeps_its_paint():
    v = dict(plate=True, w=W, h=H, K=K, T=np.eye(4))
    hide = tubes().hide(v)
    wide = 0.006 * 200 / (Z - 0.004) + 1                                # its radius, the pose's 2 mm and a pixel
    on, mine = np.abs(np.arange(H) - H / 2), np.isfinite(hide)
    assert mine[on < wide - 0.5, 60].all() and not mine[on > wide + 1.5, 60].any()

    off = np.eye(4)
    off[1, 3] = 0.05                                                    # the build has this frame 5 cm wrong; the wires don't
    arm = dict(v, plate=False, name="k1", T=off)
    put = tubes(poses=dict(k1=np.eye(4)))
    assert (put.hide(arm) == hide).all() and (put.hide(dict(arm, name="k2")) == tubes().hide(arm)).all()
    assert np.isfinite(tubes().hide(dict(arm, T=np.eye(4)))).sum() > mine.sum()     # unplaced, it hides more

    table = dict(support_parts=(0,))
    for kind in (table, dict(object_parts=(0,)), {}):
        a, b = bake(None, **kind), bake(hide, **kind)
        assert a.min() < 0.5 * a.max() and b.min() > 0.9 * b.max() and 0.6 * len(a) < len(b)
        before = [len(bake(h, Z - 0.012, **kind)) for h in (None, hide)]            # a thing before the wire; no table is
        assert before[1] < before[0] if kind is table else before[1] == before[0]


def test_a_wire_is_not_painted_on_the_room_behind_it():
    t, blue = tubes(), (40, 90, 200)
    v = dict(name="left plate", plate=True, T=np.eye(4), K=K, w=W, h=H)
    t.hidden = {"left plate": t.hide(v)}
    img = np.full((H, W, 3), 230, np.uint8)
    y, half = K[1, 2], 0.004 * K[0, 0] / (Z - 0.004)
    img[int(np.floor(y - half)):int(np.ceil(y + half)) + 1, 20:101] = blue        # the wire as this camera sees it
    table = types.SimpleNamespace(n=UP, d=Z, o=np.array([0, 0, Z]), u=np.array([1.0, 0, 0]), v=np.array([0, -1.0, 0]),
                                  observed=np.ones((1, 1), bool), completed=np.zeros((1, 1), bool),
                                  cell_centres=lambda: np.array([[[0, 0, Z]]]))
    aside = np.array([[9, 9, 1], [9.1, 9, 1], [9, 9.1, 1.0]]), np.array([[0, 1, 2]])
    plate = dict(img=img, valid=np.ones((H, W), bool), K=K, T=np.eye(4), w=W, h=H)

    def blues(wires):
        floor = room.Room(table, dict(left=plate), {}, [aside], wires=wires, log=lambda *a: None).parts()[1]
        assert (floor["cls_tex"] == 0).sum() > 500         # the camera painted the floor around it
        return int((floor["tex"][..., 2].astype(int) - floor["tex"][..., 0] > 8).sum())
    assert blues(None) > 50 and blues(t) == 0


def test_the_far_room_seen_between_wires_stays():
    """A red patch the wires' hidden pixels part from the rest of the picture; without wires a patch as lonely is dropped."""
    img, ring = np.full((H, W, 3), 200, np.uint8), np.zeros((H, W), bool)
    img[33:47, 53:67], ring[3:77, 23:97] = (230, 40, 40), True
    ring[33:47, 53:67] = False
    T = np.eye(4)
    T[:3, :3] = [[0, 1, 0], [0, 0, 1], [1, 0, 0]]                                # it looks level across the table
    table = types.SimpleNamespace(n=UP, d=Z, o=np.array([0, 0, Z]), u=np.array([1.0, 0, 0]), v=np.array([0, -1.0, 0]),
                                  observed=np.ones((1, 1), bool), completed=np.zeros((1, 1), bool),
                                  cell_centres=lambda: np.array([[[0, 0, Z]]]))
    aside = np.array([[-9, 9, 1], [-9.1, 9, 1], [-9, 9.1, 1.0]]), np.array([[0, 1, 2]])

    def reds(valid, wires):
        plate = dict(img=img, valid=valid, K=K, T=T, w=W, h=H)
        far = room.Room(table, dict(left=plate), {}, [aside], wires=wires, log=lambda *a: None).parts()[0]
        rgb = far["tex"][far["cls_tex"] == 0].astype(int)
        assert len(rgb) > 500
        return int((rgb[:, 0] - rgb[:, 2] > 100).sum())
    wires = types.SimpleNamespace(hidden={"left plate": np.where(ring, 0.3, np.inf)})
    assert reds(~ring, None) == 0 and reds(np.ones((H, W), bool), wires) > 20


KILLED = """
import os, sys, time
import numpy as np
from teleop_recon import wirestep
from teleop_recon.build import Build, Timer
from tests.test_wirestep import standing
b = standing(sys.argv[1])
b.wires, b.registration, b.calib_path, b.rig = True, None, None, None
for name in ("load", "arm_frames", "arm_begin", "plates", "pair", "register", "fuse", "keyframes", "mesh", "place_wires", "arm_fix", "objects"):
    setattr(b, name, lambda: None)
start = wirestep.Step
wirestep.Step = lambda: start("standin_wires", "standin_lines")
def fit():
    print("fit", b.wire_step.process.pid, flush=True)
    time.sleep(120)
b.debug, b.fit, b.T = "", fit, Timer(print)
b.run()
"""
SLOW = """
import os, time
def here(what):
    open(os.path.join(os.path.dirname(__file__), what + str(os.getpid())), "w").close()
    time.sleep(120)
"""


def test_a_build_that_ends_early_drops_what_still_waits_for_the_model(tmp_path):
    b, go = standing(tmp_path), threading.Event()
    b.sam_ahead = types.SimpleNamespace(pool=ThreadPoolExecutor(1))
    under_way, waits = b.sam_ahead.pool.submit(go.wait, 20), b.sam_ahead.pool.submit(lambda: None)
    stopped = []
    b.wire_step, b.arm_pictures = types.SimpleNamespace(stop=lambda: stopped.append(1)), types.SimpleNamespace(stopped=False)

    def ctrl_c():
        raise KeyboardInterrupt
    b.stages = ctrl_c
    try:
        with pytest.raises(KeyboardInterrupt):
            b.run()
        assert waits.cancelled() and not under_way.done() and stopped == [1] and b.arm_pictures.stopped
    finally:
        go.set()


def test_the_arms_pictures_are_not_searched_for_a_build_that_has_ended(monkeypatch):
    monkeypatch.setattr(armplace, "choose", lambda *a: np.arange(1))
    with pytest.raises(CancelledError):
        armplace.Pictures.taken(types.SimpleNamespace(place=len, q=[0], t=0, rec=0, speed=0, load=len, stopped=True))


@pytest.mark.parametrize("sig", [signal.SIGTERM, signal.SIGINT, signal.SIGKILL])
@pytest.mark.parametrize("at", ["find", "solve"])
def test_a_build_killed_in_its_fit_leaves_nothing_behind(tmp_path, sig, at):
    """The whole Build.run with stages of its own: the wire step is at work, in its workers or in the solve, when it ends."""
    (tmp_path / "slow.py").write_text(SLOW)
    lines = LINES.replace("return [dict(sum", "import slow; slow.here('at'); return [dict(sum") if at == "find" else LINES
    (tmp_path / "standin_lines.py").write_text(lines)
    (tmp_path / "standin_wires.py").write_text("import slow\ndef solve(*a): slow.here('at')\n")
    (tmp_path / "killed.py").write_text(KILLED)
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    shm = set(os.listdir("/dev/shm")) if os.path.isdir("/dev/shm") else set()
    env = dict(os.environ, PYTHONPATH=os.pathsep.join([here, str(tmp_path), os.environ.get("PYTHONPATH", "")]))
    p = subprocess.Popen([sys.executable, str(tmp_path / "killed.py"), str(tmp_path)], stdout=subprocess.PIPE,
                         stderr=subprocess.PIPE, text=True, start_new_session=True, env=env,      # Ctrl+C as in a terminal,
                         preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))         # also in a background job
    try:
        fit = next((l for l in p.stdout if l.startswith("fit")), None)
        assert fit, p.stderr.read()[-300:]
        step = int(fit.split()[1])
        end = time.monotonic() + 40
        while not (at_work := [int(f.name[2:]) for f in tmp_path.glob("at[0-9]*")]):
            assert time.monotonic() < end and p.poll() is None
            time.sleep(0.1)
        os.killpg(p.pid, sig) if sig == signal.SIGINT else p.send_signal(sig)      # Ctrl+C goes to the whole group
        p.communicate(timeout=90)               # after Ctrl+C the model finishes its picture: half a minute on one core
        assert p.returncode in (-sig, 1)
        for pid in [step] + at_work:
            end = time.monotonic() + 10
            while running(pid):
                assert time.monotonic() < end, f"process {pid} lives on"
                time.sleep(0.1)
        assert not os.path.isdir("/dev/shm") or not {f for f in set(os.listdir("/dev/shm")) - shm if f.startswith("tmp")}
    finally:
        if p.poll() is None:
            os.killpg(p.pid, signal.SIGKILL)
