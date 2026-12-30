"""What scan_chain_plan.py works out: the hand's ways beside a thing, and why a thing has none. The app's IK is played by a stand-in."""

import itertools
import math

import numpy as np
import pytest

pytest.importorskip("scipy")  # the arm's convex hulls

import scan_chain_plan as plan
import scan_world_check as check
from teleop_isaac import scan_world, servo
from teleop_isaac.jetrover_bridge import HOME
from test_scan_world import manifest, write


class Lets:
    """Every pose of the hand comes true at once; ``answer`` is what stops it."""

    def __init__(self, arm, **answer):
        self.arm, self.answer = arm, {"refused": None, "off_s": -1, "off_why": None, "aside": [], **answer}

    def track(self, start, knots, strict=False):
        self.last = knots
        return {"rows": [[k[0], *start] for k in knots], **self.answer}


def planner(tmp_path, **answer):
    scan = scan_world.load(write(tmp_path / "a.tscan", manifest()))
    model, arm = servo.SimModel.load(), check.Arm()
    pulses = scan_world.start_pulses(scan, model, servo.home_pulses(model, HOME))
    q0 = np.array([model.value(m, pulses[m]) for m in range(1, 6)])
    return plan.Planner(scan, arm, Lets(arm, **answer), q0, model.value(10, model.motors[10].closed_pulse), check.parse_args([]).stiffness)


def test_the_first_frame_after_a_reset_has_one_limit_for_all():
    assert check.BACK_MM == 0.5
    assert not hasattr(check, "limits_after_reset")


def test_the_wrist_is_where_the_joints_put_it():
    arm = check.Arm()
    p, pitch, roll = np.array([0.22, 0.08, -0.12]), math.radians(-60), 0.3
    q = arm.ik(p, pitch, roll)
    x, y, z, a, r = plan.wrist_of(q)
    assert (a, r) == pytest.approx((pitch, roll))
    ahead = np.array([math.cos(q[0]) * math.cos(pitch), math.sin(q[0]) * math.cos(pitch), math.sin(pitch)])
    on = (p - [x, y, z]) @ ahead
    assert 0.05 < on < 0.25 and np.linalg.norm(p - [x, y, z] - on * ahead) < 0.02  # the pads lie straight ahead of the wrist


def test_two_paths_as_one():
    a = plan.timed([[0.2, 0, 0, 0, 0], [0.2, 0, 0.1, 0, 0]])
    assert a[-1][0] == pytest.approx(0.1 / plan.WAY_M_S)
    both = plan.after(a, [[0.0, 0.2, 0, 0.1, 0, 0], [1.0, 0.3, 0, 0.1, 0, 0]])
    assert [k[0] for k in both] == pytest.approx([0, a[-1][0], a[-1][0] + 1])


def test_the_way_goes_up_over_and_down(tmp_path):
    p = planner(tmp_path)
    above = [0.0, 0.2, 0.05, math.radians(-60), 0.0]
    way = p.travel(above, 0.24, None)
    assert way[0] == plan.wrist_of(p.q0) and way[-1] == above
    assert all(k[2] == 0.24 for k in way[1:-1])


@pytest.mark.parametrize("answer, why", [
    ({"refused": "wrist.0 against Body.1 at command 3 of 9"}, plan.CHASSIS),
    ({"refused": "gripper.1 against the floor at command 3 of 9"}, plan.FLOOR),
    ({"off_s": 0.0, "off_why": "body"}, plan.CHASSIS),
    ({"off_s": 0.0, "off_why": "floor"}, plan.FLOOR),
    ({"off_s": 0.0, "off_why": "range"}, plan.OUT_OF_REACH),
    ({"off_s": 0.0, "off_why": "height"}, plan.FLOOR),
])
def test_what_stops_the_hand_is_the_things_reason(tmp_path, answer, why):
    p = planner(tmp_path, **answer)
    some = list(itertools.islice(p.candidates(0), 40))
    p.candidates = lambda i: some
    found, reason = p.pushes(0)
    assert (found, reason) == ([], why)


def test_a_push_counts_only_where_the_arm_follows_the_hand():
    stopped = {"aside": [{"from": 0.06, "to": 0.5, "why": "range"}, {"from": 1.97, "to": 6.15, "why": "body"}, {"from": 6.6, "to": 8.0, "why": "range"}]}
    assert plan.kept_aside(stopped, 2.8, 4.9) == "body"  # stood still all through the push, though the last frame aside is long after it
    assert plan.kept_aside(stopped, 0.6, 1.9) is None
    assert plan.kept_aside({"aside": []}, 0, 9) is None


@pytest.mark.parametrize("why, reason", [("body", plan.CHASSIS), ("height", plan.FLOOR), ("range", plan.OUT_OF_REACH)])
def test_an_arm_that_stops_on_the_way_down_is_no_push(tmp_path, why, reason):
    p = planner(tmp_path)
    assert p.pushes(1)[0]
    p.hand.answer["aside"] = [{"from": 0.5, "to": 60.0, "mm": 179.0, "why": why}]
    assert p.pushes(1) == ([], reason)
