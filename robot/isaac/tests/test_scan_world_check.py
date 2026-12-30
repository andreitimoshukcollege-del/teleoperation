"""What scan_world_check.py works out without Isaac: where it pushes, and how exactly a thing must be back after RESET."""

import copy
import math

import numpy as np
import pytest

pytest.importorskip("scipy")  # the arm's convex hulls

import scan_world_check as check
from teleop_isaac import scan_world, servo
from teleop_isaac.jetrover_bridge import HOME
from test_scan_world import manifest, write

UP = np.array([0.0, 0.0, 1.0])


def test_the_push_is_straight_with_both_fingers_at_the_same_time(tmp_path):
    scan = scan_world.load(write(tmp_path / "a.tscan", manifest()))
    model, arm = servo.SimModel.load(), check.Arm()
    pulses = scan_world.start_pulses(scan, model, servo.home_pulses(model, HOME))
    closed = model.value(10, model.motors[10].closed_pulse)
    i, _, push, _ = check.plan_push(scan, arm, np.array([model.value(m, pulses[m]) for m in range(1, 6)]), closed)
    m = scan_world.ScanModel(scan)
    shape = m.shape(i, m.home[i])
    first = [next(k for k, q in enumerate(push) if scan_world.nearer(arm.at(q, closed)[f], shape, 0.0)) for f in ("left_finger", "right_finger")]
    assert abs(first[0] - first[1]) * (check.BACK_M + check.ON_M) / len(push) <= check.TOGETHER_M + 1e-9
    way = arm.pads(push[-1]) - arm.pads(push[0])
    assert max(abs(way[:2])) / math.hypot(*way[:2]) > 0.999  # along one of the box's own axes


def test_flat_sides_of_a_turned_box():
    t = math.radians(30)
    turn = np.array([[math.cos(t), -math.sin(t), 0], [math.sin(t), math.cos(t), 0], [0, 0, 1.0]])
    piece = scan_world.Piece.of_box((0, 0, 0), np.eye(3), (0.03, 0.02, 0.025))
    sides = check.flat_sides([piece.moved(turn, np.zeros(3))], UP)
    assert sorted(round(math.degrees(math.atan2(u[1], u[0]))) for u in sides) == [-150, -60, 30, 120]


def test_only_things_the_scan_has_inside_each_other_may_be_further_off(tmp_path):
    m = copy.deepcopy(manifest())
    m["part_meta"]["low"]["physics"]["notes"] = {"overlap_mm": 23.5}
    m["part_meta"]["high"]["physics"]["notes"] = {"overlap_mm": 9.9}
    limits = check.limits_after_reset(write(tmp_path / "a.tscan", m))
    assert (limits[2], limits[4]) == (0.3, 0.1)


def test_the_push_of_the_check_is_the_first_of_all(tmp_path):
    scan = scan_world.load(write(tmp_path / "a.tscan", manifest()))
    model, arm = servo.SimModel.load(), check.Arm()
    pulses = scan_world.start_pulses(scan, model, servo.home_pulses(model, HOME))
    args = scan, arm, np.array([model.value(m, pulses[m]) for m in range(1, 6)]), model.value(10, model.motors[10].closed_pulse)
    enough = set()
    pushes = check.plan_pushes(*args, enough)
    first, second = next(pushes), next(pushes)
    one = check.plan_push(*args)
    assert one[0] == first[0] and all(np.array_equal(a, b) for a, b in zip(one[1:], first[1:]))
    assert not np.array_equal(first[1], second[1]) or not np.array_equal(first[2], second[2])
