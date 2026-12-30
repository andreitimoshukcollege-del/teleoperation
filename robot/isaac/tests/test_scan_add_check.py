"""What scan_add_check.py works out without Isaac: its steps, and what a step is judged by when something before it was refused."""

import pytest

pytest.importorskip("scipy")  # the pieces' convex hulls

import scan_add_check as check
from teleop_isaac import scan_world, wire
from test_scan_world import manifest, write

POSE = (0.4, 0.1, 0.0, 1.0, 0.0, 0.0, 0.0)


def step(object_id, **more):
    return {"kind": "x", "entries": [(check.FIX, object_id, POSE)], "outcome": wire.APPLIED, "stopped": 0, "free": [], **more}


def test_a_step_on_a_thing_that_was_never_added_says_so():
    before = {"poses": {2: POSE, 201: POSE}}
    assert check.not_there(step(210), before) == [210]  # moved, taken away or brought back
    assert check.not_there(step(210, file="cup", revision=2), before) == [210]  # the next shape of what is not there
    assert check.not_there(step(210, file="box", revision=1), before) == []  # this one adds it
    assert check.not_there(step(201), before) == [] == check.not_there(step(2), before)


def test_the_plans_other_new_things_are_not_asked_for():
    """Both rounds' new things have names from the start: asking for one that is not there yet was a KeyError."""
    names, before = {2: "low", 200: "box", 210: "box"}, {"poses": {2: POSE}, "flags": {2: 0}}
    s = step(200, file="box", revision=1, in_others_mm=0.0, gives_way=[], on_a_thing=[])
    assert check.present(names, before, s) == {2: "low", 200: "box"}
    after = [{"poses": {2: POSE, 200: POSE}, "flags": {2: 0, 200: 0}, "revision": 1}]
    assert check.judge(s, (0, wire.APPLIED, 0, 1, [(200, POSE)]), {**before, "revision": 0}, after, check.present(names, before, s))["ok"]


def test_new_things_stand_upright_on_a_table_that_is_not_level(tmp_path):
    """Upright in base_link they stood on an edge, and settling flat looked like a failure of the simulation."""
    m, a = manifest(), 0.03
    normal = [0.0, -check.math.sin(a), check.math.cos(a)]
    m["physics"]["table"]["normal"] = normal
    planner = check.AddPlanner(scan_world.load(write(tmp_path / "a.tscan", m)), [], {n: check.write(str(tmp_path), n) for n in check.SHAPES}, 200)
    assert planner.new("a box", "box", planner.spots())
    assert scan_world.rotation(planner.steps[0]["entries"][0][2][3:])[:, 2] == pytest.approx(normal, abs=1e-6)


def test_the_ring_stands_free_and_a_second_one_round_the_can(tmp_path):
    scan = scan_world.load(write(tmp_path / "a.tscan", manifest()))
    planner = check.AddPlanner(scan, [], {n: check.write(str(tmp_path), n) for n in check.SHAPES}, 200)
    steps = {s["kind"]: s for s in planner.plan()}
    at = {k: steps[k]["entries"][0][2] for k in ("a box", "a can", "a ring of 32 pieces", "a ring pressed round the can")}
    assert check.math.dist(at["a ring of 32 pieces"][:2], at["a can"][:2]) > check.APART_M
    assert at["a ring pressed round the can"][:2] == pytest.approx(at["a can"][:2])
    assert steps["a ring pressed round the can"]["in_others_mm"] > 0.05
    kinds = [s["kind"] for s in planner.steps]
    k = kinds.index("the next shape of what is away")
    assert kinds[k - 1:k + 2] == ["a new thing is taken away", "the next shape of what is away", "a new thing is brought back"]
    assert steps[kinds[k]]["entries"][0][0] == check.AWAY and steps["the can becomes a cup"]["entries"][0][0] == check.FIX
