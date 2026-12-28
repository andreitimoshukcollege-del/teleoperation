"""Tables drawn from a seed: they repeat, they stand, and a group has the spread that was asked for."""
import json
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
pytest.importorskip("cv2")
from scan_sets import compose, mixed, scene, shapes  # noqa: E402

SCENES = os.path.join(os.path.dirname(scene.__file__), "scenes")


def test_a_round_table_is_round():
    d = {"scene": "t-1", "set": "t", "seed": 3, "table": {"size_m": [0.9, 0.9, 0.03], "at": [0.3, 0.0], "round": True}, "room": {}, "objects": []}
    table = scene.build(d)[0]
    V, F, _ = shapes.joined(table.parts)
    assert shapes.is_closed(F) and shapes.volume(V, F) == pytest.approx(np.pi * 0.45 ** 2 * 0.03, rel=2e-3)
    assert np.allclose(np.linalg.norm(table.info["outline_m"], axis=1), 0.45) and np.ptp(table.points()[:, 2]) == pytest.approx(0.03)
    assert table.points()[:, 2].max() == pytest.approx(scene.TABLE_Z)


@pytest.mark.parametrize("recipe, size", [("torch", (44, 44, 170)), ("screwdriver", (32, 32, 210)), ("bottle", (70, 70, 210)), ("can", (66, 66, 100))])
def test_a_round_thing_lies_on_two_rims(recipe, size):
    d = {"scene": "t-1", "set": "t", "seed": 3, "table": {}, "room": {}, "objects": [
        {"name": "a", "asset": f"made/{recipe}", "size_mm": list(size), "at": [0.4, 0.1], "yaw_deg": 30, "turned_deg": mixed.lying(recipe, size)}]}
    bodies = scene.build(d, pictures=False)
    assert not compose.check(bodies)
    assert np.ptp(bodies[-1].points()[:, 2]) * 1e3 < size[0] * 1.2


def test_a_group_is_dealt_as_asked_repeats_and_stands():
    group = mixed.tables("t-05", 6, 4)
    assert [d["scene"] for d in group] == [f"t-{n:02d}" for n in range(5, 11)]
    assert group[2] == mixed.table("t-07", 407, mixed.hand(6, 4)[2], ["drawn-4"])
    assert sum(d["femto_mode"] == "wfov_binned" for d in group) == 4 and sum(d["errors"] == "1220" for d in group) == 1
    many = [len(d["objects"]) for d in group]
    assert sum(10 <= n <= 12 for n in many) == 1 and sum(4 <= n <= 9 for n in many) == 5
    flat = [sum(min(o["size_mm"]) < 20 and "turned_deg" not in o for o in d["objects"]) for d in group]
    assert sum(n > 0 for n in flat) >= 2
    a, b = mixed.ARM_LOW
    for d in group:
        assert not compose.check(scene.build(scene.load(json.loads(scene.as_text(d))), pictures=False))
        for body in scene.build(d, pictures=False):
            P = body.points()
            if body.kind == "object" and P[:, 2].max() > scene.TABLE_Z + 1e-3 * mixed.FREE_MM + 0.003:      # out of the arm's way
                assert (P[:, 0].min() > b[0] - 0.02) or (P[:, 1].min() > b[1] - 0.02) or (P[:, 1].max() < a[1] + 0.02), body.name


@pytest.mark.parametrize("first, count, seed", [("practice-29", 6, 2712)])
def test_the_drawn_tables_are_what_their_seed_gives(first, count, seed):
    """Nobody has moved a thing afterwards."""
    for d in mixed.tables(first, count, seed):
        with open(os.path.join(SCENES, d["scene"] + ".json"), encoding="utf-8") as f:
            assert json.loads(json.dumps(d)) == json.load(f), d["scene"]
