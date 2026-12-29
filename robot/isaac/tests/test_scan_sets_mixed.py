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
    pytest.importorskip("open3d")
    d = {"scene": "t-1", "set": "t", "seed": 3, "table": {}, "room": {}, "objects": [
        {"name": "a", "asset": f"made/{recipe}", "size_mm": list(size), "at": [0.4, 0.1], "yaw_deg": 30, "turned_deg": mixed.lying(recipe, size)}]}
    bodies = scene.build(d, pictures=False)
    assert not compose.check(bodies)
    assert np.ptp(bodies[-1].points()[:, 2]) * 1e3 < size[0] * 1.2


def test_a_group_is_dealt_as_asked_repeats_and_stands():
    pytest.importorskip("open3d")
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
    pytest.importorskip("open3d")
    for d in mixed.tables(first, count, seed):
        with open(os.path.join(SCENES, d["scene"] + ".json"), encoding="utf-8") as f:
            assert json.loads(json.dumps(d)) == json.load(f), d["scene"]


def test_a_group_of_evenings_is_dealt_print_and_cables_and_stands():
    pytest.importorskip("open3d")
    old, new = mixed.hand(6, 9), mixed.hand(6, 9, evenings=True)
    assert all(c["errors"] == "evening" and {**c, "errors": 0} == {**o, "errors": 0, "detail": c["detail"], "cables": c["cables"]} for o, c in zip(old, new))
    assert sorted(c["detail"] for c in new) == sorted(mixed.DETAIL) and [c["detail"] for c in new if c["cables"]].count("plain") == 1 and sum(c["cables"] for c in new) == 2
    pick = [next(i for i, c in enumerate(new) if c["cables"] and c["detail"] == "plain"), next(i for i, c in enumerate(new) if c["detail"] == "rich")]
    group = [mixed.table(f"t-0{i + 1}", 901 + i, new[i]) for i in pick]
    plain = [mixed.table(f"t-0{i + 1}", 901 + i, old[i]) for i in pick[:1]]
    assert all(d["evening"] == "drawn" and d["errors"] == "evening" for d in group) and not any("evening" in d for d in plain)
    of = {k: [d for d in group if k in d["tags"]] for k in ("rich", "plain", "cables")}
    assert [len(x) for x in of.values()] == [1, 1, 1 + new[pick[1]]["cables"]]
    for a, b in zip(plain, group):          # the same things at the same places: only what is painted on them and the cables are new
        assert [(o["name"], o["size_mm"], o["at"]) for o in a["objects"]] == [(o["name"], o["size_mm"], o["at"]) for o in b["objects"]]
    looks = lambda d: [o["look"]["kind"] for o in d["objects"]]
    for d in of["rich"]:
        assert d["table"]["look"]["kind"] in ("wood", "speckle")
        for o in d["objects"]:
            can = {x.split()[0] for x in (mixed.KINDS | mixed.THIN)[o["name"].rsplit("-", 1)[0]][3]}
            assert o["look"]["kind"] in can and (o["look"]["kind"] in mixed.PICTURES or not can & set(mixed.PICTURES)), o["name"]
    for d in of["plain"]:
        assert d["table"]["look"]["kind"] in ("laminate", "plain") and sorted(looks(d)) == ["label"] + ["plain"] * (len(d["objects"]) - 1)
        assert not any(t["name"].startswith("poster") for t in d["room"]["things"])
    for d in of["cables"]:
        bodies = scene.build(scene.load(json.loads(scene.as_text(d))), pictures=False)
        assert not compose.check(bodies)
        line = {t["name"]: (np.array(t["path_m"]), t["size_mm"][0] / 1e3) for t in d["room"]["things"] if t["kind"] == "cable"}
        assert set(line) == {"cable-black", "cable-blue", "cable-thin"}
        (p, a), (q, b), (s, c) = (line[f"cable-{n}"] for n in ("black", "blue", "thin"))
        assert 0.007 <= a <= 0.009 and 0.005 <= b <= 0.006 and 0.003 <= c <= 0.0045
        for x in (p, q):
            assert 0.4 <= np.linalg.norm(np.diff(x, axis=0), axis=1).sum() <= 0.95
        far = np.linalg.norm(p[:, None, :2] - p[None, :, :2], axis=2)
        i, j = np.unravel_index(np.argmin(far + 9 * (np.abs(np.arange(len(p))[:, None] - np.arange(len(p))) < 40)), far.shape)
        assert far[i, j] < 0.003 and a * 0.97 < abs(p[i, 2] - p[j, 2]) < 1.5 * a        # over itself, touching or nearly
        near = np.linalg.norm(p[:, None, :2] - q[None, :, :2], axis=2)
        i, j = np.unravel_index(np.argmin(near), near.shape)
        assert near.min() < 0.003 and q[j, 2] - p[i, 2] > 0.97 * (a + b) / 2             # the blue one over the black one
        seen = np.vstack([x.points()[:, :2] for x in bodies if x.name in {o["name"] for o in d["objects"]}])
        assert min(np.linalg.norm(seen - x, axis=1).min() for x in q[:, :2]) - b / 2 < 0.016       # seen from above
        assert 0.055 < s[0, 2] - scene.TABLE_Z < 0.165 and s[-1, 2] - scene.TABLE_Z < c


@pytest.mark.parametrize("first, seed", [("practice-29", 2712), ("practice-35", 3535)])
def test_without_evenings_a_groups_first_table_is_as_it_was(first, seed):
    pytest.importorskip("open3d")
    with open(os.path.join(SCENES, first + ".json"), encoding="utf-8") as f:
        assert json.loads(json.dumps(mixed.table(first, 100 * seed + int(first[-2:]), mixed.hand(6, seed)[0], [f"drawn-{seed}"]))) == json.load(f)
