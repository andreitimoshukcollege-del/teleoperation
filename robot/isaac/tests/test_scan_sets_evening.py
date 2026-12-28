"""An evening of its own for every table (scan_sets/evening.py): the same twice, inside its ranges, and nothing changed without it."""
import os
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip("cv2")
from scan_sets import colour, errors, evening, femto, scene, sensors  # noqa: E402
from scan_sets.rig import load_rig, numbers  # noqa: E402
from test_scan_sets_femto import look  # noqa: E402


@pytest.fixture(autouse=True)
def fitted():
    yield
    evening.put({})


def every(e):
    return [(k, x) for k, v in e.items() for x in (v.values() if isinstance(v, dict) else [v])]


def test_a_seed_is_an_evening_and_every_number_is_in_its_range():
    for mode in ("narrow", "wide"):
        many = [evening.draw(s, mode) for s in range(40)]
        assert many[3] == evening.draw(3, mode) and many[3] != many[4]
        for name, row in evening.rows().items():
            for c in row.get("each", [""]):
                lo, hi = evening.span(row, mode, c)
                v = [e[name][c] if c else e[name] for e in many]
                assert lo - 1e-3 <= min(v) and max(v) <= hi + 1e-3 and np.ptp(v) >= 0.7 * (hi - lo), name
            assert row["does"] and row["days"] and row["way"] in ("times", "plus")


def test_every_row_changes_its_model():
    for name, row in evening.rows().items():
        if row["of"] == "femto" and "numbers" in row:
            for size in ((640, 576), (512, 512)):
                evening.put({})
                n = femto.numbers(size, "right_depth")
                evening.put({name: {"left": 1.0 if row["way"] == "times" else 0.0, "right": 1.5}})
                assert femto.numbers(size, "left_depth") == n != femto.numbers(size, "right_depth"), name


def test_without_an_evening_the_models_numbers_are_the_files():
    for size, mode in (((640, 576), "narrow"), ((512, 512), "wide")):
        n = femto._numbers()
        for side in ("left_depth", "right_depth"):
            assert femto.numbers(size, side) == {k: v["value"] for k, v in (n["both"] | n[mode]).items()}
    evening.put(evening.draw(1))
    femto.numbers((640, 576), "left")
    evening.put({})
    assert femto.numbers((640, 576)) == {k: v["value"] for k, v in (n["both"] | n["narrow"]).items()}       # the file's lists stay as they are
    assert errors.draw("1220", 7).colour_off is None and "colour_off_deg" not in errors.draw("1220", 7).as_dict()


def test_putting_an_evening_changes_the_picture_and_taking_it_back_restores_it():
    c, L, r = look("nfov_unbinned", 0.9, 1.0)
    a = sensors.femto_depth(L, c, 7, 3, r)
    evening.put(evening.draw(5))
    b = sensors.femto_depth(L, c, 7, 3, r)
    evening.put({})
    assert (a != b).mean() > 0.05 and (sensors.femto_depth(L, c, 7, 3, r) == a).all()


def test_a_description_draws_gives_or_leaves_its_evening():
    d = scene.load(os.path.join(os.path.dirname(scene.__file__), "scenes", "pilot-01.json"))
    assert evening.of(d) == {} and evening.of({**d, "evening": "drawn"}) == evening.draw(d["seed"])
    assert evening.of(scene.load({**d, "evening": {"blur": 1.2}})) == {"blur": 1.2}
    for wrong in ("tonight", {"blurr": 1}, {"blur": {"left": 1}}):
        with pytest.raises(ValueError):
            evening.of({**d, "evening": wrong})


def test_things_read_further_or_nearer_by_the_evening():
    class World:
        bodies = scene.build(scene.load(os.path.join(os.path.dirname(scene.__file__), "scenes", "pilot-01.json")), 1, pictures=False)

    a = femto.things(World, 1)["far"]
    evening.put({"far": {"left": -4.0, "right": -8.0}, "far_own": 2.0})
    d = (femto.things(World, 1)["far"] - a)[[b.kind == "object" for b in World.bodies] + [False]][:, 0]
    assert (np.abs(d - [-4, -8]) <= 2.001).all() and np.ptp(d, axis=0).min() > 0.5


def test_errors_of_an_evening():
    rig, off = load_rig(), 0
    for seed in range(60):
        e = errors.draw("evening", seed)
        assert all(lo <= e.sizes[k] <= hi for k, (lo, hi) in errors.EVENING.items())
        true = e.true_rig(rig)
        told = e.told(true)
        for side in ("left", "right"):  # the scan is told the factory's way from colour to depth, whatever is true
            f = np.array(numbers()["cameras"][side]["T_color_depth"])
            assert np.abs(np.linalg.inv(told[f"{side}_color"]) @ told[f"{side}_depth"] - f).max() < 2e-4
            assert np.allclose(told[f"{side}_color"], e.moves[f"{side}_color"] @ rig[f"{side}_color"].T_parent_cam)
        assert len(e.colour_off) <= 1
        for side in e.colour_off:
            off += 1
            p = np.array([[0, 0, 1.0]]) @ (np.linalg.inv(true[f"{side}_color"].T_parent_cam) @ rig[f"{side}_color"].T_parent_cam)[:3, :3].T
            px = np.linalg.norm(rig[f"{side}_color"].project(p) - rig[f"{side}_color"].project([[0, 0, 1.0]]))
            assert 3.5 < px < 16 and set(e.as_dict(true)["colour_off_deg"]) == {side}
    assert 6 <= off <= 25


def test_every_colour_number_changes_its_own_camera_only():
    light = np.geomspace(0.001, 1.5, 128 * 96, dtype=np.float32).reshape(96, 128, 1) * np.float32([1, 0.9, 0.8]) * (1 + np.arange(128) // 8 % 2)[:, None].astype(np.float32)
    cams = {c: SimpleNamespace(name=f"{c}_color") for c in ("left", "right", "arm")}
    sensors_linear, sensors.linear = sensors.linear, lambda *a: light
    M = np.eye(4)
    M[0, 3] = 0.02
    moves = (np.full(light.shape[:2], 0.4, np.float32), np.dstack([*np.meshgrid(np.linspace(-.5, .5, 128), np.linspace(-.4, .4, 96)), np.ones(light.shape[:2])]),
             np.diag([128.0, 128.0, 1.0]), np.eye(4), M, 0.07)
    see = lambda c: sensors.colour(None, cams[c], np.random.default_rng(3), {}, seed=4, name=c, t=4.0, moves=moves if c == "arm" else None)
    try:
        first = {c: see(c) for c in cams}
        for name, row in evening.rows().items():
            if row["of"] == "colour":
                for c in row["each"]:
                    lo, hi = evening.span(row, camera=c) if name != "arm_soft" else (0, 2.0)       # pixels at 640: this picture is a fifth of that
                    evening.put({name: {**{k: 1.0 if row["way"] == "times" else 0.0 for k in row["each"]}, c: hi if abs(hi - 1) > abs(lo - 1) or row["way"] == "plus" else lo}})
                    same = {k: np.array_equal(see(k), first[k]) for k in cams}
                    assert same == {k: k != c for k in cams}, (name, c)
        evening.put({})
        assert all(np.array_equal(see(c), first[c]) for c in cams)          # no table of an evening is left behind
        evening.put({"arm_grain": {"arm": 1.0}, "arm_soft": {"arm": 2.0}})
        told = lambda: sensors.colour(None, cams["arm"], np.random.default_rng(3), {"arm_grain": 0.0, "arm_soft_px": 0.0}, seed=4, name="arm", t=4.0, moves=moves)
        assert np.array_equal(told(), first["arm"])                         # a copy tells its own day
    finally:
        sensors.linear = sensors_linear
