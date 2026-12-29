"""The made-up scenes' geometry: shapes, descriptions, rays, sensors and the truth's rules."""
import copy
import json
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
pytest.importorskip("cv2")
import cv2  # noqa: E402
from scan_sets import colour, compose, rays, scene, sensors, shapes  # noqa: E402
from scan_sets.rig import Camera, look_at  # noqa: E402

PILOT = os.path.join(os.path.dirname(scene.__file__), "scenes", "pilot-01.json")
SIZES = {"box": (80, 60, 40), "book": (210, 145, 28), "bracket": (90, 70, 60), "slab": (300, 200, 12), "can": (66, 66, 100),
         "bottle": (70, 70, 210), "bowl": (150, 150, 60), "mug": (115, 82, 90),
         "open_box": (160, 110, 70), "tray": (300, 200, 30), "ball": (70, 70, 70), "disc": (24, 24, 2), "ring": (100, 100, 25),
         "cup": (80, 80, 95), "plate": (230, 230, 22), "vase": (110, 110, 200),
         "torch": (44, 44, 170), "screwdriver": (32, 32, 210), "mallet": (260, 110, 30), "pouch": (200, 95, 50),
         "letter_t": (50, 50, 10), "letter_l": (70, 45, 13), "letter_u": (60, 75, 14)}
SMALL = {"scene": "t", "set": "pilot", "seed": 7, "table": {"size_m": [1.2, 0.9, 0.03], "at": [0.3, 0.0], "look": {"kind": "wood", "colour": [0.6, 0.4, 0.3]}},
         "room": {}, "objects": [
             {"name": "a", "asset": "made/slab", "size_mm": [120, 80, 50], "at": [0.3, 0.0], "yaw_deg": 20, "look": {"colour": [0.8, 0.3, 0.2]}},
             {"name": "b", "asset": "made/slab", "size_mm": [60, 40, 30], "at": [0.3, 0.0], "on": "a", "look": {"colour": [0.2, 0.3, 0.8]}}]}


def _camera(size=(160, 120), f=150.0, dist=np.zeros(8), bias=(1.0, 0.0), eye=(0.75, -0.35, 0.35)):
    K = np.array([[f, 0, size[0] / 2 - 0.5], [0, f, size[1] / 2 - 0.5], [0, 0, 1.0]])
    return Camera("left_depth", size, K, np.asarray(dist, float), "base", look_at(np.array(eye), [0.3, 0.0, -0.17]), bias)


@pytest.mark.parametrize("name", sorted(shapes.MADE))
def test_a_recipe_is_closed_and_has_the_size_asked_for(name):
    parts = shapes.MADE[name](SIZES[name], {"colour": [0.5, 0.4, 0.3]}, np.random.default_rng(1))
    V, F, _ = shapes.joined(parts)
    assert shapes.is_closed(F)
    assert shapes.volume(V, F) > 0 and all(shapes.volume(p.V, p.F) > 0 for p in parts if p.material.name != "core")
    assert np.allclose(np.ptp(V, axis=0) * 1e3, SIZES[name], atol=0.1)


@pytest.mark.parametrize("name, most", [("open_box", 0.30), ("tray", 0.30), ("ball", 0.53), ("cup", 0.2), ("vase", 0.25)])
def test_the_hollow_ones_are_hollow_and_the_ball_is_round(name, most):
    parts = shapes.MADE[name](SIZES[name], {"colour": [0.5, 0.4, 0.3]}, np.random.default_rng(1))
    V, F, _ = shapes.joined(parts)
    share = shapes.volume(V, F) / np.prod(np.array(SIZES[name]) * 1e-3)
    assert 0.05 < share < most
    if name == "ball":
        assert np.allclose(np.linalg.norm(V - [0, 0, 0.035], axis=1), 0.035, atol=1e-7) and share == pytest.approx(np.pi / 6, rel=2e-3)
    else:                                   # looking down into the middle one meets the floor, not a lid
        pytest.importorskip("open3d")
        assert compose.cast(compose._scene(V, F), np.array([[0.001, 0.002, 1.0]]), [0, 0, -1]) > 0.995


@pytest.mark.parametrize("kind", ["print", "label", "shapes", "wood", "laminate", "tiles", "speckle", "pages", "checks", "stripes", "newsprint", "plain"])
def test_every_look_gives_a_picture(kind):
    im = shapes.picture(kind, (0.5, 0.45, 0.4), 90, 140, 2.0, np.random.default_rng(3))
    assert im.shape == (90, 140, 3) and im.dtype == np.uint8 and im.std() > 0.5


def test_a_description_is_checked():
    for at, bad in ((("objects", 0), {"colour": 1}), (("table",), {"tilt": 3}), ((), {"lights": {}})):
        d = copy.deepcopy(SMALL)
        x = d
        for k in at:
            x = x[k]
        x.update(bad)
        with pytest.raises(ValueError, match="unknown field"):
            scene.load(d)
    d = copy.deepcopy(SMALL)
    d["objects"][1]["on"] = "c"
    with pytest.raises(ValueError, match="nowhere"):
        scene.build(d)


def test_things_stand_on_each_other_and_the_seed_repeats_them():
    a, b = scene.build(SMALL), scene.build(SMALL)
    z = {x.name: x.points()[:, 2] for x in a}
    assert z["a"].min() == pytest.approx(-0.197, abs=1e-9) and z["b"].min() == pytest.approx(z["a"].max(), abs=1e-9)
    assert all(np.array_equal(p.V, q.V) and np.array_equal(p.material.texture, q.material.texture) for x, y in zip(a, b) for p, q in zip(x.parts, y.parts))


def test_the_pilot_is_a_scene():
    names = [b.name for b in scene.build(PILOT) if b.kind == "object"]
    assert len(names) == 6
    with open(PILOT, encoding="utf-8") as f:
        assert json.load(f)["scene"] == "pilot-01"


def test_depth_goes_back_onto_the_meshes():
    o3d = pytest.importorskip("open3d")
    from scan_sets import rays, sensors

    cam = _camera(dist=[0.1, -0.05, 1e-3, -5e-4, 0.01, 0, 0, 0], bias=(1.004, 0.003))
    bodies = scene.build(SMALL)
    L = rays.World(bodies).cast(cam, cam.T_parent_cam)
    mm = sensors.perfect_depth(L, cam)
    assert mm.dtype == np.uint16 and set(np.unique(L.body)) >= {0, 2, 3}
    z = (mm / 1000 * cam.bias[0] + cam.bias[1])[..., None]
    P = (cam.rays() * z)[mm > 0] @ cam.T_parent_cam[:3, :3].T + cam.T_parent_cam[:3, 3]
    s = o3d.t.geometry.RaycastingScene()
    for b in bodies:
        V, F, _ = shapes.joined(b.parts)
        s.add_triangles(o3d.core.Tensor((V @ b.T[:3, :3].T + b.T[:3, 3]).astype(np.float32)), o3d.core.Tensor(F.astype(np.uint32)))
    assert s.compute_distance(o3d.core.Tensor(P.astype(np.float32))).numpy().max() < 0.0006


def test_the_sensors_repeat_themselves_and_stay_near_the_truth():
    pytest.importorskip("open3d")
    from scan_sets import rays, sensors

    cam = _camera()
    L = rays.World(scene.build(SMALL)).cast(cam, cam.T_parent_cam, lamp=(0.9, 0.9, 1.6))
    r = cam.rays()
    exact = sensors.perfect_depth(L, cam).astype(float)
    for f in (lambda: sensors.femto_depth(L, cam, 7, 3, r), lambda: sensors.arm_depth(L, cam, cam.T_parent_cam, 7, 3)):
        a, b = f(), f()
        assert np.array_equal(a, b) and (a > 0).mean() > 0.5
        assert np.median(np.abs(a - exact)[a > 0]) < 8
    im = sensors.colour(L, cam, sensors.frame_rng(7, "x", 3))
    assert im.shape == (120, 160, 3) and im.dtype == np.uint8 and im.std() > 5


def test_seen_counts_what_a_camera_can_see():
    pytest.importorskip("open3d")
    from scan_sets import rays, truth

    cam, bodies = _camera(), scene.build(SMALL)
    a = next(b for b in bodies if b.name == "a")
    P, N, foot = truth.surface_points(a, 7, 4000)
    seen = truth.sees(rays.World(bodies), cam, [(cam.T_parent_cam, None)], P, N)
    assert not seen[foot].any() and not seen[((cam.T_parent_cam[:3, 3] - P) * N).sum(1) < 0].any()
    top = N[:, 2] > 0.9
    under = (np.abs((P - bodies[-1].T[:3, 3])[:, 0]) < 0.0295) & (np.abs((P - bodies[-1].T[:3, 3])[:, 1]) < 0.0195)
    assert not seen[top & under].any() and seen[top & ~under].mean() > 0.6
    assert truth.touching([b for b in bodies if b.kind == "object"], {b.name: truth.surface_points(b, 7, 20000)[0] for b in bodies[-2:]}) == {"a": ["b"], "b": ["a"]}


def _said(*objects):
    return compose.check(scene.build({**SMALL, "objects": list(objects)}, pictures=False))


def test_what_cannot_stand_like_this_is_named():
    pytest.importorskip("open3d")
    box = {"name": "a", "asset": "made/slab", "size_mm": [120, 80, 50], "at": [0.3, 0.0]}
    small = {"name": "b", "asset": "made/slab", "size_mm": [60, 40, 30], "at": [0.3, 0.0]}
    assert _said(box, {**small, "on": "a"}) == [] and _said(box, {**small, "at": [0.391, 0.0]}) == []
    sunk = _said(box, {**small, "at": [0.385, 0.0]})
    assert len(sunk) == 2 and all("sinks 5.0 mm" in s for s in sunk)
    assert _said(box, {**small, "on": "a", "raise_m": 0.004}) == ["b floats"]
    assert "would fall" in _said(box, {**small, "on": "a", "at": [0.375, 0.0]})[0]
    assert "would fall" in _said({**box, "turned_deg": [0, 20]})[0]
    round_ones = [{"name": "ball", "asset": "made/ball", "size_mm": [70, 70, 70], "at": [0.1, 0.1]},
                  {"name": "bottle", "asset": "made/bottle", "size_mm": [70, 70, 200], "at": [0.4, 0.1], "turned_deg": [0, 90], "yaw_deg": 20}]
    assert _said(*round_ones) == []


def test_things_are_put_against_and_into_each_other():
    pytest.importorskip("open3d")
    d = copy.deepcopy(SMALL)
    d["objects"] = [{"name": "tin", "asset": "made/can", "size_mm": [66, 66, 60], "at": [0.3, 0.0]},
                    {"name": "roll", "asset": "made/ring", "size_mm": [90, 90, 25], "at": [0.1, 0.0]},
                    {"name": "big", "asset": "made/bowl", "size_mm": [160, 160, 70], "at": [0.3, 0.3]},
                    {"name": "small", "asset": "made/bowl", "size_mm": [120, 120, 50], "at": [0.3, 0.3], "on": "big"},
                    {"name": "card", "asset": "made/box", "size_mm": [100, 3, 140], "at": [0.3, -0.2], "turned_deg": [-15, 0]}]
    assert compose.slide(d, "roll", 0) == pytest.approx([0.3 - 0.033 - 0.045, 0.0], abs=1e-4)
    assert compose.slide(d, "roll", 0, gap_mm=5)[0] == pytest.approx(0.3 - 0.083, abs=1e-4)
    assert -0.07 < compose.drop(d, "small") < -0.03
    assert any(s.startswith("card would fall") for s in compose.check(scene.build(d, pictures=False)))
    compose.slide(d, "card", 90)
    assert compose.check(scene.build(d, pictures=False)) == []
    d["objects"] = d["objects"][:1]
    with pytest.raises(ValueError, match="meets nothing"):
        compose.slide(d, "tin", 0)


def _edge(size, f):
    """A camera one metre over a white half of a grey table; the border runs slantwise through the picture."""
    K = np.array([[f, 0, size / 2 - 0.5], [0, f, size / 2 - 0.5], [0, 0, 1.0]])
    cam = Camera("left_color", (size, size), K, np.zeros(8), "base", np.diag([1.0, -1, -1, 1]))
    cam.T_parent_cam[2, 3] = 1.0
    quad = lambda x0, x1, z: np.array([[x0 - 0.3, -1, z], [x1 - 0.3, -1, z], [x1 + 0.3, 1, z], [x0 + 0.3, 1, z]], float)
    F = np.array([[0, 1, 2], [0, 2, 3]])
    bodies = [scene.Body(n, "static", [scene.Part(quad(*x), F, None, scene.Material(n, (c,) * 3))], np.eye(4)) for n, x, c in (("table", (-2, 2, 0.0), 0.3), ("sheet", (0, 2, 0.01), 0.9))]
    return cam, rays.World(bodies)


def test_an_edge_in_a_colour_picture_is_as_smooth_as_light_makes_it_and_the_rest_stays_as_it_was():
    pytest.importorskip("open3d")
    cam, world = _edge(40, 60.0)
    L = world.cast(cam, cam.T_parent_cam)
    before = {k: v.copy() for k, v in vars(L).items() if v is not None}
    light = {"lamp_share": 0}
    at, near, D = world.fine(cam, cam.T_parent_cam, L)
    smooth, stairs = (sensors.linear(L, light, fine=f)[..., 0] for f in ((at, near), None))
    big, fine_world = _edge(320, 480.0)                         # the same picture with 64 looks a pixel
    truth_ = sensors.linear(fine_world.cast(big, big.T_parent_cam), light)[..., 0].reshape(40, 8, 40, 8).mean((1, 3))
    assert 40 <= at.sum() < 160 and np.array_equal(smooth[~at], stairs[~at])
    assert np.abs(smooth - truth_).max() < 0.2 * np.ptp(truth_) < 0.45 * np.ptp(truth_) < np.abs(stairs - truth_).max()
    assert all(np.array_equal(v, getattr(L, k)) for k, v in before.items())       # depth, infrared and truth look at these


def test_what_stands_still_is_looked_at_once_and_a_bright_thing_sends_back_more_than_white():
    pytest.importorskip("open3d")
    cam, world = _edge(40, 60.0)
    L = world.cast(cam, cam.T_parent_cam)
    one, two = world.fine(cam, cam.T_parent_cam, L), world.fine(cam, cam.T_parent_cam, L)
    assert len(world._fine) == 1 and np.array_equal(one[1].rgb, two[1].rgb) and np.array_equal(one[1].z, two[1].z)
    assert L.bright is None
    world.bodies[1].parts[0].material.bright = 3.0
    more = rays.World(world.bodies).cast(cam, cam.T_parent_cam)
    a, b = (sensors.linear(x, {"lamp_share": 0})[20] for x in (L, more))
    assert np.allclose(b[-1], 3 * a[-1]) and np.array_equal(a[0], b[0]) and b.max() > 1.5
    assert more.ir[20, -1] > L.ir[20, -1] and np.array_equal(L.rgb, more.rgb)


def _uneven(im, px_mm):
    """sd in % of the light of what is 4 to 8 mm wide"""
    g = im.astype(np.float32).mean(-1)
    f = lambda mm: cv2.GaussianBlur(g, (0, 0), mm / 2.5 * px_mm)
    return 100 * float(((f(4) - f(8)) / f(40))[60:-60, 60:-60].std())


@pytest.mark.parametrize("kind", ["plain", "laminate"])
def test_a_plain_surface_is_no_more_uneven_than_two_real_cameras_both_see(kind):
    u = [_uneven(shapes.picture(kind, (0.6, 0.6, 0.58), 700, 900, 2.0, np.random.default_rng(i)), 2.0) for i in range(8)]
    assert max(u) < 0.3 and min(u) < 0.08 and np.median(u) < 0.2       # .35 and .27 before: 175 of 181 pictures of a plain table tied
    assert max(u) > 2 * min(u)                                      # no two alike: 18 December had nothing, the 20th something


def test_a_day_with_a_grainy_arm_camera_has_that_grain():
    v = np.full((360, 640, 3), 125, np.uint8)
    e = colour.grainy(v, np.random.default_rng(0), 1.0)[..., 1].astype(float) - 125
    assert abs(e.std() - 2.14) < 0.25 and abs(np.corrcoef(e[:, 2:].ravel(), e[:, :-2].ravel())[0, 1] - 0.5) < 0.1
