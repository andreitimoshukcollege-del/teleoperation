"""The made-up scenes' geometry: shapes, descriptions, rays, sensors and the truth's rules."""
import copy
import json
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
pytest.importorskip("cv2")
from scan_sets import scene, shapes  # noqa: E402
from scan_sets.rig import Camera, look_at  # noqa: E402

PILOT = os.path.join(os.path.dirname(scene.__file__), "scenes", "pilot-01.json")
SIZES = {"box": (80, 60, 40), "book": (210, 145, 28), "bracket": (90, 70, 60), "slab": (300, 200, 12), "can": (66, 66, 100),
         "bottle": (70, 70, 210), "bowl": (150, 150, 60), "mug": (115, 82, 90),
         "open_box": (160, 110, 70), "tray": (300, 200, 30), "ball": (70, 70, 70)}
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
    assert all(shapes.volume(p.V, p.F) > 0 for p in parts)
    assert np.allclose(np.ptp(V, axis=0) * 1e3, SIZES[name], atol=0.1)


@pytest.mark.parametrize("name, most", [("open_box", 0.30), ("tray", 0.30), ("ball", 0.53)])
def test_the_hollow_ones_are_hollow_and_the_ball_is_round(name, most):
    parts = shapes.MADE[name](SIZES[name], {"colour": [0.5, 0.4, 0.3]}, np.random.default_rng(1))
    V, F, _ = shapes.joined(parts)
    share = shapes.volume(V, F) / np.prod(np.array(SIZES[name]) * 1e-3)
    assert 0.1 < share < most
    if name == "ball":
        assert np.allclose(np.linalg.norm(V - [0, 0, 0.035], axis=1), 0.035, atol=1e-7) and share == pytest.approx(np.pi / 6, rel=2e-3)
    else:                                   # looking down into the middle one meets the floor, not a lid
        C = V[F].mean(1)
        up = (np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])[:, 2] > 0) & (np.abs(C[:, :2]) < 0.05).all(1)
        assert up.any() and C[up, 2].max() < 0.005


@pytest.mark.parametrize("kind", ["print", "label", "shapes", "wood", "laminate", "tiles", "speckle", "pages", "plain"])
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
    for f in (lambda: sensors.femto_depth(L, cam, 7, 3, r), lambda: sensors.arm_depth(L, cam, 7, sensors.frame_rng(7, "x", 3))):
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
