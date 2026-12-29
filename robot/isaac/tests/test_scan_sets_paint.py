"""A real table as an asset: pictures back to light, the sheen, the files. All shapes and colours here are made up."""
import json
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
cv2 = pytest.importorskip("cv2")
pytest.importorskip("scipy")
from scan_sets import colour, femto, light, paint, scene, sensors, shapes  # noqa: E402


@pytest.mark.parametrize("which", ["left", "right", "arm"])
def test_a_picture_goes_back_to_the_light_it_was_made_of(which):
    lin = np.full((180, 320, 3), 0.12, np.float32)
    lin[20:90, 20:150], lin[90:170, 170:300], lin[20:80, 190:300] = (0.30, 0.10, 0.06), (0.05, 0.12, 0.25), (0.03, 0.03, 0.03)
    noise = [np.random.default_rng(i) for i in range(3)]
    back, undo = paint.to_light(which, colour.picture(which, lin, noise, gain=(2.0, 1.0)))
    middles = [(130, 60), (55, 85), (130, 235), (50, 245)]
    a, b = (np.array([x[y - 8:y + 8, u - 8:u + 8].reshape(-1, 3).mean(0) for y, u in middles]) for x in (lin, back))
    assert np.allclose(b / b[0, 1] * a[0, 1], a, rtol=0.12, atol=0.004)
    assert undo(np.array([0, 0, 0])).max() < undo(np.array([90, 90, 90])).min()


def _look_at_a_table(eye, n=900):
    r = np.random.default_rng(3)
    P = np.c_[r.uniform(0.1, 0.6, n), r.uniform(-0.4, 0.4, n), np.zeros(n)]
    t = np.asarray(eye) - P
    return np.repeat([[0, 0, 1.0]], n, 0), t / np.linalg.norm(t, axis=1, keepdims=True)


def test_the_lights_in_a_table_are_found_again_with_each_pictures_own_exposure():
    lights = [[90.0, 35.0, light.WIDTH, 9.0], [225.0, 60.0, light.WIDTH, 6.0]]
    views = []
    for eye, k in (((-0.1, 0.2, 0.6), 2.0), ((0.6, -0.4, 0.4), 0.7), ((0.3, 0.0, 0.5), 1.3), ((0.1, -0.3, 0.4), 1.0)):
        N, t = _look_at_a_table(eye)
        y = (1 + light.sheen(N, t, lights)) / k
        y[:40] *= 3                                         # a mark that is not the table
        views.append((N, t, y, k))
    assert max(np.ptp(y[40:]) / np.median(y) for *_, y, _ in views) > 0.2
    found, k, off, _ = light.fit([v[:3] for v in views])
    assert off < 0.02 and np.allclose(np.array(k) / [v[3] for v in views], 1, atol=0.05)
    tied = light.fit([v[:3] for v in views], tied={1: (0, views[1][3] / views[0][3])})[1]
    assert np.isclose(tied[1] / tied[0], views[1][3] / views[0][3]) and np.isclose(tied[0], views[0][3], rtol=0.05)
    N, t = _look_at_a_table((0.5, 0.3, 0.5))                # a place it was not shown
    assert np.allclose(1 + light.sheen(N, t, found), 1 + light.sheen(N, t, lights), rtol=0.05)
    assert not light.sheen(N, t, []).any()                      # no lamp found: no sheen


def _layers(n=(0, 0, 1.0)):
    from scan_sets.rays import Layers

    a = np.zeros((4, 4), np.float32)
    return Layers(a + 1, a + 1, a.astype(np.int16), a.astype(np.int16), np.full((4, 4, 3), 90, np.uint8), a, np.zeros((4, 4, 2), np.float32),
                  np.tile(np.float32(n), (4, 4, 1)))


def test_a_light_without_a_sheen_is_as_it_was_and_one_with_it_needs_the_way_to_the_camera():
    L, up = _layers(), np.tile(np.float32([0, 0, 1]), (4, 4, 1))
    plain = sensors.linear(L, {"lamp_share": 0})
    with pytest.raises(ValueError, match="directions"):
        sensors.linear(L, {"lamp_share": 0, "sheen": [[0, 90, 15, 1.0]]})
    more = sensors.linear(L, {"lamp_share": 0, "sheen": [[0, 90, 15, 1.0]]}, toward=up) - plain
    assert np.allclose(more, 0.04, atol=1e-3)               # straight down into the lamp: Fresnel's 4 %


def _box_file(folder):
    p = shapes.slab((60, 40, 30), {"kind": "plain", "colour": [0.5, 0.5, 0.5]}, np.random.default_rng(0))
    V, F, _ = shapes.joined(p)
    T = np.eye(4)
    T[:3, 3] = 0.31, -0.07, -0.18
    paint.save(str(folder / "real" / "day"), "box", "object", T, [(V, F, np.zeros((len(F), 3, 2)), np.full((4, 4, 3), 77, np.uint8), 0.7)], far=9.5,
               rests_on="table", size_mm=[60, 40, 30], **{"class": "box"})
    return V, T


def test_a_painted_thing_stands_where_its_file_says_and_reads_as_far_as_it_was_measured(tmp_path, monkeypatch):
    V, T = _box_file(tmp_path)
    monkeypatch.setenv("SCAN_REAL", str(tmp_path / "real"))
    d = {"scene": "t", "set": "t", "seed": 1, "table": {}, "room": {}, "objects": [{"name": "box", "asset": "real/day/box"}]}
    b = scene.build(d)[-1]
    assert b.kind == "object" and np.allclose(b.points(), V + T[:3, 3]) and b.info["rests_on"] == "table"

    class World:
        bodies = [b]
    own = femto.things(World, 1)
    assert own["far"][0, 0].tolist() == [9.5, 9.5] and own["gain"][0, 0] == 1
    with pytest.raises(ValueError, match="from its file"):
        scene.load({**d, "objects": [{"name": "box", "asset": "real/day/box", "at": [0, 0]}]})
    with pytest.raises(ValueError, match="paint.py"):
        scene.build({**d, "objects": [{"name": "box", "asset": "real/day/none"}]})


def test_a_table_loses_the_slow_light_and_keeps_its_marks():
    x = np.linspace(0.6, 1.4, 400, dtype=np.float32)
    lit = np.repeat((0.1 * x)[None, :, None], 300, 0).repeat(3, 2)
    lit[150:158] *= 0.3
    seen = np.ones(lit.shape[:2], bool)
    seen[:, 380:] = False
    out = paint.even(lit, seen, np.ones_like(seen), 0.001)
    assert np.ptp(out[60, 60:320, 1]) < 0.012 < 0.4 * np.ptp(lit[60, 60:320, 1])
    assert np.allclose(out[153, 100:300] / out[60, 100:300], 0.3, atol=0.05)
    assert np.allclose(out[60, 395], np.median(lit[seen], 0))


def test_scraps_of_the_table_are_cut_from_the_scans_parts_and_the_rest_stays():
    V, F = paint.plate((0, 0), (0.4, 0.4), 0.1)
    P = np.vstack([V, V + [0, 0, 0.3]])
    keep = paint.cut(P, np.vstack([F, F + len(V)]), np.eye(4), (-1, -1), (0.7, 0.5), np.array([[0.05, 0.05, 0.3]]))
    assert not keep[:len(F)].any() and keep[len(F):].all()
    assert not paint.cut(P, F + len(V), np.eye(4), (-1, -1), (0.7, 0.5), P[len(V):]).any()


def test_a_line_keeps_its_shape_with_fewer_points():
    a = np.linspace(0, 3, 200)
    P = np.c_[0.1 * np.cos(a), 0.1 * np.sin(a), 0.02 * a]
    Q = paint.thin(P)
    s = np.linspace(0, 1, 60)[:, None]
    dense = np.vstack([p + s * (q - p) for p, q in zip(Q, Q[1:])])
    assert len(Q) < 40 and np.linalg.norm(P[:, None] - dense[None], axis=2).min(1).max() < 6e-4


def test_a_camera_does_not_see_its_own_housing():
    pytest.importorskip("open3d")
    T = np.eye(4)
    T[2, 3] = 1.0                           # a camera one metre behind the origin, looking along z
    quad = lambda z, s: np.array([[-s, -s, z], [s, -s, z], [s, s, z], [-s, s, z]], float)
    V = np.vstack([quad(-0.99, 0.05), quad(-0.95, 0.05), quad(0.0, 0.5), quad(-1.15, 0.05)])
    F = np.vstack([np.array([[0, 1, 2], [0, 2, 3]]) + 4 * i for i in range(4)])
    assert paint.clear(V, F, T).tolist() == [False] * 4 + [True] * 4        # both walls before the lens; not the table, not the back


def test_the_other_lens_beside_the_colour_camera_is_free_too():
    pytest.importorskip("open3d")
    V = np.array([[0.02, -0.01, 0.01], [0.05, -0.01, 0.01], [0.05, 0.02, 0.01], [0.02, 0.02, 0.01]])
    F = np.array([[0, 1, 2], [0, 2, 3]])
    assert paint.clear(V, F, np.eye(4), apart_m=0.0).all() and not paint.clear(V, F, np.eye(4)).any()


def test_a_correction_is_smooth_and_ends_where_no_view_looked():
    x = np.linspace(0, 0.6, 61)
    P = np.stack([x, 0 * x, 0 * x], -1)[None]
    light, mine = np.full((1, 61, 3), 0.2), np.ones((1, 61), bool)
    mine[0, 5] = False
    at = np.stack([np.linspace(0, 0.2, 21), np.zeros(21), np.zeros(21)], 1)
    ratio = np.repeat(np.where(np.arange(21) % 2, 0.1, 0.3)[:, None], 3, 1)
    new = paint.correct(light, P, mine, at, ratio)[0, :, 0] / 0.2
    assert new[5] == 1 and np.allclose(new[8:14], np.exp(0.2), rtol=0.02)   # the mean, not each point's own
    assert abs(new[-1] - 1) < 0.01


def test_sharper_paint_keeps_its_mean_and_its_broad_shapes():
    x = np.arange(400)
    wave = lambda px: np.repeat(np.exp(0.2 * np.sin(2 * np.pi * x / px))[None, :, None] * 0.2, 5, 0).repeat(3, 2)
    swing = lambda im: np.log(im[2, 50:350, 0]).std()
    assert swing(paint.crisp(wave(4), 0.5, 2)) > 1.4 * swing(wave(4))
    assert swing(paint.crisp(wave(80), 0.5, 2)) < 1.03 * swing(wave(80))


def test_light_that_falls_unevenly_is_told_from_the_sheen():
    lights, knots = [[90.0, 35.0, 15.0, 2.0]], (np.linspace(-0.5, 0.5, 4), np.linspace(-0.5, 0.5, 4))
    views = []
    for at, k in (((0.6, 0, 0.6), 1.0), ((-0.6, 0.2, 0.6), 1.0), ((0, -0.7, 0.5), 3.0), ((0.1, 0.1, 0.7), 0.5)):
        x, y = np.random.default_rng(1).uniform(-0.5, 0.5, (2, 1500))
        t = np.array(at) - np.stack([x, y, 0 * x], 1)
        t /= np.linalg.norm(t, axis=1, keepdims=True)
        N = np.tile([0, 0, 1.0], (len(x), 1))
        views.append((N, t, (1 + 0.8 * y + light.sheen(N, t, lights)) / k, light.hats(x, y, *knots)))
    _, k, off, fall = light.fit(views, tied={1: (0, 1.0)}, grid_shape=(4, 4))
    fall = fall.reshape(4, 4).mean(0)
    assert off < 0.02 and np.allclose(np.array(k) / k[0], [1, 1, 3, 0.5], rtol=0.05)
    assert np.allclose(fall / fall.mean(), 1 + 0.8 * knots[1], atol=0.06)


def test_faint_steps_of_the_table_are_damped_and_its_marks_stay():
    mid = np.float32([0.10, 0.11, 0.12])
    lit = np.tile(mid, (60, 200, 1))
    lit[:, 50:80] *= [1.10, 1.06, 0.98]                      # another camera's paint: a little lighter, and redder
    lit[:, 120:150] *= 1.8
    out = paint.calm(lit, mid, *paint.CALM["table"], 2) / mid
    assert np.allclose(out[30, 60:70], 1 + paint.FAINT * np.array([0.10, 0.06, -0.02]), atol=0.004)
    assert np.allclose(out[30, 125:145], 1.8, atol=0.01) and np.allclose(out[30, 20:40], 1, atol=1e-4)
    lit = np.repeat(lit, 5, 0)
    lit[:, 30] *= 0.95                                       # a scratch, one texel wide: stays, though it is faint
    by, on = np.zeros(lit.shape[:2], np.int16), np.ones(lit.shape[:2], bool)
    by[:, 50:80] = 1                                         # the other camera's paint: where the two meet nothing fine stays
    flat = paint.even(lit, on, on, 0.001, by)[150, :, 1] / mid[1]
    assert np.ptp(flat[35:100]) < 0.05 and flat[30] / flat[26] < 0.96


def test_a_thing_of_one_colour_keeps_its_broad_light_and_loses_its_specks():
    y, x = np.mgrid[:80, :120] * 0.001
    X, mine = np.stack([x, y, 0 * x], -1), np.ones((80, 120), bool)
    light = np.float32([0.3, 0.1, 0.35]) * (1 + 0.2 * np.sin(x / 0.06 * np.pi))[..., None]
    light[20:23, 20:23], light[50:, 100:] = (0.9, 0.5, 0.1), 0.01
    seen = mine.copy()
    seen[:, :5] = False
    out = paint.one_colour(light, X, mine, seen)
    hue = out / out.sum(-1, keepdims=True)
    assert np.ptp(hue.reshape(-1, 3), 0).max() < 1e-4
    grey = out[..., 1] / np.median(light[seen], 0)[1]
    assert abs(grey[21, 21] - grey[35, 21]) < 0.12 and grey[70, 115] == pytest.approx(0.7) and grey[40, 30] - grey[40, 85] > 0.25


def test_a_file_may_be_brighter_than_white_and_read_differently_to_each_camera(tmp_path, monkeypatch):
    V, F = paint.plate((0, 0), (0.2, 0.2))
    part = (V, F, np.zeros((len(F), 3, 2)), np.full((2, 2, 3), 200, np.uint8), None)
    paint.save(str(tmp_path / "day"), "wall", "object", np.eye(4), [(*part, 3.5), part], far=[4.0, -1.0])
    monkeypatch.setenv("SCAN_REAL", str(tmp_path))
    b = scene.real("real/day/wall", "wall")
    assert [p.material.bright for p in b.parts] == [3.5, 1.0]

    class World:
        bodies = [b]
    assert femto.things(World, 1)["far"][0, 0].tolist() == [4.0, -1.0]


def test_a_robots_faces_take_the_colour_of_the_pixels_that_show_them():
    pytest.importorskip("open3d")
    from scan_sets import rig

    quad = lambda x: np.array([[x, -0.1, 0], [x + 0.2, -0.1, 0], [x + 0.2, 0.1, 0], [x, 0.1, 0]], float)
    F = np.array([[0, 1, 2], [0, 2, 3]])
    V, F = np.vstack([quad(-0.2), quad(0.0), quad(5.0)]), np.vstack([F, F + 4, F + 8])        # the last one out of sight
    b = scene.Body("robot-hand", "robot", [shapes.Part(V, F, None, shapes.Material("hand-0", (0, 1.0, 0)))], None, "hand")
    T = np.diag([1.0, -1, -1, 1])
    T[2, 3] = 1.0                                           # a camera one metre above, looking down
    K, (w, h) = np.array([[500.0, 0, 159.5], [0, 500, 89.5], [0, 0, 1]]), (320, 180)
    lin = np.full((h, w, 3), 0.12, np.float32)
    lin[40:140, 60:160], lin[40:140, 160:260] = (0.24, 0.06, 0.03), 0.0005
    noise = [np.random.default_rng(i) for i in range(3)]
    raw = colour.picture("left", lin, noise, gain=(2.0, 1.0))
    img = raw.copy()
    img[38:142, 58:262] = 0
    light, _ = paint.to_light("left", raw)
    k = 0.12 / np.median(light[:30])
    view = dict(group="left", img=img, valid=np.ones((h, w), bool), K=K, T=np.linalg.inv(T), w=w, h=h)
    said = {}
    out = paint.robot([b], {"hand": np.eye(4)}, {"left": (raw, rig.Camera("left_color", (w, h), K, np.zeros(8), "base", T))},
                      [((view, "left", light, None, None, k), np.zeros((h, w)))], [], 1.0, said)["hand-0"]
    got = colour.unsrgb(out)
    assert np.allclose(got[:2], [0.24, 0.06, 0.03], rtol=0.2, atol=0.01) and said["faces_seen"] == pytest.approx(4 / 6, abs=1e-3)
    assert 0 < got[2:4].max() < 0.03 and got[2:4].min() >= min(said["darkest"]) * 0.9
    assert np.array_equal(out[4], out[5]) and not np.array_equal(out[4], [0, 255, 0])
    UV, picture = scene.palette(out)
    b.parts[0].UV, b.parts[0].material.texture = UV, picture
    from scan_sets.rays import _Mesh

    assert np.array_equal(np.round(_Mesh([b]).colour(np.arange(6), UV[:, 0].astype(np.float32), 0.01)).astype(np.uint8), out)


def test_a_robot_cut_otherwise_takes_the_nearest_faces_colours(tmp_path, monkeypatch):
    from types import SimpleNamespace as N

    from scan_sets import scene
    V = np.float32([[x, y, 0] for x in range(5) for y in (0, 1)])
    F = np.int32([[2 * i, 2 * i + 1, 2 * i + 2] for i in range(4)])
    own = N(V=V + [0, 0, 0.01], F=F[[3, 1]], material=N(name="link"))       # another cut: fewer faces, in another order
    lent = N(V=V, F=F, material=N(name="link"))
    monkeypatch.setattr(scene, "robot_bodies", lambda rig: [N(parts=[lent if rig == "lent" else own])])
    monkeypatch.setattr(scene, "_real_file", lambda asset, name: str(tmp_path / f"{name}.npz"))
    np.savez(tmp_path / "robot.npz", link=np.arange(12).reshape(4, 3))
    assert paint.lend("real/x/robot", "lent", "own")["link"].tolist() == [[9, 10, 11], [3, 4, 5]]
    np.savez(tmp_path / "robot.npz", link=np.zeros((3, 3)))
    with pytest.raises(ValueError):
        paint.lend("real/x/robot", "lent", "own")


def test_a_mark_only_one_camera_shows_is_not_painted():
    """A cup the list does not know stands on the table: each camera sees it elsewhere on the plane. A scratch lies on it."""
    own = np.random.default_rng(0).normal(0, 0.003, (200, 200)).astype(np.float32)
    left, right, arm = own.copy(), np.random.default_rng(1).normal(0, 0.003, own.shape).astype(np.float32), np.full(own.shape, np.nan, np.float32)
    own[50:54, 40:120] = left[50:54, 40:120] = right[51:55, 41:121] = -0.10       # the scratch, 2 mm off in the other camera
    own[120:150, 40:70] = left[120:150, 40:70] = right[120:150, 100:130] = 0.30   # the cup
    keep = paint.confirmed(own, [left, right, arm], 0.002)
    assert keep[51:53, 60:100].min() > 0.6
    assert keep[125:145, 45:65].max() < 0.1 and np.abs(own * keep)[160:].std() < 0.0005
    assert paint.confirmed(own, [left, right * 0, own], 0.002)[51:53, 60:100].min() > 0.6     # the arm's word counts as much
