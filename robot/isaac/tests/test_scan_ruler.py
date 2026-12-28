"""The ruler against made-up depth whose every fault is known: it must give those numbers back."""
import json
import os
import sys

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
pytest.importorskip("open3d")
pytest.importorskip("scipy")
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

import scan_ruler  # noqa: E402
from scan_sets import ruler, ruler_femto  # noqa: E402
from scan_sets.rig import Camera  # noqa: E402

W, H, FRAMES, NOISE, SMOOTH = 320, 288, 60, 1.5, 0.8
WAVE, WAVE_LENGTH, GROWN, TOP_LOW, SIDE_FAR, FOOT, FOOT_REACH, BIAS = 0.8, 0.030, 1.5, 8.0, 5.0, 6.0, 0.010, 4.0
UP = np.array([0, 0, 1.0])


def box(lo, hi, turn=0.0, tip=0.0):
    V = np.array([[x, y, z] for x in (0, 1) for y in (0, 1) for z in (0, 1)]) * (np.array(hi) - lo) + lo
    F = np.array([[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1], [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]])
    c, s = np.cos(turn), np.sin(turn)
    a, b = np.cos(tip), np.sin(tip)
    m = V.mean(0) * [1, 1, 0]
    return (V - m) @ (np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ np.array([[1, 0, 0], [0, a, -b], [0, b, a]])).T + m, F


SHAPES = {"tall": box([-0.21, -0.03, 0], [-0.11, 0.05, 0.12], 0.3), "flat": box([0.06, -0.09, 0], [0.18, 0.03, 0.08], -0.4),
          "board": box([-0.05, 0.14, 0.02], [0.05, 0.15, 0.14], 0.2, 0.6)}


def camera():
    C, at = np.array([0, -0.52, 0.42]), np.array([0, 0.05, 0])
    z = (at - C) / np.linalg.norm(at - C)
    x = np.cross(z, UP)
    x /= np.linalg.norm(x)
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = np.stack([x, np.cross(z, x), z], 1), C
    return Camera("made_up", (W, H), np.array([[252.0, 0, 160.3], [0, 252.0, 143.6], [0, 0, 1]]), np.array([0.05, -0.03, 0, 0, 0, 0, 0, 0]), "base", T, (1.0, 0.0))


def readings(shapes, seed=5):
    """(frames, what was put in) of one camera over the table z = 0."""
    r = np.random.default_rng(seed)
    cam = camera()
    v = ruler.View(cam, np.full((2, H, W), 700, np.uint16))
    z, i, N = shapes.cast(v.C, v.dirs)
    table = i == 3
    lean = np.abs((v.dirs * np.where(i[..., None] >= 0, N, UP)).sum(-1))     # depth per millimetre along the normal
    P = v.C + v.dirs * z[..., None] / 1000
    e = np.zeros((H, W))                                              # along the normal, + = too far
    e[table] += (WAVE * np.sqrt(2) * np.sin(2 * np.pi * P[..., 0] / WAVE_LENGTH))[table]
    e[(i == 1) & (N[..., 2] > 0.9)] += TOP_LOW
    e[(i == 0) & (np.abs(N[..., 2]) < 0.1)] += SIDE_FAR
    foot = SHAPES["tall"][0][[0, 2, 6, 4], :2]
    d = np.min([np.linalg.norm(P[..., :2] - (a + np.clip(((P[..., :2] - a) @ (b - a)) / ((b - a) @ (b - a)), 0, 1)[..., None] * (b - a)), axis=-1)
                for a, b in zip(foot, np.roll(foot, -1, 0))], 0)
    e[table] += (FOOT * np.exp(-d / FOOT_REACH))[table]
    z = z + e / np.maximum(lean, 0.05)
    # the near side read too large
    fine = shapes.cast(v.C, v.crop_rays(0, 0, W, H, 4))[1]
    out = z.copy()
    for k in range(3):
        far = cv2.distanceTransform((fine != k).astype(np.uint8), cv2.DIST_L2, 5) / 4
        far = (far[1::4, 1::4] + far[2::4, 2::4]) / 2
        at, _ = ruler_femto.nearest(i == k)
        grow = (i != k) & (far - 0.125 < GROWN) & (z - z.ravel()[at] > 5)
        out[grow] = z.ravel()[at][grow]
    n = np.stack([cv2.GaussianBlur(r.normal(size=(H, W)), (0, 0), SMOOTH) for _ in range(FRAMES)])
    n *= NOISE / n.std()
    n[[7, 31]] *= 2.0                                                 # two disturbed frames
    F = out + n
    angle = np.degrees(np.arccos(np.clip(lean / np.linalg.norm(v.dirs, axis=-1), 0, 1)))
    F[(r.random(F.shape) < 0.3) & ((i >= 0) & (angle >= 55) & (angle < 65))[None]] = 0
    F[:, (i >= 0) & (angle >= 45) & (angle < 55) & (r.random((H, W)) < 0.10)] = 0
    for k in range(10, 20):                                          # something moves through
        F[k, 60:100, 20 * k - 150:20 * k - 110] = 350
    return np.round(F).astype(np.uint16), cam


@pytest.fixture(scope="module")
def made():
    s = [ruler.Shape(k, *x) for k, x in SHAPES.items()]
    s.append(ruler.Shape("table", *box([-0.6, -0.5, -0.02], [0.6, 0.6, 0]), solid=False))
    shapes = ruler.Shapes(s)
    frames, cam = readings(shapes)
    v = ruler.View(cam, frames)
    return shapes, v, ruler_femto.measure({"left": v}, shapes)["left"], frames


def value(f, name):
    assert f[name]["n"] >= 40, name
    return f[name]["v"]


def test_noise_and_what_moves_together(made):
    f = made[2]
    # whole millimetres add 0.29 mm
    assert value(f, "noise|0.5-0.7 m") == pytest.approx(np.hypot(NOISE, 0.29), rel=0.10)
    for k in (1, 2):
        want = np.exp(-k * k / (4 * SMOOTH ** 2)) * NOISE ** 2 / (NOISE ** 2 + 1 / 12)
        assert value(f, f"noise|moves together at {k} px") == pytest.approx(want, abs=0.05)
    assert f["disturbed frames %"]["v"] == pytest.approx(100 * 2 / FRAMES, abs=0.1)


def test_waves_on_the_table(made):
    f = made[2]
    assert value(f, "uneven|table, 100 mm patches") == pytest.approx(WAVE, rel=0.10)


def test_a_patch_is_measured_against_a_plane_of_its_own():
    x, y = np.meshgrid(np.arange(0, 0.4, 0.004), np.arange(0, 0.4, 0.004))
    P = np.stack([x.ravel(), y.ravel(), 0.02 * x.ravel()], 1)                # a degree off the normal it is told
    _, g, r, n = ruler_femto.patches(P, np.full(len(P), 1.6e-5), UP, 0.1)
    assert n >= 9 and np.abs(r).max() < 0.01


def test_missing(made):
    f = made[2]
    assert value(f, "missing|always, angle 45-55 deg %") == pytest.approx(10, abs=2)
    assert value(f, "missing|sometimes, angle 55-65 deg %") == pytest.approx(100, abs=2)
    assert value(f, "missing|always, angle 55-65 deg %") == pytest.approx(0, abs=2)
    assert value(f, "missing|always, angle 30-45 deg %") == pytest.approx(0, abs=2)


def test_the_outline_is_read_too_large(made):
    f = made[2]
    assert value(f, "outline|all grows by") == pytest.approx(GROWN, abs=0.2)
    assert value(f, "outline|all, far side begins") == pytest.approx(GROWN, abs=0.2)


def test_a_moved_outline_is_a_move_and_not_growth():
    a = np.linspace(-np.pi, np.pi, 40000, endpoint=False)
    g = np.stack([np.cos(a), np.sin(a)], -1)
    sd = np.random.default_rng(1).uniform(-6, 6, len(a))
    near = sd < 0.5 + g @ [1.0, -2.0]
    r = dict(sd=sd, g=g, near=near, far=~near)
    assert ruler_femto.grow(r) == pytest.approx((0.5, 0.5, 1.0, -2.0), abs=0.1)


def test_wrong_distances(made):
    f = made[2]
    assert value(f, "wrong height|flat above the table") == pytest.approx(-TOP_LOW, abs=0.3)
    assert value(f, "wrong height|tall above the table") == pytest.approx(0, abs=0.3)
    sides = [x["v"] for k, x in f.items() if k.startswith("wrong distance|tall, upright") and x["n"] > 60]
    assert sides and np.allclose(sides, SIDE_FAR, atol=0.3)


def test_the_corner_at_the_foot(made):
    f = made[2]
    near, off = value(f, "in the corner|table, 0-10 mm from a foot"), value(f, "in the corner|table, 40-80 mm from a foot")
    # the other box's foot is right, and stands for its part of the ring
    assert 1.0 < near < FOOT and abs(off) < 0.3


def test_only_the_thing_with_a_rounded_foot(made):
    shapes, v, *_ = made
    one = ruler.Shapes([shapes.all[0], shapes.all[3]])
    f = ruler.Figures()
    ruler_femto.beside(ruler_femto.Known(v, one), f)
    assert value(f, "in the corner|table, 0-10 mm from a foot") == pytest.approx(FOOT * np.exp(-0.6), abs=0.8)
    assert value(f, "in the corner|table, 10-20 mm from a foot") == pytest.approx(FOOT * np.exp(-1.5), abs=0.5)


def test_two_tables():
    shapes = ruler.Shapes([ruler.Shape("table", *box([-0.6, -0.5, -0.02], [0.6, 0.6, 0]), solid=False)])
    cam = camera()
    v = ruler.View(cam, np.zeros((2, H, W), np.uint16))
    z, _, _ = shapes.cast(v.C, v.dirs)
    F = np.repeat(np.round(z)[None].astype(np.uint16), 6, 0)
    off = Camera(**{**cam.__dict__, "T_parent_cam": cam.T_parent_cam + np.array([[0, 0, 0, 0]] * 2 + [[0, 0, 0, BIAS / 1000]] + [[0, 0, 0, 0]])})
    p = ruler_femto.pair({"left": ruler.View(cam, F), "right": ruler.View(off, F)})
    assert p["two tables|height, right minus left, as read"]["v"] == pytest.approx(BIAS, abs=0.1)
    assert p["two tables|tilt, as read"]["v"] < 0.05


def test_a_things_height_does_not_grow_with_the_bases_tilt():
    V, F = box([0, 0, 0], [0.2, 0.15, 0.03])
    c, s = np.cos(0.04), np.sin(0.04)
    t = ruler.Shape("book", V @ np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]), F)
    assert t.tall(UP) == pytest.approx(0.03, abs=1e-6)


def table_of(day, left, right, half=0.02):
    f = lambda x, n=5000: {"noise|0.5-0.7 m": dict(v=x, n=n, few=300, unit="mm"), "edge|x": dict(v=1.0, n=5, few=300, unit="px")}
    return {"recording": day + "T0", "size": [W, H], "figures": {"left": f(left), "right": f(right)},
            "halves": [{"left": f(left), "right": f(right)}, {"left": f(left + half), "right": f(right + half)}]}


def test_yardstick_and_compare():
    a, b = table_of("20261218", 1.0, 1.2), table_of("20261220", 1.3, 1.5)
    y = ruler.yardstick([a, b])
    e = y[f"{W}x{H}"]["noise|0.5-0.7 m"]
    assert (e["cameras"], e["days"], e["halves"], e["weak"]) == (0.2, 0.3, 0.02, False)
    assert "edge|x" not in y[f"{W}x{H}"]                                          # too few pixels
    assert ruler.yardstick([table_of("20261218", 1.0, 1.2, 0.5), b])[f"{W}x{H}"]["noise|0.5-0.7 m"]["weak"]
    said = lambda k: {r[1]: r[-1] for r in ruler.compare(a, b, y, {"noise": {"yardsticks": k}})}
    assert said(1.1) == {"noise|0.5-0.7 m": "pass", "edge|x": "too few"} and said(0.9)["noise|0.5-0.7 m"] == "MISS"


def test_the_command(made, tmp_path):
    shapes, _, _, frames = made
    cam = camera()
    d = {"K": [cam.K[0, 0], cam.K[1, 1], cam.K[0, 2], cam.K[1, 2]], "distortion": list(map(float, cam.dist)), "size": [W, H], "T_base_cam": cam.T_parent_cam.tolist()}
    for s in ("left", "right"):
        os.makedirs(tmp_path / "rec" / s / "depth")
        for i, x in enumerate(frames[:12]):
            cv2.imwrite(str(tmp_path / "rec" / s / "depth" / f"{i:06d}.png"), x)
    for s in shapes.all:
        os.makedirs(tmp_path / "truth" / ("objects" if s.solid else "static"), exist_ok=True)
        np.savez(tmp_path / "truth" / ("objects" if s.solid else "static") / f"{s.name}.npz", V=s.V, F=s.F)
    json.dump({"format": "teleop-scan-truth", "cameras": {s: {"depth": d} for s in ("left", "right")}}, open(tmp_path / "truth" / "truth.json", "w"))
    x = str(tmp_path / "x.json")
    assert scan_ruler.main(["measure", str(tmp_path / "rec"), "--truth", str(tmp_path / "truth"), "--no-halves", "--out", x]) == 0
    f = json.load(open(x))["figures"]
    assert f["left"]["outline|all grows by"]["v"] == pytest.approx(GROWN, abs=0.2) and f["pair"]
    lim = tmp_path / "l.json"
    lim.write_text(json.dumps({"noise": {"abs": 0.1}}))
    assert scan_ruler.main(["compare", x, x, "--limits", str(lim)]) == 0
    t = json.load(open(x))
    for k in t["figures"]["left"]:
        if k.startswith("noise|"):
            t["figures"]["left"][k]["v"] += 1
    y = str(tmp_path / "y.json")
    json.dump(t, open(y, "w"))
    assert scan_ruler.main(["compare", x, y, "--limits", str(lim)]) == 1
    lim.write_text(json.dumps({"no such figure": {"abs": 0.1}}))
    assert scan_ruler.main(["compare", x, y, "--limits", str(lim)]) == 1       # nothing was judged


def test_a_limit_is_the_largest_of_its_parts():
    f = lambda v, **kw: {"v": v, "n": 1000, "few": 300, "unit": "mm", **kw}
    t = lambda v, **kw: {"size": [W, H], "figures": {"left": {"edge|gap": f(v, **kw)}}}
    yard = {f"{W}x{H}": {"edge|gap": {"cameras": 0.5, "days": 0.3}}}
    limit = lambda a, l, y=yard, **kw: ruler.compare(t(a, **kw), t(a + 1), y, {"edge": l})[0][6:]
    assert limit(2.0, {"abs": 0.4, "rel": 0.25, "yardsticks": 1}) == (0.5, "MISS")
    assert limit(8.0, {"abs": 0.4, "rel": 0.25, "yardsticks": 1}) == (2.0, "pass")
    assert limit(-8.0, {"rel": 0.25}) == (2.0, "pass")
    assert limit(2.0, {"abs": 0.4, "yardsticks": 3}) == (1.5, "pass")
    assert limit(2.0, {"abs": 0.4, "yardsticks": 3}, y=None) == (0.4, "MISS")
    assert limit(2.0, {"abs": 0.4, "pm": True}, pm=0.7) == (pytest.approx(1.1), "pass")
    assert limit(2.0, {"abs": 0.4}, pm=0.7) == (0.4, "MISS")


def test_the_limits_name_figures_the_ruler_has():
    limits = json.load(open(os.path.join(os.path.dirname(ruler.__file__), "limits.json")))
    assert limits and all(set(l) <= {"abs", "rel", "yardsticks", "pm"} for l in limits.values())
