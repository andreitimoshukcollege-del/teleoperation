"""The arm camera's half of the ruler against made-up depth whose every fault is known: it must give those numbers back."""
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
sys.path.insert(0, HERE)

from scan_sets import ruler, ruler_arm  # noqa: E402
from scan_sets.rig import look_at  # noqa: E402
from test_scan_ruler import box  # noqa: E402

W, H, F_PX = 512, 384, 307.0
CW, CH, CF = 1280, 720, 716.0
NOISE, WAVE, COARSE = 1.2, 0.5, 0.008          # mm sd in time; mm rms, fixed to the pixels; 1/m: the values' step
GROWN = {"left": 1.0, "right": 3.0, "upper": 2.0, "lower": 2.0}
TOO_FAR, LOST = 3.0, 0.08
AT = np.array([-0.0125, 0.001, 0.002])         # of the depth camera, seen by the colour camera
THINGS = [box([-0.02, 0.05, 0], [0.09, 0.12, 0.05], 0.05), box([-0.14, -0.13, 0], [-0.05, -0.02, 0.09], 0.0)]
BOARD = (-0.02, -0.17)
EYES = [([0.02, -0.12, 0.38], [0.0, 0.0, 0.0]), ([-0.03, -0.05, 0.42], [0.0, 0.01, 0.0]), ([0.06, -0.06, 0.40], [0.0, 0.0, 0.0]),
        ([0.0, -0.13, 0.44], [0.02, -0.02, 0.0])]


def draw_board():
    d = json.load(open(ruler_arm.board_file()))
    b = cv2.aruco.CharucoBoard((d["squares_x"], d["squares_y"]), d["square_m"], d["marker_m"], cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, d["dictionary"])))
    n = 1.4
    return cv2.blur(b.generateImage((int(d["squares_x"] * 28 / n * 5), int(d["squares_y"] * 28 / n * 5)), marginSize=0), (3, 3)), 0.028 * d["squares_x"], 0.028 * d["squares_y"]


def cast(shapes, T, w, h, f, over=1):
    u, v = np.meshgrid((np.arange(w * over) + 0.5) / over - 0.5, (np.arange(h * over) + 0.5) / over - 0.5)
    d = np.stack([(u - w / 2) / f, (v - h / 2) / f, np.ones_like(u)], -1) @ T[:3, :3].T
    z, i, _ = shapes.cast(T[:3, 3], d)
    return z, i, T[:3, 3] + d * (z / 1000)[..., None]


@pytest.fixture(scope="module")
def made(tmp_path_factory):
    folder = tmp_path_factory.mktemp("made") / "20260101T000000Z-made" / "front"
    for s in ("depth", "color"):
        os.makedirs(folder / s)
    r = np.random.default_rng(3)
    shapes = ruler.Shapes([ruler.Shape(str(i), *x) for i, x in enumerate(THINGS)] + [ruler.Shape("table", *box([-0.9, -0.9, -0.02], [0.9, 0.9, 0]), solid=False)])
    paint, bw, bh = draw_board()
    wave = cv2.GaussianBlur(r.normal(size=(H, W)), (0, 0), 6)
    wave *= WAVE / wave.std()
    lost = r.random((H // 4, W // 4)).repeat(4, 0).repeat(4, 1)
    rows, k, holes = {"depth": [], "color": []}, 0, []

    def shot(eye, at, m, colour):
        nonlocal k
        Tc = look_at(np.array(eye), np.array(at))
        Td = Tc.copy()
        Td[:3, 3] += Tc[:3, :3] @ AT
        z, i, _ = cast(shapes, Td, W, H, F_PX)
        # the projector stands to the right: a point is dark where the way to it is blocked
        P = Td[:3, 3] + np.stack([(np.arange(W) - W / 2)[None].repeat(H, 0) / F_PX, (np.arange(H) - H / 2)[:, None].repeat(W, 1) / F_PX, np.ones((H, W))], -1) @ Td[:3, :3].T * (z / 1000)[..., None]
        L = Td[:3, 3] + Td[:3, 0] * ruler_arm.BASE_M
        hit = shapes.cast(L, P - L)[0]
        dark = hit < 995
        out = z + TOO_FAR
        for s, by in GROWN.items():
            for px in range(1, int(by) + 1):
                move = {"left": (-px, 0), "right": (px, 0), "upper": (0, -px), "lower": (0, px)}[s]
                q = np.roll(z, move[::-1], (0, 1))
                on = (q < z - 15) & (i == 2)
                out[on], dark[on] = q[on] + TOO_FAR, False
        shade = np.where((lost < LOST) & (i == 2), True, dark)
        if colour:
            zc, ic, Pc = cast(shapes, Tc, CW, CH, CF)
            grey = np.choose(np.maximum(ic, 0), [215, 235, 90]).astype(np.float32)
            x, y = Pc[..., 0] - BOARD[0], Pc[..., 1] - BOARD[1]
            on = (ic == 2) & (x > 0) & (x < bw) & (y > 0) & (y < bh)
            grey[on] = 40 + 0.75 * cv2.remap(paint.astype(np.float32), ((1 - x / bw) * paint.shape[1] - 0.5).astype(np.float32), (y / bh * paint.shape[0] - 0.5).astype(np.float32), cv2.INTER_LINEAR)[on]
            cv2.imwrite(str(folder / "color" / f"{k}.jpg"), cv2.GaussianBlur(grey, (0, 0), 0.7), [cv2.IMWRITE_JPEG_QUALITY, 95])
            rows["color"].append((k, f"color/{k}.jpg"))
        for _ in range(m):
            q = out + wave + NOISE * cv2.blur(r.normal(size=(H, W)), (3, 3)) * 3
            q = 1000 / (np.rint(1000 / q / COARSE) * COARSE)
            q[shade] = 0
            cv2.imwrite(str(folder / "depth" / f"{k}.png"), np.rint(q).astype(np.uint16), [cv2.IMWRITE_PNG_COMPRESSION, 1])
            rows["depth"].append((k, f"depth/{k}.png"))
            k += 1

    for n, (eye, at) in enumerate(EYES):
        shot(eye, at, 10, True)
        if n + 1 < len(EYES):
            for t in (0.25, 0.5, 0.75):
                shot(*(np.array(a) * (1 - t) + np.array(b) * t for a, b in zip((eye, at), EYES[n + 1])), 1, False)
    for s, x in rows.items():
        with open(folder / f"index_{s}.csv", "w") as f:
            f.write("system_ts_us,file\n" + "".join(f"{200000 * a},{b}\n" for a, b in x))
    T = np.eye(4)
    T[:3, 3] = AT
    calib = {"format": "teleop-recon-calib", "cameras": {"wrist": {"T_color_depth": T.tolist(), "streams": {
        "depth": {"width": W, "height": H, "K": [F_PX, F_PX, W / 2, H / 2], "distortion": {"coeffs": [0] * 8}, "depth_bias": {"s": 1.0, "a_m": 0.0}},
        "color": {"width": CW, "height": CH, "K": [CF, CF, CW / 2, CH / 2], "distortion": {"coeffs": [0] * 8}}}}}}
    out, views = ruler_arm.measure(str(folder), calib, singles=2)
    return out, views


def value(made, name, few=100):
    f = made[0]["figures"]["arm"][name]
    assert f["n"] >= few, name
    return f["v"]


def test_it_finds_the_places_where_the_arm_stands(made):
    assert value(made, "frames|places where it stands", 1) == len(EYES)


def test_noise_and_steps_of_the_values(made):
    assert value(made, "noise|0.4-0.5 m") == pytest.approx(np.sqrt(NOISE ** 2 + (1000 * COARSE * 0.45 ** 2) ** 2 / 12), rel=0.12)
    assert value(made, "step of the values|0.4-0.5 m") == pytest.approx(1000 * COARSE * 0.44 ** 2, rel=0.15)


def test_waves_are_told_to_belong_to_the_pixels(made):
    assert value(made, "uneven|table, 100 mm patches") == pytest.approx(WAVE, rel=0.25)
    assert value(made, "uneven|same from another place, in the same pixels") > 0.6
    assert abs(value(made, "uneven|same from another place, at the same point of the surface")) < 0.15


def test_missing_away_from_edges(made):
    assert value(made, "missing|away from edges, to 2.5 m %") == pytest.approx(100 * LOST, abs=1.5)


def test_the_shadow_falls_on_the_side_away_from_the_projector(made):
    assert value(made, "shadow|hole per px foreseen, left sides") == pytest.approx(1, abs=0.12)
    assert abs(value(made, "shadow|hole per px foreseen, right sides")) < 0.12
    assert value(made, "edge|of it missing at right sides, 40-100 mm") < 1


def test_outlines_against_the_colour_picture(made):
    for s, by in GROWN.items():
        assert value(made, f"outline|{s} sides grow by") == pytest.approx(by, abs=0.6), s
    assert value(made, "outline|moved to the right") == pytest.approx(1.0, abs=0.4)
    assert value(made, "outline|grows by, upper and lower sides") == pytest.approx(2.0, abs=0.4)


def test_distance_against_the_printed_board(made):
    assert value(made, "printed board|depth too far, as read") == pytest.approx(TOO_FAR, abs=0.5)
    assert abs(value(made, "printed board|within a picture, 0.4-0.5 m")) < 0.4


def test_halves_and_yardstick(made):
    t = made[0]
    a, b = (h["arm"]["noise|0.4-0.5 m"]["v"] for h in t["halves"])
    assert a == pytest.approx(b, rel=0.1)
    other = json.loads(json.dumps(t))
    other["figures"]["arm"]["noise|0.4-0.5 m"]["v"] += 0.5
    y = ruler.yardstick([t, other])[f"{W}x{H}"]["noise|0.4-0.5 m"]
    assert y["evening"] == pytest.approx(0.5) and "days" not in y
    other["recording"] = "20260103T000000Z-made"
    assert ruler.yardstick([t, other])[f"{W}x{H}"]["noise|0.4-0.5 m"]["days"] == pytest.approx(0.5)
    rows = ruler.compare(t, other)
    assert {r[0] for r in rows} == {"arm"}
