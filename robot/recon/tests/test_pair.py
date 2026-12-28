"""pair.measure on two drawn views of a printed scene, 80 degrees apart: a known pose error comes back, and a scene that
cannot say it is refused."""
import cv2
import numpy as np
import pytest

from teleop_recon import pair
from teleop_recon.calib.geom import pose_diff
from teleop_recon.geom import inv, look_at

K = np.array([[740.0, 0, 639.5], [0, 740.0, 359.5], [0, 0, 1]])
KD = np.array([[370.0, 0, 319.5], [0, 370.0, 179.5], [0, 0, 1]])
S = 1000.0                                                      # print pixels per metre
STEPS = [(-0.16, -9, 9, -9, 9), (-0.02, 0.15, 0.4, -0.12, 0.1), (-0.09, 0.42, 0.6, 0.02, 0.2), (0.04, 0.0, 0.12, -0.2, 0.0)]


@pytest.fixture(autouse=True)
def few_corners(monkeypatch):
    monkeypatch.setattr(pair, "MAX_CORNERS", 500)               # everything here is printed: enough, and quick


def view(T, steps, printed=9.0, slide={}, every=0):
    """What the camera at T_base_camera T sees of level tops (z, x0, x1, y0, y1), printed within `printed` of the middle; slide: {k: (dx, dy)}, the print of
    step k moved with it; every: the print repeats after so many mm."""
    g = np.random.default_rng(3)
    tex = sum(a * cv2.GaussianBlur(g.normal(size=(1600, 1600)).astype(np.float32), (0, 0), s) * s
              for s, a in ((1.5, 40), (4, 60), (12, 60)))
    if every:
        tex = np.tile(tex[:every, :every], (1600 // every + 1,) * 2)[:1600, :1600]

    def cast(K_, w, h):
        v, u = np.mgrid[0:h, 0:w].astype(float)
        r = np.stack([(u - K_[0, 2]) / K_[0, 0], (v - K_[1, 2]) / K_[1, 1], np.ones_like(u)], -1) @ T[:3, :3].T
        z, col = np.full((h, w), np.inf), np.full((h, w), 120.0)
        for k, (top, x0, x1, y0, y1) in enumerate(steps):
            s = (top - T[2, 3]) / np.where(np.abs(r[..., 2]) < 1e-6, 1e-6, r[..., 2])
            x, y = T[0, 3] + s * r[..., 0], T[1, 3] + s * r[..., 1]
            on = (s > 0) & (s < z) & (x > x0) & (x < x1) & (y > y0) & (y < y1)
            dx, dy = slide.get(k, (0, 0))
            t = cv2.remap(tex, ((x - dx + 0.5) * S).astype(np.float32), ((y - dy + 0.8 + 0.1 * k) * S).astype(np.float32), 1)
            t = np.where(np.hypot(x - 0.28, y) < printed, t, 0)
            z[on], col[on] = s[on], 120 + t[on]
        return np.where(z < 3, z, 0), col
    _, col = cast(K, 1280, 720)
    noise = np.random.default_rng(int(1e4 * abs(T[0, 3]))).normal(size=col.shape)
    return dict(img=np.clip(col + noise, 0, 255).astype(np.uint8), K=K, depth=cast(KD, 640, 360)[0].astype(np.float32),
                K_depth=KD, T_base_color=T, T_color_depth=np.eye(4))


def two(steps=STEPS, **kw):
    a, b = (inv(look_at(eye, (0.28, 0, -0.1))) for eye in ((-0.14, 0.3, 0.45), (0.55, -0.45, 0.45)))
    return view(a, steps, **kw), view(b, steps, **kw)


def off(cam, rot, mm):
    E = pair._move(np.r_[rot, mm].astype(float), np.array([0.28, 0, -0.1]))
    return {**cam, "T_base_color": E @ cam["T_base_color"]}


@pytest.fixture(scope="module")
def scene():
    return two()


def test_a_known_error_comes_back(scene):
    a, b = scene
    r = pair.measure(a, off(b, [2.0, -2.5, 2.0], [10, -15, 8]))
    assert r["accept"] and r["status"] == "corrected", r["why"]
    got = r["T_correction"] @ off(b, [2.0, -2.5, 2.0], [10, -15, 8])["T_base_color"]
    m, deg = pose_diff(got, b["T_base_color"])
    assert deg < 0.3 and m < 0.006
    # shared between the two, the relative pose is the same
    Ma, Mb = pair.split(r["T_correction"], 0.5, r["pivot"])
    assert np.allclose(inv(Ma) @ Mb, r["T_correction"])


def test_a_pair_that_agrees_is_left_alone(scene):
    r = pair.measure(*scene)
    assert not r["accept"] and r["status"] == "agree", r["why"]


def glare(cam, at, top):
    """cam with a lamp mirrored in the level top at height top, over the base point at (x, y): its print goes white in
    the core and pales around it, and the depth there is bent and has a hole."""
    T = cam["T_base_color"]
    out = dict(cam)
    for key, K_ in (("img", K), ("depth", KD)):
        q = K_ @ inv(T)[:3] @ np.r_[at, top, 1.0]
        z = cam["depth"]
        h, w = cam[key].shape
        r = np.hypot(np.arange(w) - q[0] / q[2], 1.6 * (np.arange(h)[:, None] - q[1] / q[2])) * q[2] / K_[0, 0]
        if key == "img":
            out[key] = np.clip(cam[key] + 260 * np.exp(-(r / 0.025) ** 2), 0, 255).astype(np.uint8)
        else:
            out[key] = np.where(r < 0.012, 0, z + 0.03 * np.exp(-(r / 0.03) ** 2) * (z > 0)).astype(np.float32)
    return out


def shiny(steps=STEPS[:2], **kw):
    """Two views of a printed cover on a plain table, a lamp mirrored at another place of it in each."""
    a, b = two(steps, **{"printed": 0.09, **kw})
    return glare(a, (0.25, 0.04), -0.02), glare(b, (0.31, -0.05), -0.02)


@pytest.fixture
def no_match(monkeypatch):
    """The pictures themselves match nowhere (2026-12-15), so the level tops have to do it."""
    monkeypatch.setattr(pair, "_by_depth", lambda *a: dict(why="1 matches in round 1", matches=1))


@pytest.mark.parametrize("steps", [STEPS[:2], [*STEPS[:2], (-0.09, 0.21, 0.24, -0.17, -0.14)]])
def test_one_shiny_cover_gives_turn_and_slide(steps, no_match):
    a, b = shiny(steps)
    wrong = off(b, [0.3, 0.3, 4.0], [12, -9, 1])
    r = pair.measure(a, wrong)
    assert r["status"] == "corrected" and "level tops" in r["why"], r["why"]
    m, deg = pose_diff(r["T_correction"] @ wrong["T_base_color"], b["T_base_color"])
    assert deg < 1.0 and m < 0.01


def test_a_shiny_cover_whose_print_repeats_is_refused(no_match):
    a, b = shiny(every=30)                                      # it fits as well 30 mm further on
    r = pair.measure(a, off(b, [0.3, 0.3, 4.0], [12, -9, 1]))
    assert r["status"] == "refused" and "no clear start" in r["why"], r["why"]


def deeper(cam, scale):
    return {**cam, "depth": cam["depth"] * np.float32(scale)}


def test_a_shift_only_the_depth_asks_for_is_not_corrected(scene):
    a, b = scene
    r = pair.measure(a, deeper(b, 1.02))                        # one camera's depth 2 % off, the poses right
    assert r["status"] == "uncertain" and not r["accept"] and "depth" in r["why"] and r["shift_mm"] > 10
    r = pair.measure(a, off(b, [0, 0, 0], [0, 15, 0]))          # a real one the pictures see
    assert r["status"] == "corrected", r["why"]


def test_a_correction_that_parts_the_depth_clouds_is_refused():
    """Print only in the middle, and the one thing there stands 11 mm elsewhere in one picture: the pictures turn a right
    pair by 3.7 degrees and pass every other gate."""
    a, b = two(printed=0.2)
    box = STEPS[1]
    moved = [STEPS[0], (box[0], box[1] + 0.01, box[2] + 0.01, box[3] + 0.005, box[4] + 0.005), *STEPS[2:]]
    c = view(b["T_base_color"], moved, printed=0.2, slide={1: (0.01, 0.005)})
    r = pair.measure(a, c)
    assert r["status"] == "refused" and "clouds" in r["why"] and r["rotation_deg"] > 3, r["why"]
    r = pair.measure(a, off(b, [2.0, -2.5, 2.0], [10, -15, 8]))  # a really wrong pair: the clouds come together
    assert r["accept"] and r["depth_gap_mm"][1] < r["depth_gap_mm"][0] - 5


def test_an_answer_no_larger_than_its_own_error_is_uncertain(scene, monkeypatch):
    a, b = scene
    solve = pair._solve

    def loose(rays, x, keep=None, rounds=12):                   # leaving a part out changes it by 1.2 degrees
        y, cov, w = solve(rays, x, keep, rounds)
        return (y if keep is None else y + np.array([1.2, 0, 0, 0, 0, 0])), cov, w
    monkeypatch.setattr(pair, "_solve", loose)
    assert pair.measure(a, off(b, [1.0, -1.0, 1.0], [0, 0, 0]))["status"] == "uncertain"
    assert pair.measure(a, b)["status"] == "agree"


def test_the_quick_look_finds_a_move(scene):
    a, b = scene
    r = pair.measure(a, off(b, [2.0, -2.0, 1.0], [0, 0, 0]), rounds=pair.CHECK_ROUNDS)
    assert r["rotation_deg"] == pytest.approx(3.0, abs=0.3)


def test_too_far_apart_is_refused(scene):
    a, b = scene
    for rot, mm in (([5.0, -4.0, 4.0], [0, 0, 0]), ([10.0, -9.0, 8.0], [40, 40, 30])):
        r = pair.measure(a, off(b, rot, mm))
        assert not r["accept"] and r["status"] == "refused", r["why"]


@pytest.mark.parametrize("printed", [9.0, 0.08])
def test_a_level_scene_is_measured_with_both_tables(printed):
    a, b = two(STEPS[:1], printed=printed)                      # nothing stands on it: the matches are all at one height
    wrong = off(b, [3.0, -2.5, 2.0], [10, -15, 8])
    r = pair.measure(a, wrong)
    assert r["status"] == "corrected" and "both tables" in r["why"], r["why"]
    m, deg = pose_diff(r["T_correction"] @ wrong["T_base_color"], b["T_base_color"])
    assert deg < 0.5 and m < 0.006


@pytest.mark.parametrize("kw, why", [(dict(printed=0.0), "matches"), (dict(printed=0.015), ""),
                                     (dict(steps=STEPS[:1], printed=0.015), ""), (dict(steps=STEPS[:1], every=30), "")])
def test_too_little_evidence_is_refused(kw, why):
    a, b = two(**kw)
    r = pair.measure(a, off(b, [1.5, -1.5, 1.5], [5, -5, 5]))
    assert not r["accept"] and r["status"] == "refused" and why in r["why"], r["why"]


def leaning(cam, deg):
    """cam with its depth turned by deg about the base's x through the table's middle, against its own picture."""
    T, piv = cam["T_base_color"], np.array([0.28, 0, -0.16])
    M = pair._move(np.r_[deg, np.zeros(5)], piv)
    h, w = cam["depth"].shape
    v, u = np.mgrid[0:h, 0:w]
    r = np.stack([(u - KD[0, 2]) / KD[0, 0], (v - KD[1, 2]) / KD[1, 1], np.ones((h, w))], -1) @ T[:3, :3].T
    top = np.array([0, 0, 1.0]) * (T[2, 3] + r[..., 2] * cam["depth"])[..., None] + [piv[0], piv[1], 0]
    n = M[:3, :3] @ [0, 0, 1.0]                                 # each pixel's level plane, turned
    s = ((top - piv) @ M[:3, :3].T + piv - T[:3, 3]) @ n / (r @ n)
    return {**cam, "depth": np.where(cam["depth"] > 0, s, 0).astype(np.float32)}


def test_a_leaning_depth_does_not_outvote_a_firm_answer(scene, monkeypatch):
    a, b = scene
    wrong = off(leaning(b, 2.0), [-2, 0, 0], [0, 0, 0])         # the clouds lie together now, and part when the pictures agree
    r = pair.measure(a, wrong)
    assert r["status"] == "corrected" and r["depth_gap_mm"][1] > r["depth_gap_mm"][0] + 5, r["why"]
    assert pose_diff(r["T_correction"] @ wrong["T_base_color"], b["T_base_color"])[1] < 0.3
    monkeypatch.setattr(pair, "MAX_CORNERS", 40)
    r = pair.measure(a, wrong)                                  # too few to overrule the depth
    assert r["status"] == "refused" and "clouds" in r["why"], r["why"]


def test_one_table_is_laid_on_the_other():
    T = inv(look_at((-0.14, 0.3, 0.45), (0.28, 0, -0.1)))
    M = pair._move(np.array([2.0, -2.5, 0, 0, 0, 12]), np.array([0.28, 0, -0.16]))
    n, d = np.array([0, 0, 1.0]), -0.16
    nb = M[:3, :3] @ n
    db = nb @ (M[:3, :3] @ [0.28, 0, d] + M[:3, 3])
    C = pair._onto((n, d), (nb, db), T)
    assert np.allclose(C[:3, :3] @ nb, n) and db + C[:3, 3] @ n == pytest.approx(d)
    assert pair._onto((n, d), (n, d + 0.005), T) is None


def loosened(monkeypatch, deg, when):
    """Leaving a part of the matches out changes the answer by deg, where when(rays)."""
    solve = pair._solve

    def loose(rays, x, keep=None, rounds=12):
        y, cov, w = solve(rays, x, keep, rounds)
        return (y if keep is None or not when(rays) else y + np.array([deg, 0, 0, 0, 0, 0])), cov, w
    monkeypatch.setattr(pair, "_solve", loose)


def test_ten_to_nineteen_matches_do_with_both_tables_if_every_part_agrees(monkeypatch):
    monkeypatch.setattr(pair, "MAX_CORNERS", 8)
    a, b = two(STEPS[:1], printed=0.1)
    wrong = off(b, [0.3, 0.3, 3.0], [12, -9, 0])
    r = pair.measure(a, wrong)
    assert r["status"] == "corrected" and 10 <= r["inliers"] < 20 and "both tables" in r["why"], r["why"]
    m, deg = pose_diff(r["T_correction"] @ wrong["T_base_color"], b["T_base_color"])
    assert deg < 0.5 and m < 0.006
    loosened(monkeypatch, 1.7, lambda rays: True)               # more than half of the 3 degrees, under MAX_LEAVE_DEG
    r = pair.measure(a, wrong)
    assert r["status"] == "refused" and "that a part of them changes" in r["why"], r["why"]


def test_where_a_part_decides_alone_the_tables_are_asked(scene, monkeypatch):
    a, b = scene
    loosened(monkeypatch, 2.5, lambda rays: rays.tables is None)
    r = pair.measure(a, off(b, [2.0, -2.5, 2.0], [10, -15, 8]))
    assert r["status"] == "corrected" and "both tables" in r["why"] and "decides alone" in r["why"], r["why"]


@pytest.mark.parametrize("move", [[0, 3, 0, 0, 0, 0], [0, 0, 0, 0, 0, 14]])
def test_a_large_board_that_tilts_or_lifts_does_not_outvote_the_depth(move):
    """All the print is on the board, over 100 places: a firm answer, but the depths meet at the matches and part elsewhere."""
    board = [(-0.12, 0.1, 0.46, -0.15, 0.15), (-0.05, 0.22, 0.34, -0.05, 0.05)]
    a, b = two(STEPS[:1], printed=0.0)

    def on(cam, x):                                             # the board moved by x: seen by the camera moved the other way
        v = view(inv(pair._move(np.array(x, float), np.array([0.28, 0, -0.12]))) @ cam["T_base_color"], board)
        z = v["depth"] > 0
        big = cv2.resize(z.astype(np.uint8), cam["img"].shape[::-1], interpolation=cv2.INTER_NEAREST) > 0
        return {**cam, "img": np.where(big, v["img"], cam["img"]), "depth": np.where(z, v["depth"], cam["depth"])}
    r = pair.measure(on(a, np.zeros(6)), on(b, move))
    assert r["inliers"] >= 100 and r["cells"] >= 40 and r["leave_out_deg"] < 1
    assert r["status"] == "refused" and "clouds" in r["why"], r["why"]
