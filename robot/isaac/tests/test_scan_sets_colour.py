"""The colour cameras' model: what is planted in the light comes back out of the picture."""
import numpy as np
import pytest

pytest.importorskip("cv2")
from scan_sets import colour as C  # noqa: E402

SIZE = {"left": (360, 640), "right": (360, 640), "arm": (360, 640)}
GREY = np.float32([0.299, 0.587, 0.114])


def rngs(k, n=3):
    return [np.random.default_rng([9, k - b]) for b in range(min(n, k + 1))]


def patches(h, w, seed=1):
    a = np.random.default_rng(seed).uniform(0.03, 0.6, (h // 40, w // 40, 1)).repeat(3, 2)
    return a.repeat(40, 0).repeat(40, 1).astype(np.float32)


def at_dim(which, dim):
    """Patches in the light that this camera takes for so dim a room."""
    n, lin = C.numbers(which), patches(*SIZE[which])
    _, d = C.exposure(which, lin)
    for _ in range(4):
        lin = lin * np.float32(2 ** ((d - dim) * n["stops_to_dim"]))
        _, d = C.exposure(which, lin)
    assert d == pytest.approx(dim, abs=0.02)
    return lin


@pytest.mark.parametrize("which", SIZE)
def test_a_copy_may_tell_how_dim_its_evening_was(which):
    """The same light: with the evening told, the picture has that evening's grain, whatever its own gain would say."""
    lin = at_dim(which, -0.5)
    grain = {d: np.std(np.subtract(*(C.picture(which, lin, rngs(k)[:1], white=(1, 1), dim=d).astype(np.float32) @ GREY for k in (0, 50)))) for d in (None, 0, 1)}
    (gain, own), told = C.exposure(which, lin), C.exposure(which, lin, dim=1)
    assert told == (gain, 1) and own < 0         # as bright as this light makes the picture, not as that evening's room did
    n = C.numbers(which)["noise"]
    assert grain[1] / grain[0] == pytest.approx(n[1] / n[0], rel=0.25)
    assert grain[1] > grain[0] >= 0.98 * grain[None]


@pytest.mark.parametrize("which", SIZE)
@pytest.mark.parametrize("evening", [0, 1])
def test_the_exposure_reaches_the_cameras_aim_and_the_noise_grows_in_the_dim(which, evening):
    n, lin = C.numbers(which), at_dim(which, evening)
    a, b = (C.picture(which, lin, rngs(k)[:1]).astype(np.float32) @ GREY for k in (0, 50))
    assert a.mean() == pytest.approx(n["aim"][evening], rel=0.08)          # the rim is not the exposure's to see
    even = np.ones_like(a, bool)
    for s in range(-6, 7):
        even &= (np.arange(a.shape[1]) + s) % 40 != 0
        even &= ((np.arange(a.shape[0]) + s) % 40 != 0)[:, None]
    even &= (a > 30) & (a < 220)
    want = n["noise"][evening] * np.interp(a, *np.array(n["noise_level"], float).T)
    gain = 1 + n["noise_colour"][evening] * 0                              # colour noise is grey-free by its own making
    assert ((a - b)[even] / 2 ** 0.5 / want[even]).std() == pytest.approx(gain, rel=0.1)


@pytest.mark.parametrize("which", SIZE)
def test_the_curve_has_the_slopes_it_was_given(which):
    n = C.numbers(which)
    v, x = C.contrast(n["curve"], n["curve_middle"])
    assert np.interp(118.0, v, x) == pytest.approx(float(C.unsrgb(118.0)), rel=1e-3)
    for level, slope in n["curve"][1:-1]:
        a, b = (np.interp(level + s, v, x) for s in (-3, 3))
        got = np.log(C.unsrgb(level + 3) / C.unsrgb(level - 3)) / np.log(b / a)
        assert got == pytest.approx(slope * n["curve_middle"], rel=0.06)
    lut, top = C.table(which)
    assert np.all(np.diff(lut) >= 0) and lut[-1] == pytest.approx(255)
    assert float(C.srgb(C.unsrgb(77.0))) == pytest.approx(77)


def test_an_edge_that_moves_is_smeared_for_as_long_as_the_shutter_is_open():
    h, w = 120, 320
    K = np.array([[450.0, 0, w / 2], [0, 450.0, h / 2], [0, 0, 1]])
    y, x = np.mgrid[:h, :w]
    rays = np.stack([(x - w / 2) / 450, (y - h / 2) / 450, np.ones((h, w))], -1).astype(np.float32)
    lin = np.where(x < w / 2, 0.1, 0.5).astype(np.float32)[..., None].repeat(3, 2)
    T0, T1 = np.eye(4), np.eye(4)
    T0[0, 3], T1[0, 3] = -0.02, 0.02                                       # 40 mm across at 0.5 m: 36 px between the two poses
    z = np.full((h, w), 0.5, np.float32)
    row = C.smear(lin, z, rays, K, T0, T1, 0.25)[h // 2, :, 0]
    width = np.abs(np.diff(row)).sum() / np.abs(np.diff(row)).max()
    assert width == pytest.approx(9, rel=0.2)
    assert row[w // 2 - 20] == pytest.approx(0.1) and row[w // 2 + 20] == pytest.approx(0.5)
    assert C.smear(lin, z, rays, K, T0, T0, 0.25) is lin                   # nothing moves: nothing to do
    assert C.shutter("arm", 1.0) > C.shutter("arm", 0.0)


def test_the_arm_cameras_rim_is_dark_and_the_femtos_is_not():
    flat = np.full((360, 640, 3), 0.2, np.float32)
    mean = {w: C.picture(w, flat, rngs(0), gain=(1.0, 0.0)).astype(np.float32) @ GREY for w in SIZE}
    for w, p in mean.items():
        middle, corner = p[160:200, 280:360].mean(), np.mean([p[:20, :20].mean(), p[-20:, -20:].mean()])
        assert (corner < middle - 5) if w == "arm" else abs(corner - middle) < 1.5


def test_a_recording_begins_by_looking_for_its_exposure():
    lin = at_dim("left", 0)
    m = [float((C.picture("left", lin, rngs(k), 3, "still left_color", 0.2 * k) @ GREY).mean()) for k in range(40)]
    aim = C.numbers("left")["aim"][0]
    assert m[0] < 70 and max(m) > 200 and abs(m[-1] - aim) < 6
    assert 2 < 0.2 * next(k for k in range(40) if all(abs(x - m[-1]) < 6 for x in m[k:])) < 7


@pytest.mark.parametrize("which", SIZE)
def test_the_same_recording_gives_the_same_bytes_and_neighbours_share_noise(which):
    lin = at_dim(which, 1)
    p = [C.picture(which, lin, rngs(5), 3, "x", 9.0) for _ in range(2)]
    assert (p[0] == p[1]).all()
    q = [C.picture(which, lin, rngs(k), 3, "x", 9.0).astype(np.float32) @ GREY for k in (5, 6, 30, 31, 60, 61)]
    far = (q[0] - q[2]).std()
    assert not (q[0] == q[1]).all()
    if C.numbers(which)["noise_before"]:
        assert np.mean([(q[i] - q[i + 1]).std() for i in (0, 2, 4)]) < 0.95 * far


def test_every_number_says_where_it_comes_from():
    import json
    import os

    for f in C.FILES.values():
        with open(os.path.join(os.path.dirname(C.__file__), f), encoding="utf-8") as h:
            for k, v in json.load(h).items():
                assert k == "what" or v["from"], f"{f}: {k}"


def test_the_white_balance_is_drawn_for_a_recording_and_not_for_a_copy():
    lin = np.full((60, 80, 3), 0.2, np.float32)

    def red(seed, name="still left_color", **k):
        v = C.picture("left", lin, rngs(1), seed, name, **k).astype(float).mean((0, 1))
        return v[0] / v[1]
    drawn = [red(s) for s in range(12)]
    assert np.std(drawn) > 0.002 and red(3) == drawn[3] and red(3, "still other") != drawn[3]
    assert red(3, white=(1, 1)) == red(4, white=(1, 1))
