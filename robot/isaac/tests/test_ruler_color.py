"""The colour ruler against made-up pictures: what was put in must come out."""
import os
import sys
from math import erf

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from scan_sets import ruler_color as rc  # noqa: E402
from scan_sets.ruler import Figures  # noqa: E402

W, H = 480, 272


def slanted(blur, sharpen=0.0, angle=5.0, tall=H, wide=W):
    """Even fields of 60 and 160 with slanted borders, blurred as an exact Gaussian edge, sharpened by an unsharp mask."""
    y, x = np.mgrid[0:tall, 0:wide].astype(float)
    a = np.radians(angle)
    u = x * np.cos(a) + y * np.sin(a)
    img = np.full((tall, wide), 60.0)
    step = np.vectorize(lambda t: 0.5 * (1 + erf(t / (np.sqrt(2) * blur))))
    for i, at in enumerate(range(60, wide, 60)):
        img += (100 if i % 2 == 0 else -100) * step(u - at)
    if sharpen:
        img += sharpen * (img - cv2.GaussianBlur(img, (0, 0), 1.2))
    return img.astype(np.float32)


@pytest.mark.parametrize("blur", (0.7, 1.0, 1.6))
def test_edge_width_is_the_blur_put_in(blur):
    w = [e["width"] for e in rc.edges(slanted(blur))]
    assert len(w) > 5
    assert np.median(w) == pytest.approx(2.563 * blur, abs=0.2)


def test_sharpening_shows_as_going_over():
    a, b = [], []
    for s, out in ((0.0, a), (2.0, b)):
        f = Figures()
        rc.edge_figures(rc.edges(slanted(1.0, s)), f)
        out.append(f["edge goes over|all"]["v"] / 100)
    a, b = a[0], b[0]
    t = np.linspace(0, 4, 400)
    phi = lambda x: 0.5 * (1 + np.array([erf(v / np.sqrt(2)) for v in x]))
    put_in = (phi(t) + 2.0 * (phi(t) - phi(t / np.hypot(1, 1.2))) - 1).max()
    assert abs(a) < 0.01 and b == pytest.approx(put_in, abs=0.02)


def frames(sd, n=24, spread=0.0, seed=1):
    rng = np.random.default_rng(seed)
    base = np.tile(np.linspace(30, 210, W, dtype=np.float32), (H, 1))
    out = []
    for _ in range(n):
        z = rng.normal(0, 1, (H, W, 3)).astype(np.float32)
        if spread:
            z = cv2.GaussianBlur(z, (0, 0), spread)
            z /= z.std()
        out.append(np.clip(np.round(base[..., None] + sd * z), 0, 255))
    F = np.array(out, np.uint8)
    return F, np.round(F @ np.array([0.299, 0.587, 0.114])).astype(np.uint8)


def test_noise_put_in_comes_out_and_its_neighbours():
    f, g = Figures(), Figures()
    rc.Still(*frames(3.0)).noise(f)
    rc.Still(*frames(3.0, spread=0.8)).noise(g)
    assert f["noise, one colour|G"]["v"] == pytest.approx(3.0, abs=0.12)
    assert abs(f["noise hangs together|1 px across"]["v"]) < 0.03
    assert abs(f["noise hangs together|R and G"]["v"]) < 0.03
    assert g["noise hangs together|1 px across"]["v"] == pytest.approx(np.exp(-1 / (4 * 0.8 ** 2)), abs=0.06)


def test_jpeg_shows_at_the_block_borders():
    F, G = frames(4.0, 12)
    J = np.array([cv2.imdecode(cv2.imencode(".jpg", x, [cv2.IMWRITE_JPEG_QUALITY, 30])[1], 0) for x in G])
    v = []
    for g in (G, J):
        f = Figures()
        rc.Still(F, g).blocks(f)
        v.append(f["JPEG|steps at block borders, across"]["v"])
    assert v[0] == pytest.approx(1, abs=0.05) and v[1] > 1.3


def test_darkening_is_told_from_the_places_and_the_exposure():
    rng = np.random.default_rng(0)
    place, frame = np.repeat(np.arange(300), 40), np.tile(np.arange(40), 300)
    r = rng.uniform(0, 1, len(place))
    v = rng.uniform(0.1, 0.5, 300)[place] * rng.uniform(0.8, 1.2, 40)[frame] * (1 - 0.3 * r ** 2) * np.exp(rng.normal(0, 0.03, len(r)))
    a, b = rc.darkening(v, r, place, frame)
    assert a == pytest.approx(7.5, abs=1) and b == pytest.approx(24.3, abs=1.5)


def test_exposure_time_from_the_blur():
    v = np.random.default_rng(0).uniform(0, 400, 1500)
    w = np.sqrt(2.4 ** 2 + (2.563 * v * 0.012) ** 2 / 12)
    assert rc.exposure(v, w) == pytest.approx(0.012, rel=0.05)


def test_contrast_curve_is_flat_for_srgb_and_bends_for_another():
    base = np.tile(np.linspace(0.004, 0.55, W), (H, 1))
    for power in (None, 1 / 1.5):
        def enc(x):
            return np.interp(x, rc.LIN, np.arange(256)) if power is None else 255 * x ** power
        f = Figures()
        rc.curve(enc(base).astype(np.float32), np.ones((H, W), bool), [np.round(enc(base * k)) for k in (0.6, 1.4)], f)
        dark = f["contrast curve, slope over the middle's|brightness 15 to 40"]["v"]
        assert (dark == pytest.approx(1, abs=0.03)) == (power is None)


def test_exposure_that_settles_is_found():
    luma = np.r_[7, 238, 180, 130, 118, 122, np.full(60, 125.0)]
    assert rc.settled(luma, np.arange(66)) == 5
    assert rc.settled(np.full(50, 125.0), np.arange(50)) == 0


def test_a_moving_thing_is_left_out():
    F, G = frames(1.0, 20)
    for i in range(20):
        F[i, 100:180, 100 + 5 * i:180 + 5 * i] = 255
        G[i, 100:180, 100 + 5 * i:180 + 5 * i] = 255
    S = rc.Still(F, G)
    assert S.moved[140, 150] and not S.moved[250, 400]
    f = Figures()
    S.noise(f)
    assert f["noise, one colour|G"]["v"] < 1.2
