"""The Femto's model (scan_sets/femto.py): the same twice, the right distance on a plane, and what goes wrong at an edge."""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
pytest.importorskip("cv2")

from scan_sets import femto, rig, sensors  # noqa: E402
from scan_sets.rays import Layers  # noqa: E402

MODES = ("nfov_unbinned", "wfov_binned")


def look(mode, near=0.9, far=1.0, ir=(0.6, 0.6)):
    """A camera before two walls square to it: the left half near, the right half far."""
    c = rig.load_rig(femto_mode=mode)["left_depth"]
    r = c.rays()
    w, h = c.size
    left = np.arange(w)[None].repeat(h, 0) < w // 2
    z = np.where(left, near, far).astype(np.float32)
    cos = 1 / np.sqrt(1 + (np.nan_to_num(r) ** 2)[..., :2].sum(-1)).astype(np.float32)
    b = np.where(left, 0, 1).astype(np.int16)
    L = Layers(z, cos, b, 0 * b, None, np.where(left, *ir).astype(np.float32), None, None)
    return c, L, r


@pytest.fixture(params=MODES)
def mode(request):
    return request.param


def middle(a, x0, x1, h=40):
    m = a.shape[0] // 2
    return a[m - h:m + h, a.shape[1] // 2 + x0:a.shape[1] // 2 + x1]


def test_same_seed_same_picture_and_told_bias(mode):
    c, L, r = look(mode, 1.0, 1.0)
    a, b, other = (sensors.femto_depth(L, c, s, k, r) for s, k in ((3, 5), (3, 5), (3, 6)))
    assert a.dtype == np.uint16 and (a == b).all() and (a != other).any()
    s, off = c.bias
    m = middle(a, -60, 60).astype(float)
    assert (m > 0).mean() > 0.99 and abs(np.median(m) * s / 1000 + off - 1.0) < 0.008


def test_what_stands_still_stays(mode):
    c, L, r = look(mode, 1.0, 1.0)
    st = femto.still(L, c, 1, r)
    F = np.stack([femto.frame(st, c, 1, k) for k in range(40)])
    mean = middle(F.sum(0) / np.maximum((F > 0).sum(0), 1), -60, 60)
    assert np.abs(mean - middle(st[0], -60, 60)).max() < 1.5
    bend = [middle(femto.still(L, c, s, r)[0] - 1000, -150, 150) for s in (1, 2)]
    assert all(0.1 < b.std() < 6 for b in bend) and abs(np.corrcoef(bend[0].ravel(), bend[1].ravel())[0, 1]) < 0.9


def test_an_edge_is_read_as_neither_and_a_big_one_is_lost(mode):
    c, L, r = look(mode, 0.9, 1.0)
    z = middle(femto.still(L, c, 1, r)[0], -20, 20)
    between = ((z > 915) & (z < 985)).sum(1)
    assert 1 <= np.median(between) <= 9
    c, L, r = look(mode, 0.9, 1.3)
    assert (middle(femto.still(L, c, 1, r)[0], -20, 20) == 0).sum(1).mean() >= 1


def test_a_low_step_loses_its_far_pixel_and_a_slope_does_not():
    z = np.tile(np.r_[np.full(20, 1000.0), np.full(20, 1015.0)], (9, 1))
    out = femto.torn(z, [8.0, 30.0])
    assert out[:, 20].all() and out.sum() == 9
    assert femto.torn(z.T, [8.0, 30.0]).sum() == 9
    assert not femto.torn(np.tile(1000 + 12.0 * np.arange(40), (9, 1)), [8.0, 30.0]).any()
    assert not femto.torn(z, [16.0, 30.0]).any() and not femto.torn(z, [8.0, 14.0]).any()


def test_stray_light_pulls_what_is_dark_and_far_towards_the_near(monkeypatch):
    c, L, r = look("nfov_unbinned", 0.6, 0.75, (1.0, 0.1))
    n, z, p = femto.numbers(c.size), {}, {}
    for stray in ([], [[64, 1.0]]):
        monkeypatch.setattr(femto, "numbers", lambda size, stray=stray: {**n, "stray": stray})
        z[len(stray)], _, p[len(stray)] = femto.still(L, c, 1, r)[:3]
    assert (p[0] == p[1]).all()                                                     # it shifts, it loses and adds no reading
    far = [middle(z[0] - z[1], a, a + 20) for a in (20, 200)]                       # mm it reads nearer
    assert 0.5 < np.median(far[0]) < 40 and abs(np.median(far[1])) < 0.3 * np.median(far[0])
    assert abs(np.median(middle(z[0] - z[1], -60, -20))) < 0.5                      # the bright near side hardly


def test_the_brighter_side_spreads(mode):
    first = []
    for ir in ((1.0, 0.1), (0.1, 1.0)):
        c, L, r = look(mode, 0.9, 1.0, ir)
        z = middle(femto.still(L, c, 1, r)[0], -20, 20)
        first.append(np.median(((z > 0) & (z < 950)).sum(1)))
    assert first[0] > first[1]


def test_dark_is_noisy_or_missing(mode):
    sd, miss = [], []
    for ir in (1.0, 0.1, 0.004):
        c, L, r = look(mode, 1.0, 1.0, (ir, ir))
        st = femto.still(L, c, 1, r)
        sd.append(np.median(middle(st[1], -60, 60))), miss.append(middle(st[2], -60, 60).mean())
    assert sd[0] < sd[1] and miss[0] < 0.01 and miss[2] > 0.95
    assert np.median(middle(femto.infrared(st, c, 1, 0), -60, 60)) < 60


def test_the_field_has_the_mode_s_shape_and_near_things_read(mode):
    c, L, r = look(mode, 0.3, 0.3)
    ok = femto.still(L, c, 1, r)[2] < 0.5
    x, y = np.nan_to_num(r[..., 0], nan=9), np.nan_to_num(r[..., 1], nan=9)
    assert ok[c.size[1] // 2, c.size[0] // 2]                                   # the arm is often this close
    deg = np.degrees(np.arctan(np.hypot(x, y)))
    if mode == "wfov_binned":
        assert ok[deg < 57].mean() > 0.99 and not ok[deg > 62].any()
    else:                                                                       # cut off straight, lower left and right
        reach = [np.degrees(np.arctan((np.abs(x) * np.cos(np.pi / 6) + s * y * 0.5)[ok & (s * y > 0.1)].max())) for s in (1, -1)]
        assert 30 < reach[0] < 35 and 36 < reach[1] < 41


def test_materials_are_drawn_by_name():
    from scan_sets.scene import Body
    from scan_sets.shapes import Material, Part

    b = lambda n, kind, ir=None: Body(n, kind, [Part(np.zeros((3, 3)), np.array([[0, 1, 2]]), None, Material("m", ir=ir))], np.eye(4))
    world = type("W", (), {"bodies": [b("table", "static"), b("a", "object"), b("b", "object", 0.5)]})
    one, two = femto.things(world, 4), femto.things(world, 4)
    assert all((one[k] == two[k]).all() for k in one)
    assert one["far"][0, 0, 0] == 0 and one["far"][1, 0, 0] > 0 and one["far"][1, 0, 0] != one["far"][2, 0, 0] and one["gain"][2, 0] == 1 != one["gain"][1, 0]


def test_every_number_says_where_it_comes_from():
    for part in femto._numbers().values():
        for k, v in part.items():
            assert set(v) == {"value", "from"} and len(v["from"]) > 8, k


def test_what_stands_before_the_known_things_is_put_in_front_of_them(tmp_path):
    import cv2

    from scan_sets import known

    c, L, r = look("wfov_binned", 1.0, 1.0)
    d, bright = np.full(L.z.shape, 1000, np.uint16), np.full(L.z.shape, 200, np.uint16)
    d[200:300, 240:250], bright[200:300, 240:250] = 700, 900                        # a pole
    d[200:300, 300:302] = 900                                                       # the edge of a known thing, a little off
    for k, a in (("depth", d), ("ir", bright)):
        (tmp_path / "left" / k).mkdir(parents=True)
        for i in range(3):
            assert cv2.imwrite(str(tmp_path / "left" / k / f"{i:06d}.png"), a)
    M = known.beside(L, c, r, str(tmp_path), "left")
    new = M.z != L.z
    assert new[200:300, 240:250].all() and new.sum() == 1000 and np.allclose(M.z[new], 0.7) and (M.body[new] == -1).all()
    assert np.allclose(femto.light(M, c, r)[new], 900, rtol=0.02)
