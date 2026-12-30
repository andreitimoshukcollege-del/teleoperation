"""The pure parts of the ruler with the scan's tools: outlines, whole shifts, found cables, and the verdict against LIMITS."""
import numpy as np
import pytest

pytest.importorskip("cv2")
from scan_sets import ruler_tools as rt  # noqa: E402


def _box(x0, y0, x1, y1, shape=(120, 160)):
    m = np.zeros(shape, bool)
    m[y0:y1, x0:x1] = True
    return m


def test_distance_has_a_sign_and_is_in_pixels():
    e = _box(40, 30, 100, 90)
    assert rt.distance(e, e) == pytest.approx(0, abs=0.3)
    assert rt.distance(_box(37, 27, 103, 93), e) == pytest.approx(3, abs=0.6)
    assert rt.distance(_box(43, 33, 97, 87), e) == pytest.approx(-3, abs=0.6)


def test_shift_finds_where_the_picture_has_the_thing():
    img = np.full((120, 160, 3), 60, np.uint8)
    img[_box(43, 28, 103, 88)] = 180
    assert rt.shift(img, [_box(40, 30, 100, 90)]) == (3, -2)
    assert rt.moved(_box(40, 30, 100, 90), (3, -2))[28, 43]


def test_prompts_are_the_same_for_the_same_name_and_lie_inside():
    m = _box(40, 30, 100, 90)
    a, b = rt.prompts(m, "left|box"), rt.prompts(m, "left|box")
    assert a == b and a != rt.prompts(m, "right|box")
    for box, pts in a:
        assert np.abs(np.array(box) - [40, 30, 99, 89]).max() <= 0.03 * 59 + 1e-9
        assert all(m[int(y), int(x)] for x, y in pts)


def test_different_outlines_are_counted_once():
    assert rt.different([_box(10, 10, 50, 50), _box(10, 10, 50, 51), _box(60, 10, 90, 50), np.zeros((120, 160), bool)]) == 2


def test_cable_found_within_reach_only():
    pytest.importorskip("scipy")
    line = [dict(xy=np.stack([np.arange(20.0, 60, 2), np.full(20, 31.0)], 1), c=np.full(20, -20.0), w=np.full(20, 4.0))]
    p = np.stack([np.arange(20.0, 100), np.full(80, 30.0)], 1)
    ok, c, w = rt.cable_figures(p, line, 2.0)
    assert 38 <= ok.sum() <= 41 and (c == 20).all() and (w == 4).all()
    assert rt.on_plain(line, np.ones((120, 160), bool)) == pytest.approx(1e4 * 40 / 19200)
    assert rt.on_plain(line, _box(0, 60, 160, 120)) == 0


def test_off_measures_at_the_place():
    T = np.eye(4)
    T[:3, :3] = [[np.cos(0.01), -np.sin(0.01), 0], [np.sin(0.01), np.cos(0.01), 0], [0, 0, 1]]
    d, mm = rt.off(T, np.eye(4), [1.0, 0, 0])
    assert d == pytest.approx(np.degrees(0.01), abs=1e-6) and mm == pytest.approx(10, abs=0.01)


def _said(iou=0.95, found=80, plain=4.0):
    w = {t: dict(points=n, found=int(found * n / 100), c=[20.0], w=[4.0]) for t, n in (("blue", 200), ("dark", 50), ("light", 0))}
    v = dict(things={f"t{i}": dict(iou=iou, score=0.9, outlines=2) for i in range(5)}, wires=dict(w, plain=plain))
    return {"views": {"left": v}, "pair": dict(status="ok", matches=100, off_deg=0.1, off_mm=1.0)}


def test_the_verdict_says_miss_where_a_limit_is_broken():
    verdict = lambda made: {r[1]: r[-1] for r in rt.judge(_said(), made)}
    same = verdict(_said())
    assert "MISS" not in same.values() and same["wires: dark cable found, % of 50 points"] == ""        # too few points: no verdict
    assert verdict(_said(iou=0.90))["SAM's overlap with the thing, median"] == "MISS"
    assert verdict(_said(found=60))["wires: blue cable found, % of 200 points"] == "MISS"
    assert verdict(_said(plain=9.0))["wires: line on plain table, px in 10,000"] == "MISS"
    lost = dict(_said(), pair=dict(status="too few", matches=10, off_deg=None, off_mm=None))
    assert [verdict(lost)[k] for k in ("status", "matches left to right", "shift off the exact one, mm")] == ["MISS"] * 3


def test_a_thing_is_set_on_the_outline_found_for_it():
    m = np.zeros((60, 90), bool)
    m[20:35, 30:50] = True
    m[20:28, 50:58] = True
    assert rt.onto(m, rt.moved(m, (7, -5)), 12) == (7, -5)
    assert rt.onto(m, m, 12) == (0, 0)
