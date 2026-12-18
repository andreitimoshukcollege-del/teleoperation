import json
import os

import numpy as np
import pytest

import motion_check as mc

GOLDEN = os.path.join(os.path.dirname(__file__), "data", "motion_check_golden.json")


def test_pair_scores_by_hand():
    a = np.zeros((5, 9), np.uint16)
    b = np.zeros((5, 9), np.uint16)
    # grid pixels: rows 0, 4; columns 0, 4, 8 -> 6 pixels
    a[0, 0], b[0, 0] = 1000, 1020      # 20: not changed
    a[0, 4], b[0, 4] = 1000, 1021      # 21: changed
    a[0, 8], b[0, 8] = 1000, 0         # invalid in b: not counted
    a[4, 0], b[4, 0] = 5000, 500       # 4500: clipped to 200, changed
    a[4, 4], b[4, 4] = 700, 700        # 0
    a[4, 8], b[4, 8] = 0, 0            # invalid in both
    a[1, 1], b[1, 1] = 3000, 100       # off the grid: ignored
    m, c, n = mc.pair_scores(a, b)
    assert n == 4
    assert m == pytest.approx((20 + 21 + 200 + 0) / 4)
    assert c == pytest.approx(2 / 4)


def test_pair_scores_no_valid_pixel_is_no_score():
    a = np.zeros((8, 8), np.uint16)
    assert mc.pair_scores(a, a) == (None, None, 0)
    assert mc.moves(None, None, 1e9, 1.0)


def test_pair_scores_scale_and_shape():
    a = np.full((4, 4), 100, np.uint16)
    b = np.full((4, 4), 110, np.uint16)
    assert mc.pair_scores(a, b, scale_mm=2.0)[:2] == (20.0, 0.0)
    assert mc.pair_scores(a, b, scale_mm=2.5)[:2] == (25.0, 1.0)
    with pytest.raises(ValueError):
        mc.pair_scores(a, np.zeros((4, 5), np.uint16))


def test_lag_frames():
    assert [mc.lag_frames(r) for r in (5, 15, 25, 30)] == [2, 6, 10, 12]
    assert mc.lag_frames(1, 0.4) == 1


def test_partner_by_stamps_and_gap():
    ts = [0.0, 0.2, 0.4, 0.6, 0.8, 1.2, 1.4]       # 1.0 dropped
    got = [mc.partner(i, ts, 5.0) for i in range(len(ts))]
    assert got == [None, None, 0, 1, 2, 4, None]   # 1.4 s: the frame 0.4 s earlier is missing
    # without stamps: by index
    assert [mc.partner(i, None, 5.0) for i in range(4)] == [None, None, 0, 1]
    # a partner too far from 0.4 s (a long gap): no score
    assert mc.partner(2, [0.0, 0.1, 1.0], 5.0) is None


def test_moves_thresholds_are_inclusive_still():
    assert not mc.moves(2.0, 0.05, 2.0, 0.05)
    assert mc.moves(2.0001, 0.0, 2.0, 0.05)
    assert mc.moves(0.0, 0.0501, 2.0, 0.05)


def _flat(k, n=6, size=12):
    return [np.full((size, size), 1000 + k[i], np.uint16) for i in range(n)]


def test_run_rule_catches_slow_drift():
    # 1 mm per frame: every lag pair (2 frames) differs by 2 mm, first-last of 6 frames by 5 mm
    frames = _flat(list(range(6)))
    sc = mc.series(frames, None, fps=5.0)
    assert sc[2]["mean_mm"] == pytest.approx(2.0)
    # frames 2..5 have scores; with a 3 mm threshold none moves, but first-last of 2..5 is 3 mm (passes), 2..5 ok
    assert mc.run_qualifies(frames, sc, 2, 5, 3.0, 0.5)
    assert mc.still_run_start(frames, sc, 3.0, 0.5) == 2
    # with a 2.5 mm threshold, a 4-frame run's ends differ by 3 mm: the longest qualifying run is 3 frames
    assert not mc.run_qualifies(frames, sc, 2, 5, 2.5, 0.5)
    assert mc.still_run_start(frames, sc, 2.5, 0.5) == 3
    # max_frames limits the run
    assert mc.still_run_start(frames, sc, 3.0, 0.5, max_frames=2) == 4


def test_still_run_none_when_newest_moves():
    frames = _flat([0, 0, 0, 0, 0, 300])
    sc = mc.series(frames, None, fps=5.0)
    assert mc.still_run_start(frames, sc, 2.0, 0.05) is None
    assert mc.still_run_start(frames, sc, 2.0, 0.05, end=4) == 2


def test_golden_matches_implementation():
    """The committed golden (for femtod's C++ test) still equals what this implementation computes: regenerate with
    `python3 robot/femto/motion_check.py golden robot/femto/tests/data/motion_check_golden.json` only when the
    protocol's definition changes."""
    g = json.load(open(GOLDEN))
    now = json.loads(json.dumps(mc.golden(g["thresholds"]["mean_mm"], g["thresholds"]["changed_frac"])))
    assert g["frames"] == now["frames"] and g["stamps_s"] == now["stamps_s"]
    for k in ("pairs", "series", "moves", "still_run_start"):
        assert g[k] == now[k], k


def test_golden_covers_the_corners():
    g = json.load(open(GOLDEN))
    sc = g["series"]
    assert [s["partner"] for s in sc] == [None, None, 0, 1, 2, 4, None, 5, 6]
    # the clipped flying pixel bounds frame 6's pair against frame 4
    p64 = [p for p in g["pairs"] if (p["a"], p["b"]) == (6, 4)][0]
    assert p64["mean_mm"] < 200
    # frame 1 against 0: exactly 20 mm at (8, 8) is not changed, 22 mm at (8, 12) is
    p10 = [p for p in g["pairs"] if (p["a"], p["b"]) == (1, 0)][0]
    assert p10["changed_frac"] == pytest.approx(1 / p10["n"])
    assert any(g["moves"]) and not all(g["moves"])
    assert g["still_run_start"]["4"] == 2 and g["still_run_start"]["8"] is None
    frames = [np.array(f, np.uint16).reshape(g["height"], g["width"]) for f in g["frames"]]
    assert frames[0].shape[1] % 4 != 0
