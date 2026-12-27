"""Outlines of one object that contradict each other: the wrong one is asked for again, and nothing else is touched."""
from types import SimpleNamespace as NS

import numpy as np
import pytest
from synth import box, TABLE_Z
from teleop_recon import build, heldout, sharp, twoviews
from teleop_recon.geom import look_at
from teleop_recon.prim import PinView

W, H = 640, 480
K = np.array([[600.0, 0, W / 2], [0, 600.0, H / 2], [0, 0, 1]])
PLANE = (np.array([0, 0, 1.0]), -TABLE_Z)
C = np.array([0.3, 0.0, TABLE_Z])
BLOCK = box(C, [0.04, 0.04, 0.06])
LOW = 0.045           # the seed's height: too low, as the 12-15 ball's was


def _entry(name, eye):
    pv = PinView(name, name, K, look_at(np.array(eye), C + [0, 0, 0.03]), W, H)
    v = dict(name=name, group=name, K=pv.K, T=pv.T, w=W, h=H, img=np.zeros((H, W, 3), np.uint8), valid=np.ones((H, W), bool))
    m = heldout.silhouette(*BLOCK, pv)
    y, x = np.nonzero(m)
    return dict(view=v, box=[x.min(), y.min(), x.max(), y.max()], mask=m, ok=True, sharp=m)


@pytest.fixture
def pair():
    """Two entries, the second as SAM gave the ball: its top cut off, and the reflection below it with it."""
    # from two sides, a right angle apart: from opposite ones each would take what the other lacks for hidden
    a, b = _entry("left", [0.3, 0.7, TABLE_Z + 0.4]), _entry("right", [1.0, 0.0, TABLE_Z + 0.4])
    true, (x0, y0, x1, y1) = b["mask"], b["box"]
    third = (y1 - y0) // 3
    wrong, below = true.copy(), np.zeros_like(true)
    wrong[:y0 + third] = False
    below[y1 - 2:y1 + third, x0 + 3:x1 - 3] = True
    b.update(mask=wrong | below, sharp=wrong | below, box=[x0, y0 + third, x1, y1 + third])
    return a, b, true, below


def _nothing(v):
    return np.zeros((H, W), bool)


def _answers(monkeypatch, masks):
    """SAM: masks [(mask, its estimate)] for the boxes in turn, the last for the rest; returns the views asked about."""
    asked = []

    def segment(sam, img, prompts, whole=False):
        asked.append(len(prompts))
        got = [masks[min(i, len(masks) - 1)] for i in range(len(prompts))]
        return np.array([m for m, _ in got]), np.array([q for _, q in got])
    monkeypatch.setattr(sharp, "segment", segment)
    return asked


def test_the_outline_that_the_other_camera_contradicts_is_asked_for_again(monkeypatch, pair):
    a, b, true, below = pair
    left = a["sharp"]
    # the reflection alone is what SAM is surest of, the true outline comes second, the old one last
    _answers(monkeypatch, [(b["mask"], 0.7), (below, 0.99), (true, 0.96), (b["mask"], 0.75)])
    assert twoviews.settle(None, [a, b], _nothing, PLANE, LOW)
    assert (b["sharp"] == true).all() and a["sharp"] is left


def test_what_the_wide_margin_round_the_robot_cut_off_is_asked_for_in_the_near_picture(monkeypatch, pair):
    a, b, true, below = pair
    y, x = np.nonzero(true)
    margin = true & (np.arange(W) < x.min() + 6) & (np.arange(H)[:, None] < np.median(y))     # over a corner of the block
    v = b["view"]
    v.update(valid=~margin, plate=True, near=dict(img=np.full((H, W, 3), 9, np.uint8), valid=np.ones((H, W), bool)))
    a["view"]["plate"] = True
    asked = []

    def segment(sam, img, prompts, whole=False):
        asked.append(img)
        return np.array([true] * len(prompts)), np.full(len(prompts), 0.96)
    monkeypatch.setattr(sharp, "segment", segment)
    me = build.Build.__new__(build.Build)
    s = NS(id=1, level=1, platform=False, plane=PLANE, height=LOW, centre=C)
    me.seeds, me.masks, me.log, me.neighbours = [s], {1: [a, b]}, None, lambda s: []
    me._dep_entries = lambda *k: []
    assert not me.fit_inputs(s)[0][0][2].any() and (me.fit_inputs(s)[0][1][2] == margin).all()
    me.settle_outlines(None)
    assert (asked[-1] == 9).all() and (b["sharp"] == true).all()
    _, m, ignored = me.fit_inputs(s)[0][1]
    assert (m == true).all() and not ignored.any()              # and it counts with that picture's margin


def test_outlines_a_few_millimetres_apart_are_left_alone(monkeypatch, pair):
    a, b, true, _ = pair
    asked = _answers(monkeypatch, [(true, 0.99)])
    b["sharp"] = np.roll(true, 2, 1)           # 2.4 mm
    assert not twoviews.settle(None, [a, b], _nothing, PLANE, LOW)
    b["sharp"] = true.copy()
    b["sharp"][:b["box"][1]] = False           # the top cut off, but behind the robot: unknown is no contradiction
    assert not twoviews.settle(None, [a, b], lambda v: true & ~b["sharp"] if v is b["view"] else _nothing(v), PLANE, LOW)
    assert not asked


def test_without_an_outline_that_fits_the_old_ones_stay(monkeypatch, pair):
    a, b, true, below = pair
    was = a["sharp"], b["sharp"]
    far = np.roll(true, 150, 1)
    asked = _answers(monkeypatch, [(below, 0.99), (far, 0.98), (true, sharp.MIN_SAM_IOU - 0.1)])
    assert not twoviews.settle(None, [a, b], _nothing, PLANE, LOW)
    assert a["sharp"] is was[0] and b["sharp"] is was[1] and len(asked) == 2


def test_the_build_asks_for_objects_with_both_plates_and_knows_what_hides_them(monkeypatch, pair):
    a, b, true, _ = pair
    arm = dict(a, view=dict(a["view"], plate=False))
    for e in (a, b):
        e["view"]["plate"] = True
    low, up = np.zeros_like(true), np.zeros_like(true)
    low[:9], up[-9:] = True, True
    seed = lambda i, level, platform=False: NS(id=i, level=level, platform=platform, plane=PLANE, height=LOW)
    ball, under, over, table = seed(1, 1), seed(2, 0), seed(3, 1), seed(4, 0, True)
    masks = {1: [a, b, arm], 2: [dict(b, mask=low)], 3: [dict(b, mask=up)], 4: [a, b]}
    got = []
    monkeypatch.setattr(twoviews, "settle", lambda sam, es, unknown, *k: got.append((es, unknown(es[1]["view"]), k[-1])))
    me = build.Build.__new__(build.Build)
    me.seeds, me.masks, me.log = [ball, under, over, table], masks, None
    me.neighbours = lambda s: [(o, masks[o.id]) for o in me.seeds if o is not s and not o.platform]
    me.settle_outlines(None)
    (es, hidden, name), = got                                                   # one camera only, or the table: never
    assert es == [a, b] and name == "object_1"
    assert (hidden == up).all()                                                 # what it stands on hides nothing of it
