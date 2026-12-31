"""What a thing rests on (rests.py): beside a board is not on it; and a turned body ends on its ground (turned.fit)."""
from types import SimpleNamespace

import numpy as np
import pytest

from teleop_recon import objects as ob, rests, turned
from test_hollow import rounded, lathe
from test_objects_evaluate import _box_surface, _drop_covered
from test_turned import arm_views, inputs

PLANE = (np.array([0.0, 0.0, 1.0]), 0.0)


def table(P):
    """The table's points beside everything, as the cameras' depth has them."""
    X, Y = np.meshgrid(np.arange(0.0, 0.6, 0.004), np.arange(-0.2, 0.3, 0.004))
    T = np.c_[X.ravel(), Y.ravel(), np.zeros(X.size)]
    return np.concatenate([P, T[(T[:, 0] < P[:, 0].min()) | (T[:, 0] > P[:, 0].max()) | (T[:, 1] < P[:, 1].min()) | (T[:, 1] > P[:, 1].max())]])


def two(x0, low=True):
    """A board 20 x 20 cm and 15 mm high and a tin of 6 cm from x0 on, 10 cm high: (seeds, depth points)."""
    board, tin = _box_surface(0.10, 0.30, -0.10, 0.10, 0, 0.015), _box_surface(x0, x0 + 0.06, -0.03, 0.03, 0 if low else 0.015, 0.10)
    P = np.concatenate([_drop_covered(board, x0, x0 + 0.06, -0.03, 0.03, 0.015), tin])
    seeds = ob.clusters(P, PLANE, None, 0.5, log=lambda *a: None)
    assert [(s.level, s.platform) for s in seeds] == [(0, True), (1, False)] and seeds[1].on is seeds[0]
    return seeds, table(P)


def test_a_thing_beside_a_board_stands_on_the_table():
    (board, tin), raw = two(0.303)
    said = []
    assert rests.beside([board, tin], raw, log=said.append) == {tin.id} and len(said) == 1
    assert tin.on is None and tin.level == 0 and tin.plane[1] == 0 and abs(tin.height - 0.10) < 0.004
    assert tin.P[:, 2].min() < 0.01 and not board.platform and board.top_m is None
    over = board.P[:, 0] > 0.303                                 # what was the tin's lower side is no board's any more
    assert not over.any() and abs(board.core_cells.sum() * board.grid ** 2 - 0.04) < 0.004
    assert board.footprint_fn(0.0)(np.array([[0.29, 0.0, 0.0], [0.34, 0.0, 0.0]])).tolist() == [True, False]


@pytest.mark.parametrize("x0", [0.17, 0.26])
def test_a_thing_on_a_board_stays_there_even_at_its_edge(x0):
    (board, thing), raw = two(x0, low=False)
    before = thing.P.copy()
    assert rests.beside([board, thing], raw) == set()
    assert thing.on is board and thing.level == 1 and board.platform and np.array_equal(thing.P, before)


def test_nothing_seen_under_the_level_changes_nothing():
    (board, tin), raw = two(0.303)
    board.P = board.P[board.P[:, 0] < 0.29]
    assert rests.beside([board, tin], raw[raw[:, 2] > 0.012]) == set() and tin.on is board


def test_a_level_over_one_that_becomes_no_part_reaches_down():
    def level(k, base, top, on):
        z = SimpleNamespace(id=k, on=on, level=0 if on is None else on.level + 1, plane=(PLANE[0], -base), height=top - base,
                            h=np.array([top - base]), slab=SimpleNamespace(base=base, top=top))
        return z
    low = level(0, 0.0, 0.015, None)
    mid = level(1, 0.015, 0.03, low)
    top = level(2, 0.03, 0.05, mid)
    assert rests.levels_down([top, mid, low], lambda s: True) == [] and top.height == pytest.approx(0.02)
    assert rests.levels_down([top, mid, low], lambda s: s is top) == [2, 2]
    assert top.on is None and top.level == 0 and top.slab.base == 0 and top.plane[1] == 0 and top.height == pytest.approx(0.05)
    assert mid.on is low and mid.height == pytest.approx(0.015)


def test_a_turned_body_whose_foot_does_not_show_stands(monkeypatch):
    """A tin 80 wide and 60 high, its lowest 5 mm lost in all outlines, as in a dark shadow."""
    o = rounded(.04, .04)
    P, sil, dep, Tbp = inputs([lathe([(o, 0.005), (o, .06)])])
    sil += arm_views([lathe([(o, 0.005), (o, .06)])], moved=0)
    low = lambda got: got[0][0][:, 2].min()
    for fit in (turned.fit, turned.with_arm):
        V, F = fit(P, sil, dep, Tbp)[0]
        assert abs(V[:, 2].min()) < 0.0006 and abs(V[:, 2].max() - 0.06) < 0.002 and abs(np.ptp(V[:, 0]) - 0.08) < 0.003
    monkeypatch.setattr(turned, "HANGS_M", 1.0)
    assert low(turned.with_arm(P, sil, dep, Tbp)) > turned.STAND_M * 2
