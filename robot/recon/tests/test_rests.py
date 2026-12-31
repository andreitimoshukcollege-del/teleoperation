"""What a thing rests on (rests.py): beside a board is not on it; and a turned body ends on its ground (turned.fit)."""
from types import SimpleNamespace

import numpy as np
import pytest

from teleop_recon import build, keep, objects as ob, rests, turned
from test_hollow import rounded, lathe
from test_objects_evaluate import _box_surface, _drop_covered
from test_scene_cleanup import grid, join
from test_turned import arm_views, bottle, inputs, sizes

PLANE = (np.array([0.0, 0.0, 1.0]), 0.0)


def table(P):
    """The table's points beside everything, as the cameras' depth has them."""
    X, Y = np.meshgrid(np.arange(0.0, 0.6, 0.004), np.arange(-0.2, 0.3, 0.004))
    T = np.c_[X.ravel(), Y.ravel(), np.zeros(X.size)]
    return np.concatenate([P, T[(T[:, 0] < P[:, 0].min()) | (T[:, 0] > P[:, 0].max()) | (T[:, 1] < P[:, 1].min()) | (T[:, 1] > P[:, 1].max())]])


def two(x0, low=True, h=0.02):
    """A board 20 x 20 cm and h high and a tin of 6 cm from x0 on, 10 cm high: (seeds, depth points)."""
    board, tin = _box_surface(0.10, 0.30, -0.10, 0.10, 0, h), _box_surface(x0, x0 + 0.06, -0.03, 0.03, 0 if low else h, 0.10)
    P = np.concatenate([_drop_covered(board, x0, x0 + 0.06, -0.03, 0.03, h), tin])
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


def test_a_board_does_not_get_the_front_of_what_was_put_down_beside_it():
    """A cloth with a vase on it and a bottle close beside it: once the bottle stood on the table too, the cloth was made first and
    kept the bottle's front, 1 cm deep, as a thing with no name on it: a tower of 11 cm. What does stand on it nameless stays."""
    (board, tin), raw = two(0.303)
    assert rests.beside([board, tin], raw) == {tin.id}
    board.platform, board.top_m = True, 0.02                     # the vase
    V, F = join(grid(12, 12, 0.005, (0.303, -0.03, 0.10)), grid(6, 6, 0.005, (0.15, 0.0, 0.05)))      # the tin's top, and a toy's on the board
    b = build.Build.__new__(build.Build)
    hull = lambda s: dict(dep_views=2, keep="hull", why="", hull=(s.P[:3], np.array([[0, 1, 2]])))
    b.__dict__.update(V=V, F=F, h=V[:, 2], seeds=[board, tin], support=None, log=print, scores={}, results={s.id: hull(s) for s in (board, tin)},
                      robot_footprint=lambda: None, take_wires=lambda fc, parts: np.ones(len(fc), bool))
    part = {p["name"]: p for p in b.parts_geometry()}
    assert set(part) >= {f"object_{board.id}", f"object_{tin.id}"}
    got = part[f"object_{board.id}"]
    assert got["meta"]["on_top"]["pieces"] == 1 and abs(got["V"][:, 2].max() - 0.05) < 1e-6 and got["V"][:, 0].max() < 0.301


@pytest.mark.parametrize("y1", [0.10, -0.04])
def test_a_box_flush_with_the_edges_of_a_wider_one_stays_on_it(y1):
    """Over the whole width at one end, and at a corner where it hides the lower one's top along that side too."""
    low, up = _box_surface(0.10, 0.30, -0.10, 0.10, 0, 0.03), _box_surface(0.24, 0.30, -0.10, y1, 0.03, 0.10)
    low = low[(low[:, 2] < 0.029) | (low[:, 0] < 0.24)]
    P = np.concatenate([low, up])
    seeds = ob.clusters(P, PLANE, None, 0.5, log=lambda *a: None)
    assert [s.level for s in seeds] == [0, 1]
    assert rests.beside(seeds, table(P)) == set() and seeds[1].on is seeds[0]


def test_a_thing_on_a_kept_part_stays_on_it(monkeypatch):
    """A re-scan's kept part is a finished shape and its level its highest point: this one's end is 1 cm higher than its middle."""
    P = np.concatenate([_box_surface(0.10, 0.26, -0.08, 0.08, 0, 0.03), _box_surface(0.26, 0.32, -0.08, 0.08, 0, 0.04)])
    part = keep.as_seed("kept", P, np.arange(len(P) // 3 * 3).reshape(-1, 3), PLANE, 0)
    part.P = P
    s = ob.clusters(_box_surface(0.13, 0.17, -0.02, 0.02, 0.03, 0.09), (PLANE[0], -0.03), None, 0.5, log=lambda *a: None)[0]
    s.on, s.level, s.plane = part, 1, (PLANE[0], -part.top_m)
    monkeypatch.setattr(rests, "goes_on", lambda A, B: False)
    assert rests.beside([s], P) == set() and s.on is part and part.platform
    del part.name                           # as a thing of this scan it would be beside it
    assert rests.beside([s], P) == {s.id}


@pytest.mark.parametrize("h, down", [(0.0145, False), (0.016, True)])
def test_a_board_too_low_to_show_its_side_keeps_what_is_beside_it(h, down):
    """Under the least height a thing over the board's edge and one beside it look the same: nothing is moved."""
    (board, tin), raw = two(0.303, h=h)
    assert abs(tin.plane[1] + h) < 0.0005 and tin.plane[1] < -0.0142         # the level alone decides, and 14 mm was too low
    assert rests.beside([board, tin], raw) == ({tin.id} if down else set()) and (tin.on is board) != down


def test_nothing_seen_under_the_level_changes_nothing():
    (board, tin), raw = two(0.303)
    board.P = board.P[board.P[:, 0] < 0.29]
    assert rests.beside([board, tin], raw[raw[:, 2] > 0.012]) == set() and tin.on is board


def test_a_level_over_one_that_becomes_no_part_reaches_down():
    def level(k, base, top, on):
        z = SimpleNamespace(id=k, on=on, level=0 if on is None else on.level + 1, plane=(PLANE[0], -base), height=top - base,
                            h=np.array([top - base]), slab=SimpleNamespace(base=base, top=top))
        z.top_m = None
        return z
    low = level(0, 0.0, 0.015, None)
    mid = level(1, 0.015, 0.03, low)
    top = level(2, 0.03, 0.05, mid)
    top.top_m = 0.018                       # a thing stands on it
    assert rests.levels_down([top, mid, low], lambda s: True) == [] and top.height == pytest.approx(0.02)
    assert rests.levels_down([top, mid, low], lambda s: s is top) == [2, 2]
    assert top.on is None and top.level == 0 and top.slab.base == 0 and top.plane[1] == 0 and top.height == pytest.approx(0.05)
    assert top.top_m == pytest.approx(0.048) and mid.top_m is None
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


def test_a_lying_body_does_not_grow_to_reach_its_ground():
    """The bottle 4 mm over its plane: to stand it would be 7 mm wider. One a little over it does stand."""
    V, F = bottle()
    for up, end in ((0.004, 0.004), (0.0, 0.0)):
        got = turned.fit(*inputs([(V + [0, 0, up], F)]))
        assert abs(got[0][0][:, 2].min() - end) < 0.0012 and abs(sizes(got[0][0]) - (200, 66, 66)).max() < 2
        assert ("kept, standing it would be" in got[-1]) == bool(up)
