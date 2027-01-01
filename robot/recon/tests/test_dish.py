"""Dishes (dish.py): a plate, a bowl and a roll get their outside from the outlines and their inside from two cameras' depth;
what is not round, or shows no inside, stays as it is."""
from types import SimpleNamespace

import numpy as np
import pytest

from teleop_recon import build, dish
from teleop_recon.geom import look_at
from test_hollow import block, bowl, lathe, rounded, tray
from test_turned import arm_views, inputs, sizes


def round_(*rows):
    return lathe([(rounded(r, r), z) for r, z in rows])


def plate():
    return round_((.066, 0), (.11, .016), (.11, .02), (.107, .02), (.066, .004))


def roll():
    V, F = dish.lathe(np.array([[.028, 0], [.055, 0]]), np.array([[.028, .03], [.055, .03]]))
    return V, F


def tin():
    return round_((.05, 0), (.05, .04))


def box():
    return block(.08, .05, .03)


def mug_with_handle():
    (V, F), (A, B) = round_((.041, 0), (.041, .09), (.037, .09), (.037, .004)), block(.02, .006, .07, (.058, 0))
    return np.concatenate([V, A + [0, 0, .01]]), np.concatenate([F, B + len(V)])


def looks_of(dep, worse=lambda X: X):
    out = []
    for v, d, *_ in dep:
        y, x = np.nonzero(d > 0)
        out.append((v.group, v.C, worse(v.backproject(x + 0.0, y + 0.0, d[y, x])), v.K[0, 0]))
    return out


def far_off(X):
    """A glossy top: it reads 12 mm too low, right up to its edge."""
    return X - np.where(X[:, 2:] > 0.02, [[0, 0, 0.012]], 0)


@pytest.mark.parametrize("mesh, want, ring", [(plate(), (220, 220, 20), False), (bowl(), (140, 140, 60), False), (roll(), (110, 110, 30), True)])
def test_a_dish_gets_its_sizes_and_its_inside(mesh, want, ring):
    P, sil, dep, Tbp = inputs([mesh])
    got, text = dish.fit(P, sil, Tbp, looks_of(dep))
    assert got is not None, text
    assert (abs(sizes(got[0]) - want) < (3, 3, 4)).all() and ("ring" in text) == ring, text
    assert np.abs(got[0][:, :2].min(0) + got[0][:, :2].max(0)).max() / 2 < 0.002, text
    r, z = np.hypot(*got[0][:, :2].T), got[0][:, 2]
    if ring:
        assert abs(r.min() - 0.028) < 0.003, text
    else:
        assert z[(r < 0.03) & (z > 1e-4)].max() < 0.010, text       # no solid: its upper side lies low in the middle


@pytest.mark.parametrize("make, worse", [(box, far_off), (tin, far_off), (tin, lambda X: X), (tray, lambda X: X), (mug_with_handle, lambda X: X)])
def test_what_must_stay_stays(make, worse):
    P, sil, dep, Tbp = inputs([make()])
    got, text = dish.fit(P, sil, Tbp, looks_of(dep, worse))
    assert got is None, text


def test_it_stands_where_the_thing_does():
    P, sil, dep, Tbp = inputs([plate()])
    Tbp = Tbp.copy()
    Tbp[:3, 3] += Tbp[:3, :3] @ [0.02, -0.01, 0]           # the plane's frame has its middle elsewhere than the thing
    got, text = dish.fit(P, sil, Tbp, looks_of(dep))
    assert got is not None and np.abs(got[0].min(0) + got[0].max(0))[:2].max() / 2 < 0.002, text


def test_an_outline_that_is_half_hidden_and_a_neighbours_tip_spoil_no_dish():
    P, sil, dep, Tbp = inputs([plate()])
    (v, m, ign), arm = sil[0], [(SimpleNamespace(K=q.K, T=q.T, group="wrist"), n, i) for q, n, i in sil]
    m = m.copy()
    m[:, :int(np.nonzero(m.any(0))[0].mean())] = False
    got, text = dish.fit(np.concatenate([P, np.random.default_rng(0).normal((0.13, 0, 0.05), 0.002, (len(P) // 50, 3))]),
                         [(v, m, ign), *sil[1:], *arm], Tbp, looks_of(dep))
    assert got is not None and (abs(sizes(got[0]) - (220, 220, 20)) < (3, 3, 4)).all(), text


def filled(X):
    """The bowl as a camera would see it if it were full: level at its rim."""
    return np.where(np.hypot(X[:, :1], X[:, 1:2]) < 0.068, X * [1, 1, 0] + [0, 0, 0.06], X)


@pytest.mark.parametrize("make, worse, other, taken", [
    (bowl, lambda X: X, None, True), (bowl, lambda X: X, filled, False),       # clear and alone; another camera sees no inside
    (tin, far_off, None, False), (mug_with_handle, lambda X: X, None, False)])
def test_one_camera_alone_is_a_witness_only_of_a_clear_inside_that_none_denies(make, worse, other, taken):
    P, sil, dep, Tbp = inputs([make()])
    got, text = dish.fit(P, sil, Tbp, looks_of(dep, worse)[:1] + (looks_of(dep, other)[1:2] if other else []))
    assert (got is not None) is taken, text


@pytest.mark.parametrize("n, taken", [(3, True), (2, False)])
def test_three_cameras_that_see_one_inside_need_no_round_outlines(n, taken, monkeypatch):
    P, sil, dep, Tbp = inputs([bowl()])
    monkeypatch.setattr(dish, "ROUND_SHARE", 1.1)               # as where a neighbour hides half of every outline
    looks = (looks_of(dep) * 3)[:n]
    got, text = dish.fit(P, sil, Tbp, [(f"{i}", *look[1:]) for i, look in enumerate(looks)])
    assert (got is not None) is taken and (taken or "not round" in text), text


def test_the_arms_look_is_a_witness_and_is_taken_first():
    P, sil, dep, Tbp = inputs([plate()])
    K, T = np.array([[300.0, 0, 160], [0, 300.0, 120], [0, 0, 1]]), look_at((0.05, 0, 0.35), (0, 0, 0))
    y, x = np.mgrid[:240, :320]
    from teleop_recon import raster
    V, F = plate()
    table = np.array([[-1.0, -1, 0], [1, -1, 0], [1, 1, 0], [-1, 1, 0]])
    d = raster.render(np.concatenate([V, table]), np.concatenate([F, np.array([[0, 1, 2], [0, 2, 3]]) + len(V)]), T, K, 320, 240)[0][0].cpu().numpy()
    got, text = dish.fit(P, sil, Tbp, looks_of(dep)[:1] + dish.arm((K, [(T, d)]), P))
    assert got is not None and "by arm" in text, text
    assert dish.arm(None, P) == []


def test_a_dish_takes_the_place_of_what_the_fit_kept():
    P, sil, dep, Tbp = inputs([plate()])
    b = SimpleNamespace(log=print, arm_kept=None, median_depth={v.group: (v, d) for v, d, *_ in dep})
    r = dict(accepted=True, keep="shape")
    build.Build.fit_dish(b, SimpleNamespace(id=0, P=P), r, sil, dep, Tbp)
    assert r["union"] and not r["accepted"] and abs(sizes(r["hull"][0]) - (220, 220, 20)).max() < 3


def test_the_middles_of_the_border_pixels_give_no_width_too_small():
    """Outlines of a rim drawn exactly, in coarse pixels (2 mm): the width is right to a quarter of one."""
    from teleop_recon.prim import PinView
    K, wide = np.array([[300.0, 0, 160.3], [0, 300.0, 119.6], [0, 0, 1]]), []
    for r in (0.070, 0.083, 0.095, 0.110):
        x, sil = np.array([0, 0, r, 0.02, 0.9, 0.8]), []
        P = np.concatenate(dish.circles(x))
        for k in range(4):
            v = PinView(f"c{k}", f"cam{k}", K, look_at((0.4 * np.cos(k), 0.4 * np.sin(k), 0.45), (0, 0, 0)), 320, 240)
            q = np.c_[P, np.ones(len(P))] @ (K @ v.T[:3]).T
            y, u = np.mgrid[:240, :320]
            m = ((np.stack([u, y], -1) @ dish.RING.T) <= (q[:, :2] / q[:, 2:] @ dish.RING.T).max(0)).all(-1)
            sil.append((v, m, np.zeros_like(m)))
        wide.append((dish.outside(P, sil, np.eye(4))[0][2] - r) * 2000)
    assert abs(np.mean(wide)) < 0.5, wide


@pytest.mark.parametrize("outlines, want", [(2, 60), (1, 56.5)])
def test_two_outlines_have_the_height_of_a_rim_the_depth_misses(outlines, want):
    """A thin rim fills no depth pixel. One outline can't tell a wide thing from a high one: there it is the depth's as before."""
    P, sil, dep, Tbp = inputs([bowl()])
    x, near, _ = dish.outside(P[P[:, 2] < 0.055], sil[:outlines] + arm_views([bowl()]), Tbp)
    assert abs(x[3] * 1000 - want) < 1 and abs(x[2] * 2000 - 140) < 2 and min(near) > 0.9, (x, near)


def test_the_arms_outlines_do_not_widen_what_two_fixed_ones_show():
    P, sil, dep, Tbp = inputs([bowl()])
    V, F = bowl()
    arm = arm_views([(V * [1.06, 1.06, 1], F)])
    x, near, arms = dish.outside(P, sil + arm, Tbp)
    assert abs(x[2] * 2000 - 140) < 1.5 and len(arms) == len(arm) and min(near) > 0.9, (x, near, arms)
