"""Turned bodies (turned.py): a ball, a lying bottle and a bowl get their sizes; what only looks round from one side does not."""
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from teleop_recon import ball as balls, build, depthcheck, heldout, hollow, raster, turned
from teleop_recon.geom import look_at
from teleop_recon.prim import PinView, flying_free, plane_frame
from test_hollow import EYES, PLANE, block, bowl, find, lathe, look, one_thing, points, rounded  # noqa: F401 (a fixture)

KC, WC, HC = np.array([[700.0, 0, 319.5], [0, 700.0, 239.5], [0, 0, 1]]), 640, 480        # the colour pictures


def ball(d=0.070):
    t = np.linspace(0.02, np.pi - 0.02, 25)
    return lathe([(rounded(d / 2 * np.sin(a), d / 2 * np.sin(a)), d / 2 * (1 - np.cos(a))) for a in t])


def bottle():
    """Lying along x, 200 long, 66 wide, its neck 28."""
    V, F = lathe([(rounded(r, r), z - 0.1) for r, z in ((.033, 0), (.033, .12), (.028, .14), (.014, .16), (.014, .2))])
    return np.stack([V[:, 2], V[:, 1], 0.033 - V[:, 0]], 1), F


def cut_tin():
    """A standing tin, 80 wide, a flat side cut off it."""
    o = rounded(.04, .04)
    o[:, 0] = np.minimum(o[:, 0], 0.012)
    return lathe([(o, 0), (o, .1)])


def inputs(meshes, ring=None, change=None):
    """What the fits get of the first mesh: (its points, outlines, depth, plane frame). ring: a hollow one's."""
    out, sil, P = [], [], []
    V = np.concatenate([v for v, _ in meshes])
    F = np.concatenate([f + sum(len(v) for v, _ in meshes[:k]) for k, (_, f) in enumerate(meshes)])
    of = np.repeat(np.arange(len(meshes)), [len(f) for _, f in meshes])
    for k, (v, d) in enumerate(look(meshes)):
        c = PinView(f"c{k}", f"cam{k}", KC, look_at(EYES[k], (0, 0, 0.03)), WC, HC)
        views = []
        for w in (c, v):
            tri = raster.render(V, F, w.T, w.K, w.w, w.h)[1][0].cpu().numpy()
            views.append(np.where(tri >= 0, of[tri], -1))
        sil.append((c, views[0] == 0, views[0] > 0))
        out.append((v, d, views[1] == 0, flying_free(d)))
        y, x = np.nonzero((views[1] == 0) & flying_free(d))
        P.append(v.backproject(x + 0.0, y + 0.0, d[y, x]))
    return np.concatenate(P), sil, out if ring is None else hollow.outside(out, ring), plane_frame(*PLANE, np.zeros(3))


def arm_views(meshes, moved=6, n=6):
    """Outlines of the first mesh in the arm camera on its way over it, each moved by up to so many px each way."""
    out, (V, F) = [], meshes[0]
    for k in range(n):
        a = 2 * np.pi * k / n
        v = PinView(f"k{k}", "wrist", KC, look_at((.12 * np.cos(a), .12 * np.sin(a), .40), (0, 0, .03)), WC, HC)
        m = heldout.silhouette(V, F, v)
        out.append((v, np.roll(m, np.round(moved * np.array([np.sin(2 * a + 1), np.cos(3 * a)])).astype(int), (0, 1)), np.zeros_like(m)))
    return out


def only_free_bodies(monkeypatch):
    """What is a ball here stands for any round thing: ball.py, which knows a ball without the rule under test, is left out."""
    monkeypatch.setattr(balls, "found", lambda *a: None)


def sizes(V):
    return (V.max(0) - V.min(0)) * 1000


@pytest.mark.parametrize("make, want", [(ball, (70, 70, 70)), (bottle, (200, 66, 66))])
def test_a_round_thing_gets_its_sizes(make, want):
    P, *x = inputs([make()])
    (V, F), near, deep, text = turned.fit(P, *x)
    assert turned.is_round(near, deep), text
    assert abs(sizes(V) - want).max() < 2, text
    assert min(sum(turned.shares(V, F, *x[:2]), [])) >= 0.9          # the mesh passes the same test


@pytest.mark.parametrize("meshes", [[block(.04, .04, .08)], [cut_tin()], [block(.05, .03, .06)]])
def test_what_is_not_round_is_refused(meshes):
    P, *x = inputs(meshes)
    got = turned.fit(P, *x)
    assert not turned.is_round(*got[1:3]), got[3]


@pytest.mark.parametrize("mesh, right", [(ball(), True), (block(.05, .05, .05), False)])
def test_where_no_camera_has_depth_of_its_own_the_points_of_all_count(mesh, right):
    P, (sil, dep, Tbp) = (lambda P, *x: (P, x))(*inputs([mesh]))
    (V, _), near, deep, text = turned.fit(P, sil[:1], [], Tbp)
    assert len(deep) == 1 and turned.is_round(near, deep) == right, text
    assert not right or abs(sizes(V) - 70).max() < 4, text


def test_the_points_of_all_cameras_are_not_as_far_off_as_one_cameras_depth(monkeypatch):
    P, sil, dep, Tbp = inputs([ball()])
    real, most = turned.solve, []
    monkeypatch.setattr(turned, "solve", lambda *a: (most.append(float(a[6][0, -1])), real(*a))[1])
    turned.fit(P, sil[:1], dep[:1], Tbp)
    assert set(most) == {turned.FAR_M[1]}
    most.clear()
    turned.fit(P, sil[:1], [], Tbp)
    assert set(most) == {turned.FAR_SIGMA_M}


def test_a_ball_half_hidden_from_one_camera_is_refused_or_right():
    P, *x = inputs([ball(), block(.03, .03, .09, (-.05, .045))])
    got = turned.fit(P, *x)
    assert got is None or not turned.is_round(*got[1:3]) or abs(sizes(got[0][0]) - 70).max() < 3, got and got[3]      # what counts as the right size


def test_one_outline_needs_two_cameras_depth():
    assert turned.is_round([0.95], [0.95, 0.95]) and turned.is_round([0.95, 0.95], [0.95])
    assert not turned.is_round([0.94], [1.0]) and turned.is_round([0.96], [0.96]) and not turned.is_round([0.95, 0.95], []) and not turned.is_round([], [1, 1, 1])
    assert turned.is_round([1, 0.82], [1, 1], weak=True) and not turned.is_round([1, 0.82], [1, 1]) and not turned.is_round([0.82, 0.82], [0.9, 0.9], weak=True)


@pytest.mark.parametrize("fitted, outlines, turns", [(ball(0.062), 2, True), (ball(), 2, False), (ball(0.066), 1, False)])
def test_a_fitted_shape_that_is_borne_out_stays(fitted, outlines, turns, monkeypatch):
    only_free_bodies(monkeypatch)
    P, *x = inputs([ball()])
    x[0] = x[0][:outlines]
    monkeypatch.setattr(heldout, "shape_mesh", lambda *a, **k: fitted)
    r = dict(accepted=True, res=1, hyp=1)
    build.Build.fit_turned(SimpleNamespace(log=print), SimpleNamespace(id=0, P=P), r, *x)
    assert r["accepted"] is not turns and bool(r.get("union")) is turns
    if turns:
        assert abs(sizes(r["hull"][0]) - 70).max() < 2


def test_a_bowl_opens_from_its_turned_outside(one_thing):  # noqa: F811
    views = look([bowl()])
    s, found = find(views)
    one = hollow.join(*found[0])
    P, *x = inputs([bowl()], one.ring)
    r = dict(keep="hull", hull=block(.070, .070, .06))
    text = hollow.finish(one, r, points(views), lambda c: depthcheck.scores(c, one.P, [], PLANE, views), x)
    assert "outside: the turned body" in text
    V = r["hull"][0]
    foot = np.linalg.norm(V[V[:, 2] < 0.004][:, :2], axis=1).max()
    assert abs(sizes(V) - (140, 140, 60)).max() < 3 and abs(foot - 0.035) < 0.006, text


@pytest.mark.parametrize("make, want", [(bottle, (200, 66, 66)), (lambda: lathe([(rounded(r, r), z) for r, z in ((.03, 0), (.045, .11))]), (90, 90, 110))])
def test_the_arms_outlines_say_how_large_a_body_is_not_where(make, want):
    """Lying and standing, one fixed camera whose depth is there: the size is right though each picture is up to 9 px off."""
    P, sil, dep, Tbp = inputs([make()])
    (V, F), near, deep, arm, text = turned.with_arm(P, sil[:1] + arm_views([make()]), dep[:1], Tbp)
    assert abs(sizes(V) - want).max() < 2 and min(near + deep) >= 0.9 and np.median(arm) >= 0.9, text
    assert abs((V.max(0) + V.min(0))[:2] / 2 - (make()[0].max(0) + make()[0].min(0))[:2] / 2).max() < 0.002
    assert min(turned.arm_shares(V, F, arm_views([make()]))) >= 0.9 > 0.7 > max(turned.arm_shares(V * 0.8, F, arm_views([make()])))


def test_without_the_arms_outlines_the_fit_is_the_one_before():
    P, sil, dep, Tbp = inputs([bottle()])
    one, two = (turned.fit(P, x, dep, Tbp) for x in (sil, sil + arm_views([bottle()])))
    assert np.array_equal(one[0][0], two[0][0]) and one[1:] == two[1:]
    assert turned.with_arm(P, sil, dep, Tbp) is None and turned.with_arm(P, sil + arm_views([bottle()], n=3), dep, Tbp) is None


@pytest.mark.parametrize("fat, turns", [(1.3, True), (1.01, False)])
def test_a_body_takes_the_place_of_a_kept_shape_only_where_it_is_better(fat, turns, monkeypatch):
    """One camera's outline and depth may not bear out fit()'s own body (the first asked for here); the arm's outlines then count."""
    P, sil, dep, Tbp = inputs([bottle()])
    x = sil[:1] + arm_views([bottle()]), dep[:1], Tbp
    V, F = bottle()
    wrong = np.array([1, fat, fat]) * V, F
    real, asked = turned.is_round, []
    monkeypatch.setattr(turned, "is_round", lambda *a, **k: bool(asked.append(1) or len(asked) > 1 and real(*a, **k)))
    r = dict(hull=wrong)
    build.Build.fit_turned(SimpleNamespace(log=print), SimpleNamespace(id=0, P=P), r, *x)
    assert bool(r.get("union")) is turns
    assert not turns or abs(sizes(r["hull"][0]) - (200, 66, 66)).max() < 2


@pytest.mark.parametrize("n, turns", [(6, True), (3, False)])
def test_a_wrong_back_that_no_fixed_camera_sees_gives_way_where_the_arm_saw_it(n, turns, monkeypatch):
    """The back is pulled away along the one fixed camera's own rays: its outline and its depth stay perfect."""
    only_free_bodies(monkeypatch)
    P, sil, dep, Tbp = inputs([ball()])
    (V, F), C = ball(), EYES[0]
    far = np.linalg.norm(V - C, axis=1)
    back = far > np.linalg.norm(V.mean(0) - C)
    wrong = np.where(back[:, None], C + (V - C) * (1 + 0.03 / far[:, None]), V), F
    x = sil[:1] + arm_views([ball()], n=n), dep[:1], Tbp
    assert turned.is_round(*turned.shares(*wrong, *x[:2]))
    monkeypatch.setattr(heldout, "shape_mesh", lambda *a, **k: wrong)
    r = dict(accepted=True, res=1, hyp=1)
    build.Build.fit_turned(SimpleNamespace(log=print), SimpleNamespace(id=0, P=P), r, *x)
    assert r["accepted"] is not turns and bool(r.get("union")) is turns
    assert not turns or abs(sizes(r["hull"][0]) - 70).max() < 2


def test_better_is_over_all_and_in_no_fixed_camera_worse():
    old = [0.9, 0.7], [0.9], [0.5, 0.5]
    assert turned.better(([0.9, 0.7], [0.9], [0.9, 0.9]), old) and turned.better(([0.89, 0.8], [0.9], [0.7, 0.7]), old)
    worse_deep = [0.9, 0.7], [0.8], [1, 1]
    assert turned.better(worse_deep, old) and not turned.better(worse_deep, old, deep=True)
    assert not turned.better(([0.8, 0.9], [0.9], [1, 1]), old) and not turned.better(([0.9, 0.7], [0.9], [0.55, 0.55]), old)


@pytest.mark.parametrize("fat, turns", [(0.6, True), (1.0, False)])
def test_a_fitted_shape_far_from_what_is_seen_gives_way_to_a_round_one_with_one_bad_view(fat, turns, monkeypatch):
    """The body's depth in one camera is .88 near: enough where the fitted shape does much worse, else not."""
    P, *x = inputs([bottle()])
    real = turned.fit
    monkeypatch.setattr(turned, "fit", lambda *a: (lambda m, near, deep, text: (m, near, [0.88] * len(deep), text))(*real(*a)))
    V, F = bottle()
    monkeypatch.setattr(heldout, "shape_mesh", lambda *a, **k: (np.array([fat, 1, 1]) * V, F))
    if not turns:
        monkeypatch.setattr(turned, "is_round", lambda near, deep, weak=False, real=turned.is_round: weak and real(near, deep, weak))
    r = dict(accepted=True, res=1, hyp=1)
    build.Build.fit_turned(SimpleNamespace(log=print), SimpleNamespace(id=0, P=P), r, *x)
    assert bool(r.get("union")) is turns


def test_of_two_bodies_the_one_that_more_pictures_made_needs_no_margin(monkeypatch):
    P, sil, dep, Tbp = inputs([bottle()])
    least = []
    monkeypatch.setattr(turned, "by_arm", lambda *a: least.append(a[-2]))
    build.Build.fit_turned(SimpleNamespace(log=print), SimpleNamespace(id=0, P=P), dict(hull=bottle()), sil, dep, Tbp)
    monkeypatch.setattr(turned, "is_round", lambda *a, **k: False)
    build.Build.fit_turned(SimpleNamespace(log=print), SimpleNamespace(id=0, P=P), dict(hull=bottle()), sil, dep, Tbp)
    assert least == [0, turned.BETTER]


def egg():
    V, F = ball()
    return V * [1.2, 1, 0.9], F


@pytest.mark.parametrize("wrong, turns", [(egg, True), (lambda: block(.082, .070, .064), False)])
def test_a_fitted_shape_with_round_ends_gives_way_to_the_better_body_and_one_with_edges_does_not(wrong, turns, monkeypatch):
    """Neither is a round body by its own shares (one camera's depth is off here): only the two held against each other tell."""
    only_free_bodies(monkeypatch)
    P, sil, dep, Tbp = inputs([ball()])
    monkeypatch.setattr(heldout, "shape_mesh", lambda *a, **k: wrong())
    monkeypatch.setattr(turned, "is_round", lambda *a, **k: False)
    r = dict(accepted=True, res=1, hyp=1)
    build.Build.fit_turned(SimpleNamespace(log=print), SimpleNamespace(id=0, P=P), r, sil, dep, Tbp)
    assert bool(r.get("union")) is turns
    assert not turns or abs(sizes(r["hull"][0]) - 70).max() < 2


def tumbler():
    return lathe([(rounded(r, r), z) for r, z in ((.03, 0), (.04, .1))])


def test_a_standing_body_gets_a_real_edge_and_shows_the_same_outline():
    """The top goes on by what an edge hides, a foot in the air comes down, and where the top was seen it still is."""
    P, sil, dep, Tbp = inputs([tumbler()])
    (V, F), *_ = turned.fit(P, sil, dep, Tbp)
    V = V + [0, 0, 0.002 - V[:, 2].min()]
    W, G = turned.with_edge((V, F), sil, Tbp)
    assert abs(W[:, 2].min()) < 1e-9 and 0.0003 < W[:, 2].max() - V[:, 2].max() < 0.0007
    assert abs(sizes(W) - sizes(V))[:2].max() < 1e-6
    e = np.sort(np.concatenate([G[:, [0, 1]], G[:, [1, 2]], G[:, [2, 0]]]), 1)
    assert (np.unique(e, axis=0, return_counts=True)[1] == 2).all()                         # closed
    tip = lambda v, X: (lambda q: (q[:, 1] / q[:, 2]).min())((X @ v.T[:3, :3].T + v.T[:3, 3]) @ v.K.T)
    for v, *_ in sil:
        assert abs(tip(v, W) - tip(v, V)) < 0.15 < abs(tip(v, V + [0, 0, W[:, 2].max() - V[:, 2].max()]) - tip(v, V))


@pytest.mark.parametrize("make", [ball, bottle])
def test_what_lies_or_has_no_edge_gets_none(make):
    P, sil, dep, Tbp = inputs([make()])
    mesh = turned.fit(P, sil, dep, Tbp)[0]
    assert turned.with_edge(mesh, sil, Tbp) is mesh


def test_the_edge_is_on_the_closed_body_and_on_the_opened_one(one_thing, monkeypatch):  # noqa: F811
    P, *x = inputs([tumbler()])
    r = dict(hull=turned.fit(P, *x)[0])
    sharp = np.ptp(r["hull"][0][:, 2])
    build.Build.fit_turned(SimpleNamespace(log=print), SimpleNamespace(id=0, P=P), r, *x)
    assert 0.0003 < np.ptp(r["hull"][0][:, 2]) - sharp < 0.0007
    views, high = look([bowl()]), []
    one = hollow.join(*find(views)[1][0])
    P, *x = inputs([bowl()], one.ring)
    for edge in (turned.with_edge, lambda mesh, *_: mesh):
        monkeypatch.setattr(turned, "with_edge", edge)
        r = dict(keep="hull", hull=block(.070, .070, .06))
        assert "the turned body" in hollow.finish(one, r, points(views), lambda c: depthcheck.scores(c, one.P, [], PLANE, views), x)
        high.append(np.ptp(r["hull"][0][:, 2]))
    assert high[0] > high[1] + 0.0002
