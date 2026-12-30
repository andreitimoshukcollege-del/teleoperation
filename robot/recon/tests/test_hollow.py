"""Hollow things (hollow.py): a mug, a bowl and an open box seen from two sides are one thing, open at the top; what only
looks a little like one stays as it is."""
from types import SimpleNamespace

import numpy as np
import pytest

from teleop_recon import depthcheck, hollow, objects as ob, raster
from teleop_recon.geom import look_at
from teleop_recon.prim import PinView, flying_free

PLANE = (np.array([0.0, 0, 1]), 0.0)
K, W, H = np.array([[260.0, 0, 119.5], [0, 260.0, 99.5], [0, 0, 1]]), 240, 200
EYES = [(-0.45, 0.35, 0.50), (0.45, -0.35, 0.50)]


def rounded(a, b, n=48):
    """An outline (n, 2): a circle's directions on a rectangle of half sizes a, b (a == b, square=False: a circle)."""
    t = np.arange(n) * 2 * np.pi / n + 0.1
    return np.stack([a * np.cos(t), b * np.sin(t)], 1)


def square(a, b, m=12):
    c = np.array([[a, b], [-a, b], [-a, -b], [a, -b]], float)
    return np.concatenate([np.linspace(p, q, m, endpoint=False) for p, q in zip(c, np.roll(c, -1, 0))])


def lathe(rings, at=(0, 0)):
    """The closed mesh through the rings [(outline (n, 2), height)], from the middle of the first to that of the last."""
    n = len(rings[0][0])
    V = [np.c_[o + at, np.full(n, z)] for o, z in rings]
    V = np.concatenate(V + [[[*at, rings[0][1]]], [[*at, rings[-1][1]]]])
    i, j = np.arange(n), (np.arange(n) + 1) % n
    F = [np.stack([i + 0, j * 0 + len(V) - 2, j], 1)]
    for k in range(len(rings) - 1):
        a, b = k * n, (k + 1) * n
        F += [np.stack([a + i, a + j, b + j], 1), np.stack([a + i, b + j, b + i], 1)]
    F.append(np.stack([(len(rings) - 1) * n + i, (len(rings) - 1) * n + j, np.full(n, len(V) - 1)], 1))
    return V, np.concatenate(F)


def mug(t=0.004):
    return lathe([(rounded(.041, .041), 0), (rounded(.041, .041), .09), (rounded(.041 - t, .041 - t), .09),
                  (rounded(.041 - t, .041 - t), t)])


def bowl(t=0.004):
    zs = np.linspace(0, 0.06, 7)
    r = 0.035 + 0.035 * np.sin(zs / 0.06 * np.pi / 2)
    return lathe([(rounded(a, a), z) for a, z in zip(r, zs)] + [(rounded(a - t, a - t), max(z, t)) for a, z in zip(r[::-1], zs[::-1])])


def tray(t=0.004):
    return lathe([(square(.06, .045), 0), (square(.06, .045), .07), (square(.06 - t, .045 - t), .07),
                  (square(.06 - t, .045 - t), t)])


def block(a, b, h, at=(0, 0)):
    return lathe([(square(a, b), 0), (square(a, b), h)], at)


OPEN = dict(mug=mug, tray=tray)            # the bowl has a test of its own


def look(meshes, change=None):
    """[(view, depth)] of the meshes on the table; change(view, depth, which mesh (h, w), points (h, w, 3)) edits the depth."""
    table = np.array([[-1.0, -1, 0], [1, -1, 0], [1, 1, 0], [-1, 1, 0]]), np.array([[0, 1, 2], [0, 2, 3]])
    V, F, of, n = [], [], [], 0
    for k, (v, f) in enumerate([table, *meshes]):
        V.append(v), F.append(f + n), of.append(np.full(len(f), k - 1))
        n += len(v)
    V, F, of = np.concatenate(V), np.concatenate(F), np.concatenate(of)
    out = []
    for k, e in enumerate(EYES):
        view = PinView(f"cam{k}", f"cam{k}", K, look_at(e, (0, 0, 0.03)), W, H)
        d, tri, _ = raster.render(V, F, view.T, K, W, H)
        d, tri = d[0].cpu().numpy().copy(), tri[0].cpu().numpy()
        if change:
            y, x = np.mgrid[:H, :W]
            X = view.backproject(x.ravel() + 0.0, y.ravel() + 0.0, d.ravel()).reshape(H, W, 3)
            d = change(view, d, np.where(tri >= 0, of[tri], -2), X)
        out.append((view, d))
    return out


def points(views):
    out = []
    for v, d in views:
        y, x = np.nonzero(flying_free(d))
        out.append((v.C, v.backproject(x + 0.0, y + 0.0, d[y, x])))
    return out


def seeds(views):
    """The seeds the build would start with, the raw depth's points in the fused surface's place."""
    P = np.concatenate([X for _, X in points(views)])
    P = P[abs(P[:, :2]).max(1) < 0.25]
    walls = []
    s = ob.clusters(P, PLANE, None, 0.3, log=lambda *a: None, P_depth=P[P[:, 2] > 0.004], walls=walls)
    for a, q in zip(s, ob.assign_depth(s, P[P[:, 2] > 0.004])):
        a.add_measured(q)
    return s, walls


@pytest.fixture
def one_thing(monkeypatch):
    """SAM's answer in the tests: every two seeds are one thing, so that the depth alone decides."""
    monkeypatch.setattr(hollow, "whole", lambda *a, **k: True)


def find(views):
    s, walls = seeds(views)
    return s + walls, hollow.find(s, points(views), None, [], walls, log=lambda *a: None)


def closed(V, F):
    e = np.sort(np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]), 1)
    return (np.unique(e, axis=0, return_counts=True)[1] % 2 == 0).all()


def volume(V, F):
    return float((V[F[:, 0]] * np.cross(V[F[:, 1]], V[F[:, 2]])).sum() / 6)


@pytest.mark.parametrize("name", OPEN)
def test_a_hollow_thing_is_one_open_part(name, one_thing):
    V, F = OPEN[name]()
    views = look([(V, F)])
    s, found = find(views)
    assert len(found) == 1 and len(found[0][0]) == len(s)          # all of its walls' seeds
    one = hollow.join(*found[0])
    assert all(one.footprint_fn(0.0)(np.array([[0.0, 0, 0.01]])))      # its middle is part of it now
    rings = dict(mug=[(rounded(.041, .041), 0), (rounded(.041, .041), .09)], tray=[(square(.06, .045), 0), (square(.06, .045), .07)])
    out = lathe(rings[name])
    mesh, text = hollow.open_up(out, found[0][1], points(views))
    assert mesh is not None, text
    assert closed(*mesh)
    assert abs(volume(*mesh)) == pytest.approx(abs(volume(V, F)), rel=0.35) and volume(*mesh) > 0
    # straight down through the opening: the floor, not a lid
    down = PinView("d", "d", K, look_at((0.001, 0, 0.5), (0, 0, 0)), W, H)
    z = 0.5 - raster.render(*mesh, down.T, K, W, H)[0][0].cpu().numpy()[H // 2, W // 2]
    assert abs(z - 0.004) < 0.003
    # the held-out depth likes it better than the closed one by more than the judge's margin
    r = dict(keep="hull", hull=out)
    text = hollow.finish(one, r, points(views), lambda c: depthcheck.scores(c, one.P, [], PLANE, views))
    assert r.get("union") and r["hull"] is not out, text
    assert closed(*r["hull"]) and len(r["hull"][1]) <= 8000


def test_a_filled_thing_is_not_opened(one_thing):
    """The judge, given a closed block and a ring that is wrongly its own: it stays."""
    out = block(.041, .041, .09)
    views = look([out])
    top = np.concatenate([X for _, X in points(views)])
    top = top[top[:, 2] > 0.085]
    s = seeds(views)[0][0]
    s.ring = hollow.Ring(top, PLANE, 0.09)
    r = dict(keep="hull", hull=out)
    hollow.finish(s, r, points(views), lambda c: depthcheck.scores(c, s.P, [], PLANE, views))
    assert r["hull"] is out


def test_the_judge_opens_only_by_its_margin(one_thing):
    views = look([mug()])
    s, found = find(views)
    r = dict(keep="hull", hull=block(.041, .041, .09))
    out, gain = r["hull"], depthcheck.MARGIN_M * 1000 / 2
    hollow.finish(hollow.join(*found[0]), r, points(views), lambda c: {k: dict(err_mm=9.0 - gain * (k != "filled")) for k in c})
    assert r["hull"] is out


def test_a_bowl_gets_its_narrow_foot(one_thing):
    """Its outside as a fit without a taper gives it, straight down from the rim: the rim carried down is better."""
    views = look([bowl()])
    s, found = find(views)
    assert len(found) == 1 and len(found[0][0]) == len(s)
    r = dict(keep="hull", hull=block(.070, .070, .06))
    text = hollow.finish(hollow.join(*found[0]), r, points(views), lambda c: depthcheck.scores(c, s[0].P, [], PLANE, views))
    assert closed(*r["hull"])
    Vo = r["hull"][0]
    foot, rim = (np.linalg.norm(Vo[w][:, :2], axis=1).max() for w in (Vo[:, 2] < 0.004, Vo[:, 2] > 0.055))
    assert foot < 0.75 * rim and abs(rim - 0.070) < 0.005, text


def test_two_boxes_of_one_height_stay_two(one_thing):
    for gap in (0.005, 0.010, 0.015):
        views = look([block(.03, .04, .06, (-.03 - gap / 2, 0)), block(.03, .04, .06, (.03 + gap / 2, 0))])
        assert find(views)[1] == [], gap


def test_two_boxes_with_the_table_seen_between_them_stay_two(one_thing):
    views = look([block(.03, .04, .06, (-.05, 0)), block(.03, .04, .06, (.05, 0))])
    s, found = find(views)
    f = hollow.ring(s, points(views))[1]
    assert found == [] and f["why"] == "something as high as the rim inside it" and f["round"] >= hollow.ROUND_SHARE, f


def test_two_walls_that_face_each_other_are_no_rim(one_thing):
    # 80 mm long, 170 mm apart: half of the outline has a top (0.50, limit 0.6). Closer ones came to 0.59, and over it on another processor
    views = look([block(.004, .04, .06, (-.085, 0)), block(.004, .04, .06, (.085, 0))])
    s, found = find(views)
    f = hollow.ring(s, points(views))[1]
    assert found == [] and f["why"] == "no rim all round" and f["stands"] >= hollow.STAND_SHARE, f


def test_tops_at_two_heights_are_no_rim(one_thing):
    views = look([block(.03, .04, .06, (-.05, 0)), block(.03, .04, .08, (.05, 0))])
    s, found = find(views)
    assert found == [] and hollow.ring(s, points(views))[1]["why"] == "tops at two levels"


def test_a_top_without_depth_is_no_opening(one_thing):
    """A dark lid: its rim answers, its middle does not."""
    def dark(view, d, of, X):
        return np.where((of == 0) & (abs(X[..., :2]).max(-1) < 0.03) & (X[..., 2] > 0.05), 0, d)
    views = look([block(.045, .045, .06)], dark)
    assert find(views)[1] == []
    s, _ = seeds(views)
    assert s and hollow.ring(s[:1], points(views))[1]["deep"] == 0


def test_a_glossy_top_that_reads_too_deep_is_no_opening(one_thing):
    """16 mm too far over the middle of the top: below the rim, but not by DEEP_M."""
    def gloss(view, d, of, X):
        on = (of == 0) & (abs(X[..., :2]).max(-1) < 0.03) & (X[..., 2] > 0.05)
        far = 0.016 * np.linalg.norm(X - view.C, axis=-1) / np.maximum(view.C[2] - X[..., 2], 1e-3)
        return np.where(on, d * (1 + far / np.linalg.norm(X - view.C, axis=-1)), d)
    views = look([block(.045, .045, .06)], gloss)
    assert find(views)[1] == []


def test_a_low_thing_behind_a_solid_one_is_no_inside(one_thing):
    views = look([block(.03, .03, .08, (-.03, 0)), block(.03, .03, .03, (.045, -.02))])
    assert find(views)[1] == []


def test_the_outside_keeps_no_depth_of_the_inside(one_thing):
    views = look([mug()])
    r = find(views)[1][0][1]
    dep = [(v, d, d > 0, flying_free(d)) for v, d in views]
    for (v, d, om, clean), (_, d0, *_x) in zip(hollow.outside(dep, r), dep):
        y, x = np.nonzero((d > 0) & flying_free(d))
        X = v.backproject(x + 0.0, y + 0.0, d[y, x])
        in_it = (np.linalg.norm(X[:, :2], axis=1) < 0.036) & (X[:, 2] < 0.07)
        assert in_it.sum() == 0 and ((d0 > 0) & (d == 0)).sum() > 100
        assert not (om & (d == 0)).any() and not (clean & (d == 0)).any()
        assert (X[:, 2] > 0.08).any()                               # the rim itself stays


class _Sam:
    """Answers each click with the drawn thing under it, enlarged crop or not (it finds it by its colour)."""
    def segment(self, im, boxes, pts, labels, whole=False, keep=None):
        assert whole and boxes is None
        out = [(np.abs(im.astype(int) - im[int(p[0][1]), int(p[0][0])].astype(int)).sum(-1) < 30) for p in pts]
        return np.array(out), np.ones(len(out))


@pytest.mark.parametrize("same", [True, False])
def test_the_pictures_must_say_it_is_one_thing(same):
    views = look([mug()])
    s, _ = seeds(views)
    if len(s) < 2:
        pytest.skip("its walls are one seed here")
    vs = []
    for v, d in views:
        img = np.full((H, W, 3), 90, np.uint8)
        y, x = np.nonzero(d > 0)
        X = v.backproject(x + 0.0, y + 0.0, d[y, x])
        on = (X[:, 2] > 0.004)
        near = np.stack([np.linalg.norm(X[:, None, :] - a.P[None, ::7], axis=-1).min(1) for a in s]).argmin(0)
        for k in range(len(s)):
            m = on & (near == k)
            img[y[m], x[m]] = 220 if same else 160 + 60 * k
        vs.append(dict(img=img, K=v.K, T=v.T, w=W, h=H, valid=np.ones((H, W), bool), scene_depth=d.astype(np.float32), plate=True))
    assert hollow.whole(_Sam(), s, vs) is same


def test_what_no_picture_shows_is_the_depths_to_decide(monkeypatch):
    parts, shown = [SimpleNamespace(id=0), SimpleNamespace(id=1)], set()
    monkeypatch.setattr(ob, "prompts", lambda seeds, *a, **k: {s.id: None for s in seeds if s.id in shown})
    view = dict(plate=True, K=None, T=None, w=1, h=1, scene_depth=None, valid=True)
    assert hollow.whole(None, parts, [view])
    shown.add(1)            # a picture that shows only one of them says nothing about two
    assert not hollow.whole(None, parts, [view])


def test_a_table_full_of_things_costs_no_search(one_thing, monkeypatch):
    """Solid tops are no walls, and walls of one rim are equally high: 15 things leave few groups to look at."""
    tried, ring = [], hollow.ring
    monkeypatch.setattr(hollow, "ring", lambda *a, **k: (tried.append(1), ring(*a, **k))[1])
    V = [block(.02, .02, .03 + .012 * (k % 5), (.07 * (k % 5) - .14, .09 * (k // 5) - .09)) for k in range(15)]
    s, found = find(look(V))
    assert len(s) >= 12 and found == [] and len(tried) < 60


def test_a_cable_loop_in_the_air_is_no_rim(one_thing):
    """A thick cable's ring 60 mm over the table: tops at one level, all round, the table seen through it. No wall under it."""
    V, F = lathe([(rounded(a, a), z) for a, z in ((.070, .056), (.070, .060), (.050, .060), (.050, .056), (.070, .056))])
    views = look([(V, F[48:-48]), block(.012, .012, .056, (.060, 0))])          # its end goes down to the table
    s, found = find(views)
    s = [a for a in s if a.height > 0.05]
    assert s and found == [] and hollow.ring(s, points(views))[1]["why"] == "no wall under its rim"


def arm(meshes, lower=0.0):
    """The arm's pictures from above of the meshes (armdepth.keep), their poses some mm wrong; lower: a rim reads so much too low in half of them."""
    global EYES
    kept, EYES = EYES, [(x, y, 0.38) for x in (-0.09, -0.03, 0.03, 0.09) for y in (-0.06, 0.06)]
    try:
        views = look(meshes, lambda v, d, of, X: np.where((X[..., 2] > 0.08) & (v.name in ("cam0", "cam2", "cam4", "cam6")), d + lower, d))
    finally:
        EYES = kept
    out = []
    for k, (v, d) in enumerate(views):
        M = v.T.copy()
        M[2, 3] += 0.004 * (-1) ** k
        out.append((M, d))
    return K, out


def dark(v, d, of, X):
    """No depth inside a thing."""
    return np.where((of == 0) & (np.linalg.norm(X[..., :2], axis=2) < 0.0385) & (X[..., 2] < 0.088), 0, d)


def test_the_arm_looks_into_what_the_fixed_cameras_do_not(one_thing):
    views = look([mug()], dark)
    s, walls = seeds(views)
    assert find(views)[1] == []
    kept = arm([mug()])
    (parts, r), = hollow.find(s + walls, points(views), None, [], log=lambda *a: None, arm=kept)
    one = hollow.join(parts, r)
    said = {}
    for k, a in (("alone", None), ("arm", kept)):
        said[k] = dict(accepted=False, keep="hull", hull=lathe([(rounded(.041, .041), 0), (rounded(.041, .041), .09)]))
        hollow.finish(one, said[k], points(views), lambda c: {n: dict(err_mm=5.0) for n in c}, arm=a)
    assert volume(*said["alone"]["hull"]) > 0.95 * np.pi * .041 ** 2 * .09 and said["alone"].get("why") is None
    assert said["arm"]["why"] == "open at the top" and volume(*said["arm"]["hull"]) < 0.5 * np.pi * .041 ** 2 * .09


def test_a_dark_lid_is_no_opening_for_the_arm_either(one_thing):
    lid = block(.045, .045, .06)
    views = look([lid], lambda v, d, of, X: np.where((of == 0) & (abs(X[..., :2]).max(-1) < 0.03) & (X[..., 2] > 0.05), 0, d))
    s, walls = seeds(views)
    assert s and hollow.find(s + walls, points(views), None, [], log=lambda *a: None, arm=arm([lid])) == []


def test_the_rim_is_as_high_as_the_arms_better_pictures_say():
    views = look([mug()], lambda v, d, of, X: np.where((of == 0) & (X[..., 2] > 0.083), 0, d))     # the fixed cameras miss its top
    s, walls = seeds(views)
    r = hollow.Ring(np.c_[rounded(.041, .041), np.full(48, .083)], PLANE, 0.083)
    top = hollow.arm_top(r, hollow.arm_looks(arm([mug()], lower=0.008), r))
    assert abs(top - 0.09) < 0.0015


@pytest.mark.parametrize("new, old, takes", [
    (([1, .8], [.95], [.9, .8]), ([1, .8], [.95], [.6, .5]), True),      # the arm holds it, the depth as much
    (([1, .8], [.95], [.9, .8]), ([1, .8], [.95], [.9, .9]), False),     # the arm holds what is there better
    (([1, .8], [.95], [.5, .5]), ([1, .8], [.95], [.3, .3]), False),     # ... or neither of the two
    (([1, .8], [.50], [.9, .8]), ([1, .8], [.80], [.6, .3]), False),     # a fixed camera's depth speaks against it
    (([.3, .2], [.95], [.9, .8]), ([1, .9], [.95], [.8, .8]), False),    # ... or their outlines, by more than the arm for it
    (([1, .8], [], [.9, .8]), ([1, .8], [], [.6, .5]), True)])           # no fixed camera has its depth
def test_the_arms_turned_body_is_taken_where_nothing_speaks_against_it(new, old, takes):
    assert hollow.by_arm([np.array(x) for x in new], [np.array(x) for x in old]) == takes


def test_a_wall_that_only_the_arm_sees_bears_the_rim(one_thing):
    """The fixed cameras' depth has the thin rim alone: the arm's pictures show the wall under it."""
    s, few = seeds(look([mug()]))[0], points(look([mug()], lambda v, d, of, X: np.where((of == 0) & (X[..., 2] < 0.080), 0, d)))
    assert hollow.ring(s, few)[1]["why"] == "no wall under its rim"
    assert hollow.ring(s, few, arm=arm([mug()]))[1]["why"] == ""


def test_one_seed_smeared_shut_on_top_is_looked_at(one_thing, monkeypatch):
    views = look([mug()])
    one = hollow.join(*find(views)[1][0])
    monkeypatch.setattr(hollow, "narrow_top", lambda s: False)
    assert len(hollow.find([one], points(views), None, [], log=lambda *a: None)) == 1


@pytest.mark.parametrize("above, want", [(0.003, 0.093), (0.011, 0.095), (0.040, 0.095)])
def test_an_outside_far_above_the_rim_ends_at_it(above, want):
    views = look([mug()])
    r = hollow.Ring(np.c_[rounded(.041, .041), np.full(48, .09)], PLANE, 0.09)
    mesh, text = hollow.open_up(block(.041, .041, .09 + above), r, points(views))
    assert mesh is not None and abs(mesh[0][:, 2].max() - want) < 0.001, text


@pytest.mark.parametrize("shape, iou, opened", [(3.0, 0.9, True), (7.0, 0.9, False), (3.0, 0.3, False)])
def test_a_refused_solid_is_no_outside(monkeypatch, shape, iou, opened):
    """What fitted the depth worse than the hull while closed, or not the outlines, is not taken for the outside of the open thing either."""
    views = look([mug()])
    s = SimpleNamespace(ring=hollow.Ring(np.c_[rounded(.041, .041), np.full(48, .09)], PLANE, 0.09), P=None)
    monkeypatch.setattr(hollow.heldout, "shape_mesh", lambda *a, **k: block(.041, .041, .09))
    r = dict(accepted=False, keep="hull", res={1: 1}, hyp=None, hull=block(.05, .05, .09),
             depth_check=dict(shape=dict(err_mm=shape), hull=dict(err_mm=5.0)), fixed_iou=dict(shape=dict(left=0.95, right=iou)))
    hollow.finish(s, r, points(views), lambda c: {k: dict(err_mm=2.0 if k == "the fitted solid" else 6.0 + 4 * (k == "filled")) for k in c})
    assert ("the fitted solid" in r["describe"]) == opened
