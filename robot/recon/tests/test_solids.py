"""An object as a union of a few solids: a T is found and stands, and what the pictures do not hold is refused."""
import types

import cv2
import numpy as np
import pytest

from teleop_recon import build, heldout, raster, solids
from teleop_recon.geom import look_at
from teleop_recon.prim import PinView

K = np.array([[900.0, 0, 320], [0, 900, 240], [0, 0, 1]])
PLANE = np.array([0.0, 0, 1]), 0.0
EYES = [("left", (0.5, 0.45, 0.4)), ("right", (0.5, -0.45, 0.4))] + [
    ("wrist", (0.35 * np.cos(a), 0.35 * np.sin(a), z))
    for a, z in ((0.3, 0.3), (1.4, 0.2), (2.6, 0.3), (3.8, 0.2), (5.0, 0.3))]


def union(*boxes):
    """Upright boxes (centre, size), mm."""
    c, s = (np.array([b[i] for b in boxes], float) for i in (0, 1))
    return solids.Solids(c, s / 2, np.full(len(c), 0.5), np.tile(np.eye(3), (len(c), 1, 1)))


def ball(m, k):
    """m with its solid k a ball."""
    A = np.zeros((2, 6 * m.K))
    A[[0, 0, 1, 1], 6 * k + np.array([3, 4, 4, 5])], r = (1, -1, 1, -1), m.r.copy()
    r[k] = 0.995 * m.e[k, 0]
    return m.but(ball={k}, A=A, r=r)


NOWHERE = type("", (), dict(C=np.zeros(3)))
TT = ((0, 0, 45), (60, 12, 12)), ((0, 0, 20), (12, 12, 40))
T = union(*TT)


def scene(m, eyes=EYES, too_far=0.008):
    """The outlines of m, and the fixed cameras' depth of it, too_far (m) behind its surface; m's mesh; Looks."""
    M = solids.mesh_of(m, NOWHERE)
    sil, dep = [], []
    for i, (group, eye) in enumerate(eyes):
        v = PinView(f"{group} k{i}", group, K, look_at(np.array(eye), (0, 0, 0.025)), 640, 480)
        z = raster.render(*M, v.T, v.K, v.w, v.h)[0][0].cpu().numpy()
        sil.append((v, z > 0, np.zeros_like(z, bool)))
        if group != "wrist":
            dep.append((v, np.where(z > 0, z + too_far, 0).astype(np.float32), z > 0, z > 0))
    return sil, dep, M, solids.Looks(sil, dep, M, PLANE)


def fat(m, mm=4):
    """What a hull is like: m with something round it, here as a mesh for the start and for the comparison."""
    return solids.mesh_of(m.but(e=m.e + mm / 2), NOWHERE, 2.0)


def fit(monkeypatch, found, true=T, eyes=EYES, carve=None, hull=16, **k):
    """fit_union() of what the cameras see of `true`, were `found` what its search comes to (a list: each search's)."""
    sil, dep, _, _ = scene(true, eyes, **k)

    def solve(mesh, L, *a):
        out = [m.but(c=m.c - 1000 * L.C) for m in (found if isinstance(found, list) else [found])]
        for m in out:
            m.loss = 1.0
        return out
    monkeypatch.setattr(solids, "solve", solve)
    return solids.fit_union(fat(true), sil, dep, PLANE, carve or (lambda out: fat(true, hull)))


def test_a_t_is_found_and_stands():
    sil, dep, M, _ = scene(T)
    mesh, why = solids.fit_union(fat(T), sil, dep, PLANE, lambda out: fat(T, 16))        # a hull without a view
    assert mesh is not None, why
    size = np.ptp(mesh[0], axis=0) * 1000
    assert np.abs(size - (60, 12, 51)).max() < 2, (size, why)
    assert abs(mesh[0][:, 2].min()) < 2e-4, why


def test_a_ball_on_a_post_is_found_as_one():
    true = ball(union(((0, 0, 15), (14, 14, 30)), ((0, 0, 42), (36, 36, 36))), 1)
    sil, dep, M, L = scene(true)
    m, = solids.solve(fat(true), L)
    assert m.K == 2 and len(m.ball) == 1 and abs(2 * m.e[min(m.ball), 0] - 36) < 1, solids.describe(m)


def test_the_right_union_is_taken_and_a_wrong_one_refused(monkeypatch):
    monkeypatch.setattr(solids, "HELD", -1)
    mesh, why = fit(monkeypatch, T)
    assert mesh is not None, why
    foot = ((13, 0, 8), (18, 12, 16))
    for found, true in ((T, union(*TT, foot)), (union(*TT, foot), T)):      # a part is missing; a part too much
        mesh, why = fit(monkeypatch, found, true)
        assert mesh is None and "thickest patch" in why, why
        patch = float(why.split("thickest patch ")[1].split()[0])
        assert patch > solids.PATCH_MM + 2, why


def test_the_patch_is_as_thick_as_what_is_missing_and_a_neighbour_hides_it():
    foot = ((13, 0, 8), (18, 12, 16))
    sil, dep, M, L = scene(union(*TT, foot))
    bare = solids.mesh_of(T.but(c=T.c - 1000 * L.C), L)
    iou, mm, rim = solids.stray(bare, L, 0)
    assert 8 < mm < 17 and mm > solids.PATCH_MM and solids.stray(M, L, 0)[1] < 2
    v, mask, _ = L.sil[0]
    gone = mask & ~solids.heldout.silhouette(*bare, v)
    L.sil[0] = v, mask & ~gone, gone
    assert solids.stray(bare, L, 0)[1] < 2 and solids.stray(M, L, 0)[1] < 2


def lying(high=20):
    """A mallet on its side: a handle and a head, both high (mm)."""
    return union(((0, 0, high / 2), (120, 24, high)), ((60, 0, high / 2), (30, 70, high)))


@pytest.mark.parametrize("high, top", [(None, 17), (0.020, 20), (0.030, 17)])
def test_the_arms_depth_sets_the_height_and_no_outline_need_hold_it(monkeypatch, high, top):
    """The outlines' height is 3 mm low; one that is 13 mm off is another surface's."""
    monkeypatch.setattr(solids, "HELD", -1)
    sil, dep, _, L = scene(lying())
    asked, judged, held = [], [], solids.held
    monkeypatch.setattr(solids, "held", lambda m, L, known=(): asked.append((m, known)) or held(m, L, known))
    monkeypatch.setattr(solids, "judge", lambda m, *a: judged.append(m) or (True, ""))
    monkeypatch.setattr(solids, "solve", lambda mesh, L, *a: [lying(17).but(c=lying(17).c - 1000 * L.C)])
    solids.fit_union(fat(lying()), sil, dep, PLANE, lambda out: fat(lying()), high=high)
    ((m, known),), (n,) = asked, judged
    tops = lambda m: m.c[:, 2] + 1000 * L.C[2] + m.e[:, 2]
    assert abs(tops(n) - top).max() < 0.05 and abs(n.lowest(L)) < 0.05
    assert abs(tops(m) - 17).max() < 0.05         # what the outlines hold is asked where they fit best
    assert known == ((5, 11) if top == 20 else ())


def test_a_size_known_by_other_means_is_not_asked_of_the_outlines():
    *_, L = scene(lying())
    m = lying().but(c=lying().c - 1000 * L.C)
    every = {3, 4, 5, 9, 10, 11}
    assert [round(float(solids.held(m, L, tuple(every - {i}))[0])) for i in (3, 5, 10)] == [120, 20, 70]


@pytest.mark.parametrize("what", ["PATCH_MM", "RIM_MM", "FORM_MM", "floor", "left-out views"])
def test_each_question_of_the_judge_refuses_alone(monkeypatch, what):
    """With all others answered yes; and with this one answered yes too, the same solids are taken."""
    limit = {k: getattr(solids, k) for k in ("PATCH_MM", "RIM_MM", "FORM_MM")}
    for k in limit:
        monkeypatch.setattr(solids, k, 99)
    monkeypatch.setattr(solids, "HELD", -1)
    found, true = T.but(e=T.e + 2.2) if what == "RIM_MM" else T, T
    if what == "PATCH_MM":
        true = union(*TT, ((13, 0, 8), (18, 12, 16)))
    if what == "FORM_MM":
        monkeypatch.setattr(solids, "form", lambda M, L, group: 1.0 + (np.ptp(M[0][:, 2]) < 0.054))
    hulls = [lambda out: fat(true, 40)] * 2
    if what == "left-out views":                                    # a hull that is right without a view as well
        found, hulls[1] = T.but(e=T.e + 1), lambda out: solids.mesh_of(T, NOWHERE)
    for strict in (False, True):
        if strict and what in limit:
            monkeypatch.setattr(solids, what, limit[what])
        if strict and what == "floor":
            monkeypatch.setattr(solids.heldout, "IOU_MIN", 0.999)
        mesh, why = fit(monkeypatch, found, true, carve=hulls[strict])
        assert "left-out" in why and (mesh is None) == strict, (strict, why)


def test_every_view_is_left_out_of_both_once(monkeypatch):
    refine, seen, left = solids.refine, [], []
    monkeypatch.setattr(solids, "refine", lambda ms, L, *a, drop=None, **k: (
        seen.append(drop), refine(ms, L, *a, drop=drop, **k))[1])
    fit(monkeypatch, T, carve=lambda out: left.append(len(out)) or fat(T, 16))
    drop = np.array([d for d in seen if d is not None][0])
    assert (drop.sum(0) == 1).all() and list(drop.sum(1)) == left, (drop, left)


def test_a_view_without_which_there_is_no_hull_counts_for_neither(monkeypatch):
    bad = lambda out: None if any("left" in n for n in out) else fat(T, 16)
    mesh, why = fit(monkeypatch, T, carve=bad)
    assert mesh is not None, why
    mesh, why = fit(monkeypatch, T, carve=lambda out: None if any("wrist" not in n for n in out) else fat(T, 16))
    assert mesh is None and "nothing to judge it by" in why, why


def test_what_hangs_in_the_air_is_refused(monkeypatch):
    for gap, n in ((5, 2), (2, 1)):                                     # a seam is closed, a gap is not
        m = union(TT[0], ((0, 0, 39 - gap - 17), (12, 12, 34)))
        assert solids.pieces(solids.mesh_of(m.but(group=[0, 0]), NOWHERE)[1]) == n
    mesh, why = fit(monkeypatch, union(*TT, ((40, 0, 6), (12, 12, 12))))
    assert mesh is None and "one piece" in why, why


def test_without_depth_or_with_few_outlines_nothing_is_taken(monkeypatch):
    sil, dep, M, _ = scene(T)
    monkeypatch.setattr(solids, "solve", lambda mesh, L, seeds, *a: [T.but(c=T.c - 1000 * L.C)] * len(seeds))
    mesh, why = solids.fit_union(fat(T), sil, [], PLANE, lambda out: fat(T, 16))
    assert mesh is None and "nothing to judge it by" in why, why
    mesh, why = solids.fit_union(fat(T), sil[1:4], dep, PLANE, None)                 # only one fixed camera
    assert mesh is None and "too few" in why, why


def test_two_outlines_without_depth_give_a_small_t_its_size(monkeypatch):
    """Blurred outlines: an edge rounded by 5 mm in a T some mm too large fits them as well as the sharp one. Its
    thickness and its bar's height, 4 mm apart, stay two sizes."""
    monkeypatch.setattr(solids, "SEARCHES", 2)
    t = union(((0, 0, 7.4), (50, 10.3, 14.7)), ((0, 0, 25), (15, 10.3, 50)))
    eyes = [("left", (0.6, 0.5, 0.5)), ("right", (0.6, -0.4, 0.4))]
    sil = [(v, cv2.GaussianBlur(m.astype(np.float32), (0, 0), 2) > 0.5, i) for v, m, i in scene(t, eyes)[0]]
    mesh, why = solids.fit_union(fat(t, 8), sil, [], PLANE, None)
    assert mesh is not None, why
    assert np.abs(np.ptp(mesh[0], axis=0) * 1000 - (50, 10.3, 50)).max() < 2, why


@pytest.mark.parametrize("depth", [True, False])
def test_only_without_depth_the_search_starts_upright_and_ties_no_sizes_3_mm_apart(monkeypatch, depth):
    sil, dep, _, _ = scene(T, EYES[:2])
    solve, starts, snap, ups, ties = solids.solve, solids.starts, solids.snap, [], []
    monkeypatch.setattr(solids, "SEARCHES", 1)
    monkeypatch.setattr(solids, "solve", lambda mesh, L, seeds, *a: solve(mesh, L, seeds, 0.05))
    monkeypatch.setattr(solids, "starts", lambda P, s, up=None: ups.append(up) or starts(P, s, up))
    monkeypatch.setattr(solids, "snap", lambda m, mm, *a: ties.append(mm) or snap(m, mm, *a))
    solids.fit_union(fat(T), sil, dep if depth else [], PLANE, None)
    assert ups and all((up is None) if depth else np.allclose(up, (0, 0, 1)) for up in ups)
    assert max(ties) == (3 if depth else 2)


def test_with_the_two_fixed_cameras_alone_a_t_is_found(monkeypatch):
    monkeypatch.setattr(solids, "SEARCHES", 2)                                  # for the processor's sake
    sil, dep, M, _ = scene(T, EYES[:2])
    mesh, why = solids.fit_union(fat(T), sil, dep, PLANE, None)
    assert mesh is not None, why
    size = np.ptp(mesh[0], axis=0) * 1000
    assert np.abs(size - (60, 12, 51)).max() < 3, (size, why)


@pytest.mark.parametrize("what", ["PATCH_MM", "RIM_MM", "APART_MM"])
def test_with_the_two_fixed_cameras_alone_the_hull_stays_where_they_do_not_hold_the_shape(monkeypatch, what):
    """Each question refuses alone; the last: a search that fits as well has found something else."""
    for k in ("PATCH_MM", "RIM_MM", "APART_MM"):
        monkeypatch.setattr(solids, k, 99 if k != what else getattr(solids, k))
    monkeypatch.setattr(solids, "RIVAL", 99)
    foot = union(*TT, ((13, 0, 8), (18, 12, 16)))
    found, true = {"PATCH_MM": ([T] * 2, foot), "RIM_MM": ([T.but(e=T.e + 2.2)] * 2, T),
                   "APART_MM": ([T, foot], T)}[what]
    mesh, why = fit(monkeypatch, found, true, EYES[:2])
    assert mesh is None and "thickest patch" in why, why
    monkeypatch.setattr(solids, what, 99)
    mesh, why = fit(monkeypatch, found, true, EYES[:2])
    assert mesh is not None, why


def test_with_the_two_fixed_cameras_alone_one_search_starts_from_the_largest_ball_in_the_hull(monkeypatch):
    """A body with four arms: the start has the body in its middle and a bar to the end of each arm."""
    a = np.radians(45)
    m = ball(union(((0, 0, 30), (36, 36, 36)), ((0, 0, 30), (76, 8, 8)), ((0, 0, 30), (76, 8, 8))), 0)
    for k, s in ((1, 1), (2, -1)):
        m.R[k] = cv2.Rodrigues(np.array([0, s * a, 0]))[0]
    G, seen = solids.grid(np.array([[-40.0, -20, 0], [40, 20, 60]]), 2.0).reshape(-1, 3), []
    P = G[m.distance(G) < 0]
    q = solids.inmost(P, -m.distance(P))
    assert np.linalg.norm(q.c[0] - (0, 0, 30)) < 3 and abs(q.e[0, 0] - 18) < 2, (q.c[0], q.e[0])
    ends = q.c[1:] + (q.c[1:] - q.c[0])
    for tip in m.c[1:, None] + m.R[1:, :, 0, None].mT * np.array([[-38.0], [38]]):
        assert np.linalg.norm(ends[:, None] - tip, axis=-1).min(0).max() < 7, (ends, tip)
    monkeypatch.setattr(solids, "solve", lambda mesh, L, seeds, *a: seen.extend(seeds) or [T])
    sil, dep, _, _ = scene(T, EYES[:2])
    solids.fit_union(fat(T), sil, dep, PLANE, None)
    assert None in seen and len(seen) == solids.SEARCHES + 1


def test_with_the_two_fixed_cameras_alone_a_sheet_as_thin_as_it_may_be_counts_for_nothing(monkeypatch):
    monkeypatch.setattr(solids, "RIVAL", 99)
    sheet = union(*TT, ((0, 0, 20), (50, 2 * solids.THIN_MM, 30)))
    mesh, why = fit(monkeypatch, [T, sheet], T, EYES[:2])
    assert mesh is not None and "0 of 0 other" in why, why
    mesh, why = fit(monkeypatch, [sheet] * 2, sheet, EYES[:2])
    assert mesh is None and "as thin as" in why, why


def test_a_view_left_out_takes_its_depth_with_it():
    sil, dep, M, L = scene(T)
    m, drop = T.but(c=T.c - 1000 * L.C), [np.arange(len(L.sil)) == 0]
    a = solids.refine([m], L, 20, drop=drop)[0]
    L.X[L.J == 0] += 7
    b, c = solids.refine([m], L, 20, drop=drop)[0], solids.refine([m], L, 20)[0]
    assert np.abs(a.c - b.c).max() < 1e-4 and np.abs(a.c - c.c).max() > 1e-2


def test_a_plain_box_and_a_size_not_held_are_refused(monkeypatch):
    box = union(((0, 0, 20), (60, 40, 40)))
    mesh, why = fit(monkeypatch, box, box)
    assert mesh is None and "single box" in why, why
    monkeypatch.setattr(solids, "held", lambda m, L, known=(): (12.0, 0.9 * solids.HELD))
    mesh, why = fit(monkeypatch, T)
    assert mesh is None and "do not hold" in why, why


def test_the_outline_of_a_box_seen_on_one_face():
    box = union(((0, 0, 20), (60, 60, 40)))
    _, _, M, L = scene(box, [("left", (0.5, 0.0, 0.02)), ("right", (0.02, 0.0, 0.6))])
    L.signs = solids.t32(solids.SIGNS)
    y, x = np.mgrid[:480, :640]
    P, one = solids.t32(np.stack([x, y], -1).reshape(-1, 2)), lambda *a: solids.t32(np.array(a, float))[None]
    P = P[None, None].expand(1, 2, -1, -1)
    d = solids.outlines(one(*(box.c - 1000 * L.C)), one(*box.e), one(*box.r), one(*box.R), one(np.eye(3)),
                        one(np.zeros((1, 3))), L, P)
    for k, (v, m, _) in enumerate(L.sil):
        got = (d[0, 0, k] < 0).cpu().numpy().reshape(480, 640)
        assert (got & m).sum() / (got | m).sum() > 0.97


def test_two_solids_that_only_just_meet_get_no_seam():
    step = union(((0, 0, 10), (60, 30, 20)), ((15, 0, 36), (30, 30, 30))).but(group=[0, 0], r=np.full(2, 2.0))
    seam = np.array([[29.0, 14, 20.5], [29, 0, 18.5], [15, 14, 20.5]])          # 1 mm between them, and round edges
    L = NOWHERE
    M = solids.mesh_of(step, L)
    assert step.distance(seam).max() > 0 and solids.away(M, L, seam, inside=True).all()
    assert np.abs(np.ptp(M[0], axis=0) * 1000 - (60, 30, 51)).max() < 0.3


def test_a_bar_that_meets_a_ball_does_not_come_out_behind_it():
    for ball_mm, bar in ((24, 16), (24, 23)):
        m = ball(union(((0, 0, 0), (ball_mm,) * 3), ((ball_mm / 2 + 20, 0, 0), (40, bar, bar))), 0).but(group=[0, 0])
        V = solids.mesh_of(m, NOWHERE)[0] * 1000
        assert V[:, 0].min() > -ball_mm / 2 - 0.3
        out = m.distance(V)
        assert out[V[:, 0] < 0].max() < 0.3, (ball_mm, bar)


def test_a_large_union_has_no_more_triangles_than_the_headset_can_draw():
    big = union(((0, 0, 36), (208, 217, 72)), ((0, 0, 90), (60, 60, 60)))
    V, F = solids.mesh_of(big, NOWHERE)
    assert len(F) < 60000 and np.abs(np.ptp(V, axis=0) * 1000 - (208, 217, 120)).max() < 0.3
    assert np.ptp(solids.mesh_of(T, NOWHERE)[0][:, 0]) * 1000 > 59.7 and len(solids.mesh_of(T, NOWHERE)[1]) > 8000


def test_far_from_what_it_stands_on_it_is_refused():
    sil, dep, M, _ = scene(T)
    mesh, why = solids.fit_union(fat(T), sil, dep, (PLANE[0], 0.012), lambda out: fat(T))
    assert mesh is None and "lowest point" in why, why


def test_a_size_that_no_outline_shows_is_not_held():
    box = union(((0, 0, 20), (60, 60, 40)))
    at = lambda m, L: solids.refine([m.but(c=m.c - 1000 * L.C)], L, 60, 0.8)[0]
    L = scene(box)[3]
    assert solids.HELD < solids.held(at(box, L), L)[1] < 1                       # and not: nothing was tried
    side = [(g, (0.6, y, 0.025)) for g, y in (("left", 0.03), ("right", -0.03), ("wrist", 0.0), ("wrist", 0.01))]
    L = scene(box, side)[3]                                                     # all from one side: how deep is it?
    size, share = solids.held(at(box, L), L)
    assert share < solids.HELD


@pytest.mark.parametrize("low", [0, 4.5])
def test_where_a_handle_ends_inside_the_head_says_nothing_about_its_sizes(low):
    """One mallet; its handle comes from the search flush with the head's far face, almost, half way in or only against
    it; and so when the handle is a little (1.5 mm) lower than the head, so that a rim of its end is never hidden."""
    mallet = lambda n: union(((60, 0, 15), (40, 80, 30)), ((n / 2 - 80, 0, 15 - low), (n, 24, 24)))
    L, at = scene(mallet(160))[3], lambda m, L: solids.refine([m.but(c=m.c - 1000 * L.C)], L, 60, 0.8)[0]
    got = [solids.held(at(mallet(n), L), L, (4, 5, 10, 11)) for n in (160, 157, 140, 122.5, 120)]
    size, share = np.array(got).T
    assert size == pytest.approx(np.full(5, 40), abs=1) and share.min() > 2 / 3 * share.max() > solids.HELD, got
    side = [(g, (0.6, y, 0.025)) for g, y in (("left", 0.03), ("right", -0.03), ("wrist", 0.0), ("wrist", 0.01))]
    L = scene(mallet(160), side)[3]                                             # all look along the handle
    for n in (160, 140):
        assert solids.held(at(mallet(n), L), L, (4, 5, 10, 11))[1] < solids.HELD


def test_the_depths_form_tells_a_missing_part_whatever_its_offset():
    _, _, M, L = scene(T)
    bar = solids.mesh_of(union(((0, 0, 45), (60, 12, 12))), NOWHERE)
    for group in ("left", "right"):
        assert solids.form(M, L, group) < 0.8
        assert solids.form(bar, L, group) > solids.form(M, L, group) + solids.FORM_MM
        # 2026-12-15: two fixed cameras that put the same things 8 mm apart
        aside = types.SimpleNamespace(C=L.C, J=L.J, D=L.D, depth=L.depth, X=L.X + np.array([5.0, -5.0, 3.0]))
        assert abs(solids.form(M, aside, group) - solids.form(M, L, group)) < 0.1
        assert solids.form(bar, aside, group) > solids.form(M, aside, group) + solids.FORM_MM


@pytest.mark.parametrize("got", ["taken", "refused", "error", "out of memory", "broken"])
def test_the_build_keeps_the_hull_unless_the_union_is_taken(monkeypatch, got):
    hull, mesh, said = ("V", "F"), ("V2", "F2"), []

    def fit_union(*a, **k):
        if got == "error":
            raise ValueError("no")
        if got in ("out of memory", "broken"):
            raise RuntimeError("CUDA out of memory" if got != "broken" else "CUDA error: an illegal memory access")
        return (mesh if got == "taken" else None), "ball 3.0 mm, set because"
    monkeypatch.setattr(solids, "fit_union", fit_union)
    b = object.__new__(build.Build)
    b.log, b.warn = said.append, lambda name, what: said.append(what)
    monkeypatch.setattr(heldout, "fixed_ious", lambda V, F, sil: {"left": 0.9})
    r = dict(hull=hull, describe="box", heldout=[1], sdf_med_m=1.0, fixed_iou={}, why="no box fits")
    if got == "broken":
        with pytest.raises(RuntimeError):
            b.fit_solids(type("", (), dict(id=3, plane=PLANE)), r, [], [])
        return
    b.fit_solids(type("", (), dict(id=3, plane=PLANE)), r, [], [])
    assert r["hull"] == (mesh if got == "taken" else hull) and bool(r.get("union")) == (got == "taken")
    assert "because" in said[0] if got in ("taken", "refused") else "kept the hull" in said[0]
    new = ("ball 3.0 mm", [], None, {"solids": {"left": 0.9}})
    assert (tuple(r[k] for k in ("describe", "heldout", "sdf_med_m", "fixed_iou")) == new) == (got == "taken")
    assert (r["why"] == "no box fits") == (got != "taken")


def test_the_build_asks_the_arms_depth_for_the_height_of_what_stands_in_the_hull():
    b, asked = object.__new__(build.Build), []
    b.arm_height = lambda s: lambda *a: asked.append(a) or (0.02, 0.001, 9)
    turn = np.eye(4)
    turn[:2, :2], turn[:3, 3] = [[0.8, -0.6], [0.6, 0.8]], (0.3, 0.1, 0.05)
    V, F = solids.mesh_of(union(((10, 0, 10), (120, 24, 20))), NOWHERE)
    r = dict(hull=(V @ turn[:3, :3].T + turn[:3, 3], F), Tbp=turn)
    assert b.hull_height(None, r) == 0.02
    T, a, b_, yaw, x, y = asked[0]
    side = (a, b_) if abs(np.cos(yaw)) > 0.7 else (b_, a)
    assert np.allclose(side, (0.06, 0.012), atol=1e-3) and np.allclose((x, y), (0.01, 0), atol=1e-3)
    b.arm_height = lambda s: None
    assert b.hull_height(None, r) is None
