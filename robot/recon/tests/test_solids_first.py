"""Objects whose outline has a dent no single shape has: their solids are tried before a box is fitted, after all other
objects; where the build has fit workers, in those from the start of the fits. The result is the same."""
import multiprocessing
import os
import time
from types import SimpleNamespace

import numpy as np
import pytest

from synth import Scene
from test_hull import _entries, _seed, _views
from teleop_recon import build, fitpool, heldout, hull, lasttry, solids
from teleop_recon.prim import PinView

MESH = np.zeros((3, 3)), np.zeros((1, 3), int)
REFUSED = "ball 5.0 mm, set +0.0 mm; refused"


def outline(what, group="left"):
    """(view, mask, ignore) of a box or a T; "hidden": the T's dent is behind something; "large": a T twice as large."""
    m = np.zeros((60, 60), bool)
    m[10:50, 10:50] = True
    full = m.copy()
    if what != "box":
        m[22:50, 10:24] = m[22:50, 36:50] = False
    m, full = (np.kron(x, np.ones((1 + (what == "large"),) * 2, bool)) for x in (m, full))
    return SimpleNamespace(group=group.split()[0], name=f"{group} plate"), m, full & ~m & (what == "hidden")


def union(mesh, sil, dep, plane, carve, screen, high=None):
    """Stands in for solids.fit_and_screen, here and in a worker: a mesh that tells which object it was asked for."""
    return (None, REFUSED, [], None) if plane[1] < 0 else ((mesh[0] + plane[1], mesh[1]), "ball 5.0 mm, set", screen(), None)


def union_dies(*a):
    if multiprocessing.parent_process() is not None:
        os._exit(3)
    return union(*a)


def sends(monkeypatch):
    """The list of what is sent to the fit workers. One that is to die there has begun before the build goes on: what no
    worker has begun, the build takes back and does itself, and nobody dies."""
    sent, submit = [], fitpool.submit

    def send(*a):
        sent.append(a)
        fut = submit(*a)
        while a[1] is union_dies and not (fut.running() or fut.done()):
            time.sleep(0.01)
        return fut
    monkeypatch.setattr(fitpool, "submit", send)
    return sent


def screen(name, sil, *a):
    """Stands in for heldout.screen_alone, here and in a worker."""
    return [dict(view=f"a wrist view of {name}", iou=0.4)]


def fit(monkeypatch, *objects, fit_union=union, views=2, colour_only=False):
    """(results, what ran in which order, warnings) of objects 1, 2, ...: (outline, height of its plane; < 0: refused).
    views: how many outlines each has, the third and more the arm camera's."""
    b, ran = object.__new__(build.Build), []
    b.median_depth = {}                                 # no camera to see an inside: no dish
    b.seeds = [SimpleNamespace(id=i + 1, P=np.zeros((5, 3)), core=np.ones(5, bool), platform=False, height=0.0,
                               colour_only=colour_only, plane=(np.array([0.0, 0, 1]), d))
               for i, (_, d) in enumerate(objects)]
    b.seed, b.mode, b.log, b.warnings = 0, "fixed", lambda line: ran.append(line) if "solids" in line else None, []
    b.fit_last = lambda *a: None         # the last try for a raw surface: test_lasttry.py
    monkeypatch.setattr(lasttry, "begin", lambda *a: None)
    cams = (("left", "right") + tuple(f"wrist {i}" for i in range(views)))[:views]
    b.fit_inputs = lambda s: ([outline(objects[s.id - 1][0], g) for g in cams],
                              [(None, None, np.ones((1, 1), bool), np.ones((1, 1), bool))], np.eye(4))
    b._hull = lambda s, *a, log=None, ahead=None: ran.append(f"hull {s.id}") or MESH
    b.measured_mesh, b.depth_judge = lambda s: MESH, lambda s: (lambda alts: {})
    monkeypatch.setattr(solids, "fit_and_screen", fit_union)
    monkeypatch.setattr(heldout, "fixed_ious", lambda V, F, sil: {"left": 0.9})
    monkeypatch.setattr(heldout, "screen_alone", screen)
    monkeypatch.setattr(heldout, "fit_and_test", lambda name, *a, loo=None, **k: ran.append(
        f"box {name[-1]}" + "".join(f" {f.result()[0]}" for f in (loo or {}).values())) or
                        dict(res={}, accepted=False, keep="hull", why="no box", screened=[]))
    monkeypatch.setattr(build, "describe", lambda res: "box")
    b.fit()
    return b.results, ran, b.warnings


def test_a_dent_is_background_that_was_seen():
    assert build.dent([outline("box"), outline("t", "wrist")]) == 0
    assert build.dent([outline("hidden")]) == 0
    assert build.dent([outline("box"), outline("t")]) > 0.4


@pytest.mark.parametrize("views", [2, 4])
def test_a_dented_outline_goes_to_the_solids_first_and_after_all_others(monkeypatch, views):
    got, ran, _ = fit(monkeypatch, ("t", 0.1), ("box", 0.2), views=views)
    assert [x for x in ran if x[:3] in ("hul", "box")] == ["hull 1", "hull 2", "box 2"]
    assert "a dent of 0." in ran[1] and "solids first" in ran[1] and "solids taken" in ran[-1], ran
    assert got[1]["keep"] == "hull" and got[1]["union"] and (got[1]["hull"][0] == 0.1).all()
    assert not got[1]["accepted"] and "Tbp" in got[1] and got[1]["describe"] == "ball 5.0 mm"


def test_a_box_goes_the_old_way(monkeypatch):
    for what, views in (("box", 2), ("hidden", 2), ("box", 4)):
        got, ran, _ = fit(monkeypatch, (what, 0.1), views=views)
        assert [x[:3] for x in ran] == ["hul", "box", "[ob"] and got[1]["union"], ran


def test_the_arm_frames_a_box_fit_screens_out_are_so_without_one(monkeypatch):
    got, _, _ = fit(monkeypatch, ("t", 0.1), ("box", 0.1), ("t", -0.1), views=4)
    assert [got[i]["screened"] for i in got] == [[dict(view="a wrist view of object_1", iou=0.4)], [], []]
    assert fit(monkeypatch, ("t", 0.1))[0][1]["screened"] == []         # a re-scan's: as before


def test_screened_twois_what_the_box_fit_screens_out():
    s = Scene()
    sil, dep = _entries(_views(s, [(0.05, 0.55, 0.25), (0.05, -0.55, 0.25), (0.85, 0.0, 0.30)]), "box")

    def view(v, name, group):
        return PinView(name, group, v.K, v.T, v.w, v.h)

    sil = [(view(v, g, g), m, i) for (v, m, i), g in zip(sil, ("left", "right", "wrist"))]
    bad = view(sil[2][0], "bad", "wrist"), np.roll(sil[2][1], 60, 1), sil[2][2]
    P, Tbp = _seed(s, "box").P, np.eye(4)
    Tbp[2, 3] = -0.19                       # the table's height
    t = heldout.fit_and_test("o", sil + [bad], dep, Tbp, P, "fixed", log=lambda line: None)
    assert [d["view"] for d in t["screened"]] == ["bad"]
    assert heldout.screen_alone("o", sil + [bad], dep, Tbp, P) == t["screened"]
    assert heldout.screen_alone("o", sil + [bad], [], Tbp, P) == []


@pytest.mark.parametrize("views", [2, 4])
def test_refused_a_box_is_fitted_and_nothing_is_searched_twice(monkeypatch, views):
    got, ran, _ = fit(monkeypatch, ("t", -0.1), views=views)
    assert ran[0] == "hull 1" and "solids refused" in ran[2] and ran[3:] == ["box 1"], ran
    assert got[1]["why"] == "no box" and got[1]["solids"] == REFUSED and (got[1]["hull"][0] == 0).all()


@pytest.mark.parametrize("fit_union", [union, union_dies])
def test_a_fit_worker_gives_the_same_and_one_that_dies_costs_a_warning(monkeypatch, fit_union):
    alone, _, _ = fit(monkeypatch, ("t", 0.1), ("t", 0.2), ("t", 0.3))
    fitpool.start(1, log=lambda m: None)
    try:
        sent = sends(monkeypatch)
        got, _, warned = fit(monkeypatch, ("t", 0.1), ("t", 0.2), ("t", 0.3), fit_union=fit_union)
    finally:
        fitpool.shutdown()
    assert [a[:2] for a in sent] == [(i, fit_union) for i in range(3)]      # the build does what the worker has not begun
    same(alone, got, warned, fit_union)


def same(alone, got, warned, fit_union):
    for i in alone:
        assert (alone[i]["hull"][0] == got[i]["hull"][0]).all() and alone[i]["solids"] == got[i]["solids"]
        assert alone[i].get("screened") == got[i].get("screened")
    assert bool(warned) == (fit_union is union_dies) and len(warned) <= len(got), warned
    assert all("BrokenProcessPool" in w and "the solids ran in the build" in w for w in warned)


@pytest.mark.parametrize("fit_union", [union, union_dies])
def test_with_four_outlines_a_fit_worker_has_the_solids_before_any_other_fit(monkeypatch, fit_union):
    objects = ("box", 0.3), ("t", 0.1), ("t", -0.2)
    alone, _, _ = fit(monkeypatch, *objects, views=4)
    fitpool.start(2, log=lambda m: None)
    try:
        sent = sends(monkeypatch)
        got, ran, warned = fit(monkeypatch, *objects, fit_union=fit_union, views=4)
    finally:
        fitpool.shutdown()
    assert [a[:2] for a in sent] == [(1, hull.carve_said), (0, fit_union), (1, fit_union)] and list(got) == [1, 2, 3]
    assert [x for x in ran if x[:3] in ("hul", "box")] == ["hull 2", "hull 3", "hull 1", "box 1", "box 3"], ran
    same(alone, got, warned, fit_union)


def left_out(name, *a):
    return f"without {a[-1]}"


def test_the_fit_workers_have_all_they_can_do_before_any_fit_here_in_the_order_it_is_wanted(monkeypatch):
    """A box's hull is wanted before its left-out fits. The largest dented outline is first: its solids are the longest
    piece of all, and behind another one everything here would wait for them alone."""
    objects = ("t", 0.1), ("box", 0.3), ("large", 0.2), ("box", 0.4)
    alone, _, _ = fit(monkeypatch, *objects)
    monkeypatch.setattr(heldout, "without", left_out)
    fitpool.start(1, log=lambda m: None)
    try:
        sent, submit = [], fitpool.submit
        monkeypatch.setattr(fitpool, "submit", lambda *a: sent.append((a[1].__name__, a[0])) or submit(*a))
        got, ran, warned = fit(monkeypatch, *objects)
    finally:
        fitpool.shutdown()
    two = [("left_out", 0), ("left_out", 1)]
    assert sent == [("carve_said", 2), *two, ("carve_said", 1), *two, ("union", 0), ("union", 1)], sent
    assert [x for x in ran if x[:3] in ("hul", "box")] == [
        "hull 3", "hull 1", "hull 2", "box 2 without left without right", "hull 4", "box 4 without left without right"]
    same(alone, got, warned, union)


def said_there(seed, sil, dep, sdepth, name):
    """Stands in for hull.carve_said, here and in a worker."""
    return (np.full((3, 3), seed.id), MESH[1]), [f"[{name}] hull: " + ("there" if multiprocessing.parent_process() else "here")]


def said_dies(*a):
    if multiprocessing.parent_process() is not None:
        os._exit(3)
    return said_there(*a)


@pytest.mark.parametrize("carve", [said_there, said_dies])
def test_a_fit_worker_has_the_hulls_and_one_that_dies_costs_one_new_pool(monkeypatch, carve):
    """The largest object's comes last, and so does its fit here: its hull takes seconds."""
    b, lines, order, new = object.__new__(build.Build), [], [], []
    b.seeds = [SimpleNamespace(id=i, P=np.zeros((5, 3)), core=np.ones(5, bool), platform=False, height=0.0, plane=(np.array([0.0, 0, 1]), 0.1))
               for i in range(3)]
    grow = {0: 3, 1: 1, 2: 2}
    b.seed, b.mode, b.log, b.warnings = 0, "fixed", lines.append, []
    b.fit_last = lambda *a: None         # the last try for a raw surface: test_lasttry.py
    monkeypatch.setattr(lasttry, "begin", lambda *a: None)
    sil = {i: [(v, np.kron(m, np.ones((n, n), bool)), np.zeros((60 * n, 60 * n), bool)) for v, m, _ in (outline("box", g) for g in ("left", "right"))]
           for i, n in grow.items()}
    b.fit_inputs = lambda s: (sil[s.id], [(None, None, np.ones((1, 1), bool), np.ones((1, 1), bool))], np.eye(4))
    b.measured_mesh, b.depth_judge = lambda s: MESH, lambda s: (lambda alts: {})
    b.fit_solids = b.fit_turned = b.fit_dish = lambda *a: None
    monkeypatch.setattr(hull, "carve", lambda s, *a, log, name: (log(f"[{name}] hull: here"), (np.full((3, 3), s.id), MESH[1]))[1])
    monkeypatch.setattr(hull, "carve_said", carve)
    monkeypatch.setattr(heldout, "leave_out_ahead", lambda *a, **k: {})
    monkeypatch.setattr(heldout, "fixed_ious", lambda V, F, sil: {"left": 0.9})
    monkeypatch.setattr(heldout, "fit_and_test", lambda name, *a, **k: order.append(name[-1]) or dict(res={}, accepted=False, keep="hull", why=""))
    monkeypatch.setattr(build, "describe", lambda res: "box")
    fitpool.start(2, log=lambda m: None)
    try:
        broken = fitpool.broken
        monkeypatch.setattr(fitpool, "broken", lambda: new.append(1) or broken())
        b.fit()
    finally:
        fitpool.shutdown()
    assert order == ["1", "2", "0"] and [(b.results[i]["hull"][0] == i).all() for i in b.results] == [True] * 3
    where = [line[-5:] for line in lines if "hull: " in line]
    if carve is said_there:                                 # but for one that no worker had begun when the build wanted it
        assert "there" in where and not b.warnings and not new, (lines, b.warnings)
    else:
        assert where == [" here"] * 3 and len(new) <= 2 and all("the hull ran in the build" in w for w in b.warnings), (new, b.warnings)


def carve_there(carve):
    return carve({"cam0"})


def test_a_fit_worker_carves_the_hull_the_build_would():
    s = Scene()
    sil, dep = _entries(_views(s, [(0.05, 0.55, 0.25), (0.05, -0.55, 0.25), (0.85, 0.0, 0.30)]), "box")
    seed, b = _seed(s, "box"), object.__new__(build.Build)
    b.view_list = [dict(name=v.name, scene_depth=d) for v, d, *_ in dep]
    carve = b._solids_args(seed, dict(hull=None, Tbp=np.eye(4)), sil, dep)[4]
    assert set(carve.args[3]) == {v.name for v, *_ in dep}           # what is behind something is not background
    here, old = carve({"cam0"}), hull.carve(seed, sil[1:], dep[1:], {v.name: d for v, d, *_ in dep})
    fitpool.start(1, log=lambda m: None)
    try:
        there = fitpool.result(fitpool.submit(0, carve_there, carve))
        mesh, said = fitpool.result(fitpool.submit(0, hull.carve_said, seed, sil, dep, b._scene_depths(sil), "object_1"))
    finally:
        fitpool.shutdown()
    lines = []
    b.warn, seed.id = None, 1
    for x, y in zip(mesh, b._hull(seed, sil, dep, log=lines.append)):
        assert len(x) and np.array_equal(x, y)
    assert said == lines and len(said) == 1
    assert carve({"cam0", "cam1", "cam2"}) is None
    for a, b, c, whole in zip(here, there, old, carve(set())):
        assert len(a) and np.array_equal(a, b) and np.array_equal(a, c) and not np.array_equal(a, whole)
