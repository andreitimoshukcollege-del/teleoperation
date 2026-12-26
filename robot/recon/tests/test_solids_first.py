"""Objects whose outline has a dent no single shape has: their solids are tried before a box is fitted, after all other
objects and two at a time where the build has a fit worker, with the same result."""
import multiprocessing
import os
from types import SimpleNamespace

import numpy as np
import pytest

from teleop_recon import build, fitpool, heldout, solids

MESH = np.zeros((3, 3)), np.zeros((1, 3), int)
REFUSED = "ball 5.0 mm, set +0.0 mm; refused"


def outline(what, group="left"):
    """(view, mask, ignore) of a box or a T; "hidden": the T's dent is behind something."""
    m = np.zeros((60, 60), bool)
    m[10:50, 10:50] = True
    full = m.copy()
    if what != "box":
        m[22:50, 10:24] = m[22:50, 36:50] = False
    return SimpleNamespace(group=group, name=f"{group} plate"), m, full & ~m & (what == "hidden")


def union(mesh, sil, dep, plane, carve):
    """Stands in for solids.fit_union, here and in a worker: a mesh that tells which object it was asked for."""
    return (None if plane[1] < 0 else (mesh[0] + plane[1], mesh[1])), REFUSED if plane[1] < 0 else "ball 5.0 mm, set"


def union_dies(*a):
    if multiprocessing.parent_process() is not None:
        os._exit(3)
    return union(*a)


def fit(monkeypatch, *objects, fit_union=union, views=2):
    """(results, what ran in which order, warnings) of objects 1, 2, ...: (outline, height of its plane; < 0: refused)."""
    b, ran = object.__new__(build.Build), []
    b.seeds = [SimpleNamespace(id=i + 1, P=np.zeros((5, 3)), core=np.ones(5, bool), platform=False,
                               plane=(np.array([0.0, 0, 1]), d)) for i, (_, d) in enumerate(objects)]
    b.seed, b.mode, b.log, b.warnings = 0, "fixed", lambda line: ran.append(line) if "solids" in line else None, []
    cams = (("left", "right") + ("wrist",) * views)[:views]
    b.fit_inputs = lambda s: ([outline(objects[s.id - 1][0], g) for g in cams],
                              [(None, None, np.ones((1, 1), bool), np.ones((1, 1), bool))], np.eye(4))
    b._hull = lambda s, *a, log=None: ran.append(f"hull {s.id}") or MESH
    b.measured_mesh, b.depth_judge = lambda s: MESH, lambda s: (lambda alts: {})
    monkeypatch.setattr(solids, "fit_union", fit_union)
    monkeypatch.setattr(heldout, "fixed_ious", lambda V, F, sil: {"left": 0.9})
    monkeypatch.setattr(heldout, "fit_and_test", lambda name, *a, **k: ran.append(f"box {name[-1]}") or
                        dict(res={}, accepted=False, keep="hull", why="no box"))
    monkeypatch.setattr(build, "describe", lambda res: "box")
    b.fit()
    return b.results, ran, b.warnings


def test_a_dent_is_background_that_was_seen():
    assert build.dent([outline("box"), outline("t", "wrist")]) == 0
    assert build.dent([outline("hidden")]) == 0
    assert build.dent([outline("box"), outline("t")]) > 0.4


def test_a_dented_outline_goes_to_the_solids_first_and_after_all_others(monkeypatch):
    got, ran, _ = fit(monkeypatch, ("t", 0.1), ("box", 0.2))
    assert [x for x in ran if x[:3] in ("hul", "box")] == ["hull 1", "hull 2", "box 2"]
    assert "a dent of 0." in ran[1] and "solids first" in ran[1] and "solids taken" in ran[-1], ran
    assert got[1]["keep"] == "hull" and got[1]["union"] and (got[1]["hull"][0] == 0.1).all()
    assert not got[1]["accepted"] and "Tbp" in got[1] and got[1]["describe"] == "ball 5.0 mm"


def test_a_box_and_an_object_of_four_outlines_go_the_old_way(monkeypatch):
    for what, views in (("box", 2), ("hidden", 2), ("t", 4)):
        got, ran, _ = fit(monkeypatch, (what, 0.1), views=views)
        assert [x[:3] for x in ran] == ["hul", "box", "[ob"] and got[1]["union"], ran


def test_refused_a_box_is_fitted_and_nothing_is_searched_twice(monkeypatch):
    got, ran, _ = fit(monkeypatch, ("t", -0.1))
    assert ran[0] == "hull 1" and "solids refused" in ran[2] and ran[3:] == ["box 1"], ran
    assert got[1]["why"] == "no box" and got[1]["solids"] == REFUSED and (got[1]["hull"][0] == 0).all()


@pytest.mark.parametrize("fit_union", [union, union_dies])
def test_a_fit_worker_gives_the_same_and_one_that_dies_costs_a_warning(monkeypatch, fit_union):
    alone, _, _ = fit(monkeypatch, ("t", 0.1), ("t", 0.2), ("t", 0.3))
    fitpool.start(1, log=lambda m: None)
    try:
        sent, submit = [], fitpool.submit
        monkeypatch.setattr(fitpool, "submit", lambda *a: sent.append(a) or submit(*a))
        got, _, warned = fit(monkeypatch, ("t", 0.1), ("t", 0.2), ("t", 0.3), fit_union=fit_union)
    finally:
        fitpool.shutdown()
    assert len(sent) == 1
    for i in alone:
        assert (alone[i]["hull"][0] == got[i]["hull"][0]).all() and alone[i]["solids"] == got[i]["solids"]
    assert len(warned) == (fit_union is union_dies), warned
    assert all("BrokenProcessPool" in w and "the solids ran in the build" in w for w in warned)
