"""Inputs a fit has nothing to read for: a part of the loss missing, and an object without any depth."""
from types import SimpleNamespace

import numpy as np
import pytest

from synth import Scene, TABLE_Z
from teleop_recon import build, heldout, hull
from teleop_recon.prim import Fitter
from test_fit_heldout import CFG, _entries, _views

TBP = np.eye(4)
TBP[2, 3] = TABLE_Z


@pytest.mark.parametrize("missing", ["depth points", "silhouettes"])
def test_a_fit_without_a_part_of_its_loss_finishes(missing):
    """Depth that sees the table through the object (glass, black) leaves no point above it: no depth term, so the
    depth bias has no gradient. No silhouette leaves the pixel offsets without one."""
    s = Scene()
    views = _views(s)
    sil, dep = _entries(views, "box")
    if missing == "depth points":
        del s.objects["box"]
        dep = [(v, d, m, d > 0) for (v, d, *_), (_, _, m, _) in zip(_views(s), dep)]
    else:
        sil = []
    fit = Fitter(dict(CFG, iters=20, shift_search=False))
    res = fit.fit(sil, dep, TBP, log=lambda *a: None, init=(0.42, 0.10, 0.4, 0.06, 0.04, 0.05))
    assert (fit.last["dpts"].n == 0) == (missing == "depth points")
    assert np.isfinite(res["loss"]).all() and np.isfinite(res["raw"]).all()


def test_an_object_without_depth_keeps_its_hull_and_is_no_failed_fit(monkeypatch):
    """Masks, but no clean depth point in any of them: the hull, with a plain reason and no warning. The object beside it
    has depth, and its fit's error stays as loud as ever."""
    s = Scene()
    sil, dep = _entries(_views(s), "box")
    none = [(v, d, m, np.zeros_like(c)) for v, d, m, c in dep]
    lines = []
    b = object.__new__(build.Build)
    b.seeds = [SimpleNamespace(id=i, P=np.zeros((5, 3)), core=np.ones(5, bool), platform=True) for i in (2, 3)]
    b.seed, b.mode, b.log, b.warnings = 0, "fixed", lines.append, []
    b.fit_last = lambda *a: None         # the last try for a raw surface: test_lasttry.py
    b.fit_inputs = lambda o: (sil, none if o.id == 2 else dep, TBP)
    b.measured_mesh = lambda o: s.objects["jar"]
    b.depth_judge = lambda o: (lambda alts: {})
    monkeypatch.setattr(hull, "carve", lambda *a, **k: s.objects["box"])
    real = heldout.fit_and_test

    def fit_and_test(name, *a, **k):
        if name == "object_3":
            raise ValueError("something else")
        return real(name, *a, **k)
    monkeypatch.setattr(heldout, "fit_and_test", fit_and_test)
    b.fit()
    r = b.results[2]
    assert r["keep"] == "hull" and r["accepted"] is False
    assert r["why"] == "no depth points inside its masks: no shape fitted, kept hull"
    assert "[object_2] " + r["why"] in lines
    assert b.results[3]["why"].startswith("fit error: ValueError: something else; kept ")
    assert b.warnings == ["[object_3] " + b.results[3]["why"]]
