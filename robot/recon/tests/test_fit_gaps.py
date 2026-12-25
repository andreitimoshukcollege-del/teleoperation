"""Inputs a fit has nothing to read for: a part of the loss missing, and an object without any depth."""
import numpy as np
import pytest

from synth import Scene, TABLE_Z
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
