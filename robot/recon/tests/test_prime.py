"""The fits' compiled kernels are all made before the first scan (prim.prime), and none of them from a scene's shapes."""
import numpy as np
import pytest
import torch

from synth import Scene, TABLE_Z
from teleop_recon import device, heldout, prim

from test_fit_heldout import _views, _entries


@pytest.fixture
def asked(monkeypatch):
    """What the compiled functions are called with, as far as torch.compile makes a kernel of its own for it."""
    said = set()

    def kind(a):
        assert a.is_contiguous() and not a._is_view(), "a kernel of its own for this layout"
        return tuple(min(n, 2) for n in a.shape), a.requires_grad

    def spy(name):
        fn = getattr(prim, name)
        monkeypatch.setattr(prim, name, lambda *a: said.add((name, torch.is_grad_enabled(), *map(kind, a))) or fn(*a))
    spy("_SDF")
    spy("_NEAREST")
    return said


def test_a_fit_asks_for_no_kernel_that_the_primer_has_not_made(asked):
    prim._calls()
    made = set(asked)
    asked.clear()
    sil, dep = _entries(_views(Scene(), extra=[(0.43, 0.0, 0.45), (0.30, 0.1, 0.40), (0.50, -0.1, 0.42)]), "box")
    for v, *_ in sil[-3:]:              # these are the arm camera's: each outline has a shift of its own
        v.group = "wrist"
    dep = [x for x in dep if x[0].group != "wrist"]
    Tbp = np.eye(4)
    Tbp[2, 3] = TABLE_Z
    V, _ = Scene().objects["box"]
    cfg = dict(iters=20, sil_rays=400, free_rays=300, yaw_restarts=(0.0, 45.0))
    heldout.fit_and_test("box", sil, dep, Tbp, V[V[:, 2] > TABLE_Z + 0.04], "wrist+fixed", cfg=cfg, log=lambda *a: None)
    for k in ("lay", "sq"):             # one kind of shape from one start
        prim.Fitter(dict(cfg, kinds=(k,), yaw_restarts=(0.0,), cyl=False, iters=2)).fit(sil[:2], dep[:2], Tbp, log=lambda *a: None)
    text = lambda x: "\n".join(map(str, sorted(x, key=str)))
    assert not asked - made, "not made:\n" + text(asked - made)
    assert not made - asked, "made for nothing:\n" + text(made - asked)
