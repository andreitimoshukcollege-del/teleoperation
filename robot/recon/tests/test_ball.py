"""Balls (ball.py): seen from above one gets its full height; an egg, a cup, a bowl, a can and a block are none."""
from types import SimpleNamespace

import numpy as np
import pytest

import test_turned as tt
from teleop_recon import ball, build, heldout
from test_hollow import block, bowl, lathe, one_thing, rounded  # noqa: F401 (a fixture)


def taller(k):
    V, F = tt.ball()
    return V * [1, 1, k], F


def can(r=0.035, h=0.07):
    return lathe([(rounded(r, r), 0), (rounded(r, r), h)])


def cup():
    return lathe([(rounded(r, r), z) for r, z in ((.025, 0), (.033, .03), (.036, .08))])


def test_a_ball_from_above_gets_its_full_height_in_the_place_of_a_fitted_shape(monkeypatch):
    P, sil, dep, Tbp = tt.inputs([tt.ball()])
    monkeypatch.setattr(heldout, "shape_mesh", lambda *a, **k: taller(0.96))        # nearly right, so borne out too
    r = dict(accepted=True, res=1, hyp=1)
    build.Build.fit_turned(SimpleNamespace(log=print), SimpleNamespace(id=0, P=P), r, sil, dep, Tbp)
    assert r.get("union") and abs(tt.sizes(r["hull"][0]) - 70).max() < 0.7, r


@pytest.mark.parametrize("make", [lambda: taller(1.05), lambda: taller(0.95), lambda: taller(1.2), can, cup, lambda: block(.06, .06, .06)],
                         ids=["egg", "flat egg", "tall egg", "can", "cup", "block"])
def test_what_is_no_ball_keeps_its_own_shape(make):
    assert ball.found(*tt.inputs([make()])) is None


def test_its_mesh_is_closed_looks_outward_and_stands_on_its_plane():
    V, F = ball.mesh(np.array([0.1, 0.2, 0.035]), np.eye(4))
    a, b, c = V[F].transpose(1, 0, 2)
    assert np.isclose(np.einsum("ij,ij->i", np.cross(a, b), c).sum() / 6, 4 / 3 * np.pi * 0.035 ** 3, rtol=0.02)
    assert np.allclose(V.min(0), [0.065, 0.165, 0], atol=1e-9) and np.allclose(V.max(0), [0.135, 0.235, 0.07], atol=1e-9)
    edges = np.sort(np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]), 1)
    assert (np.unique(edges, axis=0, return_counts=True)[1] == 2).all()
