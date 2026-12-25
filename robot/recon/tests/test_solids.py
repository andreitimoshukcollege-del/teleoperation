"""An object as a union of a few solids: a T is found and stands, and what the pictures do not hold is refused."""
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


T = union(((0, 0, 45), (60, 12, 12)), ((0, 0, 20), (12, 12, 40)))


def scene(m, eyes=EYES, too_far=0.008):
    """The outlines of m, and the fixed cameras' depth of it, too_far (m) behind its surface; m's mesh; Looks."""
    M = solids.mesh_of(m, type("", (), dict(C=np.zeros(3))))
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
    return solids.mesh_of(m.but(e=m.e + mm / 2), type("", (), dict(C=np.zeros(3))), 2.0)


def test_a_t_is_found_and_stands():
    sil, dep, M, _ = scene(T)
    mesh, why = solids.fit_union(fat(T), sil, dep, PLANE, lambda out: fat(T, 16))        # a hull without a view
    assert mesh is not None, why
    size = np.ptp(mesh[0], axis=0) * 1000
    assert np.abs(size - (60, 12, 51)).max() < 2, (size, why)
    assert abs(mesh[0][:, 2].min()) < 2e-4, why


def test_two_solids_that_only_just_meet_get_no_seam():
    step = union(((0, 0, 10), (60, 30, 20)), ((15, 0, 36), (30, 30, 30))).but(group=[0, 0], r=np.full(2, 2.0))
    seam = np.array([[29.0, 14, 20.5], [29, 0, 18.5], [15, 14, 20.5]])          # 1 mm between them, and round edges
    L = type("", (), dict(C=np.zeros(3)))
    M = solids.mesh_of(step, L)
    assert step.distance(seam).max() > 0 and solids.away(M, L, seam, inside=True).all()
    assert np.abs(np.ptp(M[0], axis=0) * 1000 - (60, 30, 51)).max() < 0.3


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


def test_the_depths_form_tells_a_missing_part_whatever_its_offset():
    _, _, M, L = scene(T)
    bar = solids.mesh_of(union(((0, 0, 45), (60, 12, 12))), type("", (), dict(C=np.zeros(3))))
    for group in ("left", "right"):
        assert solids.form(M, L, group) < 0.8
        assert solids.form(bar, L, group) > solids.form(M, L, group) + solids.FORM_MM


@pytest.mark.parametrize("got", ["taken", "refused", "error"])
def test_the_build_keeps_the_hull_unless_the_union_is_taken(monkeypatch, got):
    hull, mesh, said = ("V", "F"), ("V2", "F2"), []

    def fit_union(*a):
        if got == "error":
            raise ValueError("no")
        return (mesh if got == "taken" else None), "because"
    monkeypatch.setattr(solids, "fit_union", fit_union)
    b = object.__new__(build.Build)
    b.log, b.warn = said.append, lambda name, what: said.append(what)
    r = dict(hull=hull)
    b.fit_solids(type("", (), dict(id=3, plane=PLANE)), r, [], [])
    assert r["hull"] == (mesh if got == "taken" else hull) and bool(r.get("union")) == (got == "taken")
    assert "because" in said[0] if got != "error" else "kept the hull" in said[0]
