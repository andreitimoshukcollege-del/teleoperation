"""A thing on a platform that only the pictures show: found where a body on the top fills a mask of each camera, a part
only where solids fit it."""
from types import SimpleNamespace

import numpy as np
import pytest
import torch

from test_solids import NOWHERE, union
from test_solids_first import fit
from teleop_recon import build, objects as ob, raster, solids, standing
from teleop_recon.geom import look_at

K = np.array([[900.0, 0, 320], [0, 900, 240], [0, 0, 1]])
TOP = 0.08
THING = union(((0, 0, 7.4), (50, 10, 15)), ((0, 0, 25), (15, 10, 50)))
PRINT = union(((40, 20, -1), (40, 30, 2)))


def views():
    return [dict(K=K, T=look_at(np.array(e), (0, 0, TOP)), w=640, h=480, valid=np.ones((480, 640), bool))
            for e in ((0.6, 0.5, 0.6), (0.6, -0.4, 0.5))]


def mask(v, m, at=(0, 0, TOP)):
    V, F = solids.mesh_of(m, NOWHERE)
    return raster.render(V + np.array(at), F, v["T"], v["K"], v["w"], v["h"])[0][0].cpu().numpy() > 0


def platform():
    g = 0.005
    P = np.stack(np.meshgrid(np.arange(-0.1, 0.1, g), np.arange(-0.1, 0.1, g), [TOP]), -1).reshape(-1, 3)
    ij = np.floor(P[:, :2] / g + 0.5).astype(int)
    cells = np.zeros(tuple(np.ptp(ij, 0) + 5), bool)
    cells[tuple((ij - ij.min(0) + 2).T)] = True
    return ob.Seed(2, P, (cells, ij.min(0) - 2), (np.array([0.0, 0, 1]), 0.0), g)


def test_a_thing_is_a_pair_a_print_and_a_reflection_are_none():
    vs, s, none = views(), platform(), [np.zeros((480, 640), bool)] * 2
    X, h = standing.grid(s, TOP, standing.VOXEL_M, np.arange(0.0015, 0.1, 0.003))
    masks = [[mask(v, PRINT), mask(v, THING)] for v in vs]
    (body, got, fill, flat), = standing.pairs(masks, vs, none, X, h)
    assert all((a == m[1]).all() for a, m in zip(got, masks)) and fill > 0.95 and flat < standing.BY_FLAT
    o = standing.seed(body, s, 7, TOP)
    assert o.colour_only and o.on is s and o.level == 1 and np.linalg.norm(o.centre[:2]) < 0.02
    glare = [[mask(vs[0], PRINT, (0, 0, TOP))], [mask(vs[1], PRINT, (-0.09, -0.06, TOP))]]
    assert not standing.pairs(glare, vs, none, X, h)


def test_the_margin_round_the_chassis_is_the_arms_and_goes_in_the_second_picture_only(monkeypatch):
    monkeypatch.setattr(build.rm, "tip_speed", lambda robot, joints, t: np.zeros(len(t)))
    monkeypatch.setattr(build.rm, "grow_px", lambda K, rob, spd: np.full(len(spd), 26))
    depth = lambda x: SimpleNamespace(depth=lambda q, T, K, w, h: torch.where(
        torch.arange(w) < x, 1.0, np.inf).expand(len(q), h, w).clone())
    cam = SimpleNamespace(color=SimpleNamespace(K=np.eye(3), w=100, h=4), T_color_base=lambda: np.eye(4))
    cf = SimpleNamespace(cam=cam, color_t=np.arange(5.0), name="still/left", T_color_base=lambda robot, ii: None,
                         color=lambda ii: [np.full((4, 100, 3), 90, np.uint8) for _ in ii], qc=np.zeros((5, 6)),
                         joints=None, t_color_used=0.0, crect=SimpleNamespace(inside=np.ones((4, 100), bool)))
    p = build.Build.plate_of(SimpleNamespace(robot=None, rr=depth(20), rr_base=depth(20), rr_arm=depth(0)), [cf])
    first = [int(np.argmax(v["valid"][0])) for v in (p, p["near"])]
    assert first[0] == 50 and first[1] == 20 + build.rm.BASE_PX
    assert (p["near"]["img"][:, first[1]:] == 90).all() and (p["img"][:, :50] == 0).all()


@pytest.mark.parametrize("height, keep", [(0.1, "hull"), (-0.1, "scene")])
def test_what_the_colour_alone_shows_is_solids_or_no_part(monkeypatch, height, keep):
    got, ran, _ = fit(monkeypatch, ("box", height), colour_only=True)
    assert got[1]["keep"] == keep and bool(got[1].get("union")) == (keep == "hull")
    assert not any(x.startswith("box") for x in ran)
