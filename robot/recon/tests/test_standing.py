"""A thing on a platform that only the pictures show: found where a body on the top fills a mask of each camera, a part
only where solids fit it."""
import contextlib
from types import SimpleNamespace

import numpy as np
import pytest
import torch

from test_solids import NOWHERE, union
from test_solids_first import fit
from teleop_recon import build, device, objects as ob, raster, solids, standing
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


@pytest.mark.parametrize("off, what", [((0, 0), "a large print"), ((-0.025, 0.02), "a glare that half meets")])
def test_a_large_flat_mask_or_a_half_filled_pair_is_no_thing(monkeypatch, off, what):
    """Each is refused by its own rule alone: with that rule off it is a thing."""
    vs, s, none = views(), platform(), [np.zeros((480, 640), bool)] * 2
    X, h = standing.grid(s, TOP, standing.VOXEL_M, np.arange(0.0015, 0.1, 0.003))
    big = union(((0, 0, -1), (70, 70, 2)))
    masks = [[mask(vs[0], big)], [mask(vs[1], big, (*off, TOP))]]
    assert not standing.pairs(masks, vs, none, X, h), what
    monkeypatch.setattr(standing, *(("BY_FLAT", 2.0) if off == (0, 0) else ("FILL", 0.0)))
    assert len(standing.pairs(masks, vs, none, X, h)) == 1


def row(n, pitch, angle):
    """The two cameras' masks of n equal prints in the top, in a row at angle to the line between the cameras."""
    a = np.radians(90 - angle)
    at = [(i - (n - 1) / 2) * pitch * np.array([np.cos(a), np.sin(a), 0]) + [0, 0, TOP] for i in range(n)]
    return [[mask(v, union(((0, 0, -1), (24, 24, 2))), q) for q in at] for v in views()]


@pytest.mark.parametrize("angle", [0, 5])
def test_a_row_of_equal_prints_is_no_thing(angle):
    s, none = platform(), [np.zeros((480, 640), bool)] * 2
    X, h = standing.grid(s, TOP, standing.VOXEL_M, np.arange(0.0015, 0.1, 0.003))
    assert not standing.pairs(row(4, 0.034, angle), views(), none, X, h)


def test_a_top_without_a_cell_has_no_things():
    v = views()
    assert standing.pairs([[np.ones((480, 640), bool)]] * 2, v, [np.zeros((480, 640), bool)] * 2, np.zeros((0, 3)), np.zeros(0)) == []


def finder(n):
    """A build with one platform, on which standing.pairs finds n things."""
    b, s = build.Build.__new__(build.Build), platform()
    s.platform, s.top_m = True, TOP
    b.warnings, b.log, b.said = [], lambda x: b.said.append(x), []
    b.view_list = [dict(v, plate=True, group=g, near={}) for g, v in zip(("left", "right"), views())]
    b.median_depth = {g: (SimpleNamespace(backproject=lambda x, y, z: np.zeros((len(x), 3))), np.zeros((9, 9))) for g in ("left", "right")}
    b.seeds, b.masks, b.stacks = [s], {}, []
    m = np.zeros((480, 640), bool)
    m[200:220, 300:320] = True
    return b, [(np.array([[0, 0, TOP], [0.01 * i, 0.01, TOP + 0.02]]), (m, m), 1 - i / 100, 0.0) for i in range(n)]


def test_a_platform_has_a_few_things_the_best_filled_first(monkeypatch):
    b, got = finder(standing.MOST + 2)
    monkeypatch.setattr(standing, "ask", lambda *a: [])
    monkeypatch.setattr(standing, "pairs", lambda *a: got)
    b.find_standing(None)
    assert len(b.seeds) == 1 + standing.MOST and [o.P[1, 0] for o in b.seeds[1:]] == [0.01 * i for i in range(standing.MOST)]
    assert sum("left out" in x for x in b.said) == 2


def test_a_new_step_that_raises_costs_only_what_it_adds(monkeypatch):
    """Each step of objects() that the scan can do without raises after it changed the seeds and the masks."""
    b, _ = finder(0)
    s, e = b.seeds[0], dict(view=dict(plate=False), mask=1)
    s.platform, ran = False, []

    def half(name):
        def step(self, sam, *_):
            ran.append(name)
            s.level, self.masks.setdefault(2, [dict(e)])[0]["sharp"] = 9, name        # the first step runs before there are masks
            self.seeds.append(None)
            self.stacks.append(None)
            self.masks.pop(2)
            raise ValueError(name)
        return step
    for name in ("join_hollow", "split_stacks", "split_touching", "find_standing", "settle_outlines"):
        monkeypatch.setattr(build.Build, name, half(name))
    for name in ("seed_depth", "drop_legs", "low_weight_points", "raw_points"):
        monkeypatch.setattr(build.Build, name, lambda self, *a: None)
    monkeypatch.setattr(build.Build, "_segment", lambda self, *a, **k: self.masks.setdefault(2, [e]))
    monkeypatch.setattr(build.Build, "robot_points", lambda self: np.zeros((1, 3)))
    monkeypatch.setattr(build.Build, "views", lambda self: [])
    monkeypatch.setattr(build, "Sam", lambda: SimpleNamespace(name="none"))
    monkeypatch.setattr(ob, "clusters", lambda *a, **k: [s])
    b.support, b.debug, b.V, b.plane, b.T = 1, None, np.zeros((1, 3)), s.plane, lambda name: contextlib.nullcontext()
    b.objects()
    assert "WARNING [stacks] ValueError: split_stacks; the scan goes on as before this step" in b.said
    assert ran == ["join_hollow", "split_stacks", "split_touching", "find_standing", "settle_outlines"] and len(b.warnings) == 5
    assert b.warnings[:2] == [f"[{k}] ValueError: {n}; the scan goes on as before this step"
                              for k, n in (("hollow things", "join_hollow"), ("stacks", "split_stacks"))]
    assert b.seeds == [s] and s.level != 9 and b.masks == {2: [e]} and "sharp" not in e and b.stacks == []


def test_a_broken_cuda_context_is_no_fallback():
    def step():
        raise RuntimeError("CUDA error: an illegal instruction")
    with pytest.raises(RuntimeError):
        device.optional("a step", step, lambda: None, None)


def test_an_outline_the_second_picture_gave_is_not_judged_in_the_first(monkeypatch):
    asked = []
    monkeypatch.setattr(build.twoviews, "settle", lambda sam, es, *a: asked.append(es))
    for colour_only in (True, False):
        s = SimpleNamespace(id=1, platform=False, colour_only=colour_only, level=1, plane=None, height=0.05)
        es = [dict(view=dict(plate=True), ok=True, mask=None) for _ in range(2)]
        build.Build.settle_outlines(SimpleNamespace(seeds=[s], masks={1: es}, neighbours=lambda s: [], log=None), None)
        assert len(asked) == (0 if colour_only else 1)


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


def test_beside_the_arm_the_wires_picture_has_what_keeps_its_colour(monkeypatch):
    monkeypatch.setattr(build.rm, "tip_speed", lambda robot, joints, t: np.zeros(len(t)))
    monkeypatch.setattr(build.rm, "grow_px", lambda K, rob, spd: np.full(len(spd), 26))
    depth = lambda x: SimpleNamespace(depth=lambda q, T, K, w, h: torch.where(
        torch.arange(w) < x, 1.0, np.inf).expand(len(q), h, w).clone())
    im = np.full((8, 4, 100, 3), 90, np.uint8)
    im[::2, :, 30:35] = 200                                                 # the arm's edge, now here and now gone
    cam = SimpleNamespace(color=SimpleNamespace(K=np.eye(3), w=100, h=4), T_color_base=lambda: np.eye(4))
    cf = SimpleNamespace(cam=cam, color_t=np.arange(8.0), name="still/left", T_color_base=lambda robot, ii: None,
                         color=lambda ii: [im[i] for i in ii], qc=np.zeros((8, 6)),
                         joints=None, t_color_used=0.0, crect=SimpleNamespace(inside=np.ones((4, 100), bool)))
    p = build.Build.plate_of(SimpleNamespace(robot=None, rr=depth(20), rr_base=depth(0), rr_arm=depth(20)), [cf])
    seen = np.arange(100) >= 20 + build.rm.EDGE_PX
    seen[30:35] = False
    assert (p["bare"]["valid"] == seen).all() and (p["bare"]["img"][:, seen] == 90).all()
    assert not p["near"]["valid"][:, :50].any() and not p["valid"][:, :50].any()


@pytest.mark.parametrize("height, keep", [(0.1, "hull"), (-0.1, "scene")])
def test_what_the_colour_alone_shows_is_solids_or_no_part(monkeypatch, height, keep):
    got, ran, _ = fit(monkeypatch, ("box", height), colour_only=True)
    assert got[1]["keep"] == keep and bool(got[1].get("union")) == (keep == "hull")
    assert not any(x.startswith("box") for x in ran)


def test_what_the_colour_alone_shows_changes_no_measured_neighbour():
    a, b, thing = (SimpleNamespace(id=i, colour_only=i == 3) for i in (1, 2, 3))
    me = SimpleNamespace(seeds=[a, b, thing], masks={})
    beside = lambda s: [o.id for o, _ in build.Build.neighbours(me, s)]
    assert beside(a) == [2] and beside(b) == [1] and beside(thing) == [1, 2]


@pytest.mark.parametrize("colour_only, parts", [(True, 1), (False, 0)])
def test_solids_the_colour_alone_gave_become_a_part_without_a_depth_view(colour_only, parts):
    V, F = solids.mesh_of(union(((0, 0, 0), (20, 20, 20))), NOWHERE)
    far = np.array([[5.0, 5, 0], [5.1, 5, 0], [5, 5.1, 0]])
    s = SimpleNamespace(id=1, level=1, colour_only=colour_only, platform=False,
                        plane=(np.array([0, 0, 1.0]), 0.0), height=0.04, on=None, P=V,
                        cells=[np.ones((2, 2))], grid=0.01, top_m=None, footprint_fn=lambda pad: lambda X: X[:, 0] < 1)
    me = build.Build.__new__(build.Build)
    me.__dict__.update(V=far, F=np.array([[0, 1, 2]]), h=np.zeros(3), seeds=[s], support=None, log=print, scores={},
                       results={1: dict(keep="hull", union=True, hull=(V, F), dep_views=0, sil_views=2, why="")},
                       robot_footprint=lambda: None, take_wires=lambda fc: np.ones(len(fc), bool))
    assert len([p for p in me.parts_geometry() if p["name"] == "object_1"]) == parts
