import numpy as np
import pytest
from types import SimpleNamespace as NS

from teleop_recon import register as rg

o3d = pytest.importorskip("open3d")


def _scene(rng):
    """A table with a few coloured boxes and a back wall: enough structure and colour to pin six degrees of freedom."""
    P, C = [], []
    g = np.stack(np.meshgrid(np.arange(-0.4, 0.4, 0.004), np.arange(-0.4, 0.4, 0.004)), -1).reshape(-1, 2)
    P.append(np.c_[g, np.zeros(len(g))])
    C.append(np.c_[0.5 + 0.3 * np.sin(g[:, 0] * 40), 0.5 + 0.3 * np.cos(g[:, 1] * 30), np.full(len(g), 0.4)])
    for cx, cy, s, col in ((0.1, 0.1, 0.08, (1, 0, 0)), (-0.2, 0.05, 0.06, (0, 1, 0)), (0.0, -0.2, 0.1, (0, 0, 1))):
        q = rng.uniform(-s / 2, s / 2, (3000, 3))
        f = rng.integers(0, 3, 3000)
        q[np.arange(3000), f] = np.sign(rng.normal(size=3000)) * s / 2
        q += [cx, cy, s / 2]
        P.append(q)
        C.append(np.tile(col, (3000, 1)))
    w = np.stack(np.meshgrid(np.arange(-0.4, 0.4, 0.004), np.arange(0, 0.3, 0.004)), -1).reshape(-1, 2)
    P.append(np.c_[w[:, 0], np.full(len(w), 0.4), w[:, 1]])
    C.append(np.c_[0.3 + 0.4 * (np.sin(w[:, 0] * 25) > 0), np.full(len(w), 0.5), 0.3 + 0.4 * (np.cos(w[:, 1] * 35) > 0)])
    return np.concatenate(P), np.concatenate(C)


def test_refine_recovers_a_small_offset():
    rng = np.random.default_rng(0)
    P, C = _scene(rng)
    a = np.radians(1.2)
    R = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
    t = np.array([0.008, -0.005, 0.004])
    Ps = (P - t) @ R            # the source is the scene seen through a pose that is off by (R, t)
    T, info = rg.refine(Ps + rng.normal(0, 0.001, Ps.shape), C, P, C)
    back = Ps @ T[:3, :3].T + T[:3, 3]
    assert np.median(np.linalg.norm(back - P, axis=1)) < 0.002
    ok, why = rg.decide(T, info)
    assert ok, why


def test_reference_is_the_best_arm_outline():
    cams = {"left": NS(id="left", fixed=True, checks={"arm_outline_px": {"value": 4.8}}),
            "right": NS(id="right", fixed=True, checks={"arm_outline_px": {"value": 3.2}}),
            "wrist": NS(id="wrist", fixed=False, checks={})}
    assert rg.reference(cams) == "right"
    assert rg.decide(np.eye(4), {"steps": []})[0] is False
    assert rg.decide(np.eye(4), {"steps": ["coloured ICP"], "fitness": 0.1})[0] is False


def test_plane_align_fixes_tilt_and_height():
    rng = np.random.default_rng(1)
    P, C = _scene(rng)
    a = np.radians(0.9)
    R = np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])
    Ps = P @ R.T + [0.0, 0.0, 0.004]
    T, info = rg.plane_align(Ps, P)
    n, d, _ = rg.support_plane(Ps @ T[:3, :3].T + T[:3, 3])
    assert abs(n[2]) > np.cos(np.radians(0.05)) and abs(d) < 0.0007
    assert abs(info["tilt_deg"] - 0.9) < 0.05


def test_support_plane_ignores_a_larger_wall():
    rng = np.random.default_rng(3)
    g = rng.uniform(-0.3, 0.3, (4000, 2))
    table = np.c_[g, np.zeros(len(g))]
    w = rng.uniform([-0.5, 0.0], [0.5, 0.8], (12000, 2))
    wall = np.c_[w[:, 0], np.full(len(w), 0.45), w[:, 1]]      # three times the table's points
    n, d, inl = rg.support_plane(np.concatenate([table, wall]))
    assert n[2] > 0.999 and abs(d) < 1e-3 and len(inl) >= 3900 and (inl < len(table)).mean() > 0.95   # the wall's foot is on the plane too


def test_decide_refuses_a_correction_that_moves_the_clouds_apart():
    T = np.eye(4)
    T[2, 3] = 0.005
    info = dict(steps=["support plane"], fitness=None)
    assert rg.decide(T, info)[0]
    assert not rg.decide(T, info, before=(0.0073, 0.587), after=(0.0114, 0.579))[0]
    assert rg.decide(T, info, before=(0.00497, 0.323), after=(0.00425, 0.323))[0]
