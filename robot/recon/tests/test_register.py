import threading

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


@pytest.mark.parametrize("axis, seen", [(0, True), (1, True), (2, False)])
def test_two_femtos_that_face_each_other_share_no_yaw(axis, seen):
    """The Femtos on opposite sides of the table share its top and the objects' tops, hardly a side. One turned 2 deg
    about a level axis shows as the table's tilt. About the vertical nothing shows, and refine must not say it does: why
    the Femtos are compared on a board (femto-board-check) and not on the scene."""
    pytest.importorskip("torch")
    import synth as S
    from teleop_recon import raster
    from teleop_recon.geom import look_at
    z = -0.19
    parts = [S.plane(-0.35, 0.95, -0.75, 0.75, z), S.box((0.36, 0.02, z), (0.12, 0.08, 0.06), 0.4), S.box((0.30, 0.15, z), (0.15, 0.10, 0.04), -0.5),
             S.box((0.42, -0.13, z), (0.07, 0.07, 0.12), 0.1), S.cylinder((0.45, 0.13, z), 0.035, 0.03, 0.09)]
    V, F, I, n = [], [], [], 0
    for i, (v, f) in enumerate(parts):
        V.append(v), F.append(np.asarray(f) + n), I.append(np.full(len(f), i))
        n += len(v)
    V, F, I = np.vstack(V), np.vstack(F), np.concatenate(I)
    K, w, h = np.array([[126.0, 0, 79.5], [0, 126.0, 71.5], [0, 0, 1]]), 160, 144
    colour = np.array([[0.55, 0.45, 0.35], [0.2, 0.6, 0.55], [0.7, 0.3, 0.2], [0.8, 0.75, 0.7], [0.55, 0.25, 0.6]])
    rng = np.random.default_rng(0)

    def cloud(eye):
        T = look_at(eye, (0.35, 0, -0.15))
        d, tri, _ = raster.render(V, F, T, K, w, h)
        d, tri = d[0].cpu().numpy(), tri[0].cpu().numpy()
        v, u = np.nonzero((tri >= 0) & (d > 0.25))
        X = np.c_[(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones(len(u))] * (d[v, u] + rng.normal(0, 0.002, len(u)))[:, None]
        B = np.linalg.inv(T)
        return X @ B[:3, :3].T + B[:3, 3], colour[I[tri[v, u]]]
    (P, C), (Q, D) = cloud((-0.22, 0.57, 0.35)), cloud((0.92, -0.57, 0.35))
    R, middle = rg._axis_angle(np.eye(3)[axis], np.radians(2.0)), np.array([0.35, 0, z])
    T, info = rg.refine((P - middle) @ R.T + middle, C, Q, D)
    if seen:
        assert abs(info["plane"]["tilt_deg"] - 2) < 0.1 and abs(rg.describe(T)[0] - 2) < 0.3
    else:
        assert not info["icp"]["kept"] and rg.describe(T)[0] < 0.1


def test_icp_starts_on_threads_end_as_one_after_another(monkeypatch):
    rng = np.random.default_rng(1)
    uv = rng.uniform(-0.3, 0.3, (12000, 2))
    z = np.where(np.abs(uv).max(1) < 0.1, 0.05, 0.0)
    P = np.c_[uv, z]
    C = np.clip(0.5 + 0.4 * np.stack([np.sin(uv[:, 0] * 60), np.cos(uv[:, 1] * 50), np.sin(uv.sum(1) * 40)], 1), 0, 1)
    out, threads = [], []
    icp = rg.colored_icp
    monkeypatch.setattr(rg, "colored_icp", lambda *a: threads.append(threading.current_thread().name) or icp(*a))
    for serial in ("", "1"):
        monkeypatch.setenv("TELEOP_RECON_SERIAL", serial)
        out.append(rg.refine(P + [0.003, -0.002, 0.004], C, P, C))
    assert np.allclose(out[0][0], out[1][0], atol=1e-9) and out[0][1] == out[1][1]
    assert out[0][1]["icp"]["kept"] and any(t.startswith("recon-par") for t in threads)
