"""Depth filters, TSDF fusion, support planes and object clusters on the synthetic scene."""
import numpy as np
import torch

from synth import Scene, K, W, H, TABLE_Z
from teleop_recon import depth as D
from teleop_recon.fusion import TSDF
from teleop_recon import surfaces, objects
from teleop_recon.calib_io import Intr


def _scene_depths():
    s = Scene()
    return s, [(T, s.render(T)) for T in s.cameras()]


def test_edge_drop_removes_jump_pixels_only():
    d = np.full((20, 20), 1.0, np.float32)
    d[:, 10:] = 1.2
    t = torch.as_tensor(d)[None]
    out = D.edge_drop(t)[0].numpy()
    assert (out[:, 9:11] == 0).all()
    assert (out[:, :8] == 1.0).all() and (out[:, 12:] == np.float32(1.2)).all()


def test_rect_identity_for_pinhole():
    intr = Intr(K=[150, 150, 79.5, 59.5], dist=np.zeros(8), w=W, h=H)
    r = D.DepthRect(intr, "femto")
    raw = (np.random.default_rng(0).uniform(500, 900, (1, H, W))).astype(np.uint16)
    out = r(raw)[0].numpy()
    assert np.allclose(out, raw[0] * 0.001, atol=1e-6)


def test_interference_gate_rules():
    t = np.arange(10) * 0.2
    keep, how = D.interference_gate(t, t + 0.05)
    assert how == "timestamp" and keep.all()
    keep, how = D.interference_gate(t, t + 0.005)
    assert how == "deviation"


def test_fusion_planes_and_clusters():
    s, views = _scene_depths()
    tsdf = TSDF(np.array([-0.1, -0.5, TABLE_Z - 0.05]), np.array([0.7, 0.5, TABLE_Z + 0.25]), voxel=0.005)
    rect = D.DepthRect(Intr(K=[150, 150, 79.5, 59.5], dist=np.zeros(8), w=W, h=H), "femto")
    for T, (d, col, pid, names) in views:
        dd, w = D.process(np.rint(d * 1000)[None].astype(np.uint16), rect, soft_filter_on=True)
        tsdf.integrate(dd[0], w[0], K, T)
    V, F, N = tsdf.mesh(0.2)
    assert len(F) > 1000
    rng = np.random.default_rng(0)
    planes = surfaces.ransac_planes(V, N, rng, min_inliers=500)
    bi, area = surfaces.primary_support(planes, V)
    n, dpl, _ = planes[bi]
    assert abs(n[2]) > 0.99 and abs(-dpl / n[2] - TABLE_Z) < 0.004
    seeds = objects.clusters(V, (n, dpl), box_top=0.25, log=lambda *a: None)
    assert len(seeds) == 2
    cs = sorted([tuple(np.round(sd.centre[:2], 2)) for sd in seeds], key=lambda c: c[1])
    assert abs(cs[0][1] + 0.12) < 0.02 and abs(cs[1][1] - 0.10) < 0.02
    hs = sorted(sd.height for sd in seeds)
    assert abs(hs[0] - 0.05) < 0.008 and abs(hs[1] - 0.09) < 0.008


def test_support_boundary_smoothing_straightens_stairs():
    """A support region whose edge is a 45-degree diagonal on the grid: the cell mesh's boundary is a staircase;
    after smoothing, the boundary vertices along the diagonal lie close to one line, still in the plane."""
    from teleop_recon import surfaces as sf
    rng = np.random.default_rng(0)
    g = np.mgrid[0:40, 0:40].reshape(2, -1).T * 0.01 + 0.005
    g = g[g[:, 0] + g[:, 1] < 0.40]                         # triangle: a diagonal edge
    P = np.c_[g, np.full(len(g), -0.19)]
    P = np.repeat(P, 3, 0) + np.c_[rng.normal(0, 0.001, (len(P) * 3, 2)), np.zeros(len(P) * 3)]
    s = sf.Support("support", np.array([0, 0, 1.0]), 0.19, P)
    s.finish()
    V, F, _ = s.mesh()
    assert np.allclose(V[:, 2], -0.19)
    E = np.sort(np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]), 1)
    u, c = np.unique(E, axis=0, return_counts=True)
    bv = np.unique(u[c == 1])
    W = V[bv]
    # in the world xy: diagonal boundary vertices away from the two corners
    x, y = W[:, 0], W[:, 1]
    diag = (x > 0.08) & (y > 0.08)
    r = (x[diag] + y[diag]) / np.sqrt(2)
    assert diag.sum() > 10
    assert r.std() < 0.002, r.std()                       # a staircase of 1 cm steps would be about 3.5 mm
