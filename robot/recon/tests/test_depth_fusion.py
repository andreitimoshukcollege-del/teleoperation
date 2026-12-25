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


def test_fusing_a_still_cameras_frames_together_is_fusing_them_one_by_one():
    _, views = _scene_depths()
    one, all_ = (TSDF(np.array([-0.1, -0.5, TABLE_Z - 0.05]), np.array([0.7, 0.5, TABLE_Z + 0.25]), voxel=0.01) for _ in "ab")
    rng = torch.Generator().manual_seed(0)
    for T, (d, *_) in views[:2]:
        f = torch.as_tensor(np.asarray(d, np.float32))
        D_ = torch.stack([torch.where(torch.rand(f.shape, generator=rng) < 0.1, 0, f + 0.004 * torch.randn(f.shape, generator=rng))
                          for _ in range(5)]).to(one.X.device)
        w = torch.rand(D_.shape, generator=rng).to(D_)
        for a, b in zip(D_, w):
            one.integrate(a, b, K, T)
        all_.integrate_still(D_[:3], w[:3], K, T)
        all_.integrate_still(D_[3:], w[3:], K, T)
    assert float(one.w.max()) > 1 and one.frames == all_.frames
    assert torch.equal(one.tsdf, all_.tsdf) and torch.equal(one.w, all_.w)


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


def test_colour_self_mask_covers_what_rides_with_the_camera_and_not_the_moving_scene():
    from teleop_recon import robotmask as rm
    rng = np.random.default_rng(3)
    h, w = 120, 160
    imgs = []
    for k in range(16):
        # a table with shading and a cable that slide under the camera; two dark fingers from the top edge whose
        # shading changes frame to frame (so their colour is not still, only their edges are)
        yy, xx = np.mgrid[0:h, 0:w]
        dx, dy = rng.uniform(0, 400, 2)
        scene = 120 + 25 * np.sin((xx + dx) / 30.0) * np.cos((yy + dy) / 40.0) + rng.normal(0, 2, (h, w))
        cable = np.abs((yy - 60 - rng.uniform(-40, 40)) - 0.5 * (xx - 80)) < 2
        scene[cable] = 25
        im = np.repeat(scene[..., None], 3, -1)
        im[0:50, 60:76] = 20 + 12 * (k % 3)
        im[0:50, 96:112] = 20 + 12 * (k % 3)
        imgs.append(np.clip(im, 0, 255).astype(np.uint8))
    m = rm.self_mask_from_colour(imgs)
    assert m[5:45, 62:74].mean() > 0.95 and m[5:45, 98:110].mean() > 0.95
    assert m[70:, :].mean() < 0.05 and m[:, :40].mean() < 0.05
    assert not rm.self_mask_from_colour(imgs[:5]).any()


def test_support_nearly_rectangular_region_becomes_its_rectangle():
    """A table seen as a rotated rectangle with one corner hidden (and a notch along an edge): the support becomes the
    whole rectangle (straight edges, the corner back); a triangle (half its rectangle) is left as its hull."""
    from teleop_recon import surfaces as sf
    rng = np.random.default_rng(1)
    a = np.deg2rad(25)
    R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    g = np.mgrid[0:60, 0:40].reshape(2, -1).T * 0.01 + 0.005            # 0.6 x 0.4 m
    full = g @ R.T
    seen = g[~((g[:, 0] > 0.45) & (g[:, 1] > 0.30 - (g[:, 0] - 0.45)))]  # a corner cut off
    seen = seen[~((seen[:, 1] < 0.05) & (np.abs(seen[:, 0] - 0.3) < 0.05))]  # a notch in an edge
    P = np.c_[seen @ R.T, np.full(len(seen), -0.19)]
    P = np.repeat(P, 3, 0) + np.c_[rng.normal(0, 0.001, (len(P) * 3, 2)), np.zeros(len(P) * 3)]
    s = sf.Support("support", np.array([0, 0, 1.0]), 0.19, P)
    s.finish()
    assert s.rectangular and s.rect_fill > sf.RECT_FILL
    cells = s.observed | s.completed
    area = cells.sum() * sf.CELL ** 2
    assert abs(area - 0.24) < 0.015, area
    # the hidden corner is back: a point inside it is on the support
    corner = np.r_[np.array([0.57, 0.37]) @ R.T, -0.19]
    assert s.contains(corner[None])[0]
    # and the support does not grow past the rectangle
    out = np.r_[np.array([0.63, 0.2]) @ R.T, -0.19]
    assert not s.contains(out[None])[0]


def test_support_matte_flattens_shading_and_keeps_thin_lines():
    """A support texture with a seam between views (a step in brightness), a glare patch, a wide dark shadow, a thin
    dark cable and unseen texels: after matte_support the shading is gone (the plain texels are within a few levels
    of the median), the cable stays dark, the shadow and the unseen texels are the median colour."""
    from teleop_recon import texture as tx
    h, w = 200, 300
    img = np.full((h, w, 3), 120, np.float32)
    img[:, 150:] = 165                                     # seam: the right half from a brighter view
    yy, xx = np.mgrid[0:h, 0:w]
    img[(yy - 60) ** 2 + (xx - 80) ** 2 < 25 ** 2] = 235   # glare, 15 cm across at 3 mm texels
    shadow = (yy - 140) ** 2 + (xx - 220) ** 2 < 20 ** 2   # a dark blob 12 cm across
    img[shadow] = 40
    cable = (np.abs(yy - 100) <= 1) & (xx > 20) & (xx < 280)
    img[cable] = 25
    known = np.ones((h, w), bool)
    known[:, 280:] = False
    img[~known] = 200
    out, med = tx.matte_support(img.astype(np.uint8), known, 0.003)
    L = out.astype(float).mean(-1)
    near = np.zeros_like(cable)
    for d in range(-6, 7):
        near |= np.roll(cable, d, 0)
    plain = known & ~near & ~shadow
    m = float(np.median(L[plain]))
    dev = np.abs(L[plain] - m)
    assert np.percentile(dev, 99) < 12, np.percentile(dev, 99)        # seam and glare: 45 and 115 levels before
    assert np.percentile(dev, 95) < 4, np.percentile(dev, 95)
    assert L[cable & (xx < 270)].mean() < 0.6 * m           # the cable is kept
    core = (yy - 140) ** 2 + (xx - 220) ** 2 < 15 ** 2
    assert np.abs(L[core] - med.mean() * 255).max() < 4     # the shadow became the median colour
    assert np.abs(L[:, 285:] - med.mean() * 255).max() < 2  # unseen: flat median


def test_support_not_completed_where_a_camera_saw_through_it():
    """The same table with a corner missing, but a camera above saw the floor through that corner (points far below
    the plane whose rays cross it there): the corner is free, not completed."""
    from teleop_recon import surfaces as sf
    rng = np.random.default_rng(2)
    g = np.mgrid[0:60, 0:40].reshape(2, -1).T * 0.01 + 0.005
    cut = (g[:, 0] > 0.45) & (g[:, 1] > 0.30 - (g[:, 0] - 0.45))
    P = np.c_[g[~cut], np.full((~cut).sum(), -0.19)]
    P = np.repeat(P, 3, 0) + np.c_[rng.normal(0, 0.001, (len(P) * 3, 2)), np.zeros(len(P) * 3)]
    s = sf.Support("support", np.array([0, 0, 1.0]), 0.19, P)
    C = np.array([0.3, 0.2, 0.6])
    X = np.c_[g[cut], np.full(cut.sum(), -0.19)]              # where the rays cross the plane ...
    t = (0.6 + 1.0) / (0.6 + 0.19)
    floor = C + t * (X - C)                                     # ... to the floor at z = -1
    s.see_through(C, np.repeat(floor, 4, 0))
    s.finish()
    corner = np.array([[0.57, 0.37, -0.19]])
    assert not s.contains(corner)[0]
    assert s.contains(np.array([[0.2, 0.2, -0.19]]))[0]
    assert s.free.sum() * sf.CELL ** 2 > 0.01
