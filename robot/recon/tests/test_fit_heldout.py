"""Shape fit and the held-out test on the synthetic scene: the right shape passes, a wrong one is rejected."""
import numpy as np
import torch

from synth import Scene, K, W, H, TABLE_Z
from teleop_recon.prim import PinView, Hyps, t32
from teleop_recon import heldout
from teleop_recon.geom import look_at

CFG = dict(iters=60, sil_rays=1500, free_rays=1000, yaw_restarts=(0.0, 45.0), kinds=("rbox",), cyl=False)


def _views(scene, extra=()):
    Ts = scene.cameras() + [look_at(e, (0.43, 0.0, TABLE_Z)) for e in extra]
    out = []
    for k, T in enumerate(Ts):
        d, col, pid, names = scene.render(T)
        out.append((PinView(f"cam{k}", f"cam{k}", K, T, W, H), d, pid, names))
    return out


def _entries(views, name):
    sil, dep = [], []
    for v, d, pid, names in views:
        i = names.index(name)
        m = pid == i
        ign = (pid >= 0) & (pid != i) & (pid != names.index("table"))
        sil.append((v, m, ign))
        dep.append((v, d, m, d > 0))
    return sil, dep


def test_box_fit_passes_leave_one_out():
    s = Scene()
    views = _views(s, extra=[(0.43, 0.0, 0.45)])
    sil, dep = _entries(views, "box")
    Tbp = np.eye(4)
    Tbp[2, 3] = TABLE_Z
    V, F = s.objects["box"]
    P_meas = V[V[:, 2] > TABLE_Z + 0.04]
    out = heldout.fit_and_test("box", sil, dep, Tbp, P_meas, "fixed", cfg=CFG, log=lambda *a: None)
    a, b, h = out["res"]["dims"][out["res"]["best"]]
    assert abs(2 * a * 2 * b - 0.12 * 0.08) / (0.12 * 0.08) < 0.25, out["res"]["dims"]
    assert abs(h - 0.05) < 0.008
    assert out["accepted"], out["why"]
    assert min(v["iou"] for v in out["heldout"]) > 0.72


def test_wrong_shape_is_rejected():
    s = Scene()
    views = _views(s)
    sil, _ = _entries(views, "box")
    Tbp = np.eye(4)
    Tbp[2, 3] = TABLE_Z
    # a box twice too tall at the right place
    raw = torch.tensor([[0.42, 0.10, 0.4, np.log(0.06), np.log(0.04), np.log(0.10), -3.0, -3.0]], dtype=torch.float32)
    hyp = Hyps(["rbox"], t32(raw.numpy()))
    res = dict(best=0, Tbp=Tbp)
    V, F = heldout.shape_mesh(res, hyp)
    views_s = heldout.score(V, F, sil, ())
    Vb, _ = s.objects["box"]
    top = Vb[Vb[:, 2] > TABLE_Z + 0.04]
    c = top[-1]                        # the top face's centre vertex; points across the top face
    P = c + (top[:-1] - c) * np.linspace(0, 0.8, 5)[:, None, None]
    sdf_med, _ = heldout.sdf_residual(hyp, 0, Tbp, P.reshape(-1, 3))
    assert sdf_med > 0.015
    ok, why = heldout.decide(views_s, sdf_med)
    assert not ok and "IoU" in why


def test_iou_shift_recovers_offset():
    m = np.zeros((60, 80), bool)
    m[20:40, 30:50] = True
    p = np.roll(m, (5, -7), (0, 1))
    i0, ib, t = heldout.iou_shift(p, m, None, 12)
    assert i0 < 0.6 and ib > 0.99 and t == (7, -5)


def test_lower_base_finds_a_high_plane():
    """The support plane 4 mm above the table under the object: the base grid lowers the base by about that much and
    keeps the top where it was."""
    s = Scene()
    sil, _ = _entries(_views(s, extra=[(0.43, 0.0, 0.45)]), "box")
    Tbp = np.eye(4)
    Tbp[2, 3] = TABLE_Z + 0.004
    raw = torch.tensor([[0.42, 0.10, 0.4, np.log(0.06), np.log(0.04), np.log(0.046), -1.0, -3.0]], dtype=torch.float32)
    hyp = Hyps(["rbox"], t32(raw.numpy()))
    res = dict(best=0, Tbp=Tbp, dims=[(0.06, 0.04, 0.046)])
    heldout.lower_base(res, hyp, sil)
    assert -6 <= res["base_dz_mm"] <= -3, res["base_dz_iou"]
    top = res["Tbp"][2, 3] + res["dims"][0][2]
    assert abs(top - (TABLE_Z + 0.05)) < 1e-4
    # already on the table: stays
    Tbp[2, 3] = TABLE_Z
    raw[0, 5] = np.log(0.05)
    hyp = Hyps(["rbox"], t32(raw.numpy()))
    res = dict(best=0, Tbp=Tbp, dims=[(0.06, 0.04, 0.05)])
    heldout.lower_base(res, hyp, sil)
    assert res["base_dz_mm"] >= -1, res["base_dz_iou"]


def test_sharpen_edges_prefers_the_sharper_box_the_views_allow():
    """A fit left the near-sharp synthetic box (10 mm corners, sharp top) much too round: the edge step scales both
    radii down."""
    s = Scene()
    sil, _ = _entries(_views(s, extra=[(0.43, 0.0, 0.45)]), "box")
    Tbp = np.eye(4)
    Tbp[2, 3] = TABLE_Z
    raw = torch.tensor([[0.42, 0.10, 0.4, np.log(0.06), np.log(0.04), np.log(0.05), 1.946, 1.386]], dtype=torch.float32)
    hyp = Hyps(["rbox"], t32(raw.numpy()))
    res = dict(best=0, Tbp=Tbp, dims=[(0.06, 0.04, 0.05)], shape=[{}], raw=raw.numpy().copy())
    heldout.sharpen_edges(res, hyp, sil)
    assert res["edge_scale"] <= 0.5, res["edge_iou"]
    assert res["shape"][0]["rv"] < 0.02 and res["shape"][0]["rt"] < 0.012
    assert res["edge_iou"][str(res["edge_scale"])] > res["edge_iou"]["1.0"]
