"""Shape fit and the held-out test on the synthetic scene: the right shape passes, a wrong one is rejected."""
import sys

import cv2
import numpy as np
import pytest
import torch

import synth
from synth import Scene, K, W, H, TABLE_Z
from teleop_recon.prim import PinView, Hyps, t32
from teleop_recon import heldout, prim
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
    assert "size" in out["res"]        # true_size() had its look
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


def test_shift_and_pose_scores_are_the_plain_pixel_counts():
    """The FFT's IoU at every shift, and the poses rendered together, are what counting pixels one by one gives."""
    rng = np.random.default_rng(0)
    p, m, ign = np.zeros((3, 50, 70), bool)
    p[2:21, 40:70] = rng.random((19, 30)) < 0.7         # over the edge once shifted
    m[8:30, 35:60] = True
    ign[10:16, 40:52] = True
    r, best = 8, -1.0
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            q = np.zeros_like(p)
            y, x = np.nonzero(p)
            ok = (y + dy >= 0) & (y + dy < 50) & (x + dx >= 0) & (x + dx < 70)
            q[y[ok] + dy, x[ok] + dx] = True
            q &= ~ign
            iou = (q & m).sum() / (q | (m & ~ign)).sum()
            n_in, n_all = heldout._shift_counts(p, m & ~ign, ~ign, *(np.nonzero(p.any(a))[0] for a in (1, 0)), r)
            assert (n_in[dy + r, dx + r], n_all[dy + r, dx + r]) == ((q & m).sum(), q.sum())
            if dx == dy == 0:
                assert abs(heldout.iou_shift(p, m, ign, r)[0] - iou) < 1e-6
            best = max(best, iou)
    assert heldout.iou_shift(p, m, ign, r)[1] <= best + 1e-6

    s = Scene()
    sil, _ = _entries(_views(s), "box")
    V, F = s.objects["box"]
    Vs = np.stack([V + [0, 0, 0.002 * k] for k in range(5)])
    want = [[heldout.iou_shift(heldout.silhouette(V, F, v), m, i)[0] for v, m, i in sil] for V in Vs]
    assert np.array_equal(heldout.pose_ious(Vs, F, sil, batch=2), want)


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


def test_lay_kind_is_a_box_lying_on_its_stadium_face():
    """'lay' extrudes its rounded rectangle along local y: with rv = a = h/2 the x-z section is a stadium (a disc at
    the ends), and the corners of the y extent are rounded by rt only."""
    a, b, h = 0.02, 0.07, 0.04          # half 20 mm wide, half 70 mm long, 40 mm tall: rv up to min(a, h/2) = 20 mm
    raw = torch.tensor([[0.0, 0.0, 0.0, np.log(a), np.log(b), np.log(h), 7.0, -7.0]], dtype=torch.float32)
    hyp = Hyps(["lay"], t32(raw.numpy()))
    sp = hyp.shape_params()[0]
    assert abs(sp["rv"] - 0.02) < 1e-4 and sp["rt"] < 1e-4
    P = t32([[0.0, 0.0, 0.02],               # centre: inside by min(a, h/2)
             [0.02, 0.0, 0.02],              # on the side
             [0.02, 0.0, 0.04],              # the box corner of the x-z section: outside the stadium
             [0.0, 0.07, 0.02]])             # on the end face
    d = hyp.sdf(P[None])[0].cpu().numpy()
    assert abs(d[0] + 0.02) < 1e-3 and abs(d[1]) < 1e-3 and abs(d[3]) < 1e-3
    assert abs(d[2] - (np.hypot(0.02, 0.02) - 0.02)) < 1e-3
    # among other kinds each keeps its own SDF, and its own gradient: what the other SDFs make of its numbers counts for nothing
    raw3 = torch.cat([raw, raw, raw])
    hyp3 = Hyps(["rbox", "lay", "sq"], t32(raw3.numpy()))
    assert abs(float(hyp3.sdf(P[None])[1, 2]) - d[2]) < 1e-5

    def grads(kinds, raw):
        raw, Q = raw.clone().requires_grad_(True), P[None].expand(len(kinds), -1, -1).clone().requires_grad_(True)
        Hyps(kinds, raw).sdf(Q).sum().backward()
        return raw.grad, Q.grad
    for k in ("rbox", "cyl", "lay", "sq"):
        rest = [x for x in ("rbox", "cyl", "lay", "sq") if x != k]
        kinds = sorted([k] + rest, key=prim.KINDS.index)
        a, b = grads(kinds, t32(raw.numpy()).expand(4, -1)), grads([k], t32(raw.numpy()))
        for x, y in zip(a, b):
            assert torch.isfinite(x).all() and torch.allclose(x[kinds.index(k)], y[0], rtol=1e-4, atol=1e-6), k


def test_choose_replaces_a_shape_the_fixed_cameras_disagree_with():
    # a passing shape stays unless an alternative beats its weakest fixed camera by more than the margin
    assert heldout.choose(True, {"left": 0.9, "right": 0.88}, {"hull": {"left": 0.9, "right": 0.9}})[0] == "shape"
    k, why = heldout.choose(True, {"left": 0.74, "right": 0.79}, {"hull": {"left": 0.9, "right": 0.88},
                                                                  "measured": {"left": 0.55, "right": 0.53}})
    assert k == "hull" and "hull" in why
    # a failed shape: the best alternative, whichever it is
    assert heldout.choose(False, {"left": 0.6}, {"hull": {"left": 0.5}, "measured": {"left": 0.7}})[0] == "measured"
    assert heldout.choose(False, {}, {})[0] == "measured"
    assert heldout.choose(True, {}, {"hull": {}})[0] == "shape"          # wrist-only objects: nothing to compare on


def test_tilt_box_finds_a_leaning_box_and_leaves_an_upright_one():
    """Silhouettes of a box leaning 15 degrees (pitch about its own y): tilt_box finds about that lean from the upright
    fit, keeps the box's lowest point on the support, and leaves a box the views show upright alone."""
    s = Scene()
    views = [v for v, *_ in _views(s, extra=[(0.43, 0.0, 0.45)])]
    raw = torch.tensor([[0.42, 0.10, 0.4, np.log(0.07), np.log(0.02), np.log(0.06), -3.0, -3.0]], dtype=torch.float32)
    Tbp = np.eye(4)
    Tbp[2, 3] = TABLE_Z
    truth = dict(best=0, Tbp=Tbp.copy(), dims=[(0.07, 0.02, 0.06)])
    hyp = Hyps(["rbox"], t32(raw.numpy()))
    up_V, F = heldout.shape_mesh(truth, hyp)
    R = heldout.tilt_matrix(0.4, np.radians(15.0), 0.0)
    cen = up_V.mean(0)
    V = (up_V - cen) @ R.T + cen
    V[:, 2] += up_V[:, 2].min() - V[:, 2].min()
    sil = [(v, heldout.silhouette(V, F, v), None) for v in views]
    res = dict(best=0, Tbp=Tbp.copy(), dims=[(0.07, 0.02, 0.06)])
    heldout.tilt_box(res, hyp, sil)
    assert abs(res["tilt_deg"][0] - 15.0) <= 2.5 and abs(res["tilt_deg"][1]) <= 2.5, (res["tilt_deg"], res["tilt_iou"])
    Vt, _ = heldout.shape_mesh(res, hyp)
    assert abs(Vt[:, 2].min() - up_V[:, 2].min()) < 1e-6
    # upright views: stays upright
    sil = [(v, heldout.silhouette(up_V, F, v), None) for v in views]
    res = dict(best=0, Tbp=Tbp.copy(), dims=[(0.07, 0.02, 0.06)])
    heldout.tilt_box(res, hyp, sil)
    assert res["tilt_deg"] == [0.0, 0.0], res["tilt_iou"]



def _sharp_views(monkeypatch):
    """The synthetic box seen at 640 x 480: a pixel is about 1 mm, as a Femto's."""
    k = np.array([[600.0, 0, 319.5], [0, 600.0, 239.5], [0, 0, 1]])
    for m in (synth, sys.modules[__name__]):
        for n, v in dict(K=k, W=640, H=480).items():
            monkeypatch.setattr(m, n, v)
    return _entries(_views(Scene()), "box")[0]


def _size_case(sil, dims=(0.054, 0.035, 0.046), dz=0.004, at=(0.42, 0.10, 0.4), soft=(-3.0, -3.0)):
    """true_size() on the synthetic box (120 x 80 x 50 mm) from a wrong size and a support plane dz too high."""
    Tbp = np.eye(4)
    Tbp[2, 3] = TABLE_Z + dz
    raw = np.array([[*at, *np.log(dims), *soft]], np.float32)
    hyp = Hyps(["rbox"], t32(raw))
    res = dict(best=0, Tbp=Tbp, dims=[dims], shape=[{}], raw=raw.copy(), base_dz_mm=0)
    heldout.true_size(res, hyp, sil)
    a, b, h = res["dims"][0]
    return res, np.array([2 * a, 2 * b, h]) * 1000


def test_true_size_finds_the_box_the_depth_and_the_plane_got_wrong(monkeypatch):
    sil = _sharp_views(monkeypatch)[:2]
    res, size = _size_case(sil)
    assert res["size"]["taken"], res["size"]
    assert np.abs(size - [120, 80, 50]).max() < 2.5, res["size"]
    assert -6 < res["size"]["base_mm"] < -2, res["size"]          # the plane was 4 mm high: found, and kept out of the size;
    assert res["Tbp"][2, 3] == TABLE_Z + 0.004 and res["base_dz_mm"] == 0       # the box stays on the support it had
    assert np.allclose(res["raw"][0][3:6], np.log(np.array(res["dims"][0])), atol=1e-4)


def _stand_case(sil, off=(0.0, 0.0), dz=0.0, base=0, **more):
    """stand() on the synthetic box (120 x 80 x 50 mm at 0.42, 0.10), off its place and on a support dz too high whose
    base lies `base` mm lower. Returns its result, and how far its foot's middle then is from the true one (mm)."""
    Tbp = np.eye(4)
    Tbp[2, 3] = TABLE_Z + dz + base / 1000
    raw = np.array([[0.42 + off[0], 0.10 + off[1], 0.4, *np.log([0.06, 0.04, 0.05]), -6.0, -6.0]], np.float32)
    hyp = Hyps(["rbox"], t32(raw))
    res = dict(best=0, Tbp=Tbp, raw=raw.copy(), base_dz_mm=base, **more)
    heldout.stand(res, hyp, sil)
    assert np.allclose(res["raw"], hyp.raw.cpu().numpy()) and np.allclose(res["raw"][0][2:], raw[0][2:])
    return res, 1000 * (np.array([*res["raw"][0][:2], res["Tbp"][2, 3]]) - [0.42, 0.10, TABLE_Z])


def test_a_box_of_the_right_size_goes_where_both_outlines_show_it(monkeypatch):
    sil = _sharp_views(monkeypatch)[:2]
    res, left = _stand_case(sil, off=(0.002, -0.0015), dz=0.003)
    assert res["stand"]["taken"] and np.abs(left).max() < 0.4, (left, res["stand"])
    assert abs(res["base_dz_mm"] + 3) < 0.4                                    # the table is drawn down to it (Build)
    res, left = _stand_case(sil, off=(0.002, -0.0015), dz=-0.0005)              # the support too low: never up off it
    assert res["stand"]["taken"] and res["base_dz_mm"] == 0 and np.isclose(left[2], -0.5) and np.abs(left).max() < 0.8, (left, res["stand"])
    res, left = _stand_case(sil, dz=0.001, base=-3)                             # ... but up again from below it
    assert res["stand"]["taken"] and abs(left[2]) < 0.4 and -1.4 < res["base_dz_mm"] < -0.6, (left, res["stand"])


def test_a_box_stays_where_the_outlines_do_not_agree_on_a_better_place(monkeypatch):
    (v, m, ign), other = _sharp_views(monkeypatch)[:2]
    aside = np.roll(m, 4, axis=1)                                               # this camera is turned by some pixels
    for sil, more in (([(v, aside, ign), other], {}), ([other], {}), ([(v, m, ign), other], dict(tilt_deg=[3.0, 0.0]))):
        off = 0.0 if sil[0][1] is aside else 0.002
        res, left = _stand_case(sil, off=(off, 0.0), **more)
        assert not res.get("stand", {}).get("taken", False) and np.allclose(left, [1000 * off, 0, 0], atol=1e-3), (left, res.get("stand"))


def test_no_size_comes_from_an_outline_that_shows_a_small_piece_of_the_thing(monkeypatch):
    """A broken outline, a patch in the middle of the thing: asked, it makes a box of the right size 7 mm shorter."""
    (v, m, ign), other = _sharp_views(monkeypatch)[:2]
    patch, own = cv2.erode(m.astype(np.uint8), np.ones((51, 41), np.uint8)) > 0, heldout.SIZE_OWN
    for limit, taken in (0.0, True), (own, False):
        monkeypatch.setattr(heldout, "SIZE_OWN", limit)
        res, size = _size_case([(v, patch, ign), other], dims=(0.060, 0.040, 0.050), dz=0.0)
        assert res.get("size", {}).get("taken", False) == taken and (np.abs(size - [120, 80, 50]).max() < 0.1) != taken, (limit, size)


def test_true_size_leaves_a_size_that_only_a_turned_camera_asks_for(monkeypatch):
    """A camera 2 degrees off its calibration: a new size gains IoU, but only with that camera's outline moved by more
    pixels than the size brings the outlines closer. The same box with the camera where it should be: taken."""
    (v, m, ign), other = _sharp_views(monkeypatch)[:2]
    for deg, taken in ((0.0, True), (2.0, False)):
        T, c, s = v.T.copy(), np.cos(np.radians(deg)), np.sin(np.radians(deg))
        T[:3, :3] = T[:3, :3] @ np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
        res, size = _size_case([(PinView(v.name, v.group, K, T, W, H), m, ign), other], dims=(0.060, 0.040, 0.052), dz=0.0)
        z = res["size"]
        assert z["taken"] == taken and (z["closer_px"] > z["moved_px"]) == taken, (deg, z)
        assert min(z["iou_gain"]) > heldout.SIZE_GAIN and min(z["hold"]) > heldout.SIZE_HOLD, (deg, z)
        assert taken or np.allclose(size, [120, 80, 52], atol=0.1), (deg, size)


def test_a_box_leaned_for_its_wrong_size_stands_up_and_one_that_leans_does_not(monkeypatch):
    """tilt_box leans an upright box that is too small. Its size is found upright. A box that leans 5 degrees keeps its
    lean and size: the leaned box explains the outlines better; so does one whose upright outlines still miss."""
    sil = _sharp_views(monkeypatch)[:2]

    def leaned(sil, dims, dz=0.0):
        Tbp = np.eye(4)
        Tbp[2, 3] = TABLE_Z + dz
        raw = np.array([[0.42, 0.10, 0.4, *np.log(dims), -3.0, -3.0]], np.float32)
        hyp, res = Hyps(["rbox"], t32(raw)), dict(best=0, Tbp=Tbp.copy(), dims=[dims], shape=[{}], raw=raw.copy())
        heldout.tilt_box(res, hyp, sil)
        assert any(res["tilt_deg"])
        lean = list(res["tilt_deg"]), res["Tbp"].copy()
        heldout.true_size(res, hyp, sil)
        a, b, h = res["dims"][0]
        return res, lean, np.array([2 * a, 2 * b, h]) * 1000, np.array_equal(res["Tbp"], Tbp)
    small = (0.054, 0.035, 0.046)
    res, lean, size, upright = leaned(sil, small, 0.004)
    assert res["size"]["taken"] and upright and res["tilt_deg"] == [0.0, 0.0], res["size"]
    assert np.abs(size - [120, 80, 50]).max() < 2.5, (size, res["size"])
    with monkeypatch.context() as mp:
        mp.setattr(heldout, "SIZE_MISS_PX", 0.1)
        res, lean, size, upright = leaned(sil, small, 0.004)
        assert not res["size"]["taken"] and not upright and res["tilt_deg"] == lean[0], res["size"]
        assert np.array_equal(res["Tbp"], lean[1]) and np.allclose(size, [108, 70, 46], atol=0.1), size
    right = (0.060, 0.040, 0.050)
    Tbp = np.eye(4)
    Tbp[2, 3] = TABLE_Z
    V, F = heldout.shape_mesh(dict(best=0, Tbp=Tbp), Hyps(["rbox"], t32([[0.42, 0.10, 0.4, *np.log(right), -3.0, -3.0]])))
    c, low = V.mean(0), V[:, 2].min()
    V = (V - c) @ heldout.tilt_matrix(0.4, 0.0, np.radians(5.0)).T + c
    V[:, 2] += low - V[:, 2].min()
    really = [(v, heldout.silhouette(V, F, v), np.zeros((H, W), bool)) for v, *_ in sil]
    res, lean, size, upright = leaned(really, right)
    assert not res["size"]["taken"] and not upright and res["tilt_deg"] == lean[0] == [0.0, 5.0], res["size"]
    assert res["size"]["miss_px"] < heldout.SIZE_MISS_PX and np.allclose(size, [120, 80, 50], atol=0.1), res["size"]


def _far_end_hidden(sil):
    """Another object in front of the box's far two thirds, in both views (with less hidden, one view still shows a corner
    of the far end, and the size is found)."""
    hidden = []
    for v, m, _ in sil[:2]:
        u = np.arange(W) > v.project(np.array([[0.42 - 0.02 * np.cos(0.4), 0.10 - 0.02 * np.sin(0.4), TABLE_Z + 0.025]]))[0][0, 0]
        far = u if v.project(np.array([[0.48, 0.12, TABLE_Z]]))[0][0, 0] > v.project(np.array([[0.36, 0.08, TABLE_Z]]))[0][0, 0] else ~u
        hidden.append((v, m & ~far, np.broadcast_to(far, m.shape)))
    return hidden


def test_true_size_leaves_a_size_the_outlines_do_not_hold(monkeypatch):
    s, sil = Scene(), _sharp_views(monkeypatch)
    start = [108.0, 70.0, 46.0]
    v, m, ign = sil[0]
    beside = PinView("beside", "beside", K, look_at(v.C + [0.02, 0.02, 0.0], (0.43, 0.0, TABLE_Z)), W, H)
    d, col, pid, names = s.render(beside.T)
    twin = (beside, pid == names.index("box"), np.zeros_like(ign))
    sliver = (*sil[1][:1], sil[1][1] & (np.cumsum(sil[1][1]).reshape(m.shape) < 100), sil[1][2])
    hidden = _far_end_hidden(sil)
    for name, views in dict(one=sil[:1], beside=[sil[0], twin], sliver=[sil[0], sliver], hidden=hidden).items():
        res, size = _size_case(views)
        assert np.allclose(size, start, atol=0.1), (name, res.get("size"))
    # a change larger than the depth's error can explain
    res, size = _size_case(sil, dims=(0.045, 0.035, 0.046))
    assert not res["size"]["taken"] and np.allclose(size, [90, 70, 46], atol=0.1), res["size"]


def test_true_size_takes_a_weakly_held_edge_when_both_sides_lead_to_it(monkeypatch):
    """Every edge counted as weakly held. The fit made the box 20 mm too long and rounded its ends to match (the 12-03
    parcel): the size is found, though it changes by more than the depth's error. A hidden end stays where it starts, and
    outlines that fit badly get no second look: refused."""
    sil = _sharp_views(monkeypatch)[:2]
    monkeypatch.setattr(heldout, "SIZE_HOLD", 1.0)
    monkeypatch.setattr(heldout, "SIZE_WEAK_HOLD", -1.0)       # so that the two starts alone judge the hidden end
    long = dict(dims=(0.070, 0.044, 0.052), soft=(-3.0, 1.5))
    res, size = _size_case(sil, **long)
    assert res["size"]["taken"] and np.abs(size - [120, 80, 50]).max() < 2.5, res["size"]
    assert res["shape"][0]["rt"] < 0.004, res["shape"]
    res, size = _size_case(_far_end_hidden(sil))
    assert not res["size"]["taken"] and max(res["size"]["apart_mm"]) > heldout.SIZE_SAME_M * 1000, res["size"]
    monkeypatch.setattr(heldout, "SIZE_MISS_PX", 0.01)
    res, size = _size_case(sil, **long)
    assert not res["size"]["taken"] and "apart_mm" not in res["size"], res["size"]


def test_the_depth_does_not_throw_out_a_box_for_the_size_the_outlines_gave_it(monkeypatch):
    """The depth reads some mm off, so true_size() leaves it out. A box that depth lets stand as fitted is then no hull
    for its new size (12-03 parcel: 6.6 mm as fitted, 8.8 mm at the right size, the hull 5.2 mm); one it refuses both
    ways still is, and so are one whose size stayed as fitted and one that lies farther off than such a depth explains."""
    sil, dep = _entries(_views(Scene(), extra=[(0.43, 0.0, 0.45)]), "box")
    Tbp = np.eye(4)
    Tbp[2, 3] = TABLE_Z
    V, F = Scene().objects["box"]

    def smaller(res, hyp, sil, **kw):
        hyp.raw[0, 3:6] -= 0.05
        res["dims"][0] = tuple(float(v[0]) for v in hyp.dims())
        res["size"] = dict(taken=taken)
    monkeypatch.setattr(heldout, "true_size", smaller)
    monkeypatch.setattr(heldout, "without", lambda *a: [dict(iou=0.9)])
    for taken, first, second, keep in ((True, 8.8, 6.6, "shape"), (True, 8.8, 8.7, "hull"), (False, 8.8, 6.6, "hull"),
                                       (True, 15.0, 6.6, "hull")):
        errs, tops = [first, second], []

        def depth_fn(cands):
            tops.append(cands["shape"][0][:, 2].max())
            return {k: dict(err_mm=errs[len(tops) - 1] if k == "shape" else 5.2, missing=0, extra=0) for k in cands}
        out = heldout.fit_and_test("box", sil, dep, Tbp, V[V[:, 2] > TABLE_Z + 0.04], "fixed", cfg=dict(CFG, iters=15),
                                   log=lambda *a: None, alts=dict(hull=(V, F)), depth_fn=depth_fn)
        assert out["keep"] == keep and out["accepted"] == (keep == "shape"), (taken, first, second, out["why"])
        assert len(tops) == (2 if taken else 1) and (not taken or tops[1] > tops[0])         # the second: as fitted


def _outlines(monkeypatch, weight, view2=lambda L: 1 - L, true=(0.12, 0.08, 0.05)):
    """Outlines for which a box 1 mm longer with 1 mm more rounding is the same box; weight (one, or one per edge) 100:
    4 mm cost 0.0016, a weakly held edge. (The synthetic views show the corners too sharply for either.) view2: the
    second view's IoU."""
    def outline_loss(self, kind, raw0, fx, T, tau):
        def loss(raw, z, off):
            P = Hyps([kind] * len(raw), raw).params()
            miss = torch.stack([2 * P[4], 2 * P[5], 2 * P[6]], 1) - (P[7] + P[8])[:, None] - t32(true)
            L = (t32(weight) * miss ** 2).sum(1)
            return L + 0 * off.sum(), torch.stack([1 - L, view2(L)], 1)
        return loss
    monkeypatch.setattr(heldout.Fitter, "outline_loss", outline_loss)


def test_the_second_look_takes_the_rounding_the_outlines_cannot_tell_from_length(monkeypatch):
    """Only the rounding's cost says which of the equal boxes it is. The larger change it may explain has an end too."""
    sil = _sharp_views(monkeypatch)[:2]
    _outlines(monkeypatch, 100)
    res, size = _size_case(sil, dims=(0.0715, 0.0515, 0.072), soft=(-3.0, -0.5))
    assert res["size"]["taken"] and "apart_mm" in res["size"], str(res["size"])
    assert np.abs(size - [120, 80, 50]).max() < 4 and res["shape"][0]["rt"] < 0.002, (res["size"], res["shape"])
    res, size = _size_case(sil, dims=(0.0775, 0.0515, 0.072), soft=(-3.0, -0.5))                 # 35 mm, not 23
    assert not res["size"]["taken"] and max(res["size"]["apart_mm"]) < 4 and abs(size[0] - 155) < 0.1, str(res["size"])


def test_true_size_needs_a_better_outline_and_no_view_that_loses(monkeypatch):
    """Every edge well held and the change small: the gain alone refuses, too small a one or one that a view pays for."""
    sil = _sharp_views(monkeypatch)[:2]
    for start, view2, taken in ((0.064, lambda L: 1 - L, True), (0.0605, lambda L: 1 - L, False),
                                (0.064, lambda L: 0.98 + 0.3 * L, False)):
        _outlines(monkeypatch, 400, view2)
        res, size = _size_case(sil, dims=(start, 0.0405, 0.0505), soft=(-6.0, -6.0))
        assert res["size"]["taken"] == taken and "apart_mm" not in res["size"], (start, str(res["size"]))
        assert abs(size[0] - (120 if taken else 2000 * start)) < 1, (start, str(res["size"]))


def test_the_second_look_gives_the_larger_change_only_to_the_edges_it_measures_again(monkeypatch):
    """The fit's rounding hides length at an edge the outlines hardly hold. A well held one may change by the depth's
    error and no more."""
    sil = _sharp_views(monkeypatch)[:2]
    _outlines(monkeypatch, [100, 400, 400])
    for width, taken in ((0.0435, True), (0.0515, False)):                                       # 7 and 23 mm too wide
        res, size = _size_case(sil, dims=(0.0715, width, 0.052), soft=(-3.0, -0.5))
        assert res["size"]["taken"] == taken and max(res["size"]["apart_mm"]) < 4, (width, str(res["size"]))


def test_the_second_look_is_refused_when_its_two_starts_end_apart_however_well_each_end_is_held(monkeypatch):
    """Weak between two sizes 14 mm apart, steep at either (another camera calibration, a mask with a dent)."""
    sil = _sharp_views(monkeypatch)[:2]

    def outline_loss(self, kind, raw0, fx, T, tau):
        def loss(raw, z, off):
            P = Hyps([kind] * len(raw), raw).params()
            d = torch.stack([2 * P[4], 2 * P[5], 2 * P[6]], 1)
            long = torch.minimum((d[:, 0] - 0.120) ** 2, (d[:, 0] - 0.134) ** 2 + 5e-7)
            L = 1000 * ((d[:, 1:] - t32([0.08, 0.05])) ** 2).sum(1)
            L = L + (1000 * long if self.cfg["sil_rays"] == heldout.SIZE_RAYS else 100 * (d[:, 0] - 0.127) ** 2)
            return L + 0 * off.sum(), (1 - L)[:, None].expand(-1, 2)
        return loss
    monkeypatch.setattr(heldout.Fitter, "outline_loss", outline_loss)
    res, size = _size_case(sil, dims=(0.0665, 0.044, 0.054))
    assert not res["size"]["taken"] and max(res["size"]["apart_mm"]) > 10, str(res["size"])
    assert min(res["size"]["hold"]) > heldout.SIZE_HOLD and np.allclose(size, [133, 88, 54], atol=0.1), str(res["size"])


def test_the_second_look_starts_a_thin_box_no_thinner_than_nothing(monkeypatch):
    sil = _sharp_views(monkeypatch)[:2]
    _outlines(monkeypatch, 100, true=(0.12, 0.08, 0.007))
    res, size = _size_case(sil, dims=(0.068, 0.047, 0.012), soft=(-6.0, -6.0))
    assert np.isfinite(res["raw"][0]).all() and "apart_mm" in res["size"], str(res["size"])
    assert res["size"]["taken"] and np.abs(size - [120, 80, 7]).max() < 4, str(res["size"])


def test_true_size_leaves_the_fit_when_the_base_would_have_to_be_far_off_its_support(monkeypatch):
    """The support plane is some mm off at most: a base that must be 12 mm off is a turned camera or a wrong plane."""
    res, size = _size_case(_sharp_views(monkeypatch)[:2], dz=0.012)
    assert not res["size"]["taken"] and res["size"]["base_mm"] < -9, str(res["size"])
    assert np.allclose(size, [108, 70, 46], atol=0.1), str(res["size"])


def _rounded(monkeypatch, true, fits, best, lean=None, losses=(0.1, 0.1)):
    """true_size() on outlines of a box with large roundings, both box types fitted; true, fits: (kind, half length, half
    width, height, large rounding's raw); losses: the fit's own. -> res, kind, size (mm)"""
    views, Tbp, up = _sharp_views(monkeypatch)[:2], np.eye(4), [-3.0, -3.0]
    monkeypatch.setattr(heldout, "SIZE_RAYS", 4000)            # quicker; these outlines have no errors to tell apart
    Tbp[2, 3] = TABLE_Z

    def hyps(boxes):
        return Hyps([b[0] for b in boxes], t32([[0.42, 0.10, 0.4, *np.log(b[1:4]), *(b[4:6] if b[0] == "sq" else (b[4], -3.0) if b[4]
                                                                                  else up)] for b in boxes]))
    V, F = heldout.shape_mesh(dict(best=0, Tbp=Tbp), hyps([true]))
    sil = [(v, heldout.silhouette(V, F, v), np.zeros((H, W), bool)) for v, *_ in views]
    hyp = hyps(fits)
    res = dict(best=best, Tbp=Tbp.copy(), dims=[tuple(float(v[i]) for v in hyp.dims()) for i in range(len(fits))],
               loss=list(losses), shape=[{} for _ in fits], raw=hyp.raw.cpu().numpy().copy(), base_dz_mm=0)
    if lean:
        res.update(Tbp=lean(Tbp), upright=Tbp.copy(), tilt_deg=[0.0, 3.0])
    said = []
    heldout.true_size(res, hyp, sil, log=said.append)
    a, b, h = res["dims"][res["best"]]
    assert np.allclose(res["raw"][res["best"]][3:6], np.log([a, b, h]), atol=1e-4)
    return res, hyp.kinds[res["best"]], np.array([2 * a, 2 * b, h]) * 1000, said


STANDING, LYING = ("rbox", 0.060, 0.040, 0.050, 1.0), ("lay", 0.060, 0.020, 0.075, 1.0)


def _fits(true):
    a, b, h = (1000 * np.array(true[1:4]) - [4, 2, 3]) / 1000
    return [("rbox", a, b, h, true[4]), ("lay", a, b, h, true[4])]


def test_true_size_takes_the_other_box_type_when_the_outlines_are_clearly_its(monkeypatch):
    """The fit chose the wrong one of the two box types: its size is wrong with it. The type is put right, in both
    directions, and one that is right stays."""
    for true in (STANDING, LYING):
        for best in (0, 1):
            res, kind, size, said = _rounded(monkeypatch, true, _fits(true), best)
            wrong = true[0] != ("rbox", "lay")[best]
            assert kind == true[0] and res["size"]["taken"], (true, best, kind, size)
            assert np.abs(size - np.array([2000, 2000, 1000]) * true[1:4]).max() < 2.5, (true, best, size)
            assert any("ask for" in s for s in said) == wrong, said


def test_the_fitted_type_is_solved_only_until_it_cannot_lose(monkeypatch):
    """... and all comes out as when it is solved to the end."""
    size, cut = heldout._size, []

    def spy(*a, enough=None, **k):
        out = size(*a, **k, **({} if ends else dict(enough=enough)))
        if enough is not None and not ends:
            cut.append(out[1] is None)
        return out
    monkeypatch.setattr(heldout, "_size", spy)
    for true, best in ((STANDING, 0), (STANDING, 1), (LYING, 0), (("rbox", 0.060, 0.040, 0.050, None), 1)):
        got = []
        for ends in (True, False):
            got.append(_rounded(monkeypatch, true, _fits(true), best))
        (a, _, _, said), (b, _, _, as_said) = got
        assert said == as_said and a["best"] == b["best"] and a["size"] == b["size"] and np.array_equal(a["raw"], b["raw"]), (true, best)
    assert cut == [True, False, False, True]


def test_a_rounded_body_is_a_box_where_the_outlines_are_a_boxs_as_much(monkeypatch):
    """The fit took a rounded body, 12 mm too large each way (depth from a third side that lies some mm off bends a box
    so: the 12-03 parcel). The outlines are the box's: it is a box again, of its size. A body that is round stays, a box
    without faces is no box, and one that the outlines, each at its best, are clearly nearer to stays too."""
    def body(a, b, h):
        return "sq", a, b, h, 0.0, 0.0
    a, b, h = STANDING[1:4]
    gain, bare = heldout.SIZE_TYPE_GAIN, heldout.SIZE_ROUND
    for true, gain, bare, kind in ((STANDING, gain, bare, "rbox"), (body(a, b, h), gain, bare, "sq"),
                                   (STANDING, -1.0, bare, "sq"), (STANDING, gain, 0.0, "sq")):
        monkeypatch.setattr(heldout, "SIZE_TYPE_GAIN", gain)
        monkeypatch.setattr(heldout, "SIZE_ROUND", bare)
        res, got, size, said = _rounded(monkeypatch, true, [_fits(true)[0][:4] + (1.0,), body(a + 0.012, b + 0.012, h)], 1)
        assert got == kind and ("alone" in "".join(said)) == (true == STANDING and bare > 0), (true, gain, bare, size, said)
        assert kind == "sq" or np.abs(size - [120, 80, 50]).max() < 2.5, size


def test_true_size_keeps_the_type_when_the_outlines_do_not_tell(monkeypatch):
    """A sharp box is the same box in both types; and a type that wins is not taken when its size does not pass, or
    when its outlines miss too (a thing that is no box: the 12-20 toy)."""
    sharp = ("rbox", 0.060, 0.040, 0.050, None)
    for best in (0, 1):
        res, kind, size, _ = _rounded(monkeypatch, sharp, _fits(sharp), best)
        assert res["best"] == best and np.abs(size - [120, 80, 50]).max() < 2.5, (best, kind, size)
    with monkeypatch.context() as mp:
        mp.setattr(heldout, "SIZE_MISS_PX", 0.01)
        res, kind, size, said = _rounded(mp, LYING, _fits(LYING), 0)
        assert kind == "rbox" and "lay, not rbox: not taken" in "".join(said), (kind, said)
    monkeypatch.setattr(heldout, "SIZE_CHANGE_M", 0.0)
    res, kind, size, said = _rounded(monkeypatch, LYING, _fits(LYING), 0)
    assert kind == "rbox" and not res["size"]["taken"] and "not taken" in "".join(said), (kind, said)
    assert np.allclose(size, [112, 36, 72], atol=0.1), size


def test_another_type_does_not_take_over_the_lean_of_the_fitted_one(monkeypatch):
    def lean(T):
        T = T.copy()
        T[:3, :3] = heldout.tilt_matrix(0.4, 0.0, np.radians(3.0))
        return T
    res, kind, size, _ = _rounded(monkeypatch, LYING, _fits(LYING), 0, lean)
    assert kind == "lay" and res["tilt_deg"] == [0.0, 0.0] and np.array_equal(res["Tbp"], res["upright"]), (kind, res["tilt_deg"])
    assert np.abs(size - [120, 40, 75]).max() < 2.5, size


def test_what_is_solved_to_the_minimum_is_solved_once_and_only_where_it_can_change_something(monkeypatch):
    """Each solve to the very minimum takes time in every scan. None where the fit itself told the types apart, or where the
    outlines are further off than solving on can mend; and none twice but the fitted type's, when its size is refused: the
    first stopped where the type could not lose any more."""
    solved, LBFGS = [], torch.optim.LBFGS

    class Counted(LBFGS):
        def step(self, closure):
            solved.append(1)
            return super().step(closure)
    monkeypatch.setattr(torch.optim, "LBFGS", Counted)

    def run(best, losses=(0.1, 0.1), **limits):
        solved.clear()
        with monkeypatch.context() as mp:
            for k, v in limits.items():
                mp.setattr(heldout, k, v)
            res, kind, *_ = _rounded(mp, LYING, _fits(LYING), best, losses=losses)
        return kind, res["size"]["taken"], len(solved)
    assert run(0) == ("lay", True, 2)                                          # both types, and the winner's is its size
    apart = 0.1 + 2 * heldout.SIZE_TYPE_OPEN
    assert run(1, (apart, 0.1)) == ("lay", True, 0)
    assert run(1, SIZE_CHANGE_M=0.0) == ("lay", False, 3)                      # refused: solved on to the minimum
    assert run(1, (apart, 0.1), SIZE_CHANGE_M=0.0) == ("lay", False, 1)        # ... or solved for the first time
    assert run(1, (apart, 0.1), SIZE_CHANGE_M=0.0, SIZE_MISS_FAR=0.0) == ("lay", False, 0)


def test_the_arm_cameras_height_moves_a_box_only_by_what_is_known_of_it(monkeypatch):
    """The arm camera's height against a fitted one 3 mm too tall: right within 1 mm, and the box stays where it was. A
    can, a leaning box, one nothing was measured of and an open box whose floor was read stay as they are."""
    def case(tall, soft=(-3.0, -3.0), kind="rbox", **more):
        raw = np.array([[0.42, 0.10, 0.4, *np.log((0.06, 0.04, 0.053)), *soft]], np.float32)
        hyp = Hyps([kind], t32(raw))
        res = dict(best=0, Tbp=np.eye(4), dims=[tuple(float(x[0]) for x in hyp.dims())], shape=[{}], raw=raw.copy(), **more)
        heldout.take_height(res, hyp, lambda *a: tall)
        if tall and abs(tall[0] - 0.053) > 0.03:
            assert res["tall"] is None                                  # nor do the outlines hear of it
        return res["dims"][0][2], np.array_equal(np.delete(res["raw"][0], 5), np.delete(raw[0], 5)), np.array_equal(res["raw"], raw)
    h, stays, _ = case((0.050, 0.0008, 20))
    assert abs(h - 0.050) < 0.001 and stays
    assert case((0.050, 0.020, 20))[0] > 0.0525                         # one hardly known hardly moves it
    for same in (case(None), case((0.004, 0.0005, 40)), case((0.050, 0.0008, 20), tilt_deg=[0.0, 4.0]), case((0.050, 0.0008, 20), soft=(6.0, -3.0))):
        assert same[2]


def test_the_outlines_give_the_lengths_that_go_with_the_arm_cameras_height(monkeypatch):
    """_size with a height given: near it, and its cost is not there without one."""
    sil = _sharp_views(monkeypatch)[:2]

    def size(**tall):
        Tbp = np.eye(4)
        Tbp[2, 3] = TABLE_Z
        raw = np.array([[0.42, 0.10, 0.4, *np.log((0.060, 0.040, 0.054)), -3.0, -3.0]], np.float32)
        hyp, res = Hyps(["rbox"], t32(raw)), dict(best=0, Tbp=Tbp, dims=[(0.060, 0.040, 0.054)], shape=[{}], raw=raw.copy(), **tall)
        heldout.true_size(res, hyp, sil)
        return res["size"]["after_mm"]
    free, held = size(), size(tall=(0.047, 0.0005, 20))
    assert size(tall=None) == free
    assert held[2] < free[2] - 0.5, (free, held)


def test_no_arm_height_or_a_size_step_that_fails_gives_the_same_fit_to_the_last_bit(monkeypatch):
    monkeypatch.setattr(heldout, "tilt_box", lambda *a, **k: None)      # the time
    s = Scene()
    sil, dep = _entries(_views(s)[:2], "box")
    Tbp = np.eye(4)
    Tbp[2, 3] = TABLE_Z
    V = s.objects["box"][0]
    fit = lambda **k: heldout.fit_and_test("box", sil, dep, Tbp, V[V[:, 2] > TABLE_Z + 0.04], "fixed", log=lambda *a: None, cfg=dict(CFG, iters=6,
                                           sil_rays=500, free_rays=200, yaw_restarts=(0.0,)), **k)["res"]
    a, b, c = fit(), fit(tall=lambda *x: None), fit(tall=lambda *x: (0.050, 0.0002, 20))
    assert np.array_equal(a["raw"], b["raw"]) and a["dims"] == b["dims"]
    assert abs(c["dims"][c["best"]][2] - 0.050) < 0.001 and not np.array_equal(a["raw"], c["raw"])

    def half(res, hyp, *args, **k):
        hyp.raw += 0.1
        res.update(raw=None, dims=None, size="half")
        raise error
    monkeypatch.setattr(heldout, "true_size", lambda *args, **k: None)
    plain, said, error = fit(), [], ValueError("odd")
    monkeypatch.setattr(heldout, "true_size", half)
    left = fit(warn=said.append)
    assert np.array_equal(plain["raw"], left["raw"]) and plain["dims"] == left["dims"] and "size" not in left and "size error" in said[0]
    error = RuntimeError("CUDA out of memory")                          # the scan is built again when the GPU has room
    with pytest.raises(RuntimeError):
        fit()
