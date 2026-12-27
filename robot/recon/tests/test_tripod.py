"""The fitted tripod (teleop_recon.tripod) and the rig part and floating-piece rule that use it (surroundings)."""
import numpy as np

from synth import box, plane, TABLE_Z
from teleop_recon import export, raster, surfaces as sf, surroundings as su, tripod as tp
from teleop_recon.geom import look_at
from teleop_recon.prim import PinView

W, H = 320, 240
K = np.array([[260.0, 0, 159.5], [0, 260.0, 119.5], [0, 0, 1]])
N_UP = np.array([0.0, 0.0, 1.0])
D_UP = -TABLE_Z
MOUNT = np.array([0.0, 0.0, TABLE_Z + 0.45])
TRUE_X = np.array([0.03, 0.4, 0.1, -0.08, 0.26, 0.22, 0.30, 0.16, 0.012])


def _edges_closed(F):
    e = np.sort(np.vstack([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]), 1)
    _, c = np.unique(e, axis=0, return_counts=True)
    return (c == 2).all()


def _volume(V, F):
    return float(np.einsum("ij,ij->i", V[F[:, 0]], np.cross(V[F[:, 1]], V[F[:, 2]])).sum() / 6)


def test_tube_is_closed_outward_and_of_the_frustum_volume():
    p0, p1, r0, r1 = np.array([0.1, -0.2, 0.3]), np.array([0.3, 0.1, -0.1]), 0.02, 0.012
    V, N, U, F = tp.tube(p0, p1, r0, r1, 64, True, True)
    # the caps' rim vertices are separate from the side's: weld by position before counting edges
    _, inv = np.unique(np.round(V, 9), axis=0, return_inverse=True)
    assert _edges_closed(inv.ravel()[F])
    L = np.linalg.norm(p1 - p0)
    assert abs(_volume(V, F) / (np.pi * L * (r0 ** 2 + r0 * r1 + r1 ** 2) / 3) - 1) < 0.01   # > 0: outward
    assert U.min() >= 0 and U.max() <= 1


def test_the_fits_quick_mesh_is_the_tubes_mesh_bit_for_bit():
    rng = np.random.default_rng(0)
    m = tp.TripodModel([0.3, 0.1, 0.5], [0.02, -0.01, 0.9997], 0.0, 0.0)
    for x in rng.uniform([0.02, 0, -0.6, -0.6, 0.08, 0.08, 0.08, 0.02, 0.005], [0.15, 6, 0.6, 0.6, 0.7, 0.7, 0.7, 0.4, 0.02], (40, 9)):
        Vs, Fs, o = [], [], 0
        for _, p0, p1, r0, r1, c0, c1 in m.tubes(x):
            V, _, _, F = tp.tube(p0, p1, r0, r1, tp.SEG_FIT, c0, c1)
            Vs, Fs, o = Vs + [V], Fs + [F + o], o + len(V)
        V, F = m.mesh(x)
        assert np.array_equal(V, np.vstack(Vs)) and np.array_equal(F, np.vstack(Fs))


def test_model_puts_feet_on_the_plane_and_its_surface_at_distance_zero():
    m = tp.TripodModel(MOUNT, N_UP, D_UP, 0.0)
    tubes = {t[0]: t for t in m.tubes(TRUE_X)}
    for i, f in enumerate(TRUE_X[4:7]):
        foot = tubes[f"leg{i}"][2]
        assert abs(foot @ N_UP + D_UP) < 1e-9                                  # on the table's plane
        axis = MOUNT - (MOUNT @ N_UP + D_UP) * N_UP
        assert abs(np.linalg.norm(foot - axis) - f) < 1e-9                     # at its distance from the axis
    assert np.allclose(tubes["hub"][1], MOUNT)
    V, F = m.mesh(TRUE_X)
    assert np.median(m.dist(V, TRUE_X)) < 1e-6
    # bounds: a foot past the limit and a hub taller than the mount allows are clipped
    x = m.clip(np.r_[0.5, TRUE_X[1:4], 2.0, TRUE_X[5:]])
    assert x[0] <= 0.45 - 0.10 + 1e-9 and x[4] == tp.TripodModel.HI[4]


def _view():
    T = look_at((0.9, 0.35, TABLE_Z + 0.35), (0.0, 0.0, TABLE_Z + 0.2))
    return T, PinView("v", "plate", K, T, W, H)


def _body():
    Vb, Fb = box((0.0, 0.0, MOUNT[2]), (0.11, 0.04, 0.04))
    return Vb, Fb


def _scene(x=TRUE_X):
    """A plate of the true tripod (dark legs) and its body (light) over a grey table; its mask; depth points of the
    upper legs."""
    m = tp.TripodModel(MOUNT, N_UP, D_UP, 0.0)
    T, view = _view()
    Vt, Ft = m.mesh(x, seg=16)
    Vb, Fb = _body()
    Vtab, Ftab = plane(-1.0, 1.0, -1.0, 1.0, step=0.25)
    parts = [(Vt, Ft, (60, 45, 30)), (Vb, Fb, (225, 225, 225)), (Vtab, Ftab, (120, 120, 125))]
    Vs, Fs, Cs, o = [], [], [], 0
    for V, F, c in parts:
        Vs.append(V)
        Fs.append(F + o)
        Cs.append(np.tile(np.asarray(c, np.float32) / 255, (len(V), 1)))
        o += len(V)
    d, tri, a = raster.render(np.vstack(Vs), np.vstack(Fs), T, K, W, H, attrs=np.vstack(Cs))
    img = (np.clip(a[0].cpu().numpy(), 0, 1) * 255 + 0.5).astype(np.uint8)
    zr = raster.render(np.vstack([Vt, Vb]), np.vstack([Ft, Fb + len(Vt)]), T, K, W, H)[0][0].cpu().numpy()
    zall = d[0].cpu().numpy()
    mask = (zr > 0) & (np.abs(zr - zall) < 1e-4)
    pm = dict(cid="v", img=img.astype(np.float32) / 255, img8=img, ok=np.ones((H, W), bool), K=K, T=T, w=W, h=H,
              view=view, upto=np.full((H, W), np.inf))
    upper = Vt[(Vt @ N_UP + D_UP) > 0.25]
    return m, pm, mask, upper, (Vb, Fb), zall


def test_fitter_recovers_a_synthetic_tripod_from_its_silhouette_and_depth():
    m, pm, mask, upper, body, _ = _scene()
    F = tp.Fitter(m, pm, np.zeros((H, W), np.float32), body, mask, upper)
    x, c = F.refine(F.coarse(), iters=300)
    assert F.iou(x) > 0.8
    feet_true = np.array([t[2] for t in m.tubes(TRUE_X) if t[0].startswith("leg")])
    feet = np.array([t[2] for t in m.tubes(x) if t[0].startswith("leg")])
    # each true foot has a fitted one within 4 cm (the legs' order may differ)
    dd = np.linalg.norm(feet_true[:, None] - feet[None], axis=2)
    assert dd.min(1).max() < 0.04


def test_no_evidence_draws_no_tripod_and_never_asks_sam():
    T, view = _view()
    pm = dict(cid="v", img=np.zeros((H, W, 3), np.float32), img8=np.zeros((H, W, 3), np.uint8),
              ok=np.ones((H, W), bool), K=K, T=T, w=W, h=H, view=view)
    calls = []

    def seg(img, box_, pts):
        calls.append(1)
        return np.zeros(img.shape[:2], bool), 0.0
    sp = sf.Support("support", N_UP, D_UP, np.zeros((3, 3)) + [0, 0, TABLE_Z])
    vw = dict(vid="v", pm=pm, dview=view, D=np.zeros((H, W), np.float32), okc=np.ones((H, W), bool),
              steady=np.ones((H, W), bool), drop=np.zeros((H, W), bool), scene=np.zeros((H, W), np.float32),
              body_fn=lambda P: np.zeros(len(P), bool))
    model, x, ev = tp.fit_tripod("c", MOUNT, sp, TABLE_Z - 0.75, [vw], _body(), seg, log=lambda *a: None)
    assert model is None and x is None and ev["parameters"] is None and "not drawn" in ev["why"]
    assert ev["views"]["v"]["depth_points"] == 0 and not calls


def test_rig_part_holds_body_and_tripod_in_one_mesh_and_atlas():
    m, pm, mask, upper, body, zall = _scene()
    S = su.Surroundings.__new__(su.Surroundings)
    S.mp = {"v": pm}
    Vb, Fb = body
    body_part = dict(name="camera_c", label="b", V=Vb, N=np.tile(N_UP, (len(Vb), 1)),
                     UV=np.random.default_rng(0).random((len(Vb), 2)), F=Fb, cls=np.full(len(Vb), 2, np.uint8),
                     tex=np.full((192, 192, 3), 200, np.uint8), cls_tex=np.full((192, 192), 255, np.uint8),
                     optional=False, unlit=True, texel_completed_share=1.0, meta=dict(kind="camera", camera="c"))
    on = np.ones((192, 192), bool)
    rig = dict(model=m, x=TRUE_X, ev=dict(views={"v": {"used": True}}, parameters={}), masks={"v": mask},
               points=upper)
    p = S._rig_part("c", body_part, on, rig, {"v": zall})
    assert p["name"] == "rig_c" and p["meta"]["kind"] == "rig" and p["meta"]["camera"] == "c"
    assert export.check_part(p)
    nb = len(Vb)
    assert len(p["V"]) > nb and (p["cls"][:nb] == 2).all() and set(np.unique(p["cls"][nb:])) <= {0, 1}
    assert (p["cls"][nb:] == 0).any()                                    # near the depth points: measured geometry
    h, w = p["tex"].shape[:2]
    assert h >= 192 and w > 192
    # the body's UVs stay in the atlas's left 192 columns; the tripod's lie right of them
    assert (p["UV"][:nb, 0] * w <= 192 + 1e-6).all() and (p["UV"][nb:, 0] * w >= 192).all()
    # the strips facing the camera are seen, and dark like the legs
    seen = p["cls_tex"][:, 194:] == 0
    assert seen.any() and 0 < p["meta"]["tripod"]["seen_texel_share"] < 0.7
    assert np.median(p["tex"][:, 194:][seen], 0).max() < 110
    assert 0 < p["texel_completed_share"] < 1
    # a wire across the picture leaves none of its blue on the legs behind it
    pm["img"][H // 2 - 8:H // 2 + 8] = 0.1, 0.3, 0.9

    def blue():
        t = S._rig_part("c", body_part, on, rig, {"v": zall})["tex"][:, 194:].astype(int)
        return int((t[..., 2] - t[..., 0] > 60).sum())
    before = blue()
    pm["upto"][H // 2 - 10:H // 2 + 10] = 0.2
    assert before > 50 and blue() == 0
    # without a tripod: the body alone, renamed
    q = S._rig_part("c", body_part, on, dict(model=None, x=None, ev=dict(why="none"), masks={}, points=None), {})
    assert q["name"] == "rig_c" and q["meta"]["kind"] == "rig" and q["meta"]["tripod"] is None
    assert len(q["V"]) == nb


def test_drop_floating_keeps_what_rests_on_something_and_drops_flakes():
    g = np.mgrid[0.0:0.6:0.01, -0.3:0.3:0.01].reshape(2, -1).T
    sp = sf.Support("support", N_UP, D_UP, np.c_[g, np.full(len(g), TABLE_Z)])
    Vs_, Fs_, _ = sp.mesh()
    S = su.Surroundings.__new__(su.Surroundings)
    S.sp, S.scan, S.centre, S.R, S.floor_h = sp, [dict(name="support", V=Vs_, F=Fs_, meta={})], \
        np.array([0.3, 0.0, TABLE_Z - 0.75]), 2.5, -0.75
    S.log = lambda *a: None
    rest = plane(0.5, 0.8, -0.1, 0.1, z=TABLE_Z + 0.005, step=0.02)           # beside the box, on the table
    flake = plane(0.2, 0.3, 0.6, 0.65, z=TABLE_Z + 0.3, step=0.02)             # 0.11 m across, mid-air
    sheet = plane(-0.6, -0.1, 0.6, 0.9, z=TABLE_Z + 0.3, step=0.05)            # 0.58 m across, mid-air
    on_rig = plane(-0.5, -0.45, -0.5, -0.45, z=TABLE_Z + 0.3, step=0.025)      # touches the rig below
    rigV, rigF = box((-0.475, -0.475, TABLE_Z + 0.2), (0.05, 0.05, 0.09))

    def join(*ms):
        V = np.vstack([m_[0] for m_ in ms])
        off = np.cumsum([0] + [len(m_[0]) for m_ in ms[:-1]])
        return V, np.vstack([m_[1] + o for m_, o in zip(ms, off)])
    meshes = {"a": join(rest, flake), "b": join(sheet, on_rig)}
    out, info = S._drop_floating(meshes, {"c": (rigV, rigF)}, None)
    assert len(info) == 4
    r_rest = [r for r in info if r["camera"] == "a" and "table" in r["touches"]]
    r_flake = [r for r in info if r["camera"] == "a" and not r["touches"]]
    assert len(r_rest) == 1 and r_rest[0]["kept"] and len(r_flake) == 1 and not r_flake[0]["kept"]
    r_sheet = [r for r in info if r["camera"] == "b" and r["across_m"] > su.FLOAT_KEEP_M]
    r_rig = [r for r in info if r["camera"] == "b" and "rig" in r["touches"]]
    assert len(r_sheet) == 1 and r_sheet[0]["kept"] and not r_sheet[0]["touches"]   # large: kept though floating
    assert len(r_rig) == 1 and r_rig[0]["kept"]
    assert len(out["a"][1]) == len(rest[1])


def _surface(p0, p1, r, step=0.004):
    """Points on a tube of radius r from p0 to p1: a leg, a bottle."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    e1, e2 = tp.frame((p1 - p0) / np.linalg.norm(p1 - p0))
    t, a = np.meshgrid(np.arange(0, 1, step / np.linalg.norm(p1 - p0)), np.arange(0, 2 * np.pi, 0.5))
    t, a = t.ravel()[:, None], a.ravel()[:, None]
    return p0 + t * (p1 - p0) + r * (np.cos(a) * e1 + np.sin(a) * e2)


def _build_with(P, X):
    """Build in front of drop_legs: one seed of points P with one mask, X the right camera's depth, the left camera
    over MOUNT."""
    from types import SimpleNamespace as NS
    from teleop_recon.build import Build
    T = np.eye(4)
    T[:3, :3] = [[1, 0, 0], [0, 0, -1], [0, 1, 0]]       # level, upright, looking along +y
    T[:3, 3] = -T[:3, :3] @ (MOUNT - su.mount_of(T, N_UP)[0])
    assert np.allclose(su.mount_of(T, N_UP)[0], MOUNT)
    b = object.__new__(Build)
    b.plane, b.log, b.plate = (N_UP, D_UP), lambda *a: None, {"left": dict(T=T)}
    b.median_depth = {"left": (None, None), "right": (NS(backproject=lambda u, v, m: X), np.ones((2, 2)))}
    b.seeds, b.masks = [NS(id=0, on=None, P=P)], {0: ["its one mask"]}
    b.drop_legs()
    return b


FOOT, TOP = np.array([0.20, 0.10, TABLE_Z]), MOUNT - [0, 0, 0.03]


def test_a_leg_of_a_cameras_own_tripod_is_no_object():
    leg = _surface(FOOT, TOP, 0.01)
    b = _build_with(leg[leg[:, 2] < TABLE_Z + 0.2], leg)
    assert len(b.seeds) == 1 and not b.masks              # no mask: parts_geometry makes no object of it


def test_an_object_by_a_tripod_with_as_little_evidence_stays():
    leg = _surface(FOOT, TOP, 0.01)
    # a pen leaning exactly at the mount, which ends; a bottle upright under the camera; one beside the leg
    pen = _surface(FOOT, FOOT + 0.45 * (TOP - FOOT), 0.008)
    assert _build_with(pen, pen).masks
    for at in ([0.0, 0.0, 0.0], FOOT - [0.05, 0.0, TABLE_Z]):
        bottle = _surface(np.array([*at[:2], TABLE_Z]), [*at[:2], TABLE_Z + 0.2], 0.03)
        assert _build_with(bottle, np.concatenate([bottle, leg])).masks
    # a real thing touching the leg: one cluster, and it stays
    low = leg[leg[:, 2] < TABLE_Z + 0.2]
    cube = _surface(FOOT + [0.04, 0, 0], FOOT + [0.04, 0, 0.06], 0.03)
    assert _build_with(np.concatenate([low, cube, cube + [0.05, 0, 0]]), np.concatenate([leg, cube])).masks
