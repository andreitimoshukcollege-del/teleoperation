"""The surroundings layer: the Femto Bolt body model, the masked depth mesh, the local table level, the depth's flat
test for the support's matte, and the whole layer on a synthetic bench (a table wider than the workspace box, a pole
beside it, an object the scan already draws, two fixed cameras facing each other)."""
import numpy as np

from synth import box, cylinder, plane, K, W, H, TABLE_Z
from teleop_recon import export, raster, surfaces as sf, surroundings as su, tableoutline, texture as tx, wirestep
from teleop_recon.geom import look_at
from teleop_recon.prim import PinView


# ------------------------------------------------------------------------------------------------- the body
def test_camera_mesh_is_a_closed_outward_stadium_prism_of_the_drawn_size():
    for cx in (su.CAMERA_X_END, su.CAMERA_X_MID):
        V, N, UV, F = su.camera_mesh(cx)
        assert np.allclose(np.linalg.norm(N, axis=1), 1)
        assert UV.min() >= 0 and UV.max() <= 1
        ext = V.max(0) - V.min(0)
        assert np.allclose(ext, [su.CAMERA_L, su.CAMERA_H, su.CAMERA_D], atol=1e-6)
        assert np.isclose(V[:, 2].max(), su.CAMERA_FRONT_M) and np.isclose(V[:, 0].mean(), cx, atol=0.01)
        # outward: every face's normal points away from the body's centre
        c = np.array([cx, 0, su.CAMERA_FRONT_M - su.CAMERA_D / 2])
        fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
        fc = V[F].mean(1)
        assert ((fn * (fc - c)).sum(1) > 0).all()
        # closed: the signed volume is the stadium's area times the depth
        vol = np.einsum("ij,ij->i", V[F[:, 0]], np.cross(V[F[:, 1]], V[F[:, 2]])).sum() / 6
        r = su.CAMERA_H / 2
        area = np.pi * r * r + (su.CAMERA_L - su.CAMERA_H) * su.CAMERA_H
        assert abs(vol - area * su.CAMERA_D) < 0.03 * area * su.CAMERA_D


def test_camera_texel_points_lie_on_the_body_and_inside_body_agrees():
    cx = su.CAMERA_X_END
    X, on = su.camera_texel_points(cx, 96, 96)
    P = X[on]
    assert on.mean() > 0.8
    assert su.inside_body(P, cx, grow=1e-6).all()
    front = P[np.isclose(P[:, 2], su.CAMERA_FRONT_M)]
    assert len(front) > 100
    assert not su.inside_body(front + np.array([0, 0, 0.02]), cx).any()   # 2 cm in front of the front face
    assert not su.inside_body(np.array([[cx, su.CAMERA_H, 0.0]]), cx)[0]


# ------------------------------------------------------------------------------------------------- the depth mesh
def test_masked_grid_mesh_joins_kept_pixels_and_not_depth_jumps():
    T = look_at((0, 0, 1.0), (0, 0, 0))
    view = PinView("d", "d", K, T, W, H)
    D = np.full((H, W), 1.0, np.float32)
    D[:, W // 2:] = 1.5                                   # a jump: no quad across it
    keep = np.ones((H, W), bool)
    keep[:10] = False
    V, F = su.masked_grid_mesh(view, D, keep)
    assert len(F) == 2 * ((H - 11) * (W - 2))             # every 2x2 kept block but the jump's column
    pix = np.unique(F)
    assert (pix // W >= 10).all()


def test_local_level_follows_a_raised_table_and_keeps_a_bump():
    h, w = 120, 160
    hs = np.zeros((h, w))
    hs[:, 80:] = 0.010                                   # a second table, 10 mm higher
    bump = np.zeros((h, w), bool)
    bump[50:56, 30:36] = True
    hs[bump] = 0.030
    lvl = su.local_level(hs, np.ones((h, w), bool))
    assert np.abs(lvl[:, :70]).max() < 1e-9 and np.abs(lvl[:, 90:] - 0.010).max() < 1e-9
    assert (hs - lvl)[bump].min() > 0.025                # the bump stays above its local level


def test_support_flat_tells_a_flat_table_from_a_heap():
    T = look_at((0.3, 0.0, 0.5), (0.3, 0.0, TABLE_Z))
    view = PinView("d", "d", K, T, W, H)
    V, F = plane(0.0, 0.6, -0.3, 0.3)
    Vb, Fb = box((0.3, 0.0, TABLE_Z), (0.06, 0.06, 0.012))          # a 12 mm heap
    D = raster.render(np.vstack([V, Vb]), np.vstack([F, Fb + len(V)]), T, K, W, H)[0][0].cpu().numpy()
    X = np.array([[0.15, 0.1, TABLE_Z], [0.3, 0.0, TABLE_Z], [2.0, 2.0, TABLE_Z]])
    flat = su.support_flat(X, {"c": (view, D)}, np.array([0, 0, 1.0]), -TABLE_Z)
    assert flat.tolist() == [True, False, False]          # the table; the heap; a point no camera sees


def test_matte_flattens_a_dark_blob_only_where_the_depth_says_flat():
    """Two dark blobs 3 cm across (wider than MATTE_BLOB_M, narrower than the shading filter): both become the median
    colour without a flat mask; with one that says the second rises off the table, that one stays dark."""
    h, w = 120, 120
    img = np.full((h, w, 3), 120, np.uint8)
    yy, xx = np.mgrid[0:h, 0:w]
    disc = lambda y, x, r: (yy - y) ** 2 + (xx - x) ** 2 < r ** 2
    img[disc(40, 40, 5) | disc(80, 80, 5)] = 30
    known = np.ones((h, w), bool)
    out, med = tx.matte_support(img, known, 0.003, flat=~disc(80, 80, 9))
    m = med.mean() * 255
    L = out.astype(float).mean(-1)
    assert np.abs(L[disc(40, 40, 3)] - m).max() < 4        # the flat one: the median colour
    assert L[disc(80, 80, 3)].mean() < 0.6 * m              # the heap: kept dark
    L0 = tx.matte_support(img, known, 0.003)[0].astype(float).mean(-1)
    assert np.abs(L0[disc(80, 80, 3)] - m).max() < 4       # without the depth: flattened, as before


def test_flying_pixels_are_the_ones_between_an_edge_and_not_a_thin_thing():
    h, w = 40, 60
    D = np.full((h, w), 2.0, np.float32)
    D[:, :20] = 1.0                                       # an edge ...
    D[:, 20] = 1.5                                        # ... with a mixed column on it
    D[:, 40] = 0.8                                        # a leg one pixel wide in front of the wall
    D[:, 50:] = np.linspace(2.0, 2.2, 10)[None]           # a slope
    fly = su.flying_pixels(D)
    assert fly[2:-2, 20].all()
    assert not fly[:, 40].any() and not fly[:, 50:].any() and not fly[:, :19].any()


def test_near_step_marks_both_sides_of_a_depth_step_and_the_rim_of_missing_depth():
    z = np.full((9, 12), 2.0)
    z[:, 6:] = 1.0                      # a near surface beside a far one
    z[0, 0] = 0.0                       # a pixel without depth
    e = su.near_step(z, 1)
    assert e[4, 5] and e[4, 6] and not e[4, 3] and not e[4, 9]
    assert e[1, 1] and e[0, 1] and not e[0, 0]   # next to the hole, and the hole itself is no depth, not a step
    assert not su.near_step(z, 0).any()
    assert su.near_step(np.where(np.arange(12) < 6, 1.0, 1.03)[None].repeat(5, 0), 1).sum() == 0   # 3 cm is a slope


def test_seen_past_is_free_space_for_another_camera():
    T = look_at((0, 0, 1.0), (0, 0, 0))
    view = PinView("o", "o", K, T, W, H)
    D = np.full((H, W), 2.0, np.float32)                  # it sees a wall 2 m away
    C = view.C
    ray = np.array([0.0, 0.0, -1.0])
    P = np.array([C + 1.0 * ray, C + 1.98 * ray, C + 3.0 * ray, C + np.array([5.0, 0, -1.0])])
    assert su.seen_past(P, view, D).tolist() == [True, False, False, False]
    D2 = D.copy()
    D2[H // 2 - 1:H // 2 + 2, W // 2 - 1:W // 2 + 2] = 1.0   # it measured something there itself
    assert not su.seen_past(P[:1], view, D2)[0]


def test_drop_confetti_keeps_pieces_and_drops_flakes():
    V, F = plane(0.0, 0.3, 0.0, 0.3, step=0.02)            # a piece 0.42 m across
    Vf = np.array([[2.0, 0, 0], [2.01, 0, 0], [2.0, 0.01, 0]])  # a flake
    Va, Vb = np.vstack([V, Vf]), np.vstack([F, np.array([[0, 1, 2]]) + len(V)])
    Vk, Fk, dropped = su.drop_confetti(Va, Vb)
    assert dropped == 1 and len(Fk) == len(F) and Vk[:, 0].max() < 1.0
    # strips 5 mm apart (a leg in pieces at depth-bin edges) are one piece
    strips = [plane(0.0, 0.03, 0.0 + k * 0.035, 0.03 + k * 0.035, step=0.003) for k in range(3)]
    Vs = np.vstack([v for v, _ in strips])
    Fs = np.vstack([f + sum(len(v) for v, _ in strips[:i]) for i, (_, f) in enumerate(strips)])
    assert su.drop_confetti(Vs, Fs)[2] == 0


def test_carve_faces_drops_what_stands_in_front_of_an_object_or_in_free_space():
    T = look_at((0, 0, 1.0), (0, 0, 0))
    view = PinView("o", "o", K, T, W, H)
    S = su.Surroundings.__new__(su.Surroundings)
    Vo, Fo = box((0, 0, 0), (0.1, 0.1, 0.1))
    S.scan = [dict(name="o", V=Vo, F=Fo, meta=dict(kind="object"))]
    S.mp = {"o": dict(T=T, K=K, w=W, h=H, view=view)}
    S.depth_views = {}                                                 # no measured depth: only the object rule
    tri = np.array([[0, 1, 2]])
    def face(x, y, z):
        return np.array([[x, y, z], [x + 0.01, y, z], [x, y + 0.01, z]])
    V = np.vstack([face(0, 0, 0.5), face(0.15, 0, 0.5)])             # above the object; beside it
    F = np.vstack([tri, tri + 3])
    (Vk, Fk), n = S._carve_faces(V, F)
    assert n == 1 and Fk.tolist() == [[3, 4, 5]]
    S.scan = []
    S.depth_views = {"o": (view, np.full((H, W), 1.0, np.float32))}    # it sees the floor (z = 0) everywhere
    (Vk, Fk), n = S._carve_faces(V, F)                                  # the camera sees the floor past both
    assert n == 2
    S.depth_views = {"o": (view, np.full((H, W), 0.5, np.float32))}    # it measured them itself
    assert S._carve_faces(V, F)[1] == 0


def test_bench_keeps_the_table_and_tripods_and_drops_the_room():
    g = np.mgrid[0.0:0.6:0.005, -0.3:0.3:0.005].reshape(2, -1).T
    sp = sf.Support("support", np.array([0, 0, 1.0]), -TABLE_Z, np.c_[g, np.full(len(g), TABLE_Z)])
    S = su.Surroundings.__new__(su.Surroundings)
    S.sp, S._ext_cells, S.debug, S.info = sp, None, {"c": {}}, {}
    T = look_at((-0.8, 0.0, 0.3), (0.3, 0.0, TABLE_Z))
    P = np.array([[0.65, 0.0, TABLE_Z + 0.02],            # just past the box's edge: the table's margin
                  [-0.8, 0.3, TABLE_Z - 0.4],             # under the camera: its tripod
                  [0.3, 1.5, TABLE_Z + 0.3],              # across the room
                  [-0.2, -0.3, TABLE_Z]])                 # 0.2 m past the table, 0.67 m from the camera
    c = dict(P=P.reshape(1, 4, 3), keep=np.ones((1, 4), bool), stats={})
    S._bench({"c": c}, {"c": (T, su.CAMERA_X_END)})
    assert c["keep"][0].tolist() == [True, True, False, False]


# ------------------------------------------------------------------------------------------------- the layer
def _bench(pole_xy=(0.3, 0.45)):
    """A table 1.6 x 1.2 m (the workspace box: its middle 0.6 x 0.6 m), a pole 0.35 m beside the box, an object on the
    table the scan draws, a floor 0.75 m down; two fixed cameras facing each other across the table."""
    table = plane(-0.5, 1.1, -0.6, 0.6, step=0.05)
    pole = cylinder((pole_xy[0], pole_xy[1], TABLE_Z), 0.03, 0.03, 0.45, n=16)
    obj = box((0.3, 0.0, TABLE_Z), (0.10, 0.10, 0.08))
    floor = plane(-2.0, 2.6, -2.0, 2.0, z=TABLE_Z - 0.75, step=0.5)
    meshes = {"table": table, "pole": pole, "obj": obj, "floor": floor}
    colours = {"table": (110, 110, 115), "pole": (200, 40, 40), "obj": (40, 160, 60), "floor": (220, 220, 220)}
    Ts = {"left": look_at((-0.45, 0.25, 0.25), (0.35, 0.05, TABLE_Z)),
          "right": look_at((1.05, -0.25, 0.25), (0.25, 0.05, TABLE_Z))}
    Vs, Fs, cols, n = [], [], [], 0
    for k, (V, F) in meshes.items():
        Vs.append(V)
        Fs.append(F + n)
        cols.append(np.tile(np.asarray(colours[k], np.float32) / 255, (len(V), 1)))
        n += len(V)
    Vall, Fall, Call = np.vstack(Vs), np.vstack(Fs), np.vstack(cols)
    plates, depth = {}, {}
    for cid, T in Ts.items():
        d, tri, a = raster.render(Vall, Fall, T, K, W, H, attrs=Call)
        d, a = d[0].cpu().numpy(), a[0].cpu().numpy()
        img = (np.clip(a, 0, 1) * 255 + 0.5).astype(np.uint8)
        plates[cid] = dict(img=img, valid=np.ones((H, W), bool), K=K, T=T, w=W, h=H)
        depth[cid] = (PinView(f"{cid} depth", cid, K, T, W, H), d.astype(np.float32))
    # the support: what the scan drew of the table (its middle, the workspace box)
    g = np.mgrid[0.0:0.6:0.005, -0.3:0.3:0.005].reshape(2, -1).T
    sp = sf.Support("support", np.array([0, 0, 1.0]), -TABLE_Z, np.c_[g, np.full(len(g), TABLE_Z)])
    Vs_, Fs_, _ = sp.mesh()
    scan = [dict(name="support", V=Vs_, F=Fs_, meta={}), dict(name="object_0", V=obj[0], F=obj[1], meta={"kind": "object"})]
    return sp, plates, depth, scan, meshes


def _no_sam(img, box_, pts):
    return np.zeros(img.shape[:2], bool), 0.0


def test_surroundings_on_a_synthetic_bench():
    sp, plates, depth, scan, meshes = _bench()
    S = su.Surroundings(sp, plates, depth, scan, floor_h=-0.75, centre=np.array([0.3, 0.0, TABLE_Z - 0.75]), R=2.5,
                        people=su.PeopleMasker(mode="off"), segmenter=_no_sam, log=lambda *a: None)
    parts = S.parts()
    by = {p["name"]: p for p in parts}
    assert {"rig_left", "rig_right", "support_extension"} <= set(by)
    assert any(k.startswith("surroundings_") for k in by)
    for p in parts:
        assert export.check_part(p), p["name"]
        assert p["optional"] is False and p["unlit"] is True
        assert 0.0 <= p["texel_completed_share"] <= 1.0
        assert p["cls_tex"].shape == p["tex"].shape[:2] and set(np.unique(p["cls_tex"])) <= {0, 255}
    # no tripod in this bench: each rig is its body alone, and says why
    assert by["rig_left"]["meta"]["kind"] == "rig" and (by["rig_left"]["cls"] == 2).all()
    assert by["rig_left"]["meta"]["tripod"] is None and by["rig_left"]["meta"]["tripod_why"]
    assert by["rig_left"]["meta"]["body"]["lens"]
    assert by["support_extension"]["meta"]["kind"] == "support_extension"
    # the bodies sit at the cameras: the left one's centre within its body's depth of the camera centre
    C = depth["left"][0].C
    assert np.linalg.norm(by["rig_left"]["V"].mean(0) - C) < 0.08
    # the pole is drawn; nothing is drawn inside the scan's object or on the table inside the box
    Vsur = np.vstack([p["V"] for p in parts if p["meta"]["kind"] == "surroundings"])
    r = np.linalg.norm(Vsur[:, :2] - [0.3, 0.45], axis=1)
    on_pole = (r < 0.05) & (Vsur[:, 2] > TABLE_Z + 0.05)
    assert on_pole.sum() > 50
    in_obj = (np.abs(Vsur[:, 0] - 0.3) < 0.04) & (np.abs(Vsur[:, 1]) < 0.04) & (Vsur[:, 2] < TABLE_Z + 0.07)
    assert not in_obj.any()
    assert sp.contains(Vsur).mean() < 0.02
    for p in parts:
        if p["meta"]["kind"] != "surroundings":
            continue
        seen = p["cls_tex"] == 0
        # the texels a step's mixed pixels would colour are filled from inside (EDGE_TEX_PX): at this 160x120 camera's
        # half-scale texture that band is a large share of a thin pole's
        assert seen.any() and p["meta"]["seen_texel_share"] > 0.4
    # the extension: on the plane, 1 mm under it, past the box, and grey like the table
    Ve = by["support_extension"]["V"]
    assert np.allclose(Ve[:, 2], TABLE_Z - su.EXT_DROP_M, atol=1e-9)
    assert (np.abs(Ve[:, 0] - 0.3) > 0.32).any() or (np.abs(Ve[:, 1]) > 0.32).any()
    t = by["support_extension"]["tex"][by["support_extension"]["cls_tex"] == 0]
    assert len(t) and np.abs(np.median(t, 0) - [110, 110, 115]).max() < 12


def test_the_told_table_past_the_box_is_drawn_and_painted_as_it_is_and_the_rest_stays():
    sp, plates, depth, scan, meshes = _bench()
    make = lambda scan, table: {p["name"]: p for p in su.Surroundings(
        sp, plates, depth, scan, floor_h=-0.75, centre=np.array([0.3, 0.0, TABLE_Z - 0.75]), R=2.5, table=table,
        people=su.PeopleMasker(mode="off"), segmenter=_no_sam, log=lambda *a: None).parts()}
    V, F, _ = sp.mesh()
    was = make(scan, None)
    E = np.array([(0.62, -0.31, TABLE_Z), (0.81, -0.20, TABLE_Z), (0.75, 0.33, TABLE_Z), (0.62, 0.30, TABLE_Z)])   # slanted, off the cells
    for past in ((E, np.array([(0, 1, 2), (0, 2, 3)]), np.array([0, 1, 1, 0], np.uint8)), None):
        now = make(scan, ((V, F), past))
        for k in was:
            if k != "support_extension":
                assert np.array_equal(was[k]["V"], now[k]["V"]) and np.array_equal(was[k]["F"], now[k]["F"])
        if past is None:
            assert "support_extension" not in now
            continue
        p = now["support_extension"]
        assert export.check_part(p) and np.allclose(p["V"], E - [0, 0, su.EXT_DROP_M]) and np.array_equal(p["cls"], past[2])
        area = np.linalg.norm(np.cross(E[1] - E[0], E[2] - E[0])) / 2 + np.linalg.norm(np.cross(E[2] - E[0], E[3] - E[0])) / 2
        assert abs(p["meta"]["area_m2"] - area) < 1e-3
        assert np.abs(p["tex"].reshape(-1, 3).astype(int) - [110, 110, 115]).max() < 30        # table right up to the edge, no floor and nothing unpainted


def test_the_table_goes_on_under_a_thing_outside_and_the_scans_own_part_stays():
    sp, plates, depth, scan, _ = _bench()
    tab = tableoutline.Table(sp, box=((0.0, 0.6), (-0.3, 0.3)))
    V, F, cls = tableoutline.parts(tab.now)[0]
    drawn = [dict(scan[0], V=V, F=F, meta=dict(kind="support", outline=tab.now.outline)), scan[1]]
    S = su.Surroundings(sp, plates, depth, drawn, floor_h=-0.75, centre=np.array([0.3, 0.0, TABLE_Z - 0.75]), R=2.5,
                        table=(sp.mesh()[:2], None, tab), people=su.PeopleMasker(mode="off"), segmenter=_no_sam, log=lambda *a: None)
    S._under_outside([dict(geo=box((0.3, 0.9, TABLE_Z), (0.1, 0.1, 0.1)))])
    top = S.table[1][0]
    assert abs(top[:, 1].max() - 0.97) < 1e-5 and top[:, 1].min() > 0.3 - 0.03
    support = next(p for p in S.drawn if p["name"] == "support")
    assert support["V"] is V and support["F"] is F
    assert any(p.get("why") == "carried on under object_1" for p in support["meta"]["outline"])


def test_what_stood_on_the_filled_table_is_not_painted_on_it():
    """The table past the box is filled where a thing the scan lacks hid it: no camera's depth has the table there, so the
    thing's colour stays off it."""
    sp, plates, depth, scan, _ = _bench()
    V, F, _ = sp.mesh()
    patch = np.stack(np.meshgrid(np.arange(0.68, 0.76, 0.001), np.arange(-0.1, 0.0, 0.001)), -1).reshape(-1, 2)
    P = np.c_[patch, np.full(len(patch), TABLE_Z)]
    for cid, (view, D) in depth.items():
        q = np.round(view.project(P)[0]).astype(int)        # the plates have the depth's own cameras
        q = q[(q >= 0).all(1) & (q[:, 0] < D.shape[1]) & (q[:, 1] < D.shape[0])]
        D[q[:, 1], q[:, 0]], plates[cid]["img"][q[:, 1], q[:, 0]] = 0, (230, 25, 25)
    E = np.array([(0.62, -0.31, TABLE_Z), (0.81, -0.31, TABLE_Z), (0.81, 0.30, TABLE_Z), (0.62, 0.30, TABLE_Z)])
    p = next(p for p in su.Surroundings(
        sp, plates, depth, scan, floor_h=-0.75, centre=np.array([0.3, 0.0, TABLE_Z - 0.75]), R=2.5,
        table=((V, F), (E, np.array([(0, 1, 2), (0, 2, 3)]), np.zeros(4, np.uint8))), people=su.PeopleMasker(mode="off"),
        segmenter=_no_sam, log=lambda *a: None).parts() if p["name"] == "support_extension")
    red = p["tex"][..., 0].astype(int) - p["tex"][..., 1]
    assert (p["cls_tex"] == 0).mean() > 0.5 and (red > 40).mean() < 0.01, (red > 40).mean()      # a rim of mixed pixels


def test_what_moved_during_the_recording_is_not_kept():
    """A pole the frames disagree about (the arm's cables passing, a person) is not drawn; with every pixel steady it
    is (the same bench as above)."""
    sp, plates, depth, scan, meshes = _bench()

    def pole_points(steady, wires=None):
        S = su.Surroundings(sp, plates, depth, scan, floor_h=-0.75, centre=np.array([0.3, 0.0, TABLE_Z - 0.75]),
                            R=2.5, people=su.PeopleMasker(mode="off"), steady=steady, segmenter=_no_sam, wires=wires,
                            log=lambda *a: None)
        parts = [p for p in S.parts() if p["meta"]["kind"] == "surroundings"]
        if not parts:
            return 0
        V = np.vstack([p["V"] for p in parts])
        return int(((np.linalg.norm(V[:, :2] - [0.3, 0.45], axis=1) < 0.05) & (V[:, 2] > TABLE_Z + 0.05)).sum())

    assert pole_points({cid: np.ones((H, W), np.float32) for cid in depth}) > 50
    assert pole_points({cid: np.full((H, W), 0.5, np.float32) for cid in depth}) == 0
    # nor is what a wire's tube explains: here wires stand all round the pole
    s_ = np.linspace(0, 1, 40)[:, None]
    round_ = [np.array([0.3 + 0.03 * np.cos(a), 0.45 + 0.03 * np.sin(a), TABLE_Z]) for a in np.arange(12) * np.pi / 6]
    tubes = wirestep.Tubes([dict(P=p + s_ * [0, 0, 0.45], r=0.014, cls=[0] * 40, colour=[200, 40, 40]) for p in round_],
                           [0, 0, 1.0])
    tubes.hidden = {f"{cid} plate": tubes.hide(p) for cid, p in plates.items()}
    assert pole_points({cid: np.ones((H, W), np.float32) for cid in depth}, tubes) == 0


def test_torn_pieces_the_wires_explain_go_and_a_thing_with_a_wire_stays():
    y = np.linspace(-0.3, 0.3, 80)
    S = su.Surroundings.__new__(su.Surroundings)
    S.wires = wirestep.Tubes([dict(P=np.c_[0 * y, y, 0 * y + 0.3], r=0.004, cls=[0] * 80, colour=[40, 40, 45])], [0, 0, 1.0])
    scrap, thing = plane(-0.012, 0.012, -0.05, 0.05, z=0.307, step=0.004), plane(-0.06, 0.06, 0.1, 0.25, z=0.307, step=0.01)
    V, F = np.vstack([scrap[0], thing[0]]), np.vstack([scrap[1], thing[1] + len(scrap[0])])
    V1, F1 = S._drop_scraps(V, F)
    assert np.array_equal(V1[F1], thing[0][thing[1]])
    assert S._drop_scraps(*thing)[0] is thing[0]


def test_a_camera_paints_nothing_behind_a_wire_and_what_is_before_it_as_ever():
    sp, plates, depth, scan, meshes = _bench()
    y = np.linspace(0.3, 0.5, 40)
    wire = dict(P=np.c_[0 * y + 0.8, y, 0 * y + TABLE_Z + 0.004], r=0.004, cls=[0] * 40, colour=[40, 40, 45])
    tubes, painted = wirestep.Tubes([wire], [0, 0, 1.0]), []
    tubes.hidden = {f"{cid} plate": tubes.hide(p) for cid, p in plates.items()}
    for wires in (None, tubes):
        S = su.Surroundings(sp, plates, depth, scan, floor_h=-0.75, centre=np.array([0.3, 0.0, TABLE_Z - 0.75]), R=2.5,
                            people=su.PeopleMasker(mode="off"), segmenter=_no_sam, wires=wires, log=lambda *a: None)
        S.mp = {"left": S._plate("left")}
        X, C = np.array([0.8, 0.4, TABLE_Z]), depth["left"][0].C
        for P in (X, C + 0.8 * (X - C)):                    # the table under the wire, and a thing before it
            z = np.full((H, W), depth["left"][0].project(P[None])[1][0])
            painted.append(S._sample(P[None], S.mp["left"], z)[0][0] > 0)
    assert painted == [True, True, False, True]


def test_nothing_tall_stands_over_the_workspace_table():
    """Over the support's cells (the scan's box, where the robot works) only low clutter is this layer's: a pole there
    is the scan's business (or the arm's leftovers in the depth), and is not drawn."""
    sp, plates, depth, scan, meshes = _bench(pole_xy=(0.5, 0.2))
    S = su.Surroundings(sp, plates, depth, scan, floor_h=-0.75, centre=np.array([0.3, 0.0, TABLE_Z - 0.75]), R=2.5,
                        people=su.PeopleMasker(mode="off"), segmenter=_no_sam, log=lambda *a: None)
    parts = [p for p in S.parts() if p["meta"]["kind"] == "surroundings"]
    V = np.vstack([p["V"] for p in parts]) if parts else np.zeros((0, 3))
    assert not ((np.linalg.norm(V[:, :2] - [0.5, 0.2], axis=1) < 0.05) & (V[:, 2] > TABLE_Z + 0.11)).any()
