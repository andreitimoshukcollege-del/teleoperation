"""The measured scene's cleanup (build.py): the bench-level band, walls dropped, fragments and thin strips dropped, the
canonical TSDF mesh order that makes builds repeatable, and which faces a colour view sees."""
import numpy as np
import pytest

from teleop_recon import build as B
from teleop_recon import room
from teleop_recon import surfaces as sf
from teleop_recon.fusion import canonical
from teleop_recon.geom import look_at


def grid(nx, ny, cell, origin=(0.0, 0.0, 0.0), ax=(1, 0, 0), ay=(0, 1, 0)):
    """A flat grid mesh: nx by ny cells of size cell, spanned by ax and ay from origin."""
    o, ax, ay = (np.asarray(a, float) for a in (origin, ax, ay))
    i, j = np.meshgrid(np.arange(nx + 1), np.arange(ny + 1), indexing="ij")
    V = o + (i.ravel()[:, None] * ax + j.ravel()[:, None] * ay) * cell
    idx = lambda a, b: a * (ny + 1) + b
    F = []
    for a in range(nx):
        for b in range(ny):
            F += [[idx(a, b), idx(a + 1, b), idx(a + 1, b + 1)], [idx(a, b), idx(a + 1, b + 1), idx(a, b + 1)]]
    return V, np.array(F, np.int64)


def join(*meshes):
    Vs, Fs, off = [], [], 0
    for V, F in meshes:
        Vs.append(V)
        Fs.append(F + off)
        off += len(V)
    return np.vstack(Vs), np.vstack(Fs)


UP, D = np.array([0.0, 0.0, 1.0]), 0.19          # support plane z = -0.19


def test_scene_band_keeps_the_bench_level_and_drops_walls_above_it():
    flat_low = grid(4, 4, 0.02, (0.3, 0.0, -0.19 + 0.01))                       # cables on the table
    flat_high = grid(4, 4, 0.02, (0.3, 0.2, -0.19 + 0.40))                      # a shelf above the band
    under = grid(4, 4, 0.02, (0.3, 0.4, -0.19 - 0.30))                          # below the table (the room's floor)
    wall = grid(4, 10, 0.02, (0.3, -0.3, -0.19), ax=(1, 0, 0), ay=(0, 0, 1))     # a column face from the table up
    V, F = join(flat_low, flat_high, under, wall)
    keep = B.scene_band(V, F, UP, D)
    n = [len(m[1]) for m in (flat_low, flat_high, under, wall)]
    s = np.cumsum([0] + n)
    assert keep[s[0]:s[1]].all()
    assert not keep[s[1]:s[2]].any()
    assert not keep[s[2]:s[3]].any()
    wk = keep[s[3]:s[4]]
    h = V[F[s[3]:s[4]]].mean(1)[:, 2] + D
    assert wk[h <= B.SCENE_WALL_ABOVE_M].all() and not wk[h > B.SCENE_WALL_ABOVE_M].any()


def test_piece_keep_drops_small_and_thin_pieces():
    big = grid(10, 10, 0.01)                                                     # 0.01 m2, 0.1 m wide
    small = grid(2, 2, 0.01, (1.0, 0, 0))                                        # 0.0004 m2
    strip = grid(40, 1, 0.01, (2.0, 0, 0))                                       # 0.004 m2 but 1 cm wide
    V, F = join(big, small, strip)
    keep, st = B.piece_keep(V, F)
    nb, ns = len(big[1]), len(small[1])
    assert keep[:nb].all() and not keep[nb:].any()
    assert st == dict(pieces=3, pieces_kept=1, dropped_small=1, dropped_thin=1)


def test_clean_residual_keeps_the_big_piece_flat_and_inside():
    V, F = join(grid(10, 10, 0.01), grid(2, 2, 0.01, (1.0, 0, 0)))
    V2, F2, st = B.clean_residual(V, F)
    assert st["pieces_kept"] == 1 and st["faces_out"] == len(F2) > 0
    assert np.allclose(V2[:, 2], 0.0)
    assert V2[:, 0].max() <= 0.1 + 0.003 and V2[:, 0].min() >= -0.003            # boundary smoothing moves edges by mm


def test_planarize_patches_a_flat_shelf_and_drops_a_wall():
    rng = np.random.default_rng(0)
    shelf = grid(15, 15, 0.02, (0.2, 0.2, 0.1))                                   # 0.09 m2, horizontal
    wall = grid(15, 15, 0.02, (0.2, -0.4, -0.1), ax=(1, 0, 0), ay=(0, 0, 1))      # 0.09 m2, vertical
    V, F = join(shelf, wall)
    V2, F2, cls, st = B.planarize_residual(V, F, rng, up=UP)
    assert len(st["planes"]) == 1 and abs(st["planes"][0]["normal"][2]) > 0.99
    assert len(st["walls_dropped"]) == 1 and abs(st["walls_dropped"][0]["normal"][2]) < 0.01
    assert len(F2) and np.allclose(V2[:, 2], 0.1, atol=0.002)                    # only the shelf's patch is left
    assert len(cls) == len(V2)


def test_canonical_order_is_independent_of_the_input_order():
    V, F = grid(6, 5, 0.01)
    V = V + np.random.default_rng(1).normal(0, 1e-4, V.shape)
    N = np.tile([0.0, 0.0, 1.0], (len(V), 1))
    a = canonical(V, F, N)
    rng = np.random.default_rng(2)
    pv = rng.permutation(len(V))
    inv_p = np.empty_like(pv)
    inv_p[pv] = np.arange(len(pv))
    Fp = inv_p[F][rng.permutation(len(F))]
    Fp = np.roll(Fp, 1, axis=1)                                                   # rotated faces, same winding
    b = canonical(V[pv], Fp, N[pv])
    for x, y in zip(a, b):
        assert np.array_equal(x, y)
    n0 = np.cross(V[F[0, 1]] - V[F[0, 0]], V[F[0, 2]] - V[F[0, 0]])
    Va, Fa = a[0], a[1]
    na = np.cross(Va[Fa[:, 1]] - Va[Fa[:, 0]], Va[Fa[:, 2]] - Va[Fa[:, 0]])
    assert (na @ n0 > 0).all()                                                    # winding kept


def test_convex_fill_and_boundary_smoothing():
    m = np.zeros((9, 9), bool)
    m[1:8, 1:8] = True
    m[3:6, 3:6] = False                                                           # a hole
    m[1, 7] = False                                                               # a notch
    c = sf.convex_fill(m)
    assert c[3:6, 3:6].all() and c[1:8, 1:8].sum() >= m.sum()
    V, F = grid(8, 8, 0.01)
    V2 = sf.smooth_boundary(V, F, iters=6)
    assert np.allclose(V2[:, 2], 0.0)


def test_floor_height_from_a_peak_or_assumed():
    rng = np.random.default_rng(0)
    P = np.c_[rng.uniform(-1, 1, (2000, 2)), np.full(2000, -0.19 - 0.9) + rng.normal(0, 0.003, 2000)]
    h, src = room.floor_height(P, UP, D)
    assert h == pytest.approx(-0.9, abs=0.01) and src.startswith("measured")
    h, src = room.floor_height(P[:100], UP, D)
    assert h == -room.FLOOR_FALLBACK_M and src.startswith("assumed")


def test_seen_faces_drops_what_no_view_sees():
    front = grid(10, 10, 0.01, (0.0, -0.05, 0.0), ax=(0, 1, 0), ay=(0, 0, 1))     # faces the camera at x = 1
    hidden = grid(10, 10, 0.01, (-0.05, -0.05, 0.0), ax=(0, 1, 0), ay=(0, 0, 1))   # right behind it
    V, F = join(front, hidden)
    T_cam_base = look_at([1.0, 0.0, 0.05], [0.0, 0.0, 0.05])
    K = np.array([[300.0, 0, 80], [0, 300.0, 60], [0, 0, 1]])
    view = dict(T=T_cam_base, K=K, w=160, h=120, valid=np.ones((120, 160), bool), img=np.zeros((120, 160, 3), np.uint8))
    seen = B.seen_faces([(V, F)], len(F), [view], rings=0)
    nf = len(front[1])
    assert seen[:nf].mean() > 0.9 and not seen[nf:].any()


def _open_edges(F):
    Ed = np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]])
    Eu = np.sort(Ed, axis=1)
    u, cnt = np.unique(Eu, axis=0, return_counts=True)
    return u[cnt == 1]


def test_skirt_closes_a_measured_surface_down_to_its_plane():
    # a box's top and two of its sides, as the fused surface holds an object seen from one corner: the top's open
    # edges over the two unseen sides hang walls down to the plane, wound outward like the surface; afterwards every
    # open edge lies on the plane (none at the top for a view to look into)
    from synth import box, TABLE_Z
    V, F = box((0.4, 0.0, TABLE_Z), (0.10, 0.06, 0.05))
    n = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    n /= np.linalg.norm(n, axis=1, keepdims=True)
    keep = (n[:, 2] > 0.9) | (n[:, 0] > 0.9) | (n[:, 1] > 0.9)
    V2, F2, _ = B.submesh(V, F, keep)
    plane = (np.array([0.0, 0.0, 1.0]), -TABLE_Z)
    assert (V2[_open_edges(F2)][..., 2] > TABLE_Z + 0.04).any()
    V3, F3 = B.skirt(V2, F2, plane)
    assert len(F3) > len(F2) and np.array_equal(F3[:len(F2)], F2)
    assert (V3[_open_edges(F3)][..., 2] < TABLE_Z + 1e-9).all()
    W = F3[len(F2):]
    wn = np.cross(V3[W[:, 1]] - V3[W[:, 0]], V3[W[:, 2]] - V3[W[:, 0]])
    big = np.linalg.norm(wn, axis=1) > 1e-9
    out = V3[W[big]].mean(1) - np.array([0.4, 0.0, 0.0])
    assert big.sum() >= 4 and ((out[:, :2] * wn[big, :2]).sum(1) > 0).all()
    assert (np.abs(wn[big, 2]) < 1e-9).all()                 # vertical walls
    # a surface that already reaches the plane all round gets nothing
    keep_all = n[:, 2] > -0.9
    V4, F4, _ = B.submesh(V, F, keep_all)
    V5, F5 = B.skirt(V4, F4, plane)
    assert len(F5) == len(F4) and len(V5) == len(V4)


def test_on_top_drops_the_front_of_a_thing_seen_from_one_side():
    # two steep sides of a 4 cm toy, as one camera sees them: large and high enough, but walls down from them are a sliver
    from synth import box, TABLE_Z
    L, plane = 0.06, (np.array([0.0, 0.0, 1.0]), -TABLE_Z)
    V, F = box((0.40, 0.00, TABLE_Z + L + 0.008), (0.03, 0.03, 0.032))
    n = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    n /= np.linalg.norm(n, axis=1)[:, None]
    front = (n[:, 0] < -0.9) | (n[:, 1] < -0.9)
    assert B.on_top(V, F, front, plane, L) is None
    assert B.on_top(V, F, front | (n[:, 2] > 0.9), plane, L)[3]["pieces"] == 1        # with its top it is a thing


def test_on_top_keeps_what_stands_on_a_platform_and_closes_it_down_to_the_top():
    # a platform 6 cm high (its shape or hull ends there) with, over its footprint, the fused surface of a toy (3 x 3 x
    # 4 cm, its lowest 8 mm unseen, as the fusion often loses the contact), a speck (2.5 cm^2, 9 mm) and a flat smear
    # 7 mm over the top (25 cm^2 but low): the toy is kept and closed down to the top, the speck and the smear dropped
    from synth import box, TABLE_Z
    L = 0.06
    plane = (np.array([0.0, 0.0, 1.0]), -TABLE_Z)
    toy_V, toy_F = box((0.40, 0.00, TABLE_Z + L + 0.008), (0.03, 0.03, 0.032))
    sp_V, sp_F = box((0.46, 0.04, TABLE_Z + L + 0.0005), (0.006, 0.006, 0.0085))
    g = np.linspace(-0.025, 0.025, 6)
    gx, gy = np.meshgrid(g, g)
    sm_V = np.stack([0.40 + gx.ravel(), -0.05 + gy.ravel(), np.full(36, TABLE_Z + L + 0.007)], 1)
    q = np.array([[i * 6 + j, i * 6 + j + 1, (i + 1) * 6 + j + 1] for i in range(5) for j in range(5)]
                 + [[i * 6 + j, (i + 1) * 6 + j + 1, (i + 1) * 6 + j] for i in range(5) for j in range(5)])
    parts = [(toy_V, toy_F), (sp_V, sp_F), (sm_V, q)]
    V = np.vstack([p[0] for p in parts])
    offs = np.cumsum([0] + [len(p[0]) for p in parts])
    F = np.vstack([p[1] + o for p, o in zip(parts, offs)])
    n = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    down = n[:, 2] < -0.9 * np.linalg.norm(n, axis=1)
    cand = ~down & (V[F].mean(1)[:, 2] - TABLE_Z > L + 0.006)          # as parts_geometry selects them
    V2, F2, cls, st = B.on_top(V, F, cand, plane, L)
    assert st["pieces"] == 1 and st["dropped"] == 2
    assert abs(V2[:, 2].max() - (TABLE_Z + L + 0.04)) < 1e-9          # the toy's top
    assert (np.abs(V2[:, 0] - 0.40) < 0.0151).all() and (np.abs(V2[:, 1]) < 0.0151).all()
    assert (np.abs(V2[_open_edges(F2)][..., 2] - (TABLE_Z + L)) < 1e-9).all()   # closed down to the platform's top
    assert cls.sum() > 0 and (np.abs(V2[cls == 1][:, 2] - (TABLE_Z + L)) < 1e-9).all()
    # nothing over the footprint: nothing kept
    assert B.on_top(V, F, np.zeros(len(F), bool), plane, L) is None
    # joined to the platform's part: one mesh, the extra's indices shifted past the part's vertices
    Vj, Fj, cj = B.join(toy_V, toy_F, np.zeros(len(toy_V), np.uint8), (V2, F2, cls, st))
    assert len(Vj) == len(toy_V) + len(V2) and Fj.max() == len(Vj) - 1 and cj.sum() == cls.sum()
