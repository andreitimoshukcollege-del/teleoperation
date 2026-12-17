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
