"""The visual-hull fallback: carved from masks and the fixed cameras' depth, it matches a view it was not built from."""
import numpy as np
from scipy import ndimage

from synth import Scene, K, W, H, TABLE_Z
from teleop_recon.prim import PinView
from teleop_recon import heldout, hull
from teleop_recon.geom import look_at, plane_basis
from teleop_recon.objects import CORE


class _Seed:
    """The parts of objects.Seed the hull reads: plane, points, height, footprint (core: its points above CORE of
    the height)."""
    def __init__(self, P, grid=0.005):
        self.plane = (np.array([0.0, 0, 1]), -TABLE_Z)
        self.P = P
        self.h = P @ self.plane[0] + self.plane[1]
        self.height = float(np.percentile(self.h, 98))
        self.grid = grid
        u, v = plane_basis(self.plane[0])
        ij = np.floor(np.stack([P @ u, P @ v], -1) / grid).astype(int)
        self._ij = np.unique(ij, axis=0)
        self._core_ij = np.unique(ij[self.h >= CORE * self.height], axis=0)

    def footprint_fn(self, dilate_m=0.01, core=False):
        u, v = plane_basis(self.plane[0])
        ij0 = self._core_ij if core else self._ij
        r = int(np.ceil(dilate_m / self.grid))
        lo = ij0.min(0) - r - 1
        g = np.zeros(tuple(ij0.max(0) - lo + r + 2), bool)
        g[tuple((ij0 - lo).T)] = True
        g = ndimage.binary_dilation(g, iterations=r) if r else g

        def fn(X):
            ij = np.floor(np.stack([X @ u, X @ v], -1) / self.grid).astype(int) - lo
            ok = (ij >= 0).all(-1) & (ij[..., 0] < g.shape[0]) & (ij[..., 1] < g.shape[1])
            out = np.zeros(ok.shape, bool)
            out[ok] = g[ij[ok, 0], ij[ok, 1]]
            return out
        return fn


def _views(scene, eyes):
    out = []
    for k, e in enumerate(eyes):
        T = look_at(e, (0.43, 0.0, TABLE_Z))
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


def _seed(scene, name):
    V, F = scene.objects[name]
    # the surface sampled densely enough to cover the footprint's cells
    w = np.random.default_rng(0).dirichlet((1, 1, 1), 4000)
    P = np.einsum("nk,nkd->nd", w, V[F[np.random.default_rng(1).integers(0, len(F), 4000)]])
    return _Seed(P[P[:, 2] > TABLE_Z + 0.002])


def test_hull_matches_a_held_out_view():
    s = Scene()
    fit = _views(s, [(0.05, 0.55, 0.25), (0.05, -0.55, 0.25), (0.85, 0.0, 0.30), (0.43, 0.0, 0.40)])
    held = _views(s, [(0.70, 0.45, 0.15)])
    for name in ("box", "jar"):
        sil, dep = _entries(fit, name)
        out = hull.carve(_seed(s, name), sil, dep[:3])
        assert out is not None, name
        V, F = out
        top = V[:, 2].max() - TABLE_Z
        true_top = s.objects[name][0][:, 2].max() - TABLE_Z
        assert abs(top - true_top) < 0.012, (name, top, true_top)
        hs, _ = _entries(held, name)
        sc = heldout.score(V, F, hs, ())
        assert sc and sc[0]["iou0"] > 0.8, (name, sc)


def test_surface_nets_closes_a_sphere_outward():
    g = np.mgrid[0:24, 0:24, 0:24].astype(float)
    f = 8.0 - np.sqrt(((g - 11.5) ** 2).sum(0))            # inside: f > 0
    V, F = hull.surface_nets(f, 0.0)
    e = np.sort(np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]), 1)
    _, c = np.unique(e, axis=0, return_counts=True)
    assert (c == 2).all()                                   # closed, manifold edges
    vol = np.einsum("ij,ij->i", V[F[:, 0]], np.cross(V[F[:, 1]], V[F[:, 2]])).sum() / 6
    assert abs(vol - 4 / 3 * np.pi * 8 ** 3) / (4 / 3 * np.pi * 8 ** 3) < 0.05   # positive: wound outward
    r = np.linalg.norm(V - 11.5, axis=1)
    assert np.abs(r - 8).max() < 0.5


def test_a_platform_hull_stops_at_its_level():
    # elevated views and no depth: nothing carves the space just above the box's top (it projects inside the masks), so
    # the hull reaches TOP_M above the seed's height; a platform's (other objects stand on it, and where they hide
    # its top nothing carves it) stops at its level, here 1 cm under its points' 98th percentile
    s = Scene()
    sil, _ = _entries(_views(s, [(0.05, 0.55, 0.25), (0.05, -0.55, 0.25), (0.85, 0.0, 0.30)]), "box")
    seed = _seed(s, "box")
    V, _ = hull.carve(seed, sil, [])
    seed.platform, seed.top_m = True, seed.height - 0.01
    Vp, _ = hull.carve(seed, sil, [])
    assert V[:, 2].max() - TABLE_Z > seed.height + 0.006
    assert seed.top_m - 0.002 < Vp[:, 2].max() - TABLE_Z < seed.top_m + hull.VOXEL_M + 0.0005


def test_the_hull_stays_over_the_core_where_no_camera_sees():
    # both cameras in front of the box, as the two Femtos are: the box hides the table behind it, where the fused
    # surface leaves a low smear (here up to 12 mm high, 5 cm behind its back face) that joins the cluster's
    # footprint. No camera carves the hull down to it there, so over the cluster's footprint the hull grows a slab
    # behind the box; over its core's (the points above CORE of its height) it stays within PAD_M of the back face
    s = Scene()
    sil, dep = _entries(_views(s, [(0.05, 0.25, 0.30), (0.05, -0.05, 0.30)]), "box")
    c, yaw, a = np.array([0.42, 0.10]), 0.4, 0.06            # synth's box: centre, yaw, half length along its x
    ax = np.array([np.cos(yaw), np.sin(yaw)])
    g = np.random.default_rng(2)
    t, w, z = g.uniform(a - 0.01, a + 0.05, 800), g.uniform(-0.03, 0.03, 800), g.uniform(0.003, 0.012, 800)
    smear = np.column_stack([c + t[:, None] * ax + w[:, None] * np.array([-ax[1], ax[0]]), TABLE_Z + z])
    box = _seed(s, "box")
    seed = _Seed(np.vstack([box.P, smear]))
    assert abs(seed.height - box.height) < 0.002             # the smear is low: the core is the box's

    def behind(V):                                            # how far the hull reaches past the back face
        return float(((V[:, :2] - c) @ ax).max() - a)
    V, F = hull.carve(seed, sil, dep)
    seed.footprint_fn = lambda dilate_m=0.01, core=False, f=seed.footprint_fn: f(dilate_m)   # the cluster's
    Vc, _ = hull.carve(seed, sil, dep)
    assert behind(V) < hull.PAD_M + 0.004, behind(V)
    assert behind(Vc) > behind(V) + 0.01, (behind(Vc), behind(V))
    hs, _ = _entries(_views(s, [(0.43, 0.0, 0.40)]), "box")   # and it still matches a view from above
    sc = heldout.score(V, F, hs, ())
    assert sc and sc[0]["iou0"] > 0.8, sc
