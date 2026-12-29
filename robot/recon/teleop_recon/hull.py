"""The measured fallback for an object whose fitted shape fails: a visual hull carved from its masks and the fixed
cameras' depth.

A shape family that cannot describe the object (a spiky toy, a T standing up) leaves the build two measured
alternatives: the fused surface over the object's footprint, and this hull. The fused surface of a small or thin
object is the worst of the three (few voxels reach the mesh weight; the 12-15 toy scored 0.55 against its masks); the
hull is made in three steps from the voxels of the object's prism (over its core's footprint, grown by PAD_M or its
reach):
1. The fixed cameras carve: a voxel stays when it projects inside the mask in every fixed camera that sees it and does
   not lie in front of a fixed camera's measured depth by more than FREE_CARVE_M (the depth sees through the cones the
   two silhouettes leave). A pixel of an occluder's mask or of the robot counts against it only where the voxel lies in
   front of the scene's surface there (sdepth), since behind it the voxel is hidden, not absent. No mask is dilated:
   one pixel all round is a sixth of an object 50 px wide.
2. The wrist views carve. The arm's pose is some millimetres out, a different way in each view, so each view's mask is
   first moved to where the hull so far fits it best, by at most WRIST_SHIFT_M at the object's distance; a view that
   still disagrees (IoU under WRIST_AGREE) is left out. A voxel stays when WRIST_VOTE of the others hold it. The aligned
   views sharpen the hull, so this runs ROUNDS times.
3. Completion. Silhouettes that contradict each other by a pixel or two cut a thin part (a peg, a T's arm) right
   through. Every pixel of a fixed camera's mask that the hull leaves empty gets back the voxels on its ray that the
   other views contradict least: the object is there, the picture shows it.
Then the component holding most of the object's fused points, as a mesh: the occupancy blurred by BLUR_VOX and its
0.5 level set extracted by surface nets (no marching-cubes dependency), Taubin-smoothed, decimated. Generic: no
colours, sizes or places assumed.
"""
import numpy as np
from scipy import ndimage
import cv2

from .geom import plane_basis

VOXEL_M = 0.002
FINE_VOXEL_M = 0.0015   # for an object whose lattice stays under FINE_MAX voxels with it
FINE_MAX = 1_000_000
WRIST_SHIFT_M = 0.01
WRIST_AGREE = 0.6
WRIST_TOL_M = 0.001     # a voxel this far outside an aligned wrist mask is still inside it
WRIST_VOTE = 0.85
MIN_WRIST_PX = 150
ROUNDS = 2
FREE_CARVE_M = 0.008    # a voxel this far in front of the measured depth is empty ...
FREE_MARGIN_M = 0.02    # ... but completion may bring it back up to this far: a part narrower than the depth cameras' pixels
                        # is not in their depth, which shows what lies behind it
OTHER_TOL_M = 0.004     # completion: a voxel further outside another fixed camera's mask is not brought back
IGN_MARGIN_M = 0.004    # in front of the fused surface by this: a voxel seen over another object is not hidden
PAD_M = 0.015
TOP_M = 0.01            # the hull reaches this far above the seed's height (a thin top the fused surface missed); a
                        # platform's stops at its level (Seed.top_m): the things standing on it are objects of their
                        # own, and where they hide its top from the cameras nothing carves the hull down to it (the
                        # 12-15 books' hull rose round the teal box standing on them and hid its base: right Femto
                        # 0.94 -> 0.86; their 98th-percentile height holds the smear of what stands on them)
BLUR_VOX = 0.7
SMOOTH_ITERS = 5
MAX_TRIS = 8000


def _project(X, view):
    T, K = view.T, view.K
    Pc = X @ T[:3, :3].T + T[:3, 3]
    z = Pc[:, 2]
    uv = Pc[:, :2] / np.maximum(z[:, None], 1e-6) * np.diag(K)[:2] + K[:2, 2]
    ui, vi = np.rint(uv[:, 0]).astype(int), np.rint(uv[:, 1]).astype(int)    # pixel centres are whole numbers
    ok = (z > 0.05) & (ui >= 0) & (ui < view.w) & (vi >= 0) & (vi < view.h)
    return ui, vi, z, ok


class _Lattice:
    """The voxels of a seed's prism: centres X (n, 3) base, shape, which are over its core's footprint."""
    def __init__(self, seed, voxel):
        n, d = seed.plane
        self.n = np.asarray(n, float)
        self.u, self.v = plane_basis(self.n)
        self.q0 = -d * self.n                    # on the plane, orthogonal to u and v: plane coordinates are X @ u, X @ v
        pu, pv = seed.P @ self.u, seed.P @ self.v
        pad = max(PAD_M, getattr(seed, "reach", 0.0))   # low parts the fused surface flattened (Seed.reach)
        self.u0, self.v0, self.voxel = pu.min() - pad, pv.min() - pad, voxel
        top = getattr(seed, "top_m", None) if getattr(seed, "platform", False) else None
        self.shape = tuple(int(np.ceil(x / voxel)) for x in (
            pu.max() + pad - self.u0, pv.max() + pad - self.v0, seed.height + TOP_M if top is None else top))
        self.size = int(np.prod(self.shape))
        self.pad, self.seed = pad, seed
        # the cells of the object's fused points, to tell its component (a seed on a platform touches no support)
        ij = np.floor(np.stack([pu - self.u0, pv - self.v0, seed.h], -1) / voxel).astype(int)
        self.points = ij[((ij >= 0) & (ij < self.shape)).all(1)]

    def fill(self):
        c = [(np.arange(k) + 0.5) * self.voxel for k in self.shape]
        A, B, H = np.meshgrid(self.u0 + c[0], self.v0 + c[1], c[2], indexing="ij")
        self.X = (self.q0 + A[..., None] * self.u + B[..., None] * self.v + H[..., None] * self.n).reshape(-1, 3)
        # over the core's footprint (Seed.core_cells), as the masks' refine prism: the cluster's footprint also holds the
        # fused surface's low smear beside the object, which no camera carves where the object hides it (with both Femtos
        # on one side, a slab behind it: the 12-15 teal box's hull at 30 frames, left Femto 0.61 -> 0.73)
        self.foot = self.seed.footprint_fn(self.pad, core=True)(self.X)
        return self

    def mesh(self, occ):
        """((V, F) base, the occupancy it shows) of the component holding most of the object's points, or None."""
        lab, nl = ndimage.label(occ.reshape(self.shape), np.ones((3, 3, 3)))
        if nl == 0:
            return None
        hits = lab[tuple(self.points.T)]
        hits = hits[hits > 0]
        n = np.bincount(hits if len(hits) else lab.ravel())
        if not len(hits):
            n[0] = 0
        occ = ndimage.binary_fill_holes(lab == int(n.argmax()))
        if occ.sum() < 20:
            return None
        # the lattice holds voxel centres; padded so the level set closes
        C, F = surface_nets(ndimage.gaussian_filter(np.pad(occ.astype(np.float32), 3), BLUR_VOX), 0.5)
        if len(F) == 0:
            return None
        C = (C - 3 + 0.5) * self.voxel
        V = self.q0 + (self.u0 + C[:, :1]) * self.u + (self.v0 + C[:, 1:2]) * self.v + C[:, 2:3] * self.n
        return _smooth(V, F), occ.ravel()


class _Look:
    """One view's mask on the lattice's voxels: seen, and out, how far (m) outside the mask each one projects (0:
    inside), the mask moved by -shift px."""
    def __init__(self, L, view, m, ign, sd=None, shift=(0, 0)):
        self.view, self.want = view, m & ~ign
        self.u, self.v, z, self.ok = _project(L.X, view)
        i = np.flatnonzero(self.ok)
        hid = ign[self.v[i], self.u[i]]
        if sd is not None:
            d = sd[self.v[i], self.u[i]]
            hid &= ~((d > 0) & (z[i] < d - IGN_MARGIN_M))
        i = i[~hid]
        self.seen = np.zeros(len(z), bool)
        self.seen[i] = True
        far = cv2.distanceTransform((~m).astype(np.uint8), cv2.DIST_L2, 5)
        self.out = np.zeros(len(z), np.float32)
        x, y = np.clip(self.u[i] + shift[0], 0, view.w - 1), np.clip(self.v[i] + shift[1], 0, view.h - 1)
        self.out[i] = far[y, x] * z[i] / view.K[0, 0]


def _wrist_shift(mesh, view, m, ign):
    """(shift px, IoU after it): how far the wrist view's mask lies from the hull's silhouette, within WRIST_SHIFT_M."""
    from .heldout import iou_shift, silhouette
    p = silhouette(*mesh, view)
    r = int(np.ceil(view.K[0, 0] * WRIST_SHIFT_M / np.linalg.norm(view.C - mesh[0].mean(0))))
    ys, xs = np.nonzero(p | m)
    c = np.s_[max(0, ys.min() - r - 1):ys.max() + r + 2, max(0, xs.min() - r - 1):xs.max() + r + 2]
    _, iou, t = iou_shift(p[c], m[c], ign[c], r)
    return t, iou


def _complete(L, occ, may, fixed, wrist_out):
    """occ with, for every pixel of a fixed camera's mask it leaves empty, the voxels on the pixel's ray that the other
    views contradict least (metres outside their masks, summed; then the nearest to occ). may: voxels allowed."""
    from .heldout import silhouette
    m = L.mesh(occ)
    if m is None:
        return occ
    add = np.zeros(len(occ), bool)
    near = ndimage.distance_transform_edt(~m[1].reshape(L.shape)).ravel() * L.voxel
    for a in fixed:
        want = a.want & ~silhouette(*m[0], a.view)
        c = np.flatnonzero(may & a.seen & (a.out == 0))
        c = c[want[a.v[c], a.u[c]]]
        if not len(c):
            continue
        cost = wrist_out[c] + sum(b.out[c] for b in fixed if b is not a) + 0.02 * near[c]
        px = a.v[c] * a.view.w + a.u[c]
        best = np.full(a.view.w * a.view.h, np.inf)
        np.minimum.at(best, px, cost)
        add[c[cost <= best[px] + 0.0003]] = True
    occ = np.pad((m[1] | add).reshape(L.shape), 3)
    return ndimage.binary_closing(occ, iterations=2)[3:-3, 3:-3, 3:-3].ravel()


def carve(seed, sil, dep, sdepth=None, voxel=None, log=None, name="obj"):
    """(V, F) base frame of the hull of seed's object, or None. sil: [(PinView, mask, ignore)]; dep: the fixed cameras'
    depth entries [(PinView, depth (h, w) m, object mask, valid)]; sdepth: {view name: depth (h, w) m of the scene's
    fused surface} (0 = nothing; a view without one treats ignore as unknown); voxel (m): None chooses it by size."""
    if not any(x[0].group != "wrist" and x[1].sum() >= 20 for x in sil):
        return None                              # before the voxels are made: that alone takes seconds
    L = _Lattice(seed, voxel or FINE_VOXEL_M)
    if voxel is None and L.size > FINE_MAX:
        L = _Lattice(seed, VOXEL_M)
    if L.size > 6_000_000 or min(L.shape) < 2:
        return None
    L.fill()
    look = lambda x, t=(0, 0): _Look(L, *x, (sdepth or {}).get(x[0].name), t)
    fixed = [look(x) for x in sil if x[0].group != "wrist" and x[1].sum() >= 20]
    wrist = [x for x in sil if x[0].group == "wrist" and x[1].sum() >= MIN_WRIST_PX]
    may = L.foot.copy()                          # what completion may bring back
    base = L.foot.copy()
    for view, depth, _m, valid in dep:
        ui, vi, z, ok = _project(L.X, view)
        i = np.flatnonzero(ok & may)
        dm = depth[vi[i], ui[i]]
        front = np.where(valid[vi[i], ui[i]] & (dm > 0), dm - z[i], 0)
        base[i[front > FREE_CARVE_M]] = False
        may[i[front > FREE_MARGIN_M]] = False
    for a in fixed:
        base &= ~a.seen | (a.out == 0)
        may &= ~a.seen | (a.out <= OTHER_TOL_M)
    occ, wrist_out, used = base, np.zeros(L.size), 0
    for _ in range(ROUNDS if wrist else 0):
        m = L.mesh(occ)
        if m is None:
            break
        n, held, out = np.zeros(L.size), np.zeros(L.size), np.zeros(L.size)
        used = 0
        for x in wrist:
            t, iou = _wrist_shift(m[0], *x)
            if iou < WRIST_AGREE:
                continue
            a = look(x, t)
            n += a.seen
            held += a.seen & (a.out <= WRIST_TOL_M)
            out += np.where(a.seen, np.minimum(a.out, 0.01), 0)
            used += 1
        if not used:
            break
        occ, wrist_out = base & (held >= WRIST_VOTE * n), out / np.maximum(n, 1)
    m = L.mesh(_complete(L, occ, may, fixed, wrist_out)) or L.mesh(base)
    if m is None:
        return None
    if log:
        log(f"[{name}] hull: {int(m[1].sum())} voxels of {L.voxel * 1000:.1f} mm, {len(m[0][1])} triangles, "
            f"{len(fixed)} fixed and {used} of {len(wrist)} wrist views")
    return m[0]


def carve_said(seed, sil, dep, sdepth, name):
    """carve() in a fit worker: (its mesh, the lines it logs)."""
    said = []
    return carve(seed, sil, dep, sdepth, log=said.append, name=name), said


def carve_without(seed, sil, dep, sdepth, out):
    """carve() without the views named in out; a fixed camera's depth goes with its view. None: no view is left."""
    cams = {x[0].group for x in sil if x[0].name in out and x[0].group != "wrist"}
    sil = [x for x in sil if x[0].name not in out]
    return carve(seed, sil, [x for x in dep if x[0].group not in cams], sdepth)


def surface_nets(f, iso):
    """(V (n, 3) in lattice coordinates, F (m, 3)) of the iso level set of field f (inside: f > iso), naive surface
    nets: one vertex per cell the surface crosses, at the mean of its edge crossings; two triangles per crossed lattice
    edge, wound outward."""
    s = f > iso
    shp = np.array(f.shape)
    nc = shp - 1
    acc = np.zeros(tuple(nc) + (3,))
    cnt = np.zeros(tuple(nc))
    quads = []
    for a in range(3):
        b, c = (a + 1) % 3, (a + 2) % 3
        sl0 = [slice(None)] * 3
        sl1 = [slice(None)] * 3
        sl0[a], sl1[a] = slice(0, -1), slice(1, None)
        f0, f1 = f[tuple(sl0)], f[tuple(sl1)]
        s0, s1 = s[tuple(sl0)], s[tuple(sl1)]
        E = np.argwhere(s0 != s1)                       # edge (i, j, k) from point (i, j, k) to + e_a
        if not len(E):
            continue
        t = (iso - f0[tuple(E.T)]) / (f1[tuple(E.T)] - f0[tuple(E.T)])
        pos = E.astype(float)
        pos[:, a] += t
        # the four cells around the edge: offsets (0 or -1) along b and c, ordered counter-clockwise about +a
        cells = []
        for db, dc in ((-1, -1), (0, -1), (0, 0), (-1, 0)):
            C = E.copy()
            C[:, b] += db
            C[:, c] += dc
            cells.append(C)
        cells = np.stack(cells, 1)                       # (m, 4, 3)
        inr = ((cells >= 0) & (cells < nc)).all(2)       # (m, 4)
        for q in range(4):
            okq = inr[:, q]
            np.add.at(acc, tuple(cells[okq, q].T), pos[okq])
            np.add.at(cnt, tuple(cells[okq, q].T), 1)
        full = inr.all(1)
        out = s0[tuple(E.T)]                             # inside -> outside along +a: the normal is +a
        Q = cells[full]
        Q[~out[full]] = Q[~out[full]][:, ::-1]
        quads.append(Q)
    if not quads:
        return np.zeros((0, 3)), np.zeros((0, 3), np.int64)
    act = cnt > 0
    vid = np.full(tuple(nc), -1, np.int64)
    vid[act] = np.arange(int(act.sum()))
    V = acc[act] / cnt[act][:, None]
    Q = np.concatenate(quads)
    q = vid[Q[..., 0], Q[..., 1], Q[..., 2]]
    F = np.concatenate([q[:, [0, 1, 2]], q[:, [0, 2, 3]]])
    return V, F.astype(np.int64)


def _smooth(V, F):
    import open3d as o3d
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(V), o3d.utility.Vector3iVector(F))
    m = m.filter_smooth_taubin(number_of_iterations=SMOOTH_ITERS)
    if len(F) > MAX_TRIS:
        m = m.simplify_quadric_decimation(MAX_TRIS)
    m.remove_degenerate_triangles()
    m.remove_unreferenced_vertices()
    m.compute_vertex_normals()
    return np.asarray(m.vertices), np.asarray(m.triangles).astype(np.int64)
