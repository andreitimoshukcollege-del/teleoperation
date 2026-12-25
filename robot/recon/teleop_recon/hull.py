"""The measured fallback for an object whose fitted shape fails: a visual hull carved from its masks and the fixed
cameras' depth.

A shape family that cannot describe the object (a spiky toy, a T standing up) leaves the build two measured
alternatives: the fused surface over the object's footprint, and this hull. The fused surface of a small or thin
object is the worst of the three (few voxels reach the mesh weight; the 12-15 toy scored 0.55 against its masks); the
hull keeps every voxel of the object's prism (over its core's footprint, grown by PAD_M or its reach) that
- projects inside the (slightly dilated) mask in every fixed camera that sees it (their poses are trusted): a pixel of
  another object's mask or of the robot counts against it only where the voxel lies in front of the scene's surface
  there (sdepth), since behind it the voxel is hidden, not absent;
- projects inside the mask, dilated for the wrist pose's error, in more than WRIST_VOTE of the wrist views that see it;
- does not lie in front of a fixed camera's measured depth by more than FREE_MARGIN_M (the depth sees through the
  cones the two fixed cameras' silhouettes leave);
then the component holding most of the object's fused points, as a mesh: the occupancy blurred by one voxel and its
0.5 level set extracted by surface nets (no marching-cubes dependency), Taubin-smoothed, decimated. Generic: no
colours, sizes or places assumed.
"""
import numpy as np
from scipy import ndimage
import cv2

from .geom import plane_basis

VOXEL_M = 0.002
FIXED_DILATE_PX = 1
WRIST_DILATE_PX = 8
WRIST_VOTE = 0.5
FREE_MARGIN_M = 0.008
IGN_MARGIN_M = 0.004    # in front of the fused surface by this: a voxel seen over another object is not hidden
PAD_M = 0.015
TOP_M = 0.01            # the hull reaches this far above the seed's height (a thin top the fused surface missed); a
                        # platform's stops at its level (Seed.top_m): the things standing on it are objects of their
                        # own, and where they hide its top from the cameras nothing carves the hull down to it (the
                        # 12-15 books' hull rose round the teal box standing on them and hid its base: right Femto
                        # 0.94 -> 0.86; their 98th-percentile height holds the smear of what stands on them)
BLUR_VOX = 1.0
SMOOTH_ITERS = 5
MAX_TRIS = 8000


def _project(X, view):
    T, K = view.T, view.K
    Pc = X @ T[:3, :3].T + T[:3, 3]
    z = Pc[:, 2]
    uv = Pc[:, :2] / np.maximum(z[:, None], 1e-6) * np.diag(K)[:2] + K[:2, 2]
    ui, vi = np.floor(uv[:, 0]).astype(int), np.floor(uv[:, 1]).astype(int)
    ok = (z > 0.05) & (ui >= 0) & (ui < view.w) & (vi >= 0) & (vi < view.h)
    return ui, vi, z, ok


def _dilate(m, px):
    if px <= 0:
        return m
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * px + 1, 2 * px + 1))
    return cv2.dilate(m.astype(np.uint8), k) > 0


def carve(seed, sil, dep, sdepth=None, voxel=VOXEL_M, log=None, name="obj"):
    """(V, F) base frame of the hull of seed's object, or None. sil: [(PinView, mask, ignore)] (views fitted, not
    held out); dep: the fixed cameras' depth entries [(PinView, depth (h, w) m, object mask, valid)]; sdepth: {view
    name: depth (h, w) m of the scene's fused surface} (0 = nothing; a view without one treats ignore as unknown)."""
    n, d = seed.plane
    n = np.asarray(n, float)
    u, v = plane_basis(n)
    q0 = -d * n                              # on the plane, orthogonal to u and v: plane coordinates are X @ u, X @ v
    P = seed.P
    pu, pv = P @ u, P @ v
    pad = max(PAD_M, getattr(seed, "reach", 0.0))   # low parts the fused surface flattened (Seed.reach)
    u0, v0 = pu.min() - pad, pv.min() - pad
    nu = int(np.ceil((pu.max() + pad - u0) / voxel))
    nv = int(np.ceil((pv.max() + pad - v0) / voxel))
    top = getattr(seed, "top_m", None) if getattr(seed, "platform", False) else None
    nh = int(np.ceil((seed.height + TOP_M if top is None else top) / voxel))
    if nu * nv * nh > 6_000_000 or min(nu, nv, nh) < 2:
        return None
    A, B, H = np.meshgrid(u0 + (np.arange(nu) + 0.5) * voxel, v0 + (np.arange(nv) + 0.5) * voxel,
                          (np.arange(nh) + 0.5) * voxel, indexing="ij")
    X = (q0 + A[..., None] * u + B[..., None] * v + H[..., None] * n).reshape(-1, 3)
    # over the core's footprint (Seed.core_cells), as the masks' refine prism: the cluster's footprint also holds the
    # fused surface's low smear beside the object, which no camera carves where the object hides it (with both Femtos
    # on one side, a slab behind it: the 12-15 teal box's hull at 30 frames, left Femto 0.61 -> 0.73)
    keep = seed.footprint_fn(pad, core=True)(X)
    wr_in = np.zeros(len(X), np.int32)
    wr_seen = np.zeros(len(X), np.int32)
    n_fixed = 0
    for view, m, ign in sil:
        if m.sum() < 20:
            continue
        ui, vi, z, ok = _project(X, view)
        idx = np.flatnonzero(ok & keep)
        sd = (sdepth or {}).get(view.name)
        hid = ign[vi[idx], ui[idx]]
        if sd is not None:
            d = sd[vi[idx], ui[idx]]
            hid &= ~((d > 0) & (z[idx] < d - IGN_MARGIN_M))
        idx = idx[~hid]
        if view.group == "wrist":
            inside = _dilate(m, WRIST_DILATE_PX)[vi[idx], ui[idx]]
            wr_seen[idx] += 1
            wr_in[idx] += inside
        else:
            n_fixed += 1
            inside = _dilate(m, FIXED_DILATE_PX)[vi[idx], ui[idx]]
            keep[idx[~inside]] = False
    if n_fixed == 0:
        return None
    keep &= (wr_seen == 0) | (wr_in > WRIST_VOTE * wr_seen)
    for view, depth, _m, valid in dep:
        ui, vi, z, ok = _project(X, view)
        idx = np.flatnonzero(ok & keep)
        dm = depth[vi[idx], ui[idx]]
        good = valid[vi[idx], ui[idx]] & (dm > 0)
        keep[idx[good & (z[idx] < dm - FREE_MARGIN_M)]] = False
    occ = ndimage.binary_opening(keep.reshape(nu, nv, nh))
    lab, nl = ndimage.label(occ)
    if nl == 0:
        return None
    # the component holding most of the object's fused points (a seed on a platform does not touch the support)
    ij = np.floor(np.stack([pu - u0, pv - v0, seed.h], -1) / voxel).astype(int)
    okp = (ij >= 0).all(1) & (ij[:, 0] < nu) & (ij[:, 1] < nv) & (ij[:, 2] < nh)
    hits = lab[ij[okp, 0], ij[okp, 1], ij[okp, 2]]
    hits = hits[hits > 0]
    if len(hits):
        k = int(np.bincount(hits).argmax())
    else:
        sizes = np.bincount(lab.ravel())
        sizes[0] = 0
        k = int(sizes.argmax())
    occ = ndimage.binary_fill_holes(lab == k)
    if occ.sum() < 20:
        return None
    # the lattice holds voxel centres; padded so the level set closes
    f = ndimage.gaussian_filter(np.pad(occ.astype(np.float32), 2), BLUR_VOX)
    C, F = surface_nets(f, 0.5)
    if len(F) == 0:
        return None
    C = C - 2 + 0.5
    Vb = q0 + (u0 + C[:, :1] * voxel) * u + (v0 + C[:, 1:2] * voxel) * v + (C[:, 2:3] * voxel) * n
    V, F = _smooth(Vb, F)
    if log:
        log(f"[{name}] hull: {int(occ.sum())} voxels of {voxel * 1000:.0f} mm, {len(F)} triangles")
    return V, F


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
