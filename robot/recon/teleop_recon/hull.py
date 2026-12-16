"""The measured fallback for an object whose fitted shape fails: a visual hull carved from its masks and the fixed
cameras' depth.

A shape family that cannot describe the object (a spiky toy, a T standing up) leaves the build two measured
alternatives: the fused surface over the object's footprint, and this hull. The fused surface of a small or thin
object is the worst of the three (few voxels reach the mesh weight; the 12-15 toy scored 0.55 against its masks); the
hull keeps every voxel of the object's prism that
- projects inside the (slightly dilated) mask in every fixed camera that sees it unoccluded (their poses are trusted);
- projects inside the mask, dilated for the wrist pose's error, in more than WRIST_VOTE of the wrist views that see it;
- does not lie in front of a fixed camera's measured depth by more than FREE_MARGIN_M (the depth sees through the
  cones the two fixed cameras' silhouettes leave);
then the component standing on the surface, as a mesh (voxel faces, Taubin-smoothed). Generic: no colours, sizes or
places assumed.
"""
import numpy as np
from scipy import ndimage
import cv2

from .geom import plane_basis

VOXEL_M = 0.002
FIXED_DILATE_PX = 2
WRIST_DILATE_PX = 8
WRIST_VOTE = 0.5
FREE_MARGIN_M = 0.008
PAD_M = 0.015
SMOOTH_ITERS = 8
MAX_TRIS = 6000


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


def carve(seed, sil, dep, voxel=VOXEL_M, log=None, name="obj"):
    """(V, F) base frame of the hull of seed's object, or None. sil: [(PinView, mask, ignore)] (views fitted, not
    held out); dep: the fixed cameras' depth entries [(PinView, depth (h, w) m, object mask, valid)]."""
    n, d = seed.plane
    n = np.asarray(n, float)
    u, v = plane_basis(n)
    q0 = -d * n                              # on the plane, orthogonal to u and v: plane coordinates are X @ u, X @ v
    P = seed.P
    pu, pv = P @ u, P @ v
    u0, v0 = pu.min() - PAD_M, pv.min() - PAD_M
    nu = int(np.ceil((pu.max() + PAD_M - u0) / voxel))
    nv = int(np.ceil((pv.max() + PAD_M - v0) / voxel))
    nh = int(np.ceil((seed.height + 0.01) / voxel))
    if nu * nv * nh > 6_000_000 or min(nu, nv, nh) < 2:
        return None
    A, B, H = np.meshgrid(u0 + (np.arange(nu) + 0.5) * voxel, v0 + (np.arange(nv) + 0.5) * voxel,
                          (np.arange(nh) + 0.5) * voxel, indexing="ij")
    X = (q0 + A[..., None] * u + B[..., None] * v + H[..., None] * n).reshape(-1, 3)
    keep = seed.footprint_fn(PAD_M)(X)
    wr_in = np.zeros(len(X), np.int32)
    wr_seen = np.zeros(len(X), np.int32)
    n_fixed = 0
    for view, m, ign in sil:
        if m.sum() < 20:
            continue
        ui, vi, z, ok = _project(X, view)
        idx = np.flatnonzero(ok & keep)
        idx = idx[~ign[vi[idx], ui[idx]]]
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
    C, F = _faces(occ)
    if len(F) == 0:
        return None
    Vb = q0 + (u0 + C[:, :1] * voxel) * u + (v0 + C[:, 1:2] * voxel) * v + (C[:, 2:3] * voxel) * n
    V, F = _smooth(Vb, F)
    if log:
        log(f"[{name}] hull: {int(occ.sum())} voxels of {voxel * 1000:.0f} mm, {len(F)} triangles")
    return V, F


def _faces(occ):
    """Boundary faces of the occupied voxels: vertices on the lattice corners (integer coords), outward triangles."""
    nu, nv, nh = occ.shape
    pad = np.pad(occ, 1)
    quads = []
    # for each axis and direction: occupied voxel with an empty neighbour
    offs = {0: np.array([[0, 0, 0], [0, 1, 0], [0, 1, 1], [0, 0, 1]]),
            1: np.array([[0, 0, 0], [0, 0, 1], [1, 0, 1], [1, 0, 0]]),
            2: np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0]])}
    for ax in range(3):
        for sgn in (-1, 1):
            sh = [0, 0, 0]
            sh[ax] = sgn
            nb = np.roll(pad, -sgn, axis=ax)[1:-1, 1:-1, 1:-1]
            I = np.argwhere(occ & ~nb)
            if not len(I):
                continue
            base = I.copy()
            if sgn > 0:
                base[:, ax] += 1
            q = base[:, None, :] + offs[ax][None]     # offs wind with the normal along +ax
            if sgn < 0:
                q = q[:, ::-1]
            quads.append(q)
    if not quads:
        return np.zeros((0, 3)), np.zeros((0, 3), np.int64)
    Q = np.concatenate(quads)                       # (m, 4, 3)
    key = Q.reshape(-1, 3)
    uniq, inv = np.unique(key, axis=0, return_inverse=True)
    q = inv.reshape(-1, 4)
    F = np.concatenate([q[:, [0, 1, 2]], q[:, [0, 2, 3]]])
    return uniq.astype(np.float64), F.astype(np.int64)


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
