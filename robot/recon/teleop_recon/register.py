"""Fixed cameras registered to each other on the static scene (the 12-15 left Femto's weaker pose).

The calibration places every fixed camera in the base frame from the arm (S0-calib's fit). Two cameras whose poses are
each a few millimetres and a fraction of a degree off disagree about the same table by more than either is off, and
the fused surface, the masks' silhouettes and the texture all smear. The reference camera (the one whose held-out arm
outline check is best) keeps its pose, and with it the arm fit's base-frame anchor; every other fixed camera's pose is
refined against the reference's robot-free median depth (coloured from each camera's plate), seeded from the
calibration, in two steps:

1. the support plane: each cloud's dominant plane (RANSAC, then least squares on its inliers); the source is rotated
   about the reference plane's centre so the normals agree and shifted along the normal so the planes coincide. Three
   degrees of freedom (tilt and height) that the table pins however differently the cameras see the objects.
2. coloured ICP (Park et al. 2017, open3d) for all six, kept only when it is stable: runs started from the plane
   step's result and from starts kicked along the plane must end at the same correction (ICP_AGREE_DEG, ICP_AGREE_M),
   and the clouds must come closer (more overlap, or the same overlap with a median gap 10 % smaller). Cameras facing each other across the table (12-15)
   share little besides the table, ICP then slides along it, and step 1 stands alone.

The correction moves the depth stream's pose only (build.apply_registration): the colour pose is the arm fit's, which
its outline check validates, and moving it by the 12-15 left Femto's table tilt doubled that error. A correction is
applied only when it is small (MAX_ROT_DEG, MAX_SHIFT_M) and brings the two clouds closer; either way the manifest records what was
found.

When the build has already corrected the two Femtos' relative pose (build.pair), both start from corrected poses and
each takes half of the correction found here; the reference then only says which way it is measured.
"""
import numpy as np

from .device import parallel

MAX_ROT_DEG = 3.0
MAX_SHIFT_M = 0.03
MIN_FITNESS = 0.3
GATE_M = 0.02                  # the residual figures: source points with a target point this close
PLANE_TOL_M = 0.004            # support plane inliers
PLANE_MIN_PTS = 2000
PLANE_MIN_NZ = 0.8             # the support plane search tries only normals within ~37 degrees of the base's z
ICP_DISTS = (0.02, 0.01)       # step 2: coarse then fine correspondence distance, from the plane step's result and
ICP_KICK_M, ICP_KICK_DEG = 0.006, 0.6      # from a start kicked this far along the plane (both ways, and in yaw):
ICP_AGREE_DEG, ICP_AGREE_M = 0.25, 0.003   # every run must end at the same correction within these


def reference(cams):
    """The fixed camera whose held-out arm outline (calibration check arm_outline_px) is smallest; ties and missing
    checks by id."""
    def key(c):
        v = ((c.checks or {}).get("arm_outline_px") or {}).get("value")
        return (v is None, v if v is not None else 0.0, c.id)
    fixed = [c for c in cams.values() if c.fixed]
    return min(fixed, key=key).id if fixed else None


def _pcd(P, C):
    import open3d as o3d
    p = o3d.geometry.PointCloud()
    p.points = o3d.utility.Vector3dVector(np.asarray(P, float))
    p.colors = o3d.utility.Vector3dVector(np.clip(np.asarray(C, float), 0, 1))
    return p


def support_plane(P, tol=PLANE_TOL_M, seed=0, min_nz=PLANE_MIN_NZ):
    """(n (3,), d, inlier indices) of P's dominant near-horizontal plane (|n_z| >= min_nz), n upward (+z). A wall or
    a large box side can hold more points than the table in one camera's view; it is never the support."""
    # a seeded RANSAC of our own: Open3D's segment_plane runs its trials on threads and differs run to run
    P = np.asarray(P, float)
    rng = np.random.default_rng(seed)
    best, inl = -1, np.arange(len(P))
    Ps = P[rng.choice(len(P), min(len(P), 20000), replace=False)] if len(P) > 20000 else P
    for _ in range(500):
        a, b, c = Ps[rng.choice(len(Ps), 3, replace=False)]
        n = np.cross(b - a, c - a)
        nn = np.linalg.norm(n)
        if nn < 1e-9:
            continue
        n /= nn
        if abs(n[2]) < min_nz:
            continue
        cnt = int((np.abs((Ps - a) @ n) < 1.5 * tol).sum())
        if cnt > best:
            best, bn, ba = cnt, n, a
    if best > 0:
        inl = np.flatnonzero(np.abs((P - ba) @ bn) < 1.5 * tol)
    for _ in range(3):
        X = P[inl]
        c = X.mean(0)
        n = np.linalg.svd(X - c, full_matrices=False)[2][2]
        n = -n if n[2] < 0 else n
        d = -float(n @ c)
        inl = np.flatnonzero(np.abs(P @ n + d) < tol)
    return n, d, inl


def _rot_between(a, b):
    v = np.cross(a, b)
    c, s = float(a @ b), float(np.linalg.norm(v))
    if s < 1e-12:
        return np.eye(3)
    V = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + V + V @ V * ((1 - c) / s ** 2)


def plane_align(src_P, dst_P, seed=0):
    """T (base -> base) putting the source's support plane on the destination's, or None (no plane in one)."""
    ns, ds, ins = support_plane(src_P, seed=seed)
    nd, dd, ind = support_plane(dst_P, seed=seed)
    if len(ins) < PLANE_MIN_PTS or len(ind) < PLANE_MIN_PTS:
        return None, {}
    piv = dst_P[ind].mean(0)
    R = _rot_between(ns, nd)
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = piv - R @ piv
    # the rotated source plane: normal nd, offset ds' = ds - nd.(piv - R piv); shift along nd to dd
    d_rot = ds - float(nd @ T[:3, 3])
    T[:3, 3] += nd * (d_rot - dd)
    tilt = float(np.degrees(np.arccos(np.clip(ns @ nd, -1, 1))))
    return T, dict(tilt_deg=round(tilt, 3), height_mm=round(float(d_rot - dd) * 1000, 2), inliers=[len(ins), len(ind)])


def residual(P, Q, gate=GATE_M):
    """(median distance of P's points to Q's nearest within gate (m), share of P within gate)."""
    from scipy.spatial import cKDTree
    d, _ = cKDTree(Q).query(P, distance_upper_bound=gate)
    ok = np.isfinite(d)
    return (float(np.median(d[ok])) if ok.any() else None), float(ok.mean())


def icp_cloud(P, C, voxel=0.004):
    """The cloud as colored_icp takes it: thinned, with normals."""
    import open3d as o3d
    p = _pcd(P, C).voxel_down_sample(voxel)
    p.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.015, max_nn=30))
    return p


def colored_icp(s, d, T0=None, dist=0.01, iters=60):
    """(T, fitness) moving cloud s onto d (icp_cloud's)."""
    import open3d as o3d
    reg = o3d.pipelines.registration
    r = reg.registration_colored_icp(s, d, dist, np.eye(4) if T0 is None else T0,
                                     reg.TransformationEstimationForColoredICP(kernel=reg.TukeyLoss(k=dist / 2)),
                                     reg.ICPConvergenceCriteria(relative_fitness=1e-7, relative_rmse=1e-7,
                                                                max_iteration=iters))
    return np.asarray(r.transformation), float(r.fitness)


def _axis_angle(n, a):
    n = np.asarray(n, float) / np.linalg.norm(n)
    V = np.array([[0, -n[2], n[1]], [n[2], 0, -n[0]], [-n[1], n[0], 0]])
    return np.eye(3) + np.sin(a) * V + (1 - np.cos(a)) * V @ V


def _apply(T, P):
    return P @ T[:3, :3].T + T[:3, 3]


def refine(src_P, src_C, dst_P, dst_C):
    """T (4x4, base -> base) moving the source cloud onto the destination, and a dict of what was found. Both clouds in
    the base frame, colours in [0, 1]."""
    T1, info = plane_align(src_P, dst_P)
    info = dict(plane=info or None)
    T = np.eye(4) if T1 is None else T1
    g0, ov0 = residual(_apply(T, src_P), dst_P)
    n = support_plane(dst_P)[0] if T1 is not None else np.array([0.0, 0.0, 1.0])
    u = np.cross(n, [0.0, 1.0, 0.0])
    u /= np.linalg.norm(u)
    v = np.cross(n, u)
    starts = [np.eye(4)]
    for k in (u * ICP_KICK_M, -u * ICP_KICK_M, v * ICP_KICK_M, -v * ICP_KICK_M):
        K = np.eye(4)
        K[:3, 3] = k
        starts.append(K)
    for sgn in (1, -1):
        K = np.eye(4)
        K[:3, :3] = _axis_angle(n, sgn * np.radians(ICP_KICK_DEG))
        starts.append(K)
    s, d = icp_cloud(src_P, src_C), icp_cloud(dst_P, dst_C)

    def descend(K):
        Ti = K @ T
        for dist in ICP_DISTS:
            Ti, fi = colored_icp(s, d, Ti, dist)
        return Ti, fi
    pool = parallel()
    ends = list((pool.map if pool else map)(descend, starts))
    Tb, fb = ends[0]
    dis = [describe(np.linalg.inv(Tb) @ Ti) for Ti, _ in ends[1:]]
    agree_deg, agree_m = max(a for a, _ in dis), max(m for _, m in dis)
    g, ov = residual(_apply(Tb, src_P), dst_P)
    better = closer((g0, ov0), (g, ov))
    stable = agree_deg <= ICP_AGREE_DEG and agree_m <= ICP_AGREE_M and better
    info["icp"] = dict(kept=bool(stable), fitness=round(fb, 4), disagreement_deg=round(agree_deg, 3),
                       disagreement_mm=round(agree_m * 1000, 2), overlap_2cm=[round(ov0, 3), round(ov, 3)],
                       median_gap_mm=[None if g0 is None else round(g0 * 1000, 2), None if g is None else round(g * 1000, 2)])
    if stable:
        T = Tb
    info["fitness"] = round(fb, 4) if stable else None
    info["steps"] = ([] if T1 is None else ["support plane"]) + (["coloured ICP"] if stable else [])
    return T, info


def describe(T):
    ang = float(np.degrees(np.arccos(np.clip((np.trace(T[:3, :3]) - 1) / 2, -1, 1))))
    return ang, float(np.linalg.norm(T[:3, 3]))


def closer(before, after):
    """Whether residual() after a correction is better than before: more overlap, or the same overlap with a median
    gap 10 % smaller."""
    (g0, ov0), (g, ov) = before, after
    return ov > ov0 + 0.01 or (ov >= ov0 - 0.005 and g is not None and g0 is not None and g < g0 * 0.9)


def decide(T, info, max_rot=MAX_ROT_DEG, max_shift=MAX_SHIFT_M, min_fit=MIN_FITNESS, before=None, after=None):
    """(apply?, why). before/after: residual() of the source cloud uncorrected and corrected; when given, the
    correction must bring the clouds closer (the 12-03 right Femto's plane step, once the search kept to the table,
    tilted it 1.05 deg and widened the median gap 7.3 -> 11.4 mm)."""
    ang, sh = describe(T)
    if not info.get("steps"):
        return False, "neither a support plane in both clouds nor a stable ICP"
    if before is not None and after is not None and not closer(before, after):
        g0, g = (None if x[0] is None else round(x[0] * 1000, 2) for x in (before, after))
        return False, (f"the clouds do not come closer (median gap {g0} -> {g} mm, overlap within 2 cm "
                       f"{before[1]:.3f} -> {after[1]:.3f}; {ang:.2f} deg, {sh * 1000:.1f} mm)")
    if info.get("fitness") is not None and info["fitness"] < min_fit:
        return False, f"overlap too small (fitness {info.get('fitness')} < {min_fit})"
    if ang > max_rot or sh > max_shift:
        return False, f"correction too large ({ang:.2f} deg, {sh * 1000:.1f} mm; limits {max_rot} deg, {max_shift * 1000:.0f} mm)"
    return True, f"{' + '.join(info['steps'])}: {ang:.2f} deg, {sh * 1000:.1f} mm"
