"""The wrist camera check: the carried wrist mount (calib3 W3) and joint offsets (calib2), checked, never refitted.

The DaBai's depth at each hold, placed in base through the joints (FK with the carried offsets) and the carried mount
X_depth (T_wrist_depth), is compared with the static scene the two Femtos see (their background over the holds, placed
with their own poses). The Femtos' poses come from the arm's outline in the Femtos' frames; nothing in the reference
comes from the wrist camera's own frames.

Three numbers:
  wrist_scene_mm       median |point-to-plane| distance of the wrist depth to the Femto scene, at the carried calibration.
  wrist_mount_shift_mm, wrist_mount_rot_deg
                       the one rigid correction of the mount (in the depth camera's frame) that best lands every hold's
                       wrist depth on the scene. A wrong mount shows directly; a wrong proximal, distal or wrist offset
                       shows as a rotation about the pitch axis (the three axes are parallel), plus pose-dependent misfit.
The correction is robust (Cauchy) so that a near object off by a few px (the teal case) and the arm's pose-dependent 1.9 deg
roll (calib4) do not decide it. If the scene cannot show a 2 cm / 3 deg mount error in some direction (a single flat table),
the check says so and fails rather than passing blind. Observability is measured, not modelled: the correction is refitted
with each hold left out, and it is observable when those fits stay within half the thresholds of the full fit
(observable_mm, the residual change a 2 cm / 3 deg error makes in the weakest direction, is reported for information).

Without Femtos the wrist depth is checked against the support plane the robot stands on: height and tilt only.

Limitation: a yaw offset (motor 1) turns the arm and the Femto poses fitted from it together; neither check can see it.
"""
import time

import cv2
import numpy as np
from scipy.spatial import cKDTree

from . import schema
from .femto import DepthCam
from .geom import inv, rodrigues, rotvec
from .recording import read_depth

SCENE_THRESHOLD_MM = 10.0
SHIFT_THRESHOLD_MM = 10.0
ROT_THRESHOLD_DEG = 1.5
OBSERVABLE_MIN_MM = 4.0      # information only now (see the module text): the weakest direction's RMS change
PLANE_THRESHOLD_MM = 10.0
PLANE_TILT_DEG = 1.5
MATCH_M = 0.05               # correspondences further than this are not the same surface
ROBOT_GUARD_M = 0.03         # wrist points this close to the robot model (its own fingers, arm) are dropped
WRIST_RANGE = (0.2, 2.0)
VOXEL_M = 0.008
PRIOR_MM = 1.0
CAUCHY_M = 0.003           # robust scale of the mount fit (the depth noise at 0.3-0.6 m)
TRIM_M = 0.015             # residuals beyond this get no weight: surfaces the Femtos do not see, matched to others


def voxel(P, N=None, size=VOXEL_M):
    k = np.floor(P / size).astype(np.int64)
    _, i = np.unique(k, axis=0, return_index=True)
    return (P[i], None if N is None else N[i])


def organized_normals(Pimg, step=2):
    """Normals of an organized point image (h, w, 3) (nan = none) from central differences; camera-facing."""
    dx = np.full_like(Pimg, np.nan)
    dy = np.full_like(Pimg, np.nan)
    dx[:, step:-step] = Pimg[:, 2 * step:] - Pimg[:, :-2 * step]
    dy[step:-step] = Pimg[2 * step:] - Pimg[:-2 * step]
    n = np.cross(dx, dy)
    nn = np.linalg.norm(n, axis=-1, keepdims=True)
    n = n / np.where(nn > 0, nn, np.nan)
    n *= -np.sign(np.sum(n * Pimg, -1, keepdims=True))
    # reject depth discontinuities: neighbours too far apart for their range
    ok = (np.linalg.norm(dx, axis=-1) < 0.04 * step * Pimg[..., 2]) & (np.linalg.norm(dy, axis=-1) < 0.04 * step * Pimg[..., 2])
    n[~ok] = np.nan
    return n


def depth_cloud(dcam, d):
    """Organized camera-frame points (h, w, 3) of a depth image in metres (nan = none)."""
    P = np.full((dcam.h, dcam.w, 3), np.nan)
    m = np.isfinite(d)
    P[m] = dcam.points(d, m)
    return P


class Scene:
    """The Femtos' static scene in base: points and normals, a KD tree."""

    def __init__(self, femto_data, poses):
        Ps, Ns = [], []
        for data in femto_data:
            A = poses[data.name]
            bg = np.where(np.isfinite(data.bg), data.bg, np.nan)
            Pimg = depth_cloud(data.dcam, bg)
            Nimg = organized_normals(Pimg)
            m = np.isfinite(Pimg).all(-1) & np.isfinite(Nimg).all(-1)
            P, N = Pimg[m], Nimg[m]
            Ps.append(P @ A[:3, :3].T + A[:3, 3])
            Ns.append(N @ A[:3, :3].T)
        P, N = voxel(np.vstack(Ps), np.vstack(Ns))
        self.P, self.N = P, N
        self.tree = cKDTree(P)


class WristData:
    """Per hold: the wrist depth median in its camera frame (points, subsampled) and the hold's joints."""

    def __init__(self, rec, cal_cam, holds, robot, offsets, max_pts=3000, log=print):
        cam = rec.cameras["front"]
        sd = cal_cam["streams"]["depth"]
        self.dcam = DepthCam(sd["K"], sd["distortion"]["coeffs"], sd["width"], sd["height"], sd["depth_bias"])
        self.X = np.asarray(sd["pose"]["T_link_cam"], float)
        self.link = sd["pose"]["link"]
        off = float(sd["time"]["offset_s"])
        di = cam.index("depth", sd["time"]["clock"])
        self.P, self.q, self.hold_ids = [], [], []
        rng = np.random.default_rng(0)
        t0 = time.time()
        for hi, (a, b, q) in enumerate(holds):
            tj = di.t + off
            sel = np.flatnonzero((tj >= a + 0.15) & (tj <= b - 0.1))
            if len(sel) == 0:
                continue
            D = np.stack([self.dcam.metres(read_depth(di.paths[i])) for i in sel])
            with np.errstate(all="ignore"):
                d = np.nanmedian(D, 0) if len(D) > 1 else D[0]
            d[(d < WRIST_RANGE[0]) | (d > WRIST_RANGE[1])] = np.nan
            P = self.dcam.points(d)
            if len(P) < 200:
                continue
            if len(P) > max_pts * 3:
                P = P[rng.choice(len(P), max_pts * 3, replace=False)]
            self.P.append(P)
            self.q.append(q)
            self.hold_ids.append(hi)
        self.q = np.array(self.q)
        # drop what the wrist sees of the robot itself (fingers, gripper, its own arm)
        rob_P, _, rob_L = robot.surface_samples(tuple(l for l in robot.meshes if l != "camera_box"), spacing=0.006)
        links = tuple(l for l in robot.meshes if l != "camera_box")
        from .urdf import posed
        for k in range(len(self.P)):
            fk = robot.fk(self.q[k], offsets)
            T = fk[self.link][0] @ self.X
            Pb = self.P[k] @ T[:3, :3].T + T[:3, 3]
            R = posed(fk, links, rob_P, rob_L)[0]
            dd, _ = cKDTree(R).query(Pb, distance_upper_bound=ROBOT_GUARD_M)
            P = self.P[k][~np.isfinite(dd)]
            self.P[k] = P[:max_pts] if len(P) > max_pts else P
        self.T_link = np.array([robot.fk(q, offsets)[self.link][0] for q in self.q]) if len(self.q) else np.zeros((0, 4, 4))
        log(f"[wrist] {len(self.P)} holds with depth, {sum(len(p) for p in self.P)} points, {time.time() - t0:.1f} s")


def _residuals(wd, scene, X, delta=None):
    """Point-to-plane residuals, Jacobian (n, 6) w.r.t. a mount correction in the camera frame (rotvec, translation),
    per point hold index; matched points only."""
    D = np.eye(4) if delta is None else delta
    rs, Js, hs = [], [], []
    for k, P in enumerate(wd.P):
        T = wd.T_link[k] @ X @ D
        Pb = P @ T[:3, :3].T + T[:3, 3]
        dd, j = scene.tree.query(Pb, distance_upper_bound=MATCH_M)
        ok = np.isfinite(dd)
        if not ok.any():
            continue
        n = scene.N[j[ok]]
        r = np.sum((Pb[ok] - scene.P[j[ok]]) * n, 1)
        m = n @ T[:3, :3]          # normals in the (corrected) camera frame
        y = P[ok]
        J = np.concatenate([np.cross(y, m), m], 1)
        rs.append(r)
        Js.append(J)
        hs.append(np.full(len(r), k))
    if not rs:
        return np.zeros(0), np.zeros((0, 6)), np.zeros(0, int)
    return np.concatenate(rs), np.vstack(Js), np.concatenate(hs)


def _weights(r, c):
    w = 1.0 / (1.0 + (r / c) ** 2)
    w[np.abs(r) > TRIM_M] = 0.0
    return w


def fit_mount(wd, scene, X, iters=12, c=CAUCHY_M):
    """The one mount correction (camera frame) over every hold; robust Cauchy IRLS. Returns (delta 4x4, info)."""
    D = np.eye(4)
    for _ in range(iters):
        r, J, _ = _residuals(wd, scene, X, D)
        if len(r) < 100:
            raise RuntimeError(f"wrist: only {len(r)} wrist depth points land near the Femto scene")
        w = _weights(r, c)
        # a weak prior on the correction (a 3 deg / 2 cm correction costs as much as 1 mm RMS of residual) keeps the
        # directions the scene cannot see at zero instead of wandering; observable_mm says which those are
        P = w.sum() * (PRIOR_MM / 1000.0) ** 2 * np.diag(1.0 / np.array([np.radians(3.0)] * 3 + [0.02] * 3) ** 2)
        xi = np.concatenate([rotvec(D[:3, :3]), D[:3, 3]])
        H = (J * w[:, None]).T @ J + P
        step = -np.linalg.solve(H, (J * w[:, None]).T @ r + P @ xi)
        S = np.eye(4)
        S[:3, :3] = rodrigues(step[:3])
        S[:3, 3] = step[3:]
        D = D @ S
        if np.linalg.norm(step[3:]) < 1e-5 and np.linalg.norm(step[:3]) < 1e-5:
            break
    r, J, _ = _residuals(wd, scene, X, D)
    w = _weights(r, c)
    # observability: worst-case RMS change of the residual for a mount error of 3 deg / 2 cm size
    Sc = np.diag([np.radians(3.0)] * 3 + [0.02] * 3)
    Hs = Sc @ ((J * w[:, None]).T @ J) @ Sc / max(w.sum(), 1e-9)
    ev, evec = np.linalg.eigh(Hs)
    return D, {"observable_mm": float(1000 * np.sqrt(max(ev[0], 0))), "weakest_direction": evec[:, 0].tolist(),
               "points": int(len(r)), "residual_after_mm": float(1000 * np.median(np.abs(r)))}


def scene_mm(wd, scene, X):
    r, _, h = _residuals(wd, scene, X)
    n = sum(len(p) for p in wd.P)
    per = [float(1000 * np.median(np.abs(r[h == k]))) for k in range(len(wd.P)) if (h == k).sum() >= 50]
    return (float(1000 * np.median(np.abs(r))) if len(r) else None), len(r) / max(n, 1), per


class _Holds:
    """A subset of WristData's holds (for leave-one-out fits)."""

    def __init__(self, wd, keep):
        self.P = [wd.P[k] for k in keep]
        self.T_link = wd.T_link[list(keep)]


def _pose_dev(D, D0):
    E = inv(D0) @ D
    return float(1000 * np.linalg.norm(E[:3, 3])), float(np.degrees(np.linalg.norm(rotvec(E[:3, :3]))))


def check_wrist(wd, femto_data, poses, log=print):
    """The wrist checks against the Femto scene; returns checks (schema)."""
    t0 = time.time()
    scene = Scene(femto_data, poses)
    X = wd.X
    sm, cover, per = scene_mm(wd, scene, X)
    D, info = fit_mount(wd, scene, X)
    shift = float(1000 * np.linalg.norm(D[:3, 3]))
    rot = float(np.degrees(np.linalg.norm(rotvec(D[:3, :3]))))
    loo = []
    if len(wd.P) >= 4:
        for k in range(len(wd.P)):
            try:
                Dk, _ = fit_mount(_Holds(wd, [j for j in range(len(wd.P)) if j != k]), scene, X)
            except RuntimeError:
                continue
            loo.append(_pose_dev(Dk, D))
    loo = np.array(loo).reshape(-1, 2)
    loo_shift = float(loo[:, 0].max()) if len(loo) else None
    loo_rot = float(loo[:, 1].max()) if len(loo) else None
    obs = len(loo) >= 3 and loo_shift <= SHIFT_THRESHOLD_MM / 2 and loo_rot <= ROT_THRESHOLD_DEG / 2
    det = {"observable": bool(obs), "leave_one_hold_out_max_shift_mm": loo_shift, "leave_one_hold_out_max_rot_deg": loo_rot,
           "observable_mm": info["observable_mm"], "correction_T_cam": D.tolist(),
           "rotvec_deg": np.degrees(rotvec(D[:3, :3])).tolist(), "shift_m": D[:3, 3].tolist(),
           "residual_after_mm": info["residual_after_mm"], "holds": len(wd.P)}
    why = None if obs else ("unobservable: the correction moves by more than half the threshold when one hold is left out "
                            "(a scene too flat for the wrist to pin its mount)")
    checks = {
        "wrist_scene_mm": schema.check(sm, SCENE_THRESHOLD_MM, sm is not None and sm <= SCENE_THRESHOLD_MM, "mm",
                                       {"coverage": cover, "per_hold_mm": per, "scene_points": int(len(scene.P))}),
        "wrist_mount_shift_mm": schema.check(shift, SHIFT_THRESHOLD_MM, obs and shift <= SHIFT_THRESHOLD_MM, "mm",
                                             dict(det, why=why) if why else det),
        "wrist_mount_rot_deg": schema.check(rot, ROT_THRESHOLD_DEG, obs and rot <= ROT_THRESHOLD_DEG, "deg",
                                            {"observable": bool(obs)}),
    }
    log(f"[wrist] scene {sm if sm is None else round(sm, 2)} mm (coverage {cover:.2f}), mount correction {shift:.1f} mm "
        f"{rot:.2f} deg (rotvec deg {np.round(det['rotvec_deg'], 2).tolist()}), leave-one-out spread "
        f"{loo_shift if loo_shift is None else round(loo_shift, 1)} mm / {loo_rot if loo_rot is None else round(loo_rot, 2)} deg "
        f"(observable {obs}), after {info['residual_after_mm']:.2f} mm, {time.time() - t0:.1f} s")
    return checks


def check_wrist_plane(wd, support_z, log=print):
    """No Femtos: the wrist depth near the support plane; height (mm) and tilt (deg) of the plane it sees."""
    pts = []
    for k, P in enumerate(wd.P):
        T = wd.T_link[k] @ wd.X
        Pb = P @ T[:3, :3].T + T[:3, 3]
        pts.append(Pb[np.abs(Pb[:, 2] - support_z) < 0.05])
    P = np.vstack(pts) if pts else np.zeros((0, 3))
    if len(P) < 300:
        c = schema.check(None, PLANE_THRESHOLD_MM, False, "mm",
                         {"reason": f"only {len(P)} wrist depth points near the support plane z = {support_z:.3f} m"})
        return {"wrist_plane_mm": c}
    rng = np.random.default_rng(0)
    best, best_n = None, -1
    for _ in range(300):
        s = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(s[1] - s[0], s[2] - s[0])
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        cnt = int((np.abs((P - s[0]) @ n) < 0.005).sum())
        if cnt > best_n:
            best, best_n = (n, s[0]), cnt
    n, p0 = best
    inl = P[np.abs((P - p0) @ n) < 0.005]
    c0 = inl.mean(0)
    n = np.linalg.svd(inl - c0, full_matrices=False)[2][2]
    n = n if n[2] > 0 else -n
    height = float(1000 * (np.median(inl[:, 2]) - support_z))
    tilt = float(np.degrees(np.arccos(min(1.0, abs(n[2])))))
    ok = abs(height) <= PLANE_THRESHOLD_MM and tilt <= PLANE_TILT_DEG
    log(f"[wrist] support plane: height {height:+.1f} mm, tilt {tilt:.2f} deg, {len(inl)} points")
    return {"wrist_plane_mm": schema.check(abs(height), PLANE_THRESHOLD_MM, ok, "mm",
                                           {"height_mm": height, "tilt_deg": tilt, "tilt_threshold_deg": PLANE_TILT_DEG,
                                            "points": int(len(inl))})}
