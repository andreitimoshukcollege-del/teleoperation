"""The wrist check when the wrist has colour only (CameraHost, no depth).

The CLI uses the two functions at the end of this file: motion_time_offset (the CameraHost time offset from image
motion against joint speed) and HandEye (the mount rotation from relative motion between hold frames). The render-and-
match check first described below is kept for reference: it found no pose on the 2026-12-15 sweep (see the note at
the end).

Render-and-match: the wrist camera's pose from the Femtos' scene.

Reference: each Femto's static scene. The background depth (FemtoData.static, the 80th percentile over holds: the arm
has moved away) is lifted into base with the Femto's pose. The per-pixel median of the hold colour frames is the matching
image. Both come from the Femtos only: the wrist is never checked against its own frames.

Per hold: SIFT matches from the wrist frame to the references give 2D-3D pairs. PnP (RANSAC, then LM on the inliers)
gives the camera's pose in base, independent of the robot. Then:
  - reprojection at the carried calibration: the same inliers projected with FK(q + offsets) @ T_link_cam (px);
  - the mount the hold implies: inv(FK) @ T_base_cam_pnp, as a correction to the carried mount in the camera frame;
    a robust mean over holds (shift mm, rotation deg) and the per-hold spread.
A wrong mount shifts every hold the same way in the camera frame. A wrong joint offset shifts holds differently
(it acts before the wrist), so it shows up as per-hold spread and as reprojection error.

Time offset: PnP poses of frames during the motion, against FK at the frame's stamp + offset over a grid of offsets.
The offset minimizing the median rotation disagreement is the estimate. Per-move estimates give the spread.
"""
import time

import cv2
import numpy as np

from .geom import inv
from .recording import read_color

RATIO = 0.85
GUIDE_PX = 60            # matching radius around the render's prediction (px at 640x360)
PNP_PX = 3.0               # RANSAC inlier threshold at 640x360
MIN_INLIERS = 20
SIFT_FEATURES = 4000
NEAR_EDGE_M = 0.02         # a reference keypoint whose 3x3 depth spread exceeds this sits on an edge: dropped
REPROJ_THRESHOLD_PX = 6.0  # carried calibration: median reprojection at 640x360 (f ~358 px: 1 px ~ 0.16 deg)
SHIFT_THRESHOLD_MM = 15.0
ROT_THRESHOLD_DEG = 1.5


def _K(K4):
    return np.array([[K4[0], 0, K4[2]], [0, K4[1], K4[3]], [0, 0, 1.0]])


def rot_deg(R):
    return float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))))


def scaled_K(K4, w0, h0, w, h):
    """Intrinsics of a stream scaled from w0 x h0 to w x h (pixel centres at integers)."""
    sx, sy = w / w0, h / h0
    return [K4[0] * sx, K4[1] * sy, (K4[2] + 0.5) * sx - 0.5, (K4[3] + 0.5) * sy - 0.5]


class FemtoReference:
    """One Femto's static scene as a coloured cloud in base: the background depth (the arm has moved away) lifted to every
    colour pixel it covers, with the median hold colour."""

    @staticmethod
    def _clean_colour(fd):
        """Per-pixel median of the hold colour frames over the holds where the arm is not at that pixel."""
        raw = np.stack([fd.ccam.load(p) for p in fd.hold_color]).astype(np.float32)
        fg = np.stack([_fg_in_colour(fd, h) for h in range(len(fd.hold_color))])
        ims = raw.copy()
        ims[fg] = np.nan
        with np.errstate(all="ignore"):
            med = np.nanmedian(ims, 0)
        allfg = np.isnan(med)
        med[allfg] = np.median(raw, 0)[allfg]
        return med.astype(np.uint8)

    def __init__(self, fd, A, log=print):
        t0 = time.time()
        self.image = self._clean_colour(fd)
        P = fd.dcam.points(fd.static)
        Pc = P @ fd.T_color_depth[:3, :3].T + fd.T_color_depth[:3, 3]
        K = _K(fd.ccam.K4)
        w, h = fd.ccam.w, fd.ccam.h
        uv = (Pc[:, :2] / Pc[:, 2:3]) * [K[0, 0], K[1, 1]] + [K[0, 2], K[1, 2]]
        u, v = np.round(uv[:, 0]).astype(int), np.round(uv[:, 1]).astype(int)
        ok = (u >= 0) & (u < w) & (v >= 0) & (v < h) & (Pc[:, 2] > 0)
        Z = np.full((h, w), 1e9, np.float32)
        order = np.argsort(-Pc[ok, 2])
        ii = np.flatnonzero(ok)[order]
        Z[v[ii], u[ii]] = Pc[ii, 2]
        # fill the gaps between the projected depth pixels (512 -> 1280) with the nearest (smallest) depth around;
        # drop pixels on depth edges (the fill would bridge foreground and background)
        Zf = cv2.erode(Z, np.ones((5, 5), np.uint8))
        Zmax = cv2.dilate(np.where(Z < 1e8, Z, 0).astype(np.float32), np.ones((5, 5), np.uint8))
        good = (Zf < 1e8) & (Zmax - Zf < NEAR_EDGE_M * np.maximum(Zf, 0.3))
        vv, uu = np.nonzero(good)
        z = Zf[vv, uu].astype(np.float64)
        Pcol = np.stack([(uu - K[0, 2]) / K[0, 0] * z, (vv - K[1, 2]) / K[1, 1] * z, z], 1)
        A_c = A @ inv(fd.T_color_depth)           # T_base_color
        self.X = Pcol @ A_c[:3, :3].T + A_c[:3, 3]
        self.rgb = self.image[vv, uu]
        self.name = fd.name
        log(f"[wrist-ref {fd.name}] {len(self.X)} coloured points, {time.time() - t0:.1f} s")


def _fg_in_colour(fd, h):
    """Hold h's foreground (the arm, nearer than the background) as a colour-image mask, grown."""
    P = fd.dcam.points(fd.hold_depth[h], fd.fg[h])
    m = np.zeros((fd.ccam.h, fd.ccam.w), np.uint8)
    if len(P):
        Pc = P @ fd.T_color_depth[:3, :3].T + fd.T_color_depth[:3, 3]
        K = fd.ccam.K4
        u = np.round(Pc[:, 0] / Pc[:, 2] * K[0] + K[2]).astype(int)
        v = np.round(Pc[:, 1] / Pc[:, 2] * K[1] + K[3]).astype(int)
        ok = (u >= 0) & (u < fd.ccam.w) & (v >= 0) & (v < fd.ccam.h)
        m[v[ok], u[ok]] = 1
    return cv2.dilate(m, np.ones((25, 25), np.uint8)) > 0


class Matcher:
    """Matches a wrist frame to the Femtos' scene rendered at a guess of the wrist pose."""

    def __init__(self, refs, K, dist, w, h):
        self.X = np.concatenate([r.X for r in refs])
        self.rgb = np.concatenate([r.rgb for r in refs])
        self.K, self.dist, self.w, self.h = K, dist, w, h
        self.sift = cv2.SIFT_create(SIFT_FEATURES)
        self.bf = cv2.BFMatcher(cv2.NORM_L2)

    def render(self, T_cam_base):
        """Synthetic colour and the base point behind each pixel (index into X, -1 = none), distortion applied. Points are
        splatted 2x2 (nearest wins), the remaining holes filled once from their 3x3 neighbourhood."""
        Pc = self.X @ T_cam_base[:3, :3].T + T_cam_base[:3, 3]
        idx = np.flatnonzero(Pc[:, 2] > 0.05)
        uv = cv2.projectPoints(Pc[idx], np.zeros(3), np.zeros(3), self.K, self.dist)[0].reshape(-1, 2)
        ok = (uv[:, 0] > -1) & (uv[:, 0] < self.w) & (uv[:, 1] > -1) & (uv[:, 1] < self.h)
        idx, uv = idx[ok], uv[ok]
        z = Pc[idx, 2]
        o = np.argsort(-z)                      # far first: near overwrites
        idx, uv = idx[o], uv[o]
        I = np.full((self.h, self.w), -1, np.int64)
        u0, v0 = np.floor(uv[:, 0]).astype(int), np.floor(uv[:, 1]).astype(int)
        for du in (0, 1):
            for dv in (0, 1):
                u, v = u0 + du, v0 + dv
                k = (u >= 0) & (u < self.w) & (v >= 0) & (v < self.h)
                # nearest wins across the four writes too: write far-to-near per offset, then keep the nearer
                Inew = np.full_like(I, -1)
                Inew[v[k], u[k]] = idx[k]
                zi = np.where(I >= 0, Pc[np.maximum(I, 0), 2], np.inf)
                zn = np.where(Inew >= 0, Pc[np.maximum(Inew, 0), 2], np.inf)
                I = np.where(zn < zi, Inew, I)
        hole = I < 0
        if hole.any():
            Zi = np.where(I >= 0, Pc[np.maximum(I, 0), 2], 1e9).astype(np.float32)
            Zm = cv2.erode(Zi, np.ones((3, 3), np.uint8))
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    Is = np.roll(np.roll(I, dy, 0), dx, 1)
                    Zs = np.roll(np.roll(Zi, dy, 0), dx, 1)
                    take = hole & (Is >= 0) & (Zs <= Zm + 1e-6)
                    I[take] = Is[take]
                    hole &= ~take
        img = np.zeros((self.h, self.w, 3), np.uint8)
        img[I >= 0] = self.rgb[I[I >= 0]]
        return img, I

    def pairs(self, rgb, T_guess, mask=None, radius=GUIDE_PX):
        """2D (wrist frame) - 3D (base) pairs from matching the frame to the render at T_guess (T_cam_base). The render
        is near the frame's view, so a frame keypoint is compared only with render keypoints within `radius` px; the
        best must beat the second best by RATIO (Lowe) and be mutual."""
        syn, I = self.render(T_guess)
        g1 = cv2.GaussianBlur(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY), (0, 0), 1.0)
        g2 = cv2.GaussianBlur(cv2.cvtColor(syn, cv2.COLOR_RGB2GRAY), (0, 0), 1.0)
        m1 = None if mask is None else (~mask).astype(np.uint8) * 255
        k1, d1 = self.sift.detectAndCompute(g1, m1)
        valid = cv2.erode((I >= 0).astype(np.uint8), np.ones((7, 7), np.uint8)) * 255
        k2, d2 = self.sift.detectAndCompute(g2, valid)
        if d1 is None or d2 is None or len(k1) < 10 or len(k2) < 10:
            return np.zeros((0, 2)), np.zeros((0, 3))
        p1 = np.array([k.pt for k in k1])
        p2 = np.array([k.pt for k in k2])
        from scipy.spatial import cKDTree
        tree = cKDTree(p2)
        cand = tree.query_ball_point(p1, radius)
        best = np.full(len(p1), -1)
        for i, c in enumerate(cand):
            if len(c) == 0:
                continue
            dd = np.linalg.norm(d2[c] - d1[i], axis=1)
            o = np.argsort(dd)
            if len(c) == 1 or dd[o[0]] < RATIO * dd[o[1]]:
                best[i] = c[o[0]]
        # mutual: the render keypoint's best frame keypoint (within radius) is this one
        cand2 = cKDTree(p1).query_ball_point(p2, radius)
        back = np.full(len(p2), -1)
        for j, c in enumerate(cand2):
            if len(c):
                back[j] = c[int(np.argmin(np.linalg.norm(d1[c] - d2[j], axis=1)))]
        sel = np.flatnonzero((best >= 0) & (back[np.maximum(best, 0)] == np.arange(len(p1))))
        uv, q2 = p1[sel], p2[best[sel]]
        ii = I[np.round(q2[:, 1]).astype(int).clip(0, self.h - 1), np.round(q2[:, 0]).astype(int).clip(0, self.w - 1)]
        keep = ii >= 0
        return uv[keep], self.X[ii[keep]]


def pnp(uv, X, K, dist, T_guess=None):
    """T_cam_base from 2D-3D pairs, or None. Returns (T, inlier index)."""
    if len(uv) < MIN_INLIERS:
        return None, None
    if T_guess is not None:
        rv0, tv0 = cv2.Rodrigues(T_guess[:3, :3])[0], T_guess[:3, 3].reshape(3, 1).copy()
        ok, rv, tv, inl = cv2.solvePnPRansac(X.astype(np.float64), uv.astype(np.float64), K, dist, rv0, tv0, True,
                                             iterationsCount=3000, reprojectionError=PNP_PX, confidence=0.999,
                                             flags=cv2.SOLVEPNP_ITERATIVE)
    else:
        ok, rv, tv, inl = cv2.solvePnPRansac(X.astype(np.float64), uv.astype(np.float64), K, dist, iterationsCount=3000,
                                             reprojectionError=PNP_PX, confidence=0.999, flags=cv2.SOLVEPNP_EPNP)
    if not ok or inl is None or len(inl) < MIN_INLIERS:
        return None, None
    inl = inl.ravel()
    rv, tv = cv2.solvePnPRefineLM(X[inl].astype(np.float64), uv[inl].astype(np.float64), K, dist, rv, tv)
    T = np.eye(4)
    T[:3, :3] = cv2.Rodrigues(rv)[0]
    T[:3, 3] = tv.ravel()
    return T, inl


def reproj_px(T_cam_base, X, uv, K, dist):
    rv = cv2.Rodrigues(T_cam_base[:3, :3])[0]
    p = cv2.projectPoints(X.astype(np.float64), rv, T_cam_base[:3, 3].astype(np.float64), K, dist)[0].reshape(-1, 2)
    return np.hypot(*(p - uv).T)


class WristColor:
    """The CameraHost wrist frames, the carried mount and intrinsics, the robot."""

    def __init__(self, frames, cal_cam, robot, offsets, joints, time_offset_s):
        sc = cal_cam["streams"]["color"]
        self.frames = frames
        self.K4 = scaled_K(sc["K"], sc["width"], sc["height"], frames.width, frames.height) \
            if (frames.width, frames.height) != (sc["width"], sc["height"]) else list(sc["K"])
        self.K = _K(self.K4)
        self.dist = np.asarray(sc["distortion"]["coeffs"], float)
        self.X = np.asarray(sc["pose"]["T_link_cam"], float)
        self.link = sc["pose"]["link"]
        self.robot, self.offsets, self.joints, self.off = robot, offsets, joints, float(time_offset_s)

    def T_link(self, q):
        return self.robot.fk(q, self.offsets)[self.link][0]

    def self_mask(self, n=80, dark=0.5, grow=11):
        """The fingers and gripper are fixed in the wrist view (motor 10 does not move the jaws): in the per-pixel median of
        frames spread over the take the scene averages to grey and the black gripper stays. Its dark region (closed over
        the screw heads, large components only, grown) is the mask. Returns uv -> bool (True = drop)."""
        if getattr(self, "_mask", None) is None:
            idx = np.linspace(0, len(self.frames) - 1, n).astype(int)
            G = np.stack([cv2.cvtColor(self.frames.read(i), cv2.COLOR_RGB2GRAY) for i in idx]).astype(np.float32)
            G /= G.reshape(len(G), -1).mean(1)[:, None, None]
            med = np.median(G, 0)
            m = (med < dark * np.median(med)).astype(np.uint8)
            m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))
            k, lab, st, _ = cv2.connectedComponentsWithStats(m, connectivity=8)
            keep = np.zeros(k, bool)
            keep[1:] = st[1:, cv2.CC_STAT_AREA] >= 0.002 * m.size
            self._mask = cv2.dilate(keep[lab].astype(np.uint8), np.ones((grow, grow), np.uint8)) > 0
        M, h, w = self._mask, self.frames.height, self.frames.width
        return lambda uv: M[np.clip(np.round(uv[:, 1]).astype(int), 0, h - 1), np.clip(np.round(uv[:, 0]).astype(int), 0, w - 1)]


def hold_poses(wc, matcher, holds, log=print):
    """Per hold: the wrist frame in the middle of the hold, its PnP pose and the carried pose."""
    out = []
    t = wc.frames.t + wc.off
    wc.self_mask()
    for hi, (a, b, q) in enumerate(holds):
        sel = np.flatnonzero((t >= a + 0.2) & (t <= b - 0.1))
        if len(sel) == 0:
            continue
        T_link = wc.T_link(np.asarray(q))
        T_cam_base_carried = inv(T_link @ wc.X)
        best = None
        for i in sel[[len(sel) // 2, len(sel) // 4, (3 * len(sel)) // 4]] if len(sel) >= 4 else sel[:1]:
            r = locate(wc, matcher, wc.frames.read(i), T_cam_base_carried)
            if r is not None and (best is None or len(r[1]) > len(best[2])):
                best = (i,) + r
        if best is None:
            log(f"[wrist-color] hold {hi}: no pose")
            continue
        i, T, inl, uv, X = best
        out.append({"hold": hi, "frame": int(i), "q": np.asarray(q), "T_cam_base": T, "uv": uv, "X": X,
                    "n": len(inl), "pnp_px": float(np.median(reproj_px(T, X, uv, wc.K, wc.dist))),
                    "carried_px": float(np.median(reproj_px(T_cam_base_carried, X, uv, wc.K, wc.dist))),
                    "X_obs": inv(T_link) @ inv(T)})
    return out


def locate(wc, matcher, rgb, T_guess, rounds=2):
    """The wrist camera's pose (T_cam_base) in one frame: match to the render at the guess, PnP, render again at the
    result. Returns (T, inliers, uv, X) with uv, X the inlier pairs, or None."""
    T, out = T_guess, None
    for _ in range(rounds):
        uv, X = matcher.pairs(rgb, T, wc._mask)
        Tn, inl = pnp(uv, X, wc.K, wc.dist, T)
        if Tn is None:
            break
        T, out = Tn, (Tn, inl, uv[inl], X[inl])
    return out


def robust_mean_pose(Ds):
    """Rotation by the chordal L1-ish mean (iterated median of rotvecs), translation by the median."""
    rv = np.array([cv2.Rodrigues(D[:3, :3])[0].ravel() for D in Ds])
    tr = np.array([D[:3, 3] for D in Ds])
    r = np.median(rv, 0)
    t = np.median(tr, 0)
    D = np.eye(4)
    D[:3, :3] = cv2.Rodrigues(r)[0]
    D[:3, 3] = t
    return D, rv, tr


def check_wrist_color(wc, femto_datas, femto_poses, holds, log=print):
    """Returns (checks, detail). femto_poses: {name: T_base_depth}."""
    from . import schema
    t0 = time.time()
    refs = [FemtoReference(fd, femto_poses[fd.name], log=log) for fd in femto_datas]
    matcher = Matcher(refs, wc.K, wc.dist, wc.frames.width, wc.frames.height)
    hp = hold_poses(wc, matcher, holds, log=log)
    if len(hp) < 3:
        why = f"only {len(hp)} holds gave a wrist pose from the Femtos' scene"
        return {k: schema.check(None, th, False, u, why) for k, th, u in
                (("wrist_reproj_px", REPROJ_THRESHOLD_PX, "px"), ("wrist_mount_shift_mm", SHIFT_THRESHOLD_MM, "mm"),
                 ("wrist_mount_rot_deg", ROT_THRESHOLD_DEG, "deg"))}, {"holds": len(hp)}
    Ds = [inv(wc.X) @ h["X_obs"] for h in hp]       # correction in the camera frame: X_obs = X @ D
    D, rv, tr = robust_mean_pose(Ds)
    shift_mm = float(np.linalg.norm(D[:3, 3]) * 1000)
    rot = rot_deg(D[:3, :3])
    per_rot = np.array([rot_deg(d[:3, :3] @ D[:3, :3].T) for d in Ds])
    per_sh = np.array([np.linalg.norm(d[:3, 3] - D[:3, 3]) * 1000 for d in Ds])
    carried = float(np.median([h["carried_px"] for h in hp]))
    detail = {"holds": len(hp), "inliers_median": int(np.median([h["n"] for h in hp])),
              "pnp_px_median": float(np.median([h["pnp_px"] for h in hp])),
              "carried_px_per_hold": [round(h["carried_px"], 2) for h in hp],
              "correction_t_cam_mm": [round(v * 1000, 1) for v in D[:3, 3]],
              "correction_rotvec_cam_deg": [round(float(np.degrees(v)), 2) for v in cv2.Rodrigues(D[:3, :3])[0].ravel()],
              "spread_rot_deg_median": float(np.median(per_rot)), "spread_shift_mm_median": float(np.median(per_sh)),
              "K_used": [round(v, 3) for v in wc.K4], "seconds": round(time.time() - t0, 1)}
    checks = {
        "wrist_reproj_px": schema.check(carried, REPROJ_THRESHOLD_PX, carried <= REPROJ_THRESHOLD_PX, "px",
                                        "median over holds of the median reprojection of the PnP inliers (Femto scene "
                                        "points) at FK(q + offsets) @ T_link_cam"),
        "wrist_mount_shift_mm": schema.check(shift_mm, SHIFT_THRESHOLD_MM, shift_mm <= SHIFT_THRESHOLD_MM, "mm",
                                             "translation of the robust mean mount correction over holds (PnP)"),
        "wrist_mount_rot_deg": schema.check(rot, ROT_THRESHOLD_DEG, rot <= ROT_THRESHOLD_DEG, "deg",
                                            "rotation of the robust mean mount correction over holds (PnP)"),
    }
    log(f"[wrist-color] {len(hp)} holds, carried {carried:.2f} px, correction {shift_mm:.1f} mm / {rot:.2f} deg, "
        f"spread {np.median(per_rot):.2f} deg / {np.median(per_sh):.1f} mm, {time.time() - t0:.0f} s")
    return checks, dict(detail, _holds=hp, _matcher=matcher, _D=D)


def time_offset(wc, matcher, frames_idx, offsets=np.arange(-0.25, 0.30, 0.005), moves=None, X=None, log=print):
    """The CameraHost frame time offset: PnP poses of frames during the motion against FK at stamp + offset.
    Returns (offset, spread (IQR half-width over moves), per-move offsets, curve)."""
    X = wc.X if X is None else X
    wc.self_mask()
    R_pnp, ts = [], []
    q0 = wc.joints(wc.frames.t[frames_idx] + wc.off)
    for i, qq in zip(frames_idx, q0):
        r = locate(wc, matcher, wc.frames.read(i), inv(wc.T_link(qq) @ X))
        if r is None:
            continue
        T = r[0]
        R_pnp.append(inv(T)[:3, :3])   # R_base_cam
        ts.append(wc.frames.t[i])
    ts = np.array(ts)
    R_pnp = np.array(R_pnp)
    log(f"[wrist-offset] {len(ts)} of {len(frames_idx)} frames with a pose")

    def err(off, sel):
        q = wc.joints(ts[sel] + off)
        e = []
        for k, qq in zip(np.flatnonzero(sel), q):
            Rf = (wc.T_link(qq) @ X)[:3, :3]
            e.append(rot_deg(Rf.T @ R_pnp[k]))
        return np.array(e)

    allsel = np.ones(len(ts), bool)
    curve = np.array([np.median(err(o, allsel)) for o in offsets])
    best = float(offsets[int(np.argmin(curve))])
    per = []
    for (a, b) in (moves or []):
        sel = (ts >= a) & (ts <= b)
        if sel.sum() < 5:
            continue
        c = np.array([np.mean(err(o, sel)) for o in offsets])
        per.append(float(offsets[int(np.argmin(c))]))
    spread = float(np.subtract(*np.percentile(per, [75, 25])) / 2) if len(per) >= 3 else float("nan")
    return best, spread, per, (offsets, curve, ts)


# ---------------------------------------------------------------------------------------------------------------------
# What the CLI uses. On the 2026-12-15 sweep the render-and-match check above gave no pose at any of 23 holds (SIFT and
# dense ECC alignment both: the Femtos see the table from 0.5-1 m, so their colour rendered into the wrist's close view
# is smeared, and the lighting differs). The two methods below compare the wrist frames with each other and with the
# joints only, never with a reference built from the wrist's own frames and the mount under test.

MOTION_OFFSETS = np.arange(-0.30, 0.3001, 0.005)
HANDEYE_MIN_INLIERS = 40
HANDEYE_TRANS_MIN_M = 0.03
HANDEYE_ROT_THRESHOLD_DEG = 1.5      # as the depth check's mount rotation
HANDEYE_TRIM_DEG = 3.0


def motion_time_offset(frames, joints, holds, offsets=MOTION_OFFSETS, size=(160, 90)):
    """The wrist frames' time offset against the joints (joints at frame stamp + offset) from image motion: the mean
    absolute difference of consecutive frames (grey, 160x90) against the arm's joint speed (readings on a 5 ms grid,
    Gaussian 80 ms, differentiated). Normalized cross-correlation over each move (end of a hold -0.6 s to the start of
    the next +0.6 s); the offset is the median of the per-move best offsets, the spread their IQR/2.

    Cross-checked on the 2026-12-15 Femto colour, whose offset is known (+0.040 s from the device clock): this method
    gave +0.035 s there. Per-move onset differences are biased late (+0.085 s on the same Femto) and are not used."""
    from scipy.ndimage import gaussian_filter1d
    t, q = joints.t, joints.q[:, :5]
    g = np.arange(t[0], t[-1], 0.005)
    qg = np.stack([np.interp(g, t, q[:, j]) for j in range(q.shape[1])], 1)
    sp = np.linalg.norm(np.gradient(gaussian_filter1d(qg, 16, axis=0), 0.005, axis=0), axis=1)
    prev, m = None, []
    for i in range(len(frames)):
        im = cv2.resize(cv2.cvtColor(frames.read(i), cv2.COLOR_RGB2GRAY), size, interpolation=cv2.INTER_AREA)
        im = im.astype(np.float32)
        m.append(np.nan if prev is None else float(np.mean(np.abs(im - prev))))
        prev = im
    m = np.array(m[1:])
    tm = 0.5 * (frames.t[1:] + frames.t[:-1])

    def z(x):
        return (x - x.mean()) / (x.std() + 1e-12)

    def best(sel):
        cs = [float(np.mean(z(m[sel]) * z(np.interp(tm[sel] + o, g, sp)))) for o in offsets]
        k = int(np.argmax(cs))
        return float(offsets[k]), cs[k]

    ok = (tm > t[0] + 0.7) & (tm < t[-1] - 0.7)
    per = []
    for (a, b, _), nxt in zip(holds[:-1], holds[1:]):
        sel = ok & (tm > b - 0.6) & (tm < nxt[0] + 0.6)
        if sel.sum() < 15:
            continue
        o, c = best(sel)
        if c > 0.5 and abs(o) < offsets[-1] - 1e-9:
            per.append(o)
    whole, cw = best(ok)
    if len(per) < 3:
        return None, None, {"moves": len(per), "whole_take_offset_s": whole, "whole_take_corr": cw}
    per = np.array(per)
    off = float(np.median(per))
    spread = float((np.percentile(per, 75) - np.percentile(per, 25)) / 2)
    return off, spread, {"moves": int(len(per)), "per_move_s": [round(float(v), 3) for v in per],
                         "whole_take_offset_s": whole, "whole_take_corr": round(cw, 3)}


def _rv(R):
    return cv2.Rodrigues(np.ascontiguousarray(R))[0].ravel()


def _D6(x):
    x = np.asarray(x, float)
    D = np.eye(4)
    D[:3, :3] = cv2.Rodrigues(np.radians(x[:3]))[0]
    D[:3, 3] = x[3:] / 1000
    return D


class HandEye:
    """Relative motion between pairs of hold frames, measured from the frames (SIFT, essential matrix: rotation and the
    direction of translation, no scale) against the motion FK and the carried mount predict:
    inv(FK_j X) FK_i X. A mount rotation error R_e turns every predicted relative rotation by conjugation, so it is
    observable when the holds rotate the wrist about different axes; a mount shift moves the translation directions only
    by (R_ij - I) t_e, a few degrees for 2 cm, below what a planar scene's essential matrices resolve (2026-12-15:
    spread 30-40 mm over half-subsets). So only the rotation is checked."""

    def __init__(self, wc, holds, log=print):
        self.wc, self.log = wc, log
        wc.self_mask()
        sift = cv2.SIFT_create(SIFT_FEATURES)
        m8 = (~wc._mask).astype(np.uint8) * 255
        t = wc.frames.t + wc.off
        self.items = []
        for hi, (a, b, q) in enumerate(holds):
            sel = np.flatnonzero((t >= a + 0.2) & (t <= b - 0.1))
            if not len(sel):
                continue
            rgb = wc.frames.read(int(sel[len(sel) // 2]))
            k, d = sift.detectAndCompute(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY), m8)
            if d is None or len(k) < HANDEYE_MIN_INLIERS:
                continue
            p = np.array([kk.pt for kk in k], np.float64)
            n = cv2.undistortPoints(p.reshape(-1, 1, 2), wc.K, wc.dist).reshape(-1, 2)
            self.items.append({"hold": hi, "q": np.asarray(q, float), "n": n, "d": d})
        self.pairs = self._pairs()
        log(f"[wrist-handeye] {len(self.items)} hold frames, {len(self.pairs)} pairs with an essential matrix")

    def _pairs(self):
        bf = cv2.BFMatcher(cv2.NORM_L2)
        f = self.wc.K[0, 0]
        out = []
        for i in range(len(self.items)):
            for j in range(i + 1, len(self.items)):
                A, B = self.items[i], self.items[j]
                mm = bf.knnMatch(A["d"], B["d"], k=2)
                g = [x[0] for x in mm if len(x) == 2 and x[0].distance < 0.8 * x[1].distance]
                if len(g) < HANDEYE_MIN_INLIERS:
                    continue
                na = A["n"][[m.queryIdx for m in g]]
                nb = B["n"][[m.trainIdx for m in g]]
                try:
                    E, inl = cv2.findEssentialMat(na, nb, np.eye(3), cv2.RANSAC, 0.999, 1.0 / f)
                    if E is None or E.shape != (3, 3):
                        continue
                    nin, R, tt, _ = cv2.recoverPose(E, na, nb, np.eye(3), mask=inl.copy())
                except cv2.error:
                    continue
                if nin >= HANDEYE_MIN_INLIERS:
                    out.append({"i": i, "j": j, "R": R, "t": tt.ravel() / np.linalg.norm(tt), "n": int(nin)})
        return out

    def residuals(self, X, offsets=None, sel=None):
        """Per pair: rotation disagreement (rotation vector, deg) and translation-direction disagreement (deg, zero when
        the predicted baseline is under 3 cm)."""
        wc = self.wc
        L = [wc.robot.fk(it["q"], wc.offsets if offsets is None else offsets)[wc.link][0] for it in self.items]
        out = []
        for k, P in enumerate(self.pairs):
            if sel is not None and k not in sel:
                continue
            T = inv(L[P["j"]] @ X) @ (L[P["i"]] @ X)
            er = np.degrees(_rv(P["R"] @ T[:3, :3].T))
            tn = np.linalg.norm(T[:3, 3])
            et = np.degrees(np.cross(P["t"], T[:3, 3] / tn)) if tn > HANDEYE_TRANS_MIN_M else np.zeros(3)
            out.append(np.concatenate([er, et]))
        return np.array(out).reshape(-1, 6)

    def fit(self, X, sel):
        from scipy.optimize import least_squares
        r = least_squares(lambda x: self.residuals(X @ _D6(x), sel=sel).ravel(), np.zeros(6), loss="soft_l1",
                          f_scale=1.0, x_scale=[1, 1, 1, 10, 10, 10])
        return r.x

    def trimmed_fit(self, X, sel0):
        """Fit, drop pairs whose rotation disagreement exceeds max(3 deg, 3x the median) (essential matrices of a planar
        scene sometimes pick the wrong solution), refit; up to four rounds."""
        sel = set(sel0)
        x = np.zeros(6)
        for _ in range(4):
            if len(sel) < 6:
                break
            x = self.fit(X, sel)
            e = np.linalg.norm(self.residuals(X @ _D6(x))[:, :3], axis=1)
            keep = {int(k) for k in np.flatnonzero(e < max(HANDEYE_TRIM_DEG, 3 * np.median(e[sorted(sel)])))} & set(sel0)
            if keep == sel:
                break
            sel = keep
        return x, sel

    def check(self, X, subsets=20, seed=0):
        """(checks, detail): the mount rotation the pairs imply, its spread over random half-subsets. Inconclusive
        (pass False, detail says so) when the spread exceeds half the threshold."""
        from . import schema
        n = len(self.pairs)
        if n < 12:
            why = f"only {n} hold pairs gave an essential matrix (need 12)"
            return {"wrist_handeye_rot_deg": schema.check(None, HANDEYE_ROT_THRESHOLD_DEG, False, "deg", why)}, \
                {"pairs": n, "inconclusive": True}
        x, sel = self.trimmed_fit(X, list(range(n)))
        rot = rot_deg(_D6(x)[:3, :3])
        rng = np.random.default_rng(seed)
        rs = []
        for _ in range(subsets):
            s0 = sorted(rng.choice(n, n // 2, replace=False).tolist())
            xb, _ = self.trimmed_fit(X, s0)
            rs.append(rot_deg(_D6(xb)[:3, :3] @ _D6(x)[:3, :3].T))
        spread = float(np.median(rs))
        e0 = np.linalg.norm(self.residuals(X)[:, :3], axis=1)
        inconclusive = spread > HANDEYE_ROT_THRESHOLD_DEG / 2
        det = {"pairs": n, "kept": len(sel), "rotation_correction_deg_xyz": [round(float(v), 2) for v in x[:3]],
               "spread_deg": round(spread, 2), "carried_rel_rot_err_median_deg": round(float(np.median(e0[sorted(sel)])), 2),
               "shift_mm_unobservable": [round(float(v), 1) for v in x[3:]], "inconclusive": bool(inconclusive),
               "method": "hand-eye: wrist frame pairs' essential matrices against FK and the carried mount, trimmed "
                         "soft-L1 fit of a mount correction; spread = median rotation between the full fit and fits "
                         f"on {subsets} random half-subsets of the pairs"}
        why = (f"inconclusive: half-subset spread {spread:.2f} deg exceeds half the threshold" if inconclusive else None)
        passed = (not inconclusive) and rot <= HANDEYE_ROT_THRESHOLD_DEG
        return {"wrist_handeye_rot_deg": schema.check(rot, HANDEYE_ROT_THRESHOLD_DEG, passed, "deg", why)}, det
