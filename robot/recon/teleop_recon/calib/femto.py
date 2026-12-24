"""A Femto Bolt's pose from the arm it watches (method A): foreground of the moving arm in depth, a cold start from the
holds alone, ICP against the URDF arm, then a joint refinement with the green arm's edges in colour; and the outline
check (the spike's arm_metrics, calib2) with held-out frames.

Frames: we estimate A = T_base_depth (the depth camera in base). Colour: T_color_base = T_color_depth @ inv(A).
The fit uses only the rigid, trusted moving links (proximal, distal, wrist, the DaBai box); the URDF's gripper and fingers
are wrong (calib4) and are masked out of both the depth and the edges.
"""
import itertools
import time

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import cKDTree

from . import urdf as U
from .geom import inv, kabsch, rodrigues, project
from .recording import read_color, read_depth
from .render import MeshScene, raster, boundary

DEPTH_RANGE = (0.25, 3.0)
FG_MARGIN = 0.03            # m nearer than the background
VIS_K, VIS_W, VIS_H = [200.0, 200.0, 287.5, 287.5], 576, 576   # pinhole covering the WFOV depth (+-55 deg)
TRUSTED = ("proximal_link", "distal_link", "wrist_link", "camera_box")
GRIPPER = U.GRIPPER_LINKS
EDGE_BORDER = 25            # px dropped at the image border (spike)
EDGE_MIN_PTS, EDGE_MAX_PTS = 150, 500
EDGE_CLAMP = 20.0
GRIPPER_GUARD_PX = 4        # arm outline pixels this close to the URDF gripper are dropped
OUTLINE_THRESHOLD_PX = 3.0
ARM_DEPTH_THRESHOLD_MM = 8.0
GREEN_MIN_V = 20            # a dark arm is still the arm: 2026-12-20 the right Femto saw it at a median value of 57, and
                            # the spike's 50 cut it into pieces whose edges the fit and its check took for the outline


# ------------------------------------------------------------------------------------------------ images
def green_mask(rgb):
    """The JetRover's green arm (HSV H 40-90, S > 90, V > GREEN_MIN_V, opened 3x3) on an RGB image."""
    h = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    g = ((h[..., 0] > 40) & (h[..., 0] < 90) & (h[..., 1] > 90) & (h[..., 2] > GREEN_MIN_V)).astype(np.uint8)
    return cv2.morphologyEx(g, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0


def edge_dt(rgb):
    """Distance (px) to the green mask's edge (mask minus its 3x3 erosion); DIST_L2 mask 3 as the spike."""
    G = green_mask(rgb)
    e = G & ~cv2.erode(G.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
    return cv2.distanceTransform((~e).astype(np.uint8), cv2.DIST_L2, 3).astype(np.float32)


def sample_dt(D, uv, outside=50.0):
    """Bilinear DT at pixel coordinates uv (n, 2); outside the image = outside."""
    h, w = D.shape
    u, v = uv[:, 0], uv[:, 1]
    inside = (u >= 0) & (u <= w - 1) & (v >= 0) & (v <= h - 1)
    uc, vc = np.clip(u, 0, w - 1.001), np.clip(v, 0, h - 1.001)
    u0, v0 = np.floor(uc).astype(int), np.floor(vc).astype(int)
    a, b = uc - u0, vc - v0
    val = (D[v0, u0] * (1 - a) * (1 - b) + D[v0, u0 + 1] * a * (1 - b) + D[v0 + 1, u0] * (1 - a) * b
           + D[v0 + 1, u0 + 1] * a * b)
    return np.where(inside, val, outside)


class FitFailed(RuntimeError):
    """A fit that found nothing to work from where it started: too few matches between the arm and the depth."""


class ColorCam:
    """Undistortion of the colour stream to its pinhole K (CALIBRATION.md)."""

    def __init__(self, K4, dist, w, h):
        self.K4, self.w, self.h = [float(v) for v in K4], int(w), int(h)
        K = np.array([[K4[0], 0, K4[2]], [0, K4[1], K4[3]], [0, 0, 1.0]])
        self.mx, self.my = cv2.initUndistortRectifyMap(K, np.asarray(dist, float), None, K, (self.w, self.h), cv2.CV_32FC1)

    def load(self, path):
        return cv2.remap(read_color(path), self.mx, self.my, cv2.INTER_LINEAR)


class DepthCam:
    """Back-projection of the raw (distorted) depth: per-pixel normalized rays, a validity mask, the depth bias."""

    def __init__(self, K4, dist, w, h, bias):
        self.w, self.h = int(w), int(h)
        K = np.array([[K4[0], 0, K4[2]], [0, K4[1], K4[3]], [0, 0, 1.0]])
        dist = np.asarray(dist, float)
        uu, vv = np.meshgrid(np.arange(self.w, dtype=np.float64), np.arange(self.h, dtype=np.float64))
        uv = np.stack([uu, vv], -1).reshape(-1, 1, 2)
        crit = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 40, 1e-9)
        if hasattr(cv2, "undistortPointsIter"):   # OpenCV 4
            n = cv2.undistortPointsIter(uv, K, dist, None, None, crit)
        else:                                       # OpenCV 5
            n = cv2.undistortPoints(uv, K, dist, None, None, None, crit)
        n = n.reshape(-1, 2)
        P = np.concatenate([n, np.ones((len(n), 1))], 1)
        back = cv2.projectPoints(P.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), K, dist)[0].reshape(-1, 2)
        err = np.hypot(back[:, 0] - uv[:, 0, 0], back[:, 1] - uv[:, 0, 1])
        ang = np.degrees(np.arctan(np.hypot(n[:, 0], n[:, 1])))
        self.valid = ((err < 0.05) & (ang < 58)).reshape(self.h, self.w)
        self.rays = n.reshape(self.h, self.w, 2)
        self.s, self.a = float(bias["s"]), float(bias["a_m"])

    def metres(self, raw):
        d = raw.astype(np.float64) / 1000.0
        ok = (d > 0) & self.valid
        d = np.where(ok, self.s * d + self.a, np.nan)
        d[(d < DEPTH_RANGE[0]) | (d > DEPTH_RANGE[1])] = np.nan
        return d

    def points(self, d, mask=None):
        """Camera-frame points (n, 3) of depth image d (metres, nan = none) where mask."""
        m = np.isfinite(d) if mask is None else (mask & np.isfinite(d))
        z = d[m]
        r = self.rays[m]
        return np.stack([r[:, 0] * z, r[:, 1] * z, z], 1)


# ------------------------------------------------------------------------------------------------ per-camera data
class FemtoData:
    """Everything one Femto contributes to the fit: per-hold median depth, foreground clouds, colour frames per hold."""

    def __init__(self, rec, name, cal_cam, holds, robot, offsets, log=print, edge_step=4):
        self.name = name
        cam = rec.cameras[name]
        sd, sc = cal_cam["streams"]["depth"], cal_cam["streams"]["color"]
        self.T_color_depth = np.asarray(cal_cam["T_color_depth"], float)
        self.dcam = DepthCam(sd["K"], sd["distortion"]["coeffs"], sd["width"], sd["height"], sd["depth_bias"])
        self.ccam = ColorCam(sc["K"], sc["distortion"]["coeffs"], sc["width"], sc["height"])
        self.d_off, self.c_off = float(sd["time"]["offset_s"]), float(sc["time"]["offset_s"])
        di = cam.index("depth", sd["time"]["clock"])
        ci = cam.index("color", sc["time"]["clock"])
        self.ci = ci
        self.robot, self.offsets, self.holds, self.rec = robot, offsets, holds, rec
        t0 = time.time()
        # per hold: median depth of the frames inside the hold (a guard at both ends for the timing)
        self.hold_depth, self.hold_q, self.hold_color, self.hold_t = [], [], [], []
        for (a, b, q) in holds:
            tj = di.t + self.d_off
            sel = np.flatnonzero((tj >= a + 0.1) & (tj <= b - 0.05))
            tc = ci.t + self.c_off
            selc = np.flatnonzero((tc >= a + 0.1) & (tc <= b - 0.05))
            if len(sel) == 0 or len(selc) == 0:
                continue
            D = np.stack([self.dcam.metres(read_depth(di.paths[i])) for i in sel])
            with np.errstate(all="ignore"):
                self.hold_depth.append(np.nanmedian(D, 0) if len(D) > 1 else D[0])
            self.hold_q.append(q)
            self.hold_color.append(ci.paths[selc[len(selc) // 2]])
            self.hold_t.append(0.5 * (a + b))
        self.hold_q = np.array(self.hold_q)
        n = len(self.hold_depth)
        if n < 4:
            raise RuntimeError(f"{name}: only {n} holds with frames; a fit needs at least 4")
        # background: the 80th percentile over holds, missing = far
        Ds = np.stack(self.hold_depth)
        Dinf = np.where(np.isfinite(Ds), Ds, np.inf)
        self.bg = np.percentile(Dinf, 80, axis=0)
        self.fg = []
        for D in self.hold_depth:
            m = np.isfinite(D) & (D < self.bg - FG_MARGIN)
            m = cv2.morphologyEx(m.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0
            k, lab, stats, _ = cv2.connectedComponentsWithStats(m.astype(np.uint8), connectivity=8)
            keep = np.zeros(k, bool)
            keep[1:] = stats[1:, cv2.CC_STAT_AREA] >= 30
            self.fg.append(keep[lab])
        self.static = np.where(np.isfinite(self.bg), self.bg, np.nan)
        # colour frames for the outline check: every edge_step-th frame the joint log covers
        tc = ci.t + self.c_off
        ok = np.flatnonzero(rec.joints.covered(tc))
        self.check_frames = ok[::edge_step]
        self.fit_frames = ok[edge_step // 2::2 * edge_step]   # between the check's frames, half as many
        log(f"[{name}] {n} holds, {len(self.check_frames)} check frames, data {time.time() - t0:.1f} s")

    def fg_points(self, h, max_pts=4000, seed=0):
        P = self.dcam.points(self.hold_depth[h], self.fg[h])
        if len(P) > max_pts:
            P = P[np.random.default_rng(seed + h).choice(len(P), max_pts, replace=False)]
        return P


# ------------------------------------------------------------------------------------------------ model helpers
class ArmModel:
    """Model points and renderers shared by both Femtos."""

    def __init__(self, robot, offsets, spacing=0.005):
        self.robot, self.offsets = robot, offsets
        self.P, self.N, self.L = robot.surface_samples(TRUSTED + GRIPPER, spacing=spacing)
        self.trusted = self.L < len(TRUSTED)
        self.links = TRUSTED + GRIPPER
        self.scene_all = MeshScene(robot, U.LINKS)
        self.scene_base = MeshScene(robot, ("base_link",))
        self.scene_moving = MeshScene(robot, U.LINKS[1:])
        self.scene_vis = MeshScene(robot, TRUSTED + GRIPPER + ("turntable",))
        self.n_trusted_links = len(TRUSTED)
        self._base_cache = {}

    def fk(self, q):
        return self.robot.fk(q, self.offsets)

    def posed(self, q):
        fk = self.fk(np.atleast_2d(q))
        return U.posed(fk, self.links, self.P, self.L)  # (B, n, 3)

    def render_all(self, q, T_cam_base, K4, w, h):
        """depth, link index into U.LINKS, with base_link rendered once per camera pose."""
        key = (np.round(T_cam_base, 9).tobytes(), tuple(K4), w, h)
        if key not in self._base_cache:
            if len(self._base_cache) > 8:
                self._base_cache.clear()
            fk0 = self.fk(np.zeros(6))
            self._base_cache[key] = self.scene_base.render(fk0, 0, T_cam_base, K4, w, h)
        bd, _ = self._base_cache[key]
        fk = self.fk(np.atleast_2d(q))
        md, ml = self.scene_moving.render(fk, 0, T_cam_base, K4, w, h)
        use_m = md <= bd
        d = np.where(use_m, md, bd)
        lab = np.where(use_m, np.where(ml >= 0, ml + 1, -1), np.where(np.isfinite(bd), 0, -1))
        return d, lab


def visible_model(model, q, A, max_pts=3000):
    """Visible trusted-surface points of the arm at q from depth camera pose A (= T_base_depth), in base frame, with
    normals: rendered into the VIS pinhole, back-projected, normals from the rendered triangles."""
    T_cam_base = inv(A)
    fk = model.fk(np.atleast_2d(q))
    sc = model.scene_vis
    Vb = sc.base_vertices(fk, 0)
    Vc = Vb @ T_cam_base[:3, :3].T + T_cam_base[:3, 3]
    tri = np.arange(len(sc.F))
    d, t = raster(Vc, sc.F, tri, VIS_K, VIS_W, VIS_H)
    m = t >= 0
    m &= sc.tri_link[np.where(m, t, 0)] < model.n_trusted_links
    vv, uu = np.nonzero(m)
    if len(uu) > max_pts:
        sel = np.linspace(0, len(uu) - 1, max_pts).astype(int)
        vv, uu = vv[sel], uu[sel]
    z = d[vv, uu]
    fx, fy, cx, cy = VIS_K
    Pc = np.stack([(uu - cx) / fx * z, (vv - cy) / fy * z, z], 1)
    F = sc.F[t[vv, uu]]
    n = np.cross(Vc[F[:, 1]] - Vc[F[:, 0]], Vc[F[:, 2]] - Vc[F[:, 0]])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    n *= -np.sign(np.sum(n * Pc, 1))[:, None]  # facing the camera
    Pb = Pc @ A[:3, :3].T + A[:3, 3]
    Nb = n @ A[:3, :3].T
    return Pb, Nb


def gripper_points(model, q):
    """URDF gripper and finger samples (base frame) at q: the region masked out of the depth foreground."""
    Pb = model.posed(q)[0]
    return Pb[~model.trusted]


# ------------------------------------------------------------------------------------------------ cold start
def centroid_init(data, model, log=print, inlier_m=0.05):
    """T_base_depth from the holds alone: Kabsch on (model centroid of the moving arm, foreground centroid) pairs,
    RANSAC over triples, then refined with the centroids of the model's visible points."""
    obs, mod = [], []
    for h in range(len(data.hold_depth)):
        P = data.fg_points(h)
        if len(P) < 50:
            obs.append(None)
            mod.append(None)
            continue
        med = np.median(P, 0)
        P = P[np.linalg.norm(P - med, axis=1) < 0.35]
        obs.append(P.mean(0) if len(P) >= 50 else None)
        mod.append(model.posed(data.hold_q[h])[0].mean(0))
    ids = [i for i, o in enumerate(obs) if o is not None]
    if len(ids) < 4:
        raise RuntimeError(f"{data.name}: the arm stands out of the background in only {len(ids)} holds")
    O = np.array([obs[i] for i in ids])
    M = np.array([mod[i] for i in ids])
    best, best_n, best_err = None, -1, np.inf
    for tri in itertools.combinations(range(len(ids)), 3):
        Mt = M[list(tri)]
        if np.linalg.svd(Mt - Mt.mean(0), compute_uv=False)[1] < 0.02:
            continue  # nearly collinear
        T = kabsch(O[list(tri)], Mt)  # camera -> base
        r = np.linalg.norm(O @ T[:3, :3].T + T[:3, 3] - M, axis=1)
        n = int((r < inlier_m * 2).sum())
        err = float(np.median(r))
        if n > best_n or (n == best_n and err < best_err):
            best, best_n, best_err = T, n, err
    if best is None:
        raise RuntimeError(f"{data.name}: the hold positions are degenerate (all on a line)")
    A = best
    inl = np.arange(len(ids))
    for it in range(4):
        r = np.linalg.norm(O @ A[:3, :3].T + A[:3, 3] - M, axis=1)
        inl = np.flatnonzero(r < max(inlier_m, 2.5 * np.median(r)))
        A = kabsch(O[inl], M[inl])
        # visible-surface centroids for the model side (the camera sees one side of each link)
        M = np.array([visible_model(model, data.hold_q[i], A)[0].mean(0) for i in ids])
    r = np.linalg.norm(O @ A[:3, :3].T + A[:3, 3] - M, axis=1)
    log(f"[{data.name}] cold start: {len(ids)} holds, {len(inl)} inliers, centroid residual median {1000 * np.median(r):.1f} mm")
    return A


# ------------------------------------------------------------------------------------------------ ICP
class Correspondences:
    """Foreground points matched to the visible model, per hold, for a pose A; fixed while optimizing."""

    def __init__(self, data, model, A, holds, max_dist, guard_m=0.02, max_pts=4000):
        self.src, self.dst, self.nrm = [], [], []
        for h in holds:
            P = data.fg_points(h, max_pts)
            if len(P) == 0:
                continue
            Pb = P @ A[:3, :3].T + A[:3, 3]
            G = gripper_points(model, data.hold_q[h])
            if len(G):
                dg, _ = cKDTree(G).query(Pb, distance_upper_bound=guard_m)
                keep = ~np.isfinite(dg)
                P, Pb = P[keep], Pb[keep]
            Mb, Nb = visible_model(model, data.hold_q[h], A)
            if len(Mb) == 0 or len(P) == 0:
                continue
            dd, j = cKDTree(Mb).query(Pb, distance_upper_bound=max_dist)
            ok = np.isfinite(dd)
            self.src.append(P[ok])
            self.dst.append(Mb[j[ok]])
            self.nrm.append(Nb[j[ok]])
        self.src = np.vstack(self.src) if self.src else np.zeros((0, 3))
        self.dst = np.vstack(self.dst) if self.dst else np.zeros((0, 3))
        self.nrm = np.vstack(self.nrm) if self.nrm else np.zeros((0, 3))

    def residuals(self, A):
        Pb = self.src @ A[:3, :3].T + A[:3, 3]
        return np.sum((Pb - self.dst) * self.nrm, 1)


def update(A, xi):
    """A <- exp(xi) A in the base frame (xi = rotation vector, translation)."""
    T = np.eye(4)
    T[:3, :3] = rodrigues(xi[:3])
    T[:3, 3] = xi[3:]
    return T @ A


def icp(data, model, A, holds, schedule=(0.06, 0.04, 0.025, 0.015, 0.01, 0.008), inner=4, log=print, max_pts=4000):
    for md in schedule:
        C = Correspondences(data, model, A, holds, md, max_pts=max_pts)
        if len(C.src) < 100:
            raise FitFailed(f"{data.name}: ICP found only {len(C.src)} matches at {md * 1000:.0f} mm")
        for _ in range(inner):
            Pb = C.src @ A[:3, :3].T + A[:3, 3]
            r = np.sum((Pb - C.dst) * C.nrm, 1)
            J = np.concatenate([np.cross(Pb, C.nrm), C.nrm], 1)
            s = max(1.4826 * np.median(np.abs(r)), 1e-3)
            w = 1.0 / np.maximum(1.0, np.abs(r) / (1.5 * s))  # Huber
            H = (J * w[:, None]).T @ J + 1e-9 * np.eye(6)
            g = (J * w[:, None]).T @ r
            A = update(A, -np.linalg.solve(H, g))
    C = Correspondences(data, model, A, holds, schedule[-1])
    r = C.residuals(A)
    log(f"[{data.name}] ICP: {len(r)} matches, |point-to-plane| median {1000 * np.median(np.abs(r)):.2f} mm")
    return A


def inlier_fraction(data, model, A, holds, dist=0.005):
    """Share of the arm's depth foreground (gripper masked) within dist of the visible model at pose A: the score that
    tells the right pose from a local minimum of ICP (12-03 right Femto: 0.46 at the true pose, 0.25 at a wrong one)."""
    n = sum(len(data.fg_points(h)) for h in holds)
    C = Correspondences(data, model, A, holds, dist)
    return len(C.src) / max(n, 1)


def about(A, c, R):
    """A rotated by R about the base-frame point c."""
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = c - R @ c
    return T @ A


def cold_start(data, model, log=print, n_screen=3):
    """T_base_depth with no prior: the centroid start and rotations of it about the arm's centroid, each screened by a
    short ICP on half the holds and the inlier fraction; the best few ICP'd on every hold and the best kept."""
    t0 = time.time()
    A0 = centroid_init(data, model, log=log)
    holds = list(range(len(data.hold_depth)))
    sub = holds[::2]
    c = np.mean(np.vstack([data.fg_points(h, 300) @ A0[:3, :3].T + A0[:3, 3] for h in holds]), 0)
    starts = [A0]
    for ax in ((0, 0, 1), (1, 0, 0), (0, 1, 0)):
        for deg in ((-90, -45, 45, 90, 180) if ax == (0, 0, 1) else (-45, 45)):
            starts.append(about(A0, c, rodrigues(np.radians(deg) * np.asarray(ax, float))))
    screened = []
    for i, A in enumerate(starts):
        try:
            Ai = icp(data, model, A, sub, schedule=(0.10, 0.06, 0.03, 0.015), inner=3, log=lambda *a: None, max_pts=800)
        except RuntimeError:
            continue
        screened.append((inlier_fraction(data, model, Ai, sub, 0.01), i, Ai))
    if not screened:
        raise RuntimeError(f"{data.name}: no start converged; is the arm in view and moving between holds?")
    screened.sort(key=lambda x: -x[0])
    best = None
    for f, i, Ai in screened[:n_screen]:
        Af = icp(data, model, Ai, holds, schedule=(0.03, 0.02, 0.012, 0.008), log=lambda *a: None)
        fr = inlier_fraction(data, model, Af, holds, 0.005)
        if best is None or fr > best[0]:
            best = (fr, i, Af)
    log(f"[{data.name}] cold start: {len(starts)} starts, screened {[(i, round(f, 3)) for f, i, _ in screened[:n_screen]]}, "
        f"kept start {best[1]} (inliers at 5 mm {best[0]:.3f}), {time.time() - t0:.1f} s")
    return best[2], best[0]


# ------------------------------------------------------------------------------------------------ edges
class EdgeFrame:
    """One colour frame's arm outline: boundary points in their link frames (fixed), the real edge's DT."""

    def __init__(self, data, model, A, q, path, D=None):
        self.q = np.asarray(q, float)
        cc = data.ccam
        T_color_base = data.T_color_depth @ inv(A)
        d, lab = model.render_all(self.q, T_color_base, cc.K4, cc.w, cc.h)
        b = boundary(np.isfinite(d))
        arm_ids = [U.LINKS.index(l) for l in U.ARM_LINKS]
        b &= np.isin(lab, arm_ids)
        grip = np.isin(lab, [U.LINKS.index(l) for l in GRIPPER + ("camera_box",)])
        if grip.any():
            near = cv2.dilate(grip.astype(np.uint8), np.ones((2 * GRIPPER_GUARD_PX + 1,) * 2, np.uint8)) > 0
            b &= ~near
        B = EDGE_BORDER
        b[:B] = b[-B:] = False
        b[:, :B] = b[:, -B:] = False
        vv, uu = np.nonzero(b)
        self.ok = len(uu) >= EDGE_MIN_PTS
        if not self.ok:
            return
        if len(uu) > EDGE_MAX_PTS:
            sel = np.linspace(0, len(uu) - 1, EDGE_MAX_PTS).astype(int)
            vv, uu = vv[sel], uu[sel]
        z = d[vv, uu]
        fx, fy, cx, cy = cc.K4
        Pc = np.stack([(uu - cx) / fx * z, (vv - cy) / fy * z, z], 1)
        Tbc = inv(T_color_base)
        Pb = Pc @ Tbc[:3, :3].T + Tbc[:3, 3]
        L = lab[vv, uu]
        fk = model.fk(self.q)
        self.Pl = np.empty_like(Pb)
        self.Ls = L
        for l in np.unique(L):
            m = L == l
            Ti = inv(fk[U.LINKS[l]][0])
            self.Pl[m] = Pb[m] @ Ti[:3, :3].T + Ti[:3, 3]
        self.Pb = Pb  # the joints are fixed per frame: base-frame points suffice
        self.D = edge_dt(cc.load(path)) if D is None else D

    def dt(self, data, A):
        T = data.T_color_depth @ inv(A)
        Pc = self.Pb @ T[:3, :3].T + T[:3, 3]
        uv, z = project(data.ccam.K4, Pc)
        return sample_dt(self.D, uv)


def hold_edges(data, model, A, holds):
    return [f for f in (EdgeFrame(data, model, A, data.hold_q[h], data.hold_color[h]) for h in holds) if f.ok]


def motion_edges(data, model, A, frames):
    q = data.rec.joints(data.ci.t[frames] + data.c_off)
    return [f for f in (EdgeFrame(data, model, A, qq, data.ci.paths[i]) for i, qq in zip(frames, q)) if f.ok]


def refine(data, model, A, holds, log=print, rounds=2, sigma_px=1.5, sigma_m=0.004, frames=()):
    """Joint refinement of A: the green edges at the holds' colour frames and at `frames` (colour frame indices, joints
    interpolated at their time) (px), and the depth point-to-plane residuals (fixed correspondences); robust (soft L1).
    Re-renders the outline and re-matches between rounds."""
    for rnd in range(rounds):
        E = hold_edges(data, model, A, holds) + (motion_edges(data, model, A, list(frames)) if len(frames) else [])
        C = Correspondences(data, model, A, holds, 0.01)
        if not E:
            raise RuntimeError(f"{data.name}: no hold shows enough of the arm's outline in colour")

        def res(xi):
            Ai = update(A, xi)
            r_e = np.concatenate([np.minimum(f.dt(data, Ai), EDGE_CLAMP) for f in E]) / sigma_px
            r_d = C.residuals(Ai) / sigma_m
            # balance: the depth term carries the same total weight as the edge term
            wd = np.sqrt(len(r_e) / max(len(r_d), 1))
            return np.concatenate([r_e, wd * r_d])

        sol = least_squares(res, np.zeros(6), loss="soft_l1", f_scale=2.0, diff_step=1e-4, max_nfev=60)
        A = update(A, sol.x)
        med = np.median([np.median(np.minimum(f.dt(data, A), EDGE_CLAMP)) for f in E])
        log(f"[{data.name}] refine round {rnd + 1}: {len(E)} hold frames, outline median {med:.2f} px, "
            f"step {1000 * np.linalg.norm(sol.x[3:]):.1f} mm {np.degrees(np.linalg.norm(sol.x[:3])):.2f} deg")
    return A


# ------------------------------------------------------------------------------------------------ checks
def outline_frames(data, model, A, frames=None):
    """EdgeFrames for the outline check (every edge_step-th colour frame), rendered at pose A, keyed by frame index."""
    idx = data.check_frames if frames is None else frames
    q = data.rec.joints(data.ci.t[idx] + data.c_off)
    out = {}
    for i, qq in zip(idx, q):
        f = EdgeFrame(data, model, A, qq, data.ci.paths[i])
        if f.ok:
            out[int(i)] = f
    return out


def outline_px(data, frames, A_of_frame):
    """The spike's metric: per frame the median DT clamped at 20; median (and p90) over frames. A_of_frame(i) -> pose."""
    per = np.array([float(np.median(np.minimum(f.dt(data, A_of_frame(i)), EDGE_CLAMP))) for i, f in frames.items()])
    if len(per) == 0:
        return None, None, 0
    return float(np.median(per)), float(np.percentile(per, 90)), len(per)


def arm_depth_mm(data, model, A, holds):
    """Median distance (mm) of the arm's depth foreground (gripper masked) to the visible trusted model at pose A."""
    C = Correspondences(data, model, A, holds, 0.03)
    if len(C.src) == 0:
        return None
    Pb = C.src @ A[:3, :3].T + A[:3, 3]
    return float(1000 * np.median(np.linalg.norm(Pb - C.dst, axis=1)))


def time_folds(data):
    """Holds split by time: the first half of the recording's holds and the second (the spike's halves)."""
    t = np.asarray(data.hold_t)
    mid = 0.5 * (data.ci.t[data.check_frames[0]] + data.ci.t[data.check_frames[-1]]) + data.c_off
    a = [i for i in range(len(t)) if t[i] < mid]
    b = [i for i in range(len(t)) if t[i] >= mid]
    return a, b, mid


# ------------------------------------------------------------------------------------------------ driver
def fit_camera(data, model, A_start=None, log=print, motion=True):
    """Cold (A_start None) or warm fit on every hold (and, with motion, the colour frames between the check's own),
    then 2-fold held-out fits on each half of the recording. Returns (A, folds, info)."""
    t0 = time.time()
    holds = list(range(len(data.hold_depth)))
    info = {"start": "cold" if A_start is None else "warm"}
    if A_start is None:
        A, info["inliers_5mm"] = cold_start(data, model, log=log)
    else:
        # the full schedule: a last pose 2 cm / 2 deg off is 5 cm off at the arm, past a 3 cm first match radius
        A = icp(data, model, np.asarray(A_start, float), holds, log=log)
    fa, fb, mid = time_folds(data)
    fr = np.asarray(data.fit_frames if motion else [], int)
    A = refine(data, model, A, holds, log=log, frames=fr)
    info["fit_seconds"] = time.time() - t0
    tf = data.ci.t[fr] + data.c_off if len(fr) else np.zeros(0)
    folds = {}
    for name, train, ff in (("first", fa, fr[tf < mid]), ("second", fb, fr[tf >= mid])):
        if len(train) >= 4:
            Af = icp(data, model, A, train, schedule=(0.02, 0.012, 0.008), inner=3, log=lambda *a: None)
            folds[name] = refine(data, model, Af, train, rounds=1, log=lambda *a: None, frames=ff)
    info.update(folds_holds={"first": len(fa), "second": len(fb)}, fold_split_t=mid, seconds=time.time() - t0)
    return A, folds, info


def check_camera(data, model, A, folds=None, log=print):
    """The Femto checks at pose A. With folds (from fit_camera), each frame is scored with the fold fitted on the other
    half's holds (held out); without, with A itself (A did not come from these frames)."""
    t0 = time.time()
    frames = outline_frames(data, model, A)
    fa, fb, mid = time_folds(data)
    if folds and len(folds) == 2:
        def A_of(i):
            t = data.ci.t[i] + data.c_off
            return folds["second"] if t < mid else folds["first"]
        held = True
    else:
        def A_of(i):
            return A
        held = False
    med, p90, n = outline_px(data, frames, A_of)
    in_med, _, _ = outline_px(data, frames, lambda i: A)
    if folds and len(folds) == 2:
        ad = [arm_depth_mm(data, model, folds["second"], fa), arm_depth_mm(data, model, folds["first"], fb)]
        ad = [v for v in ad if v is not None]
        adm = float(np.median(ad)) if ad else None
    else:
        adm = arm_depth_mm(data, model, A, list(range(len(data.hold_depth))))
    log(f"[{data.name}] outline {med:.2f} px (p90 {p90:.2f}, {n} frames, {'held out' if held else 'pose as given'}; "
        f"in-sample {in_med:.2f}), arm depth {adm if adm is None else round(adm, 2)} mm, check {time.time() - t0:.1f} s")
    from . import schema
    checks = {
        "arm_outline_px": schema.check(med, OUTLINE_THRESHOLD_PX, med is not None and med <= OUTLINE_THRESHOLD_PX, "px",
                                       {"p90_px": p90, "frames": n, "held_out": held, "in_sample_px": in_med,
                                        "gripper_guard_px": GRIPPER_GUARD_PX}),
        "arm_depth_mm": schema.check(adm, ARM_DEPTH_THRESHOLD_MM, adm is not None and adm <= ARM_DEPTH_THRESHOLD_MM, "mm",
                                     {"held_out": held}),
    }
    return checks


def overlay(data, model, A, frame, path):
    """A picture to look at: the undistorted colour frame with the green-arm edge (yellow), the rendered robot outline at
    pose A (magenta: proximal and distal, the scored links; cyan: the rest, including the URDF gripper that is not
    scored), written to path (jpg)."""
    cc = data.ccam
    t = data.ci.t[frame] + data.c_off
    q = data.rec.joints(np.array([t]))[0]
    rgb = cc.load(data.ci.paths[frame])
    d, lab = model.render_all(q, data.T_color_depth @ inv(A), cc.K4, cc.w, cc.h)
    G = green_mask(rgb)
    e = G & ~cv2.erode(G.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
    b = boundary(np.isfinite(d))
    b = cv2.dilate(b.astype(np.uint8), np.ones((2, 2), np.uint8)) > 0
    arm = np.isin(lab, [U.LINKS.index(l) for l in U.ARM_LINKS])
    arm = cv2.dilate(arm.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
    out = rgb.copy()
    out[e] = (255, 230, 0)
    out[b & ~arm] = (0, 220, 255)
    out[b & arm] = (255, 0, 255)
    cv2.putText(out, f"{data.name} frame {frame} t {t:.2f}", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2)
    cv2.imwrite(path, out[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, 88])
