"""The wrist camera's mount from its own depth, without a board (docs/adr/0040 amendment 4): where the DaBai sits on the
JetRover's wrist when no hand-eye recording shows the ChArUco board (2026-12-03: three sweeps, the board in none).

    python3 robot/femto/handeye_depth.py --recording recordings/depth/<UTC>-handeye --take <take folder> \\
        [--recording ... --take ...] [--camera front] [--init 0.10,0,0.08] [--free prox] [--table-z -0.197] [--out <file>]

Each --recording is a `femto-record` folder recorded with dabai=true while `just scan-take <scenario> handeye` (or `scan`)
ran, and pairs with the --take recorded with it, in order. The scene only has to stay still: the table, the robot's
own chassis, whatever lies on the table and the floor beyond it look the same from every viewpoint once each
viewpoint's depth is placed in the base frame through the arm's joints and the camera's mount X.

What it does:
1. The holds, as handeye_calibrate.py finds them in each take's joint states, and the wrist camera's depth frames
   exposed inside them (index_depth.csv, the same timing rules as the colour). Each hold's depth is the per-pixel median
   of its frames, without a frame that disagrees with the others (one exposed while the arm still moved).
2. The table: the dominant plane in each hold's depth. Its normal and distance from every hold fix the camera's
   rotation, its height and how far ahead of the wrist it sits, and the table's tilt and height in the base frame (the
   robot need not stand square to the table): a small least-squares solve, its rotation started from the normals alone
   (Wahba). A sideways offset (the link's y) does not change the camera's height over the table, so this step keeps
   --init's y. The camera's height on the link trades against the table's height, so the solve holds the camera's x
   and z near --init (--init-sigma, 3 cm) and, with --table-z, the table top near a height known from elsewhere (5 mm).
3. The depth registered: every hold's cloud onto those of other holds in the base frame, point to plane (projective
   association, Huber weights, the gate shrinking from 30 to 8 mm). Each hold is paired with the overlapping holds
   furthest from it in joint space: two holds at one viewpoint agree whatever X is. The camera's position along its own
   optical axis stays the table solve's: looking down at a table from every viewpoint, it can slide along its axis with
   the table's height and every cloud still agrees.
4. The colour: a table holds little that is not flat, so the depth says little about the camera's twist about its
   axis and its shifts across it. Features on the table (tape, cables, anything printed or marked) say more: SIFT
   features matched between overlapping holds' colour frames (outside what rides with the camera, the gripper's jaws),
   each lifted onto its hold's table plane, must land on one base-frame point. Only that twist and those two shifts are
   fitted here; the rest of X and the joint offsets stay the depth's. --no-colour skips it.
5. Checks: the residuals before and after; each take solved alone and two halves of the viewpoints solved apart (the
   fit's own repeatability); the registration's weakest direction.

--free (default prox) also fits what besides X the data can show to be off, in steps 2 and 3: `prox` and `dist`, constant
offsets added to the proximal and distal joints' readings, and `scale`, one factor on every depth. The 2026-12-03 sweeps
need `prox`. With X alone no mount explains them: a 4 mm median residual, and the camera 15 cm below the wrist. A
shoulder reading about 7 degrees above the arm's true angle explains them to 1 mm. Not told the table's height, it puts
the table top 0.191 m below the base, 6 mm from where the Femto Bolts put it (0.197 m, the URDF's chassis fitted to
their depth), and the camera within a few cm of where it was estimated. A depth 7 percent long fits the table planes
about as well but puts the table 7 cm too high. A distal link 1 cm longer fits worse and puts it 6 cm too high. The
two Femto Bolts, fitting the URDF arm to their own depth at the same holds, find the shoulder 4 to 11 degrees below
its reading (ADR 0040 amendment 4, item 2). Freed together with `prox`, `dist` and `scale` stay near
0 and 1 (-1.0 +- 0.9 degrees and 0.999 +- 0.018, without the table prior). A joint offset found here is a finding about
the robot's calibration (core/RobotProfiles/jetrover.json zeroOffsetRadians), to be checked on the robot before the
profile changes (the zeros were measured with a level on 2026-12-20, robot/README.md); X is the mount on the link as
the corrected joints place it.

What to expect:
- **Synthetic** (tests/test_handeye_depth.py: the 2026-12-03 viewpoints, readings in 0.24-degree counts, 1 mm of depth
  noise, a shoulder reading 7 degrees high). The table solve finds the offset within 0.1 degree, the rotation within
  0.7 and the position within 1 mm (given the table's height). The registration then finds the mount within 0.4 mm
  from 1.75 degrees and 15 mm off.
- **On the 2026-12-03 sweeps** (--table-z -0.197). Each take alone lands within 1.8 degrees and 14 mm of the fit on
  all three, and two halves of the viewpoints within 1.4 degrees and 8 mm of each other. The weakest part is how far
  ahead of the wrist the camera sits: the table solve and the colour step disagree on it by 2.5 cm. The camera's
  height on the link follows --table-z (16 mm higher with -0.179); its angles and the offset do not.
- **With nothing but the table in view**, the depth cannot fix the twist about the axis or the sideways offset, and the
  colour step needs marks on the table.

A calibration through the joints' readings, as the board's is.

Writes <first recording>/handeye-depth.json (or --out): X for the depth camera and for the colour camera (through the
factory depth-to-colour extrinsics) in the wrist link, as handeye_calibrate.py writes it, the mount in the scan
planner's terms (position, how far below the link the camera looks, which way the image's top points), the joint
offsets and depth scale found, the table in the base frame, and the checks. Needs numpy and OpenCV (the GPU machine's
~/isaacsim/lerobot-venv). No training, no learned model: classical geometry only.
"""
import argparse
import csv
import json
import math
import os
import sys
import warnings

import numpy as np

import handeye_calibrate as hc

# The DaBai on the wrist, as the run sheet estimated it on 2026-12-02 (`--camera-mount 0.10,0,0.08,60`): metres in the
# wrist link (x along it, z up at rest).
INIT_POSITION = (0.10, 0.0, 0.08)
# What --free may name: offsets on the proximal and distal readings, and one depth scale.
EXTRAS = ("prox", "dist", "scale")


def wrist_pose(joints, offsets=(0.0, 0.0)):
    """T_base_link of the wrist link for joint readings (yaw, proximal, distal, wrist, roll; rad), with offsets added to
    the proximal and distal readings."""
    j = np.array(list(joints) + [0.0] * (5 - len(joints)), float)[:5]
    j[1] += offsets[0]
    j[2] += offsets[1]
    return hc.wrist_pose(j, "wrist")


# --- each hold's depth ----------------------------------------------------------------------------------------------

def depth_frames(recording, camera, holds, latency):
    """For each hold, the depth frames exposed inside it: {hold index: [path]}."""
    rows = list(csv.DictReader(open(os.path.join(recording, camera, "index_depth.csv"), encoding="utf-8")))
    per = {}
    for k, f in hc.frames_in_holds(hc.frame_windows(rows, latency), holds):
        per.setdefault(k, []).append(os.path.join(recording, camera, f))
    return per


def depth_unit_m(recording, camera):
    """femto_record's depth unit in metres: mm times summary.json's depth_value_scale_mm (1.0 when absent)."""
    try:
        s = json.load(open(os.path.join(recording, "summary.json"), encoding="utf-8"))
        return float(s["cameras"][camera].get("depth_value_scale_mm") or 1.0) / 1000.0
    except (OSError, KeyError, ValueError):
        return 0.001


def median_depth(frames, agree_m=0.003, min_valid=0.1):
    """The per-pixel median (metres, 0 where unknown) of one hold's depth frames (2-D arrays in metres), after dropping
    frames with almost no depth and, with three or more, any frame whose depth differs from the others' median by more
    than agree_m (exposed while the arm still moved): (depth, frames used), or (None, 0) when none is left."""
    stack = [f for f in frames if np.count_nonzero(f > 0) >= min_valid * f.size]
    if not stack:
        return None, 0

    def med(s):
        a = np.stack(s).astype(np.float32)
        a[a <= 0] = np.nan
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", RuntimeWarning)
            m = np.nanmedian(a, axis=0)
        count = np.sum(~np.isnan(a), axis=0)
        m[(count < (len(s) + 1) // 2) | np.isnan(m)] = 0
        return m

    m = med(stack)
    if len(stack) >= 3:
        keep = []
        for f in stack:
            both = (f > 0) & (m > 0)
            if np.count_nonzero(both) and float(np.median(np.abs(f[both] - m[both]))) <= agree_m:
                keep.append(f)
        if keep and len(keep) < len(stack):
            stack = keep
            m = med(stack)
    return m, len(stack)


def scaled_intrinsics(K, step):
    """K for an image subsampled as image[::step, ::step]."""
    return np.array([[K[0, 0] / step, 0, K[0, 2] / step], [0, K[1, 1] / step, K[1, 2] / step], [0, 0, 1.0]])


def vertex_map(depth, K):
    """Camera-frame points (H, W, 3) of a depth image (metres) through pinhole K."""
    h, w = depth.shape
    u, v = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
    z = depth.astype(np.float32)
    return np.dstack([(u - K[0, 2]) / K[0, 0] * z, (v - K[1, 2]) / K[1, 1] * z, z])


def normal_map(depth, K, r=3, smooth=5, max_jump=0.04):
    """Unit normals (H, W, 3) pointing at the camera and their validity (H, W): central differences r pixels apart on the
    depth averaged over smooth x smooth valid pixels, invalid where a neighbour is unknown or the depth jumps by more
    than max_jump of itself between them."""
    import cv2

    valid = depth > 0
    d = depth.astype(np.float32)
    if smooth > 1:
        num = cv2.boxFilter(d * valid, -1, (smooth, smooth), normalize=False)
        den = cv2.boxFilter(valid.astype(np.float32), -1, (smooth, smooth), normalize=False)
        d = np.where(valid, num / np.maximum(den, 1), 0).astype(np.float32)
    V = vertex_map(d, K)
    h, w = d.shape
    N = np.zeros((h, w, 3), np.float32)
    ok = np.zeros((h, w), bool)
    c = d[r:h - r, r:w - r]
    xl, xr = V[r:h - r, 0:w - 2 * r], V[r:h - r, 2 * r:w]
    yu, yd = V[0:h - 2 * r, r:w - r], V[2 * r:h, r:w - r]
    n = np.cross(yd - yu, xr - xl)
    good = (c > 0) & (xl[..., 2] > 0) & (xr[..., 2] > 0) & (yu[..., 2] > 0) & (yd[..., 2] > 0)
    for nb in (xl, xr, yu, yd):
        good &= np.abs(nb[..., 2] - c) < max_jump * c
    norm = np.linalg.norm(n, axis=2)
    good &= norm > 0
    n = n / np.maximum(norm, 1e-12)[..., None]
    flip = np.sum(n * V[r:h - r, r:w - r], axis=2) > 0
    n[flip] *= -1
    N[r:h - r, r:w - r] = n
    ok[r:h - r, r:w - r] = good
    return N, ok


# --- the table ------------------------------------------------------------------------------------------------------

def fit_plane(points, rng, threshold=0.004, iterations=300, max_points=20000):
    """The dominant plane of camera-frame points (n, 3): (unit normal pointing at the camera, distance d > 0 with
    n.p + d = 0 on it, inlier fraction). RANSAC, then least squares on its inliers, twice."""
    pts = points if len(points) <= max_points else points[rng.choice(len(points), max_points, replace=False)]
    best, best_count = None, -1
    for _ in range(iterations):
        s = pts[rng.choice(len(pts), 3, replace=False)]
        n = np.cross(s[1] - s[0], s[2] - s[0])
        norm = float(np.linalg.norm(n))
        if norm < 1e-12:
            continue
        n = n / norm
        count = int(np.count_nonzero(np.abs((pts - s[0]) @ n) < threshold))
        if count > best_count:
            best, best_count = (n, s[0]), count
    n, p0 = best
    for _ in range(2):
        inl = np.abs((pts - p0) @ n) < threshold
        c = pts[inl].mean(axis=0)
        n = np.linalg.svd(pts[inl] - c, full_matrices=False)[2][2]
        p0 = c
    d = -float(n @ p0)
    if d < 0:
        n, d = -n, -d
    return n, d, float(np.mean(np.abs(pts @ n + d) < threshold))


def wahba(cam_vectors, link_vectors):
    """The rotation R (camera to link) that best maps each camera-frame unit vector onto its link-frame one."""
    U, _, Vt = np.linalg.svd(np.asarray(link_vectors).T @ np.asarray(cam_vectors))
    return U @ np.diag([1.0, 1.0, np.linalg.det(U @ Vt)]) @ Vt


def levenberg_marquardt(fun, p, iterations=200, h=1e-6):
    """Minimise |fun(p)|^2 with a numeric Jacobian: (p, residuals, Jacobian at p)."""
    r = fun(p)
    cost, lam = float(r @ r), 1e-3

    def jac(p, r):
        J = np.empty((r.size, p.size))
        for k in range(p.size):
            q = p.copy()
            q[k] += h
            J[:, k] = (fun(q) - r) / h
        return J

    for _ in range(iterations):
        J = jac(p, r)
        A, g = J.T @ J, J.T @ r
        improved = False
        for _ in range(12):
            step = -np.linalg.solve(A + lam * np.diag(np.diag(A) + 1e-12), g)
            rq = fun(p + step)
            cq = float(rq @ rq)
            if cq < cost:
                p, r, cost, lam, improved = p + step, rq, cq, max(lam / 3, 1e-9), True
                break
            lam *= 4
        if not improved or np.linalg.norm(step) < 1e-12:
            break
    return p, r, jac(p, r)


def solve_table(observations, X_init, free=("prox",), position_sigma=0.03, table_z=None, table_sigma=0.005,
                sigma_n=0.005, sigma_d=0.002):
    """X (camera in link), the extras named in free and the table from each hold's table plane: observations
    [(joints, n_cam, d_cam)]. The camera's y stays X_init's; with position_sigma its x and z are held near X_init's,
    with table_z the table top (at the base's origin) near table_z. Returns a dict: X, offsets (prox, dist) rad, scale,
    the table's normal and z, the per-hold residuals (normal degrees, distance mm), standard errors, the priors' pulls."""
    names = ["rx", "ry", "rz", "x", "z", "tilt_a", "tilt_b", "h"] + [e for e in EXTRAS if e in free]
    x0, y0, z0 = (float(v) for v in X_init[:3, 3])
    h0 = float(np.median([(wrist_pose(j) @ X_init)[2, 3] - d for j, _, d in observations]))

    def unpack(p):
        v = dict(zip(names, p))
        X = hc.transform(hc.from_rotvec(p[0:3]), (v["x"], y0, v["z"]))
        nb = np.array([v["tilt_a"], v["tilt_b"], 1.0])
        return X, nb / np.linalg.norm(nb), v["h"], v.get("scale", 1.0), (v.get("prox", 0.0), v.get("dist", 0.0))

    def fun(p):
        X, nb, h, k, off = unpack(p)
        out = []
        for j, nc, dc in observations:
            C = wrist_pose(j, off) @ X
            out.extend((C[:3, :3].T @ nb - nc) / sigma_n)
            out.append((nb @ C[:3, 3] - h - k * dc) / sigma_d)
        if position_sigma:
            out += [(p[3] - x0) / position_sigma, (p[4] - z0) / position_sigma]
        if table_z is not None:
            out.append((h / nb[2] - table_z) / table_sigma)
        return np.array(out)

    p0 = np.array([*hc.rotvec(X_init[:3, :3]), x0, z0, 0.0, 0.0, h0] + [1.0 if e == "scale" else 0.0 for e in names[8:]])
    p, r, J = levenberg_marquardt(fun, p0)
    X, nb, h, k, off = unpack(p)
    n_obs = 4 * len(observations)
    dof = max(r.size - p.size, 1)
    cov = np.linalg.pinv(J.T @ J) * max(float(r @ r) / dof, 1.0)
    se = dict(zip(names, np.sqrt(np.maximum(np.diag(cov), 0))))
    rr = r[:n_obs].reshape(-1, 4)
    return {"X": X, "offsets": off, "scale": float(k), "normal": nb, "table_z": float(h / nb[2]),
            "residual_normal_deg": np.degrees(np.linalg.norm(rr[:, :3] * sigma_n, axis=1)), "residual_distance_mm": 1000 * sigma_d * rr[:, 3],
            "se": se, "pulls": [round(float(v), 3) for v in r[n_obs:]], "chi2": float(r @ r)}


# --- registration ---------------------------------------------------------------------------------------------------

class HoldCloud:
    """One hold: its joint readings, its depth as target maps (vertex, normal, validity) at 1/step resolution, and a
    sample of its points with normals as the source."""

    def __init__(self, joints, depth, K, step=2, sample=4, r=3, smooth=5, key=None):
        self.joints, self.key = np.array(joints, float), key
        self.K = scaled_intrinsics(K, step)
        d = depth[::step, ::step]
        self.V = vertex_map(d, self.K)
        self.N, self.ok = normal_map(d, self.K, r=r, smooth=smooth)
        self.shape = d.shape
        ys, xs = np.nonzero(self.ok[::sample, ::sample])
        ys, xs = ys * sample, xs * sample
        self.P = self.V[ys, xs].astype(np.float64)
        self.NP = self.N[ys, xs].astype(np.float64)


def associate(src, dst, A, scale, gate, cos_normal=math.cos(math.radians(30))):
    """src's points (times scale) moved by A (src camera to dst camera) and matched to dst's surface at the pixel they
    land on, within gate and with normals within 30 degrees: (moved points y, matched points q, matched normals n,
    the scaled source points p, their indices)."""
    R, t = A[:3, :3], A[:3, 3]
    p = src.P * scale
    y = p @ R.T + t
    z = y[:, 2]
    front = z > 0.05
    zs = np.where(front, z, 1.0)
    u = np.rint(dst.K[0, 0] * y[:, 0] / zs + dst.K[0, 2]).astype(np.int64)
    v = np.rint(dst.K[1, 1] * y[:, 1] / zs + dst.K[1, 2]).astype(np.int64)
    h, w = dst.shape
    idx = np.nonzero(front & (u >= 0) & (u < w) & (v >= 0) & (v < h))[0]
    uu, vv = u[idx], v[idx]
    okq = dst.ok[vv, uu]
    idx, uu, vv = idx[okq], uu[okq], vv[okq]
    q = dst.V[vv, uu].astype(np.float64) * scale
    n = dst.N[vv, uu].astype(np.float64)
    yy = y[idx]
    keep = (np.linalg.norm(yy - q, axis=1) < gate) & (np.sum((src.NP[idx] @ R.T) * n, axis=1) > cos_normal)
    return yy[keep], q[keep], n[keep], p[idx[keep]], idx[keep]


def choose_pairs(holds, X, offsets=(0.0, 0.0), partners=12, min_overlap=0.25, min_motion_deg=2.0, min_motion_m=0.01):
    """For each hold, up to `partners` others whose surface its points land on (min_overlap of them within 2 cm) and
    that moved the camera most (the rotation in degrees plus the translation in cm between the two wrist poses):
    [(i, j)] ordered pairs."""
    W = [wrist_pose(h.joints, offsets) for h in holds]
    pairs = []
    for i, a in enumerate(holds):
        cands = []
        for j, b in enumerate(holds):
            if i == j:
                continue
            D = hc.inv(W[j]) @ W[i]
            rot = math.degrees(np.linalg.norm(hc.rotvec(D[:3, :3])))
            tr = float(np.linalg.norm(D[:3, 3]))
            if rot < min_motion_deg and tr < min_motion_m:
                continue
            A = hc.inv(W[j] @ X) @ (W[i] @ X)
            if len(associate(a, b, A, 1.0, 0.02)[4]) >= min_overlap * max(len(a.P), 1):
                cands.append((rot + 100 * tr, j))
        cands.sort(reverse=True)
        pairs += [(i, j) for _, j in cands[:partners]]
    return pairs


def exp_se3(xi):
    return hc.transform(hc.from_rotvec(xi[0:3]), xi[3:6])


def register(holds, pairs, X, offsets=(0.0, 0.0), scale=1.0, free=(), gates=(0.03, 0.015, 0.008), iterations=20,
             huber=1.345, h=1e-6, hold_axis=True):
    """Point-to-plane registration of the holds' clouds in the base frame over X (X <- X exp(xi), xi in the camera's
    frame) and the extras named in free. With hold_axis the camera's position along its own optical axis stays where
    it started: a camera looking down at a table from every viewpoint can slide along its axis with the table's height
    and the clouds still agree (the table solve's priors place it instead). Returns (X, offsets, scale, info): info has
    the final residuals' median absolute value (mm), their count and the information matrix (unit weights; X's six
    first, then the extras)."""
    extras = [e for e in EXTRAS if e in free]
    dim = 6 + len(extras)
    off, k = list(offsets), float(scale)
    sigma = gates[0] / 3
    info = {}
    for gate in gates:
        for _ in range(iterations):
            C = [wrist_pose(hd.joints, off) @ X for hd in holds]
            Ci = [hc.inv(c) for c in C]
            moved = {}
            for e in extras:
                if e != "scale":
                    o2 = list(off)
                    o2[0 if e == "prox" else 1] += h
                    Cp = [wrist_pose(hd.joints, o2) @ X for hd in holds]
                    moved[e] = (Cp, [hc.inv(c) for c in Cp])
            H, g, Hu, rs = np.zeros((dim, dim)), np.zeros(dim), np.zeros((dim, dim)), []
            for i, j in pairs:
                A = Ci[j] @ C[i]
                y, q, n, p, _ = associate(holds[i], holds[j], A, k, gate)
                if len(y) == 0:
                    continue
                R = A[:3, :3]
                r = np.sum(n * (y - q), axis=1)
                Rtn = n @ R
                J = np.empty((len(r), dim))
                J[:, 0:3] = np.cross(n, y) - np.cross(Rtn, p)
                J[:, 3:6] = Rtn - n
                for c, e in enumerate(extras):
                    if e == "scale":
                        J[:, 6 + c] = np.sum(n * (p @ R.T - q), axis=1) / k
                    else:
                        Cp, Cpi = moved[e]
                        Ap = Cpi[j] @ Cp[i]
                        J[:, 6 + c] = (np.sum(n * (p @ Ap[:3, :3].T + Ap[:3, 3] - q), axis=1) - r) / h
                a = np.abs(r)
                wgt = np.where(a <= huber * sigma, 1.0, huber * sigma / np.maximum(a, 1e-12))
                Jw = J * wgt[:, None]
                H += Jw.T @ J
                g += Jw.T @ r
                Hu += J.T @ J
                rs.append(r)
            if not rs:
                raise SystemExit("error: no hold's cloud overlaps another's; the mount's initial guess is too far off")
            r_all = np.concatenate(rs)
            sigma = max(1.4826 * float(np.median(np.abs(r_all))), 1e-4)
            use = [c for c in range(dim) if not (hold_axis and c == 5)]
            step = np.zeros(dim)
            Hs = H[np.ix_(use, use)]
            step[use] = -np.linalg.solve(Hs + 1e-6 * np.diag(np.diag(Hs) + 1e-12), g[use])
            X = X @ exp_se3(step[0:6])
            for c, e in enumerate(extras):
                if e == "scale":
                    k += step[6 + c]
                else:
                    off[0 if e == "prox" else 1] += step[6 + c]
            info = {"median_abs_mm": 1000 * float(np.median(np.abs(r_all))), "count": int(r_all.size), "information": Hu,
                    "extras": extras}
            if np.linalg.norm(step[0:3]) < 1e-6 and np.linalg.norm(step[3:6]) < 1e-7 and np.all(np.abs(step[6:]) < 1e-6):
                break
    return X, tuple(off), k, info


def residual_summary(holds, pairs, X, offsets=(0.0, 0.0), scale=1.0, gate=0.008):
    """The point-to-plane residuals over the pairs: (median |r| mm of those within 5 cm, rms of those within gate mm,
    share of the sampled points within gate)."""
    W = [wrist_pose(h.joints, offsets) for h in holds]
    rs, tried = [], 0
    for i, j in pairs:
        A = hc.inv(W[j] @ X) @ (W[i] @ X)
        y, q, n, _, _ = associate(holds[i], holds[j], A, scale, 0.05)
        tried += len(holds[i].P)
        rs.append(np.sum(n * (y - q), axis=1))
    r = np.abs(np.concatenate(rs)) if rs else np.zeros(0)
    inl = r[r < gate]
    return (1000 * float(np.median(r)) if r.size else float("nan"), 1000 * float(np.sqrt(np.mean(inl ** 2))) if inl.size else float("nan"),
            float(inl.size) / max(tried, 1))


def information_spectrum(info):
    """X's information with the extras estimated too (the information matrix's Schur complement), in units of 1 degree
    and 1 cm (xi's order: rotation, then translation, both in the camera's frame): (eigenvalues over the strongest's,
    ascending, and the matching directions as columns)."""
    H = info["information"]
    Hxx = H[:6, :6]
    if H.shape[0] > 6:
        Hxe, Hee = H[:6, 6:], H[6:, 6:]
        Hxx = Hxx - Hxe @ np.linalg.pinv(Hee) @ Hxe.T
    S = np.diag([math.radians(1)] * 3 + [0.01] * 3)
    w, v = np.linalg.eigh(S @ Hxx @ S)
    return w / w[-1], v


def weakest_direction(info):
    """X's weakest direction: (its eigenvalue over the strongest's, the direction as rotation (3) and translation (3))."""
    w, v = information_spectrum(info)
    return float(w[0]), v[:, 0]


# --- the mount in the planner's terms -------------------------------------------------------------------------------

def mount_terms(X):
    """The camera's position in the link (m), how far its optical axis looks below the link's x (degrees, in the link's
    x-z plane), how far it turns toward the link's +y (degrees), and the angle of the image's top about the axis
    (degrees: 0 when the top points toward the link's +x side, 180 when it points back toward the wrist)."""
    z = X[:3, 2]
    pitch_down = math.degrees(math.atan2(-z[2], z[0]))
    side = math.degrees(math.asin(max(-1.0, min(1.0, z[1]))))
    up = -X[:3, 1]
    ref = np.array([1.0, 0.0, 0.0]) - z * z[0]
    ref /= np.linalg.norm(ref)
    roll = math.degrees(math.atan2(float(np.cross(ref, up) @ z), float(ref @ up)))
    return {"position_m": [round(float(v), 4) for v in X[:3, 3]], "looks_below_link_deg": round(pitch_down, 2),
            "turned_toward_link_y_deg": round(side, 2), "image_top_from_link_x_deg": round(roll, 1)}


def mount_from_terms(position, below_deg, turned_deg=0.0, image_top_deg=180.0):
    """X (an OpenCV camera in the wrist link) from mount_terms' quantities: the inverse of mount_terms."""
    b, t, a = math.radians(below_deg), math.radians(turned_deg), math.radians(image_top_deg)
    z = np.array([math.cos(t) * math.cos(b), math.sin(t), -math.cos(t) * math.sin(b)])
    ref = np.array([1.0, 0.0, 0.0]) - z * z[0]
    ref /= np.linalg.norm(ref)
    up = math.cos(a) * ref + math.sin(a) * np.cross(z, ref)
    y = -up
    return hc.transform(np.column_stack([np.cross(y, z), y, z]), position)


def color_from_depth(calibration):
    """T_color_depth (metres) from femto_record's calibration.json (extrinsics.depth_to_color: rotation row-major,
    translation in mm, p_color = R p_depth + t)."""
    c = json.load(open(calibration, encoding="utf-8"))
    e = c["extrinsics"]["depth_to_color"]
    return hc.transform(np.array(e["rot"], float).reshape(3, 3), np.array(e["trans_mm"], float) / 1000.0)


# --- the fit --------------------------------------------------------------------------------------------------------

# --- the colour: the twist about the axis and the shifts across it --------------------------------------------------

def colour_frames(recording, camera, holds, latency):
    """For each hold, the colour frame exposed in the middle of it: {hold index: path} ({} without colour)."""
    if not os.path.exists(os.path.join(recording, camera, "index_color.csv")):
        return {}
    per = {}
    for k, f in hc.frames_in_holds(hc.frame_windows(hc.read_frames(recording, camera), latency), holds):
        per.setdefault(k, []).append(f)
    return {k: os.path.join(recording, camera, v[len(v) // 2]) for k, v in per.items()}


def feature_mask(images, std_limit=12.0, grow=25):
    """255 where features may be taken: not where the picture is the same in every hold (what rides with the camera,
    the gripper's jaws), nor next to it."""
    import cv2

    h, w = images[0].shape
    small = np.stack([cv2.resize(im, (w // 4, h // 4)).astype(np.float32) for im in images])
    static = cv2.resize((small.std(axis=0) < std_limit).astype(np.uint8), (w, h), interpolation=cv2.INTER_NEAREST)
    return ((1 - cv2.dilate(static, np.ones((grow, grow), np.uint8))) * 255).astype(np.uint8)


def colour_features(entries, K, dist, features=4000):
    """Each entry's SIFT features outside the feature mask, set as entry["features"] = (pixels, undistorted normalised
    points, descriptors); entries without a colour frame get None."""
    import cv2

    have = [e for e in entries if e.get("colour")]
    if len(have) < 2:
        return
    images = [cv2.imread(e["colour"], cv2.IMREAD_GRAYSCALE) for e in have]
    mask = feature_mask(images)
    sift = cv2.SIFT_create(nfeatures=features)
    for e, im in zip(have, images):
        kp, de = sift.detectAndCompute(im, mask)
        px = np.array([k.pt for k in kp], np.float64).reshape(-1, 2)
        nrm = cv2.undistortPoints(px.reshape(-1, 1, 2), K, dist).reshape(-1, 2) if len(px) else np.zeros((0, 2))
        e["features"] = (px, nrm, de)


def colour_matches(entries, pairs, ratio=0.75, min_matches=15, seed=0):
    """Features matched between the given hold pairs (FLANN, Lowe's ratio, then a fundamental matrix by RANSAC at
    1.5 px): {(i, j): (n, 2) feature index pairs}."""
    import cv2

    cv2.setRNGSeed(seed)
    flann = cv2.FlannBasedMatcher(dict(algorithm=1, trees=5), dict(checks=64))
    out = {}
    for i, j in pairs:
        fi, fj = entries[i].get("features"), entries[j].get("features")
        if fi is None or fj is None or fi[2] is None or fj[2] is None or len(fi[2]) < min_matches or len(fj[2]) < min_matches:
            continue
        good = [(m.queryIdx, m.trainIdx) for m, s in (x for x in flann.knnMatch(fi[2], fj[2], k=2) if len(x) == 2) if m.distance < ratio * s.distance]
        if len(good) < min_matches:
            continue
        g = np.array(good)
        F, inl = cv2.findFundamentalMat(fi[0][g[:, 0]], fj[0][g[:, 1]], cv2.FM_RANSAC, 1.5, 0.999)
        if F is None or inl is None:
            continue
        g = g[inl.ravel() == 1]
        if len(g) >= min_matches:
            out[(i, j)] = g
    return out


def lift_to_plane(norm_points, n, d):
    """Camera-frame points where the rays through undistorted normalised image points meet the plane n.p + d = 0."""
    ray = np.c_[norm_points, np.ones(len(norm_points))]
    return ray * (-d / (ray @ n))[:, None]


def overlapping_pairs(holds, X, offsets, min_overlap=0.2):
    """Unordered hold pairs (i < j) where either one's points land on the other's surface (min_overlap within 2 cm)."""
    W = [wrist_pose(h.joints, offsets) for h in holds]
    out = []
    for i in range(len(holds)):
        for j in range(i + 1, len(holds)):
            for a, b in ((i, j), (j, i)):
                A = hc.inv(W[b] @ X) @ (W[a] @ X)
                if len(associate(holds[a], holds[b], A, 1.0, 0.02)[4]) >= min_overlap * max(len(holds[a].P), 1):
                    out.append((i, j))
                    break
    return out


def solve_across_axis(joints, idx_i, idx_j, P_i, P_j, X, offsets, T_dc, gates=(0.03, 0.015, 0.008), huber=0.004):
    """X's twist about the optical axis and its shifts across it (xi's rotation z and translations x, y in the depth
    camera's frame; the rest of X and the joint offsets held) from table points matched between holds, which must land
    on one base-frame point: P_i and P_j are the matched points in each hold's colour camera, T_dc the colour camera in
    the depth camera's frame. Returns (X, the kept matches' distances (m), the kept mask over all matches)."""
    W = np.stack([wrist_pose(j, offsets) for j in joints])

    def gap(p):
        C = W @ (X @ exp_se3(np.array([0.0, 0.0, p[0], p[1], p[2], 0.0])) @ T_dc)
        Bi = np.einsum("nij,nj->ni", C[idx_i, :3, :3], P_i) + C[idx_i, :3, 3]
        Bj = np.einsum("nij,nj->ni", C[idx_j, :3, :3], P_j) + C[idx_j, :3, 3]
        return Bi - Bj

    p = np.zeros(3)
    for gate in gates:
        for _ in range(3):
            d = np.linalg.norm(gap(p), axis=1)
            keep = d < gate
            if np.count_nonzero(keep) < 10:
                break
            w = np.sqrt(np.where(d[keep] <= huber, 1.0, huber / np.maximum(d[keep], 1e-12)))
            p, _, _ = levenberg_marquardt(lambda q: (gap(q)[keep] * w[:, None]).ravel(), p, iterations=50)
    d = np.linalg.norm(gap(p), axis=1)
    keep = d < gates[-1]
    return X @ exp_se3(np.array([0.0, 0.0, p[0], p[1], p[2], 0.0])), d[keep], keep


def colour_stage(entries, holds, observations, X, offsets, T_cd):
    """The colour step over entries with features: X refined across its axis, and what it did (a dict), or (X, None)
    when there is too little to match."""
    if sum(1 for e in entries if e.get("features") is not None) < 4:
        return X, None
    pairs = overlapping_pairs(holds, X, offsets)
    matches = colour_matches(entries, pairs)
    planes = []
    for _, nd, dd in observations:
        nc = T_cd[:3, :3] @ nd
        planes.append((nc, dd - float(nc @ T_cd[:3, 3])))
    idx_i, idx_j, P_i, P_j = [], [], [], []
    for (i, j), g in matches.items():
        idx_i.append(np.full(len(g), i))
        idx_j.append(np.full(len(g), j))
        P_i.append(lift_to_plane(entries[i]["features"][1][g[:, 0]], *planes[i]))
        P_j.append(lift_to_plane(entries[j]["features"][1][g[:, 1]], *planes[j]))
    if not idx_i or sum(len(a) for a in idx_i) < 30:
        return X, None
    idx_i, idx_j, P_i, P_j = np.concatenate(idx_i), np.concatenate(idx_j), np.vstack(P_i), np.vstack(P_j)
    joints = [e["joints"] for e in entries]
    Xn, d, keep = solve_across_axis(joints, idx_i, idx_j, P_i, P_j, X, offsets, hc.inv(T_cd))
    rot, tr = hc.pose_error(X, Xn)
    return Xn, {"pairs_matched": len(matches), "matches": int(len(idx_i)), "kept": int(np.count_nonzero(keep)),
                "median_mm": 1000 * float(np.median(d)) if d.size else float("nan"), "moved_deg": rot, "moved_mm": tr}


# --- the fit --------------------------------------------------------------------------------------------------------

def load_holds(recordings, takes, camera, latency, min_hold, hold_tol, log=print):
    """Every hold with depth over the recording/take pairs: [{take, hold, joints, depth (m), frames, colour}] (colour:
    the path of the colour frame exposed in the middle of the hold, or None)."""
    import cv2

    out = []
    for t, (rec, take) in enumerate(zip(recordings, takes)):
        states = hc.read_joint_states(take)
        holds = hc.find_holds(states, min_hold, hold_tol)
        per = depth_frames(rec, camera, holds, latency)
        colour = colour_frames(rec, camera, holds, latency)
        unit = depth_unit_m(rec, camera)
        used = 0
        for k, (_, _, joints) in enumerate(holds):
            paths = per.get(k, [])
            if not paths:
                continue
            depth, n = median_depth([cv2.imread(p, cv2.IMREAD_UNCHANGED).astype(np.float32) * unit for p in paths])
            if depth is None:
                continue
            out.append({"take": t, "hold": k, "joints": np.array(joints, float), "depth": depth, "frames": n, "colour": colour.get(k)})
            used += 1
        log(f"take {t} ({take}): {len(states)} joint-state frames, {len(holds)} holds, {used} with depth ({rec})")
    return out


def table_observations(entries, K, seed=0, step=4):
    """Each hold's table plane: [(joints, n_cam, d_cam)] and the planes' inlier shares."""
    rng = np.random.default_rng(seed)
    Ks = scaled_intrinsics(K, step)
    obs, fracs = [], []
    for e in entries:
        d = e["depth"][::step, ::step]
        nc, dc, frac = fit_plane(vertex_map(d, Ks)[d > 0].astype(np.float64), rng)
        obs.append((e["joints"], nc, dc))
        fracs.append(frac)
    return obs, fracs


def initial_mount(observations, position):
    """X from the table's normals alone (Wahba against the base's up, as if the table were square to the yaw axis and
    the joints read true; the table solve frees both) at the given position."""
    up = np.array([0.0, 0.0, 1.0])
    R = wahba([nc for _, nc, _ in observations], [wrist_pose(j)[:3, :3].T @ up for j, _, _ in observations])
    return hc.transform(R, position)


def fit(entries, K, init_position=INIT_POSITION, free=("prox",), position_sigma=0.03, table_z=None, partners=12,
        step=2, sample=4, seed=0, T_cd=None):
    """The whole fit over entries (load_holds'; with entry["features"] from colour_features and T_cd, the colour
    camera's depth-to-colour transform, the colour step runs too): a dict of the results."""
    observations, fracs = table_observations(entries, K, seed)
    table = solve_table(observations, initial_mount(observations, init_position), free, position_sigma, table_z)
    holds = [HoldCloud(e["joints"], e["depth"], K, step=step, sample=sample, key=(e["take"], e["hold"])) for e in entries]
    pairs = choose_pairs(holds, table["X"], table["offsets"], partners=partners)
    before = residual_summary(holds, pairs, table["X"], table["offsets"], table["scale"])
    X, off, k, info = register(holds, pairs, table["X"], table["offsets"], table["scale"], free)
    after = residual_summary(holds, pairs, X, off, k)
    X_depth, colour = X, None
    if T_cd is not None:
        X, colour = colour_stage(entries, holds, observations, X, off, T_cd)
    return {"X": X, "X_depth": X_depth, "offsets": off, "scale": k, "table": table, "plane_inliers": fracs, "pairs": pairs,
            "holds": holds, "before": before, "after": after, "info": info, "colour": colour}


# --- the command ----------------------------------------------------------------------------------------------------

def residual_json(s):
    return {"median_mm": round(s[0], 3), "rms_within_8mm_mm": round(s[1], 3), "share_within_8mm": round(s[2], 3)}


def describe(res, Xc=None):
    """One line per stage for the console."""
    t = res["table"]
    se = t["se"]
    off = ", ".join(f"{e} {math.degrees(t['offsets'][0 if e == 'prox' else 1]):+.2f} +- {math.degrees(se[e]):.2f} deg" for e in ("prox", "dist") if e in se)
    lines = [f"table solve: normals within {np.median(t['residual_normal_deg']):.2f} deg (max {t['residual_normal_deg'].max():.2f}), "
             f"distances within {np.median(np.abs(t['residual_distance_mm'])):.2f} mm (max {np.abs(t['residual_distance_mm']).max():.2f})"
             + (f"; {off}" if off else "") + (f"; depth scale {t['scale']:.4f} +- {se['scale']:.4f}" if "scale" in se else "")
             + f"; table top {t['table_z']:+.4f} m, tilted {math.degrees(math.acos(min(1.0, float(t['normal'][2])))):.2f} deg from the base's z"
             + f"; camera at {mount_terms(t['X'])['position_m']} +- ({1000 * se['x']:.0f}, -, {1000 * se['z']:.0f}) mm; prior pulls {t['pulls']}",
             f"registration residuals: {res['before'][0]:.2f} mm median at the table solve, {res['after'][0]:.2f} mm after "
             f"(rms within 8 mm {res['before'][1]:.2f} -> {res['after'][1]:.2f}; share within 8 mm {100 * res['before'][2]:.0f}% -> {100 * res['after'][2]:.0f}%)",
             f"registration found: offsets prox {math.degrees(res['offsets'][0]):+.2f} deg, dist {math.degrees(res['offsets'][1]):+.2f} deg, depth scale {res['scale']:.4f}"]
    c = res.get("colour")
    if c:
        lines.append(f"colour step: {c['kept']} of {c['matches']} table matches over {c['pairs_matched']} pairs agree within 8 mm (median {c['median_mm']:.2f} mm); "
                     f"it turned the mount {c['moved_deg']:.2f} deg and moved it {c['moved_mm']:.1f} mm across the axis")
    lines.append(f"depth camera in the wrist link: {mount_terms(res['X'])}")
    if Xc is not None:
        lines.append(f"colour camera in the wrist link: {mount_terms(Xc)}")
    return lines


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--recording", required=True, action="append", help="a femto-record folder with the wrist camera's depth (dabai=true); repeat, one per --take")
    ap.add_argument("--take", required=True, action="append", help="the take (or session) folder recorded with the --recording in the same position")
    ap.add_argument("--camera", default="front", help="the wrist camera's label in the recording (default front)")
    ap.add_argument("--init", default=",".join(str(v) for v in INIT_POSITION), help="the camera's position in the wrist link to start from, x,y,z metres (default the run sheet's estimate)")
    ap.add_argument("--init-sigma", type=float, default=0.03, help="how far (m, one sigma) the table solve lets the camera's x and z stray from --init; 0 for no prior")
    ap.add_argument("--table-z", type=float, default=None, help="the table top's height in the base frame (m) when known from elsewhere (2026-12-03: -0.197, the Femto Bolts' fit of the chassis), held within 5 mm in the table solve")
    ap.add_argument("--free", default="prox", help="what besides X both steps fit: any of prox,dist,scale, or none (default prox)")
    ap.add_argument("--partners", type=int, default=12, help="holds each hold is registered against (default 12)")
    ap.add_argument("--min-hold", type=float, default=0.8, help="seconds a hold lasts at least")
    ap.add_argument("--hold-tol", type=float, default=hc.HOLD_TOL_RAD, help="rad a joint's reading may stray from a hold's median (default three servo counts)")
    ap.add_argument("--latency", type=float, default=0.5, help="the most a frame's callback can follow its exposure, s, for a camera without a global timestamp")
    ap.add_argument("--no-colour", action="store_true", help="skip the colour step (the twist about the camera's axis and the shifts across it then come from the depth alone)")
    ap.add_argument("--no-checks", action="store_true", help="skip the per-take and split-half solves")
    ap.add_argument("--out", default="")
    a = ap.parse_args(argv)
    if len(a.recording) != len(a.take):
        print("error: give one --take per --recording, in the same order", file=sys.stderr)
        return 2
    init = tuple(float(v) for v in a.init.split(","))
    free = tuple(x for x in a.free.split(",") if x and x != "none")
    if len(init) != 3 or any(x not in EXTRAS for x in free):
        print(f"error: --init is x,y,z in metres and --free names any of {','.join(EXTRAS)} or none", file=sys.stderr)
        return 2
    cal = os.path.join(a.recording[0], a.camera, "calibration.json")
    K, _, size = hc.intrinsics(cal, "depth")
    entries = load_holds(a.recording, a.take, a.camera, a.latency, a.min_hold, a.hold_tol)
    if len(entries) < 6:
        print(f"error: {len(entries)} holds with depth; the fit needs at least 6 at different rotations", file=sys.stderr)
        return 1
    T_cd = color_from_depth(cal)
    if not a.no_colour:
        Kc, distc, _ = hc.intrinsics(cal, "color")
        colour_features(entries, Kc, distc)
    kw = dict(init_position=init, free=free, position_sigma=a.init_sigma or None, table_z=a.table_z, partners=a.partners,
              T_cd=None if a.no_colour else T_cd)
    res = fit(entries, K, **kw)
    X = res["X"]
    Xc = X @ hc.inv(T_cd)
    print(f"{len(entries)} holds, {len(res['pairs'])} registration pairs")
    for line in describe(res, Xc):
        print(line)
    weak_share, weak_dir = weakest_direction(res["info"])
    print(f"the registration's weakest direction (1 deg / 1 cm units, rotation then translation, camera frame): {np.round(weak_dir, 2).tolist()}, "
          f"{weak_share:.2e} of the strongest (held at the table solve's when it is along the camera's axis)")

    def viewpoint(e):
        return tuple(np.round(np.degrees(e["joints"][:4])).astype(int))

    checks = {}
    if not a.no_checks:
        per_take = []
        for t in sorted({e["take"] for e in entries}):
            sub = [e for e in entries if e["take"] == t]
            if len(sub) < 6:
                continue
            r = fit(sub, K, **kw)
            rot, tr = hc.pose_error(X, r["X"])
            per_take.append({"take": t, "holds": len(sub), "rotation_deg": round(rot, 3), "translation_mm": round(tr, 2), "mount": mount_terms(r["X"]),
                             "offsets_deg": [round(math.degrees(v), 3) for v in r["offsets"]], "depth_scale": round(r["scale"], 5),
                             "residual_median_mm": round(r["after"][0], 3)})
            print(f"take {t} alone ({len(sub)} holds): {rot:.2f} deg, {tr:.1f} mm from the fit; offsets {[round(math.degrees(v), 2) for v in r['offsets']]} deg; {mount_terms(r['X'])}")
        views = sorted({viewpoint(e) for e in entries})
        halves = []
        for part in (set(views[0::2]), set(views[1::2])):
            halves.append(fit([e for e in entries if viewpoint(e) in part], K, **kw))
        split = hc.pose_error(halves[0]["X"], halves[1]["X"])
        split_off = [round(math.degrees(halves[0]["offsets"][m] - halves[1]["offsets"][m]), 3) for m in range(2)]
        print(f"split-half ({len(views)} distinct viewpoints alternately): {split[0]:.2f} deg, {split[1]:.1f} mm apart; offsets differ by {split_off} deg")
        checks = {"per_take": per_take, "split_half": {"rotation_deg": round(split[0], 3), "translation_mm": round(split[1], 2), "offsets_differ_deg": split_off,
                                                       "halves": [mount_terms(h["X"]) for h in halves]}}
    t = res["table"]
    result = {
        "camera": a.camera, "mount_link": "wrist", "recordings": [os.path.abspath(r) for r in a.recording], "takes": [os.path.abspath(x) for x in a.take],
        "method": "self-registration over the holds (no board): table planes, point-to-plane registration of the depth, then table features in the colour across the camera's axis",
        "free": list(free), "init_position_m": list(init), "init_sigma_m": a.init_sigma, "table_z_prior_m": a.table_z,
        "depth_camera_in_link": {**hc.pose_json(X), **mount_terms(X)}, "color_camera_in_link": {**hc.pose_json(Xc), **mount_terms(Xc)},
        "joint_offsets_deg": {"proximal": round(math.degrees(res["offsets"][0]), 3), "distal": round(math.degrees(res["offsets"][1]), 3),
                              "meaning": "added to the joint-state readings to get the arm's angles this fit sees; X is relative to the wrist link the corrected joints place"},
        "depth_scale": round(res["scale"], 5),
        "table_solve": {"depth_camera_in_link": {**hc.pose_json(t["X"]), **mount_terms(t["X"])},
                        "joint_offsets_deg": [round(math.degrees(v), 3) for v in t["offsets"]], "depth_scale": round(t["scale"], 5),
                        "standard_errors": {k: round(math.degrees(v), 3) if k in ("prox", "dist", "rx", "ry", "rz") else round(float(v), 5) for k, v in t["se"].items()},
                        "table_top_z_m": round(t["table_z"], 4), "table_tilt_deg": round(math.degrees(math.acos(min(1.0, float(t["normal"][2])))), 3),
                        "normal_residual_deg_median": round(float(np.median(t["residual_normal_deg"])), 3),
                        "distance_residual_mm_median": round(float(np.median(np.abs(t["residual_distance_mm"]))), 3),
                        "distance_residual_mm_max": round(float(np.max(np.abs(t["residual_distance_mm"]))), 3), "prior_pulls": t["pulls"]},
        "registration_residuals": {"at_table_solve": residual_json(res["before"]), "after": residual_json(res["after"])},
        "depth_camera_in_link_before_colour": {**hc.pose_json(res["X_depth"]), **mount_terms(res["X_depth"])},
        "colour_step": None if not res["colour"] else {k: (round(v, 3) if isinstance(v, float) else v) for k, v in res["colour"].items()},
        "weakest_direction": {"share_of_strongest": weak_share, "rotation_deg_translation_cm": [round(float(v), 3) for v in weak_dir]},
        "holds": len(entries), "pairs": len(res["pairs"]), "checks": checks,
        "intrinsics": {"K": K.tolist(), "size": size, "source": "femto_record calibration.json (factory, depth stream)"},
        "conventions": "T_a_b maps b's coordinates to a's; the cameras are OpenCV's (x right, y down, z forward); the link is the JetRover's wrist link (x along it, z up at rest)",
    }
    out = a.out or os.path.join(a.recording[0], "handeye-depth.json")
    json.dump(result, open(out, "w", encoding="utf-8"), indent=2)
    print(f"wrote {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
