"""The wrist camera's hand-eye calibration (docs/adr/0040 amendment 1): where the DaBai sits on the JetRover's wrist.

    python3 robot/femto/handeye_calibrate.py --recording recordings/depth/<UTC>-handeye --take <take folder> [--take ...] \\
        [--camera front] [--board robot/femto/charuco-board.json] [--mount wrist|gripper] [--femto left,right] [--out <file>]

Inputs, both from one session at the robot (the run-sheet, docs/recon-capture-runsheet.md):
- a `femto-record` folder recorded with dabai=true while `just scan-take <scenario> handeye` ran: the wrist camera's colour
  frames (<camera>/color/, index_color.csv) and its factory intrinsics (<camera>/calibration.json);
- the take's robothost.jlog: the joint-state frames (FR) RobotHost sent, joints in radians, stamped with the servos' sensed
  time on the Jetson's CLOCK_MONOTONIC, the clock femto_record stamps its callbacks with (host_mono_ns).

What it does:
1. Finds the holds: spans of at least --min-hold seconds in which no arm joint's reading strays more than --hold-tol
   (three servo counts, 0.72 degrees) from the span's median. Each hold's pose is that median (the joint-drive scripts
   hold 1.5 s at every viewpoint; the servos read in 0.24-degree counts and settle by a few during a hold).
2. Takes the wrist camera's frames exposed inside a hold. A frame's time is its global timestamp put on CLOCK_MONOTONIC
   when the camera has one (docs/adr/0040 "P0 as built"), else its callback time less up to --latency seconds: only frames
   whose whole possible exposure window lies in the hold are used.
3. Detects the ChArUco board in each (OpenCV's CharucoDetector) and poses it with the camera's intrinsics (solvePnP).
4. Solves AX = XB for X, the camera in the wrist link's frame (OpenCV's calibrateHandEye, Tsai, Park and Daniilidis;
   the one whose board poses agree best kept), then refines X and the board's pose in the base frame together by
   Levenberg-Marquardt on the board corners' reprojection error over every frame, refits once without frames whose error is
   over 3x the median, and solves each half of the holds alone (the split-half: the calibration's own repeatability).
   Each --take is one placement of the board (its own pose in the base frame): sweeps with the board straight ahead and
   at +-45 degrees turn the camera about the vertical axis more than one placement can.
   What to expect (tests/test_handeye_calibrate.py, synthetic): the servos' reading error dominates. At 0.3 degrees per
   joint per pose the camera's mount comes out within about 1.5 degrees and 13 mm (median over sweeps; worst 5 degrees
   and 26 mm with one placement, 3 degrees and 20 mm with three), against under 0.1 degree and 1 mm from 0.3 px corner
   noise alone: the JetRover turns the camera about two axes only (the base yaw and the summed pitch). So X is an
   initialisation for registering the wrist camera's depth to the Femto Bolts' static scene (docs/adr/0040 amendment 1),
   and the split-half below says how noisy the real sweep was.
5. With --femto, poses each Femto Bolt's colour camera in the base frame through the board: its median over the frames in
   which it sees the board (static cameras; the arm may hide the board now and then).

Writes <recording>/handeye.json (or --out): X as a 4x4 (metres) and quaternion, the board in the base frame, the residuals,
the split-half, the holds and frames used, and with --femto the Femto Bolts' colour cameras in the base frame. Frames are
<camera>'s colour; X maps camera coordinates (OpenCV: x right, y down, z forward) to the wrist link's (x along the link,
z up at rest), the frame ArmCollision.ComputeFrames and the URDF's wrist_link share. Needs OpenCV >= 4.7 and numpy (the
GPU machine's ~/isaacsim/lerobot-venv). No training, no learned model: classical calibration only.
"""
import argparse
import csv
import glob
import json
import math
import os
import sys

import numpy as np

# The JetRover's chain (core/RobotProfiles/jetrover.json, ArmCollision.ComputeFrames): yaw about z at the base origin, the
# shoulder 0.035 m up, pitches about -y (positive raises +x toward +z), 0.13 m links, the roll about the wrist's x.
BASE_HEIGHT, PROXIMAL, DISTAL = 0.035, 0.13, 0.13
# Joint-state motor ids (the profile's): yaw, proximal, distal, wrist pitch, wrist roll.
MOTORS = (1, 2, 3, 4, 5)
# One count of the arm servos' position reading: 0.24 degrees (the readings in a take are whole multiples of it).
SERVO_COUNT_RAD = math.radians(0.24)
# How far a joint's reading may stray from a hold's median: three counts. A hold of the real arm (2026-12-03, three
# hand-eye takes) never stays within one count for 0.8 s: the reading flickers between neighbouring counts and creeps
# by 2-3 as the servo settles after the move. At 0.003 rad (under one count) no hold was found; at three counts 18-23
# per take, against the plan's 17-21 viewpoints. (The 1e-6 keeps a reading exactly three counts off inside: the logged
# values are rounded.)
HOLD_TOL_RAD = 3 * SERVO_COUNT_RAD + 1e-6


# --- rigid transforms -----------------------------------------------------------------------------------------------

def rot_axis(axis, angle):
    x, y, z = np.asarray(axis, float) / np.linalg.norm(axis)
    c, s, C = math.cos(angle), math.sin(angle), 1 - math.cos(angle)
    return np.array([[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
                     [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                     [z * x * C - y * s, z * y * C + x * s, c + z * z * C]])


def transform(R=None, t=None):
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    if t is not None:
        T[:3, 3] = t
    return T


def inv(T):
    R, t = T[:3, :3], T[:3, 3]
    return transform(R.T, -R.T @ t)


def rotvec(R):
    """The rotation vector (axis times angle) of R, stable near 0 and pi."""
    c = max(-1.0, min(1.0, (np.trace(R) - 1) / 2))
    a = math.acos(c)
    if a < 1e-9:
        return np.zeros(3)
    if a > math.pi - 1e-6:
        w, v = np.linalg.eigh((R + R.T) / 2)
        axis = v[:, np.argmax(w)]
        return axis * a
    return a / (2 * math.sin(a)) * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])


def from_rotvec(v):
    a = float(np.linalg.norm(v))
    return np.eye(3) if a < 1e-12 else rot_axis(v / a, a)


def pose_error(A, B):
    """The rotation (degrees) and translation (mm) between two poses."""
    D = inv(A) @ B
    return math.degrees(np.linalg.norm(rotvec(D[:3, :3]))), 1000 * float(np.linalg.norm(D[:3, 3]))


def quaternion(R):
    """w, x, y, z."""
    v = rotvec(R)
    a = float(np.linalg.norm(v))
    if a < 1e-12:
        return [1.0, 0.0, 0.0, 0.0]
    s = math.sin(a / 2) / a
    return [math.cos(a / 2), v[0] * s, v[1] * s, v[2] * s]


# --- forward kinematics -------------------------------------------------------------------------------------------

def wrist_pose(joints, mount="wrist"):
    """T_base_link for joints (yaw, proximal, distal, wrist, roll) in radians: the wrist link (before the roll) or the
    gripper (after it), the same frames as ArmCollision.ComputeFrames."""
    yaw, prox, dist, wrist, roll = (list(joints) + [0.0] * 5)[:5]

    def pitch(a):
        return rot_axis((0, 1, 0), -a)  # raises +x toward +z

    Ry = rot_axis((0, 0, 1), yaw)
    Rp = Ry @ pitch(prox)
    shoulder = np.array([0, 0, BASE_HEIGHT])
    Rd = Rp @ pitch(dist)
    elbow = shoulder + Rp @ np.array([PROXIMAL, 0, 0])
    Rw = Rd @ pitch(wrist)
    wrist_point = elbow + Rd @ np.array([DISTAL, 0, 0])
    R = Rw if mount == "wrist" else Rw @ rot_axis((1, 0, 0), roll)
    return transform(R, wrist_point)


# --- the robot's records --------------------------------------------------------------------------------------------

def read_joint_states(take):
    """Every FR record of the take's robothost*.jlog: (sensed time in seconds on CLOCK_MONOTONIC, joints (5,) rad) for
    frames that carry every arm joint sensed, in time order."""
    out = []
    logs = sorted(glob.glob(os.path.join(take, "robothost*.jlog")))
    if not logs:
        raise SystemExit(f"error: no robothost.jlog in {take}")
    for log in logs:
        with open(log, encoding="utf-8") as f:
            head = f.readline().rstrip("\n").split("|")
            if head[0] != "JSES" or head[4] != "CLOCK_MONOTONIC":
                raise SystemExit(f"error: {log} is not a CLOCK_MONOTONIC session log ({head[:5]})")
            tps = float(head[3])
            for line in f:
                if not line.startswith("FR|"):
                    continue
                p = line.rstrip("\n").split("|")
                vals = {}
                for item in p[7].split(";"):
                    if not item:
                        continue
                    m, flags, v = item.split(":")
                    if int(flags) & 1:
                        vals[int(m)] = float(v)
                if all(m in vals for m in MOTORS):
                    out.append((int(p[4]) / tps, np.array([vals[m] for m in MOTORS])))
    out.sort(key=lambda r: r[0])
    return out


def find_holds(states, min_hold=0.8, tol=HOLD_TOL_RAD):
    """Spans of states in which every arm joint stays within tol rad of the span's median for at least min_hold s:
    [(start s, end s, median joints)]. Greedy: each span grown as far as it stays still."""
    holds, i, n = [], 0, len(states)
    while i < n:
        j = i
        while j + 1 < n:
            block = np.array([s[1] for s in states[i:j + 2]])
            if np.max(np.abs(block - np.median(block, axis=0))) > tol:
                break
            j += 1
        if states[j][0] - states[i][0] >= min_hold:
            block = np.array([s[1] for s in states[i:j + 1]])
            holds.append((states[i][0], states[j][0], np.median(block, axis=0)))
            i = j + 1
        else:
            i += 1
    return holds


def read_frames(recording, camera):
    """The camera's colour frames: [(earliest exposure s, latest exposure s, file)] on CLOCK_MONOTONIC, given whether the
    camera has a global timestamp; a frame not written ("" file) is skipped."""
    rows = list(csv.DictReader(open(os.path.join(recording, camera, "index_color.csv"), encoding="utf-8")))
    return rows


def frame_windows(rows, latency, global_guard=0.15):
    out = []
    for r in rows:
        if not r["file"]:
            continue
        mono = int(r["host_mono_ns"]) / 1e9
        glb = int(r["global_ts_us"] or 0)
        if glb > 0:
            t = glb / 1e6 - (int(r["host_realtime_ns"]) - int(r["host_mono_ns"])) / 1e9
            out.append((t - global_guard, t + global_guard, r["file"]))
        else:
            out.append((mono - latency, mono, r["file"]))
    return out


def frames_in_holds(windows, holds):
    """For each hold, the frames whose whole exposure window lies inside it: [(hold index, file)]."""
    picked = []
    for k, (h0, h1, _) in enumerate(holds):
        for a, b, f in windows:
            if a >= h0 and b <= h1:
                picked.append((k, f))
    return picked


# --- the board ------------------------------------------------------------------------------------------------------

def load_board(path):
    import cv2

    b = json.load(open(path, encoding="utf-8"))
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, b["dictionary"]))
    board = cv2.aruco.CharucoBoard((b["squares_x"], b["squares_y"]), b["square_m"], b["marker_m"], d)
    board.setLegacyPattern(bool(b.get("legacy_pattern", False)))
    return board


def intrinsics(calibration, stream="color"):
    """K and OpenCV distortion (k1, k2, p1, p2, k3, k4, k5, k6) from femto_record's calibration.json."""
    c = json.load(open(calibration, encoding="utf-8"))
    s = c["streams"][stream]
    i, d = s["intrinsic"], s["distortion"]
    if not (i["fx"] > 0 and i["fy"] > 0):
        raise SystemExit(f"error: {calibration} has no {stream} intrinsics; calibrate the camera with scripts/gpu/charuco_calibrate.py")
    K = np.array([[i["fx"], 0, i["cx"]], [0, i["fy"], i["cy"]], [0, 0, 1.0]])
    dist = np.array([d["k1"], d["k2"], d["p1"], d["p2"], d["k3"], d["k4"], d["k5"], d["k6"]], float)
    return K, dist, (int(s["width"]), int(s["height"]))


def detect(board, image_path, K, dist, min_corners=8):
    """The board's pose in the camera (T_cam_board) and its corners: (T, object points (n,3), image points (n,2)) or None."""
    import cv2

    img = cv2.imread(image_path, cv2.IMREAD_GRAYSCALE)
    if img is None:
        return None
    cc, ci, _, _ = cv2.aruco.CharucoDetector(board).detectBoard(img)
    if ci is None or len(ci) < min_corners:
        return None
    obj = board.getChessboardCorners()[ci.flatten()].astype(np.float64)
    pts = cc.reshape(-1, 2).astype(np.float64)
    return pose_from_points(obj, pts, K, dist)


def pose_from_points(obj, pts, K, dist):
    import cv2

    ok, rv, tv = cv2.solvePnP(obj, pts, K, dist, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        return None
    return transform(cv2.Rodrigues(rv)[0], tv.ravel()), obj, pts


# --- the solve ------------------------------------------------------------------------------------------------------

def initial_handeye(wrists, boards):
    """X = T_wrist_cam from OpenCV's linear methods; the one whose implied board poses agree best is kept."""
    import cv2

    Rg = [w[:3, :3] for w in wrists]
    tg = [w[:3, 3] for w in wrists]
    Rt = [b[:3, :3] for b in boards]
    tt = [b[:3, 3] for b in boards]
    best = None
    for method in (cv2.CALIB_HAND_EYE_TSAI, cv2.CALIB_HAND_EYE_PARK, cv2.CALIB_HAND_EYE_DANIILIDIS):
        try:
            R, t = cv2.calibrateHandEye(Rg, tg, Rt, tt, method=method)
        except cv2.error:
            continue
        X = transform(R, t.ravel())
        B = [w @ X @ b for w, b in zip(wrists, boards)]
        Bm = B[len(B) // 2]
        spread = float(np.median([pose_error(Bm, b)[1] for b in B]))
        if best is None or spread < best[0]:
            best = (spread, X, method)
    if best is None:
        raise SystemExit("error: OpenCV's hand-eye methods failed (too few or degenerate poses)")
    return best[1]


def mean_pose(Ts):
    """A rough mean of poses: the chordal mean rotation and the mean translation."""
    R = sum(T[:3, :3] for T in Ts)
    U, _, Vt = np.linalg.svd(R)
    Rm = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt
    return transform(Rm, np.mean([T[:3, 3] for T in Ts], axis=0))


def project(T_cam_board, obj, K, dist):
    import cv2

    rv, _ = cv2.Rodrigues(T_cam_board[:3, :3])
    p, _ = cv2.projectPoints(obj, rv, T_cam_board[:3, 3], K, dist)
    return p.reshape(-1, 2)


def unpack(params, boards):
    X = transform(from_rotvec(params[0:3]), params[3:6])
    Bs = [transform(from_rotvec(params[6 + 6 * k:9 + 6 * k]), params[9 + 6 * k:12 + 6 * k]) for k in range(boards)]
    return X, Bs


def residuals(params, views, K, dist, boards):
    X, Bs = unpack(params, boards)
    Xi = inv(X)
    out = []
    for W, obj, pts, k in views:
        out.append((project(Xi @ inv(W) @ Bs[k], obj, K, dist) - pts).ravel())
    return np.concatenate(out)


def refine(X0, B0s, views, K, dist, iterations=50):
    """Levenberg-Marquardt over X and each board placement's pose in the base frame, numeric Jacobian (6 + 6 per board)."""
    boards = len(B0s)
    p = np.concatenate([rotvec(X0[:3, :3]), X0[:3, 3]] + [np.r_[rotvec(B[:3, :3]), B[:3, 3]] for B in B0s])
    r = residuals(p, views, K, dist, boards)
    cost, lam = float(r @ r), 1e-3
    for _ in range(iterations):
        J = np.empty((r.size, p.size))
        for k in range(p.size):
            h = 1e-6
            q = p.copy()
            q[k] += h
            J[:, k] = (residuals(q, views, K, dist, boards) - r) / h
        A, g = J.T @ J, J.T @ r
        improved = False
        for _ in range(10):
            step = -np.linalg.solve(A + lam * np.diag(np.diag(A) + 1e-12), g)
            q = p + step
            rq = residuals(q, views, K, dist, boards)
            cq = float(rq @ rq)
            if cq < cost:
                p, r, cost, lam, improved = q, rq, cq, max(lam / 3, 1e-9), True
                break
            lam *= 4
        if not improved or np.linalg.norm(step) < 1e-10:
            break
    X, Bs = unpack(p, boards)
    return X, Bs, r


def solve(views, K, dist):
    """views: [(T_base_wrist, object points, image points, T_cam_board from PnP[, board placement index])]. Returns X, the
    board placements' poses in the base frame (a list), the per-view rms (px) and the indices of the views kept."""
    placement = [v[4] if len(v) > 4 else 0 for v in views]
    boards = max(placement) + 1
    # The linear methods assume one fixed board: the placement seen most starts the solve.
    first = max(range(boards), key=placement.count)
    group = [v for v, k in zip(views, placement) if k == first]
    X0 = initial_handeye([v[0] for v in group], [v[3] for v in group])
    B0s = []
    for k in range(boards):
        seen = [v[0] @ X0 @ v[3] for v, kk in zip(views, placement) if kk == k]
        B0s.append(mean_pose(seen) if seen else np.eye(4))
    quads = [(v[0], v[1], v[2], k) for v, k in zip(views, placement)]
    X, Bs, r = refine(X0, B0s, quads, K, dist)
    rms = view_rms(X, Bs, quads, K, dist)
    keep = [i for i, e in enumerate(rms) if e <= 3 * max(np.median(rms), 0.05)]
    if len(keep) < len(views) and len(keep) >= 4:
        quads = [quads[i] for i in keep]
        X, Bs, r = refine(X, Bs, quads, K, dist)
        rms = view_rms(X, Bs, quads, K, dist)
    else:
        keep = list(range(len(views)))
    return X, Bs, rms, keep


def view_rms(X, Bs, quads, K, dist):
    Xi = inv(X)
    return [float(np.sqrt(np.mean(np.sum((project(Xi @ inv(W) @ Bs[k], obj, K, dist) - pts) ** 2, axis=1)))) for W, obj, pts, k in quads]


# --- the command ----------------------------------------------------------------------------------------------------

def pose_json(T):
    return {"matrix": [[round(float(v), 9) for v in row] for row in T], "quaternion_wxyz": [round(float(v), 9) for v in quaternion(T[:3, :3])],
            "translation_mm": [round(1000 * float(v), 3) for v in T[:3, 3]]}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--recording", required=True, action="append", help="a femto-record folder with the wrist camera's colour (dabai=true); repeat for several")
    ap.add_argument("--take", required=True, action="append", help="a take (or session) folder holding robothost.jlog: one per placement of the board; repeat for several")
    ap.add_argument("--camera", default="front", help="the wrist camera's label in the recording (default front)")
    ap.add_argument("--board", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "charuco-board.json"))
    ap.add_argument("--mount", choices=("wrist", "gripper"), default="wrist", help="the link the camera rides: before the roll (wrist) or after it")
    ap.add_argument("--min-hold", type=float, default=0.8, help="seconds a hold lasts at least")
    ap.add_argument("--hold-tol", type=float, default=HOLD_TOL_RAD, help=f"rad a joint's reading may stray from a hold's median (default {HOLD_TOL_RAD:.4f}: three servo counts)")
    ap.add_argument("--latency", type=float, default=0.5, help="the most a frame's callback can follow its exposure, s, for a camera without a global timestamp")
    ap.add_argument("--femto", default="", help="also pose these cameras' colour in the base frame through the board, e.g. left,right")
    ap.add_argument("--out", default="")
    a = ap.parse_args(argv)

    holds, hold_board = [], []
    for k, take in enumerate(a.take):
        states = read_joint_states(take)
        hs = find_holds(states, a.min_hold, a.hold_tol)
        print(f"board placement {k} ({take}): {len(states)} joint-state frames, {len(hs)} holds of at least {a.min_hold} s")
        holds += hs
        hold_board += [k] * len(hs)
    rec0 = a.recording[0]
    cal = json.load(open(os.path.join(rec0, a.camera, "calibration.json"), encoding="utf-8"))
    K, dist, size = intrinsics(os.path.join(rec0, a.camera, "calibration.json"))
    windows = []
    for rec in a.recording:
        windows += [(t0, t1, os.path.join(rec, a.camera, f)) for t0, t1, f in frame_windows(read_frames(rec, a.camera), a.latency)]
    picked = frames_in_holds(windows, holds)
    print(f"{a.camera}: {len(windows)} colour frames, {len(picked)} exposed inside a hold ({'global timestamps' if cal.get('global_timestamp') else f'callback time less up to {a.latency} s'})")
    board = load_board(a.board)
    views, used_holds = [], set()
    for k, f in picked:
        d = detect(board, f, K, dist)
        if d is None:
            continue
        T_cb, obj, pts = d
        views.append((wrist_pose(holds[k][2], a.mount), obj, pts, T_cb, hold_board[k], k, f))
        used_holds.add(k)
    print(f"the board found in {len(views)} frames over {len(used_holds)} holds")
    if len(used_holds) < 6:
        print("error: a hand-eye solve needs the board in at least 6 holds with different rotations", file=sys.stderr)
        return 1
    X, Bs, rms, keep = solve(views, K, dist)
    B = Bs[0]
    kept = [views[i] for i in keep]
    # The split-half: the holds alternately into two sets, each solved alone (each with every placement it saw).
    order = sorted(used_holds)
    halves = []
    for part in (set(order[0::2]), set(order[1::2])):
        sub = [v for v in kept if v[5] in part]
        seen = sorted({v[4] for v in sub})
        sub = [(v[0], v[1], v[2], v[3], seen.index(v[4])) for v in sub]
        if len(sub) >= 4:
            halves.append(solve(sub, K, dist)[0])
    split = pose_error(halves[0], halves[1]) if len(halves) == 2 else None
    result = {
        "camera": a.camera, "mount_link": a.mount, "recordings": [os.path.abspath(r) for r in a.recording], "takes": [os.path.abspath(t) for t in a.take],
        "camera_in_link": pose_json(X), "board_in_base": [pose_json(b) for b in Bs],
        "reprojection_rms_px": {"median": round(float(np.median(rms)), 3), "max": round(float(np.max(rms)), 3)},
        "split_half": None if split is None else {"rotation_deg": round(split[0], 3), "translation_mm": round(split[1], 2)},
        "holds": len(holds), "holds_with_board": len(used_holds), "frames_used": len(kept), "frames_dropped_as_outliers": len(views) - len(kept),
        "intrinsics": {"K": K.tolist(), "dist_k1k2p1p2k3k4k5k6": dist.tolist(), "size": size, "source": "femto_record calibration.json (factory)"},
        "conventions": "T_a_b maps b's coordinates to a's; the camera is OpenCV's (x right, y down, z forward); the link is the JetRover's wrist link (x along it, z up at rest) or gripper",
    }
    print(f"camera in the {a.mount} link: translation {result['camera_in_link']['translation_mm']} mm, rms {result['reprojection_rms_px']}, split-half {result['split_half']}")
    if a.femto:
        result["femto_in_base"] = {}
        # The Femto Bolts through the first placement's board: frames from while that take ran (the board did not move).
        t0, t1 = min(h[0] for h, k in zip(holds, hold_board) if k == 0), max(h[1] for h, k in zip(holds, hold_board) if k == 0)
        for label in [x for x in a.femto.split(",") if x]:
            Kf, df, _ = intrinsics(os.path.join(rec0, label, "calibration.json"))
            poses = []
            for rec in a.recording:
                for w0, w1, f in frame_windows(read_frames(rec, label), a.latency):
                    if not (w0 >= t0 - 5 and w1 <= t1 + 5):
                        continue
                    d = detect(board, os.path.join(rec, label, f), Kf, df)
                    if d is not None:
                        poses.append(B @ inv(d[0]))
            if poses:
                M = mean_pose(poses)
                spread = [pose_error(M, p) for p in poses]
                result["femto_in_base"][label] = {**pose_json(M), "frames": len(poses), "spread_median_deg": round(float(np.median([s[0] for s in spread])), 3),
                                                  "spread_median_mm": round(float(np.median([s[1] for s in spread])), 2), "frame": "the camera's colour (OpenCV axes)"}
                print(f"{label}: colour camera in the base frame at {result['femto_in_base'][label]['translation_mm']} mm from {len(poses)} frames")
            else:
                print(f"{label}: the board was never found")
    out = a.out or os.path.join(rec0, "handeye.json")
    json.dump(result, open(out, "w", encoding="utf-8"), indent=2)
    print(f"wrote {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
