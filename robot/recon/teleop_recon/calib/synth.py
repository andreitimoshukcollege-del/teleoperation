"""A synthetic session for the tests: a recording folder (one Femto, optionally the wrist depth through the SDK), its take
(robothost.jlog), and a robot calibration file, all rendered from the URDF robot in a box scene with known poses.

Nothing here is used by the calibration itself. The scene: a floor at the robot's support plane, two walls and two boxes
(so a wrist mount error shows in every direction). Colour: the proximal and distal links green (the outline check's
links), the rest of the robot dark, the scene grey.
"""
import json
import os

import cv2
import numpy as np

from . import schema, urdf as U
from .geom import inv, look_at, rodrigues
from .render import MeshScene, raster

FEMTO_DEPTH = dict(w=256, h=256, K=[128.0, 128.0, 127.5, 127.5])
FEMTO_COLOR = dict(w=640, h=360, K=[460.0, 460.0, 319.5, 179.5])
WRIST_DEPTH = dict(w=320, h=240, K=[260.0, 260.0, 159.5, 119.5])
T_COLOR_DEPTH = np.array([[1, 0, 0, -0.032], [0, 1, 0, 0.0], [0, 0, 1, 0.0], [0, 0, 0, 1.0]])
FEMTO_OFFSET_S = 0.04
T0 = 1000.0
REALTIME_MINUS_MONO_NS = 1_700_000_000_000_000_000
HOLD_Q = np.array([   # readings (rad): yaw, proximal, distal, wrist, roll, gripper
    [0.00, 1.20, -1.20, -0.40, 0.0, 0.9],
    [0.45, 1.00, -0.90, -0.60, 0.0, 0.9],
    [-0.45, 1.40, -1.40, -0.20, 0.0, 0.9],
    [0.25, 0.80, -0.50, -0.90, 0.0, 0.9],
    [-0.25, 1.55, -1.10, -0.70, 0.0, 0.9],
    [0.60, 1.30, -1.50, 0.10, 0.0, 0.9],
    [-0.60, 0.95, -0.70, -0.50, 0.0, 0.9],
])
HOLD_S, MOVE_S = 1.6, 1.2
SCENE_BOXES = [  # (lo, hi, grey)
    ((-1.0, -1.0, -0.02), (1.6, 1.0, 0.0), 110),      # floor (z shifted to the support plane)
    ((-0.62, -1.0, 0.0), (-0.60, 1.0, 1.0), 150),     # back wall
    ((-1.0, -0.72, 0.0), (1.6, -0.70, 1.0), 135),     # side wall
    ((0.25, -0.16, 0.0), (0.35, -0.06, 0.12), 70),    # boxes under the wrist's views: vertical faces in every
    ((0.18, 0.10, 0.0), (0.27, 0.20, 0.09), 190),     # direction make its mount observable
    ((0.36, 0.02, 0.0), (0.44, 0.10, 0.15), 160),
    ((0.10, -0.30, 0.0), (0.20, -0.22, 0.10), 90),
    ((0.10, 0.26, 0.0), (0.18, 0.34, 0.13), 120),
]
GREEN = (40, 170, 60)


def trajectory(dt=0.025):
    """Joint readings at 40 Hz: holds of HOLD_S joined by smooth moves of MOVE_S. Returns t (s), q (n, 6), holds [(a, b)]."""
    ts, qs, holds = [], [], []
    t = T0
    for k, q in enumerate(HOLD_Q):
        n = int(HOLD_S / dt)
        holds.append((t, t + (n - 1) * dt))
        for i in range(n):
            ts.append(t)
            qs.append(q)
            t += dt
        if k + 1 < len(HOLD_Q):
            n = int(MOVE_S / dt)
            for i in range(n):
                s = (i + 1) / (n + 1)
                s = 0.5 - 0.5 * np.cos(np.pi * s)
                ts.append(t)
                qs.append(q + s * (HOLD_Q[k + 1] - q))
                t += dt
    return np.array(ts), np.array(qs), holds


def _scene_mesh(support_z):
    Vs, Fs, G = [], [], []
    off = 0
    for lo, hi, g in SCENE_BOXES:
        V, F = U.box_mesh(np.array(lo) + [0, 0, support_z], np.array(hi) + [0, 0, support_z])
        Vs.append(V)
        Fs.append(F + off)
        G += [g] * len(F)
        off += len(V)
    return np.vstack(Vs), np.vstack(Fs), np.array(G)


class _Renderer:
    def __init__(self, robot):
        self.robot = robot
        self.scene = MeshScene(robot, U.LINKS)
        self.SV, self.SF, self.SG = _scene_mesh(robot.support_z())

    def render(self, q, T_cam_base, K, w, h, offsets=None):
        """depth (m, inf = none), colour (RGB) at readings q."""
        fk = self.robot.fk(q, offsets)
        rd, rl = self.scene.render(fk, 0, T_cam_base, K, w, h)
        Vc = self.SV @ T_cam_base[:3, :3].T + T_cam_base[:3, 3]
        sd, sl = raster(Vc, self.SF, np.arange(len(self.SF)), K, w, h)
        robot = rd < sd
        d = np.where(robot, rd, sd)
        rgb = np.zeros((h, w, 3), np.uint8)
        g = np.where(sl >= 0, self.SG[np.maximum(sl, 0)], 0).astype(np.uint8)
        rgb[...] = g[..., None]
        arm = np.isin(rl, [U.LINKS.index(l) for l in U.ARM_LINKS]) & robot
        rgb[robot] = (25, 25, 25)
        rgb[arm] = GREEN
        return d, rgb


def _calibration_json(path, serial, kind, color, depth, d2c):
    def st(s):
        return {"width": s["w"], "height": s["h"], "intrinsic": dict(zip(("fx", "fy", "cx", "cy"), s["K"])),
                "distortion": {k: 0.0 for k in ("k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6")}}
    doc = {"serial": serial, "kind": kind, "label": kind, "streams": {"color": st(color), "depth": st(depth)},
           "extrinsics": {"depth_to_color": {"rot": d2c[:3, :3].ravel().tolist(), "trans_mm": (d2c[:3, 3] * 1000).tolist()}}}
    json.dump(doc, open(path, "w"))


def _write_stream(cam_dir, stream, frames):
    """frames: [(t_mono s, image, ext)] -> files and index_<stream>.csv."""
    os.makedirs(os.path.join(cam_dir, stream), exist_ok=True)
    rows = ["file,global_ts_us,system_ts_us,host_realtime_ns,host_mono_ns"]
    for i, (t, im, ext) in enumerate(frames):
        rel = f"{stream}/{i:06d}.{ext}"
        cv2.imwrite(os.path.join(cam_dir, rel), im)
        mono = int(round(t * 1e9))
        dev_us = (mono + REALTIME_MINUS_MONO_NS) // 1000           # the device stamp, on the realtime clock
        host_mono = mono + 30_000_000                               # host arrival 30 ms late
        rows.append(f"{rel},{dev_us},{dev_us},{host_mono + REALTIME_MINUS_MONO_NS},{host_mono}")
    open(os.path.join(cam_dir, f"index_{stream}.csv"), "w").write("\n".join(rows) + "\n")


def femto_pose():
    """The synthetic Femto's T_base_depth: a camera front-left of the robot looking at the arm's workspace."""
    return inv(look_at((0.95, 0.55, 0.55), (0.12, 0.0, 0.15)))


def wrist_mount():
    """A T_wrist_depth like the real DaBai's (looking down along the gripper)."""
    X = np.eye(4)
    X[:3, :3] = np.array([[0.0, 0.96, 0.29], [1.0, 0.0, 0.0], [0.0, 0.29, -0.96]])
    u, _, vt = np.linalg.svd(X[:3, :3])
    X[:3, :3] = u @ vt
    X[:3, 3] = (0.117, -0.024, 0.066)
    return X


def make_session(root, with_front=True, fps=5.0):
    """Writes root/rec (recording), root/take (robothost.jlog), root/robot.json. Returns a dict of paths and truths."""
    robot = U.Robot(X_depth=wrist_mount()).decimate(0.002)
    rend = _Renderer(robot)
    t, q, holds = trajectory()
    take = os.path.join(root, "take")
    os.makedirs(take, exist_ok=True)
    with open(os.path.join(take, "robothost.jlog"), "w") as f:
        f.write("JSES|1|robothost|1000000000|CLOCK_MONOTONIC|synthetic\n")
        for k, (tt, qq) in enumerate(zip(t, q)):
            ns = int(round(tt * 1e9))
            items = ";".join(f"{m}:1:{qq[j]:.7f}" for m, j in ((1, 0), (2, 1), (3, 2), (4, 3), (10, 5), (5, 4)))
            f.write(f"FR|{ns}|{k}|{ns}|{ns}|0|0|{items}\n")
    rec = os.path.join(root, "rec")
    A = femto_pose()
    T_cd = T_COLOR_DEPTH
    left = os.path.join(rec, "left")
    os.makedirs(left, exist_ok=True)
    _calibration_json(os.path.join(left, "calibration.json"), "SYNFEMTO", "femto", FEMTO_COLOR, FEMTO_DEPTH, T_cd)
    ft = np.arange(t[0] + 0.05, t[-1] - 0.1, 1.0 / fps)
    qi = lambda tt: np.array([np.interp(tt, t, q[:, j]) for j in range(6)])
    T_depth_base = inv(A)
    T_color_base = T_cd @ T_depth_base
    dframes, cframes = [], []
    for tt in ft:
        qq = qi(tt + FEMTO_OFFSET_S)
        d, _ = rend.render(qq, T_depth_base, FEMTO_DEPTH["K"], FEMTO_DEPTH["w"], FEMTO_DEPTH["h"])
        _, rgb = rend.render(qq, T_color_base, FEMTO_COLOR["K"], FEMTO_COLOR["w"], FEMTO_COLOR["h"])
        dframes.append((tt, np.where(np.isfinite(d), np.round(d * 1000), 0).astype(np.uint16), "png"))
        cframes.append((tt, rgb[..., ::-1].copy(), "jpg"))
    _write_stream(left, "depth", dframes)
    _write_stream(left, "color", cframes)
    X = wrist_mount()
    if with_front:
        front = os.path.join(rec, "front")
        os.makedirs(front, exist_ok=True)
        _calibration_json(os.path.join(front, "calibration.json"), "SYNWRIST", "wrist", WRIST_DEPTH, WRIST_DEPTH, np.eye(4))
        wframes = []
        for tt in ft:
            qq = qi(tt)
            T_base_cam = robot.fk(qq)["wrist_link"][0] @ X
            d, _ = rend.render(qq, inv(T_base_cam), WRIST_DEPTH["K"], WRIST_DEPTH["w"], WRIST_DEPTH["h"])
            wframes.append((tt, np.where(np.isfinite(d), np.round(d * 1000), 0).astype(np.uint16), "png"))
        _write_stream(front, "depth", wframes)
    # the robot calibration: device values, no Femto pose, the true wrist mount, zero offsets
    zeros8 = [0.0] * 8
    fem = schema.camera("femto", "SYNFEMTO", {
        "color": schema.stream(FEMTO_COLOR["w"], FEMTO_COLOR["h"], FEMTO_COLOR["K"], zeros8, None, "global_ts_us",
                               FEMTO_OFFSET_S),
        "depth": schema.stream(FEMTO_DEPTH["w"], FEMTO_DEPTH["h"], FEMTO_DEPTH["K"], zeros8, None, "global_ts_us",
                               FEMTO_OFFSET_S, depth_bias={"s": 1.0, "a_m": 0.0})}, T_cd)
    wr = schema.camera("wrist", "SYNWRIST", {
        "color": schema.stream(WRIST_DEPTH["w"], WRIST_DEPTH["h"], WRIST_DEPTH["K"], zeros8,
                               schema.pose_link("wrist_link", X), "system_ts_us", 0.0),
        "depth": schema.stream(WRIST_DEPTH["w"], WRIST_DEPTH["h"], WRIST_DEPTH["K"], zeros8,
                               schema.pose_link("wrist_link", X), "system_ts_us", 0.0, depth_bias={"s": 1.0, "a_m": 0.0})},
        np.eye(4))
    doc = schema.calibration("jetrover", schema.sha256_file(U.URDF), {m: 0.0 for m in schema.MOTOR_IDS},
                             {"left": fem, "wrist": wr}, fit={"tool": "synthetic"})
    robot_path = os.path.join(root, "robot.json")
    schema.write(doc, robot_path)
    return {"rec": rec, "take": take, "robot": robot_path, "A_left": A, "X": X, "holds": holds}


def perturbed(T, shift_m=(0.0, 0.0, 0.0), rot_deg=(0.0, 0.0, 0.0)):
    """T @ D with D a rotation (rotation vector, degrees) and translation in T's own frame."""
    D = np.eye(4)
    D[:3, :3] = rodrigues(np.radians(np.asarray(rot_deg, float)))
    D[:3, 3] = shift_m
    return T @ D
