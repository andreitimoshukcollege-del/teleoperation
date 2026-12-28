"""The scan's cameras as they truly are: sizes, lenses and places (``rig.json``), and the way between pixels and rays.

Two fixed Femto Bolts (left, right) and the arm's DaBai DCW, each with a colour and a depth lens. The numbers are the
real cameras'; the Femtos' places are where the scan of that day found them, not where its calibration said they were.
A pixel's centre has whole-number coordinates, as in OpenCV and in the scan's own rectification.
"""

from __future__ import annotations

import json
import os
import sys
import zlib
from dataclasses import dataclass

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
STREAMS = ("left_color", "left_depth", "right_color", "right_depth", "arm_color", "arm_depth")
FEMTO_MODES = ("nfov_unbinned", "wfov_binned")
SCENE = np.array([0.30, 0.0, -0.15])  # the middle of what the cameras look at: errors turn about it
TABLE_Z, FLOOR_BELOW, TRIPOD = -0.197, 0.962, 1.51  # the table's top, the floor under it, the lens over the floor
FLOOR_XY = {"left": (-0.22, 0.57), "right": (0.92, -0.57)}
# A Femto's depth leans against its own colour picture, and no calibration of ours knows it: once the colour pictures
# agree, the two depth cameras show one table 0.84 degrees apart (20 December), 0.76 (15 December), 1.17 at the boards'
# poses. The measured places hold that day's lean, half in each camera; elsewhere each camera draws its own.
LEAN_DEG, LEAN_MM = 0.6, 2.0


def numbers() -> dict:
    with open(os.path.join(HERE, "rig.json"), encoding="utf-8") as f:
        return json.load(f)


def rng(seed: int, name: str) -> np.random.Generator:
    """The scene's random numbers for one purpose: adding a purpose leaves the others' draws alone."""
    return np.random.default_rng([int(seed), zlib.crc32(name.encode())])


def direction(r: np.random.Generator) -> np.ndarray:
    v = r.normal(size=3)
    return v / np.linalg.norm(v)


def recon_path() -> None:
    """Put the scan's package (robot/recon) on the path, for its arm kinematics (numpy only)."""
    p = os.path.normpath(os.path.join(HERE, "..", "..", "recon"))
    if p not in sys.path:
        sys.path.append(p)


def turn(axis, angle: float) -> np.ndarray:
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    X = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(angle) * X + (1 - np.cos(angle)) * X @ X


def move(axis, angle: float, shift, pivot) -> np.ndarray:
    """(4, 4): turned about a point, then shifted."""
    T = np.eye(4)
    T[:3, :3] = turn(axis, angle)
    T[:3, 3] = np.asarray(pivot) - T[:3, :3] @ pivot + shift
    return T


def rigid(T) -> np.ndarray:
    """T with the nearest true rotation: the cameras' own files are off by up to 1e-4, which the scan refuses in a pose."""
    T = np.array(T, float)
    u, _, v = np.linalg.svd(T[:3, :3])
    T[:3, :3] = u @ v
    return T


def inv(T) -> np.ndarray:
    out = np.eye(4)
    out[:3, :3] = T[:3, :3].T
    out[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return out


@dataclass(frozen=True)
class Camera:
    name: str
    size: tuple  # (w, h)
    K: np.ndarray
    dist: np.ndarray  # k1 k2 p1 p2 k3 k4 k5 k6
    parent: str  # "base" or "wrist_link"
    T_parent_cam: np.ndarray
    bias: tuple = (1.0, 0.0)  # depth: true = s * read + a (metres), and the scan is told s and a

    def distort(self, x, y):
        k1, k2, p1, p2, k3, k4, k5, k6 = self.dist
        r = x * x + y * y
        c = (1 + r * (k1 + r * (k2 + r * k3))) / (1 + r * (k4 + r * (k5 + r * k6)))
        return x * c + 2 * p1 * x * y + p2 * (r + 2 * x * x), y * c + p1 * (r + 2 * y * y) + 2 * p2 * x * y

    def undistort(self, xd, yd):
        """The rays (x, y at z = 1) whose distorted image is (xd, yd): radius from a table, then Newton's method. Not a
        number where the lens model has no ray for it (beyond the widest angle at which it still grows)."""
        r = np.tan(np.linspace(0, np.radians(80), 4000))
        k1, k2, _, _, k3, k4, k5, k6 = self.dist
        rr = r * r
        rd = r * (1 + rr * (k1 + rr * (k2 + rr * k3))) / (1 + rr * (k4 + rr * (k5 + rr * k6)))
        n = int(np.argmax(np.diff(rd) <= 0)) or len(rd) - 1  # where it stops growing
        d = np.hypot(xd, yd)
        s = np.interp(d, rd[: n + 1], r[: n + 1]) / np.maximum(d, 1e-12)
        s = np.where(d < 1e-9, 1.0, s)
        x, y, h = xd * s, yd * s, 1e-6
        for _ in range(12):
            (a, b), (ax, bx), (ay, by) = self.distort(x, y), self.distort(x + h, y), self.distort(x, y + h)
            ax, bx, ay, by = (ax - a) / h, (bx - b) / h, (ay - a) / h, (by - b) / h
            det, ea, eb = ax * by - ay * bx, xd - a, yd - b
            with np.errstate(all="ignore"):
                x, y = x + (by * ea - ay * eb) / det, y + (ax * eb - bx * ea) / det
        a, b = self.distort(x, y)
        bad = ~(np.hypot(a - xd, b - yd) < 1e-7) | (d > rd[n])
        return np.where(bad, np.nan, x), np.where(bad, np.nan, y)

    def rays(self) -> np.ndarray:
        """(h, w, 3): x, y, 1 through every pixel's centre."""
        w, h = self.size
        u, v = np.meshgrid(np.arange(w, dtype=float), np.arange(h, dtype=float))
        x, y = self.undistort((u - self.K[0, 2]) / self.K[0, 0], (v - self.K[1, 2]) / self.K[1, 1])
        return np.stack([x, y, np.ones_like(x)], -1)

    def project(self, P) -> np.ndarray:
        """(n, 2) pixel coordinates of points (n, 3) in the camera's frame, in front of it."""
        P = np.asarray(P, float)
        x, y = self.distort(P[..., 0] / P[..., 2], P[..., 1] / P[..., 2])
        return np.stack([self.K[0, 0] * x + self.K[0, 2], self.K[1, 1] * y + self.K[1, 2]], -1)


def look_at(eye, target) -> np.ndarray:
    z = np.asarray(target, float) - eye
    z /= np.linalg.norm(z)
    x = np.cross(z, [0.0, 0.0, 1.0])
    x /= np.linalg.norm(x)
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = np.stack([x, np.cross(z, x), z], 1), eye
    return T


def lean(r: np.random.Generator) -> np.ndarray:
    a = r.uniform(0, 2 * np.pi)
    up = [0, 0, r.uniform(-1, 1) * LEAN_MM * 1e-3]
    return move([np.cos(a), np.sin(a), 0], np.radians(LEAN_DEG * r.uniform(0.7, 1.3)), up, [SCENE[0], SCENE[1], TABLE_Z])


def load_rig(places="1220", femto_mode="nfov_unbinned", move_mm=0.0, turn_deg=0.0, seed=0) -> dict:
    """{name: Camera}, the TRUE cameras. places: "1203", "1215", "1218", "1220" or "floor-tripods". move_mm and turn_deg: each
    Femto as a whole up to that far from there. The arm's camera sits where its real mount holds it."""
    if femto_mode not in FEMTO_MODES:
        raise ValueError(f"no Femto mode {femto_mode!r} ({', '.join(FEMTO_MODES)})")
    N = numbers()
    if places != "floor-tripods" and places not in N["places"]:
        raise ValueError(f"no places {places!r} (floor-tripods, {', '.join(N['places'])})")
    out = {}

    def add(name, m, parent, T, bias=(1.0, 0.0)):
        fx, fy, cx, cy = m["K"]
        K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.0]])
        out[name] = Camera(name, tuple(m["size"]), K, np.array(m["dist"], float), parent, T, tuple(bias))

    for side in ("left", "right"):
        c = N["cameras"][side]
        if places == "floor-tripods":
            Tc = look_at(np.array([*FLOOR_XY[side], TABLE_Z - FLOOR_BELOW + TRIPOD]), [0.30, 0.0, TABLE_Z])
            Td = lean(rng(seed, f"lean {side}")) @ Tc @ rigid(c["T_color_depth"])
        else:
            Tc, Td = (rigid(N["places"][places][side][s]) for s in ("color", "depth"))
        r = rng(seed, f"place {side}")
        M = move(direction(r), np.radians(turn_deg) * r.random(), direction(r) * move_mm * 1e-3 * r.random(), Tc[:3, 3])
        add(f"{side}_color", c["color"], "base", M @ Tc)
        add(f"{side}_depth", c["depth"][femto_mode], "base", M @ Td, c["bias"])
    c = N["cameras"]["arm"]
    Tc = rigid(c["T_link_color"])
    # on 3 December femto_record read the arm's camera too, at its full size; since then CameraHost does, at half of it
    add("arm_color", c["front_color" if places == "1203" else "color"], "wrist_link", Tc)
    add("arm_depth", c["depth"], "wrist_link", Tc @ rigid(c["T_color_depth"]), c["bias"])
    return out


_robot = None


def camera_poses(camera: Camera, q) -> np.ndarray:
    """(n, 4, 4) T_base_cam at TRUE joints q (n, 6), by the arm's kinematics as the scan knows them."""
    global _robot
    q = np.atleast_2d(q)
    if camera.parent == "base":
        return np.repeat(camera.T_parent_cam[None], len(q), 0)
    if _robot is None:
        recon_path()
        from teleop_recon.urdf import Robot

        _robot = Robot()
    return np.stack([_robot.link_transforms(x)[camera.parent] @ camera.T_parent_cam for x in q])
