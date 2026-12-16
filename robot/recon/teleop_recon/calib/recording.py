"""Reading a recording (just femto-record) and its take (robothost.jlog): device calibration, frame times, joints, holds.

A recording folder is <UTC>-<label>/{left,right,front}/ with calibration.json, index_color.csv, index_depth.csv,
color/*.jpg, depth/*.png. The take is a separate folder holding robothost.jlog (or the recording folder itself, if the
jlog was copied there).
"""
import csv
import glob
import json
import math
import os

import numpy as np

SERVO_COUNT_RAD = math.radians(0.24)
HOLD_TOL_RAD = 3 * SERVO_COUNT_RAD + 1e-6   # as robot/femto/handeye_calibrate.py
ARM_MOTORS = (1, 2, 3, 4, 5)                 # yaw, proximal, distal, wrist, roll
CAMERA_DIRS = {"left": "femto", "right": "femto", "front": "wrist"}  # folder -> kind; the wrist camera is "front"


# ------------------------------------------------------------------------------------------------ device calibration
def _dist8(d):
    return [float(d.get(k, 0.0)) for k in ("k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6")]


def read_device_calibration(path):
    """{serial, kind, color: {width, height, K (3x3), K4, dist (8)}, depth: {...}, d2c: (rot 3x3, trans m)}."""
    c = json.load(open(path, encoding="utf-8"))
    out = {"serial": c.get("serial"), "kind": c.get("kind"), "label": c.get("label")}
    for s in ("color", "depth"):
        st = c["streams"][s]
        i = st["intrinsic"]
        K = np.array([[i["fx"], 0, i["cx"]], [0, i["fy"], i["cy"]], [0, 0, 1.0]])
        out[s] = {"width": int(st["width"]), "height": int(st["height"]), "K": K,
                  "K4": [i["fx"], i["fy"], i["cx"], i["cy"]], "dist": _dist8(st["distortion"])}
    e = c["extrinsics"]["depth_to_color"]
    out["d2c"] = (np.array(e["rot"], float).reshape(3, 3), np.array(e["trans_mm"], float) / 1000.0)
    return out


def factory_T_color_depth(dev):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = dev["d2c"]
    return T


def rigid_T_color_depth(dev):
    """The factory depth_to_color with row 0 (rotation and translation) divided by its rotation row's norm s, and s.
    The Femto's factory rotation row 0 has norm ~0.994: the colour camera's x is shrunk; the spike moved the factor
    into the colour fx (K fx * s)."""
    T = factory_T_color_depth(dev)
    s = float(np.linalg.norm(T[0, :3]))
    T[0, :4] /= s
    return T, s


# ------------------------------------------------------------------------------------------------ frame times
def frame_time(row, clock):
    """A frame's time on CLOCK_MONOTONIC (s) from its index row (CALIBRATION.md, Time)."""
    if clock == "host_mono_ns":
        return int(row["host_mono_ns"]) / 1e9
    v = int(row[clock] or 0)
    if v <= 0:
        return None
    return (v * 1000 - (int(row["host_realtime_ns"]) - int(row["host_mono_ns"]))) / 1e9


class StreamIndex:
    """The written frames of one stream: times (on `clock`, s), host arrival times, file paths."""

    def __init__(self, cam_dir, stream, clock):
        rows = [r for r in csv.DictReader(open(os.path.join(cam_dir, f"index_{stream}.csv"), encoding="utf-8")) if r["file"]]
        t, host, paths = [], [], []
        for r in rows:
            tt = frame_time(r, clock)
            if tt is None:  # no device stamp: fall back on the host arrival
                tt = int(r["host_mono_ns"]) / 1e9
            t.append(tt)
            host.append(int(r["host_mono_ns"]) / 1e9)
            paths.append(os.path.join(cam_dir, r["file"]))
        o = np.argsort(t, kind="stable")
        self.t = np.asarray(t, float)[o]
        self.host = np.asarray(host, float)[o]
        self.paths = [paths[i] for i in o]
        self.clock = clock

    def __len__(self):
        return len(self.paths)


# ------------------------------------------------------------------------------------------------ joints
def find_take_log(take):
    logs = sorted(glob.glob(os.path.join(take, "robothost*.jlog")))
    if not logs:
        raise FileNotFoundError(f"no robothost.jlog in {take}")
    return logs


def read_joints(take):
    """(t (N,) s on CLOCK_MONOTONIC, q (N, 6) radians: yaw, proximal, distal, wrist, roll, gripper) from the FR lines of
    robothost*.jlog: field 4 = sensed time in ticks, field 7 = motor:flags:value; a value counts when flags & 1 (sensed),
    and is carried forward until the next. Rows start once motors 1-4 have all been sensed; strictly increasing times."""
    ts, qs = [], []
    for log in find_take_log(take):
        last = {}
        with open(log, encoding="utf-8") as f:
            head = f.readline().rstrip("\n").split("|")
            if head[0] != "JSES" or len(head) < 5 or head[4] != "CLOCK_MONOTONIC":
                raise ValueError(f"{log} is not a CLOCK_MONOTONIC session log ({head[:5]})")
            tps = float(head[3])
            for line in f:
                if not line.startswith("FR|"):
                    continue
                p = line.rstrip("\n").split("|")
                for item in p[7].split(";"):
                    if item:
                        m, fl, v = item.split(":")
                        if int(fl) & 1:
                            last[int(m)] = float(v)
                if all(m in last for m in (1, 2, 3, 4)):
                    ts.append(int(p[4]) / tps)
                    qs.append([last[1], last[2], last[3], last[4], last.get(5, 0.0), last.get(10, 0.0)])
    t, q = np.asarray(ts, float), np.asarray(qs, float).reshape(-1, 6)
    o = np.argsort(t, kind="stable")
    t, q = t[o], q[o]
    keep = np.r_[np.diff(t) > 0, True] if len(t) else np.zeros(0, bool)
    return t[keep], q[keep]


class Joints:
    def __init__(self, t, q):
        self.t, self.q = np.asarray(t, float), np.asarray(q, float)
        if len(self.t) < 2:
            raise ValueError("the joint log has fewer than two complete readings")
        self.t0, self.t1 = float(self.t[0]), float(self.t[-1])

    @classmethod
    def from_take(cls, take):
        return cls(*read_joints(take))

    def __call__(self, t):
        t = np.atleast_1d(np.asarray(t, float))
        return np.stack([np.interp(t, self.t, self.q[:, j]) for j in range(self.q.shape[1])], 1)

    def covered(self, t, margin=0.0):
        t = np.asarray(t, float)
        return (t >= self.t0 - margin) & (t <= self.t1 + margin)


def find_holds(t, q, min_hold=0.8, tol=HOLD_TOL_RAD, joints=(0, 1, 2, 3, 4)):
    """Spans in which every arm joint stays within tol rad of the span's median for at least min_hold s:
    [(start s, end s, median q (6,))]. Greedy, each span grown as far as it stays still (as handeye_calibrate.py)."""
    holds, i, n = [], 0, len(t)
    A = q[:, list(joints)]
    while i < n:
        j = i
        lo, hi = A[i].copy(), A[i].copy()
        while j + 1 < n:
            lo2, hi2 = np.minimum(lo, A[j + 1]), np.maximum(hi, A[j + 1])
            if np.any(hi2 - lo2 > tol):  # range <= tol keeps every value within tol of the median; else test exactly
                block = A[i:j + 2]
                if np.max(np.abs(block - np.median(block, axis=0))) > tol:
                    break
            lo, hi = lo2, hi2
            j += 1
        if t[j] - t[i] >= min_hold:
            holds.append((float(t[i]), float(t[j]), np.median(q[i:j + 1], axis=0)))
            i = j + 1
        else:
            i += 1
    return holds


# ------------------------------------------------------------------------------------------------ recording
class Camera:
    """One camera folder of a recording."""

    def __init__(self, rec_dir, name):
        self.name = name
        self.dir = os.path.join(rec_dir, name)
        self.kind = CAMERA_DIRS.get(name, "femto")
        self.dev = read_device_calibration(os.path.join(self.dir, "calibration.json"))
        self._idx = {}

    def index(self, stream, clock):
        key = (stream, clock)
        if key not in self._idx:
            self._idx[key] = StreamIndex(self.dir, stream, clock)
        return self._idx[key]


class Recording:
    def __init__(self, rec_dir, take=None):
        self.dir = rec_dir.rstrip("/")
        self.cameras = {n: Camera(self.dir, n) for n in CAMERA_DIRS if os.path.isfile(os.path.join(self.dir, n, "calibration.json"))}
        if not self.cameras:
            raise FileNotFoundError(f"{rec_dir}: no camera folders (left, right, front) with calibration.json")
        take = take or self.dir
        self.take = take
        self.joints = Joints.from_take(take)
        self._holds = None

    def holds(self, min_hold=0.8):
        if self._holds is None:
            self._holds = find_holds(self.joints.t, self.joints.q, min_hold=min_hold)
        return self._holds

    def femtos(self):
        return [n for n, c in self.cameras.items() if c.kind == "femto"]


# ------------------------------------------------------------------------------------------------ images
def read_color(path):
    """RGB uint8 (h, w, 3)."""
    import cv2
    im = cv2.imread(path, cv2.IMREAD_COLOR)
    if im is None:
        raise IOError(f"cannot read {path}")
    return im[..., ::-1].copy()


def read_depth(path):
    """uint16 (h, w) as written (mm)."""
    import cv2
    im = cv2.imread(path, cv2.IMREAD_UNCHANGED)
    if im is None:
        raise IOError(f"cannot read {path}")
    return im


# ------------------------------------------------------------------------------------------------ CameraHost frames
class CameraHostFrames:
    """The wrist camera's colour as CameraHost records it in a take (trainer/contract/SESSION_FORMAT.md, "The robot's
    camera"): camera.jlog's VF lines and camera/<camera>.rgb.frames (TFRM sidecar of MJPEG frames).

    t: the frame's capture stamp (VF stateSensed: V4L2 start of exposure, CLOCK_MONOTONIC, s), the same clock as the
    take's joint states; queued: when CameraHost queued it for writing. read(i) -> RGB uint8."""

    def __init__(self, take, camera="front"):
        import struct
        self.take, self.camera = take, camera
        log = os.path.join(take, "camera.jlog")
        if not os.path.isfile(log):
            raise FileNotFoundError(f"{take}: no camera.jlog")
        self.width = self.height = None
        t, queued, parts = [], [], []
        with open(log, "rb") as f:
            for raw in f:
                line = raw.decode("utf-8", "replace").rstrip("\n")
                fs = line.split("|")
                if fs[0] == "CM" and len(fs) >= 4 and fs[1] == camera:
                    self.width, self.height = int(fs[2]), int(fs[3])
                elif fs[0] == "VF" and len(fs) >= 6:
                    for p in fs[5].split(","):
                        name, off, ln = p.rsplit(":", 2)
                        if name == f"{camera}.rgb":
                            queued.append(int(fs[1]) / 1e9)
                            t.append(int(fs[3]) / 1e9)
                            parts.append((int(off), int(ln)))
        self.path = os.path.join(take, "camera", f"{camera}.rgb.frames")
        with open(self.path, "rb") as f:
            head = f.read(8)
        if head[:4] != b"TFRM" or struct.unpack("<H", head[4:6])[0] != 1:
            raise IOError(f"{self.path}: not a version-1 TFRM sidecar")
        o = np.argsort(t, kind="stable")
        self.t = np.asarray(t, float)[o]
        self.queued = np.asarray(queued, float)[o]
        self.parts = [parts[i] for i in o]

    def __len__(self):
        return len(self.t)

    def read(self, i):
        import cv2
        off, ln = self.parts[i]
        with open(self.path, "rb") as f:
            f.seek(off)
            buf = np.frombuffer(f.read(ln), np.uint8)
        im = cv2.imdecode(buf, cv2.IMREAD_COLOR)
        if im is None:
            raise IOError(f"{self.path}: frame {i} does not decode")
        return im[..., ::-1].copy()
