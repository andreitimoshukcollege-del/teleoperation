"""Read a femto_record recording (one folder per camera: index_{depth,color}.csv, calibration.json, depth/*.png in mm,
color/*.jpg) and RobotHost's joint log (robothost.jlog FR lines).

Frame times are on CLOCK_MONOTONIC, the clock of the jlog's sensed times:
- Femto Bolt: the device's global timestamp (exposure time) moved onto the monotonic clock through the row's
  host_realtime_ns - host_mono_ns.
- Wrist camera (DaBai): the SDK's system timestamp, moved the same way (its host arrival times are 0-380 ms late).
- Otherwise: host_mono_ns.
"""
import csv
import glob
import json
import os
from concurrent.futures import ThreadPoolExecutor
import numpy as np
import cv2

from .urdf import MOTORS


class Stream:
    """One camera stream's frames: t (n,) seconds on CLOCK_MONOTONIC (sensor time, before any joint lag), paths."""

    def __init__(self, t, paths, wall_off=None):
        o = np.argsort(t, kind="stable")
        self.t = np.asarray(t, float)[o]
        self.paths = [paths[i] for i in o]
        self.wall_off = wall_off    # seconds to add to t for Unix time (UTC), or None when unknown

    def __len__(self):
        return len(self.t)

    def subset(self, idx):
        s = Stream.__new__(Stream)
        s.t = self.t[idx]
        s.paths = [self.paths[i] for i in idx]
        s.wall_off = self.wall_off
        return s


def read_index(cam_dir, stream, clock):
    """Stream of one camera folder. clock: 'global' (Femto), 'system' (wrist SDK) or 'host'."""
    p = os.path.join(cam_dir, f"index_{stream}.csv")
    ts, paths, offs = [], [], []
    with open(p, encoding="utf-8") as f:
        for r in csv.DictReader(f):
            if not r.get("file"):
                continue
            off = int(r["host_realtime_ns"]) - int(r["host_mono_ns"])
            offs.append(off)
            g = int(r.get("global_ts_us") or 0)
            s = int(r.get("system_ts_us") or 0)
            if clock == "global" and g > 0:
                t = (g * 1000 - off) / 1e9
            elif clock == "system" and s > 0:
                t = (s * 1000 - off) / 1e9
            else:
                t = int(r["host_mono_ns"]) / 1e9
            ts.append(t)
            paths.append(os.path.join(cam_dir, r["file"]))
    st = Stream(ts, paths, float(np.median(offs)) / 1e9 if offs else None)
    keep = np.r_[True, np.diff(st.t) > 0]  # strictly increasing
    return st.subset(np.flatnonzero(keep))


def read_depth(p):
    """uint16 mm depth frame: a file path, or (frames file, offset, length) for a frame inside a sidecar."""
    if isinstance(p, tuple):
        with open(p[0], "rb") as f:
            f.seek(p[1])
            return cv2.imdecode(np.frombuffer(f.read(p[2]), np.uint8), cv2.IMREAD_UNCHANGED)
    return cv2.imread(p, cv2.IMREAD_UNCHANGED)


def read_color(p, reduce=1):
    """RGB uint8 of a colour frame: a file path, (frames file, offset, length) for a frame inside a CameraHost
    sidecar, or the JPEG's bytes. None for one that can't be read."""
    flag = {1: cv2.IMREAD_COLOR, 2: cv2.IMREAD_REDUCED_COLOR_2, 4: cv2.IMREAD_REDUCED_COLOR_4}[reduce]
    if isinstance(p, tuple):
        with open(p[0], "rb") as f:
            f.seek(p[1])
            p = f.read(p[2])
    im = cv2.imdecode(np.frombuffer(p, np.uint8), flag) if isinstance(p, bytes) else cv2.imread(p, flag)
    return None if im is None else im[..., ::-1].copy()  # RGB


def read_camerahost(take):
    """The robot camera's frames in a take (trainer/contract/SESSION_FORMAT.md, "The robot's camera"): camera.jlog's VF
    records and camera/front.rgb.frames. Returns (Stream of capture times on CLOCK_MONOTONIC with (file, offset,
    length) entries, (width, height)) or None when the take has no frames."""
    jl = os.path.join(take, "camera.jlog")
    if not os.path.exists(jl):
        return None
    ts, parts, size = [], [], None
    with open(jl, encoding="utf-8") as f:
        head = f.readline().rstrip("\n").split("|")
        tps = float(head[3])
        for line in f:
            p = line.rstrip("\n").split("|")
            if p[0] == "CM":
                size = (int(p[2]), int(p[3]))
            elif p[0] == "VF" and p[3]:
                name, off, ln = p[5].split(":")
                ts.append(int(p[3]) / tps)
                parts.append((os.path.join(take, "camera", name + ".frames"), int(off), int(ln)))
    if not ts:
        return None
    st = Stream(ts, parts, take_wall_off(take, tps))
    keep = np.r_[True, np.diff(st.t) > 0]
    return st.subset(np.flatnonzero(keep)), size


def take_wall_off(take, tps=1e9):
    """Seconds from a take's CLOCK_MONOTONIC to Unix time: session.json's startedUtc (whole seconds) against the first
    record of robothost.jlog (else camera.jlog). Good to about a second; None when the take does not say."""
    import datetime
    try:
        with open(os.path.join(take, "session.json"), encoding="utf-8") as f:
            started = json.load(f)["startedUtc"]
        t0 = datetime.datetime.strptime(started, "%Y-%m-%dT%H:%M:%SZ").replace(tzinfo=datetime.timezone.utc)
    except (OSError, KeyError, ValueError):
        return None
    for name in ("robothost.jlog", "camera.jlog"):
        p = os.path.join(take, name)
        if not os.path.exists(p):
            continue
        with open(p, encoding="utf-8") as f:
            head = f.readline().split("|")
            rate = float(head[3]) if len(head) > 3 else tps
            for line in f:
                q = line.split("|")
                if len(q) > 1 and q[1].strip().isdigit():
                    return t0.timestamp() - int(q[1]) / rate
    return None


def load_many(paths, fn, threads=16):
    with ThreadPoolExecutor(threads) as ex:
        return list(ex.map(fn, paths))


class Joints:
    """Joint readings from robothost.jlog FR lines: header field 3 = ticks per second, FR field 4 = sensed time (ticks),
    field 7 = motor:flag:value;... (flag & 1 = sensed). Values carried forward; q columns in urdf.MOTORS order; missing
    roll and gripper read 0."""

    def __init__(self, paths):
        ts, qs = [], []
        for path in ([paths] if isinstance(paths, str) else paths):
            last = {}
            with open(path, encoding="utf-8") as f:
                head = f.readline().rstrip("\n").split("|")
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
                        qs.append([last.get(m, 0.0) for m in MOTORS])
        t, q = np.array(ts, float), np.array(qs, float).reshape(-1, len(MOTORS))
        o = np.argsort(t, kind="stable")
        t, q = t[o], q[o]
        keep = np.r_[np.diff(t) > 0, True] if len(t) else np.zeros(0, bool)
        self.t, self.q = t[keep], q[keep]
        if len(self.t) < 2:
            raise ValueError(f"no joint states in {paths}")

    def __call__(self, t):
        t = np.atleast_1d(np.asarray(t, float))
        return np.stack([np.interp(t, self.t, self.q[:, j]) for j in range(self.q.shape[1])], 1)

    def covered(self, t, margin=0.0):
        t = np.asarray(t, float)
        return (t >= self.t[0] - margin) & (t <= self.t[-1] + margin)

    def speed(self, t, dt=0.1):
        """Joint speed (rad/s, max over joints) at times t."""
        return np.abs(self(np.asarray(t) + dt / 2) - self(np.asarray(t) - dt / 2)).max(1) / dt


class ConstJoints:
    """A constant pose for a recording made with the arm still and no joint log: femto_record's joints.txt (the
    joint-probe table: motor, sensed, last, min, max; the last values are used)."""

    def __init__(self, path):
        last = {}
        with open(path, encoding="utf-8") as f:
            for line in f:
                p = line.split()
                if len(p) >= 5 and p[0].isdigit() and p[1] in ("yes", "no"):
                    last[int(p[0])] = float(p[2])
        if not all(m in last for m in (1, 2, 3, 4)):
            raise ValueError(f"{path}: no readings for motors 1-4")
        self.path = path
        self.q0 = np.array([last.get(m, 0.0) for m in MOTORS], float)
        self.t = np.array([-1e18, 1e18])
        self.q = np.stack([self.q0, self.q0])

    def __call__(self, t):
        return np.repeat(self.q0[None], len(np.atleast_1d(t)), 0)

    def covered(self, t, margin=0.0):
        return np.ones(len(np.atleast_1d(t)), bool)

    def speed(self, t, dt=0.1):
        return np.zeros(len(np.atleast_1d(t)))


def find_jlog(recording, takes_root=None):
    """robothost.jlog for a recording: in the folder, or the take whose joint states cover most of the recording's
    frames (at least a tenth: a take often starts well after the recorder, and the frames outside it are dropped)."""
    p = os.path.join(recording, "robothost.jlog")
    if os.path.exists(p):
        return p
    cands = []
    for root in [takes_root] if takes_root else []:
        cands += glob.glob(os.path.join(root, "*", "robothost.jlog"))
    if not cands:
        return None
    cams = [d for d in sorted(os.listdir(recording)) if os.path.exists(os.path.join(recording, d, "index_depth.csv"))]
    t = read_index(os.path.join(recording, cams[0]), "depth", "global").t
    best, cover = None, 0.0
    for c in cands:
        try:
            J = Joints(c)
        except Exception:
            continue
        frac = float(J.covered(t).mean())
        if frac > cover:
            best, cover = c, frac
    return best if cover >= 0.1 else None


def recording_summary(recording):
    p = os.path.join(recording, "summary.json")
    return json.load(open(p)) if os.path.exists(p) else {}
