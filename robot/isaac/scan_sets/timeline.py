"""When each picture is taken, and where the arm is then.

The times are the real recording's own: the index files of 20 December's still and sweep, its take's camera and joint
logs, so arrival delays, jitter and drift between the clocks come with them. The arm camera's depth was not recorded
that day; its times are those of a recording made hours earlier, moved to start with the sweep. The joint readings stay
the real ones; the true joints are reading + offset + play (``errors``).

3 December (``real-20261203``) had no still: three sweeps, each with a take of its own, and femto_record kept the arm
camera's colour and depth beside the Femtos' (``front/``), so nothing of it is borrowed.

The logs are not in the repository: ``root`` (or $DATA) holds ``rec/`` and ``takes/``, ``arm_index`` (or $SETS/real) the
arm camera's index_depth.csv.
"""

from __future__ import annotations

import csv
import os
from dataclasses import dataclass, field

import numpy as np

from .rig import STREAMS, numbers, rng

SWEEPS = {"real-20261220": {"still": "20261220T214035Z-scan-still", "sweep": "20261220T214146Z-scan-sweep",
                            "take": "20261220T214211Z-take001", "started": "2026-12-20T21:42:11Z"},
          "real-20261203": {"sweep": "20261203T014644Z-handeye1", "sweep2": "20261203T021357Z-handeye2b", "sweep3": "20261203T021920Z-handeye3",
                            "takes": {"sweep": "20261203T014710Z-take001", "sweep2": "20261203T021423Z-take003", "sweep3": "20261203T021946Z-take004"},
                            "takes_from": "takes-1203", "front": True, "started": "2026-12-03T01:47:10Z"}}
RECORDINGS = ("still", "sweep", "sweep2", "sweep3")  # in this order; "take" (CameraHost's pictures) comes after them
ARM_DEPTH = "20261220T185845Z-handeye1c/front/index_depth.csv"
MOTORS = (1, 2, 3, 4, 5, 10)
PERIOD_US = 200_000  # the Femtos' 5 pictures a second; the two run free of each other
MARGIN_S = 1.0  # sweep pictures further outside the joint log are not made: the scan drops them
STAMPS = ("device_ts_us", "system_ts_us", "global_ts_us", "host_mono_ns", "host_realtime_ns")


@dataclass
class Stream:
    recording: str  # "still" "sweep" "sweep2" "sweep3" "take"
    camera: str  # as in the rig
    t: np.ndarray  # (n,) TRUE middle of each exposure, seconds on the robot host's CLOCK_MONOTONIC
    q: np.ndarray  # (n, 6) TRUE joints then
    stamps: dict = field(default_factory=dict)  # the clock columns as they are written, whole numbers
    source: list = field(default_factory=list)  # the real picture each one stands for


def recordings(sweep) -> list:
    return [r for r in RECORDINGS if r in SWEEPS[sweep]]


def takes(sweep) -> dict:
    """{recording: (the take's name, its folder under the root)}: whose joint log says where the arm was."""
    day = SWEEPS[sweep]
    names = day.get("takes") or dict.fromkeys(recordings(sweep), day["take"])
    return {r: (n, os.path.join(day.get("takes_from", "takes"), n)) for r, n in names.items()}


@dataclass
class Readings:
    """The joint log as the scan reads it: values carried forward, the last of equal times kept."""

    t: np.ndarray
    q: np.ndarray

    def __call__(self, t) -> np.ndarray:
        return np.stack([np.interp(t, self.t, self.q[:, j]) for j in range(6)], 1)


def read_joints(path) -> Readings:
    t, q, last = [], [], {}
    with open(path, encoding="utf-8") as f:
        rate = float(f.readline().split("|")[3])
        for p in (line.rstrip("\n").split("|") for line in f if line.startswith("FR|")):
            for m, flag, v in (x.split(":") for x in p[7].split(";") if x):
                if int(flag) & 1:
                    last[int(m)] = float(v)
            if all(m in last for m in MOTORS[:4]):
                t.append(int(p[4]) / rate)
                q.append([last.get(m, 0.0) for m in MOTORS])
    t, q = np.array(t), np.array(q)
    o = np.argsort(t, kind="stable")
    keep = np.r_[np.diff(t[o]) > 0, True]
    return Readings(t[o][keep], q[o][keep])


def read_still(path) -> np.ndarray:
    """(6,) the arm's readings while it stands: the last values of femto_record's joints.txt."""
    with open(path, encoding="utf-8") as f:
        last = {int(p[0]): float(p[2]) for p in map(str.split, f) if len(p) >= 5 and p[0].isdigit() and p[1] in ("yes", "no")}
    return np.array([last.get(m, 0.0) for m in MOTORS])


def read_index(path) -> tuple:
    with open(path, encoding="utf-8") as f:
        rows = [r for r in csv.DictReader(f) if r["file"]]
    d = os.path.dirname(path)
    return {c: np.array([int(r[c]) for r in rows], np.int64) for c in STAMPS}, [os.path.join(d, r["file"]) for r in rows]


def read_camera_log(path) -> tuple:
    d = os.path.join(os.path.dirname(path), "camera")
    with open(path, encoding="utf-8") as f:
        rows = [p for p in (line.rstrip("\n").split("|") for line in f) if p[0] == "VF" and p[3]]
    src = [(os.path.join(d, n + ".frames"), int(a), int(b)) for n, a, b in (p[5].split(":") for p in rows)]
    return {"arrival_ns": np.array([int(p[1]) for p in rows]), "seq": np.array([int(p[2]) for p in rows]), "sensed_ns": np.array([int(p[3]) for p in rows])}, src


def file_time(stamps, clock) -> np.ndarray:
    """Seconds as the scan works them out from a picture's stamps (teleop_recon/recording.py)."""
    if clock == "camerahost_sensed_ns":
        return stamps["sensed_ns"] / 1e9
    return (stamps[clock] * 1000 - (stamps["host_realtime_ns"] - stamps["host_mono_ns"])) / 1e9


def arm_depth_stamps(index, like) -> tuple:
    """The arm camera's stamps moved so that its first picture arrives with ``like``'s first."""
    s, src = read_index(index)
    wall = (s["host_realtime_ns"] - s["host_mono_ns"])
    by = like["host_mono_ns"][0] - s["host_mono_ns"][0]
    now = wall - wall[0] + like["host_realtime_ns"][0] - like["host_mono_ns"][0]
    system = s["system_ts_us"] + (by + now - wall) // 1000
    mono = s["host_mono_ns"] + by
    return {"device_ts_us": system, "system_ts_us": system, "global_ts_us": 0 * system, "host_mono_ns": mono, "host_realtime_ns": mono + now}, src


def real_timeline(errors, seed, sweep="real-20261220", arm_depth=True, thin=1, shift=True, root=None, arm_index=None, again="") -> dict:
    """{(recording, camera): Stream}. thin: every n-th picture only. shift: move each Femto's clock by a random part of
    its period, one for each recording, so that scenes differ in what the arm did between two pictures.
    again: the name of a later recording of the same scene, whose clocks stand elsewhere."""
    if sweep not in SWEEPS:
        raise ValueError(f"no sweep {sweep!r} ({', '.join(SWEEPS)})")
    names, root = SWEEPS[sweep], root or os.environ["DATA"]
    rec = {k: os.path.join(root, "rec", names[k]) for k in recordings(sweep)}
    logs = {t: read_joints(os.path.join(root, t, "robothost.jlog")) for _, t in takes(sweep).values()}
    log = {r: logs[t] for r, (_, t) in takes(sweep).items()}
    log["take"] = log["sweep"]
    still = read_still(os.path.join(rec["still"], "joints.txt")) if "still" in rec else None
    cameras, raw = numbers()["cameras"], {}
    for r, folder in rec.items():
        for side in ("left", "right"):
            by = int(rng(seed, f"clock {again}{r} {side}").integers(PERIOD_US)) if shift else 0
            for s in ("depth", "color"):
                stamps, src = read_index(os.path.join(folder, side, f"index_{s}.csv"))
                raw[r, f"{side}_{s}"] = {c: v + by * (1000 if c.endswith("_ns") else 1) for c, v in stamps.items()}, src
        if names.get("front"):
            for s in ("depth", "color") if arm_depth else ("color",):
                raw[r, f"arm_{s}"] = read_index(os.path.join(folder, "front", f"index_{s}.csv"))
    if arm_depth and not names.get("front"):
        index = arm_index or os.path.join(os.environ["SETS"], "real", ARM_DEPTH)
        raw["sweep", "arm_depth"] = arm_depth_stamps(index, raw["sweep", "left_depth"][0])
    if not names.get("front"):
        raw["take", "arm_color"] = read_camera_log(os.path.join(root, takes(sweep)["sweep"][1], "camera.jlog"))
    out = {}
    for (r, cam), (stamps, src) in raw.items():
        body, s = cam.split("_")
        clock, told = cameras[body]["front_time" if r != "take" and cam == "arm_color" else "time"][s]
        joints = log[r]
        t = file_time(stamps, clock)
        o = np.argsort(t, kind="stable")
        o = o[np.r_[True, np.diff(t[o]) > 0]]
        seen = t + told  # when the scan thinks it was
        if r != "still":
            o = o[(seen[o] >= joints.t[0] - MARGIN_S) & (seen[o] <= joints.t[-1] + MARGIN_S)]
        o = o[::thin]
        true = seen[o] + errors.clock_s[cam]
        q = np.repeat(still[None], len(o), 0) if r == "still" else joints(true)
        q = q + errors.joint_offsets + errors.play_at(true, None if r == "still" else joints)
        out[r, cam] = Stream(r, cam, true, q, {c: v[o] for c, v in stamps.items()}, [src[i] for i in o])
    return dict(sorted(out.items(), key=lambda kv: ((*RECORDINGS, "take").index(kv[0][0]), STREAMS.index(kv[0][1]))))
