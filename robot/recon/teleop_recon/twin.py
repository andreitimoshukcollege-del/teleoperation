"""The Isaac twin's view takes as build input (ADR 0038 V; robot/isaac's frame recording).

A twin take is a folder with isaac.jlog and isaac/<camera>.<rgb|depth|mask>.frames sidecars. What the build reads:
- CM|id|w|h|fx|fy|cx|cy|near|far|px|py|pz|qw|qx|qy|qz|mount|streams|poseFrame: the take's cameras. poseFrame "base"
  puts the pose in base_link; "mount" puts it on the link named by mount (wrist_link for the wrist camera).
- VW|change|camera|w|h|fx|fy|cx|cy|near|far|px..qz|streams|mode|draw|gain|motion|broken: an extra view (in base_link).
  The last record per view counts, and only the frames after it; moving or broken views are left out.
- VF|t|frame|stateSensed|flags|stream:offset:length;...: one rendered frame per record, at the joint state sensed at
  stateSensed (CLOCK_MONOTONIC ticks, the header's rate).
- VQ|frame|stateSensed|joint:value;...: the joints the frame was posed at, by URDF joint name (exact, so the robot is
  masked out with the pose it was drawn in).

Poses are in USD's camera convention (-z forward, +y up): OpenCV's R is R_usd @ diag(1, -1, -1). Isaac's principal point
counts pixel centres at u + 0.5, so OpenCV's is (cx - 0.5, cy - 0.5); there is no distortion. Depth is a uint16 PNG in
mm, planar z, the same pose and intrinsics as the colour.

twin_calib() writes a teleop-recon-calib file (CALIBRATION.md v1) from the take's own camera records: the twin's ground
truth, so its checks are not run and pass is true. load_twin_frames() gives the build its CamFrames.
"""
import json
import os
from datetime import datetime, timezone

import numpy as np

from .calib_io import Intr, stream_dict
from .geom import quat_R
from .recording import Stream, take_wall_off
from .urdf import SLOT_OF_JOINT

USD_TO_CV = np.diag([1.0, -1.0, -1.0])
ROBOT = "jetrover-isaac"


def is_twin_take(path):
    return os.path.exists(os.path.join(path, "isaac.jlog"))


def _pose(vals):
    p, q = np.array(vals[:3], float), np.array(vals[3:7], float)
    T = np.eye(4)
    T[:3, :3] = quat_R(q / np.linalg.norm(q)) @ USD_TO_CV
    T[:3, 3] = p
    return T


def parse_take(take):
    """{tps, cameras: {id: dict(w, h, K (fx, fy, cx, cy) OpenCV, T (4x4 OpenCV), link or None, streams, after (line
    number the camera's frames start after))}, frames: [(line, stateSensed ticks, {stream: (offset, length)})],
    q: {stateSensed ticks: (6,) slot order}, skipped: [notes]}."""
    cams, frames, q, skipped = {}, [], {}, []
    with open(os.path.join(take, "isaac.jlog"), encoding="utf-8") as f:
        head = f.readline().rstrip("\n").split("|")
        tps = float(head[3])
        for n, line in enumerate(f, 1):
            p = line.rstrip("\n").split("|")
            tag = p[0]
            if tag in ("CM", "VW"):
                a = p[1:] if tag == "CM" else p[2:]
                cid = a[0]
                w, h = int(a[1]), int(a[2])
                fx, fy, cx, cy = (float(x) for x in a[3:7])
                T = _pose(a[9:16])
                if tag == "CM":
                    streams, frame = a[17].split(";"), (a[18] if len(a) > 18 else "base")
                    link = a[16] if frame == "mount" else None
                    if frame not in ("base", "mount") or (frame == "mount" and not a[16]):
                        skipped.append(f"camera {cid}: pose frame {frame!r} with mount {a[16]!r}")
                        cams.pop(cid, None)
                        continue
                else:
                    streams, mode, broken = a[16].split(";"), a[17], (a[21] if len(a) > 21 else "")
                    link = None
                    if mode == "moving" or broken:
                        skipped.append(f"view {cid}: mode {mode}" + (f", broken {broken}" if broken else ""))
                        cams.pop(cid, None)
                        continue
                cams[cid] = dict(w=w, h=h, K=(fx, fy, cx - 0.5, cy - 0.5), T=T, link=link, streams=streams, after=n,
                                 record=tag)
            elif tag == "VF":
                parts = {}
                for item in p[5].split(";"):
                    if item:
                        name, off, ln = item.rsplit(":", 2)
                        parts[name] = (int(off), int(ln))
                if p[3]:
                    frames.append((n, int(p[3]), parts))
            elif tag == "VQ":
                v = np.zeros(6)
                for item in p[3].split(";"):
                    if item:
                        name, val = item.split(":")
                        if name in SLOT_OF_JOINT:
                            v[SLOT_OF_JOINT[name]] = float(val)
                if p[2]:
                    q[int(p[2])] = v
    return dict(tps=tps, cameras=cams, frames=frames, q=q, skipped=skipped)


def twin_calib(take, cameras=None):
    """teleop-recon-calib v1 dict from a twin take's camera records (every camera with rgb, depth with it if
    recorded)."""
    T = parse_take(take)
    out = {}
    for cid, c in T["cameras"].items():
        if (cameras and cid not in cameras) or "rgb" not in c["streams"]:
            continue
        intr = Intr(K=list(c["K"]), dist=np.zeros(8), w=c["w"], h=c["h"])
        pose = ({"frame": "link", "link": c["link"], "T_link_cam": c["T"].tolist()} if c["link"]
                else {"frame": "base", "T_base_cam": c["T"].tolist()})
        st = {"color": stream_dict(intr, pose, "host_mono_ns", 0.0)}
        if "depth" in c["streams"]:
            st["depth"] = stream_dict(intr, pose, "host_mono_ns", 0.0)
        out[cid] = {"kind": "twin", "serial": "", "T_color_depth": np.eye(4).tolist(), "streams": st,
                    "checks": {}, "source": f"isaac.jlog {c['record']}"}
    if not out:
        raise ValueError(f"{take}: no cameras with colour in isaac.jlog")
    return {"format": "teleop-recon-calib", "version": 1,
            "created_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"), "robot": ROBOT, "pass": True,
            "joint_offsets_deg": {}, "cameras": out,
            "source": {"take": os.path.abspath(take)},
            "notes": ["the Isaac twin's own camera records (ground truth): no fit and no checks"]
                     + [f"left out: {s}" for s in T["skipped"]]}


def write_twin_calib(take, out, cameras=None):
    C = twin_calib(take, cameras)
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    with open(out, "w") as f:
        json.dump(C, f, indent=1)
    return C


class TwinJoints:
    """The joints each frame was posed at (VQ), by stateSensed; the Joints interface (t s, q (n, 6) slot order)."""

    def __init__(self, qmap, tps):
        ks = sorted(qmap)
        if len(ks) < 2:
            raise ValueError("fewer than two VQ records")
        self.t = np.array(ks, float) / tps
        self.q = np.stack([qmap[k] for k in ks])

    def __call__(self, t):
        t = np.atleast_1d(np.asarray(t, float))
        return np.stack([np.interp(t, self.t, self.q[:, j]) for j in range(self.q.shape[1])], 1)

    def covered(self, t, margin=0.0):
        t = np.asarray(t, float)
        return (t >= self.t[0] - margin) & (t <= self.t[-1] + margin)

    def speed(self, t, dt=0.1):
        return np.abs(self(np.asarray(t) + dt / 2) - self(np.asarray(t) - dt / 2)).max(1) / dt


def load_twin_frames(take, rig, cameras=None, log=print):
    """[CamFrames] for the rig's cameras in a twin take. Frame time = the stateSensed the frame was posed at."""
    from .inputs import CamFrames, ColorRect
    from .depth import DepthRect
    T = parse_take(take)
    J = TwinJoints(T["q"], T["tps"])
    wall = take_wall_off(take, T["tps"])
    side = os.path.join(take, "isaac")
    out = []
    for cam in rig.cameras.values():
        if cameras and cam.id not in cameras:
            continue
        c = T["cameras"].get(cam.id)
        if c is None:
            log(f"  {os.path.basename(take)}: no frames for camera {cam.id}")
            continue
        streams = {}
        for s, key in (("depth", "depth"), ("color", "rgb")):
            if s == "depth" and cam.depth is None:
                continue
            path = os.path.join(side, f"{cam.id}.{key}.frames")
            ts, paths = [], []
            for n, ss, parts in T["frames"]:
                if n > c["after"] and f"{cam.id}.{key}" in parts and ss in T["q"]:
                    off, ln = parts[f"{cam.id}.{key}"]
                    ts.append(ss / T["tps"])
                    paths.append((path, off, ln))
            st = Stream(ts, paths, wall)
            keep = np.r_[True, np.diff(st.t) > 0] if len(st) else np.zeros(0, bool)
            streams[s] = st.subset(np.flatnonzero(keep))
        sd, sc = streams.get("depth", Stream([], [])), streams["color"]
        if not len(sd) and not len(sc):
            log(f"  {os.path.basename(take)}: no frames for camera {cam.id}")
            continue
        cf = CamFrames(rec=take, cam=cam, dir=side, depth_t=sd.t, depth_paths=sd.paths, color_t=sc.t,
                       color_paths=sc.paths, qd=J(sd.t) if len(sd) else np.zeros((0, 6)),
                       qc=J(sc.t) if len(sc) else np.zeros((0, 6)), soft_filter_on=True, joints=J,
                       jlog=os.path.join(take, "isaac.jlog"), color_source="twin",
                       notes=["Isaac twin frames, posed at their VQ joints"], wall_off_depth=sd.wall_off,
                       wall_off_color=sc.wall_off)
        cf.t_color_used = 0.0
        cf.interferes = False
        if len(sd):
            cf.rect = DepthRect(cam.depth, cam.kind)
        cf.crect = ColorRect(cam.color)
        out.append(cf)
        log(f"  {cf.name}: {len(sd)} depth, {len(sc)} colour frames (twin), joints VQ")
    return out
