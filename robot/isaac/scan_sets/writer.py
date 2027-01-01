"""The files of a recording: the scan (``robot/recon``) must read them as it reads the robot's.

    rec/<stamp>-scan-still, -scan-sweep   left/ right/ (front/: the arm camera's depth) as femto_record writes them
    takes/<stamp>-take001                 the real joint log, and the arm's colour in CameraHost's frames file
                                          (3 December: three sweeps, a take each, and the arm's colour in front/ as well)
    calib.json                            what the scan is told of the cameras: the true ones @ ``errors``
    truth/frames.npz                      each picture's true time, camera pose and joints; the scan never reads it

``put`` keeps nothing in memory, so several processes may each write their share; one of them calls ``close``. What
comes from the real logs is copied line by line: they also hold addresses, and those stay out.
"""

from __future__ import annotations

import csv
import hashlib
import io
import json
import os
import struct
import time
from datetime import datetime, timedelta

import numpy as np

from .rig import HERE, camera_poses, numbers
from .timeline import MOTORS, STAMPS, SWEEPS, read_still, recordings, takes

URDF = os.path.normpath(os.path.join(HERE, "..", "..", "jetrover", "urdf", "jetrover.urdf"))
FOLDER = {"left": "left", "right": "right", "arm": "front"}
SERIAL = {"left": "sim-left", "right": "sim-right", "arm": "sim-arm"}
FRAMES_HEAD = b"TFRM\x01\x00\x00\x00"


def _json(path, value) -> None:
    with open(path, "w", encoding="utf-8") as f:
        json.dump(value, f, indent=1)
        f.write("\n")


def encode(picture, tables=None) -> bytes:
    """PNG of depth (fast rather than small), JPEG of colour: a Femto's own is Pillow's quality 75 with 4:2:2; the arm
    camera's has tables of its own."""
    from PIL import Image

    b = io.BytesIO()
    if picture.dtype == np.uint16:
        Image.fromarray(picture).save(b, "PNG", compress_level=1)
    elif tables:
        Image.fromarray(picture).save(b, "JPEG", qtables=tables, subsampling="4:2:2")
    else:
        Image.fromarray(picture).save(b, "JPEG", quality=75, subsampling="4:2:2")
    return b.getvalue()


class Writer:
    def __init__(self, folder, rig, timeline, errors, femto_mode="nfov_unbinned", sweep="real-20261220", root=None, only=None, made=None):
        """only: the recordings to write, without the takes; calib.json tells of all cameras all the same.
        made: when the recording is made (Unix seconds, default now): its newest picture is dated so, not by the real sweep's day
        (the calibration keeps that day: a table recorded again has the same one)."""
        self.whole, timeline = timeline, {k: s for k, s in timeline.items() if only is None or k[0] in only}
        self.folder, self.rig, self.timeline, self.errors, self.mode = folder, rig, timeline, errors, femto_mode
        self.names, self.root, self.numbers = SWEEPS[sweep], root or os.environ["DATA"], numbers()
        self.recordings, self.takes, self.only = [r for r in recordings(sweep) if only is None or r in only], takes(sweep), only
        self.take = os.path.join("takes", self.takes["sweep"][0])
        newest = max(int(s.stamps["host_realtime_ns"].max()) for s in timeline.values() if "host_realtime_ns" in s.stamps)
        self.later_s = int(time.time() if made is None else made) - -(-newest // 10**9)    # whole seconds: every clock keeps its fraction
        self.started = (datetime.fromisoformat(self.names["started"].replace("Z", "+00:00")) + timedelta(seconds=self.later_s)).strftime("%Y-%m-%dT%H:%M:%SZ")
        for r, cam in timeline:
            os.makedirs(os.path.dirname(os.path.join(folder, self._path(r, cam, 0))), exist_ok=True)

    def _path(self, recording, camera, k) -> str:
        body, s = camera.split("_")
        if recording == "take":  # single pictures until close() joins them
            return f"{self.take}/camera/parts/{k:06d}.jpg"
        return f"rec/{self.names[recording]}/{FOLDER[body]}/{s}/{k:06d}.{'png' if s == 'depth' else 'jpg'}"

    def put(self, recording, camera, k, picture) -> None:
        """Write picture k of a stream. Depth: uint16 (h, w), what the sensor gives in mm, 0 = none. Colour: uint8
        (h, w, 3) RGB, as the sensor gives it (its lens distortion included)."""
        w, h = self.rig[camera].size
        want = ((h, w), np.uint16) if camera.endswith("depth") else ((h, w, 3), np.uint8)
        if (picture.shape, picture.dtype) != want:
            raise ValueError(f"{recording} {camera} {k}: {picture.shape} {picture.dtype}, not {want[0]} {want[1].__name__}")
        self.put_bytes(recording, camera, k, encode(picture, self.numbers["jpeg_arm"] if camera == "arm_color" else None))

    def put_bytes(self, recording, camera, k, data) -> None:
        """Write picture k, already encoded."""
        if not 0 <= k < len(self.timeline[recording, camera].t):
            raise IndexError(f"{recording} {camera} has no picture {k}")
        p = os.path.join(self.folder, self._path(recording, camera, k))
        with open(p + ".tmp", "wb") as f:
            f.write(data)
        os.replace(p + ".tmp", p)  # a stopped run leaves no half picture

    def put_ir(self, recording, camera, k, picture) -> None:
        """The infrared picture taken with depth picture k: uint16 (h, w) counts. femto_record keeps every 5th; the scan reads none."""
        w, h = self.rig[camera].size
        if (picture.shape, picture.dtype) != ((h, w), np.uint16):
            raise ValueError(f"{recording} {camera} {k}: infrared {picture.shape} {picture.dtype}")
        p = os.path.join(self.folder, os.path.dirname(os.path.dirname(self._path(recording, camera, k))), "ir", f"{k:06d}.png")
        os.makedirs(os.path.dirname(p), exist_ok=True)
        with open(p, "wb") as f:
            f.write(encode(picture))

    def close(self) -> dict:
        """Every other file. Raises when a picture is missing. {"pictures": how many, "bytes": the folder's size}"""
        sizes = {}
        for (r, cam), s in self.timeline.items():
            paths = [os.path.join(self.folder, self._path(r, cam, k)) for k in range(len(s.t))]
            missing = [k for k, p in enumerate(paths) if not os.path.exists(p)]
            if missing:
                raise FileNotFoundError(f"{r} {cam}: {len(missing)} of {len(paths)} pictures missing, the first is {missing[0]}")
            sizes[r, cam] = [os.path.getsize(p) for p in paths]
        for r in self.recordings:
            self._recording(r, sizes)
        for name, folder in dict.fromkeys(self.takes.values()) if self.only is None else ():
            self._take(name, folder)
        self._frames(sizes)
        _json(os.path.join(self.folder, "calib.json"), self.calib())
        self._truth()
        total = sum(os.path.getsize(os.path.join(d, f)) for d, _, fs in os.walk(self.folder) for f in fs)
        return {"pictures": sum(map(len, sizes.values())), "bytes": total}

    def _stamps(self, s):
        """A stream's rows of STAMPS, dated ``made``. The scan takes a camera's clock less (realtime - monotonic), so all clocks but the
        monotonic one, which the joint log shares, move together. A clock that stands at 0 isn't there."""
        ticks = {"host_mono_ns": 0, "host_realtime_ns": 10**9}
        return zip(*((s.stamps[c] + (s.stamps[c] != 0) * self.later_s * ticks.get(c, 10**6)).tolist() for c in STAMPS))

    def _recording(self, r, sizes) -> None:
        folder = os.path.join(self.folder, "rec", self.names[r])
        for (rec, cam), s in self.timeline.items():
            if rec != r:
                continue
            body, stream = cam.split("_")
            (w, h), d = self.rig[cam].size, os.path.join(folder, FOLDER[body])
            with open(os.path.join(d, f"index_{stream}.csv"), "w", encoding="utf-8", newline="") as f:
                out = csv.writer(f, lineterminator="\n")
                out.writerow(["seq", "sdk_index", *STAMPS, "bytes", "file", "note"])
                for k, stamps in enumerate(self._stamps(s)):
                    size = w * h * 2 if stream == "depth" else sizes[r, cam][k]
                    out.writerow([k, k, *stamps, size, f"{stream}/{k:06d}.{'png' if stream == 'depth' else 'jpg'}", ""])
            if stream == "depth" and os.path.isdir(os.path.join(d, "ir")):
                with open(os.path.join(d, "index_ir.csv"), "w", encoding="utf-8", newline="") as f:
                    out = csv.writer(f, lineterminator="\n")
                    out.writerow(["seq", "sdk_index", *STAMPS, "bytes", "file", "note"])
                    for k, stamps in enumerate(self._stamps(s)):
                        there = os.path.exists(os.path.join(d, "ir", f"{k:06d}.png"))
                        out.writerow([k, k, *stamps, w * h * 2, f"ir/{k:06d}.png" if there else "", "" if there else "ir-every"])
        for body in ("left", "right", "arm"):
            cams = {n.split("_")[1]: c for n, c in self.rig.items() if n.startswith(body) and (r, n) in self.timeline}
            if cams:
                # the soft filter as those cameras had it: off on the Femtos (the build then runs its own), on in the arm's
                _json(os.path.join(folder, FOLDER[body], "calibration.json"), {
                    "serial": SERIAL[body], "label": FOLDER[body], "kind": "dabai" if body == "arm" else "femto-bolt", "simulated": True,
                    "depth_mode": {"name": "device" if body == "arm" else self.mode}, "properties": {"depth_soft_filter": body == "arm"},
                    "streams": {n: {"width": c.size[0], "height": c.size[1], "fps": 5,
                                    "intrinsic": dict(zip(("fx", "fy", "cx", "cy"), self._K(c)), width=c.size[0], height=c.size[1]),
                                    "distortion": dict(zip(("k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6"), c.dist.tolist()))} for n, c in cams.items()}})
        bodies = {FOLDER[n.split("_")[0]]: {"serial": SERIAL[n.split("_")[0]]} for rec, n in self.timeline if rec == r}
        _json(os.path.join(folder, "summary.json"), {"fps": 5, "depth_mode": self.mode, "soft_filter": "keep", "simulated": True, "cameras": bodies})
        if r == "still":
            q = read_still(os.path.join(self.root, "rec", self.names[r], "joints.txt"))
            with open(os.path.join(folder, "joints.txt"), "w", encoding="utf-8") as f:
                f.write(" motor   sensed      last       min       max\n")
                f.writelines(f"{m:6d}      yes {v:9.4f} {v:9.4f} {v:9.4f}\n" for m, v in zip(MOTORS, q))

    def _take(self, name, folder) -> None:
        src, dst = os.path.join(self.root, folder), os.path.join(self.folder, "takes", name)
        os.makedirs(dst, exist_ok=True)
        with open(os.path.join(src, "robothost.jlog"), encoding="utf-8") as f, open(os.path.join(dst, "robothost.jlog"), "w", encoding="utf-8") as out:
            # The scan sets the wall clock by the first record's time; that is an RI line in the real log.
            out.writelines(line for k, line in enumerate(f) if k == 0 or line.startswith(("FR|", "RI|")))
        with open(os.path.join(src, "robot-profile.json"), "rb") as f, open(os.path.join(dst, "robot-profile.json"), "wb") as out:
            out.write(f.read())
        _json(os.path.join(dst, "session.json"), {"format": "jetrover-session", "version": 1, "id": name, "source": "robot", "label": "scenario-recon-scan",
                                                  "startedUtc": self.started, "notes": "simulated recording: the joint log of a real take, made-up pictures"})

    def _frames(self, sizes) -> None:
        """The arm's colour pictures joined to CameraHost's file; nothing where they stand in front/."""
        s, dst = self.timeline.get(("take", "arm_color")), os.path.join(self.folder, self.take)
        if s is None:
            return
        w, h = self.rig["arm_color"].size
        lines = [f"JSES|1|camera|1000000000|CLOCK_MONOTONIC|{os.path.basename(self.take)}", f"CM|front|{w}|{h}"]
        digest, at, parts = hashlib.sha256(FRAMES_HEAD), len(FRAMES_HEAD), [os.path.join(self.folder, self._path("take", "arm_color", k)) for k in range(len(s.t))]
        with open(os.path.join(dst, "camera", "front.rgb.frames"), "wb") as out:
            out.write(FRAMES_HEAD)
            for p, n, arrival, seq, sensed in zip(parts, sizes["take", "arm_color"], *(s.stamps[c].tolist() for c in ("arrival_ns", "seq", "sensed_ns"))):
                with open(p, "rb") as f:
                    data = struct.pack("<I", n) + f.read()
                out.write(data)
                digest.update(data)
                lines.append(f"VF|{arrival}|{seq}|{sensed}||front.rgb:{at + 4}:{n}")
                at += len(data)
        lines.append(f"FS|camera/front.rgb.frames|{at}|{digest.hexdigest()}")
        text = "\n".join(lines) + "\n"
        with open(os.path.join(dst, "camera.jlog"), "w", encoding="utf-8") as f:
            f.write(text + f"END|{len(lines) - 1}|0|{hashlib.sha256(text.encode()).hexdigest()}\n")
        for p in parts:
            os.remove(p)
        os.rmdir(os.path.dirname(parts[0]))

    @staticmethod
    def _K(c) -> list:
        return [float(c.K[0, 0]), float(c.K[1, 1]), float(c.K[0, 2]), float(c.K[1, 2])]

    def calib(self) -> dict:
        """What the scan is told, in the form of the robot's calibration file."""
        told, arm = self.errors.told(self.rig), self.errors.told_arm
        offsets = arm["joint_offsets_deg"] if arm else [0.0] * len(MOTORS)

        def stream(cam, told_time):
            c = self.rig[cam]
            T = told[cam].tolist()
            pose = {"frame": "base", "T_base_cam": T} if c.parent == "base" else {"frame": "link", "link": c.parent, "T_link_cam": T}
            d = {"width": c.size[0], "height": c.size[1], "K": self._K(c), "distortion": {"model": "opencv8", "coeffs": c.dist.tolist()},
                 "pose": pose, "time": {"clock": told_time[0], "offset_s": told_time[1]}}
            s, a = arm["bias"] if arm and cam == "arm_depth" else c.bias
            return {**d, "depth_bias": {"s": s, "a_m": a}} if cam.endswith("depth") else d

        cameras, front = {}, any(r != "take" and cam == "arm_color" for r, cam in self.whole)
        for body, name in (("left", "left"), ("right", "right"), ("arm", "wrist")):
            n = self.numbers["cameras"][body]
            has = [s for s in ("color", "depth") if any(cam == f"{body}_{s}" for _, cam in self.whole)]
            px = self.errors.outline_px.get(body)
            checks = {"arm_outline_px": {"value": px, "threshold": 3.0, "compare": "<=", "unit": "px", "pass": px <= 3.0}} if px else {}
            cameras[name] = {"kind": "wrist" if body == "arm" else "femto", "serial": SERIAL[body], "streams": {s: stream(f"{body}_{s}", n["front_time" if front and (body, s) == ("arm", "color") else "time"][s]) for s in has},
                             "T_color_depth": (arm if arm and body == "arm" else n)["T_color_depth"], "checks": checks, "fit": {"method": "simulated"}}
        with open(URDF, "rb") as f:
            urdf = hashlib.sha256(f.read()).hexdigest()
        return {"format": "teleop-recon-calib", "version": 1, "created_utc": self.names["started"], "robot": "jetrover", "urdf_sha256": urdf,
                "joint_offsets_deg": {str(m): x for m, x in zip(MOTORS, offsets)}, "cameras": cameras, "source": {"simulated": True}, "pass": True}

    def _truth(self) -> None:
        out = {}
        for body in ("left", "right", "arm"):
            for s in ("depth", "color"):
                cam = f"{body}_{s}"
                streams = [(r, x) for (r, c), x in self.timeline.items() if c == cam]
                if not streams:
                    continue
                frames = f"{self.take}/camera/front.rgb.frames#{{}}"
                names = [frames.format(k) if r == "take" else self._path(r, cam, k) for r, x in streams for k in range(len(x.t))]
                q, key = np.concatenate([x.q for _, x in streams]), f"{FOLDER[body]}_{s}"
                out.update({f"{key}_name": np.array(names), f"{key}_t": np.concatenate([x.t for _, x in streams]),
                            f"{key}_T_base_cam": camera_poses(self.rig[cam], q), f"{key}_q": q})
        os.makedirs(os.path.join(self.folder, "truth"), exist_ok=True)
        np.savez_compressed(os.path.join(self.folder, "truth", "frames.npz"), **out)
