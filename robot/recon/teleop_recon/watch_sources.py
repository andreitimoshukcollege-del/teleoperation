"""Scene watch, the frame sources (docs/recon-scan-watch.md).

ReplaySource: recordings (femto_record folders, or Isaac twin takes) replayed in time order, in real time or as fast
as the detector goes. LiveSource (watch_live.py): CameraHost observer streams and RobotHost's joint observer.

A source yields ``Frame``s: one camera's colour frame at time t (seconds, the source's own clock) with the joint
readings around t that mask the robot, and ``JointTick``s: joint readings for the policy's idle test.
"""
from __future__ import annotations

import os
import time
from dataclasses import dataclass
from typing import Iterator, List, Optional

import numpy as np


@dataclass
class Frame:
    t: float
    cam: str
    rgb: np.ndarray               # raw colour, RGB uint8
    qs: Optional[np.ndarray]      # (n, 6) joint readings around t (urdf.MOTORS order), or None
    rec: str = ""


@dataclass
class JointTick:
    t: float
    q: np.ndarray                 # (6,)


# joint readings around a frame's time: the frame's stamp is uncertain by tens of ms, the arm keeps moving
MASK_OFFSETS_S = (-0.2, -0.1, 0.0, 0.1, 0.2)


class ReplaySource:
    """Recordings replayed through their fixed cameras' colour streams.

    recordings: folders (femto_record recordings with joints.txt or a take's robothost.jlog under takes_root, or
    twin takes); rig: calib_io.Rig. realtime: sleep so frames arrive at their recorded pace (scaled by speed).
    max_fps: drop frames to at most this rate per camera (the live observer gets 2 fps)."""

    def __init__(self, recordings, rig, takes_root=None, jlogs=None, realtime=False, speed=1.0, max_fps=2.0,
                 log=print):
        from .inputs import load_frames
        fixed = [cid for cid, c in rig.cameras.items() if c.fixed]
        self.items = []     # (t, cam, path, joints, t_col, rec)
        self.recordings = list(recordings)
        for k, rec in enumerate(self.recordings):
            cfs = load_frames([rec], rig, [jlogs[k]] if jlogs else None, takes_root, fixed, log)
            for cf in cfs:
                if not cf.fixed or not len(cf.color_t):
                    continue
                tc = getattr(cf, "t_color_used", cf.cam.t_color)
                last = -1e9
                for i, t in enumerate(cf.color_t):
                    if max_fps and t - last < 1.0 / max_fps - 1e-3:
                        continue
                    last = t
                    self.items.append((float(t), cf.cam.id, cf.color_paths[i], cf.joints, tc, rec))
        self.items.sort(key=lambda x: (x[0], x[1]))
        self.realtime, self.speed, self.log = realtime, speed, log
        if not self.items:
            raise ValueError("no fixed-camera colour frames in the recordings")

    @property
    def span(self):
        return self.items[0][0], self.items[-1][0]

    def __iter__(self) -> Iterator:
        from .recording import read_color
        wall0, t0 = time.monotonic(), self.items[0][0]
        prev_t = None
        for t, cam, path, J, tc, rec in self.items:
            if self.realtime:
                wait = (t - t0) / self.speed - (time.monotonic() - wall0)
                if wait > 0:
                    time.sleep(min(wait, 5.0))
            # joint ticks for the policy between frames (10 Hz, as the joint observer sends)
            if prev_t is not None and t - prev_t < 30.0:
                for tj in np.arange(prev_t + 0.1, t, 0.1):
                    yield JointTick(float(tj), J(np.array([tj + tc]))[0])
            prev_t = t
            rgb = read_color(path)
            if rgb is None:
                continue
            qs = J(t + tc + np.asarray(MASK_OFFSETS_S))
            yield JointTick(t, qs[2])
            yield Frame(t, cam, rgb, qs, rec)
