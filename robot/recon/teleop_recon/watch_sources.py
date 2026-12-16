"""Scene watch, the frame sources (docs/recon-scan-watch.md).

ReplaySource: recordings (femto_record folders, or Isaac twin takes) replayed one after another, in real time or as fast
as the detector goes. Each recording has its own clock (a recorder restart, a reboot), so the replay's time is the
recording's start (its folder's UTC stamp, else right after the previous one) plus the time since its first frame;
joint readings are looked up on the recording's own clock. LiveSource (watch_live.py): CameraHost observer streams and RobotHost's joint observer.

A source yields ``Frame``s: one camera's colour frame at time t (seconds, the source's own clock) with the joint
readings around t that mask the robot, and ``JointTick``s: joint readings for the policy's idle test.
"""
from __future__ import annotations

import calendar
import os
import re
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
    max_fps: drop frames to at most this rate per camera (the live observer gets 2 fps). gap_s: the pause put between
    recordings whose folder names carry no UTC stamp."""

    def __init__(self, recordings, rig, takes_root=None, jlogs=None, realtime=False, speed=1.0, max_fps=2.0,
                 gap_s=10.0, log=print, cameras=None):
        from .inputs import load_frames
        fixed = [cid for cid, c in rig.cameras.items() if c.fixed and (not cameras or cid in cameras)]
        self.items = []     # (t replay, cam, path, joints, t_col, rec, t local)
        self.recordings = list(recordings)
        self.starts = {}    # recording -> (replay time of its first frame, its first frame's local time)
        start0, end_prev = None, None
        for k, rec in enumerate(self.recordings):
            cfs = load_frames([rec], rig, [jlogs[k]] if jlogs else None, takes_root, fixed, log)
            rows = []
            for cf in cfs:
                if not cf.fixed or not len(cf.color_t):
                    continue
                tc = getattr(cf, "t_color_used", cf.cam.t_color)
                last = -1e9
                for i, t in enumerate(cf.color_t):
                    if max_fps and t - last < 1.0 / max_fps - 1e-3:
                        continue
                    last = t
                    rows.append((float(t), cf.cam.id, cf.color_paths[i], cf.joints, tc, rec))
            if not rows:
                continue
            first = min(r[0] for r in rows)
            utc = folder_utc(rec)
            if start0 is None:
                start0 = utc
            if utc is not None and start0 is not None and (end_prev is None or utc - start0 >= end_prev):
                off = utc - start0
            else:
                off = 0.0 if end_prev is None else end_prev + gap_s
            self.starts[rec] = (off, first)
            self.items += [(r[0] - first + off,) + r[1:] + (r[0],) for r in rows]
            end_prev = max(r[0] for r in rows) - first + off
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
        prev_t, prev_rec = None, None
        for t, cam, path, J, tc, rec, tl in self.items:
            if self.realtime:
                wait = (t - t0) / self.speed - (time.monotonic() - wall0)
                if wait > 0:
                    time.sleep(min(wait, 5.0))
            # joint ticks for the policy between frames (10 Hz, as the joint observer sends)
            if prev_t is not None and t - prev_t < 30.0 and rec == prev_rec:
                for tj in np.arange(prev_t + 0.1, t, 0.1):
                    yield JointTick(float(tj), J(np.array([tj - t + tl + tc]))[0])
            prev_t, prev_rec = t, rec
            rgb = read_color(path)
            if rgb is None:
                continue
            qs = J(tl + tc + np.asarray(MASK_OFFSETS_S))
            yield JointTick(t, qs[2])
            yield Frame(t, cam, rgb, qs, rec)


_UTC = re.compile(r"(\d{8}T\d{6})Z")


def folder_utc(path):
    """A recording folder's UTC stamp (its name starts <YYYYMMDD>T<HHMMSS>Z) as epoch seconds, or None."""
    m = _UTC.search(os.path.basename(os.path.normpath(path)))
    if not m:
        return None
    return float(calendar.timegm(time.strptime(m.group(1), "%Y%m%dT%H%M%S")))
