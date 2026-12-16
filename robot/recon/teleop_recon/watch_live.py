"""Scene watch, the live source (docs/recon-scan-watch.md "Live"): the fixed Femtos' colour through CameraHost's observer
role (watch_camwire), the arm's joints through RobotHost's joint observer port (recon_wire.JointObserver, Delivery's).

Times are this PC's time.monotonic() at arrival, for frames and joints alike. A frame is handed on ``hold_s`` after it
arrived, so the joint readings just after it (MASK_OFFSETS_S) are in when it is masked.
"""
from __future__ import annotations

import bisect
import threading
import time
from collections import deque

import numpy as np

from .watch_camwire import CameraObserver, DEFAULT_PORTS
from .watch_sources import Frame, JointTick, MASK_OFFSETS_S


class JointFeed:
    """RobotHost's joint observer on a thread: readings (urdf.MOTORS order, missing motors 0) kept for keep_s."""

    def __init__(self, host, port=6010, rate_hz=10, keep_s=10.0, log=print):
        from .recon_wire import JointObserver
        from .urdf import MOTORS
        self.motors = MOTORS
        self.obs = JointObserver(host, port, rate_hz)
        self.keep_s, self.log = keep_s, log
        self.lock = threading.Lock()
        self.t, self.q = deque(), deque()
        self.fresh = deque()
        self.error = None
        self.stop = threading.Event()
        self.th = threading.Thread(target=self._run, name="watch-joints", daemon=True)
        self.th.start()

    def _run(self):
        from .recon_wire import ObserverError
        try:
            for f in self.obs.frames():
                if self.stop.is_set():
                    break
                vals = {m: v for m, v, _ in f["joints"]}
                q = np.array([vals.get(m, 0.0) for m in self.motors], float)
                t = f["recv_s"]
                with self.lock:
                    self.t.append(t)
                    self.q.append(q)
                    self.fresh.append((t, q))
                    while self.t and t - self.t[0] > self.keep_s:
                        self.t.popleft()
                        self.q.popleft()
        except ObserverError as e:
            self.error = str(e)
        except OSError as e:
            if not self.stop.is_set():
                self.error = f"joint observer: {e}"

    def take_fresh(self):
        with self.lock:
            out = list(self.fresh)
            self.fresh.clear()
        return out

    def at(self, times):
        """(len(times), 6) readings at those times (linear between readings, held at the ends), or None if none."""
        with self.lock:
            if not self.t:
                return None
            ts, qs = list(self.t), np.array(self.q)
        out = []
        for t in times:
            i = bisect.bisect_left(ts, t)
            if i <= 0:
                out.append(qs[0])
            elif i >= len(ts):
                out.append(qs[-1])
            else:
                a = (t - ts[i - 1]) / max(ts[i] - ts[i - 1], 1e-9)
                out.append(qs[i - 1] * (1 - a) + qs[i] * a)
        return np.array(out)

    def close(self):
        self.stop.set()
        self.obs.close()
        self.th.join(timeout=2)


class LiveSource:
    """Frames of the fixed cameras and joint ticks, as they come. Raises SystemExit when the joint observer fails
    (a refusal, or no frames: an old RobotHost), since without joints nothing can mask the arm. Yields None after
    ``idle_every_s`` with nothing to yield, so the caller ticks through silence."""

    def __init__(self, host, cameras=None, max_fps=2, joint_port=6010, joints=True, hold_s=0.25,
                 cam_silent_s=10.0, idle_every_s=0.5, log=print):
        ports = dict(DEFAULT_PORTS)
        ports.update(cameras or {})
        self.log, self.hold_s, self.cam_silent_s = log, hold_s, cam_silent_s
        self.cams = {cid: CameraObserver(host, p, max_fps=max_fps) for cid, p in ports.items()}
        self.joints = JointFeed(host, joint_port, log=log) if joints else None
        self.pending = deque()           # (t, cam, jpeg)
        self.silent = {cid: False for cid in self.cams}
        self.stop = False
        self.idle_every_s, self.last_yield = idle_every_s, time.monotonic()

    def __iter__(self):
        import cv2
        while not self.stop:
            now = time.monotonic()
            if self.joints is not None:
                if self.joints.error:
                    raise SystemExit(f"watch: {self.joints.error}")
                for t, q in self.joints.take_fresh():
                    self.last_yield = time.monotonic()
                    yield JointTick(t, q)
            got = False
            for cid, ob in self.cams.items():
                r = ob.poll(now)
                if r is not None:
                    _stamp, jpeg, t = r
                    self.pending.append((t, cid, jpeg))
                    got = True
                    if self.silent[cid]:
                        self.log(f"[watch] {cid} Femto streams again")
                        self.silent[cid] = False
                elif not self.silent[cid] and ob.silent_for(now) > self.cam_silent_s:
                    self.silent[cid] = True
                    self.log(f"[watch] no frames from the {cid} Femto for {self.cam_silent_s:.0f} s "
                             "(its sender stopped, a scan running, or CameraHost down)")
            while self.pending and now - self.pending[0][0] >= self.hold_s:
                t, cid, jpeg = self.pending.popleft()
                bgr = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
                if bgr is None:
                    continue
                qs = self.joints.at(t + np.asarray(MASK_OFFSETS_S)) if self.joints is not None else None
                self.last_yield = time.monotonic()
                yield Frame(t, cid, bgr[:, :, ::-1].copy(), qs, "live")
            if not got:
                time.sleep(0.02)
                if time.monotonic() - self.last_yield >= self.idle_every_s:
                    self.last_yield = time.monotonic()
                    yield None  # nothing came: the caller still ticks (watch.json's heartbeat while all is silent)

    def close(self):
        self.stop = True
        for ob in self.cams.values():
            ob.close()
        if self.joints is not None:
            self.joints.close()
