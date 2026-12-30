"""The finished parts of new things: the build itself, run beside the reports on the last seconds of pictures.

The pictures the loop has just seen are written as a small still, and the build makes a scan of it after the full scan before it
(``--pair-dir``, ``keep``): what is known is kept, only the rest is built. Of the result only what stands where a new thing was seen is
taken, each part in a scan file of its own beside the report. One build at a time; what stands there when it starts, it builds together.
"""
from __future__ import annotations

import csv
import hashlib
import json
import os
import shutil
import subprocess
import sys
import tempfile
import threading
import time
from collections import deque
from dataclasses import fields

import cv2
import numpy as np

from .. import scan_file
from ..urdf import MOTORS

LAST_S, LEAST = 8.1, 10     # the still: the pairs of the last so many seconds, at least so many
AGAIN = 30                  # ... and so many for the second and last try, when the first made nothing of it: the arm has moved on by then
COLOURS = 5                 # ... and so many of them with each camera's colours: the build reads none where it has fewer than three
OVER_M, OVER = 0.015, 0.5   # a part is of a new thing when this share of it is this near the thing's box
LONGEST_S = 180.0


def write_still(folder, pairs, eyes):
    """pairs: [[Shot, ...], ...] as recording.read_index and recording.Joints read them."""
    now, rows = time.time_ns() - time.monotonic_ns(), {}
    for n, shots in enumerate(pairs):
        for s in shots:
            cam = eyes.rig.cameras[s.cam]
            for kind, img, off in (("depth", s.depth, cam.t_depth), ("color", s.rgb, cam.t_color)):
                if img is not None:
                    name = f"{kind}/{n:04d}." + ("png" if kind == "depth" else "jpg")
                    os.makedirs(os.path.join(folder, s.cam, kind), exist_ok=True)
                    cv2.imwrite(os.path.join(folder, s.cam, name), img, [cv2.IMWRITE_PNG_COMPRESSION, 1] if kind == "depth" else [cv2.IMWRITE_JPEG_QUALITY, 97])
                    mono = int((s.t - off) * 1e9)
                    rows.setdefault((s.cam, kind), []).append((name, mono + now, mono, 0, 0))
    for (c, kind), r in rows.items():
        with open(os.path.join(folder, c, f"index_{kind}.csv"), "w", newline="", encoding="utf-8") as f:
            csv.writer(f).writerows([("file", "host_realtime_ns", "host_mono_ns", "global_ts_us", "system_ts_us"), *r])
    shots = sorted((s for p in pairs for s in p), key=lambda s: s.t)
    with open(os.path.join(folder, "robothost.jlog"), "w", encoding="utf-8") as f:
        f.write("live|1|0|1000000000\n")
        for t, s in [(shots[0].t - 1, shots[0]), *((s.t, s) for s in shots), (shots[-1].t + 1, shots[-1])]:
            f.write(f"FR|0|0|0|{int(t * 1e9)}|0|0|" + ";".join(f"{m}:1:{float(q)!r}" for m, q in zip(MOTORS, s.q)) + "\n")
    with open(os.path.join(folder, "summary.json"), "w", encoding="utf-8") as f:
        json.dump(dict(soft_filter="keep" if all(eyes.soft.values()) else "off"), f)


def whose(part, things):
    """The new thing (id, its hull's vertices) most of a part's vertices are near; None: of none."""
    V = np.asarray(part.positions, float).reshape(-1, 3)
    share = {i: ((V > H.min(0) - OVER_M) & (V < H.max(0) + OVER_M)).all(1).mean() for i, H in things.items()}
    best = max(share, key=share.get)
    return best if share[best] > OVER else None


def alone(scan, part, name, path):
    """This one part as a scan file; (file name, sha256)."""
    meta = dict((scan.manifest.get("part_meta") or {}).get(part.name) or {})
    p = scan_file.Part(**{f.name: getattr(part, f.name) for f in fields(scan_file.Part)})
    p.name = name
    scan_file.save(path, scan_file.Scan(f"{scan.scan_id}-{name}", scan.built_utc_ms, scan.captured_utc_ms, scan.joints, [p], scan.environment, scan.frame,
                                        dict(part_meta={name: meta})))
    with open(path, "rb") as f:
        return os.path.basename(path), hashlib.sha256(f.read()).hexdigest()


def build(folder, still, calib, pair_dir, environment):
    """The scan the build makes of the still after the one that pair_dir is of, a copy of which it gets."""
    pairs, none, out = (os.path.join(folder, x) for x in ("pair", "none", "out.tscan"))
    shutil.copytree(pair_dir, pairs)
    os.makedirs(none)
    with open(os.path.join(folder, "build.log"), "w", encoding="utf-8") as log:
        subprocess.run(["nice", "-n", "10", sys.executable, "-W", "ignore", "-m", "teleop_recon", "build", "--recording", still, "--calib", calib,
                        "--takes-root", none, "--environment", environment or "live", "--allow-failed-calib", "--calib-note", "as in the scan before",
                        "--out", out, "--debug-dir", os.path.join(folder, "debug"), "--pair-dir", pairs],
                       stdout=log, stderr=log, check=True, timeout=LONGEST_S, cwd=os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
    return scan_file.load(out)


class Finish:
    """see() with every pair; ask() for things when free; answer(): {new_id: [(name, file, sha256, part), ...]} when it is there."""

    def __init__(self, eyes, calib, pair_dir, out_dir, environment="", build=build):
        self.eyes, self.args, self.out_dir, self.build = eyes, (os.path.abspath(calib), os.path.abspath(pair_dir), environment), os.path.abspath(out_dir), build
        self.pairs, self.thread, self.got, self.empty = deque(), None, None, set()      # empty: the first try made nothing of these

    def see(self, shots):
        self.pairs.append(shots)
        while shots[0].t - self.pairs[0][0].t > LAST_S:
            self.pairs.popleft()

    def ask(self, things):
        """things: {new_id: (since when it stands there, its hull's vertices)}; those that haven't stood there long enough wait."""
        if self.thread is not None:
            return []
        n = {i: sum(p[0].t >= since for p in self.pairs) for i, (since, _) in things.items()}
        rgb = lambda i, c: sum(s.cam == c and s.rgb is not None for p in list(self.pairs)[-n[i]:] for s in p)
        ready = [i for i in things if n[i] >= (AGAIN if i in self.empty else LEAST) and min(rgb(i, c) for c in self.eyes.soft) >= COLOURS]
        if ready:
            pairs = list(self.pairs)[-min(n[i] for i in ready):]
            self.thread = threading.Thread(target=self._run, args=(pairs, {i: np.asarray(things[i][1], float) for i in ready}), daemon=True)
            self.thread.start()
        return ready

    def _run(self, pairs, things):
        got = {i: [] for i in things}
        try:
            with tempfile.TemporaryDirectory(prefix="live-") as folder:
                still = os.path.join(folder, "still")
                write_still(still, pairs, self.eyes)
                scan = self.build(folder, still, *self.args)
            meta = scan.manifest.get("part_meta") or {}
            for p in scan.parts:
                m = meta.get(p.name) or {}
                i = whose(p, things) if m.get("kind") == "object" and "kept" not in m else None
                if i is not None:
                    name = f"new{i}_{p.name}"
                    got[i].append((name, *alone(scan, p, name, os.path.join(self.out_dir, name + ".tscan")), p))
        except Exception as e:                  # the rough shapes stay; the reports go on
            print(f"no finished part for the new things {sorted(things)}: {type(e).__name__}: {e}", file=sys.stderr)
        self.got = got

    def answer(self, wait=None):
        if self.thread is None or wait is None and self.got is None:
            return None
        self.thread.join(wait)
        if self.got is None:
            return None
        got, self.got, self.thread = self.got, None, None
        return got
