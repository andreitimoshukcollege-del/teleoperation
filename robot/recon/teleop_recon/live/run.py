"""python -m teleop_recon live --scan scan.tscan --calib calib.json --before <the still the scan was made from> --out live.jsonl
--recording <rec> [--recording ...] [--takes-root DIR]  |  --source user@host [--joints HOST[:PORT]]

The live scan: what stands where on a scanned table, said again with every pair of pictures of the two fixed Femtos (``report``).
The pictures come from recordings, in time order, or from the robot's cameras (``source``): the same ``Shot``s to the same ``Loop``.

    shots -> Eyes: robot-free depth beside each camera's own from when the scan was made -> state.States -> new.New -> report.Writer

A picture's own time stamp is brought to the robot's monotonic clock with the recording's two host clocks and the calibration's
offset (``recording.read_index``, CALIBRATION.md "Time"), the way the joint states are looked up for it.
"""
from __future__ import annotations

import argparse
import bisect
import json
import os
import signal
import sys
import time
from dataclasses import dataclass
from typing import List, Optional

import cv2
import numpy as np
import torch

from .. import calib_io, depth as dp, robotmask as rm, scan_file
from ..inputs import load_frames
from ..recording import read_color
from ..twin import ROBOT as ROBOT_TWIN
from ..urdf import GRIPPER_MODEL, MOTORS, REPO_URDF, Robot
from ..watch_detect import CamGeom
from . import beside, finish, new, report, state
from .view import Part, Scene, View

REF_FRAMES = 40             # of the still, spread over it: a camera's own depth from before
REF_LEAST = 0.3             # ... where at least this share of them has a reading
PAIR_S = 0.1                # two cameras' pictures at most this far apart are one pair
COLOUR_S = 0.15             # a depth picture's colour is at most this much older or newer
COLOUR_W = 640              # colour at this width


@dataclass
class Shot:
    """One camera's pictures as they come."""
    cam: str
    t: float                                # s, the robot's monotonic clock
    depth: np.ndarray                       # raw, mm
    q: np.ndarray                           # the joint readings then
    speed: float                            # the gripper's, m/s: how far the arm may be from q's place
    rgb: Optional[np.ndarray] = None        # raw


class Eyes:
    """The fixed cameras as the scan has them, each with what it saw when the scan was made."""

    def __init__(self, scan, calib, before, takes_root=None, log=print):
        self.rig = calib_io.load_rig(calib, REPO_URDF, True)            # the scan was made with it: what it says of itself was asked then
        calib_io.apply_registration(self.rig.cameras, scan.manifest.get("registration"))
        self.takes_root, self.log = takes_root, log
        w, twin = self.rig.wrist(), self.rig.meta.get("robot") == ROBOT_TWIN
        self.robot = Robot(REPO_URDF, self.rig.offsets_rad, X_depth=w.T_link_depth if w and not twin else None,
                           T_link_color=w.T_link_color if w else None, color_K=w.color.K if w else None,
                           color_size=(w.color.w, w.color.h) if w else None, gripper_model=None if twin else GRIPPER_MODEL)
        self.raster = rm.RobotRaster(self.robot)
        self.rect, self.soft, self.geom, self.ref = {}, {}, {}, {}
        for cf in self.frames(before):
            if not len(cf.depth_t) or cf.cam.id in self.ref:
                continue
            c = cf.cam.id
            self.rect[c], self.soft[c] = cf.rect, cf.soft_filter_on
            self.geom[c] = CamGeom(c, cf.cam.color, cf.cam.T_color_base(), COLOUR_W)
            ii = spread_over(len(cf.depth_t), REF_FRAMES)
            D = np.stack([self.view(s).depth for s in shots_of(cf, self.robot, ii, colour=False)])
            D[D == 0] = np.nan
            D[:, np.isfinite(D).sum(0) < max(2, REF_LEAST * len(ii))] = 0
            with np.errstate(all="ignore"):
                lo, mid, hi = np.nanpercentile(D, [16, 50, 84], axis=0)
            rgb = cf.color(spread_over(len(cf.color_t), 9)) if len(cf.color_t) else []
            rgb = None if not rgb else np.median([cv2.resize(x, (self.geom[c].w, self.geom[c].h), interpolation=cv2.INTER_AREA) for x in rgb], 0).astype(np.uint8)
            self.ref[c] = (mid.astype(np.float32), ((hi - lo) / 2).astype(np.float32), rgb)
        if not self.ref:
            raise SystemExit("no fixed camera with depth in the still")

    def frames(self, recordings):
        fixed = [c.id for c in self.rig.cameras.values() if c.fixed]
        return load_frames(recordings, self.rig, takes_root=self.takes_root, cameras=fixed, log=self.log)

    def view(self, s: Shot) -> View:
        cam, rect = self.rig.cameras[s.cam], self.rect[s.cam]
        d, _ = dp.process(s.depth[None], rect, cam.depth_scale, cam.depth_offset_m, self.soft[s.cam])
        T = cam.T_depth_base()
        rob = self.raster.depth(np.asarray(s.q, float)[None], T[None], rect.K, rect.w, rect.h)
        d, gone = rm.drop(d, rob, rm.grow_px(rect.K, rob, [s.speed]))
        gone |= torch.isfinite(rob)                             # no camera sees behind the arm: what lies deeper there is the arm too
        d[gone] = 0
        zero = np.zeros((rect.h, rect.w), np.float32)
        ref, spread, rgb_ref = self.ref.get(s.cam, (zero, zero, None))
        g = self.geom[s.cam]
        return View(s.cam, s.t, rect.K, T, d[0].cpu().numpy(), gone[0].cpu().numpy(), ref, spread,
                    None if s.rgb is None else g.prepare(s.rgb), rgb_ref, g.K, g.T, rob[0].cpu().numpy())


def spread_over(n, m):
    return np.unique(np.linspace(0, n - 1, min(n, m)).round().astype(int))


def shot(cam, robot, joints, t, depth, color_t=None, color=None):
    """The Shot of a depth picture at t, s, with the colour picture (what ``read_color`` takes) that was made at color_t."""
    rgb = read_color(color) if color_t is not None and abs(color_t - t) <= COLOUR_S else None
    return Shot(cam, float(t), depth, joints(t)[0], float(rm.tip_speed(robot, joints, [t])[0]), rgb)


def shots_of(cf, robot, idx, colour=True):
    """A recording's pictures of one camera, one after the other."""
    t = cf.depth_t + cf.cam.t_depth
    tc = cf.color_t + cf.t_color_used if colour and len(cf.color_t) else None
    for i in idx:
        j = None if tc is None else int(np.abs(tc - t[i]).argmin())
        yield shot(cf.cam.id, robot, cf.joints, t[i], cf.raw_depth([i])[0], *(() if j is None else (tc[j], cf.color_paths[j])))


def replay(eyes: Eyes, recordings):
    """The recordings' pictures as lists of Shots, a pair each (one where the other camera has none), in time order."""
    for rec in recordings:
        cfs = [cf for cf in eyes.frames([rec]) if len(cf.depth_t) and cf.cam.id in eyes.ref]
        t = [cf.depth_t + cf.cam.t_depth for cf in cfs]
        order = sorted((x, c, i) for c, ts in enumerate(t) for i, x in enumerate(ts))
        its = [shots_of(cf, eyes.robot, np.arange(len(cf.depth_t))) for cf in cfs]
        pair, began = {}, None
        for x, c, i in order:
            if pair and (c in pair or x - began > PAIR_S):
                yield list(pair.values())
                pair = {}
            began = x if not pair else began
            pair[c] = next(its[c])
        if pair:
            yield list(pair.values())


def due(pairs, longest=2.0):
    """pairs, each when it came after the first; one that comes while a later one is due too is left out, as a camera's would be."""
    ahead, began = next(pairs, None), None
    while ahead is not None:
        shots, ahead = ahead, next(pairs, None)
        t, now = max(s.t for s in shots), time.monotonic()
        if began is None or t - now > began + longest:          # the first, or a gap between two recordings
            began = t - now
        if ahead is not None and max(s.t for s in ahead) - began <= now:
            continue
        time.sleep(max(0.0, t - began - now))
        yield shots


class Starts:
    """Where the simulation had each thing: a file of lines {"time": ns, the pictures' clock, "poses": {part name: 4x4 as in Part.T}}. It may
    grow while the live scan runs; a line counts once its end is there."""

    def __init__(self, path):
        self.file, self.rest, self.times, self.poses = open(path, encoding="utf-8"), "", [], []

    def at(self, t):
        """{part name: 4x4} of the newest line that isn't later than t, s. t never goes back: older lines are dropped."""
        *lines, self.rest = (self.rest + self.file.read()).split("\n")
        for d in (json.loads(s) for s in lines if s.strip()):
            k = bisect.bisect_right(self.times, d["time"])
            self.times.insert(k, d["time"])
            self.poses.insert(k, d["poses"])
        k = bisect.bisect_right(self.times, int(t * 1e9))
        del self.times[:max(k - 1, 0)], self.poses[:max(k - 1, 0)]
        return {n: np.asarray(T, float) for n, T in self.poses[0].items()} if k else {}


class Loop:
    """What is done with every pair. step() gives the things (report.Thing) and the new ones; person: one is over the table now."""

    def __init__(self, scan, eyes: Eyes, place=None, beside=None, finish=None):
        self.finish, self.asked = finish, set()                 # asked: (new_id, since when it stood there)
        self.eyes, self.states = eyes, state.States(Scene.of(scan), place, beside)
        self.new, self.person = new.New(self.states.scene), False
        self.last = -np.inf

    def step(self, shots: List[Shot], starts=None):
        """(things, new, {camera: s}), or None for pictures no newer than the last report's. starts: where the simulation has things then, for
        the search (``state.States.step``)."""
        shots = [s for s in shots if s.t > self.last]
        if not shots:
            return None
        self.last = max(s.t for s in shots)
        views = [self.eyes.view(s) for s in shots]
        things = self.states.step(views, starts, self.new.standing())
        cams = [c for c in self.states.cams.values() if c.v.cam in self.states.unexplained]
        found, self.person = self.new.step(cams, self.states.unexplained, self.states.known(things), self.last, self.states.sought(),
                                            self.states.placed_once(), self.states.seen_standing)
        if self.finish is not None:
            self._finish(shots, cams)
        return things, found, {s.cam: s.t for s in shots}

    def _finish(self, shots, cams):
        self.finish.see(shots)
        rough = self.new.rough()
        for i, parts in (self.finish.answer() or {}).items():
            if i in rough and parts and (i, rough[i][0]) in self.asked:         # it still stands there
                for j, (name, file, sha, p) in zip(self.new.finished(i, len(parts)), parts):
                    self._add(name, p, cams, j, (file, sha))
            elif not parts and i not in self.finish.empty:
                self.finish.empty.add(i)
                self.asked = {a for a in self.asked if a[0] != i}
            elif parts:                                         # moved while it was built: once more, from where it is then
                self.asked = {a for a in self.asked if a[0] != i}
        if not self.person:
            self.asked |= {(i, rough[i][0]) for i in self.finish.ask({i: x for i, x in rough.items() if (i, x[0]) not in self.asked})}

    def _add(self, name, p, cams, new_id, built):
        a, scene = lambda x, t: np.asarray(x, t).reshape(-1, 3), self.states.scene
        self.states.add(Part(name, "object", a(p.positions, np.float64), a(p.indices, np.int64), a(p.normals, np.float64), np.eye(4), new_id, built))
        for c in cams:                                          # what the search takes for the pictures of when the scan was made
            v, i = c.v, len(scene.parts) - 1
            rgb = v.rgb_ref
            if rgb is not None and v.rgb is not None:
                rgb = np.where(scene.render(v.T_rgb, v.K_rgb, rgb.shape[1], rgb.shape[0], only=(i,))[0][..., None] > 0, v.rgb, rgb)
            self.eyes.ref[v.cam] = c.ref, self.eyes.ref[v.cam][1], rgb


def main(argv):
    a = argparse.ArgumentParser(prog="teleop_recon live", description=__doc__.split("\n\n")[1])
    for name in ("--scan", "--calib", "--before", "--out"):
        a.add_argument(name, required=True)
    src = a.add_mutually_exclusive_group(required=True)
    src.add_argument("--recording", action="append")
    src.add_argument("--source", help="the robot's cameras as they are now: user@host[:femtod's run directory], or a folder with its sockets")
    a.add_argument("--joints", metavar="HOST[:PORT]", help="RobotHost's joint observer; without it, the source's host")
    a.add_argument("--rate", type=float, default=5.0, metavar="HZ", help="ask the cameras for no more pictures a second than this (default 5)")
    a.add_argument("--every-picture", action="store_true", help="for checks: no picture of the cameras is left out and every search is waited for, "
                   "so the same pictures give the same reports")
    a.add_argument("--source-log", metavar="FILE", help="for measuring: when each picture was taken, came and was reported, a JSON line per report")
    a.add_argument("--takes-root", help="where the recordings' takes are (their joint states)")
    a.add_argument("--real-time", action="store_true", help="the pictures come when they came, and the searches run beside the reports, as they "
                   "do with cameras; without it every search is waited for, and the same recording gives the same reports")
    a.add_argument("--pair-dir", help="what the full scan's build left for its re-scans: new things then get their finished parts, beside --out")
    a.add_argument("--starts", help="where the simulation has the things, a line per moment: a first guess for the search, not needed")
    p, a = a, a.parse_args(argv)
    if a.recording and (a.joints or a.every_picture or a.source_log) or a.source and a.real_time or a.rate <= 0:
        p.error("--joints, --every-picture and --source-log go with --source, --real-time with --recording; --rate is over 0")
    beside_reports = a.real_time or bool(a.source) and not a.every_picture
    starts = Starts(a.starts) if a.starts else None
    scan = scan_file.load(a.scan)
    eyes = Eyes(scan, a.calib, [a.before], a.takes_root)
    old = signal.signal(signal.SIGINT, signal.SIG_IGN)          # the search's process keeps this: Ctrl+C is for us
    search = beside.Beside(Scene.of(scan)) if beside_reports else None
    signal.signal(signal.SIGINT, old)
    if search is not None:
        search.free(wait=60)
    done = finish.Finish(eyes, a.calib, a.pair_dir, os.path.dirname(os.path.abspath(a.out)), scan.environment) if a.pair_dir else None
    loop = Loop(scan, eyes, None if search else state.finder(), search, done)
    names = [p.name for p in (loop.states.scene.parts[i] for i in loop.states.scene.objects)]
    out, ms = report.Writer(a.out, report.scan_sha256(a.scan), names), []
    live = None
    if a.source:
        from . import source
        live = source.Live(eyes, a.source, a.joints, a.rate, a.every_picture, a.source_log)
        for s in (signal.SIGINT, signal.SIGTERM):
            signal.signal(s, live.stop)
    try:
        for shots in live.lists() if live else replay(eyes, a.recording) if search is None else due(replay(eyes, a.recording)):
            t0 = time.perf_counter()
            r = loop.step(shots, starts.at(max(s.t for s in shots)) if starts else None)
            if r is None:
                continue
            ms.append((time.perf_counter() - t0) * 1e3)
            things, new, ts = r
            last = int(max(ts.values()) * 1e9)
            out({c: int(ts[c] * 1e9) if c in ts else None for c in eyes.ref}, live.now() if live else int(max(ts.values()) * 1e9 + ms[-1] * 1e6), things,
                new, list(zip(MOTORS, max(shots, key=lambda s: s.t).q)), loop.person, live.clock.here(last) if live else None)
            if live:
                live.wrote()
    finally:
        out.close()
        if live:
            live.close()
    if search is not None:
        search.close()
    failed = int(bool(live and live.error))
    if failed:
        print(f"the live scan has ended: {live.error}", file=sys.stderr)
    if not ms:
        print("no pair of pictures", file=sys.stderr)
        return 1
    last = {t["part"]: t["state"] for t in out.last["things"]}
    print(f"{len(ms)} reports, {np.median(ms):.0f} ms each (median; worst {max(ms):.0f}); at the end: "
          + ", ".join(f"{n} {s}" for n, s in last.items()))
    return failed
