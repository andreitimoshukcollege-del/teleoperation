"""python -m teleop_recon watch {live,replay,eval}: the scene watch (docs/recon-scan-watch.md).

- live: the robot's fixed Femtos through CameraHost's observer role and its joints through RobotHost's joint observer;
  watch.json to the robot's ~/recon (or local:DIR), robothost.json read back; an auto re-scan runs
  ``just recon-rescan auto=watch why="<text>"`` (``--rescan-cmd``). Stops on Enter or Ctrl+C. `just recon-watch`.
- replay: recordings (femto_record folders, twin takes) through the same loop, at their own pace (--realtime) or as
  fast as the detector goes; watch.json and a timeline (watch-events.jsonl) into --out; re-scans are logged, not run.
  --sim-auto stands in for a RobotHost with auto re-scan on and the scan offered.
- eval: the headless evaluation (watch_eval).
"""
from __future__ import annotations

import argparse
import json
import os
import select
import sys
import threading
import time

from .watch_policy import ArmIdle, Policy, PolicyConfig, RobotHostView, Tick


class Loop:
    """One source through the detector and the policy. Everything time-related uses the source's clock (``t`` of its
    frames and joint ticks); ``tick_every_s`` ticks the policy between frames too (the heartbeat while the Femtos are
    stopped by a scan). Pure plumbing: tests drive it with a scripted detector."""

    def __init__(self, det, policy: Policy, write, robothost, rescan, scan_sha="", events=None, log=print,
                 tick_every_s=1.0, auto_local=True):
        self.det, self.policy, self.write, self.robothost, self.rescan = det, policy, write, robothost, rescan
        self.scan_sha, self.events, self.log = scan_sha, events, log
        self.idle = ArmIdle(policy.cfg)
        self.tick_every_s, self.auto_local = tick_every_s, auto_local
        self.verdict = None
        self.last_tick = None
        self.state = None
        self.triggers = []
        self.writes = []

    def event(self, t, kind, **kw):
        if self.events is not None:
            self.events.write(json.dumps(dict(t=round(t, 3), kind=kind, **kw)) + "\n")

    def feed(self, item):
        from .watch_sources import Frame, JointTick
        if isinstance(item, JointTick):
            self.idle.feed(item.t, item.q)
            t = item.t
        elif isinstance(item, Frame):
            self.det.feed(item.cam, item.t, item.rgb, item.qs)
            self.verdict = self.det.verdict(item.t)
            t = item.t
            self.tick(t)
            return
        else:
            return
        if self.last_tick is None or t - self.last_tick >= self.tick_every_s:
            self.tick(t)

    def tick(self, now):
        self.last_tick = now
        code = self.rescan.poll()
        if code is not None:
            self.policy.on_trigger_done(now, code)
            self.event(now, "rescan_done", code=code)
        doc, age = self.robothost(now)
        rh = RobotHostView.from_doc(doc, age)
        cams = {}
        v = self.verdict
        if v is not None:
            for cid, c in v.cams.items():      # a compact per-camera line (unknown keys: RobotHost ignores them)
                ck = c.get("check") or {}
                cams[cid] = dict(ready=c.get("ready"), blobs=len(c.get("blobs") or []), lighting=c.get("lighting"),
                                 match=ck.get("match"), changed_parts=ck.get("changed_parts"))
        n_cancel = len(self.policy.cancelled)
        d = self.policy.tick(Tick(now, v, self.scan_sha, rh, self.idle.idle_for(now), cams, self.auto_local))
        for t_c, why in self.policy.cancelled[n_cancel:]:
            self.event(now, "countdown_cancelled", why=why)
        if d.note:
            self.log(f"[watch] {d.note}" + (f": {v.text}" if v is not None and v.text else ""))
            self.event(now, "state", state=d.state, text=getattr(v, "text", ""))
        if d.write is not None:
            self.write(d.write)
            self.writes.append((now, d.write))
            self.event(now, "write", doc={k: x for k, x in d.write.items() if k != "cams"})
        if d.trigger:
            self.triggers.append((now, d.trigger))
            self.event(now, "trigger", why=d.trigger)
            code = self.rescan.start(d.trigger)
            if code is not None:
                self.policy.on_trigger_done(now, code)
                self.event(now, "rescan_done", code=code)
        return d

    def set_scan(self, scan, sha):
        self.det.set_scan(scan, sha)
        self.scan_sha = sha or ""
        self.policy.on_new_scan()


# --------------------------------------------------------------------------------------------- shared setup
def _common(ap):
    ap.add_argument("--calib", help="the session's calibration JSON (default $RECON_SESSION_DIR/calib.json)")
    ap.add_argument("--allow-failed-calib", action="store_true", help="use cameras the calibration marks failed")
    ap.add_argument("--people", choices=["auto", "download", "off"], default="auto",
                    help="person segmenter (torchvision DeepLabV3-MobileNetV3, pretrained): auto uses it when its "
                         "weights are in the torch hub cache, download fetches them (about 45 MB) once")
    ap.add_argument("--persist", type=float, default=PolicyConfig.persist_s, help="T: seconds a change must persist")
    ap.add_argument("--idle", type=float, default=PolicyConfig.idle_s, help="I: seconds the arm must be idle")
    ap.add_argument("--cooldown", type=float, default=PolicyConfig.cooldown_s, help="seconds between auto re-scans")
    ap.add_argument("--auto", choices=["obey", "off"], default="obey",
                    help="obey: auto re-scan when RobotHost's auto_rescan is on (the headset's AUTO); off: never")


def _detector(a, rig, scan, log):
    from .watch_detect import Detector, WatchConfig, PeopleMasker
    from .watch_eval import robot_for_rig
    cfg = WatchConfig(people=a.people)
    people = PeopleMasker(cfg.people)
    if people.available or a.people != "off":
        log(f"[watch] people: {people.why}")
    return Detector(rig, robot_for_rig(rig), scan, cfg, people, log=log)


def _policy(a, log):
    return Policy(PolicyConfig(persist_s=a.persist, idle_s=a.idle, cooldown_s=a.cooldown), log=log)


def _calib_path(a):
    from .robot_link import session_dir
    p = a.calib or os.path.join(session_dir(), "calib.json")
    if not os.path.exists(p):
        raise SystemExit(f"watch: no calibration at {p} (pass --calib, or run the session-start flow: just recon-scan)")
    return p


# --------------------------------------------------------------------------------------------- replay
def replay_main(argv):
    ap = argparse.ArgumentParser(prog="python -m teleop_recon watch replay", description="replay recordings through the watch")
    _common(ap)
    ap.add_argument("recordings", nargs="+", help="femto_record folders or twin takes, played one after another")
    ap.add_argument("--scan", help="the scan to compare against (.tscan); none: live watch only")
    ap.add_argument("--takes-root", help="where the recordings' takes are (for their joints)")
    ap.add_argument("--out", required=True, help="folder for watch.json and watch-events.jsonl")
    ap.add_argument("--realtime", action="store_true", help="at the recordings' own pace")
    ap.add_argument("--speed", type=float, default=1.0, help="with --realtime, this many times faster")
    ap.add_argument("--sim-auto", action="store_true",
                    help="stand in for RobotHost with auto re-scan on and the scan offered (else robothost.json in --out)")
    a = ap.parse_args(argv)
    from . import calib_io, scan_file
    from .urdf import REPO_URDF
    from .watch_link import LocalTarget, DryRescan, sha256_file
    from .watch_sources import ReplaySource
    log = print
    rig = calib_io.load_rig(_calib_path(a), REPO_URDF, a.allow_failed_calib)
    scan = scan_file.load(a.scan) if a.scan else None
    sha = sha256_file(a.scan) if a.scan else ""
    target = LocalTarget(a.out)
    if a.sim_auto:
        robothost = lambda now: ({"v": 1, "auto_rescan": True, "offer_sha256": sha, "pipeline_state": "delivered",
                                  "state": "delivered"}, 0.0)
    else:
        robothost = lambda now: target.read_robothost()
    det = _detector(a, rig, scan, log)
    src = ReplaySource(a.recordings, rig, a.takes_root, realtime=a.realtime, speed=a.speed, log=log)
    with open(os.path.join(a.out, "watch-events.jsonl"), "w") as ev:
        loop = Loop(det, _policy(a, log), target.write_watch, robothost, DryRescan(log), sha, ev, log,
                    auto_local=a.auto == "obey")
        for it in src:
            loop.feed(it)
    log(f"[watch] replay done: {len(loop.writes)} watch.json writes, {len(loop.triggers)} re-scan(s), "
        f"{len(loop.policy.cancelled)} countdown(s) cancelled; timeline in {a.out}/watch-events.jsonl")
    return 0


# --------------------------------------------------------------------------------------------- live
class ScanFollower:
    """Follows robothost.json's offer: fetches an offered scan that differs from the one watched, on a thread, and
    hands it over once loaded (sha256 checked)."""

    def __init__(self, target, log):
        self.target, self.log = target, log
        self.busy = None
        self.ready = None       # (scan, sha, path)
        self.failed = {}        # sha -> time of the last failed try

    def want(self, sha, now):
        if not sha or self.busy == sha or (sha in self.failed and now - self.failed[sha] < 30.0):
            return
        self.busy = sha
        threading.Thread(target=self._fetch, args=(sha,), daemon=True).start()

    def _fetch(self, sha):
        from . import scan_file
        from .watch_link import scan_for_offer
        try:
            p = scan_for_offer(self.target, sha, log=self.log)
            if p is None:
                self.failed[sha] = time.monotonic()
            else:
                self.ready = (scan_file.load(p), sha, p)
        except Exception as e:
            self.log(f"[watch] could not load the offered scan {sha[:12]}..: {type(e).__name__}: {e}")
            self.failed[sha] = time.monotonic()
        finally:
            self.busy = None

    def take(self):
        r, self.ready = self.ready, None
        return r


def live_main(argv):
    ap = argparse.ArgumentParser(prog="python -m teleop_recon watch live", description="watch the robot's scene")
    _common(ap)
    ap.add_argument("--host", required=True, help="the robot's address (`just _robot-host`), or a twin's machine")
    ap.add_argument("--recon", default=None,
                    help="where watch.json goes and robothost.json is read: local:DIR, or the robot (default: --host)")
    ap.add_argument("--recon-dir", default="~/recon", help="the recon folder on the robot")
    ap.add_argument("--scan", help="compare against this scan instead of the one RobotHost offers")
    ap.add_argument("--cam", action="append", default=[], metavar="ID=PORT",
                    help="a fixed camera's CameraHost colour port (default left=6008 right=6009; +100 per twin)")
    ap.add_argument("--joint-port", type=int, default=6010, help="RobotHost's joint observer port (6010 + 100 per twin)")
    ap.add_argument("--scan-port", type=int, default=6006, help="RobotHost's scan port, to fetch the offered scan")
    ap.add_argument("--rescan-cmd", default="just recon-rescan auto=watch",
                    help="run for an auto re-scan, with why=<text> appended; 'dry' logs it only")
    ap.add_argument("--seconds", type=float, default=0, help="stop after this long (0: until Enter or Ctrl+C)")
    a = ap.parse_args(argv)
    from . import calib_io, scan_file
    from .urdf import REPO_URDF
    from .watch_link import Courier, DryRescan, Rescan, make_target, sha256_file
    from .watch_live import LiveSource

    def log(*x):
        print(time.strftime("%H:%M:%S"), *x, flush=True)

    cams = {}
    for c in a.cam:
        k, _, v = c.partition("=")
        if not v.isdigit():
            ap.error(f"--cam {c}: want ID=PORT")
        cams[k] = int(v)
    calib = _calib_path(a)
    rig = calib_io.load_rig(calib, REPO_URDF, a.allow_failed_calib)
    target = make_target(a.recon or a.host, a.recon_dir, a.scan_port)
    courier = Courier(target, log=log)
    follower = ScanFollower(target, log)
    scan, sha = None, ""
    if a.scan:
        scan, sha = scan_file.load(a.scan), sha256_file(a.scan)
    det = _detector(a, rig, scan, log)
    rescan = DryRescan(log) if a.rescan_cmd == "dry" else Rescan(a.rescan_cmd, log)
    src = LiveSource(a.host, cams, joint_port=a.joint_port, log=log)
    loop = Loop(det, _policy(a, log), courier.write, lambda now: courier.robothost_now(), rescan, sha, None, log,
                auto_local=a.auto == "obey")
    log(f"[watch] watching {', '.join(f'{k}:{p}' for k, p in src.cams.items())} on {a.host}, joints on port "
        f"{a.joint_port}; watch.json to {target.where()}; Enter stops")
    t0 = time.monotonic()
    calib_mtime = os.stat(calib).st_mtime
    stdin_tty = sys.stdin is not None and sys.stdin.isatty()
    last_offer_check = 0.0
    try:
        for it in src:
            if it is not None:
                loop.feed(it)
            now = time.monotonic()
            if now - (loop.last_tick or 0) >= 1.0:
                loop.tick(now)
            if now - last_offer_check >= 1.0:
                last_offer_check = now
                doc, _age = courier.robothost_now()
                offer = (doc or {}).get("offer_sha256") or ""
                if not a.scan and offer and offer != loop.scan_sha:
                    follower.want(offer, now)
                got = follower.take()
                if got is not None:
                    new_scan, new_sha, path = got
                    m = os.stat(calib).st_mtime
                    if m != calib_mtime:      # the session-start flow wrote a new calibration with the scan
                        calib_mtime = m
                        rig = calib_io.load_rig(calib, REPO_URDF, a.allow_failed_calib)
                        loop.det = det = _detector(a, rig, None, log)
                    log(f"[watch] watching scan {new_sha[:12]}.. ({path})")
                    loop.set_scan(new_scan, new_sha)
                if stdin_tty and select.select([sys.stdin], [], [], 0)[0]:
                    sys.stdin.readline()
                    break
            if a.seconds and now - t0 >= a.seconds:
                break
    except KeyboardInterrupt:
        pass
    finally:
        src.close()
        courier.close()
    log(f"[watch] stopped: {len(loop.triggers)} auto re-scan(s); {courier.errors} link error(s)")
    return 0


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if not argv or argv[0] not in ("live", "replay", "eval"):
        print(__doc__)
        return 0 if argv and argv[0] in ("-h", "--help") else 2
    if argv[0] == "eval":
        from .watch_eval import main as eval_main
        return eval_main(argv[1:])
    return (live_main if argv[0] == "live" else replay_main)(argv[1:])


if __name__ == "__main__":
    sys.exit(main())
