"""The scene watch's I/O with the robot's recon folder (docs/recon-scan-delivery.md): watch.json out, robothost.json in,
the offered scan, and the re-scan command. Nothing here decides anything (watch_policy does).

Two targets:

- ``local:DIR``: a folder on this machine (replays, tests, or a RobotHost on this PC): watch.json written tmp + rename,
  robothost.json's age from its mtime.
- a robot host: through ``teleop_recon.robot_link`` (Delivery's link: one ssh command per operation, the Jetson's clock
  for robothost.json's age). The ssh calls run on a worker thread so a slow link never stalls the frames.
"""
from __future__ import annotations

import hashlib
import json
import os
import shlex
import subprocess
import threading
import time
from typing import Optional, Tuple


from .robot_link import session_dir  # noqa: E402  ($RECON_SESSION_DIR, default ~/recon-session)


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


class LocalTarget:
    """The recon folder on this machine."""

    def __init__(self, d):
        self.dir = os.path.expanduser(d)
        os.makedirs(self.dir, exist_ok=True)

    def where(self):
        return self.dir

    def write_watch(self, doc):
        tmp = os.path.join(self.dir, ".watch.json.tmp")
        with open(tmp, "w") as f:
            json.dump(doc, f, separators=(",", ":"))
        os.replace(tmp, os.path.join(self.dir, "watch.json"))

    def read_robothost(self) -> Tuple[Optional[dict], Optional[float]]:
        p = os.path.join(self.dir, "robothost.json")
        try:
            age = time.time() - os.stat(p).st_mtime
            with open(p) as f:
                return json.load(f), age
        except (OSError, ValueError):
            return None, None

    def fetch_scan(self, dest, sha=None):
        src = os.path.join(self.dir, "current.tscan")
        if not os.path.exists(src):
            return None
        with open(src, "rb") as fi, open(dest + ".tmp", "wb") as fo:
            fo.write(fi.read())
        os.replace(dest + ".tmp", dest)
        return dest


class RobotTarget:
    """The robot's ~/recon through Delivery's robot_link (ssh), the offered scan through the scan port (UDP)."""

    def __init__(self, host, recon_dir="~/recon", scan_port=6006):
        from . import robot_link
        self.rl = robot_link
        self.link = robot_link.Link(host, recon_dir)
        self.scan_port = scan_port

    def where(self):
        return self.link.where()

    def write_watch(self, doc):
        self.link.remote("watch", json.dumps(doc, separators=(",", ":")))

    def read_robothost(self):
        doc, age_ms = self.rl.read_robothost(self.link)
        return doc, None if age_ms is None else age_ms / 1000.0

    def fetch_scan(self, dest, sha=None):
        """The offered scan into dest: over the scan port as the headset fetches it (sha checked there), else
        ssh cat of current.tscan."""
        if sha:
            from .recon_wire import fetch_scan, FetchError
            try:
                data = fetch_scan(self.link.udp_host, sha, port=self.scan_port)
                with open(dest + ".tmp", "wb") as fo:
                    fo.write(data)
                os.replace(dest + ".tmp", dest)
                return dest
            except (FetchError, OSError):
                pass
        d = self.link.dir.replace("~/", "$HOME/", 1) if self.link.dir.startswith("~/") else shlex.quote(self.link.dir)
        with open(dest + ".tmp", "wb") as fo:
            p = subprocess.run(self.link._argv(f"cat {d}/current.tscan"), stdout=fo, stderr=subprocess.PIPE)
        if p.returncode != 0:
            os.remove(dest + ".tmp")
            return None
        os.replace(dest + ".tmp", dest)
        return dest


def make_target(spec, recon_dir="~/recon", scan_port=6006):
    if spec.startswith("local:"):
        return LocalTarget(spec[len("local:"):])
    return RobotTarget(spec, recon_dir, scan_port)


class Courier:
    """Runs a target's calls on a worker thread: the newest watch.json is written as soon as the previous write is
    done, robothost.json is read once a second. The main loop never waits on the link."""

    def __init__(self, target, log=print, robothost_every_s=1.0):
        self.t, self.log = target, log
        self.every = robothost_every_s
        self.lock = threading.Lock()
        self.pending = None
        self.robothost = (None, None, None)     # (doc, age at read, time.monotonic of the read)
        self.errors = 0
        self.stop = threading.Event()
        self.wake = threading.Event()
        self.th = threading.Thread(target=self._run, name="watch-courier", daemon=True)
        self.th.start()

    def write(self, doc):
        with self.lock:
            self.pending = doc
        self.wake.set()

    def robothost_now(self):
        """(doc, age now in s) with the time since the read added, or (None, None)."""
        with self.lock:
            doc, age, at = self.robothost
        if doc is None or age is None:
            return None, None
        return doc, age + (time.monotonic() - at)

    def _run(self):
        last_read = 0.0
        while not self.stop.is_set():
            self.wake.wait(timeout=0.2)
            self.wake.clear()
            with self.lock:
                doc, self.pending = self.pending, None
            if doc is not None:
                try:
                    self.t.write_watch(doc)
                except Exception as e:     # keep watching; the heartbeat retries
                    self.errors += 1
                    self.log(f"watch.json write to {self.t.where()} failed: {e}")
            if time.monotonic() - last_read >= self.every:
                last_read = time.monotonic()
                try:
                    d, age = self.t.read_robothost()
                except Exception as e:
                    d, age = None, None
                    self.errors += 1
                    self.log(f"robothost.json read from {self.t.where()} failed: {e}")
                with self.lock:
                    self.robothost = (d, age, time.monotonic())

    def close(self):
        self.stop.set()
        self.wake.set()
        self.th.join(timeout=5)


class Rescan:
    """The re-scan command, run without waiting: `<cmd> why="<text>"`. poll() returns its exit code once it ended."""

    def __init__(self, cmd, log=print):
        self.cmd, self.log = cmd, log
        self.proc = None

    def start(self, why):
        argv = shlex.split(self.cmd) + [f"why={why}"]
        self.log("running: " + " ".join(shlex.quote(a) for a in argv))
        try:
            self.proc = subprocess.Popen(argv)
        except OSError as e:
            self.log(f"could not start the re-scan: {e}")
            self.proc = None
            return 127
        return None

    def poll(self):
        if self.proc is None:
            return None
        code = self.proc.poll()
        if code is not None:
            self.proc = None
        return code


class DryRescan:
    """Replays and evaluation: the re-scan is logged, not run, and ends at once with exit 0."""

    def __init__(self, log=print):
        self.log, self.code, self.runs = log, None, []

    def start(self, why):
        self.runs.append(why)
        self.log(f"(dry run) just recon-rescan auto=watch why={why!r}")
        self.code = 0
        return None

    def poll(self):
        c, self.code = self.code, None
        return c


def scan_for_offer(target, offer_sha, cache_dir=None, log=print):
    """The path of a local copy of the offered scan (sha256 checked), or None. Looks in $RECON_SESSION_DIR first
    (recon-deliver keeps a copy there), then fetches the robot's current.tscan."""
    if not offer_sha:
        return None
    local = os.path.join(session_dir(), "current.tscan")
    if os.path.exists(local) and sha256_file(local) == offer_sha:
        return local
    cache_dir = cache_dir or os.path.join(session_dir(), "watch")
    os.makedirs(cache_dir, exist_ok=True)
    dest = os.path.join(cache_dir, offer_sha[:16] + ".tscan")
    if os.path.exists(dest) and sha256_file(dest) == offer_sha:
        return dest
    got = target.fetch_scan(dest, offer_sha)
    if got is None:
        log(f"no scan at {target.where()}/current.tscan")
        return None
    sha = sha256_file(got)
    if sha != offer_sha:
        log(f"the robot's current.tscan has sha256 {sha[:12]}.., not the offered {offer_sha[:12]}..")
        os.remove(got)
        return None
    return got
