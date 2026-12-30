"""Checks of ``teleop_recon live --source`` against the real femtod, which plays a recording in the cameras' place, and a RobotHost
that only has the joint observer. Not collected by pytest: it needs a GPU, a scan, and a table recorded before and after a change.

    python tests/source_rig.py same    --out DIR <table> [--right-ms MS] [--wobble-deg D]    A: the answers are the ones from the disk
    python tests/source_rig.py compare --out DIR --scan FILE                                A's comparison once more
    python tests/source_rig.py serve   --out DIR --before STILL --after STILL [--address A]  C, where the cameras are: says "ready", DIR and port
    python tests/source_rig.py over    --out DIR --scan FILE --calib FILE --before STILL --source USER@HOST:DIR --joints HOST:PORT
                                       [--cut hold:60:10 --cut end:100:10]                  C, on another machine: the live scan, by its own ssh
    python tests/source_rig.py calm    --out DIR <table> [--change-in cut|joints]            B, first: nothing goes wrong, real time
    python tests/source_rig.py faults  --out DIR <table> [--change-in cut|joints]            B: a relay before femtod makes the faults
    python tests/source_rig.py lab     --out DIR --scan FILE --calib FILE --before STILL --recording REC [--takes-root DIR] [--every] [--joints-hz 10]
                                       a recording of the real cameras, in which nobody moved anything: in real time, or against the disk
    python tests/source_rig.py judge   DIR(calm) [DIR(calm) ...] DIR(faults)                 B: says pass or fail
    python tests/source_rig.py times   DIR                                                   how old a report is, and of what

<table>: --scan FILE --calib FILE --before STILL --after STILL [--takes-root DIR] --truth-before DIR --truth-after DIR
($NAMES and * in them are filled in). calm and faults need the same options, so that they play the same recording.
"""
import argparse
import csv
import glob
import json
import os
import shutil
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from teleop_recon import recon_wire as wire                              # noqa: E402
from teleop_recon.live import report                                     # noqa: E402
from teleop_recon.urdf import MOTORS                                     # noqa: E402

CAMS = ("left", "right")
FIELDS = "seq,sdk_index,device_ts_us,system_ts_us,global_ts_us,host_mono_ns,host_realtime_ns,bytes,file,note".split(",")
S = 10 ** 9
OLDEST_S = 3.0                                  # what the live scan promises of a report's pictures
SAME_MM, SAME_DEG = 10.0, 5.0                   # two places of a thing that are one answer, and how near the truth a right one is
NEW_M = 0.05                                    # a new thing is where the truth has one
SLACK_S = 2.0                                   # searches run beside the reports: two real-time runs say a thing this much earlier or later
LATER_S = 5.0                                   # after the fault, a change is found at most this much later than without one


# ---- the recording that is played ------------------------------------------------------------------------------------

def rows_of(folder, cam, stream):
    with open(f"{folder}/{cam}/index_{stream}.csv", encoding="utf-8") as f:
        rows = [r for r in csv.DictReader(f) if r["file"]]
    return [(int(r["global_ts_us"]) * 1000 - int(r["host_realtime_ns"]) + int(r["host_mono_ns"]), int(r["host_mono_ns"]), r) for r in rows]


def record(out, segments, start, right_ms=None, wobble_deg=0.0):
    """Joins stills to one recording in femto_record's format: segments (folder, seconds), each repeated until its time is full. A picture
    keeps its delay from stamp to arrival. right_ms: the right camera's first stamp after the left's in every repetition (None: as recorded).
    Only pictures with a colour picture of their moment are used; its stamp is put 10 ms after the depth's (the twin's lies 4 ms before
    it, and femtod would wait for the next one, 200 ms at this rate). Returns {start of each segment, stamps, first and last arrival}, ns."""
    wall, made, at, begins = 1797802800 * S, {c: ([], []) for c in CAMS}, start, []
    for folder, seconds in segments:
        begins.append(at)
        one = {}
        for c in CAMS:
            colour = rows_of(folder, c, "color")
            one[c] = [(t, came - t, d["file"], near[2]["file"]) for t, came, d in rows_of(folder, c, "depth")
                      for near in [min(colour, key=lambda x: abs(x[0] - t))] if abs(near[0] - t) < 0.02 * S]
        move = 0 if right_ms is None else one["left"][0][0] + int(right_ms * 1e6) - one["right"][0][0]
        one["right"] = [(t + move, *x) for t, *x in one["right"]]
        first = min(p[0][0] for p in one.values())
        length = max(p[-1][0] for p in one.values()) - first + S // 5
        end = at + int(seconds * S)
        while at < end:
            for c in CAMS:
                for t, delay, depth, colour in one[c]:
                    t = (t - first + at) // 1000 * 1000
                    if t < end - S // 5:                                    # a camera's next picture is never nearer than its rate allows
                        for k, (stamp, src) in enumerate(((t, depth), (t + S // 100, colour))):
                            made[c][k].append((stamp, t + delay, os.path.join(folder, c, src)))
            at = min(at + length, end)
    for c in CAMS:
        os.makedirs(f"{out}/{c}")
        shutil.copy(f"{segments[0][0]}/{c}/calibration.json", f"{out}/{c}")
        for stream, rows in zip(("depth", "color"), made[c]):
            os.mkdir(f"{out}/{c}/{stream}")
            with open(f"{out}/{c}/index_{stream}.csv", "w", encoding="utf-8") as f:
                f.write(",".join(FIELDS) + "\n")
                for i, (t, came, src) in enumerate(rows):
                    name = f"{stream}/{i:06d}{os.path.splitext(src)[1]}"
                    os.symlink(os.path.abspath(src), f"{out}/{c}/{name}")
                    f.write(f"{i},{i},0,0,{(t + wall) // 1000},{came},{came + wall},0,{name},\n")
    shutil.copy(f"{segments[0][0]}/summary.json", out)
    q = still_joints(segments[0][0])
    with open(f"{out}/robothost.jlog", "w", encoding="utf-8") as f:     # ten readings a second, as the observer sends them
        f.write(f"JLOG|1|0|{S}\n")
        for t in range(start - 5 * S, at + 5 * S, S // 10):
            swing = np.radians(wobble_deg) * np.sin(2 * np.pi * (t - start) / (4 * S))
            f.write(f"FR|0|0|0|{t}|0|0|" + ";".join(f"{m}:1:{wire.f32(q.get(m, 0.0) + (swing if m < 5 else 0))!r}" for m in MOTORS) + "\n")
    came = [x[1] for c in CAMS for x in made[c][0]]
    return dict(begins=begins, stamps={c: [x[0] for x in made[c][0]] for c in CAMS}, first=min(came), last=max(came))


def as_recorded(out, rec, takes_root, joints_hz):
    """The same for a recording of the real cameras, as it is: its own files, stamps and times of arrival. The joints are the take's
    readings, no more than joints_hz of them a second (0: all), or the still arm's."""
    from teleop_recon.recording import find_jlog
    os.makedirs(out)
    jlog, D = find_jlog(rec, takes_root), {c: rows_of(rec, c, "depth") for c in CAMS}
    for c in CAMS:
        os.symlink(os.path.realpath(f"{rec}/{c}"), f"{out}/{c}")
    shutil.copy(f"{rec}/summary.json", out)
    first, last = (f(x[1] for c in CAMS for x in D[c]) for f in (min, max))
    with open(f"{out}/robothost.jlog", "w", encoding="utf-8") as f:
        if jlog is None:
            f.write(f"JLOG|1|0|{S}\n")
            q = still_joints(rec)
            for t in range(first - 5 * S, last + 5 * S, S // 10):
                f.write(f"FR|0|0|0|{t}|0|0|" + ";".join(f"{m}:1:{wire.f32(q[m])!r}" for m in MOTORS if m in q) + "\n")
        else:
            with open(jlog, encoding="utf-8") as g:
                head = g.readline()
                assert int(head.split("|")[3]) == S, head
                f.write(head)
                was = 0
                for x in g:
                    if x.startswith("FR|") and (not joints_hz or int(x.split("|")[4]) - was >= 0.98 * S / joints_hz):
                        was = int(x.split("|")[4])
                        f.write(x)
    return dict(begins=[first], stamps={c: [x[0] for x in D[c]] for c in CAMS}, first=first, last=last)


def still_joints(rec):
    with open(f"{rec}/joints.txt", encoding="utf-8") as f:
        return {int(p[0]): float(p[2]) for p in map(str.split, f) if len(p) >= 5 and p[0].isdigit()}


# ---- the robot's side ------------------------------------------------------------------------------------------------

class Femtod:
    """The real service on a recording, each picture handed on when it came."""

    def __init__(self, exe, folder, recording, lead=4.0):
        self.folder, conf = folder, folder + ".conf"
        with open(conf, "w", encoding="utf-8") as f:
            f.write("labels = sim-left=left,sim-right=right\ndepth_mode = wfov_binned\ndepth_fps = 5\ncolor_fps = 5\nring_s = 4\nmin_free_gb = 0\n"
                    f"recordings_dir = {folder}-rec\nuser = {os.environ.get('USER') or subprocess.getoutput('id -un')}\n")
        os.makedirs(folder, exist_ok=True)
        self.log = open(folder + ".log", "ab")
        self.proc = subprocess.Popen([exe, "--serve", "--replay", recording, "--replay-pace", "recorded", "--replay-lead", str(lead),
                                      "--run-dir", folder, "--config", conf], stdout=self.log, stderr=self.log)

    def status(self):
        with socket.socket(socket.AF_UNIX) as s:
            s.settimeout(5)
            s.connect(self.folder + "/control.sock")
            s.sendall(b"status\n")
            return json.loads(s.makefile().readline())

    def shift(self, wait=120):
        """Replay time - recorded time, ns, once every picture is loaded."""
        end = time.monotonic() + wait
        while time.monotonic() < end:
            if self.proc.poll() is not None:
                break
            try:
                x = self.status().get("replay_shift_ns")
                if x is not None:
                    return int(x)
            except (OSError, ValueError):
                pass
            time.sleep(0.05)
        raise SystemExit("femtod doesn't play: " + open(self.log.name, encoding="utf-8", errors="replace").read()[-1500:])

    def stop(self):
        self.proc.terminate()
        self.proc.wait(20)


class RobotHost(threading.Thread):
    """The joint observer's port: a recording's readings, each when it is due in the replay."""

    def __init__(self, address="127.0.0.1"):
        super().__init__(daemon=True)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((address, 0))
        self.sock.settimeout(0.01)
        self.port, self.asked, self.silent, self.lines = self.sock.getsockname()[1], threading.Event(), False, []
        self.start()

    def follow(self, recording, shift):
        with open(recording + "/robothost.jlog", encoding="utf-8") as f:
            rows = [x.rstrip("\n").split("|") for x in f if x.startswith("FR|")]
        self.lines = [(int(p[4]) + shift, [(int(m), float(v), bool(int(flags) & 1)) for m, flags, v in (i.split(":") for i in p[7].split(";"))]) for p in rows]

    def run(self):
        client, n = None, 0
        while True:
            try:
                b, who = self.sock.recvfrom(256)
                if wire.decode_observe(b):
                    client = who
                    self.asked.set()
            except socket.timeout:
                pass
            now, lines = time.monotonic_ns(), self.lines
            while lines and lines[0][0] <= now:
                t, q = lines.pop(0)
                if client and not self.silent and now - t < S:
                    n += 1
                    self.sock.sendto(wire.encode_frame(n, now, t, 0, 0, S, q), client)


class Relay:
    """Between femtod's depth sockets and the live scan: hands on requests and answers one by one, and makes the faults."""

    def __init__(self, there, here):
        self.there, self.here = there, here
        self.quiet, self.rate, self.late, self.twice, self.cut, self.done = set(), None, 0.0, False, 0, dict(twice=0, cut=0)
        self.lock, self.free, self.open, self.listening = threading.Lock(), 0.0, set(), []
        os.makedirs(here)
        self.listen()

    def listen(self):
        for c in CAMS:
            s = socket.socket(socket.AF_UNIX)
            s.bind(f"{self.here}/depth-{c}.sock")
            s.listen(4)
            self.listening.append(s)
            threading.Thread(target=self._accept, args=(s, c), daemon=True).start()

    def refuse(self):
        """Every connection ends, and none is taken until ``listen``."""
        for c in CAMS:
            os.unlink(f"{self.here}/depth-{c}.sock")
        for s in [*self.listening, *self.open]:
            try:
                s.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        self.listening = []

    def _accept(self, s, cam):
        while True:
            try:
                c, _ = s.accept()
            except OSError:
                return
            threading.Thread(target=self._serve, args=(c, cam), daemon=True).start()

    def _serve(self, client, cam):
        up = socket.socket(socket.AF_UNIX)
        self.open |= {client, up}
        try:
            up.connect(f"{self.there}/depth-{cam}.sock")
            last, again = None, False
            while True:
                ask = exactly(client, 8)
                while cam in self.quiet:                                # the camera stands: its answer waits
                    time.sleep(0.01)
                again = self.twice and last is not None and not again
                if again:
                    self.done["twice"] += 1
                else:
                    up.sendall(ask)
                    head = exactly(up, 80)
                    last = head + exactly(up, sum(struct.unpack_from("<II", head, 64)))
                if self.late:
                    time.sleep(self.late)
                with self.lock:
                    cut, self.cut = self.cut > 0, max(self.cut - 1, 0)
                self._send(client, last[:len(last) // 2] if cut else last)
                if cut:
                    self.done["cut"] += 1
                    return
        except OSError:
            pass
        finally:
            self.open -= {client, up}
            client.close()
            up.close()

    def _send(self, client, b):
        k = 0
        while (rate := self.rate) and k < len(b):
            with self.lock:                                             # both cameras share it
                self.free = max(self.free, time.monotonic()) + len(b[k:k + 4096]) / rate
                wait = self.free - time.monotonic()
            time.sleep(max(wait, 0))
            client.sendall(b[k:k + 4096])
            k += 4096
        client.sendall(b[k:])


def exactly(s, n):
    b = bytearray()
    while len(b) < n:
        x = s.recv(n - len(b))
        if not x:
            raise OSError("closed")
        b += x
    return bytes(b)


# ---- playing ---------------------------------------------------------------------------------------------------------

def femtod(path):
    if path:
        return os.path.abspath(path)
    exe = tempfile.mkdtemp(prefix="sr-bin-") + "/femtod"
    subprocess.run(["g++", "-O2", "-std=c++14", "-DFEMTOD_NO_SDK", os.path.join(HERE, "../../femto/femto_record.cpp"), "-o", exe, "-lpng", "-lpthread"], check=True)
    return exe


def live_argv(a, out, *more):
    return [sys.executable, "-W", "ignore", "-m", "teleop_recon", "live", "--scan", a.scan, "--calib", a.calib, "--before", a.before,
            *(("--takes-root", a.takes_root) if a.takes_root else ()), "--out", out, *more]


def plan(change_in):
    """What goes wrong when, s after the first picture came: (name, begin, end), and when the table changes. In one order the table is
    untouched during most faults (whatever they make the live scan say is false), in the other it has changed before them."""
    f = [("joints", 10), ("one camera", 10), ("10 Mbit/s", 15), ("2 s late", 10), ("5 s late", 10), ("twice", 10), ("cut in the middle", 9), ("all cut", 10)]
    if change_in == "cut":
        f = f[1:] + f[:1]
    out, at = [], 10
    for name, s in f:
        out.append((name, at, at + s))
        at += s + (14 if name in ("5 s late", {"cut": "all cut", "joints": "joints"}[change_in]) else 7)
    return out, next(b for n, b, _ in out if n == {"cut": "all cut", "joints": "joints"}[change_in]) + 5, at


def watch(path, seen, over):
    """When each report is there, by this clock and not the live scan's: into seen, until over."""
    while not os.path.exists(path):
        if over.is_set():
            return
        time.sleep(0.01)
    with open(path, encoding="utf-8") as f:
        while True:
            last = over.is_set()
            for x in f.read():
                if x == "\n":
                    seen.append(time.monotonic_ns())
            if last:
                return
            time.sleep(0.005)


def play(a, out, rec, info, faults=(), every=False, tail=None, relayed=True):
    """The live scan on the played recording; writes live.jsonl, source.jsonl, live.log and run.json into out."""
    work = tempfile.mkdtemp(prefix="sr-")
    there, here = work + "/f", work + "/r"
    exe, host, relay = femtod(a.femtod), RobotHost(), Relay(there, here) if relayed else None
    os.makedirs(there, exist_ok=True)
    seen, over = [], threading.Event()
    with open(out + "/live.log", "w") as log:
        proc = subprocess.Popen(live_argv(a, out + "/live.jsonl", "--source", here if relayed else there, "--joints", f"127.0.0.1:{host.port}",
                                          "--source-log", out + "/source.jsonl", *(["--every-picture"] if every else [])),
                                stdout=log, stderr=log, cwd=os.path.dirname(HERE))

    watcher = threading.Thread(target=watch, args=(out + "/live.jsonl", seen, over), daemon=True)
    watcher.start()
    while not host.asked.wait(0.2):
        if proc.poll() is not None:
            raise SystemExit("the live scan ended before it began: " + open(out + "/live.log").read()[-1500:])
    fd = Femtod(exe, there, rec)
    shift = fd.shift()
    host.follow(rec, shift)
    shifts, happened, t0 = [dict(shift=shift, **info)], [], shift + info["first"]

    def until(ns):
        while (left := ns - time.monotonic_ns()) > 0 and proc.poll() is None:
            time.sleep(min(left / S, 0.2))
    for name, begin, end in faults:
        until(t0 + begin * S)
        b = time.monotonic_ns()
        if name == "joints":
            host.silent = True
        elif name == "one camera":
            relay.quiet = {"left"}                                      # the one that leads
        elif name == "10 Mbit/s":
            relay.rate = 10e6 / 8
        elif name in ("2 s late", "5 s late"):
            relay.late = float(name[0])
        elif name == "twice":
            relay.twice = True
        elif name == "cut in the middle":
            for k in range(3):
                until(t0 + (begin + 3 * k) * S)
                relay.cut = 1
        elif name == "all cut":
            relay.refuse()
        until(t0 + end * S)
        host.silent, relay.rate, relay.late, relay.twice, relay.quiet = False, None, 0.0, False, set()
        if name == "all cut":
            relay.listen()
        happened.append(dict(name=name, begin=b, end=time.monotonic_ns()))
    until(shift + info["last"] + (0 if tail else 2 * S))
    counts = [fd.status()["cameras"]]
    if tail and proc.poll() is None:
        b = time.monotonic_ns()
        fd.stop()
        fd = Femtod(exe, there, tail[0])
        shift = fd.shift()
        host.follow(tail[0], shift)
        shifts.append(dict(shift=shift, **tail[1]))
        happened.append(dict(name="femtod stopped and started", begin=b, end=shift + tail[1]["first"]))
        until(shift + tail[1]["last"] + 2 * S)
        counts.append(fd.status()["cameras"])
    early = proc.poll()
    if early is None:
        proc.send_signal(signal.SIGINT)
    code = proc.wait(280)
    over.set()
    watcher.join()
    fd.stop()
    shutil.copy(there + ".log", out + "/femtod.log")
    run = dict(shifts=shifts, faults=happened, seen=seen, exit=code, ended_early=early is not None, relay=relay.done if relay else None,
               sent=[{c["label"]: [c.get("depth_tap_sent"), c.get("depth_tap_unstamped")] for c in x} for x in counts])
    shutil.rmtree(work, ignore_errors=True)
    return run


def middle(X):
    return (X.min(0) + X.max(0)) / 2


def truth(a):
    """What is true of the table after the change: of the scan's things {part: {middle, what, T}} (what None: no true thing within 50 mm of
    it), and where a new thing may be: the true new ones, and those that moved but aren't in the scan."""
    from teleop_recon import scan_file
    scan = scan_file.load(a.scan)
    meta = scan.manifest.get("part_meta") or {}
    parts = {p.name: middle(np.asarray(p.positions, float).reshape(-1, 3)) for p in scan.parts if meta.get(p.name, {}).get("kind") == "object"}
    out, new = {n: dict(middle=m.tolist(), what=None, T=None) for n, m in parts.items()}, []
    with open(a.truth_after + "/moves.json", encoding="utf-8") as f:
        moves = json.load(f)["things"]
    for r in moves:
        after = f"{a.truth_after}/objects/{r['name']}.npz"
        near = None
        if r["what"] != "new":
            c = middle(np.load(f"{a.truth_before}/objects/{r['name']}.npz")["V"])
            d = {n: np.linalg.norm(c - m) for n, m in parts.items()}
            near = min(d, key=d.get)
            if d[near] < 0.05:
                out[near].update(what=r["what"], T=r["T"])
                continue
        if r["what"] not in ("still", "taken away"):
            new.append(dict(name=r["name"], what=r["what"], middle=middle(np.load(after)["V"]).tolist()))
    return dict(parts=out, new=new)


# ---- what is compared ------------------------------------------------------------------------------------------------

def apart(A, B, m, axis=None):
    """(mm, degrees) between two places of a thing with its middle at m; about a free axis no turn counts."""
    A, B = np.asarray(A, float), np.asarray(B, float)
    mm = 1e3 * np.linalg.norm((B - A)[:3, :3] @ m + (B - A)[:3, 3])
    R = A[:3, :3] @ B[:3, :3].T
    if axis is None:
        return mm, np.degrees(2 * np.arcsin(min(np.linalg.norm(R - np.eye(3)) / 8 ** 0.5, 1)))
    d = np.asarray(axis["direction"])
    return mm, np.degrees(np.arccos(np.clip((R @ d) @ d, -1, 1)))


def one_place(As, Bs, m, axis):
    return any(mm <= SAME_MM and deg <= SAME_DEG for A in As for B in Bs for mm, deg in [apart(A, B, m, axis)])


def places(t):
    return [t["pose"], *t["other_poses"]]


def load(d):
    """A run's reports with their pictures: {camera: depth_ns}, the recorded time, and when the line was there."""
    with open(d + "/run.json", encoding="utf-8") as f:
        run = json.load(f)
    L = report.read(d + "/live.jsonl")                                   # it refuses a line that isn't what the format says
    with open(d + "/source.jsonl", encoding="utf-8") as f:
        log = [e for e in map(json.loads, f) if e["report_ns"] is not None]
    assert len(L) == len(log) == len(run["seen"]), (len(L), len(log), len(run["seen"]))
    for x, e, s in zip(L, log, run["seen"]):
        x["at"], x["seen"], x["log"] = {c: v["depth_ns"] for c, v in e["cameras"].items()}, s, e
        x["part_of"] = max((k for k, h in enumerate(run["shifts"]) if h["shift"] + h["first"] - S <= max(x["at"].values())), default=0)
        x["recorded"] = max(x["at"].values()) - run["shifts"][x["part_of"]]["shift"]
    return run, L


def same(a):
    """A."""
    rec = a.out + "/rec"
    return against_disk(a, rec, record(rec, [(a.before, 5.0), (a.after, a.seconds)], 4000 * S, a.right_ms, a.wobble_deg))


def against_disk(a, rec, info):
    with open(a.out + "/disk.log", "w") as log:
        r = subprocess.run(live_argv(a, a.out + "/disk.jsonl", "--recording", rec), stdout=log, stderr=log, cwd=os.path.dirname(HERE)).returncode
    if r:
        raise SystemExit("from the disk: exit %d\n%s" % (r, open(a.out + "/disk.log").read()[-1500:]))
    run = play(a, a.out, rec, info, every=True, relayed=False)
    run["calib_offsets"] = offsets(a.calib)
    with open(a.out + "/run.json", "w") as f:
        json.dump(run, f)
    return compare(a)


def compare(a):
    from teleop_recon import scan_file
    run, live = load(a.out)
    disk, h = report.read(a.out + "/disk.jsonl"), run["shifts"][0]
    stamps, late = {c: np.array(t) for c, t in h["stamps"].items()}, {c: x * S for c, x in run["calib_offsets"].items()}

    def number(c, t, tol):
        i = int(np.abs(stamps[c] - t).argmin())
        return i if abs(stamps[c][i] - t) <= tol else None
    # a report has the newest picture's time to the ns and the other's age to 0.1 ms: enough to know which picture it was
    D = {tuple(None if g is None else number(c, x["report_time"] - g * 1e6 - late[c], 1e6) for c, g in x["picture_age_ms"].items()): x for x in disk}
    L = {tuple(number(c, x["at"][c] - h["shift"], 0) if c in x["at"] else None for c in x["picture_age_ms"]): x for x in live}
    common = [k for k in D if k in L]
    m = {p.name: middle(np.asarray(p.positions, float).reshape(-1, 3)) for p in scan_file.load(a.scan).parts if len(np.ravel(p.positions))}
    states, worst, new, joints, off, first = 0, [0.0, 0.0], 0, 0.0, 0.0, None
    for k in common:
        x, y = D[k], L[k]
        bad = 0
        off = max(off, abs(y["picture_time"] - h["shift"] - x["picture_time"]) / 1e3)
        joints = max(joints, np.abs(np.array(x["joints"]) - np.array(y["joints"])).max())
        for s, t in zip(x["things"], y["things"]):
            if s["part"] != t["part"] or s["state"] != t["state"] or len(places(s)) != len(places(t)):
                states += 1
                bad = 1
            elif s["pose"] is not None:
                for A, B in zip(places(s), places(t)):
                    d = apart(A, B, m[s["part"]])
                    worst = np.maximum(worst, d).tolist()
                    bad |= d[0] > 0.1
        # new: the same ids, the same missing things, the same points to 0.1 mm
        p, q = ({n["new_id"]: (n["could_be"], np.array(n["points"])) for n in z["new"]} for z in (x, y))
        if p.keys() != q.keys() or any(p[i][0] != q[i][0] or p[i][1].shape != q[i][1].shape or np.abs(p[i][1] - q[i][1]).max() > 1e-4 for i in p):
            new += 1
            bad = 1
        if bad and first is None:
            first = k
    ends = {c: (len(t), run["sent"][0][c][0]) for c, t in stamps.items()}
    none = [k for k in L if any(v is None for c, v in zip(live[0]["picture_age_ms"], k) if c in L[k]["at"])]
    ok = run["exit"] == 0 and not run["ended_early"] and len(common) > len(D) / 2 and not states and not new and worst[0] <= 0.1 and not none
    row = dict(lists_from_disk=len(D), with_both_cameras=sum(None not in k for k in D), lists_live=len(L), exactly_the_same=len(common),
               only_on_disk=[k for k in D if k not in L], only_live=[k for k in L if k not in D], states_differ=states, new_differs=new,
               pose_mm=worst[0], pose_deg=worst[1], joints_rad=joints, picture_time_us=off, first_difference=first,
               ever_moved=sorted({t["part"] for x in live for t in x["things"] if t["state"] == "moved"}), new_at_end=len(live[-1]["new"]),
               pictures_recorded_and_sent=ends, unknown_pictures=len(none), ok=bool(ok))
    print(json.dumps(row), flush=True)
    return report_result("same answers", ok)


def lab(a):
    """The cameras' own recording. Nobody touched anything: every moved, gone and new is false."""
    rec, bad = a.out + "/rec", 0
    info = as_recorded(rec, a.recording, a.takes_root, a.joints_hz)
    if a.every:
        bad = against_disk(a, rec, info)
    else:
        run = play(a, a.out, rec, info, relayed=False)
        run["calib_offsets"] = offsets(a.calib)
        with open(a.out + "/run.json", "w") as f:
            json.dump(run, f)
        bad = run["exit"] or int(run["ended_early"])
        times(a.out)
    print(open(a.out + "/live.log").read()[-1500:])
    return untouched(a.out) or bad


def untouched(d):
    """What the reports of an untouched table say: every false one, and what is hidden or unsure when."""
    run, live = load(d)
    begin, sets = run["shifts"][0]["first"], [("live", live)]
    if os.path.exists(d + "/disk.jsonl"):
        sets.insert(0, ("disk", report.read(d + "/disk.jsonl")))
        for x in sets[0][1]:
            x["recorded"] = x["picture_time"]
    false = 0
    for name, L in sets:
        says, calm = {}, []
        for x in L:
            for t in x["things"]:
                if t["state"] != "there":
                    says.setdefault((t["state"], t["part"]), []).append(x)
            for n in x["new"]:
                says.setdefault(("new", n["new_id"]), []).append(x)
            calm.append(all(t["state"] == "there" for t in x["things"]))
        at = [(x["recorded"] - begin) / S for x in L]
        wrong = {k: v for k, v in says.items() if k[0] in ("moved", "gone", "new")}
        false += len(wrong)
        print(f"{name}: {len(L)} reports over {at[-1] - at[0]:.1f} s, longest without one {np.diff(at).max():.2f} s, {sum(calm)} with everything there; "
              f"false: {sum(map(len, wrong.values()))}")
        for (state, part), X in sorted(says.items(), key=lambda kv: (kv[0][0] not in ("moved", "gone", "new"), kv[1][0]["n"])):
            t = [(x["recorded"] - begin) / S for x in X]
            cuts = [0, *(np.flatnonzero(np.diff([x["n"] for x in X]) > 1) + 1), len(X)]
            print(f"    {state} {part}: {len(X)} reports, s " + ", ".join(f"{t[i]:.1f}-{t[j - 1]:.1f}" for i, j in zip(cuts, cuts[1:])))
    return report_result("nothing false of an untouched table", not false)


def report_result(what, ok):
    print(("PASS " if ok else "FAIL ") + what, flush=True)
    return 0 if ok else 1


def realtime(a, faults):
    """B's run: the same recording and the same times, with or without the faults."""
    todo, change, length = plan(a.change_in)
    rec, tail = a.out + "/rec", a.out + "/tail"
    info = record(rec, [(a.before, change), (a.after, length - change)], 4000 * S, a.right_ms)
    more = (tail, record(tail, [(a.after, 20.0)], 6000 * S, a.right_ms)) if faults else None
    run = play(a, a.out, rec, info, todo if faults else (), tail=more)
    run.update(truth=truth(a), change=info["begins"][1], change_in=a.change_in, calib_offsets=offsets(a.calib))
    with open(a.out + "/run.json", "w") as f:
        json.dump(run, f)
    for d in (rec, tail):
        shutil.rmtree(d, ignore_errors=True)
    run, L = load(a.out)
    print(f"{len(L)} reports, exit {run['exit']}, ended early: {run['ended_early']}, relay {run['relay']}")
    print(open(a.out + "/live.log").read()[-1800:])
    return run["exit"] or int(run["ended_early"])


def offsets(calib):
    from teleop_recon import calib_io
    from teleop_recon.urdf import REPO_URDF
    rig = calib_io.load_rig(calib, REPO_URDF, True)
    return {c: rig.cameras[c].t_depth for c in CAMS}


def judge(calms, faulty):
    """B. calms: undisturbed runs of the same recording. Two real-time runs of the same code can end differently (ADR 0040 amendment 20 item
    6), so a report is the faults' only if none of them says the same of that part at that stage. What is untrue counts whoever says it."""
    calms, (run, L) = [load(d) for d in calms], load(faulty)
    T, change = run["truth"], run["change"]
    if any(cr["change"] != change or cr["shifts"][0]["stamps"] != run["shifts"][0]["stamps"] for cr, _ in calms):
        raise SystemExit("the runs didn't play the same recording")
    recorded = [np.array([x["recorded"] for x in C]) for _, C in calms]

    def stage(x):                                                       # the undisturbed runs' reports at that picture time
        return [C[i] for (_, C), r in zip(calms, recorded) for i in np.flatnonzero(np.abs(r - min(x["recorded"], r[-1])) <= SLACK_S * S)]

    def said(x, t):                                                     # by an undisturbed run
        m = np.array(T["parts"][t["part"]]["middle"])
        for y in stage(x):
            u = next(u for u in y["things"] if u["part"] == t["part"])
            if u["state"] == t["state"] and (t["state"] == "gone" or one_place(places(u), places(t), m, t["free_axis"])):
                return True
        return False

    def centre(n):
        return middle(np.array(n["hull"]["vertices"]))

    def said_new(x, n):
        return any(np.linalg.norm(centre(u) - centre(n)) < NEW_M for y in stage(x) for u in y["new"])

    def is_true(x, t):                                                  # None: nobody knows
        p = T["parts"][t["part"]]
        if x["recorded"] < change:
            return False
        if p["what"] is None:
            return None
        if t["state"] == "gone":
            return p["what"] == "taken away"
        return p["what"] not in ("still", "taken away") and p["T"] is not None and one_place(places(t), [p["T"]], np.array(p["middle"]), t["free_axis"])

    def wrongs(X, against_calm=True):
        out = []
        for x in X:
            for t in x["things"]:
                if t["state"] in ("moved", "gone"):
                    if against_calm and not said(x, t):
                        out.append((x["n"], t["part"], t["state"], "no undisturbed run says it"))
                    if is_true(x, t) is False:
                        out.append((x["n"], t["part"], t["state"], "untrue"))
            for n in x["new"]:
                if against_calm and not said_new(x, n):
                    out.append((x["n"], n["new_id"], "new", "no undisturbed run says it"))
                if x["recorded"] < change or not any(np.linalg.norm(centre(n) - np.array(k["middle"])) < NEW_M for k in T["new"]):
                    out.append((x["n"], n["new_id"], "new", "untrue"))
        return out

    def found(X, r, since):
        """{what is true: s from since to the first report that says it}"""
        out = {}
        for x in X:
            for t in x["things"]:
                if t["state"] in ("moved", "gone") and x["recorded"] >= change and is_true(x, t):
                    out.setdefault(t["part"] + " " + t["state"], round((x["seen"] - since) / S, 2))
            for n in x["new"]:
                for k in T["new"]:
                    if x["recorded"] >= change and np.linalg.norm(centre(n) - np.array(k["middle"])) < NEW_M:
                        out.setdefault("new " + k["name"], round((x["seen"] - since) / S, 2))
        return out
    fails = [w for w in (("the live scan ended early or with an error", run["exit"] or run["ended_early"]), ("an undisturbed run failed", any(cr["exit"] or cr["ended_early"] for cr, _ in calms))) if w[1]]
    # whose pictures, in which order, how old
    real = {c: {t + h["shift"] for h in run["shifts"] for t in h["stamps"][c]} for c in CAMS}
    off, last = run["calib_offsets"], {}
    for x in L:
        for c, t in x["at"].items():
            if t not in real[c]:
                fails.append((x["n"], c, "a picture nobody took"))
            if t <= last.get(c, 0):
                fails.append((x["n"], c, "a picture once more, or an older one"))
            last[c] = t
        if abs(x["picture_time"] - max(t + off[c] * S for c, t in x["at"].items())) > 1000:
            fails.append((x["n"], "picture_time is no picture's"))
        x["age"] = (x["seen"] - min(x["at"].values())) / S                             # by the rig's clock
        x["says"] = max(v for v in x["picture_age_ms"].values() if v is not None) / 1e3    # by the report
        if max(x["age"], x["says"]) > OLDEST_S:
            fails.append((x["n"], f"a picture {x['age']:.2f} s old, by the report {x['says']:.2f} s"))
    W = wrongs(L)
    fails += W
    for _, C in calms:
        U = wrongs(C, False)
        print("an undisturbed run by itself: untrue", len(U), sorted({" ".join(map(str, w[1:3])) for w in U}), "| oldest picture",
              round(max((x["seen"] - min(x["at"].values())) / S for x in C), 2), "s")
    ends = [f["begin"] for f in run["faults"][1:]] + [2 ** 63]
    print(f"{'fault':28}{'s':>6} | while: reports (both cameras), longest silence s | false while, after | oldest s (by the report) | report_time off ms | both again after s")
    for f, nxt in zip(run["faults"], ends):
        D = [x for x in L if f["begin"] <= x["seen"] < f["end"]]
        A = [x for x in L if f["end"] <= x["seen"] < nxt]
        gap = np.diff([f["begin"], *(x["seen"] for x in D), f["end"]]).max() / S
        again = next(((x["seen"] - f["end"]) / S for x in A if len(x["at"]) == 2), None)
        if again is None:
            fails.append((f["name"], "no report with both cameras after it"))
        n = [len({w[0] for w in W} & {x["n"] for x in X}) for X in (D, A)]
        both = D + A
        print(f"{f['name']:28}{(f['end'] - f['begin']) / S:6.1f} | {len(D)} ({sum(len(x['at']) == 2 for x in D)}), {gap:.1f} | {n[0]}, {n[1]} | "
              + (f"{max(x['age'] for x in both):.2f} ({max(x['says'] for x in both):.2f}) | {max(abs(x['report_time'] - x['seen']) for x in both) / 1e6:.0f}" if both else "- | -")
              + f" | {'never' if again is None else f'{again:.2f}'}", flush=True)
    # the change that nobody could see
    f = next(f for f in run["faults"] if f["name"] == {"cut": "all cut", "joints": "joints"}[run["change_in"]])
    hidden = f["begin"] < change + run["shifts"][0]["shift"] < f["end"]
    a, b = {}, found(L, run, f["end"])
    for cr, C in calms:                                                 # the soonest of them
        for k, s in found(C, cr, change + cr["shifts"][0]["shift"]).items():
            a[k] = min(s, a.get(k, s))
    print("the change, s after it without a fault:", a, "| s after the fault's end:", b)
    if not hidden or not a:
        fails.append("the change was not inside the fault, or the undisturbed run found nothing of it")
    for k, s in a.items():
        if k not in b or b[k] > s + LATER_S:
            fails.append((k, "not reported right after the fault"))
    if run["relay"]["twice"] < 3 or run["relay"]["cut"] != 3:
        fails.append(f"the relay's faults didn't happen: {run['relay']}")
    groups = {}
    for n, *why in fails:
        groups.setdefault(" ".join(map(str, why)), []).append(n)
    print(len(fails), "failures")
    for why, n in groups.items():
        print(f"    {why}: {len(n)}, the first in report {n[0]}, the last in {n[-1]}")
    return report_result("when it goes wrong", not fails)


# ---- over a network --------------------------------------------------------------------------------------------------
# "serve" where the cameras are, "over" where the live scan is: it is given user@host as at the robot and makes its own ssh; the joints
# come over UDP, as from RobotHost.

def serve(a):
    """The cameras' and the robot's side: plays the recording once somebody asks for the joints. Its times go into serve.json."""
    base = tempfile.mkdtemp(prefix="sr-")
    folder, rec, host = base + "/f", base + "/rec", RobotHost(a.address)
    info = record(rec, [(a.before, a.before_seconds), (a.after, a.seconds)], 4000 * S, a.right_ms)
    exe = femtod(a.femtod)
    os.makedirs(folder)
    print("ready", folder, host.port, flush=True)
    if not host.asked.wait(600):
        print("nobody asked for the joints in 10 minutes")
        shutil.rmtree(base, ignore_errors=True)
        return 1
    fd = Femtod(exe, folder, rec)
    shift = fd.shift()
    with open(a.out + "/serve.json", "w") as f:
        json.dump(dict(shift=shift, real_minus_mono=time.time_ns() - time.monotonic_ns(), **info), f)
    host.follow(rec, shift)
    time.sleep(max(shift + info["last"] - time.monotonic_ns(), 0) / S + 3)
    print(json.dumps({c["label"]: {k: v for k, v in c.items() if k.startswith("depth_tap")} for c in fd.status()["cameras"]}))
    fd.stop()
    shutil.copy(folder + ".log", a.out + "/femtod.log")
    shutil.rmtree(base, ignore_errors=True)
    return 0


def over(a):
    """The live scan's side: runs it until the pictures have ended for 25 s. A cut is KIND:BEGIN:SECONDS, from the first report on. hold: its
    ssh is stopped, as if the network had gone; end: its ssh is killed, and a new one fails until the time is over."""
    bin_, out, seen, ended, cuts, happened = tempfile.mkdtemp(prefix="sr-bin-"), a.out, [], threading.Event(), [], []
    for c in a.cut or []:
        kind, *t = c.split(":")
        if kind not in ("hold", "end") or len(t) != 2:
            raise SystemExit(f"--cut {c}: hold or end:BEGIN:SECONDS")
        cuts.append((kind, *map(float, t)))
    with open(bin_ + "/ssh", "w") as f:
        f.write(f'#!/bin/sh\n[ -e {bin_}/no ] && {{ echo "refused by the rig" >&2; exit 255; }}\nexec {shutil.which("ssh")} "$@"\n')
    os.chmod(bin_ + "/ssh", 0o755)
    with open(out + "/live.log", "w") as f:
        proc = subprocess.Popen(live_argv(a, out + "/live.jsonl", "--source", a.source, "--joints", a.joints, "--source-log", out + "/source.jsonl"),
                                stdout=f, stderr=f, cwd=os.path.dirname(HERE), env={**os.environ, "PATH": bin_ + ":" + os.environ["PATH"]})
    threading.Thread(target=watch, args=(out + "/live.jsonl", seen, ended), daemon=True).start()

    def wait(until):                                                    # False: the live scan has ended
        while time.monotonic() < until and proc.poll() is None:
            time.sleep(0.05)
        return proc.poll() is None
    begun = time.monotonic()
    while not seen and time.monotonic() - begun < 600 and wait(time.monotonic() + 0.1):
        pass
    for kind, begin, seconds in cuts if seen else []:
        if not wait(seen[0] / S + begin):
            break
        pid = int(subprocess.run(["pgrep", "-P", str(proc.pid), "-x", "ssh"], capture_output=True, text=True, check=True).stdout)
        if kind == "end":
            open(bin_ + "/no", "w").close()
        b = time.monotonic_ns()
        os.kill(pid, signal.SIGSTOP if kind == "hold" else signal.SIGKILL)
        wait(time.monotonic() + seconds)
        if kind == "end":
            os.unlink(bin_ + "/no")
        else:
            try:
                os.kill(pid, signal.SIGCONT)
            except ProcessLookupError:                                  # the live scan ended meanwhile, and its ssh with it
                pass
        happened.append(dict(name=kind, begin=b, end=time.monotonic_ns()))
    while seen and time.monotonic() - seen[-1] / S < 25 and wait(time.monotonic() + 0.2):
        pass
    early = proc.poll() is not None
    if not early:
        proc.send_signal(signal.SIGINT)
    code = proc.wait(60)
    ended.set()
    time.sleep(0.1)
    with open(out + "/run.json", "w") as f:
        json.dump(dict(faults=happened, seen=seen, exit=code, ended_early=early, real_minus_mono=time.time_ns() - time.monotonic_ns()), f)
    shutil.rmtree(bin_, ignore_errors=True)
    print(open(out + "/live.log").read()[-3000:])
    return times(out) or code or int(early) or int(len(happened) != len(cuts))


def times(d):
    with open(d + "/source.jsonl", encoding="utf-8") as f:
        L = [e for e in map(json.loads, f) if e["report_ns"] is not None]
    if len(L) < 2:
        print("no reports: nothing measured")
        return 1
    E = [(v, e["report_ns"]) for e in L for v in e["cameras"].values()]
    span = (L[-1]["report_ns"] - L[0]["report_ns"]) / S
    for what, x in (("stamp to report", [r - v["depth_ns"] for v, r in E]), ("stamp to service", [v["received_ns"] - v["depth_ns"] for v, _ in E]),
                    ("service to sent", [v["sent_ns"] - v["received_ns"] for v, _ in E]), ("sent to arrival", [v["arrived_ns"] - v["sent_ns"] for v, _ in E]),
                    ("arrival to handed on", [v["handed_on_ns"] - v["arrived_ns"] for v, _ in E]), ("handed on to report", [r - v["handed_on_ns"] for v, r in E])):
        print(f"{what:22} median {np.median(x) / 1e6:6.0f} ms, 95th percentile {np.percentile(x, 95) / 1e6:6.0f} ms")
    at = [L[0]["report_ns"], *(e["report_ns"] for e in L)]
    print(f"{len(L)} reports in {span:.0f} s ({sum(len(e['cameras']) > 1 for e in L)} with both cameras), {sum(v['bytes'] for v, _ in E) / span / 1e6:.2f} MB a second in the reported pictures, "
          f"longest silence {np.diff(at).max() / S:.2f} s, oldest picture {max(r - v['depth_ns'] for v, r in E) / S:.2f} s")
    if not os.path.exists(d + "/run.json"):
        return 0
    with open(d + "/run.json", encoding="utf-8") as f:
        run = json.load(f)
    if len(run["seen"]) != len(L):
        print(f"{len(run['seen'])} reports seen, {len(L)} in the source's log: the faults are not measured")
        return 1
    for x in run["faults"]:                                              # by this machine's clock; the ages by the live scan's idea of the robot's
        after = [(s, e) for s, e in zip(run["seen"], L) if s >= x["end"]]
        if not after:
            print(f"{x['name']}: no report after it")
            return 1
        both = next((s for s, e in after if len(e["cameras"]) > 1), None)
        gap = max(b - a for a, b in zip(run["seen"], run["seen"][1:]) if b > x["begin"] and a < x["end"])
        first = after[0][1]
        print(f"{x['name']} for {(x['end'] - x['begin']) / S:.1f} s: longest silence {gap / S:.2f} s; the first report {(after[0][0] - x['end']) / S:.2f} s after its end, its oldest "
              f"picture {(first['report_ns'] - min(v['depth_ns'] for v in first['cameras'].values())) / S:.2f} s old; both cameras "
              + ("never" if both is None else f"{(both - x['end']) / S:.2f} s after its end"))
    return 0


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = a.add_subparsers(dest="do", required=True)
    for name in ("same", "calm", "faults", "serve", "over"):
        p = sub.add_parser(name)
        for x in ("--scan", "--calib", "--before", "--after", "--truth-before", "--truth-after", "--out"):
            p.add_argument(x, required=x in dict(serve=("--before", "--after", "--out"), over=("--scan", "--calib", "--before", "--out")).get(name, (x,)))
        if name == "serve":
            p.add_argument("--address", default="127.0.0.1", help="where the joints are asked for: this machine's address on the network between the two")
            p.add_argument("--before-seconds", type=float, default=5.0, help="of the unchanged table")
        if name == "over":
            p.add_argument("--source", required=True, help="user@host:DIR, DIR as serve says it")
            p.add_argument("--joints", required=True, help="HOST:PORT, the port as serve says it")
            p.add_argument("--cut", action="append", metavar="hold|end:BEGIN:SECONDS", help="the live scan's own ssh stands still, or ends")
        for x in ("--takes-root", "--femtod"):
            p.add_argument(x)
        p.add_argument("--right-ms", type=float, help="the right camera's stamps this much after the left's; without it, as they were recorded")
        p.add_argument("--wobble-deg", type=float, default=0.0, help="same: the joints read this much more and less, so that a wrong moment shows")
        p.add_argument("--seconds", type=float, default=17.0, help="same, serve: of the changed table")
        p.add_argument("--change-in", choices=("cut", "joints"), default="cut", help="in which fault the table changes")
    p = sub.add_parser("lab")
    for x in ("--scan", "--calib", "--before", "--recording", "--out"):
        p.add_argument(x, required=True)
    for x in ("--takes-root", "--femtod"):
        p.add_argument(x)
    p.add_argument("--every", action="store_true", help="no picture is left out, and the reports are compared with the ones from the disk")
    p.add_argument("--joints-hz", type=float, default=10.0, help="at most this many of the take's readings a second, as the observer sends (0: all)")
    sub.add_parser("untouched").add_argument("dir")
    p = sub.add_parser("compare")
    p.add_argument("--out", required=True)
    p.add_argument("--scan", required=True)
    p = sub.add_parser("judge")
    p.add_argument("calm", nargs="+")
    p.add_argument("faulty")
    sub.add_parser("times").add_argument("dir")
    a = a.parse_args()
    if a.do == "judge":
        return judge(a.calm, a.faulty)
    if a.do == "times":
        return times(a.dir)
    if a.do == "untouched":
        return untouched(a.dir)
    for k, v in vars(a).items():
        if isinstance(v, str) and ("$" in v or "*" in v):
            hit = glob.glob(os.path.expandvars(v))
            setattr(a, k, hit[0] if len(hit) == 1 else os.path.expandvars(v))
    a.out = os.path.abspath(a.out)
    os.makedirs(a.out, exist_ok=True)
    if a.do == "compare":
        return compare(a)
    if a.do == "lab":
        return lab(a)
    if a.do in ("serve", "over"):
        return serve(a) if a.do == "serve" else over(a)
    return same(a) if a.do == "same" else realtime(a, a.do == "faults")


if __name__ == "__main__":
    sys.exit(main())
