#!/usr/bin/env python3
"""The second table's two fixed cameras: pictures of the second physics, handed out as femtod hands out the robot's (docs/femtod-protocol.md 2 and 9).

    second_table_cameras.py --description <scene.json> --table table.json --tap <socket> --out <folder for the three sockets>
                            [--picture-delay-ms 0] [--rate 5] [--colour-every 5] [--workers 8] [--log FILE] [--ready FILE]

The Isaac bridge's --tap sends every state of the arm and of the things; a picture shows the newest complete one, and its stamp is that state's
own time on the monotonic clock. Both cameras see the same moment. A thing is drawn where its body in the recording stands, moved by what the
physics moved it since the start. --picture-delay-ms holds finished pictures back, as a network would.
Not as with the robot's cameras: fewer pictures a second (the ``status`` answer says how many), a colour picture comes only with some depth
pictures and makes those late, and both cameras' pictures are of one moment.

--fault frozen | beside: made-up faults for second_table_check.py: the first picture over and over with new stamps; a thing drawn 30 mm beside itself.
"""
from __future__ import annotations

import argparse
import collections
import json
import multiprocessing as mp
import os
import signal
import socket
import struct
import sys
import threading
import time

for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import numpy as np  # noqa: E402

from teleop_isaac import wire  # noqa: E402

SIDES = ("left", "right")
HEADER = struct.Struct("<4sHHIIHHHHQQQQQII4s4s")
DEPTH, COLOUR = (640, 576), (1280, 720)          # what a picture has when nothing else is said; the set's own cameras say it (Drawing)
CLIENTS, STUCK_S, RING = 4, 5.0, 30
MOTORS = (1, 2, 3, 4, 5, 10)                    # the order of the scan's joints (teleop_recon.urdf)
BESIDE_M = 0.03


# -------------------------------------------------------------------------------------------------------------- the message
def pack_rvl(depth):
    """RVL1 of a uint16 picture: pairs of runs (zeros, readings), each reading as the difference to the last one."""
    v = np.asarray(depth, np.uint16).ravel().astype(np.int64)
    on = np.flatnonzero(v)
    some = v[on]
    change = np.flatnonzero(np.diff(np.r_[0, (v > 0).astype(np.int8), 0]))
    starts, ends = change[::2], change[1::2]
    zeros = starts - np.r_[0, ends[:-1]] if len(starts) else np.zeros(0, np.int64)
    d = np.diff(np.r_[0, some])
    d = np.where(d >= 0, 2 * d, -2 * d - 1)
    runs = ends - starts
    # where each number stands among all: before a run's readings come its two counts
    first = np.r_[0, np.cumsum(runs)[:-1]] + 2 * np.arange(len(runs)) if len(runs) else np.zeros(0, np.int64)
    left = len(v) - (ends[-1] if len(ends) else 0)
    out = np.empty(len(some) + 2 * len(runs) + (2 if left else 0), np.int64)
    if len(runs):
        out[first], out[first + 1] = zeros, runs
        out[np.arange(len(some)) + 2 * np.repeat(np.arange(1, len(runs) + 1), runs)] = d
    if left:
        out[-2:] = left, 0
    groups = np.ones(len(out), np.int64)
    for k in range(1, 7):
        groups += out >= 1 << 3 * k
    at = np.r_[0, np.cumsum(groups)]
    nibbles = np.zeros(-(-int(at[-1]) // 8) * 8, np.uint32)
    for k in range(int(groups.max()) if len(groups) else 0):
        m = groups > k
        nibbles[at[:-1][m] + k] = (out[m] >> 3 * k & 7) | np.where(groups[m] > k + 1, 8, 0)
    w = nibbles.reshape(-1, 8)
    words = np.zeros(len(w), np.uint32)
    for k in range(8):
        words |= w[:, k] << np.uint32(28 - 4 * k)
    return words.astype("<u4").tobytes()


class Picture:
    __slots__ = ("seq", "depth_ns", "received_ns", "color_ns", "size", "colour", "rvl", "jpeg")

    def __init__(self, depth_ns, rvl, received_ns, jpeg=b"", size=DEPTH, colour=COLOUR):
        self.depth_ns, self.rvl, self.received_ns, self.jpeg, self.size, self.colour, self.seq = depth_ns, rvl, received_ns, jpeg, size, colour, 0
        self.color_ns = depth_ns if jpeg else 0

    def message(self, asked_ns, sent_ns):
        c = self.colour if self.jpeg else (0, 0)
        return HEADER.pack(b"FDP1", HEADER.size, 0, self.seq & 0xFFFFFFFF, 1000, *self.size, *c, self.depth_ns, self.color_ns, self.received_ns, asked_ns, sent_ns,
                           len(self.rvl), len(self.jpeg), b"RVL1", b"MJPG" if self.jpeg else bytes(4)) + self.rvl + self.jpeg


class Camera:
    """One depth socket: what femtod's depth tap does, for pictures put in with ``give``."""

    def __init__(self, path, label, period_ns=200_000_000, stuck_s=STUCK_S, sizes=(DEPTH, COLOUR)):
        self.sizes = sizes
        self.label, self.period_ns, self.stuck_s, self.path = label, period_ns, stuck_s, path
        self.ring, self.new = collections.deque(maxlen=RING), threading.Condition()
        self.count = self.colours = self.sent = self.clients = 0
        self.closed = False
        self.socket = listening(path)
        threading.Thread(target=self._accept, daemon=True).start()

    def give(self, p):
        with self.new:
            if self.ring and p.depth_ns <= self.ring[-1].depth_ns:
                return False                    # never back in time
            self.count += 1
            self.colours += bool(p.jpeg)
            p.seq = self.count
            self.ring.append(p)
            self.new.notify_all()
        return True

    def pick(self, near_ns, last_ns):
        """The picture that answers a request now, or None: wait. Called with ``new`` held."""
        fresh = [p for p in self.ring if p.depth_ns > last_ns]
        if not fresh:
            return None
        if near_ns == 0:
            return fresh[-1]
        if self.ring[-1].depth_ns < near_ns - self.period_ns // 2:
            return None                         # a nearer one is still to come
        return min(fresh, key=lambda p: abs(p.depth_ns - near_ns))

    def _accept(self):
        while not self.closed:
            try:
                c, _ = self.socket.accept()
            except OSError:
                return
            with self.new:
                full = self.clients >= CLIENTS
                self.clients += not full
            if full:
                c.close()
            else:
                threading.Thread(target=self._serve, args=(c,), daemon=True).start()

    def _serve(self, c):
        want, gone = [], [False]                # the newest request that has no answer: [(near_ns, asked_ns)]

        def read():
            data = b""
            while True:
                try:
                    more = c.recv(4096)
                except OSError:
                    more = b""
                if not more:
                    break
                data += more
                n = len(data) // 8
                if n:
                    with self.new:
                        want[:] = [(struct.unpack_from("<Q", data, 8 * n - 8)[0], time.monotonic_ns())]
                        self.new.notify_all()
                    data = data[8 * n:]
            with self.new:
                gone[0] = True
                self.new.notify_all()
        c.setsockopt(socket.SOL_SOCKET, socket.SO_SNDTIMEO, struct.pack("ll", int(self.stuck_s), int(self.stuck_s % 1 * 1e6)))
        threading.Thread(target=read, daemon=True).start()
        last = 0
        try:
            while True:
                with self.new:
                    p = None
                    while not gone[0] and not self.closed:
                        p = self.pick(want[0][0], last) if want else None
                        if p:
                            break
                        self.new.wait()
                    if p is None:
                        return
                    asked = want.pop()[1]
                c.sendall(p.message(asked, time.monotonic_ns()))
                last = p.depth_ns
                with self.new:
                    self.sent += 1
        except OSError:                         # gone, or it took nothing for five seconds
            pass
        finally:
            try:
                c.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            c.close()
            with self.new:
                self.clients -= 1

    def state(self, now_ns):
        with self.new:
            r = list(self.ring)
            span = (r[-1].depth_ns - r[0].depth_ns) / 1e9 if len(r) > 1 else 0
            fps = round((len(r) - 1) / span, 2) if span else 0.0
            coloured = sum(bool(p.jpeg) for p in r)
            return dict(label=self.label, serial=f"second-table-{self.label}", state="streaming" if r else "starting", reason="" if r else "no picture yet",
                        depth=dict(width=self.sizes[0][0], height=self.sizes[0][1], fps_measured=fps, frames=self.count),
                        color=dict(width=self.sizes[1][0], height=self.sizes[1][1], fps_measured=round(coloured / span, 2) if span else 0.0, frames=self.colours),
                        ring_frames=len(r), last_depth_age_ms=round((now_ns - r[-1].depth_ns) / 1e6, 1) if r else None,
                        depth_tap_clients=self.clients, depth_tap_sent=self.sent, depth_tap_unstamped=0, depth_tap_cost_us=0)

    def close(self):
        with self.new:
            self.closed = True
            self.new.notify_all()
        close(self.socket, self.path)


def listening(path):
    if len(os.fsencode(path)) > 107:
        raise ValueError(f"{path} is too long for a socket")
    if os.path.exists(path):
        os.unlink(path)
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    s.bind(path)
    os.chmod(path, 0o600)
    s.listen(8)
    return s


def close(s, path):
    try:
        s.shutdown(socket.SHUT_RDWR)            # wakes the accept
    except OSError:
        pass
    s.close()
    if os.path.exists(path):
        os.unlink(path)


class Control:
    """control.sock: ``status`` and nothing else; there is no camera to change."""

    def __init__(self, path, cameras, rate):
        self.path, self.cameras, self.rate, self.began = path, cameras, rate, time.monotonic()
        self.socket = listening(path)
        threading.Thread(target=self._accept, daemon=True).start()

    def status(self):
        now = time.monotonic_ns()
        return dict(ok=True, event="status", version="second-table-1", pid=os.getpid(), uptime_s=round(time.monotonic() - self.began, 1),
                    config=dict(depth_mode="simulated", depth_fps=self.rate, color_fps=self.rate, color="x".join(map(str, self.cameras[0].sizes[1])), ring_s=RING / self.rate),
                    cameras=[c.state(now) for c in self.cameras], job=None, last_job=None)

    def _accept(self):
        while True:
            try:
                c, _ = self.socket.accept()
            except OSError:
                return
            threading.Thread(target=self._serve, args=(c,), daemon=True).start()

    def _serve(self, c):
        try:
            with c, c.makefile("rwb") as f:
                for line in f:
                    said = line.decode("utf-8", "replace").strip()
                    if not said:
                        continue
                    a = self.status() if said == "status" else dict(ok=False, error="bad_request", message=f"a simulated camera answers only 'status', not {said[:40]!r}")
                    f.write(json.dumps(a, separators=(",", ":")).encode() + b"\n")
                    f.flush()
        except OSError:
            pass

    def close(self):
        close(self.socket, self.path)


# ----------------------------------------------------------------------------------------------------------- the second physics
class Tap:
    """The bridge's copy of its states: the last second of the arm's joints and the newest complete state of the things."""

    def __init__(self):
        self.arm, self.world, self._parts = collections.deque(maxlen=200), None, {}
        self.lock = threading.Lock()

    def take(self, d):
        kind = wire.kind_of(d)
        if kind == wire.STATE:
            s = wire.decode_state(d)
            at = {m[0]: m[1] for m in s[3]} if s else {}
            if all(m in at for m in MOTORS):
                with self.lock:
                    self.arm.append((s[0], np.array([at[m] for m in MOTORS], float)))
        elif kind == wire.WORLD:
            w = wire.decode_world(d)
            if w is None:
                return
            sensed, snapshot, _, part, parts, objects = w
            if self._parts.get("of") != (sensed, snapshot):
                self._parts = {"of": (sensed, snapshot)}
            self._parts[part] = objects
            if all(k in self._parts for k in range(parts)):
                with self.lock:
                    self.world = (sensed, {o.id: o.pose for k in range(parts) for o in self._parts[k]})

    def now(self):
        """(monotonic ns, joints (6,), {id: pose}) of the newest moment both are known for, or None."""
        with self.lock:
            w, arm = self.world, list(self.arm)
        if w is None or not arm:
            return None
        t = w[0]
        k = next((i for i in range(len(arm) - 1, -1, -1) if arm[i][0] <= t), None)
        if k is None:
            return None                         # the arm's states begin after it
        a, b = arm[k], arm[min(k + 1, len(arm) - 1)]
        share = (t - a[0]) / (b[0] - a[0]) if b[0] > a[0] else 0.0
        return t, a[1] + share * (b[1] - a[1]), w[1]


def matrix(pose):
    """(4, 4) of a wire pose: x y z qw qx qy qz."""
    x, y, z, w, i, j, k = pose
    n = np.sqrt(w * w + i * i + j * j + k * k)
    w, i, j, k = w / n, i / n, j / n, k / n
    return np.array([[1 - 2 * (j * j + k * k), 2 * (i * j - k * w), 2 * (i * k + j * w), x], [2 * (i * j + k * w), 1 - 2 * (i * i + k * k), 2 * (j * k - i * w), y],
                     [2 * (i * k - j * w), 2 * (j * k + i * w), 1 - 2 * (i * i + j * j), z], [0, 0, 0, 1.0]])


class Things:
    """What table.json says of the things: which id is which body, and where it stood when nothing had moved it."""

    def __init__(self, table, beside=False):
        self.of = {v["id"]: (v["body"], v["T_ref"]) for v in table["parts"].values() if v != "absent"}
        self.names = [b for b, _ in self.of.values()]
        self.aside = self.names[0] if beside and self.names else None

    def moved(self, poses):
        out = {}
        for i, (body, ref) in self.of.items():
            T = np.eye(4)
            if i in poses:
                T = matrix(poses[i])
                T[:3, 3] -= T[:3, :3] @ np.asarray(ref, float)
            if body == self.aside:
                T[0, 3] += BESIDE_M
            out[body] = T
        return out


# ------------------------------------------------------------------------------------------------------------- the drawing
class Order:
    """Gives a camera its pictures in the order of their moments, whichever is drawn first."""

    def __init__(self):
        self.waiting, self.done = collections.deque(), {}

    def begin(self, k):
        self.waiting.append(k)

    def end(self, k, p):
        """p: the picture, or None when it failed. Returns those that may go now."""
        self.done[k] = p
        out = []
        while self.waiting and self.waiting[0] in self.done:
            q = self.done.pop(self.waiting.popleft())
            if q is not None:
                out.append(q)
        return out


def draw(pictures, jobs, results):
    """A worker: takes (k, side, ns, q, moved, coloured), gives back the packed depth picture, or the colour picture of that moment."""
    from second_table_pictures import Moment

    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_DFL)
    while True:
        job = jobs.get()
        if job is None:
            return
        k, side, ns, q, moved, coloured = job
        try:
            at = Moment(q, moved)
            results.put((k, side, ns, coloured, pictures.jpeg(side, at, k) if coloured else pack_rvl(pictures.depth(side, at, k)), None))
        except Exception as e:                  # said by the main process; the next picture may be well
            results.put((k, side, ns, coloured, b"", f"{type(e).__name__}: {e}"))


class Drawing:
    def __init__(self, a, table):
        from second_table_pictures import Pictures

        self.a, self.things = a, Things(table, a.fault == "beside")
        self.pictures = Pictures(a.description, self.things.names)
        self.sizes = {s: tuple(tuple(int(v) for v in self.pictures.rig[f"{s}_{c}"].size) for c in ("depth", "color")) for s in SIDES}
        self.pictures.warm()
        ctx = mp.get_context("fork")            # before any thread: the workers share what has been cast
        self.jobs, self.results = ctx.Queue(), ctx.Queue()
        self.workers = [ctx.Process(target=draw, args=(self.pictures, self.jobs, self.results), daemon=True) for _ in range(a.workers)]
        for w in self.workers:
            w.start()
        self.order, self.busy, self.k, self.skipped, self.failed, self.first, self.both = {s: Order() for s in SIDES}, 0, 0, 0, 0, {}, {}
        self.lock = threading.Lock()

    def ask(self, moment):
        ns, q, poses = moment
        with self.lock:
            k, n = self.k + 1, self.a.colour_every     # one side's colour at a time: they do not hold each other up
            coloured = [n > 0 and (k + i * (n // 2)) % n == 1 % n for i in range(len(SIDES))]
            jobs = len(SIDES) + sum(coloured)
            if self.busy + jobs > len(self.workers):
                self.skipped += 1
                return False
            self.busy, self.k = self.busy + jobs, k
            for s in SIDES:
                self.order[s].begin(k)
        moved = self.things.moved(poses)
        for s, c in zip(SIDES, coloured):       # a colour picture and its depth are drawn side by side, and go out together
            self.both[k, s] = 1 + c
            for what in (True, False)[not c:]:
                self.jobs.put((k, s, ns, q, moved, what))
        return True

    def collect(self, give, log):
        parts = {}
        while True:
            r = self.results.get()
            if r is None:
                return
            k, side, ns, coloured, data, wrong = r
            got = parts.setdefault((k, side), {})
            got[coloured] = (data, wrong)
            with self.lock:
                self.busy -= 1
            if len(got) < self.both[k, side]:
                continue
            del parts[k, side], self.both[k, side]
            rvl, jpeg, wrong = got[False][0], got.get(True, (b"",))[0], next((w for _, w in got.values() if w), None)
            if wrong:
                self.failed += 1
                print(f"[cameras] picture {k} of {side} failed: {wrong}", file=sys.stderr, flush=True)
            p = None if wrong else Picture(ns, rvl, time.monotonic_ns(), jpeg, *self.sizes[side])
            if p and self.a.fault == "frozen":
                rvl, jpeg = self.first.setdefault((side, bool(jpeg)), (p.rvl, p.jpeg))
                p.rvl, p.jpeg = self.first.setdefault((side, False), (rvl, b""))[0], jpeg
            with self.lock:
                ready = self.order[side].end(k, p)
            for q in ready:
                give(side, q)

    def stop(self):
        for _ in self.workers:
            self.jobs.put(None)
        self.results.put(None)
        for w in self.workers:
            w.join(3)
            if w.is_alive():
                w.terminate()


def ages(log, what):
    v = sorted(log)
    return f"{what} {v[len(v) // 2]:.0f} ms (95 % under {v[min(len(v) - 1, int(0.95 * len(v)))]:.0f})" if v else f"{what} -"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--description", required=True), ap.add_argument("--table", required=True), ap.add_argument("--tap", required=True), ap.add_argument("--out", required=True)
    ap.add_argument("--picture-delay-ms", type=float, default=0.0), ap.add_argument("--rate", type=float, default=5.0)
    ap.add_argument("--colour-every", type=int, default=5, help="a colour picture with every so many-th depth picture; 0: none")
    ap.add_argument("--workers", type=int, default=8), ap.add_argument("--log", help="a JSON line per picture handed out"), ap.add_argument("--ready", help="written once the sockets are there")
    ap.add_argument("--fault", choices=("frozen", "beside"))
    a = ap.parse_args(argv)
    if a.workers < 4 or a.rate <= 0 or a.picture_delay_ms < 0:
        ap.error("--workers from 4, --rate over 0, --picture-delay-ms from 0")
    with open(a.table, encoding="utf-8") as f:
        table = json.load(f)
    if os.path.exists(a.tap):
        os.unlink(a.tap)
    drawing = Drawing(a, table)
    stop = threading.Event()
    for s in (signal.SIGTERM, signal.SIGINT):
        signal.signal(s, lambda *_: stop.set())
    tap, inbox = Tap(), socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    inbox.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
    inbox.bind(a.tap)

    def listen():
        while not stop.is_set():
            try:
                tap.take(inbox.recv(65536))
            except OSError:
                return
    threading.Thread(target=listen, daemon=True).start()
    os.makedirs(a.out, exist_ok=True)
    cams = {s: Camera(os.path.join(a.out, f"depth-{s}.sock"), s, int(1e9 / a.rate), sizes=drawing.sizes[s]) for s in SIDES}
    control = Control(os.path.join(a.out, "control.sock"), [cams[s] for s in SIDES], a.rate)
    log, plain, coloured, held = open(a.log, "w", encoding="utf-8") if a.log else None, [], [], collections.deque()
    more = threading.Condition()

    def out(side, p):
        with more:
            held.append((time.monotonic() + a.picture_delay_ms / 1000, side, p))
            more.notify()

    def release():
        while not stop.is_set():
            with more:
                if not held:
                    more.wait(0.2)
                    continue
                due, side, p = held[0]
                left = due - time.monotonic()
                if left > 0:
                    more.wait(left)
                    continue
                held.popleft()
            if cams[side].give(p):
                age = (time.monotonic_ns() - p.depth_ns) / 1e6
                (coloured if p.jpeg else plain).append(age)
                if log:
                    log.write(json.dumps(dict(camera=side, depth_ns=p.depth_ns, ready_ns=p.received_ns, age_ms=round(age, 1), colour=bool(p.jpeg))) + "\n")
                    log.flush()
    threads = [threading.Thread(target=drawing.collect, args=(out, log), daemon=True), threading.Thread(target=release, daemon=True)]
    for t in threads:
        t.start()
    if a.ready:
        with open(a.ready, "w") as f:
            f.write(f"{os.getpid()}\n")
    print(f"[cameras] up: {len(drawing.things.names)} movable things, {a.workers} drawing processes, at most {a.rate:g} pictures a second and camera", flush=True)
    last, tick, said, code = 0, time.monotonic(), time.monotonic(), 0
    while not stop.is_set():
        m = tap.now()
        if m and m[0] > last and drawing.ask(m):
            last = m[0]
        if any(not w.is_alive() for w in drawing.workers):
            print("[cameras] a drawing process ended by itself: stopped", file=sys.stderr, flush=True)
            code = 1
            break
        if time.monotonic() - said > 30:
            said = time.monotonic()
            print(f"[cameras] {cams['left'].count} + {cams['right'].count} pictures, {drawing.skipped} ticks without a free process, {drawing.failed} failed; "
                  f"{ages(plain[-300:], 'age without colour')}, {ages(coloured[-60:], 'with')}", flush=True)
        tick = max(tick + 1 / a.rate, time.monotonic() - 1 / a.rate)
        stop.wait(max(tick - time.monotonic(), 0))
    stop.set()
    drawing.stop()
    for c in (*cams.values(), control):
        c.close()
    inbox.close()
    if os.path.exists(a.tap):
        os.unlink(a.tap)
    print(f"[cameras] stopped: {cams['left'].count} + {cams['right'].count} pictures; {ages(plain, 'age without colour')}, {ages(coloured, 'with')}", flush=True)
    return code


if __name__ == "__main__":
    sys.exit(main())
