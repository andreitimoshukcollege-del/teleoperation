"""The live scan's pictures from the robot itself: the depth tap of its camera service (docs/femtod-protocol.md section 9) and the
arm's joints from RobotHost's observer (recon_wire). ``Live.lists`` gives lists of ``run.Shot``s, as ``run.replay`` does.

    Tap (a thread per camera): receives -> Live._ask (a thread): asks, makes pairs -> Live.lists: unpacks, looks up the joints -> Shots

What doesn't pass a check becomes no Shot: the live scan then says nothing, which is allowed; something false is not.
"""
from __future__ import annotations

import bisect
import json
import os
import queue
import shlex
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import traceback
from collections import Counter, deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass

import numpy as np

from ..recon_wire import DEFAULT_OBSERVER_PORT, JointObserver, ObserverError
from ..urdf import MOTORS
from .run import PAIR_S, shot

RUN_DIR = "/run/teleop-femtod"                  # femtod's, as in robot/femto/femtoctl.py
RETRY_S = 1.0               # after ssh, a socket or the joints ended
DISPLACED_S = 10.0          # ... after another observer took the joints' one place, so that two readers don't fight every second
SILENT_S = 1.0              # a camera without a good picture for this long is away: nobody waits for it
STALLED_S = 5.0             # a message that stops in its middle for this long is given up, as the service does
OLD_S = 3.0                 # no picture older than this becomes a report
EARLY_S, LATE_S = -0.05, 1.5                    # a picture reaches the service this long after its stamp
JOINTS_EACH_S = 0.05        # the joints are needed this long before and after a picture: the arm's speed is taken over it
JOINTS_GAP_S = 0.3          # ... with readings no further apart than this
JOINTS_WAIT_S = 0.5         # ... and waited for this long after the picture came
JOINTS_KEPT_S = 30.0
CLOCK_KEPT_S = 60.0
ARM = tuple(m for m in MOTORS if m != 10)       # 10 is the gripper
SOCKET_PATH = 107           # a Unix socket's longest path, bytes

HEADER = struct.Struct("<4sHHIIHHHHQQQQQII4s4s")
MAX_LEN = 8 << 20           # of the packed depth, and of the colour
NIBBLES = 8                 # of one number: 24 bits, more than any count of pixels or difference here needs
SHIFT = 28 - 4 * np.arange(8, dtype=np.uint32)


class WireError(ValueError):
    """Bytes that are not what the protocol says."""


@dataclass(frozen=True)
class Head:
    header_len: int
    seq: int
    unit_um: int
    depth_w: int
    depth_h: int
    color_w: int
    color_h: int
    depth_ns: int
    color_ns: int
    received_ns: int
    asked_ns: int
    sent_ns: int
    depth_len: int
    color_len: int


def encode_request(near_ns=0):
    return struct.pack("<Q", near_ns)


def decode_header(b) -> Head:
    """The first 80 bytes of a message; WireError for what a reader must refuse."""
    magic, n, _, *rest, depth_format, color_format = HEADER.unpack(b)
    h = Head(n, *rest)
    for bad, why in ((magic != b"FDP1", f"magic {magic!r}"), (n < HEADER.size, f"header_len {n}"),
                     (depth_format != b"RVL1", f"depth format {depth_format!r}"),
                     (h.color_len and color_format != b"MJPG", f"colour format {color_format!r}"),
                     (not (h.depth_w and h.depth_h and h.depth_len), "no depth picture"),
                     (h.depth_len % 4 or h.depth_len > MAX_LEN, f"depth_len {h.depth_len}"),
                     (h.color_len > MAX_LEN, f"color_len {h.color_len}"), (not h.unit_um, "unit_um 0"), (not h.depth_ns, "depth_ns 0")):
        if bad:
            raise WireError(why)
    return h


def unpack_rvl(b, n):
    """The n u16 counts of an RVL1 picture; WireError unless b is exactly that many."""
    if len(b) % 4 or not 0 < len(b) <= 4 * n + 8:               # 8 nibbles a pixel is more than the worst picture takes
        raise WireError(f"{len(b)} bytes for {n} counts")
    nib = ((np.frombuffer(b, "<u4")[:, None] >> SHIFT) & 15).astype(np.uint8).ravel()
    ends = np.flatnonzero(nib < 8)                              # bit 3: another nibble follows
    if not len(ends) or ends[-1] != len(nib) - 1:
        raise WireError("cut in the middle of a number")
    starts = np.r_[0, ends[:-1] + 1]
    size = ends - starts + 1
    if size.max() > NIBBLES:
        raise WireError("a number that is too long")
    place = np.arange(len(nib)) - np.repeat(starts, size)
    v = np.add.reduceat((nib & 7).astype(np.int32) << (3 * place).astype(np.int32), starts)
    vals, at, done, zeros, runs = v.tolist(), 0, 0, [], []      # the runs' own numbers lie between the pixels': found one by one
    while done < n:
        if at + 2 > len(vals):
            raise WireError("too few counts")
        z, k = vals[at], vals[at + 1]
        done, at = done + z + k, at + 2 + k
        if not z + k or done > n or at > len(vals):
            raise WireError("runs that don't fit the picture")
        zeros.append(z)
        runs.append(k)
    if len(vals) - at > 7 or any(vals[at:]):
        raise WireError("something after the last count")
    zeros, runs = np.array(zeros), np.array(runs)
    pixel = np.ones(at, bool)
    pixel[np.r_[0, np.cumsum(runs + 2)[:-1]][:, None] + [0, 1]] = False
    d = v[:at][pixel]
    x = np.cumsum((d >> 1) ^ -(d & 1), dtype=np.int64)          # 2d or -2d - 1
    if len(x) and (x.min() < 1 or x.max() > 65535):
        raise WireError("a count outside 1..65535")
    out = np.zeros(n, np.uint16)
    out[np.arange(len(x)) + np.repeat(np.cumsum(zeros), runs)] = x
    return out


def ssh_argv(target, run_dir, folder, labels):
    """ssh that only forwards each camera's socket into folder. A connection of its own: a shared one would keep it from ending with us."""
    options = ("BatchMode=yes", "ExitOnForwardFailure=yes", "StreamLocalBindUnlink=yes", "ServerAliveInterval=2", "ServerAliveCountMax=3",
               "ConnectTimeout=10", "ControlPath=none", "ControlMaster=no")
    return ["ssh", "-N", *(x for o in options for x in ("-o", o)), *shlex.split(os.environ.get("RECON_SSH_OPTS", "")),
            "-o", "StrictHostKeyChecking=accept-new",
            *(x for c in labels for x in ("-L", f"{folder}/depth-{c}.sock:{run_dir}/depth-{c}.sock")), target]


def now_ns():
    return time.monotonic_ns()


class Clock:
    """The robot's monotonic clock beside this machine's, from the four times of a request and its answer (NTP). The way there and the way
    back take unknown shares of the round trip, so an answer says the difference to half of it: the shortest of the last minute counts."""

    def __init__(self):
        self.lock, self.seen = threading.Lock(), deque()        # (round trip, difference, when), ns

    def add(self, asked_here, asked, sent, came_here):
        """False: the robot's clock has started anew."""
        trip, off = (came_here - asked_here) - (sent - asked), ((asked - asked_here) + (sent - came_here)) // 2
        with self.lock:
            if self.seen:
                best, was, _ = min(self.seen)
                if abs(off - was) > (max(trip, 0) + best) / 2 + 1e6:            # both can't be true (1 ms: the clocks' drift)
                    if off + max(trip, 0) / 2 < was - best / 2 - 1e9:
                        return False
                    self.seen.clear()                           # this machine slept
            self.seen.append((max(trip, 0), off, came_here))
            while came_here - self.seen[0][2] > CLOCK_KEPT_S * 1e9:
                self.seen.popleft()
        return True

    def best(self):
        """(difference, the shortest round trip), ns."""
        with self.lock:
            trip, off, _ = min(self.seen)
        return off, trip

    def robot(self, here_ns):
        return here_ns + self.best()[0]

    def here(self, robot_ns):
        return robot_ns - self.best()[0]


class Joints:
    """The arm's joints as they were read, by the robot's clock. A reading counts only with every arm joint sensed: a joint that isn't is
    where RobotHost sent it, not where it is. The gripper keeps its last sensed value, as in a recording (``recording.Joints``)."""

    def __init__(self, host, port, say, kept_s=JOINTS_KEPT_S):
        self.host, self.port, self.say, self.kept_s = host, port, say, kept_s
        self.lock, self.t, self.q = threading.Condition(), [], []
        self.gripper, self.stopped, self.obs = {}, False, None
        self.good = time.monotonic()
        self.thread = threading.Thread(target=self._run, name="live-joints", daemon=True)

    def _run(self):
        while not self.stopped:
            wait = RETRY_S
            try:
                self.obs = JointObserver(socket.gethostbyname(self.host), self.port)         # it compares the sender with an address
                for f in self.obs.frames():
                    if self.stopped:
                        break
                    self.take(f)
            except ObserverError as e:
                self.say("joints", f"joints: {e}")
                wait = DISPLACED_S if "took the slot" in str(e) else RETRY_S
            except OSError as e:
                if not self.stopped:
                    self.say("joints", f"joints: {self.host}: {e}")
            self.close()
            end = time.monotonic() + wait
            while not self.stopped and time.monotonic() < end:
                time.sleep(0.05)

    def close(self):
        if self.obs is not None:
            self.obs.close()

    def take(self, f):
        now, vals = time.monotonic(), {m: v for m, v, sensed in f["joints"] if sensed and np.isfinite(v)}
        self.gripper.update((m, v) for m, v in vals.items() if m not in ARM)
        missing = [m for m in ARM if m not in vals]
        if missing:
            if now - self.good > SILENT_S:
                self.say("joints", f"joints: motors {missing} are not sensed")
            return
        t = f["sensed_ticks"] / f["tps"]
        with self.lock:
            if self.t and t < self.t[-1] - 1:                   # a clock that started anew: nothing before it counts
                self.t, self.q = [], []
            if self.t and t <= self.t[-1]:
                return                                          # the same reading once more
            self.t.append(t)
            self.q.append([{**self.gripper, **vals}.get(m, 0.0) for m in MOTORS])
            k = bisect.bisect_left(self.t, t - self.kept_s)
            del self.t[:k], self.q[:k]
            self.lock.notify_all()
        self.good = now
        self.say("joints", "joints: read")

    def around(self, t, until):
        """The readings round t as a function of time, as ``recording.Joints`` is; None without them. until: how long to wait, here."""
        a, b = t - JOINTS_EACH_S, t + JOINTS_EACH_S
        with self.lock:
            while not self.t or self.t[-1] < b:
                left = until - time.monotonic()
                if left <= 0 or self.stopped:
                    return None
                self.lock.wait(min(left, 0.1))
            i, j = bisect.bisect_right(self.t, a) - 1, bisect.bisect_left(self.t, b) + 1
            if i < 0:
                return None
            ts, q = np.array(self.t[i:j]), np.array(self.q[i:j])
        if np.diff(ts).max() > JOINTS_GAP_S:
            return None
        return lambda x: np.stack([np.interp(np.atleast_1d(x), ts, q[:, k]) for k in range(q.shape[1])], 1)


@dataclass
class Picture:
    """A camera's message as it came."""
    cam: str
    head: Head
    depth: bytes
    color: bytes
    came: int                                   # ns, this machine's clock

    @property
    def size(self):
        return self.head.header_len + len(self.depth) + len(self.color)


class Tap(threading.Thread):
    """One camera's socket: asks when told to, and hands on what comes as events (camera, "head" | "picture" | "down", what)."""

    def __init__(self, cam, path, live):
        super().__init__(name=f"live-{cam}", daemon=True)
        self.cam, self.path, self.live = cam, path, live
        self.sock, self.up = None, False
        self.asked, self.heard = None, 0                        # ns: when, while an answer is owed; when the last bytes came
        self.good, self.away_said = now_ns(), False             # the last picture that passed

    def away(self):
        """Nobody waits for it."""
        return not self.up or (self.asked is not None and now_ns() - max(self.asked, self.heard) > SILENT_S * 1e9)

    def ask(self, near_ns=0):
        self.asked = now_ns()
        try:
            self.sock.sendall(encode_request(near_ns))
        except OSError:                                         # the thread sees it too
            pass

    def run(self):
        while not self.live.stopped:
            try:
                with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as self.sock:
                    self.sock.connect(self.path)
                    self.asked, self.answered, self.up = None, None, True
                    while not self.live.stopped:
                        self._message()
            except WireError as e:
                self.live.drop("broken message", self.cam, str(e))
            except OSError:                                     # what is to be said, "no pictures", is said for all of them
                pass
            self.up = False
            self.live.events.put((self.cam, "down", None))
            time.sleep(RETRY_S)

    def _read(self, n, begun=True):
        b, at = bytearray(n), 0
        while at < n:
            begun = begun or at > 0
            self.sock.settimeout(STALLED_S if begun else None)
            try:
                k = self.sock.recv_into(memoryview(b)[at:])
                if not k:
                    raise OSError("closed")
            except OSError as e:
                if begun and not self.live.stopped:
                    raise WireError("cut in its middle") from e
                raise
            at, self.heard = at + k, now_ns()
            self.live.received += k
        return bytes(b)

    def _message(self):
        b = self._read(HEADER.size, begun=False)
        came, h = now_ns(), decode_header(b)
        if self.asked is None:
            raise WireError("nobody asked")
        # an answer to an earlier request, sent once more, says nothing of the clocks: beside this request its times are too old
        again, self.answered = h.asked_ns == self.answered, h.asked_ns
        if not again and not self.live.clock.add(self.asked, h.asked_ns, h.sent_ns, came):
            self.live.fail("the robot's clock started anew (it was switched off): start the live scan again")
        self.live.events.put((self.cam, "head", h))
        self._read(h.header_len - HEADER.size)
        p = Picture(self.cam, h, self._read(h.depth_len), self._read(h.color_len), now_ns())
        self.asked = None
        self.live.events.put((self.cam, "picture", p))


class Live:
    """The robot's fixed cameras as lists of Shots. source: user@host[:run dir], or a folder with the sockets. every: no picture is left out,
    for checks; without it only the newest pair is handed on."""

    def __init__(self, eyes, source, joints=None, rate=5.0, every=False, log=None):
        self.eyes, self.every, self.rate = eyes, every, rate
        self.cams = {c: eyes.rig.cameras[c] for c in eyes.ref}
        for c, cam in self.cams.items():
            if cam.clock_depth != "global" and cam.t_depth:
                raise SystemExit(f"{c}: the calibration's time offset is for the clock {cam.clock_depth}, the cameras' pictures have global_ts_us")
        self.folder = self.ssh = self.target = None
        if os.path.isdir(source):
            if not joints:
                raise SystemExit("--source with a folder needs --joints HOST[:PORT]")
            folder = source
        elif "@" in source:
            self.target, _, run_dir = source.partition(":")
            folder = self.folder = tempfile.mkdtemp(prefix="live-")
            run_dir = run_dir or RUN_DIR
        else:
            raise SystemExit(f"--source {source}: neither user@host[:run dir] nor a folder")
        paths = {c: os.path.join(folder, f"depth-{c}.sock") for c in self.cams}
        for p in paths.values():
            if len(os.fsencode(p)) > SOCKET_PATH:
                raise SystemExit(f"{p}: too long for a socket (TMPDIR says where the folder is made)")
        self.argv = ssh_argv(self.target, run_dir, folder, self.cams) if self.target else None
        host, _, port = (joints or self.target.split("@", 1)[1]).partition(":")
        self.said, self.say_lock = {}, threading.Lock()
        self.clock, self.events, self.error, self.stopped = Clock(), queue.Queue(), None, False
        self.received, self.counts, self.dropped = 0, Counter(), Counter()
        self.joints = Joints(host, int(port or DEFAULT_OBSERVER_PORT), self.say, float("inf") if every else JOINTS_KEPT_S)
        self.lists_, self.more, self.asking = deque(), threading.Condition(), True
        self.newest = {}                        # camera: depth_ns of the last picture that passed
        self.log, self.entry = open(log, "w", encoding="utf-8") if log else None, None
        self.taps = {c: Tap(c, p, self) for c, p in paths.items()}
        self.threads = [threading.Thread(target=self._ask, name="live-ask", daemon=True), self.joints.thread, *self.taps.values()]
        if self.target:
            self.threads.append(threading.Thread(target=self._link, name="live-link", daemon=True))
        for t in self.threads:
            t.start()

    # what is said, and how it ends

    def say(self, about, text):
        """Once per change."""
        with self.say_lock:
            if self.said.get(about) != text:
                self.said[about] = text
                print(text, file=sys.stderr, flush=True)

    def drop(self, why, cam=None, more=None, n=1):
        self.dropped[why] += n
        if cam:
            self.say((cam, why), f"{cam}: {why}" + (f" ({more})" if more else ""))

    def stop(self, *_):
        """No new pictures; a signal's handler, so it takes no lock. Asked twice, it doesn't work off the queue either."""
        self.every, self.stopped = self.every and not self.stopped, True

    def fail(self, why):
        self.error, self.stopped = self.error or why, True

    def close(self):
        self.stopped = self.joints.stopped = True
        self.joints.close()
        if self.ssh is not None:
            self.ssh.terminate()
        for t in self.taps.values():
            try:
                t.sock.shutdown(socket.SHUT_RDWR)
            except (AttributeError, OSError):
                pass
        for t in self.threads:
            t.join(2 * RETRY_S)
        if self.folder:
            shutil.rmtree(self.folder, ignore_errors=True)
        if self.log:
            self.log.close()
        n = self.counts
        print(f"source: {n['pair']} pairs and {n['single']} single pictures handed on; dropped: "
              + (", ".join(f"{k} {why}" for why, k in self.dropped.items()) or "none") + f"; {self.received / 1e6:.1f} MB received",
              file=sys.stderr, flush=True)

    def _link(self):
        while not self.stopped:
            last = ""
            try:                                                # its own session: Ctrl+C is ours, and ends it when we are done
                self.ssh = subprocess.Popen(self.argv, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
                                            text=True, errors="replace", start_new_session=True)
                if self.stopped:                                # close() may not have seen it
                    self.ssh.terminate()
                for line in self.ssh.stderr:
                    last = line.strip() or last
                last = f"ssh ended with {self.ssh.wait()}" + (f": {last}" if last else "")
            except OSError as e:
                last = str(e)
            if not self.stopped:
                self.say("link", f"link: {last}; it is started again")
                time.sleep(RETRY_S)

    # asking

    def _bad(self, cam, h, came):
        """Why this picture can't become a Shot, or None."""
        c, age, (_, trip) = self.cams[cam], (self.clock.robot(came) - h.depth_ns) / 1e9, self.clock.best()
        if (h.depth_w, h.depth_h) != (c.depth.w, c.depth.h) or h.unit_um != 1000:
            return "of another size or unit"
        if not EARLY_S <= (h.received_ns - h.depth_ns) / 1e9 <= LATE_S or age < EARLY_S - trip / 2e9:
            return "with an impossible time"
        if age > OLD_S:
            return "old"
        if h.depth_ns <= self.newest.get(cam, 0):
            return "not newer"
        return None

    def _ask(self):
        try:
            self._rounds()
        except Exception:                                       # never go on in silence without the thread that asks
            self.fail("the source's own fault:\n" + traceback.format_exc())
        with self.more:
            self.asking = False
            self.more.notify_all()

    def _rounds(self):
        """The leading camera is asked for its newest picture and, once that is known, the others for theirs of the same moment. When all
        have answered or are away, the pictures go on as pairs. So at most one picture per camera is under way."""
        taps, silent = self.taps, max(SILENT_S, 2 / self.rate)
        lead, led, due, waits, got, held = next(iter(taps.values())), now_ns(), 0, set(), [], []
        while not self.stopped:
            now = now_ns()
            for t in taps.values():
                if now - t.good > silent * 1e9 and not t.away_said:
                    t.away_said = True
                    self.say(t.cam, f"{t.cam}: no pictures for {silent:.1f} s")
            if waits and all(taps[c].away() for c in waits) or not waits and got or held and lead.away():
                held, waits, got = self._pairs(held, got, lead), set(), []
            if not lead.up or now - max(lead.good, led) > silent * 1e9:
                other = next((t for t in taps.values() if t is not lead and not t.away()), None)
                if other is not None:
                    lead, led = other, now
            if not waits and lead.up and lead.asked is None and now >= due:
                due = max(due, now - 1e9 / self.rate) + 1e9 / (1.05 * self.rate)        # a little more often: a picture that comes early isn't missed
                waits = {lead.cam}
                lead.ask()
            try:
                cam, what, x = self.events.get(timeout=0.02)
            except queue.Empty:
                continue
            tap = taps[cam]
            if what == "head" and tap is lead and cam in waits and self._bad(cam, x, now_ns()) is None:
                for t in taps.values():
                    has = not self.every and any(p.cam == t.cam and abs(self._time(p) - x.depth_ns / 1e9 - self.cams[cam].t_depth) <= PAIR_S for p in held)
                    if t is not lead and t.up and t.asked is None and not has:      # its picture of this moment is here: the pair needn't wait
                        waits.add(t.cam)
                        t.ask(x.depth_ns)
            elif what == "picture":
                waits.discard(cam)
                why = self._bad(cam, x.head, x.came)
                if why:
                    self.drop(why, cam)
                    continue
                if tap.away_said:
                    tap.away_said = False
                    with self.say_lock:                         # the next time its faults are said again
                        self.said = {k: v for k, v in self.said.items() if not (isinstance(k, tuple) and k[0] == cam)}
                    self.say(cam, f"{cam}: back after {(now - tap.good) / 1e9:.1f} s")
                self.newest[cam], tap.good = x.head.depth_ns, now
                got.append(x)
            elif what == "down":
                waits.discard(cam)
        self._pairs(held, got, None)

    def _time(self, p):
        return p.head.depth_ns / 1e9 + self.cams[p.cam].t_depth

    def _pairs(self, held, got, lead):
        """Hands on lists as ``run.replay`` makes them. A last picture later than the leader's isn't: the leader's next may be its pair."""
        lists = []
        for p in sorted(held + got, key=self._time):
            if lists and self._time(p) - self._time(lists[-1][0]) <= PAIR_S and p.cam not in [x.cam for x in lists[-1]]:
                lists[-1].append(p)
            else:
                lists.append([p])
        wait = []
        if lead is not None and not lead.away() and len(lists) > 1 and len(lists[-1]) == 1:
            if lists[-1][0].cam != lead.cam and lists[-1][0] not in held:
                wait = lists.pop()
        with self.more:
            for x in lists:
                self.lists_.append(x)
            if not self.every:                                  # only the newest of each camera is worth a step; two single pictures both are
                newer, kept = set(), deque()
                for x in reversed(self.lists_):
                    if {p.cam for p in x} <= newer:
                        self.drop("not taken", n=len(x))
                    else:
                        kept.appendleft(x)
                        newer |= {p.cam for p in x}
                self.lists_ = kept
            self.more.notify_all()
        return wait

    # handing on

    def _next(self):
        """The next list of Pictures; None at the end."""
        with self.more:
            while True:
                if self.stopped and (not self.every or not self.asking and not self.lists_):
                    return None
                if self.lists_:
                    return self.lists_.popleft()
                self.more.wait(0.1)

    def _shot(self, p):
        """The picture's Shot, or why there is none."""
        if not self.every and self.now() - p.head.depth_ns > OLD_S * 1e9:
            return "old"
        c = self.cams[p.cam]
        try:
            depth = unpack_rvl(p.depth, c.depth.w * c.depth.h).reshape(c.depth.h, c.depth.w)
        except WireError:
            return "not unpacked"
        t = self._time(p)
        joints = self.joints.around(t, p.came / 1e9 + JOINTS_WAIT_S)
        if joints is None:
            return "without joints"
        return shot(p.cam, self.eyes.robot, joints, t, depth, *((p.head.color_ns / 1e9 + c.t_color, p.color) if p.color else ()))

    def lists(self):
        """Lists of Shots until the end; ``error`` says whether that was a failure. ``wrote`` is called after each one's report."""
        with ThreadPoolExecutor(len(self.cams)) as pool:
            while (pictures := self._next()) is not None:
                made = list(zip(pictures, pool.map(self._shot, pictures)))
                for p, s in made:
                    if isinstance(s, str):
                        self.drop(s, p.cam)
                made = [(p, s) for p, s in made if not isinstance(s, str)]
                if not made:
                    continue
                self.counts["pair" if len(made) > 1 else "single"] += 1
                on = self.now()
                self.entry = {"cameras": {p.cam: {"depth_ns": p.head.depth_ns, "received_ns": p.head.received_ns, "sent_ns": p.head.sent_ns,
                                                  "arrived_ns": self.clock.robot(p.came), "handed_on_ns": on, "bytes": p.size} for p, _ in made},
                              "report_ns": None}
                yield [s for _, s in made]
                if self.log:
                    self.log.write(json.dumps(self.entry) + "\n")
                    self.log.flush()

    def now(self):
        """The robot's clock, ns."""
        return self.clock.robot(now_ns())

    def wrote(self):
        self.entry["report_ns"] = self.now()
