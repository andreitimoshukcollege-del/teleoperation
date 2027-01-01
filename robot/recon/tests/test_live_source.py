"""The live scan's pictures from the robot (live.source), against a camera service and a RobotHost played here over real sockets."""
import json
import os
import signal
import socket
import struct
import tempfile
import threading
import time
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from teleop_recon import recon_wire, recording
from teleop_recon.inputs import CamFrames
from teleop_recon.live import run, source
from teleop_recon.urdf import MOTORS, REPO_URDF, Robot

GOLDEN = json.load(open(os.path.join(os.path.dirname(__file__), "../../femto/golden/femtod-depth-v1.json"), encoding="utf-8"))
FIELDS = dict(header_len="headerLen", seq="seq", unit_um="unitUm", depth_w="depthW", depth_h="depthH", color_w="colorW", color_h="colorH",
              depth_ns="depthNs", color_ns="colorNs", received_ns="receivedNs", asked_ns="askedNs", sent_ns="sentNs", depth_len="depthLen",
              color_len="colorLen")


def rvl(px):
    """RVL1 as the protocol tells it, one number after the other."""
    nib, i, prev, px = [], 0, 0, [int(v) for v in px]

    def number(v):
        while True:
            n, v = v & 7, v >> 3
            nib.append(n | 8 if v else n)
            if not v:
                return
    while i < len(px):
        z = i
        while i < len(px) and not px[i]:
            i += 1
        number(i - z)
        e = i
        while e < len(px) and px[e]:
            e += 1
        number(e - i)
        for v in px[i:e]:
            number(2 * (v - prev) if v >= prev else 2 * (prev - v) - 1)
            prev = v
        i = e
    nib += [0] * (-len(nib) % 8)
    return b"".join(struct.pack("<I", int("".join("%x" % n for n in nib[k:k + 8]), 16)) for k in range(0, len(nib), 8))


def table_like(w, h, seed=0):
    """Counts as a Femto gives them: a slanted table with noise and holes, zeros round it."""
    rng = np.random.default_rng(seed)
    y, x = np.mgrid[:h, :w]
    d = 900 + 0.4 * x + 0.8 * y + rng.normal(0, 1.5, (h, w))
    d[(x - w / 2) ** 2 + (y - h / 2) ** 2 > (0.47 * w) ** 2] = 0
    d[rng.random((h, w)) < 0.01] = 0
    return d.round().astype(np.uint16)


# ---- the wire

@pytest.mark.parametrize("d", GOLDEN["vectors"] + [dict(GOLDEN["extendedMessage"], hex=GOLDEN["extendedMessage"]["messageHex"][:160])])
def test_golden_header(d):
    h = source.decode_header(bytes.fromhex(d["hex"]))
    assert {k: getattr(h, k) for k in FIELDS} == {k: d[v] for k, v in FIELDS.items()}


def test_golden_requests():
    for r in GOLDEN["requests"]:
        assert source.encode_request(r["nearNs"]).hex() == r["hex"]


@pytest.mark.parametrize("p", GOLDEN["pictures"])
def test_golden_picture(p):
    assert rvl(p["values"]).hex() == p["hex"]
    assert source.unpack_rvl(bytes.fromhex(p["hex"]), p["width"] * p["height"]).tolist() == p["values"]


@pytest.mark.parametrize("r", GOLDEN["rejects"], ids=lambda r: r["why"])
def test_golden_rejects(r):
    with pytest.raises(source.WireError):
        source.decode_header(bytes.fromhex(r["hex"]))


def test_unpacks_what_was_packed():
    rng = np.random.default_rng(1)
    some = [rng.integers(0, 65536, 999), rng.integers(0, 3, 1000), rng.integers(1, 9, 64), np.zeros(77, int), [65535, 1] * 40, [0, 65535] * 40, [5]]
    for px in some + [table_like(128, 96).ravel()]:
        got = source.unpack_rvl(rvl(px), len(px))
        assert got.dtype == np.uint16 and np.array_equal(got, px)


def test_garbage_is_refused():
    rng = np.random.default_rng(2)
    px = table_like(64, 48).ravel()
    b = rvl(px)
    for n in range(0, len(b), 97):
        with pytest.raises(source.WireError):
            source.unpack_rvl(b[:n], len(px))
    for bad, n in ((b, len(px) - 1), (b, len(px) + 1), (b + bytes(4), len(px)), (bytes(len(b)), len(px)), (b"\xff" * 400, 1000), (bytes(4 << 20), len(px))):
        with pytest.raises(source.WireError):
            source.unpack_rvl(bad, n)
    for _ in range(300):                                        # whatever comes: a picture of that size, or the decoder's own error
        broken = bytearray(b)
        for k in rng.integers(0, len(b), 3):
            broken[k] = rng.integers(256)
        try:
            assert len(source.unpack_rvl(bytes(broken), len(px))) == len(px)
        except source.WireError:
            pass


def test_unpacks_fast_enough():
    px = table_like(512, 512).ravel()
    b, best = rvl(px), 1.0
    for _ in range(9):
        t = time.thread_time()                                  # its own work, not how busy the machine is
        source.unpack_rvl(b, len(px))
        best = min(best, time.thread_time() - t)
    print(f"{len(b)} bytes, {best * 1e3:.1f} ms")
    assert best < 0.03                                          # about 10 ms alone; the suite runs many at once


# ---- a robot played here

OFFSET_NS = 5_000_000_000_000                                   # its clock is this far ahead of ours
W, H = 32, 24


def robot_ns():
    return time.monotonic_ns() + OFFSET_NS


def angles(t):
    return [0.3 * np.sin(2 * t), 1.2 + 0.1 * np.cos(3 * t), -1.0, -1.1 + 0.2 * np.sin(t), 0.1, 0.5]


class Femtod:
    """One camera's depth socket, as docs/femtod-protocol.md section 9 has it. ``break_`` changes the next message's bytes, ``repeat`` every one's."""

    def __init__(self, path, period):
        self.path, self.period, self.ring, self.lock, self.conns = path, period, [], threading.Condition(), []
        self.break_, self.repeat, self.asked, self.server = None, None, [], None
        self.start()

    def start(self):
        self.server = socket.socket(socket.AF_UNIX)
        self.server.bind(self.path)
        self.server.listen()
        threading.Thread(target=self._accept, args=(self.server,), daemon=True).start()

    def stop(self):
        self.server.shutdown(socket.SHUT_RDWR)
        self.server.close()
        os.unlink(self.path)
        for c in self.conns:
            c.close()
        with self.lock:
            self.conns, self.ring = [], []

    def add(self, ns, depth, color=b"", color_ns=0, received=None, **head):
        with self.lock:
            self.ring = self.ring[-9:] + [(ns, depth, color, color_ns, received or robot_ns(), head)]
            self.lock.notify_all()

    def _accept(self, server):
        while True:
            try:
                c, _ = server.accept()
            except OSError:
                return
            self.conns.append(c)
            threading.Thread(target=self._serve, args=(c,), daemon=True).start()

    def _choose(self, near, last):
        new = [p for p in self.ring if last is None or p[0] > last]
        if not near:
            return new[-1] if new else None
        return min(new, key=lambda p: abs(p[0] - near)) if new and new[-1][0] >= near - self.period * 5e8 else None

    def _serve(self, c):
        last = None
        try:
            while b := c.recv(8, socket.MSG_WAITALL):
                near, asked = struct.unpack("<Q", b)[0], robot_ns()
                self.asked.append((time.monotonic(), near))
                with self.lock:
                    while (p := self._choose(near, last)) is None:
                        self.lock.wait(0.2)
                        if c not in self.conns:
                            return
                last, (ns, depth, color, color_ns, received, head) = p[0], p
                packed = depth if isinstance(depth, bytes) else rvl(depth.ravel())
                h = {**dict(size=(W, H), unit=1000), **head}
                m = source.HEADER.pack(b"FDP1", 80, 0, 0, h["unit"], *h["size"], *((64, 48) if color else (0, 0)), ns, color_ns, received, asked,
                                       robot_ns(), len(packed), len(color), b"RVL1", b"MJPG" if color else bytes(4)) + packed + color
                if self.repeat:
                    m = self.repeat(m)
                broken, self.break_ = self.break_, None
                c.sendall(broken(m) if broken else m)
                if broken:
                    self.conns.remove(c)
                    c.close()
                    return
        except OSError:
            pass


class RobotHost:
    """The joint observer's port: frames at 50 a second to whoever asked last."""

    def __init__(self):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.bind(("127.0.0.1", 0))
        self.s.settimeout(0.02)
        self.port, self.on, self.unsensed, self.sent, self.asked, self.refuse = self.s.getsockname()[1], True, (), [], [], False
        self.open = True
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        to = None
        while self.open:
            try:
                b, addr = self.s.recvfrom(100)
                assert recon_wire.decode_observe(b)
                if addr != to:
                    self.asked.append(time.monotonic())
                to = addr
            except socket.timeout:
                pass
            if to and self.refuse:
                self.s.sendto(recon_wire.encode_refuse(recon_wire.REFUSE_DISPLACED), to)
                self.refuse, to = False, None
            if to and self.on:
                ticks = robot_ns() // 100
                q = [recon_wire.f32(v) for v in angles(ticks / 1e7)]
                self.s.sendto(recon_wire.encode_frame(1, ticks, ticks, 0, 0, 10_000_000,
                                                      [(m, v, m not in self.unsensed) for m, v in zip(MOTORS, q)]), to)
                self.sent.append((ticks / 1e7, q))
        self.s.close()


@pytest.fixture(scope="module")
def robot():
    return Robot(REPO_URDF)


class World:
    """Two free-running cameras, the joints, and a live source that reads them."""

    def __init__(self, tmp, robot, period=0.1, apart=0.04, late=0.03, t_depth=0.0):
        self.dir, self.period, self.apart, self.late = tmp, period, apart, late
        cam = lambda c: SimpleNamespace(id=c, depth=SimpleNamespace(w=W, h=H), t_depth=t_depth, t_color=0.004, clock_depth="global")
        self.eyes = SimpleNamespace(rig=SimpleNamespace(cameras={c: cam(c) for c in ("left", "right")}), ref={"left": 0, "right": 0}, robot=robot)
        self.femto = {c: Femtod(f"{tmp}/depth-{c}.sock", period) for c in self.eyes.ref}
        self.host, self.on, self.taken, self.got, self.live, self.open = RobotHost(), {"left": True, "right": True}, [], [], None, True
        self.delay = 0.0
        self.depth = table_like(W, H)
        for k, c in enumerate(self.femto):
            threading.Thread(target=self._shoot, args=(c, k * apart), daemon=True).start()

    def _shoot(self, c, first):
        rng, t0 = np.random.default_rng(len(c)), robot_ns() + int(first * 1e9)
        k = 0
        while self.open:
            ns = t0 + int((k * self.period + rng.uniform(0, 0.004)) * 1e9)
            time.sleep(max(0, (ns - robot_ns()) / 1e9 + self.late))
            if self.on[c] and self.open:
                d = self.depth + np.uint16(k % 50) * (self.depth > 0)
                jpg = cv2.imencode(".jpg", np.full((48, 64, 3), k * 7 % 256, np.uint8))[1].tobytes()
                self.taken.append((c, ns, d, jpg, ns - 11_000_000))
                self.femto[c].add(ns, d.astype(np.uint16), jpg, ns - 11_000_000)
            k += 1

    def start(self, **k):
        self.live = source.Live(self.eyes, str(self.dir), f"127.0.0.1:{self.host.port}", **{"rate": 1 / self.period, **k})
        self.reader = threading.Thread(target=self._read, daemon=True)
        self.reader.start()
        return self.live

    def _read(self):
        for shots in self.live.lists():
            self.got.append(shots)
            time.sleep(self.delay)
            self.live.wrote()

    def until(self, what, longest=6.0):
        end = time.monotonic() + longest
        while not what():
            assert time.monotonic() < end, f"not in {longest} s; {self.live.dropped}, {[[s.cam for s in x] for x in self.got[-5:]]}"
            time.sleep(0.01)

    def more(self, n=2, cams=2):
        """n more lists with that many cameras."""
        at = len(self.got)
        self.until(lambda: sum(len(x) == cams for x in self.got[at:]) >= n)

    def none_for(self, s):
        at = len(self.got)
        time.sleep(s)
        assert len(self.got) == at

    def close(self):
        self.open = False
        if self.live:
            self.live.stop()
            self.reader.join(5)
            assert not self.reader.is_alive()
            self.live.close()
        for f in self.femto.values():
            try:
                f.stop()
            except OSError:
                pass
        self.host.open = False


@pytest.fixture
def world(robot, monkeypatch):
    monkeypatch.setattr(source, "RETRY_S", 0.05)
    monkeypatch.setattr(source, "SILENT_S", 0.4)
    with tempfile.TemporaryDirectory(prefix="ls-", dir="/tmp") as tmp:      # short: a socket's path has 107 bytes
        made = []

        def make(**k):
            made.append(World(tmp, robot, **k))
            return made[-1]
        yield make
        for w in made:
            w.close()
            seen = {}                                           # whatever happened: never an old picture as a new one
            for s in (s for x in w.got for s in x):
                assert s.t > seen.get(s.cam, 0)
                seen[s.cam] = s.t


def real(w, shots):
    """Each Shot is a picture the cameras took."""
    taken = {(c, round(ns / 1e6)): d for c, ns, d, *_ in w.taken}
    return all(np.array_equal(taken[s.cam, round(s.t * 1e3)], s.depth) for s in shots)


# ---- pairs

def test_the_same_shots_as_from_the_disk(world, tmp_path):
    w = world(period=0.2, apart=0.08, t_depth=-0.013)
    w.start(every=True)
    w.more(10)
    w.live.stop()
    w.reader.join(5)
    J = SimpleNamespace(t=np.array([t for t, _ in w.host.sent]), q=np.array([q for _, q in w.host.sent]))
    joints = lambda t: recording.Joints.__call__(J, t)
    cfs = []
    for c, cam in w.eyes.rig.cameras.items():
        mine = [x for x in w.taken if x[0] == c]
        for k, (_, _, d, jpg, _) in enumerate(mine):
            cv2.imwrite(f"{tmp_path}/{c}{k}.png", d.astype(np.uint16))
            open(f"{tmp_path}/{c}{k}.jpg", "wb").write(jpg)
        t = np.array([x[1] for x in mine]) / 1e9
        cf = CamFrames(rec="r", cam=cam, dir="", depth_t=t, depth_paths=[f"{tmp_path}/{c}{k}.png" for k in range(len(t))],
                       color_t=np.array([x[4] for x in mine]) / 1e9, color_paths=[f"{tmp_path}/{c}{k}.jpg" for k in range(len(t))],
                       qd=joints(t + cam.t_depth), qc=None, soft_filter_on=False, joints=joints)
        cf.t_color_used = cam.t_color
        cfs.append(cf)
    w.eyes.frames = lambda recordings: cfs
    disk, got = list(run.replay(w.eyes, ["r"])), w.got[1:]     # the first may lack joints from before it
    first = next(i for i, x in enumerate(disk) if abs(x[0].t - got[0][0].t) < 1e-6)
    disk = disk[first:first + len(got)]
    assert len(got) >= 9 and [[s.cam for s in x] for x in got[:-1]] == [[s.cam for s in x] for x in disk[:-1]]
    for a, b in ((a, b) for x, y in zip(got[:-1], disk) for a, b in zip(x, y)):
        assert abs(a.t - b.t) < 1e-6 and np.array_equal(a.depth, b.depth) and a.depth.dtype == b.depth.dtype and np.array_equal(a.rgb, b.rgb)
        assert np.abs(a.q - b.q).max() < 1e-5 and abs(a.speed - b.speed) < 1e-3


def test_one_camera_goes_and_comes_back(world, capfd):
    w = world()
    w.start()
    w.more()
    for c in ("left", "right"):                                 # the leader and the other
        w.on[c] = False
        w.more(3, cams=1)
        assert {s.cam for x in w.got[-3:] for s in x} == {"left", "right"} - {c}
        w.on[c] = True
        w.more()
    assert real(w, [s for x in w.got for s in x])
    err = capfd.readouterr().err
    assert "left: no pictures for 0.4 s" in err and "left: back after" in err and "right: back after" in err


def test_a_missed_picture_makes_no_later_pair_late(world, tmp_path):
    w = world()
    w.start(log=str(tmp_path / "log"))
    w.more(4)
    n = sum(c == "right" for c, *_ in w.taken)
    w.until(lambda: sum(c == "right" for c, *_ in w.taken) > n)
    w.on["right"] = False                                       # one picture of the camera that follows is missing
    time.sleep(0.1)
    w.on["right"] = True
    w.more(12)
    late = [e["handed_on_ns"] - e["depth_ns"] for x in (tmp_path / "log").read_text().splitlines()[-8:] for e in [json.loads(x)["cameras"].get("right")] if e]
    assert len(late) > 5 and np.median(late) < 0.08e9           # 30 ms to the service and the unpacking; not until the next round, 90 ms and more


def test_too_far_apart_for_pairs_both_cameras_count(world):
    w = world(period=0.24, apart=0.12)                          # half a period: no picture has a partner
    w.start()
    w.more(12, cams=1)
    assert min(sum(x[0].cam == c for x in w.got[-10:]) for c in w.femto) >= 3


def test_the_service_goes_and_comes_back(world):
    w = world()
    for f in w.femto.values():                                  # it isn't there yet
        f.stop()
    w.start()
    w.none_for(0.25)
    for _ in range(2):
        for f in w.femto.values():
            f.start()
        w.more()
        for f in w.femto.values():
            f.stop()
        time.sleep(0.05)
        w.none_for(0.25)


def test_no_faster_than_asked(world):
    w = world(period=0.03, apart=0.01)
    w.start(rate=10)
    w.more(2)
    a, n = time.monotonic(), len(w.femto["left"].asked)
    time.sleep(1.0)
    assert 7 <= len(w.femto["left"].asked) - n <= 10.5 * (time.monotonic() - a) + 3


def test_only_the_newest_or_every_one(world):
    w = world()
    w.delay = 0.35
    w.start()
    w.more(4)
    assert w.live.dropped["not taken"] and all(robot_ns() / 1e9 - s.t < 1 for s in w.got[-1])


def test_every_picture_waits_and_the_queue_is_worked_off(world):
    w = world()
    w.start(every=True)
    w.more(1)
    w.delay = 0.15
    time.sleep(1.2)
    n = len(w.got)
    w.live.stop()
    w.reader.join(8)
    t = sorted(s.t for x in w.got for s in x if s.cam == "left")
    assert len(w.got) > n + 1 and not w.live.dropped["not taken"] and np.diff(t).max() < 0.13


# ---- what never becomes a Shot

def test_bad_pictures(world):
    w = world()
    w.start()
    w.more()
    w.on["left"] = w.on["right"] = False
    time.sleep(0.7)  # the last picture without a partner is handed on once the other is silent
    f, d = w.femto["left"], w.depth
    s = 10 ** 9
    for why, k in (("not newer", dict(ns=-s, received=1 - s)), ("old", dict(ns=-4 * s, received=1 - 4 * s)), ("with an impossible time", dict(ns=s)),
                   ("with an impossible time", dict(ns=s, received=s + 1)), ("with an impossible time", dict(ns=-2 * s)),
                   ("of another size or unit", dict(size=(W, H + 1))), ("of another size or unit", dict(unit=100)),
                   ("not unpacked", dict(depth=rvl(d.ravel()[:-1]))), ("not unpacked", dict(depth=b"\xff" * 64))):
        n, before = len(w.got), w.live.dropped[why]
        for c in f.conns:                                       # a new connection: anything counts as newer to the service
            c.shutdown(socket.SHUT_RDWR)
        f.conns, f.ring = [], []
        now = robot_ns()                                        # the times are from now
        k = {"depth": d, "ns": 0, **k}
        f.add(now + k.pop("ns"), k.pop("depth"), **{a: x + now if a == "received" else x for a, x in k.items()})
        w.until(lambda: w.live.dropped[why] > before)
        assert len(w.got) == n
    w.on["left"] = w.on["right"] = True
    f.ring = []
    w.more()
    assert real(w, [s for x in w.got for s in x])


def test_broken_messages(world):
    w = world()
    w.start()
    w.more()
    for k, broken in enumerate((lambda m: m[:len(m) // 2], lambda m: m[:40], lambda m: b"X" + m[1:])):
        w.femto["left"].break_ = broken
        w.until(lambda: w.live.dropped["broken message"] > k)
        w.more()
    assert real(w, [s for x in w.got for s in x])


def test_the_same_picture_again(world):
    w = world()
    w.start()
    w.more()
    w.on["left"] = w.on["right"] = False
    time.sleep(0.7)  # the last picture without a partner is handed on once the other is silent
    n = len(w.got)
    for f in w.femto.values():                                  # connected anew, the service gives its newest once more
        old, f.conns = f.conns, []
        for c in old:
            c.shutdown(socket.SHUT_RDWR)
    w.until(lambda: w.live.dropped["not newer"])
    assert len(w.got) == n


def test_the_same_answer_again_says_nothing_of_the_clocks(world):
    w = world()
    w.start()
    w.more()
    before = w.live.clock.best()[0]
    last = []

    def again(m):                                               # the first message in place of every later one
        last.append(m)
        return last[0]
    f = w.femto["left"]
    f.repeat = again
    w.until(lambda: last)
    w.on["left"] = w.on["right"] = False
    time.sleep(1.5)
    w.on["left"] = w.on["right"] = True
    w.until(lambda: w.live.dropped["not newer"] + w.live.dropped["old"] > 3 or w.live.error)   # "old" once the message is source.OLD_S old
    f.repeat = None
    w.more()
    assert not w.live.error and abs(w.live.clock.best()[0] - before) < 5e6


def test_a_broken_colour_picture_only_means_no_colour(world):
    w = world()
    w.on["left"] = w.on["right"] = False
    w.start()
    w.until(lambda: w.live.joints.t)
    time.sleep(0.1)
    for color, off in ((b"\xff\xd8nothing", 0), (cv2.imencode(".jpg", np.zeros((48, 64, 3), np.uint8))[1].tobytes(), 200_000_000), (b"", 0)):
        n, ns = len(w.got), robot_ns()
        w.femto["left"].add(ns, w.depth, color, ns - off if color else 0)
        w.until(lambda: len(w.got) > n)
        assert w.got[-1][0].rgb is None


def test_joints_stop_or_are_not_sensed(world, capfd):
    w = world()
    w.start()
    w.more()
    for fault, mend in ((lambda: setattr(w.host, "on", False), lambda: setattr(w.host, "on", True)),
                        (lambda: setattr(w.host, "unsensed", (3,)), lambda: setattr(w.host, "unsensed", ()))):
        fault()
        time.sleep(0.6)                                         # what was read before still counts
        w.none_for(0.4)
        mend()
        w.more()
    assert w.live.dropped["without joints"]
    w.host.unsensed = (10,)                                     # the gripper isn't the arm: its last value stays
    time.sleep(0.4)
    w.more()
    assert w.got[-1][0].q[5] == 0.5 and "motors [3] are not sensed" in capfd.readouterr().err


def test_joints_with_a_gap():
    j = source.Joints("127.0.0.1", 1, lambda *_: None)
    q = [(m, 0.1 * m, True) for m in MOTORS]
    for t in (1.0, 1.1, 1.2, 1.55, 1.65, 1.75):
        j.take(dict(joints=q, sensed_ticks=int(t * 1000), tps=1000))
    assert np.allclose(j.around(1.12, 0)(1.12)[0], [0.1 * m for m in MOTORS])
    for t in (0.9, 1.03, 1.3, 1.52, 1.73, 1.9):                 # before the first, in and beside the gap, after the last
        assert j.around(t, 0) is None
    assert j.around(1.65, 0)
    j.take(dict(joints=q, sensed_ticks=0, tps=1000))            # the robot was switched off: nothing from before
    assert j.t == [0.0]


def test_another_observer_takes_the_joints(world, monkeypatch, capfd):
    monkeypatch.setattr(source, "DISPLACED_S", 1.0)
    w = world()
    w.start()
    w.more()
    w.host.refuse, w.host.on = True, True
    n, t = len(w.host.asked), time.monotonic()
    w.until(lambda: len(w.host.asked) > n)
    assert time.monotonic() - t > 0.8
    w.more()
    assert "another observer took the slot" in capfd.readouterr().err


# ---- the clock

def test_clock():
    off, ms = 7_000_000_000_000, 10 ** 6
    c = source.Clock()

    def answer(t, there, wait, back):
        return c.add(t, t + there + off, t + there + wait + off, t + there + wait + back)
    assert answer(0, 200 * ms, 90 * ms, 5 * ms)                 # half the way's difference is all it can be wrong
    assert c.best() == (off + 97.5 * ms, 205 * ms)
    assert abs(c.robot(10 ** 9) - 10 ** 9 - off) <= 102.5 * ms and c.here(c.robot(123)) == 123
    assert answer(10 ** 9, 3 * ms, 0, 2 * ms) and answer(2 * 10 ** 9, 400 * ms, 0, 2 * ms)
    assert abs(c.best()[0] - off) <= 2.5 * ms                   # the shortest round trip counts
    assert answer(70 * 10 ** 9, 30 * ms, 0, 10 * ms) and c.best()[1] == 40 * ms     # ... of the last minute
    off += 5 * 10 ** 9                                          # this machine slept
    assert answer(80 * 10 ** 9, 30 * ms, 0, 10 * ms) and abs(c.best()[0] - off) <= 20 * ms
    off -= 6000 * 10 ** 9
    assert not answer(90 * 10 ** 9, 3000 * ms, 0, 10 * ms)


def test_the_robot_was_switched_off(world, monkeypatch):
    w = world()
    w.start()
    w.more()
    monkeypatch.setitem(globals(), "OFFSET_NS", OFFSET_NS - 4000 * 10 ** 9)
    for f in w.femto.values():
        f.ring = []
        f.add(robot_ns() - 10 ** 7, w.depth)
    w.reader.join(3)
    assert not w.reader.is_alive() and "started anew" in w.live.error


# ---- the command

def test_ssh_command_line(monkeypatch):
    monkeypatch.setenv("RECON_SSH_OPTS", "-o ControlPath=/x -i 'a key'")
    a = source.ssh_argv("user@robot", "/run/f", "/tmp/l", ["left", "right"])
    assert a[:2] == ["ssh", "-N"] and a[-1] == "user@robot" and a.index("ControlPath=none") < a.index("ControlPath=/x") and "a key" in a
    assert [a[i + 1] for i, x in enumerate(a) if x == "-L"] == [f"/tmp/l/depth-{c}.sock:/run/f/depth-{c}.sock" for c in ("left", "right")]
    for o in ("BatchMode=yes", "ExitOnForwardFailure=yes", "StreamLocalBindUnlink=yes", "ServerAliveInterval=2", "ServerAliveCountMax=3",
              "ControlMaster=no"):
        assert a[a.index(o) - 1] == "-o"


def test_ssh_is_started_again(world, monkeypatch, capfd):
    monkeypatch.setattr(source, "ssh_argv", lambda *a: ["sh", "-c", "echo no way there >&2; exit 255"])
    began, popen = [], source.subprocess.Popen
    monkeypatch.setattr(source.subprocess, "Popen", lambda *a, **k: began.append(1) or popen(*a, **k))
    w = world()
    w.live = source.Live(w.eyes, "user@localhost", f"127.0.0.1:{w.host.port}")
    w.reader = threading.Thread(target=w._read, daemon=True)
    w.reader.start()
    w.until(lambda: len(began) > 2)
    folder = w.live.folder
    w.live.stop()
    w.live.close()
    assert not os.path.exists(folder) and capfd.readouterr().err.count("no way there") == 1


def test_what_the_command_refuses(world, tmp_path):
    w = world()
    for src in ("nowhere", str(w.dir)):                         # neither; a folder without --joints
        with pytest.raises(SystemExit):
            source.Live(w.eyes, src)
    need = ["--scan", "s", "--calib", "c", "--before", "b", "--out", "o"]
    for more in ([], ["--source", "a@b", "--recording", "r"], ["--source", "a@b", "--real-time"], ["--recording", "r", "--every-picture"]):
        with pytest.raises(SystemExit) as e:
            run.main(need + more)
        assert e.value.code == 2


@pytest.mark.parametrize("end", ["SIGINT", "SIGTERM", "robot off"])
def test_the_whole_command(world, monkeypatch, tmp_path, capfd, end):
    """run.main with a Loop that finds nothing: the reports' times, the log, and how it ends."""
    w = world()
    w.eyes.rig.meta = {}
    scene = SimpleNamespace(parts=[], objects=[])
    loop = lambda *a: SimpleNamespace(states=SimpleNamespace(scene=scene), person=False, step=lambda shots, starts: ([], [], {s.cam: s.t for s in shots}))
    for name, x in (("Eyes", lambda *a: w.eyes), ("Loop", loop)):
        monkeypatch.setattr(run, name, x)
    monkeypatch.setattr(run.scan_file, "load", lambda p: None)
    monkeypatch.setattr(run.report, "scan_sha256", lambda p: "0" * 64)
    monkeypatch.setattr(run.state, "finder", lambda: None)
    out, log = tmp_path / "o.jsonl", tmp_path / "log"

    def ends():
        while not out.exists() or out.read_text().count("\n") < 5:
            time.sleep(0.02)
        if end == "robot off":
            monkeypatch.setitem(globals(), "OFFSET_NS", OFFSET_NS - 4000 * 10 ** 9)
            for f in w.femto.values():
                f.ring = []
                f.add(robot_ns() - 10 ** 7, w.depth)
        else:
            os.kill(os.getpid(), getattr(signal, end))
    was = [signal.getsignal(s) for s in (signal.SIGINT, signal.SIGTERM)]
    threading.Thread(target=ends, daemon=True).start()
    try:
        code = run.main(["--scan", "s", "--calib", "c", "--before", "b", "--out", str(out), "--source", str(w.dir), "--joints", f"127.0.0.1:{w.host.port}",
                         "--rate", "10", "--every-picture", "--source-log", str(log)])
    finally:
        for s, h in zip((signal.SIGINT, signal.SIGTERM), was):
            signal.signal(s, h)
    said = capfd.readouterr()
    assert code == (end == "robot off") and "reports," in said.out and "handed on; dropped:" in said.err
    reports, lines = run.report.read(out, []), [json.loads(s) for s in log.read_text().splitlines()]
    assert len(reports) == len(lines) >= 5
    for r, e in zip(reports, lines):
        here = r["picture_time"] - r["picture_time_local"]
        assert abs(here - 5_000_000_000_000) < 20e6 and 0 < r["report_time"] - r["picture_time"] < 1e9
        for c in e["cameras"].values():
            assert c["depth_ns"] < c["received_ns"] <= c["sent_ns"] <= c["arrived_ns"] + 2e7 and c["arrived_ns"] <= c["handed_on_ns"] <= e["report_ns"]
            assert c["bytes"] > 80
