"""femtod's replay at the recording's own pace (docs/femtod-protocol.md section 7) and its depth tap (section 9), over the
sockets, on synthetic recordings; its header and packing against the vectors both sides read (golden/femtod-depth-v1.json)."""

import json
import os
import random
import socket
import statistics
import struct
import subprocess
import time

import pytest

from test_femtod_lib import (HERE, INDEX_HEADER, TEST_CAMERAS, Service, binary, read_tap_message, recv_exact, static_frames, tap_connect,
                             write_recording)

W, H = 128, 96
MONO, REAL = 4000000000000, 1765000000123456789  # a recording's clocks at its first picture
PERIOD = 200000000  # 5 pictures a second
RATES = {"depth_fps": 5, "color_fps": 5, "ring_s": 4}


with open(os.path.join(os.path.dirname(HERE), "golden", "femtod-depth-v1.json")) as _f:
    GOLDEN = json.load(_f)


# ---- the message (section 9) ------------------------------------------------------------------------------------------
def unrvl(data, n):
    """The n counts of an RVL1 picture. Fails when it does not hold exactly n, or has words left over."""
    words = struct.unpack("<%dI" % (len(data) // 4), data)
    nibbles = [w >> s & 15 for w in words for s in range(28, -1, -4)]
    at = 0

    def number():
        nonlocal at
        v = shift = 0
        while True:
            x = nibbles[at]
            at += 1
            v |= (x & 7) << shift
            shift += 3
            if not x & 8:
                return v

    out, prev = [], 0
    while len(out) < n:
        out += [0] * number()
        for _ in range(number()):
            d = number()
            prev += -(d + 1) // 2 if d & 1 else d // 2
            out.append(prev)
    assert len(out) == n and len(nibbles) - at < 8 and not any(nibbles[at:])
    return out


def printed(*args):
    r = subprocess.run([binary()] + [str(a) for a in args], stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    assert r.returncode == 0, r.stderr
    return bytes.fromhex(r.stdout.decode())


def test_golden_headers():
    for v in GOLDEN["vectors"]:
        got = printed("--depth-header", *[v[k] for k in ("seq", "unitUm", "depthW", "depthH", "colorW", "colorH", "depthNs", "colorNs",
                                                         "receivedNs", "askedNs", "sentNs", "depthLen", "colorLen")])
        assert got.hex() == v["hex"]


def test_golden_pictures():
    for p in GOLDEN["pictures"]:
        assert printed("--rvl", p["width"], p["height"], *p["values"]).hex() == p["hex"]
        assert unrvl(bytes.fromhex(p["hex"]), p["width"] * p["height"]) == p["values"]


def test_the_hidden_options_refuse_what_does_not_fit():
    for args in (["--rvl", "2", "2", "1", "2", "3"], ["--rvl", "2", "1", "1", "x"], ["--rvl"], ["--depth-header", "1", "2"]):
        assert subprocess.run([binary()] + args, stdout=subprocess.PIPE, stderr=subprocess.PIPE).returncode == 2, args


# ---- recordings with stamps ----------------------------------------------------------------------------------------
def row(taken, late, file, glb=True):
    """An index row: a picture taken `taken` ns after the recording's start that came `late` ns after that. The two clocks'
    difference wanders by some ns, as it does in real recordings."""
    mono = MONO + taken + late
    real = REAL + taken + late + taken // PERIOD % 5
    return {"device_ts_us": 50000000 + taken // 1000, "system_ts_us": real // 1000, "global_ts_us": (REAL + taken) // 1000 if glb else 0,
            "host_mono_ns": mono, "host_realtime_ns": real, "file": file}


def stamp_ns(r):
    """When the picture was taken, on the recording's CLOCK_MONOTONIC (the protocol's rule)."""
    return r["global_ts_us"] * 1000 - (r["host_realtime_ns"] - r["host_mono_ns"])


def write_index(path, rows):
    names = INDEX_HEADER.strip().split(",")
    with open(path, "w") as f:
        f.write(INDEX_HEADER)
        for i, r in enumerate(rows):
            f.write(",".join(str(dict(r, seq=i, sdk_index=i + 1, bytes=0, note="").get(n, "")) for n in names) + "\n")


def recording(root, depth_rows, color_rows, frames=None, right_after=70000000, **kw):
    """Both cameras with these pictures, the right one's `right_after` ns later. Returns {label: (depth rows, colour rows)}
    and what write_recording made."""
    frames = frames or static_frames(n=len(depth_rows))
    made = write_recording(root, TEST_CAMERAS, frames, colors=len(color_rows), **kw)
    rows = {}
    for label, later in (("left", 0), ("right", right_after)):
        def moved(rs):
            return [row(r["taken"] + later, r["late"], r["file"], r["glb"]) for r in rs]
        rows[label] = moved(depth_rows), moved(color_rows)
        write_index(os.path.join(root, label, "index_depth.csv"), rows[label][0])
        write_index(os.path.join(root, label, "index_color.csv"), rows[label][1])
        write_index(os.path.join(root, label, "index_ir.csv"), [])
    return rows, made


def spec(kind, n, start=0, late=400000000, **over):
    ext = {"depth": "png", "color": "jpg"}[kind]
    out = [{"taken": start + i * PERIOD, "late": late, "file": "%s/%06d.%s" % (kind, i, ext), "glb": True} for i in range(n)]
    for i, change in over.get("change", {}).items():
        out[i].update(change)
    return out


@pytest.fixture
def serve(tmp_path):
    """serve(rows..., pace) starts the service on a recording made for the test; it is stopped at the end."""
    running = []

    def start(replay, args=("--replay-pace", "recorded", "--replay-lead", "1"), **config):
        svc = Service(str(replay), str(tmp_path / "work%d" % len(running)) if running else str(tmp_path), args=args, **dict(RATES, **config))
        running.append(svc)
        return svc

    yield start
    for svc in running:
        assert svc.stop() == 0, svc.logtext()
        assert svc.leftover == []


def shift_of(svc):
    """The replay's shift: the service answers as soon as the recording is loaded."""
    t0 = time.time()
    while time.time() - t0 < 15:
        try:
            return svc.status()["replay_shift_ns"]
        except (OSError, ConnectionError):
            time.sleep(0.02)
    pytest.fail("no status:\n" + svc.logtext())


# ---- the recording's own pace (section 7) ---------------------------------------------------------------------------
def test_recorded_pace_moves_every_time_by_one_shift_and_plays_once(tmp_path, serve):
    # Colour picture 3 was not written: a row without a file. Depth comes first: a camera streams from its first depth picture.
    rows, made = recording(str(tmp_path / "in"), spec("depth", 8, start=-2 * PERIOD), spec("color", 8, start=-5000000, late=100000000, change={3: {"file": ""}}))
    svc = serve(tmp_path / "in", tap_stamp="global")
    shift = shift_of(svc)
    assert isinstance(shift, int)
    taps = {l: tap_connect(svc.run_dir, l) for l in ("left", "right")}
    first = min(r["host_mono_ns"] for d, c in rows.values() for r in d + c)
    assert 0 < first + shift - time.monotonic_ns() <= 1000000000
    late = []
    for i in range(8):
        for label in ("left", "right"):
            r = rows[label][1][i]
            if not r["file"]:
                continue
            h, data = read_tap_message(taps[label])
            late.append(time.monotonic_ns() - (r["host_mono_ns"] + shift))
            assert data == made[label]["color"][i]
            assert h["capture_ns"] == stamp_ns(r) + shift
    assert min(late) >= 0 and statistics.median(late) < 10e6 and max(late) < 150e6, late
    time.sleep(1.0)
    before = svc.status()
    time.sleep(0.6)
    after = svc.status()
    for a, b in zip(before["cameras"], after["cameras"]):
        assert (a["depth"]["frames"], a["color"]["frames"]) == (b["depth"]["frames"], b["color"]["frames"]) == (8, 7)
        assert a["state"] == "streaming"
    for s in taps.values():
        s.setblocking(False)
        with pytest.raises(BlockingIOError):
            s.recv(1)
        s.close()


def test_recorded_pace_refuses_a_recording_without_arrival_times(tmp_path, serve):
    write_recording(str(tmp_path / "in"), TEST_CAMERAS, static_frames(), colors=2)
    svc = serve(tmp_path / "in")
    assert shift_of(svc) is None
    for c in svc.status()["cameras"]:
        assert c["state"] == "missing" and "host_mono_ns" in c["reason"]


def test_the_other_pace_has_no_shift(tmp_path, serve):
    write_recording(str(tmp_path / "in"), TEST_CAMERAS, static_frames(), colors=2)
    svc = serve(tmp_path / "in", args=())
    svc.wait_streaming()
    assert svc.status()["replay_shift_ns"] is None


# ---- the depth tap (section 9) --------------------------------------------------------------------------------------
class Depth:
    """A reader of one camera's depth tap."""

    def __init__(self, svc, label="left"):
        self.s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.s.settimeout(10)
        self.s.connect(os.path.join(svc.run_dir, "depth-%s.sock" % label))

    def ask(self, near_ns=0):
        self.s.sendall(struct.pack("<Q", near_ns))

    def read(self, timeout=10):
        """(header, packed depth, colour) of the next message, checked for what every message has to keep."""
        self.s.settimeout(timeout)
        v = struct.unpack("<4sHHIIHHHHQQQQQII4s4s", recv_exact(self.s, 80))
        h = dict(zip(("magic", "len", "flags", "seq", "unit_um", "w", "h", "cw", "ch", "depth_ns", "color_ns", "received_ns", "asked_ns",
                      "sent_ns", "depth_len", "color_len", "depth_format", "color_format"), v))
        assert (h["magic"], h["len"], h["flags"], h["unit_um"], h["depth_format"]) == (b"FDP1", 80, 0, 1000, b"RVL1"), h
        assert (h["w"], h["h"]) == (W, H) and h["depth_ns"] > 0 and h["depth_len"] % 4 == 0, h
        assert max(h["asked_ns"], h["received_ns"]) <= h["sent_ns"] <= time.monotonic_ns(), h
        if h["color_len"]:
            assert (h["cw"], h["ch"], h["color_format"]) == (1280, 720, b"MJPG") and h["color_ns"] > 0, h
        else:
            assert (h["cw"], h["ch"], h["color_ns"], h["color_format"]) == (0, 0, 0, b"\0\0\0\0"), h
        return h, recv_exact(self.s, h["depth_len"]), recv_exact(self.s, h["color_len"])

    def get(self, near_ns=0, timeout=10):
        self.ask(near_ns)
        return self.read(timeout)

    def silent(self, seconds):
        self.s.settimeout(seconds)
        with pytest.raises(socket.timeout):
            self.s.recv(1)

    def closed(self, timeout=10):
        """True when the service closes the connection within the timeout; what was still under way is read and dropped."""
        self.s.settimeout(timeout)
        try:
            while self.s.recv(1 << 16):
                pass
        except socket.timeout:
            return False
        except ConnectionError:
            pass
        return True


@pytest.fixture
def depth(serve):
    """depth(svc, label) connects a reader; they are closed before the service stops."""
    made = []

    def connect(svc, label="left"):
        made.append(Depth(svc, label))
        return made[-1]

    yield connect
    for d in made:
        d.s.close()


def sleep_until(ns):
    time.sleep(max(0, ns - time.monotonic_ns()) / 1e9)


def test_the_newest_picture_each_once_with_its_own_colour_and_stamps(tmp_path, serve, depth):
    # Two pictures that are hard to pack among the still ones: any count, and a plane with holes and steps.
    rnd = random.Random(7)
    frames = static_frames(n=10)
    frames[4] = [rnd.randrange(65536) for _ in range(W * H)]
    frames[6] = [0 if rnd.random() < 0.2 else 600 + x * 3 + (900 if 30 < x < 60 else 0) + rnd.randrange(-4, 5) for y in range(H) for x in range(W)]
    rows, made = recording(str(tmp_path / "in"), spec("depth", 10), spec("color", 12, start=30000000, late=100000000), frames)
    svc = serve(tmp_path / "in")
    shift = shift_of(svc)
    readers = {l: depth(svc, l) for l in ("left", "right")}
    lag = []
    for i in range(10):
        for label, d in readers.items():
            h, packed, jpeg = d.get()
            r, c = rows[label][0][i], rows[label][1][i]
            assert h["seq"] == i and unrvl(packed, W * H) == frames[i]
            assert jpeg == made[label]["color"][i]
            assert (h["depth_ns"], h["color_ns"]) == (stamp_ns(r) + shift, stamp_ns(c) + shift)
            assert h["received_ns"] == r["host_mono_ns"] + shift
            lag.append(h["sent_ns"] - h["received_ns"])
    assert min(lag) >= 0 and statistics.median(lag) < 20e6, lag  # the request waited, and the picture's arrival answered it
    for d in readers.values():
        d.ask()
        d.silent(0.5)  # the last one was sent: nothing newer, so nothing
    late = depth(svc)  # a new connection gets it again: newer than what *it* was sent
    assert late.get()[0]["seq"] == 9
    for c in svc.status()["cameras"]:
        assert c["depth_tap_sent"] == (11 if c["label"] == "left" else 10) and c["depth_tap_unstamped"] == 0
        assert c["depth_tap_clients"] == (2 if c["label"] == "left" else 1) and c["depth_tap_cost_us"] > 0
    assert svc.status()["frame_path_allocs"] == 0


def test_the_picture_nearest_to_a_moment(tmp_path, serve, depth):
    rows, _ = recording(str(tmp_path / "in"), spec("depth", 14), spec("color", 16, late=100000000))
    svc = serve(tmp_path / "in")
    shift = shift_of(svc)
    at = [stamp_ns(r) + shift for r in rows["left"][0]]
    come = [r["host_mono_ns"] + shift for r in rows["left"][0]]
    sleep_until(come[5] + 50000000)
    past = depth(svc)
    assert past.get(at[2] + 60000000)[0]["seq"] == 2
    assert past.get(at[0])[0]["seq"] == 3  # nearest among the ones newer than the last
    assert past.get(at[5] - 60000000)[0]["seq"] == 5
    # The present: at most half a period (100 ms) after the newest, no nearer one can come.
    assert depth(svc).get(at[5] + 80000000, timeout=0.1)[0]["seq"] == 5
    # Later than that, the next one may be nearer: it waits for it and gets the nearer of the two.
    d = depth(svc)
    for near, want in ((at[6] + 120000000, 7), (at[8] + 80000000, 8), (at[10], 10)):
        h, _, _ = d.get(near)
        assert h["seq"] == want and h["sent_ns"] >= come[want]
    never = depth(svc)
    never.ask(at[13] + 10**12)
    never.silent(1.0)


def test_a_newer_request_replaces_one_that_waits(tmp_path, serve, depth):
    rows, _ = recording(str(tmp_path / "in"), spec("depth", 10), spec("color", 12, late=100000000))
    svc = serve(tmp_path / "in")
    shift = shift_of(svc)
    at = [stamp_ns(r) + shift for r in rows["left"][0]]
    sleep_until(rows["left"][0][2]["host_mono_ns"] + shift + 50000000)
    d = depth(svc)
    d.ask(at[9])
    d.silent(0.1)
    before = time.monotonic_ns()
    d.s.sendall(struct.pack("<Q", at[8]) + struct.pack("<Q", at[1])[:3])  # and one that comes in two pieces
    time.sleep(0.05)
    d.s.sendall(struct.pack("<Q", at[1])[3:])
    h, _, _ = d.read(1)
    assert h["seq"] == 1 and h["asked_ns"] > before + 40000000
    d.silent(1.8)  # one answer: the replaced requests get none, though their pictures have come by now
    assert d.get()[0]["seq"] == 9


def test_pictures_without_colour_or_without_a_stamp(tmp_path, serve, depth):
    # Colour 2 was lost, colour 4 has no global stamp, depth 6 has none; after colour 7 the colour stops.
    rows, _ = recording(str(tmp_path / "in"), spec("depth", 9, change={6: {"glb": False}}),
                        spec("color", 8, late=100000000, change={2: {"file": ""}, 4: {"glb": False}}))
    svc = serve(tmp_path / "in")
    shift_of(svc)
    d = depth(svc)
    got = [d.get() for _ in range(8)]
    assert [h["seq"] for h, _, _ in got] == [0, 1, 2, 3, 4, 5, 7, 8]
    assert [bool(jpeg) for _, _, jpeg in got] == [True, True, False, True, False, True, True, False]
    # The last one waits a second for a colour picture that would fit it.
    assert got[-1][0]["sent_ns"] - got[-1][0]["received_ns"] > 900000000
    c = svc.cam("left")
    assert c["depth_tap_unstamped"] == 1 and c["depth_tap_sent"] == 8


def big_recording(root):
    """Pictures larger than a socket's buffers: counts that don't pack, and colour of 250 KB, in the pace that repeats."""
    rnd = random.Random(3)
    write_recording(root, TEST_CAMERAS, [[rnd.randrange(65536) for _ in range(W * H)] for _ in range(2)], colors=2, color_bytes=250000)


def test_a_reader_that_stops_is_dropped_and_the_others_go_on(tmp_path, serve, depth):
    big_recording(str(tmp_path / "in"))
    svc = serve(tmp_path / "in", args=())
    svc.wait_streaming()
    stuck, good, tap = depth(svc), depth(svc), tap_connect(svc.run_dir, "left")
    stuck.ask()
    recv_exact(stuck.s, 100)  # in mid-message, and then nothing more
    t0 = time.monotonic()
    pictures, colours, dropped = [], 0, None
    while time.monotonic() - t0 < 7:
        pictures.append(good.get(timeout=1)[0]["seq"])
        read_tap_message(tap)
        colours += 1
        if dropped is None and svc.cam("left")["depth_tap_clients"] == 1:
            dropped = time.monotonic() - t0
    assert dropped is not None and 4.5 < dropped < 6, dropped
    assert pictures == sorted(set(pictures)) and len(pictures) >= 30 and colours >= 30  # of 35 in 7 s
    assert stuck.closed()
    assert "depth client accepted nothing for 5 s" in svc.logtext()
    st = svc.status()
    assert st["frame_path_allocs"] == 0
    for c in st["cameras"]:
        assert c["depth"]["pool_drops"] == c["color"]["pool_drops"] == 0
    tap.close()


def test_readers_that_vanish_or_never_ask_do_no_harm(tmp_path, serve, depth):
    big_recording(str(tmp_path / "in"))
    svc = serve(tmp_path / "in", args=())
    svc.wait_streaming()
    free = svc.cam("left")["pool_free"]
    idle = depth(svc)
    for i in range(12):
        d = depth(svc)
        if i % 3 == 0:
            d.s.sendall(b"\1\2\3")  # half a request
        else:
            d.ask()
            if i % 3 == 1:
                recv_exact(d.s, 5000)  # in mid-message
        d.s.close()
    time.sleep(5.5)  # longer than a stalled message may take: a reader that asks for nothing may stay
    assert idle.get()[0]["color_len"] > 240000
    c = svc.cam("left")
    assert c["depth_tap_clients"] == 1
    for kind in ("depth", "color"):  # every buffer came back; what the full ring holds by now is the rest
        assert c["pool_free"][kind] >= free[kind] - 2 * c["ring_capacity"] and c[kind]["pool_drops"] == 0


def test_the_fifth_reader_is_closed(tmp_path, serve, depth):
    big_recording(str(tmp_path / "in"))
    svc = serve(tmp_path / "in", args=())
    svc.wait_streaming()
    four = [depth(svc) for _ in range(4)]
    for d in four:
        d.get()
    fifth = depth(svc)
    assert fifth.closed(2)
    for d in four:
        d.get()
    assert "4 clients already" in svc.logtext()
    assert depth(svc, "right").get()  # the limit is per camera
    four[0].s.close()
    time.sleep(0.3)
    assert depth(svc).get()


def test_a_camera_that_does_not_stream_keeps_its_socket_and_says_nothing(tmp_path, serve, depth):
    write_recording(str(tmp_path / "in"), {"left": TEST_CAMERAS["left"]}, static_frames(), colors=2)
    svc = serve(tmp_path / "in", args=())
    svc.wait_streaming(labels=("left",))
    d = depth(svc, "right")
    d.ask()
    d.silent(0.6)
    assert depth(svc).get()
    assert svc.cam("right")["depth_tap_clients"] == 1
