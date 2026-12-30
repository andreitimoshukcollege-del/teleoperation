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
