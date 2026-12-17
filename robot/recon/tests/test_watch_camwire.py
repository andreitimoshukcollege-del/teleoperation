"""The scene watch's copy of the camera wire against the C# (robot/isaac/golden/camera-wire-v1.json, written by
CameraWireGoldenTests), the reassembler, and the observer end to end over loopback UDP."""
import json
import os
import socket
import struct
import time

import pytest

from teleop_recon import watch_camwire as cw

GOLDEN = os.path.join(os.path.dirname(__file__), "..", "..", "isaac", "golden", "camera-wire-v1.json")


def golden():
    if not os.path.exists(GOLDEN):
        pytest.fail(f"{GOLDEN} is missing: the camera wire cannot be checked")
    with open(GOLDEN) as f:
        return json.load(f)


def pattern(n):
    return bytes((7 * i + 3) & 0xFF for i in range(n))


def test_every_golden_frame_decodes_byte_for_byte():
    g = golden()
    assert int(g["maxDatagramBytes"]) == cw.MAX_DATAGRAM_BYTES and int(g["headerBytes"]) == cw.HEADER_BYTES
    assert int(g["observerMaxFramesPerSecond"]) == cw.OBSERVER_MAX_FPS
    for f in g["frames"]:
        stamp = cw.FrameStamp(f["frameId"], f["captureTicks"], f["sendTicks"], f["ticksPerSecond"], f["width"], f["height"])
        asm, done = cw.Reassembler(), None
        chunks = [bytes.fromhex(h) for h in f["chunks"]]
        for i, c in enumerate(chunks):
            s, index, count, _ = cw.decode_chunk(c)
            assert (s, index, count) == (stamp, i, len(chunks))
        for c in reversed(chunks):              # any order
            done = asm.push(c) or done
        assert done is not None and done[0] == stamp and done[1] == pattern(f["length"])


def test_every_golden_role_keepalive_encodes():
    for k in golden()["roleKeepalives"]:
        assert cw.encode_subscribe_role(k["maxFramesPerSecond"], k["sendTicks"], k["role"]).hex() == k["hex"]
    with pytest.raises(ValueError):
        cw.encode_subscribe_role(0, 0, 2)


def chunks_of(fid, jpeg, w=640, h=360, tps=10_000_000):
    n = (len(jpeg) + cw.MAX_PAYLOAD_BYTES - 1) // cw.MAX_PAYLOAD_BYTES
    out = []
    for i in range(n):
        p = jpeg[i * cw.MAX_PAYLOAD_BYTES:(i + 1) * cw.MAX_PAYLOAD_BYTES]
        out.append(struct.pack("<HBIHHqqqHHH", cw.CHUNK_MAGIC, 1, fid, i, n, 5, 6, tps, w, h, len(p)) + p)
    return out


def test_reassembler_drops_older_frames_and_refuses_junk():
    asm = cw.Reassembler()
    a, b = chunks_of(10, pattern(3000)), chunks_of(11, pattern(2500))
    assert asm.push(a[0]) is None
    for c in b:
        r = asm.push(c)
    assert r[0].frame_id == 11
    for c in a[1:]:                              # frame 10 finishing late is not given out
        assert asm.push(c) is None
    assert asm.push(b"junk") is None
    assert cw.decode_chunk(a[0][:-1]) is None    # a short non-final chunk
    # frame ids wrap
    asm = cw.Reassembler()
    for c in chunks_of(0xFFFFFFFF, b"x" * 10):
        asm.push(c)
    assert asm.push(chunks_of(0, b"y" * 10)[0])[0].frame_id == 0


def test_observer_sends_role_keepalives_and_reassembles():
    host = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    host.bind(("127.0.0.1", 0))
    host.settimeout(2.0)
    obs = cw.CameraObserver("127.0.0.1", host.getsockname()[1])
    try:
        obs.poll()
        d, src = host.recvfrom(64)
        assert len(d) == 14 and d[2] == cw.ROLE_VERSION and d[13] == cw.ROLE_OBSERVER
        assert struct.unpack_from("<H", d, 3)[0] == cw.OBSERVER_MAX_FPS
        jpeg = pattern(5000)
        for c in chunks_of(7, jpeg):
            host.sendto(c, src)
        got, t0 = None, time.monotonic()
        while got is None and time.monotonic() - t0 < 2.0:
            got = obs.poll()
            time.sleep(0.01)
        assert got is not None and got[0].frame_id == 7 and got[1] == jpeg
        assert obs.silent_for(time.monotonic()) < 2.0
    finally:
        obs.close()
        host.close()
