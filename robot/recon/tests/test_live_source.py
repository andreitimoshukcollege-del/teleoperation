"""The live scan's pictures from the robot (live.source), against a camera service and a RobotHost played here over real sockets."""
import json
import os
import struct
import time

import numpy as np
import pytest

from teleop_recon.live import source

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
        t = time.perf_counter()
        source.unpack_rvl(b, len(px))
        best = min(best, time.perf_counter() - t)
    print(f"{len(b)} bytes, {best * 1e3:.1f} ms")
    assert best < 0.03                                          # about 10 ms alone; the suite runs many at once
