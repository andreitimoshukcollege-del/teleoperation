"""The live scan's pictures from the robot itself: the depth tap of its camera service (docs/femtod-protocol.md section 9) and the
arm's joints from RobotHost's observer (recon_wire). ``Live.lists`` gives lists of ``run.Shot``s, as ``run.replay`` does.

    Tap (a thread per camera): asks, receives -> Live._ask (a thread): asks for pairs, puts them in order -> lists(): unpacks, joints -> Shots

What doesn't pass a check becomes no Shot: the live scan then says nothing, which is allowed; something false is not.
"""
from __future__ import annotations

import struct
from dataclasses import dataclass

import numpy as np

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
