"""The camera wire as the scene watch receives it: CameraHost's JPEG chunks (ADR 0014) and the observer keepalive
(ADR 0014 amendment 7: version 2 with a role byte; an observer gets copies at no more than 2 fps and never displaces
the headset).

A copy of the parts of Core's ``Camera/CameraChunkCodec.cs`` and ``CameraSubscribeCodec.cs`` the watch needs, pinned
by the same golden file as the Isaac renderer's copy (``robot/isaac/golden/camera-wire-v1.json``, written by
``CameraWireGoldenTests``, ``just gen-camera-wire-golden``). Little-endian throughout.

    chunk: 0 u16 magic 0x5643, 2 u8 version 1, 3 u32 frameId, 7 u16 chunkIndex, 9 u16 chunkCount, 11 i64 captureTicks,
           19 i64 sendTicks, 27 i64 ticksPerSecond, 35 u16 width, 37 u16 height, 39 u16 payloadBytes, 41 payload
    keepalive v2: 0 u16 magic 0x5343, 2 u8 version 2, 3 u16 maxFramesPerSecond, 5 i64 sendTicks, 13 u8 role
"""
from __future__ import annotations

import socket
import struct
import time
from dataclasses import dataclass
from typing import Dict, Iterator, Optional, Tuple

CHUNK_MAGIC = 0x5643
SUBSCRIBE_MAGIC = 0x5343
VERSION = 1
ROLE_VERSION = 2
HEADER_BYTES = 41
MAX_DATAGRAM_BYTES = 1200
MAX_PAYLOAD_BYTES = MAX_DATAGRAM_BYTES - HEADER_BYTES
ROLE_PRIMARY = 0
ROLE_OBSERVER = 1
OBSERVER_MAX_FPS = 2
DEFAULT_PORTS = {"left": 6008, "right": 6009}      # the Femto Bolts' colour feeds (ADR 0014)

_HEADER = struct.Struct("<HBIHHqqqHHH")
_ROLE_SUBSCRIBE = struct.Struct("<HBHqB")


@dataclass(frozen=True)
class FrameStamp:
    frame_id: int
    capture_ticks: int
    send_ticks: int
    ticks_per_second: int
    width: int
    height: int


def decode_chunk(d: bytes) -> Optional[Tuple[FrameStamp, int, int, bytes]]:
    """(stamp, chunk index, chunk count, payload), or None for anything that is not exactly a well-formed chunk."""
    if len(d) < HEADER_BYTES:
        return None
    magic, version, frame_id, index, count, capture, send, tps, width, height, size = _HEADER.unpack_from(d)
    last = index == count - 1
    if (magic != CHUNK_MAGIC or version != VERSION or count == 0 or index >= count or size == 0
            or size > MAX_PAYLOAD_BYTES or len(d) != HEADER_BYTES + size or (not last and size != MAX_PAYLOAD_BYTES)
            or tps <= 0 or width == 0 or height == 0):
        return None
    return FrameStamp(frame_id, capture, send, tps, width, height), index, count, d[HEADER_BYTES:]


def encode_subscribe_role(max_fps: int, send_ticks: int, role: int) -> bytes:
    if role not in (ROLE_PRIMARY, ROLE_OBSERVER):
        raise ValueError(f"unknown role {role}")
    return _ROLE_SUBSCRIBE.pack(SUBSCRIBE_MAGIC, ROLE_VERSION, max_fps, send_ticks, role)


class Reassembler:
    """JPEG frames from chunks. Keeps the newest few frames in progress; a frame is done once every chunk arrived. A
    newer frame finished first drops the older ones (frames are only useful newest-first)."""

    def __init__(self, keep=3):
        self.keep = keep
        self.parts: Dict[int, dict] = {}
        self.last_done = None

    def push(self, d: bytes) -> Optional[Tuple[FrameStamp, bytes]]:
        r = decode_chunk(d)
        if r is None:
            return None
        stamp, index, count, payload = r
        fid = stamp.frame_id
        if self.last_done is not None and ((fid - self.last_done) & 0xFFFFFFFF) > 0x7FFFFFFF:
            return None                      # older than a frame already given out
        f = self.parts.get(fid)
        if f is None or f["stamp"] != stamp or f["count"] != count:
            f = self.parts[fid] = {"stamp": stamp, "count": count, "chunks": {}}
            while len(self.parts) > self.keep:           # drop the oldest frame in progress (serial order)
                self.parts.pop(max(self.parts, key=lambda k: (fid - k) & 0xFFFFFFFF))
        f["chunks"][index] = payload
        if len(f["chunks"]) < count:
            return None
        jpeg = b"".join(f["chunks"][i] for i in range(count))
        self.last_done = fid
        for k in list(self.parts):
            if ((fid - k) & 0xFFFFFFFF) < 0x80000000:      # this frame and older ones
                self.parts.pop(k)
        return stamp, jpeg


class CameraObserver:
    """One CameraHost feed as an observer: a version-2 keepalive with role 1 every second, frames at up to 2 fps.
    Iterate frames(): (stamp, jpeg bytes, arrival time.monotonic())."""

    def __init__(self, host, port, max_fps=OBSERVER_MAX_FPS, no_frames_s=10.0):
        self.addr = (host, port)
        self.max_fps = max(1, min(int(round(max_fps)), 0xFFFF))
        self.no_frames_s = no_frames_s
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 21)
        self.sock.setblocking(False)
        self.asm = Reassembler()
        self.last_keepalive = None
        self.last_frame = None
        self.started = None

    def fileno(self):
        return self.sock.fileno()

    def keepalive(self, now):
        self.sock.sendto(encode_subscribe_role(self.max_fps, int(now * 1e7), ROLE_OBSERVER), self.addr)
        self.last_keepalive = now

    def poll(self, now=None):
        """Send the keepalive when due and read what arrived; returns the newest finished frame or None."""
        now = time.monotonic() if now is None else now
        self.started = self.started if self.started is not None else now
        if self.last_keepalive is None or now - self.last_keepalive >= 1.0:
            self.keepalive(now)
        out = None
        while True:
            try:
                d, src = self.sock.recvfrom(2048)
            except (BlockingIOError, InterruptedError):
                break
            except OSError:
                break
            r = self.asm.push(d)
            if r is not None:
                out = (r[0], r[1], now)
                self.last_frame = now
        return out

    def silent_for(self, now):
        return now - (self.last_frame if self.last_frame is not None else (self.started or now))

    def close(self):
        self.sock.close()
