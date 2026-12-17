"""The scan port's and the joint observer port's messages, as RobotHost speaks them (docs/recon-scan-delivery.md
sections 4 and 5). Standard library only.

A mirror of core/Teleop.RobotArm/Wire's ReconChunkCodec, JointObserverCodec and JointStateCodec, held to the same
bytes by robot/recon/golden/recon-wire-v1.json (tests/test_robot_link.py; `just gen-recon-wire-golden` rewrites the
golden from the C# codecs). Every decoder returns None for bytes the C# decoder refuses.

Other PC tools that need the arm's state while the headset operates (the Watch detector) import JointObserver from
here: it never displaces the headset on the joint port.
"""
import socket
import struct
import time

# ---- scan port (section 4) ----
FETCH_TAG, CHUNK_TAG, GONE_TAG = 0x91, 0x92, 0x93
VERSION = 1
FETCH_BYTES, GONE_BYTES, CHUNK_HEADER_BYTES = 16, 12, 20
CHUNK_PAYLOAD_BYTES, MAX_DATAGRAM_BYTES, MAX_CHUNKS_PER_FETCH = 1152, 1200, 64
MAX_SCAN_BYTES = 32 * 1024 * 1024

# ---- observer port (section 5) ----
OBSERVE_TAG, REFUSE_TAG = 0x95, 0x96
OBSERVE_BYTES, REFUSE_BYTES, MAX_RATE_HZ = 20, 4, 10
REFUSE_UNKNOWN_VERSION, REFUSE_DISPLACED = 1, 2

# ---- joint frames (JointStateCodec v1, ADR 0018) ----
FRAME_VERSION = 1
FRAME_HEADER_BYTES = 1 + 4 + 8 * 5 + 1
FRAME_JOINT_BYTES = 6
MAX_JOINTS = (256 - FRAME_HEADER_BYTES) // FRAME_JOINT_BYTES
SENSED_FLAG = 0x01

DEFAULT_SCAN_PORT, DEFAULT_OBSERVER_PORT = 6006, 6010


def key_of(sha256_hex):
    """The scan's 8-byte key: the first 8 bytes of its sha256, read as a little-endian u64."""
    return struct.unpack_from("<Q", bytes.fromhex(sha256_hex))[0]


def chunk_count(size):
    return 0 if size <= 0 else (size + CHUNK_PAYLOAD_BYTES - 1) // CHUNK_PAYLOAD_BYTES


def chunk_length(size, index):
    n = chunk_count(size)
    if index < 0 or index >= n:
        return 0
    return size - CHUNK_PAYLOAD_BYTES * (n - 1) if index == n - 1 else CHUNK_PAYLOAD_BYTES


def encode_fetch(key, first, count):
    if not 1 <= count <= MAX_CHUNKS_PER_FETCH:
        raise ValueError(f"count {count} outside 1..{MAX_CHUNKS_PER_FETCH}")
    return struct.pack("<BBHIQ", FETCH_TAG, VERSION, count, first, key)


def decode_fetch(b):
    if len(b) != FETCH_BYTES or b[0] != FETCH_TAG or b[1] != VERSION:
        return None
    _, _, count, first, key = struct.unpack("<BBHIQ", b)
    if not 1 <= count <= MAX_CHUNKS_PER_FETCH:
        return None
    return {"key": key, "first": first, "count": count}


def encode_chunk(key, scan, index):
    n = chunk_length(len(scan), index)
    if n == 0 or len(scan) > MAX_SCAN_BYTES:
        raise ValueError("no such chunk")
    off = index * CHUNK_PAYLOAD_BYTES
    return struct.pack("<BBHIQI", CHUNK_TAG, VERSION, n, index, key, len(scan)) + bytes(scan[off:off + n])


def decode_chunk(b):
    """{key, index, total_size, payload} or None."""
    if len(b) < CHUNK_HEADER_BYTES or b[0] != CHUNK_TAG or b[1] != VERSION:
        return None
    _, _, n, index, key, size = struct.unpack_from("<BBHIQI", b)
    if size == 0 or size > MAX_SCAN_BYTES or index >= chunk_count(size):
        return None
    if n != chunk_length(size, index) or len(b) != CHUNK_HEADER_BYTES + n:
        return None
    return {"key": key, "index": index, "total_size": size, "payload": bytes(b[CHUNK_HEADER_BYTES:])}


def encode_gone(key):
    return struct.pack("<BBHQ", GONE_TAG, VERSION, 0, key)


def decode_gone(b):
    if len(b) != GONE_BYTES or b[0] != GONE_TAG or b[1] != VERSION:
        return None
    return {"key": struct.unpack_from("<Q", b, 4)[0]}


def encode_observe(rate_hz, observer_ticks, observer_tps, version=VERSION):
    if not 1 <= rate_hz <= 255 or observer_tps <= 0:
        raise ValueError("rate 1..255 and ticks per second > 0")
    return struct.pack("<BBBBqq", OBSERVE_TAG, version, rate_hz, 0, observer_ticks, observer_tps)


def decode_observe(b):
    """{version, rate_hz (clamped 1..10), observer_ticks, observer_tps}, {version} alone for another version, or None."""
    if len(b) < 2 or b[0] != OBSERVE_TAG:
        return None
    if b[1] != VERSION:
        return {"version": b[1]}
    if len(b) != OBSERVE_BYTES:
        return None
    _, v, rate, _, ticks, tps = struct.unpack("<BBBBqq", b)
    if tps <= 0:
        return None
    return {"version": v, "rate_hz": max(1, min(MAX_RATE_HZ, rate)), "observer_ticks": ticks, "observer_tps": tps}


def encode_refuse(reason, host_version=VERSION):
    return struct.pack("<BBBB", REFUSE_TAG, host_version, reason, 0)


def decode_refuse(b):
    if len(b) != REFUSE_BYTES or b[0] != REFUSE_TAG:
        return None
    return {"host_version": b[1], "reason": b[2]}


def f32(x):
    """x as the f32 the wire carries."""
    return struct.unpack("<f", struct.pack("<f", x))[0]


def encode_frame(sequence, robot_send_ticks, sensed_ticks, echo_observer_ticks, echo_recv_ticks, tps, joints):
    """joints: [(motor, value, sensed)]."""
    if len(joints) > MAX_JOINTS:
        raise ValueError("too many joints")
    out = bytearray(struct.pack("<BIqqqqqB", FRAME_VERSION, sequence, robot_send_ticks, sensed_ticks,
                                echo_observer_ticks, echo_recv_ticks, tps, len(joints)))
    for motor, value, sensed in joints:
        out += struct.pack("<BBf", motor, SENSED_FLAG if sensed else 0, value)
    return bytes(out)


def decode_frame(b):
    """{sequence, robot_send_ticks, sensed_ticks, echo_observer_ticks, echo_recv_ticks, tps, joints: [(motor, value,
    sensed)]} or None. Trailing bytes are allowed, as in JointStateCodec."""
    if len(b) < FRAME_HEADER_BYTES or b[0] != FRAME_VERSION:
        return None
    _, seq, send, sensed, echo, recv, tps, count = struct.unpack_from("<BIqqqqqB", b)
    if tps <= 0 or count > MAX_JOINTS or len(b) < FRAME_HEADER_BYTES + FRAME_JOINT_BYTES * count:
        return None
    joints = []
    for k in range(count):
        motor, flags, value = struct.unpack_from("<BBf", b, FRAME_HEADER_BYTES + FRAME_JOINT_BYTES * k)
        joints.append((motor, value, bool(flags & SENSED_FLAG)))
    return {"sequence": seq, "robot_send_ticks": send, "sensed_ticks": sensed, "echo_observer_ticks": echo,
            "echo_recv_ticks": recv, "tps": tps, "joints": joints}


class ObserverError(Exception):
    """No frames (a RobotHost without the observer port), or a refusal."""


class JointObserver:
    """The joint-state observer (section 5): keepalives once a second, frames at rate_hz (at most 10). It never
    displaces the headset. Use as an iterator of decoded frames, each with "recv_s" (time.monotonic at arrival)."""

    TPS = 10_000_000

    def __init__(self, host, port=DEFAULT_OBSERVER_PORT, rate_hz=MAX_RATE_HZ, no_frames_s=3.0):
        self.addr = (host, port)
        self.rate_hz = rate_hz
        self.no_frames_s = no_frames_s
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(0.2)
        self._last_keepalive = None
        self._last_frame = None
        self._start = None

    def _ticks(self):
        return int(time.monotonic() * self.TPS)

    def keepalive(self):
        self.sock.sendto(encode_observe(self.rate_hz, self._ticks(), self.TPS), self.addr)
        self._last_keepalive = time.monotonic()

    def frames(self, seconds=None):
        self._start = time.monotonic()
        while seconds is None or time.monotonic() - self._start < seconds:
            now = time.monotonic()
            if self._last_keepalive is None or now - self._last_keepalive >= 1.0:
                self.keepalive()
            silent_since = self._last_frame if self._last_frame is not None else self._start
            if now - silent_since > self.no_frames_s:
                raise ObserverError(f"no joint frames from {self.addr[0]}:{self.addr[1]} in {self.no_frames_s:.0f} s: "
                                    "no observer support on this RobotHost, or RobotHost is not running")
            try:
                data, src = self.sock.recvfrom(2048)
            except socket.timeout:
                continue
            if src[0] != self.addr[0] and self.addr[0] not in ("0.0.0.0", "localhost"):
                continue
            r = decode_refuse(data)
            if r is not None:
                why = {REFUSE_UNKNOWN_VERSION: f"RobotHost speaks observer version {r['host_version']}, not {VERSION}",
                       REFUSE_DISPLACED: "another observer took the slot"}.get(r["reason"], f"reason {r['reason']}")
                raise ObserverError("refused: " + why)
            f = decode_frame(data)
            if f is None:
                continue
            self._last_frame = time.monotonic()
            f["recv_s"] = self._last_frame
            yield f

    def close(self):
        self.sock.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


class FetchError(Exception):
    pass


def fetch_scan(host, sha256_hex, port=DEFAULT_SCAN_PORT, timeout_s=10.0, window=4, per_fetch=32):
    """The offered scan's bytes over the scan port, as the headset fetches them (up to `window` fetches of
    `per_fetch` chunks in flight). Checks the sha256. Raises FetchError on a 0x93 (no longer offered), on no
    progress for timeout_s, or on a sha mismatch."""
    import hashlib
    key = key_of(sha256_hex)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(0.05)
    addr = (host, port)
    try:
        size, buf, have = None, None, None
        inflight = {}  # first chunk -> (count, sent_s)
        last_progress = time.monotonic()
        sock.sendto(encode_fetch(key, 0, 1), addr)
        inflight[0] = (1, last_progress)
        while True:
            now = time.monotonic()
            if now - last_progress > timeout_s:
                raise FetchError(f"no progress for {timeout_s:.0f} s from {host}:{port}")
            try:
                data, _ = sock.recvfrom(2048)
            except socket.timeout:
                data = None
            if data is not None:
                if decode_gone(data) is not None:
                    raise FetchError("RobotHost no longer offers that scan (0x93 gone)")
                c = decode_chunk(data)
                if c is not None and c["key"] == key:
                    if size is None:
                        size = c["total_size"]
                        buf = bytearray(size)
                        have = bytearray(chunk_count(size))
                    if c["total_size"] == size and not have[c["index"]]:
                        off = c["index"] * CHUNK_PAYLOAD_BYTES
                        buf[off:off + len(c["payload"])] = c["payload"]
                        have[c["index"]] = 1
                        last_progress = time.monotonic()
                    if size is not None and all(have):
                        break
            if size is None:
                if now - inflight[0][1] > 0.25:
                    sock.sendto(encode_fetch(key, 0, 1), addr)
                    inflight[0] = (1, now)
                continue
            # retire fetches that are complete or quiet, then fill the window with missing runs
            for first in list(inflight):
                count, sent = inflight[first]
                if all(have[first:first + count]) or (now - sent > 0.25 and now - last_progress > 0.25):
                    del inflight[first]
            asked = set()
            for first, (count, _) in inflight.items():
                asked.update(range(first, first + count))
            i, n = 0, len(have)
            while len(inflight) < window and i < n:
                if have[i] or i in asked:
                    i += 1
                    continue
                j = i
                while j < n and j - i < per_fetch and not have[j] and j not in asked:
                    j += 1
                sock.sendto(encode_fetch(key, i, j - i), addr)
                inflight[i] = (j - i, time.monotonic())
                asked.update(range(i, j))
                i = j
        data = bytes(buf)
        got = hashlib.sha256(data).hexdigest()
        if got != sha256_hex.lower():
            raise FetchError(f"sha256 mismatch: got {got}, offered {sha256_hex}")
        return data
    finally:
        sock.close()
