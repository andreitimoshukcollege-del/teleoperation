"""Helpers for femtod's tests (docs/femtod-protocol.md section 7): build the -DFEMTOD_NO_SDK binary, write synthetic
femto-record folders, run the service on them in replay mode, and talk to it.

Not a test module itself (it holds no tests); named test_femtod_* so it sits with the files that use it.
"""

import atexit
import functools
import json
import os
import shutil
import signal
import socket
import struct
import subprocess
import tempfile
import time
import zlib

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
SOURCE = os.path.join(os.path.dirname(HERE), "femto_record.cpp")


# ---- the binary ------------------------------------------------------------------------------------------------------
def _missing_toolchain():
    """Why the NO_SDK binary cannot be built here, or None."""
    cxx = shutil.which(os.environ.get("CXX", "g++"))
    if not cxx:
        return "no C++ compiler (g++) on PATH"
    probe = subprocess.run([cxx, "-x", "c++", "-E", "-"], input=b"#include <png.h>\n", stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    if probe.returncode != 0:
        return "libpng's header png.h not found (apt install libpng-dev)"
    return None


@functools.lru_cache(maxsize=None)
def _build():
    why = _missing_toolchain()
    if why:
        return None, why
    out = tempfile.mkdtemp(prefix="femtod-bin-")
    atexit.register(shutil.rmtree, out, True)
    exe = os.path.join(out, "femtod_nosdk")
    # FEMTOD_TEST_CXXFLAGS: extra flags, for a sanitizer run (e.g. "-g -fsanitize=address,undefined" or "-g -fsanitize=thread").
    extra = os.environ.get("FEMTOD_TEST_CXXFLAGS", "").split()
    cmd = [shutil.which(os.environ.get("CXX", "g++")), "-O2", "-std=c++14", "-Wall", "-DFEMTOD_NO_SDK"] + extra + [SOURCE, "-o", exe, "-lpng", "-lpthread"]
    r = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    if r.returncode != 0:
        pytest.fail("building the NO_SDK femtod failed:\n" + r.stdout.decode(errors="replace")[-4000:])
    return exe, None


def binary():
    """The NO_SDK binary. A missing compiler or libpng fails the test in CI and skips it, saying why, elsewhere."""
    exe, why = _build()
    if exe is None:
        if os.environ.get("CI"):
            pytest.fail("femtod tests need g++ and libpng in CI: " + why)
        pytest.skip("femtod tests skipped: " + why)
    return exe


# ---- synthetic recordings ------------------------------------------------------------------------------------------
def png16(width, height, values):
    """A 16-bit greyscale PNG from a flat list of width*height values (no filter)."""
    raw = bytearray()
    for y in range(height):
        raw.append(0)
        raw += struct.pack(">%dH" % width, *values[y * width:(y + 1) * width])

    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data) & 0xFFFFFFFF)

    ihdr = struct.pack(">IIBBBBB", width, height, 16, 0, 0, 0, 0)
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", zlib.compress(bytes(raw), 1)) + chunk(b"IEND", b"")


def read_png16(data):
    """(width, height, values) of a 16-bit greyscale PNG, any of the five row filters."""
    assert data[:8] == b"\x89PNG\r\n\x1a\n"
    pos, idat = 8, b""
    w = h = 0
    while pos < len(data):
        n = struct.unpack(">I", data[pos:pos + 4])[0]
        kind = data[pos + 4:pos + 8]
        body = data[pos + 8:pos + 8 + n]
        if kind == b"IHDR":
            w, h, depth, ctype = struct.unpack(">IIBB", body[:10])
            assert depth == 16 and ctype == 0, (depth, ctype)
        elif kind == b"IDAT":
            idat += body
        pos += 12 + n
    raw = zlib.decompress(idat)
    bpp, stride = 2, w * 2
    prev = bytearray(stride)
    out = []
    i = 0
    for _ in range(h):
        f = raw[i]
        line = bytearray(raw[i + 1:i + 1 + stride])
        i += 1 + stride
        for x in range(stride):
            a = line[x - bpp] if x >= bpp else 0
            b = prev[x]
            c = prev[x - bpp] if x >= bpp else 0
            if f == 1:
                line[x] = (line[x] + a) & 0xFF
            elif f == 2:
                line[x] = (line[x] + b) & 0xFF
            elif f == 3:
                line[x] = (line[x] + ((a + b) >> 1)) & 0xFF
            elif f == 4:
                p = a + b - c
                pa, pb, pc = abs(p - a), abs(p - b), abs(p - c)
                line[x] = (line[x] + (a if pa <= pb and pa <= pc else b if pb <= pc else c)) & 0xFF
        out.extend(struct.unpack(">%dH" % w, bytes(line)))
        prev = line
    return w, h, out


def fake_jpeg(width, height, tag, size):
    """A byte string the service takes for MJPEG: SOI, an SOF0 with the size, a comment carrying tag, padding, EOI.
    Never decoded by anyone: femtod passes colour through, so the bytes are what is checked."""
    sof = b"\xff\xc0" + struct.pack(">HBHHB", 17, 8, height, width, 3) + b"\x01\x22\x00\x02\x11\x01\x03\x11\x01"
    com_body = tag.encode()
    data = b"\xff\xd8" + sof + b"\xff\xfe" + struct.pack(">H", len(com_body) + 2) + com_body
    while len(data) + 4 < size:
        pad = min(size - len(data) - 4 - 4, 65000)
        if pad <= 0:
            break
        data += b"\xff\xfe" + struct.pack(">H", pad + 2) + bytes((i * 7 + 3) & 0x7F for i in range(pad))
    return data + b"\xff\xd9"


INDEX_HEADER = "seq,sdk_index,device_ts_us,system_ts_us,global_ts_us,host_mono_ns,host_realtime_ns,bytes,file,note\n"


def write_recording(root, cameras, depth_frames, w=128, h=96, colors=8, color_bytes=2000, ir_frames=2):
    """A femto-record folder at root: per camera (label -> serial) depth frames from depth_frames (a list of flat
    value lists), `colors` distinct fake JPEGs and a couple of IR frames, index CSVs and a calibration.json. Returns
    {label: {"depth": [values...], "color": [bytes...], "calib": bytes}}."""
    made = {}
    for label, serial in cameras.items():
        d = os.path.join(root, label)
        for sub in ("depth", "color", "ir"):
            os.makedirs(os.path.join(d, sub), exist_ok=True)
        rows = []
        for i, vals in enumerate(depth_frames):
            name = "depth/%06d.png" % i
            data = png16(w, h, vals)
            with open(os.path.join(d, name), "wb") as f:
                f.write(data)
            rows.append("%d,%d,%d,0,0,0,0,%d,%s,\n" % (i, i + 1, 1000 + i * 66666, len(data), name))
        with open(os.path.join(d, "index_depth.csv"), "w") as f:
            f.write(INDEX_HEADER + "".join(rows))
        payloads, rows = [], []
        for i in range(colors):
            name = "color/%06d.jpg" % i
            data = fake_jpeg(1280, 720, "%s-color-%d" % (label, i), color_bytes)
            payloads.append(data)
            with open(os.path.join(d, name), "wb") as f:
                f.write(data)
            rows.append("%d,%d,0,0,0,0,0,%d,%s,\n" % (i, i + 1, len(data), name))
        with open(os.path.join(d, "index_color.csv"), "w") as f:
            f.write(INDEX_HEADER + "".join(rows))
        rows = []
        for i in range(ir_frames):
            name = "ir/%06d.png" % i
            data = png16(w, h, [(100 + i + x) % 65536 for x in range(w * h)])
            with open(os.path.join(d, name), "wb") as f:
                f.write(data)
            rows.append("%d,%d,0,0,0,0,0,%d,%s,\n" % (i, i + 1, len(data), name))
        with open(os.path.join(d, "index_ir.csv"), "w") as f:
            f.write(INDEX_HEADER + "".join(rows))
        calib = json.dumps({"serial": serial, "label": label, "kind": "femto-bolt", "synthetic": True}, indent=1).encode() + b"\n"
        with open(os.path.join(d, "calibration.json"), "wb") as f:
            f.write(calib)
        made[label] = {"depth": depth_frames, "color": payloads, "calib": calib}
    return made


def static_frames(w=128, h=96, n=4):
    """Depth frames of a still scene: a slanted plane, with 1 mm of frame-to-frame noise and a few invalid pixels."""
    frames = []
    for k in range(n):
        vals = [(0 if (x * 7 + y * 3) % 97 == 0 else 1000 + x + y + ((x + y + k) % 2)) for y in range(h) for x in range(w)]
        frames.append(vals)
    return frames


def moving_frames(w=128, h=96, n=4):
    """Depth frames of a scene that moves: everything 100 mm further each frame, over a loop of four."""
    return [[1000 + 100 * k + x for y in range(h) for x in range(w)] for k in range(n)]


# ---- the service --------------------------------------------------------------------------------------------------
TEST_CAMERAS = {"left": "TESTSER0001", "right": "TESTSER0002"}


def write_config(path, rec_dir, **over):
    import getpass

    keys = {
        "labels": ",".join("%s=%s" % (s, l) for l, s in TEST_CAMERAS.items()),
        "depth_mode": "wfov_binned",
        "depth_fps": "15",
        "color_fps": "30",
        "ring_s": "2",
        "motion_lag_s": "0.4",
        "motion_pixel_mm": "20",
        "motion_mean_mm": "5",
        "motion_changed_frac": "0.05",
        "min_free_gb": "0",
        "recordings_dir": rec_dir,
        "writer_threads": "2",
        "user": getpass.getuser(),
    }
    keys.update({k: str(v) for k, v in over.items()})
    with open(path, "w") as f:
        f.write("# femtod test config\n")
        for k, v in keys.items():
            f.write("%s = %s\n" % (k, v))


class Service:
    """femtod --serve --replay on a folder, in its own run directory; stopped with SIGTERM."""

    def __init__(self, replay, workdir, replay_fps=None, args=(), **config):
        self.work = workdir
        self.run_dir = tempfile.mkdtemp(prefix="fd-run-")  # short: a Unix socket path is at most 107 bytes
        self.rec_dir = os.path.join(workdir, "rec")
        os.makedirs(self.rec_dir, exist_ok=True)
        self.config = os.path.join(workdir, "femtod.conf")
        write_config(self.config, self.rec_dir, **config)
        self.log_path = os.path.join(workdir, "femtod.log")
        self.log = open(self.log_path, "wb")
        cmd = [binary(), "--serve", "--replay", replay, "--run-dir", self.run_dir, "--config", self.config]
        if replay_fps:
            cmd += ["--replay-fps", str(replay_fps)]
        cmd += list(args)
        self.proc = subprocess.Popen(cmd, stdout=self.log, stderr=subprocess.STDOUT)

    def logtext(self):
        self.log.flush()
        with open(self.log_path, "rb") as f:
            return f.read().decode(errors="replace")

    def wait_streaming(self, labels=("left", "right"), frames=1, timeout=15):
        """Waits until those cameras stream and have `frames` depth frames in the ring; returns the last status."""
        t0 = time.time()
        st = None
        while time.time() - t0 < timeout:
            if self.proc.poll() is not None:
                pytest.fail("femtod exited with %s:\n%s" % (self.proc.returncode, self.logtext()))
            try:
                st = self.request("status")[-1]
                cams = {c["label"]: c for c in st["cameras"]}
                if all(cams[l]["state"] == "streaming" and cams[l]["ring_frames"] >= frames for l in labels):
                    return st
            except (OSError, ConnectionError, ValueError):
                pass
            time.sleep(0.05)
        pytest.fail("cameras %s not streaming with %d frames in %d s; last status %s\n%s" % (labels, frames, timeout, st, self.logtext()))

    def connect(self):
        return Conn(os.path.join(self.run_dir, "control.sock"))

    def request(self, line, wait_final=False, timeout=30):
        c = self.connect()
        try:
            c.send(line)
            out = [c.readline(timeout)]
            if wait_final and out[-1].get("ok") and out[-1].get("event") == "accepted":
                out.append(c.readline(timeout))
            return out
        finally:
            c.close()

    def status(self):
        return self.request("status")[-1]

    def cam(self, label):
        return {c["label"]: c for c in self.status()["cameras"]}[label]

    def stop(self):
        if self.proc.poll() is None:
            self.proc.send_signal(signal.SIGTERM)
            try:
                self.proc.wait(15)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
                pytest.fail("femtod did not stop within 15 s of SIGTERM:\n" + self.logtext())
        self.log.close()
        self.leftover = sorted(os.listdir(self.run_dir))  # the service unlinks its sockets at exit
        if not self.leftover:
            os.rmdir(self.run_dir)
        return self.proc.returncode


class Conn:
    """One control connection: send a line, read JSON lines."""

    def __init__(self, path):
        self.s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.s.settimeout(10)
        self.s.connect(path)
        self.buf = b""

    def send(self, line):
        self.s.sendall((line + "\n").encode())

    def sendraw(self, data):
        self.s.sendall(data)

    def readline(self, timeout=30):
        self.s.settimeout(timeout)
        while b"\n" not in self.buf:
            chunk = self.s.recv(65536)
            if not chunk:
                raise ConnectionError("closed by the service (buffer %r)" % self.buf[:200])
            self.buf += chunk
        line, self.buf = self.buf.split(b"\n", 1)
        return json.loads(line.decode())

    def close(self):
        self.s.close()


# ---- the tap ------------------------------------------------------------------------------------------------------
def tap_connect(run_dir, label):
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    s.settimeout(10)
    s.connect(os.path.join(run_dir, "tap-%s.sock" % label))
    return s


def recv_exact(s, n):
    data = b""
    while len(data) < n:
        chunk = s.recv(n - len(data))
        if not chunk:
            raise ConnectionError("tap closed after %d of %d bytes" % (len(data), n))
        data += chunk
    return data


def read_tap_message(s):
    """(header dict, payload) of one tap message (protocol section 3)."""
    hdr = recv_exact(s, 32)
    magic, hlen, flags, w, h, seq, cap, plen, fourcc = struct.unpack("<4sHHHHIQI4s", hdr)
    assert magic == b"FTP1" and fourcc == b"MJPG", hdr
    if hlen > 32:
        recv_exact(s, hlen - 32)
    payload = recv_exact(s, plen)
    return {"flags": flags, "w": w, "h": h, "seq": seq, "capture_ns": cap, "len": plen}, payload
