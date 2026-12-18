"""A still streamed while it is captured (docs/femtod-protocol.md sections 2, 4 and 8): femtod renames each frame's
files into place whole and names the job's folder in its accepted line; `femtoctl still --tar` sends each frame as it
appears and the rest after the done line. Checked against the -DFEMTOD_NO_SDK build in replay mode.

Run with -s to see the streaming timings (first frame bytes after the request, stream end after done)."""

import importlib.util
import io
import json
import os
import shutil
import subprocess
import sys
import tarfile
import tempfile
import threading
import time

import pytest

from test_femtod_lib import TEST_CAMERAS, Service, read_png16, static_frames, write_recording

FEMTOCTL = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "femtoctl.py")
_spec = importlib.util.spec_from_file_location("femtoctl", FEMTOCTL)
femtoctl_mod = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(femtoctl_mod)

# The fields of a still's JSON files that differ from run to run by when things happened, not by what was recorded.
TIMING = {"capture_s", "write_s"}


@pytest.fixture(scope="module")
def static_rec(tmp_path_factory):
    root = str(tmp_path_factory.mktemp("static-rec"))
    return root, write_recording(root, TEST_CAMERAS, static_frames(), color_bytes=60000)


@pytest.fixture
def svc(static_rec, tmp_path):
    s = Service(static_rec[0], str(tmp_path))
    yield s
    assert s.stop() == 0, s.logtext()


class Timed:
    """femtoctl run with its stdout parsed as a tar stream and its stderr as JSON lines, each stamped on arrival
    (time.monotonic, CLOCK_MONOTONIC: the clock of femtod's request_mono_ns)."""

    def __init__(self, run_dir, *args):
        self.t_start = time.monotonic()
        self.p = subprocess.Popen([sys.executable, FEMTOCTL, "--run-dir", run_dir] + list(args), stdout=subprocess.PIPE,
                                  stderr=subprocess.PIPE, bufsize=0)
        self.members = []  # (t, name, data) in stream order
        self.lines = []    # (t, json)
        self.raw = io.BytesIO()
        self.t_first_byte = None
        self.t_eof = None
        self.tar_error = None
        r, w = os.pipe()
        self._tee_w = os.fdopen(w, "wb", buffering=0)
        self._tee_r = os.fdopen(r, "rb", buffering=0)
        self.threads = [threading.Thread(target=f, daemon=True) for f in (self._copy, self._parse, self._err)]
        for t in self.threads:
            t.start()

    def _copy(self):
        while True:
            chunk = self.p.stdout.read(65536)
            if not chunk:
                break
            if self.t_first_byte is None:
                self.t_first_byte = time.monotonic()
            self.raw.write(chunk)
            self._tee_w.write(chunk)
        self.t_eof = time.monotonic()
        self._tee_w.close()

    def _parse(self):
        try:
            with tarfile.open(fileobj=self._tee_r, mode="r|", bufsize=512) as tf:
                for m in tf:
                    data = tf.extractfile(m).read() if m.isfile() else None
                    self.members.append((time.monotonic(), m, data))
        except tarfile.TarError as e:
            self.tar_error = e
        finally:
            while self._tee_r.read(65536):  # let the copier finish
                pass

    def _err(self):
        for raw in iter(self.p.stderr.readline, b""):
            line = raw.decode().strip()
            try:
                self.lines.append((time.monotonic(), json.loads(line)))
            except ValueError:
                self.lines.append((time.monotonic(), {"text": line}))

    def wait(self, timeout=60):
        rc = self.p.wait(timeout)
        for t in self.threads:
            t.join(10)
        return rc

    def line(self, event):
        for t, m in self.lines:
            if m.get("event") == event or (event == "failed" and m.get("ok") is False):
                return t, m
        return None, None


def tree(root):
    """{relative path: bytes} of every file under root, and the set of folders."""
    files, dirs = {}, set()
    for d, sub, names in os.walk(root):
        rel = os.path.relpath(d, root)
        dirs.add("" if rel == "." else rel)
        for n in names:
            with open(os.path.join(d, n), "rb") as f:
                files[os.path.normpath(os.path.join(rel, n))] = f.read()
    return files, dirs


def untimed(name, data):
    """A file's content with the timing fields blanked (summary.json, still.json); others as they are."""
    if not name.endswith(".json") or name.endswith("calibration.json"):
        return data
    doc = json.loads(data)

    def scrub(o):
        if isinstance(o, dict):
            return {k: (None if k in TIMING else scrub(v)) for k, v in o.items()}
        if isinstance(o, list):
            return [scrub(v) for v in o]
        return o

    return scrub(doc)


def test_accepted_names_the_folder_and_files_appear_whole(svc):
    """The accepted line carries the job's folder, which exists by then; every file a reader can list under a stream
    folder while the job runs is whole (no partial PNG ever), and the only other names are dot-prefixed temporaries."""
    svc.wait_streaming(frames=30)
    c = svc.connect()
    c.send("record rec seconds=2 out_fps=15")
    acc = c.readline()
    assert acc["ok"] and acc["event"] == "accepted" and os.path.isdir(acc["dir"])
    assert os.path.dirname(acc["dir"]) == svc.rec_dir
    checked, temps = set(), 0
    t0 = time.time()
    while time.time() - t0 < 4:
        for label in TEST_CAMERAS:
            d = os.path.join(acc["dir"], label, "depth")
            try:
                names = os.listdir(d)
            except FileNotFoundError:
                continue
            for n in names:
                if n.startswith("."):
                    assert n.endswith(".png.tmp"), n
                    temps += 1
                    continue
                if (label, n) in checked:
                    continue
                with open(os.path.join(d, n), "rb") as f:
                    w, h, _ = read_png16(f.read())  # raises on a partial PNG
                assert (w, h) == (128, 96)
                checked.add((label, n))
        if len(checked) >= 2 * 25:
            break
        time.sleep(0.002)
    done = c.readline()
    c.close()
    assert done["ok"] and done["dir"] == acc["dir"]
    assert len(checked) >= 2 * 25, "read %d frames while the record ran" % len(checked)
    files, _ = tree(done["dir"])
    assert not [n for n in files if os.path.basename(n).startswith(".")], "temporaries left behind"
    print("\nread %d depth frames whole while recording (%d temporaries seen in listings)" % (len(checked), temps))


def test_still_tar_streams_frames_during_capture(svc):
    """`femtoctl still --tar`: tar bytes only after the accepted line, frame files before the done line, the rest after
    it, the end of the archive soon after. The streamed members are the finished folder exactly (--keep leaves it to
    compare), with the same headers as the non-streamed tar of that folder (tar_and_delete), apart from folder times."""
    svc.wait_streaming(frames=30)
    frames = 30  # all after the request at 15 fps: about 2 s of capture
    r = Timed(svc.run_dir, "still", "stream", "--frames", str(frames), "--pre-max-s", "0", "--tar", "--keep")
    rc = r.wait()
    assert rc == 0, r.lines
    assert r.tar_error is None, r.tar_error
    t_acc, acc = r.line("accepted")
    t_done, done = r.line("done")
    assert acc and done and acc["dir"] == done["dir"]
    assert r.t_first_byte >= t_acc  # nothing on stdout before the accepted line
    top = os.path.basename(done["dir"])
    names = [m.name for _, m, _ in r.members]
    assert names[0] == top and len(names) == len(set(names))
    assert not [n for n in names if os.path.basename(n).startswith(".")]
    frame_t = [t for t, m, _ in r.members if "/depth/" in m.name or "/color/" in m.name]
    before = [t for t in frame_t if t < t_done]
    assert len(frame_t) == 2 * 2 * frames
    assert len(before) >= len(frame_t) // 2, "only %d of %d frame files arrived before done" % (len(before), len(frame_t))
    meta_t = [t for t, m, _ in r.members if m.name.endswith((".csv", "summary.json", "still.json"))]
    assert meta_t and min(meta_t) >= t_done  # final only at done
    # the streamed members are the folder, file for file and byte for byte
    files, dirs = tree(done["dir"])
    got = {m.name[len(top) + 1:]: d for _, m, d in r.members if m.isfile()}
    got_dirs = {m.name[len(top) + 1:] if m.name != top else "" for _, m, _ in r.members if m.isdir()}
    assert got == files and got_dirs == dirs
    # and the same members, headers included, as the finished folder tarred at once
    buf = io.BytesIO()
    with tarfile.open(fileobj=buf, mode="w|") as tf:
        tf.add(done["dir"], arcname=top)
    buf.seek(0)
    with tarfile.open(fileobj=buf, mode="r|") as tf:
        ref = {m.name: m for m in tf}
    ours = {m.name: m for _, m, _ in r.members}
    assert set(ref) == set(ours)
    for n, m in ref.items():
        o = ours[n]
        assert (o.type, o.mode, o.uid, o.gid, o.uname, o.gname, o.size) == (m.type, m.mode, m.uid, m.gid, m.uname, m.gname, m.size), n
        if m.isfile():
            assert o.mtime == m.mtime, n  # a frame file is never touched after its rename
    request_s = done["request_mono_ns"] / 1e9
    first_frame = min(frame_t)
    print("\nstreamed still, %d frames x 2 cameras at 15 fps: first tar byte %.3f s after the request, first frame member "
          "%.3f s; done %.3f s; %d of %d frame files before done; stream end %.3f s after done"
          % (frames, r.t_first_byte - request_s, first_frame - request_s, t_done - request_s, len(before), len(frame_t), r.t_eof - t_done))
    assert r.t_eof - t_done < 1.0
    shutil.rmtree(done["dir"])


def test_still_tar_deletes_and_matches_a_plain_still(svc):
    """Without --keep the recording is deleted once sent; a plain still (no --tar) writes the same files, by name."""
    svc.wait_streaming(frames=30)
    r = Timed(svc.run_dir, "still", "s1", "--frames", "6", "--pre-max-s", "0", "--tar")
    assert r.wait() == 0, r.lines
    _, done = r.line("done")
    assert not os.path.exists(done["dir"])
    top = os.path.basename(done["dir"])
    streamed = {m.name[len(top) + 1:]: d for _, m, d in r.members if m.isfile()}
    acc, plain = svc.request("still s2 frames=6 pre_max_s=0", wait_final=True)
    files, _ = tree(plain["dir"])
    assert set(streamed) == set(files)
    for n in files:
        if n.endswith(".json") and not n.endswith("calibration.json"):
            a, b = untimed(n, streamed[n]), untimed(n, files[n])
            assert set(a) == set(b), n  # same fields (their values differ by which frames were taken)
    shutil.rmtree(plain["dir"])


def test_still_tar_pre_request_frames_first(svc):
    """A still served from the ring: its frames are written at once, so they lead the stream well before done."""
    svc.wait_streaming(frames=30)
    r = Timed(svc.run_dir, "still", "pre", "--frames", "20", "--pre-max-s", "1.5", "--tar")
    assert r.wait() == 0, r.lines
    t_acc, acc = r.line("accepted")
    t_done, done = r.line("done")
    assert acc["pre_frames"] >= 10
    frame_t = [t for t, m, _ in r.members if "/depth/" in m.name]
    assert len(frame_t) == 2 * 20
    print("\npre-request still (%d of 20 from the ring): first depth member %.3f s after accepted, done %.3f s, end %.3f s after done"
          % (acc["pre_frames"], min(frame_t) - t_acc, t_done - t_acc, r.t_eof - t_done))


def test_still_tar_failure_breaks_the_stream(svc):
    """A still that fails after its stream began: exit 1, no end-of-archive, the stream ends with femtoctl's broken
    block (GNU tar reports it), femtod has removed the folder."""
    svc.wait_streaming(frames=30)
    r = Timed(svc.run_dir, "still", "late", "--frames", "200", "--pre-max-s", "0", "--max-wait-s", "1", "--tar")
    assert r.wait() == 1
    _, failed = r.line("failed")
    assert failed["error"] == "timeout"
    raw = r.raw.getvalue()
    assert raw.endswith(femtoctl_mod.BROKEN_BLOCK) and len(raw) % 512 == 0
    assert any("/depth/" in m.name for _, m, _ in r.members)  # it had begun
    _, acc = r.line("accepted")
    assert not os.path.exists(acc["dir"])
    tar = shutil.which("tar")
    if tar:
        p = subprocess.run([tar, "-t", "-f", "-"], input=raw, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        assert p.returncode != 0, p.stderr
        p = subprocess.run([tar, "-t", "-i", "-f", "-"], input=raw, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        assert p.returncode != 0, p.stderr


def test_still_tar_service_killed_mid_capture_deletes_the_partial_still(static_rec, tmp_path):
    """femtod dies (SIGKILL) while a streamed still is captured: femtoctl exits 1 with its broken block, and deletes
    the partial recording itself, since a dead femtod cannot (the pipeline's broken-still run, 2026-12-18). The still
    goes under /dev/shm, as the re-scan's does, which femtoctl may clean without asking femtod for recordings_dir."""
    s = Service(static_rec[0], str(tmp_path))
    shm = "/dev/shm/femtod-test-kill-%d" % os.getpid()
    try:
        s.wait_streaming(frames=5)
        r = Timed(s.run_dir, "still", "killed", "--frames", "200", "--pre-max-s", "0", "--dir", shm, "--tar")
        t0 = time.monotonic()
        while time.monotonic() - t0 < 20 and not any("/depth/" in m.name for _, m, _ in r.members):
            time.sleep(0.02)
        assert any("/depth/" in m.name for _, m, _ in r.members), "the still never began streaming"
        _, acc = r.line("accepted")
        assert acc and os.path.isdir(acc["dir"])
        s.proc.kill()
        s.proc.wait()
        assert r.wait() == 1
        raw = r.raw.getvalue()
        assert raw.endswith(femtoctl_mod.BROKEN_BLOCK) and len(raw) % 512 == 0
        assert not os.path.exists(acc["dir"]), "the partial still was left behind"
    finally:
        if s.proc.poll() is None:
            s.proc.kill()
            s.proc.wait()
        s.log.close()
        for d in (s.run_dir,):
            for n in os.listdir(d) if os.path.isdir(d) else ():
                os.unlink(os.path.join(d, n))
            if os.path.isdir(d):
                os.rmdir(d)
        if os.path.isdir(shm):
            shutil.rmtree(shm)


def test_still_tar_refused_writes_nothing(svc):
    """A refused still (busy, bad request): exit 1, the error on stderr, nothing on stdout."""
    svc.wait_streaming()
    c = svc.connect()
    c.send("record long seconds=1.5 out_fps=15")
    assert c.readline()["event"] == "accepted"
    r = Timed(svc.run_dir, "still", "other", "--frames", "2", "--tar")
    assert r.wait() == 1
    assert r.raw.getvalue() == b""
    _, err = r.line("failed")
    assert err["error"] == "busy"
    assert c.readline()["ok"]
    c.close()


def test_still_tar_no_service(tmp_path):
    r = Timed(str(tmp_path), "still", "x", "--frames", "2", "--tar")
    assert r.wait() == 2 and r.raw.getvalue() == b""


# --color-frames (docs/femtod-protocol.md section 8): a re-scan streams only the colour frames its build reads.

PLATE_FRAMES = 40   # teleop_recon/build.py's; robot/recon/tests/test_rescan_color.py pins the two equal


def test_plate_frames_is_the_builds_rule():
    """The frame numbers femtoctl sends are build.py plate_of's np.unique(np.linspace(0, n - 1, min(n, k)).round())
    for one recording, for every still length up to 400 frames."""
    np = pytest.importorskip("numpy")
    for n in range(0, 401):
        m = min(n, PLATE_FRAMES)
        want = np.unique(np.linspace(0, n - 1, m).round().astype(int)).tolist() if m else []
        assert femtoctl_mod.plate_frames(n, PLATE_FRAMES) == want, n
    assert femtoctl_mod.plate_frames(70, 40)[:6] == [0, 2, 4, 5, 7, 9]
    assert femtoctl_mod.plate_frames(10, 4) == [0, 3, 6, 9]
    assert femtoctl_mod.plate_frames(30, 40) == list(range(30))   # a still shorter than the plate: every frame


def test_filter_index_drops_only_the_unsent_colour_rows():
    hdr = b"seq,sdk_index,device_ts_us,system_ts_us,global_ts_us,host_mono_ns,host_realtime_ns,bytes,file,note\n"
    rows = [b"%d,%d,1,2,3,4,5,6,color/%06d.jpg,\n" % (i, i, i) for i in range(5)]
    odd = b"9,9,1,2,3,4,5,6,,dropped\n"   # a row with no file is kept, as are rows of other streams
    data = hdr + b"".join(rows[:3]) + odd + b"".join(rows[3:])
    assert femtoctl_mod.filter_index(data, {0, 3}) == hdr + rows[0] + odd + rows[3]
    assert femtoctl_mod.filter_index(data, set(range(5))) == data
    assert femtoctl_mod.filter_index(b"", {0}) == b""
    crlf = data.replace(b"\n", b"\r\n")
    assert femtoctl_mod.filter_index(crlf, {1}) == (hdr + rows[1]).replace(b"\n", b"\r\n") + odd.replace(b"\n", b"\r\n")


def test_still_tar_color_frames_streams_only_the_plate_frames(svc):
    """--color-frames K: every depth frame, the colour frames plate_frames(N, K) and their index rows; every other
    file byte for byte as femtod wrote it, and femtod's own recording whole (--keep)."""
    svc.wait_streaming(frames=30)
    r = Timed(svc.run_dir, "still", "s1", "--frames", "10", "--pre-max-s", "0", "--tar", "--keep", "--color-frames", "4")
    assert r.wait() == 0, r.lines
    assert r.tar_error is None
    _, done = r.line("done")
    top = os.path.basename(done["dir"])
    streamed = {m.name[len(top) + 1:]: d for _, m, d in r.members if m.isfile()}
    files, _ = tree(done["dir"])
    keep = femtoctl_mod.plate_frames(10, 4)
    for cam in TEST_CAMERAS:
        written = sorted(n for n in files if n.startswith(cam + "/color/"))
        assert len(written) == 10, written   # femtod wrote every colour frame
        sent = sorted(n for n in streamed if n.startswith(cam + "/color/"))
        assert sent == ["%s/color/%06d.jpg" % (cam, i) for i in keep]
        assert sorted(n for n in streamed if n.startswith(cam + "/depth/")) == sorted(n for n in files if n.startswith(cam + "/depth/"))
        idx = files[cam + "/index_color.csv"].splitlines(keepends=True)
        col = idx[0].decode().rstrip("\r\n").split(",").index("file")
        kept = [ln for ln in idx[1:] if int(ln.decode().split(",")[col][len("color/"):].split(".")[0]) in keep]
        assert len(kept) == len(keep)
        assert streamed[cam + "/index_color.csv"] == idx[0] + b"".join(kept)
    for n, data in files.items():
        if "/color/" in n or n.endswith("index_color.csv"):
            continue
        assert streamed.get(n) == data, n
    shutil.rmtree(done["dir"])


def test_still_tar_without_color_frames_sends_every_colour_frame(svc):
    """--color-frames 0 (the default) changes nothing: every colour frame and the whole index."""
    svc.wait_streaming(frames=30)
    r = Timed(svc.run_dir, "still", "s1", "--frames", "6", "--pre-max-s", "0", "--tar", "--keep", "--color-frames", "0")
    assert r.wait() == 0, r.lines
    _, done = r.line("done")
    top = os.path.basename(done["dir"])
    streamed = {m.name[len(top) + 1:]: d for _, m, d in r.members if m.isfile()}
    files, _ = tree(done["dir"])
    assert set(streamed) == set(files)
    for n in ("left/index_color.csv", "right/index_color.csv"):
        assert streamed[n] == files[n]
    shutil.rmtree(done["dir"])


# ---- review round 3 (2026-12-18): deleting after a delivered still, and a femtod stuck after accepting -------------
def test_still_tar_delete_failure_after_a_whole_stream_is_a_warning(svc):
    """The still's parent turns unwritable for femtoctl (as /dev/shm/femtod was when root's femtod made it): the stream
    is whole, the delete fails, femtoctl warns on stderr and exits 0 (the still was delivered)."""
    svc.wait_streaming(frames=30)
    parent = "/dev/shm/femtod-test-ro-%d" % os.getpid()
    os.makedirs(parent)
    try:
        r = Timed(svc.run_dir, "still", "ro", "--frames", "20", "--pre-max-s", "0", "--dir", parent, "--tar")
        t0 = time.monotonic()
        while time.monotonic() - t0 < 10 and r.line("accepted")[1] is None:
            time.sleep(0.01)
        _, acc = r.line("accepted")
        assert acc, r.lines
        os.chmod(parent, 0o555)  # the job's folder is made; femtod writes inside it, femtoctl cannot remove it
        rc = r.wait()
        assert rc == 0, r.lines
        assert r.tar_error is None
        _, done = r.line("done")
        assert len([m for _, m, _ in r.members if "/depth/" in m.name]) == 2 * 20
        warn = [m["text"] for _, m in r.lines if "text" in m]
        assert any("WARNING: could not delete" in w for w in warn), r.lines
        assert os.path.isdir(done["dir"])  # left in place
    finally:
        os.chmod(parent, 0o755)
        shutil.rmtree(parent)


def test_delete_never_raises(tmp_path):
    """_delete (after a delivered still, and in _discard_partial) warns instead of raising."""
    parent = tmp_path / "p"
    (parent / "rec" / "left").mkdir(parents=True)
    (parent / "rec" / "left" / "f").write_bytes(b"x")
    os.chmod(str(parent), 0o555)
    try:
        assert femtoctl_mod._delete(str(parent / "rec"), [str(tmp_path)]) is False
    finally:
        os.chmod(str(parent), 0o755)
    assert femtoctl_mod._delete(str(parent / "rec"), [str(tmp_path)]) is True
    assert not (parent / "rec").exists()
    assert femtoctl_mod._delete(str(parent), ["/nonexistent-root"]) is False  # outside the roots: left alone


def test_final_timeout():
    m = femtoctl_mod.FINAL_MARGIN_S
    assert femtoctl_mod.final_timeout({"job": "still", "frames": 30, "wait_s": 2, "max_wait_s": 11}) == 11 + m
    assert femtoctl_mod.final_timeout({"job": "still", "frames": 30, "wait_s": 2}) == 4 + m  # an older femtod
    assert femtoctl_mod.final_timeout({"job": "record", "seconds": 30, "out_fps": 5}) == 30 + m
    assert femtoctl_mod.final_timeout({"job": "record", "seconds": 0, "out_fps": 5}) is None  # until stopped


class StuckFemtod:
    """A fake femtod that answers status, accepts a still or record (making the still's folder under /dev/shm with a
    frame in it, so a streamed still begins) and then never sends the final line; `stop` it never answers at all,
    or answers after stop_after_s."""

    def __init__(self, stop_after_s=None):
        import socket

        self.run_dir = tempfile.mkdtemp(prefix="fd-stuck-")
        self.shm = "/dev/shm/femtod-test-stuck-%d" % os.getpid()
        self.stop_after_s = stop_after_s
        self.dirs = []
        self.conns = []
        self.srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.srv.bind(os.path.join(self.run_dir, "control.sock"))
        self.srv.listen(8)
        self.srv.settimeout(0.2)
        self.stopping = False
        self.t = threading.Thread(target=self._serve, daemon=True)
        self.t.start()

    def _serve(self):
        import socket

        while not self.stopping:
            try:
                c, _ = self.srv.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            self.conns.append(c)
            threading.Thread(target=self._one, args=(c,), daemon=True).start()

    def _one(self, c):
        try:
            self._answer(c)
        except OSError:  # the client gave up first (the stop test's second request) and the socket is closed
            pass

    def _answer(self, c):
        buf = b""
        while b"\n" not in buf:
            chunk = c.recv(4096)
            if not chunk:
                return
            buf += chunk
        words = buf.split(b"\n", 1)[0].decode().split()
        if words[0] == "status":
            c.sendall((json.dumps({"ok": True, "event": "status", "config": {"recordings_dir": "/nonexistent-rec"}}) + "\n").encode())
        elif words[0] == "still":
            d = os.path.join(self.shm, "stuck-%d" % len(self.dirs))
            os.makedirs(os.path.join(d, "left", "depth"))
            with open(os.path.join(d, "left", "depth", "000000.png"), "wb") as f:
                f.write(b"\x89PNG fake")
            self.dirs.append(d)
            c.sendall((json.dumps({"ok": True, "event": "accepted", "job": "still", "label": words[1], "dir": d, "frames": 2,
                                   "stride": 1, "pre_frames": 0, "wait_s": 0.1, "max_wait_s": 0.5}) + "\n").encode())
        elif words[0] == "record":
            c.sendall((json.dumps({"ok": True, "event": "accepted", "job": "record", "label": words[1], "dir": "/nonexistent-rec/x",
                                   "seconds": 0.5, "out_fps": 5}) + "\n").encode())
        elif words[0] == "stop" and self.stop_after_s is not None:
            time.sleep(self.stop_after_s)
            c.sendall((json.dumps({"ok": True, "event": "done", "job": "record", "dir": "/nonexistent-rec/x", "stopped": True}) + "\n").encode())
        # otherwise: silent, the connection held open

    def close(self):
        self.stopping = True
        self.srv.close()
        self.t.join(5)
        for c in self.conns:
            c.close()
        os.unlink(os.path.join(self.run_dir, "control.sock"))
        os.rmdir(self.run_dir)
        if os.path.isdir(self.shm):
            shutil.rmtree(self.shm)


@pytest.fixture
def stuck():
    f = StuckFemtod()
    yield f
    f.close()


def _env_margin(margin_s):
    env = dict(os.environ)
    env["FEMTOCTL_FINAL_MARGIN_S"] = str(margin_s)
    return env


def test_still_tar_stuck_after_accepted_fails_in_bounded_time(stuck):
    """P2: a femtod alive but stuck after accepting a streamed still: femtoctl gives up at max_wait_s plus its margin,
    breaks the stream, deletes the partial still and exits 1 (rescan_still.py relays it)."""
    t0 = time.monotonic()
    p = subprocess.run([sys.executable, FEMTOCTL, "--run-dir", stuck.run_dir, "still", "s", "--frames", "2", "--dir", stuck.shm, "--tar"],
                       stdout=subprocess.PIPE, stderr=subprocess.PIPE, env=_env_margin(1), timeout=30)
    took = time.monotonic() - t0
    assert p.returncode == 1, p.stderr
    assert 1.4 <= took < 8, took  # 0.5 s max_wait_s + 1 s margin (+ start-up)
    assert p.stdout.endswith(femtoctl_mod.BROKEN_BLOCK) and len(p.stdout) % 512 == 0
    assert b"000000.png" in p.stdout  # it had begun
    assert b"no reply" in p.stderr
    assert stuck.dirs and not os.path.exists(stuck.dirs[0]), "the partial still was left behind"


def test_still_and_record_stuck_after_accepted_are_no_answer(stuck):
    for args in (["still", "s", "--frames", "2", "--dir", stuck.shm], ["record", "r", "--seconds", "0.5", "--out-fps", "5"]):
        t0 = time.monotonic()
        p = subprocess.run([sys.executable, FEMTOCTL, "--run-dir", stuck.run_dir] + args, stdout=subprocess.PIPE,
                           stderr=subprocess.PIPE, env=_env_margin(1), timeout=30)
        assert p.returncode == 2, (args, p.stderr)
        assert time.monotonic() - t0 < 8
        assert b"no reply" in p.stderr


def test_stop_waits_past_the_connect_timeout(monkeypatch):
    """`stop`'s reply is the record's done line, after its writers drain: bounded by STOP_TIMEOUT_S, not the 10 s
    meant for an immediate answer (scaled down here: connect 0.2 s, stop 3 s, the reply after 0.8 s)."""
    f = StuckFemtod(stop_after_s=0.8)
    try:
        monkeypatch.setattr(femtoctl_mod, "CONNECT_TIMEOUT_S", 0.2)
        monkeypatch.setattr(femtoctl_mod, "STOP_TIMEOUT_S", 3.0)
        r = femtoctl_mod.request(f.run_dir, "stop", True)
        assert r[-1]["event"] == "done" and r[-1]["stopped"] is True
        monkeypatch.setattr(femtoctl_mod, "STOP_TIMEOUT_S", 0.3)
        with pytest.raises(femtoctl_mod.NoAnswer):
            femtoctl_mod.request(f.run_dir, "stop", True)
    finally:
        f.close()
