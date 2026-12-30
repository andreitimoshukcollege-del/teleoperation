"""femtod's contract (docs/femtod-protocol.md), checked against the -DFEMTOD_NO_SDK build in replay mode."""

import io
import json
import os
import subprocess
import signal
import sys
import tarfile
import tempfile
import time

import pytest

from test_femtod_lib import (
    TEST_CAMERAS,
    Conn,
    Service,
    binary,
    moving_frames,
    read_png16,
    read_tap_message,
    static_frames,
    tap_connect,
    write_recording,
)

FEMTOCTL = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "femtoctl.py")


@pytest.fixture(scope="module")
def static_rec(tmp_path_factory):
    root = str(tmp_path_factory.mktemp("static-rec"))
    return root, write_recording(root, TEST_CAMERAS, static_frames())


@pytest.fixture(scope="module")
def moving_rec(tmp_path_factory):
    root = str(tmp_path_factory.mktemp("moving-rec"))
    return root, write_recording(root, TEST_CAMERAS, moving_frames())


@pytest.fixture
def svc(static_rec, tmp_path):
    s = Service(static_rec[0], str(tmp_path))
    yield s
    assert s.stop() == 0, s.logtext()
    assert s.leftover == [], "sockets left in the run directory: %s" % s.leftover


def csv_rows(path):
    with open(path) as f:
        lines = f.read().splitlines()
    head = lines[0].split(",")
    return [dict(zip(head, l.split(","))) for l in lines[1:]]


# ---- the tap header -----------------------------------------------------------------------------------------------
@pytest.mark.parametrize(
    "args,hexs",
    [
        (["3", "1280", "720", "7", "123456789012", "4"],
         "46 54 50 31 20 00 03 00 00 05 d0 02 07 00 00 00 14 1a 99 be 1c 00 00 00 04 00 00 00 4d 4a 50 47"),
        (["0", "1280", "720", "4294967295", "0", "262144"],
         "46 54 50 31 20 00 00 00 00 05 d0 02 ff ff ff ff 00 00 00 00 00 00 00 00 00 00 04 00 4d 4a 50 47"),
    ],
)
def test_tap_header_pinned_vectors(args, hexs):
    out = subprocess.run([binary(), "--tap-header"] + args, stdout=subprocess.PIPE, check=True).stdout.decode().strip()
    assert out == hexs


# ---- status -------------------------------------------------------------------------------------------------------
def test_status(svc):
    st = svc.wait_streaming(frames=10)
    assert st["ok"] is True and st["event"] == "status" and st["version"] == "femtod 1"
    assert st["pid"] == svc.proc.pid
    cfg = st["config"]
    assert cfg["depth_mode"] == "wfov_binned" and cfg["depth_fps"] == 15 and cfg["color_fps"] == 30 and cfg["color"] == "1280x720"
    assert cfg["ring_s"] == 2 and cfg["png_level"] == 1
    cams = {c["label"]: c for c in st["cameras"]}
    assert set(cams) == {"left", "right"}
    time.sleep(2.2)
    cams = {c["label"]: c for c in svc.status()["cameras"]}
    for label, c in cams.items():
        assert c["serial"] == TEST_CAMERAS[label]
        assert c["state"] == "streaming"
        assert abs(c["depth"]["fps_measured"] - 15) < 1.5, c
        assert abs(c["color"]["fps_measured"] - 30) < 3, c
        assert c["depth"]["index_gaps"] == 0 and c["depth"]["missed_frames"] == 0
        assert c["ring_frames"] == 30 and c["ring_capacity"] == 30  # ring_s 2 at 15 fps
        assert 1.7 < c["ring_span_s"] < 2.1
        # 30 PNG-decoded 128x96 depth frames (24.6 KB each) and their 2000-byte JPEGs
        assert abs(c["ring_mb"] - 30 * (128 * 96 * 2 + 2000) / 1e6) < 0.05, c
        assert c["pools_mb"] >= c["ring_mb"]
        assert c["last_depth_age_ms"] < 500 and c["last_color_age_ms"] < 300
        assert len(c["motion"]["mean_mm"]) == 3 and all(m is not None and m < 5 for m in c["motion"]["mean_mm"])
        assert c["tap_clients"] == 0
    assert st["job"] is None and st["last_job"] is None
    assert isinstance(st["disk_free_gb"], float)


def test_ring_auto_holds_a_full_still(static_rec, tmp_path):
    """ring_s = auto (the default) holds 75 depth frames at depth_fps: 2.5 s at 30 fps."""
    s = Service(static_rec[0], str(tmp_path), ring_s="auto", depth_fps=30)
    try:
        st = s.wait_streaming(frames=75, timeout=20)
        assert st["config"]["ring_s"] == 2.5 and st["config"]["ring_s_auto"] is True and st["config"]["ring_capacity"] == 75
        for c in st["cameras"]:
            assert c["ring_frames"] == 75 and c["ring_capacity"] == 75
        assert "a 70-frame still needs" not in s.logtext()
    finally:
        s.stop()


def test_short_ring_is_noted(static_rec, tmp_path):
    s = Service(static_rec[0], str(tmp_path), ring_s=1)
    try:
        s.wait_streaming()
        assert "holds 15 depth frames at 15 fps, under the 75 a 70-frame still needs" in s.logtext()
    finally:
        s.stop()


def test_missing_camera_and_no_camera(static_rec, tmp_path):
    labels = "TESTSER0001=left,TESTSER0002=right,NOSUCHSER=extra"
    s = Service(static_rec[0], str(tmp_path), labels=labels)
    try:
        s.wait_streaming(frames=1)
        cams = {c["label"]: c for c in s.status()["cameras"]}
        assert cams["extra"]["state"] == "missing" and "replay" in cams["extra"]["reason"]
        r = s.request("still x frames=2")[-1]
        assert r["ok"] is False and r["error"] == "no_camera" and "extra" in r["message"]
    finally:
        assert s.stop() == 0


# ---- the colour tap -----------------------------------------------------------------------------------------------
def test_tap_stream(svc, static_rec):
    svc.wait_streaming()
    known = set(static_rec[1]["left"]["color"])
    s = tap_connect(svc.run_dir, "left")
    msgs = [read_tap_message(s) for _ in range(30)]
    now = time.monotonic_ns()
    s.close()
    seqs = [h["seq"] for h, _ in msgs]
    assert seqs == sorted(seqs) and len(set(seqs)) == len(seqs)
    for h, payload in msgs:
        assert payload in known  # the recorded bytes, passed through
        assert (h["w"], h["h"]) == (1280, 720) and h["len"] == len(payload)
        assert h["flags"] & 1 and h["flags"] & ~3 == 0
        assert 0 < now - h["capture_ns"] < 5e9
    caps = [h["capture_ns"] for h, _ in msgs]
    assert caps == sorted(caps)
    assert msgs[-1][0]["flags"] == 3  # mapped from the (replayed) device clock once the envelope is warm
    st = svc.cam("left")
    assert st["tap_sent"] >= 30


def test_tap_back_pressure(static_rec, tmp_path):
    """A slow reader gets whole frames with gaps in seq, drops are counted, and a reader stalled 5 s is cut off."""
    root = str(tmp_path / "big")
    rec = write_recording(root, TEST_CAMERAS, static_frames(), colors=4, color_bytes=150000)
    s = Service(root, str(tmp_path))
    try:
        s.wait_streaming()
        tap = tap_connect(s.run_dir, "right")
        time.sleep(1.5)  # not reading: the socket buffer fills within a frame or two
        st = s.cam("right")
        assert st["tap_clients"] == 1 and st["tap_dropped"] > 10, st
        known = set(rec["right"]["color"])
        msgs = [read_tap_message(tap) for _ in range(12)]
        for h, payload in msgs:
            assert payload in known
        seqs = [h["seq"] for h, _ in msgs]
        assert any(b - a > 1 for a, b in zip(seqs, seqs[1:])), seqs
        # A reader that accepts nothing for 5 s is disconnected.
        time.sleep(6.5)
        assert s.cam("right")["tap_clients"] == 0
        tap.settimeout(5)
        with pytest.raises(ConnectionError):
            for _ in range(100):
                read_tap_message(tap)
        tap.close()
        # The other camera and the service carry on.
        assert s.cam("left")["state"] == "streaming"
    finally:
        assert s.stop() == 0


# ---- still --------------------------------------------------------------------------------------------------------
def test_still_from_pre_request_frames_when_static(svc, static_rec):
    svc.wait_streaming(frames=30)
    out = svc.request("still pre frames=5 pre_max_s=1", wait_final=True)
    acc, done = out
    assert acc["ok"] and acc["event"] == "accepted" and acc["job"] == "still" and acc["frames"] == 5
    assert acc["pre_frames"] == 5 and acc["wait_s"] == 0
    assert done["ok"] and done["event"] == "done" and done["capture_s"] == 0
    for label in TEST_CAMERAS:
        c = done["cameras"][label]
        assert c["frames"] == 5 and c["pre_frames"] == 5
        assert c["last_mono_ns"] <= done["request_mono_ns"]
        assert c["motion_max"]["mean_mm"] < 5
    check_layout(done["dir"], static_rec[1], frames=5, step=1, job="still")
    with open(os.path.join(done["dir"], "still.json")) as f:
        sj = json.load(f)
    assert sj["pre_max_s"] == 1 and sj["frames"] == 5 and sj["request"] == "still pre frames=5 pre_max_s=1"
    for label in TEST_CAMERAS:
        c = sj["cameras"][label]
        assert c["pre_frames"] == 5 and c["post_frames"] == 0 and len(c["frames"]) == 5
        assert all(fr["pre"] and fr["mean_mm"] is not None and fr["changed_frac"] is not None for fr in c["frames"])
    st = svc.status()
    assert st["last_job"]["kind"] == "still" and st["last_job"]["ok"] is True and st["last_job"]["dir"] == done["dir"]


def test_still_waits_when_moving(moving_rec, tmp_path):
    s = Service(moving_rec[0], str(tmp_path))
    try:
        s.wait_streaming(frames=30)
        cam = s.cam("left")
        assert all(m is not None and m > 5 for m in cam["motion"]["mean_mm"]), cam["motion"]
        acc, done = s.request("still mv frames=5 pre_max_s=2", wait_final=True)
        assert acc["pre_frames"] == 0 and abs(acc["wait_s"] - 5 / 15) < 1e-6
        assert done["ok"] and done["capture_s"] > 0.2
        for label in TEST_CAMERAS:
            c = done["cameras"][label]
            assert c["frames"] == 5 and c["pre_frames"] == 0 and c["first_mono_ns"] >= done["request_mono_ns"]
            assert c["motion_max"]["mean_mm"] > 5  # reported, not rejected: the caller decides
        check_layout(done["dir"], moving_rec[1], frames=5, step=1, job="still")
    finally:
        assert s.stop() == 0


def test_still_without_thresholds_uses_no_pre_frames(static_rec, tmp_path):
    s = Service(static_rec[0], str(tmp_path), motion_mean_mm="", motion_changed_frac="")
    try:
        s.wait_streaming(frames=30)
        acc, done = s.request("still nt frames=3 pre_max_s=2", wait_final=True)
        assert acc["pre_frames"] == 0 and done["ok"]
    finally:
        assert s.stop() == 0


def test_still_stride(svc, static_rec):
    svc.wait_streaming(frames=30)
    acc, done = svc.request("still st frames=3 stride=4", wait_final=True)
    assert acc["pre_frames"] == 0 and abs(acc["wait_s"] - 3 * 4 / 15) < 1e-6
    assert done["ok"]
    check_layout(done["dir"], static_rec[1], frames=3, step=4, job="still")
    # Pre-request frames keep the stride too.
    acc, done = svc.request("still st2 frames=3 stride=2 pre_max_s=1.5", wait_final=True)
    assert acc["pre_frames"] == 3 and acc["wait_s"] == 0
    check_layout(done["dir"], static_rec[1], frames=3, step=2, job="still")


def test_still_partly_pre_request(svc, static_rec):
    """With fewer qualifying frames than asked, the newest are kept and the rest arrive after the request."""
    svc.wait_streaming(frames=30)
    acc, done = svc.request("still part frames=10 pre_max_s=0.35", wait_final=True)
    assert 3 <= acc["pre_frames"] <= 6, acc
    assert abs(acc["wait_s"] - (10 - acc["pre_frames"]) / 15) < 1e-6
    rows = check_layout(done["dir"], static_rec[1], frames=10, step=1, job="still")
    assert done["cameras"]["left"]["pre_frames"] == acc["pre_frames"]
    del rows


def test_still_pre_frames_are_one_decision_for_both_cameras(tmp_path):
    """A moment moves when EITHER camera moves (protocol section 5): left is still throughout; right jumps 100 mm in one
    frame of its 12-frame loop, so with a 6-frame lag it moves every 6th frame. The pre-request frames of both cameras
    must lie inside right's still window: at most 5, the same number per camera, and left's no older than right's."""
    root = str(tmp_path / "rec")
    write_recording(root, {"left": TEST_CAMERAS["left"]}, static_frames(n=12))
    right = static_frames(n=12)
    right[0] = [v + 100 if v else 0 for v in right[0]]
    write_recording(root, {"right": TEST_CAMERAS["right"]}, right)
    s = Service(root, str(tmp_path / "w"))
    try:
        s.wait_streaming(frames=30)
        acc, done = s.request("still joint frames=10 pre_max_s=2", wait_final=True)
        assert done["ok"], done
        assert 1 <= acc["pre_frames"] <= 5, acc
        with open(os.path.join(done["dir"], "still.json")) as f:
            sj = json.load(f)
        pre = {l: [fr for fr in sj["cameras"][l]["frames"] if fr["pre"]] for l in TEST_CAMERAS}
        assert len(pre["left"]) == len(pre["right"]) == acc["pre_frames"]
        half_period_ns = 0.5e9 / 15
        assert pre["left"][0]["host_mono_ns"] >= pre["right"][0]["host_mono_ns"] - half_period_ns, pre
        assert all(fr["mean_mm"] < 5 for fr in pre["right"]), pre["right"]
    finally:
        assert s.stop() == 0


def test_still_with_ir(svc, static_rec):
    svc.wait_streaming(frames=5)
    acc, done = svc.request("still ir frames=2 ir_every=1", wait_final=True)
    assert done["ok"], done
    for label in TEST_CAMERAS:
        d = os.path.join(done["dir"], label)
        rows = csv_rows(os.path.join(d, "index_ir.csv"))
        assert len(rows) == 2 and all(r["file"] for r in rows)
        for r in rows:
            assert os.path.getsize(os.path.join(d, r["file"])) > 0


# ---- record -------------------------------------------------------------------------------------------------------
def test_record_decimation(svc, static_rec):
    svc.wait_streaming()
    acc, done = svc.request("record rec seconds=1 out_fps=5", wait_final=True)
    assert acc["ok"] and acc["job"] == "record" and acc["out_fps"] == 5
    assert done["ok"] and done["job"] == "record" and done["stopped"] is False
    n = done["cameras"]["left"]["frames"]
    assert 4 <= n <= 6, done
    check_layout(done["dir"], static_rec[1], frames=n, step=3, job="record", out_fps=5)


def test_stop(svc, static_rec):
    svc.wait_streaming()
    a = svc.connect()
    a.send("record forever seconds=0 out_fps=15")
    acc = a.readline()
    assert acc["ok"] and acc["event"] == "accepted"
    time.sleep(0.8)
    b = svc.connect()
    b.send("stop")
    done_b = b.readline()
    done_a = a.readline()
    a.close()
    b.close()
    assert done_a == done_b
    assert done_a["ok"] and done_a["event"] == "done" and done_a["stopped"] is True
    n = done_a["cameras"]["left"]["frames"]
    assert 8 <= n <= 20
    check_layout(done_a["dir"], static_rec[1], frames=None, step=1, job="record", out_fps=15)
    # stop with no job is a bad request
    r = svc.request("stop")[-1]
    assert r["ok"] is False and r["error"] == "bad_request"


def test_busy(svc):
    svc.wait_streaming()
    a = svc.connect()
    a.send("record long seconds=1.5 out_fps=15")
    assert a.readline()["event"] == "accepted"
    r = svc.request("still other frames=2")[-1]
    assert r["ok"] is False and r["error"] == "busy" and "record" in r["message"]
    st = svc.status()
    assert st["job"]["kind"] == "record" and st["job"]["label"] == "long"
    done = a.readline()
    a.close()
    assert done["ok"]
    r = svc.request("still other frames=2", wait_final=True)[-1]
    assert r["ok"] and r["event"] == "done"


def test_client_gone_does_not_cancel(svc):
    svc.wait_streaming()
    a = svc.connect()
    a.send("still gone frames=4")
    assert a.readline()["event"] == "accepted"
    a.close()
    t0 = time.time()
    while time.time() - t0 < 10:
        st = svc.status()
        if st["job"] is None and st["last_job"] and st["last_job"]["label"] == "gone":
            break
        time.sleep(0.1)
    assert st["last_job"]["ok"] is True and os.path.isdir(st["last_job"]["dir"])


@pytest.mark.parametrize(
    "line",
    [
        "hello",
        "status extra",
        "still",
        "still lbl",
        "still lbl frames=0",
        "still lbl frames=2 stride=0",
        "still lbl frames=2 bogus=1",
        "still lbl frames=2 frames=3",
        "still ../x frames=2",
        "still lbl frames=2 dir=/etc",
        "still lbl frames=2 dir=relative",
        "record lbl seconds=1",
        "record lbl seconds=1 out_fps=4",
        "record lbl out_fps=5",
        "stop now",
    ],
)
def test_bad_request(svc, line):
    svc.wait_streaming()
    r = svc.request(line)[-1]
    assert r["ok"] is False and r["error"] == "bad_request", (line, r)
    assert r["message"]


def test_overlong_request(svc):
    svc.wait_streaming()
    c = svc.connect()
    c.sendraw(b"status " + b"x" * 1100 + b"\n")
    r = c.readline()
    assert r["ok"] is False and r["error"] == "bad_request"
    with pytest.raises(ConnectionError):
        c.readline(5)
    c.close()
    assert svc.status()["ok"]  # the service carries on


def test_disk_full(static_rec, tmp_path):
    s = Service(static_rec[0], str(tmp_path), min_free_gb=1000000)
    try:
        s.wait_streaming()
        r = s.request("still df frames=2")[-1]
        assert r["ok"] is False and r["error"] == "disk_full" and "min_free_gb" in r["message"]
        r = s.request("record df seconds=1 out_fps=5")[-1]
        assert r["error"] == "disk_full"
        assert os.listdir(s.rec_dir) == []
    finally:
        assert s.stop() == 0


def test_example_config_parses(tmp_path, static_rec):
    """femtod.conf.example is what deploy-femtod installs: it must load (user and recordings_dir swapped for this box)."""
    import getpass

    example = os.path.join(os.path.dirname(FEMTOCTL), "femtod.conf.example")
    with open(example) as f:
        text = f.read()
    assert "\nuser = jetson\n" in text and "\nrecordings_dir = /home/jetson/recordings/depth\n" in text
    text = text.replace("\nuser = jetson\n", "\nuser = %s\n" % getpass.getuser())
    text = text.replace("\nrecordings_dir = /home/jetson/recordings/depth\n", "\nrecordings_dir = %s\n" % tmp_path)
    conf = tmp_path / "femtod.conf"
    conf.write_text(text)
    run = tempfile.mkdtemp(prefix="fd-ex-")
    p = subprocess.Popen([binary(), "--serve", "--replay", static_rec[0], "--run-dir", run, "--config", str(conf)],
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    try:
        sock = os.path.join(run, "control.sock")
        t0 = time.time()
        while not os.path.exists(sock) and time.time() - t0 < 10 and p.poll() is None:
            time.sleep(0.05)
        assert p.poll() is None, p.stdout.read().decode()
        c = Conn(sock)
        c.send("status")
        cfg = c.readline()["config"]
        c.close()
        assert cfg["depth_fps"] == 5 and cfg["ring_s"] == 15 and cfg["ring_s_auto"] is True and cfg["ring_capacity"] == 75
        assert cfg["motion_mean_mm"] == 3 and cfg["motion_changed_frac"] == 0.005 and cfg["png_level"] == 1
    finally:
        p.terminate()
        p.wait(15)
        for name in os.listdir(run):
            os.unlink(os.path.join(run, name))
        os.rmdir(run)


def test_bad_config_exits_2(tmp_path, static_rec):
    conf = tmp_path / "bad.conf"
    conf.write_text("depth_fps = 5\nno_such_key = 1\n")
    r = subprocess.run([binary(), "--serve", "--replay", static_rec[0], "--run-dir", str(tmp_path / "run"), "--config", str(conf)],
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=10)
    assert r.returncode == 2 and b"unknown key" in r.stdout


def test_bad_run_dir_exits_3(tmp_path, static_rec):
    blocker = tmp_path / "file"
    blocker.write_text("x")
    r = subprocess.run([binary(), "--serve", "--replay", static_rec[0], "--run-dir", str(blocker)], stdout=subprocess.PIPE,
                       stderr=subprocess.STDOUT, timeout=10)
    assert r.returncode == 3


def test_no_sdk_build_refuses_live(tmp_path):
    r = subprocess.run([binary(), "--serve", "--run-dir", str(tmp_path)], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=10)
    assert r.returncode == 2 and b"--replay" in r.stdout


# ---- femtoctl -----------------------------------------------------------------------------------------------------
def femtoctl(run_dir, *args):
    return subprocess.run([sys.executable, FEMTOCTL, "--run-dir", run_dir] + list(args), stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=60)


def test_femtoctl(svc, static_rec):
    svc.wait_streaming(frames=30)
    r = femtoctl(svc.run_dir, "status")
    assert r.returncode == 0 and json.loads(r.stdout)["event"] == "status"
    r = femtoctl(svc.run_dir, "still", "ctl", "--frames", "3", "--pre-max-s", "1", "--tar")
    assert r.returncode == 0, r.stderr
    final = json.loads(r.stderr.decode().strip().splitlines()[-1])
    assert final["event"] == "done"
    with tarfile.open(fileobj=io.BytesIO(r.stdout), mode="r|") as tf:
        names = [m.name for m in tf]
    top = os.path.basename(final["dir"])
    assert top + "/summary.json" in names and top + "/left/depth/000002.png" in names and top + "/right/color/000000.jpg" in names
    assert not os.path.exists(final["dir"])  # deleted once sent
    r = femtoctl(svc.run_dir, "record", "ctlr", "--seconds", "0.5", "--out-fps", "7")
    assert r.returncode == 1 and json.loads(r.stdout)["error"] == "bad_request"


def test_femtoctl_no_service(tmp_path):
    r = femtoctl(str(tmp_path), "status")
    assert r.returncode == 2


def test_femtoctl_soak(svc, static_rec, tmp_path):
    """`just femtod-soak`'s client: stills and records on a schedule, a CSV row per status sample, a summary that passes
    on a healthy service, and nothing left behind."""
    svc.wait_streaming(frames=30)
    csv = str(tmp_path / "soak.csv")
    r = femtoctl(svc.run_dir, "soak", "--minutes", "0.1", "--still-every-s", "2", "--still-frames", "3", "--record-every-s", "2.5",
                 "--record-seconds", "0.5", "--record-fps", "5", "--sample-every-s", "1", "--csv", csv)
    summary = json.loads(r.stdout.decode().strip().splitlines()[-1])
    assert r.returncode == 0, (summary, r.stderr)
    assert summary["ok"] and summary["problems"] == []
    assert summary["jobs_failed"] == 0 and summary["still_s"]["n"] >= 2 and summary["record_s"]["n"] >= 1
    assert summary["frame_path_allocs"] == 0 and summary["pool_drops"] == 0
    assert set(summary["cameras"]) == {"left", "right"} and summary["rss_mb"]["growth"] < 16
    rows = csv_rows(csv)
    assert len(rows) >= 5 and int(rows[-1]["jobs_done"]) >= 3
    assert all(r["left_state"] == "streaming" and r["pid"] == str(svc.proc.pid) for r in rows)
    assert os.listdir(svc.rec_dir) == []  # each job's recording deleted once done
    assert not os.path.exists("/dev/shm/femtod-soak")


def test_femtoctl_soak_no_service(tmp_path):
    r = femtoctl(str(tmp_path), "soak", "--minutes", "0.01")
    assert r.returncode == 2


# ---- the written layout (protocol section 4) ----------------------------------------------------------------------
def check_layout(root, made, frames, step, job, out_fps=None):
    """Checks a recording against femto-record's layout and the source frames; returns the depth index rows."""
    with open(os.path.join(root, "summary.json")) as f:
        summ = json.load(f)
    assert summ["source"] == "femtod" and summ["depth_fps"] == 15 and summ["job"] == job
    assert summ["out_fps"] == (out_fps if out_fps else 15 / step)
    assert summ["depth_mode"] == "wfov_binned" and summ["writer_failures"] == 0 and summ["stopped_early"] in (None, "stop")
    assert set(summ["cameras"]) == set(made)
    assert os.path.isfile(os.path.join(root, "still.json")) == (job == "still")
    out = {}
    for label, src in made.items():
        d = os.path.join(root, label)
        with open(os.path.join(d, "calibration.json"), "rb") as f:
            assert f.read() == src["calib"]  # read at open, copied as is
        assert not os.path.exists(os.path.join(d, "aligned")) and not os.path.exists(os.path.join(d, "temperature.csv"))
        drows = csv_rows(os.path.join(d, "index_depth.csv"))
        crows = csv_rows(os.path.join(d, "index_color.csv"))
        if frames is not None:
            assert len(drows) == frames
        n = len(drows)
        assert [int(r["seq"]) for r in drows] == list(range(n))
        sdk = [int(r["sdk_index"]) for r in drows]
        assert all(b - a == step for a, b in zip(sdk, sdk[1:])), sdk
        monos = [int(r["host_mono_ns"]) for r in drows]
        assert monos == sorted(monos) and all(int(r["device_ts_us"]) > 0 and int(r["host_realtime_ns"]) > 0 for r in drows)
        assert sorted(os.listdir(os.path.join(d, "depth"))) == ["%06d.png" % i for i in range(n)]
        for r in drows[:3]:
            assert r["file"] == "depth/%06d.png" % int(r["seq"])
            with open(os.path.join(d, r["file"]), "rb") as f:
                w, h, vals = read_png16(f.read())
            assert (w, h) == (128, 96) and vals in src["depth"]  # lossless
        assert summ["cameras"][label]["streams"]["depth"]["written"] == n
        assert len(crows) == n  # every depth frame has its colour (pairing within half a colour period)
        assert all(r["file"] == "color/%06d.jpg" % int(r["seq"]) for r in crows)
        for r in crows:
            with open(os.path.join(d, r["file"]), "rb") as f:
                assert f.read() in src["color"]  # passed through, never re-encoded
        dts = [int(r["device_ts_us"]) for r in drows]
        cts = [int(r["device_ts_us"]) for r in crows]
        assert all(abs(a - b) <= 1e6 / 30 / 2 + 10000 for a, b in zip(dts, cts))
        out[label] = drows
    return out


# ---- review round 3 (2026-12-18): tmpfs floor, dir= checks, JSON escaping, control clients, SIGTERM ----------------
def _shm_is_tmpfs():
    try:
        with open("/proc/mounts") as f:
            return any(l.split()[1:3] == ["/dev/shm", "tmpfs"] for l in f)
    except OSError:
        return False


@pytest.fixture
def shm_dir():
    """A fresh folder name under /dev/shm (not made), removed after the test with everything in it."""
    if not _shm_is_tmpfs():
        pytest.skip("/dev/shm is not a tmpfs here")
    d = "/dev/shm/femtod-test-%d-%d" % (os.getpid(), int(time.monotonic() * 1e6))
    yield d
    if os.path.lexists(d):
        if os.path.islink(d):
            os.unlink(d)
        else:
            for root, dirs, files in os.walk(d):
                os.chmod(root, 0o755)
            import shutil

            shutil.rmtree(d)


def test_tmpfs_dir_is_not_held_to_min_free_gb(static_rec, tmp_path, shm_dir):
    """A still into /dev/shm is checked against min_free_tmpfs_mb plus its estimate, not min_free_gb (sized for the
    eMMC: 3.5 GB would refuse every still on the Nano's 2 GB /dev/shm). The missing parents are made on the way."""
    s = Service(static_rec[0], str(tmp_path), min_free_gb=1000000)
    try:
        s.wait_streaming()
        st = s.status()
        assert st["config"]["min_free_tmpfs_mb"] == 256 and st["shm_free_mb"] > 0
        r = s.request("still shm frames=3 pre_max_s=0 dir=%s/a/b" % shm_dir, wait_final=True)[-1]
        assert r["ok"] and r["event"] == "done", r
        assert os.path.dirname(r["dir"]) == shm_dir + "/a/b" and os.path.isdir(r["dir"])
        r = s.request("still disk frames=3 pre_max_s=0")[-1]  # recordings_dir still has min_free_gb
        assert r["error"] == "disk_full" and "min_free_gb" in r["message"]
    finally:
        assert s.stop() == 0


def test_tmpfs_floor_refuses_with_its_own_message(static_rec, tmp_path, shm_dir):
    s = Service(static_rec[0], str(tmp_path), min_free_tmpfs_mb=10 ** 9)
    try:
        s.wait_streaming()
        r = s.request("still shm frames=3 dir=%s" % shm_dir)[-1]
        assert r["ok"] is False and r["error"] == "disk_full", r
        assert "tmpfs" in r["message"] and "min_free_tmpfs_mb" in r["message"] and "estimate" in r["message"]
        r = s.request("record shm seconds=1 out_fps=5 dir=%s" % shm_dir)[-1]
        assert r["error"] == "disk_full" and "tmpfs" in r["message"]
        assert os.listdir(shm_dir) == []  # the parent is made, no job folder
    finally:
        assert s.stop() == 0


def test_dir_through_a_symlink_out_is_refused(svc, tmp_path, shm_dir):
    """dir= is checked with symlinks resolved: a link under /dev/shm (or recordings_dir) to elsewhere is refused."""
    svc.wait_streaming()
    elsewhere = tmp_path / "elsewhere"
    elsewhere.mkdir()
    os.symlink(str(elsewhere), shm_dir)
    r = svc.request("still l frames=2 dir=%s/x" % shm_dir)[-1]
    assert r["ok"] is False and r["error"] == "bad_request", r
    os.symlink(str(elsewhere), os.path.join(svc.rec_dir, "link"))
    r = svc.request("still l frames=2 dir=%s/link" % svc.rec_dir)[-1]
    assert r["ok"] is False and r["error"] == "bad_request", r
    assert os.listdir(str(elsewhere)) == []


def test_control_characters_are_escaped(svc):
    """Every reply is one JSON line, whatever bytes a message quotes back (a reason, a path, an option name)."""
    svc.wait_streaming()
    c = svc.connect()
    c.sendraw(b"still x \x01\x1b[31m=1\n")
    r = c.readline()  # json.loads is strict: a raw control character in a string is an error
    assert r["ok"] is False and r["error"] == "bad_request" and "\x01\x1b[31m" in r["message"]
    c.sendraw(b"still x dir=/dev/shm/a\x02b\n")
    r = c.readline()
    assert r["error"] == "bad_request"
    c.send("status")
    assert c.readline()["event"] == "status"  # the line after is in step
    c.close()


def test_half_closed_client_gets_its_done_line(svc):
    """A client that shuts its writing side after sending a job (shutdown(SHUT_WR), nc -N) still gets the final line."""
    import socket

    svc.wait_streaming()
    c = svc.connect()
    c.send("still hc frames=3 pre_max_s=0")
    c.s.shutdown(socket.SHUT_WR)
    acc = c.readline()
    done = c.readline()
    assert acc["event"] == "accepted" and done["ok"] and done["event"] == "done" and done["dir"] == acc["dir"]
    with pytest.raises(ConnectionError):
        c.readline(5)  # then the service closes it
    c.close()
    c = svc.connect()  # a half-closed status gets its answer too
    c.send("status")
    c.s.shutdown(socket.SHUT_WR)
    assert c.readline()["event"] == "status"
    c.close()


def test_control_clients_are_capped(svc):
    """At most 64 control connections; the next is told busy and closed, and the service carries on."""
    svc.wait_streaming()
    held = [svc.connect() for _ in range(64)]
    try:
        time.sleep(0.5)  # accepted by the service
        extra = svc.connect()
        r = extra.readline(5)
        assert r["ok"] is False and r["error"] == "busy" and "connections" in r["message"]
        with pytest.raises(ConnectionError):
            extra.readline(5)
        extra.close()
    finally:
        held.pop().close()
    time.sleep(0.3)
    try:
        assert svc.status()["ok"]
    finally:
        for c in held:
            c.close()


def test_a_burst_of_clients_waits_its_turn(svc):
    """More clients at once than the service takes between two looks at its socket: none is refused, each is answered."""
    svc.wait_streaming()
    held = []
    svc.proc.send_signal(signal.SIGSTOP)  # it takes nobody: they queue up
    try:
        for _ in range(50):
            held.append(svc.connect())
    finally:
        svc.proc.send_signal(signal.SIGCONT)
    for c in held:
        c.send("status")
    assert all(c.readline(10)["ok"] for c in held)
    for c in held:
        c.close()


def test_pipelined_requests_without_reading_are_throttled_not_lost(svc):
    """A client that sends many requests and reads nothing stalls itself (its requests are read only while less than
    256 KB of replies waits for it), not the service; read later, every reply is there, in order."""
    svc.wait_streaming()
    n = 400
    a = svc.connect()
    a.sendraw(b"status\n" * n)
    time.sleep(0.5)
    t0 = time.monotonic()
    assert svc.status()["ok"]  # others are answered meanwhile
    assert time.monotonic() - t0 < 2
    got = [a.readline(10) for _ in range(n)]
    assert all(m["event"] == "status" for m in got)
    a.close()


def test_sigterm_fails_a_running_still_and_tells_its_client(static_rec, tmp_path):
    """SIGTERM during a still: the client gets a failed line (error "stopped"), the half-taken still is removed, and
    the service exits 0."""
    import signal

    s = Service(static_rec[0], str(tmp_path))
    try:
        s.wait_streaming()
        c = s.connect()
        c.send("still long frames=300 pre_max_s=0")
        acc = c.readline()
        assert acc["event"] == "accepted"
        time.sleep(0.5)
        s.proc.send_signal(signal.SIGTERM)
        r = c.readline(10)
        c.close()
        assert r["ok"] is False and r["event"] == "failed" and r["error"] == "stopped", r
        assert not os.path.exists(acc["dir"])
    finally:
        assert s.stop() == 0


def test_sigterm_ends_a_record_and_tells_its_client(static_rec, tmp_path):
    import signal

    s = Service(static_rec[0], str(tmp_path))
    try:
        s.wait_streaming()
        c = s.connect()
        c.send("record long seconds=0 out_fps=15")
        acc = c.readline()
        assert acc["event"] == "accepted"
        time.sleep(0.8)
        s.proc.send_signal(signal.SIGTERM)
        r = c.readline(10)
        c.close()
        assert r["ok"] and r["event"] == "done" and r["stopped"] is True, r
        assert os.path.isfile(os.path.join(acc["dir"], "summary.json"))
    finally:
        assert s.stop() == 0
