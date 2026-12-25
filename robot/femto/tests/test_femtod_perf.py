"""femtod's frame-path cost, in replay on this machine (x64 in CI and on the GPU machine; the Jetson's figures come from
`just femtod-soak` on the robot).

Two cameras at depth 15 fps (512x512, the Femto Bolt's binned wide mode) and colour 30 fps (about 100 KB MJPEG), a tap
reader on each. Measured over a few seconds once warm: the process's CPU, status cost_us (per depth/colour frame, the
ring and motion check) and tap_cost_us (per colour frame sent to the taps), RSS growth, frame_path_allocs (heap
allocations made on the frame path: must stay 0), then a still's write_s and a record's disk rate.

Synthetic frames by default. FEMTOD_PERF_REPLAY=<femto-record folder> replays a real recording instead (its labels
from each camera's calibration.json): real depth compresses worse than a synthetic plane, so its write figures are the
ones to quote. Run with -s to see the numbers."""

import json
import os
import threading
import time

import pytest

from test_femtod_lib import Service, read_tap_message, static_frames, tap_connect, write_recording

W, H = 512, 512
SECONDS = float(os.environ.get("FEMTOD_PERF_SECONDS", "6"))


def _proc_cpu_s(pid):
    with open("/proc/%d/stat" % pid) as f:
        fields = f.read().rsplit(")", 1)[1].split()
    tck = os.sysconf("SC_CLK_TCK")
    return (int(fields[11]) + int(fields[12])) / tck  # utime, stime


def _rss_kb(pid):
    with open("/proc/%d/status" % pid) as f:
        for line in f:
            if line.startswith("VmRSS:"):
                return int(line.split()[1])
    return 0


def _dir_bytes(root):
    n = 0
    for d, _, files in os.walk(root):
        for name in files:
            n += os.path.getsize(os.path.join(d, name))
    return n


@pytest.fixture(scope="module")
def perf_rec(tmp_path_factory):
    real = os.environ.get("FEMTOD_PERF_REPLAY")
    if real:
        cams = {}
        for label in sorted(os.listdir(real)):
            cal = os.path.join(real, label, "calibration.json")
            if os.path.isfile(cal):
                with open(cal) as f:
                    cams[label] = json.load(f)["serial"]
        assert cams, "FEMTOD_PERF_REPLAY=%s has no camera folders with a calibration.json" % real
        return real, cams, "real"
    root = str(tmp_path_factory.mktemp("perf"))
    cams = {"left": "TESTSER0001", "right": "TESTSER0002"}
    write_recording(root, cams, static_frames(W, H, n=4), w=W, h=H, colors=8, color_bytes=100000)
    return root, cams, "synthetic"


class TapReader(threading.Thread):
    def __init__(self, run_dir, label):
        super().__init__(daemon=True)
        self.sock = tap_connect(run_dir, label)
        self.n = 0
        self.bytes = 0
        self.stop_flag = False
        self.error = None

    def run(self):
        try:
            while not self.stop_flag:
                hdr, payload = read_tap_message(self.sock)
                self.n += 1
                self.bytes += len(payload)
        except Exception as e:  # noqa: BLE001 - reported by the test
            if not self.stop_flag:
                self.error = e

    def close(self):
        self.stop_flag = True
        self.sock.close()


def test_frame_path_cost(perf_rec, tmp_path):
    rec, cams, kind = perf_rec
    labels = tuple(sorted(cams))
    svc = Service(rec, str(tmp_path), labels=",".join("%s=%s" % (s, l) for l, s in cams.items()), writer_threads=3, ring_s="auto")
    taps = []
    try:
        svc.wait_streaming(labels=labels, frames=75, timeout=30)  # the ring full: its pages are backed from here on
        taps = [TapReader(svc.run_dir, l) for l in labels]
        for t in taps:
            t.start()
        time.sleep(1.0)  # taps connected and warm
        pid = svc.proc.pid
        st0 = svc.status()
        cpu0, rss0, t0 = _proc_cpu_s(pid), _rss_kb(pid), time.time()
        n0 = [t.n for t in taps]
        time.sleep(SECONDS)
        st1 = svc.status()
        cpu1, rss1, t1 = _proc_cpu_s(pid), _rss_kb(pid), time.time()
        n1 = [t.n for t in taps]
        dt = t1 - t0
        cpu_pct = 100.0 * (cpu1 - cpu0) / dt
        rates = [(b - a) / dt for a, b in zip(n0, n1)]
        allocs = st1["frame_path_allocs"] - st0["frame_path_allocs"]
        c1 = {c["label"]: c for c in st1["cameras"]}

        # A still of 15 frames from the ring (the scene is static), and a 4 s record at 5 fps.
        acc, done = svc.request("still perf frames=15 pre_max_s=1", wait_final=True, timeout=60)
        assert done["ok"], done
        still_bytes = _dir_bytes(done["dir"])
        acc, rdone = svc.request("record perf seconds=4 out_fps=5", wait_final=True, timeout=60)
        assert rdone["ok"], rdone
        rec_bytes = _dir_bytes(rdone["dir"])
        rec_frames = sum(c["frames"] for c in rdone["cameras"].values())
        st2 = svc.status()
        allocs_jobs = st2["frame_path_allocs"] - st1["frame_path_allocs"]

        print("\nfemtod frame path (%s replay, %d cameras, depth %d fps, colour %d fps, %.1f s):"
              % (kind, len(labels), 15, 30, dt))
        print("  process CPU          %.1f %% of one core (includes the replay source's own copying)" % cpu_pct)
        for l in labels:
            c = c1[l]
            print("  %-6s cost_us depth %s colour %s  tap_cost_us %s  tap rx %.1f msg/s (dropped %s)  fps %s/%s  pool_free %s"
                  % (l, c["depth"]["cost_us"], c["color"]["cost_us"], c["tap_cost_us"], rates[labels.index(l)], c["tap_dropped"],
                     c["depth"]["fps_measured"], c["color"]["fps_measured"], c["pool_free"]))
        print("  ring                 %s" % ", ".join("%s %d frames %.1f MB (pools %.1f MB)" % (l, c1[l]["ring_frames"], c1[l]["ring_mb"],
                                                                                         c1[l]["pools_mb"]) for l in labels))
        print("  RSS                  %d -> %d kB (%+d kB)" % (rss0, rss1, rss1 - rss0))
        print("  frame_path_allocs    +%d while streaming, +%d during a still and a record" % (allocs, allocs_jobs))
        print("  still 15 frames      write_s %s, %.1f MB" % (done.get("write_s"), still_bytes / 1e6))
        print("  record 4 s @ 5 fps   %d frames, %.2f MB/s on disk (%.0f MB/h)" % (rec_frames, rec_bytes / 4e6, rec_bytes / 4 * 3600 / 1e6))

        for t in taps:
            assert t.error is None, t.error
        assert allocs == 0, "the frame path allocated %d times in %.1f s" % (allocs, dt)
        assert allocs_jobs == 0, "the frame path allocated %d times while a job ran" % allocs_jobs
        for r in rates:
            assert r > 0.8 * 30, "a tap got %.1f colour frames/s of 30" % r
        for l in labels:
            for stream in ("depth", "color"):
                s = c1[l][stream]
                assert s["cost_us"] is not None and s["cost_us"] < 5000, (l, stream, s)
                assert s["pool_drops"] == 0, (l, stream, s)
        assert rss1 - rss0 < 4096, "RSS grew %d kB while streaming" % (rss1 - rss0)
    finally:
        for t in taps:
            t.close()
        svc.stop()


LINK_MBPS = float(os.environ.get("FEMTOD_LINK_MBPS", "0"))  # MB/s; 0: the slow-link comparison does not run


@pytest.mark.skipif(LINK_MBPS <= 0, reason="FEMTOD_LINK_MBPS=<MB/s> runs the streamed-still comparison over a slow link")
def test_streamed_still_over_a_slow_link(perf_rec, tmp_path):
    """`femtoctl still --tar` streamed while the still is captured, against the same still tarred once it is done (the
    form before streaming), both through a reader that takes FEMTOD_LINK_MBPS (the lab VPN: about 2.4). Depth 5 fps
    (the service's configured rate), every frame after the request (pre_max_s=0), FEMTOD_STILL_FRAMES frames (70).
    Prints, from the request: the first tar byte, the done line, and when the reader has the whole stream."""
    import importlib.util
    import subprocess
    import sys

    femtoctl_py = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "femtoctl.py")
    spec = importlib.util.spec_from_file_location("femtoctl", femtoctl_py)
    ctl = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(ctl)
    frames = int(os.environ.get("FEMTOD_STILL_FRAMES", "70"))
    rec, cams, kind = perf_rec
    labels = tuple(sorted(cams))
    svc = Service(rec, str(tmp_path), labels=",".join("%s=%s" % (s, l) for l, s in cams.items()), writer_threads=3, ring_s="auto",
                  depth_fps=5)
    rate = LINK_MBPS * 1e6

    def slow_reader(f, out):
        """Reads f as a link of `rate` bytes/s would; out gets (first byte, eof, bytes) on the monotonic clock."""
        t0 = None
        n = 0
        while True:
            chunk = f.read(65536)
            if not chunk:
                break
            now = time.monotonic()
            if t0 is None:
                t0 = now
                out["first"] = now
            n += len(chunk)
            ahead = t0 + n / rate - time.monotonic()
            if ahead > 0:
                time.sleep(ahead)
        out["eof"] = time.monotonic()
        out["bytes"] = n

    try:
        svc.wait_streaming(labels=labels, frames=75, timeout=60)
        # streamed
        import resource

        res = {}
        ru0 = resource.getrusage(resource.RUSAGE_CHILDREN)
        p = subprocess.Popen([sys.executable, femtoctl_py, "--run-dir", svc.run_dir, "still", "slow", "--frames", str(frames), "--pre-max-s", "0",
                              "--tar"], stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        th = threading.Thread(target=slow_reader, args=(p.stdout, res))
        th.start()
        err = p.stderr.read().decode()
        assert p.wait(120) == 0, err
        ru1 = resource.getrusage(resource.RUSAGE_CHILDREN)
        ctl_cpu = (ru1.ru_utime - ru0.ru_utime) + (ru1.ru_stime - ru0.ru_stime)
        th.join(120)
        done = [json.loads(l) for l in err.splitlines() if '"event": "done"' in l][0]
        req = done["request_mono_ns"] / 1e9
        t_done = req + done["capture_s"] + done["write_s"]
        # finished, then tarred (as before streaming)
        res2 = {}
        r_out, r_in = os.pipe()
        rf, wf = os.fdopen(r_out, "rb"), os.fdopen(r_in, "wb")
        th2 = threading.Thread(target=slow_reader, args=(rf, res2))
        th2.start()
        acc, done2 = svc.request("still slow2 frames=%d pre_max_s=0" % frames, wait_final=True, timeout=120)
        assert done2["ok"], done2
        req2 = done2["request_mono_ns"] / 1e9
        t_done2 = time.monotonic()
        ctl.tar_and_delete(done2["dir"], wf, [svc.rec_dir])
        wf.close()
        th2.join(120)
        print("\nstill of %d frames x %d cameras (%s replay, depth 5 fps), reader at %.1f MB/s:" % (frames, len(labels), kind, LINK_MBPS))
        print("  streamed:       %.1f MB; first byte %.2f s, done %.2f s, all read %.2f s after the request (%.2f s after done)"
              % (res["bytes"] / 1e6, res["first"] - req, t_done - req, res["eof"] - req, res["eof"] - t_done))
        print("  femtoctl CPU    %.2f s over the streamed still (polling every %.0f ms, tar, Python start)" % (ctl_cpu, ctl.POLL_S * 1e3))
        print("  tarred at done: %.1f MB; done %.2f s, all read %.2f s after the request (%.2f s after done)"
              % (res2["bytes"] / 1e6, t_done2 - req2, res2["eof"] - req2, res2["eof"] - t_done2))
        assert res["eof"] - req < res2["eof"] - req2
    finally:
        svc.stop()
