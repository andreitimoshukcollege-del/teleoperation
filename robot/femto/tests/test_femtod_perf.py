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
