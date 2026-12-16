"""The scene watch's live source over loopback (a fake CameraHost and a fake RobotHost joint observer port), the
detector's live watch on synthetic frames (a moved box is reported, an exposure change and a passing hand are not),
and the evaluation's helpers (recording stamps, WO records, the scan check's search-edge rule)."""
import os
import socket
import struct
import threading
import time

import cv2
import numpy as np
import pytest

from teleop_recon import recon_wire as rw
from teleop_recon import watch_camwire as cw
from teleop_recon.watch_sources import Frame, JointTick, folder_utc


def chunks_of(fid, jpeg, w, h, tps=10_000_000):
    n = (len(jpeg) + cw.MAX_PAYLOAD_BYTES - 1) // cw.MAX_PAYLOAD_BYTES
    return [struct.pack("<HBIHHqqqHHH", cw.CHUNK_MAGIC, 1, fid, i, n, 5, 6, tps, w, h,
                        len(jpeg[i * cw.MAX_PAYLOAD_BYTES:(i + 1) * cw.MAX_PAYLOAD_BYTES]))
            + jpeg[i * cw.MAX_PAYLOAD_BYTES:(i + 1) * cw.MAX_PAYLOAD_BYTES] for i in range(n)]


class FakeCameraHost(threading.Thread):
    """Answers an observer's keepalive with a JPEG frame every 0.2 s."""

    def __init__(self, rgb):
        super().__init__(daemon=True)
        self.jpeg = cv2.imencode(".jpg", rgb[:, :, ::-1])[1].tobytes()
        self.h, self.w = rgb.shape[:2]
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(0.05)
        self.port = self.sock.getsockname()[1]
        self.peer, self.stop, self.keepalives = None, False, 0

    def run(self):
        fid, last = 0, 0.0
        while not self.stop:
            try:
                d, src = self.sock.recvfrom(64)
                if len(d) == 14 and d[13] == cw.ROLE_OBSERVER:
                    self.peer, self.keepalives = src, self.keepalives + 1
            except socket.timeout:
                pass
            if self.peer and time.monotonic() - last >= 0.2:
                last, fid = time.monotonic(), fid + 1
                for c in chunks_of(fid, self.jpeg, self.w, self.h):
                    self.sock.sendto(c, self.peer)


class FakeJointPort(threading.Thread):
    """RobotHost's joint observer port: frames at 10 Hz to whoever sent an observe; refuses when refuse is set."""

    def __init__(self, refuse=False):
        super().__init__(daemon=True)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(0.05)
        self.port = self.sock.getsockname()[1]
        self.peer, self.stop, self.refuse = None, False, refuse

    def run(self):
        seq, last = 0, 0.0
        while not self.stop:
            try:
                d, src = self.sock.recvfrom(64)
                if rw.decode_observe(d) is not None:
                    self.peer = src
                    if self.refuse:
                        self.sock.sendto(rw.encode_refuse(rw.REFUSE_DISPLACED), src)
            except socket.timeout:
                pass
            if self.peer and not self.refuse and time.monotonic() - last >= 0.1:
                last, seq = time.monotonic(), seq + 1
                joints = [(1, 0.1, True), (2, 0.2, True), (3, 0.3, True), (4, 0.4, True), (5, 0.5, True)]
                self.sock.sendto(rw.encode_frame(seq, 1, 1, 0, 0, 10_000_000, joints), self.peer)


def test_live_source_yields_frames_with_joints_and_joint_ticks():
    from teleop_recon.watch_live import LiveSource
    rgb = np.zeros((72, 128, 3), np.uint8)
    rgb[:, :, 0] = 200
    cams = [FakeCameraHost(rgb), FakeCameraHost(rgb)]
    jp = FakeJointPort()
    for s in cams + [jp]:
        s.start()
    src = LiveSource("127.0.0.1", {"left": cams[0].port, "right": cams[1].port}, max_fps=5, joint_port=jp.port,
                     log=lambda *a: None)
    frames, ticks = [], []
    try:
        t0 = time.monotonic()
        for it in src:
            if it is not None:
                (frames if isinstance(it, Frame) else ticks).append(it)
            if {f.cam for f in frames} == {"left", "right"} and len(ticks) >= 5 or time.monotonic() - t0 > 8:
                break
    finally:
        src.close()
        for s in cams + [jp]:
            s.stop = True
    assert {f.cam for f in frames} == {"left", "right"}
    f = frames[-1]
    assert f.rgb.shape == (72, 128, 3) and abs(int(f.rgb[..., 0].mean()) - 200) < 8 and f.rgb[..., 2].mean() < 8
    assert f.qs is not None and f.qs.shape == (5, 6)
    np.testing.assert_allclose(f.qs[2], [0.1, 0.2, 0.3, 0.4, 0.5, 0.0], atol=1e-6)   # MOTORS order, gripper missing
    assert all(isinstance(t, JointTick) for t in ticks) and len(ticks) >= 5


def test_live_source_exits_on_a_refused_observer():
    from teleop_recon.watch_live import LiveSource
    jp = FakeJointPort(refuse=True)
    jp.start()
    src = LiveSource("127.0.0.1", {"left": 9, "right": 9}, joint_port=jp.port, log=lambda *a: None)
    try:
        with pytest.raises(SystemExit) as e:
            t0 = time.monotonic()
            for _ in src:
                if time.monotonic() - t0 > 5:
                    break
        assert "another observer took the slot" in str(e.value)
    finally:
        src.close()
        jp.stop = True


def test_live_source_yields_none_through_silence():
    """Nothing from the cameras and no joints: the source still yields (None) every idle_every_s, so the live loop
    keeps ticking and watch.json keeps its heartbeat (D3) while CameraHost is down or a scan holds the Femtos."""
    from teleop_recon.watch_live import LiveSource
    quiet = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    quiet.bind(("127.0.0.1", 0))
    src = LiveSource("127.0.0.1", {"left": quiet.getsockname()[1], "right": quiet.getsockname()[1]}, joints=False,
                     idle_every_s=0.2, log=lambda *a: None)
    got, t0 = [], time.monotonic()
    try:
        for it in src:
            got.append((time.monotonic() - t0, it))
            if len(got) >= 4:
                break
    finally:
        src.close()
        quiet.close()
    assert all(it is None for _, it in got)
    assert got[-1][0] < 2.0 and np.diff([t for t, _ in got]).max() < 0.5


# ------------------------------------------------------------------------------------------ the live watch
def textured(h=180, w=320, seed=1):
    rng = np.random.default_rng(seed)
    base = cv2.resize(rng.integers(40, 200, (h // 6, w // 6, 3)).astype(np.uint8), (w, h), interpolation=cv2.INTER_LINEAR)
    return cv2.GaussianBlur(base, (3, 3), 0)


def watch():
    from teleop_recon.calib_io import Intr
    from teleop_recon.watch_detect import CameraWatch, CamGeom, WatchConfig
    K = np.array([[300.0, 0, 159.5], [0, 300.0, 89.5], [0, 0, 1]])
    cfg = WatchConfig(work_w=320, people="off")
    g = CamGeom("left", Intr(K=K, dist=np.zeros(5), w=320, h=180), np.eye(4), 320)
    return CameraWatch(g, cfg), cfg


def run_watch(cw_, frames_of, seconds, fps=2.0, noise_seed=5):
    rng = np.random.default_rng(noise_seed)
    out = []
    h, w = cw_.g.h, cw_.g.w
    none = np.zeros((h, w), bool)
    for k in range(int(seconds * fps)):
        t = k / fps
        img = frames_of(t).astype(np.int16) + rng.integers(-3, 4, (h, w, 3))
        out.append(cw_.update(t, np.clip(img, 0, 255).astype(np.uint8), none, none))
    return out


def test_a_moved_box_is_reported_after_it_persists():
    cw_, cfg = watch()
    scene = textured()
    moved = scene.copy()
    moved[60:110, 120:180] = (30, 160, 40)
    st = run_watch(cw_, lambda t: moved if t >= 6.0 else scene, 20)
    first = next(k for k, s in enumerate(st) if s.blobs) / 2.0
    assert 6.0 + cfg.persist_s - 0.6 <= first <= 6.0 + cfg.persist_s + 1.6
    b = st[-1].blobs[0]
    x0, y0, x1, y1 = b.bbox
    assert 110 <= x0 <= 130 and 170 <= x1 <= 190 and 50 <= y0 <= 70 and 100 <= y1 <= 120


def test_exposure_change_and_a_passing_hand_are_not_reported():
    cw_, cfg = watch()
    scene = textured(seed=2)
    brighter = np.clip(scene.astype(np.float32) * 1.35, 0, 255).astype(np.uint8)

    def frames(t):
        img = brighter if t >= 6.0 else scene
        if 9.0 <= t < 12.0:                     # a hand sweeping across for 3 s, never still
            img = img.copy()
            x = int(40 + (t - 9.0) * 70)
            img[40:140, x:x + 40] = (190, 150, 130)
        return img
    st = run_watch(cw_, frames, 24)
    assert all(not s.blobs for s in st)


def test_scan_check_edge_rule_marks_a_mismatch():
    from teleop_recon.watch_detect import CheckResult, WatchConfig
    cr = CheckResult("left", 1.5, 0.6, 0.4, (12.0, 0.0), 0.1, [], {}, 0.6, True)
    assert cr.as_dict()["at_edge"] is True
    assert WatchConfig().new_place_rel <= 1.17    # the lowest matching real view (12-03 left)


def test_folder_utc():
    assert folder_utc("/x/20261215T231055Z-scene-still") == 1797376255.0
    assert folder_utc("/x/take12") is None


def test_wo_records_and_moves(tmp_path):
    from teleop_recon.watch_eval import moves_since, object_poses
    take = tmp_path / "take1"
    take.mkdir()
    (take / "robothost.jlog").write_text(
        "JSES|1|2|1000000000|x\n"
        "WO|5000000000|5000000000|1|3:0.30:0.10:-0.19:1:0:0:0;4:17.0:0:0:1:0:0:0\n"
        "WO|6000000000|6000000000|2|3:0.30:0.10:-0.19:1:0:0:0\n"
        "WO|9000000000|8500000000|3|3:0.36:0.10:-0.19:0.7071068:0:0:0.7071068\n")
    p = object_poses(str(take))
    assert list(p) == [3] and [t for t, _ in p[3]] == [5.0, 6.0, 8.5]   # the sensed time; parked object 4 left out
    mv = moves_since(p, 6.0)
    assert len(mv) == 1 and mv[0][0] == 8.5 and abs(mv[0][2] - 0.06) < 1e-6 and abs(mv[0][3] - 90.0) < 1e-3


def test_twin_summary_counts_only_judged_knocks():
    """Detections of knocks the watch could not be judged on (too little take left, the arm stayed beside the object)
    are counted apart and never raise the detection rate."""
    from teleop_recon.watch_eval import summarize_twin
    k = lambda: dict(t=3.0, m=0.05, deg=5.0, left_s=12.0, arm_away_s=8.0)
    rows = [dict(take="a", knock=k(), outcome="detected", delay_s=4.0, clean_s=3.0, false_positives=0),
            dict(take="b", knock=k(), outcome="missed", clean_s=3.0, false_positives=0),
            dict(take="c", knock=k(), outcome="arm_near", delay_s=2.0, clean_s=3.0, false_positives=1),
            dict(take="d", knock=k(), outcome="unjudged", clean_s=3.0, false_positives=0),
            dict(take="e", clean_s=36.0, false_positives=0)]
    s = summarize_twin(rows)
    assert (s["knocks_judged"], s["detected"], s["missed"]) == (2, 1, 1)
    assert (s["arm_stayed_near"], s["unjudged_short"], s["unjudged_detected_anyway"]) == (1, 1, 1)
    assert s["delay_median_s"] == 4.0 and s["fp_per_hour"] == 75.0


def test_live_source_drops_stale_frames_behind_a_slow_detector():
    """A detector slower than the cameras gets each camera's newest frame, stamped at its arrival; nothing queues."""
    from teleop_recon.watch_live import LiveSource
    rgb = np.full((72, 128, 3), 90, np.uint8)
    cam = FakeCameraHost(rgb)
    cam.start()
    src = LiveSource("127.0.0.1", {"left": cam.port}, max_fps=5, joints=False, log=lambda *a: None)
    seen = []
    try:
        t0 = time.monotonic()
        for it in src:
            if isinstance(it, Frame):
                seen.append((time.monotonic(), it.t))
                time.sleep(0.8)                       # the detector, busy
            if len(seen) >= 4 or time.monotonic() - t0 > 10:
                break
    finally:
        src.close()
        cam.stop = True
    assert len(seen) >= 4 and src.dropped >= 3
    # each frame handed on is recent: held hold_s, never a backlog of the 0.8 s spent per frame
    assert max(got - t for got, t in seen[1:]) < 0.6
