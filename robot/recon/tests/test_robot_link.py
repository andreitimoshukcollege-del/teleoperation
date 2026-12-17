"""Tests of the PC's side of the recon folder and the scan/observer wire (docs/recon-scan-delivery.md). Standard
library only.

    cd robot/recon && python3 -m unittest discover -s tests -p 'test_robot_link*.py'
"""

import hashlib
import io
import json
import os
import random
import socket
import sys
import tempfile
import threading
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from teleop_recon import recon_wire as rw  # noqa: E402
from teleop_recon import robot_link as rl  # noqa: E402

GOLDEN = os.path.join(os.path.dirname(HERE), "golden")


def golden():
    with open(os.path.join(GOLDEN, "recon-wire-v1.json"), encoding="utf-8") as f:
        return json.load(f)


def golden_scan_bytes():
    return bytes((i * 7 + 3) & 0xFF for i in range(2500))


class WireGoldenTests(unittest.TestCase):
    """The mirror writes the C# codecs' bytes and refuses what they refuse (just gen-recon-wire-golden)."""

    def test_messages_encode_to_the_golden_bytes(self):
        scan = golden_scan_bytes()
        seen = set()
        for m in golden()["messages"]:
            k = m["kind"]
            seen.add(k)
            want = bytes.fromhex(m["hex"])
            if k == "fetch":
                got = rw.encode_fetch(int(m["key"]), m["first"], m["count"])
                self.assertEqual(rw.decode_fetch(want), {"key": int(m["key"]), "first": m["first"], "count": m["count"]})
            elif k == "chunk":
                got = rw.encode_chunk(int(m["key"]), scan, m["index"])
                c = rw.decode_chunk(want)
                self.assertEqual((c["key"], c["index"], c["total_size"], len(c["payload"])),
                                 (int(m["key"]), m["index"], m["total_size"], m["payload_length"]))
            elif k == "gone":
                got = rw.encode_gone(int(m["key"]))
                self.assertEqual(rw.decode_gone(want), {"key": int(m["key"])})
            elif k == "observe":
                got = rw.encode_observe(m["rate_hz"], m["observer_ticks"], m["observer_tps"])
                d = rw.decode_observe(want)
                self.assertEqual((d["rate_hz"], d["observer_ticks"], d["observer_tps"]),
                                 (m["rate_hz"], m["observer_ticks"], m["observer_tps"]))
            elif k == "refuse":
                got = rw.encode_refuse(m["reason"], m["host_version"])
                self.assertEqual(rw.decode_refuse(want), {"host_version": m["host_version"], "reason": m["reason"]})
            elif k == "frame":
                joints = [(j[0], j[1], j[2]) for j in m["joints"]]
                got = rw.encode_frame(m["sequence"], m["robot_send_ticks"], m["sensed_ticks"], m["echo_observer_ticks"],
                                      m["echo_recv_ticks"], m["tps"], joints)
                d = rw.decode_frame(want)
                self.assertEqual(d["sequence"], m["sequence"])
                self.assertEqual(d["echo_observer_ticks"], m["echo_observer_ticks"])
                self.assertEqual([(j[0], j[1], j[2]) for j in d["joints"]], [(a, rw.f32(b), c) for a, b, c in joints])
            else:
                self.fail("unknown kind " + k)
            self.assertEqual(got.hex(), m["hex"], k)
        self.assertEqual(seen, {"fetch", "chunk", "gone", "observe", "refuse", "frame"})

    def test_rejects_are_refused(self):
        dec = {"chunk": rw.decode_chunk, "gone": rw.decode_gone, "refuse": rw.decode_refuse, "frame": rw.decode_frame,
               "fetch": rw.decode_fetch}
        for r in golden()["rejects"]:
            self.assertIsNone(dec[r["decoder"]](bytes.fromhex(r["hex"])), r["decoder"] + ": " + r["why"])

    def test_observe_of_another_version_reports_it(self):
        self.assertEqual(rw.decode_observe(rw.encode_observe(10, 1, 10, version=2)), {"version": 2})
        self.assertEqual(rw.decode_observe(rw.encode_observe(50, 1, 10))["rate_hz"], 10)

    def test_key_is_the_sha_prefix_little_endian(self):
        sha = "efcdab8967452301" + "00" * 24
        self.assertEqual(rw.key_of(sha), 0x0123456789ABCDEF)

    def test_chunk_lengths(self):
        self.assertEqual(rw.chunk_count(2500), 3)
        self.assertEqual([rw.chunk_length(2500, i) for i in range(4)], [1152, 1152, 196, 0])
        self.assertEqual(rw.chunk_count(1152), 1)


class FakeScanServer(threading.Thread):
    """RobotHost's scan port, minus the rate cap: answers fetches, drops a share of chunks."""

    def __init__(self, scan, drop=0.0, seed=1):
        super().__init__(daemon=True)
        self.scan = scan
        self.key = rw.key_of(hashlib.sha256(scan).hexdigest())
        self.drop = drop
        self.rng = random.Random(seed)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(0.1)
        self.port = self.sock.getsockname()[1]
        self.stop = False
        self.fetches = 0

    def run(self):
        while not self.stop:
            try:
                data, src = self.sock.recvfrom(64)
            except socket.timeout:
                continue
            f = rw.decode_fetch(data)
            if f is None:
                continue
            self.fetches += 1
            if f["key"] != self.key:
                self.sock.sendto(rw.encode_gone(f["key"]), src)
                continue
            for i in range(f["first"], min(f["first"] + f["count"], rw.chunk_count(len(self.scan)))):
                if self.rng.random() >= self.drop:
                    self.sock.sendto(rw.encode_chunk(self.key, self.scan, i), src)

    def close(self):
        self.stop = True
        self.join(1)
        self.sock.close()


class FetchTests(unittest.TestCase):
    def test_fetches_a_scan_through_dropped_chunks(self):
        scan = bytes(random.Random(3).getrandbits(8) for _ in range(200_000))
        srv = FakeScanServer(scan, drop=0.2)
        srv.start()
        try:
            got = rw.fetch_scan("127.0.0.1", hashlib.sha256(scan).hexdigest(), port=srv.port, timeout_s=5)
        finally:
            srv.close()
        self.assertEqual(got, scan)

    def test_gone_stops_the_fetch(self):
        srv = FakeScanServer(b"x" * 3000)
        srv.start()
        try:
            with self.assertRaises(rw.FetchError):
                rw.fetch_scan("127.0.0.1", "11" * 32, port=srv.port, timeout_s=2)
        finally:
            srv.close()


class FakeObserverHost(threading.Thread):
    """RobotHost's observer port: frames at the asked rate to the newest observer, 0x96 to another version."""

    def __init__(self, joints, refuse_version=False):
        super().__init__(daemon=True)
        self.joints = joints
        self.refuse_version = refuse_version
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(0.02)
        self.port = self.sock.getsockname()[1]
        self.stop = False

    def run(self):
        who, rate, last, seq, echo = None, 10, 0.0, 0, 0
        while not self.stop:
            try:
                data, src = self.sock.recvfrom(64)
                o = rw.decode_observe(data)
                if o is not None:
                    if self.refuse_version:
                        self.sock.sendto(rw.encode_refuse(rw.REFUSE_UNKNOWN_VERSION, host_version=2), src)
                        continue
                    who, rate, echo = src, o["rate_hz"], o["observer_ticks"]
            except socket.timeout:
                pass
            now = time.monotonic()
            if who is not None and now - last >= 1.0 / rate:
                seq += 1
                last = now
                t = int(now * 1e9)
                self.sock.sendto(rw.encode_frame(seq, t, t - 5_000_000, echo, t, 1_000_000_000, self.joints), who)

    def close(self):
        self.stop = True
        self.join(1)
        self.sock.close()


class ObserveTests(unittest.TestCase):
    JOINTS = [(1, -0.0293, True), (2, 1.5623, True), (3, -1.4032, True), (4, -1.8975, True), (5, 0.0963, True),
              (10, 0.75, False)]

    def test_table_is_what_the_scan_build_reads_as_joints_txt(self):
        host = FakeObserverHost(self.JOINTS)
        host.start()
        try:
            table, frames, rows = rl.observe_table("127.0.0.1", host.port, 1.2, rate_hz=10)
        finally:
            host.close()
        self.assertGreaterEqual(frames, 8)
        self.assertEqual(sorted(rows), [1, 2, 3, 4, 5, 10])
        # recording.ConstJoints' parser, restated: motor, yes/no, last, min, max.
        last = {}
        for line in table.splitlines():
            p = line.split()
            if len(p) >= 5 and p[0].isdigit() and p[1] in ("yes", "no"):
                last[int(p[0])] = float(p[2])
        self.assertAlmostEqual(last[2], 1.5623, places=4)
        self.assertIn("    10       no", table)

    def test_another_version_is_a_refusal(self):
        host = FakeObserverHost(self.JOINTS, refuse_version=True)
        host.start()
        try:
            with self.assertRaises(rw.ObserverError) as cm:
                rl.observe_table("127.0.0.1", host.port, 2.0)
        finally:
            host.close()
        self.assertIn("version 2", str(cm.exception))

    def test_no_host_says_no_observer_support(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
        try:
            with rw.JointObserver("127.0.0.1", port, no_frames_s=0.5) as obs:
                with self.assertRaises(rw.ObserverError) as cm:
                    list(obs.frames(3))
        finally:
            s.close()
        self.assertIn("no observer support", str(cm.exception))


class FolderTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = os.path.join(self.tmp.name, "recon")
        self.link = rl.Link("local:" + self.dir)
        self.session = os.path.join(self.tmp.name, "session")
        os.environ["RECON_SESSION_DIR"] = self.session

    def tearDown(self):
        os.environ.pop("RECON_SESSION_DIR", None)
        self.tmp.cleanup()

    def pipeline(self):
        with open(os.path.join(self.dir, "pipeline.json")) as f:
            return json.load(f)

    def age(self, name, seconds):
        p = os.path.join(self.dir, name)
        t = time.time() - seconds
        os.utime(p, (t, t))

    def test_status_writes_the_v1_document(self):
        rl.write_status(self.link, "building", "None", "build: 3/7 parts", 41, 180, listening=True,
                        calibration_ready=True)
        d = self.pipeline()
        self.assertEqual(d, {"v": 1, "state": "building", "reason_code": 0, "text": "build: 3/7 parts", "elapsed_s": 41,
                             "eta_s": 180, "video_interrupted": False, "arm_moves": False, "auto": False,
                             "warning": False, "listening": True, "calibration_ready": True})
        self.assertFalse(os.path.exists(os.path.join(self.dir, ".pipeline.json.tmp")))

    def test_status_keeps_listening_and_calibration_but_resets_the_rest(self):
        rl.write_status(self.link, "scanning", text="x", arm_moves=True, warning=True, listening=True,
                        calibration_ready=True)
        rl.write_status(self.link, "copying", "CloseHeadsetApp", "y" * 80)
        d = self.pipeline()
        self.assertEqual((d["state"], d["reason_code"], len(d["text"])), ("copying", 9, 62))
        self.assertEqual((d["arm_moves"], d["warning"], d["listening"], d["calibration_ready"]),
                         (False, False, True, True))

    def test_a_stale_listening_is_not_carried_forward(self):
        rl.write_status(self.link, "idle", listening=True)
        self.age("pipeline.json", 60)
        rl.write_status(self.link, "scanning")
        self.assertFalse(self.pipeline()["listening"])

    def test_refresh_ages_elapsed_and_eta_by_the_files_age(self):
        rl.write_status(self.link, "building", elapsed=10, eta=100)
        self.age("pipeline.json", 30)
        d = rl.refresh_listening(self.link, calibration_ready=True)
        self.assertEqual((d["state"], d["elapsed_s"], d["eta_s"], d["listening"], d["calibration_ready"]),
                         ("building", 40, 70, True, True))
        d = rl.stop_listening(self.link)
        self.assertFalse(d["listening"])

    def test_text_is_printable_ascii(self):
        self.assertEqual(rl.clip_text("café\tok"), "caf??ok")

    def test_unknown_reason_and_state_are_refused(self):
        with self.assertRaises(rl.LinkError):
            rl.write_status(self.link, "building", "Nope")
        with self.assertRaises(rl.LinkError):
            rl.write_status(self.link, "scene_changed")

    def write_robothost(self, **kw):
        doc = {"v": 1, "subscribed": False, "subscriber": None, "subscriber_kind": "none", "keepalive_age_ms": None,
               "auto_rescan": False, "observer": None, "offer_sha256": "", "state": "idle", "pipeline_state": "none",
               "started_utc_ms": 0, "written_utc_ms": 0}
        doc.update(kw)
        os.makedirs(self.dir, exist_ok=True)
        with open(os.path.join(self.dir, "robothost.json"), "w") as f:
            json.dump(doc, f)

    def test_robothost_age_and_staleness(self):
        self.assertEqual(rl.read_robothost(self.link), (None, None))
        self.write_robothost(subscribed=True)
        doc, age = rl.robothost_fresh(self.link)
        self.assertTrue(doc["subscribed"])
        self.assertLess(age, 2000)
        self.age("robothost.json", 10)
        self.assertIsNone(rl.robothost_fresh(self.link)[0])
        out = io.StringIO()
        sys_stdout, sys.stdout = sys.stdout, out
        try:
            code = rl.main(["--host", "local:" + self.dir, "robothost", "--get", "subscribed"])
        finally:
            sys.stdout = sys_stdout
        self.assertEqual(code, 3)

    def test_robothost_get_prints_json_booleans(self):
        self.write_robothost(subscribed=True, subscriber_kind="headset")
        out = io.StringIO()
        sys_stdout, sys.stdout = sys.stdout, out
        try:
            self.assertEqual(rl.main(["--host", "local:" + self.dir, "robothost", "--get", "subscribed"]), 0)
            self.assertEqual(rl.main(["--host", "local:" + self.dir, "robothost", "--get", "subscriber_kind"]), 0)
        finally:
            sys.stdout = sys_stdout
        self.assertEqual(out.getvalue().split(), ["true", "headset"])

    def test_deliver_checks_renames_and_keeps_a_session_copy(self):
        src = os.path.join(GOLDEN, "scan-v1.tscan")
        sha = rl.deliver(self.link, src, wait_offer_s=0, log=lambda *_: None)
        with open(src, "rb") as f:
            data = f.read()
        self.assertEqual(sha, hashlib.sha256(data).hexdigest())
        with open(os.path.join(self.dir, "current.tscan"), "rb") as f:
            self.assertEqual(f.read(), data)
        self.assertFalse(os.path.exists(os.path.join(self.dir, ".current.tscan.tmp")))
        with open(os.path.join(self.session, "current.tscan"), "rb") as f:
            self.assertEqual(f.read(), data)
        with open(os.path.join(self.session, "current.sha256")) as f:
            self.assertEqual(f.read().strip(), sha)

    def test_deliver_waits_for_the_offer(self):
        src = os.path.join(GOLDEN, "scan-v1.tscan")
        with open(src, "rb") as f:
            sha = hashlib.sha256(f.read()).hexdigest()
        self.write_robothost(offer_sha256=sha)
        lines = []
        rl.deliver(self.link, src, wait_offer_s=2, log=lines.append)
        self.assertTrue(any("RobotHost offers it" in s for s in lines), lines)

    def test_deliver_refuses_what_the_headset_would_not_take(self):
        bad = os.path.join(self.tmp.name, "bad.tscan")
        with open(os.path.join(GOLDEN, "scan-v1.tscan"), "rb") as f:
            data = f.read()
        with open(bad, "wb") as f:
            f.write(data[:-1])
        with self.assertRaises(rl.LinkError):
            rl.deliver(self.link, bad, wait_offer_s=0, log=lambda *_: None)
        self.assertFalse(os.path.exists(os.path.join(self.dir, "current.tscan")))

    def test_watch_document(self):
        rl.main(["--host", "local:" + self.dir, "watch", "--changed", "--sha", "AB" * 32, "--parts", "2,5,6,7,8",
                 "--text", "left table: box moved", "--auto-rescan-in", "5"])
        with open(os.path.join(self.dir, "watch.json")) as f:
            d = json.load(f)
        self.assertEqual((d["v"], d["changed"], d["new_place"], d["scan_sha256"], d["changed_parts"], d["auto_rescan_in_s"]),
                         (1, True, False, "ab" * 32, [2, 5, 6, 7], 5.0))

    def test_parse_request(self):
        self.assertEqual(rl.parse_request("1797412380000 7 rescan 10.188.62.40:51234\n"),
                         (1797412380000, 7, "rescan", "10.188.62.40:51234"))
        self.assertIsNone(rl.parse_request("garbage"))

    def test_serve_runs_one_rescan_per_batch_and_keeps_listening(self):
        os.makedirs(self.dir, exist_ok=True)
        log = os.path.join(self.dir, "requests.log")
        open(log, "w").close()
        marker = os.path.join(self.tmp.name, "runs")
        lines = []
        t = threading.Thread(target=rl.serve, args=(self.link, f"echo run >> {marker}"),
                             kwargs={"log": lines.append, "stdin_stop": False, "max_seconds": 4}, daemon=True)
        t.start()
        time.sleep(1.0)
        self.assertTrue(self.pipeline()["listening"])
        with open(log, "a") as f:
            f.write("1797412380000 1 rescan 10.0.0.2:5000\n1797412380001 2 rescan 10.0.0.2:5000\n")
            f.write("1797412380002 3 auto-on 10.0.0.2:5000\n")
        t.join(8)
        self.assertFalse(t.is_alive())
        with open(marker) as f:
            runs = f.read().split()
        self.assertGreaterEqual(len(runs), 1)
        self.assertLessEqual(len(runs), 2)
        self.assertFalse(self.pipeline()["listening"])
        self.assertTrue(any("auto re-scan on" in s for s in lines), lines)


if __name__ == "__main__":
    unittest.main()
