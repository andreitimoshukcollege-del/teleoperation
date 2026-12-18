"""Tests of the re-scan's still on the robot through femtod (robot/recon/rescan_still.py, docs/recon-scan-delivery.md
section 8), with a fake femtoctl and a fake robothost.json. Standard library only.

    cd robot/recon && python3 -m unittest discover -s tests -p 'test_robot_link*.py'
"""

import io
import json
import os
import subprocess
import sys
import tarfile
import tempfile
import textwrap
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
RECON = os.path.dirname(HERE)
sys.path.insert(0, RECON)

import rescan_still as rs  # noqa: E402
from teleop_recon import robot_link as rl  # noqa: E402

# A fake femtoctl in femtod's streaming order (docs/femtod-protocol.md section 8): the accepted line (with the folder) on
# stderr, the tar on stdout while the frames are captured, the done line on stderr just before the stream closes; every
# JSON line on stderr. Its behaviour comes from FAKE_* environment variables: FAKE_MODE ok, down (exit 2, nothing written),
# fail (refused: exit 1, nothing written), midfail (the stream breaks after it began: a block no tar header parses, the
# failed line, exit 1), old (a femtoctl from before streaming: no dir, done first, then the whole tar); FAKE_CAPTURE_S;
# FAKE_NO_DONE=1.
FAKE = textwrap.dedent('''
    import io, json, os, sys, tarfile, time
    a = sys.argv[1:]
    with open(os.environ["FAKE_ARGS"], "w") as f:
        json.dump(a, f)
    mode = os.environ.get("FAKE_MODE", "ok")
    def err(d):
        sys.stderr.write(json.dumps(d) + "\\n"); sys.stderr.flush()
    if mode == "down":
        sys.stderr.write("femtod does not answer\\n"); sys.exit(2)
    if mode == "fail":
        err({"ok": False, "event": "failed", "error": "no_camera"}); sys.exit(1)
    name = "20261217T120000Z-rescan-still"
    acc = {"ok": True, "event": "accepted", "job": "still", "frames": 4, "pre_frames": 1, "wait_s": 0.6}
    if mode != "old":
        acc["dir"] = "/dev/shm/femtod/" + name
    err(acc)
    cap = float(os.environ.get("FAKE_CAPTURE_S", "0.2"))
    def member(i, cam):
        data = os.urandom(3000)
        b = io.BytesIO()
        info = tarfile.TarInfo("%s/%s/depth/%06d.png" % (name, cam, i)); info.size = len(data)
        b.write(info.tobuf(tarfile.USTAR_FORMAT)); b.write(data); b.write(b"\\0" * (-len(data) % 512))
        return b.getvalue()
    folder = tarfile.TarInfo(name); folder.type = tarfile.DIRTYPE; folder.mode = 0o755
    out = sys.stdout.buffer
    t0 = time.monotonic()
    def done():
        t1 = time.monotonic()
        if os.environ.get("FAKE_NO_DONE") != "1":
            err({"ok": True, "event": "done", "job": "still", "dir": "/dev/shm/femtod/" + name,
                 "cameras": {c: {"frames": 4, "pre_frames": 1, "first_mono_ns": int(t0 * 1e9) - 200000000, "last_mono_ns": int(t1 * 1e9)}
                             for c in ("left", "right")}, "capture_s": round(t1 - t0, 3), "write_s": 0.05})
    if mode == "old":
        time.sleep(cap); done()
        out.write(folder.tobuf(tarfile.USTAR_FORMAT) + b"".join(member(i, c) for c in ("left", "right") for i in range(3)) + b"\\0" * 1024)
        out.flush(); sys.exit(0)
    out.write(folder.tobuf(tarfile.USTAR_FORMAT)); out.flush()
    for i in range(3):
        time.sleep(cap / 3)
        out.write(member(i, "left") + member(i, "right")); out.flush()
        if mode == "midfail" and i == 0:
            out.write(b"femtoctl: the still failed; " + b"x" * 484); out.flush()
            err({"ok": False, "event": "failed", "error": "camera_lost"}); sys.exit(1)
    done()
    time.sleep(0.01)
    out.write(b"\\0" * 1024); out.flush()
''')


def arm_block(idle_since, last_sample, moved=False):
    return {"idle_since_mono_s": idle_since, "last_sample_mono_s": last_sample, "threshold_rad": 0.0175,
            "motors": [{"motor": m, "sensed": True, "last": 0.1 * m, "min": 0.1 * m - 0.002, "max": 0.1 * m + 0.002}
                       for m in (1, 2, 3, 4, 5, 10)]}


class Pure(unittest.TestCase):
    def test_pre_is_the_idle_time_less_the_margin_and_never_more_than_asked(self):
        now = 100.0
        self.assertEqual(rs.effective_pre(arm_block(90.0, 99.9), 2.0, 0.3, now), 2.0)
        self.assertEqual(rs.effective_pre(arm_block(99.0, 99.9), 2.0, 0.3, now), 0.6)
        self.assertEqual(rs.effective_pre(arm_block(99.8, 99.9), 2.0, 0.3, now), 0.0)

    def test_pre_is_zero_without_a_fresh_block_or_when_not_asked(self):
        self.assertEqual(rs.effective_pre(None, 2.0, 0.3, 100.0), 0.0)
        self.assertEqual(rs.effective_pre(arm_block(10.0, 97.0), 2.0, 0.3, 100.0), 0.0)

    def test_a_block_two_heartbeats_old_still_counts(self):
        # RobotHost composes the block and writes the file once a second each: up to ~2 s old on a healthy host.
        self.assertEqual(rs.effective_pre(arm_block(10.0, 98.1), 2.0, 0.3, 100.0), 2.0)
        self.assertEqual(rs.effective_pre(arm_block(10.0, 99.9), 0.0, 0.3, 100.0), 0.0)

    def test_post_check_needs_idle_from_the_span_start_and_a_sample_past_its_end(self):
        self.assertIsNone(rs.post_check(arm_block(50.0, 61.0), 55.0, 60.0, 0.3))
        self.assertIn("moved", rs.post_check(arm_block(57.0, 61.0), 55.0, 60.0, 0.3))
        self.assertIn("no joint sample", rs.post_check(arm_block(50.0, 60.1), 55.0, 60.0, 0.3))
        self.assertEqual(rs.post_check(None, 55.0, 60.0, 0.3), "no arm block")

    def test_the_joints_table_is_joint_probes_layout(self):
        lines = rs.joints_table(arm_block(50.0, 61.0), 10.0).splitlines()
        self.assertEqual(lines[1], " motor   sensed      last       min       max")
        self.assertEqual(len(lines), 2 + 6)
        motor, sensed, last, lo, hi = lines[2].split()
        self.assertEqual((motor, sensed), ("1", "yes"))
        self.assertAlmostEqual(float(hi) - float(lo), 0.004, places=4)

    def test_the_top_name_comes_from_the_first_member_even_behind_a_pax_header(self):
        buf = io.BytesIO()
        with tarfile.open(fileobj=buf, mode="w", format=tarfile.PAX_FORMAT) as t:
            info = tarfile.TarInfo("20261217T1Z-rescan-still/" + "x" * 120 + ".png")
            info.size = 1
            t.addfile(info, io.BytesIO(b"a"))
        top = rs.TopName()
        data = buf.getvalue()
        for i in range(0, len(data), 100):
            top.feed(data[i:i + 100])
        self.assertEqual(top.name, "20261217T1Z-rescan-still")


class Wrapper(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        d = self.tmp.name
        self.femtoctl = os.path.join(d, "femtoctl.py")
        with open(self.femtoctl, "w") as f:
            f.write(FAKE)
        self.recon = os.path.join(d, "recon")
        os.mkdir(self.recon)
        self.args_file = os.path.join(d, "args.json")

    def tearDown(self):
        self.tmp.cleanup()

    def write_arm(self, block):
        with open(os.path.join(self.recon, "robothost.json"), "w") as f:
            json.dump({"v": 1, "arm": block}, f)

    def run_wrapper(self, *extra, env=None, keep_fresh=None):
        e = dict(os.environ, FAKE_ARGS=self.args_file, **(env or {}))
        cmd = [sys.executable, os.path.join(RECON, "rescan_still.py"), "--femtoctl", self.femtoctl, "--recon-dir", self.recon,
               "--frames", "4", "--lag-s", "0.05"] + list(extra)
        p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, env=e)
        if keep_fresh is not None:  # RobotHost's heartbeat: a fresh block while the wrapper runs
            while p.poll() is None:
                self.write_arm(keep_fresh(time.monotonic()))
                time.sleep(0.05)
        out, err = p.communicate(timeout=30)
        return p.returncode, out, err.decode()

    def femtoctl_args(self):
        with open(self.args_file) as f:
            return json.load(f)

    def extract(self, out):
        names = {}
        with tarfile.open(fileobj=io.BytesIO(out), mode="r:", ignore_zeros=True) as t:
            for m in t:
                names[m.name] = t.extractfile(m).read() if m.isfile() else None
        return names

    def test_a_still_arm_streams_the_still_then_its_joints(self):
        rc, out, err = self.run_wrapper("--pre-max-s", "2", keep_fresh=lambda now: arm_block(now - 30.0, now))
        self.assertEqual(rc, 0, err)
        names = self.extract(out)
        self.assertIn("20261217T120000Z-rescan-still/left/depth/000000.png", names)
        joints = names["20261217T120000Z-rescan-still/joints.txt"].decode()
        self.assertIn(" motor   sensed      last       min       max", joints)
        self.assertIn("rescan-still: accepted wait_s=0.6", err)
        self.assertIn("rescan-still: captured", err)
        self.assertIn("rescan-still: done still=20261217T120000Z-rescan-still", err)
        args = self.femtoctl_args()
        self.assertEqual(args[:2], ["still", "rescan-still"])
        self.assertEqual(args[args.index("--pre-max-s") + 1], "2")
        self.assertEqual(args[args.index("--dir") + 1], "/dev/shm/femtod")
        self.assertIn("--tar", args)

    def test_the_arm_moving_during_the_still_exits_3(self):
        start = time.monotonic()
        rc, out, err = self.run_wrapper(keep_fresh=lambda now: arm_block(start + 0.1 if now > start + 0.1 else start - 10, now))
        self.assertEqual(rc, 3, err)
        self.assertIn("arm_moved", err)

    def test_no_arm_block_exits_4_before_starting_femtoctl(self):
        with open(os.path.join(self.recon, "robothost.json"), "w") as f:
            json.dump({"v": 1, "subscribed": False}, f)
        rc, out, err = self.run_wrapper()
        self.assertEqual(rc, 4)
        self.assertEqual(out, b"")
        self.assertFalse(os.path.exists(self.args_file))

    def test_a_stale_block_exits_4(self):
        self.write_arm(arm_block(time.monotonic() - 30, time.monotonic() - 5))
        rc, _, err = self.run_wrapper()
        self.assertEqual(rc, 4, err)

    def test_femtod_down_exits_2_with_nothing_on_stdout(self):
        rc, out, err = self.run_wrapper("--no-arm-check", env={"FAKE_MODE": "down"})
        self.assertEqual(rc, 2, err)
        self.assertEqual(out, b"")

    def test_no_femtoctl_exits_2(self):
        os.remove(self.femtoctl)
        rc, out, _ = self.run_wrapper("--no-arm-check")
        self.assertEqual((rc, out), (2, b""))

    def test_a_failed_still_exits_1(self):
        rc, _, err = self.run_wrapper("--no-arm-check", env={"FAKE_MODE": "fail"})
        self.assertEqual(rc, 1, err)
        self.assertIn("error=no_camera", err)

    def test_without_the_arm_check_the_still_has_no_joints_member(self):
        rc, out, err = self.run_wrapper("--no-arm-check")
        self.assertEqual(rc, 0, err)
        self.assertFalse(any(n.endswith("joints.txt") for n in self.extract(out)))
        args = self.femtoctl_args()
        self.assertEqual(args[args.index("--pre-max-s") + 1], "0")

    def test_without_a_done_line_the_name_comes_from_the_tar(self):
        rc, out, err = self.run_wrapper(env={"FAKE_NO_DONE": "1"}, keep_fresh=lambda now: arm_block(now - 30.0, now))
        self.assertEqual(rc, 0, err)
        self.assertIn("20261217T120000Z-rescan-still/joints.txt", self.extract(out))

    def events(self, err):
        """rescan-still's report words in order, with their key=value pairs."""
        out = []
        for line in err.splitlines():
            if line.startswith("rescan-still: "):
                w = line.split()
                out.append((w[1], dict(kv.split("=", 1) for kv in w[2:] if "=" in kv)))
        return out

    def test_captured_comes_with_femtods_done_line_not_with_the_first_byte(self):
        rc, out, err = self.run_wrapper(env={"FAKE_CAPTURE_S": "0.6"}, keep_fresh=lambda now: arm_block(now - 30.0, now))
        self.assertEqual(rc, 0, err)
        ev = self.events(err)
        words = [w for w, _ in ev]
        self.assertLess(words.index("streaming"), words.index("captured"), err)
        self.assertLess(words.index("captured"), words.index("done"), err)
        kv = dict(ev)
        self.assertLess(float(kv["streaming"]["after_s"]), 0.3, err)        # the stream began during the capture
        self.assertGreaterEqual(float(kv["captured"]["capture_s"]), 0.55, err)  # captured waited for the done line
        self.assertLess(float(kv["done"]["tail_s"]), 0.3, err)             # the stream ended just after the capture
        self.assertGreaterEqual(float(kv["done"]["stream_s"]), 0.55, err)

    def test_a_femtoctl_that_tars_after_done_still_reports_in_order(self):
        rc, out, err = self.run_wrapper(env={"FAKE_MODE": "old"}, keep_fresh=lambda now: arm_block(now - 30.0, now))
        self.assertEqual(rc, 0, err)
        words = [w for w, _ in self.events(err)]
        self.assertEqual([w for w in words if w in ("captured", "streaming", "done")], ["captured", "streaming", "done"], err)
        self.assertIn("20261217T120000Z-rescan-still/joints.txt", self.extract(out))

    def test_without_a_done_line_the_arm_check_runs_to_the_streams_end(self):
        # The feedback stops 0.15 s into a 0.6 s capture whose tar began at once: a check that ended at the first byte
        # would pass; it must end at the stream's end and find no sample there (exit 5).
        t0 = time.monotonic()
        rc, out, err = self.run_wrapper("--lag-s", "0.02", env={"FAKE_NO_DONE": "1", "FAKE_CAPTURE_S": "0.6"},
                                        keep_fresh=lambda now: arm_block(t0 - 30.0, min(now, t0 + 0.15)))
        self.assertEqual(rc, 5, err)
        self.assertIn("no_joints", err)
        self.assertIn("rescan-still: captured", err)   # the stream's end stands in for the missing done line

    def test_a_stream_that_breaks_exits_1_naming_the_still(self):
        rc, out, err = self.run_wrapper("--no-arm-check", env={"FAKE_MODE": "midfail"})
        self.assertEqual(rc, 1, err)
        self.assertGreater(len(out), 0)                 # part of the tar went out before the break
        ev = dict(self.events(err))
        self.assertEqual(ev["error"]["still"], "20261217T120000Z-rescan-still", err)
        self.assertEqual(ev["error"]["error"], "camera_lost", err)
        self.assertNotIn("done", ev)
        self.assertNotIn("captured", ev)
        # Python's tarfile reads the broken stream as a quiet end: why the exit code, not a tar reader, is the verdict.
        self.assertIn("20261217T120000Z-rescan-still/left/depth/000000.png", self.extract(out))

    def test_a_refused_still_names_no_still(self):
        rc, out, err = self.run_wrapper("--no-arm-check", env={"FAKE_MODE": "fail"})
        self.assertEqual((rc, out), (1, b""), err)
        self.assertNotIn("still", dict(self.events(err))["error"])

    def test_feedback_stopping_after_the_request_exits_5(self):
        t0 = time.monotonic()
        self.write_arm(arm_block(t0 - 30, t0))
        rc, out, err = self.run_wrapper("--lag-s", "0.05", env={"FAKE_CAPTURE_S": "0.3"})
        self.assertEqual(rc, 5, err)
        self.assertIn("no_joints", err)


class SshOptions(unittest.TestCase):
    def test_recon_ssh_opts_go_before_the_target(self):
        old = os.environ.get("RECON_SSH_OPTS")
        os.environ["RECON_SSH_OPTS"] = "-o ControlPath=/tmp/x-robot -o ControlMaster=no"
        try:
            argv = rl.Link("10.0.0.2")._argv("true")
        finally:
            if old is None:
                del os.environ["RECON_SSH_OPTS"]
            else:
                os.environ["RECON_SSH_OPTS"] = old
        self.assertEqual(argv[:5], ["ssh", "-o", "ControlPath=/tmp/x-robot", "-o", "ControlMaster=no"])
        self.assertEqual(argv[-2:], ["jetson@10.0.0.2", "true"])


if __name__ == "__main__":
    unittest.main()
