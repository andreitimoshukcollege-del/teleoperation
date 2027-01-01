"""Tests of recon-run.sh second (just recon-second) and of keep_state for scan and rescan. The script itself runs, in a folder of its
own: the robot is a local folder with the real robot-link, the GPU machine a stand-in ssh with a home of its own, and the build, the
calibration and the second pass are a stand-in for its python. Standard library only.

    cd robot/recon && python3 -m unittest discover -s tests -p 'test_robot_link*.py'
"""

import fcntl
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
RECON = os.path.dirname(HERE)
sys.path[:0] = [HERE, RECON]

from teleop_recon import scan_file  # noqa: E402
from test_robot_link_pipeline import shell_var  # noqa: E402

SSH = '''#!/bin/bash
while [ $# -gt 0 ]; do case $1 in -o) shift 2 ;; -*) exit 1 ;; *) break ;; esac; done
shift; export HOME=$T/gpu; cd "$HOME"; exec bash -c "$*"
'''

# The GPU machine's python: each call is one line of $T/calls. A build writes built.tscan, the pass better.tscan; $KEEPS=no: no state.
PYTHON = '''#!/bin/bash
[ "$1" != -c ] || exec python3 "$@"
shift 2; verb=$1; shift; echo "$verb $*" >> "$T/calls"
while [ $# -gt 0 ]; do case $1 in --out) out=$2 ;; --keep-state) keep=$2 ;; --scan) scan=$2 ;; --json) json=$2 ;; --work) work=$2 ;; esac; shift; done
case $verb in
    calibrate) echo '{"pass": true}' > "$out" ;;
    build) cp "$T/built.tscan" "$out"; [ -z "$keep" ] || [ "$KEEPS" = no ] || echo state > "$keep" ;;
    second)
        [ -f shape_net/run_sam3d.py ] || { echo "no runner"; exit 1; }
        [ -f "$work/body" ] && echo "goes on with a body" >> "$T/calls"; mkdir -p "$work"; : > "$work/body"
        replaced=""
        case $SECOND in
            replaced) cp "$scan" "${scan%.tscan}.first.tscan"; cp "$T/better.tscan" "$scan"
                replaced='{"name": "cup", "gain": 0.25, "before": 0.5, "after": 0.75}' ;;
            nothing) ;;
            declined) echo '{"declined": "nobody knows where the arm stood", "doubted": [], "replaced": []}' > "$json"; exit 0 ;;
            *) echo '{"doubted": [], "replaced": []}' > "$json"; exit "$SECOND" ;;
        esac
        echo '{"doubted": [{"name": "cup", "score": 0.4}], "replaced": ['"$replaced"']}' > "$json" ;;
esac
'''

DECLINED = "no second pass: the arm camera's place isn't known for sure"
LAST = "20260102T000000Z-scan"
OLD = "20260101T000000Z-rescan"


class Machine:
    """A PC, a robot's folder with a delivered scan, and a GPU machine with two finished runs and a later one without a scan."""

    def __init__(self, state=True, recordings=True, kept=(), tied=9):
        self.t = t = tempfile.mkdtemp(prefix="second-")
        for d in ("bin", "pc", "robot", "gpu/net/env/bin", "gpu/py", "repo/core/RobotProfiles", "repo/robot/jetrover/urdf",
                  "repo/robot/recon/shape_net", "repo/robot/recon/teleop_recon/second", "still", "sweep",
                  "gpu/analysis/recon-runs/20260103T000000Z-scan/out"):
            os.makedirs(os.path.join(t, d))
        for n in ("recon-run.sh", "shape_net/run_sam3d.py", "teleop_recon/__init__.py", "teleop_recon/__main__.py",
                  "teleop_recon/recon_wire.py", "teleop_recon/robot_link.py", "teleop_recon/scan_file.py",
                  "teleop_recon/second/__init__.py", "teleop_recon/second/gate.py"):
            shutil.copy(os.path.join(RECON, n), os.path.join(t, "repo/robot/recon", n))
        with open(os.path.join(RECON, "teleop_recon/armplace.py")) as f:     # its number alone: the rest needs torch
            self.write("repo/robot/recon/teleop_recon/armplace.py", re.search(r"^LEAST = .*\n", f.read(), re.M).group())
        self.write("repo/core/RobotProfiles/jetrover.json", "{}")
        self.write("gpu/py/env.sh", "PATH=$T/gpu/py:$PATH\n")
        for n, text in (("bin/ssh", SSH), ("gpu/py/python", PYTHON), ("bin/just", "#!/bin/bash\nexit 1\n"),
                        ("bin/nvidia-smi", "#!/bin/bash\necho 30000\n"), ("gpu/net/env/bin/python", "#!/bin/bash\n")):
            self.write(n, text)
            os.chmod(self.path(n), 0o755)
        self.write("robot/current.tscan", "TSCN on offer")
        for name in (OLD, LAST):
            run = self.path("gpu/analysis/recon-runs", name)
            recs = [f"{run}/rec/still"] + ([f"{run}/rec/sweep"] if name == LAST else [])
            for d in (*(recs if recordings else ()), f"{run}/out", f"{run}/takes"):
                os.makedirs(d)
            self.write(f"{run}/out/calib.json", "{}")
            s = scan_file.golden_scan()
            s.environment = "bench"
            s.manifest = dict(recordings=recs, scores=dict(
                kept=dict(there=list(kept), moved=[], unseen=[]), arm_depth=dict(tied_to=dict(left=tied, right=0))), calibration=dict(
                path=f"{run}/out/calib.json", allowed_failed=True, build_notes=["calibrate exit 2: two's apart", "the build's own note"]))
            scan_file.save(f"{run}/out/scan.tscan", s)
            if state:
                self.write(f"{run}/out/scan.state", "state")
        for name in ("built", "better"):
            s.environment = name
            scan_file.save(self.path(name + ".tscan"), s)
        self.first = self.read(self.run_path("out/scan.tscan"))

    def __enter__(self):
        return self

    def __exit__(self, *_):
        shutil.rmtree(self.t, ignore_errors=True)

    def path(self, *p):
        return os.path.join(self.t, *p)

    def run_path(self, p, name=LAST):
        return self.path("gpu/analysis/recon-runs", name, p)

    def write(self, p, text):
        with open(self.path(p), "w") as f:
            f.write(text)

    def read(self, p):
        with open(self.path(p), "rb") as f:
            return f.read()

    def calls(self):
        """The stand-in python's calls so far, this machine's folder as T and a new run's name as NEW."""
        try:
            text = self.read("calls").decode()
        except OSError:
            return []
        os.remove(self.path("calls"))
        for n in os.listdir(self.path("gpu/analysis/recon-runs")):
            if not n.startswith("2026010"):
                text = text.replace(n, "NEW")
        return text.replace(self.t, "T").splitlines()

    def run(self, kind, *args, second="replaced", **env):
        e = {k: v for k, v in os.environ.items() if not k.startswith(("RECON_", "JETROVER", "GPU_"))}
        e.update(T=self.t, HOME=self.path("pc"), PATH=self.path("bin") + os.pathsep + e["PATH"], SECOND=second,
                 RECON_SESSION_DIR=self.path("session"), RECON_ROBOT_HOST="local:" + self.path("robot"), GPU_HOST="gpu", RECON_WARM="off",
                 RECON_PUSH_USB="false", RECON_GPU_ENV=self.path("gpu/py/env.sh"), RECON_SHAPE_NET="~/net", PYTHONDONTWRITEBYTECODE="1")
        e.update(env)
        p = subprocess.run(["bash", self.path("repo/robot/recon/recon-run.sh"), kind, *args], stdin=subprocess.DEVNULL,
                           capture_output=True, text=True, env=e, timeout=60)
        self.out = p.stdout + p.stderr
        return p.returncode

    def offered(self):
        return self.read("robot/current.tscan")

    def status(self):
        try:
            s = json.loads(self.read("robot/pipeline.json"))
        except OSError:
            return None
        return s["state"], s["text"]

    def local(self, name):
        runs = sorted(d for d in os.listdir(self.path("session/runs")) if d.endswith("-second"))
        return self.path("session/runs", runs[-1], name)


def second_call(name=LAST):
    r = f"T/gpu/analysis/recon-runs/{name}"
    return f"second --scan {r}/out/scan.tscan --state {r}/out/scan.state --net ~/net --work {r}/second/work --wait 300 --json {r}/out/second.json"


class Second(unittest.TestCase):
    maxDiff = None

    def test_a_replaced_thing_is_delivered_and_the_first_scan_can_come_back(self):
        with Machine() as m:
            self.assertEqual(m.run("second"), 0, m.out)
            self.assertEqual(m.calls(), [second_call()])
            self.assertEqual(m.offered(), m.read("better.tscan"))
            self.assertEqual(m.status()[0], "delivered")
            self.assertIn("doubted: cup (0.40)", m.out)
            self.assertIn("replaced: cup, gain 0.250 (0.500 -> 0.750)", m.out)
            self.assertEqual(m.read(m.run_path("out/scan.first.tscan")), m.first)
            self.assertFalse(os.path.exists(m.run_path("second/work")))
            first = m.local("scan.first.tscan")
            self.assertIn("just recon-deliver " + first, m.out)
            self.assertEqual(m.run("deliver", first), 0, m.out)
            self.assertEqual(m.offered(), m.first)

    def test_without_delivery_and_another_run(self):
        with Machine() as m:
            self.assertEqual(m.run("second", "deliver=false", "run=" + OLD, "net=" + m.path("pc/net")), 0, m.out)  # the PC's ~ is the GPU's
            self.assertEqual(m.calls(), [second_call(OLD)])
            self.assertEqual(m.offered(), b"TSCN on offer")
            self.assertEqual(m.read(m.local("scan.tscan")), m.read("better.tscan"))

    def test_whatever_else_comes_of_it_the_first_scan_stays(self):
        for second, rc, state, text in (("nothing", 0, "idle", "nothing replaced"), ("declined", 0, "idle", DECLINED),
                                        ("75", 75, "idle", "busy"),
                                        ("2", 2, "idle", "no second pass"), ("1", 1, "failed", "stays as it is")):
            with self.subTest(second), Machine() as m:
                self.assertEqual(m.run("second", second=second), rc, m.out)
                self.assertEqual(m.offered(), b"TSCN on offer")
                self.assertEqual(m.read(m.run_path("out/scan.tscan")), m.first)
                self.assertEqual(m.status()[0], state)
                self.assertIn(text, m.status()[1])
                self.assertFalse(os.path.exists(m.local("scan.tscan")))

    def test_a_second_call_goes_on_where_a_failed_one_stopped(self):
        with Machine() as m:
            self.assertEqual(m.run("second", second="1"), 1, m.out)
            self.assertEqual(m.run("second"), 0, m.out)
            self.assertEqual(m.calls(), [second_call(), second_call(), "goes on with a body"])
            self.assertEqual(m.run("second", second="2"), 2, m.out)  # what the pass says of a scan that had one
            self.assertEqual(m.offered(), m.read("better.tscan"))

    def test_without_a_state_the_scan_is_built_once_more(self):
        with Machine(state=False) as m:
            self.assertEqual(m.run("second"), 0, m.out)
            r = "T/gpu/analysis/recon-runs"
            self.assertEqual(m.calls(), [
                f"build --recording {r}/{LAST}/rec/still --recording {r}/{LAST}/rec/sweep --calib {r}/{LAST}/out/calib.json "
                f"--takes-root {r}/{LAST}/takes --environment bench --pair-dir {r}/pairs --allow-failed-calib "
                f"--calib-note calibrate exit 2: two's apart --out {r}/{LAST}/second/out/scan.tscan "
                f"--keep-state {r}/{LAST}/second/out/scan.state", second_call()])
            self.assertEqual(m.out.count("kept no state"), 1)
            self.assertEqual(m.read(m.run_path("out/scan.first.tscan")), m.read("built.tscan"))
            self.assertEqual(m.offered(), m.read("better.tscan"))

    def test_a_declined_scan_is_not_built_once_more(self):
        with Machine(state=False, tied=0) as m:
            self.assertEqual(m.run("second"), 0, m.out)
            self.assertEqual((m.calls(), m.status(), m.offered()), ([], ("idle", DECLINED), b"TSCN on offer"))
            self.assertIn("(left 0, right 0), so nothing says for sure where the arm stood", m.out)
            self.assertNotIn("built once more", m.out)
            self.assertEqual(m.read(m.run_path("out/scan.tscan")), m.first)
            self.assertFalse(os.path.exists(m.run_path("out/scan.first.tscan")))

    def test_the_reason_of_a_declined_pass_is_said(self):
        with Machine() as m:
            self.assertEqual(m.run("second", second="declined"), 0, m.out)
            self.assertIn("  nobody knows where the arm stood\n", m.out)
            self.assertEqual((m.calls(), m.status()[1]), ([second_call()], DECLINED))

    def test_a_run_that_cannot_have_a_second_pass(self):
        for how, text in ((dict(recordings=False), "gone from the GPU machine"), (dict(kept=["cup"]), "needs a full scan")):
            with self.subTest(text), Machine(state=False, **how) as m:
                self.assertEqual(m.run("second"), 2, m.out)
                self.assertIn(text, m.out)
                self.assertEqual((m.calls(), m.offered(), m.status()), ([], b"TSCN on offer", None))
        with Machine(state=False) as m:
            self.assertEqual(m.run("second", KEEPS="no"), 2, m.out)
            self.assertIn("a full scan is needed", m.out)
            self.assertEqual((len(m.calls()), m.read(m.run_path("out/scan.tscan")), m.status()[0]), (1, m.first, "idle"))

    def test_wrong_use_exits_2(self):
        with Machine() as m:
            for kind, args, env, text in (
                    ("second", [], dict(RECON_SHAPE_NET=""), "robot/recon/shape_net/README.md"), ("second", ["run=a b"], {}, "run is"),
                    ("second", ["keep_state=true"], {}, "keep_state"), ("scan", ["net=x"], {}, "net is"), ("rescan", ["run=x"], {}, "run is"),
                    ("rescan", ["keep_state=yes"], {}, "keep_state"), ("scan", [], dict(RECON_KEEP_STATE="yes"), "RECON_KEEP_STATE")):
                self.assertEqual(m.run(kind, *args, **env), 2, m.out)
                self.assertIn(text, m.out)
                self.assertFalse(os.path.exists(m.path("session")))
            for args, text in ((["net=~/nothing"], "shape_net/README.md"), (["run=nothing"], "no finished scan")):
                self.assertEqual(m.run("second", *args), 2, m.out)
                self.assertIn(text, m.out)
            self.assertEqual((m.calls(), m.status()), ([], None))

    def test_it_waits_for_no_other_run(self):
        with Machine() as m:
            os.makedirs(m.path("session"))
            with open(m.path("session/.run.lock"), "a") as f:
                fcntl.flock(f, fcntl.LOCK_EX)
                self.assertEqual(m.run("second"), 75, m.out)
            self.assertEqual((m.calls(), m.status()), ([], None))

    def test_the_pass_ends_with_the_connection(self):
        with Machine() as m:
            r = m.run_path("")[:-1]
            os.makedirs(r + "/second/code/robot/recon")
            m.write("gpu/py/python", '#!/bin/bash\ntrap \'echo stopped > "$T/calls"; exit 1\' TERM\necho on > "$T/calls"\nwhile :; do sleep 0.05; done\n')
            p = subprocess.Popen(["bash", "-c", shell_var("SECOND_SH")], stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, env=dict(
                os.environ, T=m.t, R=r, NET="x", WAIT_S="1", GENV=m.path("gpu/py/env.sh")))
            end = time.monotonic() + 20
            while not os.path.exists(m.path("calls")) and time.monotonic() < end:
                time.sleep(0.05)
            p.stdin.close()
            self.assertEqual(p.wait(20), 1)
            self.assertEqual(m.read("calls"), b"stopped\n")


class KeepState(unittest.TestCase):
    maxDiff = None
    R = "T/gpu/analysis/recon-runs/NEW"
    SCAN = (f"build --recording {R}/rec/still --recording {R}/rec/sweep --calib {R}/out/calib.json --takes-root {R}/takes "
            f"--environment lab --out {R}/out/scan.tscan --pair-dir T/gpu/analysis/recon-runs/pairs")
    RESCAN = f"build --recording {R}/rec/still --calib {R}/out/calib.json --environment lab --out {R}/out/scan.tscan --pair-dir T/gpu/analysis/recon-runs/pairs"

    def test_only_when_asked_for(self):
        keep = f" --keep-state {self.R}/out/scan.state"
        for args, env, more in (([], {}, ""), (["keep_state=true"], {}, keep), ([], dict(RECON_KEEP_STATE="true"), keep),
                                (["keep_state=false"], dict(RECON_KEEP_STATE="true"), "")):
            with self.subTest(args=args, env=env), Machine() as m:
                self.assertEqual(m.run("scan", "camera_mount=0,0,0,0", f"from={m.path('still')},{m.path('sweep')}", *args, **env), 0, m.out)
                self.assertEqual(m.calls()[1:], [self.SCAN + more])
            with self.subTest("rescan", args=args, env=env), Machine() as m:
                m.write("calib.json", '{"pass": true}')
                self.assertEqual(m.run("rescan", f"from={m.path('still')}", f"calib={m.path('calib.json')}", *args, **env), 0, m.out)
                self.assertEqual(m.calls(), [self.RESCAN + more])


if __name__ == "__main__":
    unittest.main()
