"""Tests of recon-run.sh scan's option arm_depth (the arm camera's depth map recorded during the sweep). The script itself
runs, in a folder of its own with stand-ins for just, ssh and the robot-link calls, from the approval to the calibration
(which has no Python there: the run ends with that failure), and every just call and status is recorded. Standard library
only.

    cd robot/recon && python3 -m unittest discover -s tests -p 'test_robot_link*.py'
"""

import glob
import os
import re
import shutil
import subprocess
import sys
import tempfile
import textwrap
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
RUN_SH = os.path.join(os.path.dirname(HERE), "recon-run.sh")

# record <root> <label> <seconds> <front frames, or none>: a recording's folder as the recorder leaves it; prints its path.
RECORD = '''#!/bin/bash
d=$1/20260101T000000Z-$2; mkdir -p "$d"/{left,right}/depth
f=""; if [ "$4" != none ]; then mkdir -p "$d"/front/{depth,ir}; : > "$d/front/depth/000001.png"; : > "$d/front/ir/000001.png"
    f=", \\"front\\": {\\"kind\\": \\"dabai\\", \\"streams\\": {\\"depth\\": {\\"written\\": $4}}}"; fi
c='{"kind": "femto-bolt", "streams": {"depth": {"written": 500}}}'
echo "{\\"seconds\\": $3, \\"fps\\": 5, \\"cameras\\": {\\"left\\": $c, \\"right\\": $c$f}}" > "$d/summary.json"
echo "$d"
'''

JUST = '''#!/bin/bash
case $1 in femto-record) echo "just $* usbfs=${FEMTO_USBFS_MB:-}" >> "$T/log" ;; *) echo "just $*" >> "$T/log" ;; esac
case $1 in
    scan-preview) mkdir -p recordings/scan; : > recordings/scan/preview.svg ;;
    scan-take) mkdir -p "$T/robot/scenarios/recon-scan/1-take1"; : > "$T/robot/scenarios/recon-scan/1-take1/robothost.jlog" ;;
    femto-record)
        front=none; [ "$8" = false ] || front=$FRONT
        [ "$front" != refused ] || { echo "refusing to record: 1 camera(s) named in --labels missing"; exit 5; }
        echo "[left] started"; echo "[right] started"; [ "$8" = false ] || echo "[front] started"
        record recordings/depth "$2" "$3" "$front" > /dev/null; [ "$2" != scan-still ] || : > "$T/still-ended" ;;
esac
'''

# The robot's and the GPU machine's commands run here, each with a home of its own; femtod's are answered from $FEMTOD_UP and a record of their own.
SSH = '''#!/bin/bash
while [ $# -gt 0 ]; do case $1 in -o) shift 2 ;; -*) exit 1 ;; *) break ;; esac; done
h=${1#*@}; shift; export HOME=$T/$h
echo "$h: $*" >> "$T/ssh.log"
case "$*" in
    *femtoctl.py\\ status) exit "$FEMTOD_UP" ;;
    *femtoctl.py\\ record\\ *) set -- ${*#*record }; echo "{\\"ok\\": true, \\"dir\\": \\"$(record "$T/robot/depth" "$1" "$3" none)\\"}" ;;
    python3\\ -*) cat > /dev/null ;;
    *) [[ "$*" == *scan-still* ]] && : > "$T/still-ended"; exec bash -c "$*" ;;
esac
'''

# The joint observer ends once the still has ended (its table must cover the still).
PYTHON = '''#!/bin/bash
[ "$1 $2 $3" = "-m teleop_recon robot-link" ] || exec "$REAL_PYTHON" "$@"
case $4 in
    robothost) echo false ;;
    observe) i=0; until [ -e "$T/still-ended" ] || [ $i -ge 400 ]; do sleep 0.05; i=$((i + 1)); done
        printf 'joint observer\\n 1 yes 0.1 0.1 0.1\\n' > "$8" ;;
esac
'''

STILL_TEXT = "status scanning None recording the scene (Femtos): keep it still 530"
SWEEP_TEXT = "status scanning None the arm sweeps the wrist camera: keep clear 510"
SAVE_TEXT = "status scanning None saving the recordings 400"
STILL_REC = "just femto-record scan-still 20 5 5 false wfov_binned false usbfs="
SWEEP_REC = "just femto-record scan-sweep 110 5 5 false wfov_binned false usbfs="
DEPTH_REC = "just femto-record scan-sweep 110 5 5 false wfov_binned depth usbfs=128"
TAKE = "just scan-take recon-scan scan 0.4 300 15 0.36,0 0,0,0,0"
BEFORE = ["just scan-preview scan 0.4 300 15 0.36,0 0,0,0,0 recordings/scan/preview.svg",
          "status scanning None parking the arm out of the cameras' view 40 --arm-moves --no-calibration-ready",
          "just robot-on", "just robot-off"]
VI = " --video-interrupted"


class Run:
    """One run of the script at `script` (this checkout's), its records read before its folder goes."""

    def __init__(self, *args, femtod=True, front="500", kind="scan", env=None, script=RUN_SH):
        t = tempfile.mkdtemp(prefix="armdepth-")
        try:
            repo = os.path.join(t, "repo")
            for d in ("bin", "pc", "robot", "gpu", "repo/robot/recon/teleop_recon", "repo/robot/jetrover/urdf",
                      "repo/core/RobotProfiles", "robot/scenarios/recon-scan", "gpu/envs/teleop-recon/bin"):
                os.makedirs(os.path.join(t, d))
            open(os.path.join(repo, "core/RobotProfiles/jetrover.json"), "w").close()
            # An environment without a Python: the scan asks for it before its question.
            open(os.path.join(t, "gpu/envs/teleop-recon/bin/activate"), "w").close()
            for n in ("femtod_job.py", "rescan_still.py"):
                open(os.path.join(repo, "robot/recon", n), "w").close()
            with open(script) as f:
                s = f.read()
            # Statuses go out from a writer that sends the newest only: they are recorded where they are asked for.
            s, k = re.subn(r"^st\(\) \{", 'st() { echo "status $*" >> "$T/log"; return 0', s, flags=re.M)
            assert k == 1
            with open(os.path.join(repo, "robot/recon/recon-run.sh"), "w") as f:
                f.write(s)
            for n, text in (("record", RECORD), ("just", JUST), ("ssh", SSH), ("python3", PYTHON),
                            ("sleep", "#!/bin/bash\nexec /bin/sleep 0.05\n"), ("nvidia-smi", "#!/bin/bash\necho 20000\n")):
                with open(os.path.join(t, "bin", n), "w") as f:
                    f.write(text)
                os.chmod(os.path.join(t, "bin", n), 0o755)
            e = {k: v for k, v in os.environ.items() if not k.startswith(("RECON_", "FEMTO", "JETROVER", "GPU_"))}
            e.update(T=t, HOME=os.path.join(t, "pc"), PATH=os.path.join(t, "bin") + os.pathsep + e["PATH"], FRONT=front,
                     FEMTOD_UP="0" if femtod else "2", REAL_PYTHON=sys.executable, RECON_SESSION_DIR=os.path.join(t, "session"),
                     RECON_ROBOT_HOST="x@robot", GPU_HOST="gpu", RECON_WARM="off",
                     RECON_ROBOT_SCENARIOS=os.path.join(t, "robot/scenarios"), **(env or {}))
            extra = ["camera_mount=0,0,0,0"] if kind == "scan" else []
            p = subprocess.run(["bash", os.path.join(repo, "robot/recon/recon-run.sh"), kind, *extra, *args], input="yes\n",
                               capture_output=True, text=True, env=e, timeout=60)
            self.rc, self.out = p.returncode, p.stdout + p.stderr
            self.log = self.read(t, "log")
            self.ssh = [re.sub(r"\d{8}T\d{6}Z-scan(?=\W)", "RUN", ln).replace(t, "T") for ln in self.read(t, "ssh.log")]
            self.gpu = sorted(re.sub(r".*/rec/[^/]*-(scan-\w+)", r"\1", p) for p in
                              glob.glob(os.path.join(t, "gpu/analysis/recon-runs/*/rec/*/*/*/*")))
        finally:
            shutil.rmtree(t, ignore_errors=True)

    @staticmethod
    def read(t, name):
        try:
            with open(os.path.join(t, name)) as f:
                return f.read().splitlines()
        except OSError:
            return []

    def capture(self):
        """The calls and statuses up to the copy to the GPU machine."""
        i = next((i for i, ln in enumerate(self.log) if ln.startswith("status copying")), None)
        assert i is not None, "the scan did not get past its capture:\n" + self.out
        return self.log[:i]

    def notes(self):
        return [ln for ln in self.out.splitlines() if ln.startswith("note: ")]


class ArmDepth(unittest.TestCase):
    maxDiff = None

    def test_without_it_femtod_records_both(self):
        r = Run()
        self.assertEqual(r.capture(), BEFORE + [STILL_TEXT + " --no-calibration-ready", SWEEP_TEXT + " --arm-moves", TAKE, SAVE_TEXT])
        self.assertEqual([ln.split(" record ")[1] for ln in r.ssh if "femtoctl.py record" in ln],
                         ["scan-still --seconds 20 --out-fps 5", "scan-sweep --seconds 110 --out-fps 5"])
        self.assertEqual(r.notes(), [])

    def test_without_it_and_without_femtod_femto_record_takes_the_femtos_alone(self):
        r = Run("arm_depth=false", femtod=False, env={"RECON_ARM_DEPTH": "true"})  # the argument wins
        self.assertEqual(r.capture(), BEFORE + [STILL_TEXT + VI + " --no-calibration-ready", STILL_REC,
                                                SWEEP_TEXT + VI + " --arm-moves", SWEEP_REC, TAKE, SAVE_TEXT + VI])
        self.assertEqual(r.notes(), [])

    def test_with_it_the_still_stays_femtods_and_the_sweep_records_the_arms_depth(self):
        r = Run("arm_depth=true")
        self.assertEqual(r.capture(), BEFORE + [STILL_TEXT + " --no-calibration-ready", SWEEP_TEXT + VI + " --arm-moves",
                                                DEPTH_REC, TAKE, SAVE_TEXT + VI])
        self.assertEqual([ln.split(" record ")[1] for ln in r.ssh if "femtoctl.py record" in ln],
                         ["scan-still --seconds 20 --out-fps 5"])
        self.assertEqual(r.notes(), [])
        self.assertIn("scan-sweep/front/depth/000001.png", r.gpu)
        self.assertNotIn("scan-sweep/front/ir", "\n".join(r.gpu))
        self.assertIn("status calibrating", "\n".join(r.log))

    def test_from_the_environment_without_femtod_and_with_too_few_frames(self):
        r = Run(femtod=False, front="100", env={"RECON_ARM_DEPTH": "true", "FEMTO_USBFS_MB": "64"})
        self.assertEqual(r.capture(), BEFORE + [STILL_TEXT + VI + " --no-calibration-ready", STILL_REC + "64",
                                                SWEEP_TEXT + VI + " --arm-moves", DEPTH_REC.replace("128", "64"), TAKE, SAVE_TEXT + VI])
        self.assertEqual(len(r.notes()), 1, r.out)
        self.assertIn("nearly missing in the sweep (100 of about 550 frames)", r.notes()[0])
        self.assertIn("status calibrating", "\n".join(r.log))

    def test_a_sweep_without_the_arms_depth_is_a_note(self):
        r = Run("arm_depth=true", front="none")
        self.capture_and_one_note(r, "is missing in the sweep (0 of about 550 frames)")

    def test_an_arm_camera_that_cannot_start_leaves_the_sweep_to_the_femtos(self):
        r = Run("arm_depth=true", front="refused")
        self.capture_and_one_note(r, "did not start")
        self.assertEqual(r.log[-7:-2], [DEPTH_REC, SWEEP_REC, TAKE, SAVE_TEXT + VI,
                                        "status copying None copying the recordings to the GPU machine 360"])

    def capture_and_one_note(self, r, text):
        r.capture()
        self.assertEqual(len(r.notes()), 1, r.out)
        self.assertIn(text, r.notes()[0])
        self.assertIn("status calibrating", "\n".join(r.log))

    def test_wrong_arguments_exit_2_before_anything_runs(self):
        for kind, args, env in (("rescan", ["arm_depth=true"], {}), ("scan", ["arm_depth=maybe"], {}),
                                ("scan", ["arm_depth="], {}), ("scan", [], {"RECON_ARM_DEPTH": "maybe"})):
            r = Run(*args, kind=kind, env=env)
            self.assertEqual((r.rc, r.log, r.ssh), (2, [], []), r.out)
            self.assertIn("arm_depth" if args else "RECON_ARM_DEPTH", r.out)

    def test_the_sessions_default_does_not_stop_a_rescan(self):
        r = Run(kind="rescan", env={"RECON_ARM_DEPTH": "true"})
        self.assertEqual(r.rc, 1, r.out)  # no session calibration here: it got past its arguments
        self.assertIn("no session calibration", r.out)


if __name__ == "__main__":
    unittest.main()
