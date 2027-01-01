"""Tests of what recon-run.sh says around the arm's motion in a full scan: a missing build environment before the question that
starts it, and where the arm was left when the scan ends early. The script's own pieces run with stand-ins for just, ssh and the robot. Standard library only.

    cd robot/recon && python3 -m unittest discover -s tests -p 'test_robot_link*.py'
"""

import os
import re
import subprocess
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
with open(os.path.join(os.path.dirname(HERE), "recon-run.sh"), encoding="utf-8") as _f:
    TEXT = _f.read()

QUESTION = "Approve this plan and start the scan? Type yes: "
HINT = "just recon-setup gpu (or RECON_GPU_ENV=<file to source>)"


def piece(start, end):
    """The script's own text from the line that begins with start up to the line that begins with end."""
    a = re.search("^" + re.escape(start), TEXT, re.M).start()
    return TEXT[a:a + re.search("^" + re.escape(end), TEXT[a:], re.M).start()]


def run(lines, answer="", **env):
    """(exit code, output) of the lines in an empty folder $T, with `answer` typed."""
    with tempfile.TemporaryDirectory(prefix="ask-") as t:
        os.makedirs(os.path.join(t, "home", "envs", "teleop-recon", "bin"))
        os.makedirs(os.path.join(t, "recordings", "scan"))
        p = subprocess.run(["bash", "-c", "\n".join(["set -uo pipefail"] + lines)], input=answer, capture_output=True, text=True,
                           env=dict(os.environ, T=t, **env), cwd=t, timeout=60)
        return p.returncode, p.stdout + p.stderr


class BuildEnvironment(unittest.TestCase):
    """The plan and its question, up to the wait for the headset app: nothing has moved yet."""

    def ask(self, genv="", there="", gpu='(cd "$T/home" && HOME=$T/home bash -c "$*"; rc=$?; cat > /dev/null; exit $rc)'):
        return run(['q() { printf "%q" "$1"; }; stage() { :; }; report() { :; }; just() { : > recordings/scan/preview.svg; }',
                    'fail() { echo "FAILED: $1: $2"; exit 1; }; gpu() { ' + gpu + '; }',
                    'LRUN=$T SPEED=0.4 SECONDS_=300 OBJ_CM=15 MOUNT=m PARK=true GENV=' + genv,
                    '[ -z "%s" ] || : > "$T/home/%s"' % (there, there),
                    piece("CARD_SH=", "CARD_ABS_SH="), piece("    # 1. The plan", "    # 2. D1"), "echo APPROVED"], answer="yes\n")

    def test_with_its_environment_the_scan_asks_as_before(self):
        for kw in (dict(there="envs/teleop-recon/bin/activate"), dict(genv="env.sh", there="env.sh")):
            rc, out = self.ask(**kw)
            self.assertEqual(rc, 0, out)
            self.assertIn(QUESTION, out)
            self.assertIn("APPROVED", out)  # the answer is still there: ssh has not read it

    def test_without_it_the_scan_stops_before_the_question(self):
        for kw in (dict(), dict(genv="env.sh", there="envs/teleop-recon/bin/activate")):
            rc, out = self.ask(**kw)
            self.assertEqual(rc, 1, out)
            self.assertIn(HINT, out)
            self.assertIn("FAILED: BuildFailed: no build environment on the GPU machine", out)
            self.assertNotIn(QUESTION, out)

    def test_a_gpu_machine_that_does_not_answer_stops_it_too(self):
        rc, out = self.ask(gpu="return 255")
        self.assertEqual(rc, 1, out)
        self.assertIn("FAILED: Other: the GPU machine is not reachable", out)
        self.assertNotIn(QUESTION, out)


HOLDING, PARKING, RELAXED = "  holding: torque on", "  parking: 40 deg to the rest pose (Ctrl+C ...)", "  relaxed: at the rest pose, torque off"
MOVES, HOME = "[joint-drive] the arm moves in 3 s. Press Enter to stop it where it is.", "[joint-drive] done: the arm is back at home."
UNMOVED = "joint-drive: stopped by hand before anything moved."
LEFT, WATCH = "THE ARM IS NOT AT HOME: it stands where it stopped, with its torque on. just robot-off parks it (it moves).", "may still be moving"


class ArmLeft(unittest.TestCase):
    """The script's own end (cleanup, fail and the trap) after arm-power and joint-drive printed `said`."""

    def end(self, said, how="fail CaptureFailed x"):
        rc, out = run(['exec 2>&1; LRUN=$T; kind=scan; exec 9> "$T/lock"; printf "%s\\r\\n" "$SAID" | tr "|" "\\n" > "$LRUN/run.log"',
                       "sleep 60 > /dev/null 2>&1 & TEE_PID=$!; st() { :; }; st_flush() { :; }; report() { echo report; }",
                       piece("CM=", "# Old runs go"), piece("fail() {", "# ---- the GPU machine"),
                       # the log's tee ends with the script's output: the stand-in is ended for it
                       'wait_for() { kill "$1"; }', how], SAID="|".join(said))
        return rc, out.splitlines()

    def test_an_arm_left_standing_is_the_last_line(self):
        for said in ([HOLDING, PARKING, "  holding: the servo board is silent"], [HOLDING, PARKING],
                     [HOLDING, PARKING, RELAXED, HOLDING, MOVES], [HOLDING, MOVES],
                     [HOLDING, PARKING, RELAXED, HOLDING],  # parked, then stiff again, and the sweep had no plan
                     [HOLDING, PARKING, RELAXED, HOLDING, MOVES, UNMOVED]):
            rc, out = self.end(said)
            self.assertEqual((rc, out[-1]), (1, LEFT), (said, out))
            self.assertEqual(sum("NOT AT HOME" in o for o in out), 1)

    def test_nothing_is_said_of_an_arm_that_did_not_move_or_is_back(self):
        for said in ([], [HOLDING], [HOLDING, MOVES, UNMOVED], [HOLDING, PARKING, RELAXED],
                     [HOLDING, PARKING, RELAXED, HOLDING, MOVES, HOME]):
            rc, out = self.end(said)
            self.assertEqual((rc, out[-1]), (1, "report"), (said, out))

    def test_after_ctrl_c_it_does_not_claim_that_the_arm_stands(self):
        for said in ([HOLDING, PARKING], [HOLDING, MOVES]):
            rc, out = self.end(said, "kill -INT $$; sleep 1")
            self.assertEqual(rc, 1, out)
            self.assertIn(WATCH, out[-1])
            self.assertIn("just robot-off parks it", out[-1])
        self.assertEqual(self.end([HOLDING], "kill -INT $$; sleep 1")[1][-1], "report")

    def test_the_words_it_looks_for_are_the_programs_own(self):
        core = os.path.join(HERE, "..", "..", "..", "core", "Teleop.Eval")
        for name, words in (("ArmPower/ArmPowerCommand.cs", ('"  parking: ', '"  relaxed: ', '"  holding: ')),
                            ("JointDrive/JointDriveCommand.cs", ("the arm moves in {", "stopped by hand before anything moved", "done: the arm is back at home"))):
            with open(os.path.join(core, name), encoding="utf-8") as f:
                text = f.read()
            for w in words:
                self.assertIn(w, text)


if __name__ == "__main__":
    unittest.main()
