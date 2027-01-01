"""Tests of how recon-run.sh asks for the graphics card's free memory: nvidia-smi, then CUDA through the build's Python, and what
it says when the card is full or neither answers. The script's own pieces run with stand-ins for nvidia-smi, python, sleep and
ssh. Standard library only.

    cd robot/recon && python3 -m unittest discover -s tests -p 'test_robot_link*.py'
"""

import os
import re
import shlex
import subprocess
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
with open(os.path.join(os.path.dirname(HERE), "recon-run.sh"), encoding="utf-8") as _f:
    TEXT = _f.read()

BUSY = "the GPU machine is busy (no free memory)"
MUTE = "the GPU machine's card can't be asked for its free memory"
BROKEN = "echo 'Failed to initialize NVML: Driver/library version mismatch'; echo 'NVML library version: 580.11'; exit 18"
# What the free memory is asked with; the build itself is another call of python.
TORCH = '''import sys, types
class Cuda:
    def mem_get_info():
        %s
sys.modules["torch"] = types.SimpleNamespace(cuda=Cuda)
'''


def piece(start, end):
    """The script's own text from the line that begins with start up to the line that begins with end."""
    a = re.search("^" + re.escape(start), TEXT, re.M).start()
    return TEXT[a:a + re.search("^" + re.escape(end), TEXT[a:], re.M).start()]


class Card:
    """`what` run with the script's pieces: nvidia-smi does `smi`, torch.cuda.mem_get_info does `cuda` (Python)."""

    def __init__(self, what, smi, cuda="raise RuntimeError('No CUDA GPUs are available')", wait_s=1, env="env.sh"):
        with tempfile.TemporaryDirectory(prefix="card-") as t:
            def put(name, text):
                path = os.path.join(t, name)
                os.makedirs(os.path.dirname(path), exist_ok=True)
                with open(path, "w") as f:
                    f.write(text)
                os.chmod(path, 0o755)
            put("bin/nvidia-smi", "#!/bin/bash\n" + smi + "\n")
            put("bin/sleep", "#!/bin/bash\nexec /bin/sleep 0.2\n")
            put("torch.py", TORCH % cuda)
            put("env/python", '#!/bin/bash\necho "$*" | head -1 >> "$T/python.log"\n'
                              'case "$*" in *"teleop_recon build"*) printf TSCN > "$OUT"; exit 0 ;; esac\n'
                              'PYTHONPATH=$T exec python3 "$@"\n')
            put("home/env.sh", 'export PATH="$T/env:$PATH"\n')
            put("run/code/robot/recon/x", "")
            script = "\n".join([
                "set -uo pipefail",
                'q() { printf "%q" "$1"; }; qa() { local a s=""; for a in "$@"; do s+=" $(q "$a")"; done; printf "%s" "$s"; }',
                'gpu() { (cd "$T/home" && HOME=$T/home exec bash -c "$*"); }; mark() { :; }; remote() { :; }; cs_s() { :; }',
                'gpu_abs() { echo "$T/$1"; }; fail() { echo "FAILED: $1: $2"; exit 1; }',
                'GPU_RUNS=runs WARM_ON=0 LRUN=$T RUN=$T/run GENV=' + env + '; mkdir -p "$RUN/out"',
                piece("ABS_SH=", "RUN_SPEC="), piece("CARD_SH=", "gpu_abs()"), piece("BUILD_SH=", "# --pair-dir"),
                piece("WARMUP_ARGS=", "# A recording for"), piece("gpu_wait_memory()", "# The recordings' streams"), what])
            e = dict(os.environ, T=t, PATH=os.path.join(t, "bin") + os.pathsep + os.environ["PATH"],
                     RECON_GPU_WAIT_S=str(wait_s), RECON_GPU_MIN_FREE_MIB="10000")
            p = subprocess.run(["bash", "-c", script], capture_output=True, text=True, env=e, timeout=60)
            self.rc, self.out = p.returncode, p.stdout + p.stderr
            log = os.path.join(t, "python.log")
            self.python = []
            if os.path.exists(log):
                with open(log) as f:
                    self.python = f.read().splitlines()


BUILD = 'gpu_build --out "$RUN/out/scan.tscan" || build_failed $?; echo BUILT'
WAIT = piece("gpu_wait_memory; rc=$?", "gpu_py calibrate") + "echo WENT ON"


class CardMemory(unittest.TestCase):
    def both(self, **kw):
        return ((Card(BUILD, **kw), "BUILT"), (Card(WAIT, **kw), "WENT ON"))

    def test_nvidia_smis_figure_is_enough(self):
        for r, done in self.both(smi="echo 20000"):
            self.assertEqual(r.rc, 0, r.out)
            self.assertIn("GPU: 20000 MiB free\n", r.out)
            self.assertIn(done, r.out)
            self.assertEqual([p for p in r.python if "teleop_recon build" not in p], [])  # no Python for the question

    def test_cuda_answers_when_nvidia_smi_fails(self):
        for r, done in self.both(smi=BROKEN, cuda="return (30000 << 20, 32000 << 20)"):
            self.assertEqual(r.rc, 0, r.out)
            self.assertIn("GPU: 30000 MiB free\n", r.out)
            self.assertIn(done, r.out)
            self.assertNotIn("waiting", r.out)

    def test_a_card_nobody_can_ask_is_not_busy(self):
        for r, _ in self.both(smi=BROKEN, wait_s=300):
            self.assertEqual(r.rc, 1, r.out)
            self.assertIn(MUTE, r.out)
            self.assertIn("CUDA: No CUDA GPUs are available", r.out)
            self.assertNotIn("busy", r.out)
            self.assertNotIn("waiting", r.out)
        self.assertLessEqual(len(MUTE), 62)  # the headset's line

    def test_a_missing_build_environment_is_named(self):
        for env in ("nowhere.sh", ""):
            for r, _ in self.both(smi=BROKEN, env=env):
                self.assertEqual(r.rc, 1, r.out)
                self.assertIn("FAILED: BuildFailed: no build environment on the GPU machine", r.out)
                self.assertNotIn(MUTE, r.out)

    def test_a_full_card_is_waited_for_and_then_busy(self):
        full = "raise RuntimeError('CUDA error: out of memory')"  # too full for CUDA to start
        for kw, free in ((dict(smi="echo 500"), 500), (dict(smi=BROKEN, cuda="return (500 << 20, 32000 << 20)"), 500),
                         (dict(smi=BROKEN, cuda=full), 0)):
            for r, _ in self.both(**kw):
                self.assertEqual(r.rc, 1, r.out)
                self.assertEqual(r.out.count(f"GPU: {free} MiB free, waiting for 10000 (shared machine)"), 1, r.out)
                self.assertIn(BUSY, r.out)
                self.assertNotIn(MUTE, r.out)

    def test_a_card_that_becomes_free_is_used(self):
        smi = 'n=$(cat "$T/n" 2>/dev/null || echo 0); echo $((n + 1)) > "$T/n"; [ "$n" = 0 ] && echo 500 || echo 20000'
        for r, done in self.both(smi=smi, wait_s=30):
            self.assertEqual(r.rc, 0, r.out)
            self.assertIn("waiting for 10000", r.out)
            self.assertIn(done, r.out)

    def test_the_preparation_asks_the_same_way(self):
        ask = re.search(r'^echo "gpu_free_mib=.*$', TEXT, re.M).group(0)
        for smi, want in (("echo 20000", "20000"), (BROKEN, "30000")):
            r = Card('gpu "bash -c $(q "set -e\ncd /\n$CARD_SH"' + shlex.quote(ask) + ')"', smi, "return (30000 << 20, 0)")
            self.assertEqual(r.out.splitlines(), ["gpu_free_mib=" + want])
        r = Card('gpu "bash -c $(q "set -e\n$CARD_SH"' + shlex.quote(ask + "\necho after") + ')"', BROKEN)
        self.assertEqual(r.out.splitlines(), ["gpu_free_mib=", "after"])  # a card without an answer doesn't stop it


if __name__ == "__main__":
    unittest.main()
