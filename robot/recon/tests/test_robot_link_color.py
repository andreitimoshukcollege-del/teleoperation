"""A re-scan's still streams only the colour frames the build reads (femtoctl.py --color-frames, rescan_still.py
--color-frames, recon-run.sh color_frames=; docs/recon-scan-delivery.md section 8). Standard library only; the
comparison with the build's own numpy expression runs where numpy is installed (the GPU machine's test run).

    cd robot/recon && python3 -m unittest discover -s tests -p 'test_robot_link*.py'
"""

import ast
import importlib.util
import os
import re
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
RECON = os.path.dirname(HERE)
REPO = os.path.dirname(os.path.dirname(RECON))
sys.path.insert(0, HERE)

from test_robot_link_rescan import FAKE, Wrapper, arm_block  # noqa: E402

FEMTOCTL = os.path.join(REPO, "robot", "femto", "femtoctl.py")
_spec = importlib.util.spec_from_file_location("femtoctl_for_recon_tests", FEMTOCTL)
femtoctl = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(femtoctl)

try:
    import numpy as np
except ImportError:  # the PC's plain python3
    np = None


def build_plate_frames():
    with open(os.path.join(RECON, "teleop_recon", "build.py"), encoding="utf-8") as f:
        m = re.search(r"^PLATE_FRAMES = (\d+)\b", f.read(), re.M)
    return int(m.group(1))


class PlateFrames(unittest.TestCase):
    def test_recon_run_streams_the_builds_plate_frames(self):
        """recon-run.sh's default color_frames is the build's PLATE_FRAMES: a re-scan (one recording) reads that many."""
        with open(os.path.join(RECON, "recon-run.sh"), encoding="utf-8") as f:
            m = re.search(r"^COLOR_FRAMES=\$\{RECON_RESCAN_COLOR_FRAMES:-(\d+)\}", f.read(), re.M)
        self.assertIsNotNone(m)
        self.assertEqual(int(m.group(1)), build_plate_frames())

    def test_the_build_reads_only_the_plates_colour_frames_of_fixed_cameras(self):
        """The colour frames a re-scan reads are the plate's alone, as no others are streamed: build.py reads colour
        (CamFrames.color) in plate_of itself, in measure_pair and pair_outline (both only at plate_index's frames;
        test_build_pair runs measure_pair on such a still) and in keyframes (wrist cameras, never in a re-scan's still).
        A new reader must take plate_index's frames too, or femtoctl's rule must change (or stream every frame)."""
        with open(os.path.join(RECON, "teleop_recon", "build.py"), encoding="utf-8") as f:
            src = f.read()
        readers = {}
        for f in ast.walk(ast.parse(src)):
            if isinstance(f, ast.FunctionDef):
                text = ast.get_source_segment(src, f)
                if ".color(" in text:
                    readers[f.name] = "plate_index(len(cf.color_t))" in text
        self.assertEqual(readers, dict(plate_of=False, keyframes=False, measure_pair=True, pair_outline=True))
        self.assertIn("return np.unique(np.linspace(0, n - 1, min(n, PLATE_FRAMES)).round().astype(int))", src)
        self.assertIn("idx = np.unique(np.linspace(0, n - 1, min(n, per)).round().astype(int))", src)
        self.assertIn("per = max(1, total // len(cfs))", src)

    @unittest.skipIf(np is None, "numpy is not installed")
    def test_femtoctls_frames_are_the_builds_for_every_still_length(self):
        k = build_plate_frames()
        for n in range(0, 401):
            m = min(n, k)
            want = np.unique(np.linspace(0, n - 1, m).round().astype(int)).tolist() if m else []
            self.assertEqual(femtoctl.plate_frames(n, k), want, n)


class ColourFramesPassThrough(unittest.TestCase):
    # Wrapper's helpers without its tests (they run from test_robot_link_rescan)
    setUp, tearDown, write_arm = Wrapper.setUp, Wrapper.tearDown, Wrapper.write_arm
    run_wrapper, femtoctl_args = Wrapper.run_wrapper, Wrapper.femtoctl_args

    def test_a_femtoctl_that_knows_the_option_gets_it(self):
        with open(self.femtoctl, "w") as f:
            f.write(FAKE + '\n# knows "--color-frames"\n')
        rc, out, err = self.run_wrapper("--color-frames", "40", keep_fresh=lambda now: arm_block(now - 30.0, now))
        self.assertEqual(rc, 0, err)
        args = self.femtoctl_args()
        self.assertEqual(args[args.index("--color-frames") + 1], "40")
        self.assertNotIn("femtoctl_streams_every_colour_frame", err)

    def test_an_older_femtoctl_gets_every_colour_frame_and_a_note(self):
        rc, out, err = self.run_wrapper("--color-frames", "40", keep_fresh=lambda now: arm_block(now - 30.0, now))
        self.assertEqual(rc, 0, err)
        self.assertNotIn("--color-frames", self.femtoctl_args())
        self.assertIn("rescan-still: note why=femtoctl_streams_every_colour_frame", err)

    def test_zero_passes_nothing(self):
        with open(self.femtoctl, "w") as f:
            f.write(FAKE + '\n# knows "--color-frames"\n')
        rc, out, err = self.run_wrapper("--color-frames", "0", keep_fresh=lambda now: arm_block(now - 30.0, now))
        self.assertEqual(rc, 0, err)
        self.assertNotIn("--color-frames", self.femtoctl_args())


del Wrapper  # imported for its helpers: unittest would collect it from this module too

if __name__ == "__main__":
    unittest.main()
