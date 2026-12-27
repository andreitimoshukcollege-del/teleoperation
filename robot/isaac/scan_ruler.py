#!/usr/bin/env python3
"""Measure the cameras in a scan's recording, real or made up, and compare two such tables (scan_sets/ruler.py). Needs the
scan's Python (OpenCV; Open3D for known shapes).

    scan_ruler.py measure RECORDING --cameras CALIB.json [--shapes FOLDER --scene 1220 [--shapes-cameras CALIB.json]] --out x.json
    scan_ruler.py measure RECORDING --truth TRUTH_FOLDER --out x.json            # shapes, and without --cameras the true cameras
    scan_ruler.py measure RECORDING --arm --cameras CALIB.json --out x.json      # the camera on the arm (its folder front/)
    scan_ruler.py measure RECORDING --colour --cameras CALIB.json [shapes as above] --out x.json     # colour (ruler_color.py)
    scan_ruler.py measure TAKE|RECORDING --colour --arm --cameras CALIB.json [--still RECORDING [--off YAW SHOULDER]] --out x.json
    scan_ruler.py yardstick --out y.json a.json b.json ...                       # how much real recordings differ
    scan_ruler.py compare a.json b.json [--yardstick y.json] [--limits l.json] [--sides left:right]

compare ends with 1 when a limit is missed, or when nothing could be compared; with limits given, when none could be judged.
"""
import argparse
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)


def load(p):
    with open(p, encoding="utf-8") as f:
        return json.load(f)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="do", required=True)
    m = sub.add_parser("measure")
    m.add_argument("recording")
    m.add_argument("--cameras")
    m.add_argument("--places-unknown", action="store_true", help="the calibration is another day's: no figures that need places")
    m.add_argument("--shapes")
    m.add_argument("--scene")
    m.add_argument("--shapes-cameras", help="the calibration the shapes were placed with, when it is not where their files say")
    m.add_argument("--truth")
    m.add_argument("--no-halves", action="store_true")
    m.add_argument("--arm", action="store_true", help="the depth camera that rides on the arm, in front/ (ruler_arm.py)")
    m.add_argument("--colour", action="store_true", help="the colour pictures instead of the depth (ruler_color.py)")
    m.add_argument("--still", help="for --colour --arm: a fixed camera's recording that knows where the table is")
    m.add_argument("--off", nargs=2, type=float, default=(0, 0), help="degrees the base's and shoulder's readings are off")
    m.add_argument("--look", help="for --colour: where to put the regions drawn into the picture")
    m.add_argument("--out", required=True)
    y = sub.add_parser("yardstick")
    y.add_argument("tables", nargs="+")
    y.add_argument("--out", required=True)
    c = sub.add_parser("compare")
    c.add_argument("a")
    c.add_argument("b")
    c.add_argument("--yardstick")
    c.add_argument("--limits")
    c.add_argument("--sides", nargs="*")
    a = ap.parse_args(argv)
    from scan_sets import ruler

    if a.do == "measure":
        t = time.time()
        if not (a.cameras or a.truth):
            ap.error("--cameras or --truth is needed")
        calib = load(a.cameras or os.path.join(a.truth, "truth.json"))
        if a.arm and a.colour:
            from scan_sets import ruler_color

            out = ruler_color.measure_arm(a.recording, a.cameras, a.still, a.off, a.truth, not a.no_halves)
        elif a.arm:
            from scan_sets import ruler_arm

            out, _ = ruler_arm.measure(os.path.join(a.recording, "front"), calib, not a.no_halves)
        else:
            shapes = ruler.truth_shapes(a.truth) if a.truth else None
            if a.shapes:
                shapes = ruler.reference_shapes(a.shapes, a.scene, calib, a.shapes_cameras)
            if a.colour:
                from scan_sets import ruler_color

                out = ruler_color.measure(a.recording, calib, shapes, not a.no_halves, look=a.look)
            else:
                out, _ = ruler.measure(a.recording, calib, shapes, not a.no_halves, places=not a.places_unknown)
        with open(a.out, "w", encoding="utf-8") as f:
            json.dump(out, f, indent=1)
        print(f"{out['recording']}: {sum(len(f) for f in out['figures'].values())} figures, {time.time() - t:.0f} s")
        return 0
    if a.do == "yardstick":
        with open(a.out, "w", encoding="utf-8") as f:
            json.dump(ruler.yardstick([load(p) for p in a.tables]), f, indent=1)
        return 0
    limits = a.limits and load(a.limits)
    rows = ruler.compare(load(a.a), load(a.b), a.yardstick and load(a.yardstick), limits, a.sides)
    ruler.show(rows)
    said = [r[-1] for r in rows]
    judged = sum(s in ("pass", "MISS") for s in said)
    print(f"{len(rows)} figures: {said.count('pass')} pass, {said.count('MISS')} MISS, {said.count('too few')} too few")
    compared = sum(s != "too few" for s in said)
    return int("MISS" in said or not compared or bool(limits) and not judged)


if __name__ == "__main__":
    sys.exit(main())
