"""The scan build's commands, dispatched from teleop_recon/__main__.py's COMMANDS table:

python -m teleop_recon build --recording DIR [--recording DIR ...] --calib FILE --out FILE
python -m teleop_recon evaluate --scan FILE --recording DIR [...] --calib FILE --out DIR
python -m teleop_recon twin-calib --take DIR --out FILE"""
import argparse
import json
import os
import sys
import traceback

EXIT_GPU_BUSY = 75      # the build ran out of GPU memory (someone else's job on the shared GPU): no scan written, as
                        # recon-run.sh's gpu_wait_memory and the warm server's wait report a busy GPU


GPU_FAILED = "RECON_GPU_FAILED"     # set for a build that repeats one the graphics card failed: that one's error


def main(argv=None, failed=None):
    """The full command line, its subcommand first (build, evaluate, twin-calib). failed(ex) answers for a build that ends
    with an error of the graphics card; without it, out of memory is EXIT_GPU_BUSY and the others are raised."""
    ap = argparse.ArgumentParser(prog="teleop_recon")
    sub = ap.add_subparsers(dest="cmd", required=True)
    b = sub.add_parser("build", help="build a scan from recordings and a calibration")
    b.add_argument("--recording", action="append", required=True, help="femto_record folder (repeatable)")
    b.add_argument("--calib", required=True, help="teleop-recon-calib file (robot/recon/CALIBRATION.md)")
    b.add_argument("--out", required=True, help="scan file (.tscan, v1) or folder (v0)")
    b.add_argument("--joints", action="append", help="robothost.jlog per recording (else found, else joints.txt)")
    b.add_argument("--takes-root", help="folder of takes to search for each recording's robothost.jlog")
    b.add_argument("--cameras", help="comma-separated camera ids to use (e.g. 'wrist' for the wrist-only fallback)")
    b.add_argument("--environment", default="", help="names the place (shown on the headset)")
    b.add_argument("--scan-id")
    b.add_argument("--no-video", action="store_true",
                   help="no effect: a build renders no orbit video (evaluate does, and takes --no-video itself); "
                        "accepted so a caller can pass it to either")
    b.add_argument("--format", choices=("v1", "v0"))
    b.add_argument("--allow-failed-calib", action="store_true",
                   help="build from a calibration whose checks did not pass (the manifest records it)")
    b.add_argument("--calib-note", action="append", default=[],
                   help="a note about the calibration recorded in the manifest (repeatable; e.g. why a failed "
                        "check is accepted)")
    b.add_argument("--weight-min", type=float, default=None)
    b.add_argument("--max-frames", type=int, help="at most this many frames per stream (quick looks only)")
    b.add_argument("--no-room", action="store_true", help="no floor or backdrop, and push-pull (not LaMa) hole filling")
    b.add_argument("--no-surroundings", action="store_true",
                   help="no camera bodies, surroundings or support extension (implied by --no-room)")
    b.add_argument("--no-wires", action="store_true", help="no tubes for the wires the colour pictures show")
    b.add_argument("--no-arm-depth", action="store_true", help="build as if the arm camera had recorded no depth")
    b.add_argument("--pair-dir", help="folder where the first build with a calibration leaves what it found between the two "
                                      "fixed cameras, for the later builds with it (re-scans) to use as it is")
    b.add_argument("--keep-state", metavar="FILE", help="also keep what the second pass needs (cut-outs, masks, pictures, depth) in this file; "
                                                        "a re-scan that takes things over from the scan before keeps nothing")
    b.add_argument("--debug-dir", help="write plates, masks and a summary here")
    b.add_argument("--seed", type=int, default=0)
    b.add_argument("--profile", help="robot profile in force when the readings were taken, for the joints' profile "
                                     "zeros (default: the repo's core/RobotProfiles/jetrover.json)")
    e = sub.add_parser("evaluate", help="score a scan against the recordings (gate figures and images)")
    e.add_argument("--scan", required=True)
    e.add_argument("--recording", action="append", required=True)
    e.add_argument("--calib", required=True)
    e.add_argument("--joints", action="append")
    e.add_argument("--takes-root")
    e.add_argument("--out", required=True, help="folder for metrics.json and images")
    e.add_argument("--outlines",
                   help="score against these fixed outlines of the real objects (robot/recon/outlines/<date>.json) instead "
                        "of SAM masks prompted with the scan's own outline; the gate and the exit code follow them")
    e.add_argument("--heldout-frame", type=int, action="append", default=None,
                   help="raw Femto frame index scored as held out (per recording; default: the middle frame)")
    e.add_argument("--orbit-frames", type=int, default=120)
    e.add_argument("--raw-calib", action="store_true",
                   help="score with the calibration's poses, not the scan's registered ones (manifest registration)")
    e.add_argument("--no-video", action="store_true")
    t = sub.add_parser("twin-calib", help="a calibration file from an Isaac twin take's own camera records (its "
                                          "ground truth), to build from the take")
    t.add_argument("--take", required=True, help="twin take folder (isaac.jlog and isaac/*.frames)")
    t.add_argument("--out", required=True)
    t.add_argument("--cameras", help="comma-separated camera ids (default: every camera with colour)")
    a = ap.parse_args(argv)
    if a.cmd == "build":
        if a.keep_state and os.path.realpath(a.keep_state) == os.path.realpath(a.out):
            b.error("--keep-state and --out are the same file")
        from .build import Build, WEIGHT_MIN
        bd = Build(a.recording, a.calib, a.out, jlogs=a.joints, takes_root=a.takes_root,
                   cameras=a.cameras.split(",") if a.cameras else None, environment=a.environment, scan_id=a.scan_id,
                   fmt=a.format, allow_failed_calib=a.allow_failed_calib, calib_notes=a.calib_note,
                   debug_dir=a.debug_dir, pair_dir=a.pair_dir, seed=a.seed, **({"profile": a.profile} if a.profile else {}),
                   weight_min=a.weight_min if a.weight_min is not None else WEIGHT_MIN, max_frames=a.max_frames, room=not a.no_room,
                   surroundings=not (a.no_room or a.no_surroundings), wires=not a.no_wires, arm_depth=not a.no_arm_depth,
                   keep_state=a.keep_state)
        try:
            s = bd.run()
        except Exception as ex:
            from .device import cuda_healthy, gpu_error
            if failed and (gpu_error(ex) or not cuda_healthy()):
                return failed(ex)
            if gpu_error(ex) != "oom":
                raise
            traceback.print_exc()
            print(f"recon: the GPU ran out of memory during the build ({type(ex).__name__}; the GPU is shared): no scan "
                  f"written, exit {EXIT_GPU_BUSY}", file=sys.stderr)
            return EXIT_GPU_BUSY
        print(json.dumps(dict(out=s["out"], format=s["format"], bytes=s["bytes"],
                              recon_scan_build_s=s["recon_scan_build_s"], stages_s=s["stages_s"],
                              parts=s["parts"], **({"warnings": s["warnings"]} if s.get("warnings") else {})),
                         indent=1))
        return 0
    if a.cmd == "evaluate":
        from .evaluate import evaluate
        m = evaluate(a.scan, a.recording, a.calib, a.out, jlogs=a.joints, takes_root=a.takes_root,
                     heldout_frames=a.heldout_frame, orbit_frames=a.orbit_frames, video=not a.no_video,
                     registration=not a.raw_calib, outlines=a.outlines)
        print(json.dumps(m.get("summary", {}), indent=1))
        return 0 if m.get("summary", {}).get("ok", False) else 1
    if a.cmd == "twin-calib":
        from .twin import write_twin_calib
        C = write_twin_calib(a.take, a.out, a.cameras.split(",") if a.cameras else None)
        print(json.dumps(dict(out=a.out, cameras={k: v["streams"]["color"]["pose"]["frame"]
                                                  for k, v in C["cameras"].items()}, notes=C["notes"]), indent=1))
        return 0
    return 2


def error_line(ex):
    return f"{type(ex).__name__}: {(str(ex).splitlines() or [''])[0]}"


def build(argv):
    """A build in this process. When the graphics card fails it, a new process takes this one's place, with nothing left on
    the card, and builds once more."""
    why = os.environ.pop(GPU_FAILED, None)
    if why is not None:
        return repeat(argv, why)

    def again(ex):
        traceback.print_exc()
        sys.stdout.flush()
        sys.stderr.flush()
        os.environ[GPU_FAILED] = error_line(ex)
        os.execv(sys.executable, [sys.executable, "-m", "teleop_recon", "build", *argv])
    return main(["build"] + list(argv), again)


def repeat(argv, why):
    """The second and last try of a build that the graphics card failed with the error why, in a process that has not used
    the card. It waits for room first: the card was probably full, whatever the error."""
    from .warm import wait_gpu
    print(f"recon: the graphics card failed ({why}): the build is repeated once in a new process", flush=True)
    if not wait_gpu(lambda text: print(text, flush=True)):
        return EXIT_GPU_BUSY
    return main(["build"] + list(argv))


def evaluate(argv):
    return main(["evaluate"] + list(argv))


def twin_calib(argv):
    return main(["twin-calib"] + list(argv))
