#!/usr/bin/env python3
"""The live scan from the robot's two fixed cameras, for a simulation that runs (docs/adr/0041 section 9). NEVER RUN AT THE ROBOT YET.

    scan_live_cameras.py --scan S --calib C --before STILL --source user@host|FOLDER [--joints HOST:PORT] --out live.jsonl --socket PATH --ready FILE --go FILE
                         [--starts FILE] [--takes-root DIR]

`python -m teleop_recon live --source` with two things around it: it makes --ready once the scan and the still are loaded and asks the cameras for
nothing before --go is there; and every report goes to RobotHost's socket too (--live-reports unix:PATH). A report's picture_time_local is the live
scan's own: the robot's clock brought to this machine's, which RobotHost must therefore share. Ends on SIGTERM, or when RobotHost takes no more reports
(exit 1). Run it with the scan's Python, robot/recon importable. With recordings: scan_live_beside.py.
"""
import argparse
import json
import os
import socket
import sys
import time


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for n in ("scan", "calib", "before", "source", "out", "socket", "ready", "go"):
        ap.add_argument("--" + n, required=True)
    ap.add_argument("--joints"), ap.add_argument("--starts"), ap.add_argument("--takes-root")
    a = ap.parse_args()
    from teleop_recon.live import report, run, source

    now = {"live": None, "link": None, "lost": False}

    class Live(source.Live):
        def __init__(self, *args, **more):
            open(a.ready, "w").close()
            while not os.path.exists(a.go):     # SIGTERM still ends the process here: the live scan takes it over later
                time.sleep(0.02)
            now["link"] = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            now["link"].connect(a.socket)
            super().__init__(*args, **more)
            now["live"] = self

    class Writer(report.Writer):
        def __call__(self, *args, **more):
            d = super().__call__(*args, **more)
            try:
                if not now["lost"]:
                    now["link"].sendall((json.dumps(d, allow_nan=False, separators=(",", ":")) + "\n").encode())
            except OSError as e:
                now["lost"] = True
                print(f"RobotHost takes no more reports: {e}", file=sys.stderr, flush=True)
                now["live"].stop()
            return d

    source.Live, run.report.Writer = Live, Writer
    argv = ["--scan", a.scan, "--calib", a.calib, "--before", a.before, "--source", a.source, "--out", a.out]
    for name, value in (("--joints", a.joints), ("--takes-root", a.takes_root), ("--starts", a.starts)):
        if value:
            argv += [name, value]
    if a.starts:
        open(a.starts, "a").close()             # RobotHost writes it; it must be there
    return run.main(argv) or int(now["lost"])


if __name__ == "__main__":
    sys.exit(main())
