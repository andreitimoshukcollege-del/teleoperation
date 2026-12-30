#!/usr/bin/env python3
"""The live scan at a table that changes while its simulation runs (docs/adr/0041, phase 3): what cameras would do, with recordings.

    scan_live_beside.py --scan S --calib C --before STILL --after STILL --takes-root DIR --out live.jsonl --socket PATH --facts F
                        --ready FILE --go FILE [--starts FILE] [--source recording] [--calm 3] [--pictures DIR]

Run it with the scan's Python; robot/recon of the live scan's own code must be importable (teleop_recon). It is `python -m teleop_recon live
--real-time` with four things around it: the pictures are <calm> seconds of the untouched still and then the changed one, over and over
until SIGTERM, one after the other as if they had been taken so; every line goes to the file and to RobotHost's socket too
(--live-reports unix:PATH), with the picture's moment on this machine's monotonic clock (picture_time_local); it makes --ready once it could begin and begins when
--go is there; and at the end it writes --facts: when the change came, how long each report took, how many starts it read.
--source: where the pictures come from, a name of SOURCES; today only the recordings of --before and --after.
--pictures: the left camera's colour, two a second, <ns of this machine's monotonic clock>.jpg.
"""
import argparse, dataclasses, json, os, signal, socket, sys, time


def series(before, after, calm_s, stopped):
    """Pairs of pictures as (shift in s, shots, changed): before for calm_s, then after again and again, with no gap at the joins."""
    source, changed, start, end = before, False, None, None
    while True:
        t = [max(s.t for s in p) for p in source]
        step = sorted(b - a for a, b in zip(t, t[1:]))[(len(t) - 1) // 2] if len(t) > 1 else 0.1
        start = t[0] if start is None else start
        shift = 0.0 if end is None else end + step - t[0]
        for pair, x in zip(source, t):
            if stopped():
                return
            if not changed and x + shift - start > calm_s:
                break
            yield shift, pair, changed
            end = x + shift
        else:
            continue                            # the same still again
        source, changed = after, True


def recorded(a, replay, eyes, recordings, stopped):
    """The recordings (--before, --after) as if a camera took them now: see series. replay is the live scan's own (run.replay)."""
    before, after = (list(replay(eyes, [r])) for r in recordings)
    for shift, pair, changed in series(before, after, a.calm, stopped):
        yield [dataclasses.replace(s, t=s.t + shift) for s in pair], changed


# Where the pictures come from, by --source. A source is called (arguments, run.replay, eyes, recordings, stopped) and yields (shots, changed) in
# time order until stopped() says so: a list of the live scan's Shots (rgb is RGB), and whether they show the changed table. Filled by hand.
SOURCES = {"recording": recorded}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for n in ("scan", "calib", "before", "after", "takes-root", "out", "socket", "facts", "ready", "go"):
        ap.add_argument("--" + n, required=True)
    ap.add_argument("--source", choices=sorted(SOURCES), default="recording")
    ap.add_argument("--starts"), ap.add_argument("--calm", type=float, default=3.0), ap.add_argument("--pictures")
    a = ap.parse_args()
    import cv2
    import numpy as np
    from teleop_recon.live import report, run

    stop, facts = [], dict(began_ns=None, change_picture_ns=None, change_local_ns=None, ms=[], late_ms=[], starts_asked=0, starts_read=0, first_start_ns=None,
                           starts_behind_ms=[], socket_lost=None, pairs_shown=0)
    signal.signal(signal.SIGTERM, lambda *_: stop.append(1))
    plain_replay, plain_due, plain_step = run.replay, run.due, run.Loop.step
    now = {"began": None, "link": None, "shown": -1e9}

    def replay(eyes, recordings):
        for pair, changed in SOURCES[a.source](a, plain_replay, eyes, recordings, lambda: bool(stop)):
            if changed and facts["change_picture_ns"] is None:
                facts["change_picture_ns"] = int(max(s.t for s in pair) * 1e9)
            yield pair

    def due(pairs):
        first = next(pairs)
        open(a.ready, "w").close()
        while not os.path.exists(a.go):
            if stop:
                return
            time.sleep(0.02)
        now["link"] = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        now["link"].connect(a.socket)

        def all_of_them():
            yield first
            yield from pairs

        paced = plain_due(all_of_them())
        for shots in paced:
            began, t = paced.gi_frame.f_locals["began"], max(s.t for s in shots)
            now["began"], facts["began_ns"] = began, int(began * 1e9)
            facts["pairs_shown"] += 1
            facts["late_ms"].append(round(1e3 * (time.monotonic() - (t - began)), 1))      # how long the pictures lay there before they were looked at
            if a.pictures and t - now["shown"] >= 0.5:
                for s in shots:
                    if s.cam == "left" and s.rgb is not None:
                        now["shown"] = t
                        h, w = s.rgb.shape[:2]
                        cv2.imwrite(os.path.join(a.pictures, f"{int((s.t - began) * 1e9)}.jpg"), cv2.resize(s.rgb[..., ::-1], (640, 640 * h // w), interpolation=cv2.INTER_AREA))    # imwrite takes BGR
            yield shots

    def step(loop, shots, starts=None):
        t0 = time.perf_counter()
        r = plain_step(loop, shots, starts)
        if r is not None:
            facts["ms"].append(round(1e3 * (time.perf_counter() - t0), 1))
        return r

    class Starts(run.Starts):
        def at(self, t):
            facts["starts_asked"] += 1
            poses = super().at(t)
            if poses:
                facts["starts_read"] += 1
                facts["starts_behind_ms"].append(round(1e3 * t - self.times[0] / 1e6, 1))
            return poses

    class Writer(report.Writer):
        def __call__(self, pictures, report_time, things, new=(), joints=(), person=False, picture_time_local=None):
            t = max(x for x in pictures.values() if x is not None)          # the live scan knows no local time for a recording: None
            d = super().__call__(pictures, report_time, things, new, joints, person, t - int(now["began"] * 1e9))
            try:
                if now["link"] is not None:
                    now["link"].sendall((json.dumps(d, allow_nan=False, separators=(",", ":")) + "\n").encode())
            except OSError as e:
                facts["socket_lost"], now["link"] = str(e), None
                stop.append(1)
            return d

    run.replay, run.due, run.Loop.step, run.Starts, run.report.Writer = replay, due, step, Starts, Writer
    if a.pictures:
        os.makedirs(a.pictures, exist_ok=True)
    argv = ["--scan", a.scan, "--calib", a.calib, "--before", a.before, "--recording", a.before, "--recording", a.after, "--takes-root", a.takes_root, "--out", a.out, "--real-time"]
    if a.starts:
        open(a.starts, "a").close()             # RobotHost writes it; it must be there
        argv += ["--starts", a.starts]
    try:
        rc = run.main(argv)
    finally:
        facts["change_local_ns"] = None if facts["change_picture_ns"] is None or facts["began_ns"] is None else facts["change_picture_ns"] - facts["began_ns"]
        with open(a.facts, "w") as f:
            json.dump(facts, f)
    return rc or (1 if facts["socket_lost"] else 0)


if __name__ == "__main__":
    sys.exit(main())
