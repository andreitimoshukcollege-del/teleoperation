#!/usr/bin/env python3
"""femtoctl: the reference client of femtod, the resident Femto Bolt service (docs/femtod-protocol.md section 8).

Standard library only, Python 3.8 (the Jetson's).

    femtoctl.py [--run-dir D] status
    femtoctl.py [--run-dir D] still <label> --frames N [--stride K] [--pre-max-s S] [--max-wait-s S] [--ir-every K]
                                            [--dir P] [--tar]
    femtoctl.py [--run-dir D] record <label> --seconds S --out-fps F [--ir-every K] [--dir P]
    femtoctl.py [--run-dir D] stop
    femtoctl.py [--run-dir D] soak --minutes M [--still-every-s S] [--still-frames N] [--record-every-s S]
                                   [--record-seconds S] [--record-fps F] [--sample-every-s S] [--csv FILE]
                                   [--max-rss-growth-mb MB] [--keep]

It prints the final JSON line and exits 0 on `done` (or a status), 1 on `failed`, and 2 when the service does not
answer. `still --tar` writes the finished recording to stdout as a tar stream (the JSON lines go to stderr) and then
deletes it, so a still can go from the robot to the GPU machine in one pipe:

    ssh robot femtoctl.py still rescan-still --frames 30 --dir /dev/shm/femtod --tar | ssh gpu tar -x

`soak` (`just femtod-soak`) exercises a running service for a while: a still every --still-every-s (to /dev/shm), a
record every --record-every-s (to its recordings_dir), each deleted once done unless --keep, and the status sampled
every --sample-every-s (one CSV row each: the service's RSS and CPU from /proc, every camera's measured rates and
drop counters, the disk). It prints a summary JSON line and exits 0 when the service stayed up (same pid, always
answering), every job finished, no frame was dropped for want of a pool slot, the frame path allocated nothing, and
its RSS grew by at most --max-rss-growth-mb after the first sample; 1 otherwise; 2 when the service never answered.
"""

import argparse
import json
import os
import shutil
import socket
import sys
import tarfile
import time

DEFAULT_RUN_DIR = "/run/teleop-femtod"
CONNECT_TIMEOUT_S = 10.0  # the service answers every request at once; only a job's final line takes longer


class NoAnswer(Exception):
    pass


def _say(msg):
    sys.stderr.write("femtoctl: %s\n" % msg)


def request(run_dir, line, wait_final):
    """Sends one request; returns the reply lines as parsed JSON (the accepted and final lines for a job)."""
    path = os.path.join(run_dir, "control.sock")
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    s.settimeout(CONNECT_TIMEOUT_S)
    try:
        s.connect(path)
        s.sendall((line + "\n").encode("utf-8"))
    except OSError as e:
        s.close()
        raise NoAnswer("%s: %s" % (path, e))
    replies = []
    buf = b""
    try:
        while True:
            try:
                chunk = s.recv(65536)
            except socket.timeout:
                raise NoAnswer("no reply from %s within %.0f s" % (path, CONNECT_TIMEOUT_S))
            except OSError as e:
                raise NoAnswer("%s: %s" % (path, e))
            if not chunk:
                raise NoAnswer("the service closed the connection before its final reply")
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                if not raw.strip():
                    continue
                msg = json.loads(raw.decode("utf-8"))
                replies.append(msg)
                if not wait_final or not msg.get("ok") or msg.get("event") in ("done", "status"):
                    return replies
                if msg.get("event") == "accepted":
                    s.settimeout(None)  # the job's own limits (max_wait_s, seconds) end it
    finally:
        s.close()


def job_line(args):
    words = [args.cmd, args.label]
    if args.cmd == "still":
        words.append("frames=%d" % args.frames)
        if args.stride is not None:
            words.append("stride=%d" % args.stride)
        if args.pre_max_s is not None:
            words.append("pre_max_s=%g" % args.pre_max_s)
        if args.max_wait_s is not None:
            words.append("max_wait_s=%g" % args.max_wait_s)
    else:
        words.append("seconds=%g" % args.seconds)
        words.append("out_fps=%d" % args.out_fps)
    if args.ir_every is not None:
        words.append("ir_every=%d" % args.ir_every)
    if args.dir:
        words.append("dir=%s" % args.dir)
    return " ".join(words)


def tar_and_delete(folder, out, roots):
    """Writes folder as a tar stream, then deletes it: only a recording folder strictly inside one of roots (the
    service's recordings_dir and /dev/shm, the only parents it writes to)."""
    real = os.path.realpath(folder)
    if not os.path.isdir(real):
        raise RuntimeError("%s is not a folder" % folder)
    with tarfile.open(fileobj=out, mode="w|") as tf:
        tf.add(real, arcname=os.path.basename(real))
    out.flush()
    inside = [r for r in (os.path.realpath(x) for x in roots) if real.startswith(r.rstrip("/") + "/")]
    if not inside:
        _say("not deleting %s: not inside %s" % (real, " or ".join(roots)))
        return
    shutil.rmtree(real)


def _proc_sample(pid):
    """(RSS in kB, user+system CPU seconds) of a process, or (None, None) when /proc does not say."""
    rss = cpu = None
    try:
        with open("/proc/%d/status" % pid) as f:
            for l in f:
                if l.startswith("VmRSS:"):
                    rss = int(l.split()[1])
        with open("/proc/%d/stat" % pid) as f:
            fields = f.read().rsplit(")", 1)[1].split()
        cpu = (int(fields[11]) + int(fields[12])) / float(os.sysconf("SC_CLK_TCK"))
    except (OSError, ValueError, IndexError):
        pass
    return rss, cpu


SOAK_COLUMNS = ["t_s", "pid", "uptime_s", "rss_kb", "cpu_s", "cpu_pct", "disk_free_gb", "frame_path_allocs", "jobs_done",
                "jobs_failed"]
CAM_COLUMNS = ["state", "depth_fps", "color_fps", "depth_frames", "missed", "index_gaps", "pool_drops", "tap_dropped",
               "depth_cost_us", "ring_mb"]


def _cam_values(c):
    d, col = c.get("depth") or {}, c.get("color") or {}
    return [c.get("state"), d.get("fps_measured"), col.get("fps_measured"), d.get("frames"),
            (d.get("missed_frames") or 0) + (col.get("missed_frames") or 0), (d.get("index_gaps") or 0) + (col.get("index_gaps") or 0),
            (d.get("pool_drops") or 0) + (col.get("pool_drops") or 0), c.get("tap_dropped"), d.get("cost_us"), c.get("ring_mb")]


def _drops(st):
    return sum(int(_cam_values(c)[6] or 0) for c in st["cameras"])


def soak(args, out):
    t0 = time.monotonic()
    deadline = t0 + args.minutes * 60.0
    try:
        first = request(args.run_dir, "status", False)[-1]
    except NoAnswer as e:
        _say(str(e))
        return 2
    labels = [c["label"] for c in first["cameras"]]
    pid, rec_root = first["pid"], first["config"]["recordings_dir"]
    roots = ["/dev/shm", rec_root]
    shm = "/dev/shm/femtod-soak"
    problems = []
    done = failed = 0
    job_times = {"still": [], "record": []}
    rows = []
    csv = open(args.csv, "w") if args.csv else None
    if csv:
        head = SOAK_COLUMNS + ["%s_%s" % (l, k) for l in labels for k in CAM_COLUMNS]
        csv.write(",".join(head) + "\n")
    last_cpu = last_t = None
    next_sample = next_still = t0
    next_record = t0 + (args.record_every_s if args.record_every_s > 0 else float("inf"))
    if args.still_every_s <= 0:
        next_still = float("inf")

    def job(kind, line):
        nonlocal done, failed
        t = time.monotonic()
        try:
            final = request(args.run_dir, line, True)[-1]
        except NoAnswer as e:
            problems.append("%s: %s" % (kind, e))
            failed += 1
            return
        if not final.get("ok") or final.get("event") != "done":
            problems.append("%s failed: %s" % (kind, json.dumps(final)))
            failed += 1
            return
        done += 1
        job_times[kind].append(time.monotonic() - t)
        if not args.keep and final.get("dir"):
            real = os.path.realpath(final["dir"])
            if any(real.startswith(os.path.realpath(r).rstrip("/") + "/") for r in roots) and os.path.isdir(real):
                shutil.rmtree(real)

    while True:
        now = time.monotonic()
        if now >= next_sample:
            next_sample += args.sample_every_s
            try:
                st = request(args.run_dir, "status", False)[-1]
            except NoAnswer as e:
                problems.append("status at %.0f s: %s" % (now - t0, e))
                st = None
            if st is not None:
                if st["pid"] != pid:
                    problems.append("the service restarted at %.0f s (pid %s -> %s)" % (now - t0, pid, st["pid"]))
                    pid = st["pid"]
                rss, cpu = _proc_sample(pid)
                pct = None
                if cpu is not None and last_cpu is not None and now > last_t:
                    pct = 100.0 * (cpu - last_cpu) / (now - last_t)
                last_cpu, last_t = cpu, now
                cams = {c["label"]: c for c in st["cameras"]}
                row = [round(now - t0, 1), pid, st.get("uptime_s"), rss, cpu, None if pct is None else round(pct, 2), st.get("disk_free_gb"),
                       st.get("frame_path_allocs"), done, failed]
                for l in labels:
                    row += _cam_values(cams[l]) if l in cams else [None] * len(CAM_COLUMNS)
                rows.append((row, st))
                if csv:
                    csv.write(",".join("" if v is None else str(v) for v in row) + "\n")
                    csv.flush()
        if now >= deadline:
            break
        if now >= next_still:
            next_still += args.still_every_s
            if not os.path.isdir(shm):
                os.makedirs(shm, exist_ok=True)
            job("still", "still soak frames=%d dir=%s" % (args.still_frames, shm))
            continue
        if now >= next_record:
            next_record += args.record_every_s
            job("record", "record soak seconds=%g out_fps=%d" % (args.record_seconds, args.record_fps))
            continue
        time.sleep(max(0.0, min(next_sample, next_still, next_record, deadline) - time.monotonic()))
    if csv:
        csv.close()
    try:
        os.rmdir(shm)  # only when empty: --keep leaves the stills there
    except OSError:
        pass

    summary = {"event": "soak", "minutes": args.minutes, "samples": len(rows), "jobs_done": done, "jobs_failed": failed}
    for kind, ts in job_times.items():
        if ts:
            summary["%s_s" % kind] = {"n": len(ts), "mean": round(sum(ts) / len(ts), 3), "max": round(max(ts), 3)}
    if rows:
        (r0, s0), (r1, s1) = rows[0], rows[-1]
        if r0[3] is not None and r1[3] is not None:
            growth = (r1[3] - r0[3]) / 1024.0
            summary["rss_mb"] = {"first": round(r0[3] / 1024.0, 1), "last": round(r1[3] / 1024.0, 1), "growth": round(growth, 2)}
            if growth > args.max_rss_growth_mb:
                problems.append("RSS grew %.1f MB (limit %g)" % (growth, args.max_rss_growth_mb))
        if r0[4] is not None and r1[4] is not None and r1[0] > r0[0]:
            summary["cpu_pct_mean"] = round(100.0 * (r1[4] - r0[4]) / (r1[0] - r0[0]), 2)
        allocs = (s1.get("frame_path_allocs") or 0) - (s0.get("frame_path_allocs") or 0)
        summary["frame_path_allocs"] = allocs
        if allocs:
            problems.append("the frame path allocated %d times" % allocs)
        drops = _drops(s1) - _drops(s0)
        summary["pool_drops"] = drops
        if drops:
            problems.append("%d frames dropped for want of a pool slot" % drops)
        if s0.get("disk_free_gb") is not None and s1.get("disk_free_gb") is not None:
            summary["disk_free_gb"] = {"first": s0["disk_free_gb"], "last": s1["disk_free_gb"]}
        summary["cameras"] = {}
        for c in s1["cameras"]:
            v = _cam_values(c)
            summary["cameras"][c["label"]] = {"state": v[0], "depth_fps": v[1], "color_fps": v[2], "missed": v[4], "index_gaps": v[5],
                                             "tap_dropped": v[7], "depth_cost_us": v[8], "ring_mb": v[9]}
    if not rows:
        problems.append("no status sample")
    summary["problems"] = problems
    summary["ok"] = not problems
    out.write(json.dumps(summary) + "\n")
    out.flush()
    return 0 if not problems else 1


def main(argv=None):
    p = argparse.ArgumentParser(prog="femtoctl.py", description="client of femtod (docs/femtod-protocol.md)")
    p.add_argument("--run-dir", default=DEFAULT_RUN_DIR, help="the service's run directory (default %(default)s)")
    sub = p.add_subparsers(dest="cmd")
    sub.required = True
    sub.add_parser("status")
    sub.add_parser("stop")
    st = sub.add_parser("still")
    st.add_argument("label")
    st.add_argument("--frames", type=int, required=True)
    st.add_argument("--stride", type=int)
    st.add_argument("--pre-max-s", type=float)
    st.add_argument("--max-wait-s", type=float)
    st.add_argument("--ir-every", type=int)
    st.add_argument("--dir")
    st.add_argument("--tar", action="store_true", help="the recording to stdout as tar, then delete it")
    rec = sub.add_parser("record")
    rec.add_argument("label")
    rec.add_argument("--seconds", type=float, required=True)
    rec.add_argument("--out-fps", type=int, required=True)
    rec.add_argument("--ir-every", type=int)
    rec.add_argument("--dir")
    sk = sub.add_parser("soak", help="exercise the service for a while and check it held up")
    sk.add_argument("--minutes", type=float, required=True)
    sk.add_argument("--still-every-s", type=float, default=60.0, help="0: no stills")
    sk.add_argument("--still-frames", type=int, default=15)
    sk.add_argument("--record-every-s", type=float, default=900.0, help="0: no records")
    sk.add_argument("--record-seconds", type=float, default=10.0)
    sk.add_argument("--record-fps", type=int, default=5)
    sk.add_argument("--sample-every-s", type=float, default=10.0)
    sk.add_argument("--csv", help="one row per status sample")
    sk.add_argument("--max-rss-growth-mb", type=float, default=16.0)
    sk.add_argument("--keep", action="store_true", help="keep what the jobs wrote")
    args = p.parse_args(argv)

    if args.cmd == "soak":
        if args.sample_every_s <= 0 or args.minutes < 0:
            p.error("--sample-every-s > 0 and --minutes >= 0")
        return soak(args, sys.stdout)

    to_tar = getattr(args, "tar", False)
    out = sys.stderr if to_tar else sys.stdout
    if args.cmd == "status":
        line, wait = "status", False
    elif args.cmd == "stop":
        line, wait = "stop", True
    else:
        line, wait = job_line(args), True
    try:
        replies = request(args.run_dir, line, wait)
    except NoAnswer as e:
        _say(str(e))
        return 2
    for r in replies[:-1]:
        sys.stderr.write(json.dumps(r) + "\n")  # the accepted line: progress, not the result
    final = replies[-1]
    out.write(json.dumps(final) + "\n")
    out.flush()
    if not final.get("ok"):
        return 1
    if to_tar:
        try:
            roots = ["/dev/shm"]
            status = request(args.run_dir, "status", False)[-1]
            roots.append(status["config"]["recordings_dir"])
        except (NoAnswer, KeyError, ValueError) as e:
            _say("status for recordings_dir: %s (deleting only under /dev/shm)" % e)
        try:
            tar_and_delete(final["dir"], sys.stdout.buffer, roots)
        except (OSError, RuntimeError, KeyError, tarfile.TarError) as e:
            _say("tar: %s" % e)
            return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
