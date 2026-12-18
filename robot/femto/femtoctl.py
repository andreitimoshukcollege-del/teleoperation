#!/usr/bin/env python3
"""femtoctl: the reference client of femtod, the resident Femto Bolt service (docs/femtod-protocol.md section 8).

Standard library only, Python 3.8 (the Jetson's).

    femtoctl.py [--run-dir D] status
    femtoctl.py [--run-dir D] still <label> --frames N [--stride K] [--pre-max-s S] [--max-wait-s S] [--ir-every K]
                                            [--dir P] [--tar [--keep] [--color-frames K]]
    femtoctl.py [--run-dir D] record <label> --seconds S --out-fps F [--ir-every K] [--dir P]
    femtoctl.py [--run-dir D] stop
    femtoctl.py [--run-dir D] soak --minutes M [--still-every-s S] [--still-frames N] [--record-every-s S]
                                   [--record-seconds S] [--record-fps F] [--sample-every-s S] [--csv FILE]
                                   [--max-rss-growth-mb MB] [--keep]

It prints the final JSON line and exits 0 on `done` (or a status), 1 on `failed`, and 2 when the service does not
answer. Every wait is bounded except a record's with --seconds 0: 10 s for the first reply; after the accepted line,
the job's own limit (a still's max_wait_s, a record's seconds) plus FINAL_MARGIN_S (60 s); 120 s for `stop`'s reply
(the record's done line, after its writers drain). A femtod alive but stuck after accepting is "not answering". `still --tar` writes the recording to stdout as a tar stream while it is captured (each frame's files as
femtod finishes them, the index CSVs and JSON files after the done line) and then deletes it (--keep: leaves it); the
JSON lines go to stderr. A still goes from the robot to the GPU machine in one pipe, its copy overlapping its capture:

    ssh robot femtoctl.py still rescan-still --frames 30 --dir /dev/shm/femtod --tar | ssh gpu tar -x

Once that stream has begun, any failure (a failed line, femtod gone, or no final line within the bound above) exits
1, ends the stream with a block that is no tar header (no end-of-archive), so the far side's tar reports it broken,
and deletes the partial recording (unless --keep); nothing reaches stdout before the accepted line. Deleting the
recording after a still that was delivered whole is best effort: a failure is a warning on stderr, and the exit is 0.

`--color-frames K` (with --tar) streams only the colour frames a re-scan's build reads: the K frame numbers its colour
plate takes from a still of N frames (plate_frames below; teleop_recon/build.py plate_of, PLATE_FRAMES), and only
their rows of each camera's index_color.csv. Every depth frame, and every other file, is streamed as before; the
recording on the robot stays whole (with --keep). 0, the default, streams every colour frame.

`soak` (`just femtod-soak`) exercises a running service for a while: a still every --still-every-s (to /dev/shm), a
record every --record-every-s (to its recordings_dir), each deleted once done unless --keep, and the status sampled
every --sample-every-s (one CSV row each: the service's RSS and CPU from /proc, every camera's measured rates and
drop counters, the disk). It prints a summary JSON line and exits 0 when the service stayed up (same pid, always
answering), every job finished, no frame was dropped for want of a pool slot, the frame path allocated nothing, and
its RSS grew by at most --max-rss-growth-mb after the first sample; 1 otherwise; 2 when the service never answered.
"""

import argparse
import csv
import io
import json
import os
import shutil
import socket
import sys
import tarfile
import threading
import queue
import time

DEFAULT_RUN_DIR = "/run/teleop-femtod"
CONNECT_TIMEOUT_S = 10.0  # the service answers every request at once; only a job's final line takes longer
# How long a job's final line may take after its accepted line, beyond the job's own limit (a still's max_wait_s, a
# record's seconds): the IR switch-on (up to 5 s), the writers' drain and the index files. A femtod alive but stuck
# after accepting is then a NoAnswer, not a client waiting for ever. FEMTOCTL_FINAL_MARGIN_S overrides it (the tests).
FINAL_MARGIN_S = float(os.environ.get("FEMTOCTL_FINAL_MARGIN_S", "60"))
# `stop`: its reply is the record's done line, after the writers drain what the record holds (its ring and queues).
STOP_TIMEOUT_S = float(os.environ.get("FEMTOCTL_STOP_TIMEOUT_S", "120"))


class NoAnswer(Exception):
    pass


def _say(msg):
    sys.stderr.write("femtoctl: %s\n" % msg)


def request(run_dir, line, wait_final):
    """Sends one request; returns the reply lines as parsed JSON (the accepted and final lines for a job)."""
    return list(replies(run_dir, line, wait_final))


def final_timeout(accepted):
    """Seconds to wait for a job's final line after its accepted line, or None (a record with seconds=0 runs until
    stopped): the job's own limit plus FINAL_MARGIN_S. A still: its max_wait_s (femtod fails it then), or, from a femtod
    whose accepted line does not carry it, twice its wait_s; a record: its seconds."""
    if "frames" in accepted or accepted.get("job") == "still":
        limit = accepted.get("max_wait_s")
        if limit is None:
            limit = 2.0 * float(accepted.get("wait_s") or 0)
        return float(limit) + FINAL_MARGIN_S
    seconds = float(accepted.get("seconds") or 0)
    return seconds + FINAL_MARGIN_S if seconds > 0 else None


def replies(run_dir, line, wait_final):
    """Sends one request; yields the reply lines as parsed JSON as they come (the accepted and final lines for a job).
    Every wait is bounded but a record's with seconds=0: CONNECT_TIMEOUT_S for the first line, final_timeout after an
    accepted line, STOP_TIMEOUT_S for `stop`'s reply. A bound passed raises NoAnswer."""
    path = os.path.join(run_dir, "control.sock")
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    wait_s = STOP_TIMEOUT_S if line.split()[:1] == ["stop"] else CONNECT_TIMEOUT_S
    s.settimeout(wait_s)
    try:
        s.connect(path)
        s.sendall((line + "\n").encode("utf-8"))
    except OSError as e:
        s.close()
        raise NoAnswer("%s: %s" % (path, e))
    buf = b""
    try:
        while True:
            try:
                chunk = s.recv(65536)
            except socket.timeout:
                raise NoAnswer("no reply from %s within %.0f s" % (path, wait_s))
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
                yield msg
                if not wait_final or not msg.get("ok") or msg.get("event") in ("done", "status"):
                    return
                if msg.get("event") == "accepted":
                    wait_s = final_timeout(msg)  # the job's own limit (max_wait_s, seconds) and a margin
                    s.settimeout(wait_s)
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
    """Writes the finished folder as a tar stream, then deletes it: only a recording folder strictly inside one of roots
    (the service's recordings_dir and /dev/shm, the only parents it writes to). The non-streamed form of `still --tar`
    (StillStream), kept as its reference: the tests check the two give the same members."""
    real = os.path.realpath(folder)
    if not os.path.isdir(real):
        raise RuntimeError("%s is not a folder" % folder)
    with tarfile.open(fileobj=out, mode="w|") as tf:
        tf.add(real, arcname=os.path.basename(real))
    out.flush()
    _delete(real, roots)


POLL_S = 0.02  # how often a streamed still looks for frame files that have appeared since
# What a streamed still writes when it fails after its tar began: a block that is no tar header (its checksum is wrong),
# so GNU tar on the far side reports the archive broken instead of ending at the last whole member. The exit code (1) is
# the real signal.
BROKEN_BLOCK = (b"femtoctl: the still failed; this tar stream is incomplete\n").ljust(512, b"\xff")


def _inside(real, roots):
    return any(real.startswith(os.path.realpath(r).rstrip("/") + "/") for r in roots)


def _delete_roots(run_dir):
    roots = ["/dev/shm"]
    try:
        roots.append(request(run_dir, "status", False)[-1]["config"]["recordings_dir"])
    except (NoAnswer, KeyError, ValueError, IndexError) as e:
        _say("status for recordings_dir: %s (deleting only under /dev/shm)" % e)
    return roots


def _delete(real, roots):
    """Deletes a recording folder inside roots. A failure is a warning, never an exception: by then the still was
    delivered (or had already failed), and the exit code says that, not whether the clean-up worked (a parent the
    client cannot write, as femtod's /dev/shm/femtod was root's before round 3)."""
    if not _inside(real, roots):
        _say("not deleting %s: not inside %s" % (real, " or ".join(roots)))
        return False
    try:
        if os.path.isdir(real):
            shutil.rmtree(real)
    except OSError as e:
        _say("WARNING: could not delete %s: %s (left in place)" % (real, e))
        return False
    return True


def _discard_partial(args, job_dir):
    """A still that failed after femtod accepted it: its partial recording goes too (unless --keep), since a femtod
    that died mid-capture cannot clean up after itself and nothing else would (found in the pipeline's broken-still
    run, 2026-12-18). Only inside the allowed roots, as for a finished still."""
    if args.keep or not job_dir:
        return
    real = os.path.realpath(job_dir)
    if os.path.isdir(real):
        _delete(real, _delete_roots(args.run_dir))


def _round_half_even(num, den):
    """num / den (den > 0) rounded to an integer, halves to even, in exact arithmetic."""
    q, r = divmod(num, den)
    if 2 * r > den or (2 * r == den and q % 2):
        q += 1
    return q


def plate_frames(n, k):
    """The frame numbers (0..n-1, ascending) a re-scan's build reads colour from in a still of n frames when its plate
    takes up to k: teleop_recon/build.py plate_of's np.unique(np.linspace(0, n - 1, min(n, k)).round()), in exact
    arithmetic (numpy rounds halves to even, as this does). robot/femto/tests pins the two equal for the build's k."""
    m = min(n, k)
    if m <= 0:
        return []
    if m == 1:
        return [0]
    return sorted({_round_half_even(i * (n - 1), m - 1) for i in range(m)})


def _color_number(name):
    """The frame number of a colour file name (color/NNNNNN.<ext> or NNNNNN.<ext>), else None."""
    stem = name.rsplit("/", 1)[-1].split(".", 1)[0]
    return int(stem) if stem.isdigit() else None


def filter_index(data, keep):
    """An index_color.csv's bytes without the rows of colour frames whose number is not in keep; the header and every
    kept line byte for byte. A row whose file is no numbered colour frame is kept."""
    lines = data.splitlines(keepends=True)
    if not lines:
        return data
    header = next(csv.reader([lines[0].decode("utf-8")]))
    if "file" not in header:
        return data
    col = header.index("file")
    out = [lines[0]]
    for ln in lines[1:]:
        row = next(csv.reader([ln.decode("utf-8")]), [])
        if len(row) > col and row[col].startswith("color/"):
            num = _color_number(row[col])
            if num is not None and num not in keep:
                continue
        out.append(ln)
    return b"".join(out)


class StillStream:
    """A still's folder as one tar stream while femtod writes it (docs/femtod-protocol.md section 8): the folder's
    entry at once, each frame file (<camera>/<stream>/<name>, which femtod renames into place whole) as it appears,
    and once the job is done, everything not yet sent (calibration.json, the index CSVs, summary.json, still.json).
    The members and their headers are the same as tar_and_delete's for the finished folder, in another order, except
    with color_keep: then only the colour frames numbered in it are sent, and each camera's index_color.csv without the
    rows of the others (--color-frames)."""

    def __init__(self, folder, out, color_keep=None):
        self.real = os.path.realpath(folder)
        self.top = os.path.basename(self.real)
        self.out = out
        # bufsize 512: tarfile's stream writer hands on everything but the last block at once
        self.tf = tarfile.open(fileobj=out, mode="w|", bufsize=tarfile.BLOCKSIZE)
        self.sent = set()
        self.frames = 0
        self.color_keep = None if color_keep is None else frozenset(color_keep)
        self.skipped = set()   # colour frames not sent (<camera>/color/<name>)
        self._add("")

    def _skip(self, rel):
        """A colour frame the build does not read (color_keep): <camera>/color/NNNNNN.<ext> with NNNNNN not kept."""
        if self.color_keep is None:
            return False
        if rel in self.skipped:
            return True
        parts = rel.split("/")
        if len(parts) != 3 or parts[1] != "color":
            return False
        num = _color_number(parts[2])
        if num is None or num in self.color_keep:
            return False
        self.skipped.add(rel)
        return True

    def _add_index(self, rel):
        """A camera's index_color.csv without the rows of the colour frames not sent."""
        if rel in self.sent:
            return
        self._add(os.path.dirname(rel))
        path = os.path.join(self.real, rel)
        with open(path, "rb") as f:
            data = filter_index(f.read(), self.color_keep)
        ti = self.tf.gettarinfo(path, arcname=self.top + "/" + rel)
        ti.size = len(data)
        self.tf.addfile(ti, io.BytesIO(data))
        self.sent.add(rel)

    def _add(self, rel):
        """Sends one entry (and the folders above it first); recursive=False: folders are only their header."""
        if rel in self.sent:
            return
        parent = os.path.dirname(rel)
        if rel and parent not in self.sent:
            self._add(parent)
        self.tf.add(os.path.join(self.real, rel) if rel else self.real, arcname=self.top + ("/" + rel if rel else ""), recursive=False)
        self.sent.add(rel)

    def frames_now(self):
        """Sends the frame files that have appeared since the last call. Returns how many."""
        n = 0
        try:
            cams = sorted(e.name for e in os.scandir(self.real) if e.is_dir(follow_symlinks=False))
        except FileNotFoundError:
            return 0
        for cam in cams:
            try:
                streams = sorted(e.name for e in os.scandir(os.path.join(self.real, cam)) if e.is_dir(follow_symlinks=False))
            except FileNotFoundError:
                continue
            for st in streams:
                d = os.path.join(self.real, cam, st)
                try:
                    names = sorted(e.name for e in os.scandir(d) if not e.name.startswith(".") and e.is_file(follow_symlinks=False))
                except FileNotFoundError:
                    continue
                for name in names:
                    rel = cam + "/" + st + "/" + name
                    if rel not in self.sent and not self._skip(rel):
                        self._add(rel)
                        n += 1
        if n:
            self.out.flush()
        self.frames += n
        return n

    def finish(self):
        """After the done line: the frames not yet sent, then everything else, then the end of the archive."""
        self.frames_now()
        for dirpath, dirs, files in os.walk(self.real):
            dirs.sort()
            base = os.path.relpath(dirpath, self.real)
            base = "" if base == "." else base + "/"
            self._add(base.rstrip("/"))
            for f in sorted(files):
                rel = base + f
                if self._skip(rel):
                    continue
                if self.color_keep is not None and f == "index_color.csv" and rel.count("/") == 1:
                    self._add_index(rel)
                else:
                    self._add(rel)
        self.tf.close()
        self.out.flush()

    def broken(self):
        """The still failed after the stream began: no end-of-archive, a block no tar reads as a header instead."""
        try:
            self.tf.fileobj.write(BROKEN_BLOCK)
            self.tf.fileobj.close()  # hands on what it holds; leaves our stdout open
            self.out.flush()
        except (OSError, ValueError):
            pass


def still_tar(args, line, out):
    """`still --tar`: the recording to `out` as a tar stream while it is captured, then deleted. The JSON lines go to
    stderr. Exit codes as main's, except that once the stream has begun a failure of any kind is 1."""
    q = queue.Queue()

    def reader():
        try:
            for m in replies(args.run_dir, line, True):
                q.put(("msg", m))
        except NoAnswer as e:
            q.put(("noanswer", str(e)))
        except ValueError as e:  # a line that is not JSON
            q.put(("noanswer", "bad reply: %s" % e))
        q.put(("end", None))

    threading.Thread(target=reader, daemon=True).start()

    def say_line(m):
        sys.stderr.write(json.dumps(m) + "\n")
        sys.stderr.flush()

    kind, m = q.get()
    if kind != "msg":
        _say(m or "no reply")
        return 2
    say_line(m)
    if not m.get("ok"):
        return 1
    final = None
    stream = None
    problem = None
    job_dir = m.get("dir") if m.get("event") == "accepted" else None
    keep = plate_frames(args.frames, args.color_frames) if getattr(args, "color_frames", 0) else None
    if m.get("event") == "accepted" and m.get("dir"):
        try:
            stream = StillStream(m["dir"], out, keep)
        except (OSError, tarfile.TarError) as e:
            problem = "tar: %s" % e
    elif m.get("event") == "done":
        final = m
    while final is None:
        if stream is not None and problem is None:
            try:
                stream.frames_now()
            except (OSError, tarfile.TarError) as e:  # stdout closed, or femtod removed a failed still under us
                problem = "tar: %s" % e
        try:
            kind, m = q.get(timeout=POLL_S)
        except queue.Empty:
            continue
        if kind == "msg":
            say_line(m)
            if not m.get("ok") or m.get("event") == "done":
                final = m
        else:
            _say(m or "the service closed the connection before its final reply")
            if stream is not None:
                stream.broken()
                _discard_partial(args, job_dir)
                return 1
            return 2
    if not final.get("ok"):
        if stream is not None:
            stream.broken()
        _discard_partial(args, job_dir)
        return 1
    real = os.path.realpath(final["dir"])
    roots = _delete_roots(args.run_dir)
    try:
        if problem is not None:
            raise RuntimeError(problem)
        if stream is None:  # a femtod whose accepted line names no folder: the finished folder, as before
            with tarfile.open(fileobj=out, mode="w|") as tf:
                tf.add(real, arcname=os.path.basename(real))
            out.flush()
        else:
            stream.finish()
    except (OSError, RuntimeError, tarfile.TarError) as e:
        _say(str(e))
        if stream is not None:
            stream.broken()
        if not args.keep:
            _delete(real, roots)
        return 1
    if not args.keep:
        _delete(real, roots)
    return 0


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
                try:
                    shutil.rmtree(real)
                except OSError as e:
                    problems.append("could not delete %s: %s" % (real, e))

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
    st.add_argument("--tar", action="store_true", help="the recording to stdout as tar while it is captured, then delete it")
    st.add_argument("--keep", action="store_true", help="with --tar: keep the recording after streaming it")
    st.add_argument("--color-frames", type=int, default=0, metavar="K",
                    help="with --tar: only the colour frames a re-scan's build reads when its plate takes K (0: all)")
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
    if to_tar:
        return still_tar(args, job_line(args), sys.stdout.buffer)
    out = sys.stdout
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
    return 0


if __name__ == "__main__":
    sys.exit(main())
