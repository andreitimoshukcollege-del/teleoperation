#!/usr/bin/env python3
"""femtoctl: the reference client of femtod, the resident Femto Bolt service (docs/femtod-protocol.md section 8).

Standard library only, Python 3.8 (the Jetson's).

    femtoctl.py [--run-dir D] status
    femtoctl.py [--run-dir D] still <label> --frames N [--stride K] [--pre-max-s S] [--max-wait-s S] [--ir-every K]
                                            [--dir P] [--tar]
    femtoctl.py [--run-dir D] record <label> --seconds S --out-fps F [--ir-every K] [--dir P]
    femtoctl.py [--run-dir D] stop

It prints the final JSON line and exits 0 on `done` (or a status), 1 on `failed`, and 2 when the service does not
answer. `still --tar` writes the finished recording to stdout as a tar stream (the JSON lines go to stderr) and then
deletes it, so a still can go from the robot to the GPU machine in one pipe:

    ssh robot femtoctl.py still rescan-still --frames 30 --dir /dev/shm/femtod --tar | ssh gpu tar -x
"""

import argparse
import json
import os
import shutil
import socket
import sys
import tarfile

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
    args = p.parse_args(argv)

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
