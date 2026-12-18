#!/usr/bin/env python3
"""The full scan's femtod records, on the robot's side: recon-run.sh runs this with the robot's python3 (`python3 -` over
ssh, standard library only, Python 3.8) to confirm that femtod took a record, and to leave no record behind when the run
fails or is cancelled.

  femtod_job.py accepted LABEL [--within-s S] [--timeout-s T] [--femtoctl P] [--run-dir D]
      waits up to T seconds (default 15) until femtod's status shows a record LABEL running that began at most S
      seconds ago (default 30), or one that has just finished (last_job). Prints `femtod-job: accepted ...`.
      Exit 0 accepted, 1 not seen within T (refused, or another job holds femtod), 2 femtod does not answer.

  femtod_job.py discard LABEL [--dir DIR] [--within-s S] [--femtoctl P] [--run-dir D]
      ends this run's record LABEL if femtod still runs it (begun at most S seconds ago: never another run's job), then
      deletes its folder: DIR (the record's done line), else the folder femtod's stop reply or last_job names. Deletes
      only a folder femtod names `<UTC>-LABEL`, absolute, without '..', inside /dev/shm or femtod's recordings_dir (the
      real path too), never while femtod still writes it. Prints `femtod-job: <what> dir=...`, what being deleted,
      gone, none, refused, kept (femtod still writes it) or failed. Exit 0 deleted, gone or none, 1 otherwise.

Every femtoctl call is bounded (CALL_TIMEOUT_S), so neither command can hang on a stuck femtod.
"""
import argparse
import json
import os
import re
import shutil
import subprocess
import sys
import time

DEFAULT_FEMTOCTL = "~/femto/femtoctl.py"
CALL_TIMEOUT_S = 20.0
DIR_NAME = re.compile(r"^[0-9]{8}T[0-9]{6}Z-[A-Za-z0-9._-]+$")


def say(msg):
    try:
        print("femtod-job: " + msg, flush=True)
    except (OSError, ValueError):
        pass


def femtoctl(a, *words, timeout=None):
    """femtoctl's final JSON line for one short command, or None (no answer, a timeout, not JSON)."""
    timeout = CALL_TIMEOUT_S if timeout is None else timeout
    cmd = [sys.executable, os.path.expanduser(a.femtoctl)]
    if a.run_dir:
        cmd += ["--run-dir", a.run_dir]
    cmd += list(words)
    try:
        r = subprocess.run(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=timeout)
    except (OSError, subprocess.TimeoutExpired):
        return None
    lines = [x for x in r.stdout.decode("utf-8", "replace").splitlines() if x.strip()]
    try:
        return json.loads(lines[-1]) if lines else None
    except ValueError:
        return None


def ours(job, label, within_s):
    """A running job (status's `job`) that is this run's record: the label, and begun at most within_s seconds ago."""
    if not isinstance(job, dict) or job.get("kind") != "record" or job.get("label") != label:
        return False
    el = job.get("elapsed_s")
    return isinstance(el, (int, float)) and 0 <= el <= within_s


def just_finished(last, label, within_s):
    """status's last_job when it is this run's record, finished at most within_s seconds ago."""
    if not isinstance(last, dict) or last.get("kind") != "record" or last.get("label") != label:
        return False
    ago = last.get("finished_s_ago")
    return isinstance(ago, (int, float)) and 0 <= ago <= within_s


def deletable(path, roots, label):
    """The real path of a record folder this script may delete, or None: absolute, no '..', named `<UTC>-label` by
    femtod (before and after resolving links), strictly inside one of roots."""
    p = str(path or "")
    name = os.path.basename(p.rstrip("/"))
    if not p.startswith("/") or ".." in p.split("/") or not DIR_NAME.match(name) or not name.endswith("-" + label):
        return None
    real = os.path.realpath(p)
    rname = os.path.basename(real)
    if not DIR_NAME.match(rname) or not rname.endswith("-" + label):
        return None
    for r in roots:
        r = os.path.realpath(r).rstrip("/") if r else ""
        if r and real.startswith(r + "/"):
            return real
    return None


def roots_of(status):
    roots = ["/dev/shm"]
    try:
        rd = status["config"]["recordings_dir"]
        if isinstance(rd, str) and rd.startswith("/"):
            roots.append(rd)
    except (KeyError, TypeError):
        pass
    return roots


def cmd_accepted(a):
    t_end = time.monotonic() + a.timeout_s
    answered = False
    while True:
        st = femtoctl(a, "status", timeout=min(CALL_TIMEOUT_S, max(1.0, t_end - time.monotonic())))
        if st is not None and st.get("ok"):
            answered = True
            if ours(st.get("job"), a.label, a.within_s):
                say("accepted record=%s elapsed_s=%s" % (a.label, st["job"].get("elapsed_s")))
                return 0
            if just_finished(st.get("last_job"), a.label, a.within_s):
                say("accepted record=%s finished_s_ago=%s" % (a.label, st["last_job"].get("finished_s_ago")))
                return 0
        if time.monotonic() >= t_end:
            if not answered:
                say("no answer record=%s (femtod does not answer)" % a.label)
                return 2
            job = st.get("job") if st else None
            say("not accepted record=%s within_s=%g running=%s" % (
                a.label, a.timeout_s, json.dumps(job, separators=(",", ":")) if job else "none"))
            return 1
        time.sleep(0.3)


def cmd_discard(a):
    st = femtoctl(a, "status")
    stopped_dir = None
    if st is not None and ours(st.get("job"), a.label, a.within_s):
        r = femtoctl(a, "stop")
        if r is not None and r.get("ok") and r.get("dir"):
            stopped_dir = r["dir"]
        say("stopped record=%s (%s)" % (a.label, "done" if stopped_dir else "no done line"))
        st = femtoctl(a, "status")
    if st is None or not st.get("ok"):
        say("refused dir=%s (femtod does not answer: its recordings_dir and its job are unknown)" % (a.dir or "?"))
        return 1
    d = a.dir or stopped_dir
    if not d and just_finished(st.get("last_job"), a.label, a.within_s):
        d = st["last_job"].get("dir")
    if not d:
        say("none record=%s" % a.label)
        return 0
    if ours(st.get("job"), a.label, a.within_s):
        say("kept dir=%s (femtod still writes it)" % d)
        return 1
    real = deletable(d, roots_of(st), a.label)
    if real is None:
        say("refused dir=%s (not a femtod record folder inside %s)" % (d, " or ".join(roots_of(st))))
        return 1
    if not os.path.isdir(real):
        say("gone dir=%s" % real)
        return 0
    try:
        shutil.rmtree(real)
    except OSError as e:
        say("failed dir=%s (%s)" % (real, e))
        return 1
    say("deleted dir=%s" % real)
    return 0


def main(argv=None):
    p = argparse.ArgumentParser(prog="femtod_job.py")
    p.add_argument("cmd", choices=("accepted", "discard"))
    p.add_argument("label")
    p.add_argument("--femtoctl", default=DEFAULT_FEMTOCTL)
    p.add_argument("--run-dir")
    p.add_argument("--within-s", type=float, default=30.0)
    p.add_argument("--timeout-s", type=float, default=15.0)
    p.add_argument("--dir", default="")
    a = p.parse_args(argv)
    if not re.match(r"^[A-Za-z0-9._-]+$", a.label):
        p.error("a femtod label")
    return cmd_accepted(a) if a.cmd == "accepted" else cmd_discard(a)


if __name__ == "__main__":
    sys.exit(main())
