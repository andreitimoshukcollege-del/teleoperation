#!/usr/bin/env python3
"""The live scan as a part of what scan_host.sh starts (docs/adr/0041 section 9): what it needs, its process, and what is said of it.

    scan_live_run.py check  --folder F --scan S --live recording|robot [--from D] [--after D] [--source T] [--joints HOST:PORT] [--second-table]
    scan_live_run.py run    --folder F --socket PATH        starts it, goes on beside it, and ends when it has ended
    scan_live_run.py wait   --folder F                      returns once the first report has reached RobotHost; says what it waits for
    scan_live_run.py status --folder F

check finds the live scan's inputs before anything is started, or says which one is missing and what to do; it leaves them in F/live.json.
D is a folder as `just recon-scan` leaves one per run on the machine with Isaac Sim: rec/<the still>, takes/, and out/calib.json (or calib.json).
The scan file itself says which still and which calibration it was made with, so another run's are refused. Without --from, for the robot, the runs
are looked through for the one that made this scan. --after: for a recording, the changed table: a still, or a folder with one in rec/.
--second-table: a second simulated world plays the robot (second_table.sh); its cameras' sockets are not there yet when check looks.
run ends the live scan when RobotHost or the simulation has ended, and never the other way round: when the live scan ends by itself, F/live.ended and
the last line of F/live.log say so, and why.
Standard library only: it runs with the system's Python, the live scan itself with the scan build's ($RECON_GPU_ENV, a file to source).
"""
import argparse
import ctypes
import glob
import hashlib
import json
import os
import shlex
import signal
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
CAMERAS = ("left", "right")
FEMTOD_DIR = "/run/teleop-femtod"               # femtod's sockets on the robot, as in robot/recon/teleop_recon/live/source.py
STOP_S = 30.0                                   # the live scan is given this long to end after SIGTERM
LOAD_S = float(os.environ.get("SCAN_LIVE_LOAD_S", 180))         # ... to load, and to give its first report; the tests set them
FIRST_S = float(os.environ.get("SCAN_LIVE_FIRST_S", 90))
UNTRIED = "the live scan from the robot's own cameras has NEVER been run at the robot (30 December 2026): expect trouble, and say what you find"


def say(text):
    print(f"[scan-host] {text}", flush=True)


def die(text):
    print(f"[scan-host] error: {text}", file=sys.stderr, flush=True)
    sys.exit(1)


# ---- what it needs ---------------------------------------------------------------------------------------------------

def made_with(scan):
    """(name of the still, sha256 of the calibration) that a scan file was made with, as it says itself."""
    sys.path.insert(0, os.path.join(REPO, "robot", "recon"))
    from teleop_recon import scan_file
    try:
        m = scan_file.load(scan).manifest
        return os.path.basename(m["recordings"][0].rstrip("/")), m["calibration"]["sha256"]
    except (scan_file.ScanFormatError, KeyError, IndexError, TypeError) as e:
        die(f"{scan} does not say which still and which calibration it was made with ({type(e).__name__}: {e}), so the live scan cannot follow it")


def folder_of(text):
    """A path on this machine; gpu: before it is allowed, and without a / at the start it is counted from the home folder."""
    return os.path.join(os.path.expanduser("~"), os.path.expanduser(text.removeprefix("gpu:"))).rstrip("/")


def calibration(run):
    return next((p for p in (run + "/out/calib.json", run + "/calib.json") if os.path.isfile(p)), None)


def sha256(path):
    with open(path, "rb") as f:
        return hashlib.sha256(f.read()).hexdigest()


def is_still(path):
    return any(os.path.isfile(f"{path}/{c}/index_depth.csv") for c in CAMERAS)


def run_that_made(still, calib_sha):
    root = folder_of(os.environ.get("RECON_GPU_RUNS") or "analysis/recon-runs")
    for run in sorted(glob.glob(root + "/*Z-*"), reverse=True):
        c = calibration(run)
        if c and is_still(f"{run}/rec/{still}") and sha256(c) == calib_sha:
            return run
    die(f"no run in {root} made this scan (its still is {still}); only the last few runs are kept there. Give the run's folder on this machine: from=<folder> with "
        "rec/, takes/ and out/calib.json")


def changed_still(text):
    path = folder_of(text)
    stills = [path] if is_still(path) else [p for p in sorted(glob.glob(path + "/rec/*")) if is_still(p)]
    if len(stills) != 1:
        die(f"after={text}: wanted a still of the changed table (a folder with left/ and right/), or a folder with one in rec/; found {len(stills)}")
    return stills[0]


def robot_answers(source):
    """The camera service's sockets are there; nothing is changed on the robot."""
    if os.path.isdir(source):
        missing = [c for c in CAMERAS if not os.path.exists(f"{source}/depth-{c}.sock")]
        if missing:
            die(f"{source} has no depth-{missing[0]}.sock: no camera service has its sockets there")
        return
    target, _, there = source.partition(":")
    if "@" not in target:
        die(f"--source {source}: neither user@host nor a folder with the camera service's sockets")
    say(f"asking the robot's camera service on {target} (up to 15 s)")
    argv = ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=10", "-o", "StrictHostKeyChecking=accept-new", *shlex.split(os.environ.get("RECON_SSH_OPTS", "")),
            target, "ls " + " ".join(shlex.quote(f"{there or FEMTOD_DIR}/depth-{c}.sock") for c in CAMERAS)]
    try:
        r = subprocess.run(argv, stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=30)
    except subprocess.TimeoutExpired:
        die(f"the robot ({target}) did not answer within 30 s: is it on, and on this machine's network?")
    last = (r.stderr.strip().splitlines() or [""])[-1]
    if r.returncode == 255:
        die(f"the robot does not answer this machine over ssh ({last}). Is it on? Does this machine have a key for it? Try here: ssh {target} true")
    if r.returncode:
        die(f"the robot answers, but its camera service has no depth sockets ({last}). On the PC: just femtod-status; if it has no depth tap: just deploy-femtod")


def scan_python():
    env = folder_of(os.environ.get("RECON_GPU_ENV") or "envs/teleop-recon/bin/activate")
    if not os.path.isfile(env):
        die(f"the live scan's Python is not on this machine (no {env}): just recon-setup gpu, or RECON_GPU_ENV=<file to source> before the command, as for just recon-scan")
    return env


def check(a):
    still, calib_sha = made_with(a.scan)
    if a.live == "recording" and not (a.from_ and a.after):
        die("live=recording needs from=<folder with the recordings of the untouched table> and after=<the still of the changed one>, both on the machine with Isaac Sim")
    if a.live == "robot":
        if a.after:
            die("after= goes with live=recording")
        if not a.source:
            die("live=robot needs the robot's address (user@host)")
        if not a.second_table:
            say("NOTE: " + UNTRIED)
        if (a.second_table or os.path.isdir(a.source)) and not a.joints:
            die("a folder with sockets as the source needs --live-joints HOST:PORT")
    run = folder_of(a.from_) if a.from_ else run_that_made(still, calib_sha)
    before, calib, takes = f"{run}/rec/{still}", calibration(run), run + "/takes"
    if not is_still(before):
        die(f"{run} has no rec/{still}, the still this scan was made from")
    if not calib:
        die(f"{run} has neither out/calib.json nor calib.json")
    if sha256(calib) != calib_sha:
        die(f"{calib} is not the calibration this scan was made with: the live scan would see every thing in a wrong place. Take the run that made the scan")
    given = dict(live=a.live, scan=os.path.abspath(a.scan), before=before, calib=calib, takes=takes if os.path.isdir(takes) else None, env=scan_python(),
                 after=changed_still(a.after) if a.live == "recording" else None, source=a.source, joints=a.joints, second_table=a.second_table)
    if a.live == "robot" and not a.second_table:
        robot_answers(a.source)
    say(f"live scan: {'recordings played as if cameras took them now' if a.live == 'recording' else 'the cameras of ' + ('the second table' if a.second_table else a.source)}; still, calibration and joints from {run}")
    with open(a.folder + "/live.json", "w", encoding="utf-8") as f:
        json.dump(given, f, indent=1)


# ---- its process -----------------------------------------------------------------------------------------------------

def stat(pid):
    """(parent, start time) of a process that runs, or None. With its start time a process id is one process."""
    try:
        with open(f"/proc/{pid}/stat") as f:
            s = f.read().rpartition(")")[2].split()
        return None if s[0] in "ZX" else (int(s[1]), s[19])
    except (OSError, IndexError):
        return None


def written_down(folder):
    """{name: runs} of scan_host.sh's list of processes."""
    try:
        with open(folder + "/pids") as f:
            rows = [x.split() for x in f]
    except OSError:
        return {}
    return {r[0]: (stat(r[1]) or (0, None))[1] == r[2] for r in rows if len(r) == 3}


def end_what_is_left():
    """Ends every process that the live scan started and left behind: run is made the parent of those (PR_SET_CHILD_SUBREAPER)."""
    for _ in range(50):
        me, left = os.getpid(), 0
        for p in (int(p) for p in os.listdir("/proc") if p.isdigit()):
            if (stat(p) or (0, None))[0] == me:
                left += 1
                try:
                    os.kill(p, signal.SIGKILL)
                except ProcessLookupError:
                    pass
        if not left:
            return
        time.sleep(0.1)                         # the children of these are ours next


def command(given, folder, socket_path):
    script, more = "scan_live_cameras.py", ["--source", given["source"]]
    if given["joints"]:
        more += ["--joints", given["joints"]]
    if given["live"] == "recording":
        script, more = "scan_live_beside.py", ["--after", given["after"], "--facts", folder + "/live-facts.json", "--calm", os.environ.get("SCAN_LIVE_CALM_S", "10")]
    if given["takes"]:
        more += ["--takes-root", given["takes"]]
    elif given["live"] == "recording":
        more += ["--takes-root", os.path.dirname(given["before"])]
    n = len(os.sched_getaffinity(0))
    pin = [] if n < 24 else ["taskset", "-c", f"0,1,6-{n - 1}"]                   # 2 to 5 are the bridge's
    return ["bash", "-c", '. "$1"; export PYTHONPATH="$2${PYTHONPATH:+:$PYTHONPATH}"; shift 2; exec "$@"', "live-scan", given["env"], os.path.join(REPO, "robot", "recon"),
            *pin, "python", "-W", "ignore", os.path.join(HERE, script), "--scan", folder + "/recon/current.tscan", "--calib", given["calib"], "--before", given["before"],
            "--out", folder + "/live.jsonl", "--socket", socket_path, "--ready", folder + "/live.ready", "--go", folder + "/live.go", "--starts", folder + "/live-starts.jsonl",
            *more]


def last_words(log):
    """The line of its output that says why it ended: the live scan's own word for a failure, else the last one."""
    try:
        with open(log, encoding="utf-8", errors="replace") as f:
            said = [x.strip() for x in f if x.strip() and not x.startswith("[scan-host]")]
    except OSError:
        said = []
    why = [x for x in said[-8:] if x.startswith(("the live scan has ended", "RobotHost takes no more reports"))]
    return (why or said or ["(it said nothing)"])[-1][:400]


def run(a):
    with open(a.folder + "/live.json", encoding="utf-8") as f:
        given = json.load(f)
    log_path, asked = a.folder + "/live.log", []
    for s in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
        signal.signal(s, lambda *_: asked.append(1))
    if ctypes.CDLL(None, use_errno=True).prctl(36, 1, 0, 0, 0):                    # 36: PR_SET_CHILD_SUBREAPER
        die("this system does not let run look after what the live scan starts (prctl)")
    env = {k: v for k, v in os.environ.items() if k not in ("PYTHONPATH", "PYTHONHOME", "VIRTUAL_ENV")}
    env.update(LD_LIBRARY_PATH="", OMP_NUM_THREADS="6", PYTHONUNBUFFERED="1", PYTHONDONTWRITEBYTECODE="1")
    with open(log_path, "w", encoding="utf-8") as log:
        child = subprocess.Popen(command(given, a.folder, a.socket), stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, env=env, cwd=HERE, start_new_session=True)
    with open(a.folder + "/pids", "a") as f:
        f.write(f"livescan {child.pid} {(stat(child.pid) or (0, '-'))[1]}\n")
    names, seen, cause = dict(host="RobotHost", bridge="the simulation"), set(), None

    def gone():
        now = written_down(a.folder)
        seen.update(n for n in names if now.get(n))
        return next((names[n] for n in names if n in seen and not now.get(n)), None)

    while child.poll() is None and not asked and not (cause := gone()):
        time.sleep(0.5)
    if child.poll() is None:
        child.terminate()
        try:
            child.wait(STOP_S)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait()
    elif not asked:
        time.sleep(1.0)                         # RobotHost's end breaks the live scan's connection: which of the two was first?
        cause = gone()
    end_what_is_left()                          # its connection to the robot, for one
    if asked or os.path.exists(a.folder + "/stopping"):
        return
    end = dict(at=time.strftime("%H:%M:%S"), code=child.returncode, cause=cause, last=last_words(log_path))
    with open(a.folder + "/live.ended.new", "w", encoding="utf-8") as f:
        json.dump(end, f)
    os.rename(a.folder + "/live.ended.new", a.folder + "/live.ended")
    with open(log_path, "a", encoding="utf-8") as f:
        f.write(f"[scan-host] {ended(end)}\n")


# ---- what is said of it ----------------------------------------------------------------------------------------------

def ended(e, goes_on=True):
    if e["cause"]:
        return f"the live scan was ended at {e['at']} because {e['cause']} has ended"
    how = f"killed by signal {-e['code']}" if e["code"] < 0 else f"exit code {e['code']}"
    return (f"THE LIVE SCAN HAS STOPPED by itself at {e['at']} ({how}). "
            + ("The simulation goes on, but nothing that changes on the real table reaches it any more. " if goes_on else "") + f"Its last words: {e['last']}")


def ending(folder):
    try:
        with open(folder + "/live.ended", encoding="utf-8") as f:
            return json.load(f)
    except OSError:
        return None


def reports(folder):
    """(how many, how long ago the last one was), or (0, None)."""
    try:
        with open(folder + "/live.jsonl", "rb") as f:
            n = sum(x.count(b"\n") for x in iter(lambda: f.read(1 << 20), b""))
        return n, time.time() - os.path.getmtime(folder + "/live.jsonl") if n else None
    except OSError:
        return 0, None


def status(a):
    if not os.path.exists(a.folder + "/live.json"):
        return
    e = ending(a.folder)
    if e:
        now = written_down(a.folder)
        say(f"live scan: not running. {ended(e, now.get('host') and now.get('bridge'))}")
        if not e["cause"]:
            say(f"live scan: to have it back, stop everything and start again; what it said is in {a.folder}/live.log")
    elif written_down(a.folder).get("livescan"):
        n, ago = reports(a.folder)
        say("live scan: running; " + (f"{n} reports, the last {ago:.1f} s ago" if n else "no report yet") + (f". It is SILENT: {last_words(a.folder + '/live.log')}" if n and ago > 10 else ""))
    else:
        say("live scan: not running")


def wait(a):
    log = a.folder + "/live.log"
    with open(a.folder + "/live.json", encoding="utf-8") as f:
        given = json.load(f)
    robot = given["live"] == "robot" and not given.get("second_table")

    def until(there, seconds, what):
        say(f"waiting for {what}")
        began = told = time.monotonic()
        while not there():
            e, now = ending(a.folder), written_down(a.folder)
            if e:
                die(ended(e, False) + f" (log {log})")
            if not (now.get("host") and now.get("bridge") and now.get("live")):
                die("a part of it has ended meanwhile: " + ", ".join(n for n in ("bridge", "host", "live") if not now.get(n)))
            t = time.monotonic()
            if t - began > seconds:
                die(f"given up after {seconds:.0f} s. The live scan's last words: {last_words(log)} (log {log})"
                    + (". Look at the robot: just femtod-status for the cameras; RobotHost runs there for the arm's joints; the scene watch must not take the joints" if robot else ""))
            if t - told > 15:
                told = t
                say(f"... still waiting after {t - began:.0f} s; it says: {last_words(log)}")
            time.sleep(0.1)

    until(lambda: os.path.exists(a.folder + "/live.ready"), LOAD_S,
          f"the live scan to load the scan and its still: under a minute as a rule, given up after {LOAD_S:.0f} s")
    open(a.folder + "/live.go", "w").close()

    def looked():
        with open(a.folder + "/host.log", encoding="utf-8", errors="replace") as f:
            return reports(a.folder)[0] > 0 and "[live] the live scan is connected" in f.read()
    until(looked, FIRST_S, "the live scan's first look at the table: some seconds as a rule, "
          + (f"given up after {FIRST_S:.0f} s. Too long: the cameras' service or the arm's joints do not answer" if robot else f"given up after {FIRST_S:.0f} s"))
    say("the live scan looks at the table and RobotHost has its reports")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="what", required=True)
    for name, does in (("check", check), ("run", run), ("wait", wait), ("status", status)):
        p = sub.add_parser(name)
        p.set_defaults(does=does)
        p.add_argument("--folder", required=True)
        if name == "check":
            p.add_argument("--scan", required=True), p.add_argument("--live", choices=("recording", "robot"), required=True)
            p.add_argument("--from", dest="from_"), p.add_argument("--after"), p.add_argument("--source"), p.add_argument("--joints")
            p.add_argument("--second-table", action="store_true")
        elif name == "run":
            p.add_argument("--socket", required=True)
    a = ap.parse_args()
    a.does(a)


if __name__ == "__main__":
    main()
