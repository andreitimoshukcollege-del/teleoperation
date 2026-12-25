"""python -m teleop_recon robot-link <command> ...: the PC's side of the recon folder on the robot
(docs/recon-scan-delivery.md sections 1 and 8). Standard library only.

Every write into the robot's folder is a tmp file in that folder and a rename, done on the robot by a small Python
snippet over one ssh command, so RobotHost never reads half a file and every age is on the robot's own clock.

  status         write pipeline.json (the pipeline's state, shown on the headset)
  watch          write watch.json ("scene changed" / "new place", normally the Watch detector's)
  deliver FILE   copy a scan to current.tscan (sha256 checked on the robot, then renamed), keep a copy in
                 $RECON_SESSION_DIR, wait for RobotHost to offer it, optionally fetch it back over the scan port
  robothost      print robothost.json with its age on the robot's clock; exit 3 when RobotHost is not running
  tail-requests  print requests.log's lines (--follow: new ones as they come)
  serve          the re-scan server behind `just recon-serve`: keeps pipeline.json "listening", runs a command per
                 re-scan request
  observe        read the arm through the joint-state observer port (never displaces the headset) and write the
                 joint-probe table a still recording's joints.txt holds
  fetch          fetch the offered scan over the scan port as the headset does, and check its sha256

--host is the robot (user@host, or a bare address for jetson@address; the recipes pass `just _robot-host`'s), or
local:DIR for a folder on this machine standing in for the robot's (headless runs and tests; UDP goes to 127.0.0.1).
Exit codes: 0 done, 1 error, 2 usage, 3 RobotHost not running (or stale), 4 refused (observer, scan check).
"""
import argparse
import base64
import hashlib
import json
import os
import select
import shlex
import subprocess
import sys
import time

STATES = ("idle", "scan_needed", "scanning", "copying", "calibrating", "building", "delivering", "delivered", "failed")
REASONS = {
    "none": 0, "capturefailed": 1, "copyfailed": 2, "wristcalibfailed": 3, "buildfailed": 4, "deliverfailed": 5,
    "scaninvalid": 6, "timeout": 7, "cancelled": 8, "closeheadsetapp": 9, "autorescansoon": 10,
    "headsetconnected": 11, "nosessioncalibration": 12, "other": 255,
}
TEXT_MAX = 62
ROBOTHOST_FRESH_MS = 5000
LISTENING_FRESH_S = 45
LISTENING_REFRESH_S = 15
EX_TEMPFAIL = 75

# Runs on the robot (python3 >= 3.6, standard library): one operation per ssh command.
_REMOTE = r'''
import fcntl, hashlib, json, os, sys, time
op, d = sys.argv[1], os.path.expanduser(sys.argv[2])
os.makedirs(d, exist_ok=True)
def put(name, doc):
    tmp = os.path.join(d, "." + name + ".tmp")
    with open(tmp, "w") as f:
        json.dump(doc, f, separators=(",", ":"))
    os.replace(tmp, os.path.join(d, name))
def load(name):
    p = os.path.join(d, name)
    try:
        st = os.stat(p)
        with open(p) as f:
            doc = json.load(f)
        return doc if isinstance(doc, dict) else None, time.time() - st.st_mtime
    except (OSError, ValueError):
        return None, None
if op == "pipeline":
    upd, keep, listen_fresh = json.loads(sys.argv[3]), sys.argv[4].split(","), float(sys.argv[5])
    with open(os.path.join(d, ".pipeline.lock"), "w") as lk:
        fcntl.flock(lk, fcntl.LOCK_EX)
        old, age = load("pipeline.json")
        doc = {"v": 1, "state": "idle", "reason_code": 0, "text": "", "elapsed_s": 0, "eta_s": 0,
               "video_interrupted": False, "arm_moves": False, "auto": False, "warning": False,
               "listening": False, "calibration_ready": False}
        if old is not None and old.get("v") == 1:
            for k in (doc if "*" in keep else keep):
                if k in old:
                    doc[k] = old[k]
            if "elapsed_s" in keep or "*" in keep:
                doc["elapsed_s"] = int(round(float(doc.get("elapsed_s") or 0) + age))
            if "eta_s" in keep or "*" in keep:
                doc["eta_s"] = max(0, int(round(float(doc.get("eta_s") or 0) - age)))
            if age > listen_fresh and "listening" not in upd:
                doc["listening"] = False
        doc.update(upd)
        put("pipeline.json", doc)
    print(json.dumps(doc))
elif op == "watch":
    put("watch.json", json.loads(sys.argv[3]))
elif op == "robothost":
    doc, age = load("robothost.json")
    print(json.dumps({"doc": doc, "age_ms": None if age is None else int(age * 1000), "now_utc_ms": int(time.time() * 1000)}))
elif op == "deliver-finish":
    sha, tmp = sys.argv[3], os.path.join(d, ".current.tscan.tmp")
    h = hashlib.sha256()
    with open(tmp, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    if h.hexdigest() != sha:
        os.remove(tmp)
        print("sha256 mismatch on the robot: " + h.hexdigest())
        sys.exit(1)
    os.replace(tmp, os.path.join(d, "current.tscan"))
    print("ok")
else:
    print("unknown op " + op)
    sys.exit(2)
'''
_REMOTE_B64 = base64.b64encode(_REMOTE.encode()).decode()


class LinkError(Exception):
    pass


class Link:
    """The robot's recon folder: over ssh, or a local folder (local:DIR)."""

    def __init__(self, host, recon_dir="~/recon", udp_host=None):
        if not host:
            raise LinkError("no robot: pass --host (the recipes pass `just _robot-host`'s address) or local:DIR")
        self.local = host.startswith("local:")
        if self.local:
            self.dir = os.path.expanduser(host[len("local:"):])
            self.target = None
            self.udp_host = udp_host or "127.0.0.1"
        else:
            self.dir = recon_dir
            self.target = host if "@" in host else "jetson@" + host
            self.udp_host = udp_host or self.target.split("@", 1)[1]

    def _argv(self, shell_cmd):
        # RECON_SSH_OPTS: extra ssh options, e.g. recon-run.sh's per-run ControlPath, so its calls share one connection.
        return ["ssh", *shlex.split(os.environ.get("RECON_SSH_OPTS", "")), "-o", "BatchMode=yes", "-o", "ConnectTimeout=10", "-o", "StrictHostKeyChecking=accept-new",
                self.target, shell_cmd]

    def remote(self, op, *args, check=True):
        """Run one operation of the robot-side snippet; returns (exit code, stdout)."""
        if self.local:
            argv = [sys.executable, "-c", _REMOTE, op, self.dir, *map(str, args)]
        else:
            cmd = " ".join(["python3", "-c", shlex.quote(f"import base64;exec(base64.b64decode('{_REMOTE_B64}'))"),
                            shlex.quote(op), self._dir_arg(), *(shlex.quote(str(a)) for a in args)])
            argv = self._argv(cmd)
        p = subprocess.run(argv, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        if check and p.returncode != 0:
            raise LinkError(f"{op} on {self.where()} failed (exit {p.returncode}): {(p.stdout + p.stderr).strip()}")
        return p.returncode, p.stdout

    def _dir_arg(self):
        # "~/recon" is expanded by Python on the robot; quote it so the shell leaves it alone.
        return shlex.quote(self.dir)

    def where(self):
        return self.dir if self.local else f"{self.target}:{self.dir}"

    def push_file(self, src, name):
        """Copy src to <dir>/<name> (streamed: scp is not assumed)."""
        if self.local:
            os.makedirs(self.dir, exist_ok=True)
            with open(src, "rb") as fi, open(os.path.join(self.dir, name), "wb") as fo:
                for b in iter(lambda: fi.read(1 << 20), b""):
                    fo.write(b)
            return
        d = self.dir.replace("~/", "$HOME/", 1) if self.dir.startswith("~/") else shlex.quote(self.dir)
        with open(src, "rb") as fi:
            p = subprocess.run(self._argv(f'mkdir -p {d} && cat > {d}/{shlex.quote(name)}'), stdin=fi,
                               stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        if p.returncode != 0:
            raise LinkError(f"copy to {self.where()} failed (exit {p.returncode}): {p.stderr.strip()}")

    def tail_argv(self, follow):
        f = "requests.log"
        if self.local:
            path = os.path.join(self.dir, f)
            return ["tail", "-n", "0", "-F", path] if follow else ["cat", path]
        d = self.dir.replace("~/", "$HOME/", 1) if self.dir.startswith("~/") else shlex.quote(self.dir)
        return self._argv(f"tail -n 0 -F {d}/{f} 2>/dev/null" if follow else f"cat {d}/{f} 2>/dev/null; true")


def clip_text(s):
    s = "".join(c if 32 <= ord(c) < 127 else "?" for c in (s or ""))
    return s[:TEXT_MAX]


def reason_code(s):
    if s is None or s == "":
        return 0
    if str(s).isdigit():
        return int(s)
    k = str(s).replace("_", "").replace("-", "").lower()
    if k not in REASONS:
        raise LinkError(f"unknown reason {s!r} (one of {', '.join(REASONS)})")
    return REASONS[k]


# ---- pipeline.json ----

def write_status(link, state, reason=None, text=None, elapsed=None, eta=None, **flags):
    """Write pipeline.json. listening and calibration_ready keep their values unless given (listening only while the
    file is under 45 s old); every other key takes its default unless given."""
    if state not in STATES:
        raise LinkError(f"state {state!r} is not one of {', '.join(STATES)}")
    upd = {"state": state, "reason_code": reason_code(reason), "text": clip_text(text),
           "elapsed_s": int(elapsed or 0), "eta_s": int(eta or 0)}
    for k in ("video_interrupted", "arm_moves", "auto", "warning", "listening", "calibration_ready"):
        if flags.get(k) is not None:
            upd[k] = bool(flags[k])
    keep = [k for k in ("listening", "calibration_ready") if k not in upd]
    _, out = link.remote("pipeline", json.dumps(upd), ",".join(keep) or "-", LISTENING_FRESH_S)
    return json.loads(out)


def refresh_listening(link, calibration_ready=None):
    """recon-serve's heartbeat: keep everything (ages elapsed and ETA by the file's age), listening true."""
    upd = {"listening": True}
    if calibration_ready is not None:
        upd["calibration_ready"] = bool(calibration_ready)
    _, out = link.remote("pipeline", json.dumps(upd), "*", LISTENING_FRESH_S)
    return json.loads(out)


def stop_listening(link):
    _, out = link.remote("pipeline", json.dumps({"listening": False}), "*", LISTENING_FRESH_S)
    return json.loads(out)


# ---- robothost.json ----

def read_robothost(link):
    """(doc or None, age_ms or None)."""
    _, out = link.remote("robothost")
    r = json.loads(out)
    return r["doc"], r["age_ms"]


def robothost_fresh(link, max_age_ms=ROBOTHOST_FRESH_MS):
    doc, age = read_robothost(link)
    if doc is None or age is None or age > max_age_ms:
        return None, age
    return doc, age


# ---- deliver ----

def session_dir():
    return os.path.expanduser(os.environ.get("RECON_SESSION_DIR", "~/recon-session"))


def check_scan(path):
    """(bytes, sha256) of a scan file the headset will take, or raises LinkError."""
    from teleop_recon import scan_file
    size = os.path.getsize(path)
    from teleop_recon.recon_wire import MAX_SCAN_BYTES
    if size > MAX_SCAN_BYTES:
        raise LinkError(f"{path}: {size} bytes, over the 32 MiB RobotHost offers")
    with open(path, "rb") as f:
        data = f.read()
    try:
        scan_file.read_scan(data)
    except scan_file.ScanFormatError as e:
        raise LinkError(f"{path}: not a scan the headset takes: {e}")
    return data, hashlib.sha256(data).hexdigest()


def keep_session_copy(path, sha):
    d = session_dir()
    os.makedirs(d, exist_ok=True)
    tmp = os.path.join(d, ".current.tscan.tmp")
    with open(path, "rb") as fi, open(tmp, "wb") as fo:
        fo.write(fi.read())
    os.replace(tmp, os.path.join(d, "current.tscan"))
    with open(os.path.join(d, "current.sha256"), "w") as f:
        f.write(sha + "\n")
    return os.path.join(d, "current.tscan")


def deliver(link, path, wait_offer_s=5.0, fetch_check=False, scan_port=6006, log=print):
    t0 = time.monotonic()
    data, sha = check_scan(path)
    link.push_file(path, ".current.tscan.tmp")
    t_copy = time.monotonic() - t0
    code, out = link.remote("deliver-finish", sha, check=False)
    if code != 0:
        raise LinkError(f"delivery to {link.where()} refused: {out.strip()}")
    kept = keep_session_copy(path, sha)
    log(f"delivered {os.path.basename(path)} ({len(data)} bytes, sha256 {sha[:16]}...) to {link.where()}/current.tscan "
        f"in {t_copy:.1f} s; session copy {kept}")
    offered, t_offer = None, None
    if wait_offer_s > 0:
        deadline = time.monotonic() + wait_offer_s
        while True:
            doc, age = read_robothost(link)
            if doc is None or age is None or age > ROBOTHOST_FRESH_MS:
                log("note: RobotHost is not running (no fresh robothost.json): it offers the scan when it starts")
                break
            if doc.get("offer_sha256") == sha:
                offered, t_offer = True, time.monotonic() - t0
                log(f"RobotHost offers it ({t_offer:.1f} s after the copy began)")
                break
            if time.monotonic() > deadline:
                offered = False
                log(f"warning: RobotHost still offers {str(doc.get('offer_sha256'))[:16]}... after {wait_offer_s:.0f} s "
                    "(state " + str(doc.get("state")) + "): see its log")
                break
            time.sleep(0.5)
    if fetch_check:
        if not offered:
            raise LinkError("fetch check asked for, but RobotHost does not offer the scan")
        from teleop_recon.recon_wire import fetch_scan
        t1 = time.monotonic()
        got = fetch_scan(link.udp_host, sha, port=scan_port)
        dt = time.monotonic() - t1
        if got != data:
            raise LinkError("the scan port served other bytes")
        log(f"fetched back over UDP {link.udp_host}:{scan_port}: {len(got)} bytes in {dt:.2f} s "
            f"({len(got) * 8 / max(dt, 1e-6) / 1e6:.1f} Mbit/s), sha256 matches")
    return sha


# ---- observer ----

def observe_table(host, port, seconds, rate_hz=10):
    """joint-probe's table from the observer port: header lines and one row per motor."""
    from teleop_recon.recon_wire import JointObserver
    rows, frames, t0 = {}, 0, time.monotonic()
    with JointObserver(host, port, rate_hz) as obs:
        for f in obs.frames(seconds):
            frames += 1
            for motor, value, sensed in f["joints"]:
                r = rows.setdefault(motor, {"sensed": False, "last": value, "min": value, "max": value})
                r["sensed"] = r["sensed"] or sensed
                r["last"], r["min"], r["max"] = value, min(r["min"], value), max(r["max"], value)
    dt = time.monotonic() - t0
    lines = [f"joint observer: {frames} frames from {host}:{port} in {dt:.1f} s ({frames / max(dt, 1e-6):.1f} Hz)",
             " motor   sensed      last       min       max"]
    for m in sorted(rows):
        r = rows[m]
        lines.append(f"{m:6d} {'yes' if r['sensed'] else 'no':>8s} {r['last']:9.4f} {r['min']:9.4f} {r['max']:9.4f}")
    return "\n".join(lines) + "\n", frames, rows


# ---- serve ----

def calib_ready(max_age_h=None):
    """True when $RECON_SESSION_DIR/calib.json exists and is younger than RECON_CALIB_MAX_AGE_H (default 12)."""
    if max_age_h is None:
        max_age_h = float(os.environ.get("RECON_CALIB_MAX_AGE_H", "12"))
    p = os.path.join(session_dir(), "calib.json")
    try:
        return time.time() - os.path.getmtime(p) < max_age_h * 3600
    except OSError:
        return False


def parse_request(line):
    """(utc_ms, seq, op, client) or None."""
    p = line.split()
    if len(p) < 3 or not p[0].isdigit() or not p[1].isdigit():
        return None
    return int(p[0]), int(p[1]), p[2], p[3] if len(p) > 3 else ""


def serve(link, rescan_cmd, log=print, stdin_stop=True, max_seconds=None):
    """Keep pipeline.json listening; run rescan_cmd (a shell command) once per batch of rescan requests. Stops on
    Enter, Ctrl+C, or after max_seconds; then writes listening false."""
    log(f"recon-serve: listening on {link.where()}/requests.log; Enter stops")
    tail = subprocess.Popen(link.tail_argv(True), stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
    fd = tail.stdout.fileno()
    buf = b""
    t_start = time.monotonic()
    last_refresh = 0.0
    pending = []
    runs = 0
    try:
        while max_seconds is None or time.monotonic() - t_start < max_seconds:
            now = time.monotonic()
            if now - last_refresh >= LISTENING_REFRESH_S:
                refresh_listening(link, calib_ready())
                last_refresh = now
            watch_stdin = stdin_stop and sys.stdin is not None and sys.stdin.isatty()
            ready, _, _ = select.select([fd] + ([sys.stdin] if watch_stdin else []), [], [], 0.5)
            if watch_stdin and sys.stdin in ready:
                sys.stdin.readline()
                break
            if fd in ready:
                chunk = os.read(fd, 65536)
                if not chunk:
                    raise LinkError(f"lost the request tail (exit {tail.wait()})")
                buf += chunk
            # Every whole line read so far (a pipe read can hold several).
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                req = parse_request(raw.decode("utf-8", "replace"))
                if req is None:
                    continue
                log(f"request {req[1]}: {req[2]} from {req[3]}")
                if req[2] == "rescan":
                    pending.append(req)
                elif req[2] in ("auto-on", "auto-off"):
                    log(f"auto re-scan {req[2][5:]}: RobotHost's own setting; Watch reads it from robothost.json")
            if fd in ready:
                continue  # drain the tail before running, so requests that came together make one run
            if pending:
                seqs = ",".join(str(r[1]) for r in pending)
                pending = []
                runs += 1
                log(f"re-scan for request(s) {seqs}: {rescan_cmd}")
                t0 = time.monotonic()
                rc = subprocess.call(rescan_cmd, shell=True)
                dt = time.monotonic() - t0
                if rc == EX_TEMPFAIL:
                    log(f"re-scan busy (exit 75, another run holds the lock) after {dt:.1f} s")
                else:
                    log(f"re-scan exit {rc} after {dt:.1f} s")
                refresh_listening(link, calib_ready())
                last_refresh = time.monotonic()
    except KeyboardInterrupt:
        pass
    finally:
        tail.terminate()
        tail.wait()
        tail.stdout.close()
        try:
            stop_listening(link)
        except LinkError as e:
            log(f"warning: could not clear listening: {e}")
    log(f"recon-serve: stopped ({runs} re-scan run(s))")
    return 0


# ---- CLI ----

def _flag(p, name, help_):
    p.add_argument("--" + name.replace("_", "-"), dest=name, action=argparse.BooleanOptionalAction, default=None,
                   help=help_)


def build_parser():
    ap = argparse.ArgumentParser(prog="python -m teleop_recon robot-link", description=__doc__.split("\n\n")[0])
    ap.add_argument("--host", default=os.environ.get("RECON_ROBOT_HOST", ""),
                    help="user@host, a bare address (user jetson), or local:DIR (env RECON_ROBOT_HOST)")
    ap.add_argument("--dir", default=os.environ.get("RECON_ROBOT_DIR", "~/recon"),
                    help="the recon folder on the robot (default ~/recon; env RECON_ROBOT_DIR)")
    ap.add_argument("--udp-host", help="address for the scan and observer ports (default: the robot's)")
    sub = ap.add_subparsers(dest="cmd", required=True)

    s = sub.add_parser("status", help="write pipeline.json")
    s.add_argument("--state", required=True, choices=STATES)
    s.add_argument("--reason", help="ReconReason name (CloseHeadsetApp, WristCalibFailed, ...) or number")
    s.add_argument("--text", default="", help=f"shown on the headset, {TEXT_MAX} printable ASCII at most")
    s.add_argument("--elapsed", type=float, default=0)
    s.add_argument("--eta", type=float, default=0)
    for k, h in (("video_interrupted", "the camera senders are stopped"), ("arm_moves", "the arm moves"),
                 ("auto", "an automatic run (AutoTriggered)"), ("warning", "a warning stands (Warning)"),
                 ("listening", "a recon-serve loop listens (kept unless given)"),
                 ("calibration_ready", "a session calibration exists (kept unless given)")):
        _flag(s, k, h)

    w = sub.add_parser("watch", help="write watch.json")
    w.add_argument("--changed", action="store_true")
    w.add_argument("--new-place", action="store_true")
    w.add_argument("--sha", default="", help="the offered scan's sha256 the verdict is about")
    w.add_argument("--score", type=float, default=0.0)
    w.add_argument("--text", default="")
    w.add_argument("--parts", default="", help="comma-separated part indices, at most 4")
    w.add_argument("--auto-rescan-in", type=float, help="seconds left of an auto re-scan countdown")

    d = sub.add_parser("deliver", help="put a scan on the robot")
    d.add_argument("file")
    d.add_argument("--wait-offer", type=float, default=5.0, help="seconds to wait for RobotHost to offer it (0: no wait)")
    d.add_argument("--fetch-check", action="store_true", help="then fetch it over the scan port and compare")
    d.add_argument("--scan-port", type=int, default=6006)

    r = sub.add_parser("robothost", help="print robothost.json and its age")
    r.add_argument("--get", help="print this key's value alone (true/false for booleans)")
    r.add_argument("--max-age-ms", type=int, default=ROBOTHOST_FRESH_MS)

    t = sub.add_parser("tail-requests", help="print requests.log")
    t.add_argument("--follow", action="store_true")

    v = sub.add_parser("serve", help="keep listening and run a re-scan per request")
    v.add_argument("--rescan-cmd", required=True, help="shell command run per batch of rescan requests")
    v.add_argument("--seconds", type=float, help="stop after this long (tests)")

    o = sub.add_parser("observe", help="the arm's joints through the observer port, as a joint-probe table")
    o.add_argument("--seconds", type=float, default=3.0)
    o.add_argument("--rate", type=int, default=10)
    o.add_argument("--port", type=int, default=6010)
    o.add_argument("--out", help="write the table here (a still recording's joints.txt); else print it")

    f = sub.add_parser("fetch", help="fetch the offered scan over the scan port")
    f.add_argument("--sha", help="the scan's sha256 (default: robothost.json's offer_sha256)")
    f.add_argument("--port", type=int, default=6006)
    f.add_argument("--out", help="write it here")
    return ap


def main(argv=None):
    a = build_parser().parse_args(argv)
    try:
        link = Link(a.host, a.dir, a.udp_host)
        if a.cmd == "status":
            doc = write_status(link, a.state, a.reason, a.text, a.elapsed, a.eta, video_interrupted=a.video_interrupted,
                               arm_moves=a.arm_moves, auto=a.auto, warning=a.warning, listening=a.listening,
                               calibration_ready=a.calibration_ready)
            print(f"status: {doc['state']}" + (f" ({doc['text']})" if doc["text"] else ""), file=sys.stderr)
            return 0
        if a.cmd == "watch":
            parts = [int(x) for x in a.parts.split(",") if x.strip()][:4]
            doc = {"v": 1, "changed": a.changed, "new_place": a.new_place, "scan_sha256": a.sha.lower(),
                   "score": a.score, "text": clip_text(a.text), "changed_parts": parts}
            if a.auto_rescan_in is not None:
                doc["auto_rescan_in_s"] = a.auto_rescan_in
            link.remote("watch", json.dumps(doc))
            return 0
        if a.cmd == "deliver":
            print(deliver(link, a.file, a.wait_offer, a.fetch_check, a.scan_port))
            return 0
        if a.cmd == "robothost":
            doc, age = read_robothost(link)
            if doc is None:
                print(f"RobotHost is not running: no robothost.json in {link.where()}", file=sys.stderr)
                return 3
            stale = age is None or age > a.max_age_ms
            if a.get:
                if stale:
                    print(f"RobotHost is not running: robothost.json is {age} ms old", file=sys.stderr)
                    return 3
                val = doc.get(a.get)
                print(json.dumps(val) if isinstance(val, (bool, type(None))) else val)
                return 0
            print(json.dumps(dict(doc, age_ms=age), indent=1))
            if stale:
                print(f"RobotHost is not running: robothost.json is {age} ms old", file=sys.stderr)
                return 3
            return 0
        if a.cmd == "tail-requests":
            return subprocess.call(link.tail_argv(a.follow))
        if a.cmd == "serve":
            return serve(link, a.rescan_cmd, max_seconds=a.seconds)
        if a.cmd == "observe":
            from teleop_recon.recon_wire import ObserverError
            try:
                table, frames, rows = observe_table(link.udp_host, a.port, a.seconds, a.rate)
            except ObserverError as e:
                print(f"observe: {e}", file=sys.stderr)
                return 4
            if not all(m in rows for m in (1, 2, 3, 4)):
                print("observe: no readings for motors 1-4", file=sys.stderr)
                return 1
            if a.out:
                tmp = a.out + ".tmp"
                with open(tmp, "w") as fo:
                    fo.write(table)
                os.replace(tmp, a.out)
            print(table, end="")
            return 0
        if a.cmd == "fetch":
            from teleop_recon.recon_wire import fetch_scan, FetchError
            sha = a.sha
            if not sha:
                doc, age = robothost_fresh(link)
                if doc is None:
                    print("RobotHost is not running (no fresh robothost.json)", file=sys.stderr)
                    return 3
                sha = doc.get("offer_sha256") or ""
                if not sha:
                    print("RobotHost offers no scan", file=sys.stderr)
                    return 1
            t0 = time.monotonic()
            try:
                data = fetch_scan(link.udp_host, sha, port=a.port)
            except FetchError as e:
                print(f"fetch: {e}", file=sys.stderr)
                return 4
            dt = time.monotonic() - t0
            if a.out:
                with open(a.out, "wb") as fo:
                    fo.write(data)
            print(f"fetched {len(data)} bytes in {dt:.2f} s, sha256 {sha}")
            return 0
    except LinkError as e:
        print(f"robot-link: {e}", file=sys.stderr)
        return 1
    return 2


if __name__ == "__main__":
    sys.exit(main())
