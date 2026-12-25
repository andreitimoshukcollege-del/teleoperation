#!/usr/bin/env python3
"""The re-scan's still on the robot, through femtod (docs/recon-scan-delivery.md section 8, docs/femtod-protocol.md).

recon-run.sh sends this file over ssh to the robot's python3 (3.8, standard library only), so nothing new is deployed:

    ssh robot python3 - --frames 70 [--stride 1] [--pre-max-s 0] ... < rescan_still.py | <tar readers>

It:
  1. reads ~/recon/robothost.json's arm block (RobotHost's ArmIdleTracker) and lowers --pre-max-s to how long the arm has
     been idle, less a margin (0 without a fresh block);
  2. runs `femtoctl.py still <label> --frames N --stride K --pre-max-s P --dir /dev/shm/femtod --tar` and passes its tar
     through to stdout as it comes: femtoctl streams the frames while they are captured (its JSON lines, accepted
     then done or failed, all on stderr), or, from a femtod older than that, tars the finished still after done.
     With --color-frames K (recon-run.sh passes the build's PLATE_FRAMES) femtoctl streams only the K colour frames the
     build's plate reads (femtoctl.py's --color-frames; the scan is the same byte for byte): about 18 % fewer bytes
     for 70 frames, which matters on a slow link (the lab VPN, ~2.4 MB/s). A femtoctl without that option gets every
     colour frame (a note says so);
  3. checks that the arm stayed idle from the start of the still's span to its end, by the same block;
  4. appends <still>/joints.txt (joint-probe's table, the build masks the arm with it) as a second tar archive, so readers
     use `tar -x -i`.

Status goes to stderr as `rescan-still: <word> key=value ...` lines, which the PC turns into the headset's ETA and its
stage timings: requested, accepted (femtod took the still), streaming (the tar's first byte: during the capture with a
streaming femtoctl, after it otherwise), captured (femtoctl's done line: the capture has ended), joints, done (the
stream has ended), error. femtoctl's own stderr is relayed as `femtoctl: ...`.

Exit: 0 done; 1 femtoctl failed (or its stream broke, or it outlived the still's own limit by WATCHDOG_GRACE_S and was
killed): when it had begun, stdout holds part of a tar that ends in a broken block, and the error line names the still
(still=<name>) so the PC deletes its partial copies; the verdict is this exit code, never a tar reader's; 2 femtod did
not answer, nothing was written to stdout, so the PC records the old way; 3 the arm moved during the still; 5 no joint
sample covers the still's end (the tar is complete without joints.txt; the PC fails the run, since the arm's stillness
over the still is unproven); 4 robothost.json has no fresh arm block, nothing was started (the PC watches the joints
itself and calls again with --no-arm-check).

After femtod accepted the still, every failure leaves no recording on the robot: femtoctl deletes its partial still, and
this script deletes the accepted folder itself when femtoctl could not (killed by the watchdog), inside /dev/shm or --dir
only and only by a folder name femtod makes (<UTC>-<label>). A PC that went away (stdout closed) ends femtoctl gently,
by closing its stdout: femtoctl then deletes the still once femtod's job ends, which SIGKILL would have prevented.
"""

import argparse
import io
import json
import os
import re
import select
import shutil
import subprocess
import sys
import tarfile
import threading
import time

TAG = "rescan-still:"
# RobotHost composes the arm block once a second and its folder thread writes robothost.json once a second, unsynchronised,
# so the newest sample a reader sees is up to about 2 s old (plus the servo feedback's ~0.1 s) on a healthy host.
FEEDBACK_MAX_AGE_S = 2.5   # a block whose newest sample is older than this: RobotHost or its feedback has stopped
POST_WAIT_S = 4.0          # how long to wait for a block that covers the end of the still (normally there by the time
                           # the tar has streamed)
FUTURE_TOL_S = 0.5         # a block newer than now by more than this was written before a reboot (CLOCK_MONOTONIC restarts
                           # at boot and the old robothost.json stays until RobotHost writes again): stale, not fresh
WATCHDOG_GRACE_S = float(os.environ.get("RESCAN_STILL_GRACE_S", "30"))
                           # femtoctl alive this long past the still's own limit (max_wait_s, by default N*K/fps + 5 s, as
                           # femtod's): a femtod stuck after accepting; femtoctl is killed and the still deleted here
# Where `just deploy-femtod` installs femtoctl on the robot (next to femtod.conf); a test pins the two together.
DEFAULT_FEMTOCTL = "~/femto/femtoctl.py"
# The folder names femtod makes (docs/femtod-protocol.md section 1: <UTC>-<label>): the only ones this script deletes.
STILL_DIR_NAME = re.compile(r"^[0-9]{8}T[0-9]{6}Z-[A-Za-z0-9._-]+$")


_SAY = threading.Lock()   # the relay thread and the main thread both report


def say(word, **kv):
    line = " ".join([TAG, word] + ["%s=%s" % (k, v) for k, v in kv.items()]) + "\n"
    with _SAY:
        try:
            sys.stderr.write(line)
            sys.stderr.flush()
        except (OSError, ValueError):   # the PC went away: the cleanup that follows must still run
            pass


def femtoctl_has(path, option):
    """Whether the robot's femtoctl.py knows a command-line option (an older one exits 2 on it, which reads as femtod
    not answering): by its text, without starting a second Python on the Jetson."""
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            return ("\"%s\"" % option) in f.read()
    except OSError:
        return False


def still_name(path):
    """The still folder's name from a path femtod reports, or "" when it is not one plain name."""
    n = os.path.basename(str(path or "").rstrip("/"))
    return n if n not in ("", ".", "..") else ""


def deletable(path, roots):
    """The real path of a still folder this script may delete, or None: absolute, no '..', a name femtod makes, strictly
    inside one of roots (/dev/shm and --dir)."""
    p = str(path or "")
    if not p.startswith("/") or ".." in p.split("/") or not STILL_DIR_NAME.match(os.path.basename(p.rstrip("/"))):
        return None
    real = os.path.realpath(p)
    if not STILL_DIR_NAME.match(os.path.basename(real)):
        return None
    for r in roots:
        r = os.path.realpath(r).rstrip("/")
        if r and real.startswith(r + "/"):
            return real
    return None


def discard(path, roots):
    """Deletes a failed still's folder on the robot if femtoctl left it. Returns what it did: deleted, gone, refused."""
    real = deletable(path, roots)
    if real is None:
        return "refused" if path else "none"
    if not os.path.isdir(real):
        return "gone"
    try:
        shutil.rmtree(real)
    except OSError:
        return "failed"
    return "deleted"


def stale(arm, now):
    """True when the block cannot vouch for the arm now: too old, or from the future (written before this boot)."""
    if arm is None:
        return True
    age = now - arm["last_sample_mono_s"]
    return age > FEEDBACK_MAX_AGE_S or age < -FUTURE_TOL_S


def read_arm(recon_dir):
    """robothost.json's arm block, or None when the file or the block is missing."""
    try:
        with open(os.path.join(recon_dir, "robothost.json")) as f:
            doc = json.load(f)
    except (OSError, ValueError):
        return None
    arm = doc.get("arm") if isinstance(doc, dict) else None
    if not isinstance(arm, dict) or "idle_since_mono_s" not in arm or "last_sample_mono_s" not in arm:
        return None
    return arm


def effective_pre(arm, pre_max_s, margin_s, now):
    """How far back the still may reach: min(pre_max_s, idle so far - margin), 0 when the block is stale or absent."""
    if pre_max_s <= 0 or stale(arm, now):
        return 0.0
    idle = arm["last_sample_mono_s"] - arm["idle_since_mono_s"]
    return round(max(0.0, min(pre_max_s, idle - margin_s)), 3)


def post_check(arm, span_start, span_end, lag_s, now=None):
    """None when the block shows the arm idle over [span_start, span_end + lag_s]; otherwise why not. With now, a block
    from the future (written before this boot) covers nothing."""
    if arm is None:
        return "no arm block"
    if now is not None and arm["last_sample_mono_s"] > now + FUTURE_TOL_S:
        return "no joint sample from this boot (robothost.json's newest is %.1f s in the future)" % (arm["last_sample_mono_s"] - now)
    if arm["last_sample_mono_s"] < span_end + lag_s:
        return "no joint sample after the still (newest %.2f s, still ended %.2f s)" % (arm["last_sample_mono_s"], span_end)
    if arm["idle_since_mono_s"] > span_start:
        moved = [m for m in arm.get("motors", []) if 1 <= m.get("motor", 0) <= 4]
        return "the arm moved during the still (last seen moving %.2f s into it)%s" % (
            arm["idle_since_mono_s"] - span_start,
            "" if not moved else " (now at " + ", ".join(
                "motor %d %s deg" % (m["motor"], "?" if m.get("last") is None else "%.1f" % (m["last"] * 57.2958)) for m in moved) + ")")
    return None


def joints_table(arm, idle_s):
    """joint-probe's table (robot_link.observe_table's layout) from the arm block."""
    lines = ["joints: RobotHost arm block, idle %.1f s over the still (threshold %.4f rad)" % (idle_s, arm.get("threshold_rad", 0.0)),
             " motor   sensed      last       min       max"]
    def num(v):   # RobotHost writes null for a motor that gave no finite reading
        return "%9.4f" % v if isinstance(v, (int, float)) else "%9s" % "nan"
    for m in sorted(arm.get("motors", []), key=lambda m: m["motor"]):
        lines.append("%6d %8s %s %s %s" % (m["motor"], "yes" if m.get("sensed") else "no", num(m.get("last")), num(m.get("min")), num(m.get("max"))))
    return "\n".join(lines) + "\n"


def tar_member(name, data):
    """One tar archive holding one file, as bytes."""
    buf = io.BytesIO()
    with tarfile.open(fileobj=buf, mode="w", format=tarfile.USTAR_FORMAT) as t:
        info = tarfile.TarInfo(name)
        info.size = len(data)
        info.mtime = int(time.time())
        info.mode = 0o644
        t.addfile(info, io.BytesIO(data))
    return buf.getvalue()


class TopName:
    """The first path component of the first real member of a tar stream, read from its headers as they pass."""

    def __init__(self):
        self.buf = b""
        self.skip = 0
        self.name = None

    def feed(self, chunk):
        if self.name is not None:
            return
        self.buf += chunk
        while self.name is None and len(self.buf) >= self.skip + 512:
            h = self.buf[self.skip:self.skip + 512]
            if h == b"\0" * 512:
                return
            kind = h[156:157]
            size = int((h[124:136].rstrip(b"\0 ") or b"0"), 8)
            if kind in (b"x", b"g", b"L", b"K"):  # pax / GNU long-name headers: skip them and their data
                self.skip += 512 + (size + 511) // 512 * 512
                continue
            name = h[0:100].rstrip(b"\0").decode("utf-8", "replace")
            prefix = h[345:500].rstrip(b"\0").decode("utf-8", "replace") if h[257:262] == b"ustar" else ""
            full = (prefix + "/" + name if prefix else name).lstrip("./")
            self.name = full.split("/")[0] or None
            if self.name is None:
                self.skip += 512 + (size + 511) // 512 * 512


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--label", default="rescan-still")
    ap.add_argument("--frames", type=int, default=70)
    ap.add_argument("--stride", type=int, default=1)
    ap.add_argument("--pre-max-s", type=float, default=0.0)
    ap.add_argument("--max-wait-s", type=float, default=None)
    ap.add_argument("--dir", default=os.environ.get("RECON_FEMTOD_DIR", "/dev/shm/femtod"))
    ap.add_argument("--femtoctl", default=os.environ.get("RECON_FEMTOCTL", os.path.expanduser(DEFAULT_FEMTOCTL)))
    ap.add_argument("--run-dir", default=os.environ.get("RECON_FEMTOD_RUN_DIR"))
    ap.add_argument("--recon-dir", default=os.environ.get("RECON_DIR", os.path.expanduser("~/recon")))
    ap.add_argument("--depth-fps", type=float, default=5.0, help="only for the ETA when femtoctl does not relay its accepted line")
    ap.add_argument("--margin-s", type=float, default=0.3, help="how much less than the idle time the still may reach back")
    ap.add_argument("--lag-s", type=float, default=0.3, help="joint feedback needed past the still's end")
    ap.add_argument("--no-arm-check", action="store_true", help="the PC checks the joints itself (a RobotHost without the arm block)")
    ap.add_argument("--color-frames", type=int, default=0, help="stream only the colour frames the build's plate reads when it takes this many (0: all)")
    a = ap.parse_args(argv)
    # Paths may arrive as "~/..." (quoted by the PC so its shell leaves them alone): this is the robot's home.
    a.femtoctl, a.recon_dir, a.dir = (os.path.expanduser(p) for p in (a.femtoctl, a.recon_dir, a.dir))
    if a.run_dir:
        a.run_dir = os.path.expanduser(a.run_dir)

    if not os.path.isfile(a.femtoctl):
        say("error", why="no_femtoctl", path=a.femtoctl)
        return 2

    arm = None
    pre = 0.0
    if not a.no_arm_check:
        arm = read_arm(a.recon_dir)
        now = time.monotonic()
        if stale(arm, now):
            say("error", why="no_arm_block", age_s="%.1f" % (now - arm["last_sample_mono_s"]) if arm else "none")
            return 4
        pre = effective_pre(arm, a.pre_max_s, a.margin_s, now)

    cmd = [sys.executable, a.femtoctl] + (["--run-dir", a.run_dir] if a.run_dir else []) + [
        "still", a.label, "--frames", str(a.frames), "--stride", str(a.stride), "--pre-max-s", "%g" % pre, "--dir", a.dir, "--tar"]
    if a.max_wait_s is not None:
        cmd += ["--max-wait-s", "%g" % a.max_wait_s]
    if a.color_frames > 0:
        if femtoctl_has(a.femtoctl, "--color-frames"):
            cmd += ["--color-frames", str(a.color_frames)]
        else:
            say("note", why="femtoctl_streams_every_colour_frame", path=a.femtoctl)
    t_request = time.monotonic()
    p = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE, bufsize=0)
    say("requested", pre_max_s="%g" % pre, eta_s="%.1f" % max(0.0, a.frames * a.stride / a.depth_fps - pre))

    replies = {}
    t_done = []   # when femtoctl's done line arrived: the capture had ended

    # The bound on a femtod that is alive but stuck after accepting (femtoctl waits for its final line without a limit of
    # its own): past the still's own limit plus a grace, femtoctl is killed; the still is then deleted below.
    limit_s = (a.max_wait_s if a.max_wait_s is not None else a.frames * a.stride / a.depth_fps + 5.0) + WATCHDOG_GRACE_S
    expired = threading.Event()

    def expire():
        expired.set()
        try:
            p.kill()
        except OSError:
            pass

    watchdog = threading.Timer(limit_s, expire)
    watchdog.daemon = True
    watchdog.start()

    def partial():
        """The accepted still's folder on the robot, as femtod named it (or by the tar's top name under --dir)."""
        d = replies.get("accepted", {}).get("dir")
        return d or (os.path.join(a.dir, top.name) if top.name else None)

    def cleanup_robot():
        return discard(partial(), ["/dev/shm", a.dir])

    def relay_line(raw):
        line = raw.decode("utf-8", "replace").rstrip("\n")
        try:
            msg = json.loads(line)
        except ValueError:
            msg = None
        if isinstance(msg, dict) and msg.get("event") in ("accepted", "done", "failed"):
            replies[msg["event"]] = msg
            if msg["event"] == "accepted":
                say("accepted", wait_s=msg.get("wait_s", ""), frames=msg.get("frames", ""), pre_frames=msg.get("pre_frames", ""),
                    still=still_name(msg.get("dir")))
            elif msg["event"] == "done" and not t_done:
                t_done.append(time.monotonic())
                say("captured", capture_s="%.2f" % (t_done[0] - t_request))
        with _SAY:
            try:
                sys.stderr.write("femtoctl: " + line + "\n")
                sys.stderr.flush()
            except (OSError, ValueError):
                pass

    err_fd = p.stderr.fileno()
    err_lock = threading.Lock()   # held from reading femtoctl's stderr until its lines are reported
    err_rest = [b""]              # the start of a line whose end has not come yet

    def drain():
        """Reports every line femtoctl has already written to stderr, without waiting for more; False at its end."""
        with err_lock:
            while select.select([err_fd], [], [], 0)[0]:
                data = os.read(err_fd, 65536)
                if not data:
                    if err_rest[0]:
                        relay_line(err_rest[0])
                        err_rest[0] = b""
                    return False
                lines = (err_rest[0] + data).split(b"\n")
                err_rest[0] = lines.pop()
                for raw in lines:
                    relay_line(raw)
            return True

    def relay():
        while drain():
            select.select([err_fd], [], [])

    relayer = threading.Thread(target=relay, daemon=True)
    relayer.start()

    out = sys.stdout.buffer
    top = TopName()
    t_first = None
    written = 0
    try:
        while True:
            chunk = p.stdout.read(1 << 20)
            if not chunk:
                break
            if t_first is None:
                t_first = time.monotonic()
                drain()   # stderr and stdout are two pipes: what femtoctl said before this byte is reported before it
                say("streaming", after_s="%.2f" % (t_first - t_request))
            top.feed(chunk)
            out.write(chunk)
            written += len(chunk)
        out.flush()
    except BrokenPipeError:
        # The PC went away. Closing femtoctl's stdout fails its next write (EPIPE); it then waits for femtod's final line
        # and deletes the still itself. SIGKILL here used to skip that and leave the partial still in /dev/shm (robot RAM).
        # The watchdog bounds the wait.
        try:
            p.stdout.close()
        except OSError:
            pass
        p.wait()
        watchdog.cancel()
        relayer.join(2.0)
        say("error", why="stdout_closed", still=still_name(partial()) or top.name or "", robot_partial=cleanup_robot())
        return 1
    rc = p.wait()
    watchdog.cancel()
    relayer.join(2.0)
    t_end = time.monotonic()
    if expired.is_set():
        say("error", why="timeout", limit_s="%.0f" % limit_s, bytes=written, robot_partial=cleanup_robot(),
            **({"still": still_name(partial()) or top.name} if written and (partial() or top.name) else {}))
        return 1
    if rc == 2 and written == 0:
        cleaned = cleanup_robot()   # accepted, then femtod went away before any frame: its folder, if it made one
        say("error", why="femtod_not_answering", **({"robot_partial": cleaned} if cleaned != "none" else {}))
        return 2
    if rc != 0 or written == 0:
        # femtoctl's exit is the verdict: a stream that broke after it began ends in a block no tar header parses, which
        # GNU tar rejects but Python's tarfile reads as a quiet end. The name lets the PC delete its partial copies.
        f = replies.get("failed", {})
        kv = {"still": still_name(partial()) or top.name} if written and (partial() or top.name) else {}
        say("error", why="femtoctl_failed", rc=rc, error=f.get("error", ""), bytes=written, robot_partial=cleanup_robot(), **kv)
        return 1
    if not t_done:   # a femtoctl that relayed no done line: the capture ended by the stream's end at the latest
        t_done.append(t_end)
        say("captured", capture_s="%.2f" % (t_end - t_request))
    tail_s = "%.2f" % (t_end - max(t_done[0], t_first))

    done = replies.get("done", {})
    still = still_name(done.get("dir")) or still_name(replies.get("accepted", {}).get("dir")) or top.name
    if not still:
        say("error", why="no_still_name")
        return 1
    if a.no_arm_check:
        say("done", still=still, bytes=written, stream_s="%.2f" % (t_end - t_first), tail_s=tail_s, joints="pc")
        return 0

    # The span the still covers, on this host's monotonic clock: from the oldest frame it may hold (pre_max_s before the
    # request) to the stream's end (the tar's first byte now comes during the capture, so only its end is safe). femtod's
    # done line narrows it to the frames' own stamps when relayed (femtoctl prints done before it exits 0).
    span_start = t_request - pre
    span_end = t_end
    cams = done.get("cameras") or {}
    firsts = [c.get("first_mono_ns") for c in cams.values() if isinstance(c, dict) and c.get("first_mono_ns")]
    lasts = [c.get("last_mono_ns") for c in cams.values() if isinstance(c, dict) and c.get("last_mono_ns")]
    if firsts and lasts:
        span_start, span_end = min(firsts) / 1e9, max(lasts) / 1e9
    deadline = time.monotonic() + POST_WAIT_S
    while True:
        arm = read_arm(a.recon_dir)
        why = post_check(arm, span_start, span_end, a.lag_s, time.monotonic())
        if why is None or not (why.startswith("no joint sample") or why == "no arm block") or time.monotonic() > deadline:
            break
        time.sleep(0.1)
    if why is not None:
        moved = "moved" in why
        say("error", why="arm_moved" if moved else "no_joints", detail=json.dumps(why))
        return 3 if moved else 5
    table = joints_table(arm, span_end - arm["idle_since_mono_s"])
    try:
        out.write(tar_member(still + "/joints.txt", table.encode()))
        out.flush()
    except BrokenPipeError:
        say("error", why="stdout_closed", still=still)
        return 1
    say("joints", idle_s="%.1f" % (span_end - arm["idle_since_mono_s"]))
    say("done", still=still, bytes=written, stream_s="%.2f" % (t_end - t_first), tail_s=tail_s,
        capture_s="%s" % done.get("capture_s", ""), write_s="%s" % done.get("write_s", ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())
