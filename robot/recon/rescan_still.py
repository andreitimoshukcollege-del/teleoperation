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

Exit: 0 done; 1 femtoctl failed (or its stream broke): when it had begun, stdout holds part of a tar that ends in a
broken block, and the error line names the still (still=<name>) so the PC deletes its partial copies; the verdict is this
exit code, never a tar reader's; 2 femtod did not answer, nothing was written to stdout, so the PC
records the old way; 3 the arm moved during the still; 5 no joint sample covers the still's end (the tar is complete
without joints.txt: the PC asks joint-probe, as before); 4 robothost.json has no fresh arm block, nothing was started
(the PC watches the joints itself and calls again with --no-arm-check).
"""

import argparse
import io
import json
import os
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


_SAY = threading.Lock()   # the relay thread and the main thread both report


def say(word, **kv):
    line = " ".join([TAG, word] + ["%s=%s" % (k, v) for k, v in kv.items()]) + "\n"
    with _SAY:
        sys.stderr.write(line)
        sys.stderr.flush()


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
    if pre_max_s <= 0 or arm is None or now - arm["last_sample_mono_s"] > FEEDBACK_MAX_AGE_S:
        return 0.0
    idle = arm["last_sample_mono_s"] - arm["idle_since_mono_s"]
    return round(max(0.0, min(pre_max_s, idle - margin_s)), 3)


def post_check(arm, span_start, span_end, lag_s):
    """None when the block shows the arm idle over [span_start, span_end + lag_s]; otherwise why not."""
    if arm is None:
        return "no arm block"
    if arm["last_sample_mono_s"] < span_end + lag_s:
        return "no joint sample after the still (newest %.2f s, still ended %.2f s)" % (arm["last_sample_mono_s"], span_end)
    if arm["idle_since_mono_s"] > span_start:
        moved = [m for m in arm.get("motors", []) if 1 <= m.get("motor", 0) <= 4]
        return "the arm moved during the still (last seen moving %.2f s into it)%s" % (
            arm["idle_since_mono_s"] - span_start,
            "" if not moved else " (now at " + ", ".join("motor %d %.1f deg" % (m["motor"], m["last"] * 57.2958) for m in moved) + ")")
    return None


def joints_table(arm, idle_s):
    """joint-probe's table (robot_link.observe_table's layout) from the arm block."""
    lines = ["joints: RobotHost arm block, idle %.1f s over the still (threshold %.4f rad)" % (idle_s, arm.get("threshold_rad", 0.0)),
             " motor   sensed      last       min       max"]
    for m in sorted(arm.get("motors", []), key=lambda m: m["motor"]):
        lines.append("%6d %8s %9.4f %9.4f %9.4f" % (m["motor"], "yes" if m.get("sensed") else "no", m["last"], m["min"], m["max"]))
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
    ap.add_argument("--femtoctl", default=os.environ.get("RECON_FEMTOCTL", os.path.expanduser("~/orbbec/femtoctl.py")))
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
        if arm is None or now - arm["last_sample_mono_s"] > FEEDBACK_MAX_AGE_S:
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

    def relay():
        for raw in iter(p.stderr.readline, b""):
            line = raw.decode("utf-8", "replace").rstrip("\n")
            try:
                msg = json.loads(line)
            except ValueError:
                msg = None
            if isinstance(msg, dict) and msg.get("event") in ("accepted", "done", "failed"):
                replies[msg["event"]] = msg
                if msg["event"] == "accepted":
                    say("accepted", wait_s=msg.get("wait_s", ""), frames=msg.get("frames", ""), pre_frames=msg.get("pre_frames", ""))
                elif msg["event"] == "done" and not t_done:
                    t_done.append(time.monotonic())
                    say("captured", capture_s="%.2f" % (t_done[0] - t_request))
            with _SAY:
                sys.stderr.write("femtoctl: " + line + "\n")
                sys.stderr.flush()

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
                say("streaming", after_s="%.2f" % (t_first - t_request))
            top.feed(chunk)
            out.write(chunk)
            written += len(chunk)
        out.flush()
    except BrokenPipeError:
        p.kill()
        p.wait()
        say("error", why="stdout_closed", still=still_name(replies.get("accepted", {}).get("dir")) or top.name)
        return 1
    rc = p.wait()
    relayer.join(2.0)
    t_end = time.monotonic()
    if rc == 2 and written == 0:
        say("error", why="femtod_not_answering")
        return 2
    if rc != 0 or written == 0:
        # femtoctl's exit is the verdict: a stream that broke after it began ends in a block no tar header parses, which
        # GNU tar rejects but Python's tarfile reads as a quiet end. The name lets the PC delete its partial copies.
        f = replies.get("failed", {})
        kv = {"still": still_name(replies.get("accepted", {}).get("dir")) or top.name} if written else {}
        say("error", why="femtoctl_failed", rc=rc, error=f.get("error", ""), bytes=written, **kv)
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
        why = post_check(arm, span_start, span_end, a.lag_s)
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
        say("error", why="stdout_closed")
        return 1
    say("joints", idle_s="%.1f" % (span_end - arm["idle_since_mono_s"]))
    say("done", still=still, bytes=written, stream_s="%.2f" % (t_end - t_first), tail_s=tail_s,
        capture_s="%s" % done.get("capture_s", ""), write_s="%s" % done.get("write_s", ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())
