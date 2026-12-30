"""Whether the robot's side notices the simulated copy beside it (docs/adr/0041 section 8): the same scripted hand (``Teleop.Eval beside-drive``)
three times on two real RobotHosts, with the copy there, without it, and with the copy's RobotHost killed in the middle. No Isaac and no
physics: behind each host stands an arm that follows every command at the servos' own speed, and behind the copy's a scanned table where
nothing is ever moved. Compares what the robot's host recorded. Prints a table and ends with 1 on a miss.

    python beside_drive_check.py --out <folder> [--scan S] [--port-base 6500]
"""
import argparse
import glob
import hashlib
import json
import os
import re
import shutil
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time

from scan_chain_plan import wrist_of
from teleop_isaac import scan_world, servo, wire
from teleop_isaac.jetrover_bridge import HOME
from teleop_isaac.world_server import WorldServer

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
PROFILE = "core/RobotProfiles/jetrover.json"
SCAN = os.path.join(REPO, "robot", "recon", "golden", "scan-physics.tscan")
ARM = (1, 2, 3, 4, 5)
STEP, FEEDBACK_EVERY, WORLD_EVERY = 0.001, 0.02, 20
FRAME = 1 / 72  # one display frame: how much longer a gap may be and still be called the same, on a machine that does other things too
READY = (r"^\[joint\] listening",)
READY_SCAN = (r"^\[joint\] listening", r"^\[world\] scan")
DONE, NOT_TOGETHER = 0, 5  # beside-drive's exit codes
PASS_ON = {"on": DONE, "off": DONE, "killed": NOT_TOGETHER}


class StandInWorld:
    """The scanned table with nothing that moves."""

    def __init__(self, scan):
        self.model = scan_world.ScanModel(scan)

    def read(self):
        return self.model.objects()


class StandInArm(threading.Thread):
    """What a RobotHost talks to on its relay socket, and on its world socket when it has a scan."""

    def __init__(self, relay, model, pulses, scan=None):
        super().__init__(daemon=True)
        self.rp, self.client = servo.relay_protocol(), relay + ".robothost"
        self.joints = {m: servo.TimedSetpoint(p) for m, p in pulses.items()}
        self.sock = self._socket(relay)
        self.wsock = self._socket(relay + ".world") if scan is not None else None
        self.wclient, self.seq, self.stopping, self.error = None, 0, threading.Event(), None
        if scan is not None:
            self.world = WorldServer(StandInWorld(scan), scan.sha256, scan.ids, self.wsock.sendto, self._next, lambda m: None, 1000, WORLD_EVERY, "stand-in")

    @staticmethod
    def _socket(path):
        s = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        s.bind(path)
        s.setblocking(False)
        return s

    def _next(self):
        self.seq += 1
        return self.seq

    @staticmethod
    def _drain(s):
        out = []
        while True:
            try:
                out.append(s.recvfrom(65536))
            except BlockingIOError:
                return out

    def run(self):
        try:
            self._run()
        except Exception as e:  # noqa: BLE001: the check says so
            self.error = repr(e)

    def _run(self):
        began, steps, feedback_at = time.monotonic(), 0, 0.0
        while not self.stopping.is_set():
            batch = [d for d, _ in self._drain(self.sock)]
            for kind, what in self.rp.sort_datagrams(batch)[0]:
                if kind == "command":
                    for motor, pulse, speed in what:
                        self.joints[motor].move(pulse, speed)
            if self.wsock is not None:
                self._hear()
            while began + steps * STEP < time.monotonic():
                steps += 1
                for j in self.joints.values():
                    j.step(STEP)
                if self.wsock is not None:
                    self.world.publish(steps, self.wclient, False)
            if time.monotonic() >= feedback_at:
                feedback_at = time.monotonic() + FEEDBACK_EVERY
                try:
                    self.sock.sendto(self.rp.encode_feedback([(m, True, j.pulse) for m, j in self.joints.items()]), self.client)
                except OSError:
                    pass  # its host isn't there (yet, or any more)
            time.sleep(0.002)

    def _hear(self):
        for data, sender in self._drain(self.wsock):
            kind = wire.kind_of(data)
            if kind == wire.HELLO and wire.decode_hello(data) is not None:
                self.wclient = sender
                try:
                    self.wsock.sendto(wire.encode_welcome(self._next(), wire.SERVER_ISAAC, time.monotonic_ns(), [], "stand-in"), sender)
                    self.wsock.sendto(self.world.world_info(), sender)
                except OSError:
                    self.wclient = None
            elif kind is not None:
                self.world.handle(kind, data, sender)
        self.world.go_on()

    def stop(self):
        self.stopping.set()
        self.join(5)
        self.sock.close()
        if self.wsock is not None:
            self.wsock.close()


class Host:
    """One RobotHost with the arm behind it."""

    def __init__(self, dll, out, name, base, model, pulses, rest, scan_path=None):
        self.sessions, self.log_path, self.port = os.path.join(out, name), os.path.join(out, name + ".log"), base + 2
        os.makedirs(self.sessions)
        self.sockets = tempfile.mkdtemp(prefix="bd")  # short: a socket's path has a limit
        relay = os.path.join(self.sockets, "r")
        scan = scan_world.load(scan_path) if scan_path else None
        self.arm = StandInArm(relay, model, pulses, scan)
        self.arm.start()
        args = ["dotnet", dll, "--local-port", base, "--remote-host", "127.0.0.1", "--remote-port", base + 1, "--relay-socket", relay,
                "--local-relay-socket", relay + ".robothost", "--joint-local-port", base + 2, "--discovery-port", base + 5, "--profile-path", PROFILE,
                "--record-control", os.path.join(self.sessions, ".active"), "--auto-record", "--auto-record-root", self.sessions,
                "--auto-record-profile", PROFILE, "--auto-record-source", "sim-host", "--auto-record-driver-wait-seconds", "0", "--rest-pose-deg", rest]
        if scan_path:
            recon = os.path.join(self.sockets, "recon")  # the host serves the scan from a folder of its own
            os.makedirs(recon)
            served = shutil.copy(scan_path, os.path.join(recon, "current.tscan"))
            args += ["--scan", served, "--world-socket", relay + ".world", "--recon-dir", recon, "--recon-port", base + 6, "--joint-observer-port", base + 10]
        self.log = open(self.log_path, "w")
        self.p = subprocess.Popen([str(a) for a in args], cwd=REPO, stdin=subprocess.DEVNULL, stdout=self.log, stderr=subprocess.STDOUT)
        self.ready = READY_SCAN if scan_path else READY

    def wait_ready(self, seconds=30):
        end = time.monotonic() + seconds
        while time.monotonic() < end and self.p.poll() is None:
            text = open(self.log_path).read()
            if all(re.search(r, text, re.M) for r in self.ready):
                return
            time.sleep(0.1)
        raise RuntimeError(f"{self.log_path}: the host isn't ready")

    def kill(self):
        self.p.send_signal(signal.SIGKILL)
        self.p.wait(10)

    def stop(self):
        if self.p.poll() is None:
            self.p.send_signal(signal.SIGTERM)
            try:
                self.p.wait(90)
            except subprocess.TimeoutExpired:
                self.kill()
        self.arm.stop()
        self.log.close()
        shutil.rmtree(self.sockets, ignore_errors=True)

    def commands(self):
        """Every command that reached this host, as it wrote it down: (seconds, seq, capture, outcome, targets)."""
        out = []
        for path in sorted(glob.glob(os.path.join(self.sessions, "**", "robothost.jlog"), recursive=True)):
            whole = open(path).read().split("\n")[:-1]  # a killed host may leave half a line
            tps = float(whole[0].split("|")[3])
            for line in whole:
                f = line.split("|")
                if f[0] == "JC":
                    out.append((int(f[1]) / tps, int(f[3]), int(f[4]), f[5], f[6]))
        return out


def sha(command):
    """The sha256 of the command's bytes, made again from the host's record of it."""
    _, seq, capture, _, targets = command
    parts = [t.split(":") for t in targets.split(";")]
    data = struct.pack("<BIqB", 2, seq, capture, len(parts)) + b"".join(struct.pack("<Bff", int(m), float(a), float(v)) for m, a, v in parts)
    return hashlib.sha256(data).hexdigest()


def plan(q):
    """Two small ways there and back above where the arm starts: up, to a side, and home; joints as (yaw, proximal, distal, wrist, roll)."""
    x, y, z, pitch, roll = wrist_of(q)
    up, aside = [x, y, z + 0.03, pitch, roll], [x, y + 0.04, z + 0.03, pitch, roll]
    one = {"target": 1, "way": [[0, x, y, z, pitch, roll], [1.5, *up]], "push": [[0, *up], [1.5, *aside]], "back": [[0, *aside], [1.5, *up], [3, x, y, z, pitch, roll]]}
    return {"pushes": [one, {**one, "target": 2}]}


def longest(commands):
    return max((b[0] - a[0] for a, b in zip(commands, commands[1:])), default=float("inf"))


def drive(run, args, dlls, model, pulses, rest, plan_path):
    """One run: what beside-drive wrote, what both hosts recorded, and when the copy's host was killed."""
    out = os.path.join(args.out, run)
    os.makedirs(out)
    robot, copy, killed = None, None, None
    try:
        robot = Host(dlls[0], out, "robot", args.port_base, model, pulses, rest)
        copy = Host(dlls[0], out, "copy", args.port_base + 20, model, pulses, rest, args.scan) if run != "off" else None
        for h in (robot, copy):
            if h is not None:
                h.wait_ready()
        with open(os.path.join(out, "drive.log"), "w") as log:
            p = subprocess.Popen(["dotnet", dlls[1], "beside-drive", "--robot", f"127.0.0.1:{robot.port}", "--copy", f"127.0.0.1:{copy.port}" if copy else "none",
                                  "--plan", plan_path, "--out", os.path.join(out, "drive"), "--settle", "1"], cwd=REPO, stdout=log, stderr=subprocess.STDOUT)
            try:
                if run == "killed":
                    end = time.monotonic() + 60
                    while p.poll() is None and time.monotonic() < end and not robot_moves(robot, pulses):
                        time.sleep(0.05)
                    time.sleep(4)  # in the middle of the first push's way back
                    copy.kill()
                    killed = time.monotonic()
                code = p.wait(120)
            finally:
                if p.poll() is None:
                    p.kill()
    finally:
        for h in (robot, copy):
            if h is not None:
                h.stop()
    for h in (robot, copy):
        if h is not None and h.arm.error:
            raise RuntimeError(f"{run}: the stand-in arm ended: {h.arm.error}")
    lines = [json.loads(line) for line in open(os.path.join(out, "drive", "drive.jsonl"))]
    return {"code": code, "sent": [x for x in lines if x["k"] == "command"], "stages": [x["stage"] for x in lines if x["k"] == "stage"],
            "robot": robot.commands(), "copy": copy.commands() if copy else [], "killed": killed}


def robot_moves(robot, pulses):
    return any(abs(robot.arm.joints[m].pulse - pulses[m]) > 1 for m in ARM)


def main():
    a = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    a.add_argument("--out", default=os.environ.get("OUT"), required="OUT" not in os.environ)
    a.add_argument("--scan", default=SCAN)
    a.add_argument("--port-base", type=int, default=6500)
    args = a.parse_args()
    args.out, args.scan = os.path.abspath(args.out), os.path.abspath(args.scan)
    builds, dlls = tempfile.TemporaryDirectory(), []
    for name in ("RobotHost", "Eval"):
        build = os.path.join(builds.name, name)
        subprocess.run(["dotnet", "build", "-c", "Release", "-v", "q", "-nologo", os.path.join(REPO, f"core/Teleop.{name}/Teleop.{name}.csproj"), "-o", build],
                       check=True, stdout=subprocess.DEVNULL)
        dlls.append(os.path.join(build, f"Teleop.{name}.dll"))
    rest = re.search(r'^jetrover_rest_pose_deg := .*"([-0-9.,]*)"\)', open(os.path.join(REPO, "justfile")).read(), re.M).group(1)
    model = servo.SimModel.load()
    pulses = scan_world.start_pulses(scan_world.load(args.scan), model, servo.home_pulses(model, HOME))
    plan_path = os.path.join(args.out, "plan.json")
    with open(plan_path, "w") as f:
        json.dump(plan([model.value(m, pulses[m]) for m in ARM]), f)

    runs = {run: drive(run, args, dlls, model, pulses, rest, plan_path) for run in PASS_ON}
    rows = []

    def row(ok, what, value):
        rows.append(ok)
        print(f"{'PASS' if ok else 'FAIL'}  {what}: {value}", flush=True)

    for run, r in runs.items():
        row(r["code"] == PASS_ON[run], f"{run}: beside-drive ends with {PASS_ON[run]}", f"{r['code']}, stages {' '.join(r['stages'])}")
        sent = [(c["seq"], c["sha256"]) for c in r["sent"]]
        got = [(c[1], sha(c)) for c in r["robot"]]
        row(bool(sent) and got == sent, f"{run}: every command is in the robot's record, byte for byte and in order", f"{len(got)} of {len(sent)}")
        if run != "off":
            told = [(c["seq"], c["sha256"]) for c in r["sent"] if c["copy_told"]]
            have = [(c[1], sha(c)) for c in r["copy"]]
            if run == "on":
                row(have == sent, "on: the copy's record has the same bytes in the same order", f"{len(have)} of {len(sent)}")
            else:
                missing = len(told) - len(have)
                row(bool(have) and have == told[:len(have)] and len(told) < len(sent), "killed: what the copy's record has until then is the same bytes",
                    f"{len(have)} recorded, {len(told)} told, {len(sent)} sent; {missing} told after it died or not yet on its disk")
    on = [(c[1], c[3], c[4]) for c in runs["on"]["robot"]]
    for run in ("off", "killed"):
        other = [(c[1], c[3], c[4]) for c in runs[run]["robot"]]
        differ = sum(x != y for x, y in zip(on, other)) + abs(len(on) - len(other))
        row(bool(on) and not differ, f"{run} against on: the robot's record has the same number, order, outcomes and joint targets", f"{len(other)} and {len(on)}, {differ} differ")
    outcomes = {o: sum(c[3] == o for c in runs["on"]["robot"]) for o in sorted({c[3] for c in runs["on"]["robot"]})}
    moved = len({c[4] for c in runs["on"]["robot"]})
    row(set(outcomes) == {"A"} and moved > 100, "the hand moved the arm and nothing was refused", f"outcomes {outcomes}, {moved} different targets")
    gaps = {run: longest(r["robot"]) for run, r in runs.items()}
    row(gaps["killed"] <= max(gaps["on"], gaps["off"]) + FRAME, "the longest gap between two commands at the robot's host isn't longer when the copy dies",
        ", ".join(f"{run} {1000 * g:.1f} ms" for run, g in gaps.items()))
    print(f"{'PASS' if all(rows) else 'FAIL'}: {sum(rows)} of {len(rows)}", flush=True)
    return 0 if all(rows) else 1


if __name__ == "__main__":
    sys.exit(main())
