"""A scan of the real table as the twin's world, end to end (docs/adr/0031 amendment 2's wire; ``--scan`` of jetrover_bridge.py):
starts the real bridge with each scan and talks to it as RobotHost would, over its two sockets. Run from robot/isaac on the GPU
machine: ``python scan_world_check.py <scan.tscan>... [--feedback physics]``. Prints one ``SCAN {...}`` line for each scan and one
``RESULT {...}`` line, and exits non-zero when any check fails or any number is missing.

1. Welcome, then WORLD_INFO with the sha256 of the scan's file and the ids of its movable things.
2. Untouched for 5 s, every thing stays within 2 mm and 1 degree of where the scan has it, in every WORLD.
3. The arm goes from where it stood in the picture to a thing and pushes it at least 30 mm; CONTACTS names a finger and that id.
4. RESET while a finger touches the thing: ARM_TOUCHING, and nothing moves back. Fails too when no finger was on a thing at any answer.
5. RESET with the arm away: APPLIED, and in the first WORLD after it everything is within 0.1 mm of where the scan has it (0.3 mm for a
   thing that the scan has 10 mm or more inside another).
6. The bridge's real-time factor (at least 0.99), the time it gave up (at most 50 ms a minute) and its longest step, from its last line.
   Then a thing that others stand on is moved away by hand (skipped, and said, where a table has none): what stood on it only falls,
   nothing goes through the table, and RESET puts everything back.
7. With --feedback physics: every WORLD has a STATE of the same sensed time, before the next WORLD.

The push is worked out here, from the scan's own pieces and the arm's boxes: a thing, a direction and a way there that keep clear of
everything else.
"""

from __future__ import annotations

import argparse
import hashlib
import itertools
import json
import math
import os
import re
import socket
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from jetrover_check import decode_feedback, encode_command  # noqa: E402
from teleop_isaac import kinematics, scan_world, servo, wire  # noqa: E402
from teleop_isaac.contacts import urdf_links  # noqa: E402
from teleop_isaac.jetrover_bridge import HOME, parse_args  # noqa: E402

URDF = os.path.join(HERE, "..", "jetrover", "urdf", "jetrover.urdf")
JOINTS = ("base_yaw", "proximal", "distal", "wrist", "roll")
TCP = np.array([0.14764, -0.00029, 0.00286])  # the middle between the two pads, in gripper_link
UPPER = 0.13  # m, both long links
SHOULDER_Z = 0.035
ALL = -1
CLEAR_M = 0.006  # what the plan keeps between the arm and everything it is not to touch
LIFT_M = 0.05
BACK_M = 0.03  # the pads start this far from the thing
ON_M = 0.055  # and go on this far after its near side
TOGETHER_M = 0.004  # both fingers are on a flat side within this much of the push
BACK_MM, NESTED_BACK_MM, NESTED_MM = 0.1, 0.3, 10.0  # how far off a thing may be in the first WORLD after RESET, see limits_after_reset


class Arm:
    """Where the five joints put the pads, and back."""

    def __init__(self):
        self.shape = scan_world.ArmShape(URDF)
        root = ET.parse(URDF).getroot()
        limits = {j.get("name"): j.find("limit") for j in root.findall("joint")}
        self.lo, self.hi = (np.array([float(limits[j].get(k)) for j in JOINTS]) for k in ("lower", "upper"))
        self.mass = {k.get("name"): (float(k.find("inertial/mass").get("value")), np.array([float(v) for v in k.find("inertial/origin").get("xyz").split()]))
                     for k in root.findall("link") if k.find("inertial") is not None}

    def at(self, q, finger):
        return self.shape.at({**dict(zip(JOINTS, map(float, q))), "gripper": finger, "gripper_mirror": finger})

    def pads(self, q):
        p, quat = kinematics.link_pose(self.shape.joints, dict(zip(JOINTS, map(float, q))), "gripper_link")
        return np.asarray(p) + scan_world.rotation(quat) @ TCP

    def ik(self, p, pitch, roll):
        """The joints with the pads' middle at ``p`` and the gripper ``pitch`` rad above the horizontal; None out of reach."""
        s = math.cos(roll) * TCP[1] - math.sin(roll) * TCP[2]
        u = math.sin(roll) * TCP[1] + math.cos(roll) * TCP[2]
        r = math.hypot(p[0], p[1])
        if r < 0.02:
            return None
        yaw = math.atan2(p[1], p[0]) - math.asin(max(-1.0, min(1.0, s / r)))
        x = math.sqrt(max(r * r - s * s, 0.0)) - TCP[0] * math.cos(pitch) + u * math.sin(pitch)
        z = p[2] - TCP[0] * math.sin(pitch) - u * math.cos(pitch) - SHOULDER_Z
        c = (x * x + z * z - 2 * UPPER ** 2) / (2 * UPPER ** 2)
        if abs(c) > 0.9995:
            return None
        q3 = -math.acos(c)
        q2 = math.atan2(z, x) - math.atan2(UPPER * math.sin(q3), UPPER + UPPER * math.cos(q3))
        q = np.array([yaw, q2, q3, pitch - q2 - q3, roll])
        return q if np.all(q > self.lo + 0.02) and np.all(q < self.hi - 0.02) else None

    def sag(self, q, g, stiffness):
        """What the arm's own weight turns each drive by: the operator corrects it by eye, here it is worked out."""
        def energy(v):
            total = 0.0
            for name, (m, c) in self.mass.items():
                p, quat = kinematics.link_pose(self.shape.joints, dict(zip(JOINTS, map(float, v))), name)
                total -= m * float(g @ (scan_world.rotation(quat) @ c + np.asarray(p)))
            return total
        e = 1e-4
        return np.array([(energy(q + e * d) - energy(q - e * d)) / (2 * e) for d in np.eye(5)]) / stiffness


def limits_after_reset(path):
    """Thing id -> how far (mm) it may be from its scanned place in the first WORLD after RESET. A thing that the scan has 10 mm or more
    inside another creeps out of it from the first step on, so that WORLD, up to 20 steps later, can't have it exactly in its place."""
    file = scan_world._scan_file().load(path)
    meta = file.manifest.get("part_meta") or {}
    out = {}
    for k, part in enumerate(file.parts):
        notes = ((meta.get(part.name) or {}).get("physics") or {}).get("notes") or {}
        out[k + 1] = NESTED_BACK_MM if (notes.get("overlap_mm") or 0.0) >= NESTED_MM else BACK_MM
    return out


def inside(points, xy):
    """How far (m) ``xy`` is inside the outline of ``points`` seen from above; negative: outside, or no outline."""
    from scipy.spatial import ConvexHull, QhullError

    try:
        e = ConvexHull(np.asarray(points)[:, :2]).equations
    except (QhullError, ValueError):
        return -1.0
    return float(-(e[:, :2] @ np.asarray(xy)[:2] + e[:, 2]).max())


class ByHand:
    """Where a thing of the scanned table can be put by hand, worked out from the file and not with what places it (ScanModel.set_down)."""

    FREE_M, ARM_M = 0.015, 0.03  # what a free place keeps from the other things, and from the arm

    def __init__(self, scan, arm_boxes):
        self.scan, self.arm = scan, arm_boxes
        self.model = scan_world.ScanModel(scan)
        self.shapes = [self.model.shape(i, p) for i, p in enumerate(self.model.home)]
        self.heights = [np.vstack([p.points for p in s]) @ scan.normal + scan.d for s in self.shapes]
        n = range(len(self.shapes))
        self.on = {i: {k for k in n if k != i and self.heights[k].min() > self.heights[i].max() - 0.015
                       and scan_world.nearer(self.shapes[k], self.shapes[i], 0.003)} for i in n}

    def carried(self, i):
        """Everything that stands on thing ``i``, and on that."""
        found, new = set(), {i}
        while new:
            new = {k for j in new for k in self.on[j]} - found - {i}
            found |= new
        return found

    def at(self, i, x, y, turn, height):
        """(pose, shape) of thing ``i`` with its lowest point ``height`` over the table's plane."""
        q = (math.cos(turn / 2), 0.0, 0.0, math.sin(turn / 2))
        shape = self.model.shape(i, (x, y, 0.0, *q))
        z = (height - min(float((p.points @ self.scan.normal).min()) for p in shape) - self.scan.d) / self.scan.normal[2]
        return (x, y, float(z), *q), [p.moved(np.eye(3), np.array([0.0, 0.0, z])) for p in shape]

    def is_clear(self, shape, skip, margin):
        others = [p for k, s in enumerate(self.shapes) if k not in skip for p in s] + self.model.still
        return not scan_world.nearer(shape, others, margin) and not scan_world.nearer(shape, self.arm, self.ARM_M)

    def free_place(self, i, turn=0.0):
        """The nearest pose on the table, 10 cm or more from where thing ``i`` stands, with nothing near it; None when there is none."""
        x0, y0, _ = self.scan.things[i].middle
        spots = [(x0 + 0.02 * a, y0 + 0.02 * b) for a in range(-40, 41) for b in range(-40, 41) if math.hypot(a, b) >= 5]
        for x, y in sorted(spots, key=lambda s: math.hypot(s[0] - x0, s[1] - y0)):
            pose, shape = self.at(i, x, y, turn, 0.001)
            corners = np.vstack([p.points for p in shape])
            if any(all(inside(slab.points, c) > 0.02 for c in (corners.min(0), corners.max(0), (corners[:, 0].min(), corners[:, 1].max()),
                                                               (corners[:, 0].max(), corners[:, 1].min()))) for slab in self.scan.slab) \
                    and self.is_clear(shape, {i}, self.FREE_M):
                return pose
        return None

    def pair(self):
        """(upper, lower, pose of the upper on the lower, how high the lower's top is over the table) for the two that carry best: the upper's
        centre of mass well inside its own flat bottom and the flat top of one piece of the lower. None when no two do."""
        best = None
        for i, t in enumerate(self.scan.things):
            if self.on[i]:
                continue
            points = np.vstack([p.points for p in self.shapes[i]])
            com = np.asarray(self.model.body_pose(i, self.model.home[i])[:3]) + np.asarray(t.com)
            foot = inside(points[self.heights[i] < self.heights[i].min() + 0.0025], com)
            for k in range(len(self.shapes)):
                if k == i or foot < 0.012:
                    continue
                top = self.heights[k].max()
                for piece in self.shapes[k]:
                    flat = piece.points[piece.points @ self.scan.normal + self.scan.d > top - 0.0025]
                    if len(flat) < 3:
                        continue
                    middle = (flat.max(0) + flat.min(0)) / 2
                    room = min(foot, inside(flat, middle))
                    x, y = np.asarray(t.middle[:2]) + middle[:2] - com[:2]
                    pose, shape = self.at(i, float(x), float(y), 0.0, top + 0.001)
                    if room < 0.012 or not self.is_clear(shape, {i, k}, 0.008):
                        continue
                    found = (self.heights[k].min() < 0.003, room), i, k, pose, float(top)
                    if best is None or found[0] > best[0]:
                        best = found
        return best and best[1:]


def flat_sides(shape, n):
    """The level directions (unit vectors) that go straight into an upright side of the thing."""
    out = []
    for piece in shape:
        for f in piece.faces()[0]:
            for u in (f, -f):  # a box has one normal for each pair of its sides
                if abs(u @ n) < 0.2:
                    u = u - (u @ n) * n
                    u = u / np.linalg.norm(u)
                    if all(u @ v < 0.996 for v in out):
                        out.append(u)
    return out


def plan_push(scan, arm, q0, closed):
    """The first of ``plan_pushes``, or None."""
    return next(plan_pushes(scan, arm, q0, closed), None)


def plan_pushes(scan, arm, q0, closed, enough=()):
    """All of them, best first, as (thing's index, [way there], [the push], [the way back]) in joint angles; soon no more
    of the things in ``enough``, which the caller fills meanwhile. Every configuration on the way keeps
    CLEAR_M from everything; on the push, from everything but the thing (when no thing can be pushed alone: from all that is fixed).
    First a push that holds: straight into a flat side, both fingers on it at the same time and to the left and right of the centre of
    mass, the hand itself nowhere near, and too low to tip it over. A push against a corner turns the thing and it slides off the hand."""
    model = scan_world.ScanModel(scan)
    shapes = [model.shape(i, p) for i, p in enumerate(model.home)]
    base = {"base_link"}
    still = model.still + list(scan.slab)

    def clear(q, skip=None):
        obstacles = still + [p for k, s in enumerate(shapes) if k != skip and skip != ALL for p in s]
        return not scan_world.nearer([p for link, ps in arm.at(q, closed).items() if link not in base for p in ps], obstacles, CLEAR_M)

    def line(a, b, n):
        return [a + (b - a) * k / n for k in range(1, n + 1)]

    def straight(a, b, pitch, roll, n):
        way = [arm.ik(p, pitch, roll) for p in line(a, b, n)]
        return None if any(q is None for q in way) else way

    def square_rolls(p, u, pitch):
        """The rolls that put the two fingers side by side across ``u``."""
        yaw = math.atan2(p[1], p[0])
        left = np.array([-math.sin(yaw), math.cos(yaw), 0.0])
        ahead = np.array([math.cos(yaw) * math.cos(pitch), math.sin(yaw) * math.cos(pitch), math.sin(pitch)])
        roll = math.atan2(-(left @ u), np.cross(ahead, left) @ u)
        return sorted((roll, roll - math.copysign(math.pi, roll)), key=abs)

    def together(push, shape):
        """Whether both fingers reach the thing within TOGETHER_M of each other, with the hand still clear of it."""
        first = None
        for k, q in enumerate(push):
            at = arm.at(q, closed)
            on = [scan_world.nearer(at[f], shape, 0.0) for f in ("left_finger", "right_finger")]
            if first is None and any(on):
                first = k
            if first is not None and (k - first) * (BACK_M + ON_M) / len(push) > TOGETHER_M:
                return False
            if all(on):
                return not scan_world.nearer(at["gripper_link"], shape, 0.004)
        return False

    n = scan.normal
    flat = np.eye(3) - np.outer(n, n)
    # first a thing that pushes nothing else along, within easy reach, at half its height (lower where it would tip)
    for holds, alone, near, up in itertools.product((True, False), (True, False), (True, False), (0.5, 0.3, 0.75)):
        for i, shape in enumerate(shapes):
            points = np.vstack([p.points for p in shape])
            height = points @ n + scan.d
            middle = (points.max(0) + points.min(0)) / 2
            if near != (0.15 < math.hypot(middle[0], middle[1]) < 0.33) or height.max() - height.min() < 0.018:
                continue
            if holds:
                com = np.asarray(model.body_pose(i, model.home[i])[:3]) + np.asarray(scan.things[i].com)
                middle = com + n * ((middle - com) @ n)
                directions = flat_sides(shape, n)
            else:
                directions = [flat @ np.array([math.cos(turn * math.pi / 8), math.sin(turn * math.pi / 8), 0.0]) for turn in range(16)]
            for u in directions:
                if i in enough:
                    break
                u = u / np.linalg.norm(u)
                side = (points @ u).min()
                foot = middle + n * (max(height.min() + up * (height.max() - height.min()), height.min() + 0.012) - (middle @ n + scan.d))
                touch = foot + u * (side - foot @ u)
                if holds:
                    across, face = (points - touch) @ np.cross(n, u), points @ u < side + 0.002
                    if across[face].min() > -0.015 or across[face].max() < 0.015 or not height[face].min() <= touch @ n + scan.d <= height[face].max():
                        continue  # no flat side there, or not in front of the centre of mass
                    foot_edge = (points[height < height.min() + 0.006] @ u).max() - com @ u
                    if scan.things[i].friction[0] * (touch @ n + scan.d - height.min()) > 0.8 * foot_edge:
                        continue  # it would tip over before it slides
                others = [p for k, s in enumerate(shapes) if k != i for p in s] + model.still
                ahead = [p.moved(np.eye(3), u * d + n * 0.006) for d in (0.02, 0.05) for p in shape]
                if scan_world.nearer(ahead, others if alone else model.still, 0.003):
                    continue  # it would push something else along
                for pitch in (-60, -45, -75, -90, -30):
                    for roll in square_rolls(touch, u, math.radians(pitch)) if holds else (0.0, math.pi / 2, -math.pi / 2):
                        t = math.radians(pitch), roll
                        start, end = touch - u * BACK_M, touch + u * ON_M
                        ends = [arm.ik(p, *t) for p in (start + n * LIFT_M, start, end, end - u * 0.04, end - u * 0.04 + n * LIFT_M)]
                        if any(q is None for q in ends) or not (clear(ends[0]) and clear(ends[1]) and clear(ends[2], i if alone else ALL)):
                            continue
                        down, push = straight(start + n * LIFT_M, start, *t, 30), straight(start, end, *t, 100)
                        back = straight(end, end - u * 0.04, *t, 30)
                        away = straight(end - u * 0.04, end - u * 0.04 + n * LIFT_M, *t, 30)
                        if None in (down, push, back, away) or not all(clear(q) for q in down[::5]) or not all(clear(q, i if alone else ALL) for q in (push + back + away)[::8]):
                            continue
                        if holds and not together(push, shape):
                            continue
                        for high in (None, (1.57, -1.0, -1.2), (1.9, -1.6, -1.0)):
                            via = [] if high is None else [np.array([q0[0], *high, 0.0]), np.array([ends[0][0], *high, t[1]])]
                            way, a = [], q0
                            for b in via + [ends[0]]:
                                way += line(a, b, max(1, int(np.abs(b - a).max() / 0.012)))  # 0.6 rad/s
                                a = b
                            if all(clear(q) for q in way[::4]):
                                yield i, way + down, push, push[::-1] + down[::-1]


class Client:
    """RobotHost's two ends: the relay's socket for commands and feedback, the world's for everything else."""

    def __init__(self, relay, rp):
        self.rp, self.server, self.sequence, self.request = rp, relay + ".world", 0, 0
        self.paths = [relay + ".robothost", relay + ".worldclient"]
        self.socks = []
        for path in self.paths:
            s = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
            s.bind(path)
            s.setblocking(False)
            self.socks.append(s)
        self.relay = relay
        self.welcome = self.info = self.last_state = None
        self.touching_at, self.corrected = {}, {}
        self.worlds, self.placed, self.contacts, self.states, self.feeds, self.order = [], {}, [], [], [], []

    def close(self):
        for s, path in zip(self.socks, self.paths):
            s.close()
            os.unlink(path)

    def next(self):
        self.sequence += 1
        return self.sequence

    def say(self, data):
        self.socks[1].sendto(data, self.server)

    def poll(self):
        for k, s in enumerate(self.socks):
            while True:
                try:
                    d = s.recv(4096)
                except BlockingIOError:
                    break
                if k == 0:
                    if self.rp.kind_of(d) == self.rp.KIND_FEEDBACK:
                        self.feeds.append((time.monotonic(), {m: p for m, v, p in decode_feedback(self.rp, d) or [] if v}))
                    continue
                kind = wire.kind_of(d)
                if kind == wire.WELCOME:
                    self.welcome = wire.decode_welcome(d)
                elif kind == wire.WORLD_INFO:
                    self.info = wire.decode_world_info(d)
                elif kind == wire.WORLD:
                    w = wire.decode_world(d)
                    if w[3] == 0:
                        self.worlds.append({"sensed": w[0], "revision": w[2], "at": time.monotonic(), "poses": {}, "flags": {}})
                        self.order.append(("world", w[0]))
                    self.worlds[-1]["poses"].update({o.id: o.pose for o in w[5]})
                    self.worlds[-1]["flags"].update({o.id: o.flags for o in w[5]})
                elif kind == wire.STATE:
                    s_ = wire.decode_state(d)
                    self.states.append((s_[0], {m: q for m, q, _, _ in s_[3]}))
                    self.order.append(("state", s_[0]))
                elif kind == wire.CONTACTS:
                    self.contacts.append(wire.decode_contacts(d))
                elif kind == wire.CORRECTED:
                    a = wire.decode_corrected(d)
                    self.corrected[a[0]] = a
                elif kind == wire.PLACED:
                    p = wire.decode_placed(d)
                    self.placed[p[0]] = p
                    # The bridge sends every change of the contacts in the step it happens, on this same socket: the newest CONTACTS
                    # before an answer is what the bridge had when it answered.
                    self.touching_at[p[0]] = {(link, thing) for _, link, thing, _ in self.contacts[-1][1]} if self.contacts else set()

    def wait(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.poll()
            time.sleep(0.0005)

    def reset(self):
        """(outcome, revision)."""
        return self.place(wire.CAUSE_RESET, 0, scan_world.NO_POSE)

    def place(self, cause, thing, pose):
        self.request += 1
        r = self.request
        self.say(wire.encode_place(self.next(), time.monotonic_ns(), r, cause, thing, pose))
        end = time.monotonic() + 2.0
        while r not in self.placed and time.monotonic() < end:
            self.poll()
        p = self.placed.get(r)
        return (None, None) if p is None else (p[2], p[3])


def off(poses, home):
    """(the largest distance in mm, the largest turn in degrees, the thing) from where the scan has them."""
    d = {i: 1000 * math.dist(poses[i][:3], h[:3]) for i, h in home.items()}
    # from the vector part: the arc cosine of a 32-bit w cannot tell 0.03 degrees from none
    a = {i: math.degrees(2 * math.atan2(math.hypot(*poses[i][4:7]), abs(poses[i][3]))) for i in home}
    return max(d.values()), max(a.values()), max(d, key=d.get), d, a


def bridge_figures(log_path, out, checks):
    """What the bridge itself printed: how the scan was read and how physics kept up."""
    text = open(log_path, errors="replace").read().splitlines()
    out["bridge"] = [line for line in text if "[jetrover]" in line][:9]
    last_line = next((line for line in reversed(text) if "stopped after" in line), "")
    m = re.search(r"real-time factor ([\d.]+), longest step ([\d.]+) ms \(([\d.]+) ms since the start\)", last_line)
    out["real_time_factor"], out["longest_step_ms"] = (float(m.group(1)), float(m.group(3))) if m else (None, None)
    m2 = re.search(r"mean ([\d.]+) ms \(physics ([\d.]+)\); simulated clock at worst ([\d.]+) ms behind, now ([\d.]+) ms, ([\d.]+) ms given up", last_line)
    for k, key in enumerate(("mean_step_ms", "mean_physics_ms", "clock_worst_behind_ms", "clock_behind_at_the_end_ms", "clock_given_up_ms")):
        out[key] = float(m2.group(k + 1)) if m2 else None
    # Time given up is as often another program's doing as this one's: how much the machine had to do stands beside it.
    out["load_1min_of_cores"] = [round(os.getloadavg()[0], 1), os.cpu_count()]
    out["clock_caught_up"] = m2 is not None and out["clock_behind_at_the_end_ms"] < 2 and out["clock_given_up_ms"] == 0
    late = re.search(r"after (\d+) steps, (\d+) late", last_line)
    out["steps"], out["late_steps"] = (int(late.group(1)), int(late.group(2))) if late else (None, None)
    took = re.search(r"the scan was read in ([\d.]+) s and built in ([\d.]+) s", "\n".join(text))
    out["scan_read_s"], out["scan_build_s"] = (float(took.group(1)), float(took.group(2))) if took else (None, None)
    out["behind"] = [line.split("] ", 1)[1] for line in text if "] behind real time" in line]
    checks["keeps up with real time"] = m is not None and out["real_time_factor"] >= 0.99
    # The factor alone would let 100 ms of a 15 s run pass, which a person sees as a jerk.
    minutes = max(1.0, (out["steps"] or 0) * parse_args([]).dt / 60)
    checks["gives up at most 50 ms a minute"] = m2 is not None and out["clock_given_up_ms"] <= 50 * minutes


def run(path, args, folder):
    scan = scan_world.load(path)
    model = servo.SimModel.load()
    arm = Arm()
    defaults = parse_args([])
    pulses0 = scan_world.start_pulses(scan, model, servo.home_pulses(model, HOME))
    q0 = np.array([model.value(m, pulses0[m]) for m in range(1, 6)])
    closed_pulse = model.motors[10].closed_pulse
    home = {t.id: (*t.middle, 1, 0, 0, 0) for t in scan.things}
    names = {t.id: t.name for t in scan.things}
    name = os.path.splitext(os.path.basename(path))[0]
    out, checks = {"scan": name, "feedback": args.feedback, "thing_count": len(home), "fixed": len(scan.fixed),
                   "machine_load": f"{os.getloadavg()[0]:.1f} on {os.cpu_count()} cores"}, {}
    t0 = time.monotonic()
    plan = None
    if not args.still_only:
        plan = plan_push(scan, arm, q0, model.value(10, closed_pulse))
        out["plan_s"] = round(time.monotonic() - t0, 1)
        checks["a push was found"] = plan is not None
    if args.plan_only:
        return {**out, "push": plan and names[scan.ids[plan[0]]], "ticks": plan and [len(p) for p in plan[1:]], "checks": checks}
    g = -9.81 * scan.normal

    relay = os.path.join(folder, name[:30] + ".sock")
    log_path = os.path.join(args.logs or folder, f"{name}-{args.feedback}.log")
    log = open(log_path, "w")
    began = time.monotonic()
    command = [args.python, "-m", "teleop_isaac.jetrover_bridge", "--scan", os.path.abspath(path), "--socket", relay, "--client-socket", relay + ".robothost",
               "--world-socket", relay + ".world", "--feedback", args.feedback, "--seconds", "150"]
    bridge = subprocess.Popen((["taskset", "-c", args.cpus] if args.cpus else []) + command, cwd=HERE, stdout=log, stderr=subprocess.STDOUT)
    c = None
    try:
        for _ in range(480):
            if bridge.poll() is not None or "listening on" in open(log_path, errors="replace").read():
                break
            time.sleep(0.25)
        if bridge.poll() is not None or not os.path.exists(relay):
            checks["the bridge started"] = False
            return {**out, "checks": checks, "log": open(log_path, errors="replace").read().splitlines()[-30:]}
        out["checks"] = checks
        c = Client(relay, servo.relay_protocol())
        c.say(wire.encode_hello(c.next(), time.monotonic_ns(), 1_000_000_000, "jetrover"))
        c.wait(5.0)
        if c.worlds:
            out["start_to_first_world_s"] = round(c.worlds[0]["at"] - began, 2)
        checks["welcome"] = c.welcome is not None
        checks["world_info"] = c.info == (hashlib.sha256(open(path, "rb").read()).digest(), tuple(home))
        checks["the worlds are whole"] = len(c.worlds) > 50 and all(set(w["poses"]) == set(home) for w in c.worlds[:-1])
        if not checks["the worlds are whole"]:
            return {**out, "worlds": len(c.worlds), "checks": checks}
        rest = [off(w["poses"], home) for w in c.worlds[:-1]]
        out["at_once_mm"] = round(rest[0][0], 4)
        out["untouched_mm"], out["untouched_deg"] = round(max(r[0] for r in rest), 3), round(max(r[1] for r in rest), 3)
        out["untouched_worst"] = names[max(rest)[2]]
        out["over_2_mm"] = sum(max(r[3][i] for r in rest) > 2 for i in home)
        out["things"] = {names[i]: [round(max(r[3][i] for r in rest), 3), round(max(r[4][i] for r in rest), 3)] for i in home}
        out["still"] = f"{sum(mm <= 2 and deg <= 1 for mm, deg in out['things'].values())} of {len(home)}"
        checks["everything stands still"] = out["untouched_mm"] <= 2 and out["untouched_deg"] <= 1
        span = (c.worlds[-1]["sensed"] - c.worlds[0]["sensed"]) / 1e9
        out["world_hz"] = round((len(c.worlds) - 1) / span, 2)
        checks["world_hz"] = 45 <= out["world_hz"] <= 55
        if c.feeds:
            out["arm_start_error_pulses"] = {m: round(p - pulses0[m], 1) for m, p in sorted(c.feeds[-1][1].items())}
        checks["the arm stands where it stood in the picture"] = bool(c.feeds) and all(abs(v) <= 15 for v in out["arm_start_error_pulses"].values())
        if plan is None or args.still_only:
            return out  # with the pace, from the finally

        # the push
        i, way, push, back = plan
        target = scan.ids[i]
        last = {m: pulses0[m] for m in pulses0}

        def follow(points, until=None):
            tick = time.monotonic()
            for q in points:
                want = {m + 1: model.pulse(m + 1, float(v)) for m, v in enumerate(q + arm.sag(q, g, defaults.stiffness))}
                want[10] = last[10] + max(-10.0, min(10.0, closed_pulse - last[10]))
                c.socks[0].sendto(encode_command([(m, p, min(1000.0, max(20.0, abs(p - last[m]) / 0.02 / defaults.speed_scale))) for m, p in want.items()]), relay)
                last.update(want)
                tick += 0.02
                c.wait(max(0.0, tick - time.monotonic()))
                if until is not None and until():
                    return

        def settle():
            """Until the arm has come to a stop, after the drives' and the relay's delays; 2 s at most."""
            for _ in range(20):
                was = c.feeds[-1][1] if c.feeds else {}
                c.wait(0.1)
                if c.feeds and all(abs(c.feeds[-1][1].get(m, p) - p) < 0.5 for m, p in was.items() if m <= 5):
                    return

        def touched():
            """The links on the target in the newest CONTACTS that are of now."""
            newest = c.contacts[-1] if c.contacts else None
            if newest is None or c.worlds[-1]["sensed"] - newest[0] > 60_000_000:
                return set()
            return {link for _, link, thing, _ in newest[1] if thing == target}

        links = args.links
        before = c.worlds[-1]["poses"][target]
        follow([q0] * 60 + way)
        out["moved_by_the_way_there_mm"] = round(off(c.worlds[-1]["poses"], home)[0], 2)
        follow(push)
        asked = arm.pads(push[-1])
        settle()
        stands = arm.pads([model.value(m, c.feeds[-1][1][m]) for m in range(1, 6)])
        out["pads_short_of_the_end_mm"] = round(1000 * math.dist(asked, stands), 1)
        out["pads_travelled_mm"] = round(1000 * math.dist(arm.pads(push[0]), stands), 1)
        out["push"] = names[target]
        out["touched_by"] = sorted({links.get(link, str(link)) for s in c.contacts for _, link, thing, _ in s[1] if thing == target})
        out["touched_ids"] = sorted({thing for s in c.contacts for _, _, thing, _ in s[1]})
        checks["a finger's contact names the thing"] = any("finger" in x for x in out["touched_by"])
        out["pushed_mm"] = round(1000 * math.dist(c.worlds[-1]["poses"][target][:3], before[:3]), 1)
        checks["pushed 30 mm"] = out["pushed_mm"] >= 30

        # RESET against a finger: the arm goes on pushing, 8 mm at most, and asks while a finger is on a thing. It counts only when one
        # was still there as the bridge answered (what the bridge had then, touching_at); an answer without one says nothing about this
        # rule (the arm may well stand in a thing's place: OVERLAPS_ARM), so it is asked again further on. Never on it: not tested.
        fingers = {k for k, v in links.items() if "finger" in v}
        ahead = [push[-1] + (push[-1] - push[-2]) * k * 0.5 for k in range(1, 20)]
        asked_for, tested = [], False
        while not tested and None not in asked_for and wire.APPLIED not in asked_for:
            if not touched() & fingers and ahead:
                gone = 0

                def on_it():
                    nonlocal gone
                    gone += 1
                    return bool(touched() & fingers)

                follow(ahead, until=on_it)
                ahead = ahead[gone:]
            if not touched() & fingers:
                break
            now = c.worlds[-1]["poses"][target]
            outcome, _ = c.reset()
            asked_for.append(outcome)
            tested = any(link in fingers and thing in home for link, thing in c.touching_at.get(c.request, ()))
            c.wait(0.1)
        out["reset_against_a_finger"], out["finger_on_it"] = asked_for, tested
        checks["RESET against a finger was tested"] = tested
        if tested:
            checks["RESET against a finger is refused"] = asked_for[-1] == wire.ARM_TOUCHING and math.dist(c.worlds[-1]["poses"][target][:3], now[:3]) < 0.01

        follow(back)
        c.wait(0.3)
        settle()
        asked_at = time.monotonic()
        outcome, revision = c.reset()
        c.wait(0.5)
        after = [w for w in c.worlds if w["revision"] == revision] if outcome == wire.APPLIED else []
        out["reset"] = outcome
        checks["RESET is applied"] = outcome == wire.APPLIED and bool(after)
        if after:
            first = off(after[0]["poses"], home)
            limits = limits_after_reset(path)

            def is_back(poses):
                return set(poses) == set(home) and all(mm <= limits[i] for i, mm in off(poses, home)[3].items())

            back_at = next((w["at"] for w in after if is_back(w["poses"])), None)
            out["reset_to_world_ms"] = None if back_at is None else round(1000 * (back_at - asked_at), 1)
            older = [w for w in c.worlds if w["sensed"] < after[0]["sensed"]]
            out["after_reset_mm"], out["after_reset_deg"] = round(first[0], 4), round(first[1], 4)
            out["world_after_ms"] = round((after[0]["sensed"] - older[-1]["sensed"]) / 1e6, 1)
            later = [off(w["poses"], home) for w in after[:-1]]
            out["after_reset_later_mm"] = round(max((r[0] for r in later), default=first[0]), 3)
            checks["everything is back in the first WORLD"] = is_back(after[0]["poses"])
            out["after_reset_worst"], out["nested"] = names[first[2]], sorted(names[i] for i in home if limits[i] > BACK_MM)
            checks["and stays there"] = out["after_reset_later_mm"] <= 2

        # A thing with others on it is moved by hand: what stood on it falls, and nothing worse. Then all back once more.
        follow(way[:-30][::-1])  # the way there without its last piece, the 30 points down to the thing
        settle()
        hand = ByHand(scan, [p for ps in arm.at(q0, model.value(10, closed_pulse)).values() for p in ps])
        loads = sorted((i for i in range(len(home)) if hand.on[i]), key=lambda i: -len(hand.carried(i)))
        under, spot = next(((i, p) for i in loads for p in [hand.free_place(i)] if p is not None), (None, None))
        out["moved_from_under"] = "no thing carries another and has a free place" if under is None else {"thing": scan.things[under].name}
        if under is not None:
            fell, start = out["moved_from_under"], c.worlds[-1]["poses"]
            outcome, revision = c.place(wire.CAUSE_HEADSET, scan.ids[under], spot)
            c.wait(2.5)
            seen = [w for w in c.worlds if w["revision"] == revision][:-1]
            checks["a thing under others can be moved"] = outcome == wire.APPLIED and len(seen) > 50
            if checks["a thing under others can be moved"]:
                up = lambda p: float(np.asarray(p[:3]) @ scan.normal) + scan.d  # noqa: E731
                rest = [scan.ids[k] for k in range(len(home)) if k != under]
                speed = max(math.dist(a["poses"][i][:3], b["poses"][i][:3]) / max(1e-9, (b["sensed"] - a["sensed"]) / 1e9) for a, b in zip(seen, seen[1:]) for i in rest)
                over = [up(w["poses"][i]) for w in seen for i in home if any(inside(s.points, w["poses"][i]) > 0 for s in scan.slab)]
                last_ = seen[-1]["poses"]
                fell.update(carried=[scan.things[k].name for k in sorted(hand.carried(under))], put_mm_off=round(1000 * math.dist(last_[scan.ids[under]][:2], spot[:2]), 1),
                            rose_mm=round(1000 * max(up(w["poses"][i]) - up(start[i]) for w in seen for i in rest), 1), fastest_m_s=round(speed, 2),
                            lowest_middle_over_the_table_mm=round(1000 * min(over), 1), left_the_table=[names[i] for i in home if up(last_[i]) < -0.01],
                            went_mm={names[i]: round(1000 * math.dist(last_[i][:3], start[i][:3])) for i in rest})
                # A fall from the highest thing's height is the fastest that gravity gives; more came from being pushed out of something.
                checks["what stood on it only falls"] = fell["rose_mm"] <= 20 and speed <= math.sqrt(2 * 9.81 * max(up(start[i]) for i in rest)) + 0.3
                checks["and not through the table"] = min(over) > 0
            outcome, revision = c.reset()
            c.wait(0.5)
            after = [w for w in c.worlds if w["revision"] == revision] if outcome == wire.APPLIED else []
            limits = limits_after_reset(path)
            fell["back_mm"] = round(off(after[0]["poses"], home)[0], 4) if after else None
            checks["and RESET puts all back"] = bool(after) and all(mm <= limits[i] for i, mm in off(after[0]["poses"], home)[3].items())
        out["feedback_hz"] = round((len(c.feeds) - 1) / (c.feeds[-1][0] - c.feeds[0][0]), 2) if len(c.feeds) > 1 else None

        if args.feedback == "physics":
            worlds = [s for k, s in c.order if k == "world"]
            paired = sum(a[0] == "world" and b == ("state", a[1]) for a, b in zip(c.order, c.order[1:]))
            out["worlds"], out["states"], out["worlds_followed_by_the_state_of_the_same_time"] = len(worlds), len(c.states), paired
            checks["STATE and WORLD carry the same time"] = len(worlds) > 200 and paired >= len(worlds) - 1 and {s for s, _ in c.states} <= set(worlds)
            by_pulse = [max(abs(model.pulse(m, q) - f[m]) for m, q in s.items() if m in f and m <= 5) for (_, s), (_, f) in zip(c.states[-50:], c.feeds[-50:])]
            out["state_against_relay_feedback_pulses"] = round(max(by_pulse), 3) if by_pulse else None
        else:
            checks["no STATE without --feedback physics"] = not c.states
    finally:
        bridge.terminate()
        try:
            bridge.wait(30)
        except subprocess.TimeoutExpired:
            bridge.kill()
        log.close()
        if c is not None:
            c.close()
            bridge_figures(log_path, out, checks)
    return out


def main() -> int:
    a = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    a.add_argument("scans", nargs="+")
    a.add_argument("--feedback", choices=("servo", "physics"), default="servo")
    a.add_argument("--python", default=sys.executable)
    a.add_argument("--cpus", default="", help="taskset for the bridge (empty: none)")
    a.add_argument("--logs", default="", help="where each bridge's log goes (default: a temporary folder, deleted)")
    a.add_argument("--still-only", action="store_true", help="only 1, 2 and 6: no push and no RESET")
    a.add_argument("--plan-only", action="store_true", help="only work out each push, without Isaac")
    args = a.parse_args()
    args.links = dict(enumerate(urdf_links(URDF)))
    results = []
    with tempfile.TemporaryDirectory(prefix="swc-") as folder:
        for path in args.scans:
            try:
                r = run(path, args, folder)
            except scan_world.ScanRefused as e:
                r = {"scan": path, "checks": {"the scan is taken": False}, "error": str(e)}
            except Exception as e:  # one scan's failure is its own: the others still get their turn
                r = {"scan": path, "checks": {"the check ran through": False}, "error": f"{type(e).__name__}: {e}"}
            r["missing"] = sorted(k for k, v in r.items() if v is None)
            r["passes"] = bool(r["checks"]) and all(r["checks"].values()) and not r["missing"]
            print("SCAN " + json.dumps(r), flush=True)
            results.append(r)
    passes = all(r["passes"] for r in results)
    print("RESULT " + json.dumps({"passes": passes, "failed": {r["scan"]: [k for k, v in r["checks"].items() if not v] + r["missing"] for r in results if not r["passes"]}}), flush=True)
    return 0 if passes else 1


if __name__ == "__main__":
    sys.exit(main())
