"""What the check of the whole chain does to a scanned table (scan_chain_check.sh; docs/adr/0041), and which of the table's things an
operator's hand can push at all (docs/metrics.md, "pushable things"). Run from robot/isaac with Isaac Sim's Python, no Isaac is started:
``python scan_chain_plan.py <scan.tscan> <plan.json> <Teleop.Eval.dll>``.

A push is a path of the operator's hand: up from where the arm stands, over, down beside the thing, against it, and back. The headset
app's own clutch and collision-aware IK turn it into joints, and RobotHost's own check judges them (``Teleop.Eval hand-path``); the way of
the arm's boxes past the table's things is judged here. One way of driving for every table: the numbers below.

The plan: ``things`` (id, name, where the scan has it, how far off it may be in the first frame after a RESET), ``normal`` (the table's),
``moves`` (what is moved by hand first, worked out by scan_world_check.ByHand: the ``id``, the ``free`` pose, and the ``stack`` pose on the
thing ``on``, whose top is ``rise_mm`` over the table; 0 and null where no two carry each other), ``pushes`` in the order to try them, each
with its ``target`` and the hand paths ``way``, ``push``, ``back`` as knots (seconds, wrist x, y, z, pitch, roll) and ``reset_at``, the second
of ``back`` at which the arm is clear of everything and the RESET is asked for; and ``reasons``, for each thing without a push, why.
"""

from __future__ import annotations

import json
import math
import os
import subprocess
import sys
import time

import numpy as np

from scan_world_check import (BACK_M, BACK_MM, CLEAR_M, HERE, HOME, LIFT_M, ON_M, SHOULDER_Z, UPPER, Arm, ByHand, flat_sides, parse_args)
from teleop_isaac import scan_world, servo

GRIPPER = 10
TURN = 0.5  # rad, how far the thing is turned on its free place
EACH = 2  # pushes of one thing at most, from different sides
PUSH_M_S, WAY_M_S, YAW_RAD_S, WRIST_RAD_S = 0.045, 0.2, 1.0, 1.5  # how fast the operator's hand asks for things
TRAVEL = ((0.24, None), (0.24, 0.0), (0.20, 0.0), (0.28, None))  # the wrist's height on the way over, and its pitch there (None: the push's)
OUT_OF_REACH, CHASSIS, FLOOR, NEIGHBOUR = "out of reach", "own chassis in the way", "too near the floor", "neighbour in the way"


def wrist_of(q):
    """Where the joints put the wrist: x, y, z, pitch, roll."""
    r = UPPER * (math.cos(q[1]) + math.cos(q[1] + q[2]))
    return [r * math.cos(q[0]), r * math.sin(q[0]), SHOULDER_Z + UPPER * (math.sin(q[1]) + math.sin(q[1] + q[2])), q[1] + q[2] + q[3], q[4]]


class Hand:
    """The app's clutch and IK, and RobotHost's check, for one hand path at a time."""

    def __init__(self, eval_dll):
        root = os.path.join("..", "..")  # relative: the same words for every dotnet
        self.p = subprocess.Popen(["dotnet", eval_dll, "hand-path", "--profile", os.path.join(root, "core", "RobotProfiles", "jetrover.json")],
                                  cwd=HERE, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)

    def track(self, start, knots, strict=False):
        self.p.stdin.write(json.dumps({"start": [float(v) for v in start], "knots": knots, "strict": strict}) + "\n")
        self.p.stdin.flush()
        line = self.p.stdout.readline()
        if not line:
            raise RuntimeError("Teleop.Eval hand-path gave no answer")
        return json.loads(line)

    def close(self):
        self.p.stdin.close()
        self.p.wait(10)


def timed(points):
    """Knots with their seconds, from the operator's speeds."""
    out, t = [[0.0, *map(float, points[0])]], 0.0
    for a, b in zip(points, points[1:]):
        turn = abs(math.remainder(math.atan2(b[1], b[0]) - math.atan2(a[1], a[0]), 2 * math.pi))
        t += max(math.dist(a[:3], b[:3]) / WAY_M_S, turn / YAW_RAD_S, abs(b[3] - a[3]) / WRIST_RAD_S, abs(b[4] - a[4]) / WRIST_RAD_S)
        out.append([round(t, 4), *map(float, b)])
    return out


def after(first, second):
    """Two paths as one."""
    return first + [[round(first[-1][0] + k[0], 4), *k[1:]] for k in second[1:]]


def kept_aside(track, since, until):
    """What first keeps the arm from following the hand between two seconds of its path (``Teleop.Eval hand-path``), or None. Anywhere in
    between counts: an arm that stood still on the way down stands still through the whole push."""
    return next((a["why"] for a in track["aside"] if a["to"] > since and a["from"] < until), None)


class Planner:
    def __init__(self, scan, arm, hand, q0, closed, stiffness):
        self.scan, self.arm, self.hand, self.q0, self.closed, self.stiffness = scan, arm, hand, q0, closed, stiffness
        self.model = scan_world.ScanModel(scan)
        self.shapes = [self.model.shape(i, p) for i, p in enumerate(self.model.home)]
        self.g = -9.81 * scan.normal
        self.still = self.model.still + list(scan.slab)

    def held(self, p, pitch, roll):
        """(joints that hold the pads at ``p``, the drives' joints for it: the arm's own weight pulls it down, the operator corrects by eye)."""
        q = self.arm.ik(p, pitch, roll)
        return None if q is None else (q, q + self.arm.sag(q, self.g, self.stiffness))

    def others(self, i):
        return [p for k, s in enumerate(self.shapes) if k != i for p in s] + self.still

    def touches(self, q, obstacles, margin=CLEAR_M):
        return scan_world.nearer([p for link, ps in self.arm.at(q, self.closed).items() if link != "base_link" for p in ps], obstacles, margin)

    def travel(self, above, high, pitch):
        """The hand's way from where the arm stands to ``above``: up, over at one height, and down."""
        a, b = wrist_of(self.q0), above
        pitch = b[3] if pitch is None else pitch
        reach = math.sqrt((2 * UPPER - 0.004) ** 2 - (high - SHOULDER_Z) ** 2)
        ra, rb = (min(math.hypot(*w[:2]), reach) for w in (a, b))
        ya, yb = math.atan2(a[1], a[0]), math.atan2(b[1], b[0])
        points, n = [a, [ra * math.cos(ya), ra * math.sin(ya), high, a[3], a[4]]], 12
        for k in range(1, n + 1):
            r, y = ra + (rb - ra) * k / n, ya + (yb - ya) * k / n
            points.append([r * math.cos(y), r * math.sin(y), high, a[3] + (pitch - a[3]) * k / n, a[4] + (b[4] - a[4]) * k / n])
        return points + [b]

    def candidates(self, i):
        """(thing's shape moves on freely, direction, where the pads touch it, pitch, roll, how far on), best first."""
        shape, n = self.shapes[i], self.scan.normal
        points = np.vstack([p.points for p in shape])
        height = points @ n + self.scan.d
        low, tall = height.min(), height.max() - height.min()
        com = np.asarray(self.model.body_pose(i, self.model.home[i])[:3]) + np.asarray(self.scan.things[i].com)
        level = np.eye(3) - np.outer(n, n)
        sides = flat_sides(shape, n)
        around = [level @ np.array([math.cos(t * math.pi / 8), math.sin(t * math.pi / 8), 0.0]) for t in range(16)]
        kinds = [(u / np.linalg.norm(u), flat) for us, flat in ((sides, True), (around, False)) for u in us]
        rest = self.others(i)
        free = [[not scan_world.nearer([p.moved(np.eye(3), u * d + n * 0.006) for d in (0.02, 0.05) for p in shape], o, 0.003) for o in (rest, self.model.still)]
                for u, _ in kinds]
        heights = list(dict.fromkeys([max(up * tall, 0.012) for up in (0.5, 0.3, 0.75)] + ([0.018, 0.024] if tall < 0.03 else [])))  # m over its foot
        for on in (ON_M, 0.04):
            for alone in (True, False):
                for up in heights:
                    for (u, flat), (alone_here, not_fixed) in zip(kinds, free):
                        if alone_here != alone:
                            continue
                        foot = com + n * (low + up - (com @ n + self.scan.d))
                        touch = foot + u * ((points @ u).min() - foot @ u)
                        yaw = math.atan2(touch[1], touch[0])
                        for pitch in map(math.radians, (-60, -45, -75, -90, -30, -15)):
                            left = np.array([-math.sin(yaw), math.cos(yaw), 0.0])
                            ahead = np.array([math.cos(yaw) * math.cos(pitch), math.sin(yaw) * math.cos(pitch), math.sin(pitch)])
                            square = math.atan2(-(left @ u), np.cross(ahead, left) @ u)  # the two fingers side by side across u
                            for roll in sorted((square, square - math.copysign(math.pi, square)), key=abs) if flat else (0.0, math.pi / 2, -math.pi / 2):
                                if abs(roll) <= math.pi / 2:  # the app's limit
                                    yield not_fixed, u, touch, pitch, roll, on

    def pushes(self, i):
        """(up to EACH pushes of thing ``i`` from different sides, why there is none). The reason is what stopped the tries that got furthest,
        and most of those: nothing the arm reaches; its own body beside the thing or the floor under it (the app and RobotHost keep the arm
        off both); something else on the table there; then the same on the way."""
        found, stage, whys, sides = [], 0, [OUT_OF_REACH], []
        rest, n, lift = self.others(i), self.scan.normal, self.scan.normal * LIFT_M

        def got(to, reason):
            nonlocal stage, whys
            if to > stage:
                stage, whys = to, []
            if to == stage:
                whys.append(reason)

        def refused(track, why):
            by = track["refused"] or {"range": "range", "floor": "the floor", "height": "the floor"}.get(why, "")
            return (1, OUT_OF_REACH) if by == "range" else (2, FLOOR) if by.find("the floor") >= 0 else (2, CHASSIS)

        for not_fixed, u, touch, pitch, roll, on in self.candidates(i):
            if any(u @ v > 0.8 for v in sides):
                continue
            start, end = touch - u * BACK_M, touch + u * on
            if any(self.arm.ik(p, pitch, roll) is None for p in (start + lift, start, end, end - u * 0.04, end - u * 0.04 + lift)):
                continue
            line = [self.held(start + (end - start) * k / 4, pitch, roll) for k in range(5)]
            if None in line:
                continue
            push = [[round(k / 4 * (BACK_M + on) / PUSH_M_S, 4), *wrist_of(q[1])] for k, q in enumerate(line)]
            alone = self.hand.track(line[0][1], push, strict=True)
            if alone["refused"] or alone["off_s"] >= 0:
                got(*refused(alone, alone["off_why"]))
                continue
            if not not_fixed or any(self.touches(q[0], rest) for q in (line[0], line[2], line[4])):
                got(3, NEIGHBOUR)
                continue
            hit = self.arm.at(line[2][0], self.closed)
            if not any(scan_world.nearer(hit[f], self.shapes[i], 0.0) for f in ("left_finger", "right_finger")):
                continue  # over the thing or past it
            above, off, high = (self.held(p, pitch, roll) for p in (start + lift, end - u * 0.04, end - u * 0.04 + lift))
            if None in (above, off, high):
                continue
            for travel in TRAVEL:
                over = self.travel(wrist_of(above[1]), *travel)
                way = timed(over + [wrist_of(line[0][1])])
                back = timed([wrist_of(q[1]) for q in (line[4], off, high, above)] + over[-2::-1])
                whole = after(after(way, push), back)
                t0, t1 = way[-1][0], way[-1][0] + push[-1][0]
                track = self.hand.track(self.q0, whole)
                aside = kept_aside(track, t0 - 0.1, t1 + 0.1)
                if track["refused"] or aside:
                    step, reason = refused(track, aside)
                    got(3 + step, reason)
                    continue
                rows = np.array(track["rows"])
                sampled = rows[::12]
                sag = np.array([self.arm.sag(r[1:], self.g, self.stiffness) for r in sampled])
                real = np.column_stack([rows[:, 0], *(rows[:, k + 1] - np.interp(rows[:, 0], sampled[:, 0], sag[:, k]) for k in range(5))])
                # from the first tick with the finger at the thing on, only what is not the thing counts
                everything = rest + self.shapes[i]
                if any(self.touches(r[1:], everything if r[0] < t0 else rest) for r in real[::3]):
                    got(6, NEIGHBOUR)
                    continue
                lifted = back[3][0]
                found.append({"target": self.scan.ids[i], "way": way, "push": push, "back": back, "reset_at": round(lifted + min(0.3, (back[-1][0] - lifted) / 2), 3)})
                sides.append(u)
                break
            if len(found) >= EACH:
                break
        return found, None if found else max(whys, key=whys.count)


def main() -> int:
    if len(sys.argv) != 4:
        print(__doc__, file=sys.stderr)
        return 64
    path, out, eval_dll = sys.argv[1:]
    scan = scan_world.load(path)
    model, arm, defaults = servo.SimModel.load(), Arm(), parse_args([])
    pulses = scan_world.start_pulses(scan, model, servo.home_pulses(model, HOME))
    q0 = np.array([model.value(m, pulses[m]) for m in range(1, 6)])
    began = time.monotonic()

    hand = ByHand(scan, [p for ps in arm.at(q0, model.value(GRIPPER, pulses[GRIPPER])).values() for p in ps])
    pair = hand.pair()
    top = [pair[0]] if pair else [k for k in range(len(scan.things)) if not hand.on[k]]
    k, free = next(((k, p) for k in top for p in [hand.free_place(k, TURN)] if p is not None), (None, None))
    if k is None:
        print("[plan] no thing on this table has a free place to be put on", file=sys.stderr)
        return 1
    moves = {"id": scan.ids[k], "free": free, "on": scan.ids[pair[1]] if pair else 0, "stack": pair[2] if pair else None,
             "rise_mm": 1000 * pair[3] if pair else 0.0}

    app = Hand(eval_dll)
    planner = Planner(scan, arm, app, q0, model.value(GRIPPER, model.motors[GRIPPER].closed_pulse), defaults.stiffness)
    of = [planner.pushes(i) for i in range(len(scan.things))]
    app.close()
    # every thing's first push before any second one
    pushes = [ps[k] for k in range(EACH) for ps, _ in of if len(ps) > k]
    reasons = {str(scan.ids[i]): why for i, (_, why) in enumerate(of) if why}
    doc = {"scan": scan.name, "things": [{"id": t.id, "name": t.name, "middle": list(t.middle), "limit_mm": BACK_MM} for t in scan.things],
           "normal": [float(v) for v in scan.normal], "moves": moves, "pushes": pushes, "reasons": reasons}
    with open(out, "w") as f:
        json.dump(doc, f)
    on = f"on '{scan.things[pair[1]].name}'" if pair else "on nothing: no two things carry each other"
    print(f"[plan] by hand: '{scan.things[k].name}' to ({free[0]:.3f}, {free[1]:.3f}), then {on}")
    for t, (ps, why) in zip(scan.things, of):
        print(f"[plan] '{t.name}' (id {t.id}): " + (why or f"{len(ps)} push(es)"))
    counts = {w: list(reasons.values()).count(w) for w in (OUT_OF_REACH, CHASSIS, FLOOR, NEIGHBOUR)}
    print(f"[plan] within an operator's reach: {len(scan.things) - len(reasons)} of {len(scan.things)}; "
          + ", ".join(f"{n} {w}" for w, n in counts.items()) + f"; {time.monotonic() - began:.0f} s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
