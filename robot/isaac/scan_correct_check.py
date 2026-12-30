"""Corrections of a scan's world in the real bridge (docs/adr/0041 sections 10 and 11; CORRECT of the arm-server wire): what the live scan
will ask for, asked for here. Run from robot/isaac on the GPU machine: ``python scan_correct_check.py <scan.tscan>...``. Prints one
``STEP {...}`` line for each batch, one ``SCAN {...}`` line for each scan and one ``RESULT {...}`` line, and exits non-zero when a check
fails, a number is missing, or a kind of batch was possible on none of the tables.

The batches are worked out before the bridge starts, from the scan's own pieces: a thing slides by 60 mm; one goes onto another; one
half over an edge, one in the air and one in its neighbour are refused; two swap places; a thing moves with all that stands on it; one is
taken away, another put in its place, and the first brought back elsewhere; one with things on it is taken away. Before that last one,
things are lifted and let fall, and RESET must put every thing at its home: where the last correction that was carried out set it, or where
it was scanned, within 0.5 mm in the first WORLD. After the last one a RESET must leave the thing away. All of it once with the arm at rest
and once while it swings, each in a bridge of its own. For every batch (docs/metrics.md section 10):

- accepted: each corrected thing stays within 1 mm and 1 degree of the pose in the answer for the next second, one that was set on another
  thing within 3 mm and 3 degrees (a scanned top is not flat);
- every other thing stays within 0.1 mm of where it was, one that a corrected thing is inside of (up to 2 mm are accepted, and physics
  parts them) within 1 mm; those that stood on a thing taken away from under them may fall;
- refused: with the outcome worked out here, and nothing moves;
- all of a batch's things are at their places in one and the same WORLD.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import subprocess
import sys
import tempfile
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from jetrover_check import encode_command  # noqa: E402
from scan_world_check import BACK_MM, Arm, Client, bridge_figures, off  # noqa: E402
from teleop_isaac import scan_world, servo, wire  # noqa: E402
from teleop_isaac.jetrover_bridge import HOME, parse_args  # noqa: E402

FIX, AWAY, BACK = wire.CAUSE_CORRECTION, wire.CAUSE_TAKE_AWAY, wire.CAUSE_BRING_BACK
SETTLE_MM, SETTLE_DEG, OTHERS_MM = 1.0, 1.0, 0.1
ON_A_THING_MM, ON_A_THING_DEG, GIVES_WAY_MM = 3.0, 3.0, 1.0  # set on another thing; overlapped by one that was set
SLIDE_M, LIFT_M = 0.06, 0.1
SWING_S = 4.0  # one swing there and back
KINDS = ("slide", "onto another", "half over an edge", "in the air", "in its neighbour", "swap", "with what stands on it", "taken away",
         "put in its place", "brought back", "taken from under others")


class Planner:
    """The batches of one table, one after the other, each from where the one before leaves the things."""

    def __init__(self, scan, arm_boxes):
        self.scan, self.boxes = scan, {"swing": arm_boxes}
        self.m = scan_world.ScanModel(scan)
        self.steps = []

    def try_(self, entries):
        return self.m.check_batch(entries, lambda: self.boxes, set(), set())

    def carried(self, i):
        """The things on thing ``i``, whatever they stand on in turn, from the bottom up; nothing when one of them stands on another too."""
        n, up = len(self.scan.things), self.scan.normal
        shapes = [self.m.shape(k, p) for k, p in enumerate(self.m.poses)]
        low = [min(float((p.points @ up).min()) for p in s) for s in shapes]
        on = {i}
        for k in sorted(range(n), key=lambda k: low[k]):
            if k not in on and k not in self.m.away and low[k] > low[i] + 0.002 and any(scan_world.nearer(shapes[k], shapes[j], 0.0015) for j in on):
                on.add(k)
        return sorted(on - {i}, key=lambda k: low[k])

    def add(self, kind, entries, outcome=wire.APPLIED, free=()):
        ids = self.scan.ids
        got, stopped, found = self.try_(entries)
        assert got == outcome, (kind, got, outcome)
        self.steps.append({"kind": kind, "entries": entries, "outcome": outcome, "stopped": stopped, "free": [ids[k] for k in free], **self.contacts(found)})
        for c, i, p in found:
            self.m.poses[i] = p
            self.m.away = self.m.away | {i} if c == AWAY else self.m.away - {i}

    def contacts(self, found):
        """How deep (mm) the things of a batch are in others at their new places (up to OVERLAP_M is accepted, and physics then parts them),
        which others those are, and which things of the batch do not stand on the table: each of them has its own limit."""
        ids, put = self.scan.ids, {i: p for c, i, p in found if c != AWAY}
        deep, gives, on = 0.0, [], []
        for k, p in enumerate(self.m.poses):
            if k not in put and k not in self.m.away:
                d = max((-scan_world.gap(a, b) for i, q in put.items() for a in self.m.shape(i, q) for b in self.m.shape(k, p)), default=0.0)
                deep = max(deep, d)
                if d > 1e-4:
                    gives.append(ids[k])
        for i, q in put.items():
            if not scan_world.nearer(self.m.shape(i, q), self.scan.slab, 0.0005):
                on.append(ids[i])
        return {"in_others_mm": round(1000 * deep, 2), "gives_way": gives, "on_a_thing": on}

    def moved(self, i, dx, dy):
        """Thing ``i``'s pose moved along the table."""
        a, b = self.m.across
        p = self.m.poses[i]
        return (*(float(v) for v in np.asarray(p[:3]) + dx * a + dy * b), *p[3:])

    def standing(self, i, x, y):
        """Thing ``i`` as it stands now, at x, y on whatever is there."""
        return self.m.set_down(i, (x, y, *self.m.poses[i][2:]))

    def find(self, kind, options, outcome=wire.APPLIED, free=()):
        """The first of ``options`` (lists of entries) that gives ``outcome``; False when none does."""
        for entries in options:
            if self.try_(entries)[0] == outcome:
                self.add(kind, entries, outcome, free)
                return entries
        return False

    def spots(self):
        """Places over the table, near its things."""
        xy = np.array([p[:2] for p in self.m.home])
        lo, hi = xy.min(0) - 0.12, xy.max(0) + 0.12
        grid = [(float(x), float(y)) for x in np.arange(lo[0], hi[0], 0.03) for y in np.arange(lo[1], hi[1], 0.03)]
        return [grid[k] for k in np.random.default_rng(1).permutation(len(grid))]

    def plan(self):
        ids, m = self.scan.ids, self.m
        turns = [(math.cos(a), math.sin(a)) for a in np.arange(16) * math.pi / 8]
        loads = {i: self.carried(i) for i in range(len(ids))}
        free = sorted((i for i in loads if not loads[i]), key=lambda i: self.scan.things[i].mass)

        def onto(i):
            for j in range(len(ids)):
                if j != i:
                    c = m.poses[j]
                    for dx, dy in [(0, 0), *((0.03 * a, 0.03 * b) for a, b in turns[::2]), *((0.06 * a, 0.06 * b) for a, b in turns[::2])]:
                        pose = self.standing(i, c[0] + dx, c[1] + dy)
                        if pose[2] > c[2] and math.dist(pose[:2], m.poses[i][:2]) > 0.03:
                            yield [(FIX, ids[i], pose)]

        def over_an_edge(i):
            for x, y in self.spots():
                yield [(FIX, ids[i], self.standing(i, x, y))]

        def swapped():
            for i in free:
                for j in free:
                    if i < j:
                        a, b = m.poses[i], m.poses[j]
                        m.away = {i, j}
                        try:
                            pair = [(FIX, ids[i], self.standing(i, *b[:2])), (FIX, ids[j], self.standing(j, *a[:2]))]
                        finally:
                            m.away = set()
                        yield pair

        self.find("slide", ([(FIX, ids[i], self.moved(i, SLIDE_M * a, SLIDE_M * b))] for i in free for a, b in turns))
        self.find("onto another", (e for i in free for e in onto(i)))
        self.find("half over an edge", (e for i in free for e in over_an_edge(i)), wire.WOULD_FALL)
        i = free[0]
        p = m.poses[i]
        self.find("in the air", [[(FIX, ids[i], (*(float(v) for v in np.asarray(p[:3]) + 0.3 * self.scan.normal), *p[3:]))]], wire.NOTHING_UNDER)
        self.find("in its neighbour", ([(FIX, ids[i], (*m.poses[j][:3], *m.poses[i][3:]))] for i in free for j in range(len(ids)) if j != i), wire.OVERLAPS_OBJECT)
        loads = {i: self.carried(i) for i in range(len(ids))}  # one stands on another now
        free = [i for i in free if not loads[i]]
        self.find("swap", swapped())
        loads = {i: self.carried(i) for i in range(len(ids))}
        most = sorted((i for i in loads if loads[i]), key=lambda i: -len(loads[i]))
        self.find("with what stands on it", ([(FIX, ids[k], self.moved(k, d * a, d * b)) for k in (i, *loads[i])] for i in most for d in (0.04, 0.02, 0.01) for a, b in turns))
        loads = {i: self.carried(i) for i in range(len(ids))}
        free = [i for i in range(len(ids)) if not loads[i]]
        for i in sorted(free, key=lambda i: -self.scan.things[i].mass):  # something else of those must stand where this one stood
            m.away = {i}
            other = next((e for j in free if j != i for e in [[(FIX, ids[j], self.standing(j, *m.poses[i][:2]))]] if self.try_(e)[0] == wire.APPLIED), None)
            m.away = set()
            if other is None:
                continue
            self.add("taken away", [(AWAY, ids[i], scan_world.NO_POSE)])
            self.add("put in its place", other)
            self.find("brought back", ([(BACK, ids[i], self.standing(i, x, y))] for x, y in self.spots()))
            break
        loads = {i: self.carried(i) for i in range(len(ids))}
        most = sorted((i for i in loads if loads[i]), key=lambda i: len(loads[i]))
        if most:
            # What falls may push its neighbours: only the things that nothing falls against would have to stand still, and that is not known here.
            self.add("taken from under others", [(AWAY, ids[most[0]], scan_world.NO_POSE)], free=[k for k in range(len(ids)) if k != most[0]])
            self.steps[-1]["on_it"] = [ids[k] for k in loads[most[0]]]
        return self.steps


def swing(arm, scan, q0, finger):
    """(how far the arm may swing about its base either way from ``q0``, rad; its boxes over all of that), clear of everything on the table."""
    m = scan_world.ScanModel(scan)
    there = [p for i, pose in enumerate(m.poses) for p in m.shape(i, pose)] + m.still + m.ground
    for reach in (0.4, 0.3, 0.2, 0.1, 0.05):
        ways = [arm.at(q0 + np.array([y, 0, 0, 0, 0]), finger) for y in np.linspace(-reach, reach, 2 * int(reach / 0.05) + 1)]
        moving = [p for w in ways for k, ps in w.items() if k != "base_link" for p in ps]
        if not scan_world.nearer(moving, there, 0.01):
            return reach, [p for w in ways for ps in w.values() for p in ps]
    return 0.0, []


def turn_deg(a, b):
    r = scan_world.rotation(a[3:]).T @ scan_world.rotation(b[3:])
    return math.degrees(math.asin(min(1.0, float(np.linalg.norm([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])) / 2)))


def judge(step, answer, before, after, names):
    """One batch's figures and whether they hold. ``before``: the last WORLD before it was asked; ``after``: those of the second after it."""
    out = {"kind": step["kind"], "things": [names[i] for _, i, _ in step["entries"]], "outcome": answer and answer[1], "in_others_mm": step["in_others_mm"]}
    applied = step["outcome"] == wire.APPLIED
    if answer is None or not after or answer[1] != step["outcome"] or answer[2] != step["stopped"]:
        return {**out, "wanted": step["outcome"], "worlds": len(after), "ok": False}
    moved = {i for c, i, _ in step["entries"]} if applied else set()
    stay = [i for i in names if i not in moved and i not in step["free"] and not before["flags"][i] & wire.FLAG_PARKED]
    far = {i: max(1000 * math.dist(w["poses"][i][:3], before["poses"][i][:3]) for w in after) for i in stay}
    others = {i: mm for i, mm in far.items() if i not in step["gives_way"]}
    out["others_moved_mm"] = round(max(others.values(), default=0.0), 4)
    if out["others_moved_mm"] > OTHERS_MM:
        out["who"] = names[max(others, key=others.get)]
    out["gave_way_mm"] = {names[i]: round(far[i], 3) for i in step["gives_way"] if i in far}
    ok = out["others_moved_mm"] < OTHERS_MM and all(mm < GIVES_WAY_MM for mm in out["gave_way_mm"].values())
    if applied:
        ok = ok and all(w["revision"] == answer[3] for w in after)
        stands = dict(answer[4])
        put = [i for c, i, _ in step["entries"] if c != AWAY]
        gone = [i for c, i, _ in step["entries"] if c == AWAY]
        if put:
            mm = {i: max(1000 * math.dist(w["poses"][i][:3], stands[i][:3]) for w in after) for i in put}
            deg = {i: max(turn_deg(w["poses"][i], stands[i]) for w in after) for i in put}
            out["settles_mm"], out["settles_deg"] = round(max(mm.values()), 3), round(max(deg.values()), 3)
            out["limits"] = {names[i]: "on a thing: 3 mm, 3 deg" if i in step["on_a_thing"] else "on the table: 1 mm, 1 deg" for i in put}
            ok = ok and all(mm[i] < (ON_A_THING_MM if i in step["on_a_thing"] else SETTLE_MM)
                            and deg[i] < (ON_A_THING_DEG if i in step["on_a_thing"] else SETTLE_DEG) for i in put)
            out["seated_by_mm"] = round(max(1000 * math.dist(stands[i][:3], p[:3]) for c, i, p in step["entries"] if c != AWAY), 2)
            ok = ok and out["seated_by_mm"] <= 1000 * scan_world.SEAT_M + 0.01
        ok = ok and all(bool(w["flags"][i] & wire.FLAG_PARKED) == (i in gone) for w in after for i in put + gone)
        if step["free"]:
            fell = {names[i]: round(1000 * math.dist(after[-1]["poses"][i][:3], before["poses"][i][:3]), 1) for i in step["free"]}
            out["fell_mm"] = {k: v for k, v in fell.items() if v > OTHERS_MM}
            ok = ok and bool(out["fell_mm"])
    else:
        ok = ok and all(w["revision"] == before["revision"] for w in after)
    return {**out, "ok": bool(ok)}


class Homes:
    """Where RESET must put everything: the scan's place, or the pose that the last carried out correction of a thing was answered with."""

    def __init__(self, scan):
        self.pose, self.away = {t.id: (*t.middle, 1.0, 0.0, 0.0, 0.0) for t in scan.things}, set()
        self.on_a_thing = set()  # it was put there: it may settle by ON_A_THING_MM, as after its correction

    def follow(self, step, answer):
        if answer is not None and answer[1] == wire.APPLIED:
            stands = dict(answer[4])
            for cause, i, _ in step["entries"]:
                if cause == AWAY:
                    self.away.add(i)
                else:
                    self.pose[i] = stands[i]
                    (self.on_a_thing.add if i in step["on_a_thing"] else self.on_a_thing.discard)(i)
                    self.away.discard(i)

    def check(self, before, after, names, but=()):
        """(figures, whether every thing is at its home in the first WORLD after a RESET and stays there, whether what is away is away)."""
        here = [i for i in self.pose if i not in self.away and i not in but]
        far = lambda w: {i: 1000 * math.dist(w["poses"][i][:3], self.pose[i][:3]) for i in here}
        first, later = far(after[0]), {i: max(far(w)[i] for w in after) for i in here}
        who = max(later, key=later.get)
        out = {"off_before_mm": round(max(far(before).values()), 2), "first_world_mm": {names[i]: round(mm, 3) for i, mm in first.items()},
               "worst_mm": round(max(first.values()), 3), "worst_deg": round(max(turn_deg(after[0]["poses"][i], self.pose[i]) for i in here), 3),
               "later_mm": round(later[who], 3), "later_who": names[who], "away": sorted(names[i] for i in self.away)}
        stays = all(mm <= (ON_A_THING_MM if i in self.on_a_thing else 2) for i, mm in later.items())
        there = out["worst_mm"] <= BACK_MM and stays and not any(after[0]["flags"][i] for i in here)
        return out, there, all(w["flags"][i] & wire.FLAG_PARKED for w in after for i in self.away)


class Session:
    """The real bridge with a scan, and RobotHost's end of it; ``go_on`` waits, with the arm swinging once ``swing`` was called."""

    def __init__(self, path, scan, folder, logs, tag):
        self.model, self.arm = servo.SimModel.load(), Arm()
        self.pulses0 = scan_world.start_pulses(scan, self.model, servo.home_pulses(self.model, HOME))
        self.q0 = np.array([self.model.value(m, self.pulses0[m]) for m in range(1, 6)])
        self.finger = self.model.value(10, self.pulses0[10])
        self.reach, boxes = swing(self.arm, scan, self.q0, self.finger)
        self.boxes = boxes or [p for ps in self.arm.at(self.q0, self.finger).values() for p in ps]
        self.path, self.name = path, os.path.splitext(os.path.basename(path))[0]
        self.relay = os.path.join(folder, self.name[:30] + ".sock")
        self.log_path = os.path.join(logs or folder, f"{self.name}-{tag}.log")
        self.bridge = self.c = self.started = None

    def text(self):
        return open(self.log_path, errors="replace").read()

    def start(self):
        with open(self.log_path, "w") as log:
            self.bridge = subprocess.Popen([sys.executable, "-m", "teleop_isaac.jetrover_bridge", "--scan", os.path.abspath(self.path), "--socket", self.relay, "--client-socket",
                                            self.relay + ".robothost", "--world-socket", self.relay + ".world", "--seconds", "240"], cwd=HERE, stdout=log, stderr=subprocess.STDOUT)
        for _ in range(480):
            if self.bridge.poll() is not None or "listening on" in self.text():
                break
            time.sleep(0.25)
        if self.bridge.poll() is not None or not os.path.exists(self.relay):
            return False
        self.c = Client(self.relay, servo.relay_protocol())
        self.c.say(wire.encode_hello(self.c.next(), time.monotonic_ns(), 1_000_000_000, "jetrover"))
        self.c.wait(3.0)
        self.speed, self.last = parse_args([]).speed_scale, dict(self.pulses0)
        return True

    def swing(self):
        self.started, self.fed = time.monotonic(), len(self.c.feeds)
        self.go_on(1.0)

    def go_on(self, seconds):
        """Waits; while the arm swings, with its commands at 50 Hz."""
        end = tick = time.monotonic()
        end += seconds
        while time.monotonic() < end:
            if self.started is not None:
                want = self.model.pulse(1, float(self.q0[0] + self.reach * math.sin(2 * math.pi * (time.monotonic() - self.started) / SWING_S)))
                self.c.socks[0].sendto(encode_command([(1, want, min(1000.0, max(20.0, abs(want - self.last[1]) / 0.02 / self.speed)))]), self.relay)
                self.last[1] = want
            tick += 0.02
            self.c.wait(max(0.0, min(tick, end) - time.monotonic()))

    def swung(self, out, checks):
        """How far the arm really went since ``swing``."""
        p = [f[1][1] for f in self.c.feeds[self.fed:] if 1 in f[1]]
        out["swung_rad"] = round(abs(self.model.value(1, max(p)) - self.model.value(1, min(p))), 3) if p else None
        checks["the arm was driving"] = bool(p) and out["swung_rad"] > self.reach

    def ask(self, message):
        """Sends ``message(request)``; the request's number."""
        self.c.request += 1
        self.c.say(message(self.c.request))
        return self.c.request

    def reset(self):
        """RESET's PLACED (or None) and the whole WORLDs of the second after it."""
        r = self.ask(lambda k: wire.encode_place(self.c.next(), time.monotonic_ns(), k, wire.CAUSE_RESET, 0, scan_world.NO_POSE))
        self.go_on(1.0)
        p = self.c.placed.get(r)
        return p, [w for w in self.c.worlds[:-1] if p and w["revision"] == p[3]]

    def shake(self):
        """Lifts whatever may be lifted and lets it fall, so that a RESET has something to put right; how many it lifted."""
        at, n = dict(self.c.worlds[-2]["poses"]), 0
        for i in sorted(at, key=lambda i: -at[i][2]):
            r = self.ask(lambda k: wire.encode_place(self.c.next(), time.monotonic_ns(), k, wire.CAUSE_LAYOUT, i, (at[i][0], at[i][1], at[i][2] + LIFT_M, *at[i][3:])))
            self.go_on(0.1)
            n += r in self.c.placed and self.c.placed[r][2] == wire.APPLIED
        self.go_on(1.0)
        return n

    def close(self, out, checks):
        if self.bridge is not None:
            self.bridge.terminate()
            try:
                self.bridge.wait(30)
            except subprocess.TimeoutExpired:
                self.bridge.kill()
        if self.c is not None:
            self.c.close()
            bridge_figures(self.log_path, out, checks)
            out.pop("bridge")


def run(path, args, folder, driving=False):
    scan = scan_world.load(path)
    names = {t.id: t.name for t in scan.things}
    homes = Homes(scan)
    began = time.monotonic()
    b = Session(path, scan, folder, args.logs, "correct-driving" if driving else "correct")
    name, reach = b.name, b.reach
    steps = Planner(scan, b.boxes).plan()
    out = {"scan": name, "driving": driving, "thing_count": len(homes.pose), "plan_s": round(time.monotonic() - began, 1), "swing_rad": reach, "kinds": sorted({s["kind"] for s in steps})}
    checks = {"the arm can swing": reach > 0}
    if args.plan_only:
        for s in steps:
            print("STEP " + json.dumps({"scan": name, "kind": s["kind"], "outcome": s["outcome"], "entries": [(c, names[i], [round(v, 3) for v in p[:3]]) for c, i, p in s["entries"]]}), flush=True)
        return {**out, "checks": checks}
    try:
        checks["the bridge started"] = b.start()
        if not checks["the bridge started"]:
            return {**out, "checks": checks, "log": b.text().splitlines()[-30:]}
        results = []
        if driving:
            b.swing()

        def batch(step):
            before, first = b.c.worlds[-2], len(b.c.worlds)  # whole
            r = b.ask(lambda k: wire.encode_correct(b.c.next(), time.monotonic_ns(), k, step["entries"]))
            b.go_on(1.1)
            answer = b.c.corrected.get(r)
            homes.follow(step, answer)
            after = [w for w in b.c.worlds[first:-1] if answer and w["revision"] == answer[3]]
            j = {"scan": name, "driving": driving, **judge(step, answer, before, after, names)}
            print("STEP " + json.dumps(j), flush=True)
            results.append(j)
            b.go_on(1.5 if step["free"] else 0.3)

        def reset(key, but=()):
            before = b.c.worlds[-2]
            p, after = b.reset()
            checks[key + " is applied"] = p is not None and p[2] == wire.APPLIED and bool(after)
            if checks[key + " is applied"]:
                got, there, gone = homes.check(before, after, names, but)
                print("RESET " + json.dumps({"scan": name, "driving": driving, "after": key, **got}), flush=True)
                out[key + ", mm"] = got["worst_mm"]
                checks[key + " puts every thing at its home"], checks[key + " leaves away what is away"] = there, gone

        last = [s for s in steps if s["free"]]  # what falls then has a home in the air: nothing is under it any more
        for step in steps:
            if step not in last:
                batch(step)
        out["lifted"] = b.shake()
        checks["something was lifted"] = out["lifted"] > 0
        reset("RESET after corrections")
        for step in last:
            batch(step)
            reset("RESET after a taking away", step["on_it"])
        if driving:
            b.swung(out, checks)
        done = [j for j in results if "settles_mm" in j]
        out["settles_mm"], out["settles_deg"] = (max((j[k] for j in done), default=None) for k in ("settles_mm", "settles_deg"))
        out["others_moved_mm"] = max((j["others_moved_mm"] for j in results if "others_moved_mm" in j), default=None)
        out["batches"] = f"{sum(j['ok'] for j in results)} of {len(results)}"
        checks["every batch"] = bool(results) and all(j["ok"] for j in results)
    finally:
        b.close(out, checks)
        if b.c is not None:
            took = [(int(n), float(x), float(y)) for n, x, y in re.findall(r"correction of (\d+) things: .*?worked out in ([\d.]+) ms, carried out in ([\d.]+) ms", b.text())]
            out["correction_check_ms"], out["correction_apply_ms"] = (max((t[k] for t in took), default=None) for k in (1, 2))
            out["corrections_ms"] = [[n, x, y] for n, x, y in took]
    out["checks"] = checks
    return out


def main() -> int:
    a = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    a.add_argument("scans", nargs="+")
    a.add_argument("--logs", default="", help="where each bridge's log goes (default: a temporary folder, deleted)")
    a.add_argument("--plan-only", action="store_true", help="only work out the batches, without Isaac")
    args = a.parse_args()
    results = []
    with tempfile.TemporaryDirectory(prefix="scc-") as folder:
        for path, driving in ((p, d) for p in args.scans for d in (False, True)):
            try:
                r = run(path, args, folder, driving)
            except Exception as e:  # one scan's failure is its own: the others still get their turn
                r = {"scan": path, "checks": {"the check ran through": False}, "error": f"{type(e).__name__}: {e}"}
            r["missing"] = sorted(k for k, v in r.items() if v is None)
            r["passes"] = bool(r["checks"]) and all(r["checks"].values()) and not r["missing"]
            print("SCAN " + json.dumps(r), flush=True)
            results.append(r)
    never = [k for k in KINDS if not any(k in r.get("kinds", ()) for r in results)]
    passes = all(r["passes"] for r in results) and not never and not args.plan_only
    print("RESULT " + json.dumps({"passes": passes, "possible_on_no_table": never, "failed": {r["scan"] + (" driving" if r.get("driving") else ""): [k for k, v in r["checks"].items() if not v] + r["missing"] for r in results if not r["passes"]}}), flush=True)
    return 0 if passes else 1


if __name__ == "__main__":
    sys.exit(main())
