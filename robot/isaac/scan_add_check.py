"""Things the scan never had, put into the running table of the real bridge (docs/adr/0041 section 11; ADD_THING of the arm-server wire).
Run from robot/isaac on the GPU machine: ``python scan_add_check.py <scan.tscan>...``. Prints one ``STEP {...}`` line for each step, one
``SCAN {...}`` line for each scan and one ``RESULT {...}`` line, and exits non-zero when a check fails, a number is missing, or a step was
possible on none of the tables.

The new things are made up here, each in a file of its own as RobotHost writes them: a box, a can of one hull, a ring of 32 pieces (the
most a thing may have), the same ring pressed round the can (it is as wide inside as the can: physics cannot part them, and before the
bodies' push-apart speed was limited it spun without end) and taken away again, a small box that goes onto another thing. After them:
something of the scan is set on the new box, which must carry it; the can becomes a cup of nine pieces (revision 2) and a file that is not
the announced one is refused; a new thing is moved, taken away, given its next shape while it is away, and brought back; one is added while another thing falls. Then things are
lifted and let fall, and RESET must put every thing, the new ones too, at its home (see ``scan_correct_check.py``); a new one is taken
away, stays away after another RESET, and is brought back. All of it once with the arm at rest and once while it swings, each in a bridge
of its own. For every step (docs/metrics.md section 10): what ``scan_correct_check.py`` asks of a correction, and

- the pause for an added thing (the longest turn of the loop that adding it takes) is at most 20 ms;
- a thing that falls while another is added goes on falling: its speed after is within 5 % of its speed before, gravity taken out.

A step answered BUSY where it should have been possible has failed, and is asked again a few times so that those after it have what they
need ("asked_again", "outcome_then"). A step on a thing that was never added has failed too, and says so ("not_there"); the rest go on.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import re
import sys
import tempfile
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from scan_correct_check import AWAY, BACK, FIX, Homes, Planner, Session, judge  # noqa: E402
from teleop_isaac import scan_world, wire  # noqa: E402
from teleop_isaac.jetrover_bridge import parse_args  # noqa: E402

PAUSE_MS, SPEED = 20.0, 0.05
FALL_M = 0.4
WORLD_S = 0.02
APART_M = 0.09  # between the middles of two new things that are to stand free of each other
AGAIN, AGAIN_S = 5, 0.5  # how often a step answered BUSY is asked again, and how long after
KINDS = ("a box", "a can", "a ring of 32 pieces", "a ring pressed round the can", "that ring is taken away", "onto another thing", "something on the new box", "the can becomes a cup", "not the announced file",
         "a new thing is moved", "a new thing is taken away", "the next shape of what is away", "a new thing is brought back", "while another falls", "brought back after RESET")


def box(half, at=(0, 0, 0)):
    return {"box": {"center": list(at), "axes": [[1, 0, 0], [0, 1, 0], [0, 0, 1]], "half": list(half)}}


def ring(outer, inner, half, n, bottom):
    """A hollow round thing of ``n`` wall pieces and, with ``bottom`` > 0, a floor that thick."""
    out = []
    for k in range(n):
        a, b = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        out.append({"hull": [[r * math.cos(t), r * math.sin(t), z] for t in (a, b) for r in (outer, inner) for z in (-half, half)]})
    if bottom:
        out.append({"hull": [[inner * math.cos(2 * math.pi * k / 16), inner * math.sin(2 * math.pi * k / 16), z] for k in range(16) for z in (-half, bottom - half)]})
    return out


CAN = [{"hull": [[0.03 * math.cos(2 * math.pi * k / 24), 0.03 * math.sin(2 * math.pi * k / 24), z] for k in range(24) for z in (-0.04, 0.04)]}]
SHAPES = {"box": ([box((0.03, 0.03, 0.02))], (0.03, 0.03, 0.02)), "can": (CAN, (0.03, 0.03, 0.04)), "ring": (ring(0.035, 0.03, 0.02, 32, 0), (0.035, 0.035, 0.02)),
          "collar": (ring(0.035, 0.03, 0.02, 32, 0), (0.035, 0.035, 0.02)),
          "small": ([box((0.012, 0.012, 0.01))], (0.012, 0.012, 0.01)), "late": ([box((0.02, 0.02, 0.02))], (0.02, 0.02, 0.02)), "cup": (ring(0.03, 0.026, 0.04, 8, 0.004), (0.03, 0.03, 0.04)),
          "ring16": (ring(0.035, 0.03, 0.02, 16, 0), (0.035, 0.035, 0.02))}


def write(folder, name):
    """One new thing's file: (path, sha256)."""
    sf = scan_world._scan_file()
    pieces, half = SHAPES[name]
    corners = [c for signs in ((-1, -1, -1), (1, 1, 1), (1, -1, 1)) for c in np.multiply(signs, half).tolist()]
    path = os.path.join(folder, f"new-{name}.tscan")
    sf.save(path, sf.Scan("new", 1, 1, [sf.Joint(2, "proximal", 0.0)], [sf.Part(name, name, "measured", corners, [0, 0, 1] * 3, [0, 0] * 3, [0, 1, 2])], manifest={
        "physics": {"version": 1, "friction": {"static": 0.5, "dynamic": 0.4, "restitution": 0.0}},
        "part_meta": {name: {"kind": "object", "physics": {"movable": True, "pieces": pieces, "mass_kg": 0.05, "com": [0, 0, 0]}}}}))
    return path, hashlib.sha256(open(path, "rb").read()).digest()


class AddPlanner(Planner):
    """The steps for one table, each from where the one before leaves the things; new things are ``ids[name]``."""

    def __init__(self, scan, boxes, files, first_id):
        super().__init__(scan, boxes)
        self.files, self.ids = files, {n: first_id + k for k, n in enumerate(("box", "can", "ring", "small", "late", "collar"))}

    def part(self, name, object_id):
        return scan_world.load_added(*self.files[name], object_id, self.scan)

    def new(self, kind, name, places, onto=False, falling=None):
        """Adds ``name`` at the first of ``places`` (x, y) where it may stand."""
        m, i, part = self.m, len(self.scan.things), self.part(name, self.ids[name])
        upright = scan_world.quaternion(np.column_stack([*m.across, self.scan.normal]))  # on the table, which is not level in base_link
        for x, y in places:
            self.scan.things.append(part)  # only to be set down
            m.home.append(scan_world.NO_POSE)
            m.poses.append(scan_world.NO_POSE)
            pose = m.set_down(i, (x, y, 0.0, *upright))
            m._shapes.pop(i, None)
            del self.scan.things[i], m.home[i], m.poses[i]
            if onto != (float(np.dot(self.scan.normal, pose[:3])) + self.scan.d > SHAPES[name][1][2] + 0.01):
                continue
            if self.build(kind, name, 1, pose, falling):
                return True
        return False

    def build(self, kind, name, revision, pose, falling=None, file=None):
        """Adds ``name``, or gives it the shape ``file`` as its next; one that is away must stay away."""
        file = file or name
        i = self.scan.ids.index(self.ids[name]) if self.ids[name] in self.scan.ids else len(self.scan.things)
        got, _, at = self.m.check_added(self.part(file, self.ids[name]), revision, pose, lambda: self.boxes, set(), set())
        if got != wire.APPLIED:
            return False
        self.m.poses[i] = at
        cause = AWAY if revision > 1 and i in self.m.away else FIX
        if cause == FIX:
            self.m.away.discard(i)
        step = {"kind": kind, "entries": [(cause, self.ids[name], pose)], "outcome": got, "stopped": 0, "free": [], "file": file, "revision": revision,
                "falling": falling}
        self.steps.append({**step, **self.contacts([(cause, i, at)])})
        return True

    def plan(self):
        m, scanned = self.m, len(self.scan.things)
        loads = {i: self.carried(i) for i in range(scanned)}
        free = sorted((i for i in loads if not loads[i]), key=lambda i: self.scan.things[i].mass)
        spots = self.spots()
        self.new("a box", "box", spots)
        self.new("a can", "can", spots)
        taken = [m.poses[self.scan.ids.index(self.ids[n])][:2] for n in ("box", "can") if self.ids[n] in self.scan.ids]
        self.new("a ring of 32 pieces", "ring", [p for p in spots if all(math.dist(p, q) > APART_M for q in taken)])
        if self.ids["can"] in self.scan.ids and self.new("a ring pressed round the can", "collar", [m.poses[self.scan.ids.index(self.ids["can"])][:2]]):
            self.add("that ring is taken away", [(AWAY, self.ids["collar"], scan_world.NO_POSE)])
        self.new("onto another thing", "small", [m.poses[i][:2] for i in reversed(free)], onto=True)
        at = {n: self.scan.ids.index(i) for n, i in self.ids.items() if i in self.scan.ids}
        ids = self.scan.ids
        if "box" in at:
            on = m.poses[at["box"]]
            self.find("something on the new box", ([(FIX, ids[i], self.standing(i, on[0], on[1]))] for i in free if self.standing(i, on[0], on[1])[2] > on[2]))
        if "can" in at:
            self.build("the can becomes a cup", "can", 2, m.poses[at["can"]], file="cup")
            pose = m.poses[at["can"]]
            self.steps.append({"kind": "not the announced file", "entries": [(FIX, self.ids["can"], pose)], "outcome": wire.BAD_PART, "stopped": self.ids["can"], "free": [],
                               "file": "cup", "revision": 3, "falling": None, "wrong": True, "in_others_mm": 0.0, "gives_way": [], "on_a_thing": []})
        if "ring" in at:
            i = at["ring"]
            self.find("a new thing is moved", ([(FIX, ids[i], self.standing(i, x, y))] for x, y in spots[::-1]))
            self.add("a new thing is taken away", [(AWAY, ids[i], scan_world.NO_POSE)])
            self.build("the next shape of what is away", "ring", 2, m.poses[i], file="ring16")
            self.find("a new thing is brought back", ([(BACK, ids[i], self.standing(i, x, y))] for x, y in spots))
        for i in reversed(free):  # one of the scan's things falls back to where it stands
            if self.carried(i):
                continue
            up = (*(float(v) for v in np.asarray(m.poses[i][:3]) + FALL_M * self.scan.normal), *m.poses[i][3:])
            if m.check(wire.CAUSE_LAYOUT, ids[i], up, lambda: self.boxes, set())[0] == wire.APPLIED:
                # Beside the other new things: the cup is just wide enough for it, so in there a hair decides whether it is refused.
                new = [m.poses[ids.index(k)][:2] for k in self.ids.values() if k in ids and ids.index(k) not in m.away]
                away = [p for p in spots if math.dist(p, m.poses[i][:2]) > 0.12 and all(math.dist(p, q) > APART_M for q in new)]
                if self.new("while another falls", "late", away, falling=(ids[i], up)):
                    break
        return self.steps


def not_there(step, before):
    """The things a step needs that the simulation does not have: those it does not itself add."""
    return [] if step.get("revision") == 1 else [i for _, i, _ in step["entries"] if i not in before["poses"]]


def present(names, before, step):
    """The names of the things that a step can be judged by: what the simulation had before it, and what it adds. The plan's other new
    things are not there yet, or were refused."""
    return {i: n for i, n in names.items() if i in before["poses"] or i == step["entries"][0][1]}


def fell(worlds, first, thing, normal):
    """(speed before, speed after) of a thing that falls, m/s, from the two WORLDs before index ``first`` and the two from there on, gravity
    taken out of the second so that they would be equal. By the count of WORLDs: they are a fixed number of physics steps apart."""
    h = [float(np.dot(worlds[k]["poses"][thing][:3], normal)) for k in (first - 2, first - 1, first, first + 1)]
    return (h[0] - h[1]) / WORLD_S, (h[2] - h[3]) / WORLD_S - scan_world.GRAVITY * 2 * WORLD_S


def run(path, args, folder, driving=False):
    out, checks = {}, {}
    files = {n: write(folder, n) for n in SHAPES}
    scan = scan_world.load(path)
    session = Session(path, scan, folder, args.logs, "add-driving" if driving else "add")
    homes = Homes(scan)
    planner = AddPlanner(scan, session.boxes, files, 200)  # adds the new ones to ``scan``
    steps = planner.plan()
    names = {t.id: t.name for t in scan.things}
    out.update({"scan": session.name, "driving": driving, "thing_count": len(homes.pose), "swing_rad": session.reach, "kinds": sorted({s["kind"] for s in steps})})
    checks["the arm can swing"] = session.reach > 0
    if args.plan_only:
        for s in steps:
            print("STEP " + json.dumps({"scan": session.name, "kind": s["kind"], "outcome": s["outcome"], "entries": [(c, names[i], [round(v, 3) for v in p[:3]]) for c, i, p in s["entries"]]}), flush=True)
        return {**out, "checks": checks}
    try:
        checks["the bridge started"] = session.start()
        if not checks["the bridge started"]:
            return {**out, "checks": checks, "log": session.text().splitlines()[-30:]}
        c, results = session.c, []

        def send(step):
            if "file" not in step:
                return session.ask(lambda k: wire.encode_correct(c.next(), time.monotonic_ns(), k, step["entries"]))
            file, sha = files[step["file"]]
            _, object_id, pose = step["entries"][0]
            sha = bytes(32) if step.get("wrong") else sha
            return session.ask(lambda k: wire.encode_add_thing(c.next(), time.monotonic_ns(), k, object_id, step["revision"], pose, sha, file))

        def one(step):
            falling = step.get("falling")
            lacks = not_there(step, c.worlds[-2])
            if lacks:
                j = {"scan": session.name, "driving": driving, "kind": step["kind"], "not_there": [names[i] for i in lacks],
                     "why": "it was never added, so this step was not tried", "ok": False}
                print("STEP " + json.dumps(j), flush=True)
                results.append(j)
                return
            if falling:
                r = session.ask(lambda k: wire.encode_place(c.next(), time.monotonic_ns(), k, wire.CAUSE_LAYOUT, falling[0], falling[1]))
                while r not in c.placed or sum(w["revision"] == c.placed[r][3] for w in c.worlds) < 5:
                    session.go_on(0.002)
                    if time.monotonic_ns() - c.worlds[-1]["sensed"] > 2e9:
                        break
            before, first = c.worlds[-2], len(c.worlds)
            r = send(step)
            session.go_on(1.1)
            answer = c.corrected.get(r)
            homes.follow(step, answer)
            after = [w for w in c.worlds[first:-1] if answer and w["revision"] == answer[3]]
            extra, ok = {}, True
            if falling:
                # Until it lands: then it may push others. It is no "other" itself.
                step = {**step, "free": []}
                held = {k: v for k, v in present(names, before, step).items() if k != falling[0]}
                j = judge(step, answer, before, after[:5], held)
                k = next((k for k in range(first, len(c.worlds)) if answer and c.worlds[k]["revision"] == answer[3]), None)
                if k is None or k + 1 >= len(c.worlds):
                    ok = False
                else:
                    a, b = fell(c.worlds, k, falling[0], scan.normal)
                    extra = {"falls": names[falling[0]], "speed_before": round(a, 3), "speed_after": round(b, 3)}
                    ok = a > 0.3 and abs(b - a) <= SPEED * a
            else:
                j = judge(step, answer, before, after, present(names, before, step))
            gap = max((1000 * (b["at"] - a["at"]) for a, b in zip(c.worlds[first - 1:first + 12], c.worlds[first:first + 13])), default=None)
            j = {"scan": session.name, "driving": driving, **j, **extra, "longest_world_gap_ms": gap and round(gap, 1)}
            j["ok"] = j["ok"] and ok
            if answer and answer[1] == wire.BUSY != step["outcome"]:
                j["why"] = f"BUSY: {names.get(answer[2], answer[2])} did not stand still"
                for k in range(AGAIN):
                    session.go_on(AGAIN_S)
                    r = send(step)
                    session.go_on(0.3)
                    answer = c.corrected.get(r)
                    homes.follow(step, answer)
                    j["asked_again"], j["outcome_then"] = k + 1, answer and answer[1]
                    if answer and answer[1] != wire.BUSY:
                        break
            print("STEP " + json.dumps(j), flush=True)
            results.append(j)
            session.go_on(1.5 if falling else 0.3)

        def reset(key):
            before = c.worlds[-2]
            p, after = session.reset()
            checks[key + " is applied"] = p is not None and p[2] == wire.APPLIED and bool(after)
            if checks[key + " is applied"]:
                got, there, gone = homes.check(before, after, names)
                print("RESET " + json.dumps({"scan": session.name, "driving": driving, "after": key, **got}), flush=True)
                out[key + ", mm"] = got["worst_mm"]
                checks[key + " puts every thing at its home"], checks[key + " leaves away what is away"] = there, gone

        if driving:
            session.swing()
        for step in steps:
            one(step)
        out["lifted"] = session.shake()
        checks["something was lifted"] = out["lifted"] > 0
        reset("RESET after new things")
        # One of the new ones that nothing stands on.
        there = [i for i in planner.ids.values() if i in homes.pose and i not in homes.away and not planner.carried(scan.ids.index(i))]
        if there:
            of = {"outcome": wire.APPLIED, "stopped": 0, "free": [], "in_others_mm": 0.0, "gives_way": [], "on_a_thing": there[:1]}
            home = homes.pose[there[0]]
            one({**of, "kind": "a new thing is taken away", "entries": [(AWAY, there[0], scan_world.NO_POSE)]})
            reset("RESET after a new thing was taken away")
            one({**of, "kind": "brought back after RESET", "entries": [(BACK, there[0], home)]})
            out["kinds"] = sorted({*out["kinds"], "brought back after RESET"})
        if driving:
            session.swung(out, checks)
        out["others_moved_mm"] = max((j["others_moved_mm"] for j in results if "others_moved_mm" in j), default=None)
        out["steps_ok"] = f"{sum(j['ok'] for j in results)} of {len(results)}"
        checks["every step"] = bool(results) and all(j["ok"] for j in results)
    finally:
        session.close(out, checks)
        if session.c is not None:
            took = [(int(n), *map(float, ms)) for n, *ms in re.findall(r"\((\d+) pieces\): outcome 0, checked in ([\d.]+) ms, carried out in ([\d.]+) ms; made ready before in ([\d.]+) ms, at most ([\d.]+) ms", session.text())]
            out["added_ms"] = took  # pieces, checked, carried out, made ready before, the most of that in one turn
            out["pause_ms"] = round(max((max(a + b, d) for _, a, b, _, d in took), default=math.nan), 1) if took else None
            checks["a pause of at most 20 ms"] = bool(took) and out["pause_ms"] <= PAUSE_MS
    out["checks"] = checks
    return out


def main() -> int:
    a = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    a.add_argument("scans", nargs="+")
    a.add_argument("--logs", default="", help="where each bridge's log goes (default: a temporary folder, deleted)")
    a.add_argument("--plan-only", action="store_true", help="only work out the steps, without Isaac")
    args = a.parse_args()
    if abs(parse_args([]).dt * 20 - WORLD_S) > 1e-9:
        raise SystemExit("the bridge's step is not 1 ms: WORLD_S is wrong")
    results = []
    with tempfile.TemporaryDirectory(prefix="sca-") as folder:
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
