"""What the check of the whole chain does to a scanned table (scan_chain_check.sh; docs/adr/0041): the arm's way to a thing, the push
and the way back, worked out as scan_world_check.py does, written as the joint angles that the headset would send. Run from
robot/isaac with Isaac Sim's Python: ``python scan_chain_plan.py <scan.tscan> <plan.json>``. No Isaac is started.

The plan: ``things`` (id, name, where the scan has it, how far off it may be in the first frame after a RESET), ``target`` (the id
that is pushed), ``motors``, and ``way``, ``push``, ``back`` as one list of angles (rad) for each 20 ms; at ``reset_at`` of ``back`` the arm is
clear of everything and the RESET is asked for. ``others`` has more pushes with their own ``target``, ``way``, ``push``, ``back`` and
``reset_at``, best first: this plan keeps clear of the table's things only, and the probe takes the first that RobotHost's own check allows.
"""

from __future__ import annotations

import json
import signal
import sys
import time

import numpy as np

from scan_world_check import HOME, Arm, parse_args, plan_pushes
from teleop_isaac import scan_world, servo

GRIPPER = 10
BACK_MM = 0.1
BACK_CUT_MM = 0.3  # a thing that the scan has 10 mm or more inside another is freed by physics from its first step on
CUT_MM = 10.0
EACH, PLAN_S = 6, 60.0  # pushes of one thing at most (up to three ways to the same push), and the time to look for them
PULSE_RAD = 1 / 238.732407  # the wire's angle of the gripper servo: (pulse - 500) of these


def main() -> int:
    if len(sys.argv) != 3:
        print(__doc__, file=sys.stderr)
        return 64
    path, out = sys.argv[1:]
    scan = scan_world.load(path)
    meta = scan_world._scan_file().read_scan(open(path, "rb").read()).manifest["part_meta"]
    model, arm, defaults = servo.SimModel.load(), Arm(), parse_args([])
    pulses = scan_world.start_pulses(scan, model, servo.home_pulses(model, HOME))
    q0 = np.array([model.value(m, pulses[m]) for m in range(1, 6)])
    closed = model.motors[GRIPPER].closed_pulse
    plans, enough, began = [], set(), time.monotonic()

    def late(*_):
        if plans:  # without a first one the search goes on to its end
            raise TimeoutError

    signal.signal(signal.SIGALRM, late)
    signal.setitimer(signal.ITIMER_REAL, PLAN_S, 1.0)
    try:
        for plan in plan_pushes(scan, arm, q0, model.value(GRIPPER, closed), enough):
            if plan[0] not in enough:
                plans.append(plan)
            if sum(p[0] == plan[0] for p in plans) >= EACH:
                enough.add(plan[0])
    except TimeoutError:
        pass
    signal.setitimer(signal.ITIMER_REAL, 0)
    if not plans:
        print("[plan] no thing on this table can be pushed freely", file=sys.stderr)
        return 1
    g = -9.81 * scan.normal

    held = {}  # the pushes share most of their poses, and each takes milliseconds

    def ticks(points, grip=closed):
        rows = []
        for q in points:
            grip += max(-10.0, min(10.0, closed - grip))
            if q.tobytes() not in held:
                held[q.tobytes()] = [round(float(v), 6) for v in q + arm.sag(q, g, defaults.stiffness)]
            rows.append(held[q.tobytes()] + [round((grip - 500) * PULSE_RAD, 6)])
        return rows

    def limit(t):
        cut = (meta[t.name]["physics"].get("notes") or {}).get("overlap_mm", 0.0)
        return BACK_CUT_MM if cut >= CUT_MM else BACK_MM

    def pushing(i, way, push, back):
        return {"target": scan.ids[i], "way": ticks([q0] * 60 + way, pulses[GRIPPER]), "push": ticks(push), "back": ticks(back + way[::-1]),
                "reset_at": len(back) + min(15, len(way) // 2)}  # the RESET is asked for once the arm is clear of everything, on its way

    doc = {"scan": scan.name, "tick_s": 0.02, "speed_scale": defaults.speed_scale,
           "things": [{"id": t.id, "name": t.name, "middle": list(t.middle), "limit_mm": limit(t)} for t in scan.things],
           "motors": [1, 2, 3, 4, 5, GRIPPER], **pushing(*plans[0]), "others": [pushing(*p) for p in plans[1:]]}
    with open(out, "w") as f:
        json.dump(doc, f)
    names = [scan.things[p[0]].name for p in plans]
    print(f"[plan] {len(scan.things)} movable things; {len(plans)} pushes in {time.monotonic() - began:.0f} s, best first: "
          + ", ".join(f"{names.count(n)} of '{n}'" for n in dict.fromkeys(names)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
