"""What the check of the whole chain does to a scanned table (scan_chain_check.sh; docs/adr/0041): the arm's way to a thing, the push
and the way back, worked out as scan_world_check.py does, written as the joint angles that the headset would send. Run from
robot/isaac with Isaac Sim's Python: ``python scan_chain_plan.py <scan.tscan> <plan.json>``. No Isaac is started.

The plan: ``things`` (id, name, where the scan has it, how far off it may be in the first frame after a RESET), ``target`` (the id
that is pushed), ``normal`` (the table's), ``moves`` (what is moved by hand first, worked out by scan_world_check.ByHand: the ``id``, the
``free`` pose, and the ``stack`` pose on the thing ``on``, whose top is ``rise_mm`` over the table; 0 and null where no two carry each other),
``motors``, and ``way``, ``push``, ``back`` as one list of angles (rad) for each 20 ms; at ``reset_at`` of ``back`` the arm is
clear of everything and the RESET is asked for. ``others`` has more pushes with their own ``target``, ``way``, ``push``, ``back`` and
``reset_at``, best first: this plan keeps clear of the table's things only, and the probe takes the first that RobotHost's own check allows.
"""

from __future__ import annotations

import json
import signal
import sys
import time

import numpy as np

from scan_world_check import HOME, Arm, ByHand, limits_after_reset, parse_args, plan_pushes
from teleop_isaac import scan_world, servo

GRIPPER = 10
TURN = 0.5  # rad, how far the thing is turned on its free place
EACH, PLAN_S = 6, 60.0  # pushes of one thing at most (up to three ways to the same push), and the time to look for them
PULSE_RAD = 1 / 238.732407  # the wire's angle of the gripper servo: (pulse - 500) of these


def main() -> int:
    if len(sys.argv) != 3:
        print(__doc__, file=sys.stderr)
        return 64
    path, out = sys.argv[1:]
    scan = scan_world.load(path)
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

    limits = limits_after_reset(path)
    hand = ByHand(scan, [p for ps in arm.at(q0, model.value(GRIPPER, pulses[GRIPPER])).values() for p in ps])
    pair = hand.pair()
    top = [pair[0]] if pair else [k for k in range(len(scan.things)) if not hand.on[k]]
    k, free = next(((k, p) for k in top for p in [hand.free_place(k, TURN)] if p is not None), (None, None))
    if k is None:
        print("[plan] no thing on this table has a free place to be put on", file=sys.stderr)
        return 1
    moves = {"id": scan.ids[k], "free": free, "on": scan.ids[pair[1]] if pair else 0, "stack": pair[2] if pair else None,
             "rise_mm": 1000 * pair[3] if pair else 0.0}

    def pushing(i, way, push, back):
        return {"target": scan.ids[i], "way": ticks([q0] * 60 + way, pulses[GRIPPER]), "push": ticks(push), "back": ticks(back + way[::-1]),
                "reset_at": len(back) + min(15, len(way) // 2)}  # the RESET is asked for once the arm is clear of everything, on its way

    doc = {"scan": scan.name, "tick_s": 0.02, "speed_scale": defaults.speed_scale,
           "things": [{"id": t.id, "name": t.name, "middle": list(t.middle), "limit_mm": limits[t.id]} for t in scan.things],
           "normal": [float(v) for v in scan.normal], "moves": moves, "motors": [1, 2, 3, 4, 5, GRIPPER], **pushing(*plans[0]), "others": [pushing(*p) for p in plans[1:]]}
    with open(out, "w") as f:
        json.dump(doc, f)
    on = f"on '{scan.things[pair[1]].name}'" if pair else "on nothing: no two things carry each other"
    print(f"[plan] by hand: '{scan.things[k].name}' to ({free[0]:.3f}, {free[1]:.3f}), then {on}")
    names = [scan.things[p[0]].name for p in plans]
    print(f"[plan] {len(scan.things)} movable things; {len(plans)} pushes in {time.monotonic() - began:.0f} s, best first: "
          + ", ".join(f"{names.count(n)} of '{n}'" for n in dict.fromkeys(names)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
