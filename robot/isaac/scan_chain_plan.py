"""What the check of the whole chain does to a scanned table (scan_chain_check.sh; docs/adr/0041): the arm's way to a thing, the push
and the way back, worked out as scan_world_check.py does, written as the joint angles that the headset would send. Run from
robot/isaac with Isaac Sim's Python: ``python scan_chain_plan.py <scan.tscan> <plan.json>``. No Isaac is started.

The plan: ``things`` (id, name, where the scan has it, how far off it may be in the first frame after a RESET), ``target`` (the id
that is pushed), ``motors``, and ``way``, ``push``, ``back`` as one list of angles (rad) for each 20 ms; at ``reset_at`` of ``back`` the arm is
clear of everything and the RESET is asked for.
"""

from __future__ import annotations

import json
import sys

import numpy as np

from scan_world_check import HOME, Arm, parse_args, plan_push
from teleop_isaac import scan_world, servo

GRIPPER = 10
BACK_MM = 0.1
BACK_CUT_MM = 0.3  # a thing that the scan has 10 mm or more inside another is freed by physics from its first step on
CUT_MM = 10.0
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
    plan = plan_push(scan, arm, q0, model.value(GRIPPER, closed))
    if plan is None:
        print("[plan] no thing on this table can be pushed freely", file=sys.stderr)
        return 1
    i, way, push, back = plan
    g = -9.81 * scan.normal
    grip = pulses[GRIPPER]

    def ticks(points):
        nonlocal grip
        rows = []
        for q in points:
            grip += max(-10.0, min(10.0, closed - grip))
            rows.append([round(float(v), 6) for v in q + arm.sag(q, g, defaults.stiffness)] + [round((grip - 500) * PULSE_RAD, 6)])
        return rows

    def limit(t):
        cut = (meta[t.name]["physics"].get("notes") or {}).get("overlap_mm", 0.0)
        return BACK_CUT_MM if cut >= CUT_MM else BACK_MM

    doc = {"scan": scan.name, "tick_s": 0.02, "speed_scale": defaults.speed_scale, "target": scan.ids[i],
           "things": [{"id": t.id, "name": t.name, "middle": list(t.middle), "limit_mm": limit(t)} for t in scan.things],
           "motors": [1, 2, 3, 4, 5, GRIPPER], "way": ticks([q0] * 60 + way), "push": ticks(push), "back": ticks(back + way[::-1]),
           "reset_at": len(back) + min(15, len(way) // 2)}  # the RESET is asked for once the arm is clear of everything, on its way
    with open(out, "w") as f:
        json.dump(doc, f)
    print(f"[plan] {len(scan.things)} movable things; the arm pushes '{scan.things[i].name}' (id {doc['target']}): "
          f"{len(doc['way'])} + {len(push)} + {len(doc['back'])} commands")
    return 0


if __name__ == "__main__":
    sys.exit(main())
