#!/usr/bin/env python3
"""A recorded session as the editor's film player reads it (just unity-film-recon-xr): what was recorded, nothing made up.

    scan_film_input.py <session folder> <output.json> [from second] [to second] [the robot's session folder]

A session with received.txt (`Teleop.Eval scan-film --received`) also gives every datagram RobotHost sent the headset, byte for byte with
the second it came, and when the arm's motion was switched: the player then decodes those as the app does and needs none of the rest but the arm
and the added things' files. A film of it begins once the world and the last look at the real table (0x98) have both been told.

With the robot's session (docs/adr/0041 section 8) the first one is that of the simulated copy beside it, and the output's "robot" has the robot's
arm, things and datagrams, on the copy's seconds: both hosts ran on one machine, so on one clock.

From robothost.jlog the arm (RI, pulses as joint values) and the things (WO, whose first line is second 0), from corrections.jsonl
what was applied, and the files of the added things (new-<id>...tscan). Seconds are those of the things' own clock.
"""
import base64, glob, json, os, re, sys

from teleop_isaac import servo

KINDS = {"Place": 0, "TakeAway": 1, "BringBack": 2, "Add": 3, "LetGo": 4, "Mark": 5}  # the message 0x94's


STATUS, FRAME, LAST_LOOK = 0x87, 0x86, 0x98


def received(path, second, needed=(STATUS, FRAME, LAST_LOOK)):
    """(every datagram as it came, the switches of the arm's motion, the second from which there is all to draw); a file without a last look is refused."""
    came, motion, first = [], [], {}
    with open(path, encoding="utf-8") as f:
        for line in f:
            at, what, value = line.rstrip("\n").split("|")
            if what == "motion":
                motion.append({"t": second(int(at)), "on": value == "1"})
                continue
            came.append({"t": second(int(at)), "data": value})
            first.setdefault(base64.b64decode(value)[0], came[-1]["t"])
    missing = [f"0x{tag:02X}" for tag in needed if tag not in first]
    if missing:
        sys.exit(f"{path}: RobotHost never sent {', '.join(missing)}")
    return came, motion, max((first[tag] for tag in needed), default=0.0)


def read(folder, zero=None):
    """(the arm, the things, the first second's ticks) of a session; without a zero it is the first line about the things."""
    model, arm, frames, readings = servo.SimModel.load(), [], [], []
    with open(os.path.join(folder, "robothost.jlog"), encoding="utf-8") as f:
        for line in f:
            p = line.rstrip("\n").split("|")
            if p[0] == "WO":
                frames.append((int(p[2]), [float(v) for thing in p[4].split(";") if thing for v in thing.split(":")]))
            elif p[0] == "RI":
                readings.append((int(p[1]), {int(m): float(v) for m, ok, v in (e.split(":") for e in p[2].split(";") if e) if ok == "1"}))
    if not frames or not readings:
        sys.exit(f"{folder}: {len(frames)} lines say where the things stand and {len(readings)} where the arm is; both are needed")
    zero = frames[0][0] if zero is None else zero
    second = lambda ticks: (ticks - zero) / 1e9
    last = {}
    for ticks, pulses in readings:
        last.update(pulses)
        if len(last) == 6:
            arm.append({"t": second(ticks), "q": [model.value(m, last[m]) for m in range(1, 6)] + [model.gripper_fraction(10, last[10])]})
    return arm, [{"t": second(t), "things": v} for t, v in frames], zero


def robot(folder, zero):
    arm, frames, _ = read(folder, zero)
    path = os.path.join(folder, "received.txt")
    came = received(path, lambda ticks: (ticks - zero) / 1e9, ())[0] if os.path.exists(path) else []
    if arm[-1]["t"] < 0 or arm[0]["t"] > 60:
        sys.exit(f"{folder}: its arm is told from {arm[0]['t']:.0f} to {arm[-1]['t']:.0f} s of the copy's session; the two are not of one run")
    return {"arm": arm, "frames": frames, "received": came}


def session(folder, start=0.0, end=float("inf"), beside=None):
    arm, frames, zero = read(folder)
    second = lambda ticks: (ticks - zero) / 1e9
    corrections = []
    path = os.path.join(folder, "corrections.jsonl")
    for c in map(json.loads, open(path, encoding="utf-8")) if os.path.exists(path) else []:
        if c["outcome"] == "Applied":
            corrections.append({"t": second(c["answered_ticks"]), "id": c["id"], "kind": KINDS[c["kind"]]})
    added = []
    for name in sorted(glob.glob(os.path.join(folder, "new-*.tscan"))):
        with open(name, "rb") as f:
            added.append({"id": int(re.search(r"new-(\d+)", os.path.basename(name)).group(1)), "file": base64.b64encode(f.read()).decode()})
    came, motion, path = [], [], os.path.join(folder, "received.txt")
    if os.path.exists(path):
        came, motion, first = received(path, second)
        start = max(start, first)
        # The headset no longer hears anything after the last datagram.
        end = min(end, came[-1]["t"])
    doc = {"zero": zero, "received": came, "motion": motion, "from": start, "to": min(end, frames[-1]["t"]), "arm": arm, "frames": frames, "corrections": corrections, "added": added}
    if beside:
        doc["robot"] = robot(beside, zero)
        # The things stand still and no line says so; the arms are told all the time.
        doc["to"] = min(end, arm[-1]["t"], doc["robot"]["arm"][-1]["t"])
    return doc


if __name__ == "__main__":
    if len(sys.argv) not in (3, 4, 5, 6):
        sys.exit(__doc__)
    doc = session(sys.argv[1], *map(float, sys.argv[3:5]), *sys.argv[5:])
    with open(sys.argv[2], "w", encoding="utf-8") as f:
        json.dump(doc, f)
    print(f"{doc['from']:.1f} to {doc['to']:.1f} s: {len(doc['frames'])} frames, {len(doc['corrections'])} corrections applied, {len(doc['added'])} files of added things, "
          f"{len(doc['received'])} datagrams as RobotHost sent them"
          + (f"; the robot's: {len(doc['robot']['arm'])} readings of its arm, {len(doc['robot']['frames'])} frames" if "robot" in doc else ""))
