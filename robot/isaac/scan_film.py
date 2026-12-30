#!/usr/bin/env python3
"""One session to look at: the live scan beside the simulated table, a thing moved on the real one, a push by the arm, a move by hand, RESET.

    scan_film.py <folder of tables> <inputs.json> <empty folder> --live "<command>" --tables table-66b[,table-80a] [--check]

As scan_beside_check.py, with Isaac Sim's Python; the things are done by `Teleop.Eval scan-film`. Left per table, in <empty folder>/<table>/: the
whole session, the live scan's file, the left camera's colour twice a second (pictures/<seconds of the film>.jpg) and film.json: the second
of each event, counted from when the recording began. table.txt has a row for each rule of a person at this table (docs/adr/0041), PASS or
FAIL: the push moves its thing, the hand's move is placed, both stay, RESET goes to the table as best known, nothing is set again after it.
--check leaves the pictures out: scan_chain_check.sh --beside. Exit 1 when anything did not happen, 3 when all that is wrong is a table
where nothing that stays can be pushed.
"""
import json, os, shutil, subprocess, sys, time

import numpy as np

import scan_beside_check as beside
from scan_live_check import HERE, REPO, lines
from scan_world_check import HOME, Arm, ByHand
from teleop_isaac import scan_world, servo


class NothingToPush(Exception):
    pass


def ended(wrongs):
    """The exit and the last line for what went wrong per table (None: nothing)."""
    real = [w for w in wrongs if w]
    if not real:
        return (0, "PASS") if wrongs else (1, "FAIL: no table")
    return (3, "NOTHING TO PUSH") if all(isinstance(w, NothingToPush) for w in real) else (1, "FAIL")


def plan_for(table, path, tool):
    """scan_chain_plan's plan without the things that change on the real table: (their ids, those of them that only move)."""
    subprocess.run([sys.executable, os.path.join(HERE, "scan_chain_plan.py"), os.path.join(table, "scan.tscan"), path, tool], cwd=HERE, check=True)
    with open(path, encoding="utf-8") as f:
        plan = json.load(f)
    scan, truth = scan_world.load(os.path.join(table, "scan.tscan")), lines(os.path.join(table, "live-truth.jsonl"))[-1]["things"]
    state = {t["part"]: t for t in truth}
    changed = [i for i, t in enumerate(scan.things) if state[t.name]["state"] != "there"]
    middles = [np.asarray(scan.things[i].middle) for i in changed]
    ids = {scan.ids[i] for i in changed}
    middle = {t.id: np.asarray(t.middle) for t in scan.things}
    for i in changed:                           # nor near where it stands now
        if state[scan.things[i].name]["state"] == "moved":
            T = np.asarray(state[scan.things[i].name]["pose"], float)
            middles.append(T[:3, :3] @ middle[scan.ids[i]] + T[:3, 3])
    pushes = [p for p in plan["pushes"] if p["target"] not in ids]
    if not pushes:
        raise NothingToPush("NOTHING TO PUSH: no thing that stays where it is on the real table")
    pushes.sort(key=lambda p: -min(np.linalg.norm(middle[p["target"]] - m) for m in middles))       # far from what has changed
    plan["pushes"] = pushes
    model = servo.SimModel.load()
    pulses = scan_world.start_pulses(scan, model, servo.home_pulses(model, HOME))
    q0 = np.array([model.value(m, pulses[m]) for m in range(1, 6)])
    hand = ByHand(scan, [p for ps in Arm().at(q0, model.value(10, pulses[10])).values() for p in ps])
    for i in changed:                           # where it stands now, not where it was
        if state[scan.things[i].name]["state"] == "moved":
            T = np.asarray(state[scan.things[i].name]["pose"], float)
            hand.shapes[i] = hand.shapes[i] + [p.moved(T[:3, :3], T[:3, 3]) for p in hand.shapes[i]]
    for i in sorted(range(len(scan.things)), key=lambda i: scan.ids[i] == pushes[0]["target"]):       # another one than the arm's, if there is one
        free = None if i in changed or hand.on[i] or any(i in up for up in hand.on.values()) else hand.free_place(i, 0.5)
        if free is not None:
            plan["moves"] = {"id": scan.ids[i], "free": free, "on": 0, "stack": None, "rise_mm": 0.0}
            break
    else:
        sys.exit("no unchanged thing has a free place to be put on")
    with open(path, "w", encoding="utf-8") as f:
        json.dump(plan, f)
    return [scan.ids[i] for i in changed if state[scan.things[i].name]["state"] == "moved"]


def told(out, n, film, pictures, zero, wrong):
    """film.json, the pictures named by the second of the film, the session and the live scan's file in the film's folder; returns the events."""
    # The seconds count from the first line that says where the things stand: what a player of the session begins with.
    first = min((int(x.split("|")[2]) for x in open(os.path.join(out, "sessions", n, "robothost.jlog"), encoding="utf-8") if x.startswith("WO|")), default=zero)
    facts = lines(os.path.join(out, "facts", n + ".json"))[0]
    at = lambda ns: round((ns - first) / 1e9, 2)
    events = [dict(second=at(facts["change_local_ns"]), event="changed on the real table")] if facts["change_local_ns"] else []
    events += [dict(second=at(e.pop("monotonic_ns")), **e) for e in lines(os.path.join(film, "events.jsonl"))]
    done = lines(os.path.join(out, "sessions", n, "corrections.jsonl"))
    events += [dict(second=at(c["answered_ticks"]), event=f"correction: {c['kind']} {c['outcome']}", id=c["id"], thing=c["part"]) for c in done]
    events.sort(key=lambda e: e["second"])
    with open(os.path.join(film, "film.json"), "w", encoding="utf-8") as f:
        json.dump(dict(table=n, zero_monotonic_ns=first, wrong=wrong, events=events), f, indent=1)
    for p in os.listdir(pictures) if pictures else ():
        os.rename(os.path.join(pictures, p), os.path.join(pictures, f"{at(int(p[:-4])):07.2f}.jpg"))
    shutil.move(os.path.join(out, "sessions", n), os.path.join(film, "session"))
    shutil.move(os.path.join(out, "tables", n, "live.jsonl"), film)
    return events


def main():
    ap = beside.arguments()
    ap.add_argument("--check", action="store_true")
    a = ap.parse_args()
    out, inputs = beside.prepared(a)
    tool, bad = os.path.join(out, "work", "eval"), []
    subprocess.run(["dotnet", "build", "-c", "Release", "-v", "q", "-nologo", os.path.join(REPO, "core/Teleop.Eval/Teleop.Eval.csproj"), "-o", tool], check=True, stdout=subprocess.DEVNULL)
    for n in a.tables.split(","):
        table, film = os.path.abspath(os.path.join(a.folder, n)), os.path.join(out, n)
        plan, pictures, zero = os.path.join(out, "work", n + "-plan.json"), None if a.check else os.path.join(film, "pictures"), []
        try:
            moved = plan_for(table, plan, os.path.join(tool, "Teleop.Eval.dll"))

            def acted(session):
                zero.append(os.stat(session).st_ctime_ns - time.time_ns() + time.monotonic_ns())
                with open(os.path.join(film, "events.jsonl"), "w") as f, open(os.path.join(out, "logs", n + "-film.txt"), "w") as g:
                    rc = subprocess.run(["dotnet", os.path.join(tool, "Teleop.Eval.dll"), "scan-film", "--remote-host", "127.0.0.1", "--joint-port", str(a.port_base + 2), "--scan",
                                         os.path.join(table, "scan.tscan"), "--plan", plan, "--profile", os.path.join(REPO, "core/RobotProfiles/jetrover.json"),
                                         "--moved", ",".join(map(str, moved)), "--corrections", os.path.join(session, "corrections.jsonl"), "--received", os.path.join(session, "received.txt")], stdout=f, stderr=g).returncode
                return "not everything of the film happened" if rc else None

            os.makedirs(film)
            wrong = beside.play(table, n, inputs[n], a, out, True, acted, pictures)
        except NothingToPush as e:
            wrong = e
        except (Exception, SystemExit) as e:
            wrong = f"{type(e).__name__}: {e}"
        bad.append(wrong)
        print(f"{n}: {wrong or 'filmed'}", flush=True)
        said = os.path.join(out, "logs", n + "-film.txt")
        with open(os.path.join(out, "table.txt"), "a", encoding="utf-8") as f:
            f.write(f"{n}: {wrong or 'all as it should be'}\n" + (open(said, encoding="utf-8").read() if os.path.exists(said) else ""))
        if not zero:
            continue
        try:
            events = told(out, n, film, pictures, zero[0], wrong and str(wrong))
        except Exception as e:                  # the next table is filmed all the same
            bad.append("no film.json")
            print(f"{n}: no film.json: {type(e).__name__}: {e}", flush=True)
            continue
        for e in events:
            print("  ", e, flush=True)
    shutil.rmtree(os.path.join(out, "work"))
    code, last = ended(bad)
    with open(os.path.join(out, "table.txt"), "a+", encoding="utf-8") as f:
        f.write(last + "\n")
        f.seek(0)
        print(f.read(), end="", flush=True)
    return code


if __name__ == "__main__":
    sys.exit(main())
