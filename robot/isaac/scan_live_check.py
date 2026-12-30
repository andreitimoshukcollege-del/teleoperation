#!/usr/bin/env python3
"""Plays recorded reports of the live scan to the simulated tables and scores what the simulation did (docs/adr/0041, phase 3).

    scan_live_check.py <folder of tables> <empty folder> [--corrector at-rest] [--tables table-65a,table-66b,...] [--port-base 6300]
                       [--still 600 | --push] [--own-changes keep-until-real-moves]

Run it on the machine that has Isaac Sim. A table is a folder table-*/ with scan.tscan (with physics blocks: python -m teleop_recon physics),
live.jsonl, live-truth.jsonl and story.json. Per table: scan_host.sh start with the reports, wait until they have been played and 6 s more, stop.
A table named twice is played twice, the second time as <table>~2, and must be corrected alike. The recorded sessions are left in
<empty folder>/sessions/<table>/; `Teleop.Eval scene-correct --sessions` scores them into <empty folder>/score (docs/metrics.md section 13).
--still <seconds> plays only the reports from before anybody came, over and over for so long: nothing may be corrected or move.
--push does the same for 90 s while the arm pushes a thing (scan_chain_plan.py, scan-probe --watched): in the simulation it is moved, in the
reports it is not. A person's own change stands: no correction may touch a thing that has moved, and RESET must put everything back for good.
With --own-changes set-back-to-real (beside the robot) it must be set back instead, but only after the arm has left it.
Exit 1 when a table does not start, stop or play to its end, when something untouched moved, when something touched was set, or when two runs of a table differ.
"""
import argparse, glob, json, os, shutil, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
KEEP = ("robothost.jlog", "live.jsonl", "corrections.jsonl", "manifest.json")
START_AFTER_S, AFTER_S = 4.0, 6.0
KEEP_OWN, SET_BACK = "keep-until-real-moves", "set-back-to-real"  # RobotHost's --own-changes


def lines(path):
    with open(path, encoding="utf-8") as f:
        return [json.loads(x) for x in f if x.strip()]


def repeated(table, to, seconds):
    """The table again, with only its reports from before anything changed, over and over."""
    reports, truth = lines(os.path.join(table, "live.jsonl")), lines(os.path.join(table, "live-truth.jsonl"))
    calm = 0
    while calm < len(reports) and not reports[calm]["person"] and not truth[calm]["new"] and all(t["state"] == "there" for t in truth[calm]["things"]):
        calm += 1
    if calm < 5:
        sys.exit(f"{table}: only {calm} reports from before anybody came")
    period = (reports[calm - 1]["picture_time"] - reports[0]["picture_time"]) * calm // (calm - 1)
    rounds = int(seconds * 1e9 / period) + 1
    os.makedirs(to)
    shutil.copy(os.path.join(table, "scan.tscan"), to)
    shutil.copy(os.path.join(table, "story.json"), to)
    for name, rows in (("live.jsonl", reports), ("live-truth.jsonl", truth)):
        with open(os.path.join(to, name), "w", encoding="utf-8") as f:
            for k in range(rounds):
                for row in rows[:calm]:
                    row = {**row, "n": row["n"] - rows[0]["n"] + k * calm}
                    for key in ("picture_time", "picture_time_local", "report_time"):
                        if key in row:
                            row[key] += k * period
                    f.write(json.dumps(row, separators=(",", ":")) + "\n")
    print(f"{os.path.basename(table)}: {calm} reports, {rounds} times", flush=True)


def push(table, name, a, work, sessions):
    """The arm pushes a thing while the reports run; returns what went wrong, or None."""
    log = os.path.join(os.path.dirname(sessions), "logs", name + "-push.txt")
    with open(log, "w") as f:
        rc = subprocess.run(["dotnet", os.path.join(work, "eval", "Teleop.Eval.dll"), "scan-probe", "--remote-host", "127.0.0.1", "--joint-port", str(a.port_base + 2),
                             "--scan-port", str(a.port_base + 6), "--scan", os.path.join(table, "scan.tscan"), "--plan", os.path.join(work, name + "-plan.json"),
                             "--profile", os.path.join(REPO, "core/RobotProfiles/jetrover.json"), "--watched", *(["--set-back"] if a.own_changes == SET_BACK else [])], stdout=f, stderr=subprocess.STDOUT).returncode
    print(open(log).read(), flush=True)
    return None if rc == 0 else ("nothing on it can be pushed: logs/" if rc == 3 else "the push: logs/") + name + "-push.txt"


def after_the_arm(session, own_changes):
    """Per thing the host corrected: how long after the arm's last touch. Returns what is wrong: in practice nothing may be corrected, for the
    reports say that nothing has changed and the only change is the arm's."""
    wrong = []
    touches, free = {}, {}
    with open(os.path.join(session, "robothost.jlog"), encoding="utf-8") as f:
        for line in f:
            if line.startswith("WC|"):
                _, _, sensed, rest = line.rstrip("\n").split("|", 3)
                now = {int(c.split(":")[2]) for c in rest.split(";") if c}
                for i in now:
                    touches[i], free[i] = int(sensed), None
                for i in free:
                    if i not in now and free[i] is None:
                        free[i] = int(sensed)
    for c in lines(os.path.join(session, "corrections.jsonl")):
        t = free.get(c["id"])
        print(f"{c['part']}: {c['kind']} {c['why']}, " + (f"{(c['answered_ticks'] - t) / 1e9:.2f} s after the arm had left it" if t else "the arm never touched it"), flush=True)
        if own_changes == KEEP_OWN and c["kind"] not in ("Mark", "LetGo"):
            wrong.append(f"{c['part']}: {c['kind']} {c['why']}, though a person's own change stands")
    if own_changes == SET_BACK and not any(c["id"] in free for c in lines(os.path.join(session, "corrections.jsonl"))):
        wrong.append("nothing the arm touched was corrected")
    return wrong


def play(table, name, a, work, sessions):
    """One table; returns what went wrong, or None."""
    folder, root = os.path.join(work, "host"), os.path.join(work, "sessions-" + name)
    os.makedirs(root)
    reports = lines(os.path.join(table, "live.jsonl"))
    length = (reports[-1]["report_time"] - reports[0]["picture_time"]) / 1e9
    host = ["bash", os.path.join(HERE, "scan_host.sh")]
    log = open(os.path.join(os.path.dirname(sessions), "logs", name + ".txt"), "w")
    run = lambda *args: subprocess.run([*host, *args, "--folder", folder], stdout=log, stderr=subprocess.STDOUT).returncode
    if run("start", os.path.join(table, "scan.tscan"), "--sessions", root, "--build", os.path.join(work, "robothost"), "--port-base", str(a.port_base),
           "--live-reports", os.path.join(table, "live.jsonl"), "--corrector", a.corrector, "--own-changes", a.own_changes, "--live-start-after", str(START_AFTER_S), "--live-scan-sha", "any"):
        return "the start failed: logs/" + name + ".txt"
    session, wrong = os.path.join(root, name), None
    try:
        os.makedirs(session)
        with open(root + "/.new", "w") as f:
            f.write(session)
        os.rename(root + "/.new", root + "/.active")
        if a.push:
            time.sleep(START_AFTER_S + 2)
            wrong = push(table, name, a, work, sessions)
        # The reports are played at their own pace; the recorded file says when the last one was read.
        end = time.monotonic() + START_AFTER_S + length + 30
        while time.monotonic() < end:
            time.sleep(0.5)
            got = os.path.join(session, "live.jsonl")
            if os.path.exists(got) and sum(1 for _ in open(got, "rb")) >= len(reports):
                break
        else:
            wrong = wrong or "the reports were not played to their end in time"
        time.sleep(AFTER_S)
        os.remove(root + "/.active")
        time.sleep(1.5)
    finally:
        if run("stop"):
            wrong = "the stop failed: logs/" + name + ".txt"
        keep = os.path.join(sessions, name)
        os.makedirs(keep)
        for n in KEEP:
            if os.path.exists(os.path.join(session, n)):
                shutil.copy(os.path.join(session, n), keep)
        for n in ("host.log", "bridge.log"):
            if os.path.exists(os.path.join(folder, n)):
                shutil.copy(os.path.join(folder, n), os.path.join(os.path.dirname(sessions), "logs", f"{name}-{n}"))
        shutil.rmtree(root)
    return wrong


def order(session):
    """What was corrected, in order: the thing, what was done and how it went. (Not what the host did not even ask the simulation for.)"""
    path = os.path.join(session, "corrections.jsonl")
    return [(c["part"], c["kind"], c["why"]) for c in lines(path) if c["why"] != "not built yet"] if os.path.exists(path) else []


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder"), ap.add_argument("out")
    ap.add_argument("--corrector", default="at-rest"), ap.add_argument("--tables"), ap.add_argument("--port-base", type=int, default=6300)
    ap.add_argument("--still", type=float), ap.add_argument("--push", action="store_true")
    ap.add_argument("--own-changes", choices=(KEEP_OWN, SET_BACK), default=KEEP_OWN)
    a = ap.parse_args()
    out = os.path.abspath(a.out)
    os.makedirs(out, exist_ok=True)
    if os.listdir(out):
        sys.exit(f"{out} is not empty")
    tables = {os.path.basename(p): os.path.abspath(p) for p in sorted(glob.glob(os.path.join(a.folder, "table-*"))) if os.path.exists(os.path.join(p, "live.jsonl"))}
    names = a.tables.split(",") if a.tables else list(tables)
    missing = [n for n in names if n not in tables]
    if missing or not names:
        sys.exit(f"no table {', '.join(missing) or 'at all'} in {a.folder}")
    work, sessions, twice, faults, seen = os.path.join(out, "work"), os.path.join(out, "sessions"), os.path.join(out, "again"), [], {}
    for p in (work, sessions, twice, os.path.join(out, "logs")):
        os.makedirs(p)
    reports = os.path.abspath(a.folder)
    if a.push or a.still:
        reports = os.path.join(work, "tables")
        for n in set(names):
            repeated(tables[n], os.path.join(reports, n), 90 if a.push else a.still)
            tables[n] = os.path.join(reports, n)
        if a.push:
            subprocess.run(["dotnet", "build", "-c", "Release", "-v", "q", "-nologo", os.path.join(REPO, "core/Teleop.Eval/Teleop.Eval.csproj"), "-o", os.path.join(work, "eval")], check=True, stdout=subprocess.DEVNULL)
            for n in set(names):
                subprocess.run([sys.executable, os.path.join(HERE, "scan_chain_plan.py"), os.path.join(tables[n], "scan.tscan"), os.path.join(work, n + "-plan.json"),
                                os.path.join(work, "eval", "Teleop.Eval.dll")], cwd=HERE, check=True)
    for n in names:
        seen[n] = seen.get(n, 0) + 1
        name = n if seen[n] == 1 else f"{n}~{seen[n]}"
        began = time.monotonic()
        wrong = play(tables[n], name, a, work, sessions if seen[n] == 1 else twice)
        print(f"{name}: {wrong or 'played'}, {time.monotonic() - began:.0f} s", flush=True)
        if wrong:
            faults.append(f"{name}: {wrong}")
        elif seen[n] > 1:
            one, two = order(os.path.join(sessions, n)), order(os.path.join(twice, name))
            print(f"{name}: {'the same' if one == two else 'OTHER'} corrections in the same order ({len(one)} and {len(two)})", flush=True)
            if one != two:
                faults.append(f"{name}: not corrected as the first time")
        if a.push and seen[n] == 1 and os.path.exists(os.path.join(sessions, n, "corrections.jsonl")):
            faults += [f"{name}: {w}" for w in after_the_arm(os.path.join(sessions, n), a.own_changes)]
    score = subprocess.run(["dotnet", "run", "-c", "Release", "--project", os.path.join(REPO, "core/Teleop.Eval"), "--", "scene-correct", "--reports", reports,
                            "--sessions", sessions, "--correctors", a.corrector, "--out", os.path.join(out, "score")]).returncode
    shutil.rmtree(work)
    for f in faults:
        print("FAULT", f)
    print("PASS" if not faults and score == 0 else "FAIL", flush=True)
    return 1 if faults or score else 0


if __name__ == "__main__":
    sys.exit(main())
