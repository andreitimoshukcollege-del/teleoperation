#!/usr/bin/env python3
"""Plays recorded reports of the live scan to the simulated tables and scores what the simulation did (docs/adr/0041, phase 3).

    scan_live_check.py <folder of tables> <empty folder> [--corrector at-rest] [--tables table-65a,table-66b,...] [--port-base 6300]

Run it on the machine that has Isaac Sim. A table is a folder table-*/ with scan.tscan (with physics blocks: python -m teleop_recon physics),
live.jsonl, live-truth.jsonl and story.json. Per table: scan_host.sh start with the reports, wait until they have been played and 6 s more, stop.
A table named twice is played twice, the second time as <table>~2, and must be corrected alike. The recorded sessions are left in
<empty folder>/sessions/<table>/; `Teleop.Eval scene-correct --sessions` scores them into <empty folder>/score (docs/metrics.md section 13).
Exit 1 when a table does not start, stop or play to its end, when something untouched moved, when something touched was set, or when two runs of a table differ.
"""
import argparse, glob, json, os, shutil, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
KEEP = ("robothost.jlog", "live.jsonl", "corrections.jsonl", "manifest.json")
START_AFTER_S, AFTER_S = 4.0, 6.0


def lines(path):
    with open(path, encoding="utf-8") as f:
        return [json.loads(x) for x in f if x.strip()]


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
           "--live-reports", os.path.join(table, "live.jsonl"), "--corrector", a.corrector, "--live-start-after", str(START_AFTER_S), "--live-scan-sha", "any"):
        return "the start failed: logs/" + name + ".txt"
    session, wrong = os.path.join(root, name), None
    try:
        os.makedirs(session)
        with open(root + "/.new", "w") as f:
            f.write(session)
        os.rename(root + "/.new", root + "/.active")
        # The reports are played at their own pace; the recorded file says when the last one was read.
        end = time.monotonic() + START_AFTER_S + length + 30
        while time.monotonic() < end:
            time.sleep(0.5)
            got = os.path.join(session, "live.jsonl")
            if os.path.exists(got) and sum(1 for _ in open(got, "rb")) >= len(reports):
                break
        else:
            wrong = "the reports were not played to their end in time"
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
    """What was corrected, in order: the thing, what was done and how it went."""
    path = os.path.join(session, "corrections.jsonl")
    return [(c["part"], c["kind"], c["why"]) for c in lines(path)] if os.path.exists(path) else []


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder"), ap.add_argument("out")
    ap.add_argument("--corrector", default="at-rest"), ap.add_argument("--tables"), ap.add_argument("--port-base", type=int, default=6300)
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
    shutil.rmtree(work)
    score = subprocess.run(["dotnet", "run", "-c", "Release", "--project", os.path.join(REPO, "core/Teleop.Eval"), "--", "scene-correct", "--reports", os.path.abspath(a.folder),
                            "--sessions", sessions, "--correctors", a.corrector, "--out", os.path.join(out, "score")]).returncode
    for f in faults:
        print("FAULT", f)
    print("PASS" if not faults and score == 0 else "FAIL", flush=True)
    return 1 if faults or score else 0


if __name__ == "__main__":
    sys.exit(main())
