#!/usr/bin/env python3
"""The live scan and the simulated table at the same time (docs/adr/0041, phase 3): what the simulation did, table by table.

    scan_beside_check.py <folder of tables> <inputs.json> <empty folder> --live "<command>" --tables table-66b,table-80a [--without table-66b]
                         [--seconds 40] [--corrector at-rest] [--port-base 6300]

Run it on the machine that has Isaac Sim. A table is a folder table-*/ with scan.tscan (with physics blocks), live-truth.jsonl and story.json,
as for scan_live_check.py; only the truth's first line (before the change) and last line (after it) are used. inputs.json says per table where
the pictures are: {"table-66b": {"calib", "before", "after", "takes"}}. --live is what runs a script with the scan's Python and the live scan's
teleop_recon. Per table: scan_host.sh start with a socket for the reports, scan_live_beside.py at that socket for <seconds> after the change,
the simulation's places back to it as starts; then stop. --without: these tables once more, as <table>-without, with no starts.
Left in <empty folder>: sessions/<table>/, tables/<table>/ (what the live scan said, with its truth), facts/<table>.json, logs/, score/
(Teleop.Eval scene-correct --sessions, docs/metrics.md section 13) and table.txt.
Exit 1 when a table does not start, run or stop, when an untouched thing moved by more than 0.1 mm, or when scene-correct finds a fault. The table is written all the same.
"""
import argparse, csv, json, math, os, re, shlex, shutil, signal, subprocess, sys, tempfile, time

from scan_live_check import HERE, KEEP, REPO, lines

AFTER_S = 1.0


def wait_for(path, process, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end and process.poll() is None:
        if os.path.exists(path):
            return True
        time.sleep(0.1)
    return False


def play(table, name, given, a, out, starts, during=None, pictures=None):
    """One table, live scan and simulation together; returns what went wrong, or None. during(session, facts): what else happens meanwhile, after
    the go; the live scan is stopped when it returns (without it: <seconds> after the change)."""
    work = os.path.join(out, "work", name)
    short = tempfile.mkdtemp()                  # the sockets: their paths have 107 characters at most
    folder, root, said = os.path.join(short, "host"), os.path.join(work, "sessions"), os.path.join(out, "tables", name)
    for p in (root, said):
        os.makedirs(p)
    scan, sock, start_file = os.path.join(said, "scan.tscan"), os.path.join(short, "live"), os.path.join(work, "starts.jsonl")
    ready, go, facts = os.path.join(work, "ready"), os.path.join(work, "go"), os.path.join(out, "facts", name + ".json")
    shutil.copy(os.path.join(table, "scan.tscan"), scan)
    log = open(os.path.join(out, "logs", name + ".txt"), "w")
    host = lambda *args: subprocess.run(["bash", os.path.join(HERE, "scan_host.sh"), *args, "--folder", folder], stdout=log, stderr=subprocess.STDOUT).returncode
    live = subprocess.Popen([*shlex.split(a.live), os.path.join(HERE, "scan_live_beside.py"), "--scan", scan, "--calib", given["calib"], "--before", given["before"],
                             "--after", given["after"], "--takes-root", given["takes"], "--out", os.path.join(said, "live.jsonl"), "--socket", sock, "--facts", facts,
                             "--ready", ready, "--go", go, "--calm", str(a.calm), *(["--starts", start_file] if starts else []), *(["--pictures", pictures] if pictures else [])],
                            stdout=open(os.path.join(out, "logs", name + "-live.txt"), "w"), stderr=subprocess.STDOUT)
    session, wrong, up = os.path.join(root, name), None, False
    try:
        if host("start", scan, "--sessions", root, "--build", os.path.join(out, "work", "robothost"), "--port-base", str(a.port_base), "--live-reports", "unix:" + sock,
                "--corrector", a.corrector, *(["--live-starts", start_file] if starts else [])):
            return f"the start failed: logs/{name}.txt"
        up = True
        if not wait_for(ready, live, 180):
            return f"the live scan was not ready: logs/{name}-live.txt"
        os.makedirs(session)
        with open(root + "/.new", "w") as f:
            f.write(session)
        os.rename(root + "/.new", root + "/.active")
        time.sleep(2)
        open(go, "w").close()
        if during:
            wrong = during(session)
        else:
            end = time.monotonic() + a.calm + a.seconds
            while time.monotonic() < end and live.poll() is None:
                time.sleep(0.2)
        if live.poll() is not None:
            wrong = wrong or f"the live scan ended by itself: logs/{name}-live.txt"
        live.send_signal(signal.SIGTERM)
        if live.wait(60):
            wrong = wrong or f"the live scan failed: logs/{name}-live.txt"
        time.sleep(AFTER_S)
        os.remove(root + "/.active")
        time.sleep(1.5)
    except subprocess.TimeoutExpired:
        wrong = "the live scan did not stop"
    finally:
        if live.poll() is None:
            live.kill()
            live.wait()
        if up and host("stop"):
            wrong = f"the stop failed: logs/{name}.txt"
        keep = os.path.join(out, "sessions", name)
        if os.path.isdir(session):
            os.makedirs(keep)
            for n in os.listdir(session) if during else KEEP:
                if os.path.isfile(os.path.join(session, n)):
                    shutil.copy(os.path.join(session, n), keep)
        for n in ("host.log", "bridge.log"):
            if os.path.exists(os.path.join(folder, n)):
                shutil.copy(os.path.join(folder, n), os.path.join(out, "logs", f"{name}-{n}"))
        shutil.rmtree(short, ignore_errors=True)
    truth(table, said, facts)
    return wrong


def truth(table, said, facts):
    """A line of truth per report: the table's first until the first changed picture, its last from then on."""
    if not os.path.exists(facts) or not os.path.exists(os.path.join(said, "live.jsonl")):
        return
    change, old = lines(facts)[0]["change_picture_ns"], lines(os.path.join(table, "live-truth.jsonl"))
    with open(os.path.join(table, "story.json"), encoding="utf-8") as f:
        story = json.load(f)
    reports = lines(os.path.join(said, "live.jsonl"))
    story["first_after_n"] = next((r["n"] for r in reports if change is not None and r["picture_time"] >= change), len(reports))
    with open(os.path.join(said, "story.json"), "w", encoding="utf-8") as f:
        json.dump(story, f, indent=1)
    with open(os.path.join(said, "live-truth.jsonl"), "w", encoding="utf-8") as f:
        for r in reports:
            t = old[-1] if change is not None and r["picture_time"] >= change else old[0]
            f.write(json.dumps(dict(n=r["n"], picture_time=r["picture_time"], things=t["things"], new=t["new"]), separators=(",", ":")) + "\n")


def score(out, names, corrector):
    """scene-correct for each table by itself, so that one without a usable session doesn't take the others with it; returns the faults."""
    tool, wrong = os.path.join(out, "work", "eval"), []
    if subprocess.run(["dotnet", "build", "-c", "Release", "-v", "q", "-nologo", os.path.join(REPO, "core/Teleop.Eval/Teleop.Eval.csproj"), "-o", tool], stdout=subprocess.DEVNULL).returncode:
        return [f"{n}: not scored, Teleop.Eval does not build" for n in names]
    for n in names:
        one = os.path.join(out, "work", "scored", n)
        os.makedirs(one)
        os.symlink(os.path.join(out, "tables", n), os.path.join(one, n))
        r = subprocess.run(["dotnet", os.path.join(tool, "Teleop.Eval.dll"), "scene-correct", "--reports", one, "--sessions", os.path.join(out, "sessions"), "--correctors", corrector,
                            "--out", os.path.join(out, "score", n)], cwd=REPO, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        if r.returncode:
            wrong.append(f"{n}: scene-correct: " + " / ".join(x for x in r.stdout.splitlines() if "FAULT" in x or x.startswith(("scene-correct:", "FAIL")))[:600])
    return wrong


def middle(values):
    return sorted(values)[len(values) // 2] if values else float("nan")


def places(session):
    """The most any thing went that nobody corrected and nothing touched, mm, and which."""
    path = os.path.join(session, "corrections.jsonl")
    busy = {c["id"] for c in lines(path) if c["outcome"] == "Applied"} if os.path.exists(path) else set()
    first, most = {}, {}
    with open(os.path.join(session, "robothost.jlog"), encoding="utf-8") as f:
        for row in f:
            v = row.rstrip("\n").split("|")
            if row.startswith("WC|"):
                busy |= {int(c.split(":")[2]) for c in v[3].split(";") if c}
            elif row.startswith("WO|"):
                for o in v[4].split(";"):
                    w = o.split(":")
                    if len(w) > 7:
                        p = [float(x) for x in w[1:4]]
                        most[int(w[0])] = max(most.get(int(w[0]), 0.0), 1000 * math.dist(p, first.setdefault(int(w[0]), p)))
    return max(((v, i) for i, v in most.items() if i not in busy), default=(0.0, 0))


def summary(out, names, faults):
    """table.txt: per table how the two ran together, then each changed or corrected thing."""
    rows, text = {}, []
    for n in names:
        path = os.path.join(out, "score", n, "metrics.csv")
        if os.path.exists(path):
            with open(path, encoding="utf-8") as f:
                rows[n] = list(csv.DictReader(f))
        text.append(f"\n{n}")
        session, facts = os.path.join(out, "sessions", n), os.path.join(out, "facts", n + ".json")
        text += ["  FAULT " + f for f in faults if f.startswith(n + ":")]
        if not os.path.exists(facts) or not os.path.exists(os.path.join(session, "live.jsonl")):
            continue
        f, heard = lines(facts)[0], [r for r in lines(os.path.join(session, "live.jsonl"))]
        good = [r for r in heard if "bad" not in r]
        age = [(r["arrived_ticks"] - r["picture_time"] - r["shift_ticks"]) / 1e6 for r in good]
        said = len(lines(os.path.join(out, "tables", n, "live.jsonl")))
        span = (good[-1]["picture_time"] - good[0]["picture_time"]) / 1e9 if len(good) > 1 else float("nan")
        far, which = places(session)
        text.append(f"  live scan: {(len(good) - 1) / span:.1f} reports a second, {middle(f['ms']):.0f} ms each (worst {max(f['ms'], default=0):.0f}); {len(good)} of {said} heard, {len(heard) - len(good)} bad; "
                    f"age when heard {middle(age):.0f} ms (worst {max(age, default=0):.0f})")
        text.append(f"  starts: read before {f['starts_read']} of {f['pairs_shown']} pairs, {middle(f['starts_behind_ms']):.0f} ms older than the picture (median)" if f["starts_asked"] else "  starts: none")
        with open(os.path.join(out, "logs", n + "-bridge.log"), errors="replace") as b:
            pace = [x.strip() for x in b if "real-time factor" in x]
        text.append("  simulation: " + (re.sub(r"^\[[^]]*\]\s*", "", pace[-1])[:260] if pace else "said nothing of its pace"))
        if far > 0.1:
            faults.append(f"{n}: an untouched thing moved {far:.2f} mm")
        text.append(f"  untouched things moved at most {far:.3f} mm (id {which})" + ("" if far <= 0.1 else "  FAULT: more than 0.1 mm"))
        done = lines(os.path.join(session, "corrections.jsonl")) if os.path.exists(os.path.join(session, "corrections.jsonl")) else []
        last = {t["part"]: t["state"] for t in good[-1]["things"]} if good else {}
        said_new = f"new in {sum(bool(g.get('new')) for g in good)} of {len(good)} reports"
        for r in rows.get(n, []):
            new = r["truth"] == "new"  # its true name is not the one the simulation gives it: every new thing's answers are shown
            mine = [c for c in done if (c["part"].startswith("new thing") if new else c["part"] == r["thing"])]
            no = {}
            for c in mine:
                if c["outcome"] != "Applied":
                    k = f"{c['kind']} {c['why']}" + (f" by {c['stopped_by']}" if c.get("stopped_by") else "")
                    no[k] = no.get(k, 0) + 1
            if r["truth"] == "still" and r["outcome"] == "right" and not mine:
                continue
            v = lambda k: r[k] or "-"
            text.append(f"  {r['thing']:<20} {r['truth']:<10} {r['outcome']:<8} off {v('thing_position_error_mm')} mm {v('thing_rotation_error_deg')} deg | right after {v('change_notice_s')} s | "
                        f"corrections {v('corrections')}, false {v('false_correction_count')} | the live scan's last word: {said_new if new else last.get(r['thing'], '-')} | refused {no or '-'}")
    changed = lambda n: [r for r in rows.get(n, []) if r["truth"] in ("moved", "taken_away", "new")]
    for title, some in (("with starts", [n for n in names if not n.endswith("-without")]), ("without", [n for n in names if n.endswith("-without")])):
        if some:
            all_ = [r for n in some for r in changed(n)]
            text.append(f"\n{title}, {len(some)} tables: " + "; ".join(f"{t}: " + ", ".join(f"{sum(r['truth'] == t and r['outcome'] == o for r in all_)} {o}" for o in sorted({r["outcome"] for r in all_ if r["truth"] == t}))
                                                                       for t in ("moved", "taken_away", "new") if any(r["truth"] == t for r in all_)))
    with open(os.path.join(out, "table.txt"), "w", encoding="utf-8") as f:
        f.write("\n".join(text).strip() + "\n")
    return "\n".join(text)


def arguments():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder"), ap.add_argument("inputs"), ap.add_argument("out")
    ap.add_argument("--live", required=True), ap.add_argument("--tables", required=True), ap.add_argument("--without", default="")
    ap.add_argument("--seconds", type=float, default=40.0), ap.add_argument("--calm", type=float, default=3.0)
    ap.add_argument("--corrector", default="at-rest"), ap.add_argument("--port-base", type=int, default=6300)
    return ap


def prepared(a):
    out = os.path.abspath(a.out)
    os.makedirs(out, exist_ok=True)
    if os.listdir(out):
        sys.exit(f"{out} is not empty")
    for p in ("work", "sessions", "tables", "facts", "logs"):
        os.makedirs(os.path.join(out, p))
    with open(a.inputs, encoding="utf-8") as f:
        return out, json.load(f)


def main():
    a = arguments().parse_args()
    out, inputs = prepared(a)
    names, faults = [], []
    for n, starts in [(n, True) for n in a.tables.split(",") if n] + [(n, False) for n in a.without.split(",") if n]:
        name = n if starts else n + "-without"
        names.append(name)
        began = time.monotonic()
        try:
            wrong = play(os.path.abspath(os.path.join(a.folder, n)), name, inputs[n], a, out, starts)
        except Exception as e:                  # the other tables run all the same
            wrong = f"{type(e).__name__}: {e}"
        print(f"{name}: {wrong or 'played'}, {time.monotonic() - began:.0f} s", flush=True)
        if wrong:
            faults.append(f"{name}: {wrong}")
    if not names:
        faults.append("no table was named")             # a run of nothing is not a pass
    faults += score(out, names, a.corrector)
    print(summary(out, names, faults), flush=True)
    shutil.rmtree(os.path.join(out, "work"))
    print("PASS" if not faults else "FAIL", flush=True)
    return 1 if faults else 0


if __name__ == "__main__":
    sys.exit(main())
