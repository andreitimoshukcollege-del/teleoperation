#!/usr/bin/env python3
"""Does the second table (second_table.sh) play the real one: the live scan against it, with the second table's own recording as the truth.

    second_table_check.py <scan.tscan> --set <folder> --calib <calib.json> --live "<command>" --out <empty folder> [--description scene.json]
                          [--port-base 6300] [--seed 1] [--faults] [--speed]

Run it on the machine that has Isaac Sim, with Isaac Sim's Python, and with RECON_GPU_ENV and DATA as second_table.sh needs them. --live is what
runs a module with the scan's Python ("<command> -m teleop_recon live ..."). In this order: start; 60 s untouched with the live scan;
the arm swings over the table for 30 s; the arm pushes two things; stop. --speed: a second simulation beside it for 60 s. --faults: two broken
camera programs, one that repeats its first picture and one that draws a thing 30 mm beside where the physics has it: the check must catch both.
A place counts as right within 10 mm at the thing's middle and 10 degrees (for a thing whose turn nobody can see: of its axis). The way of the
things is the recording's (WO rows), put on the scan's own place by table.json. The two rows with nothing touched judge what the second table and
the live scan add: no false word, and the error beyond the scan's own, which stands in the row as a number without a verdict.
Left in <empty folder>: table.txt, look/, live-*.jsonl, logs. Exit 1 when a row fails.
"""
import argparse, glob, json, math, os, re, shlex, shutil, signal, socket, struct, subprocess, sys, tempfile, time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
MM, DEG, SOON_S = 10.0, 10.0, 10.0
HEADER = struct.Struct("<4sHHIIHHHHQQQQQII4s4s")            # docs/femtod-protocol.md section 9


def lines(path):
    with open(path, encoding="utf-8") as f:
        return [json.loads(x) for x in f if x.endswith("\n")]


def matrix(v):
    """(4, 4) of x y z qw qx qy qz."""
    from second_table_cameras import matrix as m
    return m(v)


class Truth:
    """Where the second table's things are, as displacements from the scan's own places, from a session's recording."""

    def __init__(self, table, scan):
        self.parts = {n: v for n, v in table["parts"].items() if v != "absent"}
        self.absent, self.missed = [n for n, v in table["parts"].items() if v == "absent"], table["missed"]
        from teleop_isaac import scan_world
        self.middle = {t.name: np.asarray(t.middle, float) for t in scan_world.load(scan).things}

    def read(self, session):
        self.t, self.poses = [], []
        with open(os.path.join(session, "robothost.jlog"), encoding="utf-8") as f:
            for row in f:
                v = row.rstrip("\n").split("|")
                if v[0] == "WO" and row.endswith("\n"):
                    self.t.append(int(v[2]))
                    self.poses.append({int(w[0]): [float(x) for x in w[1:8]] for w in (o.split(":") for o in v[4].split(";")) if len(w) > 7})
        self.t = np.array(self.t)
        return self

    def went(self, name, k):
        """What the physics did to it since the start."""
        p, T = self.parts[name], matrix(self.poses[k][self.parts[name]["id"]])
        T[:3, 3] -= T[:3, :3] @ np.asarray(p["T_ref"], float)
        return T

    def at(self, name, k):
        return self.went(name, k) @ np.asarray(self.parts[name]["T_true_scan"], float)

    def index(self, ns):
        return int(np.clip(np.searchsorted(self.t, ns), 0, len(self.t) - 1))

    def off(self, name, pose, T, axis=None):
        """(mm at the thing's middle, degrees) between a reported displacement and the true one."""
        P, m = np.asarray(pose, float), np.append(self.middle[name], 1)
        R = P[:3, :3].T @ T[:3, :3]
        if axis is not None:
            u = P[:3, :3].T @ np.asarray(axis["direction"], float)
            turn = math.acos(np.clip((R @ u) @ u, -1, 1))
        else:
            turn = math.acos(np.clip((np.trace(R) - 1) / 2, -1, 1))
        return 1000 * float(np.linalg.norm(P @ m - T @ m)), math.degrees(turn)


def cpu(sessions):
    """Seconds of processor time that these sessions' processes have used so far, per session."""
    out, tick = dict.fromkeys(sessions, 0.0), os.sysconf("SC_CLK_TCK")
    for p in glob.glob("/proc/[0-9]*/stat"):
        try:
            with open(p) as f:
                s = f.read().rpartition(")")[2].split()
        except OSError:
            continue
        if int(s[3]) in out:
            out[int(s[3])] += (int(s[11]) + int(s[12]) + int(s[13]) + int(s[14])) / tick
    return out


def left_of(sessions):
    out = []
    for p in glob.glob("/proc/[0-9]*/stat"):
        try:
            with open(p) as f:
                head, _, rest = f.read().rpartition(")")
        except OSError:
            continue
        v = rest.split()
        if int(v[3]) in sessions and v[0] != "Z":
            out.append(f"{head.partition('(')[2]} ({p.split('/')[2]}, of {sessions[int(v[3])]})")
    return out


def paces(log, frm=0):
    """The physics' pace between two lines of the bridge's log, from byte ``frm`` on: simulated over real seconds."""
    with open(log, errors="replace") as f:
        f.seek(frm)
        at = [(int(a), int(a) / float(b)) for a, b in re.findall(r"(\d+) steps.*?real-time factor ([\d.]+)", f.read())]
    return (at[-1][0] - at[0][0]) / (at[-1][1] - at[0][1]) if len(at) > 1 else float("nan")


def percentiles(v):
    v = sorted(v)
    return f"{v[len(v) // 2]:.0f} ms, 95 % under {v[min(len(v) - 1, int(0.95 * len(v)))]:.0f}" if v else "none"


def swing(push, seconds):
    """A hand path at the height of a push's way over the table, to and fro, that pushes nothing; for scan-probe a push like another."""
    high = push["way"][1:14]
    way, t = [list(k) for k in push["way"][:14]], push["way"][13][0]
    seq = high
    while t < push["way"][13][0] + seconds:
        seq = seq[::-1]
        for a, b in zip(seq, seq[1:]):
            t += max(abs(b[0] - a[0]), 0.05)
            way.append([round(t, 4), *b[1:]])
    end = seq[-1]
    back = [[0.0, *end[1:]]]
    path = high[::-1] if end == high[-1] else high[:1]
    for a, b in zip(path, path[1:]):
        back.append([round(back[-1][0] + max(abs(a[0] - b[0]), 0.05), 4), *b[1:]])
    first = push["way"][0]
    back.append([round(back[-1][0] + max(high[0][0] - first[0], 1.0), 4), *first[1:]])
    return dict(target=push["target"], way=way, push=[[0.0, *end[1:]], [0.5, *end[1:]]], back=back, reset_at=round(back[-1][0] * 0.9, 3))


class Check:
    def __init__(self, a):
        self.a, self.out, self.rows = a, os.path.abspath(a.out), []
        os.makedirs(self.out, exist_ok=True)
        if os.listdir(self.out):
            sys.exit(f"{self.out} is not empty")
        for p in ("look", "logs"):
            os.makedirs(os.path.join(self.out, p))
        self.short = tempfile.mkdtemp()                     # sockets: their paths have 107 characters at most
        self.f, self.n = os.path.join(self.short, "t"), 0
        self.before = sorted(glob.glob(os.path.join(a.set, "rec", "*")))[0]
        self.live = None

    def row(self, what, got, wanted, ok):
        self.rows.append((what, got, wanted, ok))
        print(f"{'PASS' if ok else 'FAIL'} | {what} | {got} | {wanted}", flush=True)

    def sh(self, *args, log="second_table"):
        with open(os.path.join(self.out, "logs", log + ".txt"), "a") as f:
            at = f.tell()
            rc = subprocess.run(["bash", os.path.join(HERE, "second_table.sh"), *args, "--folder", self.f], stdout=f, stderr=subprocess.STDOUT).returncode
        with open(f.name) as f:
            f.seek(at)
            return rc, f.read()

    def start(self, name, fault=None):
        """(None or why not, its last line); the folder is new each time."""
        self.name, self.f = name, os.path.join(self.short, name)
        self.sessions, began = os.path.join(self.short, name + "-s"), time.monotonic()
        rc, said = self.sh("start", self.a.scan, "--set", self.a.set, "--calib", self.a.calib, "--seed", str(self.a.seed), "--port-base", str(self.a.port_base), "--sessions", self.sessions,
                           "--build", os.path.join(self.short, "robothost"), *(["--description", self.a.description] if self.a.description else []), *(["--fault", fault] if fault else []))
        self.took = time.monotonic() - began
        if rc:
            return "the start failed: " + " / ".join(said.strip().splitlines()[-3:]), said
        self.table = json.load(open(os.path.join(self.f, "table.json")))
        self.truth, self.bridge = Truth(self.table, self.a.scan), os.path.join(self.f, "host", "bridge.log")
        pids = [int(x.split()[1]) for x in open(os.path.join(self.f, "host", "pids"))] + [int(open(os.path.join(self.f, "cameras.pid")).read().split()[0])]
        self.pids = dict(zip(("bridge", "RobotHost", "cameras"), pids))
        self.reports = os.path.join(self.out, f"live-{name}.jsonl")
        self.live = subprocess.Popen([*shlex.split(self.a.live), "-m", "teleop_recon", "live", "--scan", self.a.scan, "--calib", self.a.calib, "--before", self.before, "--out", self.reports,
                                      "--source", os.path.join(self.f, "cams"), "--joints", f"127.0.0.1:{self.a.port_base + 10}", "--takes-root", os.path.join(self.a.set, "takes")],
                                     stdout=open(os.path.join(self.out, "logs", f"live-{name}.txt"), "w"), stderr=subprocess.STDOUT, start_new_session=True)
        return None, said

    def looks(self):
        end = time.monotonic() + 150
        while time.monotonic() < end and self.live.poll() is None:
            if os.path.exists(self.reports) and len(lines(self.reports)) >= 3:
                return True
            time.sleep(0.5)
        return False

    def stop(self):
        """What is left after it: processes, sockets, ports."""
        sessions = {v: k for k, v in self.pids.items()}
        if self.live and self.live.poll() is None:
            self.live.send_signal(signal.SIGTERM)
            try:
                self.live.wait(40)
            except subprocess.TimeoutExpired:
                os.killpg(self.live.pid, signal.SIGKILL)
                self.live.wait()
        for n in ("cameras.log", "pictures.jsonl", "table.json", "host/bridge.log", "host/host.log"):
            if os.path.exists(os.path.join(self.f, n)):
                shutil.copy(os.path.join(self.f, n), os.path.join(self.out, "logs", self.name + "-" + os.path.basename(n)))
        rc, _ = self.sh("stop")
        time.sleep(1)
        ports = [p for p in (0, 2, 5, 6, 10) if f":{self.a.port_base + p} " in subprocess.run(["ss", "-Huln"], capture_output=True, text=True).stdout]
        sockets = subprocess.run(["find", self.f, "-type", "s"], capture_output=True, text=True).stdout.split()
        return rc, left_of(sessions), sockets, ports

    def record(self, name):
        s = os.path.join(self.sessions, name)
        os.makedirs(s)
        with open(self.sessions + "/.new", "w") as f:
            f.write(s)
        os.rename(self.sessions + "/.new", self.sessions + "/.active")
        time.sleep(1)
        return s

    def recorded(self, s):
        os.remove(self.sessions + "/.active")
        time.sleep(2)
        return self.truth.read(s)

    def quiet(self, letter, what, t0, t1, truth):
        """Nothing was touched between the two moments: no thing is reported changed, and each one said to be there is there."""
        reports = [r for r in lines(self.reports) if t0 <= r["picture_time"] <= t1]
        wrong, worst, added, states, new = {}, {}, {}, {}, 0       # worst: with the scan's own error; added: without it
        for r in reports:
            k = truth.index(r["picture_time"])
            new += bool(r["new"])
            for t in r["things"]:
                n, state = t["part"], t["state"]
                if n not in truth.parts:
                    continue                                # the scan made it up, or it is one the live scan found: "new" has it
                states[state] = states.get(state, 0) + 1
                if state in ("moved", "gone"):
                    wrong[f"{n} {state}"] = wrong.get(f"{n} {state}", 0) + 1
                if state == "there":
                    worst[n] = tuple(map(max, worst.get(n, (0.0, 0.0)), truth.off(n, t["pose"], truth.at(n, k))))
                    added[n] = tuple(map(max, added.get(n, (0.0, 0.0)), truth.off(n, t["pose"], truth.went(n, k))))
        far = max((1000 * float(np.linalg.norm(truth.went(n, k)[:3] @ np.append(truth.parts[n]["T_ref"], 1) - truth.parts[n]["T_ref"])) for n in truth.parts for k in (0, len(truth.t) - 1)), default=0)
        ok = bool(reports) and states.get("there", 0) > 0 and not wrong and not new and all(mm <= MM and deg <= DEG for mm, deg in added.values())
        self.untrue = set(wrong) | ({'new'} if new else set()) | {f'{n} beside its place' for n, (mm, _) in added.items() if mm > MM}
        first = {id(o): sorted(o, key=lambda n: -max(o[n][0] / MM, o[n][1] / DEG))[:3] for o in (added, worst)}
        self.row(f"{letter} {what}", f"{len(reports)} reports, {', '.join(f'{v} {k}' for k, v in sorted(states.items())) or 'no states'}; false: {wrong or 'none'}, new in {new}; worst 'there' beyond the scan's own error: "
                 f"{', '.join(f'{n} {added[n][0]:.2f} mm {added[n][1]:.2f} deg' for n in first[id(added)]) or 'none'}; with the scan's own error (no verdict): "
                 f"{', '.join(f'{n} {worst[n][0]:.1f} mm {worst[n][1]:.1f} deg' for n in first[id(worst)]) or 'none'}; physics moved things {far:.2f} mm; absent: {truth.absent or 'none'}, missed: {truth.missed or 'none'}",
                 f"no false word, 'there' within {MM:.0f} mm {DEG:.0f} deg beyond the scan's own error", ok)
        return ok

    def probe(self, plan, name):
        path = os.path.join(self.short, name + ".json")
        json.dump(plan, open(path, "w"))
        r = subprocess.run(["dotnet", self.eval, "scan-probe", "--remote-host", "127.0.0.1", "--joint-port", str(self.a.port_base + 2), "--scan-port", str(self.a.port_base + 6),
                            "--scan", os.path.join(self.f, "host", "recon", "current.tscan"), "--plan", path, "--profile", os.path.join("core", "RobotProfiles", "jetrover.json"), "--watched"],
                           cwd=REPO, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        with open(os.path.join(self.out, "logs", f"probe-{self.name}-{name}.txt"), "w") as f:
            f.write(r.stdout)
        return r.stdout

    def push(self, p, name):
        """One push by the arm. None when it did not go 30 mm, else (row's text, right)."""
        s = self.record(name)
        said = self.probe({**self.plan, "pushes": [p]}, name)
        truth = self.recorded(s)
        part = next(n for n, v in truth.parts.items() if v["id"] == p["target"])
        if "[scan-probe] taken" not in said:
            print(f"push of {part} did not count: " + " ".join(x for x in said.splitlines() if f"(id {p['target']})" in x)[:200], flush=True)
            return None
        c, home = np.append(truth.parts[part]["T_ref"], 1), np.asarray(truth.parts[part]["T_ref"])
        at = np.array([(truth.went(part, k) @ c)[:3] for k in range(len(truth.t))])
        d = 1000 * np.linalg.norm(at - home, axis=1)
        jumps = [k for k in range(1, len(d)) if d[k - 1] > 25 and d[k] < 3]                 # the RESET puts it back
        last = (jumps[0] if jumps else len(d)) - 5
        away = np.nonzero(1000 * np.linalg.norm(at[:last] - at[last], axis=1) > 1)[0]
        rest, T = int(truth.t[away[-1] + 1]), truth.at(part, last)
        until, first, best, final = int(truth.t[last]), None, (1e9, 0), None
        for r in lines(self.reports):
            if not rest <= r["picture_time"] <= until:
                continue
            t = next(t for t in r["things"] if t["part"] == part)
            final = t["state"]
            if t["state"] != "moved":
                continue
            offs = [truth.off(part, P, T, t["free_axis"]) for P in [t["pose"], *t["other_poses"]]]
            o = min(offs, key=lambda x: max(x[0] / MM, x[1] / DEG))
            final = f"moved, {o[0]:.1f} mm {o[1]:.1f} deg off" + (" (its other end)" if o != offs[0] else "")
            best = min(best, o, key=lambda x: max(x[0] / MM, x[1] / DEG))
            if first is None and o[0] <= MM and o[1] <= DEG:
                first = (r["report_time"] - rest) / 1e9, *o
        ok = first is not None and first[0] <= SOON_S
        return (f"{part} pushed {d[last]:.0f} mm: " + (f"right {first[0]:.1f} s after it came to rest, {first[1]:.1f} mm {first[2]:.1f} deg off" if first else
                f"never right, best {best[0]:.1f} mm {best[1]:.1f} deg" if best[0] < 1e9 else "never reported moved") + f"; last word before the RESET ({(until - rest) / 1e9:.0f} s): {final}"), ok

    def picture(self, side):
        """The camera's newest colour picture, as a jpeg."""
        with socket.socket(socket.AF_UNIX) as c:
            c.settimeout(10)
            c.connect(os.path.join(self.f, "cams", f"depth-{side}.sock"))
            f = c.makefile("rb")
            for _ in range(60):
                c.sendall(struct.pack("<Q", time.monotonic_ns()))
                h = HEADER.unpack(f.read(HEADER.size))
                f.read(h[14])
                colour = f.read(h[15])
                if colour:
                    return colour
        return None

    def look(self):
        for s in ("left", "right"):
            still = sorted(glob.glob(os.path.join(self.before, f"*{s}*", "color", "*.*")))
            if still:
                shutil.copy(still[-1], os.path.join(self.out, "look", f"{s}-still" + os.path.splitext(still[-1])[1]))   # the first ones are dark
            j = self.picture(s)
            if j:
                open(os.path.join(self.out, "look", f"{s}-second-table.jpg"), "wb").write(j)

    def prepare(self):
        """The arm's pushes, for the second table as this seed makes it."""
        d = os.path.join(self.short, "eval")
        subprocess.run(["dotnet", "build", "-c", "Release", "-v", "q", "-nologo", os.path.join(REPO, "core/Teleop.Eval/Teleop.Eval.csproj"), "-o", d], check=True, stdout=subprocess.DEVNULL)
        self.eval = os.path.join(d, "Teleop.Eval.dll")

    def planned(self):
        path = os.path.join(self.short, "plan.json")
        r = subprocess.run([sys.executable, "scan_chain_plan.py", os.path.join(self.f, "table.tscan"), path, self.eval], cwd=HERE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        open(os.path.join(self.out, "logs", "plan.txt"), "w").write(r.stdout)
        if r.returncode:
            raise RuntimeError("no plan of pushes: logs/plan.txt")
        self.plan = json.load(open(path))

    def run(self):
        a = self.a
        self.prepare()
        wrong, said = self.start("main")
        self.row("a start", wrong or f"{self.took:.0f} s; it says: {said.strip().splitlines()[-1].replace(self.short, '..')}", "ready within 90 s", not wrong and self.took <= 90)
        if wrong:
            return
        try:
            self.look()
            self.planned()
            if not self.looks():
                raise RuntimeError("the live scan gave no report: logs/live-main.txt")
            sids = {**{v: k for k, v in self.pids.items()}, self.live.pid: "live scan"}
            time.sleep(3)
            s, c0, t0 = self.record("untouched"), cpu(sids), time.monotonic_ns()
            time.sleep(60)
            t1, c1 = time.monotonic_ns(), cpu(sids)
            self.quiet("b", "60 s untouched", t0, t1, self.recorded(s))
            self.untrue_before = self.untrue                    # a put-in fault counts as caught by what is not already here
            s, t2 = self.record("swing"), time.monotonic_ns()
            asked = self.probe({**self.plan, "pushes": [swing(self.plan["pushes"][0], 30)]}, "swing")
            t3 = time.monotonic_ns()
            truth = self.recorded(s)
            self.quiet("c", f"the arm swings over the table ({(t3 - t2) / 1e9:.0f} s with its way there and back)" + ("" if "(id " in asked else ", BUT THE ARM DID NOT MOVE"), t2, t3, truth)
            good, left = [], list(self.plan["pushes"])
            for i in range(6):                              # two different things where the arm reaches two, else one from two sides
                if len(good) == 2 or not left:
                    break
                p = next((x for x in left if all(x["target"] != g["target"] for g, _ in good)), left[0])
                left.remove(p)
                got = self.push(p, f"push{i}")
                if got:
                    good.append((p, got[1]))
                    self.row(f"d push {len(good)}", got[0], f"{MM:.0f} mm, {DEG:.0f} deg, within {SOON_S:.0f} s", got[1])
            if len(good) < 2:
                self.row("d two pushes", f"{len(good)} of the arm's pushes moved a thing 30 mm", "2", False)
            self.numbers(t0, t1, time.monotonic_ns(), {n: (c1[p] - c0[p]) / ((t1 - t0) / 1e9) for p, n in sids.items()})
            pace = paces(self.bridge)
            self.row("f pace, second table alone", f"{pace:.4f}, live scan and arm beside it", "0.99 or more", pace >= 0.99)
            if a.speed:
                self.two()
        finally:
            rc, left, sockets, ports = self.stop()
        self.row("g stop", f"exit {rc}; processes left: {left or 'none'}, sockets: {sockets or 'none'}, ports: {ports or 'none'}", "nothing", not (rc or left or sockets or ports))
        if a.faults:
            self.broken([p for p, ok in good if ok])

    def numbers(self, t0, t1, end, cores):
        pics = [p for p in lines(os.path.join(self.f, "pictures.jsonl")) if t0 <= p["depth_ns"] <= end]
        text, slow = [], 9e9
        for s in ("left", "right"):
            mine = [p for p in pics if p["camera"] == s]
            rate = len([p for p in mine if p["depth_ns"] <= t1]) / ((t1 - t0) / 1e9)
            slow = min(slow, rate)
            text.append(f"{s} {rate:.1f}/s, age {percentiles([p['age_ms'] for p in mine])} (with colour, {sum(p['colour'] for p in mine)} of {len(mine)}: {percentiles([p['age_ms'] for p in mine if p['colour']])})")
        reports = [r for r in lines(self.reports) if t0 <= r["picture_time"] <= end]
        text.append(f"reports {len([r for r in reports if r['picture_time'] <= t1]) / ((t1 - t0) / 1e9):.1f}/s, age {percentiles([(r['report_time'] - r['picture_time']) / 1e6 for r in reports])}")
        text.append("cores: " + ", ".join(f"{n} {c:.1f}" for n, c in cores.items()) + f", in all {sum(cores.values()):.1f}")
        self.row("e pictures", "; ".join(text), "2 a second and camera at least", slow >= 2)

    def two(self):
        """The first world beside it, as when the headset drives both: scan_host.sh with the scan itself."""
        f, log = os.path.join(self.short, "first"), open(os.path.join(self.out, "logs", "first.txt"), "w")
        host = lambda *x: subprocess.run(["bash", os.path.join(HERE, "scan_host.sh"), *x, "--folder", f], stdout=log, stderr=subprocess.STDOUT).returncode
        if host("start", self.a.scan, "--sessions", f + "-s", "--build", f + "-b", "--port-base", str(self.a.port_base + 20)):
            self.row("f pace, both", "the first world did not start: logs/first.txt", "0.99 or more", False)
            return
        frm = os.path.getsize(self.bridge)
        first = [x.split() for x in open(os.path.join(f, "pids"))]
        sids = {**{v: k for k, v in self.pids.items()}, self.live.pid: "live scan", **{int(x[1]): "first " + x[0] for x in first}}
        c0, t0 = cpu(sids), time.monotonic()
        time.sleep(60)
        c1, took = cpu(sids), time.monotonic() - t0
        allowed = {n: len(os.sched_getaffinity(p)) for p, n in sids.items() if "bridge" in n}
        one, other = paces(self.bridge, frm), paces(os.path.join(f, "host.log").replace("host.log", "bridge.log"), 0)
        shutil.copy(os.path.join(f, "bridge.log"), os.path.join(self.out, "logs", "first-bridge.log"))
        pics = [p for p in lines(os.path.join(self.f, "pictures.jsonl")) if p["depth_ns"] > time.monotonic_ns() - 50e9]
        self.row("f pace, both", f"second table {one:.4f}, first world {other:.4f}; pictures then {len(pics) / 100:.1f}/s and camera; "
                 f"cores in all {sum(c1[p] - c0[p] for p in sids) / took:.1f} (bridges {', '.join(f'{(c1[p] - c0[p]) / took:.1f}' for p, n in sids.items() if 'bridge' in n)}, each allowed {'/'.join(map(str, allowed.values()))})", "0.99 or more, both", min(one, other) >= 0.99)
        if host("stop"):
            self.row("f stop of the first world", "logs/first.txt", "exit 0", False)

    def broken(self, pushes):
        keep = self.rows
        for fault, what in (("beside", "a thing drawn 30 mm beside the physics: b must fail"), ("frozen", "the first picture again and again: d must fail")):
            self.rows, caught, got = [], False, "no push counted, so there is nothing to try"
            if fault == "frozen" and not pushes:
                keep.append(("h " + what, got, "FAIL", False))
                continue
            wrong, _ = self.start("fault-" + fault, fault)
            if wrong:
                keep.append(("h " + what, wrong, "FAIL", False))
                continue
            try:
                if not self.looks():
                    got = f"the live scan gave no report: logs/live-fault-{fault}.txt"
                elif fault == "beside":
                    time.sleep(5)
                    s, t0 = self.record("untouched"), time.monotonic_ns()
                    time.sleep(20)
                    t1 = time.monotonic_ns()
                    self.quiet("b", "with the fault", t0, t1, self.recorded(s))
                    caught = bool(self.untrue - self.untrue_before)
                    got = "b said " + self.rows[-1][1]
                else:
                    r = next(filter(None, (self.push(p, f"push{i}") for i, p in enumerate(pushes * 3))), None)     # one that moved it 30 mm before may fall just short
                    got, caught = ("d said " + r[0], not r[1]) if r else ("no push moved it 30 mm", False)
            finally:
                self.stop()
            keep.append(("h " + what, got[:330], "caught", caught))
        self.rows = keep


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scan")
    for n in ("--set", "--calib", "--live", "--out"):
        ap.add_argument(n, required=True)
    ap.add_argument("--description"), ap.add_argument("--port-base", type=int, default=6300), ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--faults", action="store_true"), ap.add_argument("--speed", action="store_true")
    a = ap.parse_args()
    c = Check(a)
    try:
        c.run()
    except Exception as e:                                  # what was measured so far is written all the same
        import traceback
        traceback.print_exc()
        c.row("the check itself", f"{type(e).__name__}: {e}", "runs to its end", False)
    finally:
        shutil.rmtree(c.short, ignore_errors=True)
    text = "\n".join(f"{'PASS' if ok else 'FAIL'} | {w} | {g} | {n}" for w, g, n, ok in c.rows)
    ok = bool(c.rows) and all(r[3] for r in c.rows)
    with open(os.path.join(c.out, "table.txt"), "w", encoding="utf-8") as f:
        f.write(text + f"\n{'PASS' if ok else 'FAIL'}\n")
    print("\n" + text + f"\n{'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
