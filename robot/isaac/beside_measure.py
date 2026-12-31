#!/usr/bin/env python3
"""How far the simulated copy is from the real table when one hand pushes things in both (docs/metrics.md section 14): the runs of one table.

    beside_measure.py <scan.tscan> --set <folder of the simulated table> --live-from <run folder> --out <empty folder> [--description scene.json]
                      [--runs on:lan:1,on:150ms-20j-0.5loss:1,off:lan:1] [--quiet 20] [--port-base 6300]

Run it on the machine that has Isaac Sim, with Isaac Sim's Python, and with RECON_GPU_ENV and DATA as second_table.sh needs them. Nothing here
touches a robot: the second table plays it. A run is <live scan on|off>:<the robot's network>:<seed>. In each one: scan_host.sh starts both
worlds and the live scan; both recordings begin; ``Teleop.Eval beside-drive`` waits until the copy is together with the "robot" and pushes every
thing that a hand can push once, 20 s apart, with the arm back where it began in between; then somebody at the real table moves two things
(moves_by_hand below) and only the second table's host is told; everything stops.
off     --corrector none: the live scan goes on reporting and the copy's arm follows the robot as before, but nothing is put right.
plan    scan_chain_plan.py on the COPY's places (the scan's), not the true ones: at the real robot the operator sees the copy.
network the hand's commands and the robot's frames go through it; the pictures come later by its one-way delay. The live scan reads the
        second table's joints without it. The copy has no network: it stands in the same building as the headset.
A run whose pace is under 0.99 in either world is kept, marked, and done once more at the end (<run>-again).
Left in <out>: plan.json, table.txt, and per run <run>/{run.json, plan.json (with the moves by hand), copy/, real/, drive/, table.json, logs/}, which ``Teleop.Eval beside-score``
reads; <run>/{copy,real}/received.txt is what that host sent the headset, for a film (scan_film_input.py). A start that fails is kept with its logs (<run>-start-failed) and tried once more. Exit 1 when a run did not come to its end.
"""
import argparse, json, math, os, random, re, shutil, subprocess, sys, tempfile, threading, time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
DELAY_MS = {"none": 0, "lan": 2, "50ms-5j": 50, "150ms-20j-0.5loss": 150, "300ms-60j-2loss-bursty": 300}   # one way: Core's NetworkProfileCatalog
PACE = 0.99
FREE_M, PATH_M = 0.02, 0.005        # what a thing moved by hand keeps from its neighbours: where it is put, and on its way there
LATE_S = 130                        # a start takes 65 to 80 s; from here on it is written down what the programs wait for


def paces(log, frm, to):
    """The physics' pace between two places in the bridge's log: simulated over real seconds. NaN when it said too little there."""
    with open(log, "rb") as f:
        f.seek(frm)
        said = f.read(to - frm).decode(errors="replace")
    at = [(int(a), int(a) / float(b)) for a, b in re.findall(r"(\d+) steps.*?real-time factor ([\d.]+)", said)]
    return (at[-1][0] - at[0][0]) / (at[-1][1] - at[0][1]) if len(at) > 1 else float("nan")


def pace_windows(log, frm, to):
    """The same from each line of the log to the next, about 5 s: the median, the 5th percentile (nearest rank) and the worst 10 s. None when it said too little."""
    with open(log, "rb") as f:
        f.seek(frm)
        said = f.read(to - frm).decode(errors="replace")
    at = [(int(a), int(a) / float(b)) for a, b in re.findall(r"(\d+) steps.*?real-time factor ([\d.]+)", said)]
    one, two = (sorted((b[0] - a[0]) / (b[1] - a[1]) for a, b in zip(at, at[k:]) if b[1] > a[1]) for k in (1, 2))
    rank = lambda q: round(one[max(0, math.ceil(q * len(one)) - 1)], 4)
    return {"median": rank(0.5), "p5": rank(0.05), "worst_10s": round(two[0], 4), "windows": len(one)} if two else None


def runs_of(text):
    out = []
    for r in text.split(","):
        live, network, seed = r.split(":")
        if live not in ("on", "off") or network not in DELAY_MS:
            sys.exit(f"'{r}' is not on|off:<network>:<seed>; networks: {', '.join(DELAY_MS)}")
        out.append((live, network, int(seed)))
    return out


def once_each(plan):
    """The plan with the first push of each thing."""
    seen, pushes = set(), []
    for p in plan["pushes"]:
        if p["target"] not in seen:
            seen.add(p["target"])
            pushes.append(p)
    return {**plan, "pushes": pushes}


def moves_by_hand(second, names, plan, calib, seed):
    """What somebody at the real table does after the pushes, worked out before the hand drives, from the second table's own shapes and the seed:
    (a) the thing that was pushed last (else one pushed before it) 60 mm on and 30 degrees round, (b) a thing the arm didn't touch, one out of its reach first,
    100 mm on. To a place on the table 20 mm from every neighbour and in sight of a camera. A thing that has no such place is passed over, and said."""
    import numpy as np
    from scipy.spatial import ConvexHull
    from scan_chain_plan import BACK_M, GRIPPER, HOME, Arm
    from scan_world_check import ByHand, inside
    from teleop_isaac import scan_world, servo

    scan, model, arm = scan_world.load(second + "/table.tscan"), servo.SimModel.load(), Arm()
    pulses = scan_world.start_pulses(scan, model, servo.home_pulses(model, HOME))
    hand = ByHand(scan, [p for ps in arm.at(np.array([model.value(m, pulses[m]) for m in range(1, 6)]), model.value(GRIPPER, pulses[GRIPPER])).values() for p in ps])
    with open(second + "/table.json") as f:
        real = {n: scan.ids.index(p["id"]) for n, p in json.load(f)["parts"].items() if isinstance(p, dict)}
    at = {i: np.asarray(hand.model.home[i][:2], float) for i in real.values()}
    pushed = []
    for p in plan["pushes"]:
        i = real.get(names[p["target"]])
        if i is None:
            continue
        way = np.asarray(p["push"][-1][1:4]) - np.asarray(p["push"][0][1:4])
        on = way / np.linalg.norm(way) * (np.linalg.norm(way) - BACK_M)      # as far as the pads go on after they touch it
        hand.shapes[i] = [q.moved(np.eye(3), np.array([on[0], on[1], 0.0])) for q in hand.shapes[i]]
        at[i] = at[i] + on[:2]
        pushed.insert(0, i)
    eyes = []
    for k in json.load(open(calib))["cameras"].values():
        c = k["streams"].get("color", {})
        if "T_base_cam" in c.get("pose", {}):          # the arm's own camera looks where the arm does, and isn't counted on
            eyes.append((np.asarray(c["pose"]["T_base_cam"], float), c["K"], c["width"], c["height"]))

    def seen(i, shape):
        """Whether a camera has half of the thing's corners and its middle in the picture, with nothing else between."""
        solid = [ConvexHull(q.points).equations for k, ps in enumerate(hand.shapes) if k != i for q in ps] + [ConvexHull(q.points).equations for q in hand.model.still + hand.arm]
        points = np.vstack([q.points for q in shape])
        top = points[points[:, 2] > np.median(points[:, 2])]
        points = np.vstack([(points.min(0) + points.max(0)) / 2, top[:: max(1, len(top) // 12)]])
        for T, (fx, fy, cx, cy), w, h in eyes:
            c = (points - T[:3, 3]) @ T[:3, :3]
            u, v = fx * c[:, 0] / c[:, 2] + cx, fy * c[:, 1] / c[:, 2] + cy
            free = (c[:, 2] > 0) & (u > 20) & (u < w - 20) & (v > 20) & (v < h - 20)
            for n in np.nonzero(free)[0]:
                line = points[n] + np.linspace(0.02, 1, 150)[:, None] * (T[:3, 3] - points[n])
                free[n] = not any((line @ e[:, :3].T + e[:, 3] < 0).all(1).any() for e in solid)
            if free[0] and free.mean() >= 0.5:
                return True
        return False

    def on_table(shape):
        p = np.vstack([q.points for q in shape])
        corners = [(x, y) for x in (p[:, 0].min(), p[:, 0].max()) for y in (p[:, 1].min(), p[:, 1].max())]
        return any(all(inside(slab.points, c) > 0.02 for c in corners) for slab in scan.slab)

    name_of, by_name = {i: n for n, i in real.items()}, {n: k for k, n in names.items()}
    rng, out, said = random.Random(f"by-hand-{seed}"), [], []

    def move(kind, things, metres, turn):
        for i in things:
            if hand.on[i] or any(i in on for on in hand.on.values()):
                said.append(f"{name_of[i]}: something stands on it, or it on something")
                continue
            first = rng.randrange(16)
            for d in range(16):
                a = (first + d) * math.pi / 8
                step = np.array([math.cos(a), math.sin(a)]) * metres
                shapes = [hand.at(i, *(at[i] + step * f), math.radians(turn) * f, 0.001)[1] for f in (0.35, 0.7, 1.0)]
                if all(hand.is_clear(q, {i}, m) for q, m in zip(shapes, (PATH_M, PATH_M, FREE_M))) and on_table(shapes[2]) and seen(i, shapes[2]):
                    x, y = at[i] + step
                    out.append({"kind": kind, "name": name_of[i], "target": by_name[name_of[i]], "real_id": scan.ids[i], "x": round(float(x), 5), "y": round(float(y), 5),
                                "mm": 1000 * metres, "turn_deg": turn, "direction_deg": round(math.degrees(a) % 360, 1), "seconds": 1.0, "quiet": 25.0})
                    hand.shapes[i] = shapes[2]
                    return
            said.append(f"{name_of[i]}: no free place {1000 * metres:.0f} mm away that a camera sees")
        said.append(f"nothing to move for '{kind}'")

    move("just pushed", pushed, 0.060, 30.0)
    rest = [i for i in real.values() if i not in pushed]
    rng.shuffle(rest)
    far = [i for i in rest if plan["reasons"].get(str(by_name[name_of[i]])) == "out of reach"]
    move("not touched by the arm", far + [i for i in rest if i not in far], 0.100, 0.0)
    return out, said


class Table:
    def __init__(self, a):
        self.a, self.out = a, os.path.abspath(a.out)
        os.makedirs(self.out, exist_ok=True)
        if os.listdir(self.out):
            sys.exit(f"{self.out} is not empty")
        self.short = tempfile.mkdtemp(prefix="bm")                 # sockets: their paths have 107 characters at most
        self.said = []

    def say(self, line):
        print(line, flush=True)
        with open(os.path.join(self.out, "table.txt"), "a") as f:
            f.write(line + "\n")

    def prepare(self):
        d = os.path.join(self.short, "eval")
        subprocess.run(["dotnet", "build", "-c", "Release", "-v", "q", "-nologo", os.path.join(REPO, "core/Teleop.Eval/Teleop.Eval.csproj"), "-o", d], check=True, stdout=subprocess.DEVNULL)
        self.eval, self.path = os.path.join(d, "Teleop.Eval.dll"), os.path.join(self.out, "plan.json")
        r = subprocess.run([sys.executable, "scan_chain_plan.py", os.path.abspath(self.a.scan), self.path, self.eval], cwd=HERE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        self.say(r.stdout.strip())
        if r.returncode:
            sys.exit("no plan of pushes")
        with open(self.path) as f:
            self.plan = once_each(json.load(f))
        with open(self.path, "w") as f:
            json.dump(self.plan, f)
        if not self.plan["pushes"]:
            sys.exit("no thing on this table can be pushed")

    def host(self, log, *args):
        with open(log, "a") as f:
            return subprocess.run(["bash", os.path.join(HERE, "scan_host.sh"), *args, "--folder", self.f], stdout=f, stderr=subprocess.STDOUT).returncode

    def late(self, folders, logs, done):
        """While a start takes too long: which of the two worlds waits, for how long, and in what."""
        wait = LATE_S
        while not done.wait(wait):
            wait = 20
            with open(logs + "/late-start.txt", "a") as f:
                f.write(f"==== {time.strftime('%H:%M:%S')}\n")
                for folder in folders:
                    f.write(f"-- {os.path.basename(folder)}\n")
                    log = folder + "/bridge.log"
                    if os.path.exists(log):
                        f.write(f"bridge.log: last written {time.time() - os.path.getmtime(log):.0f} s ago\n" + "".join(open(log, errors="replace").readlines()[-5:]))
                    for line in open(folder + "/pids").read().splitlines() if os.path.exists(folder + "/pids") else []:
                        f.write(line + "\n")
                        pid, waits = line.split()[1], {}
                        try:
                            for t in os.listdir(f"/proc/{pid}/task"):
                                w = open(f"/proc/{pid}/task/{t}/wchan").read() + " " + open(f"/proc/{pid}/task/{t}/stat").read().rsplit(")", 1)[1].split()[0]
                                waits[w] = waits.get(w, 0) + 1
                            f.write(f"   up {float(open('/proc/uptime').read().split()[0]) - int(open(f'/proc/{pid}/stat').read().rsplit(')', 1)[1].split()[19]) / os.sysconf('SC_CLK_TCK'):.0f} s; {waits}\n")
                        except (OSError, IndexError) as e:
                            f.write(f"   {e}\n")

    def run(self, live, network, seed, again=False):
        """Whether both worlds kept their pace; None when the run did not come to its end. A start that fails is tried once more."""
        name = f"{live}-{network.split('-')[0]}-{seed}" + ("-again" if again else "")
        ok, started = self.once(name, live, network, seed)
        if started:
            return ok
        os.rename(os.path.join(self.out, name), os.path.join(self.out, name + "-start-failed"))
        return self.once(name, live, network, seed)[0]

    def once(self, name, live, network, seed):
        out = os.path.join(self.out, name)
        logs = os.path.join(out, "logs")
        os.makedirs(logs)
        n = os.path.join(self.short, name.replace("-again", "a"))
        self.f, second = n, n + "-2"
        sessions = {"copy": n + "-s", "real": n + "-s2"}
        note = dict(scan=os.path.basename(self.a.scan), live=live, network=network, seed=seed, picture_delay_ms=DELAY_MS[network], quiet_s=self.a.quiet,
                    began=time.strftime("%Y-%m-%dT%H:%M:%S%z"), load=os.getloadavg(), cores=os.cpu_count())
        began, drove, rc = time.monotonic(), None, None
        up = threading.Event()
        threading.Thread(target=self.late, args=((n, second + "/host"), logs, up), daemon=True).start()
        try:
            rc = self.host(logs + "/scan_host.txt", "start", os.path.abspath(self.a.scan), "--live", "robot", "--beside", "twin", "--set", self.a.set, "--seed", str(seed),
                           *(["--description", self.a.description] if self.a.description else []), "--picture-delay-ms", str(DELAY_MS[network]), "--live-from", self.a.live_from,
                           "--sessions", sessions["copy"], "--build", self.short + "/b1", "--port-base", str(self.a.port_base), "--second-folder", second,
                           "--second-sessions", sessions["real"], "--second-build", self.short + "/b2", *(["--corrector", "none"] if live == "off" else []))
            up.set()
            note.update(start_exit=rc, start_s=round(time.monotonic() - began, 1))
            if rc == 0:
                moves, passed = moves_by_hand(second, {t["id"]: t["name"] for t in self.plan["things"]}, self.plan, self.a.live_from + "/calib.json", seed)
                with open(out + "/plan.json", "w") as f:
                    json.dump({**self.plan, "by_hand": moves, "by_hand_passed_over": passed}, f)
                for s in sessions.values():
                    os.makedirs(s + "/one")
                    with open(s + "/.new", "w") as f:
                        f.write(s + "/one")
                    os.rename(s + "/.new", s + "/.active")
                time.sleep(3)
                bridges = {"copy": n + "/bridge.log", "real": second + "/host/bridge.log"}
                frm = {k: os.path.getsize(p) for k, p in bridges.items()}
                b = self.a.port_base
                with open(logs + "/drive.txt", "w") as f:
                    drove = subprocess.run(["dotnet", self.eval, "beside-drive", "--robot", f"127.0.0.1:{b + 102}", "--copy", f"127.0.0.1:{b + 2}", "--plan", out + "/plan.json", "--out", out + "/drive",
                                            "--robot-network", network, "--copy-network", "none", "--seed", str(seed), "--quiet", str(self.a.quiet), "--wait", "60"],
                                           cwd=REPO, stdout=f, stderr=subprocess.STDOUT).returncode
                note.update(drive_exit=drove, pace={k: round(paces(p, frm[k], os.path.getsize(p)), 4) for k, p in bridges.items()},
                            pace_windows={k: pace_windows(p, frm[k], os.path.getsize(p)) for k, p in bridges.items()}, load_after=os.getloadavg())
                self.host(logs + "/scan_host.txt", "status")
                for s in sessions.values():
                    if os.path.exists(s + "/.active"):
                        os.remove(s + "/.active")
                time.sleep(2)
        finally:
            up.set()
            note["stop_exit"] = self.host(logs + "/scan_host.txt", "stop")
            for k, s in sessions.items():
                if os.path.isdir(s + "/one"):
                    shutil.copytree(s + "/one", os.path.join(out, k))
            for k, f in (("copy", "copy"), ("real", "robot")):            # what each host sent the headset, for a film
                if os.path.exists(f"{out}/drive/received-{f}.txt") and os.path.isdir(f"{out}/{k}"):
                    os.rename(f"{out}/drive/received-{f}.txt", f"{out}/{k}/received.txt")
            for p in ("bridge.log", "host.log", "live.log", "live.run.log", "live-starts.jsonl"):
                if os.path.exists(f"{n}/{p}"):
                    shutil.copy(f"{n}/{p}", f"{logs}/copy-{p}")
            for p in ("cameras.log", "pictures.jsonl", "host/bridge.log", "host/host.log"):
                if os.path.exists(f"{second}/{p}"):
                    shutil.copy(f"{second}/{p}", f"{logs}/real-{os.path.basename(p)}")
            if os.path.exists(second + "/table.json"):
                shutil.copy(second + "/table.json", out + "/table.json")
            pace = note.get("pace", {})
            note["slow"] = not all(v >= PACE for v in pace.values()) if pace else True
            with open(out + "/run.json", "w") as f:
                json.dump(note, f, indent=1)
            for x in (n, second, *sessions.values()):
                subprocess.run(["find", x, "-delete"], stderr=subprocess.DEVNULL)
        self.say(f"{'done' if drove is not None else 'FAILED'} | {name} | start {note.get('start_s')} s, exit {note.get('start_exit')} | drive exit {drove} | pace {note.get('pace')}{' SLOW' if note['slow'] else ''} "
                 f"| load {note['load'][0]:.0f}, then {note.get('load_after', [float('nan')])[0]:.0f} | {time.monotonic() - began:.0f} s in all")
        return None if drove is None else not note["slow"], rc == 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scan"), ap.add_argument("--set", required=True), ap.add_argument("--live-from", required=True), ap.add_argument("--out", required=True)
    ap.add_argument("--description"), ap.add_argument("--quiet", type=float, default=20), ap.add_argument("--port-base", type=int, default=6300)
    net = "150ms-20j-0.5loss"
    ap.add_argument("--runs", default=f"on:lan:1,on:{net}:1,off:lan:1,off:{net}:1,on:lan:2,on:{net}:2")
    a = ap.parse_args()
    runs, t = runs_of(a.runs), Table(a)
    try:
        t.prepare()
        kept = [(r, t.run(*r)) for r in runs]
        kept += [(r, t.run(*r, again=True)) for r, ok in kept if ok is False]
    finally:
        subprocess.run(["find", t.short, "-delete"], stderr=subprocess.DEVNULL)
    return 1 if any(ok is None for _, ok in kept) else 0


if __name__ == "__main__":
    sys.exit(main())
