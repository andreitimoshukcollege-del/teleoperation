"""The depth-rate study's two readers (robot/femto/rate-study.sh; docs/adr/0040 amendment 5; the rescan swarm's study).

    python3 robot/femto/rate_study_analysis.py summary --list <rate-study-*.txt> [--json <file>]
    python3 robot/femto/rate_study_analysis.py summary <recording>... [--json <file>]
    python robot/femto/rate_study_analysis.py analyse --list <file> --calib <calib.json> --out <dir>
            [--code <dir holding teleop_recon>] [--python <exe>] [--cells n15,n30s2,...] [--repeats 2]
            [--five-cells n15,...] [--colour nearest] [--tol 0.012] [--json <file>] [-- <extra build arguments>]

The list file has one line per run, `<fps> <recording folder>` (rate-study.sh writes it; `<fps> MISSING <label>` for a
run that pulled nothing is skipped).

`summary` (standard library; runs on the PC right after the study): per recording, the health of the capture:
  frames delivered and written, queue drops, SDK index gaps, gaps in the device stamps (an interval over 1.5 frame
  periods), the achieved rate, writer failures; CPU from cpu.log (whole Jetson, the recorder) and from top.log (the
  recorder's peak); temperatures (tegrastats' sensors, the cameras' own first/last), RAM, the smallest available
  memory (free.log); kernel messages during the run that name USB, resets, over-current, throttling or errors
  (dmesg.log, only lines stamped after the monitor started); the monitor pull's time. A run is `ok` when nothing was
  dropped or missed, no stamp gap, no writer failure, no such kernel line and the Jetson's CPU stayed under 90 %.

`analyse` (the recon environment, on the GPU machine): the accuracy of short stills at each rate against the 5 fps
reference of the same scene:
  - the first 5 fps run's full still is built as `ref`; every later 5 fps run's full still (the drift control, `ctl<i>`)
    must pass the gates against it, or the study is inconclusive (the scene or a camera moved): exit 3;
  - from each run, cells of N frames at stride k (`--cells`, default below; still_variants specs) are cut twice,
    `--repeats 2`: from the start and ending at the last frame, with each depth frame's nearest colour (what a femtod
    still writes), built and evaluated against the full 5 fps reference recording by still_grid, judged by its gates
    (same part choices, every object's IoU within --tol of ref's, nothing missing or spurious). At 5 fps the
    accuracy follows the number of frames the TSDF fuses (every frame of the still), not the median's 60-frame cap or
    the split rule (the study's split experiment: median of all frames or of half gives the same IoU), so the 30 fps
    cells n62 / n70 / n120 (2.1 / 2.3 / 4 s) fuse as many frames as 5 fps n62 / n70 / n120 do; whether they are worth as
    much depends on the noise's autocorrelation at 33 ms, which is why the cells also stride 2, 3 and 6;
  - the temporal noise of each rate (depth_noise: per-pixel sd, autocorrelation at 1, 2, 3, 5, 10, 15, 30 frames, i.e.
    33 ms upward at 30 fps; the variance ratio of n-frame means, 1.0 = white);
  - the motion check's floor at each rate (motion_check over the whole still: per camera the scores' p50 / p99 / max,
    the false moves at MOTION_MEAN_MM / MOTION_CHANGED_FRAC, whether the worst score stays MOTION_MARGIN under both,
    and how many 4 s ring windows a false move would break): the 5 fps thresholds' transfer to 15 and 30 fps;
  - the decision: per rate, the shortest time span (N - 1) * k / fps + 1 / fps whose every repeat passes; across rates,
    the healthy rate (summary's `ok`) with the shortest passing span; a tie within 0.5 s goes to the lower rate (less
    load, fewer frames to copy). No passing cell at any healthy rate: exit 3.
Results land in <out>/variants/, <out>/grid/ (one still_grid result per build) and <out>/decision.json.
"""
import argparse
import csv
import json
import os
import re
import sys
from datetime import datetime, timezone

DEFAULT_CELLS = "n15,n20,n30,n62,n70,n120,n20s2,n30s2,n60s2,n70s2,n30s3,n70s3,n30s6"
FIVE_FPS_CELLS = "n15,n20,n30,n50,n70"
KERNEL_RE = re.compile(r"usb|xhci|over-?current|reset|disconnect|error|fail|uvc|orbbec|throttl|oom", re.I)
CPU_MAX_OK = 90.0
TIE_S = 0.5
MOTION_MEAN_MM = 3.0          # the thresholds the 12-15 recordings gave (motion_study.py; ~/work/rescan-swarm/defaults.md)
MOTION_CHANGED_FRAC = 0.005
MOTION_MARGIN = 1.25          # a still scene's worst score must stay this far under each threshold


# ---------------------------------------------------------------- summary (standard library)

def read_list(path):
    runs = []
    for line in open(path, encoding="utf-8"):
        parts = line.split()
        if len(parts) >= 2 and parts[1] != "MISSING":
            runs.append((float(parts[0]), parts[1]))
    return runs


def _csv(path):
    if not os.path.exists(path):
        return []
    with open(path, encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def stamp_gaps(rows, fps):
    """Device stamps (us) of the written depth rows -> (achieved fps, gaps over 1.5 periods, max interval ms)."""
    t = [int(r["device_ts_us"]) for r in rows if r.get("file") and r.get("device_ts_us")]
    if len(t) < 2:
        return None, None, None
    d = [b - a for a, b in zip(t, t[1:])]
    period = 1e6 / fps
    gaps = sum(1 for x in d if x > 1.5 * period)
    return round((len(t) - 1) / ((t[-1] - t[0]) / 1e6), 3), gaps, round(max(d) / 1000, 1)


def parse_cpu_log(path):
    rows = _csv(path)
    if not rows:
        return None
    busy = [float(r["cpu_busy_pct"]) for r in rows]
    rec = [float(r["recorder_cpu_pct_one_core"]) for r in rows]
    disk = [float(r["disk_write_mb_s"]) for r in rows]
    return dict(samples=len(rows), busy_mean=round(sum(busy) / len(busy), 1), busy_max=max(busy),
                recorder_mean=round(sum(rec) / len(rec), 1), recorder_max=max(rec),
                disk_mb_s_mean=round(sum(disk) / len(disk), 2), free_gb_min=min(float(r["free_gb"]) for r in rows))


TEMP_RE = re.compile(r"\b([A-Za-z_][A-Za-z0-9_]*)@(-?\d+(?:\.\d+)?)C\b")


def parse_tegrastats(path):
    """tegrastats lines -> per-sensor max/mean temperature, mean and max CPU load per core, max RAM used, VDD_IN."""
    if not os.path.exists(path):
        return None
    temps, cpu_mean, cpu_max, ram, power, n = {}, [], [], [], [], 0
    for line in open(path, encoding="utf-8", errors="replace"):
        if "RAM" not in line:
            continue
        n += 1
        for k, v in TEMP_RE.findall(line):
            temps.setdefault(k.lower(), []).append(float(v))
        m = re.search(r"CPU \[([^\]]*)\]", line)
        if m:
            loads = [int(x) for x in re.findall(r"(\d+)%", m.group(1))]
            if loads:
                cpu_mean.append(sum(loads) / len(loads))
                cpu_max.append(max(loads))
        m = re.search(r"RAM (\d+)/(\d+)MB", line)
        if m:
            ram.append((int(m.group(1)), int(m.group(2))))
        m = re.search(r"VDD_IN (\d+)mW", line)
        if m:
            power.append(int(m.group(1)))
    if not n:
        txt = open(path, encoding="utf-8", errors="replace").read().strip()
        return dict(samples=0, note=txt[:120])
    return dict(samples=n,
                temps_c={k: dict(max=max(v), mean=round(sum(v) / len(v), 1)) for k, v in sorted(temps.items())},
                cpu_mean_pct=round(sum(cpu_mean) / len(cpu_mean), 1) if cpu_mean else None,
                cpu_core_max_pct=max(cpu_max) if cpu_max else None,
                ram_used_max_mb=max(r[0] for r in ram) if ram else None, ram_total_mb=ram[0][1] if ram else None,
                vdd_in_max_mw=max(power) if power else None)


def _iso(s):
    s = s.strip().replace(",", ".")
    if s.endswith("Z"):
        s = s[:-1] + "+00:00"
    try:
        return datetime.fromisoformat(s)
    except ValueError:
        return None


def parse_dmesg(path, since=None, keep=12):
    """Kernel lines matching KERNEL_RE stamped after `since` (aware datetime; unstamped lines count when since is None)."""
    if not os.path.exists(path):
        return None
    hits, total = [], 0
    for line in open(path, encoding="utf-8", errors="replace"):
        line = line.rstrip("\n")
        if not line:
            continue
        t = _iso(line.split(" ", 1)[0]) if line[:4].isdigit() else None
        if since is not None and (t is None or t < since):
            continue
        total += 1
        if KERNEL_RE.search(line):
            hits.append(line)
    return dict(lines=total, matching=len(hits), first=hits[:keep])


def monitor_start(mon_dir):
    p = os.path.join(mon_dir, "monitor.log")
    if not os.path.exists(p):
        return None
    m = re.search(r"monitor started ([0-9T:+-]+Z?)", open(p, encoding="utf-8").read())
    return _iso(m.group(1)) if m else None


def parse_free(path):
    if not os.path.exists(path):
        return None
    avail = [int(line.split()[-1]) for line in open(path, encoding="utf-8") if line.startswith("Mem:")]
    return dict(samples=len(avail), available_min_mb=min(avail)) if avail else None


def parse_top(path, name="femto_record"):
    if not os.path.exists(path):
        return None
    cpu = []
    for line in open(path, encoding="utf-8", errors="replace"):
        f = line.split()
        if len(f) >= 12 and name in f[-1]:
            try:
                cpu.append(float(f[8].replace(",", ".")))
            except ValueError:
                pass
    return dict(samples=len(cpu), recorder_max_pct=max(cpu) if cpu else None,
                recorder_mean_pct=round(sum(cpu) / len(cpu), 1) if cpu else None)


def recording_health(d, fps=None):
    summ = {}
    sp = os.path.join(d, "summary.json")
    if os.path.exists(sp):
        summ = json.load(open(sp))
    fps = float(fps or summ.get("fps") or 5)
    out = dict(recording=d, fps=fps, depth_mode=summ.get("depth_mode"), stopped_early=summ.get("stopped_early"),
               writer_failures=summ.get("writer_failures"), writer_max_queue=summ.get("writer_max_queue"),
               cameras={}, issues=[])
    if not summ:
        out["issues"].append("no summary.json (the recorder did not finish)")
    for cam, c in sorted(summ.get("cameras", {}).items()):
        st = c.get("streams", {})
        dep, col = st.get("depth", {}), st.get("color", {})
        rows = _csv(os.path.join(d, cam, "index_depth.csv"))
        achieved, gaps, max_ms = stamp_gaps(rows, fps)
        cam_out = dict(depth_delivered=dep.get("delivered"), depth_written=dep.get("written"),
                       depth_queue_drops=dep.get("queue_drops"), depth_index_gaps=dep.get("index_gaps"),
                       depth_missed=dep.get("missed_frames"), colour_written=col.get("written"),
                       colour_queue_drops=col.get("queue_drops"), colour_index_gaps=col.get("index_gaps"),
                       achieved_fps=achieved, stamp_gaps=gaps, max_interval_ms=max_ms,
                       temperature_first=c.get("temperature_first"), temperature_last=c.get("temperature_last"))
        out["cameras"][cam] = cam_out
        for k in ("depth_queue_drops", "depth_index_gaps", "depth_missed", "colour_queue_drops", "colour_index_gaps",
                  "stamp_gaps"):
            if cam_out[k]:
                out["issues"].append(f"{cam}: {k} {cam_out[k]}")
    if out["writer_failures"]:
        out["issues"].append(f"writer failures {out['writer_failures']}")
    if out["stopped_early"]:
        out["issues"].append("stopped early")
    out["cpu_log"] = parse_cpu_log(os.path.join(d, "cpu.log"))
    if out["cpu_log"] and out["cpu_log"]["busy_max"] >= CPU_MAX_OK:
        out["issues"].append(f"CPU busy peaked at {out['cpu_log']['busy_max']} %")
    mon = os.path.join(d, "monitor")
    since = monitor_start(mon)
    out["tegrastats"] = parse_tegrastats(os.path.join(mon, "tegrastats.log"))
    out["dmesg"] = parse_dmesg(os.path.join(mon, "dmesg.log"), since)
    if out["dmesg"] and out["dmesg"]["matching"]:
        out["issues"].append(f"{out['dmesg']['matching']} kernel lines about USB/resets/errors")
    out["free"] = parse_free(os.path.join(mon, "free.log"))
    out["top"] = parse_top(os.path.join(mon, "top.log"))
    pt = os.path.join(mon, "pull.txt")
    out["monitor_pull"] = open(pt, encoding="utf-8").read().strip() if os.path.exists(pt) else None
    if not os.path.isdir(mon):
        out["issues"].append("no monitor/ folder")
    out["ok"] = not out["issues"]
    return out


def summary_markdown(rows):
    lines = ["| run | fps | depth written L/R | drops | index gaps | stamp gaps | achieved fps | CPU mean/max % | "
             "recorder % (top max) | hottest sensor C | kernel lines | ok |", "|" + "---|" * 12]
    for r in rows:
        cams = r["cameras"]
        def both(k):
            return "/".join(str(cams[c].get(k)) for c in sorted(cams)) or "-"
        drops = sum((c.get("depth_queue_drops") or 0) + (c.get("colour_queue_drops") or 0) for c in cams.values())
        cpu = r.get("cpu_log") or {}
        ts = r.get("tegrastats") or {}
        hot = max(((k, v["max"]) for k, v in (ts.get("temps_c") or {}).items()), key=lambda kv: kv[1], default=None)
        top = (r.get("top") or {}).get("recorder_max_pct")
        km = (r.get("dmesg") or {}).get("matching")
        lines.append(f"| {os.path.basename(r['recording'].rstrip('/'))} | {r['fps']:g} | {both('depth_written')} | {drops} | "
                     f"{both('depth_index_gaps')} | {both('stamp_gaps')} | {both('achieved_fps')} | "
                     f"{cpu.get('busy_mean', '-')}/{cpu.get('busy_max', '-')} | {cpu.get('recorder_mean', '-')} ({top}) | "
                     f"{f'{hot[0]} {hot[1]}' if hot else '-'} | {km if km is not None else '-'} | "
                     f"{'yes' if r['ok'] else 'NO: ' + '; '.join(r['issues'])} |")
    return "\n".join(lines)


# ---------------------------------------------------------------- analyse (recon environment)

SPEC_RE = re.compile(r"^n(\d+)(?:s(\d+))?$")


def cell_span_s(spec, fps):
    m = SPEC_RE.match(spec)
    n, k = int(m.group(1)), int(m.group(2) or 1)
    return round(((n - 1) * k + 1) / fps, 3)


def fits(spec, frames):
    m = SPEC_RE.match(spec)
    n, k = int(m.group(1)), int(m.group(2) or 1)
    return (n - 1) * k + 1 <= frames


def parse_result_name(name):
    """`f30-n60s2-a` -> (30.0, 'n60s2', 'a'); `ref`, `ctl2` -> None."""
    m = re.match(r"^f(\d+(?:\.\d+)?)r(\d+)-(n\d+(?:s\d+)?)-([a-z])$", name)
    return (float(m.group(1)), int(m.group(2)), m.group(3), m.group(4)) if m else None


def decide(rep, health, tol_s=TIE_S):
    """rep: still_grid.table's per-result report; health: {run index: summary ok}. -> decision dict."""
    ctl = {n: r["judge"]["ok"] for n, r in rep.items() if n.startswith("ctl")}
    cells = {}
    for name, r in rep.items():
        p = parse_result_name(name)
        if not p:
            continue
        fps, run, spec, _ = p
        c = cells.setdefault((fps, run, spec), dict(fps=fps, run=run, spec=spec, span_s=cell_span_s(spec, fps),
                                                    repeats=0, passed=0, fails=[]))
        c["repeats"] += 1
        c["passed"] += int(r["judge"]["ok"])
        c["fails"] += r["judge"]["fails"]
    for c in cells.values():
        c["ok"] = c["repeats"] > 0 and c["passed"] == c["repeats"]
    per_rate = {}
    for c in cells.values():
        key = c["fps"]
        if not health.get(c["run"], False) or not c["ok"]:
            continue
        b = per_rate.get(key)
        frames = int(SPEC_RE.match(c["spec"]).group(1))
        if b is None or (c["span_s"], frames) < (b["span_s"], int(SPEC_RE.match(b["spec"]).group(1))):
            per_rate[key] = c
    out = dict(control=ctl, cells=sorted(cells.values(), key=lambda c: (c["fps"], c["run"], c["span_s"], c["spec"])),
               best_per_rate={f"{k:g}": v for k, v in sorted(per_rate.items())})
    if not ctl or not all(ctl.values()):
        out.update(verdict="inconclusive", reason="no drift control" if not ctl else
                   "the 5 fps control did not pass against the reference: the scene or a camera moved between runs")
        return out
    if not per_rate:
        out.update(verdict="inconclusive", reason="no cell passed at any healthy rate")
        return out
    fastest = min(per_rate.values(), key=lambda c: c["span_s"])
    pick = min((c for c in per_rate.values() if c["span_s"] <= fastest["span_s"] + tol_s), key=lambda c: c["fps"])
    m = SPEC_RE.match(pick["spec"])
    out.update(verdict="decided", depth_fps=pick["fps"], frames=int(m.group(1)), stride=int(m.group(2) or 1),
               span_s=pick["span_s"], reason=f"shortest passing span at a healthy rate ({fastest['fps']:g} fps: "
               f"{fastest['spec']}, {fastest['span_s']} s); ties within {tol_s} s go to the lower rate")
    return out


def motion_floor(per_cam, t_mean=MOTION_MEAN_MM, t_frac=MOTION_CHANGED_FRAC, margin=MOTION_MARGIN, ring=None):
    """per_cam: {camera: series() scores} of a still scene. -> per camera the score distribution, the false moves at
    the thresholds, and whether the worst score keeps `margin` under both thresholds; `ring` frames (a femtod ring's
    length at this rate) also counts how many of the ring-long windows ending at each frame would not qualify on the
    per-frame rule."""
    out, ok = {}, True
    for cam, sc in sorted(per_cam.items()):
        sc = [x for x in sc if x["mean_mm"] is not None]
        if not sc:
            out[cam] = dict(pairs=0)
            ok = False
            continue
        mm = sorted(x["mean_mm"] for x in sc)
        cf = sorted(x["changed_frac"] for x in sc)
        q = lambda v, p: v[min(len(v) - 1, int(round(p * (len(v) - 1))))]
        false = sum(1 for x in sc if x["mean_mm"] > t_mean or x["changed_frac"] > t_frac)
        held = mm[-1] * margin <= t_mean and cf[-1] * margin <= t_frac
        ok = ok and held
        r = dict(pairs=len(sc), mean_mm_p50=round(q(mm, 0.5), 3), mean_mm_p99=round(q(mm, 0.99), 3),
                 mean_mm_max=round(mm[-1], 3), changed_frac_p50=round(q(cf, 0.5), 5),
                 changed_frac_p99=round(q(cf, 0.99), 5), changed_frac_max=round(cf[-1], 5), false_moves=false,
                 margin_held=held)
        if ring:
            flags = [x["mean_mm"] > t_mean or x["changed_frac"] > t_frac for x in sc]
            win = [any(flags[max(0, e - ring + 1):e + 1]) for e in range(ring - 1, len(flags))]
            r["ring_windows_broken"] = f"{sum(win)}/{len(win)}"
        out[cam] = r
    return dict(cameras=out, thresholds=dict(mean_mm=t_mean, changed_frac=t_frac, margin=margin), ok=ok)


def analyse(runs, calib, out, code=None, python=sys.executable, cells=DEFAULT_CELLS, repeats=2, colour="nearest",
            tol=0.012, extra=(), health=None, five_cells=FIVE_FPS_CELLS, log=print):
    here = os.path.dirname(os.path.abspath(__file__))
    sys.path.insert(0, here)
    import still_grid
    import still_variants
    import depth_noise
    five = [i for i, (f, _) in enumerate(runs) if f == 5]
    if not five:
        raise SystemExit("no 5 fps run in the list: there is no reference")
    ref_i = five[0]
    ref_rec = runs[ref_i][1]
    vroot, groot = os.path.join(out, "variants"), os.path.join(out, "grid")
    os.makedirs(vroot, exist_ok=True)
    os.makedirs(groot, exist_ok=True)

    def variant(rec, spec, name, clip=False):
        d = os.path.join(vroot, name)
        if os.path.exists(os.path.join(d, "variant.json")):
            return d
        return still_variants.make_variant(rec, vroot, spec, colour=colour, name=name, clip=clip)

    todo = [variant(ref_rec, "n100", "ref", clip=True)]
    for j, i in enumerate(five[1:], 1):
        todo.append(variant(runs[i][1], "n100", f"ctl{j}", clip=True))
    for i, (fps, rec) in enumerate(runs):
        frames = min(len([r for r in _csv(os.path.join(rec, cam, "index_depth.csv")) if r.get("file")])
                     for cam in still_variants.cameras(rec))
        specs = five_cells if fps == 5 else cells
        for spec in specs.split(","):
            if not fits(spec, frames):
                continue
            tags = [("a", spec), ("b", spec + "@end")][:repeats]
            for tag, full in tags:
                todo.append(variant(rec, full, f"f{fps:g}r{i}-{spec}-{tag}"))
    still_grid.run(todo, groot, ref_rec, calib, code=code, python=python, extra=extra, log=log)
    ref, rep = still_grid.table(groot, "ref", tol)
    noise = {}
    for i, (fps, rec) in enumerate(runs):
        noise[f"r{i}-f{fps:g}"] = [depth_noise.camera(rec, cam, last=min(300, int(20 * fps)),
                                                      lags=(1, 2, 3, 5, 10, 15, 30), ns=(2, 3, 5, 10, 20, 30))
                                   for cam in still_variants.cameras(rec)]
    import motion_check
    motion = {}
    for i, (fps, rec) in enumerate(runs):
        sc = motion_check.score_recording(rec, fps=fps)
        motion[f"r{i}-f{fps:g}"] = motion_floor({cam: v[1] for cam, v in sc.items()}, ring=int(round(4 * fps)))
    if health is None:
        health = {i: recording_health(rec, fps)["ok"] for i, (fps, rec) in enumerate(runs)}
    dec = decide(rep, health)
    dec["noise"] = noise
    dec["motion"] = motion
    dec["health"] = {str(k): v for k, v in health.items()}
    dec["table_md"] = still_grid.markdown(ref, rep)
    json.dump(dec, open(os.path.join(out, "decision.json"), "w"), indent=1, default=str)
    return dec


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    extra = []
    if "--" in argv:
        k = argv.index("--")
        argv, extra = argv[:k], argv[k + 1:]
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("summary")
    s.add_argument("recordings", nargs="*")
    s.add_argument("--list")
    s.add_argument("--json")
    a = sub.add_parser("analyse")
    a.add_argument("--list", required=True)
    a.add_argument("--calib", required=True)
    a.add_argument("--out", required=True)
    a.add_argument("--code")
    a.add_argument("--python", default=sys.executable)
    a.add_argument("--cells", default=DEFAULT_CELLS)
    a.add_argument("--five-cells", default=FIVE_FPS_CELLS, help="the cells cut from the 5 fps runs")
    a.add_argument("--repeats", type=int, default=2, choices=(1, 2))
    a.add_argument("--colour", default="nearest")
    a.add_argument("--tol", type=float, default=0.012)
    a.add_argument("--json")
    a.add_argument("--ignore-health", action="store_true",
                   help="count every run healthy (an older recording with no monitor/; recorded in the decision)")
    args = ap.parse_args(argv)
    if args.cmd == "summary":
        runs = read_list(args.list) if args.list else [(None, r) for r in args.recordings]
        if not runs:
            ap.error("give recordings or --list")
        rows = [recording_health(rec, fps) for fps, rec in runs]
        print(summary_markdown(rows))
        for r in rows:
            for line in (r.get("dmesg") or {}).get("first", []):
                print(f"  kernel [{os.path.basename(r['recording'].rstrip('/'))}]: {line}")
        if args.json:
            json.dump(rows, open(args.json, "w"), indent=1, default=str)
        return 0 if all(r["ok"] for r in rows) else 1
    runs = read_list(args.list)
    dec = analyse(runs, args.calib, args.out, code=args.code, python=args.python, cells=args.cells,
                  repeats=args.repeats, colour=args.colour, tol=args.tol, extra=extra,
                  five_cells=args.five_cells,
                  health={i: True for i in range(len(runs))} if args.ignore_health else None)
    dec["health_ignored"] = bool(args.ignore_health)
    print(dec["table_md"])
    for k, m in dec["motion"].items():
        print(f"motion floor {k}: {'held' if m['ok'] else 'NOT held'}: " + json.dumps(m["cameras"]))
    print(json.dumps({k: dec[k] for k in ("verdict", "reason", "depth_fps", "frames", "stride", "span_s",
                                          "best_per_rate", "control") if k in dec}, indent=1, default=str))
    if args.json:
        json.dump(dec, open(args.json, "w"), indent=1, default=str)
    return 0 if dec["verdict"] == "decided" else 3


if __name__ == "__main__":
    sys.exit(main())
