"""Build and score short stills against a full one: the frames x stride x rate grid (docs/adr/0040 amendment 5,
item 2), judged by the swarm's accuracy gates.

    python3 robot/femto/still_grid.py run --variants <dir>... --out <root> --reference <full recording> --calib <file>
            [--code <dir holding teleop_recon>] [--python <exe>] [--tag r1] [-- <extra build arguments>]
    python3 robot/femto/still_grid.py table --out <root> --ref <result name> [--json <file>] [--tol 0.012]

`run` builds each variant the way recon-run.sh's re-scan does (`python -m teleop_recon build --recording <variant>
--calib <calib> --out scan.tscan --debug-dir debug` plus the extra arguments), timed by /usr/bin/time -v, then
evaluates the scan against the FULL reference recording (`teleop_recon evaluate --recording <reference>`), never
against its own frames. Results land in `<out>/<variant name>[.<tag>]/` (build.log, build.time, debug/, eval/); a
result folder that already holds eval/metrics.json is skipped, so a run can be resumed.

`table` reads every result under --out and compares each with the result named --ref:
- objects are matched to the reference's by their seed footprint and height (both within a factor of 2, nearest in
  log ratio); an unmatched one is spurious, a reference object with no match is missing;
- part choice: the kept geometry (shape / measured / hull) and, for a fitted shape, its kind (lay, sq, cyl, box);
- per object, the evaluation's min IoU against the full still;
- the gates (the swarm SPEC): same part choices, every object's IoU within --tol of the reference's or better, nothing
  missing and nothing spurious.
Standard library only; the build itself runs in the recon environment.
"""
import argparse
import glob
import json
import math
import os
import re
import subprocess
import sys
import time


def run(variants, out, reference, calib, code=None, python=sys.executable, tag=None, extra=(), log=print):
    env = dict(os.environ, PYTHONUNBUFFERED="1")
    if code:
        env["PYTHONPATH"] = code + (os.pathsep + env["PYTHONPATH"] if env.get("PYTHONPATH") else "")
    done = []
    for v in variants:
        v = os.path.abspath(v.rstrip("/"))
        name = os.path.basename(v) + (f".{tag}" if tag else "")
        d = os.path.join(out, name)
        if os.path.exists(os.path.join(d, "eval", "metrics.json")):
            log(f"{name}: done already")
            done.append(d)
            continue
        os.makedirs(d, exist_ok=True)
        scan = os.path.join(d, "scan.tscan")
        build = ["/usr/bin/time", "-v", "-o", os.path.join(d, "build.time"), python, "-m", "teleop_recon", "build",
                 "--recording", v, "--calib", calib, "--out", scan, "--debug-dir", os.path.join(d, "debug")] + list(extra)
        t0 = time.time()
        with open(os.path.join(d, "build.log"), "w") as f:
            rc = subprocess.call(build, stdout=f, stderr=subprocess.STDOUT, env=env)
        tb = time.time() - t0
        if rc != 0:
            log(f"{name}: build failed rc={rc} ({tb:.1f} s), see {d}/build.log")
            continue
        ev = [python, "-m", "teleop_recon", "evaluate", "--scan", scan, "--recording", reference, "--calib", calib,
              "--out", os.path.join(d, "eval")]
        t1 = time.time()
        with open(os.path.join(d, "eval.log"), "w") as f:
            rc = subprocess.call(ev, stdout=f, stderr=subprocess.STDOUT, env=env)
        log(f"{name}: build {tb:.1f} s, evaluate {time.time() - t1:.1f} s, rc={rc}")
        json.dump(dict(variant=v, tag=tag, build_cmd=build, eval_cmd=ev, wall_build_s=round(tb, 2)),
                  open(os.path.join(d, "run.json"), "w"), indent=1)
        done.append(d)
    return done


def shape_kind(o):
    s = o.get("shape") or ""
    return s.split()[0] if s else None


def load_result(d):
    """One result folder -> dict(name, build_s, objects=[...]) or None when it is incomplete."""
    bp, mp = os.path.join(d, "debug", "build_summary.json"), os.path.join(d, "eval", "metrics.json")
    if not (os.path.exists(bp) and os.path.exists(mp)):
        return None
    b, m = json.load(open(bp)), json.load(open(mp))
    ious = {k: v.get("min_iou") for k, v in m.get("objects", {}).items()}
    objs = []
    for o in b["scores"]["objects"]:
        objs.append(dict(name=o["name"], id=o.get("id"), keep=o.get("keep"), kind=shape_kind(o),
                         fp=o.get("seed_footprint_cm2"), h=o.get("seed_height_cm"), iou=ious.get(o["name"]),
                         why=o.get("why")))
    log = open(os.path.join(d, "build.log")).read() if os.path.exists(os.path.join(d, "build.log")) else ""
    frames = re.findall(r"/(\w+): (\d+) depth, (\d+) colour", log)
    heldout = re.findall(r"\[(object_\d+)\] held-out: (.*)", log)
    wall = None
    tp = os.path.join(d, "build.time")
    if os.path.exists(tp):
        mt = re.search(r"Elapsed.*: (\S+)", open(tp).read())
        if mt:
            parts = [float(x) for x in mt.group(1).split(":")]
            wall = round(sum(p * 60 ** i for i, p in enumerate(reversed(parts))), 1)
    return dict(name=os.path.basename(d), build_s=b.get("recon_scan_build_s"), wall_s=wall,
                stages=b.get("stages_s"), objects=objs, frames=frames, heldout_lines=len(heldout),
                unscored=list(m.get("summary", {}).get("unscored", {}) or {}))


def _dist(a, b):
    if not (a["fp"] and b["fp"] and a["h"] and b["h"]):
        return math.inf
    da, dh = abs(math.log(a["fp"] / b["fp"])), abs(math.log(a["h"] / b["h"]))
    return math.inf if max(da, dh) > math.log(2) else da + dh


def match(ref_objs, objs):
    """{ref index: obj index} by greedy nearest seed footprint and height; unmatched indices are left out."""
    pairs = sorted((_dist(r, o), i, j) for i, r in enumerate(ref_objs) for j, o in enumerate(objs))
    out, used = {}, set()
    for d, i, j in pairs:
        if d == math.inf or i in out or j in used:
            continue
        out[i] = j
        used.add(j)
    return out


def judge(ref, res, tol=0.012):
    """Per reference object: (keep, kind, iou, delta) for res; plus gate verdicts."""
    m = match(ref["objects"], res["objects"])
    rows, fails = [], []
    for i, r in enumerate(ref["objects"]):
        if i not in m:
            rows.append(dict(ref=r["name"], missing=True))
            fails.append(f"{r['name']} missing")
            continue
        o = res["objects"][m[i]]
        same = (o["keep"], o["kind"]) == (r["keep"], r["kind"])
        delta = None if o["iou"] is None or r["iou"] is None else round(o["iou"] - r["iou"], 4)
        rows.append(dict(ref=r["name"], name=o["name"], keep=o["keep"], kind=o["kind"], iou=o["iou"], delta=delta,
                         same_part=same))
        if not same:
            fails.append(f"{r['name']}: {o['keep']}/{o['kind']} not {r['keep']}/{r['kind']}")
        if delta is None:
            fails.append(f"{r['name']}: unscored")
        elif delta < -tol:
            fails.append(f"{r['name']}: IoU {o['iou']:.3f} is {-delta:.3f} below the reference")
    spurious = [o["name"] for j, o in enumerate(res["objects"]) if j not in m.values()]
    fails += [f"spurious {s}" for s in spurious]
    return dict(rows=rows, spurious=spurious, fails=fails, ok=not fails)


def table(out, ref_name, tol=0.012):
    results = {}
    for d in sorted(glob.glob(os.path.join(out, "*"))):
        r = load_result(d)
        if r:
            results[r["name"]] = r
    if ref_name not in results:
        raise SystemExit(f"no complete result named {ref_name} under {out}")
    ref = results[ref_name]
    rep = {}
    for name, r in results.items():
        rep[name] = dict(result=r, judge=judge(ref, r, tol))
    return ref, rep


def markdown(ref, rep):
    names = [o["name"] for o in ref["objects"]]
    lines = ["| result | build s | " + " | ".join(names) + " | gates |", "|---" * (len(names) + 3) + "|"]
    for name, x in rep.items():
        cells = []
        for row in x["judge"]["rows"]:
            if row.get("missing"):
                cells.append("**missing**")
            else:
                mark = "" if row["same_part"] else "**"
                part = row["keep"] + (f"/{row['kind']}" if row["kind"] else "")
                iou = "-" if row["iou"] is None else f"{row['iou']:.3f}"
                d = "" if row["delta"] is None else f" ({row['delta']:+.3f})"
                cells.append(f"{mark}{part}{mark} {iou}{d}")
        g = "pass" if x["judge"]["ok"] else "FAIL: " + "; ".join(x["judge"]["fails"])
        lines.append(f"| {name} | {x['result']['build_s']} | " + " | ".join(cells) + f" | {g} |")
    return "\n".join(lines)


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    extra = []
    if "--" in argv:
        k = argv.index("--")
        argv, extra = argv[:k], argv[k + 1:]
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("--variants", nargs="+", required=True)
    r.add_argument("--out", required=True)
    r.add_argument("--reference", required=True)
    r.add_argument("--calib", required=True)
    r.add_argument("--code")
    r.add_argument("--python", default=sys.executable)
    r.add_argument("--tag")
    t = sub.add_parser("table")
    t.add_argument("--out", required=True)
    t.add_argument("--ref", required=True)
    t.add_argument("--tol", type=float, default=0.012)
    t.add_argument("--json")
    a = ap.parse_args(argv)
    if a.cmd == "run":
        os.makedirs(a.out, exist_ok=True)
        done = run(a.variants, a.out, os.path.abspath(a.reference), os.path.abspath(a.calib), a.code, a.python, a.tag,
                   extra)
        return 0 if len(done) == len(a.variants) else 1
    ref, rep = table(a.out, a.ref, a.tol)
    print(markdown(ref, rep))
    if a.json:
        json.dump(dict(ref=a.ref, tol=a.tol, results=rep), open(a.json, "w"), indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
