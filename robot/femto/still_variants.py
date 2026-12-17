"""Shorter stills cut from a longer femto-record recording, for the frames x stride x rate study (docs/adr/0040
amendment 5, item 2; docs/femtod-protocol.md section 2, `still frames= stride=`).

    python3 robot/femto/still_variants.py <recording> <out root> <spec>[,<spec>...] [--colour nearest|span|tail:<n>|all]

A spec is `n<N>[s<k>][o<first>][@<end>]`:
- `n30`: the first 30 depth frames; `n30s3`: 30 frames, every 3rd (frames 0, 3, ..., 87), so they span 30 * 3 frames
  of time, as `still frames=30 stride=3` would;
- `o<first>`: start at depth row <first> instead of 0 (`n30s1o27`: rows 27..56);
- `@end`: the window ends at the recording's last depth row instead of starting at row 0 (`n30s2@end`).
The copy is written to `<out root>/<spec>[-c<colour>]/`, with the femto-record layout the build reads unchanged.

Per camera it copies calibration.json, temperature.csv and the selected rows of index_depth.csv (and their PNGs). The
colour rows follow --colour:
- `nearest` (default): for each selected depth frame, the colour frame nearest in time (host clock), each colour frame
  at most once: what a femtod still writes ("N depth frames per camera, with each one's colour");
- `span`: every colour row inside the selected depth frames' time span (what a cold femto-record of that length
  would hold);
- `tail:<n>`: the recording's last n colour rows whatever the depth selection: a fixed, settled colour set, so that a
  comparison varies the depth alone;
- `all`: every colour row.
IR rows inside the depth span are kept (the build does not read IR). Top-level files (joints.txt, summary.json, logs)
are copied; summary.json gets the copy's counts and a "variant_of" record. Standard library only.
"""
import argparse
import bisect
import csv
import json
import os
import re
import shutil
import sys

SPEC = re.compile(r"^n(\d+)(?:s(\d+))?(?:o(\d+))?(@end)?$")


def parse_spec(spec):
    """(N, stride, first, at_end) from a spec string; ValueError on a bad one."""
    m = SPEC.match(spec)
    if not m:
        raise ValueError(f"bad spec {spec!r}: n<N>[s<k>][o<first>][@end]")
    n, k, o, end = int(m.group(1)), int(m.group(2) or 1), int(m.group(3) or 0), bool(m.group(4))
    if n < 1 or k < 1:
        raise ValueError(f"bad spec {spec!r}: N and stride are at least 1")
    if end and m.group(3):
        raise ValueError(f"bad spec {spec!r}: o<first> and @end exclude each other")
    return n, k, o, end


def select_rows(n_rows, n, stride, first=0, at_end=False, clip=False):
    """Row indices of the depth frames a spec takes from n_rows; ValueError when they do not fit, unless clip, which
    takes as many as fit (a camera that delivered a frame or two fewer than the other)."""
    if clip and not at_end:
        n = max(1, min(n, (n_rows - first - 1) // stride + 1))
    span = (n - 1) * stride + 1
    if at_end:
        first = n_rows - span
    if first < 0 or first + span > n_rows:
        raise ValueError(f"{n} frames at stride {stride} from row {first} need {first + span} rows, the recording has "
                         f"{n_rows}")
    return list(range(first, first + span, stride))


def colour_rows(depth_t, colour_t, policy):
    """Indices into colour_t (sorted host times) for the selected depth frames' times depth_t, by policy."""
    if not colour_t:
        return []
    if policy == "all":
        return list(range(len(colour_t)))
    if policy.startswith("tail:"):
        k = int(policy.split(":", 1)[1])
        return list(range(max(0, len(colour_t) - k), len(colour_t)))
    if policy == "span":
        lo, hi = min(depth_t), max(depth_t)
        return [i for i, t in enumerate(colour_t) if lo <= t <= hi]
    if policy == "nearest":
        out = []
        for t in depth_t:
            j = bisect.bisect_left(colour_t, t)
            cands = [c for c in (j - 1, j) if 0 <= c < len(colour_t)]
            best = min(cands, key=lambda c: abs(colour_t[c] - t))
            if best not in out:
                out.append(best)
        return sorted(out)
    raise ValueError(f"unknown colour policy {policy!r}")


def _read(path):
    with open(path, encoding="utf-8", newline="") as f:
        r = csv.DictReader(f)
        return list(r.fieldnames or []), list(r)


def _write(path, fields, rows):
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)


def cameras(rec):
    return [d for d in sorted(os.listdir(rec)) if os.path.exists(os.path.join(rec, d, "index_depth.csv"))]


def make_variant(rec, out_root, spec, colour="nearest", name=None, clip=False):
    """Write one variant; returns its folder."""
    n, k, first, at_end = parse_spec(spec)
    name = name or (spec.replace("@", "-") + ("" if colour == "nearest" else "-c" + colour.replace(":", "")))
    dst = os.path.join(out_root, name)
    if os.path.exists(dst):
        raise FileExistsError(dst)
    os.makedirs(dst)
    for f in os.listdir(rec):
        p = os.path.join(rec, f)
        if os.path.isfile(p):
            shutil.copy2(p, dst)
    summ_path = os.path.join(rec, "summary.json")
    summ = json.load(open(summ_path)) if os.path.exists(summ_path) else {}
    record = dict(recording=os.path.abspath(rec), spec=spec, frames=n, stride=k, colour=colour, cameras={})
    for cam in cameras(rec):
        cs, cd = os.path.join(rec, cam), os.path.join(dst, cam)
        os.makedirs(cd)
        for f in os.listdir(cs):
            if os.path.isfile(os.path.join(cs, f)) and not f.startswith("index_"):
                shutil.copy2(os.path.join(cs, f), cd)
        df, drows = _read(os.path.join(cs, "index_depth.csv"))
        sel = select_rows(len(drows), n, k, first, at_end, clip)
        dkeep = [drows[i] for i in sel]
        dt = [int(r["host_mono_ns"]) for r in dkeep]
        streams = {"depth": (df, dkeep)}
        cp = os.path.join(cs, "index_color.csv")
        if os.path.exists(cp):
            cf, crows = _read(cp)
            ct = [int(r["host_mono_ns"]) for r in crows]
            streams["color"] = (cf, [crows[i] for i in colour_rows(dt, ct, colour)])
        ip = os.path.join(cs, "index_ir.csv")
        if os.path.exists(ip):
            irf, irows = _read(ip)
            streams["ir"] = (irf, [r for r in irows if dt[0] <= int(r["host_mono_ns"]) <= dt[-1]])
        for stream, (fields, keep) in streams.items():
            _write(os.path.join(cd, f"index_{stream}.csv"), fields, keep)
            for r in keep:
                if r.get("file"):
                    target = os.path.join(cd, r["file"])
                    os.makedirs(os.path.dirname(target), exist_ok=True)
                    shutil.copy2(os.path.join(cs, r["file"]), target)
            st = summ.get("cameras", {}).get(cam, {}).get("streams", {}).get(stream)
            if st is not None and keep:
                st["written"] = sum(1 for r in keep if r.get("file"))
                if stream != "ir":
                    st["delivered"] = len(keep)
                st["first_host_mono_ns"] = int(keep[0]["host_mono_ns"])
                st["last_host_mono_ns"] = int(keep[-1]["host_mono_ns"])
                if keep[0].get("device_ts_us"):
                    st["first_device_ts_us"] = int(keep[0]["device_ts_us"])
                    st["last_device_ts_us"] = int(keep[-1]["device_ts_us"])
        if cam in summ.get("cameras", {}):
            summ["cameras"][cam]["framesets"] = len(dkeep)
        record["cameras"][cam] = dict(depth_rows=[sel[0], sel[-1]], depth=len(dkeep),
                                      colour=len(streams.get("color", ([], []))[1]),
                                      span_s=round((dt[-1] - dt[0]) / 1e9, 3))
    if summ:
        summ["variant_of"] = record
        json.dump(summ, open(os.path.join(dst, "summary.json"), "w"))
    json.dump(record, open(os.path.join(dst, "variant.json"), "w"), indent=1)
    return dst


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("recording")
    ap.add_argument("out_root")
    ap.add_argument("specs", help="comma-separated specs, e.g. n30,n30s3,n20s5")
    ap.add_argument("--colour", default="nearest")
    ap.add_argument("--name", help="folder name (one spec only)")
    ap.add_argument("--clip", action="store_true", help="take as many frames as fit when a camera has too few rows")
    a = ap.parse_args(argv)
    specs = a.specs.split(",")
    if a.name and len(specs) != 1:
        ap.error("--name takes one spec")
    os.makedirs(a.out_root, exist_ok=True)
    for s in specs:
        d = make_variant(a.recording, a.out_root, s, a.colour, a.name, a.clip)
        v = json.load(open(os.path.join(d, "variant.json")))
        print(d, " ".join(f"{c}:{x['depth']}d/{x['colour']}c/{x['span_s']}s" for c, x in v["cameras"].items()))
    return 0


if __name__ == "__main__":
    sys.exit(main())
