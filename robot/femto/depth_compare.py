"""Compare depth noise and holes between femto-record recordings of one still scene (docs/adr/0040 amendment 1).

    python3 robot/femto/depth_compare.py <reference recording> <recording>... [--frames 120] [--skip-s 2] [--json <out>]

The interference test records the same still scene three ways: the DaBai alone, the Femto Bolts alone, all three together.
The Femto Bolts are time-of-flight cameras at 850 nm with modulated light, the DaBai a structured-light camera with its own
IR projector; each can light the other's sensor. Interference shows as more holes or more temporal noise in one camera
when another runs, at the same pixels, or as a shift of its depth.

For each camera in the reference recording, on the pixels the reference sees in at least 60% of its frames (so every
recording is judged on the same surfaces, whatever each one's own holes), and for every recording holding that camera:
- invalid_pct: the share of those pixel-frames with no depth (0) or out of --range;
- noise_mm: the median over those pixels of the per-pixel temporal standard deviation, deviations over 30 mm from the
  pixel's median trimmed (flying pixels), as docs/adr/0040 "P0 as built" measured it;
- flicker_pct: the share of those pixels valid in 5-60% of frames;
- bias_mm: the median of the per-pixel median depth minus the reference's, over pixels valid in 60% of both.
Depth is millimetres times the recording's depth_value_scale_mm (summary.json, 1.0 when absent). A recording without a
camera says so. Prints a table and writes --json when asked. Numpy and OpenCV (to read 16-bit PNGs) only.
"""
import argparse
import csv
import json
import os
import sys
import warnings

import numpy as np


def cameras(recording):
    return sorted(d for d in os.listdir(recording) if os.path.isfile(os.path.join(recording, d, "index_depth.csv")))


def value_scale(recording, camera):
    try:
        s = json.load(open(os.path.join(recording, "summary.json"), encoding="utf-8"))
        v = s.get("cameras", {}).get(camera, {}).get("depth_value_scale_mm")
        return float(v) if v else 1.0
    except (OSError, ValueError):
        return 1.0


def load_stack(recording, camera, frames, skip_s):
    """Up to `frames` depth frames spread over the recording after its first skip_s seconds, in mm: (n, h, w) float32."""
    import cv2

    rows = [r for r in csv.DictReader(open(os.path.join(recording, camera, "index_depth.csv"), encoding="utf-8")) if r["file"]]
    if not rows:
        return None
    t0 = int(rows[0]["host_mono_ns"])
    rows = [r for r in rows if (int(r["host_mono_ns"]) - t0) / 1e9 >= skip_s] or rows
    pick = rows if len(rows) <= frames else [rows[int(i)] for i in np.linspace(0, len(rows) - 1, frames)]
    scale = value_scale(recording, camera)
    imgs = []
    for r in pick:
        im = cv2.imread(os.path.join(recording, camera, r["file"]), cv2.IMREAD_UNCHANGED)
        if im is not None:
            imgs.append(im.astype(np.float32) * scale)
    return np.stack(imgs) if imgs else None


def per_pixel(stack, lo_mm, hi_mm):
    """Valid share, median and trimmed temporal std per pixel."""
    valid = (stack > 0) & (stack >= lo_mm) & (stack <= hi_mm)
    share = valid.mean(axis=0)
    masked = np.where(valid, stack, np.nan)
    # A pixel never valid has no median or spread: NaN, and numpy's warning about it says nothing new.
    with np.errstate(all="ignore"), warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)
        med = np.nanmedian(masked, axis=0)
        dev = masked - med
        dev = np.where(np.abs(dev) <= 30.0, dev, np.nan)
        std = np.nanstd(dev, axis=0)
    return valid, share, med, std


def compare(recordings, frames=120, skip_s=2.0, range_m=(0.15, 5.0)):
    lo, hi = range_m[0] * 1000, range_m[1] * 1000
    ref = recordings[0]
    out = {}
    for cam in cameras(ref):
        rs = load_stack(ref, cam, frames, skip_s)
        if rs is None:
            continue
        _, ref_share, ref_med, _ = per_pixel(rs, lo, hi)
        S = ref_share >= 0.6
        rows = []
        for rec in recordings:
            row = {"recording": os.path.basename(os.path.normpath(rec))}
            if cam not in cameras(rec):
                row["note"] = "camera not in this recording"
                rows.append(row)
                continue
            st = rs if rec == ref else load_stack(rec, cam, frames, skip_s)
            if st is None or st.shape[1:] != rs.shape[1:]:
                row["note"] = "no depth, or another resolution than the reference"
                rows.append(row)
                continue
            valid, share, med, std = per_pixel(st, lo, hi)
            good = S & (share >= 0.6)
            row.update({
                "frames": int(st.shape[0]),
                "pixels_compared": int(S.sum()),
                "invalid_pct": round(100 * float(1 - valid[:, S].mean()), 2) if S.any() else None,
                "noise_mm": round(float(np.nanmedian(std[good])), 2) if good.any() else None,
                "flicker_pct": round(100 * float(((share > 0.05) & (share < 0.6))[S].mean()), 2) if S.any() else None,
                "bias_mm": round(float(np.nanmedian((med - ref_med)[good])), 2) if good.any() else None,
            })
            rows.append(row)
        out[cam] = rows
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("recordings", nargs="+", help="femto-record folders of one still scene; the first is the reference")
    ap.add_argument("--frames", type=int, default=120)
    ap.add_argument("--skip-s", type=float, default=2.0, help="seconds skipped at each recording's start (the cameras settling)")
    ap.add_argument("--range", default="0.15,5.0", help="valid depth, metres")
    ap.add_argument("--json", default="")
    a = ap.parse_args(argv)
    rng = tuple(float(x) for x in a.range.split(","))
    res = compare(a.recordings, a.frames, a.skip_s, rng)
    if not res:
        print("error: no camera with depth in the reference recording", file=sys.stderr)
        return 1
    for cam, rows in res.items():
        print(f"== {cam} (pixels the reference sees in 60% of its frames: {rows[0].get('pixels_compared')})")
        print(f"   {'recording':44} {'frames':>6} {'invalid %':>9} {'noise mm':>8} {'flicker %':>9} {'bias mm':>8}")
        for r in rows:
            if "note" in r:
                print(f"   {r['recording']:44} {r['note']}")
            else:
                print(f"   {r['recording']:44} {r['frames']:6} {r['invalid_pct']!s:>9} {r['noise_mm']!s:>8} {r['flicker_pct']!s:>9} {r['bias_mm']!s:>8}")
    if a.json:
        json.dump(res, open(a.json, "w", encoding="utf-8"), indent=2)
        print(f"wrote {a.json}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
