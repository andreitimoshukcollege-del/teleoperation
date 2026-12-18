"""Temporal depth noise of a still scene, and how well N frames at stride k average it (docs/adr/0040 amendment 5,
item 2; docs/femtod-protocol.md section 2's `stride`): is the noise correlated from frame to frame?

    python3 robot/femto/depth_noise.py <still recording> [--cameras left,right] [--first 0] [--last -1]
                                       [--lags 1,2,3,5,10] [--grid n15,n30,n30s3,n20s5,...] [--json <out>]

Per camera, over the static pixels (valid in every frame used, and never more than 30 mm from their own median, so
flying pixels and flicker are left out):
- `noise_mm`: the median per-pixel temporal standard deviation, overall and by range (0.3-0.8, 0.8-1.2, 1.2-2, 2-3.5 m);
- `common_mode`: the per-frame mean deviation over all static pixels (a whole-image offset, e.g. the warm-up drift):
  its standard deviation and its range over the recording, and its slope in mm/s;
- `autocorr`: the pooled lag-k autocorrelation of each pixel's deviations from its own mean, for each lag in frames
  (and in seconds, from the recording's rate), both raw and with the common mode removed. White noise gives about
  -1/T (T frames), not 0, from the per-pixel mean;
- `var_ratio`: for windows of n consecutive frames, the variance of the window mean times n over the single-frame
  variance: 1 for independent frames, above 1 when neighbours are correlated (the effective frame count is n / ratio);
- `grid`: for each spec n<N>[s<k>][h] (h: the split rule's half, every other selected frame, as the build's median
  takes when N < 62), the per-pixel median of the selected frames against the median of the frames not selected,
  over every window offset that fits: mean absolute and RMS error in mm, mean and spread over offsets. This is the
  depth-domain version of the build grid: equal N, more stride = frames spread over more time.
Numpy and OpenCV (or Pillow).
"""
import argparse
import csv
import json
import os
import sys

import numpy as np

RANGES = ((300, 800), (800, 1200), (1200, 2000), (2000, 3500))


def read_png(path):
    try:
        import cv2
        return cv2.imread(path, cv2.IMREAD_UNCHANGED)
    except ImportError:
        from PIL import Image
        return np.asarray(Image.open(path))


def recording_fps(rec):
    try:
        s = json.load(open(os.path.join(rec, "summary.json")))
        return float(s.get("depth_fps") or s.get("fps") or 5)
    except (OSError, ValueError):
        return 5.0


def load_stack(rec, cam, first=0, last=None):
    """(T, H, W) float32 depth in mm with invalid = nan, and the device stamps in s."""
    with open(os.path.join(rec, cam, "index_depth.csv"), encoding="utf-8") as f:
        rows = [r for r in csv.DictReader(f) if r.get("file")]
    rows = rows[first:last]
    try:
        scale = float(json.load(open(os.path.join(rec, "summary.json")))["cameras"][cam].get("depth_value_scale_mm", 1))
    except (OSError, ValueError, KeyError):
        scale = 1.0
    st = np.stack([read_png(os.path.join(rec, cam, r["file"])).astype(np.float32) * scale for r in rows])
    st[st <= 0] = np.nan
    key = "device_ts_us" if all(r.get("device_ts_us") for r in rows) else "host_mono_ns"
    t = np.array([int(r[key]) for r in rows], float) / (1e6 if key == "device_ts_us" else 1e9)
    return st, t - t[0]


def static_mask(st, max_dev=30.0):
    med = np.median(st, 0)
    ok = np.all(np.isfinite(st), 0)
    with np.errstate(invalid="ignore"):
        ok &= np.nanmax(np.abs(st - med[None]), 0) <= max_dev
    return ok, med


def autocorr(x, lags):
    """x: (T, P) deviations from each column's mean. Pooled lag-k autocorrelation."""
    T = x.shape[0]
    v = float((x * x).sum()) / T
    out = {}
    for k in lags:
        if k >= T:
            continue
        out[k] = round(float((x[:-k] * x[k:]).sum()) / (T - k) / v, 4)
    return out


def var_ratio(x, ns):
    """x: (T, P) deviations. For each n: var(mean of n consecutive) * n / var(single), over all windows and pixels."""
    T = x.shape[0]
    v1 = float((x * x).mean())
    c = np.concatenate([np.zeros((1, x.shape[1])), np.cumsum(x, 0)])
    out = {}
    for n in ns:
        if n >= T:
            continue
        m = (c[n:] - c[:-n]) / n
        m = m - m.mean(0, keepdims=True)
        out[n] = round(float((m * m).mean()) * n / v1, 3)
    return out


def parse_spec(spec):
    s, half = spec, spec.endswith("h")
    if half:
        s = s[:-1]
    import re
    m = re.match(r"^n(\d+)(?:s(\d+))?$", s)
    if not m:
        raise ValueError(f"bad spec {spec!r}")
    return int(m.group(1)), int(m.group(2) or 1), half


def grid_errors(st, mask, specs, max_offsets=40):
    T = st.shape[0]
    P = st[:, mask]                                  # (T, Npx)
    out = {}
    for spec in specs:
        n, k, half = parse_spec(spec)
        span = (n - 1) * k + 1
        if span > T - 2:
            out[spec] = dict(error=f"needs {span} frames of {T}, with some left over for the reference")
            continue
        offs = list(range(0, T - span + 1))
        if len(offs) > max_offsets:
            offs = sorted(set(np.linspace(0, T - span, max_offsets).round().astype(int).tolist()))
        mae, rms = [], []
        for o in offs:
            sel = np.arange(o, o + span, k)
            use = sel[0::2] if half else sel
            rest = np.setdiff1d(np.arange(T), sel)
            a = np.median(P[use], 0)
            b = np.median(P[rest], 0)
            d = a - b
            mae.append(float(np.abs(d).mean()))
            rms.append(float(np.sqrt((d * d).mean())))
        out[spec] = dict(frames=n, stride=k, median_of=len(use), span_frames=span, offsets=len(offs),
                         mae_mm=round(float(np.mean(mae)), 4), mae_sd=round(float(np.std(mae)), 4),
                         rms_mm=round(float(np.mean(rms)), 4), rms_sd=round(float(np.std(rms)), 4))
    return out


def camera(rec, cam, first=0, last=None, lags=(1, 2, 3, 5, 10), specs=(), ns=(2, 3, 5, 10, 20)):
    st, t = load_stack(rec, cam, first, last)
    fps = recording_fps(rec)
    mask, med = static_mask(st)
    P = st[:, mask].astype(np.float64)
    x = P - P.mean(0, keepdims=True)
    cm = x.mean(1)                                   # common mode per frame
    xr = x - cm[:, None]
    sd = x.std(0)
    by = {}
    mm = med[mask]
    for lo, hi in RANGES:
        sel = (mm >= lo) & (mm < hi)
        if sel.sum() >= 100:
            by[f"{lo / 1000:g}-{hi / 1000:g} m"] = dict(px=int(sel.sum()), noise_mm=round(float(np.median(sd[sel])), 3))
    slope = float(np.polyfit(t, cm, 1)[0]) if len(t) > 2 else 0.0
    res = dict(camera=cam, frames=int(st.shape[0]), fps=fps, static_px=int(mask.sum()),
               static_share=round(float(mask.mean()), 4),
               noise_mm=round(float(np.median(sd)), 3), noise_by_range=by,
               common_mode=dict(sd_mm=round(float(cm.std()), 3), range_mm=round(float(cm.max() - cm.min()), 3),
                                slope_mm_s=round(slope, 4)),
               autocorr={f"{k} ({k / fps:.3f} s)": v for k, v in autocorr(x, lags).items()},
               autocorr_no_common={f"{k} ({k / fps:.3f} s)": v for k, v in autocorr(xr, lags).items()},
               white_bias=round(-1.0 / st.shape[0], 4),
               var_ratio=var_ratio(x, ns), var_ratio_no_common=var_ratio(xr, ns))
    if specs:
        res["grid"] = grid_errors(st, mask, specs)
    return res


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("recording")
    ap.add_argument("--cameras")
    ap.add_argument("--first", type=int, default=0)
    ap.add_argument("--last", type=int, default=None)
    ap.add_argument("--lags", default="1,2,3,5,10")
    ap.add_argument("--grid", default="")
    ap.add_argument("--json")
    a = ap.parse_args(argv)
    cams = a.cameras.split(",") if a.cameras else [d for d in sorted(os.listdir(a.recording))
                                                   if os.path.exists(os.path.join(a.recording, d, "index_depth.csv"))]
    lags = [int(x) for x in a.lags.split(",") if x]
    specs = [s for s in a.grid.split(",") if s]
    out = dict(recording=os.path.abspath(a.recording), first=a.first, last=a.last,
               cameras=[camera(a.recording, c, a.first, a.last, lags, specs) for c in cams])
    print(json.dumps(out, indent=1))
    if a.json:
        json.dump(out, open(a.json, "w"), indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
