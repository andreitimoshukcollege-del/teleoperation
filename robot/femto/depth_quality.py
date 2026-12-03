"""Score femto-record recordings of one still scene for reconstruction, across depth modes and settings (docs/adr/0040
amendment 2: the A/B runs at the robot).

    python3 robot/femto/depth_quality.py <recording>... [--cameras left,right] [--frames 60] [--skip-s 2]
                                          [--near 0.3,1.5] [--json <out>]

The first recording is the reference. depth_compare.py compares recordings pixel by pixel, so only at one resolution;
these measures work across modes (NFOV/WFOV, binned/unbinned), because each recording is read through its own
calibration.json and compared in the depth camera's frame, which is the same sensor in every mode. Per camera:
- lit_pct: the share of the image that returns depth in at least 2% of frames (the illumination mask and the scene);
- invalid_lit_pct: of those pixels, the share invalid in a frame (holes and flicker), mean over frames;
- invalid_near_pct: the same among lit pixels whose median depth is in --near (the work zone);
- noise_mm: the median per-pixel temporal standard deviation (deviations over 30 mm trimmed) by range;
- flying_permille: valid pixels with a neighbour nearer and another farther by more than max(15 mm, 1.5% of depth):
  mixed returns between two surfaces, per 1000 valid pixels;
- islands_permille: valid pixels in 4-connected blobs of at most 25 px whose neighbours differ by at most 50 mm (what a
  stricter speckle filter would remove), per 1000 valid pixels;
- coverage_dm2: surface measured in the work zone, as the number of distinct 1 cm cells holding a median point (each
  about 1 cm2 of surface), in dm2: the measure that compares a wide mode with a narrow one;
- bias_mm, p90_mm: this recording's median depth minus the reference's at the same rays (each point projected into the
  reference's depth image through the reference's own intrinsics), over pixels both measure within 50 mm;
- from summary.json and cpu.log when present: frames delivered, queue drops, missed frames, the warm-up, the settings
  asked for, the device temperature, the Jetson's CPU and disk rate.
Depth is millimetres times summary.json's depth_value_scale_mm. Numpy and OpenCV only.
"""
import argparse
import csv
import json
import os
import sys
import warnings

import numpy as np

RANGES = ((300, 800), (800, 1200), (1200, 2000), (2000, 3500))


def _cv2():
    import cv2

    return cv2


def cameras(rec):
    return sorted(d for d in os.listdir(rec) if os.path.isfile(os.path.join(rec, d, "index_depth.csv")))


def summary(rec):
    try:
        return json.load(open(os.path.join(rec, "summary.json"), encoding="utf-8"))
    except (OSError, ValueError):
        return {}


def calibration(rec, cam):
    return json.load(open(os.path.join(rec, cam, "calibration.json"), encoding="utf-8"))


def depth_model(cal):
    """K (3x3), OpenCV rational distortion (k1 k2 p1 p2 k3 k4 k5 k6) and (w, h) of the recorded depth stream."""
    s = cal["streams"]["depth"]
    i, d = s["intrinsic"], s["distortion"]
    K = np.array([[i["fx"], 0, i["cx"]], [0, i["fy"], i["cy"]], [0, 0, 1.0]])
    dist = np.array([d.get(k, 0.0) for k in ("k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6")], float)
    return K, dist, (int(i["width"]), int(i["height"]))


def rays(K, dist, size):
    """HxWx2 undistorted normalised coordinates of every pixel centre."""
    w, h = size
    ys, xs = np.mgrid[0:h, 0:w]
    if not np.any(dist):
        return np.stack([(xs - K[0, 2]) / K[0, 0], (ys - K[1, 2]) / K[1, 1]], -1)
    pix = np.stack([xs, ys], -1).astype(np.float32).reshape(-1, 1, 2)
    crit = (_cv2().TERM_CRITERIA_COUNT | _cv2().TERM_CRITERIA_EPS, 80, 1e-9)
    # undistortPointsIter, not undistortPoints: only the Iter binding takes a termination criterion.
    return _cv2().undistortPointsIter(pix, K, dist, None, None, crit).reshape(h, w, 2).astype(np.float64)


def project(P, K, dist):
    """Nx3 camera-frame points (mm or m) -> pixel (u, v) through the rational model."""
    uv, _ = _cv2().projectPoints(P.reshape(-1, 1, 3).astype(np.float64), np.zeros(3), np.zeros(3), K, dist)
    return uv.reshape(-1, 2)


def value_scale(summ, cam):
    v = summ.get("cameras", {}).get(cam, {}).get("depth_value_scale_mm")
    return float(v) if v else 1.0


def load_stack(rec, cam, frames, skip_s):
    """Up to `frames` depth frames after the first skip_s seconds, spread over the recording, in mm (float32)."""
    cv2 = _cv2()
    rows = [r for r in csv.DictReader(open(os.path.join(rec, cam, "index_depth.csv"), encoding="utf-8")) if r.get("file")]
    if not rows:
        return None
    t0 = int(rows[0]["host_mono_ns"])
    rows = [r for r in rows if (int(r["host_mono_ns"]) - t0) / 1e9 >= skip_s] or rows
    pick = rows if len(rows) <= frames else [rows[int(i)] for i in np.linspace(0, len(rows) - 1, frames)]
    scale = value_scale(summary(rec), cam)
    imgs = [cv2.imread(os.path.join(rec, cam, r["file"]), cv2.IMREAD_UNCHANGED) for r in pick]
    imgs = [im.astype(np.float32) * scale for im in imgs if im is not None]
    return np.stack(imgs) if imgs else None


def flying_mask(d):
    """Valid pixels with an 8-neighbour nearer and another farther by more than max(15 mm, 1.5% of depth)."""
    v = d > 0
    pad = np.pad(d, 1)
    t = np.maximum(15.0, 0.015 * d)
    near = np.zeros(d.shape, bool)
    far = np.zeros(d.shape, bool)
    h, w = d.shape
    for dy in (0, 1, 2):
        for dx in (0, 1, 2):
            if dy == 1 and dx == 1:
                continue
            n = pad[dy:dy + h, dx:dx + w]
            ok = v & (n > 0)
            near |= ok & (n < d - t)
            far |= ok & (n > d + t)
    return v & near & far


def island_mask(d, max_size=25, max_diff=50):
    """Valid pixels a speckle filter (blobs <= max_size px, neighbours within max_diff mm) would remove."""
    cv2 = _cv2()
    a = np.clip(d, 0, 32767).astype(np.int16)
    b = a.copy()
    cv2.filterSpeckles(b, 0, int(max_size), int(max_diff))
    return (a > 0) & (b == 0)


def per_pixel(stack):
    valid = stack > 0
    share = valid.mean(axis=0)
    s = np.where(valid, stack, np.nan)
    with np.errstate(all="ignore"), warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)
        med = np.nanmedian(s, axis=0)
        dev = s - med
        dev = np.where(np.abs(dev) <= 30.0, dev, np.nan)
        std = np.nanstd(dev, axis=0)
    return valid, share, med, std


def cpu_log(rec):
    """Mean whole-CPU busy %, recorder CPU (% of one core) and disk MB/s from femto-record's cpu.log, if it has them."""
    p = os.path.join(rec, "cpu.log")
    try:
        rows = list(csv.DictReader(open(p, encoding="utf-8")))
    except OSError:
        return None
    rows = [r for r in rows if r.get("cpu_busy_pct") not in (None, "")]
    if not rows:
        return None
    f = lambda k: round(float(np.mean([float(r[k]) for r in rows])), 2)
    return {"samples": len(rows), "cpu_busy_pct": f("cpu_busy_pct"), "recorder_cpu_pct_one_core": f("recorder_cpu_pct_one_core"),
            "disk_write_mb_s": f("disk_write_mb_s")}


def camera_stats(rec, cam, frames, skip_s, near_mm):
    stack = load_stack(rec, cam, frames, skip_s)
    if stack is None:
        return None, None
    cal = calibration(rec, cam)
    K, dist, size = depth_model(cal)
    if stack.shape[1:] != (size[1], size[0]):
        raise ValueError(f"{rec}/{cam}: depth frames are {stack.shape[2]}x{stack.shape[1]}, calibration says {size[0]}x{size[1]}")
    valid, share, med, std = per_pixel(stack)
    lit = share >= 0.02
    near = lit & (med >= near_mm[0]) & (med <= near_mm[1])
    good = share >= 0.6
    out = {
        "mode": (cal.get("depth_mode") or {}).get("name") or summary(rec).get("depth_mode"),
        "resolution": f"{size[0]}x{size[1]}",
        "frames": int(stack.shape[0]),
        "lit_pct": round(100 * float(lit.mean()), 2),
        "invalid_lit_pct": round(100 * float((~valid[:, lit]).mean()), 2) if lit.any() else None,
        "invalid_near_pct": round(100 * float((~valid[:, near]).mean()), 2) if near.any() else None,
        "noise_mm": {f"{lo / 1000:.1f}-{hi / 1000:.1f}m": (round(float(np.nanmedian(std[good & (med >= lo) & (med < hi)])), 2)
                     if (good & (med >= lo) & (med < hi)).sum() >= 50 else None) for lo, hi in RANGES},
    }
    sub = stack[:: max(1, len(stack) // 12)]
    nvalid = max(int((sub > 0).sum()), 1)
    out["flying_permille"] = round(1000 * sum(int(flying_mask(f).sum()) for f in sub) / nvalid, 2)
    out["islands_permille"] = round(1000 * sum(int(island_mask(f).sum()) for f in sub) / nvalid, 2)
    # Surface measured in the work zone: distinct 1 cm cells holding a median point (the depth camera's frame, mm).
    r = rays(K, dist, size)
    m = good & (med >= near_mm[0]) & (med <= near_mm[1])
    P = np.stack([r[..., 0][m] * med[m], r[..., 1][m] * med[m], med[m]], -1)
    cells = np.unique(np.floor(P / 10.0).astype(np.int64), axis=0) if len(P) else np.zeros((0, 3))
    out["coverage_dm2"] = round(len(cells) / 100.0, 2)
    return out, {"K": K, "dist": dist, "size": size, "med": med, "good": good, "P": P}


def bias(this, ref):
    """This recording's median points against the reference's median depth at the same rays (mm)."""
    if this is None or ref is None or not len(this["P"]):
        return None
    uv = project(this["P"], ref["K"], ref["dist"])
    u = np.round(uv[:, 0]).astype(int)
    v = np.round(uv[:, 1]).astype(int)
    w, h = ref["size"]
    ok = (u >= 0) & (u < w) & (v >= 0) & (v < h)
    z = this["P"][ok, 2]
    zr = ref["med"][v[ok], u[ok]]
    keep = ref["good"][v[ok], u[ok]] & np.isfinite(zr)
    d = z[keep] - zr[keep]
    d = d[np.abs(d) < 50]
    if d.size < 50:
        return None
    return {"bias_mm": round(float(np.median(d)), 2), "p90_mm": round(float(np.percentile(np.abs(d), 90)), 2), "pixels": int(d.size)}


def recording_info(rec, cam):
    s = summary(rec)
    c = s.get("cameras", {}).get(cam, {})
    st = c.get("streams", {}).get("depth", {})
    info = {k: s.get(k) for k in ("fps", "depth_mode", "warmup_s", "soft_filter", "post_filters", "sync_roles") if k in s}
    info.update({k: st.get(k) for k in ("delivered", "queue_drops", "missed_frames") if k in st})
    for k in ("sync_role", "temperature_first", "temperature_last", "settings_restored", "warmup_framesets"):
        if k in c:
            info[k] = c[k]
    return info


def compare(recordings, cams=None, frames=60, skip_s=2.0, near_m=(0.3, 1.5)):
    near_mm = (near_m[0] * 1000, near_m[1] * 1000)
    cams = cams or cameras(recordings[0])
    out = {}
    for cam in cams:
        rows, ref = [], None
        for i, rec in enumerate(recordings):
            row = {"recording": os.path.basename(os.path.normpath(rec))}
            if cam not in cameras(rec):
                row["note"] = "camera not in this recording"
                rows.append(row)
                continue
            st, geo = camera_stats(rec, cam, frames, skip_s, near_mm)
            if st is None:
                row["note"] = "no depth frames"
                rows.append(row)
                continue
            row.update(st)
            row.update(recording_info(rec, cam))
            if i == 0:
                ref = geo
            else:
                b = bias(geo, ref)
                if b:
                    row.update(b)
            row["jetson"] = cpu_log(rec)
            rows.append(row)
        out[cam] = rows
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("recordings", nargs="+", help="femto-record folders of one still scene; the first is the reference")
    ap.add_argument("--cameras", default="", help="comma list (default: the reference's cameras)")
    ap.add_argument("--frames", type=int, default=60)
    ap.add_argument("--skip-s", type=float, default=2.0)
    ap.add_argument("--near", default="0.3,1.5", help="the work zone, metres")
    ap.add_argument("--json", default="")
    a = ap.parse_args(argv)
    near = tuple(float(x) for x in a.near.split(","))
    res = compare(a.recordings, [c for c in a.cameras.split(",") if c] or None, a.frames, a.skip_s, near)
    if not any(rows for rows in res.values()):
        print("error: no camera with depth in the reference recording", file=sys.stderr)
        return 1
    for cam, rows in res.items():
        print(f"== {cam}")
        print(f"   {'recording':34} {'mode':14} {'fps':>3} {'lit%':>5} {'inv%':>5} {'invN%':>5} {'n0.8-1.2':>8} {'fly':>6} {'isl':>5} "
              f"{'cov dm2':>7} {'bias':>6} {'p90':>5}")
        for r in rows:
            if "note" in r:
                print(f"   {r['recording']:34} {r['note']}")
                continue
            print(f"   {r['recording']:34} {str(r.get('mode')):14} {str(r.get('fps', '')):>3} {r['lit_pct']:5.1f} {str(r['invalid_lit_pct']):>5} "
                  f"{str(r['invalid_near_pct']):>5} {str(r['noise_mm'].get('0.8-1.2m')):>8} {r['flying_permille']:6.2f} {r['islands_permille']:5.2f} "
                  f"{r['coverage_dm2']:7.1f} {str(r.get('bias_mm', '-')):>6} {str(r.get('p90_mm', '-')):>5}")
    if a.json:
        json.dump(res, open(a.json, "w", encoding="utf-8"), indent=2, default=str)
        print(f"wrote {a.json}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
