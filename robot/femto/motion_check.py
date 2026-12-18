"""The motion check of docs/femtod-protocol.md section 5: the reference implementation femtod's C++ is checked against.

    python3 robot/femto/motion_check.py score <recording> [--cameras left,right] [--lag-s 0.4] [--csv <out>]
    python3 robot/femto/motion_check.py golden <out.json>      # rewrite the synthetic golden (tests/data/)

Definition (every number here is a protocol default, overridable in femtod.conf):
- **Pair scores.** Two depth images a (newer) and b (older) of one camera, same size. Take the pixels on a grid of
  every 4th row and every 4th column, starting at row 0, column 0 (a[0::4, 0::4]). Keep those valid (non-zero) in both.
  With d = |a - b| in mm (raw value times the recording's depth_value_scale_mm):
  - `mean_mm` = mean over the kept pixels of min(d, 200);
  - `changed_frac` = (number of kept pixels with d > 20, strictly) / (number kept).
  No kept pixel: no score (None), which never qualifies as still.
- **The lag partner.** Frame i is scored against the frame `motion_lag_s` (0.4 s) earlier. With capture stamps t and
  the nominal rate R: the partner is the newest earlier frame j with t[j] <= t[i] - lag + 0.5/R, and only when
  t[j] >= t[i] - lag - 0.5/R; otherwise frame i has no score (a gap in the stream, or the first 0.4 s). Without stamps
  (no drops) this is j = i - L with L = floor(lag * R + 0.5), at least 1: 2 frames at 5 fps, 6 at 15, 12 at 30.
- **Moves.** A frame moves when mean_mm > motion_mean_mm or changed_frac > motion_changed_frac. A frame with no score
  does not qualify.
- **A run qualifies as still** when every frame in it has a score and none moves, and the pair scores of its first
  frame against its last are also under both thresholds (no score there fails too). A one-frame run's first-last pair
  is the frame with itself (0, 0).
- **The run a still may take from before a request** (`still_run_start`): the longest qualifying run ending at the
  newest frame, at most max_frames long.

Numpy only for the check; reading PNGs needs OpenCV (or Pillow).
"""
import argparse
import csv
import json
import math
import os
import sys

import numpy as np

GRID = 4
CLIP_MM = 200.0
PIXEL_MM = 20.0
LAG_S = 0.4


def pair_scores(a, b, grid=GRID, clip_mm=CLIP_MM, pixel_mm=PIXEL_MM, scale_mm=1.0):
    """(mean_mm, changed_frac, n) of depth image a against b; (None, None, 0) when no grid pixel is valid in both."""
    a, b = np.asarray(a), np.asarray(b)
    if a.shape != b.shape:
        raise ValueError(f"image sizes differ: {a.shape} and {b.shape}")
    sa = a[0::grid, 0::grid].astype(np.int64)
    sb = b[0::grid, 0::grid].astype(np.int64)
    ok = (sa > 0) & (sb > 0)
    n = int(ok.sum())
    if n == 0:
        return None, None, 0
    d = np.abs(sa - sb)[ok].astype(np.float64) * scale_mm
    return float(np.minimum(d, clip_mm).sum() / n), float((d > pixel_mm).sum() / n), n


def lag_frames(fps, lag_s=LAG_S):
    return max(1, int(math.floor(lag_s * fps + 0.5)))


def partner(i, stamps_s=None, fps=5.0, lag_s=LAG_S):
    """Index of frame i's lag partner, or None. stamps_s: capture times in seconds (ascending), or None (no drops)."""
    if stamps_s is None:
        j = i - lag_frames(fps, lag_s)
        return j if j >= 0 else None
    half = 0.5 / fps
    target = stamps_s[i] - lag_s
    j = None
    for k in range(i - 1, -1, -1):
        if stamps_s[k] <= target + half:
            j = k
            break
    if j is None or stamps_s[j] < target - half:
        return None
    return j


def moves(mean_mm, changed_frac, t_mean, t_frac):
    """True when a scored frame moves; None scores count as not still (True)."""
    if mean_mm is None:
        return True
    return mean_mm > t_mean or changed_frac > t_frac


def series(frames, stamps_s=None, fps=5.0, lag_s=LAG_S, **kw):
    """Per frame: dict(i, partner, mean_mm, changed_frac, n). frames: a list of depth images (or a callable i -> image
    with len given by stamps_s)."""
    n = len(stamps_s) if stamps_s is not None else len(frames)
    get = frames if callable(frames) else frames.__getitem__
    out = []
    cache = {}

    def img(k):
        if k not in cache:
            cache[k] = get(k)
            for old in [x for x in cache if x < k - 64]:
                del cache[old]
        return cache[k]

    for i in range(n):
        j = partner(i, stamps_s, fps, lag_s)
        if j is None:
            out.append(dict(i=i, partner=None, mean_mm=None, changed_frac=None, n=0))
            continue
        m, c, k = pair_scores(img(i), img(j), **kw)
        out.append(dict(i=i, partner=j, mean_mm=m, changed_frac=c, n=k))
    return out


def run_qualifies(frames, scores, start, end, t_mean, t_frac, **kw):
    """Whether frames start..end (inclusive) qualify as still, given their per-frame scores (series())."""
    for s in scores[start:end + 1]:
        if moves(s["mean_mm"], s["changed_frac"], t_mean, t_frac):
            return False
    if start == end:
        return True
    m, c, _ = pair_scores(frames[end], frames[start], **kw)
    return not moves(m, c, t_mean, t_frac)


def still_run_start(frames, scores, t_mean, t_frac, end=None, max_frames=None, **kw):
    """The first index of the longest qualifying run ending at `end` (default: the newest frame), at most max_frames
    long; None when not even the newest frame qualifies."""
    end = len(scores) - 1 if end is None else end
    lo = end
    while lo - 1 >= 0 and (max_frames is None or end - (lo - 1) + 1 <= max_frames) and \
            not moves(scores[lo - 1]["mean_mm"], scores[lo - 1]["changed_frac"], t_mean, t_frac):
        lo -= 1
    if moves(scores[end]["mean_mm"], scores[end]["changed_frac"], t_mean, t_frac):
        return None
    for s in range(lo, end + 1):
        if run_qualifies(frames, scores, s, end, t_mean, t_frac, **kw):
            return s
    return None


# ------------------------------------------------------------------------------------------------ recordings
def read_png(path):
    try:
        import cv2
        im = cv2.imread(path, cv2.IMREAD_UNCHANGED)
        if im is None:
            raise OSError(f"cannot read {path}")
        return im
    except ImportError:
        from PIL import Image
        return np.asarray(Image.open(path))


def depth_index(rec, cam):
    with open(os.path.join(rec, cam, "index_depth.csv"), encoding="utf-8") as f:
        rows = [r for r in csv.DictReader(f) if r.get("file")]
    return rows


def recording_fps(rec):
    try:
        s = json.load(open(os.path.join(rec, "summary.json")))
        return float(s.get("depth_fps") or s.get("fps") or 5)
    except (OSError, ValueError):
        return 5.0


def value_scale(rec, cam):
    try:
        s = json.load(open(os.path.join(rec, "summary.json")))
        return float(s["cameras"][cam].get("depth_value_scale_mm", 1.0))
    except (OSError, ValueError, KeyError):
        return 1.0


def stamps(rows, clock="device_ts_us"):
    """Capture times in s: the device clock when every row has it, else the host clock."""
    if all(r.get(clock) for r in rows):
        return [int(r[clock]) / 1e6 for r in rows]
    return [int(r["host_mono_ns"]) / 1e9 for r in rows]


def score_recording(rec, cams=None, lag_s=LAG_S, fps=None):
    """{camera: (rows, scores)} for a femto-record folder."""
    fps = fps or recording_fps(rec)
    cams = cams or [d for d in sorted(os.listdir(rec)) if os.path.exists(os.path.join(rec, d, "index_depth.csv"))]
    out = {}
    for cam in cams:
        rows = depth_index(rec, cam)
        ts = stamps(rows)
        sc = series(lambda k: read_png(os.path.join(rec, cam, rows[k]["file"])), ts, fps, lag_s,
                    scale_mm=value_scale(rec, cam))
        for s, r, t in zip(sc, rows, ts):
            s["t_s"] = round(t - ts[0], 4)
            s["file"] = r["file"]
        out[cam] = (rows, sc)
    return out


# ------------------------------------------------------------------------------------------------ the golden
def golden_frames():
    """Small synthetic depth frames covering the definition's corners: a size not a multiple of 4, invalid pixels in
    one frame or both, a difference of exactly 20 mm (not changed), 21 mm (changed), a flying pixel (clipped at 200),
    a block that moves, a slow drift, and a dropped frame."""
    h, w = 18, 23
    yy, xx = np.mgrid[0:h, 0:w]
    base = (800 + 3 * yy + 2 * xx).astype(np.uint16)
    frames = []
    for k in range(9):
        f = base.copy()
        f[0::4, 0::4][1, 1] = 0 if k % 3 == 0 else f[0::4, 0::4][1, 1]     # flickering invalid grid pixel
        f[0:4, 20:23] = 0                                                  # always invalid corner
        f[8, 8] = 800 + 19 * (k % 2)                                       # with the drift, 20 mm from the frame before: not "changed"
        f[8, 12] = 900 + 21 * (k % 2)                                      # 22 mm from the frame before: "changed"
        f[12, 4] = 60000 if k == 6 else 1000                               # flying pixel in frame 6: clipped
        if k >= 5:                                                         # a block moves in from frame 5
            f[12:18, 12:20] = 600 + 40 * (k - 5)
        f = f + np.uint16(k)                                               # 1 mm per frame drift everywhere valid
        f[f == k] = 0                                                      # keep the invalid pixels invalid
        frames.append(f)
    stamps_s = [0.0, 0.2, 0.4, 0.6, 0.8, 1.2, 1.4, 1.6, 1.8]              # 5 fps, frame at 1.0 s dropped
    return frames, stamps_s


def golden(t_mean=2.0, t_frac=0.05):
    frames, ts = golden_frames()
    sc = series(frames, ts, fps=5.0)
    pairs = []
    for i, j in ((1, 0), (2, 0), (3, 1), (6, 4), (8, 0), (0, 0)):
        m, c, n = pair_scores(frames[i], frames[j])
        pairs.append(dict(a=i, b=j, mean_mm=m, changed_frac=c, n=n))
    runs = {str(e): still_run_start(frames, sc, t_mean, t_frac, end=e) for e in range(len(frames))}
    return dict(
        about="docs/femtod-protocol.md section 5; robot/femto/motion_check.py golden. Frames are row-major uint16 depth "
              "(mm), height x width. Scores: grid 4, clip 200 mm, changed > 20 mm, lag 0.4 s at 5 fps.",
        height=int(frames[0].shape[0]), width=int(frames[0].shape[1]), fps=5.0, lag_s=LAG_S,
        stamps_s=ts, frames=[f.ravel().tolist() for f in frames],
        pairs=pairs, series=sc, thresholds=dict(mean_mm=t_mean, changed_frac=t_frac),
        moves=[moves(s["mean_mm"], s["changed_frac"], t_mean, t_frac) for s in sc],
        still_run_start=runs)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("score")
    s.add_argument("recording")
    s.add_argument("--cameras")
    s.add_argument("--lag-s", type=float, default=LAG_S)
    s.add_argument("--fps", type=float)
    s.add_argument("--csv")
    g = sub.add_parser("golden")
    g.add_argument("out")
    a = ap.parse_args(argv)
    if a.cmd == "golden":
        json.dump(golden(), open(a.out, "w"), indent=None, separators=(",", ":"))
        print(a.out)
        return 0
    res = score_recording(a.recording, a.cameras.split(",") if a.cameras else None, a.lag_s, a.fps)
    out = open(a.csv, "w", newline="") if a.csv else sys.stdout
    w = csv.writer(out)
    w.writerow(["camera", "i", "t_s", "partner", "mean_mm", "changed_frac", "n", "file"])
    for cam, (_, sc) in res.items():
        for x in sc:
            w.writerow([cam, x["i"], x["t_s"], "" if x["partner"] is None else x["partner"],
                        "" if x["mean_mm"] is None else f"{x['mean_mm']:.4f}",
                        "" if x["changed_frac"] is None else f"{x['changed_frac']:.5f}", x["n"], x["file"]])
    return 0


if __name__ == "__main__":
    sys.exit(main())
