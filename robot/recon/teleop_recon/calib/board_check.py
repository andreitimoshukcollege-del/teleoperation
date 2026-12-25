"""python -m teleop_recon femto-board-check: do the two Femtos put a ChArUco board in the same place?

  python -m teleop_recon femto-board-check --calib FILE [--board FILE] [--out FILE] RECORDING [RECORDING ...]

Each RECORDING is a `just femto-record` folder of one board place, the board and both Femtos still. The board is found in
each Femto's colour (the median frame) and posed in the base frame through the calibration's colour pose. Two figures per
place, each a rotation and the distance at the board's middle:

calibration    the calibration as given. `calibrate` fits each Femto to the arm and never sees a board, so every place is
               already one that was left out of its fit. A calibration that WAS fitted to boards must be judged on places
               it did not use; this command cannot know which those were.
leave one out  the pose of one Femto in the other fitted to the OTHER places alone (OpenCV's stereoCalibrate, the
               lenses held), then judged on this one. The calibration's poses play no part. It asks whether the board
               places agree with each other, so whether tying the Femtos by them could meet the limits. It says nothing
               about the arm, and a pass here does not excuse a calibration that fails the first figure.

The board comes from a file (--board; robot/femto/charuco-board.json unless given) and is printed. A wrong square size
moves both Femtos' boards, so each place's size is also measured in the Femtos' depth: the distance to the board there
over the distance its corners give for the file's size. Over 5 % off fails.

Limits: 1 deg and 10 mm. Exit 0: every place passes both and the size fits. 2: a place is over a limit, or the board is
not the file's. 3: cannot tell (the board not found in both Femtos at some place, its size not measured, or fewer than two
places, so nothing can be left out). 1: an error. Neither figure sees an error both Femtos share. Talks to no robot.
"""
import argparse
import glob
import json
import os
import sys

import numpy as np

from . import schema
from .geom import pose_diff

MAX_DEG, MAX_MM = 1.0, 10.0
MIN_CORNERS = 12               # of the 7x9 board's 48: fewer do not pin its tilt
MAX_RMS_PX = 1.0               # the pose's reprojection error; above it the corners are not the board's
FRAMES = 15                    # the median's
MAX_SIZE_ERROR = 0.05          # of the board's size in the depth; the depth is good to about 1 % at this range
DEPTH_FRAMES = 10              # the first ones (the recipe copies no more)
MIN_DEPTH_PIXELS = 300
CAMERAS = ("left", "right")
EXIT_FAIL, EXIT_CANNOT_TELL = 2, 3
BOARD_DEFAULT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "femto",
                                              "charuco-board.json"))


def load_board(path=BOARD_DEFAULT):
    import cv2
    b = json.load(open(path, encoding="utf-8"))
    board = cv2.aruco.CharucoBoard((b["squares_x"], b["squares_y"]), b["square_m"], b["marker_m"],
                                   cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, b["dictionary"])))
    board.setLegacyPattern(bool(b.get("legacy_pattern", False)))
    return board


def _detector(board):
    """Tuned for a small board: from the left Femto a marker is about 12 px wide."""
    import cv2
    p = cv2.aruco.DetectorParameters()
    p.adaptiveThreshWinSizeMin, p.adaptiveThreshWinSizeMax, p.adaptiveThreshWinSizeStep = 3, 53, 4
    p.minMarkerPerimeterRate = 0.01
    p.perspectiveRemovePixelPerCell = 8
    p.perspectiveRemoveIgnoredMarginPerCell = 0.2
    p.errorCorrectionRate = 0.8
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return cv2.aruco.CharucoDetector(board, cv2.aruco.CharucoParameters(), p)


def seed_corners(board, grey, scale):
    """(ids, uv) of the ChArUco corners found in the image enlarged by scale."""
    import cv2
    g = grey if scale == 1 else cv2.resize(grey, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
    c, i, _, _ = _detector(board).detectBoard(g)
    if c is None or len(c) == 0:
        return np.zeros(0, int), np.zeros((0, 2))
    c = ((c.reshape(-1, 1, 2) + 0.5) / scale - 0.5).astype(np.float32)
    cv2.cornerSubPix(grey, c, (3, 3), (-1, -1), (3, 40, 0.01))
    return i.ravel(), c.reshape(-1, 2).astype(float)


def all_corners(board, grey, ids, uv):
    """Every inner corner, from a few: the board rectified by their homography, corners refined there and mapped back,
    twice more with the better homography. A corner stays when it is near its place and has contrast around it."""
    import cv2
    obj = board.getChessboardCorners().astype(float)
    S, M = 2400.0, 60          # rectified pixels per metre, margin
    H, _ = cv2.findHomography((obj[ids][:, :2] * S + M).astype(np.float32), uv.astype(np.float32), cv2.RANSAC, 3)
    if H is None:
        return np.zeros(0, int), np.zeros((0, 2))
    size = tuple(int(v) for v in (obj[:, :2].max(0) + board.getSquareLength()) * S + 2 * M)
    p0 = (obj[:, :2] * S + M).astype(np.float32)[:, None]
    for r in range(3):
        w = cv2.warpPerspective(grey, np.linalg.inv(H), size, flags=cv2.INTER_CUBIC)
        p = cv2.cornerSubPix(w, p0.copy(), (14, 14) if r == 0 else (9, 9), (-1, -1), (3, 60, 0.005))
        ok = np.linalg.norm((p - p0)[:, 0], axis=1) < (12 if r == 0 else 7)
        for k, (x, y) in enumerate(p[:, 0].astype(int)):
            a = w[max(y - 10, 0):y + 11, max(x - 10, 0):x + 11]
            if a.size < 300 or np.percentile(a, 90) - np.percentile(a, 10) < 40:
                ok[k] = False
        if ok.sum() < 4:
            return np.zeros(0, int), np.zeros((0, 2))
        q = cv2.perspectiveTransform(p, H)[:, 0]
        H, m = cv2.findHomography(p0[ok], q[ok].astype(np.float32), cv2.RANSAC, 3)
        if H is None:
            return np.zeros(0, int), np.zeros((0, 2))
    k = np.flatnonzero(ok)[m.ravel() > 0]
    return k, q[k].astype(float)


def board_pose(board, ids, uv, K, dist):
    """(T_cam_board, reprojection rms px)."""
    import cv2
    obj = board.getChessboardCorners().astype(float)[ids]
    ok, r, t = cv2.solvePnP(obj, uv, K, dist, flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        return None, float("inf")
    r, t = cv2.solvePnPRefineLM(obj, uv, K, dist, r, t)
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = cv2.Rodrigues(r)[0], t.ravel()
    e = cv2.projectPoints(obj, r, t, K, dist)[0].reshape(-1, 2) - uv
    return T, float(np.sqrt(np.mean(np.sum(e ** 2, 1))))


def lens_of(cam):
    """(K, distortion) of a calibration camera's colour."""
    s = cam["streams"]["color"]
    fx, fy, cx, cy = s["K"]
    return np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.0]]), np.asarray(s["distortion"]["coeffs"], float)


def find_board(board, rec, cid, cam):
    """dict(T, ids, uv, corners, rms_px) of the board in one Femto's colour, or dict(why=...)."""
    import cv2
    st = cam["streams"]["color"]
    cal = os.path.join(rec, cid, "calibration.json")
    if not os.path.isfile(cal):
        raise FileNotFoundError(f"{cal}: not a femto-record folder with a {cid} Femto")
    serial = json.load(open(cal, encoding="utf-8")).get("serial")
    if serial and cam.get("serial") and serial != cam["serial"]:
        raise ValueError(f"{rec}: its {cid} Femto is {serial}, the calibration's is {cam['serial']}")
    files = sorted(glob.glob(os.path.join(rec, cid, "color", "*.*")))
    if not files:
        return dict(why="no colour frames")
    pick = [files[i] for i in np.unique(np.linspace(0, len(files) - 1, min(len(files), FRAMES)).astype(int))]
    ims = [cv2.imread(f, cv2.IMREAD_GRAYSCALE) for f in pick]
    if any(im is None for im in ims):
        raise IOError(f"{rec}/{cid}: a colour frame does not decode")
    grey = np.median(np.stack(ims), 0).astype(np.uint8)
    if grey.shape != (st["height"], st["width"]):
        raise ValueError(f"{rec}: {cid} colour is {grey.shape[1]}x{grey.shape[0]}, the calibration's {st['width']}x{st['height']}")
    ids, uv = max((seed_corners(board, grey, s) for s in (1, 2, 3)), key=lambda x: len(x[0]))
    if len(ids) < MIN_CORNERS:  # the median hides nothing a single frame shows, except its own blur
        ids, uv = max([(ids, uv)] + [seed_corners(board, im, 3) for im in ims], key=lambda x: len(x[0]))
    if len(ids) < 4:
        return dict(why=f"{len(ids)} corners found")
    ids, uv = all_corners(board, grey, ids, uv)
    if len(ids) < MIN_CORNERS:
        return dict(why=f"{len(ids)} corners, under {MIN_CORNERS}")
    T, rms = board_pose(board, ids, uv, *lens_of(cam))
    if not rms <= MAX_RMS_PX:
        return dict(why=f"reprojection {rms:.2f} px, over {MAX_RMS_PX}")
    return dict(T=T, ids=ids, uv=uv, corners=len(ids), rms_px=rms)


def size_ratio(board, rec, cid, cam, T):
    """The board's size in this Femto's depth over the file's, or None where the depth does not show it. T: the board in
    the colour camera, whose distance goes with the size the file claims; the depth's does not."""
    import cv2
    from .femto import DepthCam
    from .geom import inv
    from .recording import read_depth
    files = sorted(glob.glob(os.path.join(rec, cid, "depth", "*.png")))[:DEPTH_FRAMES]
    if not files:
        return None
    st = cam["streams"]["depth"]
    raw = np.stack([read_depth(f) for f in files]).astype(float)
    if raw.shape[1:] != (st["height"], st["width"]):
        raise ValueError(f"{rec}: {cid} depth is {raw.shape[2]}x{raw.shape[1]}, the calibration's {st['width']}x{st['height']}")
    raw[raw == 0] = np.nan
    seen = np.isfinite(raw).sum(0) * 2 > len(raw)
    med = np.zeros(raw.shape[1:])
    med[seen] = np.nanmedian(raw[:, seen], 0)
    dcam = DepthCam(st["K"], st["distortion"]["coeffs"], st["width"], st["height"], st["depth_bias"])
    P = dcam.points(dcam.metres(med))
    P = _apply(inv(np.asarray(cam["streams"]["color"]["pose"]["T_base_cam"], float)) @ np.asarray(st["pose"]["T_base_cam"], float), P)
    # where the depth's rays cross the board's plane, in the board's frame: inside its inner corners
    n, d = T[:3, 2], float(T[:3, 2] @ T[:3, 3])
    s = P @ n / d
    P, s = P[s > 0.1], s[s > 0.1]
    X = _apply(inv(T), P / s[:, None])
    c = board.getChessboardCorners()
    ok = ((X[:, :2] > c[:, :2].min(0)) & (X[:, :2] < c[:, :2].max(0))).all(1)
    if ok.sum() < MIN_DEPTH_PIXELS:
        return None
    return float(np.median(s[ok]))


def describe_board(b, path):
    return (f"{b['squares_x']}x{b['squares_y']} squares of {1000 * b['square_m']:.1f} mm, markers {1000 * b['marker_m']:.1f} mm, "
            f"{b['dictionary']} ({os.path.basename(path)})")


def _apply(T, P):
    return P @ T[:3, :3].T + T[:3, 3]


def difference(L, R, middle):
    """(deg, mm at the board's middle) between two poses of the board in one frame."""
    return pose_diff(L, R)[1], float(1000 * np.linalg.norm(_apply(L, middle) - _apply(R, middle)))


def left_from_right(views, obj, lens):
    """T_left_right of the colour cameras from board views [{camera: find_board's}], their lenses {camera: (K, dist)}
    held. On simulated boards at the 2026-12-20 poses this left the smallest held-out error of the three fits tried
    (this, the corners' rigid fit in 3D, the mean relative pose), at every noise and focal error."""
    import cv2
    O, L, R = [], [], []
    for v in views:
        ids, i, j = np.intersect1d(v["left"]["ids"], v["right"]["ids"], return_indices=True)
        if len(ids) >= MIN_CORNERS:
            O.append(obj[ids].astype(np.float32))
            L.append(v["left"]["uv"][i].astype(np.float32))
            R.append(v["right"]["uv"][j].astype(np.float32))
    if not O:
        return None
    r = cv2.stereoCalibrate(O, R, L, *lens["right"], *lens["left"], (0, 0), flags=cv2.CALIB_FIX_INTRINSIC)
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = r[5], np.ravel(r[6])
    return T


def compare(views, A, obj, lens):
    """views: {place: {camera: find_board's}}; A: {camera: T_base_color}; obj: the board's corners (n, 3).
    {place: dict(calibration=(deg, mm), leave_one_out=(deg, mm) or None)}."""
    middle = (obj.min(0) + obj.max(0)) / 2
    out = {}
    for name, v in views.items():
        E = left_from_right([w for n, w in views.items() if n != name], obj, lens)
        out[name] = dict(calibration=difference(A["left"] @ v["left"]["T"], A["right"] @ v["right"]["T"], middle),
                         leave_one_out=None if E is None else difference(v["left"]["T"], E @ v["right"]["T"], middle))
    return out


def within(d):
    return d is not None and d[0] <= MAX_DEG and d[1] <= MAX_MM


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python -m teleop_recon femto-board-check", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("recordings", nargs="+")
    ap.add_argument("--calib", required=True)
    ap.add_argument("--board", default=BOARD_DEFAULT)
    ap.add_argument("--out")
    a = ap.parse_args(argv)
    import cv2
    try:
        cams = schema.read(a.calib)["cameras"]
        A = {c: np.asarray(cams[c]["streams"]["color"]["pose"]["T_base_cam"], float) for c in CAMERAS}
        spec = json.load(open(a.board, encoding="utf-8"))
        board = load_board(a.board)
        obj = board.getChessboardCorners().astype(float)
        recs = [r.rstrip("/") for r in a.recordings]
        names = [os.path.basename(r) for r in recs]
        if len(set(names)) != len(names):
            raise ValueError("the same recording is named twice")
        found = {n: {c: find_board(board, r, c, cams[c]) for c in CAMERAS} for n, r in zip(names, recs)}
        for n, r in zip(names, recs):
            for c in CAMERAS:
                if "T" in found[n][c]:
                    found[n][c]["size_ratio"] = size_ratio(board, r, c, cams[c], found[n][c]["T"])
    except (OSError, ValueError, KeyError, TypeError, AttributeError, cv2.error) as e:
        print(f"error: {type(e).__name__}: {e}", file=sys.stderr)
        return 1
    res = compare({n: f for n, f in found.items() if all("T" in f[c] for c in CAMERAS)}, A, obj, {c: lens_of(cams[c]) for c in CAMERAS})
    fmt = lambda d: "not possible" if d is None else f"{d[0]:5.2f} deg {d[1]:5.1f} mm {'pass' if within(d) else 'FAIL'}"
    print(f"left Femto against right, limits {MAX_DEG:g} deg and {MAX_MM:g} mm at the board's middle; calibration {a.calib}")
    print(f"board assumed: {describe_board(spec, a.board)}")
    print(f"{'place':34s} {'calibration as given':26s} {'leave one out':26s} corners left/right, reprojection px, square measured mm")
    square = 1000 * spec["square_m"]
    mm = lambda f: "-" if f.get("size_ratio") is None else f"{square * f['size_ratio']:.1f}"
    for n, f in found.items():
        if n in res:
            print(f"{n:34s} {fmt(res[n]['calibration']):26s} {fmt(res[n]['leave_one_out']):26s} "
                  + "/".join(str(f[c]["corners"]) for c in CAMERAS) + ", " + "/".join(f"{f[c]['rms_px']:.2f}" for c in CAMERAS) + ", " + "/".join(mm(f[c]) for c in CAMERAS))
        else:
            print(f"{n:34s} NOT FOUND: " + "; ".join(f"{c} {f[c]['why']}" for c in CAMERAS if "why" in f[c]))
    bad = [k for k in ("calibration", "leave_one_out") if any(v[k] is not None and not within(v[k]) for v in res.values())]
    missing = [n for n in found if n not in res]
    sizes = {n: [f[c]["size_ratio"] for c in CAMERAS if f[c].get("size_ratio") is not None] for n, f in found.items()}
    wrong = [n for n, v in sizes.items() if any(abs(x - 1) > MAX_SIZE_ERROR for x in v)]
    unsized = [n for n in res if not sizes[n]]
    if wrong:
        code = EXIT_FAIL
        print(f"FAIL: the board is not the file's: its squares measure {square * float(np.median(sum((sizes[n] for n in wrong), []))):.1f} mm in the "
              f"depth, the file says {square:.1f} mm ({', '.join(wrong)}). The distances above mean nothing; give the right board file")
    elif bad:
        code = EXIT_FAIL
        print("FAIL: " + "; ".join({"calibration": "the calibration puts the two Femtos apart",
                                    "leave_one_out": "the board places do not agree with each other (a Femto moved between "
                                                     "them, or a board was not still)"}[k] for k in bad))
    elif missing or unsized or any(v["leave_one_out"] is None for v in res.values()):
        code = EXIT_CANNOT_TELL
        print("CANNOT TELL, which is not a pass: " + (
            f"the board was not found in both Femtos at {', '.join(missing)}" if missing else
            f"no depth on the board at {', '.join(unsized)}, so its size is not checked" if unsized else
            "one place alone, or too few corners seen by both, leaves nothing to fit"))
    else:
        code = 0
        print(f"PASS: {len(res)} places")
    if a.out:
        doc = dict(calib=os.path.abspath(a.calib), board=spec, limits=dict(deg=MAX_DEG, mm=MAX_MM, size=MAX_SIZE_ERROR), exit=code, places={
            n: dict(res.get(n, {}), **{c: {k: v for k, v in f[c].items() if k in ("corners", "rms_px", "size_ratio", "why")} for c in CAMERAS}) for n, f in found.items()})
        with open(a.out, "w", encoding="utf-8") as h:
            json.dump(doc, h, indent=1)
    return code


if __name__ == "__main__":
    sys.exit(main())
