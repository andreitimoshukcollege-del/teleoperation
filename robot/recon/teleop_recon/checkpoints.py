"""gripper_link check points for the scan's manifest: joint readings with gripper_link's pose in base_link by the build's
own FK (the URDF with the calibrated joint offsets). The headset preview runs RobotArm's FK on the same readings with
the scan's joint offsets and fails when the two disagree: the scan's frame is then not base_link as the headset reads it.

One point is the build's still moment (the arm's pose while the fixed cameras recorded the scene), the rest are the
readings farthest apart from it and from each other (farthest-point picks over yaw, shoulder, elbow and wrist)."""
import os

import numpy as np

from .urdf import MOTORS

STILL_SPEED = 0.02     # rad/s: the arm counts as still below this joint speed (max over yaw..wrist)
N_POINTS = 4


def quat_xyzw(R):
    """Unit quaternion (x, y, z, w), w >= 0, of a rotation matrix."""
    m = np.asarray(R, float)
    tr = np.trace(m)
    if tr > 0:
        s = 2.0 * np.sqrt(tr + 1.0)
        q = np.array([(m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, 0.25 * s])
    else:
        i = int(np.argmax(np.diag(m)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2.0 * np.sqrt(max(1e-12, 1.0 + m[i, i] - m[j, j] - m[k, k]))
        q = np.zeros(4)
        q[i] = 0.25 * s
        q[j] = (m[j, i] + m[i, j]) / s
        q[k] = (m[k, i] + m[i, k]) / s
        q[3] = (m[k, j] - m[j, k]) / s
    q /= np.linalg.norm(q)
    return q if q[3] >= 0 else -q


def _still_index(t, q, window, speed=STILL_SPEED):
    """(row, seconds) of the middle of the longest still run of readings inside window (t0, t1), or None."""
    sel = np.flatnonzero((t >= window[0]) & (t <= window[1]))
    if len(sel) < 2:
        return (int(sel[0]), 0.0) if len(sel) else None
    ts, qs = t[sel], q[sel, :4]
    sp = np.r_[np.abs(np.diff(qs, axis=0)).max(1) / np.maximum(np.diff(ts), 1e-6), 0.0]
    still = sp < speed
    best, k = None, 0
    while k < len(sel):
        if not still[k]:
            k += 1
            continue
        e = k
        while e + 1 < len(sel) and still[e + 1]:
            e += 1
        dur = ts[min(e + 1, len(ts) - 1)] - ts[k]
        if best is None or dur > best[1]:
            best = ((k + e + 1) // 2, dur)
        k = e + 1
    if best is None:
        return int(sel[len(sel) // 2]), 0.0
    return int(sel[min(best[0], len(sel) - 1)]), float(best[1])


def pick(sources, n=N_POINTS, speed=STILL_SPEED):
    """[(source index, row, is_still)]. sources: [dict(t (m,), q (m, 6) readings in urdf.MOTORS order, window (t0, t1)
    the fixed cameras' frames or None, const bool)]. The still moment: a constant (arm-still) source first, else the
    longest still run inside a source's window; then n - 1 farthest-point picks over every reading."""
    still = None
    for i, s in enumerate(sources):
        if s.get("const"):
            still = (i, 0, np.inf)
            break
    if still is None:
        for i, s in enumerate(sources):
            if s.get("window") is None:
                continue
            r = _still_index(np.asarray(s["t"]), np.asarray(s["q"]), s["window"], speed)
            if r is not None and (still is None or r[1] > still[2]):
                still = (i, r[0], r[1])
    if still is None:
        still = (0, 0, 0.0)
    rows = [(i, r) for i, s in enumerate(sources) for r in range(0 if s.get("const") else len(s["t"]))
            if not s.get("const") or r == 0]
    rows = rows or [(still[0], still[1])]
    Q = np.array([sources[i]["q"][r][:4] for i, r in rows], float)
    q0 = np.asarray(sources[still[0]]["q"][still[1]][:4], float)
    out = [(still[0], still[1], True)]
    dmin = np.linalg.norm(Q - q0, axis=1)
    for _ in range(n - 1):
        j = int(np.argmax(dmin))
        if dmin[j] < 1e-3:
            break
        out.append((rows[j][0], rows[j][1], False))
        dmin = np.minimum(dmin, np.linalg.norm(Q - Q[j], axis=1))
    return out


def entry(robot, q, source):
    """One manifest check point: the readings (profile radians by motor id) and gripper_link in base_link by the
    build's FK (robot.link_transforms adds the calibrated offsets)."""
    T = robot.link_transforms(np.asarray(q, float))["gripper_link"]
    return {"link": "gripper_link", "joints_rad": {str(m): float(q[k]) for k, m in enumerate(MOTORS)},
            "xyz": [round(float(x), 6) for x in T[:3, 3]],
            "quat_xyzw": [round(float(x), 6) for x in quat_xyzw(T[:3, :3])], "source": source}


def describe(src, row, still):
    """The entry's source text: the recording, the take and jlog, the reading's time."""
    rec = os.path.basename(str(src.get("rec", "")).rstrip("/"))
    path = str(src.get("path") or "")
    if src.get("const"):
        txt = f"{rec} {os.path.basename(path)} (the arm still; femto_record's joint probe)"
    else:
        take = os.path.basename(os.path.dirname(path))
        txt = (f"{rec} take {take} {os.path.basename(path)} FR sensed t={float(src['t'][row]):.6f} s "
               f"(CLOCK_MONOTONIC)")
    return txt + ("; the build's still moment (the arm while the fixed cameras recorded the scene)" if still else "")


def check_points(robot, sources, n=N_POINTS, speed=STILL_SPEED):
    """The manifest's check_points list for sources (see pick; each also with rec and path for the text)."""
    return [entry(robot, sources[i]["q"][r], describe(sources[i], r, st)) for i, r, st in pick(sources, n, speed)]
