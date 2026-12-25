"""Do the two Femtos put the table at one place? Part of `calibrate`, after both passed their own checks.

Each Femto is fitted to the arm on its own, so both can pass and still disagree (2026-12-20: 4 degrees apart). This
measures the disagreement with the build's own means: each Femto's robot-free static depth (Build.static_cloud) and the
support-plane step of register.py, left against right: the tilt between the two tables and their height difference.

The table shows only that. A turn about the vertical or a shift along the table leaves both planes where they are, so a
small tilt here is no agreement. And on a table seen badly the plane itself is unsure (2026-12-03). So there are two
results, never a third called "agree":

  apart       the recording's two halves give the same tilt and height (HALF_DEG, HALF_MM), and the whole recording's is
              over LIMIT_DEG or LIMIT_MM
  not shown   anything else. `just femto-board-check` is the check that sees all six directions

The coloured ICP that the build runs after the plane step is printed but judges nothing: with the Femtos facing each
other it slides along the table and can settle on a wrong answer (tests/test_register.py).
"""
import numpy as np

LIMIT_DEG, LIMIT_MM = 1.0, 10.0
HALF_DEG, HALF_MM = LIMIT_DEG / 3, LIMIT_MM / 3      # 0.33 deg, 3.3 mm
APART, NOT_SHOWN = "apart", "not shown"
BOARD_CHECK = "just femto-board-check"


def _tilt_between(Ta, Tb):
    """Degrees between two plane corrections: the tilts compared with their directions, not only their sizes."""
    R = Ta[:3, :3].T @ Tb[:3, :3]
    return float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))))


def judge(whole, first, second):
    """Each argument is register.plane_align's (T, info), T None without a plane. Returns the result's dict."""
    out = {"result": NOT_SHOWN, "limits": {"tilt_deg": LIMIT_DEG, "height_mm": LIMIT_MM,
                                           "halves_tilt_deg": round(HALF_DEG, 3), "halves_height_mm": round(HALF_MM, 2)},
           "whole": whole[1] or None, "halves": [first[1] or None, second[1] or None]}
    if whole[0] is None or first[0] is None or second[0] is None:
        return dict(out, why="a Femto sees too little of the table")
    dt = _tilt_between(first[0], second[0])
    dh = abs(first[1]["height_mm"] - second[1]["height_mm"])
    out["halves_differ"] = {"tilt_deg": round(dt, 3), "height_mm": round(dh, 2)}
    tilt, height = whole[1]["tilt_deg"], whole[1]["height_mm"]
    if dt > HALF_DEG or dh > HALF_MM:
        return dict(out, why=f"the recording's two halves differ by {dt:.2f} deg and {dh:.1f} mm")
    if tilt > LIMIT_DEG or abs(height) > LIMIT_MM:
        return dict(out, result=APART, why=f"their tables are {tilt:.2f} deg and {abs(height):.1f} mm apart")
    return dict(out, why="the table shows no tilt or height over the limits, and cannot show a turn about the vertical "
                         "or a shift along it")


def halves(frames):
    """Two lists of CamFrames: each camera's depth frames, first and second half of the recording."""
    import copy
    out = ([], [])
    for cf in frames:
        n = len(cf.depth_t)
        for part, s in zip(out, (slice(0, n // 2), slice(n // 2, n))):
            c = copy.copy(cf)
            c.depth_t, c.depth_paths, c.qd = cf.depth_t[s], cf.depth_paths[s], cf.qd[s]
            part.append(c)
    return out


def clouds(recordings, calib, takes_root=None, jlogs=None):
    """[{camera id: (points, colours)}] for the whole recording, its first half and its second half."""
    from ..build import Build
    b = Build(recordings, calib, None, jlogs=jlogs, takes_root=takes_root, allow_failed_calib=True, room=False,
              surroundings=False, cameras=["left", "right"], log=lambda *a: None)
    b.load()
    b.plates()
    out, frames = [], b.frames
    for part in (frames, *halves(frames)):
        b.frames = part
        out.append({c: b.static_cloud(c) for c in ("left", "right")})
    return out


def measure(parts, seed=0):
    """judge() on clouds()'s result, with the whole recording's ICP added for the record."""
    from .. import register as rg

    def plane(c):
        l, r = c["left"][0], c["right"][0]
        return (None, {}) if l is None or r is None else rg.plane_align(l, r, seed=seed)
    out = judge(*(plane(c) for c in parts))
    if out["whole"]:
        T, info = rg.refine(*parts[0]["left"], *parts[0]["right"])
        out["icp_not_judged"] = dict(info.get("icp") or {}, rotation_deg=round(rg.describe(T)[0], 3))
    return out


def lines(r):
    """What the operator reads."""
    def f(p):
        return "no plane" if not p else f"tilt {p['tilt_deg']:.2f} deg, height {p['height_mm']:+.1f} mm"
    head = ("THE FEMTOS ARE APART" if r["result"] == APART else "the Femtos' agreement was NOT SHOWN") + f": {r['why']}"
    head = f"[femtos] {head}. Check with the board: {BOARD_CHECK}"
    if "halves" not in r:
        return [head]
    return [f"[femtos] left table against right: {f(r['whole'])}; first half {f(r['halves'][0])}, second half "
            f"{f(r['halves'][1])}; ICP (not judged) {r.get('icp_not_judged')}",
            head]
