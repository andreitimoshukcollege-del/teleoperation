"""One common correction of the arm camera's keyframe poses, measured against the fixed cameras.

The arm camera is placed by the joint readings, the fixed cameras by the calibration. When the two disagree, the arm
frames paint second copies of the objects beside the real ones (2026-12-20: 32 mm at the median, and two numbers for all
frames, the base yaw +3.8 and the shoulder +4.5 deg, took it to 4 mm). Per frame and fixed camera:

- the fixed camera's plate is drawn from the frame's pose over that camera's own median depth, so that little more than a
  shift is left between the drawing and the frame, and every drawn pixel has a base-frame point;
- SIFT matches between the two are kept where one camera pose explains them (PnP RANSAC).

correct() fits the two angles to all frames together (each counts the same), matches again from the corrected poses, and
judges the fit on frames it did not see. It moves the poses only when that makes them right; it never moves one frame on
its own (a frame's own shift mostly fits the object it was taken from).

Every frame gets pose_ok: True (its matches agree with the fixed cameras), False (they do not, or a joint was too fast:
used for nothing), None (nothing to check it with: the common correction only) and pose_residual_mm.
"""
import os
from concurrent.futures import ThreadPoolExecutor

import cv2
import numpy as np
import torch
from scipy.optimize import least_squares

from .device import DEV
from . import raster
from .geom import inv, project
from .prim import flying_free

JOINTS = (0, 1)             # the readings corrected (urdf slots): base yaw, shoulder
MAX_DEG = 8.0               # ... by at most this
GOOD_MM = 6.0               # poses whose median error is under this are right
GAIN = 1 / 2                # a correction must take the held-out frames' error under this share of the raw one
BAD_MM = 10.0               # a frame further off than this after the correction is used for nothing
FAST_DPS = 30.0             # ... and so is one taken while a joint turned faster than this
SPOT_M, SPOT_SHARE = 0.12, 0.9  # a correction rests on one spot when this share of its matched points lies this close to their middle
MIN_FRAMES = 4              # frames with matches needed to say anything
FOLDS = 5
MIN_MATCHES = 12
PNP_PX = 4.0
ROBUST_PX = 5.0             # the fit: errors above this count linearly
FACE_JUMP = 0.02            # a depth face whose corners differ by more than this share of their depth is an edge
FACE_COS = 0.2              # ... and one the fixed camera sees flatter than this carries no picture worth matching
SEEN_M = 0.01               # a drawn point is the plate's when the plate's own depth there is within this
MIN_DRAWN = 0.02            # share of the frame the drawing must cover
RADII_PX = (180, 60)        # matches are searched this far from the drawn place: from the raw poses, from the corrected
TURN_DEG = 35.0
FIRST = 3                   # the first round, from the raw poses, takes every third frame (all when too few of them match)
BATCH = 12
THREADS = min(8, max(4, (os.cpu_count() or 4) // 2))


# --------------------------------------------------------------------------------------------------------- evidence

def surface(view, med, inside):
    """The fixed camera's median depth as a mesh (V, F) in the base frame: no depth edges, no flat angles, and only
    where inside(points) holds."""
    ok = flying_free(med)
    h, w = med.shape
    v, u = np.nonzero(ok)
    P = view.backproject(u + 0.0, v + 0.0, med[v, u])
    keep = inside(P)
    v, u, P = v[keep], u[keep], P[keep]
    idx = np.full((h, w), -1)
    idx[v, u] = np.arange(len(P))
    a, b, c, d = idx[:-1, :-1], idx[:-1, 1:], idx[1:, 1:], idx[1:, :-1]
    F = np.concatenate([np.stack(t, -1)[(t[0] >= 0) & (t[1] >= 0) & (t[2] >= 0)] for t in ((a, c, b), (a, d, c))])
    if len(F) == 0:
        return P, F
    z = med[v, u][F]
    N = np.cross(P[F[:, 1]] - P[F[:, 0]], P[F[:, 2]] - P[F[:, 0]])
    look = P[F[:, 0]] - view.C
    cos = np.abs((N * look).sum(1)) / np.maximum(np.linalg.norm(N, axis=1) * np.linalg.norm(look, axis=1), 1e-12)
    return P, F[(np.ptp(z, axis=1) < FACE_JUMP * z.min(1)) & (cos > FACE_COS)]


class Plate:
    """A fixed camera's plate over its own depth, drawn from other poses."""

    def __init__(self, plate, view, med, inside):
        self.p = plate
        self.V, self.F = surface(view, med, inside)
        self.z = None if len(self.F) == 0 else \
            raster.render(self.V, self.F, plate["T"], plate["K"], plate["w"], plate["h"])[0][0].cpu().numpy()

    def depths(self, Ts, K, w, h):
        """The surface's depth from each of the poses Ts (None: there is none), for paint()."""
        if self.z is None:
            return [None] * len(Ts)
        return [z for s in range(0, len(Ts), BATCH)
                for z in raster.render(self.V, self.F, np.stack(Ts[s:s + BATCH]), K, w, h)[0].cpu().numpy()]

    def paint(self, T, K, z):
        """(picture, where it is drawn, depth) from the pose T, where the surface has the depth z."""
        p, (h, w) = self.p, z.shape
        v, u = np.nonzero(z > 0)
        uv, zp = project(p["K"], p["T"], lift(K, T, np.stack([u, v], 1), z[v, u]))
        i = np.round(uv).astype(int)
        ok = (zp > 0.05) & (i[:, 0] >= 0) & (i[:, 0] < p["w"]) & (i[:, 1] >= 0) & (i[:, 1] < p["h"])
        ok[ok] = p["valid"][i[ok, 1], i[ok, 0]] & (np.abs(self.z[i[ok, 1], i[ok, 0]] - zp[ok]) < SEEN_M)
        mx, my = np.full((h, w), -1, np.float32), np.full((h, w), -1, np.float32)
        mx[v[ok], u[ok]], my[v[ok], u[ok]] = uv[ok, 0], uv[ok, 1]
        return cv2.remap(p["img"], mx, my, cv2.INTER_LINEAR), mx >= 0, z


def lift(K, T, uv, z):
    """Base-frame points of pixels uv (n, 2) at camera depth z."""
    X = np.stack([(uv[:, 0] - K[0, 2]) / K[0, 0] * z, (uv[:, 1] - K[1, 2]) / K[1, 1] * z, z], 1)
    return (X - T[:3, 3]) @ T[:3, :3]


def features(img, ok):
    """(pixels, angles, descriptors) of img's SIFT points well inside ok; None without enough of them."""
    g = cv2.createCLAHE(3, (8, 8)).apply(cv2.cvtColor(img, cv2.COLOR_RGB2GRAY))
    ks, D = cv2.SIFT_create(2500, contrastThreshold=0.01).detectAndCompute(
        g, cv2.erode(ok.astype(np.uint8) * 255, np.ones((9, 9), np.uint8), borderValue=0))
    if D is None or len(ks) < MIN_MATCHES:
        return None
    return np.array([k.pt for k in ks]), np.array([k.angle for k in ks]), D


def pairs(a, b, radius, ratio=0.8):
    """(i, j) of a's and b's features that match: the best descriptor within radius px and TURN_DEG, clearly better than
    the next one elsewhere."""
    t = lambda x: torch.as_tensor(x, dtype=torch.float32, device=DEV)
    pa, pb, da, db = t(a[0]), t(b[0]), t(a[2]), t(b[2])
    D = torch.cdist(da, db)
    turn = (t(a[1])[:, None] - t(b[1])[None] + 180) % 360 - 180
    D[(torch.cdist(pa, pb) > radius) | (turn.abs() > TURN_DEG)] = float("inf")
    d1, j = D.min(1)
    D[torch.cdist(pb[j], pb) < 4] = float("inf")          # the same spot found twice is no rival
    ok = (d1 < 300) & (d1 < ratio * D.min(1).values.clamp(max=450))
    i = torch.nonzero(ok)[:, 0]
    return i.cpu().numpy(), j[i].cpu().numpy()


def evidence(keys, Ts, feats, plates, radius):
    """{keyframe index: {fixed camera: (pixels in the frame, base-frame points)}} with the frames drawn from the poses Ts."""
    out = {}
    use = [j for j in range(len(keys)) if feats[j] is not None]
    if not use:
        return out
    K, w, h = keys[0]["K"], keys[0]["w"], keys[0]["h"]
    for cid, pl in plates.items():
        zs = pl.depths([Ts[j] for j in use], K, w, h)

        def one(x):
            j, z = x
            if z is None:
                return None
            d = pl.paint(Ts[j], K, z)
            if d[1].mean() < MIN_DRAWN:
                return None
            f = features(d[0], d[1])
            if f is None:
                return None
            i, k = pairs(feats[j], f, radius)
            if len(i) < MIN_MATCHES:
                return None
            uv, at = feats[j][0][i], f[0][k]
            px = np.round(at).astype(int)
            X = lift(K, Ts[j], at, d[2][px[:, 1], px[:, 0]])
            try:
                good, _, _, inl = cv2.solvePnPRansac(X, uv, K, None, iterationsCount=2000, reprojectionError=PNP_PX,
                                                     confidence=0.999)
            except cv2.error:           # points no pose can be computed from (all in one spot or line)
                return None
            if not good or inl is None or len(inl) < MIN_MATCHES:
                return None
            return uv[inl[:, 0]], X[inl[:, 0]]
        with ThreadPoolExecutor(THREADS) as ex:
            for j, m in zip(use, ex.map(one, zip(use, zs))):
                if m is not None:
                    out.setdefault(j, {})[cid] = m
    return out


# -------------------------------------------------------------------------------------------------------------- fit

def moved(q, p):
    """The joint readings q with the correction p (rad) added."""
    q = np.array(q, float)
    q[list(JOINTS)] += p
    return q


def pose(robot, k, p):
    """T_cam_base of keyframe k with the correction p, on top of the move its depth found (build.keys_from_depth)."""
    cam = k["cam"]
    T = cam.T_color_base(robot.link_transforms(moved(k["q"], p))[cam.link])
    return T @ inv(k["move"]) if "move" in k else T


def error_mm(robot, k, ev, p):
    """How far keyframe k's matches lie from where the fixed cameras put them (mm at their depth): the median, of the
    fixed camera that agrees least."""
    out = []
    for uv, X in ev.values():
        P, z = project(k["K"], pose(robot, k, p), X)
        out.append(np.median(np.linalg.norm(P - uv, axis=1) * np.abs(z)) / k["K"][0, 0] * 1000)
    return float(max(out))


def fit(robot, keys, ev, js):
    """The correction (rad) that fits the frames js best; each frame weighs the same, and so do its fixed cameras."""
    def res(p):
        r = []
        for j in js:
            T = pose(robot, keys[j], np.radians(p))
            for uv, X in ev[j].values():
                d = project(keys[j]["K"], T, X)[0] - uv
                e = np.maximum(np.linalg.norm(d, axis=1, keepdims=True), 1e-9) / ROBUST_PX
                # a point far off counts by its distance, not the square of it
                r.append(d * np.sqrt(2 * (np.sqrt(1 + e * e) - 1)) / e / np.sqrt(len(uv) * len(ev[j])))
        return np.concatenate(r).ravel()
    n = len(JOINTS)
    return np.radians(least_squares(res, np.zeros(n), bounds=(-MAX_DEG, MAX_DEG)).x)


def held_out(robot, keys, ev):
    """{frame: its error (mm) under the correction fitted without it}."""
    js = sorted(ev)
    k = min(FOLDS, len(js))
    out = {}
    for a in range(k):
        p = fit(robot, keys, ev, [j for i, j in enumerate(js) if i % k != a])
        out.update({j: error_mm(robot, keys[j], ev[j], p) for j in js[a::k]})
    return out


def one_spot(ev):
    """Whether (nearly) all matched points lie on one spot, about one object. Had that object moved between the fixed
    cameras' pictures and the arm's, the correction would be wrong by as much, and nothing here could tell."""
    X = np.concatenate([X for e in ev.values() for _, X in e.values()])
    return bool((np.linalg.norm(X - np.median(X, 0), axis=1) < SPOT_M).mean() >= SPOT_SHARE)


def correct(keys, plates, robot, log=print, by="depth"):
    """Judge and correct the keyframes (dicts with img, valid, K, T, w, h, q, joint_speed in rad/s, cam); plates:
    {fixed camera: Plate}. Sets pose_ok and pose_residual_mm on every one and T on the corrected ones; returns the
    summary for the scores. state: "corrected", "right as read", "placed by its depth" (too few matches to judge what
    armdepth.py found; its depth_ok counts; by="pictures": what armplace.py found from the pictures alone), or "left out"
    (every frame's pose_ok is False)."""
    fast = [float(np.degrees(k["joint_speed"])) > FAST_DPS for k in keys]
    known = [bool(np.isfinite(k["q"]).all() and np.isfinite(k["T"]).all()) for k in keys]     # no pose without a reading
    raw = [k["T"] for k in keys]
    with ThreadPoolExecutor(THREADS) as ex:
        feats = list(ex.map(lambda x: None if x[1] or not x[2] else features(x[0]["img"], x[0]["valid"]), zip(keys, fast, known)))
    p = np.zeros(len(JOINTS))
    ev = evidence(keys, raw, [f if j % FIRST == 0 else None for j, f in enumerate(feats)], plates, RADII_PX[0])
    if len(ev) < MIN_FRAMES:
        ev.update(evidence(keys, raw, [f if j % FIRST else None for j, f in enumerate(feats)], plates, RADII_PX[0]))
    if len(ev) >= MIN_FRAMES:
        q = fit(robot, keys, ev, sorted(ev))
        ev = evidence(keys, [pose(robot, k, q) for k in keys], feats, plates, RADII_PX[1])
    med = lambda e: float(np.median(list(e.values())))
    seen = {c: sum(c in e for e in ev.values()) for c in plates}
    out = dict(frames=len(keys), frames_with_matches=len(ev), matched_per_camera=seen, too_fast=int(sum(fast)),
               without_joints=known.count(False))
    why = None
    if len(ev) < MIN_FRAMES:
        state, why = "left out", f"only {len(ev)} of {len(keys)} frames match the fixed cameras' pictures ({MIN_FRAMES} needed)"
        if any("depth_ok" in k for k in keys):
            state = f"placed by its {by}"       # nothing here can judge: their own verdict counts
    else:
        before = {j: error_mm(robot, keys[j], ev[j], p) for j in ev}
        out["raw_mm"] = before_mm = round(med(before), 1)
        if med(before) < GOOD_MM:
            state = "right as read"
        else:
            held = held_out(robot, keys, ev)
            q = fit(robot, keys, ev, sorted(ev))
            good = [j for j in sorted(ev) if error_mm(robot, keys[j], ev[j], q) <= BAD_MM]
            if len(good) >= MIN_FRAMES:
                q = fit(robot, keys, ev, good)
            out.update(held_out_mm=round(med(held), 1), yaw_deg=round(float(np.degrees(q[0])), 2),
                       shoulder_deg=round(float(np.degrees(q[1])), 2))
            if min(seen.values()) < MIN_FRAMES:
                # one fixed camera alone always agrees with itself, also when it is the one that stands wrong
                state, why = "left out", (f"{before_mm} mm off as read, and a correction needs {MIN_FRAMES} frames that match each "
                                          f"fixed camera: {', '.join(f'{c} {n}' for c, n in seen.items())}")
            elif np.degrees(np.abs(q)).max() > MAX_DEG - 0.05:
                state, why = "left out", f"the correction reaches its limit of {MAX_DEG:g} deg"
            elif med(held) >= min(GOOD_MM, GAIN * med(before)):
                state, why = "left out", (f"no common correction explains them: {med(before):.1f} mm off as read, "
                                          f"{med(held):.1f} mm on frames held out of the fit")
            else:
                state, p = "corrected", q
                out["one_spot"] = one_spot(ev)
    for j, k in enumerate(keys):
        e = error_mm(robot, k, ev[j], p) if j in ev else None
        k["pose_residual_mm"] = None if e is None else round(e, 1)
        k["pose_ok"] = False if state == "left out" or fast[j] or not known[j] or (e is not None and e > BAD_MM) else None if e is None else True
        if state == f"placed by its {by}" and k["pose_ok"] is not False:
            k["pose_ok"] = k.get("depth_ok", False)
        if state == "corrected":
            k["T"], k["q"] = pose(robot, k, p), moved(k["q"], p)
    if state == "corrected":
        out["residual_mm"] = round(med({j: keys[j]["pose_residual_mm"] for j in ev}), 1)
    ok = [k["pose_ok"] for k in keys]
    out.update(state=state, checked=ok.count(True), unchecked=ok.count(None), bad=ok.count(False))
    if why:
        out["why"] = why
    s = f"  arm camera: {state}" + (f" ({why})" if why else "")
    if state == "corrected":
        s += (f": yaw {out['yaw_deg']:+.2f}, shoulder {out['shoulder_deg']:+.2f} deg; {out['raw_mm']} -> {out['residual_mm']} mm, "
              f"held out {out['held_out_mm']} mm")
    elif state == "right as read":
        s += f": {out['raw_mm']} mm"
    if out.get("one_spot"):
        s += "; it rests on one spot of the scene alone: wrong if that object moved during the recording"
    log(s + f"; frames checked {out['checked']}, without matches {out['unchecked']}, not used {out['bad']}")
    return out
