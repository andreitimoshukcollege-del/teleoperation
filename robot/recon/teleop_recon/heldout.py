"""A fitted shape replaces an object's measured mesh only if it passes a held-out test (ADR 0040 amendment 3 item 1).

The test asks two things of the fitted shape:
- silhouette IoU against the object's SAM masks in views the fit never saw;
- depth residual: the median |SDF| of the object's measured points (the fused surface's points over its footprint)
  against the shape.

Which views are held out depends on the cameras that took part:
- fixed cameras and the wrist camera: the fit sees every fixed camera and half of the wrist keyframes, and the other
  half is held out. The wrist pose carries timing and mount error, so each held-out view gets its own bounded shift
  search, and the IoU after it is the score. The IoU at zero shift is reported too.
- fixed cameras only: leave one camera out. Refit without it, then score that camera.
- the wrist camera only: alternate keyframes go to the fit and to the test.

Before that, when fixed cameras and wrist views both see the object, a quick fit on the fixed cameras alone screens the
wrist masks: one that does not reach VIEW_AGREE against it after the shift search is dropped from the fit and the test.
The screen only removes masks that are plainly wrong; it is the one place the test's views depend on a fit.

Then a comparison on the fixed cameras themselves, at zero shift: their poses are the trusted ones, so a shape that
cannot match their masks has the wrong family, however well it does in shifted wrist views (the 12-15 spiky toy passed
the wrist test as a superquadric blob at 0.74 in the fixed cameras). The measured alternatives (the visual hull carved
from the masks, hull.py, and the fused surface over the footprint) are scored the same way: median IoU per fixed camera,
the weakest camera counting. One that beats the shape by more than MEAS_MARGIN replaces it (choose()); a shape that
failed the held-out test is replaced by the best alternative.

THRESHOLDS ARE PLACEHOLDERS. The ADR has them set on the twin, where the truth is known (ADR 0038 section V). Until
then: IoU >= 0.72 (median over the held-out views) and median |SDF| <= 6 mm.
"""
import copy
import math

import cv2
import numpy as np
import torch
from scipy.fft import next_fast_len

from .device import DEV, gpu_error
from . import raster, creases, depthcheck, fitpool
from .prim import Fitter, hyp_mesh, Hyps, t32

IOU_MIN = 0.72        # placeholder, to be set on the twin
SDF_MAX_M = 0.006     # placeholder, to be set on the twin
SHIFT_MAX_PX = 40     # held-out wrist views: bounded shift search
MIN_HELD_PX = 150     # a held-out mask smaller than this is not scored
MEAS_MARGIN = 0.03    # a measured alternative's weakest fixed-camera IoU may beat the shape's by at most this
VIEW_AGREE = 0.5      # a wrist mask whose IoU with the fixed cameras' fit (after its shift search) is below this is a
                      # bad mask (the shadow taken in, a neighbour, the table) and leaves both the fit and the test


def shape_mesh(res, hyp, n=20):
    """Watertight mesh (V base, F) of the fit's best hypothesis."""
    return hyp_mesh(hyp, res["best"], res["Tbp"], n=n)


def silhouette(V, F, view):
    _, tri, _ = raster.render(V, F, view.T, view.K, view.w, view.h)
    return (tri[0] >= 0).cpu().numpy()


def iou_shift(pred, mask, ignore=None, max_shift=0, step=2):
    """(IoU at zero shift, best IoU over integer shifts |t| <= max_shift (step px), best t). Ignored pixels count for
    neither side."""
    W = np.ones_like(mask, bool) if ignore is None else ~ignore
    pred, M = np.asarray(pred, bool), mask & W
    area = int(np.count_nonzero(M))
    iou = lambda inter, n: float(np.float32(inter) / np.float32(max(n + area - inter, 1)))   # n: the shifted mask's pixels
    i0 = iou(int(np.count_nonzero(pred & M)), int(np.count_nonzero(pred & W)))
    best, bt = i0, (0, 0)
    ys, xs = np.nonzero(pred.any(1))[0], np.nonzero(pred.any(0))[0]
    if max_shift > 0 and len(ys):
        n_in, n_all = _shift_counts(pred, M, W, ys, xs, max_shift)
        # coarse then fine
        for st, rng, c in ((max(step, 4), max_shift, (0, 0)), (1, max(step, 4), None)):
            cx, cy = c if c is not None else bt
            for dy in range(-rng, rng + 1, st):
                for dx in range(-rng, rng + 1, st):
                    tx, ty = cx + dx, cy + dy
                    if abs(tx) > max_shift or abs(ty) > max_shift:
                        continue
                    v = iou(int(n_in[ty + max_shift, tx + max_shift]), int(n_all[ty + max_shift, tx + max_shift]))
                    if v > best:
                        best, bt = v, (tx, ty)
    return i0, best, bt


def _shift_counts(pred, M, W, ys, xs, r):
    """Pixels of pred, moved by every (dy, dx) within r, that lie in M and in W: two (2r+1, 2r+1) arrays, by one FFT
    correlation over pred's box (ys, xs: its rows and columns) grown by r. Double precision: the counts are whole."""
    y0, x0, h, w = ys[0], xs[0], ys[-1] - ys[0] + 1, xs[-1] - xs[0] + 1
    size = [next_fast_len(int(k) + 2 * r, real=True) for k in (h, w)]
    box = np.zeros((3, h + 2 * r, w + 2 * r), np.float32)
    box[0, :h, :w] = pred[y0:y0 + h, x0:x0 + w]
    H, Wd = pred.shape
    a, b = max(0, y0 - r), max(0, x0 - r)
    c, d = min(H, y0 + h + r), min(Wd, x0 + w + r)
    for k, m in ((1, M), (2, W)):
        box[k, a - y0 + r:c - y0 + r, b - x0 + r:d - x0 + r] = m[a:c, b:d]
    f = torch.fft.rfft2(torch.as_tensor(box, device=DEV).double(), s=size)
    n = torch.fft.irfft2(f[1:] * f[0].conj(), s=size)[:, :2 * r + 1, :2 * r + 1]
    return n.round().long().cpu().numpy()


def pose_ious(Vs, F, sil, batch=32):
    """Zero-shift IoU (B, views) of the mesh in B poses (Vs (B, n, 3), base frame) with every mask of sil: iou_shift's
    figures, the poses rendered together."""
    out = np.zeros((len(Vs), len(sil)))
    for k, (view, m, ign) in enumerate(sil):
        W = torch.as_tensor(np.ones_like(m, bool) if ign is None else ~ign, device=DEV)
        M = torch.as_tensor(m, device=DEV) & W
        area = int(M.sum())
        for s in range(0, len(Vs), batch):
            V = Vs[s:s + batch]
            P = raster.render(V, F, np.repeat(view.T[None], len(V), 0), view.K, view.w, view.h)[1] >= 0
            n = torch.stack([(P & M).sum((1, 2)), (P & W).sum((1, 2))]).cpu().numpy()
            out[s:s + batch, k] = n[0].astype(np.float32) / np.maximum(n[1] + area - n[0], 1).astype(np.float32)
    return out


def sdf_residual(hyp, i, Tbp, P_base):
    """Median and p90 |SDF| (m) of measured points P_base (n,3) against hypothesis i."""
    if len(P_base) == 0:
        return float("nan"), float("nan")
    Tpb = np.linalg.inv(Tbp)
    Pp = P_base @ Tpb[:3, :3].T + Tpb[:3, 3]
    sub = Hyps([hyp.kinds[i]], hyp.raw[i:i + 1].detach())
    with torch.no_grad():
        s = sub.sdf(t32(Pp)[None])[0].abs().cpu().numpy()
    return float(np.median(s)), float(np.percentile(s, 90))


def score(V, F, held, shift_groups=("wrist",)):
    """Per held-out view {name, iou0, iou, t}; held: [(PinView, mask, ignore)]."""
    out = []
    for view, m, ign in held:
        if m.sum() < MIN_HELD_PX:
            continue
        pred = silhouette(V, F, view)
        ms = SHIFT_MAX_PX if view.group in shift_groups else 0
        i0, ib, t = iou_shift(pred, m, ign, ms)
        out.append(dict(view=view.name, group=view.group, iou0=round(i0, 4), iou=round(ib, 4), t_px=list(t)))
    return out


def fixed_ious(V, F, sil):
    """{fixed camera: median zero-shift IoU of mesh (V, F) over that camera's masks}; sil: [(PinView, mask, ignore)]."""
    by = {}
    if V is None or len(F) == 0:
        return by
    for view, m, ign in sil:
        if view.group == "wrist" or m.sum() < MIN_HELD_PX:
            continue
        i0, _, _ = iou_shift(silhouette(V, F, view), m, ign, 0)
        by.setdefault(view.group, []).append(i0)
    return {g: round(float(np.median(v)), 4) for g, v in sorted(by.items())}


def choose(shape_ok, shape, alts, margin=MEAS_MARGIN):
    """(kind, why): the part the build keeps for one object. shape_ok: the shape passed the held-out test; shape:
    fixed_ious of the shape; alts: {name: fixed_ious} of the measured alternatives (the visual hull, the fused
    surface), in order of preference. A part's score is its mean IoU over the fixed cameras (each camera once). The
    shape stays when it passed and no alternative beats its score by more than margin; otherwise the alternative with
    the best score (or the shape, if it is still best)."""
    lo = {k: float(np.mean(list(v.values()))) for k, v in alts.items() if v}
    s_lo = float(np.mean(list(shape.values()))) if shape else None
    best = max(lo, key=lambda k: lo[k]) if lo else None
    if shape_ok:
        if best is None or s_lo is None or lo[best] <= s_lo + margin:
            return "shape", ""
        return best, f"the {best} matches the fixed cameras better ({lo[best]:.3f} vs {s_lo:.3f})"
    if best is None:
        return "measured", ""
    return best, f"fixed cameras: {best} {lo[best]:.3f}" + (f", shape {s_lo:.3f}" if s_lo is not None else "")


SHARP_IOU = 0.85      # sharp outlines: a kept part under this in its worst fixed camera ...
SHARP_GAIN = 0.05     # ... gives way to the hull when that is better there by this


DEPTH_SURE = 0.01     # a fitted shape with under this share of missing and extra pixels is what the depth sees

FEW_VIEWS = 3         # a hull of fewer outlines than this is not carved from the sides they leave open


def lone_outline(ious):
    """Whether one fixed camera alone has an outline: the hull matches it whatever the thing is, and runs on along its rays."""
    return len(ious.get("hull") or ()) == 1


def by_depth(shape_ok, sc, ious):
    """depthcheck.choose; the measured surface is not charged against a hull that nothing but the depth bounds."""
    return depthcheck.choose(shape_ok, sc, measured_handicap=0.0 if lone_outline(ious) else depthcheck.MEASURED_HANDICAP_M)


def outline_hull(keep, ious, limit=SHARP_IOU, depth=None):
    """Whether the hull replaces the kept part, where every fixed camera's mask is a sharp outline (sharp.py). The choice
    by held-out depth cannot tell the shapes of a small object apart: a peg 8 mm wide is two pixels of a depth
    camera, whose edges are flying pixels. The outline shows it. ious: {name: fixed_ious}; limit: the worst IoU from which
    the kept part stays; depth: depthcheck.scores. A fitted shape that the held-out depth confirms and the hull
    contradicts stays: there the outline is wrong (it left out a picture printed on a book's cover), not the shape."""
    lo = {k: min(v.values()) for k, v in ious.items() if v}
    d = depth or {}
    if lone_outline(ious):          # its hull matches it by construction: only a shape that misses it altogether gives way
        limit = IOU_MIN if keep == "shape" else 0.0
    if keep == "shape" and keep in d and "hull" in d and d[keep]["missing"] + d[keep]["extra"] <= DEPTH_SURE and \
            d["hull"]["err_mm"] > d[keep]["err_mm"] + depthcheck.MARGIN_M * 1000:
        return False
    return keep != "hull" and "hull" in lo and keep in lo and lo[keep] < limit and lo["hull"] >= lo[keep] + SHARP_GAIN


def shape_over_few_views(ious, depth, margin=depthcheck.MARGIN_M):
    """Whether a fitted shape that failed its held-out test still stands before a hull of fewer than FEW_VIEWS outlines.
    Such a hull matches its own outlines whatever the object is and runs on to where they meet behind it, so a small
    lead of it proves nothing: it takes a shape that is wrong, its worst outline under IOU_MIN or its held-out depth
    error more than margin above the hull's. ious: {name: fixed_ious}; depth: depthcheck.scores."""
    s = ious.get("shape")
    if not s or min(s.values()) < IOU_MIN:
        return False
    return not ("shape" in depth and "hull" in depth) or \
        depth["shape"]["err_mm"] <= depth["hull"]["err_mm"] + margin * 1000


def decide(views, sdf_med, iou_min=IOU_MIN, sdf_max=SDF_MAX_M):
    if not views:
        return False, "no held-out view"
    med = float(np.median([v["iou"] for v in views]))
    if med < iou_min:
        return False, f"held-out IoU {med:.3f} < {iou_min}"
    if not np.isfinite(sdf_med) or sdf_med > sdf_max:
        return False, f"depth residual {sdf_med * 1000:.1f} mm > {sdf_max * 1000:.0f} mm"
    return True, f"held-out IoU {med:.3f}, depth residual {sdf_med * 1000:.1f} mm"


BASE_DZ_MM = (0, -1, -2, -3, -4, -5, -6, -7, -8)  # base-height grid: the support plane is fitted over the whole table
BASE_DZ_GAIN = 0.005                                 # and can sit a few mm high under one object; deeper only by more


def lower_base(res, hyp, sil, grid_mm=BASE_DZ_MM, gain=BASE_DZ_GAIN, log=None, name="obj"):
    """After a fit: lower the best hypothesis' base below the support plane in 1 mm steps, keeping its top where it is
    (the height grows by the same amount), and keep the step with the best mean silhouette IoU over the fit's fixed
    views (deeper only by more than `gain`). The fixed cameras see the object's bottom edge against the table; depth
    pins the top. Mutates res (Tbp, dims, base_dz_mm) and hyp.raw in place."""
    fx = [x for x in sil if x[0].group != "wrist" and x[1].sum() >= MIN_HELD_PX]
    res["base_dz_mm"] = 0
    if not fx:
        return res
    i = res["best"]
    Tbp0 = np.array(res["Tbp"], float)
    raw0 = hyp.raw[i].clone()
    h0 = float(torch.exp(raw0[5]))

    def apply(dz):
        T = Tbp0.copy()
        T[:3, 3] = Tbp0[:3, 3] + (dz / 1000.0) * Tbp0[:3, 2]
        r = raw0.clone()
        r[5] = float(np.log(h0 - dz / 1000.0))
        hyp.raw[i] = r
        res["Tbp"] = T

    best_dz, best_iou, ious = 0, None, {}
    for dz in grid_mm:
        apply(dz)
        V, F = shape_mesh(res, hyp)
        v = []
        for view, m, ign in fx:
            pred = silhouette(V, F, view)
            v.append(iou_shift(pred, m, ign, 0)[0])
        ious[dz] = float(np.mean(v))
        if best_iou is None or ious[dz] > best_iou + (gain if dz < best_dz else 0.0):
            best_dz, best_iou = dz, ious[dz]
    apply(best_dz)
    res["base_dz_mm"] = best_dz
    res["base_dz_iou"] = {str(k): round(v, 4) for k, v in ious.items()}
    a, b, h = (float(x[i]) for x in hyp.dims())
    res["dims"][i] = (a, b, h)
    if log:
        log(f"[{name}] base {best_dz} mm below the support (fit-view IoU {ious[0]:.3f} -> {best_iou:.3f})")
    return res


TILT_MAX_DEG = 25.0    # tilt_box(): pitch and roll about the box's own axes, each within this
TILT_STEP_DEG = 5.0    # the grid's step (then one refinement at half the step around the best)
TILT_GAIN = 0.005      # a tilt replaces upright when the fit views' mean IoU gains this
TILT_SDF_TOL_M = 0.001  # ... and the depth residual grows by no more than this
TILT_KINDS = ("rbox", "lay")  # the box families (a cylinder's or a superquadric's lean is not modelled)


def tilt_matrix(yaw, pitch, roll):
    """Plane-frame rotation: pitch about the box's local y, roll about its local x (the box's yaw axes)."""
    cz, sz = math.cos(yaw), math.sin(yaw)
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1.0]])
    cp, sp = math.cos(pitch), math.sin(pitch)
    Ry = np.array([[cp, 0, sp], [0, 1.0, 0], [-sp, 0, cp]])
    cr, sr = math.cos(roll), math.sin(roll)
    Rx = np.array([[1.0, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return Rz @ Ry @ Rx @ Rz.T


def tilt_box(res, hyp, sil, P_meas=None, max_deg=TILT_MAX_DEG, step=TILT_STEP_DEG, gain=TILT_GAIN,
             sdf_tol=TILT_SDF_TOL_M, log=None, name="obj"):
    """After a fit: lean a box (rbox, lay) by pitch and roll about its own axes, each within max_deg, turning it about
    the centre of its base, its middle or its top (whichever explains the views best: a box leaning on a neighbour
    keeps its foot or its top where the upright fit put it) and lifting it so its lowest point stays where the upright box's was (it still stands on the support).
    Keeps the tilt with the best mean silhouette IoU over the fit's fixed views if it beats upright by `gain` and the
    depth residual grows by no more than `sdf_tol`. Every fit is otherwise upright; a case leaning on another object
    is not (12-15). Mutates res (Tbp, tilt_deg, tilt_iou) in place."""
    i = res["best"]
    res["tilt_deg"] = [0.0, 0.0]
    fx = [x for x in sil if x[0].group != "wrist" and x[1].sum() >= MIN_HELD_PX]
    if hyp.kinds[i] not in TILT_KINDS or not fx:
        return res
    Tbp0 = np.array(res["Tbp"], float)
    V0, F = shape_mesh(res, hyp)
    Tpb0 = np.linalg.inv(Tbp0)
    P0 = V0 @ Tpb0[:3, :3].T + Tpb0[:3, 3]
    raw = hyp.raw[i].detach().cpu().numpy()
    cx, cy, yaw = float(raw[0]), float(raw[1]), float(raw[2])
    z0, z1 = P0[:, 2].min(), P0[:, 2].max()
    pivots = {"base": np.array([cx, cy, z0]), "centre": np.array([cx, cy, 0.5 * (z0 + z1)]),
              "top": np.array([cx, cy, z1])}
    use_sdf = P_meas is not None and len(P_meas) >= 30

    def frame(pd, rd, pv):
        cen = pivots[pv]
        R = tilt_matrix(yaw, math.radians(pd), math.radians(rd))
        t = cen - R @ cen
        P = P0 @ R.T + t
        t = t + np.array([0.0, 0.0, z0 - P[:, 2].min()])
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = R, t
        return Tbp0 @ T

    cache = {}

    def evaluate(poses):
        """The fit views' mean IoU and the depth residual of the box in each pose (pitch, roll, pivot), into cache."""
        new = {(round(pd, 3), round(rd, 3), pv): frame(pd, rd, pv) for pd, rd, pv in poses}
        new = {k: T for k, T in new.items() if k not in cache}
        if new:
            ious = pose_ious(np.stack([P0 @ T[:3, :3].T + T[:3, 3] for T in new.values()]), F, fx)
            for (key, T), iou in zip(new.items(), ious):
                cache[key] = (float(np.mean(iou)), sdf_residual(hyp, i, T, P_meas)[0] if use_sdf else 0.0)

    n = int(round(max_deg / step))
    grid = [k * step for k in range(-n, n + 1)]
    evaluate([(0.0, 0.0, "centre")] + [(pd, rd, pv) for pv in pivots for pd in grid for rd in grid if pd or rd])
    up_iou, up_sdf = cache[(0.0, 0.0, "centre")]

    def best_of():
        ok = {k: v for k, v in cache.items() if v[1] <= up_sdf + sdf_tol}
        return max(ok, key=lambda k: (round(ok[k][0], 4), -abs(k[0]) - abs(k[1]), k[2] == "base"))
    bp, br, bv = best_of()
    h = step / 2
    near = [(bp + dp, br + dr, bv) for dp in (-h, 0.0, h) for dr in (-h, 0.0, h)]
    evaluate([p for p in near if abs(p[0]) <= max_deg + 1e-9 and abs(p[1]) <= max_deg + 1e-9])
    bp, br, bv = best_of()
    top = cache[(bp, br, bv)]
    res["tilt_iou"] = {"upright": round(up_iou, 4), "best": round(top[0], 4), "pivot": bv}
    if top[0] < up_iou + gain:
        if log:
            log(f"[{name}] upright (best tilt pitch {bp:+.1f} roll {br:+.1f} deg: fit-view IoU {up_iou:.3f} -> "
                f"{top[0]:.3f}, about the {bv}, under the {gain} gain)")
        return res
    res["Tbp"], res["upright"] = frame(bp, br, bv), Tbp0       # true_size() may stand it up again
    res["tilt_deg"] = [float(bp), float(br)]
    if log:
        log(f"[{name}] tilt pitch {bp:+.1f} roll {br:+.1f} deg about the {bv} (fit-view IoU {up_iou:.3f} -> {top[0]:.3f}, "
            f"depth residual {up_sdf * 1000:.1f} -> {top[1] * 1000:.1f} mm)")
    return res


EDGE_SCALES = (1.0, 0.75, 0.5, 0.3, 0.15)  # rounding-radius scales tried after a fit, largest first
EDGE_TOL = 0.003                          # a sharper edge replaces the fitted one when the fit views' mean IoU gains this
EDGE_SDF_TOL_M = 0.001                    # ... and the depth residual grows by no more than this


def sharpen_edges(res, hyp, sil, P_meas=None, scales=EDGE_SCALES, tol=EDGE_TOL, sdf_tol=EDGE_SDF_TOL_M, log=None,
                  name="obj"):
    """After a fit: scale the rounding down (a rounded box's two edge radii, a superquadric's two exponents above their
    0.1 floor, a cylinder's top/bottom edge radius) together and keep the smallest scale whose mean
    silhouette IoU over the fit's fixed views is best, if it beats the fit's own by `tol`, and whose depth residual grows
    by no more than `sdf_tol`. Silhouettes barely constrain an edge radius (an edge is seen side-on in few views) and the
    optimiser drifts towards round; a sharper shape is taken when it explains the views by `tol` better. Mutates hyp.raw,
    res (shape, raw, edge_scale) in place."""
    i = res["best"]
    res["edge_scale"] = 1.0
    kind = hyp.kinds[i]
    fx = [x for x in sil if x[0].group != "wrist" and x[1].sum() >= MIN_HELD_PX]
    if not fx:
        return res
    raw0 = hyp.raw[i].clone()
    s1, s2 = torch.sigmoid(raw0[6]), torch.sigmoid(raw0[7])

    def apply(k):
        r = raw0.clone()
        if kind != "cyl":                 # a cylinder's s1 is its taper, not a rounding
            r[6] = torch.logit((s1 * k).clamp(1e-4, 1 - 1e-4))
        r[7] = torch.logit((s2 * k).clamp(1e-4, 1 - 1e-4))
        hyp.raw[i] = r

    ious, sdfs = {}, {}
    for k in scales:
        apply(k)
        V, F = shape_mesh(res, hyp)
        ious[k] = float(np.mean([iou_shift(silhouette(V, F, view), m, ign, 0)[0] for view, m, ign in fx]))
        sdfs[k] = sdf_residual(hyp, i, res["Tbp"], P_meas)[0] if P_meas is not None and len(P_meas) >= 30 else 0.0
    top = max(ious.values())
    if top <= 0:                      # the fixed views do not see it: nothing to judge by
        apply(scales[0])
        return res
    # the scale the views like best (the depth residual allowing); a sharper one replaces the fit's own only when it
    # explains the views by `tol` better: an edge the views cannot tell apart keeps the fitted rounding (the 12-15
    # case's rounded corners were lost to a bias towards sharp)
    ok = [k for k in scales if sdfs[k] <= sdfs[scales[0]] + sdf_tol]
    best = max(ok, key=lambda k: (round(ious[k], 4), k)) if ok else scales[0]
    if ious[best] < ious[scales[0]] + tol:
        best = scales[0]
    apply(best)
    res["edge_scale"] = best
    res["edge_iou"] = {str(k): round(v, 4) for k, v in ious.items()}
    res["shape"][i] = {k: (float(v) if torch.is_tensor(v) else v) for k, v in hyp.shape_params()[i].items()}
    res["raw"][i] = hyp.raw[i].detach().cpu().numpy()
    if log:
        log(f"[{name}] edge radii x{best} (fit-view IoU {ious[scales[0]]:.3f} -> {ious[best]:.3f})")
    return res


SIZE_KINDS = ("rbox", "lay")    # true_size(): the box families
SIZE_ITERS = 200
SIZE_TAU_PX = 0.3              # the soft outline's width: at the fit's 0.6 a box comes out some mm too large
SIZE_STEPS = (0.001, 0.001, 0.01, 0.01, 0.01, 0.01, 0.05, 0.05, 0.0003, 0.3)  # Adam's: raw's eight, base (m), pixels
SIZE_Z_COST = 30.0             # IoU a base off its support costs, per m^2 (3 mm: 0.0003, far less than a wrong size)
SIZE_PX_COST = 0.001           # ... and a fixed camera's outline moved by one pixel (its calibration is no better)
SIZE_ANGLE_DEG = 20.0          # two cameras at least this far apart around the object
SIZE_GAIN = 0.003              # the fit views' mean IoU must gain this, and none may lose it
SIZE_FACE_M = 0.008            # the depth is up to this far off a face, the support plane it gives too: a larger change
SIZE_CHANGE_M = 2 * SIZE_FACE_M    # ... of an edge (two faces) or of the base's height is another error (a turned camera)
SIZE_PROBE_M = 0.004           # an edge this much longer or shorter, at either end,
SIZE_HOLD = 0.004              # ... must cost this much IoU, or the outlines do not measure it
SIZE_WEAK_HOLD = 0.0005        # held only this much (4 mm are less of a large box), and the outlines fitting this well
SIZE_MISS_PX = 1.0             # ... all along, it is measured once more, by every pixel (the fit skips some of a large
SIZE_RAYS = 100000             # ... mask) and with a cost, IoU per metre, on the edges' rounding: a longer box with
SIZE_ROUND_COST = 0.4          # ... rounder ends or corners has nearly the outline of a shorter, sharper one
SIZE_AGAIN_ITERS = (20, 60)    # ... Adam's, then L-BFGS's, to the very minimum,
SIZE_AWAY_M = 0.010            # ... from this far on either side; both must end at the same size within
SIZE_SAME_M = 0.004            # ... this: an edge nobody sees stays where it started
SIZE_TYPE_GAIN = 0.004         # the other box type's outlines must lose this much less IoU, each type at its very best
SIZE_TYPE_OPEN = 0.008         # ... asked only where the fit's own losses of the two are this close
SIZE_ROUND = 0.5               # a box rounded over more than this share of its half edges, all of them, has no faces
SIZE_OWN = 0.5                 # an outline that shares less than this with the fitted box shows only a part of it, or something else
SIZE_MISS_FAR = 1.2            # px; an outline further off than this doesn't come within SIZE_MISS_PX by solving on
SIZE_TALL_M = 0.002            # a fitted height can be this far off: what the arm camera's (armdepth.height) is weighed against
SIZE_TALL_OFF = 4.0            # ... and further apart than so many of their errors the two are not of one surface
SIZE_TALL_COST = 0.001         # ... IoU a height one such error off it costs: as much as an outline moved by a pixel
ARM_VIEWS = 5                  # with one fixed outline alone, so many of the arm camera's say the size too,
ARM_FAR_PX = 15.0              # ... whose place is known to so many px (one sigma) at the thing,
ARM_WHOLE = 0.55                # ... with this much of their border free of other things and of the picture's end,
ARM_ITERS = 40                 # ... (Adam's, for the outlines' shifts at the box as fitted)
ARM_APART_DEG = 8.0            # ... seen from directions this far apart
SIZE_BEST_ITERS = 100          # ... (L-BFGS's, by every pixel)
PLACE_ITERS = 10               # stand(): L-BFGS's, for three numbers


def take_height(res, hyp, tall, log=None, name="obj"):
    """The height of a fitted box, by what the arm camera measured of it (tall: armdepth.height) and the fit's, each by its
    error. Not a leaning one, and no round one: a can's lid lies below its rim. Mutates res and hyp.raw in place."""
    i = res["best"]
    a, b, h = (float(x[i]) for x in hyp.dims())
    if hyp.kinds[i] not in SIZE_KINDS or any(res.get("tilt_deg", ())) or (
            hyp.kinds[i] == "rbox" and float(hyp.params()[7][i]) > 0.5 * min(a, b)):
        return
    if "tall" not in res:
        res["tall"] = tall(np.array(res["Tbp"], float), a, b, float(hyp.raw[i, 2]), *map(float, hyp.raw[i, :2]))
    if res["tall"] and abs(res["tall"][0] - h) > SIZE_TALL_OFF * math.hypot(res["tall"][1], SIZE_TALL_M):
        res["tall"] = None              # another surface: the floor of an open box
    if res["tall"] is None:
        return
    by, sd, n = res["tall"]
    new = (by / sd ** 2 + h / SIZE_TALL_M ** 2) / (sd ** -2 + SIZE_TALL_M ** -2)
    with torch.no_grad():
        hyp.raw[i, 5] = math.log(new)
    res["dims"][i], res["raw"][i] = tuple(float(x[i]) for x in hyp.dims()), hyp.raw[i].detach().cpu().numpy()
    res["shape"][i] = {k: (float(v) if torch.is_tensor(v) else v) for k, v in hyp.shape_params()[i].items()}
    if log:
        log(f"[{name}] height {1000 * h:.1f} -> {1000 * new:.1f} mm: {n} pictures of the arm camera say {1000 * by:.1f} +- {1000 * sd:.1f}")


def true_size(res, hyp, sil, iters=SIZE_ITERS, log=None, name="obj", pics=None):
    """After a fit: the size of a box, and which of the two box types it is, by the fixed cameras' outlines (_size). In
    the fit the types can come out level (the depth reads behind both), and the wrong one has the wrong size too: large
    roundings it cannot have where they are make it 10 mm short. So where the fit left the two within SIZE_TYPE_OPEN,
    each is fitted to the outlines alone, from its own fit, to the very minimum: solved less far, the two losses say
    nothing (the fitted type's stops where it can't lose any more). The other type is taken when it is better by
    SIZE_TYPE_GAIN and its size passes _size's conditions. Else the fitted type's size, solved as far as SIZE_ITERS go
    (to the minimum it follows the masks' errors), and to the minimum only where that does not pass. What was solved to
    the minimum must also fit within SIZE_MISS_PX: a thing that is no box at all is as badly either type. A rounded body
    is a box that depth from a third side bent out of shape, where the outlines (or the edges in the pictures) give a box
    with faces its size and the body, solved as far, is not better by SIZE_TYPE_GAIN. Mutates res (best too) and hyp.raw
    in place, as _size does."""
    def tried(j, best):
        r, h = copy.deepcopy(res), Hyps(list(hyp.kinds), hyp.raw.detach().clone())
        if j != i and any(r.get("tilt_deg", ())):          # the lean is the fitted type's own
            r["Tbp"], r["tilt_deg"] = np.array(r["upright"], float), [0.0, 0.0]
        r["best"] = j
        return _size(r, h, sil, iters, log, name, pics, best), h

    def take(r, h):
        with torch.no_grad():
            hyp.raw[r["best"]] = h.raw[r["best"]]
        res.update(r)
        return res
    V, F = shape_mesh(res, hyp)
    sil = [x for x in sil if x[0].group == "wrist" or iou_shift(silhouette(V, F, x[0]), x[1], x[2])[0] >= SIZE_OWN]
    i, kinds, own = res["best"], list(hyp.kinds), None
    if kinds[i] == "sq":
        # a rounded body has no edges: where the pictures show a box's, it is that box, of the size they give
        j = min((kinds.index(k) for k in SIZE_KINDS if k in kinds), key=lambda j: res["loss"][j], default=None)
        r, h = tried(j, None) if j is not None else (res, hyp)
        size = r.get("size", {}) if j is not None else {}
        if not size.get("taken"):
            return res
        why = "the pictures show a box's edges"
        if not size.get("edges", {}).get("taken"):         # blurred ones: the outlines tell, each body at its very best
            a, b, c = r["dims"][j]
            if min(r["shape"][j][k] for k in ("rv", "rt")) > SIZE_ROUND * min(a, b, c / 2):     # no face is left: a ball
                return res
            box, body = (_size(*x, sil, best="loss") for x in ((r, h), (res, hyp)))
            if box is None or body is None:                # the outlines stand too close together for the one or the other
                return res
            if log:
                log(f"[{name}] by the outlines alone {kinds[j]} {box[0]:.4f}, the rounded body {body[0]:.4f}")
            if box[0] - body[0] >= SIZE_TYPE_GAIN:
                return res
            why = "the outlines are a box's as much"
        if log:
            log(f"[{name}] {why}: {kinds[j]}, not the rounded body")
        return take(r, h)
    if (kinds[i] in SIZE_KINDS and all(k in kinds for k in SIZE_KINDS)
            and np.ptp([res["loss"][kinds.index(k)] for k in SIZE_KINDS]) < SIZE_TYPE_OPEN):
        k, = (k for k in SIZE_KINDS if k != kinds[i])
        j = kinds.index(k)
        other = _size(dict(res, best=j), hyp, sil, best="loss")
        if other is not None:
            own = _size(dict(res), hyp, sil, best="loss", enough=other[0] + SIZE_TYPE_GAIN)
        if own is not None and own[0] - other[0] >= SIZE_TYPE_GAIN:
            r, h = tried(j, other[1])
            if log:
                log(f"[{name}] the outlines ask for {k}, not {kinds[i]}: " + ("taken" if r["size"]["taken"] else "not taken")
                    + f", {k} {other[0]:.4f}, {kinds[i]} {own[0]:.4f}")
            if r["size"]["taken"]:
                return take(r, h)
    _size(res, hyp, sil, iters, log, name, pics)
    s = res.get("size", dict(taken=True))
    if not s["taken"] and "apart_mm" not in s and s["miss_px"] <= SIZE_MISS_FAR:      # apart_mm: was solved to it, twice
        r, h = tried(i, True if own is None or own[1] is None else own[1])
        if r["size"]["taken"]:
            return take(r, h)
    return res


def stand(res, hyp, sil, log=None, name="obj"):
    """After the size: where a thing of this size stands, by the fixed cameras' outlines as they are. _size() moves the
    outlines and the base to keep the cameras' and the support plane's errors out of the size, and gives the thing neither:
    it stayed where the fit had put it with another size (on 2026-12-03 every box 0.5 to 1.4 mm too high for both
    pictures). Size, turn and edges stay; it moves level, and down as far as lower_base() goes, never up off its support.
    Taken when the outlines' mean IoU gains SIZE_GAIN and none loses that, and by no more than the depth can be wrong.
    Mutates res (Tbp, base_dz_mm, raw, stand) and hyp.raw in place."""
    i, (V, F) = res["best"], shape_mesh(res, hyp)
    fx = [x for x in sil if x[0].group != "wrist" and x[1].sum() >= MIN_HELD_PX
          and iou_shift(silhouette(V, F, x[0]), x[1], x[2])[0] >= SIZE_OWN]
    if len(fx) < 2 or any(res.get("tilt_deg", ())):
        return res
    d = np.stack([V.mean(0) - v.C for v, *_ in fx])
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    if (d @ d.T).min() > math.cos(math.radians(SIZE_ANGLE_DEG)):
        return res
    T, raw0, base = np.array(res["Tbp"], float), hyp.raw[i:i + 1].detach().clone(), res.get("base_dz_mm", 0) / 1000
    f = Fitter(dict(shift_groups=tuple({v.group for v, *_ in fx}), wrist_ray_frac=1.0))
    loss, still = f.outline_loss(hyp.kinds[i], raw0, fx, T, SIZE_TAU_PX), torch.zeros(len(fx), 2, device=DEV)
    lo, up = BASE_DZ_MM[-1] - 1000 * base, -1000 * base      # mm: as deep as lower_base() goes, and level with the support

    def at(m):                            # m: its move, mm
        L, iou = loss(raw0 + torch.cat([m[:2] / 1000, still.new_zeros(6)])[None], m[2] / 1000, still)
        return 1000 * (L.sum() + SIZE_Z_COST * (m / 1000).square().sum()), iou[0]

    def solve(m, free):                   # free: which of its three numbers move
        m = m.clone().requires_grad_(True)
        opt = torch.optim.LBFGS([m], max_iter=PLACE_ITERS, max_eval=2 * PLACE_ITERS, tolerance_change=1e-2, line_search_fn="strong_wolfe")

        def closure():
            opt.zero_grad()
            t = at(m)[0]
            t.backward()
            m.grad *= free
            return t
        opt.step(closure)
        return m.detach()
    zero = still.new_zeros(3)
    m = solve(zero, t32([1, 1, 1]))
    if not lo <= float(m[2]) <= up:       # the foot at its limit, and level once more
        m = solve(t32([0, 0, min(max(float(m[2]), lo), up)]), t32([1, 1, 0]))
    with torch.no_grad():
        gain = (at(m)[1] - at(zero)[1]).cpu().numpy()
        ok = bool(gain.mean() >= SIZE_GAIN and gain.min() > -SIZE_GAIN and m.abs().max() <= 1000 * SIZE_FACE_M)
        if ok:
            hyp.raw[i, :2] += m[:2] / 1000
    m = m.cpu().numpy().astype(float)
    res["stand"] = dict(taken=ok, move_mm=m.tolist(), iou_gain=gain.tolist())
    if ok:
        T[:3, 3] += m[2] / 1000 * T[:3, 2]
        res["Tbp"], res["base_dz_mm"], res["raw"][i] = T, 1000 * base + m[2], hyp.raw[i].detach().cpu().numpy()
    if log:
        log(f"[{name}] place by the outlines {'taken' if ok else 'not taken'}: moved {np.round(m, 2)} mm, iou_gain {np.round(gain, 4)}")
    return res


def arm_views(sil, X):
    """Which of the arm camera's outlines can measure a thing at X that only one fixed camera shows: [their views], those from
    the directions furthest apart. An error of the arm's place moves such an outline by some px (view.off_px) but changes its
    scale by about 1 % only. Not cut by the picture's end or by another thing."""
    fx = [v for v, m, _ in sil if v.group != "wrist" and m.sum() >= MIN_HELD_PX]
    way = lambda v: (X - v.C) / np.linalg.norm(X - v.C)
    got = [v for v, m, _ in sil if v.group == "wrist" and (getattr(v, "off_px", None) or 99) <= ARM_FAR_PX and m.sum() >= MIN_HELD_PX
           and creases.whole(m, v.unseen) >= ARM_WHOLE] if len(fx) == 1 else []
    near, out = [way(v) for v in fx], []
    while got and len(out) < ARM_VIEWS:
        most = [max(way(v) @ d for d in near) for v in got]
        k = int(np.argmin(most))
        if most[k] > math.cos(math.radians(ARM_APART_DEG)):
            break
        near.append(way(got[k]))
        out.append(got.pop(k))
    return out


def witnesses(sil, V, F):
    """[((view, mask, ignored), the shift (px) it needs to fit the mesh, one sigma of it)]: the arm camera's outlines with a
    fine mask (Build.arm_outlines) that are about where their place says; none where it is only one."""
    out = []
    for v, *_ in sil:
        if getattr(v, "fine", None) is not None:
            far = 3 * v.off_px
            _, iou, t = iou_shift(silhouette(V, F, v), v.fine, v.unseen, max_shift=int(math.ceil(far)))
            if iou >= SIZE_OWN and math.hypot(*t) <= far:
                out.append(((v, v.fine, v.unseen), t, v.off_px))
    return out if len(out) >= 2 else []


def arm_iou(sil, V, F):
    """How well a mesh fits the arm camera's fine outlines, each moved as far as its place is known (0: there is none)."""
    return float(np.mean([iou_shift(silhouette(V, F, v), v.fine, v.unseen, max_shift=int(math.ceil(3 * v.off_px)))[1]
                          for v, *_ in sil if getattr(v, "fine", None) is not None] or [0.0]))


class _Enough(Exception):
    """_size()'s solve is under the loss it was asked for."""


def _size(res, hyp, sil, iters=SIZE_ITERS, log=None, name="obj", pics=None, best=None, enough=None):
    """The size of a box by the fixed cameras' outlines alone, starting from the fitted box. The depth
    cameras read several mm behind some surfaces and the support plane can be some mm off under one object; in the fit
    both pull on the size. Here depth and free space are left out and the base's height is free (at a cost). Taken only
    when the outlines hold the size: two cameras well apart, every edge held at both ends, a better IoU, and a change
    the depth's error can explain. An edge held only weakly (the 12-03 parcel: 20 mm too long, its ends rounded to
    match) is measured again with a cost on that rounding, and taken when two starts, one on each side, agree. A camera
    turned by a degree also gives a new size a better IoU, but its outline then has to be moved: the size must bring the
    outlines closer, in pixels (mean over the views), than they were moved (rms). A box tilt_box leaned is measured
    upright: a wrong size looks like a lean. It stands up again when that beats the leaned box in the same way and the
    outlines then miss by SIZE_MISS_PX at most (of one that really leans they miss by more); else lean and size stay.
    From the size so measured, taken or not, the box's edges are read in pics ({view name: picture}; creases.fit). Where
    they are clear and the outlines still fit, theirs is the size: a mask a pixel too wide makes a small cube 5 mm long,
    the creases between its faces do not. The base's height only keeps the cameras' and the plane's error out of the
    size: the box stays on its support, where the fit had it. best: solved to the very minimum, by every pixel; "loss":
    no more than that loss and its x (None where nothing can be measured), and no further than a loss under enough (its x
    is None then); such an x: not solved again. Else mutates res (dims, shape, raw, size; Tbp and tilt_deg of a box it
    stands up) and hyp.raw in place."""
    i, leans = res["best"], any(res.get("tilt_deg", ()))
    kind, fx = hyp.kinds[i], [x for x in sil if x[0].group != "wrist" and x[1].sum() >= MIN_HELD_PX]
    arm = witnesses(sil, *shape_mesh(res, hyp)) if len(fx) == 1 and (hyp.kinds[i] in SIZE_KINDS or isinstance(best, str)) else []
    fx += [a[0] for a in arm]
    sigma = np.array([1.0] * (len(fx) - len(arm)) + [max(a[2], 1.0) for a in arm])      # px, what each outline may be off by
    none, tall = None if isinstance(best, str) else res, res.get("tall")
    if kind not in SIZE_KINDS and not isinstance(best, str) or len(fx) < 2:
        return none
    T, raw0 = np.array(res["upright" if leans else "Tbp"], float), hyp.raw[i:i + 1].detach().clone()
    d = np.stack([shape_mesh(res, hyp)[0].mean(0) - v.C for v, *_ in fx])
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    if (d @ d.T).min() > math.cos(math.radians(SIZE_ANGLE_DEG)):
        return none
    f = Fitter(dict(shift_groups=tuple({v.group for v, *_ in fx}), off_prior=SIZE_PX_COST,
                    off_view_sigma=t32(sigma)[:, None] if arm else 1.0, wrist_ray_frac=1.0))
    lr = t32(SIZE_STEPS)

    def outlines():                       # -> the loss, and that of the box as the fit left it, leaned if it is
        new = f.outline_loss(kind, raw0, fx, T, SIZE_TAU_PX)
        return new, f.outline_loss(kind, raw0, fx, np.array(res["Tbp"], float), SIZE_TAU_PX) if leans else new
    if best is not None:
        f.cfg["sil_rays"] = SIZE_RAYS
    loss, was = outlines()

    def at(x):
        return raw0 + (x[:8] * lr[:8])[None], x[8] * lr[8], (x[9:] * lr[9]).view(-1, 2)

    def edges(x):
        return (torch.exp(at(x)[0][0, 3:6]) * t32([2.0, 2.0, 1.0])).detach()

    def total(x, cost):
        raw, z, off = at(x)
        L = loss(raw, z, off)[0].sum() + SIZE_Z_COST * z * z + cost * sum(Hyps([kind], raw).params()[7:9]).sum()
        return L + SIZE_TALL_COST * ((torch.exp(raw[0, 5]) - tall[0]) / tall[1]) ** 2 if tall else L

    def solve(x, iters, cost=0.0, polish=0, only=None):
        x = x.clone().requires_grad_(True)
        opt = torch.optim.Adam([x], lr=1.0, betas=(0.9, 0.99))
        for it in range(iters):
            opt.zero_grad()
            total(x, cost).backward()
            if only is not None:
                x.grad *= only
            opt.param_groups[0]["lr"] = 0.5 * (1 + math.cos(math.pi * it / iters)) * 0.95 + 0.05
            opt.step()

        def closure():
            opt.zero_grad()
            t = 1000 * total(x, cost)
            if enough is not None and float(t) < 1000 * enough:
                raise _Enough(float(t) / 1000)
            t.backward()
            return t
        if polish:
            opt = torch.optim.LBFGS([x], max_iter=polish, max_eval=2 * polish, tolerance_change=1e-3,
                                    line_search_fn="strong_wolfe")
            opt.step(closure)
        return x.detach()

    def measure(x, probe=True):           # -> the gain per view, each edge's hold, the outlines' mean miss (px)
        raw, z, off = at(x)
        L, iou = loss(raw, z, off)
        iou, new = iou[0].cpu().numpy(), edges(x)
        gain = iou - was(raw0, 0 * z, at(zero)[2])[1][0].cpu().numpy()
        c, s = torch.cos(raw[0, 2]), torch.sin(raw[0, 2])
        hold = [[], [], []]
        for e, way in ((0, (c, s)), (1, (-s, c)), (2, None)) if probe else ():
            for by in (-SIZE_PROBE_M, SIZE_PROBE_M):
                for end in (0, 1):
                    q = raw.clone()
                    q[0, 3 + e] += math.log(max(1 + by / float(new[e]), 0.1))
                    if way:
                        q[0, :2] += (end - 0.5) * by * torch.stack(way)
                    hold[e].append(float(loss(q, z - (0 if way else end * by), off)[0] - L))
        return gain, np.array(hold).min(1) if probe else None, ((1 - iou) * px).max()
    rim = [m.sum() - cv2.erode(m.astype(np.uint8), np.ones((3, 3), np.uint8)).sum() for _, m, _ in fx]
    px = np.array([m.sum() / n for (_, m, _), n in zip(fx, rim)])          # IoU as the pixels an outline is off by
    zero = torch.zeros(9 + 2 * len(fx), device=DEV)
    if arm:                               # the box as it is, each of the arm's outlines moved to where it fits that best
        zero[-2 * len(arm):] = t32([a[1] for a in arm]).ravel() / lr[9]
        zero = solve(zero, ARM_ITERS, only=(torch.arange(len(zero), device=DEV) >= len(zero) - 2 * len(arm)).float())
    try:
        x = best if torch.is_tensor(best) else solve(zero, *((iters,) if best is None else (0, 0.0, SIZE_BEST_ITERS)))
    except _Enough as e:
        return e.args[0], None
    if isinstance(best, str):
        return float(total(x, 0.0)), x
    old, may, again = edges(zero), torch.full((3,), SIZE_CHANGE_M, device=DEV), None
    with torch.no_grad():
        gain, hold, miss = measure(x)
        far = ((1 - loss(*at(x))[1][0].cpu().numpy()) * px)[len(fx) - len(arm):]
    if len(arm) > 2 and far.max() > SIZE_MISS_PX:      # one of the arm's that is wrong? Once more without the worst
        bad = arm[int(far.argmax())][0][0]
        return _size(res, hyp, [q for q in sil if q[0] is not bad], iters, log, name, pics)
    if SIZE_WEAK_HOLD <= hold.min() < SIZE_HOLD and miss <= SIZE_MISS_PX:
        f.cfg["sil_rays"] = SIZE_RAYS
        loss, was = outlines()
        ends, weak = [], t32((hold < SIZE_HOLD) * SIZE_AWAY_M)
        for by in (-weak, weak):
            y = x.clone()
            y[3:6] += torch.log((1 + by / edges(x)).clamp_min(0.5)) / lr[3:6]        # an edge can be under 10 mm
            ends.append(solve(y, SIZE_AGAIN_ITERS[0], SIZE_ROUND_COST, SIZE_AGAIN_ITERS[1]))
        again = (edges(ends[1]) - edges(ends[0])).abs().cpu().numpy()
        x = min(ends, key=lambda y: float(total(y, SIZE_ROUND_COST)))
        with torch.no_grad():
            gain, hold, miss = measure(x)
        may[weak > 0] += float(Hyps([kind], raw0).params()[8])    # the fit's own rounding can hide that much more of it
    raw, z, off = at(x)
    new = edges(x)
    closer, moved = float((gain * px).mean()), float(((off - at(zero)[2]) / t32(sigma)[:, None]).square().mean().sqrt())
    held = hold.min() >= SIZE_HOLD if again is None else hold.min() >= SIZE_WEAK_HOLD and again.max() <= SIZE_SAME_M
    ok = bool(gain.mean() >= SIZE_GAIN and gain.min() > -SIZE_GAIN and held and ((new - old).abs() <= may).all()
              and abs(float(z)) <= SIZE_FACE_M and (closer >= moved or arm and moved <= 1)       # the arm's outlines may move, as far as their places are known
              and (miss <= SIZE_MISS_PX or not (leans or arm or best is not None)))
    res["size"] = dict(taken=ok, before_mm=(old * 1000).tolist(), after_mm=(new * 1000).tolist(), base_mm=float(z) * 1000,
                       iou_gain=gain.tolist(), hold=hold.tolist(), closer_px=closer, moved_px=moved, miss_px=float(miss),
                       **({} if again is None else dict(apart_mm=(again * 1000).tolist())))

    def say(how, got):
        if log:
            log(f"[{name}] size by {how} {'taken' if got['taken'] else 'not taken'}: " + ", ".join(
                f"{k} {np.round(v, 4 if k in ('iou_gain', 'hold') else 2 if k.endswith('_px') else 1)}"
                for k, v in got.items() if k != "taken"))
    say("the outlines", res["size"])
    e = None
    if (ok or not leans) and all(v.name in (pics or {}) for v, *_ in fx):
        try:
            e = creases.fit(kind, raw[0].cpu().numpy(), T, fx, [pics[v.name] for v, *_ in fx],
                            *((sigma, at(x)[2].cpu().numpy()) if arm else ()))
        except Exception as err:              # numpy and OpenCV on the pictures: no reason to lose the fitted box
            (log or print)(f"[{name}] its edges in the pictures not read, the outlines decide: {err!r}")
    if e:
        y = torch.cat([(t32(e["raw"]) - raw0[0]) / lr[:8], t32([e["z"]]) / lr[8], t32(e["off"]).ravel() / lr[9]])
        with torch.no_grad():
            gain, _, miss = measure(y, False)
        # neither gain nor hold asked: a mask too wide loses both at the true size. The outline must still fit within the
        # pixel a mask can be wrong by, and creases.fit says how well the edges hold the size
        took = bool(e["ok"] and miss <= SIZE_MISS_PX and ((edges(y) - old).abs() <= may).all())
        got = dict(taken=took, after_mm=(edges(y) * 1000).tolist(), iou_gain=gain.tolist(), sd_mm=(e["sd"] * 1000).tolist(),
                   miss_px=[e["miss"], float(miss)], turn_deg=np.degrees(e["turn"]).ravel().tolist(), creases=e["creases"])
        say("its edges in the pictures", got)
        res["size"].update(edges=got, taken=ok or took)
        if took:
            raw, ok = at(y)[0], True
    if ok:
        if leans:
            res["Tbp"], res["tilt_deg"] = T, [0.0, 0.0]
            if log:
                log(f"[{name}] stands upright: its lean was the wrong size")
        hyp.raw[i] = raw[0]
        res["dims"][i] = tuple(float(v[i]) for v in hyp.dims())
        res["shape"][i] = {k: (float(v) if torch.is_tensor(v) else v) for k, v in hyp.shape_params()[i].items()}
        res["raw"][i] = hyp.raw[i].cpu().numpy()
    return res


def split_views(sil, mode):
    """(fit views, held views) from the silhouette list [(PinView, mask, ignore)] by the build's camera mode:
    'wrist+fixed' (alternate wrist keyframes held out), 'wrist' (alternate keyframes), 'fixed' (None: leave one out)."""
    wr = [s for s in sil if s[0].group == "wrist"]
    fx = [s for s in sil if s[0].group != "wrist"]
    if mode == "fixed":
        return fx, None
    fit_w, held_w = wr[0::2], wr[1::2]
    return fx + fit_w, held_w


def fit_without(seed_name, c, fit_sil, dep, Tbp, init, P_meas, g):
    """(V, F) of the fit without camera group g."""
    f2, sil = Fitter(c), [s for s in fit_sil if s[0].group != g]
    r2 = f2.fit(sil, [d for d in dep if d[0].group != g], Tbp, log=lambda *a: None, name=f"{seed_name}-wo-{g}", init=init)
    lower_base(r2, f2.last_hyp, sil)
    if not c.get("upright"):
        tilt_box(r2, f2.last_hyp, sil, P_meas)
    sharpen_edges(r2, f2.last_hyp, sil, P_meas)
    return shape_mesh(r2, f2.last_hyp)


def without(seed_name, c, fit_sil, dep, Tbp, init, P_meas, shift, g):
    """The held-out views of the fit without camera group g, scored on g's views (fit_and_test's leave-one-out)."""
    return score(*fit_without(seed_name, c, fit_sil, dep, Tbp, init, P_meas, g), [s for s in fit_sil if s[0].group == g], shift)


def _pool_failed(ex, loo, warn, seed_name, what="the leave-one-out fits"):
    """A fit worker failed (died, hung past fitpool.PIECE_TIMEOUT_S, or its piece raised): this build runs the pieces
    itself; the pool is killed and rebuilt when a worker died or hung, or hit a GPU error (its CUDA context may be
    broken). Said loudly (the build's warnings), never a silent change of result. A GPU error that persists fails the
    build when the build runs the piece itself."""
    from concurrent.futures import TimeoutError as FutureTimeout
    from concurrent.futures.process import BrokenProcessPool
    for fu in loo.values():
        fu.cancel()
    text = f"{type(ex).__name__}: {ex}" if not isinstance(ex, FutureTimeout) else \
        f"TimeoutError: no answer within {fitpool.PIECE_TIMEOUT_S:.0f} s"
    warn(f"fit worker error: {text}; {what} ran in the build")
    gone = [f for f in loo.values() if getattr(f, "pool", None) not in (None, fitpool.get())]
    if not gone and (isinstance(ex, (BrokenProcessPool, FutureTimeout)) or gpu_error(ex)):     # else a new pool runs already
        fitpool.broken()


def start_box(P_meas, Tbp):
    """The box a fit starts from, or None. It comes from the object's fused points (every camera, every frame): the
    masked median depth of the fixed cameras often sees one face only."""
    if P_meas is None or len(P_meas) < 30:
        return None
    Tpb = np.linalg.inv(Tbp)
    cx, cy, yaw, a, b, h, _ = Fitter.init_from_points(None, P_meas @ Tpb[:3, :3].T + Tpb[:3, 3])
    return cx, cy, yaw, a, b, h


def screen(seed_name, sil, dep, Tbp, init, c):
    """[{view, iou}] of the wrist masks that do not reach VIEW_AGREE against a fit to the fixed cameras alone."""
    fx = [x for x in sil if x[0].group != "wrist"]
    if len(fx) == len(sil) or len({v.group for v, *_ in fx}) < 2:
        return []
    f = Fitter(dict(c, iters=max(40, int(c.get("iters", 150) * 0.5)), shift_search=False))
    r = f.fit(fx, dep, Tbp, log=lambda *a: None, name=f"{seed_name}-fixed", init=init)
    return [dict(view=d["view"], iou=d["iou"]) for d in score(*shape_mesh(r, f.last_hyp), [
        x for x in sil if x[0].group == "wrist"]) if d["iou"] < VIEW_AGREE]


def screen_alone(seed_name, sil, dep, Tbp, P_meas):
    """What fit_and_test would screen out, without its fit."""
    if not any((om & clean).any() for _, _, om, clean in dep):      # no point a fit could use
        return []
    return screen(seed_name, sil, dep, Tbp, start_box(P_meas, Tbp), dict(shift_groups=("wrist",)))


def screened_text(seed_name, screened):
    return (f"[{seed_name}] wrist masks screened out against the fixed cameras' fit: "
            f"{[(d['view'], d['iou']) for d in screened]}")


def leave_out(seed_name, c, fit_sil, dep, Tbp, init, P_meas, shift, warn):
    """{camera group: future of without()} in a warm server's fit workers, or {}. The fits need nothing of the main fit
    or of each other (fitpool: the serial results, measured byte for byte; slot k is always group k's worker)."""
    groups, loo = sorted({v.group for v, *_ in fit_sil}), {}
    if len(groups) >= 2 and fitpool.get() is not None:
        try:
            for k, g in enumerate(groups):
                loo[g] = fitpool.submit(k, without, seed_name, c, fit_sil, dep, Tbp, init, P_meas, shift, g)
        except Exception as ex:
            _pool_failed(ex, loo, warn, seed_name)
            loo = {}
    return loo


def leave_out_ahead(seed_name, sil, dep, Tbp, P_meas, warn, cfg=None):
    """leave_out() of an object without arm views, for a later fit_and_test (its loo): with them it screens first."""
    if any(v.group == "wrist" for v, *_ in sil) or not any((om & clean).any() for _, _, om, clean in dep):
        return {}
    c = dict(cfg or {}, shift_groups=(), shift_search=False)
    return leave_out(seed_name, c, sil, dep, Tbp, start_box(P_meas, Tbp), P_meas, (), warn)


def fit_and_test(seed_name, sil, dep, Tbp, P_meas, mode, cfg=None, log=print, iou_min=IOU_MIN, sdf_max=SDF_MAX_M, pics=None,
                 alts=None, depth_fn=None, warn=None, sharp=False, loo=None, tall=None):
    """Fit, then the held-out test. sil: [(PinView, mask, ignore)] all views with the object's mask; dep: depth entries
    for the fit (fixed cameras); P_meas: the object's measured points (base); alts: {name: (V, F) or None} the measured
    alternatives, in order of preference (see choose()); depth_fn: {name: (V, F)} -> depthcheck.scores, the choice
    by held-out depth that replaces choose() when it scores (the masks are not trusted for the choice); sharp: the fixed
    cameras' masks are sharp outlines, which may then overrule it (outline_hull); loo: leave_out_ahead's; tall: the arm camera's height
    of a box (Build.arm_height). Returns
    dict(res, hyp, accepted, why, heldout views, sdf, fixed-camera IoUs, depth scores)."""
    shift = ("wrist",) if any(v.group == "wrist" for v, *_ in sil) else ()
    c = dict(cfg or {})
    c.setdefault("shift_groups", shift)
    if not shift:
        c["shift_search"] = False
    init = start_box(P_meas, Tbp)
    screened = screen(seed_name, sil, dep, Tbp, init, c)
    if screened:
        log(screened_text(seed_name, screened))
        off = {d["view"] for d in screened}
        sil = [x for x in sil if x[0].group != "wrist"] + [x for x in sil if x[0].group == "wrist" and x[0].name not in off]
    fit_sil, held = split_views(sil, mode)
    if mode != "fixed" and not held and len({v.group for v, *_ in sil}) >= 2:
        # too few wrist views to hold any out: leave one camera (the wrist counting as one) out instead
        mode, fit_sil, held = "fixed", list(sil), None

    def main():
        """The fit on every fit view. The gate judges it as here; its size is measured while the fit workers run."""
        f = Fitter(c)
        res = f.fit(fit_sil, dep, Tbp, log=log, name=seed_name, init=init)
        hyp = f.last_hyp
        lower_base(res, hyp, fit_sil, log=log, name=seed_name)
        if not c.get("upright"):            # the caller knows that it stands level
            tilt_box(res, hyp, fit_sil, P_meas, log=log, name=seed_name)
        sharpen_edges(res, hyp, fit_sil, P_meas, log=log, name=seed_name)
        judged = (*sdf_residual(hyp, res["best"], res["Tbp"], P_meas), shape_mesh(res, hyp))
        if tall:                            # before (the outlines then give the lengths that go with it) and after
            take_height(res, hyp, tall, log, seed_name)

        def step(what, stays, fn, *args, **k):
            was = copy.deepcopy(res), hyp.raw.detach().clone()
            try:
                fn(res, hyp, *args, log=log, name=seed_name, **k)
            except Exception as ex:         # the shape is there without it; the GPU's own errors go up, as in every fit
                if gpu_error(ex):
                    raise
                res.clear()
                res.update(was[0])
                with torch.no_grad():
                    hyp.raw.copy_(was[1])
                (warn or log)(f"{what} error: {type(ex).__name__}: {ex}; the shape stays {stays}")
        step("size", "as fitted", true_size, fit_sil + [x for x in held or [] if x[0].group == "wrist"], pics=pics)
        if tall:
            take_height(res, hyp, tall, log, seed_name)
        step("place", "where it was", stand, fit_sil)
        return res, hyp, *judged
    if mode == "fixed":
        groups = sorted({v.group for v, *_ in fit_sil})
        # a warm server's fit workers run the leave-one-out fits while this process runs the main fit
        loo = loo or leave_out(seed_name, c, fit_sil, dep, Tbp, init, P_meas, shift, warn or log) or {}
        try:
            res, hyp, sdf_med, sdf_p90, fitted = main()
        finally:                            # none outlives this call, whether the main fit raised or not (a hung one:
            fitpool.settle(loo.values())    # its result() times out below)
        views = []
        if len(groups) >= 2:
            for g in groups:
                got = None
                if g in loo and not loo[g].cancelled():     # else no worker had begun it when the main fit was done
                    try:
                        got = fitpool.result(loo[g])
                    except Exception as ex:
                        _pool_failed(ex, loo, warn or log, seed_name)
                        loo = {}
                views += got if got is not None else without(seed_name, c, fit_sil, dep, Tbp, init, P_meas, shift, g)
    else:
        res, hyp, sdf_med, sdf_p90, fitted = main()
        views = score(*fitted, held, shift)
    ok, why = decide(views, sdf_med, iou_min, sdf_max)
    Vs, Fs = shape_mesh(res, hyp)
    fx_shape = fixed_ious(Vs, Fs, sil)
    fx_alt = {k: fixed_ious(*m, sil) for k, m in (alts or {}).items() if m is not None}
    keep, why2 = choose(ok, fx_shape, fx_alt)
    depth = {}
    if depth_fn is not None:
        # the choice by held-out depth (depthcheck): it does not trust the masks the shape and the hull came from
        cands = {k: m for k, m in (alts or {}).items() if m is not None}
        depth = depth_fn(dict(shape=(Vs, Fs), **cands))
        dc = by_depth(ok, depth, fx_alt) if depth else None
        if ok and dc is not None and dc[0] != "shape" and res.get("size", {}).get("taken"):
            # the outlines gave the size because this depth reads some mm off: a box it lets stand as fitted stays,
            # unless its new faces are farther off than that explains
            was = depth_fn(dict(shape=fitted, **cands)) or {}
            by = depth["shape"]["err_mm"] - was["shape"]["err_mm"] if "shape" in depth and "shape" in was else math.inf
            if by <= 1000 * SIZE_FACE_M:
                dc = by_depth(ok, was, fx_alt) or dc
            log(f"[{seed_name}] the depth refuses the size by the outlines ({by:+.1f} mm against the fitted one's): "
                f"{'kept, as it lets the fitted one stand' if dc[0] == 'shape' else 'refused'}")
        if dc is not None:
            keep, why2 = dc[0], (dc[1] if dc[0] != "shape" else "")
    ious, few = dict(shape=fx_shape, **fx_alt), len(sil) < FEW_VIEWS
    if few and keep == "hull" and shape_over_few_views(ious, depth):
        keep, ok, why = "shape", True, f"{why}; kept: a hull of {len(sil)} outlines is no better evidence"
    if sharp and outline_hull(keep, ious, IOU_MIN if few else SHARP_IOU, depth):
        keep, why2 = "hull", f"its outline fits the fixed cameras better than the {keep}'s"
    if keep != "shape":
        ok, why = False, (why2 if why2 else why)
    log(f"[{seed_name}] held-out: {'ACCEPT' if ok else 'reject'} -> {keep} ({why}; {len(views)} views; fixed cameras "
        f"shape {fx_shape} {fx_alt}; depth {depth})")
    return dict(res=res, hyp=hyp, accepted=ok, why=why, heldout=views, screened=screened, sdf_med_m=sdf_med, sdf_p90_m=sdf_p90,
                keep=keep, fixed_iou=dict(shape=fx_shape, **fx_alt), depth_check=depth,
                thresholds=dict(iou_min=iou_min, sdf_max_m=sdf_max, meas_margin=MEAS_MARGIN,
                                placeholder=True))
