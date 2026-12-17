"""Which part an object keeps (fitted shape, visual hull, fused surface), judged by depth the fit never used.

The silhouette comparison (heldout.choose) scores every candidate against the build's own SAM masks. Where those masks
miss part of the object (the 12-15 stack's lower books, the T block's crossbar, the toy's spikes), it rewards the
candidate built from the same masks, the hull, for missing the same part. This check does not use the masks at all:

- each fixed camera's held-out depth (the median of frames the fit's median depth did not take, the robot dropped from
  every frame, so the arm never counts);
- the region: every candidate's silhouette and the object's fused points, projected, dilated by DILATE_M at the
  object's distance;
- each candidate rendered over the plane it stands on (the support, or the platform under it), and compared pixel by
  pixel with the measured depth, the error truncated at TRUNC_M. Missing surface (measured in front of the rendering)
  and extra surface (the rendering in front of the measured) both count;
- a pixel whose measured point belongs to another object (nearer that object's fused points than this one's, within
  OTHER_M) is an occluder and counts for no candidate; a pixel no candidate covers whose measured point lies beyond the
  plane (off the platform's edge) is consistent with every candidate and counts zero.

The score is the mean truncated error over the region's pixels (the same pixels for every candidate), in mm, with the
shares of missing and extra pixels beside it. The fitted shape stays when its error is within MARGIN_M of the best.
"""
import numpy as np
import cv2
from scipy.spatial import cKDTree

from . import raster

TRUNC_M = 0.02       # a pixel's error is truncated here: a hole or a flying pixel counts as one bad pixel, not as metres
INLIER_M = 0.008     # missing / extra: the measured depth in front of / behind the rendering by more than this
DILATE_M = 0.015     # the region around the candidates and the object's points, metric at the object's distance
OTHER_M = 0.012      # a measured point this near another object's fused points (and nearer them than this object's)
MARGIN_M = 0.003     # the fitted shape stays unless its mean error is worse than the best candidate's by more than
                     # this: fits are what look clean, and a hull or fused surface that scores a few mm better wins
                     # by its ragged sides (12-03 parcel: shape 7.0 mm against hull 5.2 mm kept the hull's drips)
MEASURED_HANDICAP_M = 0.003   # choose(): added to the fused surface's error (it is fused from the same depth)
MIN_PX = 60          # fewer region pixels than this in a view: the view is not scored


def plane_depth(view, n, d):
    """(h, w) camera depth of the plane n.x + d = 0 along each pixel's ray (inf where the ray misses it)."""
    vv, uu = np.mgrid[0:view.h, 0:view.w]
    K, R, t = view.K, view.T[:3, :3], view.T[:3, 3]
    C = -R.T @ t
    dirs = np.stack([(uu - K[0, 2]) / K[0, 0], (vv - K[1, 2]) / K[1, 1], np.ones(uu.shape)], -1) @ R
    den = dirs @ n
    lam = -(C @ n + d) / np.where(np.abs(den) < 1e-9, 1e-9, den)
    return np.where(lam > 0.05, lam, np.inf)


def _project(P, view):
    Pc = P @ view.T[:3, :3].T + view.T[:3, 3]
    z = Pc[:, 2]
    ok = z > 0.05
    uv = Pc[:, :2] / np.maximum(z[:, None], 1e-6) * np.diag(view.K)[:2] + view.K[:2, 2]
    ui, vi = np.floor(uv[:, 0]).astype(int), np.floor(uv[:, 1]).astype(int)
    ok &= (ui >= 0) & (ui < view.w) & (vi >= 0) & (vi < view.h)
    return ui[ok], vi[ok], z[ok]


def scores(cands, P_self, P_others, plane, depth_views, trunc=TRUNC_M, inlier=INLIER_M, dilate_m=DILATE_M,
           other_m=OTHER_M, min_px=MIN_PX, debug=None):
    """{candidate: dict(err_mm, missing, extra, px, views)} for cands {name: (V, F)} (base frame; None skipped).
    P_self: the object's fused points; P_others: [points] of the other objects; plane: (n, d) the object stands on;
    depth_views: [(PinView, measured depth (h, w) m, 0 = none)]; debug: a path prefix for per-view images (grey
    agrees, red missing, blue extra, yellow occluder, one panel a candidate). Empty dict when no view scores."""
    cands = {k: v for k, v in cands.items() if v is not None and len(v[1])}
    if not cands or len(P_self) == 0:
        return {}
    n, d = np.asarray(plane[0], float), float(plane[1])
    t_self = cKDTree(P_self)
    t_oth = cKDTree(np.concatenate(P_others)) if P_others and sum(len(p) for p in P_others) else None
    acc = {k: [0.0, 0, 0, 0] for k in cands}       # error sum, missing, extra, pixels
    nviews = 0
    for view, meas, *_ in depth_views:
        rd = {k: raster.render(V, F, view.T, view.K, view.w, view.h)[0][0].cpu().numpy() for k, (V, F) in cands.items()}
        reg = np.zeros((view.h, view.w), bool)
        for r in rd.values():
            reg |= r > 0
        ui, vi, z = _project(P_self, view)
        if len(z) == 0:
            continue
        reg[vi, ui] = True
        px = int(np.ceil(float(view.K[0, 0]) * dilate_m / max(float(np.median(z)), 0.1)))
        reg = cv2.dilate(reg.astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * px + 1,) * 2)) > 0
        reg &= meas > 0
        vv, uu = np.nonzero(reg)
        if len(vv) < min_px:
            continue
        m = meas[vv, uu].astype(np.float64)
        X = view.backproject(uu + 0.0, vv + 0.0, m)
        occ = np.zeros(len(m), bool)
        if t_oth is not None:
            ds, _ = t_self.query(X, distance_upper_bound=1.0)
            do, _ = t_oth.query(X, distance_upper_bound=other_m)
            occ = np.isfinite(do) & (do < ds)
        ov, ou = vv[occ], uu[occ]
        vv, uu, m = vv[~occ], uu[~occ], m[~occ]
        if len(vv) < min_px:
            continue
        nviews += 1
        bg = plane_depth(view, n, d)[vv, uu]
        panels = []
        for k, r in rd.items():
            rc = r[vv, uu].astype(np.float64)
            has = rc > 0
            rend = np.where(has, np.minimum(rc, bg), bg)
            e = np.minimum(np.abs(rend - m), trunc)
            e[~np.isfinite(rend)] = trunc
            beyond = ~has & np.isfinite(bg) & (m > bg)        # past the platform's edge: nothing claims it, fine
            e[beyond] = 0.0
            a = acc[k]
            a[0] += float(e.sum())
            a[1] += int(((m < rend - inlier) & np.isfinite(rend)).sum())
            a[2] += int(((rend < m - inlier) & ~beyond).sum())
            a[3] += len(m)
            if debug is not None:
                img = np.zeros((view.h, view.w, 3), np.uint8)
                img[vv, uu] = (128, 128, 128)
                img[ov, ou] = (0, 200, 200)
                mis = (m < rend - inlier) & np.isfinite(rend)
                ext = (rend < m - inlier) & ~beyond
                img[vv[mis], uu[mis]] = (0, 0, 255)
                img[vv[ext], uu[ext]] = (255, 0, 0)
                cv2.drawContours(img, cv2.findContours((r > 0).astype(np.uint8), cv2.RETR_EXTERNAL,
                                                       cv2.CHAIN_APPROX_NONE)[0], -1, (255, 255, 255), 1)
                y0, y1 = max(0, int(vv.min()) - 10), int(vv.max()) + 10
                x0, x1 = max(0, int(uu.min()) - 10), int(uu.max()) + 10
                crop = cv2.resize(img[y0:y1, x0:x1], None, fx=3, fy=3, interpolation=cv2.INTER_NEAREST)
                cv2.putText(crop, f"{k} {float(e.mean()) * 1000:.1f}mm", (4, 14), 0, 0.45, (255, 255, 255), 1)
                panels.append(crop)
        if debug is not None and panels:
            cv2.imwrite(f"{debug}_{view.name.replace(' ', '_')}.png", np.concatenate(panels, 1))
    if nviews == 0:
        return {}
    return {k: dict(err_mm=round(a[0] / max(a[3], 1) * 1000, 3), missing=round(a[1] / max(a[3], 1), 4),
                    extra=round(a[2] / max(a[3], 1), 4), px=a[3], views=nviews) for k, a in acc.items()}


def choose(shape_ok, sc, order=("shape", "hull", "measured"), margin=MARGIN_M, measured_handicap=MEASURED_HANDICAP_M):
    """(kind, why) from scores(): the candidate with the lowest error; the fitted shape (when it passed its own
    held-out test) stays while within margin of the best. The fused surface ("measured") is fused from the same
    depth, held-out frames' neighbours included, so it agrees with it by construction: it is charged
    measured_handicap and wins only when every modelled candidate is that much worse. None when nothing was scored."""
    cand = {k: v for k, v in sc.items() if k != "shape" or shape_ok}
    if not cand:
        return None

    def cost(k):
        return cand[k]["err_mm"] + (measured_handicap * 1000 if k == "measured" else 0.0)
    best = min(cand, key=lambda k: (cost(k), order.index(k) if k in order else len(order)))
    if shape_ok and "shape" in cand and cost("shape") <= cost(best) + margin * 1000:
        best = "shape"
    desc = ", ".join(f"{k} {v['err_mm']:.2f} mm (missing {v['missing']:.2f}, extra {v['extra']:.2f})"
                     for k, v in sc.items())
    return best, f"held-out depth: {desc}"
