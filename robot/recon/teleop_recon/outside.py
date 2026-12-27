"""Things standing on the table outside the workspace box, each a part of its own.

The scan's objects are found in the workspace box. What stands on the table past it is in one fixed camera's depth and
picture only, and the surroundings' mesh of that is a tatter of a few hundred depth pixels. Here such a thing is found as a
cluster of the surroundings' depth pixels standing on the support's plane, outlined by SAM in that camera's picture, and
fitted with an upright round shape (a straight or tapering side, hollow when picture and depth show it) or an upright box,
its foot on the plane: with the foot's plane known, one outline gives width, height and place. When neither explains the
outline and the depth, or a rule below refuses the cluster, the surroundings keep it as before; every cluster's fate is in
the manifest (surroundings.outside). Sides the camera sees are measured, the back is assumed.
"""
import cv2
import numpy as np
from scipy import ndimage
from scipy.optimize import least_squares

STAND_M = 0.012              # a cluster: depth pixels this far above the plane (the surroundings' CLUTTER_MIN_M)
MIN_PX = 60                  # ... of at least this many (their MIN_FACES: fewer is speckle)
MIN_HIGH_M, MAX_HIGH_M = 0.03, 0.30   # the task's least height; taller is furniture, a person or a stand
MIN_WIDE_M, MAX_WIDE_M = 0.03, 0.30
FOOT_M = 0.025               # its lowest points are this near the plane, else it hangs or its foot is hidden
OVER_MAX = 0.1               # at most this share over the workspace's own table (there the scan's objects are found)
RING_PX = (3, 7)             # the band of depth pixels around it (inside, outside) ...
RING_TABLE, TABLE_M = 0.6, 0.02   # ... of which this share is depth this near the plane: it stands apart, on the table
EDGE_PX = 3                  # nearer than this to the picture's edge: cut off
SCORE_MIN, HOLD_MIN = 0.85, 0.8   # SAM's own estimate; the share of the cluster's pixels its mask holds (depth runs over
                             # an edge by a pixel: a right outline round 200 of them kept 0.90, a wrong one 0.74)
SOLID_MIN = 0.85             # the outline's area over its hull's: both shapes are convex (a cable across costs 5 %)
OUTLINE_PX, DEPTH_M = 1.0, 0.005   # what one residual weighs: an outline sample; a depth point (the Femto's noise + bias)
OUTLINE_MAX, OUTLINE_MAX_PX, DEPTH_MAX_M = 0.02, 0.8, 0.005   # accepted: outline rms over the outline's size, and in
                             # pixels; median distance of the depth
TAPER_M = 0.02               # a weak pull towards straight sides, where the outline does not say
RIM_MIN = 2.0                # hollow: the inner rim's edge in the picture over the median of the other radii tried ...
LID_MAX = 0.3                # ... and at most this share of the depth inside it lies at the top's height
LID_M = 0.006                # ... and depth at least this far under the rim (LOW_PX points of it, on the inner wall
                             # or what is in it) shows the hole
LOW_PX = 5
N_RING, TEXEL_M = 64, 0.001
BLEND_M = 0.01               # the assumed back runs from the seen edge's colour into the strip's median over this


# ------------------------------------------------------------------------------------------------------ the shape
def footprint(kind, x, scale=None):
    """(N_RING, 2) offsets of the shape's ring from its axis, m: round x = (a, b, foot radius, top radius, height) of
    unit radius times scale; box x = (a, b, yaw, half length, half width, height)."""
    if kind == "round":
        t = np.arange(N_RING) * 2 * np.pi / N_RING
        return np.stack([np.cos(t), np.sin(t)], 1) * (1.0 if scale is None else scale)
    c = np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]]) * x[3:5]
    s = np.arange(N_RING // 4)[:, None] / (N_RING // 4)
    q = np.vstack([c[k] * (1 - s) + c[(k + 1) % 4] * s for k in range(4)])
    R = np.array([[np.cos(x[2]), -np.sin(x[2])], [np.sin(x[2]), np.cos(x[2])]])
    return q @ R.T


def lift(ab, h, sp):
    return sp.o + ab[..., :1] * sp.u + ab[..., 1:2] * sp.v + np.asarray(h)[..., None] * sp.n


def silhouette(kind, x, view, sp):
    """The shape's outline in the picture: the hull (k, 2) float32 of its two rims."""
    lo, hi = (footprint(kind, x, x[2]), footprint(kind, x, x[3])) if kind == "round" else (footprint(kind, x),) * 2
    P = np.vstack([lift(x[:2] + lo, np.zeros(len(lo)), sp), lift(x[:2] + hi, np.full(len(hi), x[-1]), sp)])
    return cv2.convexHull(view.project(P)[0].astype(np.float32))[:, 0]


def distance(kind, x, A, H):
    """Signed distance (about) of points at A (n, 2) on the plane and H (n,) above it to the shape's side or top."""
    q = A - x[:2]
    if kind == "round":
        side = np.linalg.norm(q, axis=1) - (x[2] + (x[3] - x[2]) * np.clip(H / x[4], 0, 1))
    else:
        R = np.array([[np.cos(x[2]), -np.sin(x[2])], [np.sin(x[2]), np.cos(x[2])]])
        side = (np.abs(q @ R) - x[3:5]).max(1)
    return np.maximum(side, H - x[-1])


def fit(kind, x0, C, view, sp, A, H):
    """Least squares of one shape against the outline samples C (n, 2) and the depth points. Returns (x, outline rms px,
    median depth distance m, 1-sigma of x)."""
    wo, wd = 1 / (OUTLINE_PX * np.sqrt(len(C) / 20)), 1 / (DEPTH_M * np.sqrt(max(len(A), 10) / 10))
    pts = [(float(u), float(v)) for u, v in C]

    def outline(x):
        hull = silhouette(kind, x, view, sp)
        return np.array([cv2.pointPolygonTest(hull, p, True) for p in pts])

    def res(x):
        dd = distance(kind, x, A, H) * wd * np.sqrt(10)
        r = [outline(x) * wo * np.sqrt(20), np.sign(dd) * np.sqrt(2 * (np.sqrt(1 + dd ** 2) - 1)) / np.sqrt(10)]
        return np.concatenate(r + ([[(x[3] - x[2]) / TAPER_M]] if kind == "round" else []))
    low = [-np.inf, -np.inf] + ([0.005] * 3 if kind == "round" else [-np.inf, 0.005, 0.005, 0.005])
    s = least_squares(res, x0, bounds=(low, np.inf), x_scale=[0.01] * 2 + ([0.01] * 3 if kind == "round" else [0.2] + [0.01] * 3),
                      diff_step=1e-3, max_nfev=60)
    cov = np.linalg.pinv(s.jac.T @ s.jac)
    return s.x, float(np.sqrt(np.mean(outline(s.x) ** 2))), float(np.median(np.abs(distance(kind, s.x, A, H)))), np.sqrt(np.diag(cov))


def outline_samples(mask):
    """Samples (n, 2) a pixel apart along the hull of a mask, and the mask's area over the hull's."""
    vv, uu = np.nonzero(mask)
    q = np.concatenate([np.stack([uu + a, vv + b], 1) for a in (-0.5, 0.5) for b in (-0.5, 0.5)]).astype(np.float32)
    hull = cv2.convexHull(q)[:, 0].astype(float)
    e = np.roll(hull, -1, 0) - hull
    out = [hull[k] + np.arange(0, 1, 1 / max(1, round(np.linalg.norm(e[k]))))[:, None] * e[k] for k in range(len(hull))]
    return np.vstack(out), float(mask.sum() / cv2.contourArea(hull.astype(np.float32)))


def inner_rim(x, view, sp, img, A, H):
    """(inner radius or None, its evidence) of a round shape: the radius at the top whose ellipse lies on the strongest
    edge of the picture, taken only when the depth inside it does not show a lid."""
    g = cv2.GaussianBlur(cv2.cvtColor(np.clip(img, 0, 1).astype(np.float32), cv2.COLOR_RGB2GRAY), (0, 0), 1.0)
    rs = np.arange(0.4, 0.97, 0.01) * x[3]

    def ring(r):
        uv = view.project(lift(x[:2] + footprint("round", x, r), np.full(N_RING, x[4]), sp))[0].astype(np.float32)
        return cv2.remap(g, uv[None, :, 0], uv[None, :, 1], cv2.INTER_LINEAR)[0]
    d = 0.0015                                                  # the rim's edge is looked for this far to each side
    e = np.array([np.mean(ring(r + d) - ring(r - d)) for r in rs])
    peak = np.r_[False, (np.abs(e[1:-1]) >= np.abs(e[:-2])) & (np.abs(e[1:-1]) >= np.abs(e[2:])), False]
    if not peak.any():                                          # still rising at the end: that is the outer edge
        return None, {}
    k = int((np.abs(e) * peak).argmax())
    away = np.linalg.norm(A - x[:2], axis=1)
    inside, deep = away < rs[k] - 0.003, H < x[4] - LID_M
    lid = float((np.abs(H[inside] - x[4]) < LID_M).mean()) if inside.any() else 0.0
    ratio = float(np.abs(e[k]) / max(np.median(np.abs(e)), 1e-4))
    ev = dict(edge_over_median=round(ratio, 2), lid_share=round(lid, 2), depth_px_inside=int(inside.sum()))
    if ratio < RIM_MIN or lid > LID_MAX or (deep & (away < (rs[k] + x[3]) / 2)).sum() < LOW_PX:
        return None, ev
    # what is seen down in it: the depth's own level inside, else the table
    low = H[inside & deep]
    ev["floor_m"] = round(float(np.clip(np.median(low), 0.001, x[4] - LID_M)), 4) if len(low) >= 5 else 0.001
    return float(rs[k]), ev


def surface(kind, x, sp, inner=None, floor=0.0):
    """The shape as strips around its axis: V, N, UV, F and the texture's points X (h, w, 3), normals and strip per row.
    Every strip joins two rings (the side; the rim, the inner wall and the floor inside it, or the top; the bottom)."""
    top, foot = (x[3], x[2]) if kind == "round" else (1.0, 1.0)
    prof = [(foot, 0.0), (top, x[-1])]
    prof += [(0.0, x[-1])] if inner is None else [(inner, x[-1]), (inner, floor), (0.0, floor)]
    prof = [(0.0, 0.0)] + prof
    unit = footprint(kind, x)
    unit = np.vstack([unit, unit[:1]])
    size = np.linalg.norm(unit, axis=1).max() * max(top, foot)
    tw = int(np.clip(2 * np.pi * size / TEXEL_M, 64, 1024))
    arc = np.arange(N_RING + 1) / N_RING
    V, N, UV, F, X, XN, rows = [], [], [], [], [], [], []
    hs = [max(4, int(np.ceil(np.hypot((b[0] - a[0]) * (1 if kind == "round" else size), b[1] - a[1]) / TEXEL_M)))
          for a, b in zip(prof, prof[1:])]
    th, y, nv = sum(hs), 0, 0
    around = lambda t: np.stack([np.interp(t, arc, unit[:, k]) for k in (0, 1)], -1)

    def points(t, s, a, b):
        sc, h = a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s
        return lift(x[:2] + around(t) * sc[..., None], h, sp)

    def normals(t, a, b):
        e = around(t + 1e-3 * (t < 0.5)) - around(t - 1e-3 * (t >= 0.5))
        out = np.stack([e[..., 1], -e[..., 0]], -1)
        out /= np.linalg.norm(out, axis=-1, keepdims=True)
        dr, dh = (b[0] - a[0]) * (1 if kind == "round" else size), b[1] - a[1]
        n = (out[..., :1] * sp.u + out[..., 1:] * sp.v) * dh - dr * sp.n
        return n / np.linalg.norm(n, axis=-1, keepdims=True)
    for i, (a, b) in enumerate(zip(prof, prof[1:])):
        # a side's normal is its middle's: a box keeps its edges, so each ring segment has its own four corners
        t = np.stack([arc[:-1], arc[1:]], 1)
        tt = np.concatenate([t, t], 1)                            # (N_RING, 4): bottom left, right, top left, right
        ss = np.tile([0.0, 0.0, 1.0, 1.0], (N_RING, 1))
        V.append(points(tt, ss, a, b).reshape(-1, 3))
        mid = tt if kind == "round" else np.repeat(t.mean(1)[:, None], 4, 1)
        N.append(normals(mid, a, b).reshape(-1, 3))
        UV.append(np.stack([tt, 1 - (y + 0.5 + ss * (hs[i] - 1)) / th], -1).reshape(-1, 2))
        q = nv + 4 * np.arange(N_RING)[:, None]
        F += [q + [0, 1, 3], q + [0, 3, 2]]
        nv += 4 * N_RING
        T, S_ = np.meshgrid((np.arange(tw) + 0.5) / tw, np.arange(hs[i]) / (hs[i] - 1))
        X.append(points(T, S_, a, b))
        XN.append(normals(T, a, b))
        rows += [i] * hs[i]
        y += hs[i]
    V, N, UV, F = np.vstack(V), np.vstack(N), np.vstack(UV), np.vstack(F)
    c = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    ok = np.linalg.norm(c, axis=1) > 1e-12                       # a strip to the axis has one empty triangle in two
    flip = (c * N[F].sum(1)).sum(1) < 0
    F[flip] = F[flip][:, [0, 2, 1]]
    return V, N, UV, F[ok], np.vstack(X), np.vstack(XN), np.array(rows)


# ------------------------------------------------------------------------------------------------- finding them
def clusters(c, over):
    """The clusters of one camera's kept depth pixels (surroundings._classify's c; over (h, w): above the workspace's
    table): [dict(mask, why: None or what refuses it, and its numbers)]."""
    lab, n = ndimage.label(c["keep"] & (c["hs"] > STAND_M), np.ones((3, 3)))
    out, (h, w) = [], lab.shape
    has = c["D"] > 0
    for k in np.flatnonzero(np.bincount(lab.ravel(), minlength=n + 1) >= MIN_PX):
        if not k:
            continue
        m = lab == k
        P, hs = c["P"][m], c["hs"][m]
        q = P - P.mean(0)
        wide = float(np.sqrt(max(np.ptp(q[:, 0]) ** 2 + np.ptp(q[:, 1]) ** 2, 1e-12)) / np.sqrt(2))
        d = ndimage.distance_transform_edt(~m)
        ring = (d > RING_PX[0]) & (d <= RING_PX[1])
        table = float((has & (np.abs(c["hs"]) < TABLE_M))[ring].mean())
        vv, uu = np.nonzero(m)
        high, foot, ov = float(np.percentile(hs, 98)), float(np.percentile(hs, 2)), float(over[m].mean())
        why = ("over the workspace's own table" if ov > OVER_MAX else "too low" if high < MIN_HIGH_M else
               "too tall" if high > MAX_HIGH_M else "too wide" if wide > MAX_WIDE_M else "too narrow" if wide < MIN_WIDE_M
               else "does not reach the table" if foot > FOOT_M else "cut by the picture's edge"
               if min(vv.min(), uu.min(), h - 1 - vv.max(), w - 1 - uu.max()) < EDGE_PX
               else "not apart on the table" if table < RING_TABLE else None)
        out.append(dict(mask=m, why=why, ev=dict(depth_px=int(m.sum()), centre_m=[round(float(v), 3) for v in P.mean(0)],
                                                 height_m=round(high, 3), foot_m=round(foot, 3), wide_m=round(wide, 3),
                                                 over_workspace=round(ov, 2), table_around=round(table, 2))))
    return out


def shape_of(c, m, pm, sp, outline):
    """One cluster (mask m of the depth c) as a shape: (dict(kind, x, inner, floor, mask) or None, evidence). outline(img8,
    box, points) -> (mask, score)."""
    from .sharp import PAD_PX, _spread
    P = c["P"][m]
    view, w, h = pm["view"], pm["w"], pm["h"]
    uv = view.project(P)[0]
    box = [*(uv.min(0) - PAD_PX), *(uv.max(0) + PAD_PX)]
    if min(box[0], box[1], w - 1 - box[2], h - 1 - box[3]) < EDGE_PX:
        return None, dict(why="cut by the picture's edge")
    mask, score = outline(pm["img8"], box, _spread(uv, 5))
    q = np.round(uv).astype(int)
    hold = float(mask[q[:, 1], q[:, 0]].mean())
    ev = dict(sam=round(float(score), 3), holds=round(hold, 2))
    if score < SCORE_MIN or hold < HOLD_MIN:
        return None, dict(ev, why="no clear outline")
    lab, n = ndimage.label(ndimage.binary_closing(mask, iterations=3))   # a cable across it leaves two halves
    mask = mask & (lab == np.bincount(lab[mask], minlength=n + 1).argmax())
    vv, uu = np.nonzero(mask)
    if min(vv.min(), uu.min(), h - 1 - vv.max(), w - 1 - uu.max()) < EDGE_PX:
        return None, dict(ev, why="cut by the picture's edge")
    C, solid = outline_samples(mask)
    ev["solid"] = round(solid, 2)
    if solid < SOLID_MIN:
        return None, dict(ev, why="its outline is neither shape's")
    A = np.stack([(P - sp.o) @ sp.u, (P - sp.o) @ sp.v], 1)
    H = c["hs"][m]
    mid, r, top = (A.min(0) + A.max(0)) / 2, np.ptp(A, 0).max() / 2, np.percentile(H, 95)
    size = np.sqrt(mask.sum())
    tries = [("round", *fit("round", [*mid, r, r, top], C, view, sp, A, H))]
    tries += [("box", *fit("box", [*mid, yaw, r, r * 0.8, top], C, view, sp, A, H)) for yaw in (0.0, np.pi / 4, np.pi / 2, 3 * np.pi / 4)]
    ev["tried"] = {k: dict(outline_px=round(rms, 2), depth_mm=round(1000 * dep, 1)) for k, _, rms, dep, _ in
                   sorted(tries, key=lambda t: -t[2])}
    kind, x, rms, dep, sig = min(tries, key=lambda t: t[2] / OUTLINE_PX + t[3] / DEPTH_M)
    dims = 2 * x[2:4] if kind == "round" else 2 * x[3:5]
    ev.update(shape=kind, outline_px=round(rms, 2), depth_mm=round(1000 * dep, 1), sigma_mm=[round(1000 * float(v), 1) for v in sig],
              fit=[round(float(v), 4) for v in x])
    if rms > min(OUTLINE_MAX * size, OUTLINE_MAX_PX) or dep > DEPTH_MAX_M:
        return None, dict(ev, why="neither shape explains it")
    if not (MIN_HIGH_M <= x[-1] <= MAX_HIGH_M and dims.max() <= MAX_WIDE_M and dims.min() >= MIN_WIDE_M / 2):
        return None, dict(ev, why="the fitted size is out of bounds")
    inner, rim = inner_rim(x, view, sp, pm["img"], A, H) if kind == "round" else (None, None)
    if rim is not None:
        ev["hollow"] = dict(rim, inner_radius_m=None if inner is None else round(inner, 4))
    return dict(kind=kind, x=x, inner=inner, floor=(rim or {}).get("floor_m", 0.0), mask=mask), ev


def paint(rows, seen, col):
    """The texture (h, w, 3) uint8 and its classes from the seen texels' colour. The rest of a strip is its own median
    colour, running into the nearest seen texel's over BLEND_M (going round); a strip hardly seen takes the side's."""
    tex, w = np.zeros(col.shape, np.float32), col.shape[1]
    side = rows == 1
    base = np.median(col[side][seen[side]], 0) if seen[side].any() else np.full(3, 0.5)
    for i in np.unique(rows):
        r = np.flatnonzero(rows == i)
        k = seen[r]
        if k.mean() < 0.02:
            tex[r] = base
            continue
        d, (iy, ix) = ndimage.distance_transform_edt(~np.concatenate([k] * 3, 1), return_indices=True)
        d, iy, ix = (a[:, w:2 * w] for a in (d, iy, ix))
        f = np.clip(d * TEXEL_M / BLEND_M, 0, 1)[..., None]
        tex[r] = (1 - f) * col[r][iy, ix % w] + f * np.median(col[r][k], 0)
    return (np.clip(tex, 0, 1) * 255 + 0.5).astype(np.uint8), np.where(seen, 0, 255).astype(np.uint8)
