"""Tall structures within the arm's reach (a building column, a shelf's side, a monitor) as parts of their own.

The measured scene keeps only the bench's own level, and walls are left to the backdrop. A tall thing the arm can
reach is different: the operator must see where it stands. What is left of the workspace box's surface after the
support and the objects took theirs is clustered; a cluster that rises at least OBST_MIN_H above the support and comes
within OBST_REACH_M of the arm's yaw axis becomes an upright box: its footprint the rectangle along the cluster's
longest straight face (at least OBST_MIN_THICK_M thick, grown away from the arm, where the cameras could not see),
from the support up to the cluster's top. What the fixed cameras see free space under hangs (a panel on the wall): it
is a part of its own, from its own lower edge up. No box covers what a fixed camera looks through: it is made smaller,
and one still looked through, or whose measured points fill too little of its side (a tripod's legs), is not drawn.
Most of such a box is usually invented (a column is seen on one face); its texels away from the measured points are
marked completed, and the share of its surface the measurements cover is reported, so the headset can draw a mostly
invented one as an outline. Tall pieces whose footprints come within OBST_MERGE_M of each other at the same heights (a
column's two seen faces) are one box. The build draws the box flat, in the median of its measured colour.
"""
import numpy as np
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

from .geom import plane_basis
from .surroundings import CARVE_M, CARVE_PX, CARVE_REL, seen_past

OBST_REACH_M = 0.6          # a structure counts if any of it comes this close to the arm's yaw axis (horizontally)
OBST_TOP_M = 0.6            # ... looked for up to this far above the support
OBST_BASE_M = 0.03          # ... from this far above it (lower is the support's or an object's)
OBST_MIN_H = 0.15           # ... and it must rise this high: a tall structure, not a lump
OBST_MIN_M2 = 0.004         # ... with at least this much measured surface
OBST_LINK_M = 0.02          # surface points this close are one structure
OBST_MERGE_M = 0.08         # ... and tall pieces whose footprints come this close (a column's two seen faces) too
OBST_ROBOT_M = 0.03         # surface this close to the robot (any recorded pose) is the robot's
OBST_MIN_THICK_M = 0.05     # the box's thinnest side, the rest grown away from the arm
OBST_MEASURED_M = 0.015     # a box surface point this close to the measured points is measured
OBST_HANG_CELL_M = 0.01     # what stands or hangs is told in plan cells of this size, each with its eight neighbours
OBST_HANG_STEP_M = 0.03     # ... by points this far apart under the surface, which a fixed camera sees past or not
OBST_FACE_M = 0.008         # a face's points lie this close to its line in plan
OBST_FACE_N = 3000          # ... whose direction is looked for with about this many of them
OBST_PAST = 0.05            # a box a fixed camera sees past at more than this share of its surface is made smaller
OBST_CUT_M = 0.005          # ... in steps of this, while that helps,
OBST_PAST_MAX = 0.15        # ... and not drawn at all above this (real ones: up to 0.12 before that, tripod legs 0.27)
OBST_FILL_CELL_M = 0.02     # nor if the measured points fill, in cells of this size,
OBST_FILL = 0.7             # ... less than this share of what it shows from the side (real: 0.9 to 1, legs 0.4 to 0.6)


def box_grid(o, u, v, n, c, ext, ang, h, step=0.02, low=0.0):
    """Upright box as a grid mesh of about step metres: footprint centre c (2,) in the plane basis (u, v), half extents
    ext (2,), angle ang (rad), from low above the plane (point o, normal n) up to h. V (k, 3), F (m, 3), outward."""
    ca, sa = np.cos(ang), np.sin(ang)
    a, b = np.array([ca, sa]), np.array([-sa, ca])
    q = [c + sx * ext[0] * a + sy * ext[1] * b for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    P = [o + x[0] * u + x[1] * v + low * n for x in q]
    up = (h - low) * n
    quads = [(P[i], P[(i + 1) % 4], P[(i + 1) % 4] + up, P[i] + up) for i in range(4)]
    quads.append((P[0] + up, P[1] + up, P[2] + up, P[3] + up))
    quads.append((P[0], P[3], P[2], P[1]))
    cen = np.mean(P, 0) + up / 2
    Vs, Fs, off = [], [], 0
    for quad in quads:
        quad = np.array(quad)
        e1, e2 = quad[1] - quad[0], quad[3] - quad[0]
        n1 = max(1, int(np.ceil(np.linalg.norm(e1) / step)))
        n2 = max(1, int(np.ceil(np.linalg.norm(e2) / step)))
        s_, t_ = np.meshgrid(np.linspace(0, 1, n1 + 1), np.linspace(0, 1, n2 + 1), indexing="ij")
        G = (quad[0] + s_[..., None] * e1 + t_[..., None] * e2).reshape(-1, 3)
        idx = np.arange(len(G)).reshape(n1 + 1, n2 + 1) + off
        p0, p1, p2, p3 = idx[:-1, :-1].ravel(), idx[1:, :-1].ravel(), idx[1:, 1:].ravel(), idx[:-1, 1:].ravel()
        f = np.concatenate([np.stack([p0, p1, p2], 1), np.stack([p0, p2, p3], 1)])
        if np.cross(e1, e2) @ (quad.mean(0) - cen) < 0:
            f = f[:, [0, 2, 1]]
        Vs.append(G)
        Fs.append(f)
        off += len(G)
    return np.vstack(Vs), np.vstack(Fs)


def hanging(P, h, uv, n, base, depth):
    """(k,) bool: the surface points P (k, 3), h above the support, plan coordinates uv, that hang: under them the fixed
    cameras (depth: as `find` makes it) see past more places than they see something in. A place none measures says
    nothing."""
    g = np.arange(base, h.max(), OBST_HANG_STEP_M)
    i, j = np.nonzero(g[None] < h[:, None] - OBST_HANG_STEP_M)
    X = P[i] - (h[i] - g[j])[:, None] * n
    past, solid = np.zeros(len(X), bool), np.zeros(len(X), bool)
    for view, D in depth.values():
        p = seen_past(X, view, D, px=0)
        past |= p
        solid |= seen_past(X, view, D, px=0, m=-CARVE_M, rel=-CARVE_REL) & ~p     # measured there, not in front of it
    ij = np.floor(uv / OBST_HANG_CELL_M).astype(int)
    ij -= ij.min(0) - 1
    votes = np.zeros(ij.max(0) + 2)
    np.add.at(votes, tuple(ij[i].T), past * 1.0 - (solid & ~past))
    return ndimage.uniform_filter(votes, 3, mode="constant")[tuple(ij.T)] > 1e-6


def footprint(q, ax, thick):
    """(centre (2,), half extents (2,), angle) of the rectangle round the plan points q (k, 2), along their longest
    straight face: the line most of them lie on, not the few that stick out. Where only that face was seen it is the
    side toward the arm (ax (2,)), and a side thinner than `thick` is grown away from the arm, where no camera saw."""
    th = np.deg2rad(np.arange(180.0))
    r = np.sort(q[::len(q) // OBST_FACE_N + 1] @ np.stack([-np.sin(th), np.cos(th)]), axis=0)
    most = np.stack([np.searchsorted(x, x + OBST_FACE_M) - np.arange(len(x)) for x in r.T], 1)
    i, k = np.unravel_index(most.argmax(), most.shape)
    ang, face = th[k], r[i, k] + OBST_FACE_M / 2
    for _ in range(3):
        on = q[np.abs(q @ [-np.sin(ang), np.cos(ang)] - face) < OBST_FACE_M]
        w = np.linalg.svd(on - on.mean(0), full_matrices=False)[2][0]
        ang = np.arctan2(w[1], w[0])
        face = on.mean(0) @ [-np.sin(ang), np.cos(ang)]
    R = np.array([[np.cos(ang), np.sin(ang)], [-np.sin(ang), np.cos(ang)]])
    x = (q - ax) @ R.T
    sg = np.where(np.median(x, axis=0) < 0, -1.0, 1.0)              # along each side, + is away from the arm
    lo, hi = np.quantile(x * sg, [0.01, 0.99], axis=0)
    face = (face - R[1] @ ax) * sg[1]
    if hi[1] - lo[1] < thick or abs(face - lo[1]) < OBST_FACE_M:
        lo[1] = face
    hi = np.maximum(hi, lo + thick)
    return ax + (lo + hi) / 2 * sg @ R, (hi - lo) / 2, ang


def filled(q, h, ang):
    """Share of the outline a thing shows from its face's side (along the face x height, in cells) its measured points
    fill: a column's or a panel's face fills it, a leaning leg or two legs with a gap do not."""
    x = np.stack([q @ [np.cos(ang), np.sin(ang)], h], 1)
    lo, hi = np.quantile(x, [0.02, 0.98], axis=0)
    n = np.maximum(np.round((hi - lo) / OBST_FILL_CELL_M).astype(int), 1)
    return float((np.histogramdd(x, n, list(zip(lo, hi + 1e-6)))[0] > 0).mean())


def find(V, F, taken, n, d, axis, robot_excl=None, reach=OBST_REACH_M, top=OBST_TOP_M, base=OBST_BASE_M,
         min_h=OBST_MIN_H, min_m2=OBST_MIN_M2, link=OBST_LINK_M, merge=OBST_MERGE_M, thick=OBST_MIN_THICK_M,
         depth=None, log=print):
    """Obstacles in the surface (V, F) not yet taken (bool per face): [dict(V, F, cls, faces (bool per face),
    meta)], nearest the arm first. axis: a point on the arm's yaw axis; robot_excl: fn(P) -> bool (the robot's);
    depth: {camera: (view, median depth)} of the fixed cameras (none: all stands on the support, nothing is refused)."""
    n = np.asarray(n, float)
    depth = {c: (view, ndimage.minimum_filter(np.where(D > 0, D, np.inf), 2 * CARVE_PX + 1, mode="constant",
                                              cval=np.inf))     # seen_past's own first step, once for all its calls here
             for c, (view, D) in (depth or {}).items()}
    fc = V[F].mean(1)
    h = fc @ n + d
    cand = ~taken & (h > base) & (h < top)
    if robot_excl is not None and cand.any():
        ci = np.flatnonzero(cand)
        cand[ci[robot_excl(fc[ci])]] = False
    if cand.sum() < 3:
        return []
    ci = np.flatnonzero(cand)
    P = fc[ci]
    u, v = plane_basis(n)
    o = -d * n
    ax = np.array([(axis - o) @ u, (axis - o) @ v])
    hangs = hanging(P, h[ci], np.stack([(P - o) @ u, (P - o) @ v], 1), n, base, depth)
    pairs = cKDTree(P).query_pairs(link, output_type="ndarray")
    pairs = pairs[hangs[pairs[:, 0]] == hangs[pairs[:, 1]]]     # what hangs beside a standing thing is not that thing
    A = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(len(P), len(P)))
    nc, lab = connected_components(A, directed=False)
    area = 0.5 * np.linalg.norm(np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]), axis=1)

    def box(fi, hang):
        """The upright box of the faces fi and what it is judged by."""
        Q = V[F[fi]].reshape(-1, 3)
        q2 = np.stack([(Q - o) @ u, (Q - o) @ v], 1)
        hq = Q @ n + d
        start, top_h = np.quantile(hq, [0.02, 0.98])
        c, ext, ang = footprint(q2, ax, thick)
        low = 0.0
        if hang:                                        # its lower edge: where half of the cells along its face end
            k = np.floor(q2 @ [np.cos(ang), np.sin(ang)] / OBST_HANG_CELL_M).astype(int)
            low = float(np.median(ndimage.minimum(hq, k, np.unique(k))))
        across = np.array([-np.sin(ang), np.cos(ang)])
        across *= np.sign((c - ax) @ across) or 1.0
        fill = filled(q2, hq, ang)

        def drawn(back, up):
            """The box with its side away from the arm `back` nearer and its lower edge `up` higher."""
            c1, e1 = c - across * back / 2, ext - [0, back / 2]
            Vs, Fs = box_grid(o, u, v, n, c1, e1, ang, float(top_h), low=low + up)
            past = max((float(seen_past(Vs, view, D, px=0).mean()) for view, D in depth.values()), default=0.0)
            return dict(fi=fi, hang=hang, Q=Q, q2=q2, low=low + up, start=start, top=float(top_h), c=c1, ext=e1, V=Vs,
                        F=Fs, past=past, fill=fill)

        r, back, up = drawn(0, 0), 0.0, 0.0
        while r["past"] > OBST_PAST and fill >= OBST_FILL:      # seen past: smaller, down to `thick`, while that helps
            tries = [(back + OBST_CUT_M, up)] if 2 * ext[1] - back - OBST_CUT_M >= thick - 1e-9 else []
            tries += [(back, up + OBST_CUT_M)] if hang and top_h - low - up > 2 * OBST_CUT_M else []
            smaller = min(((drawn(*t), t) for t in tries), key=lambda x: x[0]["past"], default=(r, None))
            if smaller[0]["past"] >= r["past"]:
                break
            r, (back, up) = smaller
        return r

    pieces = []
    for k in range(nc):
        fi = ci[lab == k]
        if area[fi].sum() >= min_m2 / 4 and np.quantile(V[F[fi]].reshape(-1, 3) @ n + d, 0.98) >= min_h:
            pieces.append(box(fi, bool(hangs[lab == k][0])))
    # tall pieces of one kind whose footprints nearly touch, at the same heights, are one structure, if no camera
    # sees past the box round both
    i, j = 0, 1
    while i < len(pieces) - 1:
        a, b = pieces[i], pieces[j]
        r = None
        if a["hang"] == b["hang"] and min(a["top"], b["top"]) > max(a["start"], b["start"]) and np.isfinite(
                cKDTree(a["q2"]).query(b["q2"], distance_upper_bound=merge)[0]).any():
            r = box(np.concatenate([a["fi"], b["fi"]]), a["hang"])
        if r is not None and r["past"] <= OBST_PAST and r["fill"] >= OBST_FILL:
            pieces = [r] + [p for k, p in enumerate(pieces) if k not in (i, j)]
            i, j = 0, 1
        else:
            i, j = (i, j + 1) if j + 1 < len(pieces) else (i + 1, i + 2)
    out = []
    for r in pieces:
        fi = r["fi"]
        a_m2 = float(area[fi].sum())
        dist = float(np.linalg.norm(r["q2"] - ax, axis=1).min())
        if a_m2 < min_m2 or dist > reach:
            continue
        if r["past"] > OBST_PAST_MAX or r["fill"] < OBST_FILL:
            log(f"  no obstacle at {np.round(r['Q'].mean(0), 2)}: a camera sees past {r['past']:.0%} of its box, "
                f"the measured points fill {r['fill']:.0%} of its side")
            continue
        Vs, ext, top_h = r["V"], r["ext"], r["top"]
        dd, _ = cKDTree(r["Q"]).query(Vs)
        cls = np.where(dd < OBST_MEASURED_M, 0, 1).astype(np.uint8)
        side = 4 * (ext[0] + ext[1]) * (top_h - r["low"]) + 4 * ext[0] * ext[1]
        faces = np.zeros(len(F), bool)
        faces[fi] = True
        meta = dict(kind="obstacle", footprint_m=[round(2 * float(ext[0]), 3), round(2 * float(ext[1]), 3)],
                    height_m=round(top_h, 3), nearest_to_arm_axis_m=round(dist, 3), measured_m2=round(a_m2, 3),
                    box_m2=round(float(side), 3), measured_share=round(float((cls == 0).mean()), 3),
                    centre=[round(float(x), 3) for x in (o + r["c"][0] * u + r["c"][1] * v)])
        if r["hang"]:
            meta["bottom_m"] = round(r["low"], 3)
        out.append(dict(V=Vs, F=r["F"], cls=cls, faces=faces, meta=meta, measured=r["Q"]))
        log(f"  obstacle: {meta}")
    out.sort(key=lambda r: r["meta"]["nearest_to_arm_axis_m"])
    return out
