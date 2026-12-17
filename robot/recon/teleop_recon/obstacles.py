"""Tall structures within the arm's reach (a building column, a shelf's side, a monitor) as parts of their own.

The measured scene keeps only the bench's own level, and walls are left to the backdrop. A tall thing the arm can
reach is different: the operator must see where it stands. What is left of the workspace box's surface after the
support and the objects took theirs is clustered; a cluster that rises at least OBST_MIN_H above the support and comes
within OBST_REACH_M of the arm's yaw axis becomes an upright box: its footprint the minimum-area rectangle of the
cluster's points on the support (at least OBST_MIN_THICK_M thick, grown away from the arm, where the cameras could not
see), from the support up to the cluster's top. Most of such a box is usually invented (a column is seen on one face);
its texels away from the measured points are marked completed, and the share of its surface the measurements cover is
reported, so the headset can draw a mostly invented one as an outline. Tall pieces whose footprints come within
OBST_MERGE_M of each other (a column's two seen faces) are one box. The build draws the box flat, in the median of its
measured colour.
"""
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

from .geom import plane_basis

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


def box_grid(o, u, v, n, c, ext, ang, h, step=0.02):
    """Upright box as a grid mesh of about step metres: footprint centre c (2,) in the plane basis (u, v), half extents
    ext (2,), angle ang (rad), from the plane (point o, normal n) up to h. V (k, 3), F (m, 3), outward."""
    ca, sa = np.cos(ang), np.sin(ang)
    a, b = np.array([ca, sa]), np.array([-sa, ca])
    q = [c + sx * ext[0] * a + sy * ext[1] * b for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    P = [o + x[0] * u + x[1] * v for x in q]
    up = h * n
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


def find(V, F, taken, n, d, axis, robot_excl=None, reach=OBST_REACH_M, top=OBST_TOP_M, base=OBST_BASE_M,
         min_h=OBST_MIN_H, min_m2=OBST_MIN_M2, link=OBST_LINK_M, merge=OBST_MERGE_M, thick=OBST_MIN_THICK_M,
         log=print):
    """Obstacles in the surface (V, F) not yet taken (bool per face): [dict(V, F, cls, faces (bool per face),
    meta)], nearest the arm first. axis: a point on the arm's yaw axis; robot_excl: fn(P) -> bool (the robot's)."""
    n = np.asarray(n, float)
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
    pairs = cKDTree(P).query_pairs(link, output_type="ndarray")
    A = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(len(P), len(P)))
    nc, lab = connected_components(A, directed=False)
    u, v = plane_basis(n)
    o = -d * n
    ax = np.array([(axis - o) @ u, (axis - o) @ v])
    area = 0.5 * np.linalg.norm(np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]), axis=1)
    out = []
    import cv2
    pieces = []
    for k in range(nc):
        fi = ci[lab == k]
        Q = V[F[fi]].reshape(-1, 3)
        top_h = float(np.quantile(Q @ n + d, 0.98))
        a_m2 = float(area[fi].sum())
        if top_h >= min_h and a_m2 >= min_m2 / 4:
            pieces.append((fi, Q, np.stack([(Q - o) @ u, (Q - o) @ v], 1)))
    # tall pieces whose footprints nearly touch are one structure (union-find)
    root = list(range(len(pieces)))

    def find_root(i):
        while root[i] != i:
            root[i] = root[root[i]]
            i = root[i]
        return i
    trees = [cKDTree(p[2]) for p in pieces]
    for i in range(len(pieces)):
        for j in range(i + 1, len(pieces)):
            dd, _ = trees[i].query(pieces[j][2], distance_upper_bound=merge)
            if np.isfinite(dd).any():
                root[find_root(j)] = find_root(i)
    groups = {}
    for i in range(len(pieces)):
        groups.setdefault(find_root(i), []).append(i)
    for g in sorted(groups.values()):
        fi = np.concatenate([pieces[i][0] for i in g])
        a_m2 = float(area[fi].sum())
        Q = np.vstack([pieces[i][1] for i in g])
        q2 = np.vstack([pieces[i][2] for i in g])
        hq = Q @ n + d
        dist = float(np.linalg.norm(q2 - ax, axis=1).min())
        top_h = float(np.quantile(hq, 0.98))
        if a_m2 < min_m2 or top_h < min_h or dist > reach:
            continue
        (cx, cy), (w, hh), angd = cv2.minAreaRect(q2.astype(np.float32))
        ang = np.deg2rad(angd)
        ext = np.array([w, hh], float) / 2
        c = np.array([cx, cy], float)
        # the thin side grown to `thick`, away from the arm (the side the cameras could not see)
        dirs = np.array([[np.cos(ang), np.sin(ang)], [-np.sin(ang), np.cos(ang)]])
        for j in range(2):
            if 2 * ext[j] < thick:
                grow = thick / 2 - ext[j]
                away = np.sign((c - ax) @ dirs[j]) or 1.0
                c = c + away * grow * dirs[j]
                ext[j] = thick / 2
        Vs, Fs = box_grid(o, u, v, n, c, ext, ang, top_h)
        dd, _ = cKDTree(Q).query(Vs)
        cls = np.where(dd < OBST_MEASURED_M, 0, 1).astype(np.uint8)
        side = 2 * (2 * ext[0] + 2 * ext[1]) * top_h + 4 * ext[0] * ext[1]
        faces = np.zeros(len(F), bool)
        faces[fi] = True
        meta = dict(kind="obstacle", footprint_m=[round(2 * float(ext[0]), 3), round(2 * float(ext[1]), 3)],
                    height_m=round(top_h, 3), nearest_to_arm_axis_m=round(dist, 3), measured_m2=round(a_m2, 3),
                    box_m2=round(float(side), 3), measured_share=round(float((cls == 0).mean()), 3),
                    centre=[round(float(x), 3) for x in (o + c[0] * u + c[1] * v)])
        out.append(dict(V=Vs, F=Fs, cls=cls, faces=faces, meta=meta, measured=Q))
        log(f"  obstacle: {meta}")
    out.sort(key=lambda r: r["meta"]["nearest_to_arm_axis_m"])
    return out
