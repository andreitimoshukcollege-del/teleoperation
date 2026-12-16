"""Objects proposed automatically (ADR 0040 amendment 3 item 1): clusters of the fused surface standing on a support
surface, then a SAM 2.1 mask per object in every view, prompted from the cluster's projection.

No colours, sizes or places are assumed. A cluster is a connected region of the height map above the plane (5 mm
cells) that rises at least 2 cm, touches the surface, and is not part of the robot's footprint or a structure that
leaves the box (a wall or a column: those stay measured mesh).
"""
import numpy as np
from scipy import ndimage
import cv2

from .geom import plane_basis

GRID = 0.005
MIN_HEIGHT = 0.02
MIN_AREA = 0.0004       # 4 cm^2
MAX_FOOT = 0.45         # a footprint wider than this is structure, not an object
TOUCH = 0.025           # the cluster's lowest point within this of the surface
SPLIT_LEVELS = (0.015, 0.02, 0.025)   # heights at which a region is tested for separate cores (objects joined by a
                                      # low bridge of fused surface: TSDF smear between two objects a few cm apart)
CORE = 0.6             # an object's core: its points above this share of its height. The fused surface smears 1-2 cm
                        # around an object's foot; the core is what prompts SAM and bounds the shadow refine
SPLIT_REACH = 0.02      # a region's cell joins its nearest core within this; farther (the bridge itself) is dropped


class Seed:
    def __init__(self, k, P, cells, plane, grid):
        self.id, self.P, self.cells, self.plane, self.grid = k, P, cells, plane, grid
        n, d = plane
        self.h = P @ n + d
        self.top = P[np.argmax(self.h)]
        self.centre = np.median(P, 0)
        self.height = float(np.percentile(self.h, 98))
        self.core = self.h >= CORE * self.height
        n, d = plane
        u, v = plane_basis(n)
        i0 = cells[1]
        ij = np.floor(np.stack([P[self.core] @ u, P[self.core] @ v], -1) / grid).astype(int) - i0
        cc = np.zeros_like(cells[0])
        ok = (ij >= 0).all(1) & (ij[:, 0] < cc.shape[0]) & (ij[:, 1] < cc.shape[1])
        cc[ij[ok, 0], ij[ok, 1]] = True
        self.core_cells = ndimage.binary_fill_holes(ndimage.binary_closing(cc, iterations=1) | cc) & cells[0]

    def footprint_fn(self, dilate_m=0.01, core=False):
        """fn(points (..., 3)) -> bool: over the cluster's footprint (core=True: its core's) dilated by dilate_m."""
        n, d = self.plane
        u, v = plane_basis(n)
        r = int(np.ceil(dilate_m / self.grid))
        base = self.core_cells if core else self.cells[0]
        cells = ndimage.binary_dilation(base, iterations=r) if r else base
        i0 = self.cells[1]

        def fn(X):
            ij = np.floor(np.stack([X @ u, X @ v], -1) / self.grid).astype(int) - i0
            ok = (ij[..., 0] >= 0) & (ij[..., 0] < cells.shape[0]) & (ij[..., 1] >= 0) & (ij[..., 1] < cells.shape[1])
            out = np.zeros(X.shape[:-1], bool)
            out[ok] = cells[ij[ok][:, 0], ij[ok][:, 1]]
            return out
        return fn


def clusters(P, plane, exclude_fn=None, box_top=0.5, grid=GRID, log=print):
    """Seeds from points P (n,3) (the fused surface inside the box): height map above the plane, components."""
    n, d = plane
    h = P @ n + d
    u, v = plane_basis(n)
    sel = h > 0.006
    if exclude_fn is not None:
        sel &= ~exclude_fn(P)
    Q = P[sel]
    hq = h[sel]
    if len(Q) == 0:
        return []
    uv = np.stack([Q @ u, Q @ v], 1)
    i0 = np.floor(uv.min(0) / grid).astype(int) - 2
    ij = np.floor(uv / grid).astype(int) - i0
    shape = tuple(ij.max(0) + 3)
    hm = np.zeros(shape)
    np.maximum.at(hm, (ij[:, 0], ij[:, 1]), hq)
    occ = hm > 0.01
    occ = ndimage.binary_closing(occ, iterations=1) | occ
    lab, nl = ndimage.label(occ, structure=np.ones((3, 3)))
    lab, nl = split_regions(lab, nl, hm, grid, log)
    seeds = []
    pl = lab[ij[:, 0], ij[:, 1]]
    for k in range(1, nl + 1):
        cells = lab == k
        area = cells.sum() * grid * grid
        pts = pl == k
        if pts.sum() < 30:
            continue
        hk = hq[pts]
        Ii, Jj = np.nonzero(cells)
        foot = max(np.ptp(Ii), np.ptp(Jj)) * grid
        why = None
        if np.percentile(hk, 98) < MIN_HEIGHT:
            why = "low"
        elif area < MIN_AREA:
            why = "small"
        elif np.percentile(hk, 2) > TOUCH:
            why = "floating"
        elif np.percentile(hk, 99.5) > box_top - 0.03 or foot > MAX_FOOT:
            why = "structure"
        if why:
            if area > 0.001:
                log(f"    cluster {k}: {area * 1e4:.0f} cm2, h {np.percentile(hk, 98) * 100:.1f} cm: {why}")
            continue
        s = Seed(len(seeds), Q[pts], (cells, i0), plane, grid)
        log(f"    object {s.id}: footprint {area * 1e4:.0f} cm2, height {s.height * 100:.1f} cm, centre "
            f"{np.round(s.centre, 3).tolist()}")
        seeds.append(s)
    return seeds


def split_regions(lab, nl, hm, grid, log=print):
    """Separate objects that one region holds: per region, the level in SPLIT_LEVELS giving the most cores that are
    objects in their own right (area >= MIN_AREA, rising >= MIN_HEIGHT). With two or more, each cell joins its nearest
    core if within SPLIT_REACH and the rest (the bridge) is dropped. Returns a new (labels, count)."""
    out = np.zeros_like(lab)
    m = 0
    reach = SPLIT_REACH / grid
    for k in range(1, nl + 1):
        reg = lab == k
        best = None
        for lv in SPLIT_LEVELS:
            cl, nc = ndimage.label(reg & (hm >= lv), structure=np.ones((3, 3)))
            good = [c for c in range(1, nc + 1)
                    if (cl == c).sum() * grid * grid >= MIN_AREA and hm[cl == c].max() >= MIN_HEIGHT]
            if len(good) >= 2 and (best is None or len(good) > len(best[2])):
                best = (lv, cl, good)
        if best is None:
            m += 1
            out[reg] = m
            continue
        lv, cl, good = best
        cores = np.zeros_like(lab)
        for j, c in enumerate(good):
            cores[cl == c] = j + 1
        dist, (ii, jj) = ndimage.distance_transform_edt(cores == 0, return_indices=True)
        near = cores[ii, jj]
        keep = reg & (dist <= reach)
        for j in range(len(good)):
            out[keep & (near == j + 1)] = m + j + 1
        log(f"    region {k}: split into {len(good)} at {lv * 100:.1f} cm")
        m += len(good)
    return out, m


def prompts(seeds, K, T_cam_base, w, h, scene_depth=None, pad=4, vis_tol=0.02, min_px=40):
    """Per seed visible in the view: box, points, labels (positive at the top centre; negatives at the other visible
    objects' top centres inside the box). scene_depth (h, w) (the fused surface rendered into the view) drops points
    hidden behind something else. Returns {seed id: (box, pts, lbs, projected pixel coords of visible points)}."""
    out = {}
    tops = {}
    for s in seeds:
        Pc = s.P @ T_cam_base[:3, :3].T + T_cam_base[:3, 3]
        z = Pc[:, 2]
        ok = z > 0.05
        uv = Pc[:, :2] / np.maximum(z[:, None], 1e-6) * np.diag(K)[:2] + K[:2, 2]
        ok &= (uv[:, 0] >= 0) & (uv[:, 0] < w) & (uv[:, 1] >= 0) & (uv[:, 1] < h)
        if scene_depth is not None and ok.any():
            ui, vi = uv[ok, 0].astype(int), uv[ok, 1].astype(int)
            sd = scene_depth[vi, ui]
            vis = (sd <= 0) | (z[ok] < sd + vis_tol)
            okk = np.flatnonzero(ok)
            ok[okk[~vis]] = False
        if ok.sum() < min_px:
            continue
        q = uv[ok]
        # the box: the core's visible points and their feet on the surface (the core's prism, without the smear)
        kc = ok & s.core
        if kc.sum() >= 10:
            n_ = s.plane[0]
            F_ = s.P[kc] - s.h[kc, None] * n_[None]
            Fc = F_ @ T_cam_base[:3, :3].T + T_cam_base[:3, 3]
            fz = np.maximum(Fc[:, 2], 1e-6)
            fuv = Fc[:, :2] / fz[:, None] * np.diag(K)[:2] + K[:2, 2]
            qc = np.concatenate([uv[kc], fuv[Fc[:, 2] > 0.05]])
        else:
            qc = q
        x0, y0 = np.percentile(qc, 1, 0) - pad
        x1, y1 = np.percentile(qc, 99, 0) + pad
        # top centre: the visible points in the top 30 % of the height, nearest their median
        hh = s.h[ok]
        top = q[hh >= np.percentile(hh, 70)]
        pc = top[np.argmin(np.linalg.norm(top - np.median(top, 0), axis=1))]
        tops[s.id] = pc
        out[s.id] = [[float(max(0, x0)), float(max(0, y0)), float(min(w - 1, x1)), float(min(h - 1, y1))],
                     [[float(pc[0]), float(pc[1])]], [1], q]
    for k, v in out.items():
        x0, y0, x1, y1 = v[0]
        for j, pc in tops.items():
            if j != k and x0 <= pc[0] <= x1 and y0 <= pc[1] <= y1:
                v[1].append([float(pc[0]), float(pc[1])])
                v[2].append(0)
    return out


def refine(mask, K, T_cam_base, plane, seed, scene_depth, seed_px, tol=0.005, prism_dilate=0.012, samples=24):
    """Generic shadow and surface refine of a SAM mask. Drops pixels
    - whose ray never passes through the object's prism (its core footprint dilated by prism_dilate, from the surface
      to its height plus 1 cm): the shadow beside it, the table, a neighbour;
    - whose ray meets the support plane outside the core footprint (dilated 1 cm) where the measured surface lies on
      the plane (within tol).
    Then keeps the component holding the seed's projection and fills holes."""
    if mask.sum() < 20:
        return mask
    n, d = plane
    vv, uu = np.nonzero(mask)
    R, t = T_cam_base[:3, :3], T_cam_base[:3, 3]
    C = -R.T @ t
    dirs = np.stack([(uu - K[0, 2]) / K[0, 0], (vv - K[1, 2]) / K[1, 1], np.ones(len(uu))], 1) @ R  # base, z_cam = 1
    den = dirs @ n
    lam = -(C @ n + d) / np.where(np.abs(den) < 1e-9, 1e-9, den)   # = camera depth of the plane hit
    X = C + lam[:, None] * dirs
    foot = seed.footprint_fn(0.01, core=True)(X)
    sd = scene_depth[vv, uu] if scene_depth is not None else np.zeros(len(uu))
    on_plane = (sd > 0) & (np.abs(sd - lam) < tol + 0.01 * lam)
    drop = (lam > 0) & ~foot & on_plane
    # the prism test: the ray's points at heights 0 .. height + 1 cm above the plane
    hs = np.linspace(0.0, seed.height + 0.01, samples)
    lam_h = (hs[None, :] - (C @ n + d)) / np.where(np.abs(den) < 1e-9, 1e-9, den)[:, None]   # (npx, samples)
    Xs = C[None, None] + lam_h[..., None] * dirs[:, None, :]
    inside = seed.footprint_fn(prism_dilate, core=True)(Xs) & (lam_h > 0)
    drop |= ~inside.any(1)
    m = mask.copy()
    m[vv[drop], uu[drop]] = False
    m = cv2.morphologyEx(m.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0
    lab, nl = ndimage.label(m)
    if nl == 0:
        return m
    hits = lab[np.clip(seed_px[:, 1].astype(int), 0, m.shape[0] - 1), np.clip(seed_px[:, 0].astype(int), 0, m.shape[1] - 1)]
    hits = hits[hits > 0]
    if len(hits):
        keep = np.bincount(hits).argmax()
    else:
        ar = np.bincount(lab.ravel())
        ar[0] = 0
        keep = ar.argmax()
    return ndimage.binary_fill_holes(lab == keep)
