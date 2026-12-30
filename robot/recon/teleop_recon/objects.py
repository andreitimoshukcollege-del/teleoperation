"""Objects proposed automatically (ADR 0040 amendment 3 item 1): clusters of the fused surface standing on a support
surface, then a SAM 2.1 mask per object in every view, prompted from the cluster's projection.

No colours, sizes or places are assumed. A cluster is a connected region of the height map above the plane (5 mm
cells) that rises at least 2 cm, touches the surface, and is not part of the robot's footprint or a structure that
leaves the box or goes on past the surface's edge (a column, a wall: those stay measured mesh), however wide it is.
Beside the surface, where nothing says how far a thing goes on, a wide one is structure too (another table, a chair).
"""
import numpy as np
from scipy import ndimage
import cv2

from .geom import plane_basis

GRID = 0.005
MIN_HEIGHT = 0.02
FLAT_AREA, FLAT_WIDTH = 0.006, 0.05     # a lower cluster is an object all the same (a thin book, a tablet) when it covers
                        # 60 cm^2 and is 5 cm wide somewhere: neither a cable nor a bump of the measured table is both
MIN_AREA = 0.0004       # 4 cm^2
PAST_EDGE = 0.05        # what stands on the surface and goes on farther than this past its edge is structure, not an object.
                        # Less is a thing that juts out, or the edge found a little short of the true one under it
MAX_FOOT = 0.45         # what stands beside the surface and is wider than this is furniture, not an object
THIN_WIDTH = 0.015      # a footprint no wider than this (twice its largest inscribed radius) ...
THIN_ELONG = 4.0        # ... and this many times longer than wide is a cable or a strip: surface, not an object
TOUCH = 0.025           # the cluster's lowest point within this of the surface
SPLIT_LEVELS = (0.015, 0.02, 0.025)   # heights at which a region is tested for separate cores (objects joined by a
                                      # low bridge of fused surface: TSDF smear between two objects a few cm apart)
CORE = 0.6             # an object's core: its points above this share of its height. The fused surface smears 1-2 cm
                        # around an object's foot; the core is what prompts SAM and bounds the shadow refine
SPLIT_REACH = 0.02      # a region's cell joins its nearest core within this; farther (the bridge itself) is dropped
PLATFORM_BAND = 0.006   # a platform: the cells whose top lies within this of one level ...
PLATFORM_AREA = 0.008   # ... cover at least 80 cm^2 ...
PLATFORM_SHARE = 0.3    # ... and this share of the cluster's footprint, and something (>= MIN_AREA, rising
                        # >= MIN_HEIGHT above the level) stands on it. A flat-topped box with nothing on it stays one object
PLATFORM_DEPTH = 2      # stacks this deep are split (an object on an object on a platform)


REACH_FRAC = 0.5       # Seed.reach: a low part may stand out from the core by half the object's height ...
REACH_MIN = 0.01        # ... at least this (the refine's old fixed allowance) ...
REACH_MAX = 0.025       # ... at most this
NARROW_M = 0.025        # ... and only for an object whose core is narrower than this; a wider core is a fair footprint


MASK_MIN_SAM_IOU = 0.6        # accept_mask: SAM's own IoU estimate at least this ...
MASK_AREA_RANGE = (0.15, 1.6) # ... and the mask's area within these shares of its prompt box's


class Seed:
    def __init__(self, k, P, cells, plane, grid):
        self.id, self.P, self.cells, self.plane, self.grid = k, P, cells, plane, grid
        self.level = 0          # 0: stands on the support; 1: on a platform (another seed); ...
        self.on = None          # the seed it stands on (None: the support)
        self.platform = False   # other seeds stand on it
        self.top_m = None       # a platform's level above its plane (m), as platform_level measured it
        self.ring = None        # a hollow thing's rim (hollow.Ring)
        self.whole = None       # (cells, points) of the region it was cut from by a level, when that dropped a flat thing's
                                # area with the bridge: a board under it or beside it (split_regions)
        self.colour_only = False    # found in the pictures alone (standing.py): its P is no measurement
        self.flush = False      # a level of a stack that only SAM's outlines told from the next one (divide.flush)
        self.low = False        # under the height map's 2 cm, found by its outline and a step along it (low.py)
        self.slim = False       # ... and narrower than what the height map takes: a letter, a ruler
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
        self.Q = np.zeros((0, 3))

    def add_measured(self, Q):
        """Q (n, 3): the raw depth's points of this object (assign_depth). Their cells join the core: the prompts'
        box and the refine's prism then reach parts the fused surface's core leaves out (the T block's crossbar
        below 60 % of its height, the stack's lower books)."""
        self.Q = np.asarray(Q, float).reshape(-1, 3)
        if not len(self.Q):
            return
        ij, ok = _cells_of(self, self.Q, self.grid)
        mc = np.zeros_like(self.cells[0])
        mc[ij[ok, 0], ij[ok, 1]] = True
        mc = ndimage.binary_opening(mc) | (mc & self.core_cells)
        self.meas_cells = mc
        self.core_cells = self.core_cells | (mc & ndimage.binary_dilation(self.cells[0], iterations=2))

    @property
    def reach(self):
        """How far (m) a part of the object below its fused core may stand out from the core's footprint: a T block's
        crossbar, a stack's lower books. The depth cameras' 4 mm pixels and the fused surface flatten such low parts
        into the surface they stand on, so only the colour masks show them; half the object's height, within
        REACH_MIN .. REACH_MAX, for a narrow core (NARROW_M: a T's stem, 10 mm); REACH_MIN for a wider one, whose core
        is a fair footprint and where a larger allowance mostly lets the shadow in. Set from these two scenes: the
        12-15 T (10 mm stem) gains 0.53 -> 0.79 with it; given to the 12-03 cube (30 mm core) it loses 0.885 -> 0.87
        to the cube's shadow, and the 12-15 books, teal box (36 mm) and toy gain nothing."""
        if self.core_width >= NARROW_M:
            return REACH_MIN
        return float(np.clip(REACH_FRAC * self.height, REACH_MIN, REACH_MAX))

    @property
    def core_width(self):
        """The core footprint's width (m): twice its largest inscribed radius on the cell grid."""
        if not self.core_cells.any():
            return 0.0
        return 2.0 * float(ndimage.distance_transform_edt(np.pad(self.core_cells, 1)).max()) * self.grid

    def reach_feet(self):
        """(n, 3): the centres of the core's cells dilated by reach, on the object's plane (the prompt box's floor)."""
        n, d = self.plane
        u, v = plane_basis(n)
        r = int(np.ceil(self.reach / self.grid))
        cells = ndimage.binary_dilation(np.pad(self.core_cells, r), iterations=r)
        I, J = np.nonzero(cells)
        a = (I + self.cells[1][0] - r + 0.5) * self.grid
        b = (J + self.cells[1][1] - r + 0.5) * self.grid
        return a[:, None] * u[None] + b[:, None] * v[None] - d * n[None]

    def footprint_fn(self, dilate_m=0.01, core=False):
        """fn(points (..., 3)) -> bool: over the cluster's footprint (core=True: its core's) dilated by dilate_m."""
        n, d = self.plane
        u, v = plane_basis(n)
        r = int(np.ceil(dilate_m / self.grid))
        base = self.core_cells if core else self.cells[0]
        i0 = self.cells[1]
        if r:   # padded first: the cell array's margin is only 2-3 cells
            cells = ndimage.binary_dilation(np.pad(base, r), iterations=r)
            i0 = i0 - r
        else:
            cells = base

        def fn(X):
            ij = np.floor(np.stack([X @ u, X @ v], -1) / self.grid).astype(int) - i0
            ok = (ij[..., 0] >= 0) & (ij[..., 0] < cells.shape[0]) & (ij[..., 1] >= 0) & (ij[..., 1] < cells.shape[1])
            out = np.zeros(X.shape[:-1], bool)
            out[ok] = cells[ij[ok][:, 0], ij[ok][:, 1]]
            return out
        return fn


def clusters(P, plane, exclude_fn=None, box_top=0.5, grid=GRID, log=print, stacks=True, P_extra=None,
             P_depth=None, walls=None, open_fn=None, tables=()):
    """Seeds from points P (n,3) (the fused surface inside the box): height map above the plane, components. With
    stacks, a cluster with a platform (a flat level that other things stand on: a stack of books with objects on it)
    becomes the platform's seed plus the seeds standing on it (platform_split). P_extra: more points (the fused surface
    at a lower weight) that only the search above a platform uses: the platform itself is found in P. P_depth: the fixed
    cameras' raw depth points, for things on a platform that the fused surface lost (platform_split). walls: a list that
    gets the clusters too thin or small to be objects or with nothing seen under them, as seeds: a hollow thing's walls
    can be (hollow.find). open_fn: points of the plane -> where a camera sees that no surface is there; without it nothing
    is told to go on past the surface's edge. tables: other planes (n, d), the table as a camera sees it that stands
    wrongly: what lies on one of them, clear of the plane, is that table and no thing."""
    seeds = _clusters(P, plane, exclude_fn, box_top, grid, log, walls, open_fn, tables)
    if not stacks:
        return seeds
    out = []
    for s in seeds:
        out.extend(platform_split(s, exclude_fn, box_top, grid, log, depth=PLATFORM_DEPTH, P_extra=P_extra,
                                  P_depth=P_depth))
    for k, s in enumerate(out):
        s.id = k
    return out


def platform_level(s, grid=GRID, band=PLATFORM_BAND, standing=True):
    """The level (height above the seed's plane, m) of a platform in seed s, or None. Per cell of the seed's footprint
    its highest point; the level is the densest band of cell tops; it is a platform when its cells cover
    PLATFORM_AREA and PLATFORM_SHARE of the footprint and a region of cells MIN_HEIGHT above it (MIN_AREA or more)
    stands on it (standing False: whether or not anything does)."""
    n, d = s.plane
    u, v = plane_basis(n)
    cells, i0 = s.cells
    ij = np.floor(np.stack([s.P @ u, s.P @ v], -1) / grid).astype(int) - i0
    ok = (ij >= 0).all(1) & (ij[:, 0] < cells.shape[0]) & (ij[:, 1] < cells.shape[1])
    hm = np.full(cells.shape, -1.0)
    np.maximum.at(hm, (ij[ok, 0], ij[ok, 1]), s.h[ok])
    tops = hm[cells & (hm > 0)]
    if len(tops) < 10:
        return None
    step = band / 3
    lv = np.arange(MIN_HEIGHT, max(MIN_HEIGHT, tops.max()) + step, step)
    cnt = np.array([np.sum(np.abs(tops - L) <= band) for L in lv])
    if not len(cnt):
        return None
    j = int(np.argmax(cnt))
    L = float(np.median(tops[np.abs(tops - lv[j]) <= band]))
    flat = cells & (np.abs(hm - L) <= band)
    area, foot = flat.sum() * grid * grid, cells.sum() * grid * grid
    if area < PLATFORM_AREA or area < PLATFORM_SHARE * foot:
        return None
    if not standing:
        return L
    above = cells & (hm > L + MIN_HEIGHT)
    lab, nl = ndimage.label(above, structure=np.ones((3, 3)))
    if not any((lab == k).sum() * grid * grid >= MIN_AREA for k in range(1, nl + 1)):
        return None
    return L


SEEN_SHARE = 0.2        # a cluster of the raw depth with this share of its points over a found seed's footprint is that one


def platform_split(s, exclude_fn, box_top, grid, log, depth, P_extra=None, P_depth=None):
    """[s] when s has no platform, else [the platform's seed (s's points up to the level), the seeds standing on it
    (clusters above the level, against the platform's plane, in s's points and the P_extra points over s's footprint),
    recursively to depth]. A thin object leaves too few voxels for a cluster of the fused surface (the 12-20 T, its two
    cameras' surfaces a few mm apart), and yet each camera's own depth shows it: a cluster found with P_depth's points
    added is taken where the fused surface gave none; the seeds the fused surface did give stay as they are."""
    if depth <= 0:
        return [s]
    L = platform_level(s, grid)
    if L is None:
        return [s]
    n, d = s.plane
    top_plane = (n, d - L)
    Pa = s.P
    over = lambda X: X[s.footprint_fn(0.0)(X) & (X @ n + d > L + PLATFORM_BAND)]
    search = lambda X: clusters(X, top_plane, exclude_fn, box_top - L, grid, log=lambda *a: None, stacks=False)
    if P_extra is not None and len(P_extra):
        Pa = np.concatenate([s.P, over(P_extra)])
    above = search(Pa)
    if P_depth is not None and len(P_depth):
        above += [a for a in search(np.concatenate([Pa, over(P_depth)]))
                  if not any(o.footprint_fn(0.0)(a.P).mean() > SEEN_SHARE for o in above)]
    if not above:
        return [s]
    keep = s.h <= L + PLATFORM_BAND
    base = Seed(s.id, s.P[keep], s.cells, s.plane, grid)
    base.level, base.on, base.platform, base.top_m = s.level, s.on, True, L
    log(f"    platform: footprint {s.cells[0].sum() * grid * grid * 1e4:.0f} cm2 at {L * 100:.1f} cm, "
        f"{len(above)} on it")
    out = [base]
    for a in above:
        a.level, a.on = s.level + 1, base
        log(f"      on it: footprint {a.cells[0].sum() * grid * grid * 1e4:.0f} cm2, height {a.height * 100:.1f} cm, "
            f"centre {np.round(a.centre, 3).tolist()}")
        out.extend(platform_split(a, exclude_fn, box_top - L, grid, log, depth - 1, P_extra, P_depth))
    return out


def past_edge(flat, grid=GRID):
    """Per cell how far (m) it lies outside the surface the things stand on. flat: the cells it was measured in. What stands
    on it hides it: its largest piece, closed, without its dents (a support is convex)."""
    pad = 8
    closed = ndimage.binary_closing(np.pad(flat, pad), iterations=4)[pad:-pad, pad:-pad]
    lab, n = ndimage.label(closed)
    if n == 0:
        return np.zeros(flat.shape)
    ij = np.argwhere(lab == 1 + np.argmax(np.bincount(lab.ravel())[1:]))
    on = np.zeros(flat.shape, np.uint8)
    cv2.fillConvexPoly(on, cv2.convexHull(ij[:, ::-1].astype(np.int32)), 1)
    return ndimage.distance_transform_edt(on == 0) * grid


def _clusters(P, plane, exclude_fn=None, box_top=0.5, grid=GRID, log=print, walls=None, open_fn=None, tables=()):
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
    past = np.zeros(shape)
    if open_fn is not None:
        at = np.floor(np.stack([P @ u, P @ v], 1)[abs(h) <= 0.006] / grid).astype(int)
        lo = np.minimum(at.min(0, initial=0), i0)
        flat = np.zeros(np.maximum(at.max(0, initial=0) + 1, i0 + shape) - lo, bool)
        flat[tuple((at - lo).T)] = True
        a, b = i0 - lo
        flat[a:a + shape[0], b:b + shape[1]] &= hm < 0.01           # not the foot of a thing's own sides
        past = past_edge(flat, grid)[a:a + shape[0], b:b + shape[1]]
    occ = hm > 0.01
    occ = ndimage.binary_closing(occ, iterations=1) | occ
    lab, nl = ndimage.label(occ, structure=np.ones((3, 3)))
    wholes = []
    lab, nl = split_regions(lab, nl, hm, grid, log, wholes)
    wholes = [(ks, (reg, Q[reg[ij[:, 0], ij[:, 1]]])) for ks, reg in wholes]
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
        width = 2 * float(ndimage.distance_transform_edt(np.pad(cells, 1)).max()) * grid
        why = None
        if np.percentile(hk, 98) < MIN_HEIGHT and (area < FLAT_AREA or width < FLAT_WIDTH):
            why = "low"
        elif area < MIN_AREA:
            why = "small"
        elif np.percentile(hk, 2) > TOUCH:
            why = "floating"
        elif np.percentile(hk, 99.5) > box_top - 0.03 or foot > MAX_FOOT and np.median(past[cells]) > 0:
            why = "structure"
        elif any(np.median(abs(Q[pts] @ m + e)) < 2 * grid < np.median(hk - Q[pts] @ m - e) for m, e in tables):
            why = "structure (the table where a wrongly placed camera sees it)"
        elif np.median(past[cells]) == 0 and (past[cells] > PAST_EDGE).sum() * grid * grid >= MIN_AREA:
            # a thing hides the surface behind it, whose edge is then found under the thing: hidden is not open
            c = (np.argwhere(cells & (past > PAST_EDGE)) + i0 + 0.5) * grid
            seen = float(np.sum(open_fn(c @ np.stack([u, v]) - d * n))) * grid * grid
            why = f"structure ({seen * 1e4:.0f} of {len(c) * grid * grid * 1e4:.0f} cm2 past the edge seen open)" if seen >= MIN_AREA else None
        if why is None and width <= THIN_WIDTH and max(foot, grid) >= THIN_ELONG * width:
            why = f"thin ({width * 100:.1f} cm wide, {foot * 100:.0f} cm long)"
        if why:
            if area > 0.001 or why.startswith("thin"):
                log(f"    cluster {k}: {area * 1e4:.0f} cm2, h {np.percentile(hk, 98) * 100:.1f} cm: {why}")
            if walls is not None and why.startswith(("thin", "small", "floating")):
                walls.append(Seed(-1 - len(walls), Q[pts], (cells, i0), plane, grid))
            continue
        s = Seed(len(seeds), Q[pts], (cells, i0), plane, grid)
        s.whole = next((w for ks, w in wholes if k in ks), None)
        log(f"    object {s.id}: footprint {area * 1e4:.0f} cm2, height {s.height * 100:.1f} cm, centre "
            f"{np.round(s.centre, 3).tolist()}")
        seeds.append(s)
    return seeds


def _flat_thing(cells, grid):
    """Whether these cells are enough for a thing that is lower than MIN_HEIGHT."""
    return cells.sum() * grid * grid >= FLAT_AREA and \
        2 * float(ndimage.distance_transform_edt(np.pad(cells, 1)).max()) * grid >= FLAT_WIDTH


def split_regions(lab, nl, hm, grid, log=print, wholes=None):
    """Separate objects that one region holds: per region, the level in SPLIT_LEVELS giving the most cores that are
    objects in their own right (area >= MIN_AREA, rising >= MIN_HEIGHT). With two or more, each cell joins its nearest
    core if within SPLIT_REACH and the rest (the bridge) is dropped. Returns a new (labels, count). wholes: a list that
    gets (the new labels, the region's cells) where that rest is as large as a flat thing: a board that the cores stand
    on or touch is no bridge; the pictures tell (Build.split_touching)."""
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
        flat = wholes is not None and _flat_thing(reg & (dist > reach), grid)
        if flat:
            wholes.append((range(m + 1, m + 1 + len(good)), reg))
        log(f"    region {k}: split into {len(good)} at {lv * 100:.1f} cm" + (", with a flat thing's area between them" if flat else ""))
        m += len(good)
    return out, m


DEPTH_MIN_H = 0.008    # assign_depth: a raw depth point this far above an object's plane ...
DEPTH_PAD = 0.015      # ... over its footprint dilated by this, and no higher than its height plus DEPTH_TOP_PAD
DEPTH_TOP_PAD = 0.01


def assign_depth(seeds, P, min_h=DEPTH_MIN_H, pad=DEPTH_PAD, top_pad=DEPTH_TOP_PAD):
    """[(n_k, 3)] per seed: the points of P (the fixed cameras' raw median depth, base frame) that belong to it: over its
    footprint (dilated by pad), between min_h above its plane and its height plus top_pad; a point two seeds claim goes
    to the one standing higher (an object on a platform before the platform)."""
    out = [np.zeros((0, 3)) for _ in seeds]
    free = np.ones(len(P), bool)
    for k in sorted(range(len(seeds)), key=lambda k: (-seeds[k].level, seeds[k].id)):
        s = seeds[k]
        n, d = s.plane
        h = P @ n + d
        m = free & (h > min_h) & (h < s.height + top_pad)
        idx = np.flatnonzero(m)
        if len(idx):
            idx = idx[s.footprint_fn(pad)(P[idx])]
        out[k] = P[idx]
        free[idx] = False
    return out


def _cells_of(s, P, grid):
    n, _ = s.plane
    u, v = plane_basis(n)
    ij = np.floor(np.stack([P @ u, P @ v], -1) / grid).astype(int) - s.cells[1]
    ok = (ij >= 0).all(1) & (ij[:, 0] < s.cells[0].shape[0]) & (ij[:, 1] < s.cells[0].shape[1])
    return ij, ok


def prompts(seeds, K, T_cam_base, w, h, scene_depth=None, pad=4, vis_tol=0.02, min_px=40, valid=None):
    """Per seed visible in the view: box, points, labels (positive at the top centre; negatives at the other visible
    objects' top centres inside the box). scene_depth (h, w) (the fused surface rendered into the view) drops points
    hidden behind something else. valid (h, w) bool, the pixels the view shows (a plate's robot-free pixels): points on
    the others are dropped, so the box and the positive point come from what the view sees. The fused surface has the
    arm carved out, so scene_depth alone lets them land on the robot (black in a plate): SAM then segments that patch
    and the mask is thrown out (the 12-15 books in the left Femto: one view, no fit). Returns {seed id: (box, pts, lbs,
    projected pixel coords of visible points)}."""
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
        if valid is not None and ok.any():
            okk = np.flatnonzero(ok)
            ok[okk[~valid[uv[okk, 1].astype(int), uv[okk, 0].astype(int)]]] = False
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
        # the core's footprint grown by its reach, on the plane: low parts the fused surface flattened
        Fr = s.reach_feet() @ T_cam_base[:3, :3].T + T_cam_base[:3, 3]
        okr = Fr[:, 2] > 0.05
        if okr.any():
            qc = np.concatenate([qc, Fr[okr, :2] / Fr[okr, 2:3] * np.diag(K)[:2] + K[:2, 2]])
        Qs = getattr(s, "Q", None)
        if Qs is not None and len(Qs) >= 10:
            # the raw depth's points of the object and their feet: parts below the core (a crossbar, lower books)
            n_, d_ = s.plane
            Xc = Qs @ T_cam_base[:3, :3].T + T_cam_base[:3, 3]
            zq = np.maximum(Xc[:, 2], 1e-6)
            xuv = Xc[:, :2] / zq[:, None] * np.diag(K)[:2] + K[:2, 2]
            vq = (Xc[:, 2] > 0.05) & (xuv[:, 0] >= 0) & (xuv[:, 0] < w) & (xuv[:, 1] >= 0) & (xuv[:, 1] < h)
            if scene_depth is not None and vq.any():
                iq = np.flatnonzero(vq)
                sdq = scene_depth[xuv[iq, 1].astype(int), xuv[iq, 0].astype(int)]
                vq[iq[~((sdq <= 0) | (zq[iq] < sdq + vis_tol))]] = False
            if vq.sum() >= 10:
                Fq = Qs[vq] - (Qs[vq] @ n_ + d_)[:, None] * n_[None]
                Fc = Fq @ T_cam_base[:3, :3].T + T_cam_base[:3, 3]
                okf = Fc[:, 2] > 0.05
                fuv = Fc[okf, :2] / Fc[okf, 2:3] * np.diag(K)[:2] + K[:2, 2]
                qc = np.concatenate([qc, xuv[vq], fuv])
        if valid is not None:
            qc = _on_valid(qc, valid, w, h)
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


def _on_valid(uv, valid, w, h, min_keep=10):
    """uv (n, 2) without the points inside the image on pixels valid says the view does not show; points outside the
    image stay (the box is clipped to the image later). Unchanged when fewer than min_keep would be left."""
    if not len(uv):
        return uv
    inside = (uv[:, 0] >= 0) & (uv[:, 0] < w) & (uv[:, 1] >= 0) & (uv[:, 1] < h)
    ui = np.clip(uv[:, 0].astype(int), 0, w - 1)
    vi = np.clip(uv[:, 1].astype(int), 0, h - 1)
    keep = ~inside | valid[vi, ui]
    return uv[keep] if keep.sum() >= min_keep else uv


def accept_mask(mask, sam_iou, box, valid=None):
    """(mask, ok, area) for one refined SAM mask: the mask without the pixels the view does not show (valid False: the
    robot's, in a plate; the fit ignores them too), and whether it passes: SAM's IoU estimate at least MASK_MIN_SAM_IOU
    and its area within MASK_AREA_RANGE of the prompt box's (x0, y0, x1, y1)."""
    if valid is not None:
        mask = mask & valid
    barea = max(1.0, (box[2] - box[0]) * (box[3] - box[1]))
    a = float(mask.sum())
    ok = sam_iou >= MASK_MIN_SAM_IOU and MASK_AREA_RANGE[0] * barea <= a <= MASK_AREA_RANGE[1] * barea
    return mask, bool(ok), a


def refine(mask, K, T_cam_base, plane, seed, scene_depth, seed_px, tol=0.005, prism_dilate=0.012, samples=24):
    """Generic shadow and surface refine of a SAM mask. Drops pixels
    - whose ray never passes through the object's prism (its core footprint dilated by prism_dilate or the seed's
      reach, from the surface to its height plus 1 cm): the shadow beside it, the table, a neighbour;
    - whose ray meets the support plane outside the core footprint (dilated by the seed's reach) where the measured
      surface lies on the plane (within tol).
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
    reach = getattr(seed, "reach", REACH_MIN)
    foot = seed.footprint_fn(reach, core=True)(X)
    sd = scene_depth[vv, uu] if scene_depth is not None else np.zeros(len(uu))
    on_plane = (sd > 0) & (np.abs(sd - lam) < tol + 0.01 * lam)
    drop = (lam > 0) & ~foot & on_plane
    # the prism test: the ray's points at heights 0 .. height + 1 cm above the plane
    hs = np.linspace(0.0, seed.height + 0.01, samples)
    lam_h = (hs[None, :] - (C @ n + d)) / np.where(np.abs(den) < 1e-9, 1e-9, den)[:, None]   # (npx, samples)
    Xs = C[None, None] + lam_h[..., None] * dirs[:, None, :]
    inside = seed.footprint_fn(max(prism_dilate, reach), core=True)(Xs) & (lam_h > 0)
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
