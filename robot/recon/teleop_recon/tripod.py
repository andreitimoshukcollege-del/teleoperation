"""A fixed camera's tripod, fitted to what the other cameras see of it.

The model is the camera tripod in the lab: a hub under the camera body, at the body's 1/4-20 mount (Orbbec's drawing:
centred along the body, MOUNT_FROM_FRONT_M behind its front face), a centre column below the hub, three legs as tapered
tubes from the hub's rim to three feet on the table's plane (or the floor's), and the three spreader bars from the
column's foot to the legs. Its free parameters (TripodModel.NAMES): the hub's height, the first foot's direction, the
other two feet's angular offsets from 120 degrees, the three feet's distances from the axis, the column's length and
the legs' radius. They are fitted to the evidence a view has of the tripod:

  * the SAM 2.1 mask of the camera and its tripod in that view (pretrained, prompted from the camera's own depth points
    of the tripod first, then from the fitted model), as the silhouette IoU of the rendered rig (the body included)
    over the view's valid pixels, with the scan's parts in front of the tripod occluding it;
  * the viewing camera's steady depth points of the tripod (those connected to the mount, inside TRIPOD_R_M of its
    axis), as their truncated distance to the model's surface;
  * the feet rest on the table's plane, or on the floor's when the tripod's points reach below the table.

A tripod with too little evidence (no view with MIN_POINTS of its depth points, a fitted silhouette under MIN_PX, or a
final IoU under MIN_IOU) is not drawn: never a guessed one.

Why this works where a cone did not: the first round grew a cone of kept depth points under each camera. The tripod's
lower legs are one or two depth pixels wide at a metre, so their points are few and partly unsteady; the bench zone and
the speckle filters removed what was left, and the cone added flakes of what else stood inside it. Here the depth only
anchors the model (the upper legs, where it is dense); the silhouette, which is 10 to 20 colour pixels wide all along
every leg, fixes where the legs go, and the plane fixes where they end.
"""
import functools
import math

import numpy as np
import torch
from scipy import ndimage
from scipy.optimize import minimize
from scipy.spatial import cKDTree

from . import raster
from .device import DEV
from .texture import push_pull

MOUNT_FROM_FRONT_M = 0.0369  # Orbbec's drawing, bottom view: 1/4-20 UNC hole 36.90 mm behind the front face, on the
                             # body's centre line (a 4.8 mm location hole 14.00 mm further back)
HUB_R_M = 0.020              # the hub (head and crown) as one cylinder of this radius (assumed; its height is fitted)
LEG_TAPER = 0.65             # a leg's foot radius over its top radius (telescoping sections get thinner)
SPREADER_R_M = 0.004         # the spreader bars' radius (assumed: thin bars)
SPREADER_MIN_M = 0.06        # no spreader on a column shorter than this
TRIPOD_R_M = 0.45            # the tripod's points: within this of its axis across the support's plane ...
SEED_R_M = 0.15              # ... grown (LINK_M steps) from those within this of the axis and below the mount
LINK_M = 0.03
MIN_POINTS = 100             # a view's evidence: at least this many of the tripod's depth points ...
MIN_PX = 800                 # ... a fitted tripod (body excluded) at least this many visible colour pixels ...
MIN_IOU = 0.45               # ... and a final silhouette IoU of at least this
FLOOR_BELOW_M = 0.05         # tripod points this far below the table's plane: its feet are on the floor
FIT_SCALE = 0.5              # silhouettes compared at this share of the colour resolution
DEPTH_W = 0.5                # the depth term's weight against (1 - IoU)
DEPTH_TRUNC_M = 0.03
SEG_FIT, SEG_MESH = 8, 12    # tube segments while fitting / in the part
TEXEL_M = 0.004              # the tripod's texture: about this many metres per texel along and around each tube
MASK_ERODE_PX = 1            # a texel is seen where its pixel lies inside the view's mask eroded by this
OCCLUDE_M = 0.01
LEG_MIN_H_M = 0.10           # is_leg: a leg in the workspace rises at least this far above the table ...
LEG_ELONG = 3.0              # ... its points spread along one line at least this many times wider than across it ...
LEG_AIM_M = 0.06             # ... that line passes this close to the mount (the hub's radius, the fit's and pose's error)
LEG_ON_M = 0.03              # ... and measured surface within this of the line goes on ...
LEG_ON_SHARE = 0.8           # ... over this share of the way from its top to the mount: an object ends, a leg does not


# ------------------------------------------------------------------------------------------------------- geometry
def frame(n):
    """Two unit vectors spanning the plane normal to n."""
    a = np.array([1.0, 0, 0]) if abs(n[0]) < 0.9 else np.array([0, 1.0, 0])
    u = np.cross(n, a)
    u /= np.linalg.norm(u)
    return u, np.cross(n, u)


def tube(p0, p1, r0, r1, seg, cap0=False, cap1=False):
    """A tapered tube from p0 (radius r0) to p1 (radius r1): V (k, 3), N (k, 3), F (m, 3) outward, and per vertex
    (phi / 2 pi in [0, 1], t in [0, 1]) for its texture strip. Caps are fans at the ends (t 0 or 1, phi 0.5)."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    ax = p1 - p0
    L = max(np.linalg.norm(ax), 1e-9)
    e3 = ax / L
    e1, e2 = frame(e3)
    phi = np.linspace(0, 2 * np.pi, seg + 1)
    ring = np.cos(phi)[:, None] * e1 + np.sin(phi)[:, None] * e2
    V = np.vstack([p0 + r0 * ring, p1 + r1 * ring])
    slope = (r0 - r1) / L
    N = ring + slope * e3
    N = N / np.linalg.norm(N, axis=1, keepdims=True)
    N = np.vstack([N, N])
    UVt = np.vstack([np.stack([phi / (2 * np.pi), np.zeros(seg + 1)], 1), np.stack([phi / (2 * np.pi), np.ones(seg + 1)], 1)])
    j = np.arange(seg)
    k = seg + 1
    F = np.concatenate([np.stack([j, j + 1, k + j + 1], 1), np.stack([j, k + j + 1, k + j], 1)])
    Vs, Ns, Us, Fs = [V], [N], [UVt], [F]
    o = len(V)
    for cap, p, t, s in ((cap0, p0, 0.0, -1.0), (cap1, p1, 1.0, 1.0)):
        if not cap:
            continue
        r = r0 if t == 0 else r1
        Vc = np.vstack([p, p + r * ring[:-1]])
        Vs.append(Vc)
        Ns.append(np.tile(s * e3, (len(Vc), 1)))
        Us.append(np.tile([0.5, t], (len(Vc), 1)))
        i = np.arange(seg)
        Fc = np.stack([np.zeros(seg, int), 1 + i, 1 + (i + 1) % seg], 1) + o
        Fs.append(Fc)
        o += len(Vc)
    V, N, U, F = np.vstack(Vs), np.vstack(Ns), np.vstack(Us), np.vstack(Fs)
    # outward: the face normal along the vertex normals
    fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    flip = (fn * N[F].sum(1)).sum(1) < 0
    F[flip] = F[flip][:, [0, 2, 1]]
    return V, N, U, F


@functools.lru_cache(maxsize=None)
def _ring(seg):
    phi = np.linspace(0, 2 * np.pi, seg + 1)
    return np.cos(phi)[:, None], np.sin(phi)[:, None]


@functools.lru_cache(maxsize=None)
def _tube_faces(seg, cap0, cap1):
    """(faces of a tube, its number of vertices): the same for every tube with these caps."""
    V, _, _, F = tube([0, 0, 0], [0, 0, 1.0], 0.1, 0.1, seg, cap0, cap1)
    return F, len(V)


def tube_vertices(p0, p1, r0, r1, seg, cap0=False, cap1=False):
    """tube()'s vertices alone, for the fit, which asks for some ten thousand tubes."""
    ax = p1 - p0
    n = ax / max(math.sqrt(ax.dot(ax)), 1e-9)
    # frame(n), its cross products written out
    n0, n1, n2 = n.tolist()
    u = np.array([0.0, n2, -n1]) if abs(n0) < 0.9 else np.array([-n2, 0.0, n0])
    u /= math.sqrt(u.dot(u))
    u0, u1, u2 = u.tolist()
    v = np.array([n1 * u2 - n2 * u1, n2 * u0 - n0 * u2, n0 * u1 - n1 * u0])
    c, s = _ring(seg)
    ring = c * u + s * v
    Vs = [p0 + r0 * ring, p1 + r1 * ring]
    if cap0:
        Vs += [p0[None], p0 + r0 * ring[:-1]]
    if cap1:
        Vs += [p1[None], p1 + r1 * ring[:-1]]
    return np.concatenate(Vs)


@functools.lru_cache(maxsize=64)
def _tubes_faces(seg, caps):
    Fs, o = [], 0
    for c0, c1 in caps:
        F, k = _tube_faces(seg, c0, c1)
        Fs.append(F + o)
        o += k
    return np.vstack(Fs)


def seg_dist(P, a, b, r0, r1):
    """Distance (n,) from points P (n, 3) to the surface of the tapered tube a-b (radii r0, r1), negative inside."""
    ab = b - a
    L2 = max(ab @ ab, 1e-12)
    t = np.clip((P - a) @ ab / L2, 0, 1)
    q = P - (a + t[:, None] * ab)
    return np.sqrt((q * q).sum(1)) - (r0 + (r1 - r0) * t)


class TripodModel:
    """The tripod under one camera: mount M (base), the support's up normal n and offset d (height = P @ n + d), the
    feet's plane height zf (relative to the support's plane)."""
    NAMES = ("hub_m", "theta0_rad", "dtheta1_rad", "dtheta2_rad", "foot0_m", "foot1_m", "foot2_m", "column_m", "leg_r_m")
    LO = np.array([0.02, -np.inf, -0.6, -0.6, 0.08, 0.08, 0.08, 0.02, 0.005])
    HI = np.array([0.15, np.inf, 0.6, 0.6, 0.70, 0.70, 0.70, 0.40, 0.020])

    def __init__(self, M, n, d, zf):
        self.M, self.n, self.d, self.zf = np.asarray(M, float), np.asarray(n, float), float(d), float(zf)
        self.u, self.v = frame(self.n)

    def clip(self, x):
        x = np.asarray(x, float).copy()
        lo, hi = self.LO.copy(), self.HI.copy()
        top = self.M @ self.n + self.d - self.zf          # the mount's height over the feet's plane
        hi[0] = min(hi[0], max(top - 0.10, lo[0]))
        hi[7] = min(hi[7], max(top - x[0] - 0.03, lo[7]))
        return np.clip(x, lo, hi)

    def tubes(self, x):
        """[(name, p0, p1, r0, r1, cap0, cap1)] of the tripod with parameters x."""
        x = self.clip(x)
        a, th0, d1, d2, f0, f1, f2, c, rl = x
        n, M = self.n, self.M
        A = M - a * n                                      # the hub's foot: the legs' and the column's top
        B = A - (A @ n + self.d - self.zf) * n             # the axis on the feet's plane
        out = [("hub", M, A, HUB_R_M, HUB_R_M, True, True)]
        th = [th0, th0 + 2 * np.pi / 3 + d1, th0 + 4 * np.pi / 3 + d2]
        S = A - c * n                                      # the column's foot
        out.append(("column", A, S, rl, rl, False, True))
        for i, (t, f) in enumerate(zip(th, (f0, f1, f2))):
            dirn = np.cos(t) * self.u + np.sin(t) * self.v
            top = A + (HUB_R_M - rl) * dirn
            foot = B + f * dirn
            out.append((f"leg{i}", top, foot, rl, LEG_TAPER * rl, False, True))
            if c >= SPREADER_MIN_M:
                # the bar from the column's foot to the leg at the same height
                hS, h0, h1 = S @ n, top @ n, foot @ n
                if h1 < hS < h0:
                    s = (h0 - hS) / (h0 - h1)
                    q = top + s * (foot - top)
                    r_at = rl + (LEG_TAPER * rl - rl) * s
                    p0 = S + rl * dirn
                    p1 = q - r_at * dirn
                    if (p1 - p0) @ dirn > 0.01:
                        out.append((f"spreader{i}", p0, p1, SPREADER_R_M, SPREADER_R_M, False, False))
        return out

    def mesh(self, x, seg=SEG_FIT, tubes=None):
        """(V, F) of the tripod (tubes: self.tubes(x), when the caller has them). F is shared: not to be written to."""
        tubes = self.tubes(x) if tubes is None else tubes
        return (np.concatenate([tube_vertices(p0, p1, r0, r1, seg, c0, c1) for _, p0, p1, r0, r1, c0, c1 in tubes]),
                _tubes_faces(seg, tuple(t[5:] for t in tubes)))

    def dist(self, P, x, tubes=None):
        """Distance (n,) of points P (n, 3) to the tripod's surface (the closest tube)."""
        d = np.full(len(P), np.inf)
        for _, p0, p1, r0, r1, _, _ in self.tubes(x) if tubes is None else tubes:
            d = np.minimum(d, np.abs(seg_dist(P, p0, p1, r0, r1)))
        return d


# ------------------------------------------------------------------------------------------------------- evidence
def tripod_points(view, D, okc, steady, M, n, d, body_fn, drop):
    """The viewing camera's depth points (k, 3) of the tripod under mount M: depth pixels that are robot- and person-free
    (okc), steady, not flying, not the body (body_fn), not on the scan's parts (drop), inside TRIPOD_R_M of the axis and
    between the floor of the search (FLOOR_BELOW_M under ... the lowest point) and the mount, connected (LINK_M) to the
    seed (within SEED_R_M of the axis). Also (h, w) the pixel mask of those points."""
    h, w = D.shape
    vv, uu = np.mgrid[0:h, 0:w]
    sel = (D > 0) & okc & steady & ~drop
    if not sel.any():
        return np.zeros((0, 3)), np.zeros((h, w), bool)
    P = view.backproject(uu[sel] + 0.0, vv[sel] + 0.0, D[sel].astype(float))
    hs = P @ n + d
    hM = M @ n + d
    Q = P - M
    rad = np.linalg.norm(Q - (Q @ n)[:, None] * n, axis=1)
    ok = (rad <= TRIPOD_R_M) & (hs < hM + 0.005) & ~body_fn(P)
    # the table under it is not the tripod: a point within 1.5 cm of the support's plane is table (or a foot's rubber)
    ok &= np.abs(hs) > 0.015
    idx = np.flatnonzero(ok)
    if len(idx) < 3:
        return np.zeros((0, 3)), np.zeros((h, w), bool)
    X = P[idx]
    seed = (rad[idx] <= SEED_R_M) & (hs[idx] > hM - 0.35)
    if not seed.any():
        return np.zeros((0, 3)), np.zeros((h, w), bool)
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    pr = cKDTree(X).query_pairs(LINK_M, output_type="ndarray")
    A = coo_matrix((np.ones(len(pr)), (pr[:, 0], pr[:, 1])), shape=(len(X), len(X)))
    lab = connected_components(A, directed=False)[1]
    keep = np.isin(lab, np.unique(lab[seed]))
    m = np.zeros(h * w, bool)
    flat = np.flatnonzero(sel.ravel())
    m[flat[idx[keep]]] = True
    return X[keep], m.reshape(h, w)


def is_leg(P, M, n, d, X):
    """Are points P (k, 3; a thing found standing on the table, plane n.x + d = 0) a leg of the tripod under mount M?
    Only when all of it says so: tall and thin, its line runs up to the mount, and the raw depth X (m, 3; not cut at the
    workspace box) goes on along it all the way there. Anything else (a leg with an object against it too) is none."""
    h = P @ n + d
    P = P[h > 0.02]                                    # the fused surface smears around the foot
    if len(P) < 10 or not len(X) or h.max() < LEG_MIN_H_M or M @ n + d <= h.max():
        return False
    c = P.mean(0)
    _, s, A = np.linalg.svd(P - c, full_matrices=False)
    a = A[0]
    if s[0] < LEG_ELONG * s[1] or np.linalg.norm((M - c) - ((M - c) @ a) * a) > LEG_AIM_M:
        return False
    top = P[np.argmax(P @ (a if a @ n > 0 else -a))]
    way = top + np.linspace(0, 1, 12)[1:-1, None] * (M - top)
    return bool((cKDTree(X).query(way)[0] <= LEG_ON_M).mean() >= LEG_ON_SHARE)


def farthest(pts, k):
    if len(pts) <= k:
        return pts
    out = [len(pts) // 2]
    dmin = np.linalg.norm(pts - pts[out[0]], axis=1)
    for _ in range(k - 1):
        i = int(np.argmax(dmin))
        out.append(i)
        dmin = np.minimum(dmin, np.linalg.norm(pts - pts[i], axis=1))
    return pts[out]


# ------------------------------------------------------------------------------------------------------- the fit
class Fitter:
    """Fit one tripod to one view: pm (the plate dict of Surroundings._plate), scene depth (h, w) of what may stand in
    front of it (the scan's parts, the other bodies), the body's mesh (Vb, Fb) in base."""

    def __init__(self, model, pm, scene_depth, body, mask, points):
        self.m, self.pm = model, pm
        s = FIT_SCALE
        self.w, self.h = int(round(pm["w"] * s)), int(round(pm["h"] * s))
        K = np.asarray(pm["K"], float)
        self.K = np.array([[s * K[0, 0], 0, s * (K[0, 2] + 0.5) - 0.5], [0, s * K[1, 1], s * (K[1, 2] + 0.5) - 0.5],
                           [0, 0, 1]])
        import cv2
        self.valid = cv2.resize(pm["ok"].astype(np.uint8), (self.w, self.h), interpolation=cv2.INTER_NEAREST) > 0
        self.scene = torch.as_tensor(cv2.resize(np.asarray(scene_depth, np.float32), (self.w, self.h),
                                                interpolation=cv2.INTER_NEAREST), device=DEV)
        self.body, self._faces = body, {}
        self.set_mask(mask)
        self.P = points
        self.evals = 0

    def set_mask(self, mask):
        import cv2
        self.mask = torch.as_tensor(cv2.resize(mask.astype(np.uint8), (self.w, self.h),
                                               interpolation=cv2.INTER_NEAREST) > 0, device=DEV)
        self.vt = torch.as_tensor(self.valid, device=DEV)

    def silhouette(self, x, with_body=True, tubes=None):
        V, F = self.m.mesh(x, tubes=tubes)
        if with_body:
            Vb, Fb = self.body
            k = (id(F), len(V))
            if k not in self._faces:                # the same few sets of tubes over and over: their faces stay on the GPU
                self._faces[k] = F, torch.as_tensor(np.vstack([F, Fb + len(V)]), dtype=torch.int32, device=DEV)
            F = self._faces[k][1]
            V = np.concatenate([V, Vb])
        z = raster.render(V, F, self.pm["T"], self.K, self.w, self.h)[0][0]
        occ = (self.scene > 0) & (self.scene < z - OCCLUDE_M)
        return (z > 0) & ~occ

    def iou(self, x, tubes=None):
        s = self.silhouette(x, tubes=tubes) & self.vt
        m = self.mask & self.vt
        both, either = torch.stack([(s & m).sum(), (s | m).sum()]).tolist()
        return float(both) / max(float(either), 1.0)

    def cost(self, x):
        self.evals += 1
        tubes = self.m.tubes(x)
        c = 1.0 - self.iou(x, tubes)
        if len(self.P):
            c += DEPTH_W * float(np.mean(np.minimum(self.m.dist(self.P, x, tubes), DEPTH_TRUNC_M))) / DEPTH_TRUNC_M
        c += 0.02 * float((x[2] ** 2 + x[3] ** 2) / 0.36)       # mild: the feet near 120 degrees apart
        return c

    def coarse(self):
        best = []
        for a in (0.04, 0.08):
            for f in (0.15, 0.25, 0.35, 0.5):
                for th in np.radians(np.arange(0, 120, 10)):
                    x = self.m.clip([a, th, 0, 0, f, f, f, 0.10, 0.010])
                    best.append((self.cost(x), tuple(x)))
        best.sort()
        return [np.array(b[1]) for b in best[:3]]

    def refine(self, starts, iters=500):
        res = None
        for x0 in starts:
            r = minimize(lambda x: self.cost(self.m.clip(x)), x0, method="Nelder-Mead",
                         options=dict(maxiter=iters, xatol=1e-3, fatol=1e-4, initial_simplex=self._simplex(x0)))
            if res is None or r.fun < res.fun:
                res = r
        return self.m.clip(res.x), float(res.fun)

    @staticmethod
    def _simplex(x0):
        step = np.array([0.02, 0.25, 0.15, 0.15, 0.06, 0.06, 0.06, 0.05, 0.003])
        S = [np.asarray(x0, float)]
        for i in range(len(x0)):
            e = np.asarray(x0, float).copy()
            e[i] += step[i]
            S.append(e)
        return np.array(S)

    def prompts(self, x):
        """SAM prompts from the fitted model: the box around its visible silhouette (body included), and points on the
        visible centre of each leg (two), the column, the hub and the body."""
        s = FIT_SCALE
        sil = (self.silhouette(x) & self.vt).cpu().numpy()
        ys, xs = np.nonzero(sil)
        if not len(xs):
            return None
        box = [max(0, xs.min() / s - 15), max(0, ys.min() / s - 15), min(self.pm["w"] - 1, xs.max() / s + 15),
               min(self.pm["h"] - 1, ys.max() / s + 15)]
        pts = []
        cand = [(p0, p1, (0.3, 0.7)) for nm, p0, p1, *_ in self.m.tubes(x) if nm.startswith("leg")]
        cand += [(p0, p1, (0.5,)) for nm, p0, p1, *_ in self.m.tubes(x) if nm in ("column", "hub")]
        Vb = self.body[0]
        cand.append((Vb.mean(0), Vb.mean(0), (0.5,)))
        er = ndimage.binary_erosion(sil, iterations=1)
        for p0, p1, ts in cand:
            for t in ts:
                X = p0 + t * (p1 - p0)
                uv, z = self.pm["view"].project(X[None])
                ui, vi = int(round(uv[0, 0] * s)), int(round(uv[0, 1] * s))
                if z[0] > 0.05 and 0 <= ui < self.w and 0 <= vi < self.h and er[vi, ui]:
                    pts.append([uv[0, 0], uv[0, 1]])
        return box, pts


def initial_prompts(pm, mask_pts, body_px):
    """SAM prompts from the tripod's depth points projected to the colour view (mask_pts (k, 2) pixel coordinates) and
    the body's pixels: the box around both, and up to six points (the body's centre and farthest-point samples of the
    projected points that lie where they are dense)."""
    w, h = pm["w"], pm["h"]
    q = mask_pts[(mask_pts[:, 0] >= 0) & (mask_pts[:, 0] < w) & (mask_pts[:, 1] >= 0) & (mask_pts[:, 1] < h)]
    if len(q) < 10:
        return None
    ok = pm["ok"][q[:, 1].astype(int), q[:, 0].astype(int)]
    q = q[ok]
    if len(q) < 10:
        return None
    cnt = np.array([len(c) for c in cKDTree(q).query_ball_point(q, 5.0)])
    dense = q[cnt >= np.median(cnt)]
    pts = [list(p) for p in farthest(dense, 5)]
    allp = q
    if body_px is not None and len(body_px):
        allp = np.vstack([q, body_px])
        c = body_px.mean(0)
        if 0 <= c[0] < w and 0 <= c[1] < h:
            pts.append(list(c))
    box = [max(0, allp[:, 0].min() - 12), max(0, allp[:, 1].min() - 12), min(w - 1, allp[:, 0].max() + 12),
           min(h - 1, allp[:, 1].max() + 12)]
    return box, pts


def fit_tripod(cid, M, support, floor_h, views, body_base, segment, log=print):
    """Fit camera cid's tripod. views: [dict(vid, pm, D, dview, okc, steady, drop, scene, body_fn)] (the other cameras:
    pm their plate, D / dview their depth, okc (h, w) robot- and person-free depth pixels, steady (h, w) bool, drop (h, w)
    depth pixels on the scan's parts, scene (H, W) the colour view's depth of what stands in front, body_fn a function of
    base points saying which are inside a camera body); body_base (Vb, Fb) the body in base; segment(img, box, points)
    -> (mask, score): SAM. Returns (TripodModel, x, evidence dict) or (None, None, evidence dict)."""
    n, d = np.asarray(support.n, float), float(support.d)
    ev = dict(views={})
    best, used = None, {}
    for vw in views:
        P, pmask = tripod_points(vw["dview"], vw["D"], vw["okc"], vw["steady"], M, n, d, vw["body_fn"], vw["drop"])
        e = dict(depth_points=int(len(P)))
        ev["views"][vw["vid"]] = e
        if len(P) < MIN_POINTS:
            e["why"] = f"fewer than {MIN_POINTS} of its depth points in this view"
            continue
        below = int(((P @ n + d) < -FLOOR_BELOW_M).sum())
        zf = float(floor_h) if below >= 20 else 0.0
        e["feet_on"] = "floor" if zf else "table"
        model = TripodModel(M, n, d, zf)
        pm = vw["pm"]
        uv, z = pm["view"].project(P)
        uvb, zb = pm["view"].project(body_base[0])
        pr = initial_prompts(pm, uv[z > 0.05], uvb[zb > 0.05])
        if pr is None:
            e["why"] = "its depth points do not fall in this colour view"
            continue
        mask, score = segment(pm["img8"], *pr)
        e["sam_first"] = dict(box=[round(float(b)) for b in pr[0]], points=len(pr[1]), score=round(float(score), 3),
                              px=int(mask.sum()))
        F = Fitter(model, pm, vw["scene"], body_base, mask, P)
        x, c = F.refine(F.coarse())
        e["iou_first"] = round(F.iou(x), 4)
        pr2 = F.prompts(x)
        if pr2 is not None and len(pr2[1]) >= 3:
            mask2, score2 = segment(pm["img8"], *pr2)
            e["sam_refit"] = dict(box=[round(float(b)) for b in pr2[0]], points=len(pr2[1]), score=round(float(score2), 3),
                                  px=int(mask2.sum()))
            if score2 >= 0.5 and mask2.sum() > 0:
                F.set_mask(mask2)
                mask = mask2
                x, c = F.refine([x], iters=400)
        iou = F.iou(x)
        trip_px = int((F.silhouette(x, with_body=False) & F.vt).sum()) / FIT_SCALE ** 2
        dist = model.dist(P, x)
        e.update(iou=round(iou, 4), tripod_px=int(trip_px), cost=round(c, 4), evals=F.evals,
                 depth_median_mm=round(float(np.median(dist)) * 1000, 1),
                 depth_within_1cm=round(float((dist < 0.01).mean()), 3))
        if trip_px < MIN_PX:
            e["why"] = f"the fitted tripod shows fewer than {MIN_PX} pixels in this view"
            continue
        if iou < MIN_IOU:
            e["why"] = f"silhouette IoU {iou:.3f} under {MIN_IOU}"
            continue
        e["used"] = True
        used[vw["vid"]] = (model, x, mask)
        if best is None or iou > best[3]:
            best = (model, x, vw, iou, mask, P)
        log(f"  rig {cid}: tripod from the {vw['vid']} view: IoU {iou:.3f}, {len(P)} depth points, "
            f"{F.evals} evaluations")
    if best is None:
        ev["parameters"] = None
        ev["why"] = "no view has enough evidence of it: not drawn"
        return None, None, ev
    model, x, vw, iou, mask, P = best
    ev["parameters"] = dict(zip(TripodModel.NAMES, [round(float(v), 4) for v in x]))
    ev["feet_plane_m"] = round(model.zf, 4)
    ev["iou"] = round(float(iou), 4)
    ev["fit_view"] = vw["vid"]
    # the masks of every view whose own fit passed: the texture is sampled inside them
    ev["_mask"] = {v: m for v, (_, _, m) in used.items()}
    ev["_points"] = P
    return model, x, ev


# ------------------------------------------------------------------------------------------------------- texture
def tripod_part_geometry(model, x, seg=SEG_MESH):
    """The tripod's mesh with a texture strip per tube: V, N, F, (strip index, phi, t) per vertex, and the strips'
    (columns, rows) at TEXEL_M."""
    Vs, Ns, Fs, St, strips, o = [], [], [], [], [], 0
    for k, (nm, p0, p1, r0, r1, c0, c1) in enumerate(model.tubes(x)):
        V, N, U, F = tube(p0, p1, r0, r1, seg, c0, c1)
        Vs.append(V)
        Ns.append(N)
        Fs.append(F + o)
        St.append(np.c_[np.full(len(V), k), U])
        o += len(V)
        L = np.linalg.norm(np.asarray(p1) - np.asarray(p0))
        cols = int(np.clip(np.ceil(2 * np.pi * max(r0, r1) / TEXEL_M), 6, 32))
        rows = int(np.clip(np.ceil(L / TEXEL_M), 4, 256))
        strips.append(dict(name=nm, p0=np.asarray(p0, float), p1=np.asarray(p1, float), r0=r0, r1=r1, cols=cols,
                           rows=rows))
    return np.vstack(Vs), np.vstack(Ns), np.vstack(Fs), np.vstack(St), strips


def pack_strips(strips, x0, gap=1):
    """Place each strip side by side from column x0: sets s['x'], s['y'] (top-left texel); returns (width, height)."""
    x = x0
    for s in strips:
        s["x"], s["y"] = x, 0
        x += s["cols"] + gap
    return x, max(s["rows"] for s in strips)


def strip_texels(s):
    """Per texel of a strip: base point (rows, cols, 3) and outward normal (rows, cols, 3)."""
    p0, p1 = s["p0"], s["p1"]
    ax = p1 - p0
    e3 = ax / max(np.linalg.norm(ax), 1e-9)
    e1, e2 = frame(e3)
    j = (np.arange(s["cols"]) + 0.5) / s["cols"]
    t = (np.arange(s["rows"]) + 0.5) / s["rows"]
    phi = 2 * np.pi * j
    ring = np.cos(phi)[None, :, None] * e1 + np.sin(phi)[None, :, None] * e2
    r = (s["r0"] + (s["r1"] - s["r0"]) * t)[:, None, None]
    X = p0 + t[:, None, None] * ax + r * ring
    return X, np.broadcast_to(ring, X.shape)


def colour_strips(strips, views, H, W, x0):
    """The tripod's region of the atlas: rgb float (H, W - x0, 3) and seen (H, W - x0) bool, from views [dict(pm, zb
    (H, W) depth of everything, mask (H, W) bool)]: a texel is seen where it faces the camera, the z-buffer agrees and its
    pixel is inside the view's mask (eroded by MASK_ERODE_PX). Unseen texels of a strip are filled from its seen ones
    (push-pull); a strip nobody sees takes the median of all seen texels."""
    import torch.nn.functional as Fn
    rgb = np.zeros((H, W - x0, 3), np.float32)
    seen = np.zeros((H, W - x0), bool)
    best = np.zeros((H, W - x0), np.float32)
    for s in strips:
        X, N = strip_texels(s)
        Xf, Nf = X.reshape(-1, 3), N.reshape(-1, 3)
        sc_all = np.zeros(len(Xf), np.float32)
        col_all = np.zeros((len(Xf), 3), np.float32)
        for vw in views:
            pm = vw["pm"]
            uv, z = pm["view"].project(Xf)
            w, h = pm["w"], pm["h"]
            ui, vi = np.round(uv[:, 0]).astype(int), np.round(uv[:, 1]).astype(int)
            ins = (z > 0.05) & (ui >= 0) & (ui < w) & (vi >= 0) & (vi < h)
            ui, vi = np.clip(ui, 0, w - 1), np.clip(vi, 0, h - 1)
            m = ndimage.binary_erosion(vw["mask"], iterations=MASK_ERODE_PX) if MASK_ERODE_PX else vw["mask"]
            toc = pm["view"].C - Xf
            facing = (Nf * toc).sum(1) / np.linalg.norm(toc, axis=1)
            zz = vw["zb"][vi, ui]
            ok = (ins & pm["ok"][vi, ui] & m[vi, ui] & (z <= pm["upto"][vi, ui]) & (facing > 0.2) & (zz > 0)
                  & (np.abs(z - zz) < 0.01 + 0.005 * z))
            sc = np.where(ok, facing, 0).astype(np.float32)
            g = torch.as_tensor(np.stack([(uv[:, 0] + 0.5) / w * 2 - 1, (uv[:, 1] + 0.5) / h * 2 - 1], -1),
                                device=DEV).float()[None, None]
            img = torch.as_tensor(pm["img"], device=DEV).permute(2, 0, 1)[None]
            col = Fn.grid_sample(img, g, mode="bilinear", align_corners=False)[0, :, 0].T.cpu().numpy()
            b = sc > sc_all
            sc_all[b], col_all[b] = sc[b], col[b]
        ys, xs = s["y"], s["x"] - x0
        rgb[ys:ys + s["rows"], xs:xs + s["cols"]] = col_all.reshape(s["rows"], s["cols"], 3)
        seen[ys:ys + s["rows"], xs:xs + s["cols"]] = (sc_all > 0).reshape(s["rows"], s["cols"])
    allseen = seen.copy()
    med = np.median(rgb[allseen], 0) if allseen.any() else np.array([0.25, 0.25, 0.25], np.float32)
    for s in strips:
        ys, xs = s["y"], s["x"] - x0
        blk = (slice(ys, ys + s["rows"]), slice(xs, xs + s["cols"]))
        kn = seen[blk]
        if kn.all():
            continue
        if kn.any():
            # around the tube the strip wraps: pad by its own columns so the fill crosses the seam
            t = torch.as_tensor(np.concatenate([rgb[blk]] * 3, 1), device=DEV)
            k3 = torch.as_tensor(np.concatenate([kn] * 3, 1), device=DEV)
            f = push_pull(t, k3).cpu().numpy()[:, s["cols"]:2 * s["cols"]]
            rgb[blk] = np.where(kn[..., None], rgb[blk], f)
        else:
            rgb[blk] = med
    return rgb, seen
