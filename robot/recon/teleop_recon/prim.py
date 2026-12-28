"""Shape-family fits for objects standing on a support surface (ported from the 2026-12 recon swarm's cand-prim).

Parametric shapes (rounded box, superquadric, cylinder) standing on the table, fitted per object to the
fold's fit views by differentiable soft silhouettes (SDF ray-min), robust point-to-surface depth and free space.

Generic: knows nothing about the bench layout. A view is a pinhole (K, T cam<-base, w, h) with a group name
(a fixed camera's id, or 'wrist' for the camera on the arm: the only group whose pose follows the joints, so the only one
given a pixel-offset search). Silhouette entries carry an object mask and an ignore mask (occluders); depth entries
carry metric depth on their own grid and the object's mask on that grid.

Ray convention: dir = R^T K^-1 [u, v, 1] (not normalised), so the ray parameter t IS camera depth (z).
"""
import functools
import math, time
import numpy as np, torch, torch.nn.functional as Fn, cv2

from . import device
from .device import DEV, sync, compile_fn, adam


def t32(a):
    return torch.as_tensor(np.asarray(a, np.float32), device=DEV)


# ----------------------------------------------------------------------------------------------------------- views

class PinView:
    def __init__(self, name, group, K, T, w, h):
        self.name, self.group = name, group
        self.K, self.T, self.w, self.h = np.asarray(K, float), np.asarray(T, float), int(w), int(h)
        self.C = -self.T[:3, :3].T @ self.T[:3, 3]  # camera centre in base

    def project(self, P):
        Pc = P @ self.T[:3, :3].T + self.T[:3, 3]
        uv = Pc[:, :2] / Pc[:, 2:3] * np.diag(self.K)[:2] + self.K[:2, 2]
        return uv, Pc[:, 2]

    def dirs(self, u, v):
        """torch ray directions (n,3) in base for pixel centres u, v (torch), z_cam = 1."""
        K, R = self.K, t32(self.T[:3, :3])
        x = (u - float(K[0, 2])) / float(K[0, 0])
        y = (v - float(K[1, 2])) / float(K[1, 1])
        return torch.stack([x, y, torch.ones_like(x)], -1) @ R  # rows: R^T d_cam

    def backproject(self, u, v, d):
        """numpy points (n,3) in base from pixel u, v and depth d (m)."""
        K = self.K
        x = (u - K[0, 2]) / K[0, 0] * d
        y = (v - K[1, 2]) / K[1, 1] * d
        Pc = np.stack([x, y, d], 1)
        return (Pc - self.T[:3, 3]) @ self.T[:3, :3]


NARROW_FX = 400.0       # the focal length (px) of the depth cameras' narrow mode
WIDE_FX = 0.75 * NARROW_FX      # below this a pixel is so wide (5 mm at 1 m) that a slanted top's own spread in a window counts as a jump
LINE_SLOPE = 2.1        # in_line: a surface flatter to the ray than 65 degrees returns too little light to be measured well
LINE_M = 0.004          # ... and a pixel's own noise in that mode: four times what a frame's depth scatters by at 1 m


def in_line(d, fx, slope=LINE_SLOPE, off=LINE_M):
    """d (B, h, w) torch: the pixels that lie on a surface, by the picture's rows and by its columns: with the two next to it
    on one side at least on one line, no steeper than slope. A plane's inverse depth is linear in the picture, however it
    leans and however wide a pixel is, and a flying pixel lies between two surfaces, on neither's line."""
    q = Fn.pad(torch.where(d > 0, 1 / d.clamp(min=1e-6), torch.full_like(d, float("nan"))), (2, 2, 2, 2), value=float("nan"))
    h, w = d.shape[1:]
    at = lambda i, j: q[:, 2 + i:2 + i + h, 2 + j:2 + j + w]
    ok = d > 0
    for i, j in ((0, 1), (1, 0)):
        side = [((1 / (2 * at(s * i, s * j) - at(2 * s * i, 2 * s * j)).clamp(min=1e-3) - d).abs() < off) &
                ((1 / at(s * i, s * j) - d).abs() < slope * d / float(fx)) for s in (1, -1)]
        ok = ok & (side[0] | side[1])
    return ok


def flying_free(depth, fx=NARROW_FX, jump_abs=0.012, jump_rel=0.012, r=2):
    """Valid depth pixels that are not flying pixels: the (2r+1)^2 neighbourhood's spread stays below a threshold. fx: the
    picture's focal length: in a wider picture the same slope is more depth from one pixel to the next."""
    jump_rel = jump_rel * NARROW_FX / float(fx)
    d = depth.astype(np.float32)
    val = d > 0
    big = np.where(val, d, 0).astype(np.float32)
    small = np.where(val, d, 1e3).astype(np.float32)
    k = np.ones((2 * r + 1, 2 * r + 1), np.uint8)
    mx = cv2.dilate(big, k)
    mn = cv2.erode(small, k)
    inval_near = cv2.dilate((~val).astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
    return val & ((mx - mn) < jump_abs + jump_rel * d) & ~inval_near


# ----------------------------------------------------------------------------------------------------------- plane

def fit_plane(P, n_prior=(0, 0, 1.0), iters=400, tol=0.004, rng=None):
    """RANSAC + refit plane through P (n,3); normal points along n_prior. Returns (n, d) with n.p + d = 0."""
    rng = rng or np.random.default_rng(0)
    n_prior = np.asarray(n_prior, float)
    best, bestc = None, -1
    for _ in range(iters):
        s = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(s[1] - s[0], s[2] - s[0])
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        if abs(n @ n_prior) < 0.8:
            continue
        c = np.sum(np.abs((P - s[0]) @ n) < tol)
        if c > bestc:
            bestc, best = c, (n, s[0])
    n, p0 = best
    inl = np.abs((P - p0) @ n) < tol
    for _ in range(3):
        Q = P[inl]
        c = Q.mean(0)
        _, _, Vt = np.linalg.svd(Q - c, full_matrices=False)
        n = Vt[2]
        inl = np.abs((P - c) @ n) < tol
    if n @ n_prior < 0:
        n = -n
    return n, -n @ c, inl.mean()


def plane_frame(n, d, near):
    """4x4 T_base_plane: origin = projection of `near` onto the plane, z = n, x = base x projected."""
    n = np.asarray(n, float)
    o = near - (n @ near + d) * n
    e1 = np.array([1.0, 0, 0]) - n[0] * n
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(n, e1)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = e1, e2, n, o
    return T


# ----------------------------------------------------------------------------------------------------------- shapes

# ----------------------------------------------------------------------------------------------------------- shapes
# Elementwise SDFs of points (px, py, pz) in the plane frame, given per-hypothesis pose and shape parameters already
# broadcast to the points' shape. Fused by torch.compile (one kernel forward, one backward).

def _local(px, py, pz, cx, cy, c, s, Hz):
    dx, dy = px - cx, py - cy
    return c * dx + s * dy, -s * dx + c * dy, pz - Hz


def _rbox(px, py, pz, cx, cy, c, s, A, B, Hz, rv, rt, tp):
    """Rounded box: half extents A, B, half height Hz, vertical-edge radius rv, top/bottom-edge radius rt.
    A cylinder is the case A = B = rv. tp: taper, the cross-section scales by 1 + tp z / Hz (0 for boxes; a tapered
    cylinder is a solid of revolution with a linear profile; first-order distance)."""
    x, y, z = _local(px, py, pz, cx, cy, c, s, Hz)
    k = (1 + tp * z / Hz).clamp(min=0.3)
    x, y = x / k, y / k
    qx = x.abs() - (A - rv)
    qy = y.abs() - (B - rv)
    d2 = (torch.sqrt(qx.clamp(min=0) ** 2 + qy.clamp(min=0) ** 2 + 1e-12) + torch.maximum(qx, qy).clamp(max=0) - rv) * k
    wx = d2 + rt
    wy = z.abs() - Hz + rt
    return torch.sqrt(wx.clamp(min=0) ** 2 + wy.clamp(min=0) ** 2 + 1e-12) + torch.maximum(wx, wy).clamp(max=0) - rt


def _lay(px, py, pz, cx, cy, c, s, A, B, Hz, rv, rt, tp):
    """Lying rounded box: the rounded rectangle (half extents A, Hz, corner radius rv) is in the local x-z plane and
    extruded along local y (half length B), its end edges rounded by rt. A case or a book lying on its side, whose
    stadium-rounded face is vertical. tp is unused (no taper)."""
    x, y, z = _local(px, py, pz, cx, cy, c, s, Hz)
    qx = x.abs() - (A - rv)
    qz = z.abs() - (Hz - rv)
    d2 = torch.sqrt(qx.clamp(min=0) ** 2 + qz.clamp(min=0) ** 2 + 1e-12) + torch.maximum(qx, qz).clamp(max=0) - rv
    wx = d2 + rt + 0 * tp
    wy = y.abs() - B + rt
    return torch.sqrt(wx.clamp(min=0) ** 2 + wy.clamp(min=0) ** 2 + 1e-12) + torch.maximum(wx, wy).clamp(max=0) - rt


def _sq(px, py, pz, cx, cy, c, s, A, B, Hz, e1, e2, tp):
    """Superquadric, first-order SDF (G - 1) / |grad G| with G = F^(e1/2) (homogeneous of degree 1)."""
    x, y, z = _local(px, py, pz, cx, cy, c, s, Hz)
    eps = 1e-6
    lx = torch.log((x / A).abs() + eps).clamp(max=6.0)
    ly = torch.log((y / B).abs() + eps).clamp(max=6.0)
    lz = torch.log((z / Hz).abs() + eps).clamp(max=6.0)
    ls = torch.logaddexp(2 / e2 * lx, 2 / e2 * ly)
    lF = torch.logaddexp(e2 / e1 * ls, 2 / e1 * lz)
    G = torch.exp(0.5 * e1 * lF)
    # gradient of G, each component's exponents summed in the log domain (separately they over/underflow)
    lb = (0.5 * e1 - 1) * lF
    lsf = (e2 / e1 - 1) * ls
    gx = torch.exp((lb + lsf + (2 / e2 - 1) * lx).clamp(-60, 30)) / A
    gy = torch.exp((lb + lsf + (2 / e2 - 1) * ly).clamp(-60, 30)) / B
    gz = torch.exp((lb + (2 / e1 - 1) * lz).clamp(-60, 30)) / Hz
    gn = torch.sqrt(gx * gx + gy * gy + gz * gz + 1e-12)
    return (G - 1) / gn.clamp(min=1e-3)


LAY, SQ = 1, 2      # which SDF a kind of shape has (0: the rounded box, a cylinder's too)


def _shape(px, py, pz, Q, kind):
    """SDF of points (px, py, pz) for one shape each: Q its ten parameters (Hyps.params), kind which of the three SDFs is
    its own, both already broadcast to the points' shape. All three are worked out and one is taken: the card has the time
    (in a fit it waits for Python, which would call three kernels instead of one, and cut and join what they share)."""
    *box, p1, p2, tp = Q
    sq, one = kind == SQ, torch.ones_like(p1)
    d = torch.where(kind == LAY, _lay(px, py, pz, *box, p1, p2, tp), _rbox(px, py, pz, *box, p1, p2, tp))
    e1, e2 = torch.where(sq, p1, one), torch.where(sq, p2, one)      # else a radius as an exponent: no finite gradient
    return torch.where(sq, _sq(px, py, pz, *box, e1, e2, tp), d)


def _sdf(P, Q, kind):
    """SDF (h, n) of points P (h, n, 3); Q (10, h), kind (h,)."""
    return _shape(*P.unbind(-1), Q[..., None].unbind(0), kind[:, None])


def _nearest(O, D, lo, hi, Q, kind, u, u2):
    """t in [lo, hi] (h, n) minimising the SDF along rays O (n,3) + t D (h,n,3): the best of the steps u (0 to 1), then of
    the steps u2 (-1 to 1) about it."""
    Q, kind = Q[..., None, None].unbind(0), kind[:, None, None]
    at = lambda T: _shape(*[O[None, :, None, k] + D[:, :, None, k] * T for k in range(3)], Q, kind)
    T = lo[..., None] + (hi - lo)[..., None] * u
    tb = torch.gather(T, 2, at(T).argmin(-1, keepdim=True))
    step = ((hi - lo) / (u.shape[0] - 1))[..., None]
    T = torch.minimum(torch.maximum(tb + step * u2, lo[..., None]), hi[..., None])
    return torch.gather(T, 2, at(T).argmin(-1, keepdim=True))[..., 0]


_SDF, _NEAREST = compile_fn(_sdf), compile_fn(_nearest)


def _own(x):
    """x as a dense tensor of its own: torch.compile makes one more kernel for each other layout or view it meets."""
    return x if x.is_contiguous() and not x._is_view() else x.clone(memory_format=torch.contiguous_format)


@functools.lru_cache(maxsize=8)
def _steps(a, b, n):
    return torch.linspace(a, b, n, device=DEV)


SHARED_GROUP = "wrist"  # the shared offset (one pose error for all wrist views) moves only this group
KINDS = ("rbox", "cyl", "lay", "sq")  # hypotheses are kept sorted in this order


def _calls():
    """Every compiled function in every way the fits call it: for several shapes or one (torch.compile makes a kernel of
    its own for a size of 1), with no gradients, with the shapes' (outlines, free space) and with the points' too (depth).
    The sizes are those of a fit, and no two alike: torch.compile takes equal ones for the same."""
    full = lambda v, *n: torch.full(n, v, device=DEV)
    for kinds in (("rbox", "cyl", "lay", "sq", "sq"), ("rbox",)):
        H, n = len(kinds), 4999
        for grad in (True, False):
            raw = torch.tensor([[0.01, 0.02, 0.5, -3.0, -3.2, -3.0, -1.0, -1.0]] * H, device=DEV).requires_grad_(grad)
            hyp, P = Hyps(kinds, raw * 1), full(0.03, H, n, 3).requires_grad_(grad)
            L = ray_min_sdf(hyp, full(0.5, n, 3), full(-0.5, H, n, 3), full(0.7, H, n), full(1.1, H, n))[0].sum() + hyp.sdf(P * 1).sum()
            if grad:
                L.backward()


def prime():
    """Make the fits' kernels now (device.prime): before a warm server serves, else before a build's first fit."""
    device.prime(_calls)


class Hyps:
    """A batch of shape hypotheses for one object, in the object's plane frame, sorted by KINDS.

    raw (H, 8): cx, cy, yaw, log a, log b, log h, s1, s2 (a, b half extents along local x, y; h full height).
      rbox: rv = sig(s1) * min(a, b) (vertical edges), rt = sig(s2) * min(a, b, h/2) (top/bottom edges)
      lay:  rv = sig(s1) * min(a, h/2) (the edges along y: up to a stadium face), rt = sig(s2) * min(a, b, h/2)
      sq:   e1 = 0.1 + 1.4 sig(s1) (vertical exponent), e2 = 0.1 + 1.4 sig(s2) (horizontal)
      cyl:  radius a (b = a, rv = a), rt = sig(s2) * min(a, h/2)
    """

    def __init__(self, kinds, raw):
        assert list(kinds) == sorted(kinds, key=KINDS.index)
        self.kinds = list(kinds)
        self.raw = raw
        self.which = torch.tensor([{"lay": LAY, "sq": SQ}.get(k, 0) for k in self.kinds], device=DEV)
        self.cyl = torch.tensor([k == "cyl" for k in self.kinds], device=DEV)
        self.lay = torch.tensor([k == "lay" for k in self.kinds], device=DEV)
        self.sq = torch.tensor([k == "sq" for k in self.kinds], device=DEV)

    def dims(self):
        r = self.raw
        a, b, h = torch.exp(r[:, 3]), torch.exp(r[:, 4]), torch.exp(r[:, 5])
        return a, torch.where(self.cyl, a, b), h

    def params(self):
        """Per-hypothesis (H,) tensors: cx, cy, cos, sin, A, B, Hz, p1, p2 (p1, p2 = rv, rt or e1, e2)."""
        r = self.raw
        a, b, h = self.dims()
        s1, s2 = torch.sigmoid(r[:, 6]), torch.sigmoid(r[:, 7])
        mab = torch.minimum(a, b)
        rv = torch.where(self.cyl, a, torch.where(self.lay, s1 * torch.minimum(a, h / 2), s1 * mab))
        rt = s2 * torch.minimum(mab, h / 2)
        p1 = torch.where(self.sq, 0.1 + 1.4 * s1, rv)
        p2 = torch.where(self.sq, 0.1 + 1.4 * s2, rt)
        tp = torch.where(self.cyl, 0.3 * torch.tanh(r[:, 6] / 2), torch.zeros_like(a))
        return r[:, 0], r[:, 1], torch.cos(r[:, 2]), torch.sin(r[:, 2]), a, b, h / 2, p1, p2, tp

    def shape_params(self):
        P = [p.detach() for p in self.params()]
        out = []
        for i, k in enumerate(self.kinds):
            if k == "sq":
                out.append({"kind": k, "e1": float(P[7][i]), "e2": float(P[8][i])})
            elif k in ("rbox", "lay"):
                out.append({"kind": k, "rv": float(P[7][i]), "rt": float(P[8][i])})
            else:
                out.append({"kind": k, "rt": float(P[8][i]), "taper": float(P[9][i]),
                            "r_bottom": float(P[4][i] * (1 - P[9][i])), "r_top": float(P[4][i] * (1 + P[9][i]))})
        return out

    def packed(self):
        """params() as one tensor (10, H)."""
        return torch.stack(self.params())

    def sdf(self, Pp, Q=None):
        """SDF (H, n) of plane-frame points Pp (H, n, 3), or (1, n, 3) for all. Q: packed(), where the caller has it."""
        Q = self.packed() if Q is None else Q
        if Pp.shape[0] < len(self.kinds):
            Pp = Pp.expand(len(self.kinds), -1, -1)
        with torch.set_grad_enabled(torch.is_grad_enabled() and (Q.requires_grad or Pp.requires_grad)):
            return _SDF(_own(Pp), _own(Q), self.which)

    def radius(self):
        a, b, h = self.dims()
        return torch.sqrt(a * a + b * b + h * h / 4)


class RaySet:
    """Rays from several views: base-frame origin (n,3), unnormalised direction (n,3), focal (n,), group id, view id,
    plus per-ray payload. Wrist offsets are applied by recomputing directions from (u, v)."""

    def __init__(self):
        self.parts = []

    def add(self, view, u, v, **payload):
        self.parts.append((view, np.asarray(u, np.float32), np.asarray(v, np.float32), payload))

    def build(self, Tpb, groups, shift_groups=(), slots=None):
        """Tpb: plane <- base (4x4). Directions are stored in the plane frame. slots: view name -> offset slot (default
        1 + part index); parts of shift-group views without a slot are dropped."""
        if slots is not None:
            self.parts = [p for p in self.parts if p[0].group not in shift_groups or p[0].name in slots]
        self.Tpb = Tpb
        R, t = t32(Tpb[:3, :3]), t32(Tpb[:3, 3])
        O, D, U, V, F, G, VI, SH, SL = [], [], [], [], [], [], [], [], []
        pay = {}
        for vi, (view, u, v, p) in enumerate(self.parts):
            uu, vv = t32(u), t32(v)
            O.append(t32(view.C).expand(len(u), 3) @ R.T + t)
            D.append(view.dirs(uu, vv) @ R.T)
            U.append(uu); V.append(vv)
            F.append(torch.full((len(u),), float(view.K[0, 0]), device=DEV))
            G.append(torch.full((len(u),), groups.index(view.group), device=DEV, dtype=torch.long))
            VI.append(torch.full((len(u),), vi, device=DEV, dtype=torch.long))
            SL.append(torch.full((len(u),), (slots.get(view.name, 0) if slots is not None else 1 + vi), device=DEV, dtype=torch.long))
            SH.append(torch.full((len(u),), view.group in shift_groups, device=DEV, dtype=torch.bool))
            for k, x in p.items():
                pay.setdefault(k, []).append(t32(x))
        cat = lambda L: torch.cat(L) if L else torch.zeros(0, device=DEV)
        self.O, self.D, self.U, self.V, self.f = cat(O), cat(D), cat(U), cat(V), cat(F)
        self.g, self.vi, self.sh, self.slot = cat(G).long(), cat(VI).long(), cat(SH).bool(), cat(SL).long()
        self.pay = {k: cat(x) for k, x in pay.items()}
        self.n = len(self.O)
        self.nview = len(self.parts)
        self.has_sh = bool(self.sh.any()) if self.n else False
        self.by_view = torch.nn.functional.one_hot(self.vi, self.nview).float() if self.n else None     # for segsum
        self.weights = {}
        # inverse-K pieces for shifted rays (only the shifted subset is recomputed)
        if self.has_sh:
            idx = torch.nonzero(self.sh)[:, 0]
            self.sh_idx = idx
            self.shr = t32([float(self.parts[i][0].group == SHARED_GROUP) for i in range(self.nview)])[self.vi[idx]]
            self.Kinv = torch.stack([t32(np.linalg.inv(self.parts[i][0].K)) for i in range(self.nview)])
            self.Rpc = torch.stack([R @ t32(self.parts[i][0].T[:3, :3]).T for i in range(self.nview)])
        return self

    def dirs_shifted(self, off):
        """Directions (H, n, 3) with pixel offsets off (H, 1 + nview, 2) (shared, then per view) subtracted from
        shifted-group pixels."""
        H = off.shape[0]
        D = self.D[None].expand(H, -1, -1)
        if not self.has_sh:
            return D
        idx = self.sh_idx
        vi = self.vi[idx]
        o = off[:, 0:1] * self.shr[None, :, None] + off[:, self.slot[idx]]  # (H, m, 2): shared (wrist) + per-view
        u = self.U[idx][None] - o[..., 0]
        v = self.V[idx][None] - o[..., 1]
        Ki = self.Kinv[vi]  # (m,3,3)
        x = Ki[:, 0, 0] * u + Ki[:, 0, 2]
        y = Ki[:, 1, 1] * v + Ki[:, 1, 2]
        dc = torch.stack([x, y, torch.ones_like(x)], -1)  # (H,m,3)
        dp = torch.einsum("mij,hmj->hmi", self.Rpc[vi], dc)
        D = D.clone()
        D[:, idx] = dp
        return D


# ----------------------------------------------------------------------------------------------------------- core fit

# ----------------------------------------------------------------------------------------------------------- core fit

def ray_min_sdf(hyp, O, D, t_lo, t_hi, S=40, S2=10, Q=None):
    """Per hypothesis and ray, the t in [t_lo, t_hi] (H, n) minimising the SDF (fused search, no grad), then the SDF at
    it (with grad: the envelope theorem makes this the gradient of the minimum). O (n,3), D (H,n,3) plane frame. Q:
    hyp.packed(), where the caller has it."""
    Q = hyp.packed() if Q is None else Q
    with torch.no_grad():
        t = _NEAREST(*[_own(x.detach()) for x in (O, D, t_lo, t_hi, Q)], hyp.which, _steps(0, 1, S), _steps(-1, 1, S2))
    return hyp.sdf(O[None] + D * t[..., None], Q), t


def segsum(x, hot):
    """Sums of x (..., m) over segments, hot (m, n): each entry's segment, one-hot. A product, not index_add_: CUDA's
    index_add_ on floats either adds in a different order each run (and the fit's discrete choices follow the last
    bits) or, made deterministic, is several times slower."""
    return x @ hot


def cauchy(r, s):
    return torch.log1p((r / s) ** 2)


class Fitter:
    def __init__(self, cfg=None):
        self.cfg = dict(iters=150, tau0=3.0, tau1=0.6, S=40, w_sil=1.0, w_depth=0.6, w_free=1.0,
                        depth_scale=0.003, free_margin=0.012, bias_sigma={}, bias_sigma_default=0.003,
                        depth_w={"wrist": 0.3}, sil_w={"wrist": 0.3}, off_sigma=30.0, off_view_sigma=25.0, shift_groups=("wrist",),
                        off_bound=100.0, off_view_bound=60.0, off_lr=1.0, off_prior=0.1, shift_search=True, shift_range=100, shift_step=4,
                        recrop_at=(0.12, 0.5, 0.75), sil_rays=5000, free_rays=4000, wrist_ray_frac=0.4, shift_depth=True, cyl_margin=0.75,
                        yaw_restarts=(0.0, 30.0, 60.0, 90.0), kinds=("rbox", "lay", "sq"), cyl=True, lr=1.0,
                        prune_at=0.3, depth_erode={"wrist": 14}, depth_erode_default=3, depth_full_pts=60,
                        min_height=0.003)
        if cfg:
            self.cfg.update(cfg)

    # ---------------------------------------------------------------- init
    def init_from_points(self, Pp):
        """Plane-frame object points (n,3) -> (cx, cy, yaw, a, b, h) and the trimmed points."""
        P = Pp[Pp[:, 2] > 0.004]
        if len(P) < 20:
            P = Pp
        m = np.median(P[:, :2], 0)
        r = np.linalg.norm(P[:, :2] - m, axis=1)
        keep = r < np.percentile(r, 98) * 1.15
        P = P[keep]
        rect = cv2.minAreaRect((P[:, :2] * 1000).astype(np.float32))
        (cx, cy), (W, D), ang = rect
        h = np.percentile(P[:, 2], 97)
        return float(cx) / 1000, float(cy) / 1000, math.radians(ang), max(W, 8) / 2000, max(D, 8) / 2000, max(h, 0.008), P

    # ---------------------------------------------------------------- main
    def fit(self, sil, dep, Tbp, log=print, name="obj", init=None):
        """sil: list of (PinView, mask bool, ignore bool); dep: list of (PinView, depth m, objmask bool, clean bool).
        Tbp: base <- plane. Returns dict with the best hypothesis, all hypotheses' losses, timings."""
        cfg = self.cfg
        tim = {}
        t0 = time.perf_counter()
        Tpb = np.linalg.inv(Tbp)
        groups = sorted({v.group for v, *_ in sil} | {v.group for v, *_ in dep})
        # ---- depth points of the object (mask-filtered, edge-eroded, flying dropped)
        pts, pg, pv = [], [], []
        for erode in (True, False):       # a thin object (legs, a rim) erodes away: then its uneroded mask
            for view, depth, om, clean in dep:
                r = int(cfg["depth_erode"].get(view.group, cfg["depth_erode_default"])) if erode else 0
                er = cv2.erode(om.astype(np.uint8), np.ones((2 * r + 1, 2 * r + 1), np.uint8)) > 0 if r else om
                sel = er & clean
                vv, uu = np.nonzero(sel)
                if len(uu) == 0:
                    continue
                P = view.backproject(uu + 0.0, vv + 0.0, depth[vv, uu])
                pts.append(P); pg.append(np.full(len(P), groups.index(view.group))); pv.append((view, uu, vv, depth[vv, uu]))
            if pts:
                break
        if not pts:
            raise ValueError("no depth points inside the object's masks")
        Pall = np.concatenate(pts)
        nsh = [P for P, (view, *_r) in zip(pts, pv) if view.group not in cfg["shift_groups"]]
        Pinit = np.concatenate(nsh) if nsh and sum(len(P) for P in nsh) >= 30 else Pall
        Pp_all = Pall @ Tpb[:3, :3].T + Tpb[:3, 3]
        if init is None:
            cx, cy, yaw0, a0, b0, h0, Ptrim = self.init_from_points(Pinit @ Tpb[:3, :3].T + Tpb[:3, 3])
            if Pinit is not Pall:
                # one fixed camera may see only a face: fall back to all points (shifted ones too) when they span more
                ia = self.init_from_points(Pp_all)
                if ia[3] * ia[4] > 2.0 * a0 * b0:
                    cx, cy, yaw0, a0, b0, h0, Ptrim = ia
        else:
            cx, cy, yaw0, a0, b0, h0 = init
        cen = np.array([cx, cy, h0 / 2])
        R0 = math.sqrt(a0 * a0 + b0 * b0 + h0 * h0 / 4)
        log(f"[{name}] init c=({cx:.3f},{cy:.3f}) yaw={math.degrees(yaw0):.1f} dims={2*a0*1000:.0f}x{2*b0*1000:.0f}x{h0*1000:.0f}mm"
            f" pts={len(Pall)}")
        # ---- depth points: keep those near the init box (drop leftovers from other surfaces)
        dpts = RaySet()
        gate = R0 * 1.6 + 0.03
        cen_b = Tbp[:3, :3] @ cen + Tbp[:3, 3]
        for view, uu, vv, dd in pv:
            P = view.backproject(uu + 0.0, vv + 0.0, dd)
            hgt = P @ Tpb[2, :3] + Tpb[2, 3]
            k = (np.linalg.norm(P - cen_b, axis=1) < gate) & (hgt > cfg["min_height"])
            if k.sum() == 0:
                continue
            step = max(1, int(np.ceil(k.sum() / 2500)))
            ii = np.nonzero(k)[0][::step]
            dpts.add(view, uu[ii], vv[ii], d=dd[ii])
        # ---- silhouette views (fixed list) and free-space views; their crops are recomputed from the current shapes
        corners = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (0, 1)], float)
        infl = max(a0, b0) * 1.5 + 0.02
        cb = np.stack([cx + corners[:, 0] * infl, cy + corners[:, 1] * infl, corners[:, 2] * (h0 * 1.5 + 0.02)], 1)
        cb_b = (cb @ Tbp[:3, :3].T + Tbp[:3, 3])[None]
        self._sv = []
        for view, m, ign in sil:
            if m.sum() < 15:
                continue
            ys, xs = np.nonzero(m)
            self._sv.append((view, m, ign, (xs.min(), ys.min(), xs.max() + 1, ys.max() + 1)))
        self._fv = [(view, depth, clean) for view, depth, om, clean in dep]
        sil_wts = [(v.group, cfg["sil_w"].get(v.group, 1.0)) for v, *_ in self._sv]
        gcount = {}
        for g, _ in sil_wts:
            gcount[g] = gcount.get(g, 0) + 1
        sil_wts = t32([w / gcount[g] for g, w in sil_wts])  # each camera group carries its weight in total
        is_sh = t32([v.group in cfg["shift_groups"] for v, *_ in self._sv]) if self._sv else t32([0.0])
        nv = len(self._sv)
        self._is_sh = is_sh
        self._is_wr = t32([v.group == SHARED_GROUP for v, *_ in self._sv]) if self._sv else t32([0.0])
        self._slots = {v.name: 1 + k for k, (v, *_r) in enumerate(self._sv)}
        dpts.build(Tpb, groups, cfg["shift_groups"], self._slots)
        srays = self._sil_rays(Tpb, groups, cb_b, np.zeros((nv, 2)))
        frays = self._free_rays(Tpb, groups, cb_b)
        tim["prep"] = time.perf_counter() - t0
        log(f"[{name}] rays: sil {srays.n} ({srays.nview} views) depth {dpts.n} free {frays.n} groups {groups}")

        # ---- hypotheses
        kinds, raws = [], []
        for k in cfg["kinds"]:
            for dy in cfg["yaw_restarts"]:
                kinds.append(k)
                s1, s2 = (-1.5, -1.5) if k in ("rbox", "lay") else (-1.0, -1.0)
                raws.append([cx, cy, yaw0 + math.radians(dy), math.log(a0), math.log(b0), math.log(h0), s1, s2])
        if cfg["cyl"]:
            kinds.append("cyl")
            r0 = math.sqrt(a0 * b0)
            raws.append([cx, cy, 0.0, math.log(r0), math.log(r0), math.log(h0), 0.0, -1.5])
        order = sorted(range(len(kinds)), key=lambda j: KINDS.index(kinds[j]))
        kinds, raws = [kinds[j] for j in order], [raws[j] for j in order]
        H = len(kinds)
        lr = cfg["lr"]
        lrs = torch.tensor([0.002, 0.002, 0.03, 0.02, 0.02, 0.02, 0.08, 0.08], device=DEV) * lr
        z = (torch.tensor(raws, device=DEV, dtype=torch.float32) / lrs).requires_grad_(True)
        hyp = Hyps(kinds, z * lrs)
        G = len(groups)
        bias = torch.zeros(H, G, device=DEV, requires_grad=True)
        off = torch.zeros(H, 1 + max(nv, 1), 2, device=DEV, requires_grad=True)  # unbounded params; see _offs
        olr = cfg["off_lr"] * lr
        opt = adam([{"params": [z], "lr": 1.0}, {"params": [bias], "lr": 0.0005 * lr},
                                {"params": [off], "lr": olr}], betas=(0.9, 0.99))
        sh_on = cfg["shift_search"] and bool(is_sh.sum() > 0)
        shift_info = None
        bsig = t32([cfg["bias_sigma"].get(g, cfg["bias_sigma_default"]) for g in groups])
        dw = t32([cfg["depth_w"].get(g, 1.0) for g in groups])
        dw_A = dw * (1 - t32([g in cfg["shift_groups"] for g in groups]))      # before the shift search
        it = cfg["iters"]
        recrop = sorted({int(f * it) for f in cfg["recrop_at"]})
        sync()
        t1 = time.perf_counter()
        hist = []
        for i in range(it + 1):
            fr = i / it
            tau = cfg["tau0"] * (cfg["tau1"] / cfg["tau0"]) ** min(1.0, fr * 1.25)
            final = i == it
            hyp.raw = z * lrs
            # phase A (before the shift search): shifted (wrist) silhouettes are off
            swt = sil_wts * (1 - is_sh) if (sh_on and i < int(cfg["prune_at"] * it)) else sil_wts
            phaseA = sh_on and i < int(cfg["prune_at"] * it)
            L, parts = self._loss(hyp, bias, off, srays, dpts, frays, swt, bsig, dw_A if phaseA else dw, tau, groups,
                                  free_sh=not phaseA)
            if final:
                break
            if i == int(cfg["prune_at"] * it) and len(hyp.kinds) > 1:
                # keep the best hypothesis of each kind (the cylinder only if it is competitive)
                with torch.no_grad():
                    Ld = torch.nan_to_num(L.detach(), nan=1e9)
                    keep = []
                    for k in KINDS:
                        ii = [j for j, kk in enumerate(hyp.kinds) if kk == k]
                        if ii:
                            keep.append(min(ii, key=lambda j: float(Ld[j])))
                    lbest = float(Ld.min())
                    keep = [j for j in keep if hyp.kinds[j] != "cyl" or float(Ld[j]) < 1.5 * lbest]
                pruned = {kinds[j]: float(Ld[j]) for j in keep}
                kinds = [hyp.kinds[j] for j in keep]
                z = z.detach()[keep].clone().requires_grad_(True)
                bias = bias.detach()[keep].clone().requires_grad_(True)
                off = off.detach()[keep].clone().requires_grad_(True)
                hyp = Hyps(kinds, z * lrs)
            if i == int(cfg["prune_at"] * it) and sh_on:
                # per-view shift search of the shifted (wrist) silhouettes against the current best shape
                with torch.no_grad():
                    hyp.raw = (z * lrs).detach()
                    Ld = torch.nan_to_num(L.detach(), nan=1e9)
                    if Ld.shape[0] != hyp.raw.shape[0]:
                        hyp.raw = z * lrs
                        Ld = torch.nan_to_num(self._loss(hyp, bias, off, srays, dpts, frays, sil_wts, bsig, dw, tau, groups)[0], nan=1e9)
                    jb = int(torch.argmin(Ld))
                    tsh, shift_info = self._shift_search(Hyps([hyp.kinds[jb]], hyp.raw[jb:jb + 1]), Tpb, Tbp, is_sh)
                    q = self._offs_inv(tsh)  # (1+nv, 2) params
                    off = q[None].expand(len(hyp.kinds), -1, -1).clone().requires_grad_(True)
            if i in recrop or i == int(cfg["prune_at"] * it):
                with torch.no_grad():
                    hyp.raw = (z * lrs).detach()
                    boxes = self._boxes_b(hyp, Tbp)
                    tv = self._offs(off.detach())  # (H, 1+nv, 2) px
                    ov = (tv[0, :1] * self._is_wr[:, None] + tv[0, 1:]).cpu().numpy() * is_sh.cpu().numpy()[:, None]
                srays = self._sil_rays(Tpb, groups, boxes, ov)
                frays = self._free_rays(Tpb, groups, boxes)
            if i == int(cfg["prune_at"] * it):
                opt = adam([{"params": [z], "lr": 1.0}, {"params": [bias], "lr": 0.0005 * lr},
                                        {"params": [off], "lr": olr}], betas=(0.9, 0.99))
                hyp.raw = z * lrs
                L, parts = self._loss(hyp, bias, off, srays, dpts, frays, sil_wts, bsig, dw, tau, groups)
            opt.zero_grad(set_to_none=True)
            torch.nan_to_num(L, nan=10.0).sum().backward()
            for t_ in (z, bias, off):
                if t_.grad is not None:  # None: no part of the loss read it (no depth point passed the gate, no
                    torch.nan_to_num_(t_.grad, nan=0.0, posinf=0.0, neginf=0.0)  # silhouettes): zero, Adam skips it
            sc = 0.5 * (1 + math.cos(math.pi * fr)) * 0.9 + 0.1
            for gi, pg_ in enumerate(opt.param_groups):
                pg_["lr"] = [1.0, 0.0005 * lr, olr][gi] * sc
            opt.step()  # z = raw / lrs: Adam's unit steps in z are per-column steps lrs in raw
            with torch.no_grad():
                z[:, 5].clamp_(math.log(0.006) / lrs[5], math.log(0.4) / lrs[5])
                z[:, 3:5].clamp_(math.log(0.003) / lrs[3], math.log(0.3) / lrs[3])
                z[:, 6:8].clamp_(-7 / lrs[6], 7 / lrs[6])
        sync()
        tim["optimise"] = time.perf_counter() - t1
        raw = hyp.raw.detach()
        hyp.raw = raw
        Lf = torch.nan_to_num(L.detach(), nan=1e9)
        # model selection: the (tapered) cylinder has its own freedom (taper) and mimics a small box in perspective; take
        # it only when it beats every box-like kind by a clear margin (syn: jar 0.3-0.6x, cube 0.86-0.89x)
        sel = Lf.clone()
        cyl_m = torch.tensor([k == "cyl" for k in hyp.kinds], device=sel.device)
        if bool(cyl_m.any()) and bool((~cyl_m).any()):
            sel[cyl_m] = sel[cyl_m] / cfg["cyl_margin"]
        best = int(torch.argmin(sel))
        res = {"name": name, "kinds": kinds, "loss": Lf.cpu().numpy(), "parts": {k: v.detach().cpu().numpy() for k, v in parts.items()},
               "best": best, "pruned": locals().get("pruned"), "raw": raw.detach().cpu().numpy(), "bias": bias.detach().cpu().numpy(),
               "off": self._offs(off.detach())[:, 0].cpu().numpy(), "off_view": self._offs(off.detach())[:, 1:].cpu().numpy(),
               "sil_views": [v.name for v, *_ in self._sv], "shift_search": shift_info, "groups": groups, "Tbp": Tbp, "tim": tim,
               "shape": [{k: (float(v) if torch.is_tensor(v) else v) for k, v in d.items()} for d in hyp.shape_params()]}
        res["dims"] = [tuple(float(x[i]) for x in hyp.dims()) for i in range(len(kinds))]
        tim["total"] = time.perf_counter() - t0
        self.last_hyp = hyp
        self.last = dict(srays=srays, frays=frays, dpts=dpts, off=off.detach(), bias=bias.detach())
        return res

    # ---------------------------------------------------------------- the outlines alone (heldout.true_size)
    def outline_loss(self, kind, raw0, sil, Tbp, tau_px):
        """loss(raw (H, 8), z, off (nv, 2)) -> (loss (H,), IoU per view (H, nv)) of boxes against outlines only: z
        lifts them off the plane (m), off moves each view's outline (px, at the prior's cost)."""
        Tpb, groups, n = np.linalg.inv(Tbp), sorted({v.group for v, *_ in sil}), len(sil)
        self._sv = []
        for v, m, ign in sil:
            ys, xs = np.nonzero(m)
            self._sv.append((v, m, ign, (xs.min(), ys.min(), xs.max() + 1, ys.max() + 1)))
        self._is_sh, self._is_wr = torch.ones(n, device=DEV), torch.zeros(n, device=DEV)
        S = self._sil_rays(Tpb, groups, self._boxes_b(Hyps([kind], raw0), Tbp, 0.02), np.zeros((n, 2)))
        none, O, up, one = RaySet().build(Tpb, groups), S.O.clone(), t32([[0, 0, 1.0]]), torch.ones(n, device=DEV)

        def loss(raw, z, off):
            H = len(raw)
            S.O = O - up * z                    # the box up by z: the rays down by z
            off = torch.cat([torch.zeros(1, 2, device=DEV), off])[None].expand(H, -1, -1)
            L, p = self._loss(Hyps([kind] * H, raw), torch.zeros(H, len(groups), device=DEV), off, S, none, none, one,
                              one[:1], one[:1], tau_px, groups)
            return L, p["iou_views"]
        return loss

    # ---------------------------------------------------------------- offsets, crops, shift search
    def _offs(self, q):
        """Bounded pixel offsets from unbounded params q (..., 1+nv, 2): shared, then per view (tanh-bounded)."""
        B0, B1 = self.cfg["off_bound"], self.cfg["off_view_bound"]
        return torch.cat([B0 * torch.tanh(q[..., :1, :] / B0), B1 * torch.tanh(q[..., 1:, :] / B1)], -2)

    def _offs_inv(self, t):
        B0, B1 = self.cfg["off_bound"], self.cfg["off_view_bound"]
        t = t.clone()
        t[:1] = B0 * torch.atanh((t[:1] / B0).clamp(-0.95, 0.95))
        t[1:] = B1 * torch.atanh((t[1:] / B1).clamp(-0.95, 0.95))
        return t

    def _boxes_b(self, hyp, Tbp, margin=0.006):
        """Base-frame corners (H, 8, 3) of each hypothesis' oriented bounding box (+ margin)."""
        r = hyp.raw.detach().cpu().numpy()
        a, b, h = (x.detach().cpu().numpy() for x in hyp.dims())
        out = []
        for j in range(len(r)):
            c, s = math.cos(r[j, 2]), math.sin(r[j, 2])
            ex = 1.3 if hyp.kinds[j] == "cyl" else 1.0
            A, Bb, Hh = a[j] * ex + margin, b[j] * ex + margin, h[j] + margin
            L = np.array([[sx * A, sy * Bb, sz * Hh] for sx in (-1, 1) for sy in (-1, 1) for sz in (0, 1)])
            P = np.stack([r[j, 0] + c * L[:, 0] - s * L[:, 1], r[j, 1] + s * L[:, 0] + c * L[:, 1], L[:, 2]], 1)
            out.append(P @ Tbp[:3, :3].T + Tbp[:3, 3])
        return np.stack(out)

    @staticmethod
    def _crop(view, boxes_b, off=(0.0, 0.0), extra=None, pad_m=0.0, pad_px=0):
        P = boxes_b.reshape(-1, 3)
        uv, z = view.project(P)
        if (z <= 0.02).any():
            return 0, 0, view.w, view.h
        pad = pad_m * view.K[0, 0] / max(z.min(), 0.05) + pad_px
        lo = uv.min(0) + np.asarray(off) - pad
        hi = uv.max(0) + np.asarray(off) + pad
        if extra is not None:
            lo = np.minimum(lo, np.asarray(extra[:2]) - 12)
            hi = np.maximum(hi, np.asarray(extra[2:]) + 12)
        u0, v0 = np.floor(lo).astype(int)
        u1, v1 = np.ceil(hi).astype(int)
        return max(u0, 0), max(v0, 0), min(u1, view.w), min(v1, view.h)

    def _sil_rays(self, Tpb, groups, boxes_b, ov):
        """Silhouette rays over each view's crop = mask bbox U projection of every current hypothesis (+ its offset)."""
        cfg = self.cfg
        srays = RaySet()
        for k, (view, m, ign, mb) in enumerate(self._sv):
            u0, v0, u1, v1 = self._crop(view, boxes_b, ov[k], mb, pad_m=0.01, pad_px=10)
            if u1 - u0 < 2 or v1 - v0 < 2:
                u0, v0, u1, v1 = mb
            npx = (u1 - u0) * (v1 - v0)
            nr = cfg["sil_rays"] * (cfg["wrist_ray_frac"] if view.group == "wrist" else 1.0)
            step = max(1, int(math.ceil(math.sqrt(npx / nr))))
            vv, uu = np.mgrid[v0:v1:step, u0:u1:step]
            uu, vv = uu.ravel(), vv.ravel()
            srays.add(view, uu + 0.0, vv + 0.0, m=m[vv, uu].astype(np.float32), w=(~ign[vv, uu]).astype(np.float32))
        return srays.build(Tpb, groups, cfg["shift_groups"])

    def _free_rays(self, Tpb, groups, boxes_b):
        cfg = self.cfg
        frays = RaySet()
        for view, depth, clean in self._fv:
            u0, v0, u1, v1 = self._crop(view, boxes_b, pad_px=4)
            if u1 - u0 < 4 or v1 - v0 < 4:
                continue
            npx = (u1 - u0) * (v1 - v0)
            nr = cfg["free_rays"] * (cfg["wrist_ray_frac"] if view.group == "wrist" else 1.0)
            step = max(1, int(math.ceil(math.sqrt(npx / nr))))
            vv, uu = np.mgrid[v0:v1:step, u0:u1:step]
            uu, vv = uu.ravel(), vv.ravel()
            k = clean[vv, uu]
            if k.sum() == 0:
                continue
            frays.add(view, uu[k] + 0.0, vv[k] + 0.0, d=depth[vv[k], uu[k]])
        return frays.build(Tpb, groups, self.cfg["shift_groups"], self._slots)

    def _shift_search(self, h1, Tpb, Tbp, is_sh):
        """For each shifted-group view: hard occupancy of hypothesis h1 on a stride grid (also outside the image), then
        the integer shift t (|t| <= shift_range, step shift_step) maximising IoU with the mask (ignored pixels out).
        Returns offsets (1+nv, 2) as shared = median t, per view = t - shared; and per-view info."""
        cfg = self.cfg
        st, R = cfg["shift_step"], cfg["shift_range"]
        ns = R // st
        boxes = self._boxes_b(h1, Tbp, margin=0.0)
        ts, info = {}, {}
        for k, (view, m, ign, mb) in enumerate(self._sv):
            if not bool(is_sh[k]):
                continue
            uv, z = view.project(boxes.reshape(-1, 3))
            if (z <= 0.02).any():
                continue
            lo = np.minimum(uv.min(0), np.array(mb[:2])) - R - 8
            hi = np.maximum(uv.max(0), np.array(mb[2:])) + R + 8
            lo = np.floor(lo / st) * st
            us = np.arange(lo[0], hi[0], st)
            vs = np.arange(lo[1], hi[1], st)
            if len(us) * len(vs) > 400000:
                continue
            V_, U_ = np.meshgrid(vs, us, indexing="ij")
            rs = RaySet()
            rs.add(view, U_.ravel(), V_.ravel())
            rs.build(Tpb, [view.group])
            D = rs.D[None]
            rel = torch.stack([h1.raw[:, 0], h1.raw[:, 1], h1.dims()[2] / 2], -1)[:, None] - rs.O[None]
            dd = (D * D).sum(-1)
            tc = (rel * D).sum(-1) / dd
            span = h1.radius()[:, None] * 1.05 / dd.sqrt()
            smin, _ = ray_min_sdf(h1, rs.O, D, (tc - span).clamp(min=0.02), tc + span, S=self.cfg["S"])
            occ = (smin[0] < 0).float().view(len(vs), len(us))
            # mask / weight on the same grid (outside the image: weight 0)
            ui, vi = U_.astype(int), V_.astype(int)
            inim = (ui >= 0) & (ui < view.w) & (vi >= 0) & (vi < view.h)
            uc, vc = np.clip(ui, 0, view.w - 1), np.clip(vi, 0, view.h - 1)
            M = t32(m[vc, uc] & inim)
            W = t32(~ign[vc, uc] & inim)
            # shifted occupancy: occ(p - t); t = (dx, dy) * st
            Hh, Ww = occ.shape
            best = (-1.0, 0, 0)
            pad = Fn.pad(occ[None, None], (ns, ns, ns, ns))[0, 0]
            sc = torch.zeros(2 * ns + 1, 2 * ns + 1, device=DEV)
            for dy in range(-ns, ns + 1):
                rows = pad[ns - dy: ns - dy + Hh]
                # stack all dx at once
                Os = torch.stack([rows[:, ns - dx: ns - dx + Ww] for dx in range(-ns, ns + 1)])
                inter = (Os * M * W).sum((1, 2))
                uni = ((Os + M - Os * M) * W).sum((1, 2))
                sc[dy + ns] = inter / uni.clamp(min=1)
            j = int(torch.argmax(sc))
            dy, dx = j // (2 * ns + 1) - ns, j % (2 * ns + 1) - ns
            iou0 = float(sc[ns, ns])
            ts[k] = (dx * st, dy * st)
            info[view.name] = {"t_px": [dx * st, dy * st], "iou_at_0": round(iou0, 3), "iou_best": round(float(sc.max()), 3)}
        nv = len(self._sv)
        out = torch.zeros(1 + nv, 2, device=DEV)
        if ts:
            wr = [t for k, t in ts.items() if self._sv[k][0].group == SHARED_GROUP]
            T = np.array(wr if wr else [(0.0, 0.0)], float)
            shared = np.median(T, 0)
            shared = np.clip(shared, -0.95 * cfg["off_bound"], 0.95 * cfg["off_bound"])
            out[0] = t32(shared)
            for k, t in ts.items():
                sh_k = shared if self._sv[k][0].group == SHARED_GROUP else 0.0
                out[1 + k] = t32(np.clip(np.array(t) - sh_k, -0.95 * cfg["off_view_bound"], 0.95 * cfg["off_view_bound"]))
            info["shared"] = shared.tolist()
        return out, info

    def _depth_weights(self, dpts, dw, n):
        """(each depth point's weight, their sum over the groups) for the groups' weights dw."""
        wv = dw[dpts.g]
        hot = torch.nn.functional.one_hot(dpts.g, n).to(wv.dtype)
        # equal weight per view
        cnt = segsum(torch.ones_like(wv), hot)
        # each group carries its weight in total, scaled down when it has few points (a small object a metre
        # away leaves a handful of mixed edge pixels after the erode, which must not outvote the silhouettes)
        full = torch.clamp(cnt / self.cfg["depth_full_pts"], max=1.0)
        gw = segsum(wv, hot) / cnt.clamp(min=1)
        return wv / cnt[dpts.g] * full[dpts.g], gw[cnt > 0].sum().clamp(min=1e-9)

    def _loss(self, hyp, bias, off, srays, dpts, frays, sil_wts, bsig, dw, tau_px, groups, free_sh=True):
        cfg = self.cfg
        H = hyp.raw.shape[0]
        R, Q = hyp.radius().detach(), hyp.packed()
        a, b, h = hyp.dims()
        cen = torch.stack([hyp.raw[:, 0], hyp.raw[:, 1], h / 2], -1).detach()  # (H,3) plane frame
        parts = {}
        offb = self._offs(off)
        # ---- silhouettes
        if srays.n:
            D = srays.dirs_shifted(offb)
            # t of the closest approach to the centre, along each ray (t = camera depth)
            rel = cen[:, None] - srays.O[None]
            dd = (D * D).sum(-1)
            tc = (rel * D).sum(-1) / dd
            span = R[:, None] * 1.05 / dd.sqrt()
            lo, hi = (tc - span).clamp(min=0.02), tc + span
            smin, tb = ray_min_sdf(hyp, srays.O, D, lo, hi, S=cfg["S"], Q=Q)
            tau_m = tau_px * tb.clamp(min=0.05) / srays.f[None] * dd.sqrt()
            occ = torch.sigmoid(-smin / tau_m)
            m, w = srays.pay["m"][None], srays.pay["w"][None]
            inter = segsum(occ * m * w, srays.by_view)
            union = segsum((occ + m - occ * m) * w, srays.by_view)
            iou = inter / union.clamp(min=1e-6)
            Ls = ((1 - iou) * sil_wts).sum(1) / sil_wts.sum()
            parts["sil"] = Ls
            parts["iou"] = iou.mean(1)
            parts["iou_views"] = iou.detach()
            # wrist offset prior
            # offset prior, weighted like the views it moves (an offset of one sigma costs off_prior IoU)
            wn = sil_wts / sil_wts.sum() * self._is_sh
            Ls = Ls + cfg["off_prior"] * ((wn * self._is_wr).sum() * ((offb[:, 0] / cfg["off_sigma"]) ** 2).sum(1)
                                          + (wn[None, :, None] * (offb[:, 1:] / cfg["off_view_sigma"]) ** 2).sum((1, 2)))
        else:
            Ls = torch.zeros(H, device=DEV)
        # ---- depth points
        if dpts.n:
            dmeas = dpts.pay["d"][None] + bias[:, dpts.g]
            P = dpts.O[None] + (dpts.dirs_shifted(offb) if self.cfg["shift_depth"] else dpts.D[None]) * dmeas[..., None]
            r = hyp.sdf(P, Q)
            if id(dw) not in dpts.weights:      # (dw stays referenced there: its id is its own)
                dpts.weights[id(dw)] = (dw,) + self._depth_weights(dpts, dw, len(groups))
            _, wpt, wsum = dpts.weights[id(dw)]
            Ld = (cauchy(r, cfg["depth_scale"]) * wpt[None]).sum(1) / wsum
            parts["depth_med_mm"] = (r.abs().median(1).values * 1000).detach()
            Ld = Ld + 0.02 * ((bias / bsig) ** 2).sum(1)
        else:
            Ld = torch.zeros(H, device=DEV)
        # ---- free space: nothing of the shape in front of the measured depth (minus a margin)
        if frays.n:
            D = frays.dirs_shifted(offb.detach()) if self.cfg["shift_depth"] else frays.D[None].expand(H, -1, -1)
            okv = torch.ones_like(D[..., 0]) if free_sh else (~frays.sh).float()[None].expand(H, -1)
            rel = cen[:, None] - frays.O[None]
            dd = (D * D).sum(-1)
            tc = (rel * D).sum(-1) / dd
            span = R[:, None] * 1.05 / dd.sqrt()
            dm = frays.pay["d"][None] + bias[:, frays.g].detach() - cfg["free_margin"]
            lo = (tc - span).clamp(min=0.02)
            hi = torch.minimum(tc + span, dm)
            ok = hi > lo
            hi = torch.where(ok, hi, lo + 1e-4)
            fmin, _ = ray_min_sdf(hyp, frays.O, D, lo, hi, S=max(16, cfg["S"] // 2), Q=Q)
            ok = ok & (okv > 0)
            viol = torch.relu(-fmin) * ok.float()
            Lfree = (viol / 0.005).sum(1) / max(frays.n, 1) * 20
            parts["free_viol"] = ((viol > 0.002).float().sum(1) / ok.float().sum(1).clamp(min=1)).detach()
        else:
            Lfree = torch.zeros(H, device=DEV)
        L = cfg["w_sil"] * Ls + cfg["w_depth"] * Ld + cfg["w_free"] * Lfree
        parts["Ls"], parts["Ld"], parts["Lf"] = Ls.detach(), Ld.detach(), Lfree.detach()
        return L, parts


# ----------------------------------------------------------------------------------------------------------- output

@functools.lru_cache(maxsize=8)
def _cube_grid(n):
    """(vertices (m,3) in [-1,1]^3, faces (k,3)) of a cube's surface, n x n quads per side, outward."""
    verts, keymap, faces = [], {}, []

    def vid(key):
        if key not in keymap:
            keymap[key] = len(verts)
            verts.append(key)
        return keymap[key]

    for ax in range(3):
        for sgn in (-1, 1):
            for i0 in range(n):
                for j0 in range(n):
                    q = []
                    for di, dj in ((0, 0), (1, 0), (1, 1), (0, 1)):
                        k = [0, 0, 0]
                        k[ax] = sgn * n
                        o = [x for x in range(3) if x != ax]
                        k[o[0]] = 2 * (i0 + di) - n
                        k[o[1]] = 2 * (j0 + dj) - n
                        q.append(vid(tuple(k)))
                    # orientation: outward normal along sgn * e_ax
                    if (sgn > 0) == (ax != 1):
                        faces += [(q[0], q[1], q[2]), (q[0], q[2], q[3])]
                    else:
                        faces += [(q[0], q[2], q[1]), (q[0], q[3], q[2])]
    return np.array(verts, float) / n, np.array(faces, np.int64)


def hyp_mesh(hyp, i, Tbp, n=72):
    """Watertight mesh of hypothesis i in base: a box-scaled cube grid, each vertex moved radially onto the surface by
    bisection from the centre (all shapes here are star-shaped about it)."""
    with torch.no_grad():
        a, b, h = (float(x[i]) for x in hyp.dims())
        K, faces = _cube_grid(n)
        dirs = K * np.array([a, b, h / 2])
        dirs /= np.linalg.norm(dirs, axis=1, keepdims=True)
        raw = hyp.raw[i:i + 1]
        sub = Hyps([hyp.kinds[i]], raw)
        cx, cy, yaw = (float(v) for v in raw[0, :3])
        c, s = math.cos(yaw), math.sin(yaw)
        Dl = t32(dirs)
        lo = torch.zeros(len(dirs), device=DEV)
        hi = torch.full((len(dirs),), 2.0 * math.sqrt(a * a + b * b + h * h), device=DEV)

        def to_plane(Pl):
            x, y, z = Pl[:, 0], Pl[:, 1], Pl[:, 2]
            return torch.stack([cx + c * x - s * y, cy + s * x + c * y, z + h / 2], -1)

        Par = sub.packed()
        for _ in range(40):
            mid = 0.5 * (lo + hi)
            d = sub.sdf(to_plane(Dl * mid[:, None])[None], Par)[0]
            inside = d < 0
            lo = torch.where(inside, mid, lo)
            hi = torch.where(inside, hi, mid)
        Pp = to_plane(Dl * (0.5 * (lo + hi))[:, None]).cpu().numpy()
        Pb = Pp @ Tbp[:3, :3].T + Tbp[:3, 3]
        F = faces.copy()
        # make sure faces point outward (check signed volume)
        v0, v1, v2 = Pb[F[:, 0]], Pb[F[:, 1]], Pb[F[:, 2]]
        vol = np.einsum("ij,ij->i", v0, np.cross(v1, v2)).sum() / 6
        if vol < 0:
            F = F[:, [0, 2, 1]]
        return Pb, F


def write_ply(path, V, F, rgb=(200, 200, 200)):
    V = np.asarray(V, np.float32)
    F = np.asarray(F, np.int32)
    with open(path, "wb") as f:
        f.write((f"ply\nformat binary_little_endian 1.0\nelement vertex {len(V)}\nproperty float x\nproperty float y\n"
                 f"property float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nelement face {len(F)}\n"
                 f"property list uchar int vertex_indices\nend_header\n").encode())
        vd = np.zeros(len(V), dtype=[("p", "<f4", 3), ("c", "u1", 3)])
        vd["p"] = V
        vd["c"] = rgb
        f.write(vd.tobytes())
        fd = np.zeros(len(F), dtype=[("n", "u1"), ("i", "<i4", 3)])
        fd["n"] = 3
        fd["i"] = F
        f.write(fd.tobytes())


def describe(res, i=None):
    i = res["best"] if i is None else i
    a, b, h = res["dims"][i]
    raw = res["raw"][i]
    sp = res["shape"][i]
    s = f"{res['kinds'][i]} {2*a*1000:.1f}x{2*b*1000:.1f}x{h*1000:.1f}mm yaw={math.degrees(raw[2]) % 180:.1f}"
    for k, v in sp.items():
        if k != "kind":
            s += f" {k}={v*1000:.1f}mm" if k.startswith("r") else f" {k}={v:.2f}"
    tilt = res.get("tilt_deg")
    if tilt and any(abs(t) > 0 for t in tilt):
        s += f" tilt pitch={tilt[0]:+.1f} roll={tilt[1]:+.1f} deg"
    return s
