"""Where the arm camera stood for many pictures of its sweep: one bundle adjustment, in the robot's base frame.

The joint readings place the arm camera some degrees wrong, and armfix's two angles are right only where the arm looks at
the objects. Here the pictures hold each other: neighbouring ones overlap, and the ones that see the objects are tied to the
room by points they share with the fixed cameras (armfix.evidence, then tie from the solved places). Four kinds of evidence, one robust least squares:

- points seen by three pictures and more (SIFT);
- the points shared with the fixed cameras, whose places are known;
- points near the table's plane lie in it;
- between neighbouring pictures the error of the joint readings changes little.

T is always camera from base (4, 4); pixels follow K and, where one was found, the common lens correction: a point at ray
radius r lands (1 + a + b r^2) times as far from the middle.
"""
from concurrent.futures import ThreadPoolExecutor

import cv2
import numpy as np
import torch

from . import armfix
from .armfix import THREADS
from .device import DEV
from .geom import inv, project

STEP_DEG, STEP_M = 0.7, 0.0035   # a picture is taken when the camera turned or moved this far since the last one
REST = 25
OVERLAP = 0.3                   # pictures whose table patches share this much are matched
LOOK_DEG = 50.0                 # ... when they look at it from directions no further apart
GUIDE_PX = 140                  # a match lies this close to where the table would show it
MIN_PAIR = 15                   # matches a pair of pictures needs
EPI_PX = 1.0
TIE_PX, SAME_PX, TIE_LEAST, TIE_NEXT = 40, (6.0, 3.0), 10, 4     # points shared with the fixed cameras, once the places are nearly right
NEAR_M, FAR_M = 0.03, 1.0
STAGES = ((30.0, 90.0), (8.0, 25.0), (3.0, 8.0), (1.0, 3.0), (0.7, 2.0), (0.7, None))   # robust scale, what is thrown out after it
PLANE_M = 0.0015                # a point of the table lies this close to its plane
TABLE_M = (0.03, 0.02, 0.012, 0.008, 0.006, 0.006)   # per stage: ... and is taken for one when the pictures alone put it this near
AWAY_M = 3.0                    # where a point starts that is not on the table: the room behind it
FIXED_M = 0.002                 # the fixed cameras put a shared point right to this
FIXED_MOST = 15.0               # ... and all those of one picture count at most as this many (their errors go together)
DRIFT_DEG, DRIFT_M = 0.19, 0.00115   # the joints' error changes by this over STEP_DEG of movement
LOOSE_DEG, LOOSE_M = 6.0, 0.04      # ... and is no larger than about this
LENS_SD = (0.01, 0.05)


def rotvec(R):
    """Rotation vectors of the matrices R (n, 3, 3), turns under 90 deg."""
    v = torch.stack([R[:, 2, 1] - R[:, 1, 2], R[:, 0, 2] - R[:, 2, 0], R[:, 1, 0] - R[:, 0, 1]], 1) / 2
    s = v.norm(dim=1, keepdim=True).clamp(max=1)
    return v * torch.where(s > 1e-7, torch.asin(s) / s.clamp(min=1e-12), torch.ones_like(s))


def skew(v):
    o = torch.zeros_like(v[:, 0])
    return torch.stack([o, -v[:, 2], v[:, 1], v[:, 2], o, -v[:, 0], -v[:, 1], v[:, 0], o], 1).view(-1, 3, 3)


def tmm(a, b):
    """a^T b of many small matrices; written out, because CUDA is slow at many tiny products."""
    return (a[:, :, :, None] * b[:, :, None, :]).sum(1)


def step(T, d):
    """The poses T moved by d (n, 6: turn, shift) in their own frames."""
    E = torch.eye(4, dtype=T.dtype, device=T.device).repeat(len(T), 1, 1)
    E[:, :3, :3] = torch.linalg.matrix_exp(skew(d[:, :3]))
    E[:, :3, 3] = d[:, 3:]
    return E @ T


# ------------------------------------------------------------------------------------------------------- pictures, pairs

def choose(T, speed, deg=STEP_DEG, m=STEP_M, near=4, rest=REST):
    """Indices of the pictures to take, in time order: one whenever the camera has moved on, the slowest close by, and
    one of every `rest` while it stands."""
    out, last = [], None
    for i in range(len(T)):
        if last is not None:
            M = T[i] @ inv(T[last])
            turn = np.degrees(np.arccos(np.clip((np.trace(M[:3, :3]) - 1) / 2, -1, 1)))
            if i - last < rest and turn < deg and np.linalg.norm(inv(T[i])[:3, 3] - inv(T[last])[:3, 3]) < m:
                continue
        j = i + int(np.argmin(speed[i:i + near]))
        last = j if not out or j > out[-1] else i
        out.append(last)
    return np.unique(out)


def on_plane(T, K, uv, plane, far=FAR_M):
    """Where the rays of the pixels uv meet the plane (n, d), at most far away."""
    n, d = plane
    R, C = T[:3, :3], -T[:3, :3].T @ T[:3, 3]
    r = np.c_[(uv - K[[0, 1], [2, 2]]) / K[[0, 1], [0, 1]], np.ones(len(uv))] @ R
    r /= np.linalg.norm(r, axis=1, keepdims=True)
    q = r @ n
    s = np.where(q < -1e-3, -(C @ n + d) / np.minimum(q, -1e-3), far)
    return C + r * np.clip(s, 0, far)[:, None]


def overlaps(Ts, K, w, h, plane):
    """The pairs (a < b) of pictures that see the same patch of the table from directions not too far apart."""
    g = np.stack(np.meshgrid(np.linspace(0, w - 1, 9), np.linspace(0, h - 1, 6)), -1).reshape(-1, 2)
    P = np.stack([on_plane(T, K, g, plane) for T in Ts])
    n = len(Ts)
    S = np.zeros((n, n))
    for b in range(n):
        uv, z = project(K, Ts[b], P.reshape(-1, 3))
        S[:, b] = ((z > 0.03) & (uv >= 0).all(1) & (uv < (w, h)).all(1)).reshape(n, -1).mean(1)
    Z = np.stack([T[2, :3] for T in Ts])
    ok = (np.minimum(S, S.T) > OVERLAP) & (Z @ Z.T > np.cos(np.radians(LOOK_DEG)))
    return [(a, b) for a, b in zip(*np.nonzero(np.triu(ok, 1)))]


def match(fa, fb, Ta, Tb, K, plane, radius=GUIDE_PX):
    """(i, j) of the features that match and fit one movement of the camera; the search is led by the table."""
    P = on_plane(Ta, K, fa[0], plane)
    at, z = project(K, Tb, P)
    c = np.array([[K[0, 2], K[1, 2]], [K[0, 2] + 20, K[1, 2]]])
    q = project(K, Tb, on_plane(Ta, K, c, plane))[0]
    turn = np.degrees(np.arctan2(*(q[1] - q[0])[::-1]))
    i, j = armfix.pairs((np.where(z[:, None] > 0.03, at, 1e6), fa[1] + turn, fa[2]), fb, radius)
    if len(i) < MIN_PAIR:
        return None
    E, ok = cv2.findEssentialMat(fa[0][i], fb[0][j], K, cv2.USAC_MAGSAC, 0.999, EPI_PX)
    if E is None or ok.sum() < MIN_PAIR:
        return None
    ok = ok[:, 0] > 0
    return i[ok], j[ok]


def tracks(feats, links, least=3):
    """The sightings (picture, point, u, v) of the points that at least `least` pictures show, from the matches
    {(a, b): (i, j)}. A point found twice in one picture is none."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    at = np.cumsum([0] + [0 if f is None else len(f[0]) for f in feats])
    A = np.concatenate([at[a] + m[0] for (a, _), m in links.items()])
    B = np.concatenate([at[b] + m[1] for (_, b), m in links.items()])
    n = at[-1]
    lab = connected_components(coo_matrix((np.ones(len(A)), (A, B)), (n, n)), directed=False)[1]
    cam = np.repeat(np.arange(len(feats)), np.diff(at))
    uv = np.concatenate([f[0] for f in feats if f is not None])
    size = np.bincount(lab)
    # SIFT gives one spot twice when it has two directions: the same pixel is one sighting
    key = np.unique(np.c_[lab, cam, uv.round(2)][size[lab] >= least], axis=0)
    per = np.unique(key[:, :2], axis=0, return_counts=True)
    twice = np.unique(per[0][per[1] > 1, 0])
    key = key[~np.isin(key[:, 0], twice)]
    lab = np.unique(key[:, 0], return_inverse=True)[1]
    count = np.bincount(lab)
    keep = count[lab] >= least
    lab = np.unique(lab[keep], return_inverse=True)[1]
    return key[keep, 1].astype(int), lab, key[keep, 2:]


def tie(feats, Ts, K, w, h, plates, same_px=SAME_PX[0]):
    """{picture: {fixed camera: (pixels, base-frame points)}}: points shared with the fixed cameras, for places Ts that are
    right to a few px. A picture of the table alone has too few for a pose of its own (armfix.evidence asks for that).
    Here a match counts when many more of its own picture and the next ones are off by the same few pixels than chance
    would give: the places' error is much the same in neighbouring pictures."""
    out = {}
    use = [i for i, f in enumerate(feats) if f is not None]
    for cid, pl in plates.items():
        def one(x):
            i, z = x
            if z is None:
                return None
            im, ok, z = pl.paint(Ts[i], K, z)
            f = armfix.features(im, ok) if ok.any() else None
            if f is None:
                return None
            a, b = armfix.pairs(feats[i], f, TIE_PX)
            px = np.round(f[0][b]).astype(int)
            return np.full(len(a), i), feats[i][0][a], f[0][b], armfix.lift(K, Ts[i], f[0][b], z[px[:, 1], px[:, 0]])
        with ThreadPoolExecutor(THREADS) as ex:
            got = [m for m in ex.map(one, zip(use, pl.depths([Ts[i] for i in use], K, w, h))) if m is not None]
        if not got:
            continue
        ci, uv, at, X = (np.concatenate(x) for x in zip(*got))
        off = uv - at
        close = np.abs(ci[:, None] - ci[None]) <= TIE_NEXT
        same = close & (np.linalg.norm(off[:, None] - off[None], axis=2) < same_px)
        keep = same.sum(1) >= np.maximum(TIE_LEAST, 4 * close.sum(1) * (same_px / TIE_PX) ** 2)
        for i in np.unique(ci[keep]):
            k = keep & (ci == i)
            out.setdefault(int(i), {})[cid] = uv[k], X[k]
    return out


# -------------------------------------------------------------------------------------------------------------- adjustment

class Block:
    """The pictures' places T, the points X and the lens; sightings o = (picture, point, pixel)."""

    def __init__(self, T0, K, sightings, plane, fixed=None, move=None, lens=True, use_plane=None, T=None):
        t = lambda x: torch.as_tensor(np.asarray(x), dtype=torch.float64, device=DEV)
        self.T0, self.K = t(T0), np.asarray(K, float)
        self.T = self.T0.clone() if T is None else t(T)
        self.f, self.c = t(self.K[[0, 1], [0, 1]]), t(self.K[[0, 1], [2, 2]])
        self.n = len(T0)
        self.ca, self.pj = (torch.as_tensor(np.asarray(x), device=DEV) for x in sightings[:2])
        self.uv = t(sightings[2])
        self.plane = t(plane[0]), float(plane[1])
        self.lens, self.free_lens = t([0.0, 0.0]), lens
        self.use_plane = use_plane          # None: every point may lie in the plane; or a function of the points
        self.on = None                      # the points taken for the table's
        self.fixed = None
        if fixed:                           # {picture: {fixed camera: (pixels, points)}}
            ci, uv, X, w = [], [], [], []
            for i, e in fixed.items():
                m = sum(len(a) for a, _ in e.values())
                for a, b in e.values():
                    ci.append(np.full(len(a), i)); uv.append(a); X.append(b)
                    w.append(np.full(len(a), min(1.0, FIXED_MOST / m)))
            self.fixed = torch.as_tensor(np.concatenate(ci), device=DEV), t(np.concatenate(uv)), t(np.concatenate(X)), t(np.concatenate(w))
        self.move = None if move is None else t(move)      # (n - 1): movement between neighbours, in STEP_DEG
        self.start_points()

    def start_points(self):
        """Every point on the table, then moved alone to where its pictures see it, held to the table loosely."""
        T, K = self.T.cpu().numpy(), self.K
        ca, pj, uv = self.ca.cpu().numpy(), self.pj.cpu().numpy(), self.uv.cpu().numpy()
        pl = (self.plane[0].cpu().numpy(), self.plane[1])
        P, Q, C = np.zeros((len(uv), 3)), np.zeros((len(uv), 3)), np.stack([inv(t)[:3, 3] for t in T])
        for i in np.unique(ca):
            P[ca == i] = on_plane(T[i], K, uv[ca == i], pl)
            Q[ca == i] = C[i] + (np.c_[(uv[ca == i] - K[[0, 1], [2, 2]]) / K[[0, 1], [0, 1]], np.ones((ca == i).sum())] @ T[i][:3, :3]) * AWAY_M
        off = np.bincount(pj, np.linalg.norm(P - C[ca], axis=1) > FAR_M * 0.999) > 0       # a ray that misses the table
        P[off[pj]] = Q[off[pj]]
        X = np.zeros((pj.max() + 1, 3))
        np.add.at(X, pj, P)
        self.X = torch.as_tensor(X / np.bincount(pj)[:, None], dtype=torch.float64, device=DEV)

    def find_table(self, tol, s):
        """Which points lie on the table: those the pictures alone, from the places so far, put within tol m of it."""
        X = self.X
        self.on = torch.zeros(len(X), dtype=torch.bool, device=DEV)
        self.solve(s, 8, poses=False)
        B = self.normal(s, PLANE_M)[2]
        n = self.plane[0]
        sd = torch.sqrt(torch.einsum("i,mij,j->m", n, torch.linalg.inv(B + 1e-3 * torch.eye(3, dtype=B.dtype, device=DEV)), n))
        on = ((self.X @ n + self.plane[1]).abs() < tol) & (sd < max(tol / 2, 0.005))
        if self.use_plane is not None:
            on &= self.use_plane(self.X)
        self.on = on

    # one kind of sighting: residual, weight, derivatives
    def look(self, T, ca, X, uv, lens):
        q = torch.einsum("nij,nj->ni", T[ca, :3, :3], X) + T[ca, :3, 3]
        z = q[:, 2].clamp(min=0.02)
        x = q[:, :2] / z[:, None]
        r2 = (x * x).sum(1)
        g = 1 + lens[0] + lens[1] * r2
        return q, z, x, r2, g, x * g[:, None] * self.f + self.c - uv

    def slopes(self, T, ca, q, z, x, r2, g, lens):
        """(d pixel / d (turn, shift), d pixel / d point, d pixel / d lens)"""
        D = g[:, None, None] * torch.eye(2, dtype=x.dtype, device=x.device) + 2 * lens[1] * x[:, :, None] * x[:, None, :]
        D = self.f[None, :, None] * D
        P = torch.zeros(len(z), 2, 3, dtype=x.dtype, device=x.device)
        P[:, 0, 0] = P[:, 1, 1] = 1 / z
        P[:, :, 2] = -x / z[:, None]
        G = D @ P
        return torch.cat([-G @ skew(q), G], 2), G @ T[ca, :3, :3], torch.stack([x * self.f, x * self.f * r2[:, None]], 2)

    def error(self, T, d):
        """Turn and shift between the poses as read and T, one row a picture."""
        D = T @ torch.linalg.inv(self.T0)
        return torch.cat([rotvec(D[:, :3, :3]), D[:, :3, 3]], 1)

    def flat(self, X, sd):
        h = X @ self.plane[0] + self.plane[1]
        w = 1 / (1 + (h / sd) ** 2) / sd ** 2       # Cauchy: what stands higher is soon free
        return h, w * self.on

    def shared(self, T, lens):
        """The points shared with the fixed cameras: (picture, weight, error in units of its own spread, its derivatives)."""
        ca, uv, P, w = self.fixed
        q, z, x, r2, g, r = self.look(T, ca, P, uv, lens)
        Jc, _, Jl = self.slopes(T, ca, q, z, x, r2, g, lens)
        k = 1 / torch.sqrt(1 + (self.f[0] * FIXED_M / z) ** 2)
        return ca, w, r * k[:, None], Jc * k[:, None, None], Jl * k[:, None, None]

    def cost(self, T, X, lens, s, psd):
        rho = lambda e2, s: s * s * torch.log1p(e2 / s / s)
        c = rho((self.look(T, self.ca, X[self.pj], self.uv, lens)[5] ** 2).sum(1), s).sum()
        h, _ = self.flat(X, psd)
        c = c + (torch.log1p((h / psd) ** 2) * self.on).sum()
        if self.fixed is not None:
            w, r = self.shared(T, lens)[1:3]
            c = c + (w * 9 * torch.log1p((r ** 2).sum(1) / 9)).sum()
        e = self.error(T, None)
        c = c + ((e / self.sd_loose()) ** 2).sum()
        if self.move is not None:
            c = c + (((e[1:] - e[:-1]) / self.sd_drift()) ** 2).sum()
        return c + ((lens / self.uv.new_tensor(LENS_SD)) ** 2).sum()

    def sd_loose(self):
        return self.uv.new_tensor([np.radians(LOOSE_DEG)] * 3 + [LOOSE_M] * 3)

    def sd_drift(self):
        return self.uv.new_tensor([np.radians(DRIFT_DEG)] * 3 + [DRIFT_M] * 3) * self.move.clamp(min=0.15).sqrt()[:, None]

    def normal(self, s, psd):
        """The normal equations at the current state, points still in."""
        n, m, T, X, lens = self.n, len(self.X), self.T, self.X, self.lens
        z6 = lambda *a: torch.zeros(*a, dtype=T.dtype, device=T.device)
        q, z, x, r2, g, r = self.look(T, self.ca, X[self.pj], self.uv, lens)
        Jc, Jp, Jl = self.slopes(T, self.ca, q, z, x, r2, g, lens)
        w = (1 / (1 + (r ** 2).sum(1) / s / s))[:, None, None]
        A = z6(n, 6, 6).index_add_(0, self.ca, tmm(Jc, w * Jc))
        a = z6(n, 6).index_add_(0, self.ca, (Jc * (w * r[..., None])).sum(1))
        B = z6(m, 3, 3).index_add_(0, self.pj, tmm(Jp, w * Jp))
        b = z6(m, 3).index_add_(0, self.pj, (Jp * (w * r[..., None])).sum(1))
        W = tmm(Jc, w * Jp)                                        # (sightings, 6, 3)
        L = tmm(Jl, w * Jl).sum(0)
        l = (Jl * (w * r[..., None])).sum((0, 1))
        U = z6(n, 6, 2).index_add_(0, self.ca, tmm(Jc, w * Jl))
        V = z6(m, 2, 3).index_add_(0, self.pj, tmm(Jl, w * Jp))
        h, wh = self.flat(X, psd)
        nn = self.plane[0]
        B += wh[:, None, None] * nn[:, None] * nn[None]
        b += (wh * h)[:, None] * nn
        if self.fixed is not None:
            ca, wf, r, Jc, Jl = self.shared(T, lens)
            w = (wf / (1 + (r ** 2).sum(1) / 9))[:, None, None]
            A.index_add_(0, ca, tmm(Jc, w * Jc)); a.index_add_(0, ca, (Jc * (w * r[..., None])).sum(1))
            U.index_add_(0, ca, tmm(Jc, w * Jl)); L = L + tmm(Jl, w * Jl).sum(0); l = l + (Jl * (w * r[..., None])).sum((0, 1))
        p = 1 / self.uv.new_tensor(LENS_SD) ** 2
        L, l = L + torch.diag(p), l + p * lens
        H = z6(6 * n + 2, 6 * n + 2)
        i = torch.arange(6 * n, device=DEV).view(n, 6)
        H[i[:, :, None], i[:, None, :]] = A
        H[i, 6 * n:] = U; H[6 * n:, :6 * n] = H[:6 * n, 6 * n:].T; H[6 * n:, 6 * n:] = L
        e, k = self.error(T, None), 1 / self.sd_loose() ** 2
        H[i, i] += k; a = a + e * k
        if self.move is not None:
            k = 1 / self.sd_drift() ** 2
            d = (e[1:] - e[:-1]) * k
            H[i[1:], i[1:]] += k; H[i[:-1], i[:-1]] += k; H[i[1:], i[:-1]] -= k; H[i[:-1], i[1:]] -= k
            a = a.clone(); a[1:] += d; a[:-1] -= d
        return H, torch.cat([a.ravel(), l]), B, b, W, V

    def reduced(self, H, g, B, b, W, V, lam):
        """The points taken out: (equations of the pictures and the lens, right side, inverse point blocks)."""
        n, m = self.n, len(B)
        Bi = torch.linalg.inv(B + lam * torch.diag_embed(torch.diagonal(B, 0, 1, 2)) + 1e-3 * torch.eye(3, dtype=B.dtype, device=DEV))
        WB = (W[:, :, :, None] * Bi[self.pj][:, None]).sum(2)
        S = H.clone()
        # sightings of the same point, every pair of them
        o, p = self.couples()
        M = (WB[o][:, :, None] * W[p][:, None]).sum(3)
        ci, cj = self.ca[o] * 6, self.ca[p] * 6
        k = torch.arange(6, device=DEV)
        N = S.shape[0]
        idx = ((ci[:, None] + k)[:, :, None] * N + (cj[:, None] + k)[:, None, :])
        S.view(-1).index_add_(0, idx.reshape(-1), -M.reshape(-1))
        x = (WB @ V[self.pj].mT)                                    # (sightings, 6, 2)
        U = torch.zeros(n, 6, 2, dtype=B.dtype, device=DEV).index_add_(0, self.ca, x).view(6 * n, 2)
        S[:6 * n, 6 * n:] -= U; S[6 * n:, :6 * n] -= U.T
        VB = V @ Bi
        S[6 * n:, 6 * n:] -= (VB @ V.mT).sum(0)
        r = -g.clone()
        r[:6 * n] += torch.zeros(n, 6, dtype=B.dtype, device=DEV).index_add_(0, self.ca, (WB @ b[self.pj][..., None])[..., 0]).ravel()
        r[6 * n:] += (VB @ b[..., None]).sum(0)[:, 0]
        return S, r, Bi

    def couples(self):
        if getattr(self, "_couples", None) is None or self._couples[2] != len(self.pj):
            order = torch.argsort(self.pj, stable=True)
            cnt = torch.bincount(self.pj, minlength=len(self.X))
            first = torch.cumsum(cnt, 0) - cnt
            c = cnt[self.pj[order]]
            o = torch.repeat_interleave(torch.arange(len(order), device=DEV), c)
            k = torch.arange(len(o), device=DEV) - torch.repeat_interleave(torch.cumsum(c, 0) - c, c)
            self._couples = order[o], order[first[self.pj[order]][o] + k], len(self.pj)
        return self._couples[:2]

    def solve(self, s, rounds, plane_sd=PLANE_M, poses=True):
        """Levenberg-Marquardt at the robust scale s (px)."""
        lam, c = 1e-3, self.cost(self.T, self.X, self.lens, s, plane_sd)
        for it in range(rounds):
            H, g, B, b, W, V = self.normal(s, plane_sd)
            while True:
                if poses:
                    S, r, Bi = self.reduced(H, g, B, b, W, V, lam)
                    S.diagonal().add_(lam * H.diagonal())
                    if not self.free_lens:
                        S[-2:] = 0; S[:, -2:] = 0; S[-1, -1] = S[-2, -2] = 1; r[-2:] = 0
                    d = torch.linalg.solve(S, r)
                    dc, dl = d[:-2].view(-1, 6), d[-2:]
                    y = b + torch.zeros_like(b).index_add_(0, self.pj, torch.einsum("nij,ni->nj", W, dc[self.ca])) + torch.einsum("mij,i->mj", V, dl)
                else:
                    Bi = torch.linalg.inv(B + lam * torch.diag_embed(torch.diagonal(B, 0, 1, 2)) + 1e-3 * torch.eye(3, dtype=B.dtype, device=DEV))
                    dc, dl, y = torch.zeros(self.n, 6, dtype=B.dtype, device=DEV), torch.zeros_like(self.lens), b
                X = self.X - torch.einsum("mij,mj->mi", Bi, y).clamp(-0.5, 0.5)
                T, lens = (step(self.T, dc), self.lens + dl) if poses else (self.T, self.lens)
                c1 = self.cost(T, X, lens, s, plane_sd)
                if c1 < c:
                    break
                lam *= 6
                if lam > 1e6:
                    return
            done = float(c - c1) < 1e-5 * float(c)
            self.T, self.X, self.lens, c, lam = T, X, lens, c1, max(lam / 5, 1e-8)
            if done:
                return

    def misses(self):
        q, *_, r = self.look(self.T, self.ca, self.X[self.pj], self.uv, self.lens)
        return r.norm(dim=1), q[:, 2]

    def drop(self, limit, least=3):
        """Leave out sightings further off than limit px, and points fewer than `least` pictures still show."""
        e, z = self.misses()
        k = (e < limit) & (z > NEAR_M)
        k &= torch.bincount(self.pj[k], minlength=len(self.X))[self.pj] >= least
        u, new = torch.unique(self.pj[k], return_inverse=True)
        self.X, self.on, self.ca, self.pj, self.uv = self.X[u], self.on[u], self.ca[k], new, self.uv[k]
        self._couples = None

    def run(self, stages=STAGES, rounds=25, log=None):
        for (s, lim), tol in zip(stages, TABLE_M[-len(stages):]):
            self.find_table(tol, s)
            self.solve(s, rounds, plane_sd=PLANE_M * max(1.0, min(s, 8.0)))
            e = self.misses()[0]
            if log:
                log(f"  scale {s:g} px: {len(e)} sightings of {len(self.X)} points, median {e.median():.2f}, "
                    f"90 % {torch.quantile(e, 0.9):.2f} px, on the table {int(self.on.sum())}, lens {self.lens[0]:+.4f} {self.lens[1]:+.4f}")
            if lim:
                self.drop(lim)
        return self

    def spread(self):
        """(n, 6, 6): the covariance of each picture's turn and shift (unit: the sightings' own error)."""
        S, _, _ = self.reduced(*self.normal(STAGES[-1][0], PLANE_M), 0.0)
        if not self.free_lens:
            S[-2:] = 0; S[:, -2:] = 0; S[-1, -1] = S[-2, -2] = 1
        C = torch.linalg.inv(S)
        i = torch.arange(6 * self.n, device=DEV).view(-1, 6)
        return C[i[:, :, None], i[:, None, :]]


def locate(T, K, lens, uv, X, scales=(8.0, 3.0, 1.0, 0.7)):
    """One picture's place from known points X at the pixels uv, robust, from the start T:
    (T, error of each point in px, covariance)."""
    T, X, uv = np.array(T, float), np.asarray(X), np.asarray(uv)
    f, c = K[[0, 1], [0, 1]], K[[0, 1], [2, 2]]

    def look(T):
        q = X @ T[:3, :3].T + T[:3, 3]
        z = np.maximum(q[:, 2], 0.02)
        x = q[:, :2] / z[:, None]
        return q, z, x, x * (1 + lens[0] + lens[1] * (x ** 2).sum(1, keepdims=True)) * f + c - uv
    for s in scales:
        for _ in range(12):
            q, z, x, r = look(T)
            w = 1 / (1 + (r ** 2).sum(1) / s / s)
            g = 1 + lens[0] + lens[1] * (x ** 2).sum(1)
            D = (g[:, None, None] * np.eye(2) + 2 * lens[1] * x[:, :, None] * x[:, None]) * f[None, :, None]
            P = np.zeros((len(z), 2, 3))
            P[:, 0, 0] = P[:, 1, 1] = 1 / z
            P[:, :, 2] = -x / z[:, None]
            G = D @ P
            Q = np.zeros((len(z), 3, 3))
            Q[:, 0, 1], Q[:, 0, 2], Q[:, 1, 0], Q[:, 1, 2], Q[:, 2, 0], Q[:, 2, 1] = -q[:, 2], q[:, 1], q[:, 2], -q[:, 0], -q[:, 1], q[:, 0]
            J = np.concatenate([-G @ Q, G], 2)
            A = np.einsum("nki,n,nkj->ij", J, w, J) + 1e-6 * np.eye(6)
            d = np.linalg.solve(A, -np.einsum("nki,n,nk->i", J, w, r))
            M = np.eye(4)
            M[:3, :3], M[:3, 3] = cv2.Rodrigues(d[:3])[0], d[3:]
            T = M @ T
            if np.abs(d).max() < 1e-7:
                break
    return T, np.linalg.norm(look(T)[3], axis=1), np.linalg.inv(A)


def link(feats, Ts, K, w, h, plane, which=None):
    """{(a, b): matches} of all pictures that overlap (or of the pairs `which`)."""
    ps = overlaps(Ts, K, w, h, plane) if which is None else which
    ps = [(a, b) for a, b in ps if feats[a] is not None and feats[b] is not None]
    with ThreadPoolExecutor(THREADS) as ex:
        return {p: m for p, m in zip(ps, ex.map(lambda p: match(feats[p[0]], feats[p[1]], Ts[p[0]], Ts[p[1]], K, plane), ps)) if m is not None}
