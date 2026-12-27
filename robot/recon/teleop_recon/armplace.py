"""Where the arm's depth camera stood: a STAND-IN for the solver over the sweep's colour pictures, which takes the place
of line_up() when it is there. It uses the depth alone (armdepth.errors, armdepth.equations):

- one correction for all frames: base, shoulder, and the depth camera's focal length and first distortion number. Kept
  only when it brings the upright faces closer on frames it was not fitted to;
- a smooth move along the recording, a node every NODE_S. The arm's own passes over one upright face are tied to each
  other too, with less weight: where no fixed camera sees the face, that makes one face out of two (it cannot say where
  the face truly is).
"""
import numpy as np
import torch
import torch.nn.functional as Fn

from .armdepth import BAND, PER_UP, SIG, UP_COS, equations, nearest, off, t32, twist_row
from .device import DEV
from .geom import rot

COMMON_FRAMES = 100         # frames for the common correction, spread over the base's range
FOLDS = 4                   # ... in this many times two stretches of the recording, for the frames left out
NODE_S = 4.0                # the leftover error drifts over seconds; shorter pieces see too few upright faces
MAX_DEG = 8.0               # as armfix: joints further off than this need a calibration, not a correction
STEP = np.r_[[0.002] * 3, np.radians([0.3] * 3)]    # how far the move may change from node to node
WEAK = np.r_[[0.02] * 3, np.radians([3.0] * 3)]     # keeps what nothing says at no move
PRIOR = np.r_[np.radians([5.0, 5.0]), 0.01, 0.03]   # base, shoulder, focal length, distortion
SELF = 0.25                 # weight of the arm's faces against each other, to that against the fixed cameras'
SURE_M, SURE_DEG = 0.0015, 0.5      # a frame is checked when x, y and turn are known to this (one sigma)


def move(x, c):
    """The 4x4 of the move x (shift of c, turn)."""
    M = np.eye(4)
    M[:3, :3] = rot(x[3:], np.linalg.norm(x[3:]))
    M[:3, 3] = c + x[:3] - M[:3, :3] @ c
    return M


def corrected(fr, p, js=slice(None)):
    q = fr.q[js].copy()
    q[:, :2] += p[:2]
    return fr.place(q)


def common(fr, ref, js, c, start=None):
    """The one correction (base, shoulder, focal length, distortion) of the frames js."""
    p, eps = np.zeros(4) if start is None else start.copy(), 1e-3
    all_ = np.repeat(np.eye(4)[None], len(fr.q), 0)
    all_[:, 2, 3] = 9.0                                     # the other frames: out of everything's way
    for scale in (0.06, 0.05, 0.04, 0.03, 0.02, 0.012, 0.012, 0.012):
        T = all_.copy()
        T[js] = corrected(fr, p, js)
        H, g = equations(fr, ref, T, p[2:], scale, c)
        J = np.zeros((len(js), 8, 4))
        J[:, 6, 2] = J[:, 7, 3] = 1
        for a in (0, 1):
            M = corrected(fr, p + eps * (np.arange(4) == a), js) @ np.linalg.inv(T[js])
            J[:, 3:6, a] = np.stack([M[:, 2, 1] - M[:, 1, 2], M[:, 0, 2] - M[:, 2, 0], M[:, 1, 0] - M[:, 0, 1]], 1) / 2 / eps
            J[:, :3, a] = (M[:, :3, :3] @ c + M[:, :3, 3] - c) / eps
        A, b = np.diag(PRIOR ** -2.0), p / PRIOR ** 2
        for Ji, Hi, gi in zip(J, H[js], g[js]):
            e = np.sqrt(max(gi[:6] @ np.linalg.lstsq(Hi[:6, :6], gi[:6], rcond=1e-9)[0], 0))
            w = min(1.0, 4 / max(e, 1e-9))                  # one frame alone does not pull the others along
            A, b = A + w * Ji.T @ Hi @ Ji, b + w * Ji.T @ gi
        p = p - np.linalg.solve(A, b)
    return p


class Moves:
    """A smooth move over the recording: nodes every NODE_S of each recording, straight lines between them."""

    def __init__(self, fr):
        self.span, self.links, n = {}, [], 0
        for r in np.unique(fr.rec):
            t = fr.t[fr.rec == r]
            k = max(1, int(round(np.ptp(t) / NODE_S)))
            self.span[r] = (n, k, t.min(), max(np.ptp(t), 1e-9))
            self.links += [(n + i, n + i + 1) for i in range(k)]
            n += k + 1
        self.n, self.x = n, np.zeros((n, 6))
        self.a, self.s = self.where(fr.t, fr.rec)

    def where(self, t, rec):
        """(node before, share of the way to the next) at the times t of the recordings rec."""
        n, k, t0, span = np.array([self.span[r] for r in rec]).T
        x = np.clip((t - t0) / span, 0, 1) * k
        i = np.minimum(x.astype(int), k - 1)
        return (n + i).astype(int), x - i

    def poses(self, T, c, at=None):
        a, s = (self.a, self.s) if at is None else at
        return np.stack([move(x, c) @ M for x, M in zip((1 - s)[:, None] * self.x[a] + s[:, None] * self.x[a + 1], T)])

    def solve(self, fr, ref, T0, lens, c, scales=(0.03, 0.02, 0.012, 0.012, 0.012)):
        m = 6 * self.n
        P = np.zeros((m, m))
        P[np.diag_indices(m)] = np.tile(WEAK ** -2.0, self.n)
        for i, j in self.links:
            for u, v, s in ((i, i, 1), (j, j, 1), (i, j, -1), (j, i, -1)):
                P[range(6 * u, 6 * u + 6), range(6 * v, 6 * v + 6)] += s * STEP ** -2.0
        for scale in scales + (scales[-1],):
            T = self.poses(T0, c)
            H, g = equations(fr, ref, T, lens, scale, c)
            A, b = P.copy(), P @ self.x.ravel()
            for f in range(len(T)):
                B = np.kron([1 - self.s[f], self.s[f]], np.eye(6)).reshape(6, 12)
                i = slice(6 * self.a[f], 6 * self.a[f] + 12)
                A[i, i] += B.T @ H[f, :6, :6] @ B
                b[i] += B.T @ g[f, :6]
            As, bs = self.passes(fr, ref, T, lens, scale, c)
            A, b = A + As, b + bs
            self.x = self.x - np.linalg.solve(A, b).reshape(-1, 6)
        self.cov = np.linalg.inv(A)
        return self.poses(T0, c)

    def passes(self, fr, ref, T, lens, scale, c):
        """The arm's upright faces against the same faces at other times of the recording."""
        X, N, _ = fr.world(T, lens)
        h = X @ ref.n + ref.d
        s = torch.nonzero(fr.side & (h > BAND[0]) & (h < BAND[1]) & (N @ ref.n).abs().lt(UP_COS))[:, 0]
        s = s[::len(s) // 16000 + 1]
        A, b = torch.zeros((6 * self.n) ** 2, device=DEV, dtype=torch.double), torch.zeros(6 * self.n, device=DEV, dtype=torch.double)
        if len(s) < 2:
            return A.reshape(6 * self.n, -1).cpu().numpy(), b.cpu().numpy()
        n = Fn.normalize(N[s] - (N[s] @ ref.n)[:, None] * ref.n, dim=1)
        a, w1 = torch.as_tensor(self.a, device=DEV)[fr.f[s]], torch.as_tensor(self.s, device=DEV)[fr.f[s]]
        Q = torch.cat([X[s], n], 1)
        k, far = nearest(Q, Q, scale, lambda i, j: (a[i:j, None] - a[None]).abs() < 2)
        r = ((X[s] - X[s[k]]) * n[k]).sum(1)
        ok = (far < 1.2 * scale) & (r.abs() < scale)
        if not ok.any():
            return A.reshape(6 * self.n, -1).cpu().numpy(), b.cpu().numpy()
        k, r, i = k[ok], r[ok].double(), torch.nonzero(ok)[:, 0]
        w = SELF * (1 - (r / scale) ** 2) ** 2 * len(fr.z[fr.side]) / len(s) / PER_UP / SIG ** 2
        J = twist_row(X[s[i]], n[k], t32(c)).double()
        J = torch.cat([J * (1 - w1[i])[:, None], J * w1[i][:, None], -J * (1 - w1[k])[:, None], -J * w1[k][:, None]], 1)
        at = torch.cat([6 * x[:, None] + torch.arange(6, device=DEV) for x in (a[i], a[i] + 1, a[k], a[k] + 1)], 1)
        A.index_add_(0, (at[:, :, None] * 6 * self.n + at[:, None]).reshape(-1), (J[:, :, None] * (J * w[:, None])[:, None]).reshape(-1))
        b.index_add_(0, at.reshape(-1), (J * (w * r)[:, None]).reshape(-1))
        return A.reshape(6 * self.n, -1).cpu().numpy(), b.cpu().numpy()

    def sure(self, C, c):
        """Whether x, y (at each frame's own middle C) and turn are known well enough."""
        out = np.zeros(len(C), bool)
        for f, m in enumerate(C):
            r = m - c
            B = np.zeros((3, 6))
            B[0, [0, 4, 5]], B[1, [1, 3, 5]], B[2, 5] = (1, r[2], -r[1]), (1, -r[2], r[0]), 1
            B = np.kron([1 - self.s[f], self.s[f]], B)
            i = slice(6 * self.a[f], 6 * self.a[f] + 12)
            s = np.sqrt(np.diag(B @ self.cov[i, i] @ B.T))
            out[f] = s[:2].max() < SURE_M and s[2] < np.radians(SURE_DEG)
        return out


def line_up(fr, ref):
    """STAND-IN. Where the arm's depth camera stood: dict(why: None, or why nothing can be used; place(q, t, rec, place):
    base <- camera of any camera on the arm, whose poses by the readings q are place(q), at the times t of the recordings
    rec; lens: the depth camera's (focal length, distortion); checked: per frame of fr whether anything says where it is
    sideways; the numbers found, for the scores)."""
    c = np.r_[ref.E[:, :2].mean(0).cpu().numpy(), -ref.d] if len(ref.E) else np.r_[0.3, 0, -ref.d]
    o = np.argsort(fr.q[:, 0], kind="stable")
    js = np.sort(o[np.unique(np.linspace(0, len(o) - 1, COMMON_FRAMES).round().astype(int))])
    raw, half, held = fr.place(fr.q), np.arange(len(js)) * 2 * FOLDS // len(js) % 2 == 0, []
    for a in (half, ~half):
        q = common(fr, ref, js[a], c)
        held.append([np.nanmedian(off(fr, ref, T, l)[js[~a], 1]) if len(ref.E) else np.nan
                     for T, l in ((raw, np.zeros(2)), (corrected(fr, q), q[2:]))])
    before, after = np.array(held).T
    p = common(fr, ref, js, c) if after.mean() < before.mean() else np.zeros(4)
    out = dict(why=None, lens=p[2:], base_deg=round(float(np.degrees(p[0])), 2), shoulder_deg=round(float(np.degrees(p[1])), 2),
               focal_pct=round(100 * float(p[2]), 2), k1=round(float(p[3]), 3),
               held_out_upright_mm=[None if np.isnan(v.mean()) else round(1000 * float(v.mean()), 1) for v in (before, after)])
    if np.degrees(np.abs(p[:2])).max() > MAX_DEG:
        return dict(out, why=f"the correction is over {MAX_DEG:g} deg")
    mv = Moves(fr)
    T = mv.solve(fr, ref, corrected(fr, p), p[2:], c)
    X = fr.world(T, p[2:])[0]
    mid = torch.zeros(len(T), 3, device=DEV).index_add_(0, fr.f, X) / torch.bincount(fr.f, minlength=len(T)).clamp(min=1)[:, None]

    def place(q, t, rec, by_joints):
        q = np.array(q, float)
        q[:, :2] += p[:2]
        return mv.poses(by_joints(q), c, mv.where(np.asarray(t), rec))
    return dict(out, place=place, checked=mv.sure(mid.cpu().numpy(), c), largest_move_mm=round(1000 * float(np.linalg.norm(mv.x[:, :3], axis=1).max()), 1))
