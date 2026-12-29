"""The arm camera's depth in the scan: checked against the surface the fixed cameras see, and joined with it.

The arm camera is placed by the joint readings, which are off by a few mm and more (2026-12-03: 6 mm and 1.4 deg at the
median, drifting along the sweep), so its depth fused as read smears what the fixed cameras measured. Here:

- Reference is what the fixed cameras see, Frames the arm's pixels, errors() and equations() how the two lie to each
  other for given poses: level surfaces say height and tilt, upright faces x, y and turn. Finding the poses is
  armplace.line_up()'s work;
- judge() sorts the frames: one disagrees with the fixed cameras, agrees, or has nothing in view that says where it is
  sideways. Only those that agree are used: on 2026-12-03 the unchecked ones, even with 0.3 of the weight and only where
  no fixed camera sees, ran two objects into one and lost a third;
- fuse() makes a volume of the arm's depth alone and join() blends the two: a camera's value counts by how well it saw
  the surface, not by its number of frames.
"""
import copy
import numpy as np
import torch
import torch.nn.functional as Fn
from scipy import ndimage
from scipy.spatial import cKDTree

from . import depth as dp, surfaces as sf
from .armplace import LEAST
from .device import DEV

MAX_FRAMES = 400            # frames used, spread over the recording: more add time and no surface (the arm moves slowly)
LEVEL_COS, UP_COS = 0.94, 0.5   # a face this level says height; one this upright says x and y. Between: neither
BAND = (0.015, 0.045)       # upright faces between these heights: over the table's own roundings; higher up, leaning faces and rims mix
SAME_COS = 0.8              # a point belongs to a face that looks the same way
SIG = 0.003                 # one pixel's error (m), with what the fixed cameras themselves are off
PER_LEVEL, PER_UP = 200.0, 40.0     # neighbouring pixels share their error: so many of them count as one
OWN = np.r_[[0.002] * 3, np.radians([0.3] * 3)]     # what one frame may be off by on its own (m, rad)
OFF_LEVEL, OFF_UP, OFF_TILT = 0.0035, 0.005, 1.0    # a frame further off than this disagrees (m, m, deg): twice what good ones reach
WHOLE_UP = 0.003            # ... and the whole recording, when its upright faces are off by this at the median, and nothing but them says where it was
FAST_DPS = 30.0             # ... and so is one taken while a joint turned faster than this (as armfix)
OVER = (-0.03, 0.5)         # heights over the table (m) in which the arm's depth is joined
AGREE = 0.004               # two cameras further apart than this do not see the same surface: one of them is wrong (which: tied())
GOOD = 0.4                  # quality (cosine of the slant times distance to an edge) from which a camera sees well
NEAR_S = 1.0                # a colour picture's place is as good as the depth frame's this near in time
PLACE_CM2 = 2.0             # a place where they differ is told from this size on: a fingertip
MIN_VOTES = 3               # arm frames that must have measured a voxel
TALL_FROM = (0.15, 0.6)     # a frame measures an object's height from this far away (m): nearer it sees nothing, further it is coarse
TALL_FRAMES, TALL_MIN = 40, 5       # ... at most so many frames, the nearest that see that plane: more are slower, not surer; at least so many
TALL_ROUND = 0.05           # ... over the plane it stands on, read this far around it (m)
TALL_LEVEL = 0.0015         # ... whose top is level to this, and on which the frames agree to this (m): else it is no flat top
TALL_ERR = (0.0005, 0.015)  # what such a height can be off (m, and share of it: the depth's scale is no better known)
WEIGHT = 3.5                # what a voxel only the arm saw counts in the volume: above build.WEIGHT_MIN, or the mesh leaves it out

t32 = lambda x: torch.as_tensor(np.asarray(x), dtype=torch.float32, device=DEV)


def pool(d, k):
    """Depth (B, h, w) averaged over k x k pixels that all have depth and lie on one surface, else 0."""
    x = d[:, None]
    m = Fn.avg_pool2d(x, k)
    hi, lo = Fn.max_pool2d(x, k), -Fn.max_pool2d(-x, k)
    return torch.where((lo > 0) & (hi - lo < 0.02 * m + 0.004), m, torch.zeros_like(m))[:, 0]


def pool_K(K, k):
    """The camera matrix of a picture averaged over k x k pixels."""
    return np.array([[K[0, 0] / k, 0, (K[0, 2] + .5) / k - .5], [0, K[1, 1] / k, (K[1, 2] + .5) / k - .5], [0, 0, 1]])


class Reference:
    """What the fixed cameras see: the heights of level surfaces as a map over x y, and points on upright faces with the
    direction they look (x y). views: [(PinView, median depth)]; (V, N): their fused surface; box: x and y of the
    workspace (beyond it stand the tripods and the robot's own chassis)."""

    def __init__(self, V, N, views, voxel, box, seed=0):
        planes = sf.ransac_planes(V, N, np.random.default_rng(seed))
        k = sf.primary_support(planes, V)[0]
        self.ok = k is not None
        if not self.ok:
            return
        n, d, _ = planes[k]
        self.n, self.d, self.voxel = t32(n), float(d), voxel
        V, N = V[N @ n > LEVEL_COS], N[N @ n > LEVEL_COS]
        ij = np.round(V[:, :2] / voxel).astype(int)
        self.lo = ij.min(0)
        shape = ij.max(0) - self.lo + 1
        i = np.ravel_multi_index((ij - self.lo).T, shape)
        cnt = np.bincount(i, minlength=shape.prod())
        H = np.where(cnt, np.bincount(i, V[:, 2], shape.prod()) / np.maximum(cnt, 1), np.nan).reshape(shape)
        self.H = t32(H)
        E = []
        for view, med in views:
            v, u = np.nonzero(med > 0)
            P = view.backproject(u, v, med[v, u])
            h = P @ n + d
            Y = t32(P[(h > BAND[0]) & (h < BAND[1]) & (P[:, 0] > box[0][0]) & (P[:, 0] < box[0][1]) & (P[:, 1] > box[1][0]) &
                        (P[:, 1] < box[1][1])][:, :2])
            for y in Y.split(4000):                         # the line through each point's neighbours within 10 mm
                W = (torch.cdist(y, Y) < 0.010).float()
                c = W.sum(1).clamp(min=1)[:, None]
                m = W @ Y / c
                a, ab = (W @ Y ** 2 / c - m ** 2).T, (W @ (Y[:, :1] * Y[:, 1:]) / c)[:, 0] - m[:, 0] * m[:, 1]
                lam, vec = torch.linalg.eigh(torch.stack([a[0], ab, ab, a[1]], -1).reshape(-1, 2, 2).double().cpu())
                lam, e = lam.to(DEV), vec[:, :, 0].float().to(DEV)
                e = e * torch.sign(((t32(view.C[:2]) - m) * e).sum(1, keepdim=True))
                on = y - ((y - m) * e).sum(1, keepdim=True) * e
                E.append(torch.cat([on, e], 1)[(c[:, 0] >= 8) & (lam[:, 0] < 0.12 * lam[:, 1])])
        self.E = torch.cat(E)
        self.E = self.E[::len(self.E) // 5000 + 1]

    def height(self, X):
        """(height of the level surface over the points X (m, 3) along z, whether there is an even one)."""
        g = X[:, :2] / self.voxel - t32(self.lo)
        i = torch.floor(g).long()
        s = torch.tensor(self.H.shape, device=DEV)
        ok = ((i >= 0) & (i < s - 1)).all(1)
        i, f = i.clamp(min=0).minimum(s - 2), g - i
        c = torch.stack([self.H[i[:, 0] + a, i[:, 1] + b] for a in (0, 1) for b in (0, 1)], 1)
        w = torch.stack([(f[:, 0] if a else 1 - f[:, 0]) * (f[:, 1] if b else 1 - f[:, 1]) for a in (0, 1) for b in (0, 1)], 1)
        return (c * w).sum(1), ok & (c.max(1).values - c.min(1).values < 0.003)      # False too where one is missing


class Frames:
    """The arm's frames as pixels: frame f, ray (x, y, 1), depth z, camera normal, side (upright, else level), and how
    many pixels of the picture each stands for. place(q): base <- depth camera (n, 4, 4) for readings q."""

    def __init__(self, d, K, q, t, rec, place, n):
        self.q, self.t, self.rec, self.place = np.asarray(q, float), np.asarray(t, float), np.asarray(rec), place
        T = place(self.q)
        out = []
        for s in range(0, len(d), 50):
            x = pool(d[s:s + 50], 2)
            N = dp.normals_cam(x, pool_K(K, 2))[0]
            c = torch.einsum("bhwi,bi->bhw", N, torch.einsum("bji,j->bi", t32(T[s:s + 50, :3, :3]), t32(n)))
            for side, m, most in ((False, c > 0.9, 800), (True, (c.abs() < UP_COS + .1) & (N[..., 2] != 0), 300)):
                f, v, u = torch.nonzero(m, as_tuple=True)
                cnt = torch.bincount(f, minlength=len(x))
                at = torch.arange(len(f), device=DEV) - (cnt.cumsum(0) - cnt)[f]
                step = (cnt / most).clamp(min=1)[f]
                k = torch.floor(at / step) != torch.floor((at - 1) / step)
                f, v, u = f[k], v[k], u[k]
                Kp = pool_K(K, 2)
                out.append(torch.cat([torch.stack([f + s, (u - Kp[0, 2]) / Kp[0, 0], (v - Kp[1, 2]) / Kp[1, 1], x[f, v, u],
                                                   step[k], torch.full_like(step[k], side)], 1), N[f, v, u]], 1))
        P = torch.cat(out).float()
        self.f, self.xy, self.z, self.many, self.side, self.N = P[:, 0].long(), P[:, 1:3], P[:, 3], P[:, 4], P[:, 5] > 0, P[:, 6:9]
        self.r2 = (self.xy ** 2).sum(1, keepdim=True)

    def world(self, T, lens):
        """(points, normals, d point / d (focal length, distortion)) in the base frame from the poses T."""
        R, t = t32(T[:, :3, :3])[self.f], t32(T[:, :3, 3])[self.f]
        turn = lambda v: torch.einsum("nij,nj->ni", R, v)
        wide = lambda s: turn(torch.cat([self.xy * s, torch.zeros_like(self.z[:, None])], 1)) * self.z[:, None]
        ray = torch.cat([self.xy * (1 + lens[0] + lens[1] * self.r2), torch.ones_like(self.z[:, None])], 1)
        return turn(ray) * self.z[:, None] + t, turn(self.N), torch.stack([wide(1.0), wide(self.r2)], -1)


def nearest(X, E, far, block=None):
    """Index of the nearest of E for each X (rows: place, direction; the directions must agree), and the distance."""
    out = []
    k = E.shape[1] // 2
    for s in range(0, len(X), 8000):
        x = X[s:s + 8000]
        D = torch.cdist(x[:, :k], E[:, :k])
        D[x[:, k:] @ E[:, k:].T < SAME_COS] = far * 9
        if block is not None:
            D[block(s, s + 8000)] = far * 9
        out.append(D.min(1))
    return torch.cat([o.indices for o in out]), torch.cat([o.values for o in out])


def errors(fr, ref, T, lens, scale):
    """Every pixel's distance r to the reference along its direction n: (pixels, r, n, points, d r / d lens, weight)."""
    X, N, L = fr.world(T, lens)
    H, ok = ref.height(X)
    n, r = ref.n.expand_as(X).clone(), (X[:, 2] - H) * ref.n[2]
    ok &= ~fr.side & (N @ ref.n > LEVEL_COS - .04)
    h = X @ ref.n + ref.d
    s = torch.nonzero(fr.side & (h > BAND[0]) & (h < BAND[1]))[:, 0]
    if len(s) and len(ref.E):
        e = Fn.normalize(N[s, :2], dim=1)
        k, far = nearest(torch.cat([X[s, :2], e], 1), ref.E, scale)
        n[s] = torch.cat([ref.E[k, 2:], torch.zeros_like(far[:, None])], 1)
        r[s] = ((X[s, :2] - ref.E[k, :2]) * ref.E[k, 2:]).sum(1)
        ok[s] = far < 1.2 * max(scale, 0.012)
    i = torch.nonzero(ok & (r.abs() < scale))[:, 0]
    r, n, X = r[i], n[i], X[i]
    w = (1 - (r / scale) ** 2) ** 2 * fr.many[i] / torch.where(fr.side[i], PER_UP, PER_LEVEL) / SIG ** 2
    return i, r, n, X, torch.einsum("ni,nik->nk", n, L[i]), w


def twist_row(X, n, c):
    return torch.cat([n, torch.linalg.cross(X - c, n)], 1)


def equations(fr, ref, T, lens, scale, c):
    """Per frame the normal equations of its move about c and the lens numbers: (H (n, 8, 8), g (n, 8))."""
    i, r, n, X, L, w = errors(fr, ref, T, lens, scale)
    J = torch.cat([twist_row(X, n, t32(c)), L], 1).double()
    H, g = torch.zeros(len(T), 64, device=DEV, dtype=torch.double), torch.zeros(len(T), 8, device=DEV, dtype=torch.double)
    H.index_add_(0, fr.f[i], (J[:, :, None] * (J * w[:, None])[:, None]).reshape(-1, 64))
    g.index_add_(0, fr.f[i], J * (w * r)[:, None])
    H, g = H.reshape(-1, 8, 8).cpu().numpy(), g.cpu().numpy()
    D = np.diag(np.r_[OWN, 0, 0] ** 2)
    G = np.linalg.solve(np.eye(8) + H @ D, np.concatenate([H, g[..., None]], 2))       # a frame's own error counted in
    return G[..., :8], G[..., 8]


def off(fr, ref, T, lens, scale=0.03):
    """Per frame: the median signed level error, the median absolute upright error (m; nan without 15 pixels)."""
    i, r, *_ = errors(fr, ref, T, lens, scale)
    f, r, side = fr.f[i].cpu().numpy(), r.cpu().numpy(), fr.side[i].cpu().numpy()
    out = np.full((len(T), 2), np.nan)
    for s, v in ((0, r[~side]), (1, np.abs(r[side]))):
        g = f[side == bool(s)]
        o = np.argsort(g, kind="stable")
        for j, x in zip(*np.unique(g[o], return_index=True)):
            m = np.searchsorted(g[o], j, "right")
            if m - x >= 15:
                out[j, s] = np.median(v[o[x:m]])
    return out


def tied(line):
    """Whether the arm camera's own pictures say where it stood (line_up() tied them to every fixed camera's picture: one alone
    agrees with itself also where it stands wrong). Then a
    surface that it sees elsewhere than the fixed cameras is their error and not its place: from a metre away their time of
    flight reads paper some mm and plastic up to 15 mm too far, and a wide-mode pixel is 4 mm; its structured light from
    0.3 m has neither. Without ties its place comes from their surfaces alone, and what disagrees may be the place."""
    return min(line.get("scores", {}).get("tied_to", {}).values(), default=0) >= LEAST


def judge(fr, ref, T, line):
    """(which frames do not disagree, which of them are checked sideways too and so may be used, summary) at the poses T that line_up() found."""
    e = off(fr, ref, T, line["lens"])
    H, g = equations(fr, ref, T, line["lens"], 0.03, T[:, :3, 3].mean(0))
    left = np.linalg.solve(H[:, :6, :6] + np.diag([1e4] * 3 + [1e2] * 3), g[:, :6, None])[:, 3:5, 0]      # its own remaining tilt
    fast = np.zeros(len(T), bool)
    for r in np.unique(fr.rec):
        j = np.flatnonzero(fr.rec == r)
        if len(j) > 2:
            fast[j] = np.degrees(np.abs(np.gradient(fr.q[j], fr.t[j], axis=0)).max(1)) > FAST_DPS
    blind = np.isnan(e[:, 0])                               # sees no level surface the fixed cameras see: not even its height is known
    wrong = (np.abs(e[:, 0]) > OFF_LEVEL) | (e[:, 1] > OFF_UP) | (np.degrees(np.linalg.norm(left, axis=1)) > OFF_TILT)
    good = ~(fast | blind | wrong)
    mm = lambda v: None if np.isnan(v).all() else round(1000 * float(np.nanmedian(np.abs(v))), 1)
    s = dict(frames=len(T), used=int((good & line["checked"]).sum()), unchecked=int((good & ~line["checked"]).sum()), too_fast=int(fast.sum()),
             nothing_seen=int((blind & ~fast).sum()), disagree=int((wrong & ~fast).sum()), level_mm=mm(e[:, 0]), upright_mm=mm(e[:, 1]))
    if s["upright_mm"] is not None and s["upright_mm"] > 1000 * WHOLE_UP and not tied(line):
        s["why"] = f"its upright faces stay {s['upright_mm']} mm off the fixed cameras'"
    elif s["used"] < MIN_VOTES:
        s["why"] = f"only {s['used']} of {len(T)} frames agree with the fixed cameras, {s['unchecked']} have nothing to check them with"
    return good, good & line["checked"], s


def keep(d, K, T, lens):
    """[(world -> camera (4, 4), depth picture (h, w))] of the lined-up frames and their K: what height() reads."""
    x = pinhole(d, K, lens).cpu().numpy() if len(d) else []
    return np.asarray(K, float), [(np.linalg.inv(t), p) for t, p in zip(T, x)]


def height(kept, T, a, b, yaw, cx, cy, others):
    """(height, how far it can be off) (m) of a box with half edges a, b at cx, cy, turned by yaw in the frame T (base <-
    plane it stands on, z up), or None. Each frame measures its top over the plane seen around it in the same picture, so
    neither the arm's pose nor the fixed cameras' plane is in it. Lengths are not read: where an object ends in a picture
    is known to some mm only (pixels on both sides of an edge measure nothing). others: the neighbours' points (base)."""
    K, frames = kept
    R = np.eye(4)
    R[:2, :2], R[:2, 3] = [[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]], (cx, cy)
    T, half, near, got = T @ R, np.array([a, b]), [], []
    box = np.array([[x, y, 0.0, 1.0] for x in (-1, 1) for y in (-1, 1)]) * [a + TALL_ROUND, b + TALL_ROUND, 1, 1]
    oth = [P for P in others if len(P)]
    oth = cKDTree((np.concatenate(oth)[::4] - T[:3, 3]) @ T[:3, :3]) if oth else None
    for Tcb, x in frames:
        M = Tcb @ T
        if TALL_FROM[0] < M[2, 3] < TALL_FROM[1]:
            near.append((M[2, 3], len(near), M, x))
    looked = 0
    for _, _, M, x in sorted(near):
        c = box @ M[:3].T
        uv = c[:, :2] / np.maximum(c[:, 2:], 0.05) * [K[0, 0], K[1, 1]] + K[:2, 2]
        (u0, v0), (u1, v1) = np.maximum(uv.min(0), 0).astype(int), np.maximum(uv.max(0), 0).astype(int)
        v, u = np.nonzero(x[v0:v1:2, u0:u1:2])
        v, u = v0 + 2 * v, u0 + 2 * u
        z = x[v, u].astype(float)
        q = (np.stack([(u - K[0, 2]) / K[0, 0] * z, (v - K[1, 2]) / K[1, 1] * z, z], 1) - M[:3, 3]) @ M[:3, :3]
        out = (np.abs(q[:, :2]) - half).max(1)
        flat = (out > 0.01) & (out < TALL_ROUND) & (np.abs(q[:, 2]) < 0.012)
        top = (out < -min(0.012, half.min() / 2)) & (q[:, 2] > 0.004)
        if flat.sum() < 100 or top.sum() < 20 or (np.ptp(q[flat, :2], axis=0) < 2 * half).any():
            continue
        looked += 1
        if looked > TALL_FRAMES:
            break
        if oth is not None and np.median(oth.query(q[top][::5])[0]) < 0.004:
            continue                                        # something lies on it
        A, h, w = np.c_[q[:, :2], np.ones(len(q))], q[:, 2], np.ones(flat.sum())
        for _ in range(6):                                  # the plane, what lies on it left out
            s = np.linalg.lstsq(A[flat] * w[:, None], h[flat] * w, rcond=None)[0]
            w = np.sqrt(np.clip(1 - ((h[flat] - A[flat] @ s) / 0.006) ** 2, 0, None)) + 1e-6
        h = (h - A @ s)[top]
        if np.ptp(np.quantile(h, (0.16, 0.84))) < 2 * TALL_LEVEL:
            got.append(np.median(h))
    if len(got) < TALL_MIN or np.ptp(np.quantile(got, (0.16, 0.84))) > 2 * TALL_LEVEL:
        return None
    h = float(np.median(got))
    return h, float(np.hypot(TALL_ERR[0], TALL_ERR[1] * h)), len(got)


def pinhole(d, K, lens):
    """Depth pictures (n, h, w) as a camera without the lens numbers sees them (nearest pixel)."""
    h, w = d.shape[1:]
    v, u = torch.meshgrid(torch.arange(h, device=DEV).float(), torch.arange(w, device=DEV).float(), indexing="ij")
    X, Y = (u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1]
    s = torch.ones_like(X)
    for _ in range(4):
        s = 1 / (1 + lens[0] + lens[1] * (X ** 2 + Y ** 2) * s ** 2)
    u, v = torch.round(X * s * K[0, 0] + K[0, 2]).long(), torch.round(Y * s * K[1, 1] + K[1, 2]).long()
    ok = (u >= 0) & (u < w) & (v >= 0) & (v < h)
    return d[:, v.clamp(0, h - 1), u.clamp(0, w - 1)] * ok


def part(tsdf, at):
    """An empty volume of the voxels at of tsdf."""
    v = copy.copy(tsdf)
    v.X, v._view = tsdf.X[at], None
    v.tsdf, v.w, v.seen = (torch.full((len(v.X),), x, device=DEV) for x in (1.0, 0.0, 0.0))
    return v


def fuse(tsdf, ref, d, K, T, lens):
    """(voxels over the table, volume of the arm's depth alone): d (n, h, w) at the poses T (base <- camera)."""
    h = tsdf.X @ ref.n + ref.d
    at = torch.nonzero((h > OVER[0]) & (h < OVER[1]))[:, 0]
    v = part(tsdf, at)
    for s in range(0, len(d), 50):
        x = pinhole(d[s:s + 50], K, lens)
        for a, b, M in zip(x, dp.weights(x, K), T[s:s + 50]):
            v.integrate(a, b, K, np.linalg.inv(M))
    return at, v


def join(tsdf, at, arm, views, lead=False):
    """Blend the arm's volume into the fixed cameras' tsdf, voxel by voxel. A camera's say is its quality squared, and
    falls off behind the surface it saw, where it only guesses. Where both saw a surface well and differ by more than
    AGREE the fixed cameras' stays, or the arm's if it leads (tied()). Returns the summary, with such places."""
    fixed, q_f = part(tsdf, at), torch.zeros(len(at), device=DEV)
    for view, med in views:                                 # one measurement each: the quality of its median depth there
        one, m = part(tsdf, at), t32(med)[None]
        one.integrate(m[0], dp.weights(m, view.K)[0], view.K, view.T)
        q_f = torch.maximum(q_f, one.w)
    fixed.tsdf, fixed.w = tsdf.tsdf[at], tsdf.w[at]
    q_a = arm.w / arm.seen.clamp(min=1)
    has, none = arm.seen >= MIN_VOTES, fixed.w < WEIGHT
    front = lambda v: ((v + 1) / 0.75).clamp(0, 1)          # 1 down to a quarter of the band behind the surface, 0 at its end
    s_f, s_a = q_f ** 2 * front(fixed.tsdf), q_a ** 2 * front(arm.tsdf)
    gap = (arm.tsdf - fixed.tsdf) * tsdf.trunc
    differ = has & ~none & (gap.abs() > AGREE) & (front(fixed.tsdf) > 0.5) & (front(arm.tsdf) > 0.5)
    t = s_a / (s_a + s_f).clamp(min=1e-9)
    wins = (q_a > q_f) | (q_a >= GOOD) if lead else (q_a > q_f) & (q_f < GOOD)
    t = torch.where(differ, wins.float(), t)
    t = torch.where(none, 1.0, t) * has
    tsdf.tsdf[at] = fixed.tsdf + t * (arm.tsdf - fixed.tsdf)
    tsdf.w[at] = torch.where(has & none, fixed.w.clamp(min=WEIGHT), fixed.w)
    both = differ & (q_f >= GOOD) & (q_a >= GOOD) & (fixed.tsdf.abs() < 0.25) & \
        (gap.abs() < 0.7 * tsdf.trunc)                      # further than that the band does not measure: one sees nothing there
    return dict(new_cm2=round(area(tsdf, arm.tsdf.abs()[has & none])), places=places(tsdf, arm.X[both], gap[both]))


def area(tsdf, dist):
    """cm2 of surface that the voxels within a quarter of the band on either side of it stand for."""
    return int((dist < 0.25).sum()) * tsdf.voxel ** 3 / (0.5 * tsdf.trunc) * 1e4


def places(tsdf, X, gap):
    """Where both see a surface well and differ: [dict(at, mm: how much deeper the arm sees it, cm2)]."""
    if not len(X):
        return []
    i = np.round((X.cpu().numpy() - tsdf.lo) / tsdf.voxel).astype(int)
    i -= i.min(0)
    G = np.zeros(i.max(0) + 1, bool)
    G[tuple(i.T)] = True
    k = ndimage.label(G, np.ones((3, 3, 3)))[0][tuple(i.T)]
    out = []
    for j in np.unique(k):
        m = torch.as_tensor(k == j, device=DEV)
        cm2 = area(tsdf, torch.zeros(int(m.sum())))
        if cm2 >= PLACE_CM2:
            out.append(dict(at=X[m].mean(0).cpu().double().numpy().round(3).tolist(), mm=round(1000 * float(gap[m].median()), 1), cm2=round(cm2, 1)))
    return sorted(out, key=lambda p: -p["cm2"])
