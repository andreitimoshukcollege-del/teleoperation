"""Where the arm camera stood at any time of a sweep, in the robot's base frame.

The joint readings place it some degrees and cm wrong. true place(t) = C(t) x the joints' place(t), after one correction
of base and shoulder for all. C is a small movement about the point c (its shift, its turn; base axes), free at every
picture used and every few seconds where there is none, and straight in between, so any time can be asked, for any camera
on the arm. One robust least squares finds it from

- points seen by three pictures and more, which hold the pictures to each other;
- points shared with the fixed cameras, whose places are known;
- points near the table's plane, which lie in it;
- the arm's depth against the fixed cameras' surface, handed in as equations (armdepth.equations) with two unknowns of
  its own, that camera's focal length and distortion;
- the joints: between neighbours C changes little.

Everything a picture needs runs on the GPU. Same input, same result: the work is bounded by counts, never by a clock.
Poses named T are camera <- base, W are base <- camera.
"""
import cv2
import numpy as np
import torch
import torch.nn.functional as Fn

from . import raster, robotmask
from .device import DEV
from .geom import inv

MOST = 200                      # pictures in the solve
STEP_DEG, STEP_M = 0.7, 0.0035  # one is taken when the camera turned or moved this far since the last one (further when they are too many)
REST = 25                       # ... and one of so many while it stands
NODE_S = 4.0                    # C is free this often where there are only depth frames
POINTS = 1200                   # points looked for in a picture
SIGMAS = 1.6 * 2 ** (np.arange(8) / 2)
OVERLAP, LOOK_DEG = 0.3, 50.0   # pictures are matched when their table patches share this much, seen from directions no further apart
NEAREST, EVERY = 10, 4          # ... each with its nearest ones and every so many-th of the others
GUIDE_PX = 140                  # a match lies this close to where the table would show it
AROUND_PX, SAME_PX, FRIENDS = 80, 4.0, 3    # ... and so many matches around it are off by the same
TIES = ((180, 25.0), (60, 12.0), (40, 6.0), (40, 3.0))  # points shared with the fixed cameras, round by round: searched this far; off by the same
TIE_NEXT, TIE_LEAST = 4, 5     # ... as this many others in the picture and the next ones
FIXED_M, FIXED_MOST = 0.002, 15.0   # the fixed cameras put such a point right to this; those of one picture count as at most so many
PLANE_M = 0.0015                # a point of the table lies this close to its plane
FAR_M, AWAY_M, NEAR_M = 1.0, 3.0, 0.03      # the table is no further than this; what is not on it starts this far off; nothing is nearer
STAGES = ((30.0, 90.0, 0.03), (8.0, 25.0, 0.02), (3.0, 8.0, 0.012)), ((3.0, 8.0, 0.012), (1.0, 3.0, 0.008)), ((1.0, 3.0, 0.006), (0.7, None, 0.006))
DEPTH_M = 0.012                 # robust scale of the depth's equations in the solve
DRIFT = np.r_[[0.00115] * 3, np.radians([0.19] * 3)]    # C changes by this over one STEP of movement
LOOSE = np.r_[[0.04] * 3, np.radians([6.0] * 3)]        # ... and is no larger than about this
LENS = np.r_[0.01, 0.03]        # the depth camera's focal length and distortion are right to this
PRIOR = np.r_[np.radians([5.0, 5.0]), LENS]
MAX_DEG = 8.0                   # joints further off need a calibration, not a correction
SURE_M, SURE_DEG = 0.0015, 0.5  # a depth frame is checked when x, y and turn are known to this (one sigma)
LEAST = 4                       # pictures with shared points it takes without the depth
SPREAD = 1.0
APART_LEAST = 40                # so many shared points tell where a fixed camera puts things
APART_M, APART_DEG = 0.010, 1.5     # fixed cameras further apart than this contradict each other

t64 = lambda x: torch.as_tensor(np.asarray(x), dtype=torch.float64, device=DEV)


# ------------------------------------------------------------------------------------------------------------ movements

def skew(v):
    o = torch.zeros_like(v[:, 0])
    return torch.stack([o, -v[:, 2], v[:, 1], v[:, 2], o, -v[:, 0], -v[:, 1], v[:, 0], o], 1).view(-1, 3, 3)


def moves(x, c):
    """The movements x (n, 6: shift of the point c, turn) as matrices."""
    M = torch.eye(4, dtype=x.dtype, device=x.device).repeat(len(x), 1, 1)
    a = x[:, 3:].norm(dim=1)[:, None, None].clamp(min=1e-12)
    S = skew(x[:, 3:])
    M[:, :3, :3] += torch.sin(a) / a * S + (1 - torch.cos(a)) / a ** 2 * S @ S
    M[:, :3, 3] = c + x[:, :3] - M[:, :3, :3] @ c
    return M


def back(W):
    """The inverse of the rigid matrices W."""
    T = W.clone()
    T[:, :3, :3] = W[:, :3, :3].mT
    T[:, :3, 3] = -torch.einsum("nij,nj->ni", T[:, :3, :3], W[:, :3, 3])
    return T


def turned(W):
    """(turn in deg, shift in m) from each pose of W to the next."""
    c = (np.einsum("nij,nij->n", W[1:, :3, :3], W[:-1, :3, :3]) - 1) / 2
    return np.degrees(np.arccos(np.clip(c, -1, 1))), np.linalg.norm(np.diff(W[:, :3, 3], axis=0), axis=1)


def on_plane(W, K, uv, plane):
    """Where the rays of the pixels uv (n, k, 2) of the poses W meet the plane, at most FAR_M away: (points, which do)."""
    n, d = plane
    r = Fn.normalize(torch.cat([(uv - K[:2, 2]) / K[[0, 1], [0, 1]], torch.ones_like(uv[..., :1])], -1), dim=-1) @ W[:, :3, :3].mT
    C = W[:, None, :3, 3]
    q = r @ n
    s = torch.where(q < -1e-3, -(C @ n + d) / q.clamp(max=-1e-3), torch.full_like(q, FAR_M))
    return C + r * s.clamp(0, FAR_M)[..., None], s < FAR_M


def project(T, K, X):
    """(pixels, depth) of the points X (n, k, 3) from the poses T."""
    q = X @ T[:, :3, :3].mT + T[:, None, :3, 3]
    return q[..., :2] / q[..., 2:].clamp(min=1e-6) * K[[0, 1], [0, 1]] + K[:2, 2], q[..., 2]


# ------------------------------------------------------------------------------------------------------ points, matches

def blur(x, s):
    k = torch.arange(-int(3 * s + 1), int(3 * s + 1) + 1, device=x.device, dtype=x.dtype)
    k = torch.exp(-k ** 2 / 2 / s ** 2)
    k, r = k / k.sum(), len(k) // 2
    x = Fn.conv2d(Fn.pad(x, (r, r, 0, 0), "replicate"), k[None, None, None])
    return Fn.conv2d(Fn.pad(x, (0, 0, r, r), "replicate"), k[None, None, :, None])


def features(img, ok, roll):
    """SIFT's points and descriptors of pictures (n, h, w, 3) inside ok (n, h, w), the descriptors turned by roll (rad,
    one a picture: the joints know it well enough): (pixels (n, POINTS, 2), descriptors (n, POINTS, 128), which are any)."""
    P, D, G = [], [], []
    for im, o, a in zip(img.split(8), ok.split(8), roll.float().split(8)):
        g = (im.float() @ im.new_tensor([0.299, 0.587, 0.114], dtype=torch.float32))[:, None]
        o = o[:, None].float()
        m = blur(o, 12) + 1e-3                              # even light: each spot against its surroundings
        mean = blur(g * o, 12) / m
        g = (g - mean) * o / (blur((g - mean) ** 2 * o, 12) / m + 16).sqrt()
        L = torch.cat([blur(g, float(s)) for s in SIGMAS], 1)
        d = L[:, 1:] - L[:, :-1]
        e = d.abs()
        top = (e == Fn.max_pool3d(e[:, None], 3, 1, 1)[:, 0]) & (e > 0.02) & (-Fn.max_pool2d(-o, 13, 1, 6) > 0)
        top[:, [0, -1]] = False
        top[:, :, [0, -1]] = False; top[..., [0, -1]] = False
        B, S, h, w = d.shape
        v, i = torch.where(top, e, torch.zeros_like(e)).view(B, -1).topk(POINTS, 1)
        b, s, y, x = torch.arange(B, device=DEV)[:, None], i // (h * w), i // w % h, i % w
        at = lambda dy, dx: d[b, s, (y + dy).clamp(0, h - 1), (x + dx).clamp(0, w - 1)]
        gx, gy, c0 = (at(0, 1) - at(0, -1)) / 2, (at(1, 0) - at(-1, 0)) / 2, at(0, 0)
        xx, yy, xy = at(0, 1) + at(0, -1) - 2 * c0, at(1, 0) + at(-1, 0) - 2 * c0, (at(1, 1) + at(-1, -1) - at(1, -1) - at(-1, 1)) / 4
        det = xx * yy - xy ** 2
        good = (v > 0) & (det > 0) & ((xx + yy) ** 2 < 12 * det)       # no point on a straight edge
        det = torch.where(good, det, torch.ones_like(det))
        p = torch.stack([x - (yy * gx - xy * gy) / det, y - (xx * gy - xy * gx) / det], -1)
        good &= (p - torch.stack([x, y], -1)).abs().amax(-1) < 1
        # gradients on a 16 x 16 grid of 12 sigma, in 4 x 4 cells of 8 directions
        sig = torch.as_tensor(SIGMAS, device=DEV, dtype=torch.float32)[s]
        r = (torch.arange(16, device=DEV) - 7.5) * 0.75
        cs, sn = torch.cos(a)[:, None, None, None], torch.sin(a)[:, None, None, None]
        u, t = r[None, None, None, :] * sig[..., None, None], r[None, None, :, None] * sig[..., None, None]
        gx, gy = p[..., 0, None, None] + cs * u - sn * t, p[..., 1, None, None] + sn * u + cs * t
        dx, dy = Fn.pad(L[:, :, :, 2:] - L[:, :, :, :-2], (1, 1)), Fn.pad(L[:, :, 2:] - L[:, :, :-2], (0, 0, 1, 1))
        xi, yi = gx.round().long().clamp(0, w - 1), gy.round().long().clamp(0, h - 1)
        k = b[..., None, None], s[..., None, None], yi, xi
        dx, dy = dx[k], dy[k]
        dx, dy = cs * dx + sn * dy, -sn * dx + cs * dy
        mag = (dx ** 2 + dy ** 2).sqrt() * torch.exp(-(r[None] ** 2 + r[:, None] ** 2) / 72)
        q = torch.atan2(dy, dx) * 4 / np.pi % 8
        cell = (1 - ((torch.arange(16, device=DEV)[:, None] + 0.5) / 4 - 0.5 - torch.arange(4, device=DEV)).abs()).clamp(min=0)
        H = []
        for o8 in range(8):
            f = (1 - ((q - o8 + 4) % 8 - 4).abs()).clamp(min=0) * mag
            H.append(torch.einsum("bnyx,yi,xj->bnij", f, cell, cell))
        H = Fn.normalize(torch.stack(H, -1).flatten(2), dim=-1).clamp(max=0.2)
        P.append(p.double()); D.append((H / H.sum(-1, keepdim=True).clamp(min=1e-9)).sqrt() * good[..., None]); G.append(good)
    return torch.cat(P), torch.cat(D), torch.cat(G)


def match(fa, fb, at, radius, ratio=0.8):
    """Matches (which (n, k), index in b) of the points fa with fb, picture by picture: the best descriptor within radius
    px of the expected places at, clearly better than the next one elsewhere."""
    S = fa[1] @ fb[1].mT
    S = S.masked_fill((torch.cdist(at.float(), fb[0].float()) > radius) | ~fb[2][:, None] | ~fa[2][..., None], -1)
    s1, j = S.max(2)
    best = S.max(1).indices.gather(1, j) == torch.arange(S.shape[1], device=DEV)
    pj = fb[0].float().gather(1, j[..., None].expand(-1, -1, 2))
    s2 = S.masked_fill(torch.cdist(pj, fb[0].float()) < 4, -1).amax(2)
    gap = lambda s: (2 - 2 * s.clamp(-1, 1)).sqrt()
    return (s1 > 0.6) & best & (gap(s1) < ratio * gap(s2)), j


def link(F, W, K, wh, plane, old=None):
    """The matches (point a, point b), counted through all pictures, between pictures that see the same patch of the table;
    each has FRIENDS around it that are off the table's guess by the same few pixels."""
    n, N = F[0].shape[:2]
    T = back(W)
    g = torch.stack(torch.meshgrid(torch.linspace(0, wh[0] - 1, 9), torch.linspace(0, wh[1] - 1, 6), indexing="xy"), -1).view(-1, 2)
    P, hit = on_plane(W, K, g.to(W).expand(n, -1, 2), plane)
    q = torch.einsum("bij,akj->abki", T[:, :3, :3], P) + T[None, :, None, :3, 3]
    uv = q[..., :2] / q[..., 2:].clamp(min=NEAR_M) * K[[0, 1], [0, 1]] + K[:2, 2]
    S = (hit[:, None] & (q[..., 2] > NEAR_M) & (uv >= 0).all(-1) & (uv < t64(wh)).all(-1)).double().mean(-1)
    S = torch.minimum(S, S.T) * (W[:, :3, 2] @ W[:, :3, 2].T > np.cos(np.radians(LOOK_DEG))) * (1 - torch.eye(n, device=DEV))
    rank = torch.argsort(torch.argsort(-S, dim=1, stable=True), dim=1)
    ok = (S > OVERLAP) & ((rank < NEAREST) | (rank % EVERY == 0))
    a, b = torch.nonzero(torch.triu(ok | ok.T, 1), as_tuple=True)
    if old is not None:                                     # the first `old` pictures against the others alone
        a, b = a[(a < old) & (b >= old)], b[(a < old) & (b >= old)]
    out = []
    for i, j in zip(a.split(16), b.split(16)):
        at, z = project(T[j], K, on_plane(W[i], K, F[0][i], plane)[0])
        m, k = match([f[i] for f in F], [f[j] for f in F], torch.where(z[..., None] > NEAR_M, at, 1e6), GUIDE_PX)
        off = (F[0][j].gather(1, k[..., None].expand(-1, -1, 2)) - at).float()
        near = (torch.cdist(F[0][i].float(), F[0][i].float()) < AROUND_PX) & (torch.cdist(off, off) < SAME_PX) & m[:, None]
        m &= near.sum(2) > FRIENDS
        r, s = torch.nonzero(m, as_tuple=True)
        out.append(torch.stack([i[r] * N + s, j[r] * N + k[r, s]]))
    return torch.cat(out, 1) if out else torch.zeros(2, 0, dtype=torch.long, device=DEV)


def tracks(F, E, least=3):
    """The sightings (picture, point, pixel) of the points that at least `least` pictures show, from the matches E; a point
    found twice in one picture is none. Then the point of every feature, -1 for none."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    n, N = F[0].shape[:2]
    a, b = E.cpu().numpy()
    lab = torch.as_tensor(connected_components(coo_matrix((np.ones(len(a), np.int8), (a, b)), (n * N, n * N)), directed=False)[1], device=DEV).long()
    use = torch.nonzero(torch.bincount(lab)[lab] >= least)[:, 0]
    twice = torch.unique(lab[use] * n + use // N, return_counts=True)
    bad = torch.zeros(int(lab.max()) + 1, dtype=torch.bool, device=DEV)
    bad[twice[0][twice[1] > 1] // n] = True
    use = use[~bad[lab[use]]]
    j = torch.unique(lab[use], return_inverse=True)[1]
    point = torch.full((n * N,), -1, device=DEV)
    point[use] = j
    return use // N, j, F[0].view(-1, 2)[use], point


def draw(plate, W, K, wh):
    """A fixed camera's picture over its own depth (armfix.Plate), seen from the poses W: (pictures, where drawn, depth)."""
    p = plate.p
    V = t64(plate.V)
    uv, _ = project(t64(p["T"])[None], t64(p["K"]), V[None])
    z, _, uv = raster.render(plate.V, plate.F, back(W).cpu().numpy(), K.cpu().numpy(), *wh, attrs=uv[0].cpu().numpy())
    g = (uv + 0.5) / uv.new_tensor([p["w"], p["h"]]) * 2 - 1
    pic = lambda a: torch.as_tensor(np.asarray(a), device=DEV).float().view(1, p["h"], p["w"], -1).permute(0, 3, 1, 2).expand(len(W), -1, -1, -1)
    im = Fn.grid_sample(pic(p["img"]), g, align_corners=False).permute(0, 2, 3, 1)
    return im, (z > 0) & (Fn.grid_sample(pic(p["valid"]), g, align_corners=False)[:, 0] > 0.99), z


def tie(F, W, K, wh, roll, plates, radius, same_px):
    """Points shared with the fixed cameras: (picture, pixel, base-frame point, fixed camera). The match is off by the same
    few pixels as many more of its own picture and the next ones than chance would give."""
    out = []
    for c, plate in enumerate(plates):
        if plate.z is None:
            continue
        got = []
        for i in torch.arange(len(W), device=DEV).split(16):
            im, ok, z = draw(plate, W[i], K, wh)
            f = features(im, ok, roll[i])
            m, k = match([x[i] for x in F], f, F[0][i], radius)
            r, s = torch.nonzero(m, as_tuple=True)
            at = f[0][r, k[r, s]]
            zz = z[r, at[:, 1].round().long(), at[:, 0].round().long()].double()
            X = torch.cat([(at - K[:2, 2]) / K[[0, 1], [0, 1]] * zz[:, None], zz[:, None]], 1)
            X = torch.einsum("nij,nj->ni", W[i[r], :3, :3], X) + W[i[r], :3, 3]
            got.append((torch.cat([i[r, None], F[0][i[r], s], X, at], 1))[zz > 0])
        g = torch.cat(got)
        off, same, close = g[:, 1:3] - g[:, 6:8], [], []
        for s in range(0, len(g), 4000):
            near = (g[s:s + 4000, None, 0] - g[None, :, 0]).abs() <= TIE_NEXT
            same.append((near & (torch.cdist(off[s:s + 4000], off) < same_px)).sum(1)); close.append(near.sum(1))
        if same:
            k = torch.cat(same) >= (4 * torch.cat(close) * (same_px / radius) ** 2).clamp(min=TIE_LEAST)
            out.append(torch.cat([g[k, :6], torch.full((int(k.sum()), 1), c, device=DEV)], 1))
    g = torch.cat(out) if out else torch.zeros(0, 7, dtype=torch.float64, device=DEV)
    return g[:, 0].long(), g[:, 1:3], g[:, 3:6], g[:, 6].long()


# ------------------------------------------------------------------------------------------------------- one correction

def seen(T, K, X, uv, c):
    """The points X (n, 3) from the poses T (n, 4, 4) against the pixels uv: (error in px, its slopes by a movement about c
    of the pose and by the point, depth)."""
    q = torch.einsum("nij,nj->ni", T[:, :3, :3], X) + T[:, :3, 3]
    z = q[:, 2].clamp(min=0.02)
    f = K[[0, 1], [0, 1]]
    P = torch.zeros(len(z), 2, 3, dtype=q.dtype, device=DEV)
    P[:, 0, 0], P[:, 1, 1], P[:, :, 2] = f[0] / z, f[1] / z, -f * q[:, :2] / z[:, None] ** 2
    P = P @ T[:, :3, :3]
    return q[:, :2] / z[:, None] * f + K[:2, 2] - uv, torch.cat([-P, P @ skew(X - c)], 2), P, q[:, 2]


def tmm(a, b):
    """a^T b of many small matrices; written out, because CUDA is slow at many tiny products."""
    return (a[:, :, :, None] * b[:, :, None, :]).sum(1)


def by_ties(ties, K, c):
    """The ties as equations(W, lens, scale) of each picture's movement about c, like the depth's."""
    ca, uv, X, _ = ties

    def eq(W, lens, scale):
        n = len(W)
        r, J, _, z = seen(back(t64(W))[ca], K, X, uv, c)
        s = scale / z.clamp(min=NEAR_M) * K[0, 0]
        w = (1 / (1 + (r ** 2).sum(1) / s ** 2) / torch.bincount(ca, minlength=n)[ca] * FIXED_MOST)[:, None, None] / 4
        H = torch.zeros(n, 8, 8, dtype=torch.float64, device=DEV)
        g = torch.zeros(n, 8, dtype=torch.float64, device=DEV)
        H[:, :6, :6] = torch.zeros(n, 6, 6, dtype=torch.float64, device=DEV).index_add_(0, ca, tmm(J, w * J))
        g[:, :6] = torch.zeros(n, 6, dtype=torch.float64, device=DEV).index_add_(0, ca, (J * w * r[..., None]).sum(1))
        return H.cpu().numpy(), g.cpu().numpy()
    return eq


def common(sources, c, p, scales):
    """The one correction p (base, shoulder, the depth camera's focal length and distortion) of all frames. sources:
    [(readings, place(readings), equations)]."""
    c = np.asarray(c)
    add = lambda q, a: q + np.pad(a[:2], (0, q.shape[1] - 2))
    small = []
    for q, place, _ in sources:                             # how each frame moves with the two joints
        W, J = place(add(q, p)), np.zeros((len(q), 8, 4))
        J[:, 6, 2] = J[:, 7, 3] = 1
        for a in (0, 1):
            M = place(add(q, p + 1e-3 * (np.arange(4) == a))) @ np.linalg.inv(W)
            J[:, 3:6, a] = np.stack([M[:, 2, 1] - M[:, 1, 2], M[:, 0, 2] - M[:, 2, 0], M[:, 1, 0] - M[:, 0, 1]], 1) / 2e-3
            J[:, :3, a] = (M[:, :3, :3] @ c + M[:, :3, 3] - c) / 1e-3
        small.append(J)
    for scale in scales:
        A, b = np.diag(PRIOR ** -2.0), p / PRIOR ** 2
        for (q, place, eq), J in zip(sources, small):
            H, g = eq(place(add(q, p)), p[2:], scale)
            e = np.sqrt(np.maximum(np.einsum("ni,ni->n", g[:, :6], np.linalg.solve(H[:, :6, :6] + 1e-3 * np.eye(6), g[:, :6, None])[..., 0]), 0))
            w = np.minimum(1, 4 / np.maximum(e, 1e-9))      # one frame alone does not pull the others along
            A, b = A + np.einsum("n,nki,nkl,nlj->ij", w, J, H, J), b + np.einsum("n,nki,nk->i", w, J, g)
        p = p - np.linalg.solve(A, b)
    return p


# ---------------------------------------------------------------------------------------------------------- adjustment

class Block:
    """The movements x of the nodes (W0: the joints' places there), the points X and the depth camera's lens."""

    def __init__(self, W0, links, K, sight, plane, ties, c, depth=None, loose=LOOSE):
        self.W0, self.K, self.all, self.plane, self.ties, self.c, self.depth = W0, K, sight, plane, ties, c, depth
        self.n = len(W0)
        self.x, self.lens = W0.new_zeros(self.n, 6), W0.new_zeros(2)
        self.links = links                                  # (node, next node, STEPs of movement between them)
        N, i = 6 * self.n + 2, torch.arange(6 * self.n, device=DEV).view(-1, 6)
        self.P = torch.zeros(N, N, dtype=torch.float64, device=DEV)     # what holds without a picture: the joints
        self.P.diagonal()[:] = torch.cat([t64(loose ** -2.0).repeat(self.n), t64(LENS ** -2.0)])
        a, b, s = links
        k = t64(DRIFT ** -2.0) / s[:, None]
        for u, v, z in ((a, a, k), (b, b, k), (a, b, -k), (b, a, -k)):
            self.P.index_put_((i[u], i[v]), z, accumulate=True)
        self.X, self.on = None, None

    def W(self, x=None):
        return moves(self.x if x is None else x, self.c) @ self.W0

    def start(self):
        """Every point on the table; one on a ray that misses it far off."""
        self.ca, self.pj, self.uv = self.all
        self._couples = None
        m = int(self.pj.max()) + 1 if len(self.pj) else 0
        self.kept = torch.arange(m, device=DEV)
        W = self.W()[self.ca]
        P, hit = on_plane(W, self.K, self.uv[:, None], self.plane)
        P, hit = P[:, 0], hit[:, 0]
        miss = torch.bincount(self.pj, (~hit).double(), minlength=m)[self.pj] > 0
        r = torch.cat([(self.uv - self.K[:2, 2]) / self.K[[0, 1], [0, 1]], torch.ones_like(self.uv[:, :1])], 1)
        P = torch.where(miss[:, None], W[:, :3, 3] + torch.einsum("nij,nj->ni", W[:, :3, :3], r) * AWAY_M, P)
        self.X = P.new_zeros(m, 3).index_add_(0, self.pj, P) / torch.bincount(self.pj, minlength=m).clamp(min=1)[:, None]
        self.on = torch.zeros(m, dtype=torch.bool, device=DEV)

    def table(self, tol, s):
        """Which points lie on the table: those the pictures alone put within tol of it."""
        self.on = torch.zeros_like(self.on)
        self.solve(s, 6, 1.0, poses=False)
        n, d = self.plane
        B = torch.linalg.inv(self.normal(s, 1.0)[2] + 1e-3 * torch.eye(3, dtype=torch.float64, device=DEV))
        self.on = ((self.X @ n + d).abs() < tol) & (torch.einsum("i,mij,j->m", n, B, n).sqrt() < max(tol / 2, 0.005))

    def shared(self, T):
        ca, uv, X, _ = self.ties
        r, J, _, z = seen(T[ca], self.K, X, uv, self.c)
        k = 1 / torch.sqrt(1 + (self.K[0, 0] * FIXED_M / z.clamp(min=NEAR_M)) ** 2)
        w = (FIXED_MOST / torch.bincount(ca, minlength=self.n)[ca]).clamp(max=1)
        return ca, w, r * k[:, None], J * k[:, None, None]

    def cost(self, x, X, lens, s, sd):
        T = back(self.W(x))
        v = torch.cat([x.reshape(-1), lens])
        c = v @ self.P @ v
        if len(self.pj):
            c = c + s * s * torch.log1p((seen(T[self.ca], self.K, X[self.pj], self.uv, self.c)[0] ** 2).sum(1) / s / s).sum()
            c = c + (torch.log1p(((X @ self.plane[0] + self.plane[1]) / sd) ** 2) * self.on).sum()
        if len(self.ties[0]):
            _, w, r, _ = self.shared(T)
            c = c + (w * 9 * torch.log1p((r ** 2).sum(1) / 9)).sum()
        return c

    def normal(self, s, sd):
        """The normal equations at the current state, points still in."""
        n, m, T = self.n, len(self.X), back(self.W())
        z = lambda *a: torch.zeros(*a, dtype=torch.float64, device=DEV)
        r, J, Jp, _ = seen(T[self.ca], self.K, self.X[self.pj], self.uv, self.c)
        w = (1 / (1 + (r ** 2).sum(1) / s / s))[:, None, None]
        A = z(n, 6, 6).index_add_(0, self.ca, tmm(J, w * J))
        a = z(n, 6).index_add_(0, self.ca, (J * w * r[..., None]).sum(1))
        B = z(m, 3, 3).index_add_(0, self.pj, tmm(Jp, w * Jp))
        b = z(m, 3).index_add_(0, self.pj, (Jp * w * r[..., None]).sum(1))
        V = tmm(J, w * Jp)
        h, u = self.X @ self.plane[0] + self.plane[1], self.plane[0]
        k = self.on / (1 + (h / sd) ** 2) / sd ** 2         # what stands higher is soon free
        B += k[:, None, None] * u[:, None] * u
        b += (k * h)[:, None] * u
        if len(self.ties[0]):
            ca, w, r, J = self.shared(T)
            w = (w / (1 + (r ** 2).sum(1) / 9))[:, None, None]
            A.index_add_(0, ca, tmm(J, w * J)); a.index_add_(0, ca, (J * w * r[..., None]).sum(1))
        v = torch.cat([self.x.reshape(-1), self.lens])
        H, g = self.P.clone(), self.P @ v
        i = torch.arange(6 * n, device=DEV).view(n, 6)
        H[i[:, :, None], i[:, None]] += A
        g[:6 * n] += a.reshape(-1)
        D, e = self.deep if self.depth is not None else (None, None)
        return (H, g, B, b, V) if D is None else (H + D, g + e, B, b, V)

    def by_depth(self):
        """The depth's equations, each frame's shared between the nodes before and after it."""
        a, b, s, W0, eq = self.depth
        x = (1 - s)[:, None] * self.x[a] + s[:, None] * self.x[b]
        H, g = eq((moves(x, self.c) @ W0).cpu().numpy(), self.lens.cpu().numpy(), DEPTH_M)
        E = torch.eye(6, dtype=torch.float64, device=DEV)
        J = torch.zeros(len(a), 8, 14, dtype=torch.float64, device=DEV)
        J[:, :6, :6], J[:, :6, 6:12], J[:, 6, 12], J[:, 7, 13] = (1 - s)[:, None, None] * E, s[:, None, None] * E, 1, 1
        k = torch.arange(6, device=DEV)
        i = torch.cat([6 * a[:, None] + k, 6 * b[:, None] + k, (6 * self.n + k[:2]).expand(len(a), 2)], 1)
        D, e = torch.zeros_like(self.P), torch.zeros(len(self.P), dtype=torch.float64, device=DEV)
        D.index_put_((i[:, :, None], i[:, None]), J.mT @ t64(H) @ J, accumulate=True)
        self.deep = D, e.index_put_((i,), (J.mT @ t64(g)[..., None])[..., 0], accumulate=True)

    def reduced(self, H, g, B, b, V, lam=0.0):
        """The points taken out: (equations of the movements, right side, inverse point blocks)."""
        Bi = torch.linalg.inv(B + lam * torch.diag_embed(torch.diagonal(B, 0, 1, 2)) + 1e-3 * torch.eye(3, dtype=torch.float64, device=DEV)) if len(B) else B
        Y = (V[:, :, :, None] * Bi[self.pj][:, None]).sum(2)
        if self._couples is None:                           # the sightings of the same point, every two of them
            o = torch.argsort(self.pj, stable=True)
            cnt = torch.bincount(self.pj, minlength=len(B))
            c = cnt[self.pj[o]]
            i = torch.repeat_interleave(torch.arange(len(o), device=DEV), c)
            k = torch.arange(len(i), device=DEV) - (c.cumsum(0) - c)[i]
            self._couples = o[i], o[(cnt.cumsum(0) - cnt)[self.pj[o]][i] + k]
        S, N, k = H.clone(), len(H), torch.arange(6, device=DEV)
        for o, p in zip(*(x.split(400000) for x in self._couples)):
            M = (Y[o][:, :, None] * V[p][:, None]).sum(3)
            S.view(-1).index_add_(0, (((self.ca[o] * 6)[:, None] + k)[:, :, None] * N + ((self.ca[p] * 6)[:, None] + k)[:, None]).reshape(-1), -M.reshape(-1))
        r = -g
        r[:6 * self.n] += torch.zeros(self.n, 6, dtype=torch.float64, device=DEV).index_add_(0, self.ca, (Y * b[self.pj][:, None]).sum(2)).reshape(-1)
        return S, r, Bi

    def solve(self, s, rounds, sd, poses=True):
        """Levenberg-Marquardt at the robust scale s (px)."""
        lam, c = 1e-3, self.cost(self.x, self.X, self.lens, s, sd)
        for _ in range(rounds):
            if self.depth is not None and poses:
                self.by_depth()
            eq = self.normal(s, sd)
            H, g, B, b, V = eq
            while True:
                d = torch.zeros(len(H), dtype=torch.float64, device=DEV)
                if poses:
                    S, r, Bi = self.reduced(*eq, lam)
                    S.diagonal().add_(lam * H.diagonal())
                    d = torch.cholesky_solve(r[:, None], torch.linalg.cholesky(S))[:, 0]
                    y = b.index_add(0, self.pj, (V * d[:-2].view(-1, 6)[self.ca][:, :, None]).sum(1))
                else:
                    y, Bi = b, torch.linalg.inv(B + lam * torch.diag_embed(torch.diagonal(B, 0, 1, 2)) + 1e-3 * torch.eye(3, dtype=torch.float64, device=DEV))
                X = self.X - (Bi * y[:, None]).sum(2).clamp(-0.5, 0.5) if len(B) else self.X
                x, lens = self.x + d[:-2].view(-1, 6), self.lens + d[-2:]
                c1 = self.cost(x, X, lens, s, sd)
                more = d @ (2 * self.deep[1] + self.deep[0] @ d) if self.depth is not None and poses else 0.0
                if float(c1 + more) < float(c):
                    break
                lam *= 8
                if lam > 1e5:
                    return
            done = float(c - c1 - more) < 1e-4 * float(c)
            self.x, self.X, self.lens, c, lam = x, X, lens, c1, max(lam / 8, 1e-7)
            if done:
                return

    def misses(self):
        r, _, _, z = seen(back(self.W())[self.ca], self.K, self.X[self.pj], self.uv, self.c)
        return r.norm(dim=1), z

    def drop(self, limit, least=3):
        """Leave out sightings further off than limit px, and points fewer than `least` pictures still show."""
        e, z = self.misses()
        k = (e < limit) & (z > NEAR_M)
        k &= torch.bincount(self.pj[k], minlength=len(self.X))[self.pj] >= least
        u, self.pj = torch.unique(self.pj[k], return_inverse=True)
        self.X, self.on, self.kept, self.ca, self.uv, self._couples = self.X[u], self.on[u], self.kept[u], self.ca[k], self.uv[k], None

    def run(self, stages, rounds):
        self.start()
        for s, limit, tol in stages:
            if len(self.pj):
                self.table(tol, s)
            self.solve(s, rounds, PLANE_M * max(1.0, s))
            if limit:
                self.drop(limit)
        return self


# -------------------------------------------------------------------------------------------------------------- the line

class Pictures:
    """The arm camera's slow colour pictures of the recordings cfs (inputs.CamFrames), the build's own: readings q, times t,
    recording rec (which of cfs), frame; place(q): base <- camera; load(which): (n, h, w, 3) uint8."""

    def __init__(self, cfs, robot, slow):
        self.cfs, cam = cfs, cfs[0].cam
        self.place = lambda q: np.stack([inv(cam.T_color_base(robot.link_transforms(x)[cam.link])) for x in q]) if len(q) else np.zeros((0, 4, 4))
        got = []
        for r, cf in enumerate(cfs):
            t = np.asarray(cf.color_t, float) + cf.t_color_used
            v = robotmask.tip_speed(robot, cf.joints, t) if len(t) else t
            k = np.flatnonzero((v < slow) & np.isfinite(cf.qc).all(1)) if len(t) else np.zeros(0, int)
            got.append((np.asarray(cf.qc).reshape(len(t), -1)[k], t[k], np.full(len(k), r), v[k], k))
        self.q, self.t, self.rec, self.speed, self.frame = (np.concatenate(x) for x in zip(*got))
        self.K, self.ok = np.asarray(cam.color.K, float), np.asarray(cfs[0].crect.inside, bool)
        self.wh = self.ok.shape[1], self.ok.shape[0]

    def load(self, which):
        out = np.zeros((len(which), *self.ok.shape, 3), np.uint8)
        for r in np.unique(self.rec[which]):
            k = np.flatnonzero(self.rec[which] == r)
            out[k] = np.stack(self.cfs[r].color(self.frame[which][k]))
        return out


def roll(W):
    """How each camera is turned about its own axis (rad), against one that looks the same way with x along the base's."""
    z = W[:, :3, 2]
    v = torch.linalg.cross(z.new_tensor([0, 0, -1.0]).expand_as(z), z)
    S = skew(v)
    R = torch.eye(3, dtype=z.dtype, device=DEV) + S + S @ S / (1 - z[:, 2]).clamp(min=1e-3)[:, None, None]
    x = torch.einsum("nji,nj->ni", W[:, :3, :3], R[:, :, 0])
    return torch.atan2(x[:, 1], x[:, 0])


def choose(W, t, rec, speed, near=4):
    """The pictures to take, in time order: one whenever the camera has moved on, the slowest close by, one of every REST
    while it stands; wider apart when they would be more than MOST."""
    o = np.lexsort((t, rec))
    for wide in 1.15 ** np.arange(40):
        out, last = [], None
        for i in range(len(o)):
            if last is not None and i - last < REST and rec[o[i]] == rec[o[last]]:
                turn, far = turned(W[o[[last, i]]])
                if turn[0] < STEP_DEG * wide and far[0] < STEP_M * wide:
                    continue
            j = i + int(np.argmin(speed[o[i:i + near]]))
            last = j if (not out or j > out[-1]) and rec[o[j]] == rec[o[i]] else i
            out.append(last)
        if len(out) <= MOST:
            break
    return o[np.unique(out)]


class Line:
    """What line_up() found: ask it for any time of the sweep."""

    def __init__(self, t, rec, W, p):
        self.t, self.rec, self.p, self.W = t, rec, p, W     # the nodes, in the order of (rec, t)

    def where(self, t, rec):
        """(node before, node after, share of the way) at the times t of the recordings rec."""
        t, rec = np.asarray(t, float), np.asarray(rec)
        a, b, s = np.zeros(len(t), int), np.zeros(len(t), int), np.zeros(len(t))
        for r in np.unique(rec):
            k, i = np.flatnonzero(self.rec == r), np.flatnonzero(rec == r)
            j = np.clip(np.searchsorted(self.t[k], t[i], "right") - 1, 0, max(len(k) - 2, 0))
            a[i], b[i] = k[j], k[np.minimum(j + 1, len(k) - 1)]
            s[i] = np.clip((t[i] - self.t[a[i]]) / np.maximum(self.t[b[i]] - self.t[a[i]], 1e-9), 0, 1)
        return a, b, s

    def place(self, q, t, rec, by_joints):
        """base <- camera (n, 4, 4) of any camera on the arm, whose poses by the readings q are by_joints(q)."""
        q = np.array(q, float)
        q[:, :2] += self.p[:2]
        a, b, s = self.where(t, rec)
        x = (1 - s)[:, None] * self.x[a] + s[:, None] * self.x[b]
        return (moves(t64(x), t64(self.c)) @ t64(by_joints(q))).cpu().numpy()

    def error(self, W, t, rec, at=None):
        """One sigma of (x, y, z) of what each camera W sees of the table (or of the points at), m, and of its turn, rad."""
        a, b, s = self.where(t, rec)
        P = on_plane(t64(W), t64([[1.0, 0, 0], [0, 1, 0], [0, 0, 1]]), t64(np.zeros((len(W), 1, 2))), self.plane)[0][:, 0].cpu().numpy() if at is None else at
        i, j = 6 * a[:, None] + np.arange(6), 6 * b[:, None] + np.arange(6)
        C = lambda u, v: self.cov[u[:, :, None], v[:, None]]
        u, v = (1 - s)[:, None, None], s[:, None, None]
        m = C(i, j)
        S = u * u * C(i, i) + v * v * C(j, j) + u * v * (m + m.transpose(0, 2, 1))
        steps = np.where(a == b, 0, self.steps[a])          # between two nodes the joints' error wanders off the straight line
        S += (s * (1 - s) * steps)[:, None, None] * np.diag(DRIFT ** 2)
        r = P - self.c
        B = np.tile(np.eye(6), (len(a), 1, 1))
        B[:, 0, 4], B[:, 0, 5], B[:, 1, 3], B[:, 1, 5], B[:, 2, 3], B[:, 2, 4] = r[:, 2], -r[:, 1], -r[:, 2], r[:, 0], r[:, 1], -r[:, 0]
        return np.sqrt(np.maximum(np.einsum("nij,njk,nik->ni", B, S, B), 0))

    def sure(self, W, t, rec):
        e = self.error(W, t, rec)
        return (e[:, :2].max(1) < SURE_M) & (e[:, 5] < np.radians(SURE_DEG))

    def pictures(self, pics, which):
        """The pictures which of pics, each placed by its own look at the solve's points: [dict(W: base <- camera, mm, deg:
        one sigma of its place and turn, points: how many it shows, px: their error)], in the order of which."""
        which = np.asarray(which)
        q, t, rec = pics.q[which], pics.t[which], pics.rec[which]
        W0, K, k = t64(self.place(q, t, rec, pics.place)), t64(pics.K), len(self.F[0])
        f = features(torch.as_tensor(pics.load(which), device=DEV), torch.as_tensor(pics.ok, device=DEV).expand(len(which), -1, -1), roll(W0))
        E = link([torch.cat(x) for x in zip(self.F, f)], torch.cat([self.Wf, W0]), K, pics.wh, self.plane, k)
        N = f[0].shape[1]
        pt = self.point[E[0]]
        e = torch.unique(torch.stack([E[1][pt >= 0] - k * N, pt[pt >= 0]]), dim=1)
        ties = e[0] // N, f[0].view(-1, 2)[e[0]], self.X[e[1]], None
        no = torch.zeros(0, dtype=torch.long, device=DEV)
        B = Block(W0, (no, no, W0.new_zeros(0)), K, (no, no, W0.new_zeros(0, 2)), self.plane, ties, t64(self.c), loose=3 * DRIFT)
        B.fixed_m = 0.0005
        B.run(((3.0, None, 0.0),), 10)
        r = seen(back(B.W())[ties[0]], K, ties[2], ties[1], B.c)[0].norm(dim=1)
        W, C = B.W().cpu().numpy(), torch.linalg.inv(B.normal(1.0, 1.0)[0][:-2, :-2]).cpu().numpy()
        base, out = self.error(W, t, rec, W[:, :3, 3]), []
        for i in range(len(which)):
            m = (ties[0] == i) & (r < 3)
            s = C[6 * i:6 * i + 6, 6 * i:6 * i + 6]
            J = np.eye(6); J[:3, 3:] = -skew(t64(W[i:i + 1, :3, 3] - self.c)).cpu().numpy()[0]
            own = np.sqrt(np.diag(J @ s @ J.T))
            e = np.hypot(base[i], own * SPREAD)
            out.append(dict(W=W[i], points=int(m.sum()), px=float(r[m].median()) if m.any() else None,
                            mm=1000 * float(np.linalg.norm(e[:3])), deg=float(np.degrees(np.linalg.norm(e[3:])))))
        return out


def apart(ties, count, W, K):
    """How far apart the fixed cameras place the same things, by the arm's pictures at W: (m, deg), 0 when only one of the
    `count` can be judged. Each one's points are moved together, as one body, to where those pictures show them."""
    ca, uv, X, cam = ties
    c, M = X.mean(0), []
    for i in range(count):
        k = cam == i
        if int(k.sum()) < APART_LEAST or len(torch.unique(ca[k])) < LEAST:
            continue
        T, x = back(W)[ca[k]], X.new_zeros(1, 6)
        for px in (40.0, 40.0, 20.0, 20.0, 10.0, 10.0, 5.0, 5.0, 5.0):
            m = moves(x, c)[0]
            Y = X[k] @ m[:3, :3].T + m[:3, 3]
            r, _, P, _ = seen(T, K, Y, uv[k], c)
            J = torch.cat([P, -P @ skew(Y - c)], 2)
            w = (1 / (1 + (r ** 2).sum(1) / px ** 2))[:, None, None]
            H = tmm(J, w * J).sum(0) + torch.diag(t64(LOOSE ** -2.0))
            x = x - torch.linalg.solve(H, (J * w * r[..., None]).sum((0, 1)) + x[0] * t64(LOOSE ** -2.0))
        M.append(x[0].cpu().numpy())
    d = [a - b for a in M for b in M]
    return (max(np.linalg.norm(x[:3]) for x in d), max(np.degrees(np.linalg.norm(x[3:])) for x in d)) if d else (0.0, 0.0)


def line_up(plane, pictures=None, plates=None, depth=None, more=None):
    """Where the arm's cameras stood during a sweep: dict(why: None, or a sentence why nothing can be used, and then nothing
    else; line: Line; place, lens, checked: what armdepth needs; scores).

    plane: the table (n, d). pictures: Pictures. plates: {fixed camera: armfix.Plate}. depth: the arm's depth frames (q, t,
    rec, place(q)), and more(W, lens, scale, c) their equations against the fixed cameras' surface (armdepth.equations)."""
    s = {}

    def no(why):
        return dict(why=why, scores=s)
    plane = t64(plane[0]), float(plane[1])
    plates = list((plates or {}).values())
    sources, ties, p = [], None, np.zeros(4)
    if pictures is not None and len(pictures.q):
        W = pictures.place(pictures.q)
        sel = choose(W, pictures.t, pictures.rec, pictures.speed)
        K, wh = t64(pictures.K), pictures.wh
        qp, tp, rp = pictures.q[sel], pictures.t[sel], pictures.rec[sel]
        W = t64(W[sel])
        F = features(torch.as_tensor(pictures.load(sel), device=DEV), torch.as_tensor(pictures.ok, device=DEV).expand(len(sel), -1, -1), roll(W))
        s["pictures"] = len(sel)
    elif depth is None:
        return no("there is no picture of the arm camera")
    mid = on_plane(t64((pictures or depth).place((pictures or depth).q)), t64(np.eye(3)), t64(np.zeros((1, 1, 2))), plane)
    c = mid[0][mid[1]].mean(0) if mid[1].any() else plane[0] * -plane[1]
    if depth is not None:
        o = np.argsort(depth.q[:, 0], kind="stable")
        js = np.sort(o[np.unique(np.linspace(0, len(o) - 1, 100).round().astype(int))])

        def few(W, lens, scale):                            # a hundred frames say it; the others stand out of the way
            A = np.repeat(np.eye(4)[None], len(depth.q), 0)
            A[:, 2, 3] = 9.0
            A[js] = W
            H, g = more(A, lens, scale, c.cpu().numpy())
            return H[js], g[js]
        sources = [(depth.q[js], depth.place, few)]
    if "pictures" in s:
        for (radius, same), scales in zip(TIES[:2], ((0.06, 0.05, 0.04, 0.03, 0.02), (0.02, 0.012, 0.012))):
            ties = tie(F, t64(pictures.place(qp + np.pad(p[:2], (0, qp.shape[1] - 2)))), K, wh, roll(W), plates, radius, same)
            s["tied"] = len(torch.unique(ties[0]))
            own = [(qp, pictures.place, by_ties(ties, K, c))] if s["tied"] else []
            if own or sources:
                p = common(own + sources, c.cpu().numpy(), p, scales)
        if depth is None and s["tied"] < LEAST:
            return no(f"only {s['tied']} of the arm camera's {len(sel)} pictures share points with the fixed cameras' ({LEAST} needed)")
    else:
        p = common(sources, c.cpu().numpy(), p, (0.06, 0.05, 0.04, 0.03, 0.02, 0.012, 0.012))
    s.update(base_deg=round(float(np.degrees(p[0])), 2), shoulder_deg=round(float(np.degrees(p[1])), 2))
    if np.degrees(np.abs(p[:2])).max() > MAX_DEG:
        return no(f"the joints would be off by more than {MAX_DEG:g} deg")
    # the nodes: every picture, and a depth frame where there is none for seconds
    q, t, r = (qp, tp, rp) if "pictures" in s else (np.zeros((0, depth.q.shape[1])), np.zeros(0), np.zeros(0, int))
    nodes = [(r[i], t[i], i, None) for i in range(len(t))]
    if depth is not None:
        for j in np.lexsort((depth.t, depth.rec)):
            u = np.array([b for a, b, *_ in nodes if a == depth.rec[j]])
            if not len(u) or np.abs(u - depth.t[j]).min() >= NODE_S:
                nodes.append((depth.rec[j], depth.t[j], None, j))
    nodes.sort(key=lambda x: x[:2])
    pic = np.array([k for k, x in enumerate(nodes) if x[2] is not None], int)
    qn = np.stack([q[x[2]] if x[3] is None else depth.q[x[3]] for x in nodes]) + np.pad(p[:2], (0, (q.shape[1]) - 2))
    W0 = (pictures if "pictures" in s else depth).place(qn)
    L = Line(np.array([x[1] for x in nodes]), np.array([x[0] for x in nodes]), W0, p)
    turn, far = turned(W0)
    L.steps = np.r_[np.maximum(np.maximum(turn / STEP_DEG, far / STEP_M), 0.15), 0]
    a = np.flatnonzero(L.rec[1:] == L.rec[:-1])
    a_ = torch.as_tensor(a, device=DEV)
    deep = None
    if depth is not None:
        add = np.pad(p[:2], (0, depth.q.shape[1] - 2))
        deep = *(torch.as_tensor(x, device=DEV) for x in L.where(depth.t, depth.rec)), t64(depth.place(depth.q + add)), lambda *y: more(*y, c.cpu().numpy())
    none = torch.zeros(0, dtype=torch.long, device=DEV)
    sight, pt = (none, none, W0[:0, 0, :2]), None
    sight = none, none, torch.zeros(0, 2, dtype=torch.float64, device=DEV)
    tied = none, sight[2], torch.zeros(0, 3, dtype=torch.float64, device=DEV), none
    at = torch.as_tensor(pic, device=DEV)
    if "pictures" in s:
        Wp = t64(W0)[at]
        E = link(F, Wp, K, wh, plane)
        i, j, uv, L.point = tracks(F, E)
        sight = at[i], j, uv
        tied = at[ties[0]], *ties[1:]
        s["points"] = int(j.max()) + 1 if len(j) else 0
    B = Block(t64(W0), (a_, a_ + 1, t64(L.steps[a])), K if "pictures" in s else t64(np.eye(3)), sight, plane, tied, c, deep)
    B.lens = t64(p[2:])
    wide = ties
    for k, stages in enumerate(STAGES if "pictures" in s else STAGES[:1]):
        if k:
            g = tie(F, B.W()[at], K, wh, roll(W), plates, *TIES[k + 1])
            B.ties = at[g[0]], *g[1:]
        B.run(stages, 8)
    L.x, L.c, L.plane = B.x.cpu().numpy(), c.cpu().numpy(), plane
    if depth is not None:
        B.by_depth()
    S = B.reduced(*B.normal(STAGES[-1][-1][0], PLANE_M))[0]
    L.cov = torch.linalg.inv(S).cpu().numpy()[:-2, :-2] * SPREAD ** 2
    L.B = B
    if "pictures" in s:
        L.F, L.Wf, L.X = F, B.W()[at], B.X
        now = torch.full((s["points"] + 1,), -1, device=DEV)        # (the last one is for no point)
        now[B.kept] = torch.arange(len(B.kept), device=DEV)
        L.point = now[L.point]
        s["tied"] = len(torch.unique(B.ties[0]))
        far_m, far_deg = apart(wide, len(plates), B.W()[at], K)
        s.update(fixed_apart_mm=round(1000 * float(far_m), 1), fixed_apart_deg=round(float(far_deg), 2))
        if far_m > APART_M or far_deg > APART_DEG:
            return no(f"the fixed cameras contradict each other: seen from the arm, they put the same things {1000 * far_m:.0f} mm and {far_deg:.1f} deg apart")
    lens = B.lens.cpu().numpy()
    out = dict(why=None, line=L, place=L.place, lens=lens, scores=s)
    if depth is not None:
        s.update(focal_pct=round(100 * float(lens[0]), 2), k1=round(float(lens[1]), 3))
        out["checked"] = L.sure(L.place(depth.q, depth.t, depth.rec, depth.place), depth.t, depth.rec)
    return out
