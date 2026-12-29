"""Where the arm camera stood at any time of a sweep, in the robot's base frame.

The joint readings place it some degrees and cm wrong. true place(t) = C(t) x the joints' place(t), after one correction
of base and shoulder for all. C is a small movement about the point c (its shift, its turn; base axes), free at every
picture used and every few seconds where there is none, and straight in between, so any time can be asked, for any camera
on the arm. One robust least squares finds it from

- points seen by three pictures and more, which hold the pictures to each other;
- points shared with the fixed cameras, whose places are known;
- the arm's depth against the fixed cameras' surface, handed in as equations (armdepth.equations) with two unknowns of
  its own, that camera's focal length and distortion;
- the joints: between neighbours C changes little.

Everything a picture needs runs on the GPU. Same input, same result: the work is bounded by counts, never by a clock.
Poses named T are camera <- base, W are base <- camera.
"""
from concurrent.futures import CancelledError, ThreadPoolExecutor

import numpy as np
import torch
import torch.nn.functional as Fn
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

from . import raster, robotmask
from .device import DEV
from .geom import inv

MOST = 200                      # pictures in the solve
STEP_DEG, STEP_M = 0.7, 0.0035  # one is taken when the camera turned or moved this far since the last one (further when they are too many)
REST = 25                       # ... and one of so many while it stands
NODE_S = 1.0                    # C is free this often where there are only depth frames
POINTS = 1200                   # points looked for in a picture
SIGMAS = 1.6 * 2 ** (np.arange(8) / 2)
OVERLAP, LOOK_DEG = 0.3, 50.0   # pictures are matched when their table patches share this much, seen from directions no further apart
NEAREST, EVERY = 10, 4          # ... each with its nearest ones and every so many-th of the others
GUIDE_PX = 140                  # a match lies this close to where the table would show it
AROUND_PX, SAME_PX, FRIENDS = 80, 4.0, 3    # ... and so many matches around it are off by the same
TIES = ((180, 25.0), (60, 12.0), (40, 3.0))  # points shared with the fixed cameras, round by round: searched this far; off by the same
FIRST = 3                       # the first round looks at one picture of so many
TIE_NEXT, TIE_LEAST = 4, 5      # ... as this many others in the picture and the next ones
SURE_LEAST, SAME_M = 8, 0.0015  # to speak against a fixed camera: as so many places, further apart than this (a false one counts once, in however many pictures) ...
SURE_HEAP = 3.0                 # ... and, within so many times the same, as most of its picture's: a cloth's next period is not
TIE_SHARE = 8                   # LEAST pictures must each have so many of a fixed camera's, or it has none: a few always look alike
FIXED_M, FIXED_MOST = 0.001, 15.0   # the fixed cameras put such a point right to this; those of one picture count as at most so many
FAR_M, AWAY_M, NEAR_M = 1.0, 3.0, 0.03      # the table is no further than this; what is not on it starts this far off; nothing is nearer
STAGES = ((30.0, 90.0), (8.0, 25.0), (3.0, 8.0)), ((3.0, 8.0), (1.0, 3.0), (0.7, 3.0))     # robust scale, limit (px) of the solves
COARSE = (0.06, 0.05, 0.04, 0.03, 0.02), (0.02, 0.012, 0.012)   # robust scales (m) of the one correction
FINE_M, DEPTH_M = 0.0025, 0.012  # ... and in the solves, of the points shared with the fixed cameras and of the depth
DRIFT = np.r_[[0.00115] * 3, np.radians([0.19] * 3)]    # C changes by this over one STEP of movement
LOOSE = np.r_[[0.04] * 3, np.radians([6.0] * 3)]        # ... and is no larger than about this
JOINTS = np.radians([5.0, 5.0])     # base and shoulder are right to this
LENS = np.r_[0.01, 0.03]        # the depth camera's focal length and distortion are right to this
FOCAL_MAX = 0.02                # ... and the focal length to this at most. Where the truth is known (26 made-up tables) the solve is off by
                                # 0.007 on average and 0.018 at most, on 3 December it says 0.007. More is no lens: held, and all solved again
FREE = np.r_[[0.025] * 3, np.radians([3.0] * 3)]        # a fixed camera whose place is asked for too is off by about this
MAX_DEG = 8.0                   # joints further off need a calibration, not a correction
FREE_LEAST = 30                 # ... and it shows at least so many places (3 mm) that the arm's pictures show too
SURE_M, SURE_DEG = 0.0015, 0.5  # a depth frame is checked when x, y and turn are known to this (one sigma)
LEAST = 4                       # pictures that share points with a fixed camera, to use them at all
SPREAD = 2.0                    # the errors really made, to those the equations tell (made-up scenes with known places)
MOMENT = np.r_[[0.0012] * 3, np.radians([0.2] * 3)]     # ... and what one moment's readings add to them
APART_M = 0.015                 # fixed cameras that place the same points further apart than this contradict each other

t64 = lambda x: torch.as_tensor(np.asarray(x), dtype=torch.float64, device=DEV)
zeros = lambda *n: torch.zeros(*n, dtype=torch.float64, device=DEV)
none = lambda: torch.zeros(0, dtype=torch.long, device=DEV)
shift = lambda q, p: q + np.pad(p[:2], (0, q.shape[1] - 2))     # the readings with base and shoulder corrected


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


def on(M, X):
    """The points X (n, 3) moved by M."""
    return X @ M[:3, :3].T + M[:3, 3]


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

def roll(W):
    """How each camera is turned about its own axis (rad), against one that looks the same way with x along the base's."""
    z = W[:, :3, 2]
    v = torch.linalg.cross(z.new_tensor([0, 0, -1.0]).expand_as(z), z)
    S = skew(v)
    R = torch.eye(3, dtype=z.dtype, device=DEV) + S + S @ S / (1 - z[:, 2]).clamp(min=1e-3)[:, None, None]
    x = torch.einsum("nji,nj->ni", W[:, :3, :3], R[:, :, 0])
    return torch.atan2(x[:, 1], x[:, 0])


def blur(x, s):
    k = torch.arange(-int(3 * s + 1), int(3 * s + 1) + 1, device=x.device, dtype=x.dtype)
    k = torch.exp(-k ** 2 / 2 / s ** 2)
    k, r = k / k.sum(), len(k) // 2
    x = Fn.conv2d(Fn.pad(x, (r, r, 0, 0), "replicate"), k[None, None, None])
    return Fn.conv2d(Fn.pad(x, (0, 0, r, r), "replicate"), k[None, None, :, None])


def features(img, ok, W):
    """SIFT's points and descriptors of pictures (n, h, w, 3) inside ok (n, h, w), the descriptors turned as the
    poses W say: (pixels (n, POINTS, 2), descriptors (n, POINTS, 128), which are any)."""
    P, D, G = [], [], []
    for im, o, a in zip(img.split(8), ok.split(8), roll(W).float().split(8)):
        g = (im.float() @ im.new_tensor([0.299, 0.587, 0.114], dtype=torch.float32))[:, None]
        o = o[:, None].float()
        m = blur(o, 12) + 1e-3                              # even light: each spot against its surroundings
        mean = blur(g * o, 12) / m
        g = (g - mean) * o / (blur((g - mean) ** 2 * o, 12) / m + 16).sqrt()
        L = torch.cat([blur(g, float(s)) for s in SIGMAS], 1)
        d = L[:, 1:] - L[:, :-1]
        e = d.abs()
        top = (e == Fn.max_pool3d(e[:, None], 3, 1, 1)[:, 0]) & (e > 0.02) & (-Fn.max_pool2d(-o, 13, 1, 6) > 0)
        top[:, [0, -1]] = top[:, :, [0, -1]] = top[..., [0, -1]] = False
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


def shown(plates, W, K, wh):
    """The points of what each fixed camera shows (picture and depth), found where it is seen from the poses W: per camera
    [(base-frame points (n, POINTS, 3), descriptors, which are any)], None for one without depth."""
    out = []
    for plate in plates:
        got = [(zeros(0, POINTS, 3), torch.zeros(0, POINTS, 128, device=DEV), torch.zeros(0, POINTS, dtype=torch.bool, device=DEV))]
        for w in W.split(16) if plate.z is not None else ():
            im, ok, z = draw(plate, w, K, wh)
            uv, D, good = features(im, ok, w)
            u, v = uv.round().long().unbind(-1)
            zz = z[torch.arange(len(w), device=DEV)[:, None], v.clamp(0, wh[1] - 1), u.clamp(0, wh[0] - 1)].double()[..., None]
            X = torch.cat([(uv - K[:2, 2]) / K[[0, 1], [0, 1]] * zz, zz], -1) @ w[:, :3, :3].mT + w[:, None, :3, 3]
            got.append((X, D, good & (zz[..., 0] > 0)))
        out.append([torch.cat(x) for x in zip(*got)] if plate.z is not None else None)
    return out


def tie(F, S, W, K, radius, same_px, sure=False):
    """Points shared with the fixed cameras (S: shown()): (picture, pixel, base-frame point, fixed camera). A match is off by
    the same few pixels as many more of its own picture and the next ones than chance would give; sure: as many more places."""
    out = []
    for c, fc in enumerate(S):
        if fc is None:
            continue
        got = []
        for i in torch.arange(len(W), device=DEV).split(16):
            at, z = project(back(W[i]), K, fc[0][i])
            m, k = match([x[i] for x in F], (at, fc[1][i], fc[2][i] & (z > NEAR_M)), F[0][i], radius)
            r, s = torch.nonzero(m, as_tuple=True)
            k = k[r, s]
            got.append(torch.cat([i[r, None], F[0][i[r], s], fc[0][i[r], k], at[r, k]], 1))
        g = torch.cat(got)
        off, same, close = g[:, 1:3] - g[:, 6:8], [], []
        of = torch.unique((g[:, 3:6] / SAME_M).round(), dim=0, return_inverse=True)[1]
        many = (lambda b: (torch.zeros(len(b), int(of.max()) + 1, device=DEV).index_add_(1, of, b.float()) > 0).sum(1)) if sure else lambda b: b.sum(1)
        for s in range(0, len(g), 4000):
            near = (g[s:s + 4000, None, 0] - g[None, :, 0]).abs() <= TIE_NEXT
            same.append(many(near & (torch.cdist(off[s:s + 4000], off) < same_px))); close.append(many(near))
        if same:
            n, p = torch.cat(same), g[:, 0].long()
            k = n >= (4 * torch.cat(close) * (same_px / radius) ** 2).clamp(min=SURE_LEAST if sure else TIE_LEAST)
            top = torch.zeros(len(W), dtype=torch.long, device=DEV).scatter_reduce(0, p, n * len(g) + torch.arange(len(g), device=DEV), "amax") % len(g)
            g = g[k & ((off - off[top[p]]).norm(dim=1) < SURE_HEAP * same_px) if sure else k, :6]
            if int((torch.bincount(g[:, 0].long()) >= TIE_SHARE).sum()) >= LEAST:
                out.append(torch.cat([g, torch.full((len(g), 1), c, device=DEV)], 1))
    g = torch.cat(out) if out else torch.zeros(0, 7, dtype=torch.float64, device=DEV)
    return g[:, 0].long(), g[:, 1:3], g[:, 3:6], g[:, 6].long()


# ------------------------------------------------------------------------------------------------------------ equations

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
    """The ties as equations(W, lens, scale) of each picture's movement about c, like the depth's (armdepth.equations)."""
    ca, uv, X, _ = ties

    def eq(W, lens, scale):
        r, J, _, z = seen(back(t64(W))[ca], K, X, uv, c)
        px = K[0, 0] / z.clamp(min=NEAR_M)
        w = 1 / (1 + (FIXED_M * px) ** 2 + (r ** 2).sum(1) / (scale * px) ** 2)
        w = (w * (FIXED_MOST / torch.bincount(ca, minlength=len(W))[ca]).clamp(max=1))[:, None, None]
        H, g = zeros(len(W), 8, 8), zeros(len(W), 8)
        H[:, :6, :6] = zeros(len(W), 6, 6).index_add_(0, ca, tmm(J, w * J))
        g[:, :6] = zeros(len(W), 6).index_add_(0, ca, (J * w * r[..., None]).sum(1))
        return H.cpu().numpy(), g.cpu().numpy()
    return eq


def common(sources, c, p, scales, right=LENS):
    """The one correction p (base, shoulder, the depth camera's focal length and distortion) of all frames. sources:
    [(readings, place(readings), equations)]. right: the lens is right to this."""
    c, prior = np.asarray(c), np.r_[JOINTS, right]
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
        A, b = np.diag(prior ** -2.0), p / prior ** 2
        for (q, place, eq), J in zip(sources, small):
            H, g = eq(place(add(q, p)), p[2:], scale)
            e = np.sqrt(np.maximum(np.einsum("ni,ni->n", g[:, :6], np.linalg.solve(H[:, :6, :6] + 1e-3 * np.eye(6), g[:, :6, None])[..., 0]), 0))
            w = np.minimum(1, 4 / np.maximum(e, 1e-9))      # one frame alone does not pull the others along
            A, b = A + np.einsum("n,nki,nkl,nlj->ij", w, J, H, J), b + np.einsum("n,nki,nk->i", w, J, g)
        p = p - np.linalg.solve(A, b)
    return p


class Block:
    """The movements x of the nodes (W0: the joints' places there), the points X and the depth camera's lens. sight: the
    sightings (node, point, pixel). steps: (node, next node, STEPs of movement between them). known: [(node before, node
    after, share of the way, the joints' places, equations, robust scale)] of frames that the fixed cameras place. free: so
    many fixed cameras may stand elsewhere: their movements y are asked for too, and known's equations end with which one it is."""

    def __init__(self, W0, K, sight, steps, known, c, lens=None, loose=LOOSE, right=LENS, free=0):
        self.W0, self.K, self.all, self.known, self.c, self.n = W0, K, sight, known, c, len(W0)
        self.x, self.lens = W0.new_zeros(self.n, 6), W0.new_zeros(2) if lens is None else lens
        self.y = W0.new_zeros(free, 6)
        i = torch.arange(6 * self.n, device=DEV).view(-1, 6)
        self.P = torch.diag(torch.cat([t64(loose ** -2.0).repeat(self.n), t64(right ** -2.0), t64(FREE ** -2.0).repeat(free)]))     # the joints alone
        a, b, s = steps
        k = t64(DRIFT ** -2.0) / s[:, None]
        for u, v, z in ((a, a, k), (b, b, k), (a, b, -k), (b, a, -k)):
            self.P.index_put_((i[u], i[v]), z, accumulate=True)

    def W(self, x=None):
        return moves(self.x if x is None else x, self.c) @ self.W0

    def start(self, plane):
        """Every point on the table; one on a ray that misses it far off."""
        self.ca, self.pj, self.uv = self.all
        m = int(self.pj.max()) + 1 if len(self.pj) else 0
        self.kept, W = torch.arange(m, device=DEV), self.W()[self.ca]
        P, hit = on_plane(W, self.K, self.uv[:, None], plane)
        P, C = P[:, 0], W[:, :3, 3]
        cnt = torch.bincount(self.pj, minlength=m).clamp(min=1)[:, None]
        miss = torch.bincount(self.pj, (~hit[:, 0]).double(), minlength=m)[self.pj] > 0
        self.X = zeros(m, 3).index_add_(0, self.pj, torch.where(miss[:, None], C + Fn.normalize(P - C, dim=1) * AWAY_M, P)) / cnt
        self.pairs()

    def pairs(self):
        """The sightings of the same point, every two of them."""
        o, cnt = torch.argsort(self.pj, stable=True), torch.bincount(self.pj, minlength=len(self.X))
        c = cnt[self.pj[o]]
        i = torch.repeat_interleave(torch.arange(len(o), device=DEV), c)
        k = torch.arange(len(i), device=DEV) - (c.cumsum(0) - c)[i]
        self.couples = o[i], o[(cnt.cumsum(0) - cnt)[self.pj[o]][i] + k]

    def look(self, x, X):
        return seen(back(self.W(x))[self.ca], self.K, X[self.pj], self.uv, self.c)

    def by_known(self):
        """What the fixed cameras say, as equations of the nodes: each frame's shared between those before and after it."""
        D, e, E, k = self.P.clone(), self.P @ torch.cat([self.x.reshape(-1), self.lens, self.y.reshape(-1)]), torch.eye(6, dtype=torch.float64, device=DEV), torch.arange(6, device=DEV)
        for a, b, s, W0, eq, scale, *of in self.known:
            x = (1 - s)[:, None] * self.x[a] + s[:, None] * self.x[b]
            H, g = eq((moves(x, self.c) @ W0).cpu().numpy(), self.lens.cpu().numpy(), scale)
            J = zeros(len(a), 8, 14)
            J[:, :6, :6], J[:, :6, 6:12], J[:, 6, 12], J[:, 7, 13] = (1 - s)[:, None, None] * E, s[:, None, None] * E, 1, 1
            i = torch.cat([6 * a[:, None] + k, 6 * b[:, None] + k, (6 * self.n + k[:2]).expand(len(a), 2)], 1)
            if of:                                          # moving what it shows is moving the picture the other way
                J = torch.cat([J, torch.cat([-E, zeros(2, 6)]).expand(len(a), 8, 6)], 2)
                i = torch.cat([i, (6 * (self.n + of[0]) + 2 + k).expand(len(a), 6)], 1)
            D.index_put_((i[:, :, None], i[:, None]), J.mT @ t64(H) @ J, accumulate=True)
            e.index_put_((i,), (J.mT @ t64(g)[..., None])[..., 0], accumulate=True)
        return D, e

    def normal(self, s, D, e, lam=0.0):
        """The equations of the movements with the points taken out: (equations, right side, what gives the points' steps)."""
        n, m, k = self.n, len(self.X), torch.arange(6, device=DEV)
        r, J, Jp, _ = self.look(self.x, self.X)
        w = (1 / (1 + (r ** 2).sum(1) / s / s))[:, None, None]
        A = zeros(n, 6, 6).index_add_(0, self.ca, tmm(J, w * J))
        a = zeros(n, 6).index_add_(0, self.ca, (J * w * r[..., None]).sum(1))
        B = zeros(m, 3, 3).index_add_(0, self.pj, tmm(Jp, w * Jp))
        b = zeros(m, 3).index_add_(0, self.pj, (Jp * w * r[..., None]).sum(1))
        V = tmm(J, w * Jp)
        i = torch.arange(6 * n, device=DEV).view(n, 6)
        S, g = D.clone(), e.clone()
        S[i[:, :, None], i[:, None]] += A
        g[:6 * n] += a.reshape(-1)
        S.diagonal().mul_(1 + lam)
        Bi = torch.linalg.inv(B + lam * torch.diag_embed(torch.diagonal(B, 0, 1, 2)) + 1e-3 * torch.eye(3, dtype=torch.float64, device=DEV)) if m else B
        Y = (V[:, :, :, None] * Bi[self.pj][:, None]).sum(2)
        for o, p in zip(*(x.split(400000) for x in self.couples)):
            M = (Y[o][:, :, None] * V[p][:, None]).sum(3)
            S.view(-1).index_add_(0, (((self.ca[o] * 6)[:, None] + k)[:, :, None] * len(S) + ((self.ca[p] * 6)[:, None] + k)[:, None]).reshape(-1), -M.reshape(-1))
        g[:6 * n] -= zeros(n, 6).index_add_(0, self.ca, (Y * b[self.pj][:, None]).sum(2)).reshape(-1)
        return S, -g, (Bi, b, V)

    def solve(self, s, rounds=8):
        """Levenberg-Marquardt at the robust scale s (px)."""
        cost = lambda x, X: float(s * s * torch.log1p((self.look(x, X)[0] ** 2).sum(1) / s / s).sum())
        lam, c = 1e-3, cost(self.x, self.X)
        for _ in range(rounds):
            D, e = self.by_known()
            while True:
                S, g, (Bi, b, V) = self.normal(s, D, e, lam)
                d = torch.cholesky_solve(g[:, None], torch.linalg.cholesky(S))[:, 0]
                m = 6 * self.n
                x = self.x + d[:m].view(-1, 6)
                y = b.index_add(0, self.pj, (V * d[:m].view(-1, 6)[self.ca][:, :, None]).sum(1))
                X = self.X - (Bi * y[:, None]).sum(2).clamp(-0.5, 0.5)
                c1 = cost(x, X)
                more = float(d @ (2 * e + D @ d))
                if c1 + more < c:
                    break
                lam *= 8
                if lam > 1e5:
                    return
            done = c - c1 - more < 1e-4 * c
            self.x, self.X, self.lens, c, lam = x, X, self.lens + d[m:m + 2], c1, max(lam / 8, 1e-7)
            self.y = self.y + d[m + 2:].view(-1, 6)
            if done:
                return

    def run(self, plane, stages):
        """Solve, and leave out the sightings further off than the limit, stage by stage; a point needs three."""
        self.start(plane)
        for s, limit in stages:
            self.solve(s)
            r, _, _, z = self.look(self.x, self.X)
            k = (r.norm(dim=1) < limit) & (z > NEAR_M)
            k &= torch.bincount(self.pj[k], minlength=len(self.X))[self.pj] >= 3
            u, self.pj = torch.unique(self.pj[k], return_inverse=True)
            self.X, self.kept, self.ca, self.uv = self.X[u], self.kept[u], self.ca[k], self.uv[k]
            self.pairs()

    def spread(self):
        """The covariance of the movements."""
        S = torch.linalg.inv(self.normal(1.0, *self.by_known())[0]).cpu().numpy()
        self.cov_y = S[6 * self.n + 2:, 6 * self.n + 2:]
        return S[:6 * self.n, :6 * self.n]


# -------------------------------------------------------------------------------------------------------------- the line

class Pictures:
    """The arm camera's slow colour pictures of the recordings cfs (inputs.CamFrames), the build's own: readings q, times t,
    recording rec (which of cfs), frame; place(q): base <- camera; load(which): (n, h, w, 3) uint8."""
    stopped = False                         # the build has ended: the graphics card is the next one's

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
        self.wh, self.ahead = (self.ok.shape[1], self.ok.shape[0]), None

    def load(self, which):
        out = np.zeros((len(which), *self.ok.shape, 3), np.uint8)
        for r in np.unique(self.rec[which]):
            k = np.flatnonzero(self.rec[which] == r)
            out[k] = np.stack(self.cfs[r].color(self.frame[which][k], 4))      # beside the build: it needs the other cores
        return out

    def features(self, which, W, img=None):
        return features(torch.as_tensor(self.load(which) if img is None else img, device=DEV), torch.as_tensor(self.ok, device=DEV).expand(len(which), -1, -1), W)

    def begin(self):
        """Look for the chosen pictures' points on a thread of its own, beside the build's first steps."""
        self.ahead = ThreadPoolExecutor(1, thread_name_prefix="recon-arm").submit(self.taken)
        return self

    def taken(self):
        """(which pictures the solve takes, their features). Not the gripper's: it moves with the camera."""
        sel = choose(self.place(self.q), self.t, self.rec, self.speed)
        self.along = self.load(sel)         # the wires look at them too
        if self.stopped:
            raise CancelledError
        self.ok = self.ok & ~robotmask.self_mask_from_colour(list(self.along[::len(sel) // 24 + 1]))
        return sel, self.features(sel, t64(self.place(self.q[sel])), self.along)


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


def between(T, R, t, rec):
    """(node before, node after, share of the way) at the times t of the recordings rec, for nodes in the order of (R, T)."""
    t, rec = np.asarray(t, float), np.asarray(rec)
    a, b, s = np.zeros(len(t), int), np.zeros(len(t), int), np.zeros(len(t))
    for r in np.unique(rec):
        k, i = np.flatnonzero(R == r), np.flatnonzero(rec == r)
        j = np.clip(np.searchsorted(T[k], t[i], "right") - 1, 0, max(len(k) - 2, 0))
        a[i], b[i] = k[j], k[np.minimum(j + 1, len(k) - 1)]
        s[i] = np.clip((t[i] - T[a[i]]) / np.maximum(T[b[i]] - T[a[i]], 1e-9), 0, 1)
    return a, b, s


class Line:
    """What line_up() found: ask it for any time of the sweep. Nodes (t, rec), their movements x and covariance cov."""

    def __init__(self, **k):
        self.__dict__.update(k)

    def place(self, q, t, rec, by_joints):
        """base <- camera (n, 4, 4) of any camera on the arm, whose poses by the readings q are by_joints(q)."""
        a, b, s = between(self.t, self.rec, t, rec)
        x = (1 - s)[:, None] * self.x[a] + s[:, None] * self.x[b]
        return (moves(t64(x), self.c) @ t64(by_joints(shift(np.asarray(q, float), self.p)))).cpu().numpy()

    def told(self, P, t, rec):
        """What the equations tell of the places at these times: one sigma of (x, y, z) at the points P, and of the turns."""
        a, b, s = between(self.t, self.rec, t, rec)
        i, j = 6 * a[:, None] + np.arange(6), 6 * b[:, None] + np.arange(6)
        C = lambda u, v: self.cov[u[:, :, None], v[:, None]]
        u, v, m = (1 - s)[:, None, None], s[:, None, None], C(i, j)
        S = u * u * C(i, i) + v * v * C(j, j) + u * v * (m + m.transpose(0, 2, 1))
        S += u * v * np.where(a == b, 0, self.steps[a])[:, None, None] * np.diag(DRIFT ** 2)    # between the nodes it wanders
        return spread_at(S, P - self.c.cpu().numpy())

    def error(self, P, t, rec):
        """One sigma, as errors really are, of (x, y, z), m, of the points P that the cameras at these times show, and of
        their turns, rad."""
        return np.hypot(SPREAD * self.told(P, t, rec), MOMENT)

    def sure(self, W, t, rec):
        """Which cameras W the equations hold sideways and in their turn, where they look at the table: what they see can be
        used. It does not say how large their error is: error() does."""
        P = on_plane(t64(W), t64(np.eye(3)), zeros(len(W), 1, 2), self.plane)[0][:, 0].cpu().numpy()
        e = self.told(P, t, rec)
        return (e[:, :2].max(1) < SURE_M) & (e[:, 5] < np.radians(SURE_DEG))

    def pictures(self, pics, which):
        """The pictures which of pics, each placed by its own look at the solve's points: [dict(W: base <- camera, mm, deg:
        one sigma of its place and turn, points: how many it shows, px: their error)], in the order of which."""
        which = np.asarray(which)
        t, rec, k, n = pics.t[which], pics.rec[which], len(self.F[0]), len(which)
        W0, K = t64(self.place(pics.q[which], t, rec, pics.place)), t64(pics.K)
        f = pics.features(which, W0)
        E = link([torch.cat(x) for x in zip(self.F, f)], torch.cat([self.Wf, W0]), K, pics.wh, self.plane, k)
        p, N = self.point[E[0]], f[0].shape[1]
        i, p = torch.unique(torch.stack([E[1][p >= 0] - k * N, p[p >= 0]]), dim=1)
        ties = i // N, f[0].view(-1, 2)[i], self.X[p], None
        at = torch.arange(n, device=DEV)
        B = Block(W0, K, (none(), none(), zeros(0, 2)), (none(), none(), zeros(0)), [(at, at, zeros(n), W0, by_ties(ties, K, self.c), FINE_M)], self.c, loose=3 * DRIFT)
        B.start(self.plane)
        B.solve(1.0)
        W, S = B.W(), B.spread()
        r = seen(back(W)[ties[0]], K, ties[2], ties[1], self.c)[0].norm(dim=1)
        W, i = W.cpu().numpy(), 6 * np.arange(n)[:, None] + np.arange(6)
        e = SPREAD * np.hypot(self.told(W[:, :3, 3], t, rec), spread_at(S[i[:, :, None], i[:, None]], W[:, :3, 3] - self.c.cpu().numpy()))
        see = [r[(ties[0] == j) & (r < 3)] for j in range(n)]
        return [dict(W=W[j], points=len(see[j]), px=float(see[j].median()) if len(see[j]) else None, mm=1000 * float(np.linalg.norm(e[j, :3])),
                     deg=float(np.degrees(np.linalg.norm(e[j, 3:])))) for j in range(n)]

    def own(self):
        """The solve's own pictures (Pictures.taken's), which need no second look: [dict(W, points)]."""
        return [dict(W=w, points=n) for w, n in zip(self.Wf.cpu().numpy(), (self.point.view(len(self.Wf), -1) >= 0).sum(1).tolist())]


def spread_at(S, r):
    """One sigma of (shift, turn) at r from the point the movements with the covariances S are about."""
    B = np.tile(np.eye(6), (len(S), 1, 1))
    B[:, :3, 3:] = -skew(t64(r)).cpu().numpy()
    return np.sqrt(np.maximum(np.einsum("nij,njk,nik->ni", B, S, B), 0))


def apart(looks, W, K, c, count):
    """How far apart (m, nine in ten points) the fixed cameras place the same things, by the arm's pictures at W; 0 when only
    one can be judged. Each one's points are moved together, as one body, to where those pictures show them. looks: the ties
    of a wide and a narrow search; the one that finds a camera more of them speaks for it: where the camera is right that is
    the narrow one, and a wide one's few false points far from all others would turn the body."""
    M, X = [], []
    for i in range(count):
        ties = max(looks, key=lambda t: int((t[3] == i).sum()))
        k = ties[3] == i
        if not k.any():
            continue
        eq, x = by_ties((ties[0][k], ties[1][k], ties[2][k], None), K, c), np.zeros(6)
        for scale in 2 * COARSE[0] + 2 * COARSE[1]:
            H, g = eq((moves(t64(x[None]), c) @ W).cpu().numpy(), None, scale)
            x = x - np.linalg.solve(H.sum(0)[:6, :6] + np.diag(LOOSE ** -2.0), g.sum(0)[:6] + x / LOOSE ** 2)
        M.append(x)
        X.append((ties[2][k] - c).cpu().numpy())
    X = np.concatenate(X or [np.zeros((0, 3))])
    return max((float(np.quantile(np.linalg.norm((a - b)[:3] + np.cross((a - b)[3:], X), axis=1), 0.9)) for a in M for b in M), default=0.0)


def line_up(plane, pics=None, plates=None, depth=None, more=None, right=LENS, free=False):
    """Where the arm's cameras stood during a sweep: dict(why: None, or a sentence why nothing can be used, and then nothing
    else; line: Line; place, lens, checked: what armdepth needs; scores).

    plane: the table (n, d). pics: Pictures. plates: {fixed camera: armfix.Plate}. depth: the arm's depth frames (q, t, rec,
    place(q)), and more(W, lens, scale, c) their equations against the fixed cameras' surface (armdepth.equations). right:
    their lens is right to this. free: the fixed cameras may stand elsewhere than told; then only their own corrections are the
    answer: dict(why, scores, moves: {camera: T (base -> base)}, cov: (6 k, 6 k) of their movements about the point c, c)."""
    s, p, sources, given = {}, np.zeros(4), [], (plane, pics, plates, depth, more)
    no = lambda why: dict(why=why, scores=s)
    plane, names, plates = (t64(plane[0]), float(plane[1])), list(plates or {}), list((plates or {}).values())
    pics = pics if pics is not None and len(pics.q) else None
    if pics is None and depth is None:
        return no("there is no picture of the arm camera")
    P, hit = on_plane(t64((pics or depth).place((pics or depth).q)), t64(np.eye(3)), zeros(1, 1, 2), plane)
    c = P[hit].mean(0) if hit.any() else plane[0] * -plane[1]
    cn = c.cpu().numpy()
    q, t, rec, K, sel = np.zeros((0, 2)), np.zeros(0), np.zeros(0, int), t64(np.eye(3)), []
    if depth is not None:                                   # a hundred frames, spread over the base's turn, tell the one correction
        o = np.argsort(depth.q[:, 0], kind="stable")
        js = np.sort(o[np.unique(np.linspace(0, len(o) - 1, 100).round().astype(int))])

        def few(W, lens, scale):                            # (the others stand out of the way)
            A = np.tile(np.eye(4), (len(depth.q), 1, 1))
            A[:, 2, 3], A[js] = 9.0, W
            return [x[js] for x in more(A, lens, scale, cn)]
        sources = [(depth.q[js], depth.place, few)]
    if pics is not None:
        sel, F = pics.ahead.result() if pics.ahead else pics.taken()
        q, t, rec, K = pics.q[sel], pics.t[sel], pics.rec[sel], t64(pics.K)
        s["pictures"] = len(sel)
    for scales, how, every in zip(COARSE, TIES, (FIRST, 1)):
        if pics is not None:                                # the first round, which only finds the one correction, needs few
            W0 = t64(pics.place(shift(q, p)))[::every]
            S = shown(plates, W0, K, pics.wh)
            ties = tie([x[::every] for x in F], S, W0, K, *how)
            s["tied"] = len(torch.unique(ties[0]))
        own = [(q[::every], pics.place, by_ties(ties, K, c))] if s.get("tied") else []
        if depth is None and not s["tied"]:
            return no(f"fewer than {LEAST} of the arm camera's {len(sel)} pictures share enough points with a fixed camera's")
        p = common(own + sources, cn, p, scales, right)
    s.update(base_deg=round(float(np.degrees(p[0])), 2), shoulder_deg=round(float(np.degrees(p[1])), 2))
    if np.degrees(np.abs(p[:2])).max() > MAX_DEG:
        return no(f"the joints would be off by more than {MAX_DEG:g} deg")
    # the nodes: every picture, and a depth frame where there is none for seconds
    W0 = pics.place(shift(q, p)) if pics is not None else np.zeros((0, 4, 4))
    nodes, known = [(rec[i], t[i], W0[i], i) for i in range(len(t))], []
    if depth is not None:
        Wd = depth.place(shift(depth.q, p))
        for j in np.lexsort((depth.t, depth.rec)):
            if all(abs(b - depth.t[j]) >= NODE_S for a, b, *_ in nodes if a == depth.rec[j]):
                nodes.append((depth.rec[j], depth.t[j], Wd[j], -1))
    nodes.sort(key=lambda x: x[:2])
    R, T, W0, at = (np.array(x) for x in zip(*nodes))
    turn, far = turned(W0)
    steps = np.r_[np.maximum(np.maximum(turn / STEP_DEG, far / STEP_M), 0.15), 0]
    a = np.flatnonzero(R[1:] == R[:-1])
    steps_ = torch.as_tensor(a, device=DEV), torch.as_tensor(a + 1, device=DEV), t64(steps[a])
    at = torch.as_tensor(np.flatnonzero(at >= 0), device=DEV)       # the pictures' nodes, in their own order
    if depth is not None:
        known = [(*(torch.as_tensor(x, device=DEV) for x in between(T, R, depth.t, depth.rec)), t64(Wd), lambda *y: more(*y, cn), DEPTH_M)]
    W0, sight = t64(W0), (none(), none(), zeros(0, 2))
    if pics is not None:
        i, j, uv, point = tracks(F, link(F, W0[at], K, pics.wh, plane))
        sight = at[i], j, uv
    B = Block(W0, K, sight, steps_, known, c, t64(p[2:]), right=right, free=len(plates) if free else 0)
    for stages, how in zip(STAGES, TIES[1:]):
        if pics is not None:
            if free:                                        # each camera's points where it stands by now
                M = moves(B.y, c)
                own = [tie(F, [x], back(M[f:f + 1]) @ B.W()[at], K, *how) for f, x in enumerate(S)]
                s["seen"] = {m: len(torch.unique((t[2] / SAME_M / 2).round(), dim=0)) for m, t in zip(names, own)}
                if min(s["seen"].values()) < FREE_LEAST:
                    return no(f"a fixed camera shares too few points with the arm camera's pictures: {s['seen']}")
                eq = lambda f, t: lambda *y: by_ties((*t[:2], on(moves(B.y, c)[f], t[2]), None), K, c)(*y)
                B.known = known + [(at, at, zeros(len(at)), W0[at], eq(f, t), FINE_M, f) for f, t in enumerate(own)]
            else:
                if stages is not STAGES[0]:
                    ties = tie(F, S, B.W()[at], K, *how)
                B.known = known + [(at, at, zeros(len(at)), W0[at], by_ties(ties, K, c), FINE_M)]
        B.run(plane, stages)
    if free:
        B.spread()
        return dict(why=None, scores=s, moves=dict(zip(names, moves(B.y, c).cpu().numpy())), cov=B.cov_y, c=cn)
    lens = B.lens.cpu().numpy()
    if abs(lens[0]) > FOCAL_MAX and right is LENS:
        r = line_up(*given, 1e-4 * LENS)
        r["scores"]["focal_asked_pct"] = round(100 * float(lens[0]), 2)
        return r
    L = Line(t=T, rec=R, steps=steps, p=p, c=c, plane=plane, x=B.x.cpu().numpy(), cov=B.spread())
    if pics is not None:
        now = torch.full((len(point) + 1,), -1, device=DEV)         # (the last one is for no point)
        now[B.kept] = torch.arange(len(B.kept), device=DEV)
        L.F, L.Wf, L.X, L.point = F, B.W()[at], B.X, now[point]
        far = apart([tie(F, S, L.Wf, K, *how, sure=True) for how in TIES[::2]], L.Wf, K, c, len(plates))
        s.update(points=len(B.X), tied=len(torch.unique(ties[0])), tied_to={m: len(torch.unique(ties[0][ties[3] == i])) for i, m in enumerate(names)},
                 fixed_apart_mm=round(1000 * far, 1))
        if far > APART_M:
            return no(f"the fixed cameras contradict each other: seen from the arm, they put the same things {1000 * far:.0f} mm apart")
    out = dict(why=None, line=L, place=L.place, lens=lens, scores=s)
    if depth is not None:
        s.update(focal_pct=round(100 * float(lens[0]), 2), k1=round(float(lens[1]), 3))
        out["checked"] = L.sure(L.place(depth.q, depth.t, depth.rec, depth.place), depth.t, depth.rec)
    return out
