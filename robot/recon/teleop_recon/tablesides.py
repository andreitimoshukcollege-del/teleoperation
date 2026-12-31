"""The table's straight sides, from the fixed cameras' stills: the depth says where a side is (the table's plane ends and the
rays go on below it), the colour says exactly where. A side no camera saw is not made up, and one that isn't straight is
given back as the border's own points."""
from dataclasses import dataclass, field
import cv2
import numpy as np
from .surfaces import plane_basis

ON_M, BELOW_M = 0.008, 0.015    # a point this near the plane is the table; this far under it, the ray went past its side
GAP_PX = 14                     # between the last point on the table and the first past it the depth has this many bad ones
GAP_M = 0.045                   # ... and they span no more than this
FAR_M = 2.5                     # what lies further from the camera is not measured well enough
TURN_DEG, NEAR_M = 0.5, 0.006   # the search's step in direction, and how near its line a border point lies
FACING = 0.5                    # of a border point's own outward direction (cosine): the other side of a strip is another side
MIN_M, JOIN_M = 0.20, 0.03      # a side is seen over this much, in stretches with no larger hole than this
STEP_M, BLOCK_M = 0.004, 0.04   # the colour is read across the side this often, and averaged over this much of it
FINE_M = 0.0005                 # ... at offsets this fine
SLOPE = 0.020                   # how much the side may turn from the depth's line (rad)
BLUR_PX = 0.9                   # the pictures' own blur
CONTRAST = 0.03                 # a step of light (of 1) that counts half
SHARE = 0.5                     # of the blocks have their step on the line, or the colour has not read it
RIVAL = 0.85                    # a second line nearly as good: the colour does not decide
AGREE_M = 0.006                 # two cameras' lines further apart than this are not the same line
BEYOND, ANY_BEYOND = 0.25, 0.5  # of the plane just past a side looks like table: that camera has no say, or there is no side
APART_M = 0.010                 # two cameras, or a camera's colour and depth, further apart than this: no side; nor one so unsure
OPEN_SD_M = 0.008               # how unsure the table's end is where the depth has nothing past it
INSIDE = 0.3                    # ... and this much of it just inside is table: a wall crosses the plane in a thin strip only
BEND_M = 0.005                  # the middle of a side this far off the line through its ends: it is not straight
STEP_BEND_M = 0.0025            # ... and a step in the picture this far: it has read more than one line
ROUND_M, TURN_M = 0.10, 0.04     # past a side's end the border runs on over this much, no further inward: it is a curve's
TURN = 0.87                     # two sides of a table turn further than this from each other (cosine)
PATCH_M = 0.05                  # the depth's errors go together over this much of a side
EYE_M = 0.0015                  # what a camera's place in the calibration puts a line off that it alone saw
MIN_SD_M = 0.0005


@dataclass
class Side:
    """a, b: its ends (as far as it was seen), out: away from the table; base frame, on the plane, m. seen: [from, to] along
    a to b (m), by: camera -> dict(length m, off m (its own line from this one, at the middle), px (the same in its
    picture), colour: its picture has the line), sd: how far off the line may be (m, one sigma, at its worse end), bend."""
    a: np.ndarray
    b: np.ndarray
    out: np.ndarray
    seen: list
    by: dict = field(default_factory=dict)
    sd: float = 0.0
    bend: float = 0.0


class Eye:
    """One fixed camera over the plane: depth and colour with K and T (base to camera), in the plane's own axes."""

    def __init__(self, name, n, d, depth, colour=None):
        self.name, self.n, self.d = name, np.asarray(n, float), float(d)
        self.u, self.v = plane_basis(self.n)
        self.o = -self.d * self.n
        self.K, self.T, self.depth = np.asarray(depth["K"], float), np.asarray(depth["T"], float), np.asarray(depth["depth"], np.float32)
        self.colour = colour
        self.X = self.up = None

    def at(self, uv):
        return self.o + uv[:, :1] * self.u + uv[:, 1:] * self.v

    def project(self, uv, K, T):
        p = self.at(uv) @ T[:3, :3].T + T[:3, 3]
        z = np.maximum(p[:, 2:], 1e-6)
        return p[:, :2] / z * [K[0, 0], K[1, 1]] + [K[0, 2], K[1, 2]], p[:, 2]

    def cross(self):
        """For every depth pixel: where its ray meets the plane (h, w, 2; m), and how high over the plane what it hit is
        (nan: no depth, or the plane is not in front of it)."""
        h, w = self.depth.shape
        R, C = self.T[:3, :3], -self.T[:3, :3].T @ self.T[:3, 3]
        x, y = (np.arange(w) - self.K[0, 2]) / self.K[0, 0], (np.arange(h) - self.K[1, 2]) / self.K[1, 1]
        m = R @ self.n                                          # the normal in the camera's axes
        fall = m[0] * x[None] + m[1] * y[:, None] + m[2]        # ... along each ray, per metre of depth
        hc = C @ self.n + self.d
        z = np.where(fall < -1e-3, -hc / np.minimum(fall, -1e-3), np.nan)
        a, b = R @ self.u, R @ self.v
        c = C - self.o
        U = c @ self.u + z * (a[0] * x[None] + a[1] * y[:, None] + a[2])
        V = c @ self.v + z * (b[0] * x[None] + b[1] * y[:, None] + b[2])
        up = np.where(self.depth > 0, hc + self.depth * fall, np.nan)
        up[~(z < FAR_M)] = np.nan
        return np.stack([U, V], -1), up

    def border(self, open=False):
        """Where the table ends in the depth picture: (n, 2) places, (n, 2) outward directions (both on the plane), (n,)
        how much of the border each stands for (m), (n,) how unsure each is (m). The bad points at a jump in depth lie past
        the edge, so the edge is half a pixel past the last good one. open: where the depth has nothing past the table instead."""
        if self.X is None:
            self.X, self.up = self.cross()
        X, up = self.X, self.up
        on, below, known = np.abs(up) < ON_M, up < -BELOW_M, ~np.isnan(up)
        whole = on
        on = cv2.morphologyEx(on.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0
        out = []
        for dy, dx in ((0, 1), (0, -1), (1, 0), (-1, 0)):
            y, x = np.nonzero(on)
            k = (y + dy * (GAP_PX + 1) >= 0) & (y + dy * (GAP_PX + 1) < on.shape[0]) & (x + dx * (GAP_PX + 1) >= 0) & (x + dx * (GAP_PX + 1) < on.shape[1])
            y, x = y[k], x[k]
            k = ~on[y + dy, x + dx]
            y, x = y[k], x[k]
            if open:
                k = ~np.any([known[y + dy * s, x + dx * s] | whole[y + dy * s, x + dx * s] for s in range(1, GAP_PX + 2)], axis=0)
                y, x = y[k], x[k]
                p, q = X[y, x], X[y + dy, x + dx]
                t = X[np.minimum(y + abs(dx), on.shape[0] - 1), np.minimum(x + abs(dy), on.shape[1] - 1)] - p
                k = np.isfinite(p).all(1) & np.isfinite(q).all(1) & np.isfinite(t).all(1)
                p, q, t = p[k], q[k], t[k]
                g = np.linalg.norm(q - p, axis=1)
                out.append(np.c_[(p + q) / 2, (q - p) / np.maximum(g, 1e-9)[:, None], np.linalg.norm(t, axis=1), np.full(len(p), OPEN_SD_M)])
                continue
            past = np.zeros(len(y), int)
            stop = np.zeros(len(y), bool)
            for s in range(1, GAP_PX + 2):
                q = y + dy * s, x + dx * s
                stop |= (past == 0) & on[q]
                past[(past == 0) & below[q] & ~stop] = s
            k = past > 0
            y, x, f = y[k], x[k], past[k]
            p, q = X[y, x], X[y + dy * f, x + dx * f]
            t = X[np.minimum(y + abs(dx), on.shape[0] - 1), np.minimum(x + abs(dy), on.shape[1] - 1)] - p      # to the next row
            g = np.linalg.norm(q - p, axis=1)
            k = g < GAP_M
            p, q, t, g = p[k], q[k], t[k], g[k]
            out.append(np.c_[p + (q - p) / (2 * f[k])[:, None], (q - p) / np.maximum(g, 1e-9)[:, None], np.linalg.norm(t, axis=1), g / f[k] / 2 + g * (f[k] - 1) / f[k] / 4])
        return np.concatenate(out) if out else np.zeros((0, 6))

    def table(self, p, q, out, seen, near, far, known=False):
        """The share of the plane near to far (m) past the seen stretches that this camera measures as table (nan: it sees
        none of it). known: the share it measures at all."""
        L = np.linalg.norm(q - p)
        t = np.concatenate([np.arange(a, b, 0.01) for a, b in seen])
        P = (p + t[:, None] * (q - p) / L)[:, None] + np.linspace(near, far, 5)[None, :, None] * out
        xy, z = self.project(P.reshape(-1, 2), self.K, self.T)
        xy = np.round(xy).astype(int)
        h, w = self.up.shape
        k = (z > 0) & (xy >= 0).all(1) & (xy[:, 0] < w) & (xy[:, 1] < h)
        up = self.up[xy[k, 1], xy[k, 0]]
        if known:
            return float((~np.isnan(up)).mean()) if len(up) else np.nan
        return float((np.abs(up) < ON_M).sum() / (~np.isnan(up)).sum()) if (~np.isnan(up)).any() else np.nan

    def line(self, p, q, out, seen, sd):
        """The straight step in the picture nearest the line p to q (its ends), within what the depth leaves open (sd) ->
        (offsets along out at both ends (m), their sd (2,), px per m at the middle) or None."""
        if self.colour is None:
            return None
        K, T, I, ok = self.colour["K"], self.colour["T"], self.colour["img"], self.colour.get("valid")
        L = np.linalg.norm(q - p)
        e = (q - p) / L
        t = np.concatenate([np.arange(a + STEP_M, b - STEP_M, STEP_M) for a, b in seen])
        near = 2.5 * sd + 0.002
        c, z = self.project(p + t[:, None] * e, K, T)
        f, _ = self.project(p + t[:, None] * e + 0.001 * out, K, T)
        g, _ = self.project(p + (t[:, None] + 0.001) * e, K, T)
        s = g - c
        m = np.stack([s[:, 1], -s[:, 0]], 1) / np.maximum(np.linalg.norm(s, axis=1), 1e-9)[:, None]
        r = ((f - c) * m).sum(1) * 1000                         # px across the line in the picture, per m on the plane
        m, r = m * np.sign(r)[:, None], np.abs(r)
        h, w = I.shape[:2]
        k = (z > 0) & (r > 100) & (c > 12).all(1) & (c[:, 0] < w - 12) & (c[:, 1] < h - 12)
        if k.sum() < 10:
            return None
        t, c, m, r = t[k], c[k], m[k], r[k]
        x = np.arange(-near, near + FINE_M / 2, FINE_M)
        w = np.arange(-9, 10) * 0.3
        w = w * np.exp(-(w / BLUR_PX) ** 2 / 2)
        half = min(int(np.ceil((near * r.max() + 3) / 0.3)), 200)
        o = np.arange(-half, half + 1) * 0.3
        P = (c[:, None] + o[None, :, None] * m[:, None]).astype(np.float32)
        J = cv2.remap(I, P[..., 0], P[..., 1], cv2.INTER_LINEAR).astype(np.float32) / 255
        J = cv2.filter2D(J.reshape(len(t), -1, 3), -1, (w / np.abs(w).sum() * 2)[None].astype(np.float32), borderType=cv2.BORDER_REPLICATE)
        if ok is not None:
            see = cv2.remap(np.asarray(ok).astype(np.uint8), P[..., 0], P[..., 1], cv2.INTER_NEAREST) > 0
            see = see[:, ::10].all(1)
            t, r, J = t[see], r[see], J[see]
        if len(t) < 10:
            return None
        at = np.clip(x[None] * r[:, None] / 0.3 + half, 0, 2 * half - 1e-3)
        i = at.astype(int)
        fr = (at - i)[..., None].astype(np.float32)
        n = np.arange(len(t))[:, None]
        G = J[n, i] * (1 - fr) + J[n, i + 1] * fr               # (stations, offsets, 3): the step to brighter, outward
        b = np.unique((t / BLOCK_M).astype(int), return_inverse=True)[1]
        cnt = np.bincount(b)
        B = np.stack([np.add.reduceat(G, np.r_[0, np.cumsum(cnt)[:-1]], axis=0)[j] / cnt[j] for j in range(len(cnt)) if cnt[j] >= 5]) if (cnt >= 5).any() else np.zeros((0, len(x), 3))
        tb = np.array([t[b == j].mean() for j in range(len(cnt)) if cnt[j] >= 5])
        rb = np.array([r[b == j].mean() for j in range(len(cnt)) if cnt[j] >= 5])
        if len(tb) < 4:
            return None
        S = np.linalg.norm(B, axis=2)
        S = S / (S + CONTRAST)                                  # no block outvotes the others by its contrast
        mid = tb.mean()
        turns = np.linspace(-SLOPE, SLOPE, 13)
        Q = np.zeros((len(turns), len(x)))
        for j, a in enumerate(turns):
            Q[j] = np.mean([np.interp(x + a * (tj - mid), x, s, 0, 0) for tj, s in zip(tb, S)], 0)
        W = Q * np.exp(-(x / sd) ** 2 / 2 * 0.5 - (turns[:, None] / SLOPE) ** 2 / 2)
        top = W.max(0)
        j, i = np.unravel_index(W.argmax(), W.shape)
        for _ in range(len(x)):                                 # up to the step itself: what the depth thinks only picks it
            a = [(Q[j2, i2], j2, i2) for j2 in range(max(j - 1, 0), min(j + 2, len(turns))) for i2 in range(max(i - 1, 0), min(i + 2, len(x)))]
            if max(a)[0] <= Q[j, i]:
                break
            j, i = max(a)[1:]
        far = np.abs(x - x[i]) > max(0.003, 2.5 / np.median(rb))
        peak = far & (top >= np.r_[0, top[:-1]]) & (top >= np.r_[top[1:], 0])
        if peak.any() and top[peak].max() > RIVAL * top[i] or i in (0, len(x) - 1):
            return None
        # each block's own step near that line, and the line through them
        want = x[i] + turns[j] * (tb - mid)
        off, good = np.zeros(len(tb)), np.zeros(len(tb), bool)
        for k in range(len(tb)):
            reach = np.abs(x - want[k]) <= max(0.0015, 2.0 / rb[k])
            if not reach.any():
                continue
            c = np.flatnonzero(reach)[S[k][reach].argmax()]
            if 0 < c < len(x) - 1 and S[k][c] > 0.25 and S[k][c] >= max(S[k][c - 1], S[k][c + 1]):
                a0, a1, a2 = S[k][c - 1:c + 2]
                off[k], good[k] = x[c] + FINE_M * 0.5 * (a0 - a2) / min(a0 - 2 * a1 + a2, -1e-9), True
        if good.sum() < 4 or good.mean() < SHARE:
            return None
        F, sig = np.stack([1 - tb / L, tb / L], 1), np.maximum(0.3 / rb, 0.0003)
        w = good / sig
        for _ in range(8):
            ab = np.linalg.lstsq(F * w[:, None], off * w, rcond=None)[0]
            res = (off - F @ ab)
            s = max(1.48 * np.median(np.abs(res[good])), 0.0002)
            w = good / sig / np.sqrt(1 + (res / (1.5 * s)) ** 2)
        cov = np.linalg.pinv((F * (good / np.hypot(s, sig))[:, None]).T @ (F * (good / np.hypot(s, sig))[:, None]))
        bend = np.polyfit((tb[good] - mid) / L, off[good], 2, w=w[good])[0] / 4 if good.sum() >= 6 else 0.0
        return ab, np.sqrt(np.diag(cov)), float(np.median(rb)), float(bend)


def stretches(t, half):
    """Where along a line its border points stand, holes up to JOIN_M closed: [[from, to], ...]."""
    i = np.argsort(t)
    t, half = t[i], half[i]
    cut = np.flatnonzero(np.diff(t) > JOIN_M)
    return [[float(t[a] - half[a]), float(t[b] + half[b])] for a, b in zip(np.r_[0, cut + 1], np.r_[cut, len(t) - 1]) if b > a]


def hold(ab, sd, L, at):
    """An offset and its sd at one place of a line, from those at its ends (their errors run against each other)."""
    f = at / L
    return ab[0] * (1 - f) + ab[1] * f, np.hypot(sd[0] * (1 - f), sd[1] * f)


def find(n, d, eyes, colour=True):
    """The table's straight sides on the plane n x + d = 0. eyes: name -> dict(depth=dict(K, T, depth), colour=dict(K, T, img
    (rgb), valid) or None); T: base to camera, m. -> [Side], the border's points no side explains (n, 3)."""
    E = [Eye(c, n, d, e["depth"], e.get("colour")) for c, e in eyes.items()]
    B = [e.border() for e in E]
    who = np.concatenate([np.full(len(b), i) for i, b in enumerate(B)])
    B = np.concatenate(B)
    sides = search(E, B, who, colour, [])
    if colour:                                                  # where the depth just stops, the colour has to show the side
        O = [e.border(open=True) for e in E]
        sides = search(E, np.concatenate([B, *O]), np.concatenate([who, *(np.full(len(b), i) for i, b in enumerate(O))]), colour, sides, True)
    # what ends outside a longer side it runs along is a sheet that lies over that side
    far = lambda s: sum(b - a for a, b in s.seen)
    sides = [s for s in sides if not any(far(k) > far(s) and k.out @ s.out > 0.9 and ((s.a + s.b) / 2 - k.a) @ k.out > 3 * NEAR_M for k in sides)]
    # ... and what runs beside a longer one, nearer than two sides can be, is the same side read a second time
    sides = [s for s in sides if not any(far(k) > far(s) and k.out @ s.out > 0.9 and abs(((s.a + s.b) / 2 - k.a) @ k.out) <= 3 * NEAR_M for k in sides)]
    # sides that meet at a slight turn are the chords of a curve
    def chord(s, k):
        return s is not k and TURN < k.out @ s.out < 1 - 1e-4 and min(np.linalg.norm(x - y) for x in (s.a, s.b) for y in (k.a, k.b)) < ROUND_M
    sides = [s for s in sides if not any(chord(s, k) for k in sides)]
    explained = np.zeros(len(B), bool)
    e = E[0]
    for s in sides:
        o = np.array([s.out @ e.u, s.out @ e.v])
        explained |= (np.abs((B[:, :2] - [(s.a - e.o) @ e.u, (s.a - e.o) @ e.v]) @ o) < 2 * NEAR_M) & (B[:, 2:4] @ o > 0)
    return sides, e.at(B[~explained, :2])


def search(E, B, who, colour, sides, open=False):
    """The straight lines the border points B lie on, longest first, that settle() holds for sides; added to those there are."""
    left, sides, e = np.ones(len(B), bool), list(sides), E[0]
    for s in sides:
        o = np.array([s.out @ e.u, s.out @ e.v])
        left &= ~((np.abs((B[:, :2] - [(s.a - e.o) @ e.u, (s.a - e.o) @ e.v]) @ o) < 6 * NEAR_M) & (B[:, 2:4] @ o > FACING))
    ang = np.arange(0, 360, TURN_DEG) * np.pi / 180
    N = np.stack([np.cos(ang), np.sin(ang)], 1)
    i, j = np.nonzero(B[:, 2:4] @ N.T > FACING)                 # every point's votes: for the lines it may face
    bins = np.round(((B[i, :2] * N[j]).sum(1) + 4) / (NEAR_M / 2)).astype(int)
    m = int(bins.max(initial=0)) + 3
    bins, vote = bins + j * m, B[i, 4]
    votes, counted = np.zeros(m * len(N)), np.zeros(len(B), bool)
    while left.sum() > 10:
        # the direction and place most of the border agrees with (two cameras' votes for one stretch count once each)
        for k, sign in ((left & ~counted, 1), (counted & ~left, -1)):
            if k.any():
                votes += sign * np.bincount(bins[k[i]], vote[k[i]], m * len(N))
        counted = left.copy()
        P, H = B[left, :2], votes.reshape(len(N), m)
        H = H + np.pad(H, ((0, 0), (1, 0)))[:, :-1] + np.pad(H, ((0, 0), (0, 1)))[:, 1:]
        j, k = np.unravel_index(H.argmax(), H.shape)
        if H[j, k] < MIN_M / 2:
            break
        o, c = N[j], k * NEAR_M / 2 - 4
        for tol in (2 * NEAR_M, 1.5 * NEAR_M, NEAR_M, NEAR_M):
            q = left & (np.abs(B[:, :2] @ o - c) < tol) & (B[:, 2:4] @ o > FACING)
            if q.sum() < 6:
                break
            ww = B[q, 4] / np.hypot(B[q, 5], 0.002) ** 2
            mid = np.average(B[q, :2], 0, ww)
            Y = (B[q, :2] - mid) * np.sqrt(ww)[:, None]
            v = np.linalg.eigh(Y.T @ Y)[1][:, 0]
            o = v * np.sign(v @ o)
            c = mid @ o
        if q.sum() < 6:
            left[np.flatnonzero(left)[np.abs(P @ N[j] - k * NEAR_M / 2 + 4) < NEAR_M]] = False
            continue
        side = settle(E, B, who, q, o, c, colour, open)
        left &= ~q
        if side:
            e, o = E[0], np.array([side.out @ E[0].u, side.out @ E[0].v])
            left &= ~((np.abs((B[:, :2] - [(side.a - e.o) @ e.u, (side.a - e.o) @ e.v]) @ o) < 3 * NEAR_M) & (B[:, 2:4] @ o > FACING))
            sides.append(side)
    return sides


def settle(E, B, who, q, o, c, colour, open=False):
    """A line of border points (q) with direction o and place c: the side it is, held by the pictures; None: it is none.
    open: the depth has nothing past it, so a picture must show it."""
    e = np.array([-o[1], o[0]])
    seen = stretches(B[q, :2] @ e, B[q, 4] / 2)
    seen = [s for s in seen if s[1] - s[0] > 0.02]
    if sum(b - a for a, b in seen) < MIN_M:
        return None
    t0, t1 = seen[0][0], seen[-1][1]
    L = t1 - t0
    s, off = B[:, :2] @ e, B[:, :2] @ o - c
    on = 0
    for past in (t0 - s, s - t1):                               # at a corner the border turns away at once
        k = (past > 0.015) & (past < 0.015 + ROUND_M) & (off > -TURN_M) & (off < NEAR_M)
        if len(np.unique((past[k] * 100).astype(int))) > 60 * ROUND_M and np.median(off[k]) < -NEAR_M / 2:
            on += 1
            both = np.flatnonzero(k | q)                        # ... and one arc goes through the side and what follows
            arc = np.polyfit(s[both] - s[both].mean(), off[both], 2)
            if np.median(np.abs(off[k] - np.polyval(arc, s[k] - s[both].mean()))) < NEAR_M / 2 or on == 2:
                return None
    p, r = c * o + t0 * e, c * o + t1 * e
    seen = [[a - t0, b - t0] for a, b in seen]
    past = [x.table(p, r, o, seen, 0.012, 0.040) for x in E]
    within = [x.table(p, r, o, seen, -0.150, -0.070) for x in E]
    if np.nanmax([*past, 0]) > ANY_BEYOND or np.nanmax([*within, 0]) < INSIDE:
        return None
    if open and np.nanmax([*(x.table(p, r, o, seen, 0.012, 0.040, True) for x in E), 0]) > BEYOND:
        return None
    by, got = {}, []
    for i, x in enumerate(E):
        m = q & (who == i)
        if m.sum() < 6 or past[i] > BEYOND:
            continue
        own = [s for s in stretches(B[m, :2] @ e - t0, B[m, 4] / 2) if s[1] - s[0] > 0.02]
        if not own:
            continue
        res = B[m, :2] @ o - c
        # its own line through its points: a point's error is the scatter or its own, the neighbours' go together
        ww = B[m, 4] / np.maximum(B[m, 5], 0.002) ** 2
        along = B[m, :2] @ e - t0
        off = float(np.average(res, weights=ww))
        F = np.stack([1 - along / L, along / L], 1)
        length = sum(b - a for a, b in own)
        sd = np.maximum(max(1.48 * float(np.median(np.abs(res - off))), 0.002), B[m, 5])
        W = (F / sd[:, None] ** 2 * (max(length / PATCH_M, 1) * B[m, 4] / B[m, 4].sum())[:, None]).T
        cov = np.linalg.inv(W @ F + np.eye(2) / 0.05 ** 2)
        line = cov @ (W @ res)
        sag = np.polyfit(along / L - 0.5, res, 2, w=np.sqrt(ww))[0] / 4 * (length / L) ** 2 if length > MIN_M else 0.0
        sds, sd = np.hypot(np.sqrt(np.diag(cov)), np.median(sd) / 2), float(np.median(sd))
        ln = x.line(p + off * o, r + off * o, o, [[0.0, L]] if open else own, sd) if colour else None
        if ln is not None and abs(ln[3]) > STEP_BEND_M:
            ln = None
        mid = float(np.mean([own[0][0], own[-1][1]]))
        if ln is None:
            got.append(dict(i=i, depth=line, ab=line, sd=sds, colour=False, mid=mid, length=length, px=np.nan, bend=float(sag)))
        else:
            got.append(dict(i=i, depth=line, ab=ln[0] + off, sd=ln[1], colour=True, mid=mid, length=length, px=ln[2], bend=ln[3]))
    if not got:
        return None
    use = [g for g in got if g["colour"]] or got
    if open and not use[0]["colour"] or sum(g["length"] for g in got) < MIN_M:
        return None
    lines = [(g["ab"], g["sd"], g["mid"]) for g in got] + [(g["depth"], g["sd"], g["mid"]) for g in got]
    if any(abs(hold(v, s, L, at)[0] - hold(w, s, L, at)[0]) > APART_M for v, s, at in lines for w, _, _ in lines):
        return None
    if len(use) == 2 and use[0]["colour"]:
        g, h = use
        at = np.clip((g["mid"] + h["mid"]) / 2, 0, L)
        if abs(hold(g["ab"], g["sd"], L, at)[0] - hold(h["ab"], h["sd"], L, at)[0]) > AGREE_M:       # one of them read another line
            use = [min(use, key=lambda g: abs(g["ab"].mean() - np.mean([k["ab"].mean() for k in got if k is not g] or [0])))]
    # the joint line: each camera's own at the ends of what it saw, each with its place's error
    A, y, w = [], [], []
    for g in use:
        for f in (0.0, 1.0):
            v, s = hold(g["ab"], g["sd"], L, f * L)
            A.append([1 - f, f]), y.append(v), w.append(1 / np.hypot(s, EYE_M))
    A, y, w = np.array(A), np.array(y), np.array(w)
    ab = np.linalg.lstsq(A * w[:, None], y * w, rcond=None)[0]
    sd = np.sqrt(np.diag(np.linalg.pinv((A * w[:, None]).T @ (A * w[:, None]))))
    if len(use) == 2:
        sd = np.maximum(sd, [abs(use[0]["ab"][k] - use[1]["ab"][k]) / 2 for k in (0, 1)])
    bend = max((g["bend"] for g in use), key=abs)
    if abs(bend) > BEND_M or sd.max() > APART_M:
        return None
    a, b = p + ab[0] * o, r + ab[1] * o
    x = E[0]
    n3 = lambda s: s[0] * x.u + s[1] * x.v
    t = (b - a) / np.linalg.norm(b - a)
    out = np.array([t[1], -t[0]])
    out = out * np.sign(out @ o)
    for g in got:
        v = hold(g["ab"], g["sd"], L, g["mid"])[0] - hold(ab, sd, L, g["mid"])[0]
        by[E[g["i"]].name] = dict(length=g["length"], off=float(v), px=float(v * g["px"]), colour=g["colour"])
    return Side(*x.at(np.stack([a, b])), n3(out), seen, by, float(max(sd.max(), MIN_SD_M)), float(bend))
