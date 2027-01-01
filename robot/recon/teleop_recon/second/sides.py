"""The sides of a body moved to where the pictures want them.

A body of any kind stretches along three axes, slides on the table and turns about the vertical; its foot stays on what it stands
on and what is round stays round. Every point of its visible outline looks along its normal for the edge of the thing's mask,
every measured point near it for its surface; both say how far the side behind them should move. All sides are solved together,
robustly, each picture free to lie a little off as a whole. A side that nothing speaks for stays where it was. Whether the body
is any better there is for the score to say (explain.py)."""
import cv2
import numpy as np

from . import explain

REACH_M = 0.060          # no side is looked for further away than this in one round
ROUND = 0.04             # a shadow whose widths differ by less than this share is a circle
VIEW_M = 0.003           # a picture lies off sideways by this (one sigma)
FREE_M = 0.040           # a side is held to its place this weakly: one picture that sees it outweighs it
FRONT_M = 0.005          # measured surface this far in front of the ground, and of other things, is the thing's
WORTH = 20               # this many points of one picture count as independent
STANDS_M = 0.012         # a foot this near to the table stands on it
CUTS_M = (0.030, 0.020, 0.012, 0.008, 0.006, 0.005)   # round by round: a deviation over this is not this side's


class Frame:
    """A body's axes, and what may move of it: theta = (lo0, hi0, lo1, hi1, foot, top) in m and the yaw in rad."""

    def __init__(self, V, axes, one):
        """axes: the first axis' turn about the vertical (degrees); one: a single size, the body's proportions stay."""
        P = np.asarray(V, float)
        a = np.radians(axes)
        self.U = np.array([[np.cos(a), np.sin(a), 0], [-np.sin(a), np.cos(a), 0], [0, 0, 1]])
        Q = P @ self.U.T
        self.lo, self.hi = Q.min(0), Q.max(0)
        w = np.stack([np.ptp(Q[:, [i, j]] @ np.stack([np.cos(b := np.arange(12) * np.pi / 12), np.sin(b)]), axis=0) for i, j in ((0, 1), (0, 2), (1, 2))])
        size = np.array([[-1, 1, 0, 0, 0, 0, 0], [0, 0, -1, 1, 0, 0, 0], [0, 0, 0, 0, -1, 1, 0]], float)
        held = [size[i] - size[j] for k, (i, j) in enumerate(((0, 1), (0, 2), (1, 2))) if np.ptp(w[k]) < ROUND * w[k].max()]
        if np.ptp(w[0]) < ROUND * w[0].max():
            held.append(np.eye(7)[6])                       # its turn means nothing
        self.held = np.array(held).reshape(-1, 7)
        if one:
            L = np.maximum(self.hi - self.lo, 1e-3)
            self.held = np.vstack([self.held, (size[0] / L[0] - size[1] / L[1]) * .1, (size[0] / L[0] - size[2] / L[2]) * .1])
        self._free()

    def hold(self, i):
        """Side i stays where it is."""
        self.held = np.vstack([self.held, np.eye(7)[i]])
        self._free()

    def _free(self):
        A = self.held
        self.free = np.linalg.svd(A)[2][np.linalg.matrix_rank(A):].T if len(A) else np.eye(7)

    def jac(self, P):
        """(n, 3, 7): how the points P of the body move with theta."""
        Q = P @ self.U.T
        u = np.clip((Q - self.lo) / np.maximum(self.hi - self.lo, 1e-6), 0, 1)
        J, c = np.zeros((len(P), 3, 7)), (self.lo + self.hi) / 2
        for k in range(3):
            J[:, k, 2 * k], J[:, k, 2 * k + 1] = 1 - u[:, k], u[:, k]
        J[:, 0, 6], J[:, 1, 6] = -(Q - c)[:, 1], (Q - c)[:, 0]
        return np.einsum("ji,njk->nik", self.U, J)

    def move(self, V, th):
        Q, c, s, k = np.asarray(V, float) @ self.U.T, (self.lo + self.hi) / 2, np.sin(th[6]), np.cos(th[6])
        size, lo = np.maximum(self.hi - self.lo, 1e-6), np.asarray(th[0:6:2])
        Q = self.lo + lo + (Q - self.lo) * np.maximum((size + np.asarray(th[1:6:2]) - lo) / size, .2)
        return ((Q - c) @ np.array([[k, s, 0], [-s, k, 0], [0, 0, 1]]) + c) @ self.U


def measured(region):
    """What each depth picture measured of the thing: [(points, directions of their rays, prior of the picture's place)]."""
    out = []
    for k, a, b in zip(region.looks, region.cuts, region.cuts[1:]):
        if k.depth is None:
            continue
        d, r = k.depth.ravel(), region.rays[a:b]
        i = np.flatnonzero((d > 0) & (d < region.ground[a:b] - FRONT_M) & (d < region.others[a:b] - FRONT_M))
        if len(i) < explain.MIN_PX:
            continue
        i = i[::max(1, len(i) // 250)]
        D = r[i, 3:].astype(float)
        m = D.mean(0) / np.linalg.norm(D.mean(0))
        out.append((r[i, :3] + d[i, None] * D, D, np.linalg.inv(VIEW_M ** 2 * np.eye(3) + k.cam.shift ** 2 * np.outer(m, m)), k.cam))
    return out


def floor(region):
    """The height of the ground here."""
    g = np.isfinite(region.ground)
    return float(np.median((region.rays[g, :3] + region.rays[g, 3:] * region.ground[g, None])[:, 2])) if g.any() else -np.inf


def outlines(region, V, F, frame):
    """One round's equations from the masks: [(J, N, r, sigma, prior)], r (m) = J theta + N slide."""
    t, _ = explain.cast(explain.caster([(V, F)]), region.rays, 1)
    out = []
    for k, a, b in zip(region.looks, region.cuts, region.cuts[1:]):
        if k.mask is None:
            continue
        z, oth, rays = t[a:b].reshape(k.shape), region.others[a:b].reshape(k.shape), region.rays[a:b].reshape(*k.shape, 6).astype(float)
        hit = np.isfinite(z)
        S = hit & (z < oth)
        if S.sum() < 12 or (S & (k.mask | k.ignore)).sum() < explain.NEAR_BODY * S.sum() or not (S & k.mask).any():
            continue
        to = cv2.GaussianBlur(explain.signed(S).astype(np.float32), (0, 0), 1.0)
        y, x = np.nonzero(explain.rim(S) & ~explain.grown(k.ignore | (hit & (z >= oth))))
        if len(x) < 8:
            continue
        gy, gx = np.gradient(to)
        n = -np.c_[gx[y, x], gy[y, x]]
        n /= np.maximum(np.linalg.norm(n, axis=1), 1e-6)[:, None]
        s = np.arange(-int(min(REACH_M / k.mm, 60)) - .5, min(REACH_M / k.mm, 60) + 1, .5)
        X, Y = (x[:, None] + n[:, :1] * s).astype(np.float32), (y[:, None] + n[:, 1:] * s).astype(np.float32)
        at = lambda im: cv2.remap(im.astype(np.float32), X, Y, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        f, ig = at(k.to_mask), at(k.ignore) > .3
        c = (f[:, :-1] > 0) & (f[:, 1:] <= 0)
        far = np.where(c, np.abs(s[:-1] + .25 - .5), np.inf)
        j = far.argmin(1)
        i = np.arange(len(j))
        r = s[j] + .5 * f[i, j] / np.maximum(f[i, j] - f[i, j + 1], 1e-6) - .5
        cum = np.cumsum(ig, 1)
        o = np.abs(s).argmin()
        ok = np.isfinite(far[i, j]) & (cum[i, np.maximum(j + 1, o)] - cum[i, np.minimum(j, o)] == 0) & ~ig[:, o]
        if ok.sum() < 8:
            continue
        x, y, n, r = x[ok], y[ok], n[ok], r[ok]
        ex, ey = rays[0, 1, 3:] - rays[0, 0, 3:], rays[1, 0, 3:] - rays[0, 0, 3:]
        px = np.linalg.norm(ex)
        ex, ey = ex / px, ey / np.linalg.norm(ey)
        d, depth = rays[y, x, 3:], z[y, x]
        J = frame.jac(rays[y, x, :3] + depth[:, None] * d)
        w = n[:, :1] * ex + n[:, 1:] * ey
        w = w - (w * d).sum(1)[:, None] * np.cross(ex, ey)          # a move towards the camera moves the outline too
        out.append((np.einsum("ni,nij->nj", w, J), n, r * depth * px, k.cam.edge, np.eye(2) / VIEW_M ** 2))
    return out


def surfaces(points, V, F, frame, cut):
    """One round's equations from the depth pictures: the measured points against the nearest point of the body."""
    out, scene = [], explain.caster([(V, F)])
    if not points:
        return out
    P = np.concatenate([p[0] for p in points])
    import open3d as o3d
    a = scene.compute_closest_points(o3d.core.Tensor(P.astype(np.float32)), nthreads=4)
    C, N = a["points"].numpy().astype(float), a["primitive_normals"].numpy().astype(float)
    at = 0
    for Q, D, prior, cam in points:
        c, n = C[at:at + len(Q)], N[at:at + len(Q)]
        at += len(Q)
        n = np.where((n * D).sum(1)[:, None] > 0, -n, n)
        v = Q - c
        far = np.linalg.norm(v, axis=1)
        edge = far > np.maximum(1.4 * np.abs((v * n).sum(1)), .001)          # beyond an edge: the edge moves towards it
        n = np.where(edge[:, None], v / np.maximum(far, 1e-9)[:, None], n)
        ok = (far < 2 * cut) & (((n * D).sum(1) < -.2 * np.linalg.norm(D, axis=1)) | edge)
        if ok.sum() >= 12:
            out.append((np.einsum("ni,nij->nj", n[ok], frame.jac(c[ok])), n[ok], (v * n).sum(1)[ok], cam.depth, prior))
    return out


def solve(eqs, free, cut):
    """theta that fits all equations, each picture free to lie off by its prior; a deviation over cut counts little."""
    x, off = np.zeros(free.shape[1]), [np.zeros(e[1].shape[1]) for e in eqs]
    hold = free.T @ np.diag(1 / np.r_[np.full(6, FREE_M), .15] ** 2) @ free
    for turn in range(5):
        A, g, back = hold.copy(), np.zeros(len(x)), []
        for (J, N, r, sigma, prior), o in zip(eqs, off):
            J = J @ free
            w = (1 / (1 + ((r - J @ x - N @ o) / (cut * (3 if turn == 0 else 1))) ** 2)) ** 2 * min(1, WORTH / len(r)) / sigma ** 2
            H, B, b = (N * w[:, None]).T @ N + prior, (N * w[:, None]).T @ J, (N * w[:, None]).T @ r
            K = np.linalg.solve(H, np.c_[B, b])
            A += (J * w[:, None]).T @ J - B.T @ K[:, :-1]
            g += (J * w[:, None]).T @ r - B.T @ K[:, -1]
            back.append(K)
        x = np.linalg.solve(A, g)
        off = [K[:, -1] - K[:, :-1] @ x for K in back]
    return free @ x


def moved(region, points, ground, V, F, axes, one=False):
    """The body (its V) with its sides, place and turn where the pictures want them, None when they say nothing. points:
    measured(region); ground: floor(region); axes, one: as in Frame, and the axes turn with the body: taken anew each round, those
    of a round body with a handle would swap."""
    V, out = np.asarray(V, float), None
    for cut in CUTS_M:
        fr = Frame(V, axes, one)
        if abs(fr.lo[2] - ground) < STANDS_M:                  # what stands on the table begins at the table
            V = fr.move(V, np.r_[np.zeros(4), ground - fr.lo[2], 0, 0])
            fr = Frame(V, axes, one)
            fr.hold(4)
        eqs = outlines(region, V, F, fr) + surfaces(points, V, F, fr, cut)
        if not eqs:
            break
        th = solve(eqs, fr.free, cut)
        th = np.clip(th, -np.r_[np.full(6, .04), .15], np.r_[np.full(6, .04), .15])
        V = out = fr.move(V, th)
        axes += float(np.degrees(th[6]))
        if np.abs(th[:6]).max() < 2e-4 and abs(th[6]) < 2e-3:
            break
    return out
