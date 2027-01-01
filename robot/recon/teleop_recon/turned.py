"""Turned bodies: a bottle, a ball, a bowl's outside, a tin that one camera alone sees whole.

The fit's shapes (prim.py) are boxes, a cylinder and a superquadric, and none of them has a bottle's shoulder. Here one
body of K radii along an axis is solved for, standing on its plane or lying on it, from what the fits have as well: the
outlines in the fixed cameras' pictures and the depth on the object.

The distance of a pixel to the body's outline is measured in the picture, where a slice between two radii shows as the
hull of two ellipses. (A ray's distance to the body in space is blind to a thin lip: a bowl came out 13 mm too wide.)
How much too far a camera reads the thing is solved for with it, so the depth gives the form and the outlines the size.

is_round() decides whether an object is such a body at all: every outline and every camera's depth has to say so. A box
seen at one corner can have a round thing's outline, so the outlines alone never do.
"""
import cv2
import numpy as np
import torch

from . import heldout

K = 16                         # radii along the axis
SIL_PX, DEPTH_M = 0.7, 0.003   # what a border pixel and a depth point are good for
BEND_M = 0.004                 # ... and how far a radius lies from the line through its two neighbours
BLUNT_M = 0.001
STAND_M = 0.001                # the body's lowest point is this near its plane
HANGS_M, STANDS_M = 0.0025, 0.0001      # one that ends more than this over it is fitted again, this near
WALL_M = (0.002, 0.012)        # a hollow one's wall
EDGE_M = WALL_M[0] / 2          # a real edge is at least this round: with_edge()
LARGER_M = 0.002                # ... but a lying one that gets so much higher or wider by that keeps its first fit
LEAN = 0.05                    # rad; how far a lying body's axis is off the level (a standing one's is upright)
FAR_M, FAR_SIGMA_M = (0.0, 0.016), 0.008     # a camera's depth of a thing is too far by some of this: glossy plastic, 5 to 16 mm
MIN_BORDER, MIN_POINTS = 20, 50
ROUND_PX, ROUND_M, ROUND_SHARE = 1.5, 0.004, 0.9    # a turned body: this share of the border and of the depth is this near it
ALONE_SHARE, WEAK_SHARE = 0.95, 0.75               # ... with one outline and one depth, and where nothing else was borne out
SHORTER = 1.05                 # a lying one is taken one slice shorter where that costs no more than this
LYING = 1.1                    # it lies only where that fits better by this: a ball does both
FIRST_STEPS, FIRST_SHARE = 6, 0.5     # what is no turned body shows it early: round things have 0.88 and more by then, others 0.75 at most
ARM_VIEWS, ARM_BORDER, ARM_LEAST = 8, 50, 4     # with_arm(): so many of the arm's outlines, of so many pixels; fewer than the last: none
ARM_PX = (3, 12)               # an outline of the arm's may be moved so far: three times what its place is known to, within these
ARM_SHARE = 0.7                # by_arm(): half of the arm's outlines have this share of their border on it (right bodies .75 and more, wrong .65 and less)
BETTER, WORSE = 0.05, 0.05     # better(): by so much over all, in no fixed camera's outline worse by more than this
ENDS_ROUND = 0.75               # what fills less of the box round it than a cylinder (.785) has round ends too
SIDES = 48
AT = torch.linspace(-0.5, 0.5, K, dtype=torch.float64)
_a = torch.arange(SIDES, dtype=torch.float64) * 2 * np.pi / SIDES
WAYS = torch.stack([_a.cos(), _a.sin()], 1)


def outline(mask, ignore, n=100):
    """(pixels (m, 2), part (m,)) of an outline: its border (0) where nothing hides what is beside it, and pixels well
    inside (1) and outside of it (2). None where too little of the border is seen."""
    _, part = cv2.connectedComponents((~mask).astype(np.uint8), connectivity=4)
    slit = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8)) > 0
    edge = np.concatenate([part[0], part[-1], part[:, 0], part[:, -1]])
    mask = mask | slit & ~np.isin(part, edge) & ~ignore       # a slit within the outline is no border
    m, near = mask.astype(np.uint8), cv2.dilate(ignore.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
    near[:2], near[-2:], near[:, :2], near[:, -2:] = True, True, True, True
    away = cv2.distanceTransform(1 - m, cv2.DIST_L2, 5)
    out = []
    for w, k in ((mask & ~near & (cv2.erode(m, np.ones((3, 3), np.uint8)) == 0), n),
                 ((cv2.distanceTransform(m, cv2.DIST_L2, 5) > 2) & ~ignore, n // 3),
                 ((away > 2) & (away < 0.4 * np.sqrt(m.sum())) & ~near, n // 2)):
        y, x = np.nonzero(w)
        i = np.argsort(np.arctan2(y - y.mean(), x - x.mean()), kind="stable") if len(x) else np.zeros(0, int)
        i = i[np.linspace(0, len(i) - 1, min(k, len(i))).astype(int)]
        out.append(np.stack([x[i], y[i]], 1))
    if len(out[0]) < MIN_BORDER:
        return None
    return torch.as_tensor(np.concatenate(out) + 0.0), torch.as_tensor(np.repeat([0, 1, 2], [len(a) for a in out]))


class Body:
    """B turned bodies in their plane's frame (z up): o a point on the axis, a its direction, z (B, K) where the radii r
    are. x (B, 7 + K + points): the middle, two small turns, the length, the radii, the wall's thickness (a hollow one's), how
    much too far each camera's points are; F (B, 3, 3): the axis before it is turned, and the two directions it turns in."""

    def __init__(self, x, F):
        a = F[:, 0] + x[:, 3:4] * F[:, 1] + x[:, 4:5] * F[:, 2]
        self.o, self.a, self.z, self.r = x[:, :3], a / a.norm(dim=1, keepdim=True), AT * x[:, 5:6], x[:, 6:6 + K]
        e = torch.linalg.cross(self.a, F[:, 1])
        self.e = e / e.norm(dim=1, keepdim=True)
        self.f = torch.linalg.cross(self.a, self.e)

    def lowest(self):
        return (self.o[:, 2:] + self.z * self.a[:, 2:] - self.r * (1 - self.a[:, 2:] ** 2).clamp_min(1e-9).sqrt()).amin(1)

    def across(self):
        """(B, 2) its height and its width."""
        up, side = self.o[:, 2:] + self.z * self.a[:, 2:], self.r * (1 - self.a[:, 2:] ** 2).clamp_min(1e-9).sqrt()
        return torch.stack([(up + side).amax(1) - (up - side).amin(1), 2 * self.r.amax(1)], 1)

    def off(self, P):
        """(B, n) how far the points P ((B,) n, 3) lie outside the surface (inside: < 0)."""
        X = P - self.o[:, None]
        s = (X * self.a[:, None]).sum(2)
        rho = ((X * X).sum(2) - s * s).clamp_min(1e-12).sqrt()
        step = (self.z[:, 1:2] - self.z[:, :1])
        q = ((s - self.z[:, :1]) / step).clamp(0, K - 1 - 1e-9)
        i = q.long()
        r, up = self.r.gather(1, i), self.r.diff(dim=1).gather(1, i)
        side = (rho - r - (q - i) * up) / (1 + (up / step) ** 2).sqrt()
        return torch.maximum(side, torch.maximum(self.z[:, :1] - s, s - self.z[:, -1:]))

    def seen_off(self, px, C, T, at=None):
        """((B, n) how many pixels px (n, 2) lie outside the outline in the picture of a camera (C its matrix, T camera <-
        plane frame), the slice and way that gave it). at: these two as an earlier call gave them."""
        M, t = C @ T[:3, :3], C @ T[:3, 3]
        H = torch.stack([self.r[..., None] * (self.e @ M.T)[:, None], self.r[..., None] * (self.f @ M.T)[:, None],
                         (self.o[:, None] + self.z[..., None] * self.a[:, None]) @ M.T + t], -1)
        D = (H * torch.tensor([1.0, 1, -1], dtype=H.dtype)) @ H.mT              # (B, K, 3, 3): the circles' dual conics

        def reach(D, n):                                                         # how far each ellipse goes that way
            v, w = (D[..., :2, 2] * n).sum(-1), D[..., 2, 2]
            s = (n * (D[..., :2, :2] @ n[..., None])[..., 0]).sum(-1)
            return (v - (v * v - w * s).clamp_min(0).sqrt()) / w
        if at is None:
            h = reach(D[:, :, None], WAYS.expand(*D.shape[:2], -1, -1))
            d, way = ((px @ WAYS.T) - torch.maximum(h[:, :-1], h[:, 1:])[:, :, None]).max(3)
            d, i = d.min(1)
            return d, (i, way.gather(1, i[:, None])[:, 0])
        i, way = at
        n, b = WAYS[way], torch.arange(len(D))[:, None]
        return (px * n).sum(2) - torch.maximum(reach(D[b, i], n), reach(D[b, i + 1], n)), at

    def mesh(self, k, Tbp):
        """(V base, F) of body k."""
        n = torch.cat([self.e[k:k + 1], self.f[k:k + 1]])
        V = (self.o[k] + self.z[k, :, None] * self.a[k])[:, None] + self.r[k, :, None, None] * (WAYS @ n)
        ends = self.o[k] + self.z[k, [0, -1], None] * self.a[k]
        V = torch.cat([V.reshape(-1, 3), ends]).numpy() @ Tbp[:3, :3].T + Tbp[:3, 3]
        return V, skin(K)


def skin(n):
    """The faces of a closed body of n rings of SIDES points and, after them, the middles of its first and its last one."""
    i, j = np.arange(SIDES), (np.arange(SIDES) + 1) % SIDES
    row, end = np.arange(n - 1)[:, None] * SIDES, (n - 1) * SIDES
    F = [np.stack([row + i, row + j, row + SIDES + j], 2), np.stack([row + i, row + SIDES + j, row + SIDES + i], 2)]
    return np.concatenate([a.reshape(-1, 3) for a in F] + [np.stack([j, i, np.full(SIDES, n * SIDES)], 1),
                                                           np.stack([end + i, end + j, np.full(SIDES, n * SIDES + 1)], 1)])


def behind_edge(top, sil, Tbp):
    """How much higher (m) a thing with a real edge is than a sharp one with the same outlines in the fixed cameras. top: the
    middle of its top, in its plane's frame."""
    C = np.array([-v.T[:3, :3].T @ v.T[:3, 3] for v, *_ in sil if v.group != "wrist"])
    C = (C - Tbp[:3, 3]) @ Tbp[:3, :3] - top
    e = np.arctan2(C[:, 2], np.hypot(C[:, 0], C[:, 1]))
    return EDGE_M * np.mean((np.cos(e) + np.sin(e) - 1) / np.cos(e))


def with_edge(mesh, sil, Tbp):
    """A standing body of fit()'s with a real thing's top edge, and its foot on what it stands on. Its ends are sharp, and no
    real edge is: seen from above, a rounded one shows the outline of a sharp one that lies lower. So where the outlines put
    a sharp top the thing goes on by that much. EDGE_M is given, not solved for: the outlines hardly tell it, and the fit
    would make other errors good with it. So this is done last, when the shape is chosen; its width stays. A lying body,
    and one that is round at its top (a ball has no edge), stays as it is."""
    V = (mesh[0] - Tbp[:3, 3]) @ Tbp[:3, :3]
    rows, (lo, hi) = V[:-2].reshape(-1, SIDES, 3), V[-2:]
    r, z = np.linalg.norm(rows - rows.mean(1, keepdims=True), axis=2).mean(1), rows[:, 0, 2]
    if np.ptp(rows[-1, :, 2]) > 1e-6 or r[-2] - r[-1] > z[-1] - z[-2]:
        return mesh
    top = hi[2] + behind_edge(hi, sil, Tbp)
    rows[..., 2] = np.interp(rows[..., 2], [lo[2], hi[2]], [lo[2] - np.clip(lo[2], 0, HANGS_M), top])
    a = np.linspace(0, np.pi / 2, 4)[:, None, None]
    edge = hi + (rows[-1] - hi) * (1 - min(EDGE_M / r[-1], 0.9) * (1 - np.cos(a)))
    edge[..., 2] = top - EDGE_M * (1 - np.sin(a[..., 0]))
    rows = np.concatenate([rows[:-1], edge])
    V = np.concatenate([rows.reshape(-1, 3), rows[[0, -1]].mean(1)])
    return V @ Tbp[:3, :3].T + Tbp[:3, 3], skin(len(rows))


def on_depth(b, x, points):
    """[(B, n)] how far each camera's points lie off the bodies b of x, brought nearer to the camera by what it reads too far."""
    return [b.off(P + x[:, 7 + K + k, None, None] * D) + inner * x[:, 6 + K:7 + K] for k, (P, D, inner) in enumerate(points)]


def beside(d, way, part, far):
    """The distances d (B, n) to an outline in a picture whose place is known to some px only: moved by what brings its
    border nearest, at most far px. So such a picture says how large a body is and what form it has, not where it is."""
    n, on = WAYS[way], part == 0
    N, s = n[:, on], torch.zeros(len(d), 2, 1, dtype=d.dtype)
    for _ in range(3):                                # a piece of the border that is another thing's counts little
        e = d[:, on, None] + 0.5 + N @ s
        w = N / (1 + (e / 2) ** 2)
        s = s - torch.linalg.solve(w.mT @ N + 1e-3 * N.shape[1] * torch.eye(2, dtype=d.dtype), w.mT @ e)
    return d + (n @ (s * (far / s.norm(dim=1, keepdim=True).clamp_min(1e-9)).clamp_max(1)))[..., 0]


def residuals(x, F, lean, pics, points, at=None, stand=STAND_M):
    """((B, m) what the solver makes small, the outlines' slices and ways)."""
    b, out, ats = Body(x, F), [], []
    for k, (px, part, C, T, *far) in enumerate(pics):
        d, a = b.seen_off(px, C, T, at and at[k])
        d = beside(d, a[1], part, *far) if far else d
        out.append(torch.where(part == 0, d + 0.5, torch.where(part == 1, d.clamp_min(0), d.clamp_max(0))) / SIL_PX)
        ats.append(a)
    out += [e / DEPTH_M * (150 / e.shape[1]) ** 0.5 for e in on_depth(b, x, points)]
    out = [e.sign() * 2 * torch.log1p((e / 2) ** 2).clamp_min(1e-18).sqrt() for e in out]       # a bad one counts little
    s = b.r ** 2 / b.r.amax(1, keepdim=True)          # in the squares a ball's poles are no bend
    blunt = (0.5 * b.r[:, [1, -2]] - b.r[:, [0, -1]]).clamp_min(0)      # no end is a point one slice long
    out += [s.diff(n=2, dim=1) / BEND_M, blunt / BLUNT_M, b.lowest()[:, None] / stand, x[:, 3:5] * lean, x[:, 7 + K:] / FAR_SIGMA_M]
    return torch.cat(out, 1), ats


def solve(x, F, lean, pics, points, lo, hi, steps=40, stand=STAND_M):
    """(x, cost (B,)): each of the B starts x brought to its nearest minimum (Levenberg and Marquardt)."""
    B, n = x.shape
    h, lam = 1e-6, torch.full((B,), 1e-2, dtype=x.dtype)
    r, at = residuals(x, F, lean, pics, points, stand=stand)
    c = (r * r).sum(1)
    more = lambda a: a.repeat_interleave(n, 0)
    for _ in range(steps):
        J, _ = residuals((x[:, None] + h * torch.eye(n, dtype=x.dtype)).reshape(-1, n), more(F), more(lean), pics, points,
                         [(more(i), more(w)) for i, w in at], stand)
        J = (J.reshape(B, n, -1) - r[:, None]) / h * (hi > lo)[..., None]
        A = J @ J.mT
        d = torch.diagonal(A, dim1=1, dim2=2)
        y = x - torch.linalg.solve(A + torch.diag_embed(lam[:, None] * (d + 1e-3 * d.mean(1, keepdim=True))), (J @ r[..., None])[..., 0])
        y = torch.minimum(torch.maximum(y, lo), hi)
        q, new = residuals(y, F, lean, pics, points, stand=stand)
        e = (q * q).sum(1)
        ok = e < c
        if not (ok & (c - e > 1e-4 * c)).any() and (ok | (lam > 1e3)).all():
            break
        x, r, c = torch.where(ok[:, None], y, x), torch.where(ok[:, None], q, r), torch.where(ok, e, c)
        at = [tuple(torch.where(ok[:, None], a, b) for a, b in zip(p, o)) for p, o in zip(new, at)]
        lam = torch.where(ok, lam / 5, lam * 5).clamp_min(1e-7)
    return x, c


def starts(P, lying=True, cams=0):
    """(x, F, lean, lower and upper bounds) of what a body round the points P (n, 3) could be, standing or lying,
    seen by the depth of so many cams."""
    P = P[P[:, 2] > 0.004]
    lo, hi = np.percentile(P, [1, 99], axis=0)
    (cx, cy), (w, d), turn = cv2.minAreaRect((P[:, :2] * 1000).astype(np.float32))
    turn = np.radians(turn) + (0 if w >= d else np.pi / 2)
    long, wide, h, t = max(w, d) / 1000, min(w, d) / 1000, hi[2], AT.numpy()
    ball = np.sqrt(np.maximum(1 - 4 * t * t, 0.02))
    x, F, lean = [], [], []
    for r in (np.ones(K), ball, 0.5 + 0.5 * np.sin((t + 0.5) * np.pi / 2)):
        x.append(np.r_[(lo[:2] + hi[:2]) / 2, h / 2, 0, 0, h, np.mean(hi[:2] - lo[:2]) / 2 * r, WALL_M[0]])
        F.append(np.eye(3)[[2, 0, 1]])
        lean.append([0, 0])
    for r in (np.ones(K), ball) if lying else ():
        x.append(np.r_[cx / 1000, cy / 1000, h / 2, 0, 0, long, min(wide, h) / 2 * r, WALL_M[0]])
        c, s = np.cos(turn), np.sin(turn)
        F.append([[c, s, 0], [-s, c, 0], [0, 0, 1]])
        lean.append([0, 1 / LEAN])
    x = np.array(x)
    m = np.where(np.arange(len(x))[:, None] < 3, np.r_[0.05, 0.05, 0.05, 0, 0, 0.1], np.r_[0.05, 0.05, 0.05, 0.5, 0.2, 0.1])
    one = np.ones((len(x), 1))
    lo = np.c_[x[:, :6] - m, one.repeat(K, 1) * 0.0005, one * WALL_M[0]]
    lo[:, 5] = np.maximum(lo[:, 5], 0.01)
    hi = np.c_[x[:, :6] + m, one.repeat(K, 1) * 0.2, one * WALL_M[1]]
    x, lo, hi = (np.c_[a, one.repeat(cams, 1) * b] for a, b in ((x, 0), (lo, FAR_M[0]), (hi, FAR_M[1])))
    return [torch.as_tensor(np.array(a, float)) for a in (x, F, lean, lo, hi)]


def cut(x, F):
    """x (1, n) without its last slice at the one end, and at the other (2, n)."""
    i = torch.linspace(0, K - 2, K, dtype=x.dtype) + torch.tensor([[0.0], [1.0]])
    lo, y, a = i.long().clamp_max(K - 2), x.repeat(2, 1), Body(x, F).a
    r = x[:, 6:6 + K].repeat(2, 1)
    y[:, 6:6 + K] = r.gather(1, lo) + (i - lo) * r.diff(dim=1).gather(1, lo)
    y[:, :3] += torch.tensor([[-0.5], [0.5]]) * x[:, 5:6] / (K - 1) * a
    y[:, 5] *= (K - 2) / (K - 1)
    return y


def on_it(dep):
    """[(where the camera is, (n, 3) the points of its depth on the object, off its edges)]"""
    out = []
    for v, d, om, clean in dep:
        y, x = np.nonzero((cv2.erode(om.astype(np.uint8), np.ones((7, 7), np.uint8), borderValue=0) > 0) & clean & (d > 0))
        if len(x) >= MIN_POINTS:
            i = np.linspace(0, len(x) - 1, min(350, len(x))).astype(int)
            out.append((-v.T[:3, :3].T @ v.T[:3, 3], v.backproject(x[i] + 0.0, y[i] + 0.0, d[y[i], x[i]])))
    return out


def arm_outlines(sil):
    """[(view, mask, ignore, how far (px) it may be moved)]: the arm camera's outlines, some from all along its way."""
    out = []
    for v, m, ign in sil:
        if v.group == "wrist":
            fine = getattr(v, "fine", None)
            out.append((v, *((m, ign) if fine is None else (fine, v.unseen)), float(np.clip(3 * (getattr(v, "off_px", None) or 3), *ARM_PX))))
    out = [x for x in out if x[1].sum() >= heldout.MIN_HELD_PX]
    return [out[i] for i in np.unique(np.linspace(0, len(out) - 1, ARM_VIEWS).astype(int))] if len(out) >= ARM_LEAST else []


def with_arm(P, sil, dep, Tbp, inside=None):
    """fit() by the arm camera's outlines too, ((V base, F), near, deep, arm, text): arm has their shares, each outline
    moved a little. None without a fixed camera's outline or with fewer than ARM_LEAST of the arm's."""
    arm = [(*o, torch.as_tensor(v.K + 0.0), torch.as_tensor(v.T @ Tbp), far) for v, m, ign, far in arm_outlines(sil)
           if (o := outline(m, ign, ARM_BORDER)) is not None]
    got = fit(P, sil, dep, Tbp, inside, arm) if len(arm) >= ARM_LEAST else None
    return got and (*got[:3], got[4], got[3])


def fit(P, sil, dep, Tbp, inside=None, arm=(), costs=None):
    """((V base, F), the share of each outline's border that lies on it, of each camera's depth, text) of the turned body
    that the fixed cameras' outlines and depth of an object fit best, None without an outline. P: its points (base); sil,
    dep, Tbp: Build.fit_inputs. inside: a hollow thing's (it stands), [(where a camera is, its points on the inner
    wall)]: they lie one thickness inside the surface. arm: with_arm()'s. costs: a list that gets what the body costs."""
    Tpb, pics = np.linalg.inv(Tbp), []
    for v, m, ign in sil:
        if v.group != "wrist" and (o := outline(m, ign)) is not None:
            pics.append((*o, torch.as_tensor(v.K + 0.0), torch.as_tensor(v.T @ Tbp)))
            at = -v.T[:3, :3].T @ v.T[:3, 3]
    thin = lambda X: X[np.linspace(0, len(X) - 1, min(350, len(X))).astype(int)]
    points, seen = [], on_it(dep)
    if not seen and pics and inside is None and len(up := P[P @ Tpb[2, :3] + Tpb[2, 3] > 0.004]) >= MIN_POINTS:
        seen = [(at, thin(up))]               # too small for a camera's own depth: the points of all of them, as if one had them
    for C, X, inner in [(*a, 0) for a in seen] + [(C, thin(X), 1) for C, X in inside or () if len(X) >= MIN_POINTS]:
        D = (C - X) / np.linalg.norm(C - X, axis=1, keepdims=True)
        points.append((torch.as_tensor(X @ Tpb[:3, :3].T + Tpb[:3, 3]), torch.as_tensor(D @ Tpb[:3, :3].T), inner))
    if not pics:
        return None
    x, F, lean, lo, hi = starts(P @ Tpb[:3, :3].T + Tpb[:3, 3], inside is None, len(points))
    if not on_it(dep) and inside is None:
        hi[:, 7 + K:] = FAR_SIGMA_M           # not all of them are as far off in this one direction
    hung, larger = 0.0, 0.0
    lies, fixed, pics = torch.arange(len(x)) > 2, len(pics), pics + list(arm)
    for steps in (FIRST_STEPS, 40):
        x, c = solve(x, F, lean, pics, points, lo, hi, steps)
        if steps > FIRST_STEPS and lies[i := int(c.argmin())]:
            two = [0, 0]              # a lying one's end may be too long where no outline shows it: the shorter one that fits
            y, d = solve(cut(x[i:i + 1], F[i:i + 1]), F[i][None][two], lean[i][None][two], pics, points, lo[i][None][two], hi[i][None][two])
            for y, d in zip(y, d):
                if d < SHORTER * c[i] and y[5] < x[i, 5]:
                    x[i], c[i] = y, d
        k = int(torch.where(lies, c, c / LYING).argmin())
        if steps > FIRST_STEPS and (hung := float(Body(x, F).lowest()[k])) > HANGS_M:
            # nothing holds it up there: the outlines and the depth of a dark or hidden foot do not say where it ends
            y = solve(x[k:k + 1], F[k:k + 1], lean[k:k + 1], pics, points, lo[k:k + 1], hi[k:k + 1], stand=STANDS_M)[0]
            larger = float((Body(y, F[k:k + 1]).across() - Body(x[k:k + 1], F[k:k + 1]).across()).max()) if lies[k] else 0.0
            if larger <= LARGER_M:
                x[k:k + 1] = y
        b = Body(x, F)
        near = []
        for px, part, C, T, *far in pics:
            d, (_, way) = b.seen_off(px, C, T)
            d = beside(d, way, part, *far) if far else d
            near.append(float(((d[k][part == 0] + 0.5).abs() < ROUND_PX).double().mean()))
        near, fine = near[:fixed], near[fixed:]
        deep = [float((e[k].abs() < ROUND_M).double().mean()) for e in on_depth(b, x, points)]
        if inside is None and min(near + deep + ([float(np.median(fine))] if arm else [])) < FIRST_SHARE:
            break
        if arm and steps == FIRST_STEPS:                      # the rest of the way for the best start alone
            x, F, lean, lo, hi, lies = (a[k:k + 1] for a in (x, F, lean, lo, hi, lies))
    if costs is not None:
        costs.append(float(c[k]))
    text = (f"{'lying' if lies[k] else 'standing'}, {float(x[k, 5]) * 1000:.1f} mm long, {float(b.r[k].max()) * 2000:.1f} mm wide; "
            f"on its outlines {np.round(near, 2)}, on its depth {np.round(deep, 2)}, too far by "
            f"{np.round(x[k, 7 + K:].numpy() * 1000, 1)} mm" + (f", ended {hung * 1000:.1f} mm over what it stands on: "
            + (f"kept, standing it would be {larger * 1000:.1f} mm larger" if larger > LARGER_M else "fitted standing") if hung > HANGS_M else ""))
    if arm:
        return b.mesh(k, Tbp), near, deep, text + f", on the arm's {np.round(fine, 2)}", fine
    return b.mesh(k, Tbp), near, deep, text


def shares(V, F, sil, dep):
    """(near, deep) as fit() gives them, of any closed mesh (V base, F)."""
    import open3d as o3d
    near, deep, sc = [], [], o3d.t.geometry.RaycastingScene()
    sc.add_triangles(o3d.core.Tensor(V.astype(np.float32)), o3d.core.Tensor(F.astype(np.uint32)))
    for v, m, ign in sil:
        if v.group != "wrist" and (o := outline(m, ign)) is not None:
            x, y = o[0][o[1] == 0].numpy().astype(int).T
            a = heldout.silhouette(V, F, v).astype(np.uint8)
            d = np.where(a > 0, 1 - cv2.distanceTransform(a, cv2.DIST_L2, 5), cv2.distanceTransform(1 - a, cv2.DIST_L2, 5))
            near.append(float((abs(d[y, x]) < ROUND_PX).mean()))
    for C, X in on_it(dep):
        D = (C - X) / np.linalg.norm(C - X, axis=1, keepdims=True)
        deep.append(max(float((sc.compute_distance(o3d.core.Tensor((X + a * D).astype(np.float32))).numpy() < ROUND_M).mean())
                        for a in np.arange(FAR_M[0], FAR_M[1] + 1e-6, 0.001)))
    return near, deep


def arm_shares(V, F, sil):
    """The share of the border of each of the arm's outlines that lies on that of any closed mesh, moved as far as it may be."""
    out = []
    for v, m, ign, far in arm_outlines(sil):
        if (o := outline(m, ign, ARM_BORDER)) is None:
            continue
        a, r = heldout.silhouette(V, F, v).astype(np.uint8), int(far)
        d = np.where(a > 0, 1 - cv2.distanceTransform(a, cv2.DIST_L2, 5), cv2.distanceTransform(1 - a, cv2.DIST_L2, 5))
        d = np.pad(d, r, constant_values=99)
        x, y = o[0][o[1] == 0].numpy().astype(int).T
        ty, tx = np.mgrid[0:2 * r + 1, 0:2 * r + 1].reshape(2, -1, 1)
        out.append(float((abs(d[y + ty, x + tx]) < ROUND_PX).mean(1).max()))
    return out


def better(new, old, least=BETTER, deep=False):
    """Whether a shape is borne out better than another, by the shares (near, deep, arm) of both: by least over all, and in
    no fixed camera's outline worse; deep: in none's depth either."""
    over = lambda q: np.mean([np.mean(a) for a in q if len(a)])
    return over(new) >= over(old) + least and all(a >= b - WORSE for q, p in zip(new[:1 + deep], old) for a, b in zip(q, p))


def ends_round(V, F, Tbp):
    """Whether a closed mesh (V base) is rounded all over, a ball or nearly one: a flat end's height a turned body has too low."""
    V = (V - Tbp[:3, 3]) @ Tbp[:3, :3]
    volume = abs(np.einsum("ij,ij->", V[F[:, 0]], np.cross(V[F[:, 1]], V[F[:, 2]]))) / 6
    return volume < ENDS_ROUND * np.prod(cv2.minAreaRect((V[:, :2] * 1000).astype(np.float32))[1]) / 1e6 * np.ptp(V[:, 2])


def by_arm(P, kept, near, deep, sil, dep, Tbp, least=BETTER, sure=False):
    """(mesh, text) of the body that the arm's outlines ask for too, where they and the fixed cameras bear it out and more
    than the mesh kept now, by least; else None. near, deep: fit()'s, without the arm: what is not round there costs no more.
    sure: the fixed cameras bear out the mesh kept now, so in none's depth may the body be worse."""
    if min(near + deep, default=0) < FIRST_SHARE or kept is None or not (got := with_arm(P, sil, dep, Tbp)):
        return None
    mesh, near, deep, arm, text = got
    new, old = [(*shares(*m, sil, dep), arm_shares(*m, sil)) for m in (mesh, kept)]
    # without a depth camera of its own there are the points of all, which lie some mm apart from each other: enough
    # against a box, not against a turned body, whose height the arm, looking down, does not know better
    seen = is_round(near, deep, weak=True) or least and not new[1] and min(near) >= ROUND_SHARE and min(deep) >= ARM_SHARE
    if not seen or np.median(arm) < ARM_SHARE or not better(new, old, least, sure):
        return None
    return mesh, text


def is_round(near, deep, weak=False):
    """Whether the shares say that a shape is what the cameras see. With one outline and one camera's depth both have to be
    all but perfect. weak: where no other shape was borne out, one of them may be worse if the rest are good."""
    a = near + deep
    if not near or not deep:
        return False
    return min(a) >= ALONE_SHARE if len(a) == 2 else min(a) >= ROUND_SHARE or weak and min(a) >= WEAK_SHARE and np.mean(a) >= ROUND_SHARE
