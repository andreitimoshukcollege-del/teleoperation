"""Handles: a mug's bent bar at one side of a standing round body.

A round body fitted to outlines that hold a handle swallows it: it comes out as wide as both and too low. Here the body is
fitted again without what lies outside it (body()), and what the outlines show outside it is explained by one bar, bent to a
D in a plane through the axis, both ends on the wall (Bar). It stays only where the views that should see it do (agree()).
"""
import time

import cv2
import numpy as np
import torch

from . import heldout, hollow, turned

BODY_M = (0.020, 0.065)          # the body's radius
REACH_M, THICK_M = (0.012, 0.050), (0.006, 0.020)       # how far the bar stands off the wall, and how thick it is
HOLE_M = 0.008                   # the least room between the bar and the wall
LEAST_TALL_M = 0.040             # a lower thing isn't asked
LEAST_HIGH = 0.3                 # its ends are so much of the body's height apart
OUTSIDE_M, DEPTH_OUT_M = 0.004, 0.007      # a border pixel, a depth point, so far outside the body isn't the body's
OVER_M, HIGHER_M = 0.008, (0, 0.010, 0.020, 0.030)      # ... but what is over it, up to this, is; it can be so much higher than its depth
EDGE_M = 0.0015                  # what lies outside the body by less than this is the outline's own error
ROUNDS, TRIES, SECTORS = 5, 400, 36
LEAST_MM2 = 80                   # a look that should show less of the bar than this says nothing
SHOWN, BETTER = 0.55, 0.15       # ... and it does show it when so much of that is in it, and the bar explains so much of it
APART_DEG, BODY_ON, ASTRAY = 15, 0.45, 0.3
WAYS, BENDS = 36, 15             # directions that are tried; corners of the bar's middle line


class Look:
    """One outline: its picture's part round the thing, and its border as turned.fit has it."""

    def __init__(self, v, mask, ign, far, Tbp, n):
        self.v, self.far, self.T, self.C = v, far, v.T @ Tbp, v.K
        self.o = turned.outline(mask, ign, n)
        self.pic = self.o and (*self.o, torch.as_tensor(v.K + 0.0), torch.as_tensor(self.T), *([far] if far else []))
        self.mask, self.ign, self.s, self.on = mask & ~ign, ign, np.zeros(2), 0.0

    def see(self, X):
        """(pixels, px a metre) of points in the plane's frame."""
        q = X @ self.T[:3, :3].T + self.T[:3, 3]
        return q[:, :2] / q[:, 2:] * np.diag(self.C)[:2] + self.C[:2, 2] + self.s, self.C[0, 0] / q[:, 2]

    def fits(self, b, w):
        """The share of its border pixels w that lie on the body b."""
        px, part, C, T, *far = self.pic
        w = w & (part == 0)
        if w.sum() < 10:
            return 0.0
        d, (_, way) = b.seen_off(px[w], C, T)
        d = turned.beside(d, way, part[w], *far) if far else d
        return float(((d[0] + 0.5).abs() < turned.ROUND_PX).double().mean())

    def crop(self, mid, half):
        """Keeps the part of the pictures round mid."""
        at, k = self.see(mid[None])
        a, b = np.floor(at[0] - k[0] * half).astype(int), np.ceil(at[0] + k[0] * half).astype(int)
        a, b = np.clip(a, 0, [self.v.w, self.v.h]), np.clip(b, 0, [self.v.w, self.v.h])
        self.k, self.at, w = float(k[0]), a, (slice(a[1], b[1]), slice(a[0], b[0]))
        self.m, self.free = self.mask[w], ~self.ign[w]
        return min(self.m.shape) > 8


def start(X):
    """(middle, radius, height) of the circle most of the points X (plane's frame) lie on from all sides, few outside it."""
    h = np.percentile(X[:, 2], 98)
    q = X[(X[:, 2] > 0.3 * h) & (X[:, 2] < 1.1 * h), :2]
    if len(q) < 30:
        return None
    r = np.random.default_rng(0)
    q = q[r.permutation(len(q))[:1500]]
    a, b, c = q[r.integers(0, len(q), (3, TRIES))]
    d = 2 * (a[:, 0] * (b - c)[:, 1] + b[:, 0] * (c - a)[:, 1] + c[:, 0] * (a - b)[:, 1])
    d = np.where(abs(d) < 1e-9, np.inf, d)
    A, B, C = ((p * p).sum(1) for p in (a, b, c))
    o = np.stack([A * (b - c)[:, 1] + B * (c - a)[:, 1] + C * (a - b)[:, 1], A * (c - b)[:, 0] + B * (a - c)[:, 0] + C * (b - a)[:, 0]], 1) / d[:, None]
    R = np.linalg.norm(a - o, axis=1)
    k = (R > BODY_M[0]) & (R < BODY_M[1])
    o, R = o[k], R[k]
    if not len(o):
        return None
    e = q[None] - o[:, None]
    off, way = np.linalg.norm(e, axis=2) - R[:, None], ((np.arctan2(e[..., 1], e[..., 0]) / (2 * np.pi) + 1) * SECTORS).astype(int) % SECTORS
    on, out = (np.stack([(w & (way == i)).any(1) for i in range(SECTORS)], 1).sum(1) for w in (abs(off) < 0.003, off > 0.006))
    i = int(np.argmax(on - out))
    return o[i], R[i], h


def body(P, looks, points, Tpb):
    """(x, F, far) of the turned body (turned.Body) that the borders and the depth show, without what lies outside it at one side."""
    got = start(P @ Tpb[:3, :3].T + Tpb[:3, 3])
    if got is None:
        return None
    o, R, h = got
    x, F, lean, lo, hi = turned.starts(P @ Tpb[:3, :3].T + Tpb[:3, 3], False, len(points))
    x, F, lean, lo, hi = (a[:1] for a in (x, F, lean, lo, hi))
    x[0, :2], x[0, 6:6 + turned.K] = torch.as_tensor(o), R
    lo[0, :2], hi[0, :2] = x[0, :2] - 0.02, x[0, :2] + 0.02
    keep, held = [None] * len(looks), [None] * len(points)
    for k in range(ROUNDS):
        if k == 1:                   # glossy depth can end far below the rim: from several heights
            up = torch.tensor(HIGHER_M, dtype=x.dtype)
            x = x.repeat(len(up), 1)
            x[:, 5] += up
            x[:, 2] += up / 2
            hi[0, 5], hi[0, 2] = hi[0, 5] + up[-1], hi[0, 2] + up[-1]
            F, lean, lo, hi = (a[:1].repeat(len(up), *[1] * (a.dim() - 1)) for a in (F, lean, lo, hi))
            x, c = turned.solve(x, F, lean, pics, pts, lo, hi, 12)
            i = int(c.argmin())
            x, F, lean, lo, hi = (a[i:i + 1] for a in (x, F, lean, lo, hi))
        b = turned.Body(x, F)
        y = x.clone()                # as wide all the way, from what it stands on to over its top: what is beside that is no body's
        top = max(h, float(x[0, 2] + x[0, 5] / 2)) + (OVER_M if k else HIGHER_M[-1])
        y[0, 2], y[0, 5], y[0, 6:6 + turned.K] = top / 2, top, b.r[0].max()
        tall = turned.Body(y, F)
        for i, l in enumerate(looks):
            px, part, C, T, *far = l.pic
            d, (_, way) = b.seen_off(px, C, T)
            n = turned.WAYS[way[0]]
            if far:
                w = part != 2 if keep[i] is None or (keep[i] & (part == 0)).sum() < 10 else keep[i]
                e = turned.beside(d[:, w], way[:, w], part[w], *far) - d[:, w]
                l.s = -torch.linalg.lstsq(n[w], e[0, :, None]).solution[:, 0].numpy()
            z = float(l.C[0, 0] / (l.T[:3, :3] @ x[0, :3].numpy() + l.T[:3, 3])[2])
            keep[i] = (part == 2) | (tall.seen_off(px + torch.as_tensor(-l.s), C, T)[0][0] < OUTSIDE_M * z * (2.5 if k == 0 else 1))
            l.on = l.fits(b, keep[i])
            if k >= 2 and l.on < ASTRAY:        # an outline that is another thing's, for the most part
                keep[i] = keep[i] & False
        for i, e in enumerate(turned.on_depth(b, x, points)):
            held[i] = e[0].abs() < DEPTH_OUT_M * (2 if k == 0 else 1)
        pics = [(l.pic[0][w], l.pic[1][w], *l.pic[2:]) for l, w in zip(looks, keep) if (w & (l.pic[1] == 0)).sum() >= 10]
        pts = [(p[w], D[w], i) if w.sum() >= 30 else (p[:1], D[:1], i) for (p, D, i), w in zip(points, held)]
        if not pics:
            return None
        x, c = turned.solve(x, F, lean, pics, pts, lo, hi, 8 if k < ROUNDS - 1 else 25)
    for l, w in zip(looks, keep):
        l.on = l.fits(turned.Body(x, F), w)
    return x, F


def line(q, r_at):
    """(BENDS, 3) the middle line of the bar q (direction, lower and upper end, reach, thickness) on the wall, and its
    places on the wall: in the axis's frame."""
    way, z0, z1, reach, thick = q
    t = np.linspace(0, np.pi, BENDS)
    z = (z0 + z1) / 2 - (z1 - z0) / 2 * np.cos(t)
    a, b = r_at(z0), r_at(z1)
    wall = a + (b - a) * (z - z0) / (z1 - z0)
    rho = wall - 0.002 + (reach - thick / 2 + 0.002) * np.sin(t) ** 0.6
    return np.stack([rho * np.cos(way), rho * np.sin(way), z], 1)


class Bar:
    """What the outlines show outside the body b, and what a bar explains of it."""

    def __init__(self, looks, x, F):
        b = turned.Body(x, F)
        self.o, z, r = np.r_[b.o[0, :2].numpy(), 0], (b.o[0, 2] + b.z[0]).numpy(), b.r[0].numpy()
        self.z0, self.h, self.R = float(z[0]), float(z[-1] - z[0]), float(r.max())
        self.r_at = lambda at: np.interp(at, z, r)
        a = np.arange(48) * np.pi / 24
        rings = [np.c_[p * np.cos(a), p * np.sin(a), np.full(48, q)] + self.o for p, q in zip(r, z)]
        mid, self.looks = self.o + [0, 0, self.z0 + self.h / 2], []
        for l in looks:
            if l.on < ASTRAY or not l.crop(mid, max(self.R + 0.06, self.h / 2 + 0.03)):
                continue
            m = np.zeros(l.m.shape, np.uint8)
            uv = [(l.see(X)[0] - l.at).astype(np.float32) for X in rings]
            for p, q in zip(uv[:-1], uv[1:]):
                cv2.fillConvexPoly(m, np.round(cv2.convexHull(np.concatenate([p, q])) * 16).astype(np.int32), 1, shift=4)
            l.body = m > 0
            e = max(1, int(round(EDGE_M * l.k)))
            l.out = l.free & (cv2.dilate(m, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * e + 1, 2 * e + 1))) == 0)
            l.more = l.m & l.out
            self.looks.append(l)

    def drawn(self, l, q):
        """(the bar, the hole in it) in l's picture, outside the body."""
        X = line(q, self.r_at) + self.o
        uv, k = l.see(X)
        uv = np.round((uv - l.at) * 16).astype(np.int32)
        a, f = np.zeros(l.m.shape, np.uint8), np.zeros(l.m.shape, np.uint8)
        cv2.polylines(a, [uv], False, 1, max(1, int(round(q[4] * k.mean()))), shift=4)
        cv2.fillPoly(f, [uv], 1, shift=4)
        return (a > 0) & l.out, (f > 0) & l.out & (a == 0)

    def costs(self, q):
        """(views,) mm2 outside the body that the outline shows and the bar doesn't, or the other way."""
        out = []
        for l in self.looks:
            a, f = self.drawn(l, q)
            out.append(((a & ~l.m).sum() + (l.more & ~a).sum() - 0.7 * (l.more & f).sum()) / l.k ** 2 * 1e6)
        return np.array(out)

    def nothing(self):
        return np.array([l.more.sum() / l.k ** 2 * 1e6 for l in self.looks])

    def solve(self):
        """(q, costs) of the bar that explains most."""
        none = self.nothing()
        total = lambda q: np.minimum(self.costs(q) - none, 60).sum()
        h, best = self.h, []
        for way in np.arange(WAYS) * 2 * np.pi / WAYS:
            for reach in (0.022, 0.034):
                q = np.array([way, self.z0 + 0.22 * h, self.z0 + 0.8 * h, reach, 0.011])
                best.append((total(q), q))
        best.sort(key=lambda a: a[0])
        done = []
        for c, q in best[:3]:
            step = np.array([0.12, 0.08 * h, 0.08 * h, 0.005, 0.002])
            for _ in range(5):
                for i in range(5):
                    for s in (-1, 1):
                        while True:
                            p = self.bound(q + s * step * (np.arange(5) == i))
                            if (e := total(p)) < c - 1e-6:
                                q, c = p, e
                            else:
                                break
                step = step * 0.55
            done.append((c, q))
        c, q = min(done, key=lambda a: a[0])
        return q, self.costs(q), none

    def bound(self, q):
        lo, hi, t = self.z0, self.z0 + self.h, np.clip(q[4], *THICK_M)
        a, b = np.clip(q[1], lo + t / 2, hi - t / 2), np.clip(q[2], lo + t / 2, hi - t / 2)
        if b - a < LEAST_HIGH * self.h:
            a, b = (a + b) / 2 - LEAST_HIGH / 2 * self.h, (a + b) / 2 + LEAST_HIGH / 2 * self.h
        return np.array([q[0], a, b, np.clip(q[3], max(REACH_M[0], t + HOLE_M), REACH_M[1]), t])

    def says(self, q, depths=()):
        """[(camera's place, kind, mm2 the bar should show outside the body, share of it the picture confirms, mm2 it makes worse)]
        by the outlines and by the fixed cameras' depth [(PinView, depth)]."""
        out = []
        for l, c, n in zip(self.looks, self.costs(q), self.nothing()):
            a, _ = self.drawn(l, q)
            A = a.sum() / l.k ** 2 * 1e6
            share = float((a & l.m).sum() / max(a.sum(), 1))
            out.append((l.v.C, "outline" if l.far else "fixed outline", A, share, float(c - n)))
        for v, d, Tbp in depths:
            l = Look.__new__(Look)
            l.v, l.T, l.C, l.s, l.mask, l.ign = v, v.T @ Tbp, v.K, np.zeros(2), d > 0, d <= 0
            mid = self.o + [0, 0, self.z0 + self.h / 2]
            if not l.crop(mid, self.R + 0.06):
                continue
            X = line(q, self.r_at) + self.o
            uv, k = l.see(X)
            z = l.C[0, 0] / k
            near = np.full(l.m.shape, np.inf)
            m = np.zeros(l.m.shape, np.uint8)
            for i in range(len(uv) - 1):
                one = np.zeros(l.m.shape, np.uint8)
                cv2.line(one, *(tuple(int(t) for t in np.round((uv[j] - l.at) * 16)) for j in (i, i + 1)), 1, max(1, int(q[4] * k[i])), shift=4)
                near[one > 0] = np.minimum(near[one > 0], (z[i] + z[i + 1]) / 2)
            hull = np.zeros_like(m)
            a = np.arange(48) * np.pi / 24
            R = self.R + 0.004
            ring = np.concatenate([np.c_[R * np.cos(a), R * np.sin(a), np.full(48, h)] + self.o for h in (self.z0, self.z0 + self.h)])
            cv2.fillConvexPoly(hull, cv2.convexHull(np.round(l.see(ring)[0] - l.at).astype(np.int32)), 1)
            dd = d[l.at[1]:l.at[1] + m.shape[0], l.at[0]:l.at[0] + m.shape[1]]
            w = np.isfinite(near) & (hull == 0) & (dd > 0)
            e = dd[w] - near[w]
            share = max((float(((e > s - 0.009) & (e < s + 0.006)).mean()) for s in (0, 0.004, 0.008, 0.012)), default=0) if w.sum() else 0.0
            out.append((v.C, "depth", w.sum() / l.k ** 2 * 1e6, share, 0.0))
        return out


def tube(q, r_at, sides=12):
    """(V, F) of the bar in the axis's frame, closed at both ends, which lie in the wall."""
    C, r = line(q, r_at), q[4] / 2
    d = np.gradient(C, axis=0)
    d /= np.linalg.norm(d, axis=1)[:, None]
    side = np.array([-np.sin(q[0]), np.cos(q[0]), 0])
    a, n = np.arange(sides) * 2 * np.pi / sides, len(C)
    V = C[:, None] + r * (np.cos(a)[:, None] * np.cross(d, side)[:, None] + np.sin(a)[:, None] * side)
    i, j = np.arange(sides), (np.arange(sides) + 1) % sides
    row = np.arange(n - 1)[:, None] * sides
    F = [np.stack([row + i, row + sides + j, row + j], 2).reshape(-1, 3), np.stack([row + i, row + sides + i, row + sides + j], 2).reshape(-1, 3),
         np.stack([i, j, np.full(sides, n * sides)], 1), np.stack([(n - 1) * sides + j, (n - 1) * sides + i, np.full(sides, n * sides + 1)], 1)]
    V, F = np.concatenate([V.reshape(-1, 3), C[[0, -1]]]), np.concatenate(F)
    vol = np.einsum("ij,ij->", V[F[:, 0]], np.cross(V[F[:, 1]], V[F[:, 2]]))
    return V, F if vol > 0 else F[:, ::-1].copy()


def ring_of(bar, plane, Tbp):
    """hollow.Ring of the body's own rim, without the handle."""
    a = np.arange(SECTORS) * 2 * np.pi / SECTORS
    X = bar.o + np.c_[bar.R * np.cos(a), bar.R * np.sin(a), np.full(SECTORS, bar.z0 + bar.h)]
    X = X @ Tbp[:3, :3].T + Tbp[:3, 3]
    return hollow.Ring(X, plane, float((X @ plane[0]).mean() + plane[1]))


def agree(says):
    """([the looks that show it], [the outlines that should and don't])."""
    seen = [a for a in says if a[2] >= LEAST_MM2]
    yes = [a[3] >= SHOWN and (a[1] == "depth" or a[4] < -BETTER * a[2]) for a in seen]
    return [a for a, w in zip(seen, yes) if w], [a for a, w in zip(seen, yes) if not w and a[1] != "depth"]


def look_for(P, inputs, depths):
    """What put_on needs of the cameras alone, so that a fit worker can have it ready: ((body, its bar) or None, the text for the
    log). P: the thing's surface; inputs: Build.fit_inputs; depths: [(PinView, a fixed camera's depth)]."""
    sil, dep, Tbp = inputs
    Tpb = np.linalg.inv(Tbp)
    outlines = [Look(v, m, i, 0, Tbp, 100) for v, m, i in sil if v.group != "wrist"] + [
        Look(v, m, i, far, Tbp, 50) for v, m, i, far in turned.arm_outlines(sil)]
    outlines, points = [l for l in outlines if l.o is not None], []
    for C, X in turned.on_it(dep):
        D = (C - X) / np.linalg.norm(C - X, axis=1, keepdims=True)
        points.append((torch.as_tensor(X @ Tpb[:3, :3].T + Tpb[:3, 3]), torch.as_tensor(D @ Tpb[:3, :3].T), 0))
    if not outlines or (got := body(P, outlines, points, Tpb)) is None:
        return None, "nothing round"
    bar = Bar(outlines, *got)
    wide = f"a body {bar.R * 2000:.0f} mm wide and {bar.h * 1000:.0f} high"
    if not bar.looks or bar.nothing().max() < SHOWN * LEAST_MM2:       # no outline can show one then (agree)
        return None, f"nothing beside {wide}"
    q, _, _ = bar.solve()
    says = bar.says(q, [(v, d, Tbp) for v, d in depths])
    good, bad = agree(says)
    mid = bar.o @ Tbp[:3, :3].T + Tbp[:3, 3]
    way = [(C - mid) / np.linalg.norm(C - mid) for C, *_ in good]
    apart = max((np.degrees(np.arccos(np.clip(a @ b, -1, 1))) for a in way for b in way), default=0.0)
    on = float(np.median([l.on for l in bar.looks]))
    text = (f"bar {q[3] * 1000:.0f} mm off {wide}, {q[4] * 1000:.0f} thick, "
            f"{np.degrees(q[0]) % 360:.0f} deg; shown by {len(good)} looks {apart:.0f} deg apart, not by {len(bad)}; body on {on:.2f} ["
            + " ".join(f"{k[0]}{A:.0f}:{a:.2f}{c:+.0f}" for _, k, A, a, c in says) + "]")
    kinds = {g[1] == "depth" for g in good}
    ok = (len(good) >= 2 and (apart >= APART_DEG or len(kinds) == 2) and False in kinds and len(bad) <= len(good) / 2
          and sum(g[4] for g in says) < 0 and on >= BODY_ON)
    return (*(a.numpy() for a in got), q) if ok else None, text


def fits_less(was, now):
    """Whether the fixed cameras' outlines (mean overlap with the thing as it is, and with its handle) speak against one. A
    thing that they fit already gets none unless they like it better: real depth can like a round body and a bar better than
    the box that is there. Any other may lose a tenth: an outline that leaves a mug's inside out fits the raw shape better."""
    return now < was - (0 if was >= 0.9 else 0.1)


def put_on(s, r, kept, inputs, looks, depths, scores, arm=None, found=None):
    """Gives the result r of the standing thing s a round body with its handle, where the cameras show one; the text for the
    log. kept: its mesh now; inputs, depths: as look_for, whose answer found is where a fit worker has it; the rest as
    hollow.finish."""
    sil, _, Tbp = inputs
    t = time.perf_counter()
    found, text = found or look_for(s.P, inputs, depths)
    if found is None:
        return f"no handle ({time.perf_counter() - t:.1f} s): {text}"
    *got, q = found
    got = [torch.as_tensor(a) for a in got]
    bar = Bar([], *got)
    ring = ring_of(bar, s.plane, Tbp)
    above = hollow.arm_looks(arm, ring) if arm else []
    Vh, Fh = tube(q, bar.r_at)
    whole = lambda m: (np.r_[m[0], (Vh + bar.o) @ Tbp[:3, :3].T + Tbp[:3, 3]], np.r_[m[1], Fh + len(m[0])])
    solid, tries = turned.with_edge(turned.Body(*got).mesh(0, Tbp), sil, Tbp), {}
    was, now = (np.mean([*heldout.fixed_ious(*m, sil).values()] or [0]) for m in (kept or (None, ()), whole(solid)))
    if fits_less(was, now):
        return f"no handle ({time.perf_counter() - t:.1f} s): the fixed cameras' outlines fit the thing as it is better ({was:.3f}, so {now:.3f}); {text}"
    opened, how = hollow.open_up(solid, ring, looks + above) if looks or above else (None, "")
    for k, m in ((how, opened and hollow.light(*opened)), ("filled", solid)):
        if m:
            tries[k] = whole(m)
    err = {k: round(v["err_mm"], 2) for k, v in scores(dict(now=kept, **tries)).items()}
    how = min(tries, key=lambda k: err.get(k, np.inf))
    mesh, text = tries[how], f"{how}; {text}; fixed outlines {was:.3f} -> {now:.3f}; held-out depth (mm) {err}"
    if "now" in err and err.get(how, np.inf) >= err["now"]:
        return f"no handle ({time.perf_counter() - t:.1f} s), the depth likes it no better: {text}"
    r.update(accepted=False, keep="hull", union=True, hull=mesh, describe=f"{'turned body' if how == 'filled' else 'hollow'}, with a handle, {text}",
             heldout=[], sdf_med_m=None, why="round, with a handle", fixed_iou=dict(handle=heldout.fixed_ious(*mesh, sil)))
    return f"handle ({time.perf_counter() - t:.1f} s): {r['describe']}"
