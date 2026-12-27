"""The ruler's statistics of a fixed depth camera (Femto Bolt): noise, unevenness, holes, edges, corners, wrong distances.

What stands still in time counts most, because the scan takes the median of its frames. Distances from a known surface are
along its normal, positive = read too far (away from the camera), except heights, which are measured minus true.
"""

from __future__ import annotations

import cv2
import numpy as np
from scipy.spatial import cKDTree

from .ruler import STEP_PX, Figures

DIST = (0.3, 0.5, 0.7, 0.9, 1.1, 1.5, 2.5)
ANGLE = (0, 30, 45, 55, 65, 75, 85)
BRIGHT = (0.125, 0.25, 0.5, 1, 2, 4, 8, 16)
PATCH = (0.03, 0.10, 0.30)
LAGS = (1, 2, 4, 8, 16)
STEPS = (10, 40, 100, 300, 3000)
REACH = 6
KNOWN_M = 0.006           # a thing whose place is known worse than this says nothing about distances


def bins(edges, x, scale=1.0, unit=""):
    for a, b in zip(edges[:-1], edges[1:]):
        yield f"{a:g}-{b:g}{unit}", (x >= a * scale) & (x < b * scale)


def measure(views, shapes=None, places=True):
    out = {}
    for side, v in views.items():
        f = out[side] = Figures()
        noise(v, f)
        uneven(v, f)
        missing(v, f)
        steps(v, f)
        if shapes is not None and places:
            k = Known(v, shapes)
            outlines(k, f)
            faces(k, f)
            beside(k, f)
    if places and len(views) == 2:
        out["pair"] = pair(views)
    return out


# ------------------------------------------------------------------------------------------------------- noise in time
def noise(v, f, dist=DIST):
    f.put("disturbed frames %", 100 * v.disturbed.mean(), len(v.frames), "%", 40)
    if v.disturbed.any():
        k = v.disturbed
        f.put("disturbed frames|spread against others", v.frame_rms[k].mean() / np.median(v.frame_rms[~k]), k.sum(), "x", 1)
        f.put("disturbed frames|extra missing %", 100 * (v.frame_gone[k].mean() - np.median(v.frame_gone[~k])), k.sum(), "%", 1)
    m = v.valid & v.away & (v.share > 0.95) & np.isfinite(v.sd)
    z = v.still / 1000.0
    for n, b in bins(dist, z, unit=" m"):
        f.put(f"noise|{n}", np.median(v.sd[m & b]) if (m & b).any() else None, (m & b).sum(), "mm")
    if v.ir is not None:
        near = m & (z < 1.5)
        for n, b in bins(BRIGHT, v.ir, unit=" x table"):
            f.put(f"noise|bright {n}", np.median(v.sd[near & b]) if (near & b).any() else None, (near & b).sum(), "mm")
        for n, b in bins((16, 32, 64, 128, 256, 512, 1024, 2048, 4096), v.ir_raw):
            f.put(f"noise|raw infrared {n}", np.median(v.sd[near & b]) if (near & b).any() else None, (near & b).sum(), "mm")
    t = v.table[2] & v.away & (v.share > 0.95)
    f.put("noise|readings over 4 spreads off %", 100 * v.wild[m].mean(), m.sum(), "%")
    dev = np.where(t, v.dev[:: max(1, len(v.dev) // 40)], np.nan) / np.where(t, v.sd, np.nan)
    dev[np.abs(dev) > 4] = np.nan           # something passing over the table is no noise
    all_ = np.nanmean(dev ** 2)
    for k in LAGS[:4]:
        c = [np.nanmean(dev[:, :, k:] * dev[:, :, :-k]) / all_, np.nanmean(dev[:, k:] * dev[:, :-k]) / all_]
        f.put(f"noise|moves together at {k} px", np.mean(c), t.sum(), "corr")


# --------------------------------------------------------------------------------------------------------- unevenness
def patches(P, area, n, size):
    """Residuals along the normal against a plane of its own for every square patch of a plane that is well covered:
    (indices of points, patch of each, residual in mm, number of patches)."""
    a = np.cross(n, [1.0, 0, 0] if abs(n[0]) < 0.7 else [0, 1.0, 0])
    a /= np.linalg.norm(a)
    b = np.cross(n, a)
    u, w, h = P @ a, P @ b, P @ n
    i, j = np.floor(u / size).astype(int), np.floor(w / size).astype(int)
    _, g = np.unique(np.stack([i, j]), axis=1, return_inverse=True)
    g = g.ravel()
    cover = np.bincount(g, area)
    num = np.bincount(g)
    ok = (cover > 0.6 * size * size) & (num >= 25)
    sel = np.flatnonzero(ok[g])
    g = (np.cumsum(ok) - 1)[g[sel]]
    k = int(ok.sum())
    if k == 0:
        return sel, g, np.zeros(0), 0
    X = np.stack([np.ones(len(sel)), u[sel] / size - i[sel] - 0.5, w[sel] / size - j[sel] - 0.5], 1)
    y = 1000 * h[sel]
    y = y - (np.bincount(g, y) / np.bincount(g))[g]
    A = np.stack([np.bincount(g, X[:, p] * X[:, q], k) for p in range(3) for q in range(3)], 1).reshape(k, 3, 3)
    B = np.stack([np.bincount(g, X[:, p] * y, k) for p in range(3)], 1)
    c = np.linalg.solve(A + 1e-6 * np.eye(3), B[..., None])[..., 0]
    return sel, g, y - (X * c[g]).sum(1), k


def rms_of(g, r, k):
    n = np.bincount(g, minlength=k)
    return np.sqrt(np.bincount(g, r * r, k) / np.maximum(n - 3, 1)), n


def uneven(v, f, dist=DIST):
    n, d, t = v.table
    on = t & v.away
    f.put("table|share of picture %", 100 * t.mean(), t.sum(), "%")
    h = 1000 * (v.P[on] @ n - d)
    a = v.area[on]
    f.put("uneven|table as a whole", np.sqrt((a * (h - np.average(h, weights=a)) ** 2).sum() / a.sum()), on.sum(), "mm")
    for name in ("table", "other"):
        for size in PATCH:
            R, G, Z, C, k0 = [], [], [], [], 0
            for m in (s for s in v.surfaces if s[0] == name):
                k = m[1] & v.away
                P = v.P[k]
                sel, g, r, num = patches(P, v.area[k], m[2], size)
                if not num:
                    continue
                e, c = rms_of(g, r, num)
                R.append(e)
                C.append(c)
                Z.append(np.bincount(g, v.still[k][sel] / 1000.0) / c)
                if name == "table" and size == 0.10:
                    res = np.full(v.valid.shape, np.nan)
                    res[tuple(x[sel] for x in np.nonzero(k))] = r
                    along(res, f)
                    brightness(v, k, sel, g, r, num, f)
            if not R:
                continue
            R, Z, C = map(np.concatenate, (R, Z, C))
            mm = f"{1000 * size:g} mm patches"
            if name == "table":
                f.put(f"uneven|table, {mm}", np.median(R), C.sum(), "mm")
                f.put(f"uneven|table, {mm}, worst tenth", np.percentile(R, 90), C.sum(), "mm")
            for b, q in bins(dist, Z, unit=" m"):
                if q.any():
                    f.put(f"uneven|{name}, {mm}, {b}", np.median(R[q]), C[q].sum(), "mm")


def along(res, f):
    s = np.nanmean(res ** 2)
    for k in LAGS:
        x, y = res[:, k:] * res[:, :-k], res[k:] * res[:-k]
        f.put(f"uneven|same at {k} px", (np.nanmean(x) + np.nanmean(y)) / 2 / s, np.isfinite(x).sum(), "corr")


def brightness(v, k, sel, g, r, num, f):
    """On one plane: how much further the brighter parts read, per factor 2 in infrared brightness."""
    if v.ir is None:
        return
    L = np.log2(np.maximum(cv2.blur(v.ir, (3, 3))[k][sel], 1e-3))
    c = np.bincount(g)
    L = L - (np.bincount(g, L) / c)[g]
    wide = np.sqrt(np.bincount(g, L * L, num) / c) > 0.35       # patches with bright and dark on them
    q = wide[g]
    if q.sum() > 50:
        f.put("wrong distance|per factor 2 in brightness, one plane", -(r[q] * L[q]).sum() / (L[q] ** 2).sum(), q.sum(), "mm")


# ------------------------------------------------------------------------------------------------------------ missing
def missing(v, f, dist=DIST):
    lit = v.lit
    miss = 1 - v.share
    f.put("lit part of the picture %", 100 * lit.mean(), lit.size, "%")
    f.put("missing|whole lit part %", 100 * miss[lit].mean(), lit.sum(), "%")
    z = v._filled[0] / 1000.0
    m = lit & v.away & (v.count >= 5) & (z < 2.5)
    f.put("missing|away from edges, to 2.5 m %", 100 * miss[m].mean(), m.sum(), "%")
    kinds = [("angle " + n, b & (z < 1.5)) for n, b in bins(ANGLE, v.angle, unit=" deg")] + list(bins(dist, z, unit=" m"))
    if v.ir is not None:
        kinds += [("bright " + n, b & (z < 1.5)) for n, b in bins((0, 0.03, 0.06) + BRIGHT, v.ir, unit=" x table")]
    for n, b in kinds:
        q = m & b
        if q.any():
            f.put(f"missing|always, {n} %", 100 * (v.share[q] < 0.05).mean(), q.sum(), "%")
            f.put(f"missing|sometimes, {n} %", 100 * ((v.share[q] >= 0.05) & (v.share[q] < 0.95)).mean(), q.sum(), "%")


# -------------------------------------------------------------------------------------------------- edges without truth
def transitions(z, max_gap=16):
    """The ways from one steady surface to another along rows and columns (depth_stats.edge_transitions' terms), the
    surfaces' slopes taken into account: arrays of (step mm, pixels between, of them missing, of them in between)."""
    out = []
    for img in (z.astype(np.float64), z.T.astype(np.float64)):
        v = img > 0
        tol = np.maximum(6.0, 0.006 * img[:, 1:-1])
        st = np.zeros_like(v)
        st[:, 1:-1] = v[:, 1:-1] & v[:, :-2] & v[:, 2:] & (np.abs(img[:, 1:-1] - img[:, :-2]) <= tol) & (np.abs(img[:, 1:-1] - img[:, 2:]) <= tol)
        r, c = np.nonzero(st)
        same = (r[1:] == r[:-1]) & (c[1:] - c[:-1] <= max_gap) & (c[1:] - c[:-1] > 1)
        r, p, q = r[:-1][same], c[:-1][same], c[1:][same]
        a, b, g = img[r, p], img[r, q], q - p
        back, on = np.maximum(p - 3, 0), np.minimum(q + 3, img.shape[1] - 1)
        sa = np.where(st[r, np.maximum(p - 2, 0)], (a - img[r, back]) / np.maximum(p - back, 1), 0)
        sb = np.where(st[r, np.minimum(q + 2, img.shape[1] - 1)], (img[r, on] - b) / np.maximum(on - q, 1), 0)
        sa, sb = np.where(np.abs(sa) < tol.max(), sa, 0), np.where(np.abs(sb) < tol.max(), sb, 0)
        jump = np.abs((b - sb * g / 2) - (a + sa * g / 2))
        keep = (jump > STEPS[0]) & (np.abs(b - a) > STEPS[0])
        r, p, q, a, b, g, jump = (x[keep] for x in (r, p, q, a, b, g, jump))
        lo, hi = np.minimum(a, b), np.maximum(a, b)
        margin = np.minimum(10, 0.25 * (hi - lo))
        none, fly = np.zeros(len(r), int), np.zeros(len(r), int)
        for k in range(1, max_gap):
            i = np.flatnonzero(k < g)
            x = img[r[i], p[i] + k]
            none[i] += x == 0
            fly[i] += (x > lo[i] + margin[i]) & (x < hi[i] - margin[i])
        out.append(np.stack([jump, g - 1, none, fly]))
    return np.hstack(out)


def steps(v, f):
    z = np.where(v.lit, v.median, 0)
    z = np.where(z < 2500, z, 0)
    one = v.frames[~v.disturbed][:: max(1, len(v.frames) // 8)]
    for what, t in (("", transitions(z)), (", one frame", np.hstack([transitions(np.where(v.lit & (x < 2500), x, 0)) for x in one]))):
        for n, b in bins(STEPS, t[0], unit=" mm"):
            if b.any():
                f.put(f"edge{what}|gap at {n}", t[1, b].mean(), t[1, b].sum(), "px")
                f.put(f"edge{what}|missing at {n}", t[2, b].mean(), t[1, b].sum(), "px")
                f.put(f"edge{what}|in between at {n}", t[3, b].mean(), t[1, b].sum(), "px")


# ------------------------------------------------------------------------------------------------------- known shapes
class Known:
    """What the known shapes and the measured table say every pixel should read."""

    def __init__(self, v, shapes):
        self.v, self.s = v, shapes
        self.z, self.id, self.N = shapes.cast(v.C, v.dirs)
        self.thing = np.array([s.solid for s in shapes.all] + [False])[self.id]
        t = v.table_z()
        self.table_z = t
        self.back = np.where(self.id >= 0, self.z, t)
        self.back = np.where((t > 0) & ~self.thing & (np.abs(self.back - t) < 40), t, self.back)     # the table as this camera reads it
        self.n, self.d = v.table[:2]


def expected(k, dirs):
    """The same through other rays: (depth, shape number)."""
    v = k.v
    z, i, _ = k.s.cast(v.C, dirs)
    with np.errstate(all="ignore"):
        t = (k.d - v.C @ k.n) / (dirs @ k.n) * 1000
    t = np.where((t > 0) & (t < 1e4), t, 0)
    thing = np.array([s.solid for s in k.s.all] + [False])[i]
    return np.where(thing | ((i >= 0) & ((t == 0) | (np.abs(z - t) >= 40))), z, t), i


def nearest(mask):
    """Index of the nearest True pixel, for every pixel, and how far it is."""
    d, lab = cv2.distanceTransformWithLabels((~mask).astype(np.uint8), cv2.DIST_L2, 5, labelType=cv2.DIST_LABEL_PIXEL)
    at = np.zeros(lab.max() + 1, int)
    at[lab[mask]] = np.flatnonzero(mask)
    return at[lab], d


def outlines(k, f, over=4):
    """Where the near side's outline is read, against where it truly is: every pixel within 6 px of the true outline of a
    known thing, by its distance from it to a quarter pixel; outside positive."""
    v = k.v
    rows = []
    for i, s in k.s.things():
        m = k.id == i
        if m.sum() < 60:
            continue
        r, c = np.nonzero(m)
        pad = REACH + 12
        r0, r1, c0, c1 = max(r.min() - pad, 0), min(r.max() + pad + 1, v.h), max(c.min() - pad, 0), min(c.max() + pad + 1, v.w)
        win = (slice(r0, r1), slice(c0, c1))
        zf, idf = expected(k, v.crop_rays(c0, r0, c1 - c0, r1 - r0, over))
        near = idf == i
        nf, zf = near.astype(np.uint8), zf.astype(np.float32)
        din, dout = cv2.distanceTransform(nf, cv2.DIST_L2, 5), cv2.distanceTransform(1 - nf, cv2.DIST_L2, 5)
        sd = np.where(near, 0.5 - din, dout - 0.5) / over
        # at whole pixels: the mean of the four fine cells around the centre
        o = over // 2
        at = lambda a: (a[o - 1::over, o - 1::over] + a[o::over, o::over] + a[o - 1::over, o::over] + a[o::over, o - 1::over]) / 4
        sd = at(cv2.GaussianBlur(sd.astype(np.float32), (0, 0), 1.0))
        g = np.stack(np.gradient(sd), -1)[..., ::-1]
        g /= np.maximum(np.linalg.norm(g, axis=-1, keepdims=True), 1e-6)
        z, got = v.median[win], v.median[win] > 0
        true, mine = k.back[win], m[win]
        inside, outside = sd < -1.0, sd > 1.0
        if inside.sum() < 20 or not (got & (sd < -2)).any():
            continue
        q = got & (sd < -2)
        off = np.median((z - true)[q])
        ai, _ = nearest(mine & inside)
        ao, _ = nearest(~mine & outside & (true > 0))
        zn, zo = true.ravel()[ai] + off, true.ravel()[ao]
        # both sides must really be there, as measured: a pixel well inside, one just outside the band
        si, _ = nearest(got & (sd < -2))
        so, do = nearest(got & (sd > REACH) & (sd < REACH + 4) & (true > 0) & ~mine)
        fine = np.abs(z.ravel()[si] - true.ravel()[si] - off) < 25
        fine &= (np.abs(z.ravel()[so] - true.ravel()[so]) < 25) & (do < 2 * REACH + 2)
        step = zo - zn
        # judged at the outline itself, for the pixels on both sides of it alike. What covers the thing (another thing
        # before it) is not its outline; a face seen so steeply that its depth runs away there has no clear one
        rim, _ = nearest(mine & (cv2.erode(mine.astype(np.uint8), np.ones((3, 3), np.uint8)) == 0))
        fine &= (step > 40) & (np.abs(true.ravel()[nearest(mine)[0]] - true.ravel()[ai]) < 0.25 * step)
        use = fine.ravel()[rim] & (step > 0) & (np.abs(sd) < REACH) & v.lit[win] & v.lens_ok[win]
        if use.sum() < 100:
            continue
        step = np.where(use, step.ravel()[rim], 0)
        half = zn[use] + (zo - zn)[use] / 2
        zz, st = z[use], step[use]
        isnear, isfar = got[use] & (zz < half), got[use] & (zz >= half)
        tol = np.maximum(8, 0.15 * st)
        between = got[use] & (zz > zn[use] + tol) & (zz < zo[use] - tol)
        rows.append(dict(name=s.name, sd=sd[use], g=g[use], near=isnear, far=isfar, between=between, none=~got[use], step=st))
    if not rows:
        return
    for r in rows + [{x: np.concatenate([r[x] for r in rows]) for x in rows[0] if x != "name"} | {"name": "all"}]:
        n = len(r["sd"])
        a = grow(r)
        if a is None:
            continue
        f.put(f"outline|{r['name']} grows by", a[0], n, "px")
        f.put(f"outline|{r['name']}, far side begins", a[1], n, "px")
        if r["name"] != "all":
            f.put(f"outline|{r['name']} moved to the right", a[2], n, "px")
            f.put(f"outline|{r['name']} moved down", a[3], n, "px")
            continue
        for w, t in (("left", r["g"][:, 0] < -0.7), ("right", r["g"][:, 0] > 0.7), ("upper", r["g"][:, 1] < -0.7), ("lower", r["g"][:, 1] > 0.7)):
            if t.any():
                f.put(f"outline|{w} sides grow by", shifted(r, t)[0], t.sum(), "px")
        for lo, hi in ((40, 100), (100, 300), (300, 3000)):
            t = (r["step"] >= lo) & (r["step"] < hi)
            if t.any():
                f.put(f"outline|grows by, steps {lo}-{hi} mm", shifted(r, t)[0], t.sum(), "px")
        for x in range(-REACH, REACH):
            t = (r["sd"] >= x) & (r["sd"] < x + 1)
            for w in ("near", "far", "between", "none"):
                if t.any():
                    f.put(f"outline|{w} at {x:+d}..{x + 1:+d} px %", 100 * r[w][t].mean(), t.sum(), "%", 100)


def shifted(r, t):
    """(where the near side ends, where the far side begins), px outside the true outline, over the pixels t: by adding up
    the shares of near and far in rings a pixel wide, which needs no edge to be found."""
    d, near, far = r["sd"][t], r["near"][t].astype(float), r["far"][t].astype(float)
    # holes that are everywhere, well inside too, are no matter of the outline
    a, b = near[d < -4], far[d > 5]
    a, b = (max(x.mean(), 0.7) if len(x) > 20 else 1.0 for x in (a, b))
    ring = np.clip(np.floor(d).astype(int) + REACH, 0, 2 * REACH - 1)
    c = np.bincount(ring, minlength=2 * REACH)
    out = np.arange(2 * REACH) >= REACH
    share = lambda x, else_: np.where(c > 0, np.bincount(ring, x, 2 * REACH) / np.maximum(c, 1), else_)
    return (share(near / a, ~out) - (~out).astype(float)).sum(), (out - share(far / b, out)).sum()


def grow(r):
    """All around: (grows by, far side begins, moved right, moved down). Growing is what all sides do alike, a move what
    opposite sides do oppositely: a thing told to stand a little beside its place only moves."""
    a = np.degrees(np.arctan2(r["g"][:, 1], r["g"][:, 0]))
    X, y, y2, w = [], [], [], []
    for b in range(-180, 180, 30):
        t = (a >= b) & (a < b + 30)
        if t.sum() < 40:
            continue
        m = r["g"][t].mean(0)
        X.append([1, *m])
        n, e = shifted(r, t)
        y.append(n)
        y2.append(e)
        w.append(t.sum())
    if len(X) < 4:
        return None
    X, w = np.array(X), np.sqrt(np.array(w, float))[:, None]
    if np.linalg.svd(X * w, compute_uv=False)[-1] < 0.15 * np.linalg.norm(w):      # only seen from some sides
        return None
    c = np.linalg.lstsq(X * w, np.array([y, y2]).T * w, rcond=None)[0]
    return c[0, 0], c[0, 1], c[1, 0], c[2, 0]


def flat_faces(k, i):
    """The flat faces of a thing the camera sees: [(mask, normal)], larger first."""
    m = k.id == i
    N = k.N[m]
    Pt = k.v.C + k.v.dirs[m] * k.z[m][:, None] / 1000
    left = np.ones(len(N), bool)
    out = []
    while left.sum() > 60 and len(out) < 6:
        q = np.unique(np.round(N[left] / 0.04).astype(int), axis=0, return_counts=True)
        n = q[0][q[1].argmax()] * 0.04
        on = left & (N @ (n / np.linalg.norm(n)) > np.cos(np.radians(4)))
        if on.sum() < 40:
            break
        n = N[on].mean(0)
        n /= np.linalg.norm(n)
        on = left & (N @ n > np.cos(np.radians(2)))
        if on.sum() < 40:
            break
        d = np.median(Pt[on] @ n)
        flat = on & (np.abs(Pt @ n - d) < 0.0008)
        left &= ~on
        if flat.sum() > 40:
            a = np.zeros(m.shape, bool)
            a[m] = flat
            out.append((a, n))
    return out


def faces(k, f):
    """Tops and upright sides of known things: how wrong they read, and how that changes towards edges and the foot."""
    v = k.v
    up = k.n
    off = 1000 * (v.P @ up - k.d)          # height above the table's plane
    tops, by_edge, by_foot, sides_e = {}, {}, {}, []
    seen = v.valid & (k.id >= 0)
    for i, s in k.s.things():
        for m, n in flat_faces(k, i):
            top, side = n @ up > 0.98, abs(n @ up) < 0.2
            if not (top or side):
                continue
            rim = m & (cv2.erode(m.astype(np.uint8), np.ones((3, 3), np.uint8)) == 0)
            Pt = v.C + v.dirs * (k.z / 1000)[..., None]
            q = m & seen & (np.abs(v.still - k.z) < 40)
            if q.sum() < 30:
                continue
            e = -(v.still - k.z)[q] * (v.dirs[q] @ n)         # along the normal, + = too far
            if side and s.pm > KNOWN_M:
                continue
            d = 1000 * cKDTree(Pt[rim]).query(Pt[q])[0]
            deep = d > min(12, 0.5 * d.max())
            base = np.median(e[deep])
            for b, t in bins((0, 4, 8, 12, 20, 40), d):
                by_edge.setdefault(("top" if top else "side", b), []).append(e[t] - np.median(e[d > 0.6 * d.max()]))
            if top:
                # the table right around the thing, so that a table read as a bowl is no height
                h = off[q][deep]
                if s.name not in tops or tops[s.name][1] < deep.sum():
                    tops[s.name] = (np.median(h) - near_table(k, m), int(deep.sum()))
            else:
                f.put(f"wrong distance|{s.name}, upright side {side_name(v, n)}", base, deep.sum(), "mm", pm=1000 * s.pm)
                sides_e.append(e[deep])
                foot = (Pt[q] @ up) - (s.V @ up).min()
                if foot.max() > 0.04:
                    for b, t in bins((0, 5, 10, 20, 40), 1000 * foot):
                        by_foot.setdefault(b, []).append(e[t] - np.median(e[foot > 0.6 * foot.max()]))
    for name, (h, n) in tops.items():
        s = next(s for s in k.s.all if s.name == name)
        t, pm = k.s.height(s)
        f.put(f"wrong height|{name} above the table", h - 1000 * t, n, "mm", pm=1000 * pm)
        if s.rests_on and s.rests_on.name in tops:
            f.put(f"wrong height|{name} above {s.rests_on.name}", h - tops[s.rests_on.name][0] - 1000 * s.tall(k.s.up), min(n, tops[s.rests_on.name][1]), "mm", pm=1000 * s.size_pm)
    if sides_e:
        x = np.concatenate(sides_e)
        f.put("wrong distance|all upright sides", np.median(x), len(x), "mm", pm=4)
    for (kind, b), x in by_edge.items():
        x = np.concatenate(x)
        f.put(f"near an edge|{kind}, {b} mm from it", np.median(x) if len(x) else None, len(x), "mm")
    for b, x in by_foot.items():
        x = np.concatenate(x)
        f.put(f"in the corner|upright side, {b} mm over its foot", np.median(x) if len(x) else None, len(x), "mm")


def side_name(v, n):
    x = v.T[:3, 0] @ n
    return "facing left" if x < -0.35 else "facing right" if x > 0.35 else "facing the camera"


def near_table(k, m):
    """The table's median height, mm above its plane, 60-250 mm around the pixels m."""
    v = k.v
    if not hasattr(k, "_free"):
        k._free = v.table[2] & v.away & ~k.thing
        k._free_P = v.P[k._free]
    Pt = v.C + v.dirs[m] * (k.z[m] / 1000)[:, None]
    c = Pt.mean(0)
    d = np.linalg.norm((k._free_P - c) - ((k._free_P - c) @ k.n)[:, None] * k.n, axis=1)
    r = np.linalg.norm((Pt - c), axis=1).max()
    q = (d > r + 0.06) & (d < r + 0.25)
    return 1000 * np.median(k._free_P[q] @ k.n - k.d) if q.sum() > 100 else 0.0


def beside(k, f):
    """The table next to the foot of what stands on it: how much too far it reads, against the table further away."""
    v = k.v
    feet = []
    for _, s in k.s.things():
        h = s.V @ k.s.up
        if s.rests_on is None and np.ptp(h) > 0.015:
            t = np.linspace(0, 1, 40)
            low = s.V[h < h.min() + 0.012]
            if len(low) < 3:
                continue
            xy = cv2.convexHull(low[:, :2].astype(np.float32))[:, 0]
            nxt = np.roll(xy, -1, 0)
            feet.append((xy[:, None] * (1 - t)[None, :, None] + nxt[:, None] * t[None, :, None]).reshape(-1, 2))
    if not feet:
        return
    n = v.valid & ~k.thing & (np.abs(v.still - k.table_z) < 60) & v.lit
    # not where the table is behind the thing: there its outline is what is measured
    step = np.zeros(v.valid.shape, bool)
    b = k.back
    for ax in (0, 1):
        a = np.abs(np.diff(b, 2, axis=ax)) > 12
        step[(slice(1, -1), slice(None)) if ax == 0 else (slice(None), slice(1, -1))] |= a
    n &= cv2.distanceTransform((~step).astype(np.uint8), cv2.DIST_L2, 5) > STEP_PX
    d = 1000 * cKDTree(np.vstack(feet)).query(v.P[n][:, :2])[0]
    e = 1000 * (k.d - v.P[n] @ k.n)          # + = too far (below the table)
    ring = (d > 80) & (d < 250) & (np.abs(e) < 12)
    if ring.sum() < 100:
        return
    e = e - np.median(e[ring])
    for b, t in bins((0, 10, 20, 40, 80), d):
        t &= np.abs(e) < 15                   # more is a cable or the arm
        f.put(f"in the corner|table, {b} mm from a foot", np.median(e[t]) if t.any() else None, t.sum(), "mm")


# --------------------------------------------------------------------------------------------------------- both cameras
def pair(views):
    out = Figures()
    planes = {}
    for side, v in views.items():
        n, d, m = v.table
        s, a = v.camera.bias
        z = s * v.still / 1000.0 + a
        q = m & v.away
        planes[side] = {"as read": (n, d, q.sum())}
        on = v.C + v.dirs[q] * z[q][:, None]
        from .ruler import fit_plane

        n2, d2 = fit_plane(on)
        planes[side]["told bias taken out"] = (n2, d2, q.sum()) if n2 @ n > 0 else (-n2, -d2, q.sum())
    for how in ("as read", "told bias taken out"):
        (n, d, k), (m, e, j) = planes["left"][how], planes["right"][how]
        at = lambda n, d: (d - n[0] * 0.3) / n[2]      # its height at the middle of the working area
        out.put(f"two tables|height, right minus left, {how}", 1000 * (at(m, e) - at(n, d)), min(k, j), "mm")
        out.put(f"two tables|tilt, {how}", np.degrees(np.arccos(min(1.0, abs(n @ m)))), min(k, j), "deg")
    return out
