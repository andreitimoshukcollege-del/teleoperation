"""A box's size held by its straight edges in the fixed cameras' pictures (after heldout.true_size): the creases between
two faces a camera sees, and the sides of its outline. An outline alone, a pixel too wide, makes a small cube 5 mm long."""
import cv2
import numpy as np
from scipy.optimize import least_squares

ROUNDS_MM = (4.0, 2.5, 1.5)     # an edge is looked for this near the box's own line: the outline's error, then less
GAP = 0.45                      # ... and never nearer to the next parallel edge than to its own
SLOPE_PX = 1.5                  # how much more one end of an edge may be off than the other
CONTRAST = 0.010                # a step of linear light this small is noise or a stain, not an edge
RIVAL = 0.8                     # a second step nearly as strong (a printed line, a flap): the edge is not read
BLUR_PX = 0.9                   # the pictures' own blur
SIDE_PX = 0.8                   # a sharp mask, a picture's blur and the calibration put a line this far off
MASK_PX = 1.7                   # the mask's border, a point every 2 px, used where no side was read: they err together
SOFT = 0.3                      # of the rounding: the light's direction moves the middle of a rounded crease that much
UP = 3 ** 0.5                   # light from above falls as 1 + cos: that middle is 60 deg from the top, not 45
RISE = 0.4                      # ... and 25 to 75 % of the step take this part of the rounding's width,
RISE_PX = 1.5                   # ... of a perfectly sharp crease this (the blur)
RISE_CONTRAST = 0.15            # ... measured on clear steps only
SHIFT_PX, BASE_M, ROUND_M = 1.0, 0.0015, 0.005   # priors: a camera's calibration, the support's height, the rounding,
TURN = np.radians(0.7)          # ... and a camera's turn about the box: 1 deg between two, on good days 0.4 to 0.8
MIN_CREASES = 4                 # a camera sees three at most: a printed line read as one of three is not outvoted
MAX_SD_M, MAX_MISS_PX = 0.0025, 1.0             # else too little was read, or lines that are not this box's


class Box:
    """The box at raw (prim.Hyps), lifted by z, for a camera that sees it turned about its centre by turn (rad)."""
    def __init__(self, kind, raw, z, T, turn=(0.0, 0.0, 0.0)):
        c, s, (a, b, h) = np.cos(raw[2]), np.sin(raw[2]), np.exp(raw[3:6])
        M = np.array([[c, -s, 0, raw[0]], [s, c, 0, raw[1]], [0, 0, 1, h / 2 + z], [0, 0, 0, 1]])
        self.M, self.h, self.along = T @ M, np.array([a, b, h / 2]), 1 if kind == "lay" else 2
        self.M[:3, :3] = cv2.Rodrigues(np.array(turn, float))[0] @ self.M[:3, :3]
        f = 1 / (1 + np.exp(-raw[6:8]))
        self.R, self.r = f[0] * min(a, h / 2 if kind == "lay" else b), f[1] * min(a, b, h / 2)

    def px(self, v, X):
        return v.project(X @ self.M[:3, :3].T + self.M[:3, 3])[0]

    def eye(self, v):
        return np.linalg.solve(self.M[:3, :3], v.C - self.M[:3, 3])

    def hull(self, v):
        t, q = np.meshgrid(np.linspace(0, np.pi / 2, 5), np.linspace(0, np.pi / 2, 7))
        i, k = self.r * (1 - np.cos(t)), np.maximum(self.R - self.r * (1 - np.cos(t)), 0)
        o = [j for j in range(3) if j != self.along]
        X = np.empty(t.shape + (3,))
        X[..., o[0]], X[..., o[1]] = self.h[o[0]] - i - k + k * np.cos(q), self.h[o[1]] - i - k + k * np.sin(q)
        X[..., self.along] = self.h[self.along] - self.r + self.r * np.sin(t)
        p = self.px(v, (X.reshape(1, -1, 3) * (np.indices((2, 2, 2)).reshape(3, 8, 1).transpose(1, 2, 0) * 2 - 1)).reshape(-1, 3))
        return cv2.convexHull((p - p[0]).astype(np.float32))[:, 0].astype(float) + p[0]

    def edges(self, v):
        """{(axis, side, side): it is a crease} of the edges v sees."""
        o = self.eye(v)
        n = {(a, s, t): sum(o[i] * j > self.h[i] for i, j in zip([i for i in range(3) if i != a], (s, t)))
             for a in range(3) for s in (-1, 1) for t in (-1, 1)}
        return {k: c == 2 for k, c in n.items() if c}

    def line(self, v, key, crease):
        """The two ends of an edge's straight part in the picture, on its rounding where the picture has the step."""
        a, *side = key
        o = [i for i in range(3) if i != a]
        r, end = (self.R, self.r) if a == self.along else (self.r, self.R)
        X = np.zeros((2, 3))
        X[:, o], X[:, a] = np.array(side) * (self.h[o] - r), np.array([-1, 1]) * max(self.h[a] - end, 0.1 * self.h[a])
        n = np.zeros((2, 3))
        n[:, o] = np.array(side) * ((UP, 1) if o[1] == 2 else (1, 1))
        if not crease:
            w = np.cross(np.eye(3)[a], X - self.eye(v))
            n = w * np.sign((w * n).sum(1))[:, None]
        return self.px(v, X + r * n / np.linalg.norm(n, axis=1, keepdims=True))


def normal(p):
    t = p[1] - p[0]
    L = max(np.linalg.norm(t), 1e-9)
    return np.array([t[1], -t[0]]) / L, t / L, L


def across(I, p, u, x, how=cv2.INTER_LINEAR):
    n, t, _ = normal(p)
    if len(u) >= 32767:                     # more than OpenCV takes in one picture
        return np.zeros((len(u), len(x)) + I.shape[2:], I.dtype)
    P = (p[0] + u[:, None, None] * t + x[None, :, None] * n).astype(np.float32)
    return cv2.remap(I, P[..., 0], P[..., 1], how)


def read(I, ok, p, near, rise=None):
    """The straight step in I (linear light) nearest the line p -> its offsets along the normal at both ends (None: no
    clear one) and the pixels read; None where the edge is too short or hidden. rise 1 or -1: only a step to brighter or
    to darker along the normal; these and 0: the step most of the line shows, so that no row of letters counts."""
    L = normal(p)[2]
    u, x = np.arange(min(2, L / 8), L - min(2, L / 8), 1.0 if rise is None else max(L / 60, 1)), np.arange(-near - 3, near + 3.01, 0.25)
    see = across(ok, p, u, x, cv2.INTER_NEAREST).min(1) > 0 if len(u) else np.zeros(0)
    if see.sum() < max(4, 0.3 * len(u)):
        return None
    k = np.arange(-11, 12) * 0.25 / BLUR_PX
    g = k * np.exp(-k * k / 2)
    G, f = cv2.filter2D(across(I, p, u, x), -1, (g / np.abs(g).sum() * 2)[None], borderType=cv2.BORDER_REPLICATE)[see], u[see] / L
    o = np.arange(12, len(x) - 12)
    n = np.arange(len(f))
    S = np.zeros((len(o), len(o)))                     # the mean step along a line from offset i to offset j
    for i in range(len(o)):
        for j in range(max(i - int(SLOPE_PX * 4), 0), min(i + int(SLOPE_PX * 4) + 1, len(o))):
            c = o[i] + f * (j - i)
            c, w = c.astype(int), (c % 1)[:, None]
            g = G[n, c] * (1 - w) + G[n, c + 1] * w
            g = g.mean(0) if rise is None else np.median(g, 0)
            S[i, j] = rise * g.mean() if rise else np.linalg.norm(g)
    a, b = np.meshgrid(x[o], x[o], indexing="ij")
    Q = S * np.exp(-((a + b) / 2 / near) ** 2 / 2 - ((b - a) / SLOPE_PX) ** 2 / 2)
    i, j = np.unravel_index(Q.argmax(), Q.shape)
    top = np.array([Q[np.abs(a + b - 2 * y) < 0.26].max() for y in x[o]])
    away = [top[k] for k in range(1, len(o) - 1) if top[k] >= max(top[k - 1], top[k + 1]) and abs(2 * x[o][k] - a[i, j] - b[i, j]) > 2.5]
    if S[i, j] < CONTRAST or max(away, default=0) > RIVAL * Q[i, j] or {i, j} & {0, len(o) - 1}:
        return None, len(f)
    fine = [0.125 * (z[0] - z[2]) / min(z[0] - 2 * z[1] + z[2], -1e-9) for z in (S[i - 1:i + 2, j], S[i, j - 1:j + 2])]
    return np.array([a[i, j], b[i, j]]) + np.clip(fine, -0.125, 0.125), len(f)


def rounding(I, q, w, px_per_m):
    """The rounding (m) of the crease q by how gradual its step is within w px; None where that shows too little."""
    x = np.arange(-w, w + 0.01, 0.25)
    f = np.median(across(I, q, np.arange(1, max(normal(q)[2] - 1, 2), 1.0), x), 0)
    d, m = f[-4:].mean(0) - f[:4].mean(0), len(x) // 2
    y = (f - f[:4].mean(0)) @ d / max(d @ d, 1e-12)
    W = 0.25 * (np.argmax(np.r_[y[m:], 1] >= 0.75) + np.argmax(np.r_[y[m::-1], 0] <= 0.25))
    if w < 3 or np.linalg.norm(d) < RISE_CONTRAST or W > 0.8 * w:
        return None
    return np.sqrt(max(W * W - RISE_PX ** 2, 0)) / RISE / max(px_per_m, 100)


def border(m, ign):
    """The mask's border every 2 px, without what an occluder or the picture's end cuts."""
    q = max(cv2.findContours(m.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0], key=len)[:, 0]
    bad = cv2.dilate(np.pad(ign[4:-4, 4:-4], 4, constant_values=True).astype(np.uint8), np.ones((7, 7), np.uint8)) > 0
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(q, axis=0), axis=1))]
    q = q[np.searchsorted(s, np.arange(0, s[-1], 2.0))]        # every 2 px of its length, diagonal or not
    return q[~bad[q[:, 1], q[:, 0]]].astype(float)


def whole(m, ign):
    """The share of a mask's border that neither an occluder nor the picture's end cuts."""
    q = max(cv2.findContours(m.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0], key=len)
    return 2 * len(border(m, ign)) / max(cv2.arcLength(q, True), 1)


def fit(kind, raw, Tbp, sil, pics, sigma=None, start=None):
    """The box nearest its edges in pics (one per view of sil), from raw. -> dict(raw, z, off (nv, 2), turn (nv, 3; rad),
    sd (m, per edge), miss (px), creases (read, seen), ok: enough was read). sigma, start (nv; nv, 2): how far off (px) each
    view's place may put the box, and where it starts; without them SHIFT_PX and 0."""
    nv, I = len(sil), [(p.astype(np.float32) / 255) ** 2.2 for p in pics]
    clear = [cv2.erode((~g).astype(np.uint8), np.ones((3, 3), np.uint8)) for *_, g in sil]
    rim = [border(m, g) for _, m, g in sil]
    step = np.r_[.002, .002, .02, .05, .05, .05, .5, .5, .002, np.tile([1, 1, .01, .01, .01], nv)]
    x, lines, done = np.r_[np.asarray(raw, float).reshape(-1), 0, np.zeros(5 * nv)], [], {}
    sigma = np.full(nv, SHIFT_PX) if sigma is None else np.maximum(sigma, SHIFT_PX)
    if start is not None:
        x[9:].reshape(nv, 5)[:, :2] = start

    def box(x, k):
        return Box(kind, x[:8], x[8], Tbp, x[11 + 5 * k:14 + 5 * k]), x[9 + 5 * k:11 + 5 * k]

    def cam(x, k):                        # -> how far its lines (px, both ends) and its mask's border are off
        v, at = sil[k][0], x[np.r_[:9, 9 + 5 * k:14 + 5 * k]].tobytes()
        if (k, at) not in done:           # most of a jacobian's steps are another camera's
            b, off = box(x, k)
            out = []
            for _, key, crease, q, *_ in [l for l in lines if l[0] == k]:
                p = b.line(v, key, crease) + off
                out.append((q - p[0]) @ normal(p)[0])
            w = np.ones(len(rim[k]))
            for _, _, _, q, *_ in [l for l in lines if l[0] == k and not l[2]]:   # a side read says it better
                n, t, L = normal(q)
                s = (rim[k] - q[0]) @ t
                w[(s > 0) & (s < L) & (np.abs((rim[k] - q[0]) @ n) < 4)] = 0
            H = (b.hull(v) + off).astype(np.float32).reshape(-1, 1, 2)
            d = np.array([cv2.pointPolygonTest(H, p, True) for p in rim[k].tolist()]) - 0.5
            done[k, at] = out, w * np.sign(d) * np.sqrt(2 * (np.sqrt(1 + d * d) - 1)) / MASK_PX
        return done[k, at]

    def res(x):
        off, rims = zip(*(cam(x, k) for k in range(nv)))
        out = [np.clip(o / l[4], -6, 6) for o, l in zip(sum(off, []), lines)] + list(rims)      # lines: camera by camera
        b = box(x, 0)[0]
        read_r = [(b.R if l[1][0] == b.along else b.r, l[5]) for l in lines if l[5] is not None]
        free = [r for r, axes in ((b.R, {b.along}), (b.r, {0, 1, 2} - {b.along})) if not any(l[5] is not None and l[1][0] in axes for l in lines)]
        cams = x[9:].reshape(-1, 5) / np.c_[sigma, sigma, np.full((nv, 3), TURN)]
        return np.concatenate(out + [cams.ravel(), [x[8] / BASE_M], np.array(free) / ROUND_M,
                                     [np.clip((r - m) / (0.001 + 0.3 * m), -3, 3) for r, m in read_r]])

    for mm in ROUNDS_MM:
        found, seen = [], 0
        for k, (v, *_) in enumerate(sil):
            b, off = box(x, k)
            E = b.edges(v)
            at = {e: b.line(v, e, c) + off for e, c in E.items()}
            scale = v.K[0, 0] / np.linalg.norm(b.M[:3, 3] - v.C)
            for e, crease in E.items():
                if e[0] != 2 and e[2] < 0:         # at the foot the picture has the shadow's edge, not the box's
                    continue
                n = normal(at[e])[0]
                gap = min([np.abs((at[o] - at[e][0]) @ n).min() for o in E if o[0] == e[0] and o != e], default=99)
                near = min(mm * scale / 1000, GAP * gap)
                got = read(I[k], clear[k], at[e], near) if near >= 1 else None
                seen += crease and got is not None
                if got is None or got[0] is None:
                    continue
                q, r = at[e] + got[0][:, None] * n, b.R if e[0] == b.along else b.r
                sig = np.hypot((0.4 + SOFT * r * scale * crease) / np.sqrt(max(got[1] / 6, 1) / 2), SIDE_PX)
                o = [i for i in range(3) if i != e[0]]
                X = np.zeros((2, 3))               # from face to face over a rounding of 1 mm, for the crease's width
                X[:, o] = np.array(e[1:]) * (b.h[o] - 0.001 * np.eye(2))
                wide = rounding(I[k], q, min(6, gap / 2), 1000 * abs(np.diff(b.px(v, X), axis=0)[0] @ n)) if crease else None
                found.append((k, e, crease, q, sig, wide))
        lines = found
        done.clear()

        def jac(y, x0=x):
            f = res(x0 + y * step)
            return np.stack([(res(x0 + (y + 0.05 * e) * step) - f) / 0.05 for e in np.eye(len(y))], 1)
        s = least_squares(lambda y, x0=x: res(x0 + y * step), 0 * x, jac, max_nfev=20, xtol=1e-3, ftol=1e-4)
        x = x + s.x * step
    w, V = np.linalg.eigh(s.jac.T @ s.jac)             # what nothing measures is unknown (a pseudo-inverse says 0: perfect)
    sd = np.sqrt((V ** 2 / np.maximum(w, 1e-15 * w[-1])).sum(1))[3:6] * step[3:6] * np.exp(x[3:6]) * (2, 2, 1)
    far = float(np.mean([np.abs(o).mean() for k in range(nv) for o in cam(x, k)[0]])) if lines else 99.0
    n = sum(l[2] for l in lines)
    cams = x[9:].reshape(-1, 5)
    return dict(raw=x[:8], z=x[8], off=cams[:, :2], turn=cams[:, 2:], sd=sd, miss=far, creases=(int(n), int(seen)),
                lines=lines, ok=bool(n >= max(MIN_CREASES, seen / 2) and sd.max() <= MAX_SD_M and far <= MAX_MISS_PX))
