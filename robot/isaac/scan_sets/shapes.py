"""Objects made by recipe, as plain closed meshes with exact sizes, and the pictures printed on them.

A shape stands with its foot at z = 0, the middle of its box over the origin, metres. A curved surface has so many facets
that it lies within ``SAG_MM`` of the true form. Texture coordinates as in USD: u to the right, v up, (0, 0) the picture's
lower left corner, repeating beyond 1. Numpy alone, so Isaac's Python can import it.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

SAG_MM = 0.02
PICTURES = True                         # False: every surface in one colour, for questions about shape alone
GLOSS = {"matt": 0.8, "satin": 0.45, "glossy": 0.15, "mirror": 0.02}  # roughness


@dataclass
class Material:
    name: str
    colour: tuple = (0.6, 0.6, 0.6)     # sRGB 0..1; the texture's mean when there is one
    texture: object = None              # None, a path or a uint8 (h, w, 3) sRGB picture
    roughness: float = 0.8
    metallic: float = 0.0
    gloss: str = "matt"
    transparent: bool = False
    ir: object = None                   # brightness at 850 nm, 0..1; None: guessed from the colour
    bright: float = 1.0                 # how many times more light it sends back than its picture says: a lit wall, a window


@dataclass
class Part:
    V: np.ndarray
    F: np.ndarray
    UV: object                          # (m, 3, 2) or None
    material: Material


# --- pictures --------------------------------------------------------------------------------------------------------

# 5 x 7 letters, five columns each, the lowest bit on top
_FONT = {c: bytes.fromhex(h) for c, h in zip("ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789", (
    "7e1111117e 7f49494936 3e41414122 7f4141221c 7f49494941 7f09090901 3e4149497a 7f0808087f 00417f4100 2040413f01 "
    "7f08142241 7f40404040 7f020c027f 7f0408107f 3e4141413e 7f09090906 3e4151215e 7f09192946 4649494931 01017f0101 "
    "3f4040403f 1f2040201f 3f4038403f 6314081463 0708700807 6151494543 3e5149453e 00427f4000 4261514946 2141454b31 "
    "1814127f10 2745454539 3c4a494930 0171090503 3649494936 064949291e").split())}


def _glyph(c):
    return (np.frombuffer(_FONT[c], np.uint8)[None] >> np.arange(7)[:, None]) & 1


def noise(h, w, cell, rng):
    """Smooth noise in -1..1, (h, w), its bumps ``cell`` = (rows, columns) pixels apart."""
    cy, cx = (cell, cell) if np.isscalar(cell) else cell
    g = rng.uniform(-1, 1, (int(h / cy) + 3, int(w / cx) + 3)).astype(np.float32)
    y, x = np.arange(h) / cy, np.arange(w) / cx
    j, i = y.astype(int), x.astype(int)
    fy, fx = (y - j)[:, None].astype(np.float32), (x - i)[None].astype(np.float32)
    fy, fx = fy * fy * (3 - 2 * fy), fx * fx * (3 - 2 * fx)
    a = g[j] * (1 - fy) + g[j + 1] * fy
    return a[:, i] * (1 - fx) + a[:, i + 1] * fx


def rough(h, w, rng, coarsest=256, aspect=1.0):
    """Noise with detail at every scale, sd about 0.35; aspect > 1 stretches it along the columns."""
    out, c, k = np.zeros((h, w), np.float32), float(coarsest), 0
    while c >= 1.5:
        out += noise(h, w, (max(1.0, c / aspect), c), rng) * (0.5 if k else 0.7)
        c, k = c / 2.5, k + 1
    return out / math.sqrt(max(k, 1)) * 1.3


# What two of our cameras both see on a bare real table or a plain thing, sd in % of the light: at 2 to 4, 4 to 8, 8 to 16 and
# 16 to 32 mm nothing on 18 December, .03 .07 .12 .17 on the 15th, .03 .07 .13 .23 on the 20th, the strongest of both .04 .10 .17 .31.
# The rest that a camera sees there (.1 to .8) is its own: grain, gloss, JPEG. FAINT_SD: that strongest, taken back through our cameras,
# which show .4 (4 to 8 mm) to .7 (16 to 32 mm) of what is painted on a bright table.
FAINT_SD = (0.006, 0.5)                     # of the light, over 6 mm; and how it grows with the scale


def faint(h, w, px_mm, rng):
    """How uneven a surface of one colour is: from not at all to as much as the most uneven real one, drawn for each surface."""
    much, out, c = rng.uniform(0, 1), np.zeros((h, w), np.float32), 300.0
    while c >= 3 and c * px_mm >= 1.5:
        x = noise(h, w, c * px_mm, rng)
        out += x * (FAINT_SD[0] * min(c / 12, 4) ** FAINT_SD[1] / max(float(x.std()), 1e-3))     # a cell of 12 mm shows at 6
        c /= 2
    return much * out


def marks(h, w, px_mm, rng, a_m2=6):
    """The few marks a used table has: short scratches and spots, a_m2 on a square metre, 4 to 12 % off its colour."""
    import cv2

    im = np.zeros((h, w), np.float32)
    for _ in range(rng.poisson(a_m2 * h * w / (1e3 * px_mm) ** 2)):
        p, a, n = rng.uniform(0, 1, 2) * (w, h), rng.uniform(0, math.pi), rng.choice([0, 0, rng.uniform(10, 60)]) * px_mm
        q = p + n * np.array([math.cos(a), math.sin(a)])
        cv2.line(im, tuple(p.astype(int).tolist()), tuple(q.astype(int).tolist()), float(rng.choice([-1, 1]) * rng.uniform(0.04, 0.12)),
                 max(1, int((rng.uniform(0.5, 1.5) if n else rng.uniform(2, 5)) * px_mm)))
    return im


def _ink(rng, base):
    """A colour that stands out from base."""
    for _ in range(20):
        c = rng.uniform(0.03, 0.97, 3)
        if abs(c.mean() - np.mean(base)) > 0.25:
            break
    return c


def printed(h, w, colour, rng):
    """A made-up cover or label, (h, w, 3) 0..1: blocks, stripes, discs, letters, fine pattern."""
    im = np.empty((h, w, 3), np.float32)
    im[:] = colour
    s = min(h, w)
    for _ in range(int(rng.integers(4, 8))):
        bh, bw = (rng.uniform(0.12, 0.5, 2) * (h, w)).astype(int) + 2
        y, x = int(rng.integers(0, max(1, h - bh))), int(rng.integers(0, max(1, w - bw)))
        box, c, kind = im[y:y + bh, x:x + bw], _ink(rng, colour), rng.integers(0, 4)
        yy, xx = np.mgrid[0:box.shape[0], 0:box.shape[1]]
        if kind == 0:
            box[:] = c
        elif kind == 1:                 # stripes
            p, a = max(3.0, s * rng.uniform(0.02, 0.08)), rng.uniform(0, math.pi)
            box[((yy * math.sin(a) + xx * math.cos(a)) / p) % 1 < 0.5] = c
        elif kind == 2:                 # rings
            r = np.hypot(yy - bh / 2, xx - bw / 2)
            box[(r < min(bh, bw) / 2) & ((r / max(3.0, s * 0.04)) % 1 < 0.6)] = c
        else:                           # a fine pattern
            p = max(2, int(s * 0.012))
            box[rng.random((bh // p + 1, bw // p + 1)).repeat(p, 0).repeat(p, 1)[:box.shape[0], :box.shape[1]] < 0.45] = c
    y = int(h * 0.06)
    while y < h * 0.95:                 # lines of letters, a few large, many small
        k = max(1, int(s * rng.choice([0.004, 0.007, 0.012, 0.022], p=[0.3, 0.35, 0.2, 0.15])))
        x, c = int(w * rng.uniform(0.03, 0.4)), _ink(rng, colour)
        while x + 6 * k < w * 0.97 and y + 7 * k < h and rng.random() > 0.04:
            if rng.random() > 0.15:
                g = _glyph(list(_FONT)[rng.integers(0, len(_FONT))]).repeat(k, 0).repeat(k, 1).astype(bool)
                im[y:y + 7 * k, x:x + 5 * k][g] = c
            x += 6 * k
        y += int(k * rng.uniform(9, 22)) + 1
    return im


def _words(im, y, x, k, n, c, rng):
    """One line of n letters, k pixels a dot, its upper left corner at (y, x), as far as it fits."""
    for i in range(n):
        a = x + 6 * k * i
        if y < 0 or a < 0 or y + 7 * k > im.shape[0] or a + 5 * k > im.shape[1]:
            return
        g = _glyph(list(_FONT)[rng.integers(0, len(_FONT))]).repeat(k, 0).repeat(k, 1).astype(bool)
        im[y:y + 7 * k, a:a + 5 * k][g] = c


def labelled(h, w, colour, rng):
    """A plain surface with one label: a pale field, a heading and a few lines of small letters."""
    im = np.empty((h, w, 3), np.float32)
    im[:] = colour
    bh, bw = int(h * rng.uniform(0.35, 0.6)), int(w * rng.uniform(0.3, 0.55))
    y, x = int((h - bh) * rng.uniform(0.2, 0.8)), int((w - bw) * rng.uniform(0.2, 0.8))
    box, base = im[y:y + bh, x:x + bw], rng.uniform(0.75, 0.93) * np.array([1, 0.99, 0.95])
    box[:] = base
    k, ink = max(1, bh // 34), _ink(rng, base)
    _words(box, 3 * k, 3 * k, 2 * k, 12, ink, rng)
    for i in range(int(rng.integers(1, 3))):
        _words(box, (20 + 9 * i) * k, 3 * k, max(1, int(0.8 * k)), int(rng.integers(8, 22)), ink * 0.6, rng)
    return im


def few_shapes(h, w, colour, rng):
    """A surface with one or two large plain fields and one large word."""
    im = np.empty((h, w, 3), np.float32)
    im[:] = colour
    for _ in range(int(rng.integers(1, 3))):
        c = np.clip(np.asarray(colour) + rng.choice([-1, 1]) * rng.uniform(0.15, 0.35, 3), 0.04, 0.95)
        if rng.random() < 0.5:
            a = int(h * rng.uniform(0.0, 0.7))
            im[a:a + int(h * rng.uniform(0.15, 0.35))] = c
        else:
            yy, xx = np.mgrid[0:h, 0:w]
            im[np.hypot(yy - h * rng.uniform(0.3, 0.7), xx - w * rng.uniform(0.2, 0.8)) < min(h, w) * rng.uniform(0.2, 0.4)] = c
    k = max(1, int(min(h, w) * 0.022))
    _words(im, int(h * rng.uniform(0.15, 0.7)), int(w * 0.12), k, int(rng.integers(4, 9)), _ink(rng, colour), rng)
    return im


def newsprint(h, w, colour, px_mm, rng):
    """A newspaper's page: a heading, columns of small letters, a few grey pictures."""
    im = np.empty((h, w, 3), np.float32)
    im[:] = colour
    k, ink, edge = max(1, round(0.28 * px_mm)), np.full(3, 0.12), max(2, int(5 * px_mm))
    _words(im, int(h * 0.05), edge, max(1, int(w / 100)), 14, ink, rng)
    n = max(1, int(w / (48 * px_mm)))
    for c in range(n):
        x0, x1, y = c * w // n + edge // 2, (c + 1) * w // n - edge // 2, int(h * 0.16)
        while y + 7 * k < h - edge:
            a = int(0.6 * (x1 - x0))
            if rng.random() < 0.025 and y + a < h - edge:
                im[y:y + a, x0:x1] = (0.45 + 0.4 * rough(a, x1 - x0, rng, max(4.0, a / 3)))[..., None]
                y += a + 4 * k
                continue
            x = x0
            while (room := (x1 - x) // (6 * k)) > 1:
                m = min(room, int(rng.integers(2, 10)))
                _words(im, y, x, k, m, ink, rng)
                x += 6 * k * (m + 1)
            y += 11 * k
    return im


def cloth(h, w, colour, px_mm, rng, both):
    """Woven bands of a second colour, one way or both ways."""
    c, n = np.asarray(colour, np.float32), max(3, int(rng.choice([14, 22, 34]) * px_mm))
    a = ((np.arange(h) // n) % 2).astype(np.float32)[:, None] * np.ones((1, w), np.float32)
    if both:
        a = 0.5 * (a + ((np.arange(w) // n) % 2)[None])
    m, other = 1 + 0.07 * noise(h, w, max(1.5, 0.9 * px_mm), rng) + 0.04 * rough(h, w, rng, 300 * px_mm), _ink(rng, c)
    return (c * (1 - a[..., None]) + (0.5 * other + 0.5 * other.mean()) * a[..., None]) * m[..., None]


def picture(kind, colour, h, w, px_mm, rng):
    """A surface's own colour, uint8 (h, w, 3), at px_mm pixels a millimetre."""
    c, big = np.asarray(colour, np.float32), 300 * px_mm
    if not PICTURES:
        return np.full((h, w, 3), (np.clip(c, 0, 1) * 255).astype(np.uint8))
    if kind == "print":
        im = printed(h, w, c, rng) + faint(h, w, px_mm, rng)[..., None]
    elif kind in ("label", "shapes"):   # most real things: plain, with one label or a few large fields
        im = {"label": labelled, "shapes": few_shapes}[kind](h, w, c, rng) * (1 + faint(h, w, px_mm, rng))[..., None]
    elif kind == "laminate":            # an office table: one colour, hardly uneven, a few marks
        im = c * (1 + faint(h, w, px_mm, rng) + marks(h, w, px_mm, rng))[..., None]
    elif kind == "wood":                # planks along the columns
        plank = np.minimum((np.arange(h) / (110 * px_mm)).astype(int), 60)
        tone, shift = rng.uniform(-0.09, 0.09, 61), rng.integers(0, max(1, w), 61)
        g = rough(h, w, rng, big * 2, aspect=14)
        ring = np.sin(g * 9 + noise(h, w, (big / 9, big * 2), rng) * 6)
        for p in range(plank[-1] + 1):
            r = plank == p
            g[r], ring[r] = np.roll(g[r], shift[p], 1), np.roll(ring[r], shift[p], 1)
        m = 1 + tone[plank][:, None] + 0.33 * g + 0.09 * ring + 0.06 * rough(h, w, rng, 12)
        m[np.r_[False, np.diff(plank) > 0]] *= 0.45
        im = c * m[..., None] * (1 + np.array([0.02, 0, -0.05], np.float32) * g[..., None])
    elif kind == "tiles":
        n = max(8, int(300 * px_mm))
        yy, xx = np.arange(h) // n, np.arange(w) // n
        tone = rng.uniform(-0.08, 0.08, (yy[-1] + 1, xx[-1] + 1))[yy][:, xx]
        m = 1 + tone + 0.22 * rough(h, w, rng, big)
        g = max(1, int(4 * px_mm))
        m[(np.arange(h) % n < g)] *= 0.55
        m[:, (np.arange(w) % n < g)] *= 0.55
        im = c * m[..., None]
    elif kind == "speckle":             # laminate, stone, plastic with a grain
        m = 1 + 0.18 * rough(h, w, rng, big)
        s = noise(h, w, max(1.5, 1.5 * px_mm), rng)
        im = c * m[..., None] + 0.25 * ((s > 0.62).astype(np.float32) - (s < -0.62))[..., None] * (0.3 + c)
    elif kind == "pages":               # the cut edge of a block of pages: lines along the columns
        m = 1 + 0.16 * rng.standard_normal(h).astype(np.float32)[:, None] + 0.05 * rough(h, w, rng, 60)
        im = c * m[..., None]
    elif kind in ("checks", "stripes"):
        im = cloth(h, w, c, px_mm, rng, kind == "checks")
    elif kind == "newsprint":
        im = newsprint(h, w, c, px_mm, rng) * (1 + faint(h, w, px_mm, rng))[..., None]
    elif kind == "plain":
        im = c * (1 + faint(h, w, px_mm, rng))[..., None]
    else:
        raise ValueError(f"no picture {kind!r} (print label shapes wood laminate tiles speckle pages checks stripes newsprint plain)")
    # rounded by chance: what is faint is less than one of 255 steps, and plain rounding would draw the steps' edges
    return np.minimum(np.clip(im, 0.01, 1) * 255 + rng.random((h, w, 1), np.float32), 255).astype(np.uint8)


def material(name, look, h_mm, w_mm, rng, px_mm=4.0, most=2600, kind=None):
    """The material of a look {"kind", "colour", "gloss", "ir", "transparent", "metallic"} with a picture for h x w mm."""
    s = min(px_mm, most / max(h_mm, w_mm))
    h, w = max(8, round(h_mm * s)), max(8, round(w_mm * s))
    im = picture(kind or look.get("kind", "plain"), look.get("colour", (0.6, 0.6, 0.6)), h, w, s, rng)
    return finish(name, look, im)


def finish(name, look, im):
    g = look.get("gloss", "satin")
    return Material(name, tuple(np.round(im.reshape(-1, 3).mean(0) / 255, 4).tolist()), im, GLOSS[g], float(look.get("metallic", 0.0)),
                    g, bool(look.get("transparent", False)), look.get("ir"))


# --- faces of a box, seen from outside: the axis across, the axis up ---------------------------------------------------

_FACES = {(2, 1): ((0, 1), (1, 1)), (2, -1): ((0, 1), (1, -1)), (0, 1): ((1, 1), (2, 1)), (0, -1): ((1, -1), (2, 1)),
          (1, 1): ((0, -1), (2, 1)), (1, -1): ((0, 1), (2, 1))}


class Atlas:
    """One picture with a field of its own for each of a box's six sides."""

    def __init__(self, size_mm, look, rng, px_mm=4.0, most=4000):
        self.size = np.asarray(size_mm, float)
        ext = {f: (self.size[a[0]], self.size[b[0]]) for f, (a, b) in _FACES.items()}
        gap = 2.0
        self.w, self.h = sum(e[0] for e in ext.values()) + gap * 6, max(e[1] for e in ext.values())
        s = min(px_mm, most / self.w)
        W, H = math.ceil(self.w * s), max(8, math.ceil(self.h * s))
        self.im, self.x0, x = np.zeros((H, W, 3), np.uint8), {}, 0.0
        self.w, self.h = W / s, H / s
        for f, (a, b) in ext.items():
            i0, i1, h = round(x * s), min(W, round((x + a + gap) * s)), min(H, math.ceil(b * s) + 1)
            self.im[H - h:, i0:i1] = picture(look.get("kind", "print"), look.get("colour", (0.7, 0.7, 0.7)), h, i1 - i0, s, rng)
            self.x0[f] = x + gap / 2
            x += a + gap

    def uv(self, P, face):
        """P (..., 3) mm, about the box's middle."""
        (a, sa), (b, sb) = _FACES[face]
        return np.stack([(self.x0[face] + sa * P[..., a] + self.size[a] / 2) / self.w, (sb * P[..., b] + self.size[b] / 2) / self.h], -1)


def _part(V_mm, F, UV, mat):
    used, F = np.unique(np.asarray(F), return_inverse=True)
    return Part(np.asarray(V_mm, float)[used] * 1e-3, F.reshape(-1, 3).astype(np.int64), None if UV is None else np.asarray(UV, float), mat)


def _grid(n, m):
    """Triangles of an (n, m) grid of points, counter-clockwise where the second index runs right and the first up."""
    i = np.arange(n * m).reshape(n, m)
    a, b, c, d = i[:-1, :-1].ravel(), i[:-1, 1:].ravel(), i[1:, 1:].ravel(), i[1:, :-1].ravel()
    return np.concatenate([np.stack([a, b, c], 1), np.stack([a, c, d], 1)])


# --- shapes: fn(size_mm, look, rng) -> [Part] ---------------------------------------------------------------------------

def box(size_mm, look, rng):
    """A box with rounded edges ("round_mm") and all six sides printed."""
    s = np.asarray(size_mm, float)
    r = min(float(look.get("round_mm", 2.0)), 0.45 * s.min())
    at, h = Atlas(s, {"kind": "print", **look}, rng), s / 2
    n = max(2, math.ceil(math.pi / 8 / math.acos(1 - min(0.5, SAG_MM / max(r, 0.05)))))
    t = r * np.tan(np.linspace(0, math.pi / 4, n + 1))
    line = [np.r_[-(h[k] - r) - t[::-1], (h[k] - r) + t] for k in range(3)]
    Vs, Fs, UVs, k = [], [], [], 0
    for f, ((a, sa), (b, sb)) in _FACES.items():
        A, B = np.meshgrid(line[a] * sa, line[b] * sb)
        P = np.empty(A.shape + (3,))
        P[..., a], P[..., b], P[..., f[0]] = A, B, f[1] * h[f[0]]
        core = np.clip(P, -(h - r), h - r)
        d = P - core
        Q, F = core + r * d / np.linalg.norm(d, axis=-1, keepdims=True), _grid(*A.shape)
        Q = Q.reshape(-1, 3)
        N = np.cross(Q[F[:, 1]] - Q[F[:, 0]], Q[F[:, 2]] - Q[F[:, 0]])
        F = np.where((N[:, f[0]] * f[1] < 0)[:, None], F[:, ::-1], F)
        uv = at.uv(P.reshape(-1, 3), f)
        Vs.append(Q), Fs.append(F + k), UVs.append(uv[F])
        k += len(Q)
    V = np.vstack(Vs)
    _, first, inv = np.unique(np.round(V, 5), axis=0, return_index=True, return_inverse=True)
    return [_part(V[first] + [0, 0, h[2]], inv.reshape(-1)[np.vstack(Fs)], np.vstack(UVs), finish("print", look, at.im))]


def blocks(boxes, mats):
    """The outer surface of boxes put together, without faces inside: boxes [(lo mm, hi mm, material index)], a later one
    wins; mats [(Material, Atlas or the picture's (width, height) in mm)]. One Part a material; together they are closed."""
    lo, hi = np.array([b[0] for b in boxes], float), np.array([b[1] for b in boxes], float)
    ax = [np.unique(np.round(np.r_[lo[:, k], hi[:, k]], 6)) for k in range(3)]
    full = -np.ones([len(a) + 1 for a in ax], int)          # one empty cell all round
    for l, h, (_, _, m) in zip(lo, hi, boxes):
        c = [slice(np.searchsorted(ax[k], round(l[k], 6)) + 1, np.searchsorted(ax[k], round(h[k], 6)) + 1) for k in range(3)]
        full[tuple(c)] = m
    mid = (lo.min(0) + hi.max(0)) / 2
    out = {m: ([], []) for m in range(len(mats))}
    for f, ((a, sa), (b, sb)) in _FACES.items():
        k = f[0]
        cells = np.argwhere((full >= 0) & (np.roll(full, -f[1], k) < 0))
        for c in cells:
            m, p = full[tuple(c)], np.empty((4, 3))
            p[:, k] = ax[k][c[k] - (0 if f[1] > 0 else 1)]
            ea, eb = ax[a][c[a] - 1:c[a] + 1][::sa], ax[b][c[b] - 1:c[b] + 1][::sb]
            p[:, a], p[:, b] = ea[[0, 1, 1, 0]], eb[[0, 0, 1, 1]]
            how = mats[m][1]
            if isinstance(how, Atlas):
                uv = how.uv(p - mid, f)
            else:
                uv = np.stack([sa * p[:, a] / how[0], sb * p[:, b] / how[1]], -1)
            out[m][0].append(p), out[m][1].append(uv)
    parts = []
    for m, (P, uv) in out.items():
        if P:
            P, uv = np.array(P), np.array(uv)
            V, inv = np.unique(np.round(P.reshape(-1, 3), 6), axis=0, return_inverse=True)
            q = inv.reshape(-1, 4)
            parts.append(_part(V, np.concatenate([q[:, [0, 1, 2]], q[:, [0, 2, 3]]]), np.concatenate([uv[:, [0, 1, 2]], uv[:, [0, 2, 3]]]),
                               mats[m][0]))
    return parts


def book(size_mm, look, rng):
    """A hardback lying on its cover: boards and spine (at -x) round a block of pages set back 4 mm."""
    L, W, H = size_mm
    t, d = min(2.5, H / 5), 4.0
    at = Atlas(size_mm, {"kind": "print", **look}, rng)
    x, y = L / 2, W / 2
    pages = material("pages", {"colour": (0.88, 0.85, 0.76), "gloss": "matt"}, H, 200, rng, 6.0, kind="pages")
    return blocks([((-x + t, -y + d, t), (x - d, y - d, H - t), 1), ((-x, -y, 0), (x, y, t), 0), ((-x, -y, H - t), (x, y, H), 0),
                   ((-x, -y, t), (-x + t, y, H - t), 0)], [(finish("cover", look, at.im), at), (pages, (200.0, H))])


def bracket(size_mm, look, rng):
    """An L: a foot plate and an upright at -x, "thick_mm" thick."""
    L, W, H = size_mm
    t = float(look.get("thick_mm", 6.0))
    at = Atlas(size_mm, {"kind": "speckle", **look}, rng)
    return blocks([((-L / 2, -W / 2, 0), (L / 2, W / 2, t), 0), ((-L / 2, -W / 2, 0), (-L / 2 + t, W / 2, H), 0)], [(finish("body", look, at.im), at)])


def _letter(form):
    def letter(size_mm, look, rng):
        """A letter lying flat, its strokes "thick_mm" wide (a third of its smaller side)."""
        L, W, H = size_mm
        x, y, t = L / 2, W / 2, float(look.get("thick_mm", min(L, W) / 3))
        at = Atlas(size_mm, {"kind": "plain", **look}, rng)
        lines = {"t": [(-x, y - t, x, y), (-t / 2, -y, t / 2, y)], "l": [(-x, -y, -x + t, y), (-x, -y, x, -y + t)],
                 "u": [(-x, -y, -x + t, y), (x - t, -y, x, y), (-x, -y, x, -y + t)]}[form]
        return blocks([((a, b, 0), (c, d, H), 0) for a, b, c, d in lines], [(finish("body", look, at.im), at)])
    return letter


def open_box(size_mm, look, rng):
    """A box without a lid, its walls and floor "thick_mm" thick (4)."""
    L, W, H = size_mm
    t = float(look.get("thick_mm", 4.0))
    return _hollow(size_mm, look, rng, t, [((-L / 2, -W / 2), (L / 2, W / 2), 0, H)], (L / 2 - t, W / 2 - t))


def tray(size_mm, look, rng):
    """A low open box with a rim 8 mm wide that stands out at the top; the size is with the rim."""
    L, W, H = size_mm
    t, e = float(look.get("thick_mm", 3.0)), 8.0
    x, y = L / 2 - e, W / 2 - e
    return _hollow(size_mm, look, rng, t, [((-x, -y), (x, y), 0, H), ((-L / 2, -W / 2), (L / 2, W / 2), H - t, H)], (x - t, y - t))


def _hollow(size_mm, look, rng, t, solid, inner):
    """Upright blocks [(lo xy, hi xy, z0, z1)] with a hollow of half width ``inner`` from z = t to the top."""
    at, H, (x, y) = Atlas(size_mm, {"kind": "plain", **look}, rng), size_mm[2], inner
    if min(x, y, H - t) <= 0:
        raise ValueError(f"{size_mm} mm leaves no room inside walls of {t} mm")
    boxes = []
    for (x0, y0), (x1, y1), z0, z1 in solid:        # each as a frame of four round the hollow
        boxes += [((x0, y0, z0), (x1, -y, z1), 0), ((x0, y, z0), (x1, y1, z1), 0), ((x0, -y, z0), (-x, y, z1), 0), ((x, -y, z0), (x1, y, z1), 0)]
    boxes.append(((-x, -y, 0), (x, y, t), 0))
    return blocks(boxes, [(finish("body", look, at.im), at)])


def slab(size_mm, look, rng):
    """A plain sharp-edged block with one repeating picture: walls, floors, furniture, tables."""
    L, W, H = size_mm
    big = max(200.0, min(max(L, W), 2600.0))
    m = material("surface", look, big, big, rng, 1.6)
    return blocks([((-L / 2, -W / 2, 0), (L / 2, W / 2, H), 0)], [(m, (big, big))])


def round_slab(size_mm, look, rng, n=96):
    """A round flat plate with sharp edges and one repeating picture, seen from above as on a slab: a round table."""
    D, H = _round(size_mm)
    big = max(200.0, min(D, 2600.0))
    m = material("surface", look, big, big, rng, 1.6)
    a = np.arange(n) * 2 * math.pi / n
    ring = np.stack([np.cos(a), np.sin(a)], 1) * D / 2
    V = np.vstack([np.c_[ring, np.zeros(n)], np.c_[ring, np.full(n, H)], [[0, 0, 0], [0, 0, H]]])
    i, j = np.arange(n), (np.arange(n) + 1) % n
    F = np.concatenate([np.stack([np.full(n, 2 * n), j, i], 1), np.stack([np.full(n, 2 * n + 1), n + i, n + j], 1), np.stack([i, j, n + j], 1),
                        np.stack([i, n + j, n + i], 1)])
    UV = V[F][:, :, :2] / big
    u = np.stack([i, i + 1, i + 1, i, i + 1, i], 1) * math.pi * D / n / big
    v = np.array([0, 0, H, 0, H, H]) / big
    UV[2 * n:] = np.stack([u, np.broadcast_to(v, u.shape)], -1).reshape(n, 2, 3, 2).transpose(1, 0, 2, 3).reshape(-1, 3, 2)
    return [_part(V, F, UV, m)]


def revolve(profile, mats, D):
    """A profile [(radius mm, z mm, index of the material from here on)] from the axis below round the outside to the axis
    above, turned about z. mats: one Material a run."""
    r, z = np.array([p[0] for p in profile], float), np.array([p[1] for p in profile], float)
    n = 4 * math.ceil(math.pi / math.acos(1 - SAG_MM / (D / 2)) / 4)
    a = np.arange(n) * 2 * math.pi / n
    V = np.stack([r[:, None] * np.cos(a), r[:, None] * np.sin(a), np.repeat(z[:, None], n, 1)], -1).reshape(-1, 3)
    step = np.r_[0, np.hypot(np.diff(r), np.diff(z))]
    parts = []
    for m, mat in enumerate(mats):
        F, UV = [], []
        rows = [i for i in range(len(profile) - 1) if profile[i][2] == m]
        if not rows:
            continue
        at = np.cumsum(step)
        v0, v1 = at[rows[0]], at[rows[-1] + 1]
        i = np.arange(n)
        j, u0, u1 = (i + 1) % n, i / n, (i + 1) / n
        for k in rows:
            lo, hi = np.full(n, (at[k] - v0) / (v1 - v0)), np.full(n, (at[k + 1] - v0) / (v1 - v0))
            A, B, C, E = k * n + i, k * n + j, (k + 1) * n + j, (k + 1) * n + i
            if r[k] > 1e-9:
                C1 = C if r[k + 1] > 1e-9 else np.full(n, (k + 1) * n)
                F.append(np.stack([A, B, C1], 1)), UV.append(np.stack([np.stack([u0, lo], 1), np.stack([u1, lo], 1), np.stack([u1, hi], 1)], 1))
            if r[k + 1] > 1e-9:
                A1 = A if r[k] > 1e-9 else np.full(n, k * n)
                F.append(np.stack([A1, C, E], 1)), UV.append(np.stack([np.stack([u0, lo], 1), np.stack([u1, hi], 1), np.stack([u0, hi], 1)], 1))
        parts.append(_part(V, np.concatenate(F), np.concatenate(UV), mat))
    return parts


def _corner(cx, cz, r, a0, a1, m, n=6):
    """Points of an arc in the profile, from angle a0 to a1 (degrees, 0 outward, 90 up)."""
    a = np.radians(np.linspace(a0, a1, n + 1))
    return [(cx + r * math.cos(t), cz + r * math.sin(t), m) for t in a]


def _round(size_mm):
    if abs(size_mm[0] - size_mm[1]) > 1e-9:
        raise ValueError(f"a round shape has two equal sides, not {size_mm[0]} x {size_mm[1]} mm")
    return size_mm[0], size_mm[2]


def can(size_mm, look, rng):
    D, H = _round(size_mm)
    R, e = D / 2, 1.5
    metal = material("metal", {"colour": (0.72, 0.72, 0.74), "gloss": "satin", "metallic": 0.8, "ir": 0.6}, 40, 100, rng)
    label = material("label", look, H, math.pi * D, rng, kind=look.get("kind", "print"))
    p = [(0, 0, 0)] + _corner(R - e, e, e, -90, 0, 0)
    p[-1] = (R, e, 1)
    p += [(R, H - e, 2)] + _corner(R - e, H - e, e, 0, 90, 2)[1:] + [(R - 3.5, H, 2), (R - 4, H - 2.5, 2), (0, H - 2.5, 2)]
    return revolve(p, [metal, label, metal], D)


def bottle(size_mm, look, rng):
    D, H = _round(size_mm)
    R, neck, e = D / 2, D * 0.19, 3.0
    body = material("body", look, H, math.pi * D, rng, kind=look.get("kind", "print"))
    cap = material("cap", {"colour": look.get("cap", (0.1, 0.2, 0.5)), "gloss": "satin"}, 30, 60, rng)
    t = np.linspace(0, 1, 25)[1:]
    p = [(0, 0, 0)] + _corner(R - e, e, e, -90, 0, 0) + [(R, 0.60 * H, 0)]
    p += [(neck + (R - neck) * (0.5 + 0.5 * math.cos(math.pi * s)), (0.60 + 0.24 * s) * H, 0) for s in t]
    p += [(neck, 0.88 * H, 1), (neck + 2, 0.88 * H, 1), (neck + 2, H - 1, 1), (neck + 1, H, 1), (0, H, 1)]
    return revolve(p, [body, cap], D)


def ball(size_mm, look, rng):
    D, H = _round(size_mm)
    if abs(D - H) > 1e-9:
        raise ValueError(f"a ball has three equal sides, not {size_mm} mm")
    n = 2 * math.ceil(math.pi / 4 / math.acos(1 - SAG_MM / (D / 2)))
    p = _corner(0, D / 2, D / 2, -90, 90, 0, 2 * n)
    p[0], p[-1] = (0, 0, 0), (0, D, 0)
    return revolve(p, [material("skin", look, math.pi * D / 2, math.pi * D, rng)], D)


def bowl(size_mm, look, rng):
    D, H = _round(size_mm)
    R, foot, t = D / 2, D * 0.25, 3.5
    n = 40
    s = np.linspace(0, math.pi / 2, n + 1)
    out = [(foot + (R - foot) * math.sin(a), H - t / 2 - (H - t / 2 - 2) * math.cos(a), 0) for a in s]
    inn = [((R - t) * math.sin(a), H - t / 2 - (H - t / 2 - 2 - t) * math.cos(a), 0) for a in s[::-1]]
    rim = _corner(R - t / 2, H - t / 2, t / 2, 0, 180, 0, 12)[1:-1]
    m = material("glaze", look, 2 * H + R, math.pi * D, rng, kind=look.get("kind", "print"))
    return revolve([(0, 0, 0), (foot, 0, 0)] + out + rim + inn, [m], D)


def disc(size_mm, look, rng):
    """A coin, a coaster, a lid: a low cylinder with rounded edges; its picture runs in rings."""
    D, H = _round(size_mm)
    R, e = D / 2, min(1.5, 0.35 * H)
    p = [(0, 0, 0)] + _corner(R - e, e, e, -90, 0, 0) + _corner(R - e, H - e, e, 0, 90, 0) + [(0, H, 0)]
    return revolve(p, [material("face", look, D, math.pi * D, rng)], D)


def ring(size_mm, look, rng):
    """A roll of tape: "thick_mm" of tape (a quarter of its width) round a hole from end to end, cardboard inside."""
    D, H = _round(size_mm)
    R = D / 2
    r = R - float(look.get("thick_mm", D / 4))
    mats = [material("tape", look, H, math.pi * D, rng), material("side", {**look, "gloss": "satin"}, D, math.pi * D, rng, kind="pages"),
            material("core", {"colour": (0.62, 0.5, 0.36), "gloss": "matt"}, H, math.pi * D, rng)]
    return revolve([(r, 0, 1), (R, 0, 0), (R, H, 1), (r, H, 2), (r, 0, 2)], mats, D)


def cup(size_mm, look, rng):
    """A cup or a flower pot: it widens to the top, no handle, walls "thick_mm" (3) thick."""
    D, H = _round(size_mm)
    R, f, t = D / 2, 0.35 * D, float(look.get("thick_mm", 3.0))
    p = [(0, 0, 0)] + _corner(f - 3, 3, 3, -90, 0, 0) + _corner(R - t / 2, H - t / 2, t / 2, 0, 180, 0, 12)
    p += [(f - t + (R - f) * t / H, t, 0), (0, t, 0)]
    return revolve(p, [material("glaze", look, 2 * H + D, math.pi * D, rng)], D)


def plate(size_mm, look, rng):
    """A plate 4 mm thick: a flat middle and a sloping rim."""
    D, H = _round(size_mm)
    f, h = 0.29 * D, 2.0
    a = math.atan2(H - 2 * h, D / 2 - h - f)
    n = np.array([-math.sin(a), math.cos(a)]) * h
    p = [(0, 0, 0), (f, 0, 0), (f - n[0], h - n[1], 0)] + _corner(D / 2 - h, H - h, h, math.degrees(a) - 90, math.degrees(a) + 90, 0, 18)
    p += [(f + n[0], h + n[1], 0), (0, h + n[1], 0)]
    return revolve(p, [material("glaze", look, D, math.pi * D, rng)], D)


def vase(size_mm, look, rng):
    """A belly, a neck and a lip, hollow to its floor, walls "thick_mm" (4) thick."""
    D, H = _round(size_mm)
    R, t = D / 2, float(look.get("thick_mm", 4.0))
    knots, wide = np.array([0, 0.4, 0.86, 1.0]), np.array([0.62, 1.0, 0.42, 0.54]) * R
    s = np.unique(np.r_[np.linspace(0, 1, 61), knots])
    k = np.clip(np.searchsorted(knots, s, "right") - 1, 0, 2)
    r = wide[k] + (wide[k + 1] - wide[k]) * (0.5 - 0.5 * np.cos(math.pi * (s - knots[k]) / np.diff(knots)[k]))
    z = s * (H - t / 2)
    p = [(0, 0, 0)] + [(a, b, 0) for a, b in zip(r, z)] + _corner(r[-1] - t / 2, H - t / 2, t / 2, 0, 180, 0, 12)[1:-1]
    p += [(a - t, b, 0) for a, b in zip(r[::-1], z[::-1]) if b > t] + [(np.interp(t, z, r) - t, t, 0), (0, t, 0)]
    return revolve(p, [material("glaze", look, 2 * H + D, math.pi * D, rng)], D)


def mug(size_mm, look, rng):
    """size_mm: with its handle, which points to +x."""
    L, D, H = size_mm
    R, t, reach, rt = D / 2, 4.0, L - D, 4.0
    if reach < 15:
        raise ValueError("a mug is at least 15 mm longer than wide: its handle")
    p = [(0, 0, 0)] + _corner(R - 3, 3, 3, -90, 0, 0) + _corner(R - t / 2, H - t / 2, t / 2, 0, 180, 0, 12) + [(R - t, t, 0), (0, t, 0)]
    m = material("glaze", look, 2 * H + D, math.pi * D, rng, kind=look.get("kind", "print"))
    cup = revolve(p, [m], D)
    n, k, b = 48, 24, 0.29 * H                               # the handle: a tube along half an ellipse, its ends in the wall
    th, ph = np.linspace(0, math.pi, n + 1), np.arange(k) * 2 * math.pi / k
    c = np.stack([R - 1.5 + (reach + 1.5 - rt) * np.sin(th), 0 * th, 0.52 * H + b * np.cos(th)], 1)
    tan = np.stack([(reach + 1.5 - rt) * np.cos(th), 0 * th, -b * np.sin(th)], 1)
    tan /= np.linalg.norm(tan, axis=1, keepdims=True)
    side = np.array([0.0, 1.0, 0.0])
    nor = np.cross(side, tan)
    V = c[:, None] + rt * (np.cos(ph)[None, :, None] * nor[:, None] + np.sin(ph)[None, :, None] * side)
    V = np.vstack([V.reshape(-1, 3), c[[0, -1]]])
    i, j = np.meshgrid(np.arange(n), np.arange(k), indexing="ij")
    i, j, j1 = i.ravel(), j.ravel(), (j.ravel() + 1) % k
    A, B, C, E = i * k + j, i * k + j1, (i + 1) * k + j1, (i + 1) * k + j
    J, e0, e1 = np.arange(k), len(V) - 2, len(V) - 1
    F = np.concatenate([np.stack([A, B, C], 1), np.stack([A, C, E], 1), np.stack([np.full(k, e0), (J + 1) % k, J], 1),
                        np.stack([np.full(k, e1), n * k + J, n * k + (J + 1) % k], 1)])
    if volume(V, F) < 0:
        F = F[:, ::-1]
    plain = material("handle", {**look, "ir": look.get("ir")}, 60, 60, rng, kind="plain")
    handle = _part(V, F, V[F][..., [0, 2]] / 60, plain)
    for q in cup + [handle]:
        q.V[:, 0] -= reach / 2 * 1e-3
    return cup + [handle]


def along(path, step=0.003):
    """A smooth line through the points of a path (metres), its own points ``step`` apart."""
    p = np.asarray(path, float)
    p = p[np.r_[True, np.linalg.norm(np.diff(p, axis=0), axis=1) > 1e-6]]
    if p.ndim != 2 or p.shape[1] != 3 or len(p) < 2:
        raise ValueError("a line needs two points [x, y, z] or more")
    d = np.sqrt(np.linalg.norm(np.diff(p, axis=0), axis=1))[:, None]        # the root: no loops between points far apart
    v = np.diff(p, axis=0) / d
    m = np.vstack([v[:1], (v[:-1] * d[1:] + v[1:] * d[:-1]) / (d[1:] + d[:-1]), v[-1:]])
    s = np.linspace(0, 1, 33)[:-1, None, None]
    h = ((2 * s ** 3 - 3 * s ** 2 + 1) * p[:-1] + (s ** 3 - 2 * s ** 2 + s) * d * m[:-1] + (3 * s ** 2 - 2 * s ** 3) * p[1:]
         + (s ** 3 - s ** 2) * d * m[1:])
    q = np.vstack([h.transpose(1, 0, 2).reshape(-1, 3), p[-1:]])
    a = np.r_[0, np.cumsum(np.linalg.norm(np.diff(q, axis=0), axis=1))]
    t = np.linspace(0, a[-1], max(2, round(a[-1] / step) + 1))
    return np.stack([np.interp(t, a, q[:, k]) for k in range(3)], 1)


def cable(size_mm, look, rng, path):
    """A round cable, size_mm [thickness], along the smooth line through ``path``: where it is, not standing at z = 0."""
    P, r = along(path), float(size_mm[0]) / 2
    n = max(10, math.ceil(math.pi / math.acos(1 - SAG_MM / r)))
    t = np.gradient(P, axis=0)
    t /= np.linalg.norm(t, axis=1, keepdims=True)
    u = np.empty_like(P)                                    # a direction across, carried along without a twist
    a = np.eye(3)[np.argmin(np.abs(t[0]))]
    for i in range(len(P)):
        a = a - (a @ t[i]) * t[i]
        u[i] = a = a / np.linalg.norm(a)
    ph = np.arange(n) * 2 * math.pi / n
    V = P[:, None] * 1e3 + r * (np.cos(ph)[:, None] * u[:, None] + np.sin(ph)[:, None] * np.cross(t, u)[:, None])
    V = np.vstack([V.reshape(-1, 3), P[[0, -1]] * 1e3])
    i, j = (x.ravel() for x in np.meshgrid(np.arange(len(P) - 1), np.arange(n), indexing="ij"))
    A, B, C, D = i * n + j, i * n + (j + 1) % n, (i + 1) * n + (j + 1) % n, (i + 1) * n + j
    J, K, last = np.arange(n), (np.arange(n) + 1) % n, (len(P) - 1) * n
    F = np.concatenate([np.stack([A, B, C], 1), np.stack([A, C, D], 1), np.stack([np.full(n, len(V) - 2), K, J], 1),
                        np.stack([np.full(n, len(V) - 1), last + J, last + K], 1)])
    along_, round_ = np.r_[np.repeat(np.linspace(0, 1, len(P)), n), 0, 1], np.r_[np.tile(J / n, len(P)), 0.5, 0.5]
    UV = np.stack([along_, round_], 1)[F]                   # u along the cable, v round it
    UV[:, :, 1] += (UV[:, :, 1] < UV[:, :, 1].max(1, keepdims=True) - 0.5)
    return [_part(V, F, UV, material("sleeve", look, 8, 8, rng))]


def torch(size_mm, look, rng):
    """A hand lamp standing on its end: a slim body and a wider head with a sunk glass."""
    D, H = _round(size_mm)
    R, b = D / 2, 0.36 * D
    mats = [material("body", look, 0.7 * H, 2 * math.pi * b, rng), material("head", look, 0.3 * H, math.pi * D, rng),
            material("glass", {"colour": (0.80, 0.82, 0.80), "gloss": "satin"}, D, math.pi * D, rng)]
    p = [(0, 0, 0)] + _corner(b - 2, 2, 2, -90, 0, 0) + [(b, 0.68 * H, 1), (R, 0.80 * H, 1), (R, H - 2, 1)] + _corner(R - 2, H - 2, 2, 0, 90, 1)[1:]
    return revolve(p + [(R - 4, H, 1), (R - 4, H - 3, 2), (0, H - 3, 2)], mats, D)


def screwdriver(size_mm, look, rng):
    """Standing on its handle: the handle is half as long as the whole, with a waist; the blade is a round rod of 7 mm."""
    D, H = _round(size_mm)
    R = D / 2
    mats = [material("handle", look, H / 2, math.pi * D, rng), material("steel", {"colour": (0.62, 0.63, 0.65), "metallic": 0.8, "gloss": "satin"}, H / 2, 25, rng)]
    p = [(0, 0, 0)] + _corner(R - 4, 4, 4, -90, 0, 0) + [(R, 0.30 * H, 0), (0.74 * R, 0.40 * H, 0), (0.86 * R, 0.46 * H, 0), (0.5 * R, 0.50 * H, 0)]
    return revolve(p + [(3.5, 0.50 * H, 1), (3.5, H - 1, 1), (2.5, H, 1), (0, H, 1)], mats, D)


def mallet(size_mm, look, rng):
    """A wooden hammer lying flat: handle and head are equally thick; the head is a quarter of the length, at +x."""
    L, W, H = size_mm
    x, y, h, w = L / 2, W / 2, L / 4, max(13.0, 0.14 * W)
    wood = {**look, "kind": "wood"}
    pale = {**wood, "colour": [min(0.92, 1.18 * c) for c in look.get("colour", (0.6, 0.45, 0.3))]}
    return blocks([((-x, -w, 0), (x - h, w, H), 0), ((x - h, -y, 0), (x, y, H), 1)],
                  [(material("handle", pale, 240, 240, rng), (240.0, 240.0)), (material("head", wood, 240, 240, rng), (240.0, 240.0))])


def pouch(size_mm, look, rng):
    """A soft filled bag, such as a pencil case: flat below, round above, with full corners."""
    L, W, H = size_mm
    D, e = max(L, W), 0.3 * H
    R = D / 2
    t = np.linspace(0, math.pi / 2, 31)[1:]
    p = [(0, 0, 0)] + _corner(R - e, e, e, -90, 0, 0) + [(R * math.cos(a) ** 0.55, e + (H - e) * math.sin(a), 0) for a in t[:-1]] + [(0, H, 0)]
    out = revolve(p, [material("cloth", look, H + D, math.pi * D, rng)], D)
    for q in out:
        r = np.hypot(q.V[:, 0], q.V[:, 1])
        c = q.V[:, :2] / np.maximum(r, 1e-9)[:, None]
        q.V = np.c_[np.sign(c) * np.sqrt(np.abs(c)) * r[:, None] * [L / D, W / D], q.V[:, 2]]
    return out


MADE = {"box": box, "book": book, "bracket": bracket, "slab": slab, "can": can, "bottle": bottle, "bowl": bowl, "mug": mug,
        "open_box": open_box, "tray": tray, "ball": ball, "disc": disc, "ring": ring, "cup": cup, "plate": plate, "vase": vase,
        "torch": torch, "screwdriver": screwdriver, "mallet": mallet, "pouch": pouch,
        "letter_t": _letter("t"), "letter_l": _letter("l"), "letter_u": _letter("u")}


# --- checks and measures ------------------------------------------------------------------------------------------------

def volume(V, F):
    a, b, c = np.asarray(V)[F].transpose(1, 0, 2)
    return float(np.einsum("ij,ij->i", a, np.cross(b, c)).sum() / 6)


def joined(parts):
    """(V, F, part of each face) of all parts, equal vertices made one."""
    V, F, P, k = [], [], [], 0
    for i, p in enumerate(parts):
        V.append(p.V), F.append(p.F + k), P.append(np.full(len(p.F), i))
        k += len(p.V)
    V, F = np.vstack(V), np.vstack(F)
    _, first, inv = np.unique(np.round(V, 8), axis=0, return_index=True, return_inverse=True)
    return V[first], inv.reshape(-1)[F], np.concatenate(P)


def is_closed(F):
    """Every edge belongs to two faces that run along it in opposite directions."""
    e = np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]).astype(np.int64)
    n = int(F.max()) + 1
    a, b = np.sort(e[:, 0] * n + e[:, 1]), np.sort(e[:, 1] * n + e[:, 0])
    return bool((e[:, 0] != e[:, 1]).all() and len(a) == len(np.unique(a)) and np.array_equal(a, b))


def tight_box(P):
    """(L, W, H) of the smallest upright box round points P: L >= W level, H along z."""
    q = np.asarray(P)[:, :2]
    d = np.unique(np.round(q, 7), axis=0)
    hull = _hull(d)
    e = np.roll(hull, -1, 0) - hull
    a = np.arctan2(e[:, 1], e[:, 0])
    x = hull[:, :1] * np.cos(a) + hull[:, 1:] * np.sin(a)
    y = -hull[:, :1] * np.sin(a) + hull[:, 1:] * np.cos(a)
    w, h = np.ptp(x, 0), np.ptp(y, 0)
    k = int(np.argmin(w * h))
    return max(w[k], h[k]), min(w[k], h[k]), float(np.ptp(np.asarray(P)[:, 2]))


def _hull(p):
    """The convex hull of points sorted by x, then y (monotone chain)."""
    def half(it):
        s = []
        for q in it:
            while len(s) > 1 and (s[-1][0] - s[-2][0]) * (q[1] - s[-2][1]) - (s[-1][1] - s[-2][1]) * (q[0] - s[-2][0]) <= 0:
                s.pop()
            s.append(q)
        return s[:-1]
    p = p.tolist()
    return np.array(half(p) + half(p[::-1]))
