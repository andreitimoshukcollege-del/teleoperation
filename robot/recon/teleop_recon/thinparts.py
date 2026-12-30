"""A thing's thin part: a screwdriver's blade, an angle bracket's foot plate.

A seed's outlines are cut to its core, the part of the fused surface above 0.6 of its height, grown by 25 mm at most. What
is thinner and goes on farther never comes back, whatever SAM says; and with that core as its box SAM says the thick part
alone. Asked about a single point of the thick part, it gives three masks (part, larger part, whole), and the whole holds
the thin one in nearly every picture that shows it. The depth cameras measure nothing in a strip of 4 to 9 px at a step, so
the pictures are the only witness.

find() collects those wholes and makes up to two proposals. place(): what the wholes hold beyond the outline, laid on planes
over what the seed stands on, is a part where enough pictures agree on one place. On the table itself a print and a shadow
agree too, so there it must be of the thing's own colour, or measured. Then SAM is asked back from the part: the thing must
be in that answer, or it is another one that touches. lying(): a round body on its side with one thin end.
The fits run as without this file. After them build.join_thin() holds what they made, the same with the thin part on it
(solid, slid) and the round body against the wholes, and keeps a new one only where the pictures agree with it better.
"""
import cv2
import numpy as np
import torch
from scipy import ndimage
from scipy.spatial import cKDTree

from . import raster
from .device import DEV
from .geom import plane_basis

CELL = 0.0025       # m: half of the thinnest part looked for
FAR = 0.2           # a part goes no farther than this from the core: longer ones are cables or another thing's
HOLDS = 0.8         # a whole holds at least this share of the outline it was asked from
TIMES = 4.0         # ... and is no more than this times as large, or it is the table's
EDGE_PX = 4         # what lies this near to the outline is its border, not a part (SAM's grid is 5 px)
LEAST_PX = 40
AGREE = 0.7         # share of the pictures that see a place which have it in their whole
VIEWS = 3
APART = 0.35        # rad: two of them look from directions this far apart, or their agreement says nothing about height
LOW = 0.003         # m over the table: under this the pictures cannot tell a part from a print
STEP = 0.003        # between two planes
BACK = 0.5          # share of the pictures asked back in which the thing is in the answer
LEAST_M2 = 2e-4     # a part's area on its plane
ROUND = 0.006       # m: a round body lying is as high as it is wide, to this
MOST = 0.5, 0.6, 0.7    # so many of the pictures have a place in their whole: the share whose body agrees best with them
LONG, THIN = 3, 0.6    # ... at least LONG times as long as wide, and one end is no wider than THIN of that
SLICE, SIDES = 0.005, 24
RAISED = 0.15       # this share of a part has the depth cameras' surface over LOW, where the heights agree too little to tell
SHARE, OVER = 0.5, 0.05     # the pictures agree on this share of all they hold beyond the outline, and on so much more than on the table
FILLS = 0.7         # of its box, or the part is no bar and no plate
HUE, DARK = 0.1, 0.08         # two colours are one: their shares of red, green and blue differ by no more; what a camera adds to black
OUT = 0.02          # m: a part goes at least this far from the core; a foot or a rim that is only wider does not
IN_LINE = 0.01      # m: a side of the part this near to the thick part's side is in line with it: three planes of place()
SLIDE, MOVES = 0.003, 6     # m a step (the pictures' own error), and steps, that the thick part's faces are moved at most
INTO = 0.03         # m: so far a part goes on towards the core, at most
FITS, SAME, BETTER = 0.7, 0.02, 0.04       # how well the outlines agree with a body lying, how much less well than with what the fits
                                            # made is still as well, and how much better they agree with a thin part on it than without
THICK = 0.008       # m: no thin part is thicker; how thick it is no picture says


def _up(m, v):
    return (torch.nn.functional.interpolate(m[:, None], (v["h"], v["w"]), mode="bilinear", align_corners=False)[:, 0] > 0).cpu().numpy()


def _grown(m, r):
    return cv2.dilate(m.astype(np.uint8), np.ones((3, 3), np.uint8), iterations=r) > 0


def _deep(m):
    """The pixel (x, y) of m farthest from its border."""
    x0, y0, w, h = cv2.boundingRect(m.astype(np.uint8))
    y, x = np.unravel_index(np.argmax(cv2.distanceTransform(np.pad(m[y0:y0 + h, x0:x0 + w], 1).astype(np.uint8), cv2.DIST_L2, 5)), (h + 2, w + 2))
    return [float(x + x0 - 1), float(y + y0 - 1)]


def _touching(x, m):
    """The pieces of x that lie against m."""
    n, lab = cv2.connectedComponents(x.astype(np.uint8), connectivity=4)
    at = np.unique(lab[_grown(m, EDGE_PX + 2) & x])
    return np.isin(lab, at[at > 0])


def ask(sam, v, asked, others):
    """{seed's number: (whole, its part beyond the outline, maybe empty)} in view v. asked: {number: outline}; others:
    {number: what the other things' outlines hold}."""
    ids, out = list(asked), {}
    M, _ = sam.ask(v["img"], [_deep(asked[i]) for i in ids], v)
    for k, i in enumerate(ids):
        best = None
        ws = _up(M[3 * k:3 * k + 3], v) & np.asarray(v["valid"], bool)
        for w in ws:
            many, held, size = w.sum(), (w & asked[i]).sum(), asked[i].sum()
            if held < HOLDS * size or many > TIMES * size:
                continue
            x0, y0, dx, dy = cv2.boundingRect((w | asked[i]).astype(np.uint8))
            c = slice(max(y0 - 9, 0), y0 + dy + 9), slice(max(x0 - 9, 0), x0 + dx + 9)
            m, x = asked[i][c], np.zeros_like(w)
            x[c] = _touching(w[c] & ~_grown(m, EDGE_PX) & ~others[i][c], m)
            n = int(x.sum())
            n = n if n >= LEAST_PX else 0
            rank = n, held / (many + size - held)
            if best is None or rank > best[0]:
                best = rank, w, x & (n > 0)
        if best:
            out[i] = best[1:]
    return out


def _px(X, v):
    """Pixels (…, 2) int of the points X in view v, and where they are in the picture."""
    P = X @ v["T"][:3, :3].T + v["T"][:3, 3]
    z = np.maximum(P[..., 2], 1e-6)
    uv = np.stack([P[..., 0] / z * v["K"][0, 0] + v["K"][0, 2], P[..., 1] / z * v["K"][1, 1] + v["K"][1, 2]], -1)
    uv = np.rint(np.clip(uv, -9, 1e5)).astype(int)
    ok = (P[..., 2] > 0.05) & (uv[..., 0] >= 0) & (uv[..., 1] >= 0) & (uv[..., 0] < v["w"]) & (uv[..., 1] < v["h"])
    return np.where(ok[..., None], uv, 0), ok


def votes_of(X0, free, n, got):
    """fn(h) -> how many pictures see each place X0 + h n where free, how many have it in their whole, and in its part beyond."""
    on_gpu = lambda a, t=torch.float32: torch.as_tensor(np.ascontiguousarray(a), device=DEV, dtype=t)
    P, N = on_gpu(X0[free]), on_gpu(n)
    seen = [(on_gpu(v["T"]), v["K"], v["w"], v["h"], on_gpu(np.stack([~hides, w & ~hides, x & ~hides]), torch.bool).reshape(3, -1)) for v, w, x, hides in got]

    def votes(h):
        sums = torch.zeros((3, len(P)), dtype=torch.int32, device=DEV)
        for T, K, W, H, m in seen:
            p = (P + float(h) * N) @ T[:3, :3].T + T[:3, 3]
            z = p[:, 2].clamp(min=1e-6)
            x, y = (p[:, 0] / z * K[0, 0] + K[0, 2]).round().clamp(-9, 1e5).long(), (p[:, 1] / z * K[1, 1] + K[1, 2]).round().clamp(-9, 1e5).long()
            ok = (p[:, 2] > 0.05) & (x >= 0) & (y >= 0) & (x < W) & (y < H)
            sums += m[:, torch.where(ok, y * W + x, 0)] & ok
        out = np.zeros((3,) + free.shape, int)
        out[:, free] = sums.cpu().numpy()
        return out
    return votes


def trimmed(got):
    """got without the outermost pixel of each whole and part: SAM draws them that much too wide."""
    return [(v, *[m & ~_grown(~(w | hides), 1) for m in (w, x)], hides) for v, w, x, hides in got]


def lying(s, got, most, say=None):
    """(V, F) of a round body with a thin end that lies on what s stands on, both parts on one axis, from the outline that
    the wholes agree on at the height of that axis; None where they agree on no such outline, or what was measured of s is
    not as high as the body is wide. got: trimmed."""
    (n, d), (u, v_) = s.plane, plane_basis(s.plane[0])
    q = np.stack([s.P[s.core] @ u, s.P[s.core] @ v_], 1)
    A, B = np.meshgrid(*[np.arange(a - FAR, b + FAR, CELL / 2) for a, b in zip(q.min(0), q.max(0))], indexing="ij")
    X0 = A[..., None] * u + B[..., None] * v_ - d * n
    own = s.footprint_fn(0.0, core=True)(X0)
    votes = votes_of(X0, np.ones(A.shape, bool), n, got)
    r = s.height / 2
    for _ in range(3):
        sees, yes, _part = votes(r)
        on = (sees >= VIEWS) & (yes > most * sees)
        lab, k = ndimage.label(on)
        many = np.bincount(lab[own], minlength=k + 1)[1:]
        if not many.any():
            return None
        on = lab == 1 + np.argmax(many)
        p = np.stack([A[on], B[on]], 1)
        c = p.mean(0)
        axis = np.linalg.svd(p - c, full_matrices=False)[2][0]
        t, w = (p - c) @ axis, (p - c) @ [-axis[1], axis[0]]
        at = np.arange(t.min(), t.max() + SLICE, SLICE)
        k = np.clip(np.digitize(t, at) - 1, 0, len(at) - 2)
        many = np.bincount(k, minlength=len(at) - 1)
        wide = many * (CELL / 2) ** 2 / SLICE
        mid = np.bincount(k, w, minlength=len(at) - 1) / np.maximum(many, 1)
        line = np.polyfit(at[:-1] + SLICE / 2, mid, 1, w=np.sqrt(many))
        axis, c = axis + line[0] * np.array([-axis[1], axis[0]]), c + line[1] * np.array([-axis[1], axis[0]])
        wide = ndimage.median_filter(wide, 3, mode="nearest")
        # on that plane a round body's outline is wider, and longer at its ends, the lower a picture looks across it or along it
        look = np.stack([-v["T"][:3, :3].T @ v["T"][:3, 3] for v, *_ in got]) - (c[0] * u + c[1] * v_ - d * n)
        up, across, along = np.abs([look @ n, look @ (-axis[1] * u + axis[0] * v_), look @ (axis[0] * u + axis[1] * v_)])
        full = np.percentile(wide, 90)
        r = float(full * np.quantile(up / np.hypot(up, across), most)) / 2
        if abs(2 * r - s.height) > 3 * ROUND:       # no hope: most things end here
            break
    axis /= np.linalg.norm(axis)
    k = max(len(wide) // 5, 1)
    if say:
        say(f"{2000 * r:.0f} x {np.ptp(t) * 1000:.0f} mm, ends {np.median(wide[:k]) * 1000:.0f} and {np.median(wide[-k:]) * 1000:.0f}, measured height {s.height * 1000:.0f}")
    if abs(2 * r - s.height) > ROUND or np.ptp(t) < LONG * 2 * r or min(np.median(wide[:k]), np.median(wide[-k:])) > THIN * full:
        return None
    a = np.arange(SIDES) * 2 * np.pi / SIDES
    ax, side = axis[0] * u + axis[1] * v_, -axis[1] * u + axis[0] * v_
    o = c[0] * u + c[1] * v_ + (s.height / 2 - d) * n
    x = np.concatenate([[t.min()], at[:-1] + SLICE / 2, [t.max()]])
    rad = np.minimum(np.concatenate([wide[:1], wide, wide[-1:]]) / full, 1) * s.height / 2          # its height is measured best
    longer = rad * np.quantile(along / up, 1 - most)
    x = np.maximum.accumulate(np.clip(x, t.min() + longer[0], t.max() - longer[-1]) + 1e-5 * np.arange(len(x)))
    ring = np.cos(a)[:, None] * side + np.sin(a)[:, None] * n
    V = np.concatenate([o + x[:, None, None] * ax + rad[:, None, None] * ring]).reshape(-1, 3)
    V = np.concatenate([V, [o + x[0] * ax, o + x[-1] * ax]])
    i, m = np.arange(SIDES), len(x)
    j = (i + 1) % SIDES
    F = [np.stack([k * SIDES + i, k * SIDES + j, (k + 1) * SIDES + j], 1) for k in range(m - 1)]
    F += [np.stack([k * SIDES + i, (k + 1) * SIDES + j, (k + 1) * SIDES + i], 1) for k in range(m - 1)]
    F += [np.stack([j, i, 0 * i + m * SIDES], 1), np.stack([(m - 1) * SIDES + i, (m - 1) * SIDES + j, 0 * i + m * SIDES + 1], 1)]
    F = np.concatenate(F).astype(np.int64)
    if np.einsum("ij,ij->i", V[F[:, 0]] - o, np.cross(V[F[:, 1]] - o, V[F[:, 2]] - o)).sum() < 0:
        F = F[:, ::-1]
    return V, F


def agree(mesh, got, over=np.median):
    """Median over the pictures of the overlap (IoU) of a mesh's outline with the whole."""
    out, alike = [], {}
    for v, w, _, hides in got:                          # pictures of one camera's kind are drawn at once
        alike.setdefault((v["K"].tobytes(), v["w"], v["h"]), []).append((v, w & ~hides, hides))
    for (_, W, H), es in alike.items():
        drawn = raster.render(np.asarray(mesh[0], np.float32), mesh[1], np.stack([v["T"] for v, *_ in es]), es[0][0]["K"], W, H)[1] >= 0
        w, free = (torch.as_tensor(np.stack(m), device=drawn.device) for m in ([e[1] for e in es], [~e[2] for e in es]))
        m = drawn & free
        out += ((m & w).sum((1, 2)) / (m | w).sum((1, 2)).clamp(min=1)).tolist()
    return float(over(out))


def of_it(s, got):
    """Is the part of the thing's own colour, and not of the table's, in light or in shadow, in most pictures? So a plate that
    lies on the table is told from a print and a shadow, which agree on the same place."""
    def like(a, b, dark, light):
        k = (a.sum() + 1e-3) / (b.sum() + 1e-3)
        return dark <= k <= light and np.abs(a / a.sum() - b / b.sum()).sum() < HUE
    yes = n = 0
    for v, w, x, hides in got:
        near = _grown(w, 24) & ~_grown(w, 8) & ~hides
        own = w & ~x & ~hides & _drawn(s.P[s.core], v, 0)           # its measured surface: an outline may hold its shadow too
        if near.sum() < LEAST_PX or own.sum() < LEAST_PX:
            continue
        thing, part, table = (np.median(np.asarray(v["img"])[m][:, :3], 0) / 255.0 + DARK for m in (own, x, near))
        n += 1
        yes += like(part, thing, 0.5, 2.0) and not like(part, table, 0.25, 1.25)
    return n >= VIEWS and yes >= AGREE * n


def place(s, got, slim, taken=None, say=None):
    """(points of the part on its plane, its height, the share of what the pictures hold that they agree on) or None. got:
    [(view, whole, part, what hides it)], slim: the same trimmed; taken: points -> where another thing stands."""
    (n, d), (u, v_) = s.plane, plane_basis(s.plane[0])
    core = s.P[s.core]
    c = np.median(core, 0)
    r = np.linalg.norm((core - c) @ np.stack([u, v_], 1), axis=1).max() + FAR
    a = np.arange(-r, r, CELL)
    A, B = np.meshgrid(a, a, indexing="ij")
    c = c - (c @ n + d) * n
    X0 = c + A[..., None] * u + B[..., None] * v_
    own = s.footprint_fn(0.005, core=True)(X0)
    free = ~own & (ndimage.distance_transform_edt(~own) * CELL < FAR)
    if taken is not None:
        free &= ~taken(X0)
    best, scores = None, []
    near_own = ndimage.binary_dilation(own, iterations=4)
    votes = votes_of(X0, free, n, slim)
    for h in np.arange(0, max(s.height, LOW) + STEP / 2, STEP):
        sees, yes, part = votes(h)
        on = (part >= 1) & (yes >= VIEWS) & (yes >= AGREE * sees)
        any_ = part.sum()
        lab, k = ndimage.label(on)
        near = np.unique(lab[near_own & on])
        on = np.isin(lab, near[near > 0])
        score = float((part * on).sum() / max(any_, 1))
        scores.append(round(score, 2))
        if best is None or score > best[0]:
            best = score, h, on
    if say:
        say(scores)
    score, h, on = best
    if h > s.height - 2 * STEP:                         # as high as the thing itself: no thin part of it
        return None
    X = X0[on]
    if on.any() and score < scores[0] + OVER:           # as good on the table: is anything measured over it?
        near, i = cKDTree(np.stack([s.P @ u, s.P @ v_], 1)).query(np.stack([X @ u, X @ v_], 1))
        raised = float(((near < 2 * CELL) & (s.h[i] > LOW)).mean())
        its = raised >= RAISED or of_it(s, got)
        if say:
            say([f"measured over {raised:.2f} of it, {'its own' if its else 'not surely its own'}"])
        if not its:
            return None
        h = max(h, LOW)
    far = ndimage.distance_transform_edt(~own)[on].max() * CELL if on.any() else 0.0
    if far < OUT or far > FAR - 2 * CELL or h < LOW or score < SHARE or on.sum() * CELL ** 2 < LEAST_M2:
        return None
    return X + h * n, float(h), score


def _apart(X, got):
    c = np.stack([-v["T"][:3, :3].T @ v["T"][:3, 3] for v, *_ in got]) - X.mean(0)
    c /= np.linalg.norm(c, axis=1, keepdims=True)
    return float(np.arccos(np.clip(c @ c.T, -1, 1)).max())


def back(sam, X, got):
    """Of the pictures that show the part at the points X: how many, asked from it, answer with the thing too."""
    yes = n = 0
    for v, w, x, hides in got:
        uv, ok = _px(X, v)
        m = np.zeros_like(w)
        m[uv[ok][:, 1], uv[ok][:, 0]] = True
        m = ndimage.binary_closing(m, iterations=2) & x
        if m.sum() < LEAST_PX / 2:
            continue
        n += 1
        M = _up(sam.ask(v["img"], [_deep(m)], v)[0], v) & np.asarray(v["valid"], bool)
        t = w & ~x
        yes += any((a & t).sum() >= HOLDS * t.sum() and a.sum() <= 1.5 * w.sum() for a in M)
    return yes, n


def _drawn(X, v, r):
    """The pixels of the points X in v, closed, with r px round them."""
    uv, ok = _px(X, v)
    m = np.zeros((v["h"], v["w"]), bool)
    m[uv[ok][:, 1], uv[ok][:, 0]] = True
    return ndimage.binary_dilation(ndimage.binary_closing(np.pad(m, 9), iterations=3)[9:-9, 9:-9], iterations=r)


def solid(s, X, got, base):
    """(V, F) of the thin part whose places on its plane are X: a box round them, or their own outline upright where a box
    would hold too much else; on to the core, and as thick as it is wide, but no thicker than THICK, nor through the table."""
    n, d = s.plane
    u, v = plane_basis(n)
    h = float(np.median(X @ n + d))
    q = np.stack([X @ u, X @ v], 1)
    a = np.deg2rad(cv2.minAreaRect((q * 1000).astype(np.float32))[2])
    A = np.array([[np.cos(a), np.sin(a)], [-np.sin(a), np.cos(a)]])
    ends = []
    for t in (q @ A.T).T:               # as far as at least half of its breadth goes on
        many, at = np.histogram(t, np.arange(t.min() - CELL / 2, t.max() + CELL, CELL))
        full = np.nonzero(many >= np.median(many) / 2)[0]
        ends.append((at[full[0]], at[full[-1] + 1]))
    ends = np.array(ends)
    # the lower a picture looks along a side, the farther the part's own thickness reaches beyond it on that plane
    look = np.stack([-v_["T"][:3, :3].T @ v_["T"][:3, 3] for v_, *_ in got]) - X.mean(0)
    more = np.quantile(np.abs(look @ (A @ [u, v]).T) / np.maximum(look @ n, 1e-3)[:, None], 1 - AGREE, axis=0) * THICK / 2
    ends += np.minimum(more, np.ptp(ends, 1) / 4)[:, None] * [1, -1]
    c, size = ends.mean(1) @ A, np.ptp(ends, 1)
    core = np.stack([s.P[s.core] @ u, s.P[s.core] @ v], 1)
    if len(q) * CELL ** 2 >= FILLS * size.prod():
        to = (np.median(core, 0) - c) @ A.T
        k = int(np.argmax(np.abs(to) / size))           # the side that looks at the core goes on into it
        lo, hi = -size / 2, size / 2
        reach = max(0.0, min(abs(to[k]) - size[k] / 2, INTO))
        wide = np.stack([base @ u, base @ v], 1) @ A[1 - k] - c @ A[1 - k]
        for e, w in ((lo, wide.min()), (hi, wide.max())):       # a side in line with the thick part's is one with it, which depth measured
            e[1 - k] = w if abs(e[1 - k] - w) < IN_LINE else e[1 - k]
        lo[k] -= reach * (to[k] < 0)
        hi[k] += reach * (to[k] > 0)
        ring = c + np.array([[lo[0], lo[1]], [hi[0], lo[1]], [hi[0], hi[1]], [lo[0], hi[1]]]) @ A
    else:
        o = q.min(0) - 4 * CELL
        ij = np.rint((q - o) / CELL).astype(int)
        g = np.zeros(ij.max(0) + 5, np.uint8)
        g[tuple(ij.T)] = 1
        g = cv2.dilate(g, np.ones((3, 3), np.uint8), iterations=2)          # INTO the core: own is grown by two cells
        g = cv2.erode(g, np.ones((3, 3), np.uint8), iterations=1)
        ring = max(cv2.findContours(g, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0], key=cv2.contourArea)
        ring = cv2.approxPolyDP(ring, 1.0, True)[:, 0, ::-1] * CELL + o
    half = min(size.min(), THICK) / 2
    low, high = max(h - half, 0.0), max(h + half, 0.0)
    if low < LOW:
        low = 0.0
    return prism(ring, low, high, n, d, u, v)


def square(ring, a):
    """The direction of the side of the ring (4+, 3) that is nearest to a's, a unit vector."""
    e = np.roll(ring, -1, 0) - ring
    e = e[np.linalg.norm(e, axis=1) > 0.005]
    e /= np.linalg.norm(e, axis=1, keepdims=True)
    k = np.argmax(np.abs(e @ a))
    return e[k] * np.sign(e[k] @ a)


def slid(base, a, part, got):
    """The vertices of base with its two faces across a moved in or out along a to where base and part together foretell the
    wholes best: a plate's back is seen by no depth camera."""
    V, F = base
    t = V @ a
    lo, hi = t.min(), t.max()
    got = trimmed(got)

    def moved(x, y):
        return V + ((t - lo) * ((hi + y - lo - x) / (hi - lo)) + lo + x - t)[:, None] * a

    def score(x, y):
        if hi + y - lo - x < SLIDE:
            return -1.0
        return agree((np.concatenate([moved(x, y), part[0]]), np.concatenate([F, part[1] + len(V)])), got, np.mean)
    best = score(0.0, 0.0), 0.0, 0.0
    for _ in range(MOVES):
        new = max([(score(best[1] + i * SLIDE, best[2] + j * SLIDE), best[1] + i * SLIDE, best[2] + j * SLIDE) for i, j in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, -1))])
        if new[0] <= best[0] + 1e-3:
            break
        best = new
    return moved(*best[1:]), best


def prism(ring, low, high, n, d, u, v):
    """An upright solid (V, F) on the polygon ring (k, 2) in the plane's (u, v), from low to high over it, faces outward."""
    x, y = ring.T
    if (x * np.roll(y, -1) - np.roll(x, -1) * y).sum() * (np.cross(u, v) @ n) < 0:
        ring = ring[::-1]
    k = len(ring)
    base = ring[:, :1] * u + ring[:, 1:] * v - d * n
    V = np.concatenate([base + low * n, base + high * n])
    i = np.arange(k)
    j = (i + 1) % k
    top = np.array(ears(ring if np.cross(u, v) @ n > 0 else ring * [1, -1]))
    return V, np.concatenate([np.stack([i, j, j + k], 1), np.stack([i, j + k, i + k], 1), top + k, top[:, ::-1]]).astype(np.int64)


def ears(ring):
    """Triangles of a simple polygon that turns left."""
    left, out = list(range(len(ring))), []
    cross = lambda a, b, c: (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    while len(left) > 3:
        for m in range(len(left)):
            a, b, c = (ring[left[(m + q) % len(left)]] for q in (-1, 0, 1))
            rest = [ring[q] for q in left if not any((ring[q] == z).all() for z in (a, b, c))]
            if cross(a, b, c) > 0 and not any(min(cross(a, b, p), cross(b, c, p), cross(c, a, p)) >= 0 for p in rest):
                break
        out.append([left[m - 1], left[m], left[(m + 1) % len(left)]])
        left.pop(m)
    return out + [left]


def onto(X, es, got):
    """The mask entries es with the part at X added, as the wholes show it: for the paint."""
    wholes = {v["name"]: w & ~hides for v, w, _, hides in got}
    for e in es:
        w = wholes.get(e["view"]["name"])
        if w is not None and e["ok"]:
            add = w & _drawn(X, e["view"], EDGE_PX)
            e.update(mask=e["mask"] | add, **{k: e[k] | add for k in ("sharp", "fine") if e.get(k) is not None})


def find(seeds, masks, views, sam, others, taken, log=print):
    """[(seed, points of its thin part, the round body it may be instead, [(view, whole, part, what
    hides it)])], each None where there is none. others(seed, view) -> what hides it there."""
    got = {s.id: [] for s in seeds}
    for v in views:
        ms = {s.id: e["mask"] for s in seeds for e in masks.get(s.id, []) if e["view"] is v and e["ok"] and e["mask"].sum() >= LEAST_PX}
        if not ms:
            continue
        hide = {s.id: others(s, v) for s in seeds if s.id in ms}
        for i, (w, x) in ask(sam, v, ms, hide).items():
            got[i].append((v, w, x, hide[i] | ~np.asarray(v["valid"], bool)))
    out = []
    for s in seeds:
        g = got[s.id]
        beyond = [e for e in g if e[2].any()]
        if len(beyond) < VIEWS or _apart(s.P[s.core], g) < APART:
            continue
        say, X, slim = [], None, trimmed(g)
        p = place(s, beyond, [e for e in slim if e[2].any()], lambda X: taken(s, X), say.extend)
        text = f"    object_{s.id}: {len(beyond)} of {len(g)} pictures go on beyond its outline, agreement by height {say}"
        if p is not None:
            X, h, score = p
            yes, n = back(sam, X, beyond)
            text += f"; at {h * 1000:.0f} mm {len(X) * CELL ** 2 * 1e4:.1f} cm2, {yes} of {n} answer with the thing, {_apart(X, beyond):.2f} rad"
            X = X if n >= 2 and yes >= BACK * n and _apart(X, beyond) >= APART else None
        body = max((b for m in MOST for b in [lying(s, slim, m, say.append)] if b), key=lambda b: agree(b, g), default=None)
        log(text + f"; on one axis {say[-1]}: {'a thin part' if X is not None else 'no part'}{', or a round body lying' if body else ''}")
        if X is not None or body:
            out.append((s, X, body, g))
    return out


def extend(s, X):
    """Add the cells of the points X (n, 3) to seed s's footprint and to its core's."""
    u, v = plane_basis(s.plane[0])
    ij = np.unique(np.floor(np.stack([X @ u, X @ v], -1) / s.grid).astype(int), axis=0)
    (cells, i0), core = s.cells, s.core_cells
    lo = np.minimum(i0, ij.min(0) - 2)
    shape = np.maximum(np.array(cells.shape) + i0, ij.max(0) + 3) - lo
    new = np.zeros(shape, bool)
    new[tuple((ij - lo).T)] = True
    new = ndimage.binary_closing(new) | new

    def grown(a):
        out = new.copy()
        i, j = i0 - lo
        out[i:i + a.shape[0], j:j + a.shape[1]] |= a
        return out
    s.cells, s.core_cells = (grown(cells), lo), grown(core)
