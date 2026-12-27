"""Wires as lines in a picture (ADR 0040): strips that differ from BOTH their sides, in brightness or in colour.

`find` gives each strip's middle to a fraction of a pixel, its width and its colour: one line a strand, also in a bundle, carried
on over what crosses it. Strips of six widths are looked for as ridges, joined to lines and measured in cuts across them; then
the widest that are clean strips take their place in the picture, and a thinner one along them gets what is left. Where round
wires of one colour touch there is no ground between them, only a darker furrow: there the darkest place is the edge. It does not
know what a wire is: a shadow, a seam of the table and print are strips too, and wires.py tells them apart in space."""
import cv2
import numpy as np
from scipy.ndimage import gaussian_filter1d, uniform_filter1d
from scipy.spatial import cKDTree

SCALES = ((1, 1.1), (1, 1.8), (2, 1.45), (2, 2.3), (4, 1.9), (4, 3.0))      # the picture at 1 / n, and px of it: half a strip
WEAK, SURE = 2.5, 2.0           # the least answer (about half a strip's contrast) of a point; so many times it somewhere near by
CONTRAST = 9.0                  # grey levels a strip differs from both its sides
STEP = 2.0                      # px between two points of a line
SHORT, LEAST, LONG = 14.0, 24.0, 1.5        # px: shorter pieces are dropped, and at last shorter lines, or so many widths
GAP, NEAR = 100.0, 14.0         # px a line is carried over what crosses it, and over nothing
GROW = 12                       # points an end is carried on where the picture stays the same
MOST = 40000                    # points of one kind in a picture, the strongest: a page of print must not take minutes


# --------------------------------------------------------------------------------------------------- from pixels to lines
def _features(im):
    """A picture as brightness and two colour channels, by ratios: a shadow changes these little, a strong colour counts once."""
    r, g, b = cv2.split(im + 25.0)
    lr, lg, lb = cv2.log(r), cv2.log(g), cv2.log(b)
    return np.dstack([(r + g + b) / 3 - 25, 70 * np.tanh((lb - lr) / 0.35), 70 * np.tanh((lg - 0.5 * (lr + lb)) / 0.35)])


def _points(im, ok, s):
    """For bright and for dark strips of about 2 * s pixels those a strip's middle runs through: the middles (n, 2), directions,
    and whether it is a strip by its colour, as a coloured wire is whose one side is lit and the other in shade."""
    g, some, out = cv2.GaussianBlur(im, (0, 0), s), np.flatnonzero(ok)[::50], []
    if not len(some):
        return out
    d = [cv2.Sobel(g, cv2.CV_32F, a, b, ksize=1, scale=by)
         for a, b, by in ((1, 0, 0.5), (0, 1, 0.5), (2, 0, 1.0), (0, 2, 1.0), (1, 1, 0.25))]
    mean = cv2.addWeighted(d[2], 0.5 * s * s, d[3], 0.5 * s * s, 0)
    spread = cv2.magnitude(0.5 * s * s * (d[2] - d[3]), s * s * d[4])
    for turn, answer in ((np.pi / 2, spread - mean), (0, spread + mean)):
        noise = 5 * np.median(np.abs(answer.reshape(-1, 3)[some]), 0)
        answer /= np.maximum((WEAK, 2 * WEAK, 2 * WEAK), noise).astype(np.float32)
        which, best = answer.argmax(2), answer.max(2)
        n, lab = cv2.connectedComponents(((best > 1) & ok).astype(np.uint8))
        on, lab, top = np.flatnonzero(lab), lab.ravel(), np.zeros(n, np.float32)
        np.maximum.at(top, lab[on], best.ravel()[on])
        y, x = np.divmod(on[top[lab[on]] > SURE], ok.shape[1])              # not where nothing near is surely a strip
        c = which[y, x]
        gx, gy, xx, yy, xy = (k[y, x, c] for k in d)
        a = 0.5 * np.arctan2(2 * xy, xx - yy) + turn
        nx, ny = np.cos(a), np.sin(a)                                       # across the strip
        t = -(gx * nx + gy * ny) / (xx * nx * nx + 2 * xy * nx * ny + yy * ny * ny)
        k = np.flatnonzero((np.abs(t * nx) < 0.6) & (np.abs(t * ny) < 0.6))
        k = np.sort(k[np.argsort(-best[y[k], x[k]], kind="stable")[:MOST]])
        out.append((np.stack([x + t * nx, y + t * ny], 1)[k], np.stack([-ny, nx], 1)[k], c[k] > 0))
    return out


def _walk(to):
    """Rows that hang together, [their ends in order]: row k has the ends 2k and 2k + 1, and end a goes on at to[a], or -1."""
    seen, out = [False] * (len(to) // 2), []
    for a in [a for a, b in enumerate(to) if b < 0] + list(range(0, len(to), 2)):      # the open ones first, then the closed
        row = []
        while a >= 0 and not seen[a // 2]:
            seen[a // 2] = True
            row.append(a)
            a = to[a ^ 1]
        if row:
            out.append(row)
    return out


def _join(e, u, i, j):
    """_walk's rows, joined where their ends look at each other. Row k's ends lie at e[2k], e[2k + 1] and look along u; of the
    ends i and j two join where each is the other's cheapest."""
    k = i // 2 != j // 2
    i, j = np.r_[i[k], j[k]], np.r_[j[k], i[k]]
    v, turn = e[j] - e[i], (u[i] * u[j]).sum(1)
    along, across = (v * u[i]).sum(1), np.abs(v[:, 0] * u[i, 1] - v[:, 1] * u[i, 0])
    k = np.flatnonzero((along > 0) & (across < 0.7 * along + 0.3) & (turn < -0.7))
    k = k[np.lexsort((j[k], (along + 2 * across + 4 * (1 + turn))[k], i[k]))]
    k = k[np.r_[True, i[k][1:] != i[k][:-1]][:len(k)]]
    to = np.full(len(e) + 1, -1)
    to[i[k]] = j[k]
    return _walk(np.where(to[to] == np.arange(len(e) + 1), to, -1)[:-1].tolist())


def _lines(p, t, gap):
    """The points p with directions t as lines, [(n,) indices]: neighbours first, then over lost pixels and glints."""
    if len(p) < 5:
        return []
    i, j = cKDTree(p).query_pairs(2.9, output_type="ndarray").T
    v = p[j] - p[i]
    i, j = 2 * i + ((v * t[i]).sum(1) > 0), 2 * j + ((v * t[j]).sum(1) < 0)              # the ends that face each other
    rows = [np.array(r) // 2 for r in _join(np.repeat(p, 2, 0), np.stack([-t, t], 1).reshape(-1, 2), i, j) if len(r) >= 5]
    if not rows:
        return []
    e = np.concatenate([p[r[[0, -1]]] for r in rows])
    u = e - np.concatenate([p[r[[min(8, len(r) - 1), max(-9, -len(r))]]] for r in rows])
    u /= np.linalg.norm(u, axis=1, keepdims=True) + 1e-6
    return [np.concatenate([rows[a // 2][::-1] if a % 2 else rows[a // 2] for a in r])
            for r in _join(e, u, *cKDTree(e).query_pairs(gap, output_type="ndarray").T)]


# ------------------------------------------------------------------------------------------------------ measuring the lines
def _rows(n):
    """For items in rows of n[i], stored one after the other: a filter along each row, to which a row goes on as it ends."""
    n = np.asarray(n)
    end, more = np.cumsum(n), np.arange(len(n)) * 18 + 9
    pad = np.arange(end[-1] + 18 * len(n)) - np.repeat(more, n + 18)
    pad = np.clip(pad, np.repeat(end - n, n + 18), np.repeat(end - 1, n + 18))
    core = np.arange(end[-1]) + np.repeat(more, n)
    return lambda f, v, *a, **k: f(v[pad], *a, axis=0, mode="nearest", **k)[core]


def _take(im, at, how=cv2.INTER_LINEAR):
    """The picture im at the places at (n, m, 2); cv2.remap takes fewer than 2 ** 15 rows at once."""
    return np.concatenate([cv2.remap(im, at[k:k + 30000, :, 0], at[k:k + 30000, :, 1], how, borderMode=cv2.BORDER_REPLICATE)
                           for k in range(0, len(at), 30000)])


def _side(cut, mid, r, seen, half):
    """One side of the cuts (n, m, 3), from the middle outwards at r (n, m) px: how far the strip goes, how softly it ends, what
    it differs by from what is beside it (n,), as a colour (n, 3), where that is (n,), how much of it is more like what is beside
    it and how much just like that (2, n), and whether that has its strong colour too, only darker (-1) or lighter (1)."""
    k, du, diff = np.arange(len(cut)), r[:, 1] - r[:, 0], cut - mid[:, None]
    dist = np.linalg.norm(diff, axis=2) * (r > 0.5 * half) * seen
    at = (dist >= 0.85 * dist.max(1, keepdims=True)).argmax(1)              # the nearest place that is as far off as any
    far = diff[k, at]
    g = (diff * far[:, None]).sum(2) / np.maximum((far ** 2).sum(1), 1e-3)[:, None]     # 0 as the middle, 1 as beside it
    g = np.where(np.arange(g.shape[1]) >= at[:, None], 1, g)

    def cross(level):
        i = np.minimum(g.shape[1] - 1 - (g[:, ::-1] < level).argmax(1), g.shape[1] - 2)     # from outside inwards
        return (i + np.clip((level - g[k, i]) / np.maximum(g[k, i + 1] - g[k, i], 1e-3), 0, 1)) * du
    hue = np.linalg.norm(mid[:, 1:], axis=1)
    fold = np.sign(far[:, 0]) * ((hue > 20) & (np.linalg.norm(far[:, 1:], axis=1) < 0.4 * hue))
    past = np.pad(dist[:, 1:] < dist[:, :-1], ((0, 0), (0, 1)), constant_values=True) & (np.arange(g.shape[1]) >= at[:, None])
    wide = np.where(fold < 0, past.argmax(1) * du, cross(0.5))              # a round wire is darkest where it meets the next
    c = dist[k, at]
    alike = np.stack([g > 0.5, np.linalg.norm(diff - far[:, None], axis=2) < 0.15 * c[:, None]]) & (r < wide[:, None])
    return wide, cross(0.8) - cross(0.2), c, far, at, alike.sum(2) * du * (fold >= 0), fold


def _measure(im, ok, rows, step, m):
    """The lines `rows` ([((n, 2), half its width there, by its colour alone)]) measured in m cuts across them every `step`
    pixels: (a dict of arrays over the points of all lines; which of them are a strip's; each one's line), None where no line is
    long enough. im has the three channels of _features and the picture's own."""
    q, half, hue = [], [], []
    for xy, wide, tint in rows:
        gap = np.hypot(*(xy[1:] - xy[:-1]).T).mean()
        xy = gaussian_filter1d(xy, max(2.0 / max(gap, 1), 0.7), axis=0, mode="nearest")
        s = np.append(0, np.cumsum(np.hypot(*(xy[1:] - xy[:-1]).T)))
        at = np.arange(0, s[-1] + 1e-6, step)
        if len(at) > 3:
            q.append(np.stack([np.interp(at, s, xy[:, k]) for k in (0, 1)], 1))
            half.append(np.interp(at, s, wide))
            hue.append(np.full(len(at), tint))
    if not q:
        return None
    n, by = [len(x) for x in q], 2 / step
    along, who, q, half, tint = _rows(n), np.repeat(np.arange(len(n)), n), *map(np.concatenate, (q, half, hue))
    half, smooth = half[:, None], lambda x: along(gaussian_filter1d, x, 3 * by)
    t = along(gaussian_filter1d, np.gradient(along(gaussian_filter1d, q, 1.5 * by), axis=0), 0.5)
    t /= np.linalg.norm(t, axis=1, keepdims=True) + 1e-6
    across = np.stack([-t[:, 1], t[:, 0]], 1)
    u = np.linspace(-1, 1, m) * (1.7 * half + 3)
    at = (q[:, None] + u[..., None] * across[:, None]).astype(np.float32)
    h, w = ok.shape
    seen = _take(ok, at, cv2.INTER_NEAREST) * ((at >= 0) & (at <= (w - 1, h - 1))).all(2)
    seen = seen[..., None].astype(np.float32)
    near = 5 if by == 1 else 3
    cut = along(uniform_filter1d, _take(im, at) * seen, near)
    seen = along(uniform_filter1d, seen, near)
    cut /= np.maximum(seen, 1e-3)
    core = np.abs(u) <= np.maximum(0.8, half * 0.6 - 0.6)
    mid, light, c3 = (cut * core[..., None]).sum(1) / core.sum(1)[:, None], cut[..., 0].copy(), cut[..., :3]
    c3[tint, :, 0] = 0
    M, flat = m // 2, np.where(tint[:, None], (0, 1, 1), 1) * mid[:, :3]
    sides = [_side(c3[:, M::d], flat, np.abs(u[:, M::d]), seen[:, M::d, 0] > 0.5, half) for d in (-1, 1)]
    (a, soft_a, ca, fa, ia, holes_a, fold_a), (b, soft_b, cb, fb, ib, holes_b, fold_b) = sides
    k, c, raw, du = np.arange(len(u)), np.minimum(ca, cb), a + b, (u[:, 1] - u[:, 0])[:, None]
    turn = (fa * fb).sum(1) / np.maximum(np.linalg.norm(fa, axis=1) * np.linalg.norm(fb, axis=1), 1e-3)
    beside = np.maximum(cut[k, M - ia, 3:].mean(1), cut[k, M + ib, 3:].mean(1))
    inside = (u > -np.minimum(0.85 * a, a - 2)[:, None]) & (u < np.minimum(0.85 * b, b - 2)[:, None])
    dark = np.where(inside, light, -1e3)                    # a dark furrow inside it, as between two strands
    reach = (3 + 0.1 * raw[:, None]) / du
    lit = np.minimum(*(np.max([np.where(i <= reach, np.roll(dark, d * i, 1), -1e3) for i in range(1, 6)], 0) for d in (1, -1)))
    dip = np.where(inside, (lit - dark - 3) / np.maximum(lit + 20, 20), 0).clip(0).max(1)
    a, b = smooth(a), smooth(b)
    out = (u < -a[:, None]) | (u > b[:, None])
    darker = (light * out).sum(1) / np.maximum(out.sum(1), 1) > mid[:, 0]
    w, soft = a + b, smooth(np.maximum(soft_a, soft_b))
    fold = np.minimum(fold_a, fold_b)
    hole = holes_a[0] + holes_b[0] + 1.5 * np.abs(holes_a[1] - holes_b[1])      # ground on one side of its middle: two wires
    v = dict(xy=q + (0.5 * (b - a))[:, None] * across, w=w, c=np.where(darker, -c, c), rgb=mid[:, 3:], t=t, tint=tint, soft=soft,
             furrow=smooth(fold), dip=smooth(dip), hole=smooth(hole / np.maximum(raw, 1)),
             wob=np.sqrt(smooth((raw - w) ** 2)) / w, slope=np.abs(along(gaussian_filter1d, w, 4 * by, order=1)) / step,
             weber=smooth(c / (beside + 25)))
    keep = (c > np.where(tint, 2.2, 1) * CONTRAST) & ((turn > -0.3) | (fold < 0)) & (soft < 3 + 0.35 * w) & (v["wob"] < 0.35)
    return {k: x if x.dtype == bool else x.astype(np.float32) for k, x in v.items()}, keep, who


def _once(v, keep, who, shape):
    """The lines _measure found, as rows for it to measure again at their own width there; not those that say what a longer one
    says: the same middle and the same width, found again by the next scale."""
    said, rows, out, cuts = np.zeros((2,) + shape, np.float32), [], [], np.flatnonzero(np.diff(who)) + 1
    for xy, w, tint, k in zip(*(np.split(x, cuts) for x in (v["xy"], v["w"], v["tint"], keep))):
        if k.sum() > 3:
            m = np.median(w[k])
            half = 0.5 * np.clip(gaussian_filter1d(np.where(k, w, m), 5, mode="nearest"), 0.6 * m, 1.6 * m)
            rows.append((xy, half, tint[0], float(m) / 2))
    for xy, half, tint, m in sorted(rows, key=lambda r: -len(r[0])):
        q = np.round(xy).astype(np.int32)
        x, y = q[:, 0].clip(0, shape[1] - 1), q[:, 1].clip(0, shape[0] - 1)
        if (np.abs(said[int(tint)][y, x] - half) < 0.1 * half + 0.2).mean() <= 0.8:
            cv2.polylines(said[int(tint)], [q[:, None]], False, m, 1 + 2 * max(1, int(m * 0.2)))
            out.append((xy, half, tint))
    return out


def _runs(v, keep, who=None):
    """The stretches of lines (as _measure's, or of one line) where `keep` holds nearly everywhere, as lines [dict]."""
    who = np.zeros(len(keep), int) if who is None else who
    good = _rows(np.bincount(who))(uniform_filter1d, keep.astype(np.float32), 5) > 0.5
    new = np.r_[True, who[1:] != who[:-1]]
    start = np.flatnonzero(good & (new | ~np.r_[False, good[:-1]]))
    end = np.flatnonzero(good & np.r_[new[1:] | ~good[1:], True]) + 1
    return [{k: x[a:b] for k, x in v.items()} for a, b in zip(start, end)
            if (b - a) * STEP >= max(SHORT, 1.2 * v["w"][a:b].mean())]


# -------------------------------------------------------------------------------------------------- one line for each strand
def _clean(l, who):
    """How much each point of _measure's lines looks like a strip's, 0 to 1: sharp at both sides, of steady width, a grey one of
    some contrast (a long one of less). And like ONE strip's: no furrow along it either, and nothing of its sides' colour in it."""
    def low(x, a, b):
        return np.clip((b - x) / (b - a), 0.03, 1)
    w, tint, long = l["w"], l["tint"], np.clip(np.bincount(who)[who] * STEP / 80, 1, 2)
    out = low((l["soft"] - 2.5) / w * np.where(tint, 0.6, 1), 0.15, 0.4) * low(l["slope"], 0.1, 0.3) * low(l["wob"], 0.08, 0.3)
    out *= np.where(tint, 1, 1 - low(l["weber"] * long, 0.1, 0.25)).clip(0.03)
    return out, out * low(l["dip"] * np.minimum(1, 15 / w) ** 0.6, 0.05, 0.13) * low(l["hole"], 0.12, 0.35)


def _cover(lines, shape, then=()):
    """Each strip once: the wide, long and clean ones first, then `then`; one that runs along in the place of another is left out
    there, one that crosses it stays. -> the lines, where in the picture they are."""
    def worth(l):
        return (l["w"] ** 0.9 * np.minimum(1, np.abs(l["c"]) / 25) * l["one"]).sum() * min(1, len(l["w"]) / 20)
    along, f, out = np.zeros(shape + (2,), np.float32), np.linspace(-0.4, 0.4, 5)[:, None], []
    for l in sorted(lines, key=worth, reverse=True) + sorted(then, key=worth, reverse=True):
        side = np.stack([-l["t"][:, 1], l["t"][:, 0]], 1) * l["w"][:, None]
        x, y = np.round(l["xy"][:, None] + f * side[:, None]).astype(int).clip(0, (shape[1] - 1, shape[0] - 1)).transpose(2, 0, 1)
        free = (np.abs((along[y, x] * l["t"][:, None]).sum(2)) <= 0.87).mean(1) > 0.5
        for l in [l] if free.all() else _runs(l, free):
            side = np.stack([-l["t"][:, 1], l["t"][:, 0]], 1) * l["w"][:, None] / 2
            a, b = (np.round((l["xy"] + s * side) * 8).astype(np.int32) for s in (1, -1))
            for quad, t in zip(np.stack([a[:-1], a[1:], b[1:], b[:-1]], 1), l["t"].tolist()):
                cv2.fillConvexPoly(along, quad, t, shift=3)
            out.append(l)
    return out, along.any(2)


def _ground(lines, img, taken):
    """The lines without the ground seen between two others: coloured like much of what is free around it, its neighbours not."""
    small, free, o = img[2::4, 2::4], ~taken[2::4, 2::4], np.arange(-10, 11)
    top, like, at, out = np.array(taken.shape[::-1]) - 1, [], np.full(taken.shape, -1, np.int32), []
    for i, l in enumerate(lines):
        x, y = (l["xy"][::6] // 4).astype(int).T[..., None, None]
        x, y, c = (x + o).clip(0, free.shape[1] - 1), (y + o[:, None]).clip(0, free.shape[0] - 1), l["rgb"][::6, None, None]
        same = free[y, x] & (np.abs(small[y, x] - c).max(3) < 8 + 0.05 * c.max(3))
        like.append(np.median(same.sum((1, 2)) / np.maximum(free[y, x].sum((1, 2)), 40)))
        cv2.polylines(at, [np.round(l["xy"]).astype(np.int32)[:, None]], False, i, max(1, int(np.median(l["w"]) * 0.8)))
    like = np.array(like + [9.0])
    for i, l in enumerate(lines):
        n, between = np.stack([-l["t"][:, 1], l["t"][:, 0]], 1), True
        for s in (-1, 1):
            q = l["xy"][:, None] + s * (l["w"][:, None] / 2 + (1.5, 3, 4.5))[..., None] * n[:, None]
            x, y = q.astype(int).clip(0, top).transpose(2, 0, 1)
            between = between & (like[np.where(at[y, x] == i, -1, at[y, x])].min(1) < 0.5 * like[i])
        if like[i] <= 0.3 or between.mean() <= 0.5:
            out.append(l)
    return out


def _ends(lines):
    """Both ends of each line: where, looking where to (a unit vector), how wide, which colour."""
    out = []
    for l in lines:
        for s in (1, -1):
            xy = l["xy"][::s]
            m = min(len(xy) - 1, max(5, int(l["w"].mean() / 2)))
            u = xy[0] - xy[m]
            out.append((xy[0], u / (np.linalg.norm(u) + 1e-6),
                        np.median(l["w"][::s][:m + 1]), np.median(l["rgb"][::s][:m + 1], 0)))
    return [np.array(x) for x in zip(*out)]


def _grow(lines, img, ok, taken):
    """The lines, each end carried straight on while the picture is as it is there: measured points are `seen`, these are not."""
    e, u, _, c = _ends(lines)
    q, top = e[:, None] + STEP * np.arange(1, GROW + 1)[:, None] * u[:, None], (ok.shape[1] - 1, ok.shape[0] - 1)
    x, y = np.round(q).astype(int).clip(0, top).transpose(2, 0, 1)
    good = ((q >= 0) & (q <= top)).all(2) & (ok[y, x] > 0) & ~taken[y, x]
    good &= np.abs(img[y, x] - c[:, None]).max(2) < 12 + 0.12 * c.max(1)[:, None]
    n, out = np.minimum.accumulate(good, 1).sum(1), []
    for i, l in enumerate(lines):
        a, b, m = n[2 * i], n[2 * i + 1], len(l["w"])
        at = np.arange(-a, m + b)
        l = {k: v[at.clip(0, m - 1)] for k, v in l.items()}
        l["xy"][:a], l["xy"][m + a:] = q[2 * i, :a][::-1], q[2 * i + 1, :b]
        l["seen"] &= (at >= 0) & (at < m)
        out.append(l)
    return out


def _link(lines, taken):
    """The lines, joined where two of one width and colour look at each other over what covers them, or over nearly nothing."""
    e, u, w, c = _ends(lines)
    i, j = cKDTree(e).query_pairs(GAP, output_type="ndarray").T
    v = e[j] - e[i]
    d, wide, hue = np.linalg.norm(v, axis=1) + 1e-6, np.abs(np.log(w[i] / w[j])), np.abs(c[i] - c[j]).max(1)
    ai, aj = (v * u[i]).sum(1) / d, -(v * u[j]).sum(1) / d
    at = np.round(e[i][:, None] + np.linspace(0.1, 0.9, 9)[:, None] * v[:, None]).astype(int)
    x, y = at.clip(0, (taken.shape[1] - 1, taken.shape[0] - 1)).transpose(2, 0, 1)
    k = (i // 2 != j // 2) & (np.minimum(ai, aj) > np.where(d < 8, 0.6, 0.85)) & (d < np.maximum(50, 2.2 * np.minimum(w[i], w[j])))
    k &= (wide < 0.4) & (hue < 25 + 0.2 * np.maximum(c[i], c[j]).max(1)) & ((d < NEAR) | (taken[y, x].mean(1) > 0.6))
    turn = np.arccos(np.clip(-(u[i] * u[j]).sum(1), -1, 1)) + np.arccos(np.clip(ai, -1, 1))
    to, out = [-1] * len(e), []
    for m in np.argsort(np.where(k, d * (1 + 2 * turn) + 30 * wide + 0.2 * hue, np.inf), kind="stable")[:k.sum()]:
        a, b = int(i[m]), int(j[m])
        if to[a] < 0 and to[b] < 0:
            to[a], to[b] = b, a
    for row in _walk(to):
        parts = []
        for a in row:
            l = {k: x[::-1] for k, x in lines[a // 2].items()} if a % 2 else lines[a // 2]
            if parts:
                p, q, last = e[to[a]], e[a], parts[-1]
                far = np.linalg.norm(q - p)
                n = max(int(far / STEP) - 1, 0)
                f = (np.arange(1, n + 1) / (n + 1))[:, None]
                g = {k: np.linspace(last[k][-1], l[k][0], n + 2)[1:-1].astype(x.dtype) for k, x in l.items()}
                bend = far * f * (1 - f) * ((1 - f) * u[to[a]] + f * u[a])      # it leaves and comes in as the ends look
                g["xy"] = (p + (q - p) * f * f * (3 - 2 * f) + bend).astype(np.float32)
                g["seen"] = np.zeros(n, bool)
                parts.append(g)
            parts.append(l)
        out.append({k: np.concatenate([p[k] for p in parts]) for k in parts[0]})
    return out


def find(img, ok, zoom=1, least=LEAST):
    """The lines of one picture img (h, w, 3 RGB) where ok (h, w): [dict(xy (n, 2) pixels, STEP apart; w width in px, full the
    same; c contrast to the side it differs from less, negative where it is darker than both; rgb; soft over how many px it
    ends, a shadow's more than a wire's; seen: measured there, not carried on over a crossing)], one value a point. `zoom` 2
    looks for them in the picture at half its size (cameras close to the table)."""
    ys, xs = np.nonzero(ok.any(1))[0], np.nonzero(ok.any(0))[0]
    if not len(ys) or min(np.ptp(ys), np.ptp(xs)) < 8:                      # no room for a line and its two sides
        return []
    box = slice(ys[0], ys[-1] + 1), slice(xs[0], xs[-1] + 1)
    full, okf = img[box].astype(np.float32), ok[box].astype(np.uint8)
    (h, w), rows, out = okf.shape, [], []

    def small(im, z, how=cv2.INTER_AREA):
        return cv2.resize(im[:h // z * z, :w // z * z], (w // z, h // z), interpolation=how)
    if zoom > 1:
        for l in find(small(full, zoom), small(okf, zoom, cv2.INTER_NEAREST) > 0, 1, least * 2 / 3):
            n = len(l["w"])
            at = np.arange(zoom * (n - 1) + 1) / zoom
            l = {k: np.stack([np.interp(at, np.arange(n), x) for x in v.reshape(n, -1).T], 1).reshape((-1,) + v.shape[1:]).astype(
                v.dtype) for k, v in l.items()}
            l["xy"] = (l["xy"] + 0.5) * zoom - 0.5 + np.float32((xs[0], ys[0]))
            out.append({**l, **{k: l[k] * zoom for k in ("w", "full", "soft")}})
        return out
    im = _features(full)
    for z, s in SCALES:
        for p, t, hue in _points(small(im, z), small(okf, z) > 0, s) if min(h, w) >= z else ():
            rows += [((p[r] + 0.5) * z - 0.5, np.full(len(r), 1.7 * s * z), hue[r].mean() > 0.5) for r in _lines(p, t, 5 + 2 * s)
                     if len(r) * z >= SHORT / 1.5]
    im = np.dstack([im, full])
    got = _measure(im, okf, rows, 2 * STEP, 25)             # roughly: how wide they are; then each once, as wide as it is
    got = got and _measure(im, okf, _once(*got, okf.shape), STEP, 33)
    if not got:
        return []
    v, keep, who = got
    (strip, v["one"]), v["seen"] = _clean(v, who), np.ones(len(who), bool)
    one = (v["one"] > 0.35) & (v["furrow"] < 0.5)           # strands come before what they are together and the furrows between
    lines, taken = _cover(_runs(v, keep & one, who), okf.shape, _runs(v, keep & ~one & (strip > 0.35), who))
    lines = _ground(lines, full, taken)
    if lines:
        lines = _link(_grow(_link(lines, taken), full, okf, taken), taken)
    for l in _cover(lines, okf.shape)[0]:
        if len(l["w"]) * STEP >= max(least, LONG * np.median(l["w"])):
            l = {**l, "xy": l["xy"] + np.float32((xs[0], ys[0])), "full": l["w"]}
            out.append({k: l[k] for k in ("xy", "w", "full", "c", "rgb", "soft", "seen")})
    return out


# ------------------------------------------------------------------------------------------------- where wires are looked for
def table(V, F, plane, cell=0.01, more=3):
    """The table as points (n, 3) all over it: the largest piece of the depth surface in its plane, its outline 3 cm wider."""
    n, d = plane
    q, on = np.floor(V[:, :2] / cell).astype(np.int32), np.abs(V @ n + d) < 0.01
    low, e = q[on].min(0) - 3 - more, np.ones((5, 5), np.uint8)
    g = np.zeros((q[on].max(0) - low + 4 + more)[::-1], np.uint8)
    cv2.fillPoly(g, list((q - low)[F[on[F].all(1)]]), 1)
    g = cv2.morphologyEx(cv2.morphologyEx(g, cv2.MORPH_CLOSE, e), cv2.MORPH_OPEN, e)
    _, lab, stat, _ = cv2.connectedComponentsWithStats(g)
    g[:] = 0
    top = np.argwhere(lab == 1 + stat[1:, cv2.CC_STAT_AREA].argmax())[:, ::-1]
    cv2.fillConvexPoly(g, cv2.convexHull(top.astype(np.int32)), 1)
    p = (np.argwhere(cv2.dilate(g, np.ones((2 * more + 1,) * 2, np.uint8)))[::7, ::-1] + low + 0.5) * cell
    return np.c_[p, -(p @ n[:2] + d) / n[2]]


def views(state):
    """What `find` is asked: [(name, picture, where to look, zoom)] of every view that sees the table: into the space 0.2 m high
    over it, not on the robot, nor inside an object's outline: its own edges and print are no wires."""
    (n, d), out, e = state["plane"], [], np.ones((5, 5), np.uint8)
    space = np.concatenate([table(state["V"], state["F"], state["plane"]) + z * np.asarray(n) for z in (0, 0.03, 0.1, 0.2)])
    for name, v in [(f"{c} plate", p) for c, p in sorted(state["plate"].items())] + [(k["name"], k) for k in state["keys"]]:
        R, t, ok = v["T"][:3, :3], v["T"][:3, 3], np.zeros(v["valid"].shape, np.uint8)
        X = space @ R.T + t
        X = X[X[:, 2] > 0.02]
        if len(X) < 3:
            continue
        uv = np.clip((X @ v["K"].T)[:, :2] / X[:, 2:], -9 * v["w"], 9 * v["w"])
        cv2.fillConvexPoly(ok, cv2.convexHull(np.round(uv).astype(np.int32)), 1)
        ok = cv2.erode(ok & v["valid"] & ~v.get("still", ok < 0), e)
        for m in state["masks"].get(name, {}).values():         # with the holes in it and its rim
            m = cv2.morphologyEx(np.asarray(m["mask"], np.uint8), cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))
            ok[cv2.dilate(m, e) > 0] = 0
        far = (n @ R.T @ t - d) / min(R[2] @ n, -1e-6)          # metres from the camera to the table, straight ahead
        if ok.mean() > 0.02:
            out.append((name, v["img"], ok > 0, 2 if v["K"][0, 0] > 1300 * far else 1))
    return out
