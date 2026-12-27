"""Wires as lines in a picture (ADR 0040): strips that are darker, or brighter, than BOTH their sides.

`find` gives each strip's middle to a fraction of a pixel, its width, its contrast and its colour. It does not know what a wire
is: a shadow, a seam of the table and print are strips too, and wires.py tells them apart in space. A picture takes 0.1 to 0.5 s
on one core."""
import cv2
import numpy as np
from scipy.ndimage import gaussian_filter1d, uniform_filter1d
from scipy.spatial import cKDTree

SIGMAS = (1.4, 2.4, 4.0)        # px: a strip of width w answers most at w / 2
WEAK = 3.0                      # the least answer (about half a strip's contrast) of a point
CONTRAST = 9.0                  # grey levels a strip differs from both its sides, in the same direction
STEP = 2.0                      # px between two points of a line
GAP = 16.0                      # px a line is carried over a crossing or a glint
SHORT = 14.0                    # px: shorter lines are dropped
HALF, SIDE = 1.7, 3.0           # half a strip as the cut across it takes it, by its scale; px of the table looked at beside it
LEVEL, BLUR = 0.7, 0.9          # a strip's edge is where this part of its contrast is left; blur moves it by BLUR / 2
RIM, DIP = 0.35, 0.05           # a rim has this part of the strip's contrast, and the glint behind it so much less
MOST = 40000                    # points of one kind in a picture, the strongest: a page of print must not take minutes


# --------------------------------------------------------------------------------------------------- from pixels to lines
def _points(im, ok):
    """For bright and for dark strips the pixels a strip's middle runs through: the middles (n, 2), directions, scales, and
    whether it is a strip by its colour alone, as a coloured wire is whose one side is lit and the other in shade."""
    im = np.dstack([im, im[..., 2] - im[..., 0]])
    sets = [(ch, s) for ch in (0, 2, 3) for s in SIGMAS]            # what is black, white or coloured differs in red or blue
    d = np.empty((len(sets), 5) + ok.shape, np.float32)                     # the derivatives x, y, xx, yy, xy
    best = np.full((2,) + ok.shape, WEAK, np.float32)
    which = np.full((2,) + ok.shape, -1, np.int8)
    for i, (ch, s) in enumerate(sets):
        g = cv2.GaussianBlur(im[..., ch], (0, 0), s)
        for k, (a, b, by) in enumerate(((1, 0, 0.5), (0, 1, 0.5), (2, 0, 1.0), (0, 2, 1.0), (1, 1, 0.25))):
            cv2.Sobel(g, cv2.CV_32F, a, b, dst=d[i, k], ksize=1, scale=by)
        mean = cv2.addWeighted(d[i, 2], 0.5 * s * s, d[i, 3], 0.5 * s * s, 0)
        spread = cv2.magnitude(0.5 * s * s * (d[i, 2] - d[i, 3]), s * s * d[i, 4])
        for dark, answer in enumerate((spread - mean, spread + mean)):
            which[dark][answer > best[dark]] = i
            cv2.max(best[dark], answer, dst=best[dark])
    out = []
    for dark in range(2):
        y, x = np.nonzero((which[dark] >= 0) & ok)
        i = which[dark][y, x]
        gx, gy, xx, yy, xy = d[i, :, y, x].T
        a = 0.5 * np.arctan2(2 * xy, xx - yy) + (0 if dark else np.pi / 2)
        nx, ny = np.cos(a), np.sin(a)                                       # across the strip
        t = -(gx * nx + gy * ny) / (xx * nx * nx + 2 * xy * nx * ny + yy * ny * ny)
        k = np.flatnonzero((np.abs(t * nx) < 0.6) & (np.abs(t * ny) < 0.6))
        k = np.sort(k[np.argsort(-best[dark][y[k], x[k]], kind="stable")[:MOST]])
        out.append((np.stack([x + t * nx, y + t * ny], 1)[k], np.stack([-ny, nx], 1)[k], np.array(SIGMAS)[i % len(SIGMAS)][k],
                    i[k] >= 2 * len(SIGMAS)))
    return out


def _join(rows, e, u, gap):
    """Rows (each an array of points) made one where their ends look at each other. Row k's ends lie at e[2k], e[2k + 1] and
    look along u; two ends join where each is the other's cheapest within `gap` pixels."""
    i, j = cKDTree(e).query_pairs(gap, output_type="ndarray").T
    i, j = np.r_[i, j], np.r_[j, i]
    v, turn = e[j] - e[i], (u[i] * u[j]).sum(1)
    along, across = (v * u[i]).sum(1), np.abs(v[:, 0] * u[i, 1] - v[:, 1] * u[i, 0])
    k = np.flatnonzero((along > 0) & (across < 0.7 * along + 0.3) & (turn < -0.7) & (i // 2 != j // 2))
    k = k[np.lexsort((j[k], (along + 2 * across + 4 * (1 + turn))[k], i[k]))]
    k = k[np.r_[True, i[k][1:] != i[k][:-1]][:len(k)]]
    to = np.full(len(e) + 1, -1)
    to[i[k]] = j[k]
    to = np.where(to[to] == np.arange(len(e) + 1), to, -1)[:-1]
    free, to = np.flatnonzero(to < 0).tolist(), to.tolist()
    seen, out = [False] * len(rows), []
    for a in free + list(range(0, len(e), 2)):          # from the open ends first, then what is closed
        row = []
        while a >= 0 and not seen[a // 2]:
            seen[a // 2] = True
            row.append(rows[a // 2][::-1] if a % 2 else rows[a // 2])
            a = to[a ^ 1]
        if row:
            out.append(np.concatenate(row))
    return out


def _lines(p, t):
    """The points p with directions t as lines, [(n,) indices]: neighbours first, then over lost pixels, crossings, glints."""
    if len(p) < 5:
        return []
    rows = _join(list(np.arange(len(p))[:, None]), np.repeat(p, 2, 0), np.stack([-t, t], 1).reshape(-1, 2), 2.9)
    rows = [r for r in rows if len(r) >= 5]
    if not rows:
        return []
    e = np.concatenate([p[r[[0, -1]]] for r in rows])
    u = e - np.concatenate([p[r[[min(8, len(r) - 1), max(-9, -len(r))]]] for r in rows])
    return _join(rows, e, u / (np.linalg.norm(u, axis=1, keepdims=True) + 1e-6), GAP)


# ------------------------------------------------------------------------------------------------------ measuring the lines
def _rows(n):
    """For items in rows of n[i], stored one after the other: a filter along each row, to which a row goes on as it ends."""
    first = np.r_[0, np.cumsum(n)]
    pad = np.concatenate([np.clip(np.arange(a - 9, b + 9), a, b - 1) for a, b in zip(first[:-1], first[1:])])
    core = np.arange(first[-1]) + 18 * np.repeat(np.arange(len(n)), n) + 9
    return lambda f, v, *a: f(v[pad], *a, axis=0, mode="nearest")[core]


def _take(im, at, how=cv2.INTER_LINEAR):
    """The picture im at the places at (n, m, 2); cv2.remap takes fewer than 2 ** 15 rows at once."""
    return np.concatenate([cv2.remap(im, at[k:k + 30000, :, 0], at[k:k + 30000, :, 1], how, borderMode=cv2.BORDER_REPLICATE)
                           for k in range(0, len(at), 30000)])


def _edge(f):
    """The cuts' contrast f (n, m) from outside inwards, 0 before the strip's edge and 1 behind it: (2, n, m), of its dark part
    and of all of it. Beyond its glint a glossy wire has a rim that is lighter than its middle: there the edge is where LEVEL
    of the rim's own contrast is left."""
    top = np.maximum.accumulate(f, 1)
    rim = (top > RIM) & (f < top - DIP)
    rim = np.where(rim.any(1), top[np.arange(len(f)), rim.argmax(1)], 1)
    return np.clip((np.stack([top, top / np.minimum(rim, 1)[:, None]]) - LEVEL) / 0.4 + 0.5, 0, 1)


def _measure(img, ok, rows):
    """The lines `rows` ([((n, 2), half its width, by its colour alone)]) measured in cuts across them: (a dict of arrays over
    the points of all lines, STEP apart; which of them are a strip's; each one's line), None where no line is long enough."""
    q, half, hue = [], [], []
    for xy, wide, tint in rows:
        xy = gaussian_filter1d(xy, 2.0, axis=0, mode="nearest")
        s = np.r_[0, np.cumsum(np.hypot(*np.diff(xy, axis=0).T))]
        at = np.arange(0, s[-1] + 1e-6, STEP)
        if len(at) > 3:
            q.append(np.stack([np.interp(at, s, xy[:, k]) for k in (0, 1)], 1))
            half.append(np.full(len(at), wide))
            hue.append(np.full(len(at), tint))
    if not q:
        return None
    n = [len(x) for x in q]
    along, who, q, half = _rows(n), np.repeat(np.arange(len(n)), n), np.concatenate(q), np.concatenate(half)[:, None]
    t = along(gaussian_filter1d, np.gradient(along(gaussian_filter1d, q, 1.5), axis=0), 0.5)
    t /= np.linalg.norm(t, axis=1, keepdims=True) + 1e-6
    across = np.stack([-t[:, 1], t[:, 0]], 1)
    u = np.linspace(-1, 1, 25) * (half + SIDE + 2)
    at = (q[:, None] + u[..., None] * across[:, None]).astype(np.float32)
    h, w = ok.shape
    seen = _take(ok, at, cv2.INTER_NEAREST) * ((at >= 0) & (at <= (w - 1, h - 1))).all(2)
    seen = seen[..., None].astype(np.float32)
    cut = along(uniform_filter1d, _take(img, at) * seen, 5)
    seen = along(uniform_filter1d, seen, 5)

    def mean(k):
        all_ = (seen[..., 0] * k).sum(1)
        return (cut * k[..., None]).sum(1) / np.maximum(all_, 1e-3)[:, None], all_ > 0.5 * k.sum(1)

    mid, _ = mean(np.abs(u) <= np.maximum(1, half / 3))
    left, left_ok = mean((u < -half - 1) & (u >= -half - 1 - SIDE))
    right, right_ok = mean((u > half + 1) & (u <= half + 1 + SIDE))
    e = 0.5 * (left + right) - mid                                          # the strip's contrast as a direction in colour
    dark = e.sum(1) > 0
    e -= e.mean(1, keepdims=True) * np.concatenate(hue)[:, None]
    e /= np.linalg.norm(e, axis=1, keepdims=True) + 1e-6
    c = np.minimum(((left - mid) * e).sum(1), ((right - mid) * e).sum(1)) / np.sqrt(3)
    f = ((np.where(u[..., None] < 0, left[:, None], right[:, None]) - cut / np.maximum(seen, 1e-3)) * e[:, None]).sum(2)
    f /= np.maximum((f * (np.abs(u) <= half)).max(1), 1e-3)[:, None]        # how much of the contrast is left, across
    f = f * (np.abs(u) <= half + 2)
    f, full = np.minimum(_edge(f), _edge(f[:, ::-1])[..., ::-1])            # over the glint along it
    width, full = (along(gaussian_filter1d, x.sum(1) * (u[:, 1] - u[:, 0]), 1.5).astype(np.float32) + BLUR for x in (f, full))
    shift = along(gaussian_filter1d, (f * u).sum(1) / np.maximum(f.sum(1), 1e-3), 1.5)
    q = (q + shift[:, None] * across).astype(np.float32)
    return (dict(xy=q, w=width, full=full, c=np.where(dark, -c, c).astype(np.float32), rgb=mid.astype(np.float32)),
            (c > CONTRAST) & left_ok & right_ok, who)


def _runs(v, keep, who):
    """The stretches of lines (as _measure's) where `keep` holds nearly everywhere, those of SHORT pixels or more, as lines."""
    good = _rows(np.bincount(who))(uniform_filter1d, keep.astype(np.float32), 5) > 0.5
    new = np.r_[True, who[1:] != who[:-1]]
    start = np.flatnonzero(good & (new | ~np.r_[False, good[:-1]]))
    end = np.flatnonzero(good & np.r_[new[1:] | ~good[1:], True]) + 1
    k = (end - start) * STEP >= SHORT
    start, end = start[k], end[k]
    take = np.concatenate([np.arange(a, b) for a, b in zip(start, end)] or [np.zeros(0, int)])
    return {k: x[take] for k, x in v.items()}, np.repeat(np.arange(len(start)), end - start)


def _sort(v, who):
    """Each strip once: not the glints, halves and edges inside a wider one, not the bright gap between two dark ones."""
    n = len(who)
    s = np.arange(0, n, 2)                                                  # every second point is enough
    xy, w, c, line = v["xy"][s], v["w"][s], v["c"][s], who[s]
    t = np.gradient(v["xy"], axis=0)[s]
    t /= np.linalg.norm(t, axis=1, keepdims=True) + 1e-6
    i, j = cKDTree(xy).query_pairs(min(24.0, float(w.max()) + 2), output_type="ndarray").T
    k = line[i] != line[j]
    i, j = np.r_[i[k], j[k]], np.r_[j[k], i[k]]
    d = xy[j] - xy[i]
    k = (np.abs((t[i] * t[j]).sum(1)) > 0.85) & (np.abs((d * t[i]).sum(1)) < 2.2)       # side by side
    i, j = i[k], j[k]
    side = d[k][:, 1] * t[i][:, 0] - d[k][:, 0] * t[i][:, 1]
    d = np.abs(side)
    longer = np.bincount(who)[line]
    same = np.abs(np.log(w[i] / w[j])) < 0.45
    better = (longer[i] < longer[j]) | ((longer[i] == longer[j]) & (line[i] > line[j]))
    part = (w[i] < 0.65 * w[j]) & (d < 0.55 * w[j]) & (np.abs(c[j]) > 0.5 * np.abs(c[i]))
    inside, gap = np.zeros(len(s), bool), np.zeros((2, len(s)), bool)
    inside[i[part | (same & (d < 0.35 * w[j]) & better)]] = True
    k = (c[i] * c[j] < 0) & (np.abs(c[j]) > 0.8 * np.abs(c[i])) & (d < 0.5 * (w[i] + w[j]) + 2)
    gap[0, i[k & (side > 0)]] = True
    gap[1, i[k & (side < 0)]] = True
    return _runs(v, np.repeat(~(inside | gap.all(0)), 2)[:n], who)


def find(img, ok, zoom=1):
    """The lines of one picture img (h, w, 3 RGB) where ok (h, w): [dict(xy (n, 2) pixels, STEP apart; w width in px,
    full the same with a glossy wire's rim beyond its glint: w tells the strips apart, full is how thick the wire is;
    c contrast in grey levels, negative where darker than both sides; rgb)], one value a point. `zoom` 2 looks for them in the
    picture at half its size (cameras close to the table); all are measured in the whole one."""
    h, w = ok.shape
    ys, xs = np.nonzero(ok.any(1))[0], np.nonzero(ok.any(0))[0]
    if not len(ys) or min(np.ptp(ys), np.ptp(xs)) < 8:                      # no room for a line and its two sides
        return []
    full, okf = img.astype(np.float32), ok.astype(np.uint8)
    im, small, size = full, ok, (w // zoom, h // zoom)
    if zoom > 1:
        im = cv2.resize(full[:h // zoom * zoom, :w // zoom * zoom], size, interpolation=cv2.INTER_AREA)
        small = cv2.resize(okf[:h // zoom * zoom, :w // zoom * zoom], size, interpolation=cv2.INTER_NEAREST) > 0
    y0, x0 = ys[0] // zoom, xs[0] // zoom
    box = slice(y0, ys[-1] // zoom + 1), slice(x0, xs[-1] // zoom + 1)
    rows = [((p[r] + (x0, y0) + 0.5) * zoom - 0.5, HALF * zoom * np.median(s[r]), np.median(hue[r]))
            for p, t, s, hue in _points(im[box], small[box]) for r in _lines(p, t) if len(r) >= SHORT / zoom / 1.5]
    got = _measure(full, okf, rows)
    if got is None:
        return []
    v, who = _runs(*got)
    if len(who):
        v, who = _sort(v, who)
    cuts = np.cumsum(np.bincount(who))[:-1]
    return [dict(zip(v, x)) for x in zip(*(np.split(x, cuts) for x in v.values()))] if len(who) else []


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
