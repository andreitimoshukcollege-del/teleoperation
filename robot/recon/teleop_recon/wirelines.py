"""Wires as lines in a picture (ADR 0040): strips that are darker, or brighter, than BOTH their sides, or of another colour.

`find` gives each strip's middle to a fraction of a pixel, its width, its contrast and its colour. It does not know what a wire
is: a shadow, a seam of the table and print are strips too, and wires.py tells them apart in space. A picture takes 0.1 to 0.6 s
on one core."""
import cv2
import numpy as np
from scipy.ndimage import gaussian_filter1d, median_filter, uniform_filter1d
from scipy.spatial import cKDTree

SIGMAS = (1.0, 1.6, 2.5, 4.0)   # px: a strip of width w answers most at w / 2
WEAK, STRONG = 3.0, 6.0         # the answer (about half a strip's contrast) a line may fall to, and reaches over a third of it
CONTRAST = 9.0                  # grey levels a strip differs from both its sides, in the same direction
STEP = 2.0                      # px between two points of a line
GAP = 16.0                      # px a line is carried over a crossing or a glint
SHORT = 14.0                    # px: shorter lines are dropped
LEVEL, BLUR = 0.7, 0.9          # a strip's edge is where this part of its contrast is left; blur moves it in by BLUR / 2
BLOCK = 30000                   # rows cv2.remap takes at once (fewer than 2 ** 15)


# --------------------------------------------------------------------------------------------------- from pixels to lines
def _points(im, ok):
    """For bright and for dark strips the pixels a strip's middle runs through, (n, 9): the middle (x, y), its direction (2),
    its answer, its scale, 1 where it is dark, and the pixel (x, y)."""
    sets = [(ch, s) for ch in (0, 2) for s in SIGMAS]   # what is black, white or coloured differs from its table in red or blue
    d = np.empty((len(sets), 5) + ok.shape, np.float32)                     # the derivatives x, y, xx, yy, xy
    best = [np.full(ok.shape, WEAK, np.float32) for _ in range(2)]
    which = [np.full(ok.shape, -1, np.int8) for _ in range(2)]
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
        k = (np.abs(t * nx) < 0.6) & (np.abs(t * ny) < 0.6)
        out.append(np.stack([x + t * nx, y + t * ny, -ny, nx, best[dark][y, x], np.array(SIGMAS)[i % len(SIGMAS)],
                             np.full(len(x), dark), x, y], 1)[k].astype(np.float32))
    return out


def _walk(a, b, n):
    """Rows of the items 0..n-1 out of each one's (at most) two neighbours a and b (-1: none)."""
    a, b = a.tolist(), b.tolist()
    seen, out = [False] * n, []
    for start in [i for i in range(n) if a[i] < 0 or b[i] < 0] + list(range(n)):
        if seen[start]:
            continue
        row, i, prev = [], start, -1
        while i >= 0 and not seen[i]:
            seen[i] = True
            row.append(i)
            i, prev = (a[i] if a[i] != prev else b[i]), i
        out.append(row)
    return out


def _chains(p, shape):
    """_points in rows: each with the best one ahead of it and the best one behind it, where the two choose each other."""
    n = len(p)
    index = np.full((shape[0] + 4, shape[1] + 4), -1, np.int32)
    x, y = p[:, 7].astype(int) + 2, p[:, 8].astype(int) + 2
    index[y, x] = np.arange(n)
    best, to = np.full((2, n), np.inf, np.float32), np.full((2, n), -1, np.int32)
    for dy in range(-2, 3):
        for dx in range(-2, 3):
            j = index[y + dy, x + dx]
            i = np.flatnonzero((j >= 0) & (j != np.arange(n)))
            j = j[i]
            v, t = p[j, :2] - p[i, :2], p[i, 2:4]
            along, across = (v * t).sum(1), np.abs(v[:, 0] * t[:, 1] - v[:, 1] * t[:, 0])
            turn = np.abs((t * p[j, 2:4]).sum(1))
            cost = np.abs(along) + 2 * across + 4 * (1 - turn)
            good = (turn > 0.8) & (across < 0.7 * np.abs(along) + 0.3)
            for side, ahead in enumerate((along > 0, along <= 0)):
                k = good & ahead & (cost < best[side, i])
                best[side, i[k]], to[side, i[k]] = cost[k], j[k]
    me = np.arange(n)
    both = [np.where((t >= 0) & ((to[0, t] == me) | (to[1, t] == me)), t, -1) for t in to]
    return [np.array(r) for r in _walk(both[0], both[1], n)]


def _join(rows, p):
    """Rows whose ends look at each other over a lost pixel, a crossing or a glint, made one."""
    for gap in (4.0, GAP):
        rows = [r for r in rows if len(r) >= 5]
        if len(rows) < 2:
            break
        end = np.array([[r[0], r[-1]] for r in rows]).ravel()               # row k's ends are 2k and 2k + 1
        back = np.array([[r[min(8, len(r) - 1)], r[max(-9, -len(r))]] for r in rows]).ravel()
        e = p[end, :2]
        u = e - p[back, :2]
        u /= np.linalg.norm(u, axis=1, keepdims=True) + 1e-6
        s = np.repeat([p[r, 4].mean() for r in rows], 2)
        i, j = cKDTree(e).query_pairs(gap, output_type="ndarray").T
        v = e[j] - e[i]
        d = np.linalg.norm(v, axis=1) + 1e-6
        near = np.where(d < 2.5, 0.8, -1)                                   # so near, the direction between them says nothing
        a, b = np.maximum((v * u[i]).sum(1) / d, near), np.maximum(-(v * u[j]).sum(1) / d, near)
        k = ((a >= 0.8) & (b >= 0.8) & ((u[i] * u[j]).sum(1) < -0.6) & (i // 2 != j // 2)
             & (np.abs(np.log(s[i] / s[j])) < 0.8))
        i, j, cost = np.r_[i[k], j[k]], np.r_[j[k], i[k]], np.tile((d * (3 - a - b))[k], 2)
        o = np.lexsort((j, cost, i))
        i, j = i[o], j[o]
        k = np.r_[True, i[1:] != i[:-1]][:len(i)]                           # each end's cheapest partner ...
        to = np.full(len(end), -1)
        to[i[k]] = j[k]
        to = np.where((to >= 0) & (to[to] == np.arange(len(end))), to, -1)  # ... where the partner chose it as well
        joined = []
        for row in _walk(np.where(to[::2] >= 0, to[::2] // 2, -1), np.where(to[1::2] >= 0, to[1::2] // 2, -1), len(rows)):
            line = rows[row[0]]
            if len(row) > 1 and to[2 * row[0] + 1] // 2 != row[1]:
                line = line[::-1]
            for k in row[1:]:
                r, at = rows[k], p[line[-1], :2]
                ahead = np.linalg.norm(p[r[0], :2] - at) <= np.linalg.norm(p[r[-1], :2] - at)
                line = np.concatenate([line, r if ahead else r[::-1]])
            joined.append(line)
        rows = joined
    return rows


# ------------------------------------------------------------------------------------------------------ measuring the lines
def _rows(n):
    """For items in rows of n[i], stored one after the other: a filter along each row, to which a row goes on as it ends."""
    first = np.r_[0, np.cumsum(n)]
    pad = np.concatenate([np.clip(np.arange(a - 9, b + 9), a, b - 1) for a, b in zip(first[:-1], first[1:])])
    core = np.arange(first[-1]) + 18 * np.repeat(np.arange(len(n)), n) + 9
    return lambda f, v, *a: f(v[pad], *a, axis=0, mode="nearest")[core]


def _median(v, axis, mode):
    return median_filter(v, 7, mode=mode)


def _take(im, at, how=cv2.INTER_LINEAR):
    """The picture im at the places at (n, m, 2)."""
    return np.concatenate([cv2.remap(im, at[k:k + BLOCK, :, 0], at[k:k + BLOCK, :, 1], how, borderMode=cv2.BORDER_REPLICATE)
                           for k in range(0, len(at), BLOCK)])


def _measure(img, ok, rows, wide, real=None):
    """What `find` returns, out of the cuts across the lines `rows` ([(n, 2)]) in 1 px steps: (a dict of arrays over the points
    of all lines, STEP apart; which of them are a strip's; each one's line), None where no line is long enough. `wide`: the
    lines' width by the scale they answered at. `real`: the picture itself, where `img` is its colour without its brightness."""
    q = []
    for xy in rows:
        xy = gaussian_filter1d(xy, 2.0, axis=0, mode="nearest")
        s = np.r_[0, np.cumsum(np.hypot(*np.diff(xy, axis=0).T))]
        at = np.arange(0, s[-1] + 1e-6, STEP)
        if len(at) > 3:
            q.append(np.stack([np.interp(at, s, xy[:, k]) for k in (0, 1)], 1))
    if not q:
        return None
    n = [len(x) for x in q]
    along, who, q = _rows(n), np.repeat(np.arange(len(n)), n), np.concatenate(q)
    t = along(gaussian_filter1d, np.gradient(along(gaussian_filter1d, q, 1.5), axis=0), 0.5)
    t /= np.linalg.norm(t, axis=1, keepdims=True) + 1e-6
    across = np.stack([-t[:, 1], t[:, 0]], 1)
    half = wide / 2
    far = int(np.ceil(half + 5))
    u = np.arange(-far, far + 1)
    at = (q[:, None] + u[None, :, None] * across[:, None]).astype(np.float32)
    h, w = ok.shape
    seen = _take(ok, at, cv2.INTER_NEAREST) * ((at >= 0) & (at <= (w - 1, h - 1))).all(2)
    seen = seen[..., None].astype(np.float32)
    cut = along(uniform_filter1d, _take(img, at) * seen, 5)
    seen = along(uniform_filter1d, seen, 5)
    cut = cut / np.maximum(seen, 1e-3)

    def mean(k):
        return (cut[:, k] * seen[:, k]).sum(1) / np.maximum(seen[:, k].sum(1), 1e-3), seen[:, k].mean(1)[:, 0] > 0.5

    mid, _ = mean(np.abs(u) <= max(1, half / 3))
    left, left_ok = mean((u < -half - 1) & (u >= -half - 4))
    right, right_ok = mean((u > half + 1) & (u <= half + 4))
    e = 0.5 * (left + right) - mid                                          # the strip's contrast as a direction in colour
    dark = e.sum(1) > 0
    e /= np.linalg.norm(e, axis=1, keepdims=True) + 1e-6
    c = np.minimum(((left - mid) * e).sum(1), ((right - mid) * e).sum(1)) / np.sqrt(3)
    edge, N = [], np.arange(len(q))
    for side, base in ((-1, left), (1, right)):     # from outside in: a glint inside ends no strip, a shadow beside it does
        k = np.flatnonzero((side * u >= 0) & (side * u <= half + 3))
        k = k[np.argsort(np.abs(u[k]))]
        f = ((base[:, None] - cut[:, k]) * e[:, None]).sum(2)
        f /= np.maximum(f[:, :max(2, int(half) + 1)].max(1), 1e-3)[:, None]
        last = len(k) - 1 - (f[:, ::-1] >= LEVEL).argmax(1)
        a, b = f[N, last], f[N, np.minimum(last + 1, len(k) - 1)]
        edge.append(last + np.clip((a - LEVEL) / np.maximum(a - b, 1e-3), 0, 1))
    shift = along(gaussian_filter1d, along(_median, np.clip(0.5 * (edge[1] - edge[0]), -half, half)), 1.5)
    width = along(_median, edge[0] + edge[1]) + BLUR
    q = (q + shift[:, None] * across).astype(np.float32)
    if real is not None:                                                    # what the line looks like
        dark[:] = True
        a = np.linspace(-0.3, 0.3, 7)[None, :, None] * width[:, None, None]
        mid = along(uniform_filter1d, _take(real, (q[:, None] + a * across[:, None]).astype(np.float32)).mean(1), 5)
    return (dict(xy=q, w=width.astype(np.float32), c=np.where(dark, -c, c).astype(np.float32), rgb=mid.astype(np.float32),
                 tint=np.full(len(q), real is not None)), (c > CONTRAST) & left_ok & right_ok, who)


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
    xy, w, c, tint, line = v["xy"][s], v["w"][s], v["c"][s], v["tint"][s], who[s]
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
    better = np.where(tint[i] == tint[j], (longer[i] < longer[j]) | ((longer[i] == longer[j]) & (line[i] > line[j])),
                      tint[i])                                              # j is: brightness has the sharper edges
    part = (w[i] < 0.65 * w[j]) & (d < 0.55 * w[j]) & ((np.abs(c[j]) > 0.5 * np.abs(c[i])) | tint[j])
    inside, gap = np.zeros(len(s), bool), np.zeros((2, len(s)), bool)
    inside[i[part | (same & (d < 0.35 * w[j]) & better)]] = True
    k = (c[i] * c[j] < 0) & (np.abs(c[j]) > 0.8 * np.abs(c[i])) & (d < 0.5 * (w[i] + w[j]) + 2)
    gap[0, i[k & (side > 0)]] = True
    gap[1, i[k & (side < 0)]] = True
    return _runs(v, np.repeat(~(inside | gap.all(0)), 2)[:n], who)


def find(img, ok, zoom=1):
    """The lines of one picture img (h, w, 3 RGB) where ok (h, w): [dict(xy (n, 2) pixels, STEP apart; w width in px;
    c contrast in grey levels, negative where darker than both sides; rgb; tint: found in the picture's colour, c is then
    negative)], one value a point. `zoom` 2 looks for them in the picture at half its size (cameras close to the table); all are
    measured in the whole one."""
    h, w = ok.shape
    ys, xs = np.nonzero(ok.any(1))[0], np.nonzero(ok.any(0))[0]
    if not len(ys):
        return []
    whole, okf, out = img.astype(np.float32), ok.astype(np.uint8), []
    colour = cv2.transform(whole, np.float32([[-1, 0, 1], [0, 0, 0], [-0.5, 1, -0.5]]))
    # wide strips (a wire right in front of a camera) in a smaller picture; a coloured wire's lit and shaded sides, one strip in
    # the picture's colour, in that
    for full, z, least, most in ((whole, zoom, 0, 11 * zoom), (whole, 3 * zoom, 8 * zoom, 1e9), (colour, 2 * zoom, 0, 1e9)):
        im, small, size = full, ok, (w // z, h // z)
        if z > 1:
            im = cv2.resize(full[:h // z * z, :w // z * z], size, interpolation=cv2.INTER_AREA)
            small = cv2.resize(okf[:h // z * z, :w // z * z], size, interpolation=cv2.INTER_NEAREST) > 0
        x0, x1, y0, y1 = xs[0] // z, xs[-1] // z + 1, ys[0] // z, ys[-1] // z + 1
        for p in _points(im[y0:y1, x0:x1], small[y0:y1, x0:x1]):
            rows = _join(_chains(p, (y1 - y0, x1 - x0)), p) if len(p) > 5 else []
            rows = [r for r in rows if len(r) >= SHORT / z / 1.5 and (p[r, 4] > STRONG).mean() >= 0.33]
            scale = np.array([np.abs(np.log(np.median(p[r, 5]) / np.array(SIGMAS))).argmin() for r in rows])
            for k, sigma in enumerate(SIGMAS):
                got = _measure(full, okf, [(p[r, :2] + (x0, y0) + 0.5) * z - 0.5 for r, j in zip(rows, scale) if j == k],
                               z * 2.2 * sigma, whole if full is colour else None)
                if got is not None:
                    v, keep, who = got
                    typical = np.array([np.median(x) for x in np.split(v["w"], np.cumsum(np.bincount(who))[:-1])])
                    out.append(_runs(v, keep & ((typical >= least) & (typical <= most))[who], who))
    if not sum(len(who) for _, who in out):
        return []
    first = np.cumsum([0] + [who[-1] + 1 if len(who) else 0 for _, who in out])
    v, who = _sort({k: np.concatenate([o[0][k] for o in out]) for k in out[0][0]},
                   np.concatenate([o[1] + a for o, a in zip(out, first)]))
    if not len(who):
        return []
    cuts = np.cumsum(np.bincount(who))[:-1]
    return [dict(zip(v, x)) for x in zip(*(np.split(x, cuts) for x in v.values()))]


# --------------------------------------------------------------------------------------------------- where wires are looked for
def outline(V, F, plane):
    """The table's outline (n, 3): around the largest connected piece of the depth surface that lies in the table's plane."""
    n, d = plane
    on = np.abs(V @ n + d) < 0.01
    q = np.floor(V[:, :2] / 0.01).astype(np.int32)
    low = q[on].min(0) - 3
    q -= low
    g = np.zeros(q[on].max(0) + 4, np.uint8)
    cv2.fillPoly(g, list(q[F[on[F].all(1)]][:, :, ::-1]), 1)
    e = np.ones((5, 5), np.uint8)
    g = cv2.morphologyEx(cv2.morphologyEx(g, cv2.MORPH_CLOSE, e), cv2.MORPH_OPEN, e)
    _, lab, stat, _ = cv2.connectedComponentsWithStats(g)
    p = np.argwhere(lab == 1 + stat[1:, cv2.CC_STAT_AREA].argmax()) + low
    p = cv2.convexHull(p.astype(np.float32))[:, 0].astype(float) * 0.01
    return np.c_[p, -(p @ n[:2] + d) / n[2]]


def region(view, plane, line, top=0.2, more=0.03):
    """(h, w) bool: the part of a view that looks into the space over the table: over its outline `line` (n, 3), `more` metres
    wider, up to `top` metres."""
    mid, up = line.mean(0), top * np.asarray(plane[0])
    line = line + more * (line - mid) / np.linalg.norm(line - mid, axis=1, keepdims=True)
    a = np.linspace(0, 1, 60)[:, None, None]                    # points along all edges: a part may lie behind the camera
    foot = (line + a * (np.roll(line, 1, 0) - line)).reshape(-1, 3)
    X = np.vstack([foot, foot + up] + [line + k * up for k in a[:, 0]])
    X = X @ view["T"][:3, :3].T + view["T"][:3, 3]
    X = X[X[:, 2] > 0.02]
    out = np.zeros((view["h"], view["w"]), np.uint8)
    if len(X) > 2:
        uv = np.clip((X @ view["K"].T)[:, :2] / X[:, 2:], -9 * view["w"], 9 * view["w"])
        cv2.fillConvexPoly(out, cv2.convexHull(np.round(uv).astype(np.int32)), 1)
    return out > 0


def views(state):
    """What `find` is asked: [(name, picture, where to look, zoom)] of every view that sees the table. Not on the robot, nor
    inside an object's outline: its own edges and print are no wires."""
    n, d = state["plane"]
    line, out, e = outline(state["V"], state["F"], state["plane"]), [], np.ones((5, 5), np.uint8)
    for name, v in [(f"{c} plate", p) for c, p in sorted(state["plate"].items())] + [(k["name"], k) for k in state["keys"]]:
        ok = v["valid"] & region(v, state["plane"], line)
        if v.get("still") is not None:
            ok &= ~v["still"]
        ok = cv2.erode(ok.astype(np.uint8), e) > 0
        for m in state["masks"].get(name, {}).values():         # with the holes in it and its rim
            m = np.asarray(m["mask"])
            if m.any():
                m = cv2.morphologyEx(m.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))
                ok &= ~(cv2.dilate(m, e) > 0)
        R, t = v["T"][:3, :3], v["T"][:3, 3]
        far = (n @ R.T @ t - d) / min(R[2] @ n, -1e-6)          # metres from the camera to the table, straight ahead
        if ok.mean() > 0.02:
            out.append((name, v["img"], ok, 2 if v["K"][0, 0] > 1300 * far else 1))
    return out
