"""Wires as lines in a picture: strips that are darker (or brighter) than BOTH their sides.

`find` gives each strip's middle to a fraction of a pixel, its width, its contrast and its colour. It does not know what a wire is: a shadow, a seam
of the table and print are strips too, `wires.py` tells them apart in space. One picture costs about 0.05 s on one core.
"""

import cv2
import numpy as np
from scipy.ndimage import gaussian_filter1d, median_filter, uniform_filter1d
from scipy.spatial import cKDTree

SIGMAS = (1.0, 1.6, 2.5, 4.0)   # px: a strip of width w answers most at w / 2
WEAK, STRONG = 3.0, 6.0         # the answer (about half the strip's contrast, grey levels) a line may fall to, and has to reach over a third of it
CONTRAST = 9.0                  # grey levels a strip differs from both its sides, in the same direction
STEP = 2.0                      # px between two points of a line
GAP = 16.0                      # px a line is carried over a crossing or a glint
SHORT = 14.0                    # px: shorter lines are dropped
LEVEL, BLUR = .7, .9            # the strip's edge is where this part of its contrast is left; a picture's own blur moves that inwards by BLUR / 2


def region(view, plane, line, top=.2, more=.03):
    """The part of a view that looks into the space over the table: from its outline `line` (n, 3; `more` metres wider) up to `top` metres."""
    mid = line.mean(0); line = line + more * (line - mid) / np.linalg.norm(line - mid, axis=1, keepdims=True); a = np.linspace(0, 1, 60)[:, None, None]
    foot = (line + a * (np.roll(line, 1, 0) - line)).reshape(-1, 3); X = np.vstack([foot, foot + top * np.asarray(plane[0])] + [line + k * top * np.asarray(plane[0]) for k in a[:, 0]])
    X = X @ view["T"][:3, :3].T + view["T"][:3, 3]; X = X[X[:, 2] > .02]; out = np.zeros((view["h"], view["w"]), np.uint8)   # points along all edges: a part may lie behind the camera
    if len(X) > 2:
        uv = np.clip((X @ view["K"].T)[:, :2] / X[:, 2:], -9 * view["w"], 9 * view["w"]); cv2.fillConvexPoly(out, cv2.convexHull(np.round(uv).astype(np.int32)), 1)
    return out > 0


def _points(im, ok):
    """Where a strip's middle runs through a pixel: its place, its direction, its answer, its scale and whether it is dark."""
    sets = [(ch, s) for ch in (0, 2) for s in SIGMAS]          # what is black, white or coloured differs from its table in red or in blue
    d = np.empty((len(sets), 5) + ok.shape, np.float32); best = [np.full(ok.shape, WEAK, np.float32) for _ in (0, 1)]; which = [np.full(ok.shape, -1, np.int8) for _ in (0, 1)]
    for i, (ch, s) in enumerate(sets):
        g = cv2.GaussianBlur(im[..., ch], (0, 0), s)
        for k, (a, b, by) in enumerate(((1, 0, .5), (0, 1, .5), (2, 0, 1.), (0, 2, 1.), (1, 1, .25))):
            cv2.Sobel(g, cv2.CV_32F, a, b, dst=d[i, k], ksize=1, scale=by)
        m = cv2.addWeighted(d[i, 2], .5 * s * s, d[i, 3], .5 * s * s, 0); e = cv2.magnitude(.5 * s * s * (d[i, 2] - d[i, 3]), s * s * d[i, 4])
        for dark, r in enumerate((e - m, e + m)):
            which[dark][r > best[dark]] = i; cv2.max(best[dark], r, dst=best[dark])
    out = []
    for dark in (0, 1):
        y, x = np.nonzero((which[dark] >= 0) & ok); i = which[dark][y, x]; gx, gy, xx, yy, xy = d[i, :, y, x].T
        a = .5 * np.arctan2(2 * xy, xx - yy) + (0 if dark else np.pi / 2); nx, ny = np.cos(a), np.sin(a)
        t = -(gx * nx + gy * ny) / (xx * nx * nx + 2 * xy * nx * ny + yy * ny * ny); k = (np.abs(t * nx) < .6) & (np.abs(t * ny) < .6)
        out.append(np.stack([x + t * nx, y + t * ny, -ny, nx, best[dark][y, x], np.array(SIGMAS)[i % len(SIGMAS)], np.full(len(x), dark), x, y], 1)[k].astype(np.float32))
    return out


def _walk(a, b, n):
    """Rows of items out of each item's (at most) two neighbours a and b (-1: none)."""
    a, b = a.tolist(), b.tolist(); seen = [False] * n; out = []
    for start in [i for i in range(n) if a[i] < 0 or b[i] < 0] + list(range(n)):
        if seen[start]:
            continue
        row, i, prev = [], start, -1
        while i >= 0 and not seen[i]:
            seen[i] = True; row.append(i); i, prev = (a[i] if a[i] != prev else b[i]), i
        out.append(row)
    return out


def _chains(p, shape):
    """Neighbouring points in rows: each with the best one ahead of it and behind it, where the two choose each other."""
    n = len(p); index = np.full((shape[0] + 4, shape[1] + 4), -1, np.int32); x, y = p[:, 7].astype(int) + 2, p[:, 8].astype(int) + 2
    index[y, x] = np.arange(n); best = np.full((2, n), np.inf, np.float32); to = np.full((2, n), -1, np.int32)
    for dy in range(-2, 3):
        for dx in range(-2, 3):
            j = index[y + dy, x + dx]; i = np.flatnonzero((j >= 0) & (j != np.arange(n))); j = j[i]
            v = p[j, :2] - p[i, :2]; t = p[i, 2:4]; along = (v * t).sum(1); across = np.abs(v[:, 0] * t[:, 1] - v[:, 1] * t[:, 0])
            turn = np.abs((t * p[j, 2:4]).sum(1)); cost = np.abs(along) + 2 * across + 4 * (1 - turn); good = (turn > .8) & (across < .7 * np.abs(along) + .3)
            for side, ahead in enumerate((along > 0, along <= 0)):
                k = good & ahead & (cost < best[side, i]); best[side, i[k]] = cost[k]; to[side, i[k]] = j[k]
    me = np.arange(n); both = [np.where((t >= 0) & ((to[0, t] == me) | (to[1, t] == me)), t, -1) for t in to]
    return [np.array(r) for r in _walk(both[0], both[1], n)]


def _join(rows, p):
    """Rows whose ends look at each other over a crossing, a glint or a lost pixel, made one."""
    for gap in (4., GAP):
        rows = [r for r in rows if len(r) >= 5]
        if len(rows) < 2:
            break
        end = np.array([[r[0], r[-1]] for r in rows]).ravel(); back = np.array([[r[min(8, len(r) - 1)], r[max(-9, -len(r))]] for r in rows]).ravel()
        e = p[end, :2]; u = e - p[back, :2]; u /= np.linalg.norm(u, axis=1, keepdims=True) + 1e-6; s = np.repeat([p[r, 4].mean() for r in rows], 2)
        i, j = cKDTree(e).query_pairs(gap, output_type="ndarray").T; v = e[j] - e[i]; d = np.linalg.norm(v, axis=1) + 1e-6; near = np.where(d < 2.5, .8, -1)
        a, b = np.maximum((v * u[i]).sum(1) / d, near), np.maximum(-(v * u[j]).sum(1) / d, near)
        k = (a >= .8) & (b >= .8) & ((u[i] * u[j]).sum(1) < -.6) & (i // 2 != j // 2) & (np.abs(np.log(s[i] / s[j])) < .8)
        i, j, cost = np.r_[i[k], j[k]], np.r_[j[k], i[k]], np.tile((d * (3 - a - b))[k], 2); o = np.lexsort((j, cost, i)); i, j = i[o], j[o]; k = np.r_[True, i[1:] != i[:-1]][:len(i)]
        to = np.full(len(end), -1); to[i[k]] = j[k]; to = np.where((to >= 0) & (to[to] == np.arange(len(end))), to, -1); joined = []
        for row in _walk(np.where(to[::2] >= 0, to[::2] // 2, -1), np.where(to[1::2] >= 0, to[1::2] // 2, -1), len(rows)):
            line = rows[row[0]]
            if len(row) > 1 and to[2 * row[0] + 1] // 2 != row[1]:
                line = line[::-1]
            for k in row[1:]:
                r = rows[k]; at = p[line[-1], :2]; line = np.concatenate([line, r if np.linalg.norm(p[r[0], :2] - at) <= np.linalg.norm(p[r[-1], :2] - at) else r[::-1]])
            joined.append(line)
        rows = joined
    return rows


def _rows(n):
    """For items in rows of n[i], stored one after the other: a filter along each row that takes the row's end for what lies beyond it."""
    first = np.r_[0, np.cumsum(n)]; pad = np.concatenate([np.clip(np.arange(a - 9, b + 9), a, b - 1) for a, b in zip(first[:-1], first[1:])])
    core = np.arange(first[-1]) + 18 * np.repeat(np.arange(len(n)), n) + 9
    return lambda f, v, *a, **k: f(v[pad], *a, axis=0, mode="nearest", **k)[core]


def _median(v, axis, mode):
    return median_filter(v, 7, mode=mode)


def _measure(img, ok, rows, wide, tint=None):
    """Lines' middles, widths, contrasts and colours out of the cuts across them (1 px steps); `wide` is their width from the scale they answered at.
    With `tint`, the picture, `img` is its colour without its brightness. Returns the points of all lines (STEP apart) and each one's line."""
    q = []
    for xy in rows:
        xy = gaussian_filter1d(xy, 2., axis=0, mode="nearest"); s = np.r_[0, np.cumsum(np.hypot(*np.diff(xy, axis=0).T))]; at = np.arange(0, s[-1] + 1e-6, STEP)
        if len(at) > 3:
            q.append(np.stack([np.interp(at, s, xy[:, k]) for k in (0, 1)], 1))
    if not q:
        return None
    n = [len(x) for x in q]; along = _rows(n); q = np.concatenate(q); N = np.arange(len(q)); who = np.repeat(np.arange(len(n)), n)
    t = along(gaussian_filter1d, np.gradient(along(gaussian_filter1d, q, 1.5), axis=0), .5); t /= np.linalg.norm(t, axis=1, keepdims=True) + 1e-6; nor = np.stack([-t[:, 1], t[:, 0]], 1)
    half = wide / 2; far = int(np.ceil(half + 5)); u = np.arange(-far, far + 1)
    def take(im, m, how=cv2.INTER_LINEAR): return np.concatenate([cv2.remap(im, m[k:k + 30000, :, 0], m[k:k + 30000, :, 1], how, borderMode=cv2.BORDER_REPLICATE) for k in range(0, len(m), 30000)])
    m = (q[:, None] + u[None, :, None] * nor[:, None]).astype(np.float32); cut = take(img, m); h, w = ok.shape
    seen = (take(ok, m, cv2.INTER_NEAREST) * ((m >= 0) & (m <= (w - 1, h - 1))).all(2))[..., None].astype(np.float32)
    cut = along(uniform_filter1d, cut * seen, 5); seen = along(uniform_filter1d, seen, 5); cut = cut / np.maximum(seen, 1e-3)
    def mean(k): return (cut[:, k] * seen[:, k]).sum(1) / np.maximum(seen[:, k].sum(1), 1e-3), seen[:, k].mean(1)[:, 0] > .5
    mid, _ = mean(np.abs(u) <= max(1, half / 3)); (left, lo), (right, ro) = mean((u < -half - 1) & (u >= -half - 4)), mean((u > half + 1) & (u <= half + 4))
    e = .5 * (left + right) - mid; dark = e.sum(1) > 0; e /= np.linalg.norm(e, axis=1, keepdims=True) + 1e-6
    c = np.minimum(((left - mid) * e).sum(1), ((right - mid) * e).sum(1)) / np.sqrt(3)
    edge = []
    for side, base in ((-1, left), (1, right)):                # from outside inwards: a glint along the middle doesn't end the strip, a shadow beside it does
        k = np.flatnonzero((side * u >= 0) & (side * u <= half + 3)); k = k[np.argsort(np.abs(u[k]))]
        f = ((base[:, None] - cut[:, k]) * e[:, None]).sum(2); f /= np.maximum(f[:, :max(2, int(half) + 1)].max(1), 1e-3)[:, None]
        last = len(k) - 1 - (f[:, ::-1] >= LEVEL).argmax(1); nxt = np.minimum(last + 1, len(k) - 1); a, b = f[N, last], f[N, nxt]
        edge.append(last + np.clip((a - LEVEL) / np.maximum(a - b, 1e-3), 0, 1))
    shift = along(gaussian_filter1d, along(_median, np.clip(.5 * (edge[1] - edge[0]), -half, half)), 1.5); w = along(_median, edge[0] + edge[1]) + BLUR
    q = (q + shift[:, None] * nor).astype(np.float32)
    if tint is not None:                                       # what a line of the colour picture looks like comes from the picture itself
        dark[:] = True; mid = along(uniform_filter1d, take(tint, (q[:, None] + np.linspace(-.3, .3, 7)[None, :, None] * w[:, None, None] * nor[:, None]).astype(np.float32)).mean(1), 5)
    return dict(xy=q, w=w.astype(np.float32), c=np.where(dark, -c, c).astype(np.float32), rgb=mid.astype(np.float32), tint=np.full(len(q), tint is not None)), (c > CONTRAST) & lo & ro, who


def _runs(v, keep, who):
    """The stretches of lines where `keep` holds nearly everywhere, those of at least SHORT pixels, as lines of their own."""
    good = _rows(np.bincount(who))(uniform_filter1d, keep.astype(np.float32), 5) > .5; new = np.r_[True, who[1:] != who[:-1]]
    start = np.flatnonzero(good & (new | ~np.r_[False, good[:-1]])); end = np.flatnonzero(good & np.r_[new[1:] | ~good[1:], True]) + 1; k = (end - start) * STEP >= SHORT; start, end = start[k], end[k]
    take = np.concatenate([np.arange(a, b) for a, b in zip(start, end)] or [np.zeros(0, int)]); return {k: x[take] for k, x in v.items()}, np.repeat(np.arange(len(start)), end - start)


def _sort(v, who):
    """Each strip once: not the glints and the blurred edges inside a wider one, not the bright gap between two dark ones."""
    n = len(who); s = np.arange(0, n, 2); xy, w, c, tint, line = v["xy"][s], v["w"][s], v["c"][s], v["tint"][s], who[s]        # every second point is enough
    t = np.gradient(v["xy"], axis=0)[s]; t /= np.linalg.norm(t, axis=1, keepdims=True) + 1e-6; nor = np.stack([-t[:, 1], t[:, 0]], 1)
    i, j = cKDTree(xy).query_pairs(min(24., float(w.max()) + 2), output_type="ndarray").T; k = line[i] != line[j]; i, j = np.r_[i[k], j[k]], np.r_[j[k], i[k]]
    d = xy[j] - xy[i]; k = (np.abs((t[i] * t[j]).sum(1)) > .85) & (np.abs((d * t[i]).sum(1)) < 2.2); i, j = i[k], j[k]; side = (d[k] * nor[i]).sum(1); d = np.abs(side)
    longer = np.bincount(who)[line]; same = np.abs(np.log(w[i] / w[j])) < .45; thin = w[i] < .65 * w[j]
    better = np.where(tint[i] == tint[j], (longer[i] < longer[j]) | ((longer[i] == longer[j]) & (line[i] > line[j])), tint[i])   # brightness has the sharper edges
    inside = np.zeros(len(s), bool); inside[i[(thin & (d < .55 * w[j]) & ((np.abs(c[j]) > .5 * np.abs(c[i])) | tint[j])) | (same & (d < .35 * w[j]) & better)]] = True
    gap = np.zeros((2, len(s)), bool); k = (c[i] * c[j] < 0) & (np.abs(c[j]) > .8 * np.abs(c[i])) & (d < .5 * (w[i] + w[j]) + 2); gap[0, i[k & (side > 0)]] = True; gap[1, i[k & (side < 0)]] = True
    return _runs(v, np.repeat(~(inside | gap.all(0)), 2)[:n], who)


def find(img, ok, zoom=1):
    """The lines of one picture (h, w, 3 RGB) where `ok`: [dict(xy (n, 2) pixels, STEP apart, w width in px, c contrast in grey levels (negative:
    darker than both sides), rgb)]. `zoom` 2 looks for them in the picture at half its size (cameras close to the table); all are measured in the whole."""
    h, w = ok.shape; whole = img.astype(np.float32); okf = ok.astype(np.uint8); out = []; ys, xs = np.nonzero(ok.any(1))[0], np.nonzero(ok.any(0))[0]
    if not len(ys):
        return out
    colour = cv2.transform(whole, np.float32([[-1, 0, 1], [0, 0, 0], [-.5, 1, -.5]]))   # a coloured wire's lit and shaded sides are one strip there
    for full, z, least, most in ((whole, zoom, 0, 11 * zoom), (whole, 3 * zoom, 8 * zoom, 1e9), (colour, 2 * zoom, 0, 1e9)):   # wide strips (a wire right in front of a camera) in a smaller picture
        y0, y1, x0, x1 = ys[0] // z, ys[-1] // z + 1, xs[0] // z, xs[-1] // z + 1; size = (w // z, h // z)
        im = full if z == 1 else cv2.resize(full[:h // z * z, :w // z * z], size, interpolation=cv2.INTER_AREA); small = ok if z == 1 else cv2.resize(okf[:h // z * z, :w // z * z], size, interpolation=cv2.INTER_NEAREST) > 0
        for p in _points(im[y0:y1, x0:x1], small[y0:y1, x0:x1]):
            rows = [r for r in (_join(_chains(p, (y1 - y0, x1 - x0)), p) if len(p) > 5 else ()) if len(r) >= SHORT / z / 1.5 and (p[r, 4] > STRONG).mean() >= .33]
            size_of = np.array([np.abs(np.log(np.median(p[r, 5]) / np.array(SIGMAS))).argmin() for r in rows])
            for k, sigma in enumerate(SIGMAS):
                got = _measure(full, okf, [(p[r, :2] + (x0, y0) + .5) * z - .5 for r, j in zip(rows, size_of) if j == k], z * 2.2 * sigma, whole if full is colour else None)
                if got is not None:
                    v, keep, who = got; typical = np.array([np.median(x) for x in np.split(v["w"], np.cumsum(np.bincount(who))[:-1])]); out.append(_runs(v, keep & ((typical >= least) & (typical <= most))[who], who))
    if not sum(len(who) for _, who in out):
        return []
    n = np.cumsum([0] + [who[-1] + 1 if len(who) else 0 for _, who in out]); v, who = _sort({k: np.concatenate([o[0][k] for o in out]) for k in out[0][0]}, np.concatenate([o[1] + a for o, a in zip(out, n)]))
    cuts = np.cumsum(np.bincount(who))[:-1] if len(who) else []; return [dict(zip(v, x)) for x in zip(*(np.split(x, cuts) for x in v.values()))] if len(who) else []


def outline(V, F, plane):
    """The table's outline (n, 3), from the depth surface where it lies on the table's plane: its largest connected piece."""
    n, d = plane; on = np.abs(V @ n + d) < .01; q = np.floor(V[:, :2] / .01).astype(np.int32); low = q[on].min(0) - 3; q -= low; g = np.zeros(q[on].max(0) + 4, np.uint8)
    cv2.fillPoly(g, list(q[F[on[F].all(1)]][:, :, ::-1]), 1); g = cv2.morphologyEx(cv2.morphologyEx(g, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8)), cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    m, lab, stat, _ = cv2.connectedComponentsWithStats(g); p = np.argwhere(lab == 1 + stat[1:, cv2.CC_STAT_AREA].argmax()) + low
    p = cv2.convexHull(p.astype(np.float32))[:, 0].astype(float) * .01; return np.c_[p, -(p @ n[:2] + d) / n[2]]


def views(state):
    """What `find` is asked: (name, picture, where to look, zoom) of every view that sees the table. Not on the robot, nor inside an object's outline."""
    line = outline(state["V"], state["F"], state["plane"]); out = []; e = np.ones((5, 5), np.uint8)
    for name, v in [(f"{c} plate", p) for c, p in sorted(state["plate"].items())] + [(k["name"], k) for k in state["keys"]]:
        ok = v["valid"] & region(v, state["plane"], line)
        if v.get("still") is not None:
            ok &= ~v["still"]
        ok = cv2.erode(ok.astype(np.uint8), e) > 0
        for m in state["masks"].get(name, {}).values():        # with the holes in it and its rim: an object's own edges and print are no wires
            m = m["mask"] if isinstance(m, dict) else m
            if m is not None and np.any(m):
                ok &= ~(cv2.dilate(cv2.morphologyEx(np.asarray(m).astype(np.uint8), cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8)), e) > 0)
        R, t = v["T"][:3, :3], v["T"][:3, 3]; n, d = state["plane"]; far = (n @ R.T @ t - d) / min(R[2] @ n, -1e-6)   # from the camera to the table, straight ahead
        if ok.mean() > .02:
            out.append((name, v["img"], ok, 2 if v["K"][0, 0] > 1300 * far else 1))
    return out
