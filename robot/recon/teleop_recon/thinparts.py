"""A thing's thin part: a screwdriver's blade, an angle bracket's foot plate.

A seed's outlines are cut to its core, the part of the fused surface above 0.6 of its height, grown by 25 mm at most. What
is thinner and goes on farther never comes back, whatever SAM says; and with that core as its box SAM says the thick part
alone. Asked about a single point of the thick part, it gives three masks (part, larger part, whole), and the whole holds
the thin one in nearly every picture that shows it.

find() collects what those wholes hold beyond a seed's outline and lays it on planes over what the seed stands on. It is
taken where enough pictures agree on one place, at a height that is not the table's: what is printed or falls on the table
as a shadow agrees at 0. Then SAM is asked back, from the new part: the thing must be in that answer too, or it is another
thing that touches. extend() adds the place to the seed's footprint; box, prism and table test hold the whole thing then.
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
SLICE, SIDES = 0.005, 24
MOST_PX = 6         # a picture is moved by, at most
WIDE = 0.014        # m: what is wider and over LEDGE of the thing's height is the rest of the thick part, which its core missed
LEDGE = 0.2
RAISED = 0.15       # this share of a part has the depth cameras' surface over LOW, where the heights agree too little to tell
SHARE, OVER = 0.5, 0.05     # the pictures agree on this share of all they hold beyond the outline, and on so much more than on the table
FILLS = 0.7         # of its box, or the part is no bar and no plate
INTO = 0.03         # m: so far a part goes on towards the core, at most
THICK = 0.008       # m: no thin part is thicker; how thick it is no picture says


def _up(m, v):
    return (torch.nn.functional.interpolate(m[:, None], (v["h"], v["w"]), mode="bilinear", align_corners=False)[:, 0] > 0).cpu().numpy()


def _deep(m):
    """The pixel (x, y) of m farthest from its border."""
    y, x = np.unravel_index(np.argmax(ndimage.distance_transform_edt(m)), m.shape)
    return [float(x), float(y)]


def _touching(x, m):
    """The pieces of x that lie against m."""
    lab, n = ndimage.label(x)
    at = np.unique(lab[ndimage.binary_dilation(m, iterations=EDGE_PX + 2) & x])
    return np.isin(lab, at[at > 0])


def ask(sam, v, asked, others):
    """{seed's number: (whole, its part beyond the outline)} in view v. asked: {number: outline}; others: {number: what the
    other things' outlines hold}."""
    ids, out = list(asked), {}
    M, _ = sam.ask(v["img"], [_deep(asked[i]) for i in ids], v)
    for k, i in enumerate(ids):
        m, best = asked[i], None
        for w in _up(M[3 * k:3 * k + 3], v):
            w = w & np.asarray(v["valid"], bool)
            if (w & m).sum() < HOLDS * m.sum() or w.sum() > TIMES * m.sum():
                continue
            x = _touching(w & ~ndimage.binary_dilation(m, iterations=EDGE_PX) & ~others[i], m)
            if x.sum() >= LEAST_PX and (best is None or x.sum() > best[1].sum()):
                best = w, x
        if best:
            out[i] = best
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


def _moved(m, dx, dy):
    """The picture m moved by whole pixels, nothing where it came from outside."""
    out = np.zeros_like(m)
    h, w = m.shape
    out[max(dy, 0):h + min(dy, 0), max(dx, 0):w + min(dx, 0)] = m[max(-dy, 0):h + min(-dy, 0), max(-dx, 0):w + min(-dx, 0)]
    return out


def settled(mesh, got):
    """got with each picture moved to where the outline of mesh fits its whole best: the arm's pictures are 2-3 mm off
    sideways, each its own way, and what is common to all of them stays as it was."""
    at = []
    for v, w, x, hides in got:
        m = (raster.render(np.asarray(mesh[0], np.float32), mesh[1], v["T"], v["K"], v["w"], v["h"])[1][0] >= 0).cpu().numpy()
        y, x_ = np.nonzero(m | w)
        c = tuple(slice(max(a.min() - MOST_PX, 0), a.max() + MOST_PX + 1) for a in (y, x_))
        best = max(((m[c] & ~hides[c] & (q := _moved(w[c], dx, dy))).sum() / max(((m[c] & ~_moved(hides[c], dx, dy)) | q).sum(), 1), -abs(dx) - abs(dy), dx, dy)
                   for dx in range(-MOST_PX, MOST_PX + 1) for dy in range(-MOST_PX, MOST_PX + 1))
        at.append(best[2:])
    return [(v, _moved(w, *d), _moved(x, *d), _moved(hides, *d)) for (v, w, x, hides), d in zip(got, at)], at


def lying(s, X, got, rounds=1, thinner=0):
    got = [(v, ndimage.binary_erosion(w | hides, iterations=thinner) & w if thinner else w, x, hides) for v, w, x, hides in got]
    m = _lying(s, X, got)
    for _ in range(rounds if m else 0):
        moved, at = settled(m, got)
        m = _lying(s, X, moved) or m
    return m


def _lying(s, X, got):
    """(V, F) of a round body that lies on what s stands on, its thick and its thin part on one axis, from the outline that
    the wholes agree on at the height of that axis; None where what was measured of s is not as high as such a body is wide."""
    (n, d), (u, v_) = s.plane, plane_basis(s.plane[0])
    P = np.concatenate([s.P[s.core], X])
    q = np.stack([P @ u, P @ v_], 1)
    lo, hi = q.min(0) - 0.03, q.max(0) + 0.03
    A, B = np.meshgrid(*[np.arange(a, b, CELL / 2) for a, b in zip(lo, hi)], indexing="ij")
    X0 = A[..., None] * u + B[..., None] * v_ - d * n
    votes = votes_of(X0, np.ones(A.shape, bool), n, got)
    r = s.height / 2
    for _ in range(3):
        sees, yes, _part = votes(r)
        on = (sees >= VIEWS) & (yes >= AGREE * sees)
        lab, k = ndimage.label(on)
        if not k:
            return None
        on = lab == 1 + np.argmax(np.bincount(lab.ravel())[1:])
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
        r = float(np.percentile(wide, 90)) / 2
    axis /= np.linalg.norm(axis)
    if abs(2 * r - s.height) > ROUND or np.ptp(t) < 3 * 2 * r:
        return None
    a = np.arange(SIDES) * 2 * np.pi / SIDES
    ax, side = axis[0] * u + axis[1] * v_, -axis[1] * u + axis[0] * v_
    o = c[0] * u + c[1] * v_ + (r - d) * n
    x = np.concatenate([[t.min()], at[:-1] + SLICE / 2, [t.max()]])
    x[1:-1] = np.clip(x[1:-1], t.min() + 1e-4, t.max() - 1e-4)
    rad = np.minimum(np.concatenate([wide[:1], wide, wide[-1:]]) / 2, r)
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


def agree(mesh, got):
    """Mean over the pictures of the overlap (IoU) of a mesh's outline with the whole."""
    out = []
    for v, w, _, hides in got:
        m = (raster.render(np.asarray(mesh[0], np.float32), mesh[1], v["T"], v["K"], v["w"], v["h"])[1][0] >= 0).cpu().numpy() & ~hides
        w = w & ~hides
        out.append((m & w).sum() / max((m | w).sum(), 1))
    return float(np.mean(out))


def place(s, got, taken=None, say=None):
    """(points of the part on its plane, its height, the share of what the pictures hold that they agree on) or None. got:
    [(view, whole, part, what hides it)]; taken: points -> where another thing stands."""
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
    votes = votes_of(X0, free, n, got)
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
        if say:
            say([f"measured over {raised:.2f} of it"])
        if raised < RAISED:
            return None
    if h < LOW or score < SHARE or on.sum() * CELL ** 2 < LEAST_M2:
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


def solid(s, X):
    """(V, F) of the thin part whose places on its plane are X: a box round them, or their own outline upright where a box
    would hold too much else; on to the core, and as thick as it is wide, but no thicker than THICK, nor through the table."""
    n, d = s.plane
    u, v = plane_basis(n)
    h = float(np.median(X @ n + d))
    q = np.stack([X @ u, X @ v], 1)
    (c, size, deg) = cv2.minAreaRect((q * 1000).astype(np.float32))
    c, size = np.array(c) / 1000, np.array(size) / 1000 + CELL
    a = np.deg2rad(deg)
    A = np.array([[np.cos(a), np.sin(a)], [-np.sin(a), np.cos(a)]])
    core = np.stack([s.P[s.core] @ u, s.P[s.core] @ v], 1)
    if len(q) * CELL ** 2 >= FILLS * size.prod():
        to = (np.median(core, 0) - c) @ A.T
        k = int(np.argmax(np.abs(to) / size))           # the side that looks at the core goes on into it
        lo, hi = -size / 2, size / 2
        reach = max(0.0, min(abs(to[k]) - size[k] / 2, INTO))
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
    """[(seed, points of what its core missed, of its thin part, [(view, whole, part, what hides it)])]. others(seed, view) -> what hides it there."""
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
        if len(g) < VIEWS:
            continue
        say = []
        p = place(s, g, lambda X: taken(s, X), say.extend)
        text = f"    object_{s.id}: {len(g)} pictures go on beyond its outline, agreement by height {say}"
        if p is None:
            log(text + ": no part")
            continue
        X, h, score = p
        yes, n = back(sam, X, g)
        text += f"; at {h * 1000:.0f} mm {len(X) * CELL ** 2 * 1e4:.1f} cm2, {yes} of {n} answer with the thing, {_apart(X, g):.2f} rad"
        if n < 2 or yes < BACK * n or _apart(X, g) < APART:
            log(text + ": no part")
            continue
        log(text + ": taken")
        out.append((s, *divide(s, X, h), g))
    return out


def divide(s, X, h):
    """X as (what is the thick part's own, the thin part), each None where there is none."""
    n, d = s.plane
    u, v = plane_basis(n)
    ij = np.rint(np.stack([X @ u, X @ v], 1) / CELL).astype(int)
    ij -= ij.min(0) - 6
    g = np.zeros(ij.max(0) + 7, bool)
    g[tuple(ij.T)] = True
    a = np.arange(-9, 10)
    disc = np.hypot(*np.meshgrid(a, a)) * CELL <= WIDE / 2
    wide = ndimage.binary_opening(g, disc) if h > LEDGE * s.height else g & False
    lab, k = ndimage.label(g & ~wide)
    size = np.bincount(lab.ravel())[1:]
    thin = lab == 1 + np.argmax(size) if k else g & False
    return [X[m[tuple(ij.T)]] if m.sum() * CELL ** 2 >= LEAST_M2 else None for m in (wide, thin)]


def thick(es, thin, got):
    """The mask entries es as the wholes show the thing without its thin part."""
    wholes = {v["name"]: w & ~hides for v, w, _, hides in got}
    for e in es:
        w, old = wholes.get(e["view"]["name"]), e["mask"]
        if w is None or not e["ok"]:
            continue
        if thin is not None:
            w = w & ~_drawn(thin, e["view"], 3)
        lab, k = ndimage.label(ndimage.binary_opening(w, iterations=2))
        if k:
            m = lab == 1 + np.argmax(np.bincount(lab[old & (lab > 0)], minlength=k + 1)[1:])
            if (m & old).sum() >= BACK * old.sum():
                e.update(mask=m, raw=m, area=float(m.sum()))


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
