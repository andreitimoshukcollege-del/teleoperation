"""A thing's thin part: a screwdriver's blade, an angle bracket's foot plate.

A seed's outlines are cut to its core (the fused surface above 0.6 of its height, grown by 25 mm at most), and with that as
its box SAM says the thick part alone. Asked about a single point of the thick part it gives three masks, and the largest
holds the thin part too in nearly every picture that shows it. The depth cameras measure nothing in a strip of 4 to 9 px at
a step, so those wholes are the only witness.

find() makes one proposal for a thing: a round body on its side with one thin end (lying), else what the wholes hold beyond
the outline at one place over what the seed stands on (place), if SAM asked from there answers with the thing (back). The
fits run as without this file; build.join_thin() then takes the proposal only where the wholes agree with it.
"""
import cv2
import numpy as np
import torch
from scipy import ndimage

from . import raster, wires
from .device import DEV
from .geom import plane_basis

CELL = 0.0025       # m: half of the thinnest part looked for
FAR = 0.2           # m: a part goes no farther than this from the core: longer ones are cables or another thing's
HOLDS, TIMES = 0.8, 4.0     # a whole holds this share of the outline it was asked from, and is no more than so many times as large (the table)
EDGE_PX, LEAST_PX = 4, 40   # what lies this near to the outline is its border, not a part (SAM's grid is 5 px); fewer pixels say nothing
AGREE, VIEWS = 0.7, 3       # of the pictures that see a place, the share that has it in its whole, and how many at least
APART = 0.35        # rad: two of them look from directions this far apart, or their agreement says nothing about height
STEP = 0.003        # m: what the pictures tell apart: a part from a print on the table, two planes, two places of a face
BACK = 0.5          # share of the pictures asked back in which the thing is in the answer
MOST = 0.6          # a body lying is where so many of the pictures that see a place have it in their whole
LONG, THIN = 3, 0.6         # it is so many times as long as wide, and one end is no wider than this share of it
SLENDER = 0.6       # width by height: what is wider stands without a foot
SHARE, OVER = 0.5, 0.05     # the pictures agree on this share of all they hold beyond the outline, and on so much more than on the table
FILLS = 0.7         # of its box, or the part is no bar and no plate
HUE, DARK = 0.1, 0.08       # two colours are one: their shares of red, green and blue differ by no more; what a camera adds to black
OUT = 0.02          # m: a part goes at least this far from the core; a foot or a rim that is only wider does not
IN_LINE = 0.01      # m: a side of the part this near to the thick part's side is in line with it: three planes of place()
MOVES = 6           # so many steps are the thick part's faces moved at most
FITS, SAME = 0.7, 0.02      # how well the outlines agree with a body lying, and how much less well than with the fits' is still as well
BETTER = 0.08       # how much better they agree with a thin part than without: an outline a pixel off is worth .03 to .04 on a small thing
THICK = 0.008       # m: no thin part is thicker (how thick it is no picture says), and no thin end wider than two of it: 4 px of depth measure that


def _up(m, v):
    return (torch.nn.functional.interpolate(m[:, None], (v["h"], v["w"]), mode="bilinear", align_corners=False)[:, 0] > 0).cpu().numpy()


def _grown(m, r):
    return cv2.dilate(m.astype(np.uint8), np.ones((3, 3), np.uint8), iterations=r) > 0


def _deep(m):
    """The pixel (x, y) of m farthest from its border."""
    x0, y0, w, h = cv2.boundingRect(m.astype(np.uint8))
    y, x = np.unravel_index(np.argmax(cv2.distanceTransform(np.pad(m[y0:y0 + h, x0:x0 + w], 1).astype(np.uint8), cv2.DIST_L2, 5)), (h + 2, w + 2))
    return [float(x + x0 - 1), float(y + y0 - 1)]


def _drawn(X, v, r):
    """The pixels of the points X in v, closed, with r px round them."""
    P = X @ v["T"][:3, :3].T + v["T"][:3, 3]
    q = P[P[:, 2] > 0.05] @ v["K"].T
    x, y = np.rint(np.clip(q[:, :2] / q[:, 2:], -9, 1e5)).astype(int).T
    ok, m = (x >= 0) & (y >= 0) & (x < v["w"]) & (y < v["h"]), np.zeros((v["h"], v["w"]), bool)
    m[y[ok], x[ok]] = True
    return ndimage.binary_dilation(ndimage.binary_closing(np.pad(m, 9), iterations=3)[9:-9, 9:-9], iterations=r)


def ask(sam, v, asked, others):
    """{seed's number: (whole, its part beyond the outline, maybe empty)} in view v. asked: {number: outline}; others:
    {number: what the other things' outlines hold}."""
    ids, out = list(asked), {}
    M, _ = sam.ask(v["img"], [_deep(asked[i]) for i in ids], v)
    for k, i in enumerate(ids):
        size, best = asked[i].sum(), (-1, 0)
        for w in _up(M[3 * k:3 * k + 3], v) & np.asarray(v["valid"], bool):
            many, held = w.sum(), (w & asked[i]).sum()
            if held < HOLDS * size or many > TIMES * size:
                continue
            x0, y0, dx, dy = cv2.boundingRect((w | asked[i]).astype(np.uint8))
            c = slice(max(y0 - 9, 0), y0 + dy + 9), slice(max(x0 - 9, 0), x0 + dx + 9)
            m, x = asked[i][c], np.zeros_like(w)
            lab = cv2.connectedComponents((w[c] & ~_grown(m, EDGE_PX) & ~others[i][c]).astype(np.uint8), connectivity=4)[1]
            x[c] = np.isin(lab, lab[_grown(m, EDGE_PX + 2) & (lab > 0)])            # the pieces that lie against the outline
            x &= x.sum() >= LEAST_PX
            if (rank := (x.sum(), held / (many + size - held))) > best:
                best, out[i] = rank, (w, x)
    return out


def _from(got, X):
    """Where the pictures were taken from, seen from X."""
    return np.stack([-v["T"][:3, :3].T @ v["T"][:3, 3] for v, *_ in got]) - X


def _apart(X, got):
    """The largest angle (rad) between two pictures' looks at the points X."""
    c = _from(got, X.mean(0))
    c /= np.linalg.norm(c, axis=1, keepdims=True)
    return float(np.arccos(np.clip(c @ c.T, -1, 1)).max())


def votes_of(s, got, cell):
    """(A, B: a grid over the plane s stands on, in its plane_basis, a little more than FAR round the core; its points
    X; fn(h) -> how many pictures see each place X + h n, have it in their whole, and in its part beyond the outline)."""
    (n, d), uv = s.plane, np.stack(plane_basis(s.plane[0]))
    q = s.P[s.core] @ uv.T
    A, B = np.meshgrid(*[np.arange(a - FAR - 8 * CELL, b + FAR + 8 * CELL, cell) for a, b in zip(q.min(0), q.max(0))], indexing="ij")
    X = np.stack([A, B], -1) @ uv - d * n
    on_gpu = lambda a, t=torch.float32: torch.as_tensor(np.ascontiguousarray(a), device=DEV, dtype=t)
    P, N = on_gpu(X.reshape(-1, 3)), on_gpu(n)
    seen = [(on_gpu(v["T"]), v["K"], v["w"], v["h"], on_gpu(np.stack([~hides, w & ~hides, x & ~hides]), torch.bool).reshape(3, -1)) for v, w, x, hides in got]

    def votes(h):
        sums = torch.zeros((3, len(P)), dtype=torch.int32, device=DEV)
        for T, K, W, H, m in seen:
            p = (P + float(h) * N) @ T[:3, :3].T + T[:3, 3]
            z = p[:, 2].clamp(min=1e-6)
            x, y = (p[:, 0] / z * K[0, 0] + K[0, 2]).round().clamp(-9, 1e5).long(), (p[:, 1] / z * K[1, 1] + K[1, 2]).round().clamp(-9, 1e5).long()
            ok = (p[:, 2] > 0.05) & (x >= 0) & (y >= 0) & (x < W) & (y < H)
            sums += m[:, torch.where(ok, y * W + x, 0)] & ok
        return sums.cpu().numpy().reshape((3,) + A.shape)
    return A, B, X, votes


def trimmed(got):
    """got without the outermost pixel of each whole and part: SAM draws them that much too wide."""
    return [(v, *[m & ~_grown(~(w | hides), 1) for m in (w, x)], hides) for v, w, x, hides in got]


def lying(s, got, say):
    """(V, F) of a round body with a thin end that lies on what s stands on, both parts on one axis, from the outline that
    the wholes agree on at the height of that axis; None where they agree on no such outline, or what was measured of s is
    not as high as the body is wide, to 2 STEP. got: trimmed; say: what was found, for the log."""
    (n, d), uv = s.plane, np.stack(plane_basis(s.plane[0]))
    A, B, X, votes = votes_of(s, got, CELL / 2)
    own, AB, r = s.footprint_fn(0.0, core=True)(X), np.stack([A, B], -1), s.height / 2
    for _ in range(3):
        sees, yes, _part = votes(r)
        lab, k = ndimage.label((sees >= VIEWS) & (yes > MOST * sees))
        many = np.bincount(lab[own], minlength=k + 1)[1:]
        if not many.any():
            return None
        p = AB[lab == 1 + np.argmax(many)]
        if min((p.min(0) - AB[0, 0]).min(), (AB[-1, -1] - p.max(0)).min()) < 8 * CELL:      # it goes on: a cable
            return None
        axis = np.linalg.svd(p - (c := p.mean(0)), full_matrices=False)[2][0]
        side = np.array([-axis[1], axis[0]])
        t, w = (p - c) @ axis, (p - c) @ side
        at = np.arange(t.min(), t.max() + 2 * CELL, 2 * CELL)
        k = np.clip(np.digitize(t, at) - 1, 0, len(at) - 2)
        at, many = at[:-1] + CELL, np.bincount(k, minlength=len(at) - 1)
        mid = np.bincount(k, w, minlength=len(at)) / np.maximum(many, 1)
        line = np.polyfit(at, mid, 1, w=np.sqrt(many))
        bent = np.abs(mid - np.polyval(line, at)).max()
        axis, c = (axis + line[0] * side) / np.hypot(1, line[0]), c + line[1] * side
        side = np.array([-axis[1], axis[0]])
        wide = ndimage.median_filter(many * CELL / 8, 3, mode="nearest")
        full = np.percentile(wide, 90)
        # on that plane a round body's outline is wider and longer, the lower a picture looks across it or along it
        up, across, along = np.abs(_from(got, c @ uv - d * n) @ np.stack([n, side @ uv, axis @ uv], 1)).T
        r = float(full * np.quantile(up / np.hypot(up, across), MOST)) / 2
        if abs(2 * r - s.height) > 6 * STEP:       # no hope: most things end here
            break
    ends = [np.median(e) for e in (wide[:max(len(wide) // 5, 1)], wide[-max(len(wide) // 5, 1):])]
    say.append(f"{2000 * r:.0f} x {np.ptp(t) * 1000:.0f} mm, ends {ends[0] * 1000:.0f} and {ends[1] * 1000:.0f}, measured height {s.height * 1000:.0f}")
    if bent > r or abs(2 * r - s.height) > 2 * STEP or np.ptp(t) < LONG * 2 * r or min(ends) > min(THIN * full, 2 * THICK):
        return None
    rad = np.minimum(wide[np.r_[0, :len(wide), -1]] / full, 1) * s.height / 2           # its height is measured best
    longer = rad * np.quantile(along / up, 1 - MOST)
    x = np.maximum.accumulate(np.clip(np.r_[t.min(), at, t.max()], t.min() + longer[0], t.max() - longer[-1]) + 1e-5 * np.arange(len(rad)))
    return wires.tube((c + x[:, None] * axis) @ uv + (s.height / 2 - d) * n, rad[:, None, None], 24)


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
        n, yes = n + 1, yes + (like(part, thing, 0.5, 2.0) and not like(part, table, 0.25, 1.25))
    return n >= VIEWS and yes >= AGREE * n


def place(s, got, slim, taken, say):
    """(points of the part on its plane, its height) or None. got: [(view, whole, part, what hides it)], slim: the same
    trimmed; taken: points -> where another thing stands; say: what was found, for the log."""
    n = s.plane[0]
    A, _, X0, votes = votes_of(s, slim, CELL)
    own = s.footprint_fn(0.005, core=True)(X0)
    far = ndimage.distance_transform_edt(~own) * CELL
    free = (far > 0) & ~taken(X0)
    best = -1, 0, None
    for h in np.arange(0, s.height + STEP / 2, STEP):
        sees, yes, part = votes(h) * free
        lab = ndimage.label((part >= 1) & (yes >= VIEWS) & (yes >= AGREE * sees))[0]
        on = np.isin(lab, lab[(far < 5 * CELL) & (lab > 0)])            # only what goes on from the thing
        say.append(round(float((part * on).sum() / max(part.sum(), 1)), 2))
        best = max(best, (say[-1], h, on), key=lambda b: b[0])
    score, h, on = best
    if h > s.height - 2 * STEP or score < SHARE or not on.any() or not OUT <= far[on].max() <= FAR:
        return None                                     # as high as the thing itself is no thin part of it
    if score < say[0] + OVER:           # as good on the table, where a print and a shadow agree too
        its = s.core_width <= SLENDER * s.height and of_it(s, got)
        say.append(f"{s.core_width * 1000:.0f} wide, {s.height * 1000:.0f} high, {'its own' if its else 'not surely its own'}")
        h = max(h, STEP) if its else 0.0
    return (X0[on] + h * n, float(h)) if h >= STEP else None


def back(sam, X, got):
    """Of the pictures that show the part at the points X: how many, asked from it, answer with the thing too."""
    yes = n = 0
    for v, w, x, hides in got:
        if (m := _drawn(X, v, 0) & x).sum() < LEAST_PX / 2:
            continue
        n += 1
        M = _up(sam.ask(v["img"], [_deep(m)], v)[0], v) & np.asarray(v["valid"], bool)
        t = w & ~x
        yes += any((a & t).sum() >= HOLDS * t.sum() and a.sum() <= 1.5 * w.sum() for a in M)
    return yes, n


def solid(s, X, got, base):
    """((V, F), a) of the thin part whose places on its plane are X: a box round them, on into the core along a, as thick as
    it is wide, but no thicker than THICK, nor through the table. None where they fill no box. base: the thick part's (n, 3)."""
    n, d = s.plane
    uv = np.stack(plane_basis(n))
    h, q = float(np.median(X @ n + d)), X @ uv.T
    a = np.deg2rad(cv2.minAreaRect((q * 1000).astype(np.float32))[2])
    A = np.array([[np.cos(a), np.sin(a)], [-np.sin(a), np.cos(a)]])
    ends = np.zeros((2, 2))
    for e, t in zip(ends, (q @ A.T).T):         # as far as at least half of its breadth goes on
        many, at = np.histogram(t, np.arange(t.min() - CELL / 2, t.max() + CELL, CELL))
        e[:] = at[np.nonzero(many >= np.median(many) / 2)[0][[0, -1]] + [0, 1]]
    # the lower a picture looks along a side, the farther the part's own thickness reaches beyond it on that plane
    look = _from(got, X.mean(0))
    more = np.quantile(np.abs(look @ (A @ uv).T) / np.maximum(look @ n, 1e-3)[:, None], 1 - AGREE, axis=0) * THICK / 2
    ends += np.minimum(more, np.ptp(ends, 1) / 4)[:, None] * [1, -1]
    if len(q) * CELL ** 2 < FILLS * (size := np.ptp(ends, 1)).prod():
        return None
    core = A @ np.median(s.P[s.core] @ uv.T, 0)
    to = core - ends.mean(1)
    k = int(np.argmax(np.abs(to) / size))
    side = base @ uv.T @ A[1 - k]
    for e, w in enumerate((side.min(), side.max())):    # a side in line with the thick part's is one with it, which depth measured
        ends[1 - k, e] = w if abs(ends[1 - k, e] - w) < IN_LINE else ends[1 - k, e]
    ends[k] = min(ends[k, 0], core[k]), max(ends[k, 1], core[k])        # it goes on into the core
    half = min(size.min(), THICK) / 2
    low = h - half if h - half >= STEP else 0.0
    ring = np.stack([ends[0][[0, 1, 1, 0]], ends[1][[0, 0, 1, 1]]], 1) @ A @ uv - d * n
    F = [[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7]] + [f for i, j in ((0, 1), (1, 2), (2, 3), (3, 0)) for f in ([i, j, j + 4], [i, j + 4, i + 4])]
    return (np.concatenate([ring + low * n, ring + (h + half) * n]), np.array(F)), A[k] @ uv


def slid(base, a, part, got):
    """The vertices of base with its two faces across a moved in or out along a to where base and part together foretell the
    wholes best: a plate's back is seen by no depth camera."""
    (V, F), got = base, trimmed(got)
    t = V @ a
    lo, hi = t.min(), t.max()

    def moved(x, y):
        return V + ((t - lo) * ((hi + y - lo - x) / (hi - lo)) + lo + x - t)[:, None] * a

    def score(x, y):
        mesh = np.concatenate([moved(x, y), part[0]]), np.concatenate([F, part[1] + len(V)])
        return agree(mesh, got, np.mean) if hi + y - lo - x >= STEP else -1.0
    best = score(0.0, 0.0), 0.0, 0.0
    for _ in range(MOVES):
        steps = [(best[1] + i * STEP, best[2] + j * STEP) for i, j in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, -1))]
        new = max((score(*at), *at) for at in steps)
        if new[0] <= best[0] + 1e-3:
            break
        best = new
    return moved(*best[1:]), best


def onto(X, es, got):
    """The mask entries es with the part at X added, as the wholes show it: for the paint."""
    wholes = {v["name"]: w & ~hides for v, w, _, hides in got}
    for e in es:
        if (w := wholes.get(e["view"]["name"])) is not None and e["ok"]:
            add = w & _drawn(X, e["view"], EDGE_PX)
            e.update(mask=e["mask"] | add, **{k: e[k] | add for k in ("sharp", "fine") if e.get(k) is not None})


def find(seeds, masks, views, sam, others, taken, log=print):
    """[(seed, the points of its thin part or None, else the round body it is, [(view, whole, part, what hides it)])] of the
    seeds that have either. others(seed, view) -> what hides it there; taken(seed, points) -> where another thing stands."""
    got = {s.id: [] for s in seeds}
    for v in views:
        if not (ms := {s.id: e["mask"] for s in seeds for e in masks.get(s.id, []) if e["view"] is v and e["ok"] and e["mask"].sum() >= LEAST_PX}):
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
        slim, say, X = trimmed(g), [], None
        body = lying(s, slim, say)
        fits = agree(body, g) if body else 0.0
        text = f"    object_{s.id}: {len(beyond)} of {len(g)} pictures go on beyond its outline; on one axis {say or 'none'}, agreement {fits:.3f}"
        if fits < FITS:
            body, say = None, []
            p = place(s, beyond, [e for e in slim if e[2].any()], lambda X: taken(s, X), say)
            text += f"; agreement by height {say}"
            if p is not None:
                (X, h), wide = p, _apart(p[0], beyond)
                yes, n = back(sam, X, beyond)
                text += f"; at {h * 1000:.0f} mm {len(X) * CELL ** 2 * 1e4:.1f} cm2, {yes} of {n} answer with the thing, {wide:.2f} rad"
                X = X if n >= 2 and yes >= BACK * n and wide >= APART else None
        log(f"{text}: {'a round body lying' if body else 'no part' if X is None else 'a thin part'}")
        if X is not None or body:
            out.append((s, X, body, g))
    return out


def extend(s, X):
    """Add the cells of the points X (n, 3) to seed s's footprint and to its core's."""
    u, v = plane_basis(s.plane[0])
    ij = np.unique(np.floor(np.stack([X @ u, X @ v], -1) / s.grid).astype(int), axis=0)
    (cells, i0), core = s.cells, s.core_cells
    lo, hi = np.minimum(i0, ij.min(0) - 2), np.maximum(np.array(cells.shape) + i0, ij.max(0) + 3)
    pad, new = np.stack([i0 - lo, hi - i0 - cells.shape], 1), np.zeros(hi - lo, bool)
    new[tuple((ij - lo).T)] = True
    new |= ndimage.binary_closing(new)
    s.cells, s.core_cells = (np.pad(cells, pad) | new, lo), np.pad(core, pad) | new
