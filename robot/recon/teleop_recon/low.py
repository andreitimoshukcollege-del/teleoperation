"""Low things: a plate, a thin book, a bar of chocolate, a flat tin.

The height map (objects.clusters) takes nothing under 2 cm that is not large: the depth alone can't tell such a thing from
the table, which is measured 2 to 5 mm too high beside things and is bent by as much. Here the depth says where to look
and the pictures say what is there:

- bumps() are the places that stand over the ground right around them, not over the plane of the whole table. No things by
  themselves: a shadow of the depth, a cable and a thin book all make one;
- SAM is asked at them, and an outline is a thing when the measured surface steps down along it, nearly all round. A print
  on the table has an outline and no step; a fault of the depth has a step and no outline.
"""
import cv2
import numpy as np
import torch
from scipy import ndimage

from . import divide, objects as ob, sharp
from .geom import plane_basis

GROUND_M, GROUND_Q = 0.15, 30     # the ground around a place: this percentile of the heights within this of it, of those
GROUND_TOP = 0.015                # ... below this: a thing may take up two thirds of them
STEP_M = 0.004        # what stands out, and the step along an outline: the bare table's own waves are 3 to 4 mm at most
IN, OUT = (0.005, 0.010, 0.015), (0.010, 0.015, 0.020)    # the step is from here inside the outline to here outside: the
                                  # fused surface rounds an edge off over two of its voxels
WIDE = 2 * IN[1]      # the narrowest outline along which a step can be measured: two of the three places inside either edge
                      # lie in it. On the cells an outline reads up to 1.5 cm wider than the thing, so a letter's stroke of
                      # 1.3 cm passes, and so would a cable: narrower than ob.FLAT_WIDTH, a thing is no longer than GROUND_M,
                      # so that all of it is within one ground
ROUND, SEEN = 0.75, 0.5           # it is there along this share of the outline that is measured, which is this share of it
CUT_PX = 4            # an outline this near to what the picture does not show (the robot, its edge) ends there, not the thing
MAYBE = 0.5           # ... and along this share of the first, coarse outline, to look closer
SAME = 0.7            # two pictures show the same thing: their outlines on the table overlap by this (IoU)
OTHERS = 0.2          # no more than this share of it lies under a thing that is known
FEW = 6               # points asked for a bump


def heights(P, plane, grid=ob.GRID):
    """(median height of each cell's points over the ground around it (nan: none), the first cell's index)."""
    n, d = plane
    ij, h = np.floor(P @ np.stack(plane_basis(n), 1) / grid).astype(int), P @ n + d
    i0 = ij.min(0) - 2
    ij -= i0
    shape = tuple(ij.max(0) + 3)
    key = ij[:, 0] * shape[1] + ij[:, 1]
    o = np.lexsort((h, key))
    at = np.flatnonzero(np.r_[True, np.diff(key[o]) > 0])
    hm = np.full(shape, np.nan)
    hm.flat[key[o][at]] = h[o][(at + np.r_[at[1:], len(o)] - 1) // 2]
    k, r = 4, int(round(GROUND_M / grid / 2))           # every fourth cell's ground, from every second one
    low = np.where(hm < GROUND_TOP, hm, np.nan)[::2, ::2]
    g = np.zeros((shape[0] // k + 2, shape[1] // k + 2))
    for i, j in np.ndindex(g.shape):
        a = low[max(0, 2 * i - r):2 * i + r + 1, max(0, 2 * j - r):2 * j + r + 1]
        a = a[np.isfinite(a)]
        g[i, j] = np.percentile(a, GROUND_Q) if len(a) > 50 else 0.0
    return hm - ndimage.zoom(g, k, order=1, grid_mode=True, mode="nearest")[:shape[0], :shape[1]], i0


def bumps(rise, i0, seeds):
    """[cells] of the places that stand out and are in no seed."""
    out = np.nan_to_num(rise, nan=-1.0) > STEP_M
    for s in seeds:
        out &= ~_on(s.cells, rise.shape, i0, 2)
    lab, k = ndimage.label(ndimage.binary_closing(np.pad(ndimage.binary_opening(out), 2))[2:-2, 2:-2])
    return [lab == i for i in range(1, k + 1) if (lab == i).sum() * ob.GRID ** 2 >= ob.MIN_AREA]


def _on(cells, shape, i0, grow=0):
    """A seed's cells (mask, its first cell) on the grid that starts at i0, grown by so many."""
    out = np.zeros(shape, bool)
    a = np.argwhere(cells[0]) + cells[1] - i0
    a = a[((a >= 0) & (a < shape)).all(1)]
    out[a[:, 0], a[:, 1]] = True
    return ndimage.binary_dilation(out, iterations=grow) if grow else out


def width(cells, grid=ob.GRID):
    """Of the widest place of some cells (m): of a letter its stroke, not its reach."""
    return 2 * float(ndimage.distance_transform_edt(np.pad(cells, 1)).max()) * grid


def reach(cells, grid=ob.GRID):
    """The longer side of the smallest rectangle around some cells (m)."""
    return max(cv2.minAreaRect(np.argwhere(cells).astype(np.float32))[1], default=0.0) * grid


def rims(v, mask, plane, at):
    """(where the outline of a picture's mask (h, w) lies on the table if it is a thing's foot, and if it is the edge of its
    top at the height at: 2 x (n, 2) m, the same pixel in the same row; (n,) whether the thing ends there); or None. Which of
    the two it is differs along it: the foot on the camera's side of a box, the top's edge on its far side, and all round on
    a plate."""
    c = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]
    c = max(c, key=cv2.contourArea)[:, 0].astype(float) if c else np.zeros((0, 2))
    if len(c) < 12:
        return None
    n, d = plane
    R, t = v["T"][:3, :3], v["T"][:3, 3]
    C, D = -R.T @ t, np.column_stack([(c - v["K"][:2, 2]) / np.diag(v["K"])[:2], np.ones(len(c))]) @ R
    far = np.array([[0.0], [at]]) - C @ n - d
    far = far / np.minimum(D @ n, -1e-6)
    if far.max() > 5:
        return None
    dark = np.pad(~np.asarray(v["valid"], bool), 1, constant_values=True).astype(np.uint8)
    dark = cv2.dilate(dark, np.ones((2 * CUT_PX + 1,) * 2))
    return (C + far[..., None] * D) @ np.stack(plane_basis(n), 1), dark[tuple(c[:, ::-1].astype(int).T + 1)] == 0


def steps(two, ends, rise, i0, grid=ob.GRID):
    """(the cells inside the outline, the share of it with a step down by STEP_M from inside to outside, of what is measured
    along it, and that as a share of all of it), where the thing ends at it. two, ends: rims()."""
    c = two[1]
    s = np.r_[0, np.cumsum(np.linalg.norm(np.roll(c, -1, 0) - c, axis=1))]
    at, drop, line = np.arange(0, s[-1], grid), [], []
    for c in two:
        p = np.stack([np.interp(at, s, np.r_[c[:, k], c[0, k]]) for k in (0, 1)], 1)
        t = np.roll(p, -2, 0) - np.roll(p, 2, 0)
        out = np.stack([t[:, 1], -t[:, 0]], 1) / np.maximum(np.linalg.norm(t, axis=1), 1e-9)[:, None]
        q = np.roll(p, -1, 0)
        out *= np.sign((p[:, 0] * q[:, 1] - p[:, 1] * q[:, 0]).sum())       # an outline that runs the other way round

        def side(by):
            ij = np.floor((p + by * out) / grid).astype(int) - i0
            ok = ((ij >= 0) & (ij < rise.shape)).all(1)
            return np.where(ok, rise[tuple(np.where(ok[:, None], ij, 0).T)], np.nan)
        a, b = (np.sort([side(k * x) for x in r], 0)[1] for k, r in ((-1, IN), (1, OUT)))     # nan sorts last: two of three
        drop.append(np.nan_to_num(a - b, nan=-1.0))
        line.append(p)
    p, drop = np.where((drop[0] > drop[1])[:, None], *line), np.max(drop, 0)
    big = np.zeros(np.array(rise.shape) * 4, np.uint8)
    cv2.fillPoly(big, [np.round(((p / grid - i0) * 4 - 0.5)[:, ::-1]).astype(np.int32)], 1)
    cells = cv2.resize(big.astype(np.float32), rise.shape[::-1], interpolation=cv2.INTER_AREA) > 0.5
    ends = np.interp(at, s, np.r_[ends, ends[0]]) > 0.5
    seen = (drop > -1) & ends
    return (cells, float((drop > STEP_M)[seen].mean()) if seen.any() else 0.0,
            float(min(ends.mean(), seen.sum() / max(ends.sum(), 1))))


def find(P, plane, seeds, views, sam, log=print, grid=ob.GRID):
    """[(Seed, [(view, its outline there (h, w) bool, SAM's score)])] of the low things on the plane that are in no seed.
    P (n, 3): the fused surface; views: the fixed cameras' pictures."""
    rise, i0 = heights(P, plane, grid)
    todo = bumps(rise, i0, seeds)
    axes, (n, d) = np.stack(plane_basis(plane[0]), 1), plane
    h = P @ n + d
    of = np.floor(P @ axes / grid).astype(int) - i0
    known = np.any([np.zeros(rise.shape, bool)] + [_on(s.cells, rise.shape, i0) for s in seeds], 0)
    got = []

    def stands(v, mask, at, least):
        """The cells of an outline that is a low thing's, or None."""
        two = rims(v, mask, plane, at)
        if two is None:
            return None
        cells, step, seen = steps(*two, rise, i0, grid)
        wide = width(cells, grid)
        on = float((cells & known).sum() / max(cells.sum(), 1))
        whole = wide >= ob.FLAT_WIDTH or wide >= WIDE and reach(cells, grid) <= GROUND_M
        good = whole and on <= OTHERS and step >= least and seen >= SEEN
        if step > MAYBE:
            log(f"    {v['name']}: an outline of {cells.sum() * grid * grid * 1e4:.0f} cm2, {wide * 100:.1f} cm wide, at "
                f"{np.round((np.argwhere(cells).mean(0) + i0) * grid, 3).tolist()}: a step along {step:.2f} of it, {seen:.2f} of "
                f"it measured, {on:.2f} on known things: {('look closer' if least < ROUND else 'low thing') if good else 'none'}")
        return cells if good else None

    all_cells = ((np.indices(rise.shape).reshape(2, -1).T + i0 + 0.5) * grid) @ axes.T - d * n
    shows = [_seen(v, all_cells)[1].reshape(rise.shape) for v in views] if todo else []
    for e, v in enumerate(views if todo else ()):
        pts, top = [], []
        for b in todo:
            X = P[b[of[:, 0], of[:, 1]]]
            px, ok = _seen(v, X)
            if ok.sum() >= 10:
                pts += sharp._spread(px[ok], FEW)
                top += [float(np.percentile(X @ n + d, 80))] * (len(pts) - len(top))
        if not pts:
            continue
        m, score = sam.ask(v["img"], np.array(pts), v)
        flat = (torch.nn.functional.avg_pool2d(m[:, None], 2)[:, 0] > 0).flatten(1).cpu().numpy()
        for k in divide.distinct(flat, score):
            mask = divide.outline(dict(v=v, box=(0, 0, v["w"], v["h"])), [m[k]])
            if stands(v, mask, top[k // 3], MAYBE) is None:
                continue
            box = sharp._box(np.argwhere(mask)[:, ::-1], v["w"], v["h"])
            fine = sharp.refine(sam, v, dict(mask=mask, ok=True, box=box))      # the first one is good to 5 px: 7 mm there
            mask = mask if fine is None else fine
            cells = stands(v, mask, top[k // 3], ROUND)
            if cells is not None:
                got.append((cells, [(v, mask, float(score[k]))], e))
    slim = lambda g: width(g[0], grid) < ob.FLAT_WIDTH      # these come last: they take nothing from a wider thing
    single = sorted(got, key=slim)
    got = single[:]
    for i, (a, x, e) in enumerate(single):      # the same thing in the other picture: what neither of them denies
        for b, y, f in single[i + 1:]:
            if e != f and (a & b).sum() >= max(SAME * ((a | b) & shows[e] & shows[f]).sum(), 1):
                got.append(((a | b) & (a | ~shows[e]) & (b | ~shows[f]), x + y, -1))
                break
    out = []
    for g in sorted(got, key=lambda g: (slim(g), -len(g[1]), -sum(q for _, _, q in g[1]))):
        cells, shown, _ = g
        if (cells & known).sum() > OTHERS * cells.sum():
            continue
        known |= cells
        on = ndimage.binary_dilation(cells)[of[:, 0], of[:, 1]] & (abs(h) < 0.05)
        s = ob.Seed(len(seeds) + len(out), P[on], (cells, i0), plane, grid)
        s.low, s.slim = True, slim(g)
        log(f"    object {s.id} is low: {cells.sum() * grid * grid * 1e4:.0f} cm2, {s.height * 1000:.0f} mm high, at "
            f"{np.round(s.centre, 3).tolist()}, in {len(shown)} of the fixed cameras' pictures")
        out.append((s, shown))
    return out


def _seen(v, X):
    """(the points' pixels, which of them the picture shows: not the robot's, and nothing in front)."""
    Xc = X @ v["T"][:3, :3].T + v["T"][:3, 3]
    px = Xc[:, :2] / np.maximum(Xc[:, 2:], 1e-6) * np.diag(v["K"])[:2] + v["K"][:2, 2]
    ok = ((px > 0) & (px < (v["w"] - 1, v["h"] - 1))).all(1)
    i = tuple(np.where(ok[:, None], px, 0).astype(int)[:, ::-1].T)
    return px, ok & np.asarray(v["valid"], bool)[i] & ((v["scene_depth"][i] <= 0) | (Xc[:, 2] < v["scene_depth"][i] + 0.02))
