"""What a simulation needs to know about a scan: the ``physics`` blocks of its manifest (docs/recon-scan-format.md, ADR 0041).

    from teleop_recon import physics
    physics.add(scan)                 # scan_file.Scan: writes manifest["physics"] and part_meta[name]["physics"]
    world = physics.read(decoded)     # scan_file.DecodedScan: the blocks, checked; PhysicsError says what is wrong

    python -m teleop_recon physics scan.tscan -o scan-physics.tscan      # a new file; never over an existing one

Every thing gets a few convex pieces fitted to what it is (a box, a turned body, a hollow thing ...). Then, from the table up, its foot is
laid flat on what it stands on, by a move of at most MAX_START; what still reaches into something else is cut off the pieces, never off the
drawn mesh. Where the centre of mass is not safely over the foot, the thing gets an unseen foot and its centre of mass is moved over it, so
that it stands where it was scanned and also when it is set down upright on the bare table.

One odd thing never costs the table: where no piece is left of a thing (a sheet of paper, a sliver), or the work on it fails, its box stands in
for it, at least PLATE thick, and its notes say why (``stand_in``). What lies on such a box is seated on it; everything else it gives way to.

numpy and scipy only. No clock and no free randomness: the same scan gives the same bytes.
"""
from __future__ import annotations

import argparse
import math
import os
import sys
from contextlib import contextmanager
from dataclasses import dataclass, field, replace
from typing import Any, Dict, List, Optional

import numpy as np
from scipy.spatial import ConvexHull, QhullError, cKDTree

from . import scan_file

VERSION = 1
TOOL = "teleop_recon.physics 1"

# Everything here is ASSUMED: no scan measures weight or grip. The blocks say so (mass_source, friction_source).
FLAT = 1e-5                          # m: corners that lie this close to one plane (_thickness) are no solid; the twin refuses such a piece too
THIN = 5e-5                          # m: a slice of a thing under this is not written; its neighbours on both sides are there
DENSITY = 300.0                      # kg/m3 of the pieces' volume; between an empty carton (about 100) and wood (about 600)
MASS_MIN, MASS_MAX = 0.010, 1.0      # kg; the lightest thing PhysX holds steady at 1 ms steps, the heaviest a table-top thing is likely to be
FRICTION_STATIC = 0.6                # cardboard, plastic and wood on a laminate table: 0.3 to 0.7 in handbooks
FRICTION_DYNAMIC = 0.5               # a little under the static one, as for most dry pairs
RESTITUTION = 0.0                    # nothing on the table bounces
FLOOR_HEIGHT = 0.75                  # m under the table's plane when the scan has no floor part: an ordinary table

# Chosen by trial A1 (22 scans, 165 things, 5 s untouched in Isaac), except where a limit of the format is named.
MAX_START = 0.0015                   # m; the drawn thing's largest move. The format allows 0.002
FOOT_BAND = 0.0025                   # m; what lies this near the face it stands on is brought down onto it
FOOT_MARGIN = 0.005                  # m; how far inside the foot the centre of mass lies ...
FOOT_SLOPE = 0.10                    # ... or this share of its height over the foot, if that is more (about 6 degrees of tilt)
PLATE = 0.002                        # m; thickness of the unseen plates, and the least of a box that stands in for a thing
SLAB = 0.04                          # m; thickness of the table's slab
TABLE_OFF = 0.001                    # m; the table's outline is convex when no corner of it lies further inside its hull
MAX_PIECES = 32                      # of a thing (format)
HANDLE_PIECES = 8                    # a handle's bar
MAX_POINTS, MAX_POINTS_MANY = 64, 32  # corners of a piece (format, PhysX); of each piece when a thing has more than 4
MAX_THINGS, LAST_PLACE = 32, 199     # things that can move, and the highest place in the file's table they may have (format)
MAX_TILT_DEG = 5.0                   # of the table's plane against base_link's z (format)

# why a thing has its box in place of its shape (notes.stand_in, the build's log)
NOTHING_LEFT = f"every piece of it is thinner than {2e3 * THIN:.1f} mm or was cut away"
ONLY_BOX = f"only its box, at least {1e3 * PLATE:.0f} mm thick: "


class PhysicsError(ValueError):
    """The scan cannot be a simulation's world; the text says why and what to do."""


@dataclass
class _Thing:
    name: str
    sort: str                        # box, round-box, turned, solids, hollow, dish, ring, measured
    text: str
    middle: np.ndarray               # of its bounding box, base_link
    vertices: np.ndarray             # from the middle
    triangles: np.ndarray
    pieces: List[dict] = field(default_factory=list)   # {"points": (N,3), optional "box": (centre, axes as rows, half), "unseen"}
    start: np.ndarray = field(default_factory=lambda: np.zeros(3))
    stands_on: str = "support"
    seat: Any = None                 # the face it stands on: (normal, c, outline or None)
    com: Optional[np.ndarray] = None
    volume: float = 0.0
    overlap: float = 0.0
    overlap_with: str = ""
    cut: float = 0.0
    margin: float = 0.0
    com_moved: float = 0.0
    prop: bool = False
    unseen: List[np.ndarray] = field(default_factory=list)   # feet, plates and props, from the middle
    fit_mm: float = 0.0
    stand_in: str = ""               # why its pieces are only its box; empty for nearly every thing
    grown: float = 0.0               # how much higher that box reaches than the thing does (m)


class _Odd(Exception):
    """This thing needs its box: (name, why)."""


@contextmanager
def _work(*things):
    """What fails in here is put down to the first of the things that has not got its box yet; when all have theirs, the step is left out."""
    try:
        yield
    except _Odd:
        raise
    except Exception as e:  # noqa: BLE001 - whatever it is, it must cost one thing its shape and not the table its blocks
        for t in things:
            if not t.stand_in:
                raise _Odd(t.name, _why(e)) from e


def _why(e):
    if isinstance(e, QhullError):                                                # its text is a page about qhull's options
        return "no convex body could be made of it (qhull)"
    text = (str(e).strip().splitlines() or [""])[0][:120]
    return text if isinstance(e, PhysicsError) else f"{type(e).__name__}: {text}"


def _sphere(k):
    i = np.arange(k) + 0.5
    ph, th = np.arccos(1 - 2 * i / k), math.pi * (1 + 5 ** 0.5) * i
    return np.c_[np.cos(th) * np.sin(ph), np.sin(th) * np.sin(ph), np.cos(ph)]


_DIRS, _FEW = _sphere(600), _sphere(40)


# --- convex pieces ---------------------------------------------------------------------------------------------------------


def _hull(p):
    return ConvexHull(p, qhull_options="Qt QJ1e-7" if len(p) > 4 else "QJ1e-7")


def _volume(p):
    return _hull(p).volume


def _planes(p):
    return np.unique(np.round(_hull(p).equations, 9), axis=0)


def _over(p, eq):
    """How far each point is outside the convex body of the planes eq (negative: inside)."""
    return (p @ eq[:, :3].T + eq[:, 3]).max(axis=1)


def _reduce(points, limit=MAX_POINTS):
    """The hull's corners, at most ``limit``: those that reach furthest out of what is already kept."""
    p = points[_hull(points).vertices]
    if len(p) <= limit:
        return p
    keep = list(dict.fromkeys(int(i) for i in np.argmax(p @ _FEW.T, axis=0)))[:limit]
    while len(keep) < limit:
        out = _over(p, _hull(p[keep]).equations)
        out[keep] = 0.0
        new = np.argsort(-out, kind="stable")[:max(2, (limit - len(keep) + 1) // 2)]
        new = [int(i) for i in new if out[i] > 1e-6]
        if not new:
            break
        keep = (keep + new)[:limit]
    return p[keep]


def _solid(q, limit=MAX_POINTS):
    """The corners of q's hull, or none when it has no thickness."""
    if len(q) < 4 or np.linalg.svd(q - q.mean(0), compute_uv=False)[2] / math.sqrt(len(q)) < 1e-5:
        return np.zeros((0, 3))
    try:
        return _reduce(q, limit)
    except QhullError:
        return np.zeros((0, 3))


def _clip(points, m, c):
    """The convex piece's part with m.p <= c."""
    s = points @ m - c
    if s.max() <= 1e-9:
        return points
    if s.min() >= -1e-6:
        return np.zeros((0, 3))
    h = _hull(points).simplices
    e = np.unique(np.sort(np.concatenate([h[:, [0, 1]], h[:, [1, 2]], h[:, [0, 2]]]), axis=1), axis=0)
    a, b = e[:, 0], e[:, 1]
    x = (s[a] > 0) != (s[b] > 0)
    a, b = a[x], b[x]
    t = (s[a] / (s[a] - s[b]))[:, None]
    return _solid(np.concatenate([points[s <= 0], points[a] + t * (points[b] - points[a])]))


def _clip_soup(tri, m, c):
    """Triangles (T,3,3) cut to m.p <= c, as triangles."""
    s = tri @ m - c
    k = (s > 0).sum(1)
    out = [tri[k == 0]]
    for n_out in (1, 2):
        t, v = tri[k == n_out], s[k == n_out]
        if not len(t):
            continue
        lone = np.argmax(v > 0, 1) if n_out == 1 else np.argmax(v <= 0, 1)       # the corner on its own side
        i = (lone[:, None] + np.arange(3)) % 3
        r = np.arange(len(t))[:, None]
        t, v = t[r, i], v[r, i]
        p = t[:, 0] + (v[:, 0] / (v[:, 0] - v[:, 1]))[:, None] * (t[:, 1] - t[:, 0])
        q = t[:, 0] + (v[:, 0] / (v[:, 0] - v[:, 2]))[:, None] * (t[:, 2] - t[:, 0])
        if n_out == 2:
            out.append(np.stack([t[:, 0], p, q], 1))
        else:
            out += [np.stack([p, t[:, 1], t[:, 2]], 1), np.stack([p, t[:, 2], q], 1)]
    return np.concatenate(out)


def _between(tri, axis, a, b):
    return _clip_soup(_clip_soup(tri, axis, b), -axis, -a)


def _sample(tri, k, seed):
    r = np.random.default_rng(seed)
    x = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    a = np.linalg.norm(x, axis=1)
    i = r.choice(len(tri), k, p=a / a.sum())
    u, v = np.sqrt(r.random(k)), r.random(k)
    p = tri[i, 0] * (1 - u)[:, None] + tri[i, 1] * (u * (1 - v))[:, None] + tri[i, 2] * (u * v)[:, None]
    return p, x[i] / np.maximum(a[i], 1e-15)[:, None]


def _distance(tri, pieces):
    """95 % of the surface of the pieces and of the mesh lie nearer to each other than this (m)."""
    eq = [_hull(p["points"]).equations for p in pieces]
    s, _ = _sample(tri, 1500, 0)
    one = np.abs(np.min([_over(s, e) for e in eq], axis=0))
    dense, nrm = _sample(tri, 15000, 1)
    tree, back = cKDTree(dense), [one]
    for p in pieces:
        q, out = _sample(p["points"][_hull(p["points"]).simplices], max(80, 1500 // len(pieces)), 2)
        out = out * np.where(np.einsum("ij,ij->i", q - p["points"].mean(0), out) > 0, 1, -1)[:, None]
        q = q[np.min([_over(q + 5e-4 * out, e) for e in eq], axis=0) > 1e-4]     # not the faces between two pieces
        if len(q):
            d, i = tree.query(q)
            back.append(np.where(d < 0.004, np.abs(np.einsum("ij,ij->i", q - dense[i], nrm[i])), d))
    return float(np.percentile(np.concatenate(back), 95))


# --- a thing's pieces, by what it is ------------------------------------------------------------------------------------------


def _frame(n):
    """Rows e1, e2, n: from base_link to the table's own axes."""
    e1 = np.cross([0, 1.0, 0], n)
    e1 /= np.linalg.norm(e1)
    return np.array([e1, np.cross(n, e1), n])


def _components(v, f):
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    _, w = np.unique(np.round(v, 5), axis=0, return_inverse=True)
    g = w.reshape(-1)[f]
    n = int(g.max()) + 1
    _, lab = connected_components(coo_matrix((np.ones(2 * len(g)), (np.r_[g[:, 0], g[:, 1]], np.r_[g[:, 1], g[:, 2]])), shape=(n, n)), directed=False)
    return lab[g[:, 0]]


def _mesh_volume(tri):
    return abs(float(np.einsum("ij,ij->i", tri[:, 0], np.cross(tri[:, 1], tri[:, 2])).sum() / 6))


def _box_of(tri):
    """The box around the mesh along its two largest perpendicular face directions, or None."""
    x = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    a = np.linalg.norm(x, axis=1)
    x, a = x[a > 1e-14] / a[a > 1e-14, None], a[a > 1e-14]

    def main(x, a):
        cand = x[np.argsort(-a, kind="stable")[:200:4]]
        d = cand[int(np.argmax([a[np.abs(x @ c) > 0.985].sum() for c in cand]))]
        for _ in range(3):
            near = np.abs(x @ d) > 0.985
            d = (x[near] * (np.sign(x[near] @ d) * a[near])[:, None]).sum(0)
            d /= np.linalg.norm(d)
        return d
    u = main(x, a)
    side = np.abs(x @ u) < 0.1
    if not side.any():
        return None
    v = main(x[side], a[side])
    v = v - u * (v @ u)
    v /= np.linalg.norm(v)
    ax = np.array([u, v, np.cross(u, v)])
    q = tri.reshape(-1, 3) @ ax.T
    lo, hi = q.min(0), q.max(0)
    return _box((lo + hi) / 2 @ ax, ax, (hi - lo) / 2)


def _box(centre, axes, half):
    s = np.array([(i, j, k) for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)], float)
    return {"points": centre + (s * half) @ axes, "box": (centre, axes, half)}


def _flat_axes(q, n):
    """Axes for a thing without sides: its plane's normal and the smallest rectangle in the plane; for a mere line, the line and the table's normal."""
    w = np.linalg.svd(q - q.mean(0), full_matrices=True)[2]
    p = q @ w[:2].T
    try:
        ring = p[ConvexHull(p).vertices]
    except QhullError:
        side = np.cross(n, w[0])
        if np.linalg.norm(side) < 0.1:
            return w
        side /= np.linalg.norm(side)
        return np.array([w[0], side, np.cross(w[0], side)])
    e = np.roll(ring, -1, 0) - ring
    e /= np.linalg.norm(e, axis=1)[:, None]
    e = min(e, key=lambda a: float(np.ptp(ring @ a) * np.ptp(ring @ [-a[1], a[0]])))
    return np.array([e @ w[:2], np.array([-e[1], e[0]]) @ w[:2], w[2]])


def _own_box(v, f, n, up):
    """The box around a thing in its own axes, at least PLATE thick every way. What it is too thin by grows away from what is under it
    (``up``), or for a fixed part down, where only the table can be: so nothing on it has to give way."""
    b = None
    try:
        b = _box_of(v[f])
    except Exception:  # noqa: BLE001 - the thing is odd; the other way needs its corners only
        pass
    if b is None or not np.isfinite(b["points"]).all():
        ax = _flat_axes(v, n)
        lo, hi = (v @ ax.T).min(0), (v @ ax.T).max(0)
        b = _box((lo + hi) / 2 @ ax, ax, (hi - lo) / 2)
    c, ax, half = b["box"]
    more = np.maximum(PLATE / 2 - half, 0.0)
    cos = ax @ n
    side = np.where(np.abs(cos) > 0.5, np.sign(cos), 0.0) * (1 if up else -1)
    return _box(c + (more * side) @ ax, ax, half + more)


def _slices(tri, axis, step=14):
    """Hulls of slabs along ``axis``, neighbours joined while that adds next to nothing."""
    s = tri.reshape(-1, 3) @ axis
    cuts = np.linspace(s.min(), s.max(), step + 1)
    parts = []
    for a, b in zip(cuts[:-1], cuts[1:]):
        q = _solid(_between(tri, axis, a, b).reshape(-1, 3))
        if len(q):
            parts.append((q, _volume(q)))

    def join(p, q):
        both = np.concatenate([p[0], q[0]])
        h = _hull(both)
        return both[h.vertices], h.volume
    both = [join(p, q) for p, q in zip(parts[:-1], parts[1:])]
    while both:
        extra = [b[1] / (p[1] + q[1]) for b, p, q in zip(both, parts[:-1], parts[1:])]
        i = int(np.argmin(extra))
        if extra[i] >= 1.03:
            break
        parts[i:i + 2] = [both[i]]
        del both[i]
        if i > 0:
            both[i - 1] = join(parts[i - 1], parts[i])
        if i < len(both):
            both[i] = join(parts[i], parts[i + 1])
    return [{"points": _reduce(q)} for q, _ in parts]


def _wedges(tri, n, fine=True):
    """A hollow thing, a dish or a ring: its floor, and its wall in wedges about the table's normal (fine: more of them where
    that fits better)."""
    E = _frame(n)
    t = tri @ E.T
    p = t.reshape(-1, 3)
    c = np.r_[(p[:, :2].min(0) + p[:, :2].max(0)) / 2, 0]
    t = t - c
    p = t.reshape(-1, 3)
    x = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    a = np.linalg.norm(x, axis=1)
    mid = t.mean(1)
    R = np.linalg.norm(p[:, :2], axis=1).max()
    low, high = p[:, 2].min(), p[:, 2].max()
    inner = (x[:, 2] > 0.9 * a) & (np.linalg.norm(mid[:, :2], axis=1) < 0.4 * R) & (mid[:, 2] < high - 0.15 * (high - low))
    floor = None
    if a[inner].sum() > 0.01 * R * R:
        order = np.argsort(mid[inner, 2], kind="stable")
        w = np.cumsum(a[inner][order])
        floor = float(mid[inner, 2][order][np.searchsorted(w, w[-1] * 0.5)])
    h2 = ConvexHull(p[:, :2])
    best = None
    for k in range(90):
        g = math.radians(k)
        r = np.array([[math.cos(g), math.sin(g)], [-math.sin(g), math.cos(g)]])
        q = p[h2.vertices, :2] @ r.T
        s = np.ptp(q, axis=0)
        if best is None or s[0] * s[1] < best[0]:
            best = (s[0] * s[1], q.min(0), q.max(0), r)
    square = h2.volume / best[0] > 0.9
    lo, hi, r = best[1:]
    ends = sorted(math.atan2(*(np.array(z) @ r)[::-1]) for z in ((lo[0], lo[1]), (hi[0], lo[1]), (hi[0], hi[1]), (lo[0], hi[1])))
    base = low if floor is None else floor
    foot = [] if floor is None else [_solid(_clip_soup(t, np.array([0, 0, 1.0]), floor + 1e-5).reshape(-1, 3))]
    up = _clip_soup(t, np.array([0, 0, -1.0]), -base - (0 if fine else 2e-5))        # rounded to float32 a floor is not all at one height
    found = None
    for k, bands in ((8, 1), (12, 2)) if square else ((16, 1), (15, 2)):         # with the floor, never more than MAX_PIECES
        if square:
            ang = [ends[i] + ((ends[(i + 1) % 4] - ends[i]) % (2 * math.pi)) * j / (k // 4) for i in range(4) for j in range(k // 4)]
        else:
            ang = [2 * math.pi * i / k for i in range(k)]
        pieces = list(foot)
        hs = np.linspace(base, high, bands + 1)
        for i, g in enumerate(ang):
            g2 = ang[(i + 1) % k]
            w = _clip_soup(_clip_soup(up, np.array([math.sin(g), -math.cos(g), 0]), 0.0), np.array([-math.sin(g2), math.cos(g2), 0]), 0.0)
            pieces += [_solid(_between(w, np.array([0, 0, 1.0]), a, b).reshape(-1, 3)) for a, b in zip(hs[:-1], hs[1:])]
        pieces = [{"points": (q + c) @ E} for q in pieces if len(q)]
        if not pieces:
            continue
        d = _distance(tri, pieces)
        if found is None or d < found[1] - 0.0007:
            found = (pieces, d)
        if d < 0.002 or not fine:
            break
    return found or ([{"points": _reduce(tri.reshape(-1, 3))}], math.inf)


def _cut_up(tri, n, most, k=1000):
    """A thing of no known shape: its hull cut by planes along its own axes, each time where that takes most empty space away."""
    pts = np.concatenate([_sample(tri, k, 3)[0], tri.reshape(-1, 3)[::max(1, len(tri) // 200)]])
    E = _frame(n)
    flat = pts @ E[:2].T
    w = np.linalg.svd(flat - flat.mean(0), full_matrices=False)[2]
    axes = np.concatenate([[n], w @ E[:2]])

    def best_cut(p):
        """(volume saved, axis, place)"""
        v = _volume(p)
        out = (0.0, 0, 0.0)
        for i, a in enumerate(axes):
            s = p @ a
            lo, hi = s.min(), s.max()
            if hi - lo < 0.012:
                continue
            for c in np.linspace(lo, hi, 9)[1:-1]:
                x, y = p[s <= c], p[s > c]
                if len(x) < 12 or len(y) < 12:
                    continue
                try:
                    save = v - _volume(x) - _volume(y)
                except QhullError:
                    continue
                if save > out[0]:
                    out = (float(save), i, float(c))
        return out
    whole = _volume(pts)
    parts = [(pts, tri, best_cut(pts))]
    while len(parts) < most:
        i = int(np.argmax([q[2][0] for q in parts]))
        p, t, (save, a, c) = parts[i]
        if save < 0.004 * whole:
            break
        s = p @ axes[a]
        parts[i:i + 1] = [(q, u, best_cut(q)) for q, u in ((p[s <= c], _clip_soup(t, axes[a], c)), (p[s > c], _clip_soup(t, -axes[a], -c)))]
    pieces = [_solid(t.reshape(-1, 3)) for _, t, _ in parts]
    return [{"points": q} for q in pieces if len(q)]


def sort_of(label, text):
    """The sort of shape, from the build's own words."""
    s = (text or "").strip()
    if "measured mesh" in label or "visual hull" in label or not s:
        return "measured"
    for word, sort in (("hollow", "hollow"), ("a dish", "dish"), ("a ring", "ring"), ("cylinder", "turned")):
        if s.startswith(word):
            return sort
    if "turned body" in s:
        return "turned"
    if " + " in s or s.startswith("box "):
        return "solids"
    if s.startswith(("rbox", "lay")):
        r = [float(x.split("=")[1].replace("mm", "")) for x in s.split() if x.startswith(("rv=", "rt="))]
        return "box" if r and max(r) <= 5.0 else "round-box"
    return "round-box"


def _with_handle(tri, lab, n):
    """A hollow thing with a handle (handle.py): the biggest part's wedges and the bar's slices, so that both stay open."""
    size = [_volume(tri[lab == k].reshape(-1, 3)) for k in range(lab.max() + 1)]
    pieces, _ = _wedges(tri[lab == np.argmax(size)], n, False)
    for k in np.flatnonzero(np.arange(len(size)) != np.argmax(size)):
        pieces += _fewer(_slices(tri[lab == k], n), HANDLE_PIECES)
    return pieces, _distance(tri, pieces)


def _fit(t: _Thing, n):
    tri = t.vertices[t.triangles]
    d = None
    if t.sort == "hollow" and "with a handle" in t.text and (lab := _components(t.vertices, t.triangles)).max() > 0:
        t.pieces, d = _with_handle(tri, lab, n)
    elif t.sort in ("hollow", "dish", "ring"):
        t.pieces, d = _wedges(tri, n)
    elif t.sort != "measured":
        lab = _components(t.vertices, t.triangles)
        whole = _volume(t.vertices)
        for k in range(lab.max() + 1):
            c = tri[lab == k]
            h = _solid(c.reshape(-1, 3))
            hv = _volume(h) if len(h) else 0.0
            if hv < 0.005 * whole:
                continue
            b = _box_of(c) if t.sort in ("box", "solids") else None
            if b is not None and _volume(b["points"]) < 1.03 * hv:
                t.pieces.append(b)
            elif _mesh_volume(c - c.mean((0, 1))) < 0.97 * hv:
                q = c.reshape(-1, 3) - c.reshape(-1, 3).mean(0)
                axes = [n] if "standing" in t.text else [n] + list(np.linalg.svd(q[::max(1, len(q) // 3000)], full_matrices=False)[2])
                tries = [_slices(c, a) for a in axes]
                t.pieces += min(tries, key=lambda s: sum(_volume(p["points"]) for p in s) * (1 + 0.002 * len(s)))
            else:
                t.pieces.append({"points": h})
    most = MAX_PIECES - 3                                                        # room for the unseen foot and plates
    if not t.pieces:
        t.pieces, d = [{"points": _reduce(t.vertices)}], None
    d = _distance(tri, t.pieces) if d is None else d
    if d > 0.002 or len(t.pieces) > most:
        many = _cut_up(tri, n, 24)
        dm = _distance(tri, many) if many else math.inf
        if dm < d - 0.0005 or len(t.pieces) > most:
            t.pieces, d = many, dm
    if len(t.pieces) > 4:
        for p in t.pieces:
            if "box" not in p:
                p["points"] = _reduce(p["points"], MAX_POINTS_MANY)
    t.fit_mm = d * 1000
    t.volume = float(sum(_volume(p["points"]) for p in t.pieces))


# --- seating and parting --------------------------------------------------------------------------------------------------


def _deepest(A, B):
    """How deep two convex point sets overlap and the shortest way out (from A to B); (-1, None) when apart."""
    if (A.min(0) > B.max(0)).any() or (B.min(0) > A.max(0)).any():
        return -1.0, None
    val = (A @ _DIRS.T).max(0) - (B @ _DIRS.T).min(0)
    if val.min() <= 0:
        return -1.0, None
    dirs = np.concatenate([_DIRS, _planes(A)[:, :3], -_planes(B)[:, :3]])
    val = (A @ dirs.T).max(0) - (B @ dirs.T).min(0)
    k = int(np.argmin(val))
    best, u = float(val[k]), dirs[k]
    r = np.random.default_rng(0)
    for size in (0.05, 0.02, 0.006, 0.002):
        q = u + size * r.normal(size=(60, 3))
        q /= np.linalg.norm(q, axis=1)[:, None]
        val = (A @ q.T).max(0) - (B @ q.T).min(0)
        k = int(np.argmin(val))
        if val[k] < best:
            best, u = float(val[k]), q[k]
    return best, u


def _outline(poly):
    """The 2-D hull, or None when it has no area (under 1 mm2)."""
    if poly is None or len(poly) < 3:
        return None
    try:
        h = ConvexHull(poly)
    except QhullError:
        return None
    return h if h.volume > 1e-6 else None


def _inside(h, p):
    """How far p lies inside the 2-D hull h (negative: outside)."""
    return -math.inf if h is None else float(-(h.equations[:, :2] @ p + h.equations[:, 2]).max())


def _pull_inside(h, p, margin):
    """p moved towards the middle of h until it lies ``margin`` inside, or to the best place on the way."""
    centre = h.points[h.vertices].mean(0)
    way = [p + k * (centre - p) for k in np.linspace(0, 1, 101)]
    m = [_inside(h, q) for q in way]
    good = [i for i, x in enumerate(m) if x >= margin]
    return way[good[0] if good else int(np.argmax(m))]


def _common(h1, h2):
    """The outline two 2-D hulls share, or None."""
    p = h1.points[h1.vertices]
    for a, b, c in h2.equations:
        s = p @ np.array([a, b]) + c
        q = []
        for i in range(len(p)):
            j = (i + 1) % len(p)
            if s[i] <= 0:
                q.append(p[i])
            if (s[i] > 0) != (s[j] > 0):
                q.append(p[i] + s[i] / (s[i] - s[j]) * (p[j] - p[i]))
        p = np.array(q)
        if len(p) < 3:
            return None
    return _outline(p)


def _corners(poly, most):
    """The 2-D hull's corners, the ones that matter least left out."""
    h = ConvexHull(poly)
    ring = h.points[h.vertices]
    while len(ring) > most:
        p, q = np.roll(ring, 1, 0), np.roll(ring, -1, 0)
        cost = np.abs((p[:, 0] - ring[:, 0]) * (q[:, 1] - ring[:, 1]) - (p[:, 1] - ring[:, 1]) * (q[:, 0] - ring[:, 0]))
        ring = np.delete(ring, int(np.argmin(cost)), 0)
    return ring


def _cross2(a, b, c):
    return float((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))


def _convex_parts(ring):
    """A simple polygon (2-D, counter-clockwise) as convex polygons that share edges: ears cut off, then joined again where the
    union is convex (Hertel and Mehlhorn). None when it crosses itself."""
    left, tri = list(range(len(ring))), []
    while len(left) > 3:
        for k in range(len(left)):
            a, b, c = left[k - 1], left[k], left[(k + 1) % len(left)]
            if _cross2(ring[a], ring[b], ring[c]) <= 0:
                continue
            if not any(min(_cross2(ring[a], ring[b], ring[q]), _cross2(ring[b], ring[c], ring[q]), _cross2(ring[c], ring[a], ring[q])) >= 0
                       for q in left if q not in (a, b, c)):
                tri.append([a, b, c])
                left.pop(k)
                break
        else:
            flat = [k for k in range(len(left)) if abs(_cross2(ring[left[k - 1]], ring[left[k]], ring[left[(k + 1) % len(left)]])) < 1e-10]
            if not flat:
                return None
            left.pop(flat[0])
    tri.append(left)
    k = 0
    while k < len(tri):
        edges = {(a, b): i for i, p in enumerate(tri) for a, b in zip(p, p[1:] + p[:1])}
        for a, b in zip(tri[k], tri[k][1:] + tri[k][:1]):
            j = edges.get((b, a))
            if j is None or j == k:
                continue
            p, q = tri[k], tri[j]
            x, y = p.index(b), q.index(a)
            u = p[x:] + p[:x] + (q[y:] + q[:y])[1:-1]                    # b ... a, then the other's from a to b
            if all(_cross2(ring[u[i - 2]], ring[u[i - 1]], ring[u[i]]) >= -1e-10 for i in range(len(u))) and len(u) <= MAX_POINTS // 2:
                tri[k] = u
                tri.pop(j)
                k = -1
                break
        k += 1
    return [ring[p] for p in tri]


def table_pieces(outline, n, d):
    """The table's slab from the outline its part tells (docs/recon-scan-format.md): one hull when it is convex to TABLE_OFF, else
    convex pieces. Holes are not cut out. None when the outline cannot be used."""
    E, loops = _frame(n), []
    for p in outline:
        a, b = (np.asarray(p[k], float) @ E[:2].T for k in ("from", "to"))
        if not loops or np.linalg.norm(loops[-1][-1] - a) > 1e-4:
            loops.append([a])
        loops[-1].append(b)
    hull = lambda ring: {"hull": _r(np.concatenate([ring @ E[:2] - d * n, ring @ E[:2] - (d + SLAB) * n]))}
    out, first = [], 0.0
    for ring in (np.array(x[:-1]) for x in loops if len(x) > 3):
        q = np.roll(ring, -1, 0)
        area = float((ring[:, 0] * q[:, 1] - ring[:, 1] * q[:, 0]).sum())
        first = first or area
        if area * first < 0:
            continue                                                     # a hole
        ring = ring if area > 0 else ring[::-1]
        h = ConvexHull(ring)
        if h.equations[:, :2].shape[0] and (-(ring @ h.equations[:, :2].T + h.equations[:, 2]).max(1)).max() <= TABLE_OFF:
            out.append(hull(_corners(ring, MAX_POINTS // 2)))
            continue
        for tol in (0.001, 0.002, 0.004, 0.008):
            parts = _convex_parts(ring[_thin(ring, tol)])
            parts = parts and [p for p in parts if ConvexHull(p).volume > 1e-6]
            if parts and len(parts) + len(out) <= MAX_PIECES:
                break
        else:
            return None
        out += [hull(p) for p in parts]
    return out or None


def _thin(ring, tol):
    """The corners of a closed ring that matter: the ones nearest to the line through their neighbours go first, up to tol off it."""
    k = list(range(len(ring)))
    while len(k) > 4:
        p, x, q = ring[np.roll(k, 1)], ring[k], ring[np.roll(k, -1)]
        w = q - p
        off = np.abs((x - p)[:, 0] * w[:, 1] - (x - p)[:, 1] * w[:, 0]) / np.maximum(np.linalg.norm(w, axis=1), 1e-9)
        i = int(np.argmin(off))
        if off[i] > tol:
            break
        k.pop(i)
    return k


def _plate(poly, E, m, c, thick, most=16):
    """A plate with one face in the plane m.p = c over the outline poly (2-D, in E); it goes ``thick`` along m. base_link."""
    P = _corners(poly, most) @ E[:2]
    P = P + np.outer((c - P @ m) / (E[2] @ m), E[2])
    return np.concatenate([P, P + thick * m])


def _world(t, unseen=False):
    off = t.middle + t.start
    return [p["points"] + off for p in t.pieces] + ([q + off for q in t.unseen] if unseen else [])


def _trim(plate, m, others):
    """The plate without what reaches into the others, cut from its sides only (a cut from above would take all of it)."""
    a = np.linspace(0, 2 * math.pi, 73)[:-1]
    side = np.c_[np.cos(a), np.sin(a)] @ _frame(m)[:2]
    for o in others:
        if len(plate) and _deepest(plate, o)[0] > 1e-5:
            val = (plate @ side.T).max(0) - (o @ side.T).min(0)
            k = int(np.argmin(val))
            plate = _clip(plate, side[k], float((o @ side[k]).min()))
    return plate


def _centroid(P):
    h = _hull(P)
    o = P.mean(0)
    s = P[h.simplices] - o
    v = np.abs(np.einsum("ij,ij->i", s[:, 0], np.cross(s[:, 1], s[:, 2])))
    return o + (s.sum(1) / 4 * v[:, None]).sum(0) / v.sum()


def _top_face(b, n):
    """The largest upward face of b: (normal m, c with m.p = c, its corners)."""
    best = None
    for P in _world(b):
        h = _hull(P)
        eq = h.equations
        a = np.linalg.norm(np.cross(P[h.simplices[:, 1]] - P[h.simplices[:, 0]], P[h.simplices[:, 2]] - P[h.simplices[:, 0]]), axis=1)
        for m in eq[eq[:, :3] @ n > 0.97]:
            same = (eq[:, :3] @ m[:3] > 0.9998) & (np.abs(eq[:, 3] - m[3]) < 3e-4)
            s = a[same].sum()
            if best is None or s > best[0]:
                best = (s, m[:3], -m[3], P[np.unique(h.simplices[same])])
    return best and best[1:]


def _seat(t, done, n, d, E, said):
    """What t stands on, by geometry; t's foot brought flat onto it."""
    height = lambda q: q @ n + d
    q = np.concatenate(_world(t))
    low = height(q).min()
    foot = q[height(q) < low + 0.006] @ E[:2].T
    m, c, area, level = n, -d, None, 0.0
    for b in done:
        f = _top_face(b, n)
        if f is None:
            continue
        top = height(f[2]).mean()
        if height(q).mean() < top - b.grown or not -0.012 < top - low < 0.035 or top <= level:
            continue
        h = _outline(f[2] @ E[:2].T)
        if h is None:
            continue
        inside = (h.equations[:, :2] @ foot.T + h.equations[:, 2:3]).max(0) < 0.001
        middle = _inside(h, q.mean(0) @ E[:2].T)
        if middle > FOOT_MARGIN if b.stand_in else inside.mean() > 0.25 or middle > 0:   # paper under an edge carries nothing: _give_way
            m, c, area, level, t.stands_on = f[0], f[1], f[2] @ E[:2].T, top, b.name
    b = next((b for b in done if b.name == said), None)
    if t.stands_on == "support" and not t.stand_in and b is not None and b.sort == "measured" and low > 0.01 and height(q).mean() > height(np.concatenate(_world(b))).mean():
        # it stands inside the rough shape of what the build says it stands on: that shape gives way down to its foot
        h = _outline(foot)
        off, left, touched = b.middle + b.start, [], False
        for p in b.pieces:
            P = p["points"] + off
            over = h is not None and (h.equations[:, :2] @ (P @ E[:2].T).T + h.equations[:, 2:3]).max(0).min() < 0
            if height(P).max() > low and (over or _deepest(P, q)[0] > 0):
                b.cut, touched = max(b.cut, float(height(P).max() - low)), True
                P = _clip(p["points"], n, low - d - off @ n)
                p = {"points": P}
            if len(P):
                left.append(p)
        if touched and left:
            b.pieces, t.stands_on, c = left, b.name, low - d
            area = None
    gap = float((q @ m - c).min())
    if t.stand_in and gap < -MAX_START:                                          # a box in place of a thing is lifted, not cut
        centre, ax, half = t.pieces[0]["box"]
        t.pieces, t.grown, gap = [_box(centre + (-gap - MAX_START) * m, ax, half)], t.grown - gap - MAX_START, -MAX_START
    t.start = n * float(np.clip(-gap, -MAX_START, MAX_START))
    t.cut = max(t.cut, -gap - MAX_START)
    off, rest, new = t.middle + t.start, max(0.0, gap - MAX_START), []
    for p in t.pieces:
        P = p["points"]
        s = (P + off) @ m - c
        near = s < rest + FOOT_BAND
        if near.any() and (s.min() < -1e-7 or (np.abs(s[near]) > 1e-7).any()):
            under = _clip(P, m, c - off @ m + rest + FOOT_BAND)
            if len(under):
                P = np.concatenate([P, under - np.outer((under + off) @ m - c, m)])
            p = {"points": _clip(_solid(P), -m, -(c - off @ m))}
        if t.stands_on != "support" and len(p["points"]):
            P = _clip(p["points"], -n, d + off @ n)
            p = p if P is p["points"] else {"points": P}
        if len(p["points"]):
            new.append(p)
    if t.stand_in:
        t.grown += float(t.start @ n)
    elif not new and any(b.stand_in and b.name == t.stands_on for b in done):
        raise PhysicsError("nothing of it is left above the box it stands on")
    t.pieces, t.seat = new or t.pieces, (m, c, area)


def _give_way(t, done, fixed, n, E):
    """A box in place of a thing (``stand_in``) leaves the room to all but what it stands on and what stands on it: its sides are cut back,
    and where less than PLATE would be left (a sliver inside another thing) it is put beside them, the shortest way along the table."""
    off = t.middle + t.start
    others = [q for b in done if b is not t and b.name != t.stands_on and b.stands_on != t.name for q in _world(b)] + list(fixed)
    was = t.pieces[0]["points"] + off
    P = _trim(was, n, others)
    if P is was:
        return
    a = np.linspace(0, 2 * math.pi, 73)[:-1]
    side = np.c_[np.cos(a), np.sin(a)] @ E[:2]
    if not len(P) or np.ptp(P @ side.T, axis=0).min() < PLATE - 1e-6:
        best = math.inf
        for s in side:
            way = 0.0
            for _ in range(2 * len(others)):                                     # each time past the first one in the way
                o = next((o for o in others if _deepest(was + way * s, o)[0] > 1e-5), None)
                if o is None or way >= best:
                    break
                way += float((o @ s).max() - ((was + way * s) @ s).min()) + 1e-5
            else:
                continue
            if way < best:
                best, P = way, was + way * s
        if not len(P):
            P = was
    t.pieces = [{"points": P - off}]
    face = _top_face(t, n)
    for b in done:
        if b.stands_on == t.name and face is not None:
            b.seat = (b.seat[0], b.seat[1], face[2] @ E[:2].T)


def _part(done, fixed, n):
    """What still overlaps is cut along the shortest way out, half from each. A fitted shape wins over a rough one, and what carries keeps its top."""
    for i, a in enumerate(done):
        for b, o in [(b, None) for b in done[i + 1:]] + [(None, o) for o in fixed]:
            if (a.stand_in or b and b.stand_in) and not (b and b.stands_on == a.name):
                continue                                                         # _give_way has been there
            with _work(*sorted((t for t in (a, b) if t), key=lambda t: t.volume)):
                oa, ob = a.middle + a.start, b.middle + b.start if b else np.zeros(3)
                for x in range(len(a.pieces)):
                    for y in range(len(b.pieces) if b else 1):
                        A, B = a.pieces[x]["points"], b.pieces[y]["points"] if b else o
                        if not len(A) or not len(B):
                            continue
                        p, u = _deepest(A + oa, B + ob)
                        if p <= 2e-5:
                            continue
                        hi = float(((A + oa) @ u).max())
                        if b is None:
                            at = hi - p
                        elif b.stands_on == a.name and u @ n > 0.9:
                            at = hi - p if a.sort == "measured" else hi
                        elif (a.sort == "measured") != (b.sort == "measured"):
                            at = hi - p if a.sort == "measured" else hi
                        else:
                            at = hi - p / 2
                        if hi - at > 1e-6:
                            a.cut = max(a.cut, hi - at)
                            a.pieces[x] = {"points": _clip(A, u, at - oa @ u)}
                        if b and at - hi + p > 1e-6:
                            b.cut = max(b.cut, at - hi + p)
                            b.pieces[y] = {"points": _clip(B, -u, -(at - ob @ u))}


def _stand(t, by, fixed, n, E):
    """After the cutting: the foot that is left, an unseen plate in it, a wider one where t would tip, and the centre of mass over it.

    Two outlines count: the whole foot, for a flat table elsewhere, and its part over the face t stands on now. The second lies in the first,
    so a centre of mass over the second is safe on both. No unseen plate reaches into another thing."""
    m, c, area = t.seat
    off = t.middle + t.start
    flat2 = lambda q: q @ E[:2].T
    ground = lambda q: q[np.abs(q @ m - c) < 2e-4]
    world = _world(t)
    vol, cen = np.array([_volume(p) for p in world]), np.array([_centroid(p) for p in world])
    com = (cen * vol[:, None]).sum(0) / vol.sum()
    allp = np.concatenate(world)
    under = by.get(t.stands_on)
    face = _outline(area) if area is not None and under.sort != "measured" else None
    held = lambda h: h if h is None or face is None else _common(h, face)
    others = [q for b in by.values() if b is not t for q in _world(b, True)] + list(fixed)
    want = max(FOOT_MARGIN, FOOT_SLOPE * float(com @ m - c))
    foot = _outline(flat2(ground(allp)))
    t.margin = _inside(held(foot), flat2(com))
    plates = []
    if foot is not None and not (len(t.pieces) == 1 and "box" in t.pieces[0]):    # many corners do not carry evenly, a plate does
        plates.append(_trim(_plate(foot.points, E, m, c, PLATE), m, others))
    if t.margin < want:                                                          # an unseen foot, half as wide as its shadow
        shadow = allp - np.outer(allp @ m - c, m)
        middle = com - m * (com @ m - c)
        wide = _trim(_plate(flat2(middle + 0.5 * (shadow - middle)), E, m, c, PLATE), m, others)
        if len(wide):
            both = _outline(np.concatenate([flat2(ground(wide))] + ([foot.points] if foot is not None else [])))
            if both is not None and _inside(held(both), flat2(com)) > t.margin + 1e-4:
                foot, t.prop = both, True
                plates.append(wide)
    plates = [q for q in plates if len(q)]
    t.unseen += [q - off for q in plates]
    stand = held(foot)
    if stand is not None:
        move = _pull_inside(stand, flat2(com), want) - flat2(com)
        t.com_moved = float(np.linalg.norm(move))
        com = com + move @ E[:2]
        if under is not None and under.sort == "measured":                        # the same in a rough top that carries it
            seat = _trim(_plate(stand.points, E, m, c, -PLATE), m, [q for b in by.values() if b is not under for q in _world(b, True)] + list(fixed))
            if len(seat):
                under.unseen.append(seat - under.middle - under.start)
    t.com = com - off


# --- the blocks ----------------------------------------------------------------------------------------------------------


def _r(a, k=5):
    return (np.round(np.asarray(a, float), k) + 0.0).tolist()


def _thickness(q):
    """How far, as a root mean square, the corners ``q`` lie from the plane in their middle."""
    return float(np.linalg.svd(q - q.mean(0), compute_uv=False)[-1]) / math.sqrt(len(q))


def _piece(p, unseen=False):
    if "box" in p:
        c, ax, h = p["box"]
        if h.min() < THIN:
            return None
        ax = ax * [[1], [1], [1 if np.linalg.det(ax) > 0 else -1]]
        out = {"box": {"center": _r(c), "axes": _r(ax, 6), "half": _r(h)}}
    else:
        q = np.unique(np.round(p["points"], 5), axis=0)
        try:
            q = q[np.sort(ConvexHull(q).vertices)]
        except QhullError:
            return None
        if _thickness(q) < THIN:
            return None
        out = {"hull": _r(q)}
    if unseen:
        out["unseen"] = True
    return out


def _fewer(pieces, most):
    """Neighbours joined, the ones that add least first, until there are at most ``most``."""
    pieces = [dict(p) for p in pieces]
    while len(pieces) > most:
        cen = np.array([p["points"].mean(0) for p in pieces])
        best = None
        for i in range(len(pieces)):
            for j in np.argsort(np.linalg.norm(cen - cen[i], axis=1), kind="stable")[1:5]:
                q = np.concatenate([pieces[i]["points"], pieces[j]["points"]])
                e = _volume(q) - _volume(pieces[i]["points"]) - _volume(pieces[j]["points"])
                if best is None or e < best[0]:
                    best = (e, i, int(j), q)
        _, i, j, q = best
        pieces[i] = {"points": _reduce(q, MAX_POINTS_MANY)}
        del pieces[j]
    return pieces


def _array(values, k):
    return np.asarray(values, float).reshape(-1, k)


def _middle(p, V):
    """Of the bounding box in the file's table: float32 numbers, the middle in double."""
    V = np.asarray(V, np.float32)
    return (V.min(0).astype(float) + V.max(0).astype(float)) / 2


def table_plane(manifest):
    """(unit normal, d) of the table; PhysicsError when there is none or it leans too much."""
    s = ((manifest.get("scores") or {}).get("support")) or {}
    if "normal" not in s or "d" not in s:
        raise PhysicsError("the scan has no table plane (scores.support): nothing can stand in it")
    n = np.array(s["normal"], float)
    k = float(np.linalg.norm(n))
    if n.shape != (3,) or not np.isfinite(k) or k < 0.5:
        raise PhysicsError("the scan's table plane is not a plane")
    _check_tilt(n / k)
    return n / k, float(s["d"]) / k


def _check_tilt(n):
    tilt = math.degrees(math.acos(min(1.0, max(-1.0, float(n[2])))))
    if tilt > MAX_TILT_DEG:
        raise PhysicsError(f"the table's plane is wrong: it leans {tilt:.1f} degrees against the robot's base, at most {MAX_TILT_DEG:.0f} are right; "
                           "check the cameras' calibration and build the scan again")


def blocks(scan):
    """(manifest["physics"], {part name: its block}) for a scan_file.Scan or DecodedScan. The scan is not changed."""
    boxed, fits = {}, {}
    while True:                                                                  # once, and once more for each thing that needs its box
        try:
            return _blocks(scan, boxed, fits)
        except _Odd as e:
            boxed[e.args[0]] = e.args[1]


def _blocks(scan, boxed, fits):
    """``blocks`` with a box in place of the things named in ``boxed`` (name: why); _Odd names one more. ``fits`` keeps the shapes for the next time."""
    man = scan.manifest
    meta = man.get("part_meta") or {}
    n, d = table_plane(man)
    E = _frame(n)
    things, fixed, outline, floor = [], [], [], FLOOR_HEIGHT
    for p in scan.parts:
        kind = (meta.get(p.name) or {}).get("kind")
        if kind == "floor":
            floor = float(meta[p.name].get("height_below_support_m") or FLOOR_HEIGHT)
        if kind not in ("object", "obstacle", "support", "support_extension"):
            continue
        V, F, odd = _array(p.positions, 3), np.asarray(p.indices, np.int64).reshape(-1, 3), ""
        good = np.isfinite(V).all(1)
        if not good.all():                                                       # NaN would go into the table's outline and every sum after it
            _need(good.sum() >= 3, f"{p.name}: its mesh has no corners that are numbers")
            F = (np.cumsum(good) - 1)[F[good[F].all(1)]]
            V, odd = V[good], "a corner of its mesh is not a number"
        if kind != "obstacle":
            outline.append(V @ E[:2].T)
        if kind == "obstacle":
            mid, why = _middle(p, V), ""
            try:
                _need(not odd, odd)
                q = _reduce(V)
                piece = _piece({"points": q - mid})
                _need(piece is not None, NOTHING_LEFT)
                _check_pieces([piece], "it")
            except Exception as e:  # noqa: BLE001 - as in _work
                q, why = _own_box(V - mid, F, n, up=False), _why(e)
                piece, q = _piece(q), q["points"] + mid
            fixed.append((p.name, piece, q, why))
        elif kind == "object":
            mid = _middle(p, V)
            text = str(meta[p.name].get("shape") or "")
            t = _Thing(p.name, sort_of(p.label or "", text), text, mid, V - mid, F)
            if odd:
                boxed[p.name] = odd
            if p.name in boxed:
                b = _own_box(t.vertices, t.triangles, n, up=True)
                t.sort, t.stand_in, t.pieces, t.volume = "box", boxed[p.name], [b], _volume(b["points"])
                t.com, t.seat = b["box"][0], (n, -d, None)
                t.grown = float((b["points"] @ n).max() - (t.vertices @ n).max())
            else:
                if p.name not in fits:
                    with _work(t):
                        _fit(t, n)
                    fits[p.name] = t
                t = replace(fits[p.name], pieces=list(fits[p.name].pieces), start=np.zeros(3), unseen=[])
            things.append(t)
    if not outline:
        raise PhysicsError("the scan has no table (no part of kind support)")
    raw = {t.name: _world(t) for t in things}
    for i, a in enumerate(things):                                               # as scanned, for people
        for b in things[i + 1:]:
            if a.stand_in or b.stand_in:                                         # a box that is too thick says nothing about the scan
                continue
            with _work(*sorted((a, b), key=lambda t: t.volume)):
                for A in raw[a.name]:
                    for B in raw[b.name]:
                        p, _ = _deepest(A, B)
                        for x, y in ((a, b), (b, a)):
                            if p > x.overlap:
                                x.overlap, x.overlap_with = p, y.name
    done = []
    order = {t.name: ((t.vertices + t.middle if t.stand_in else np.concatenate(raw[t.name])) @ n) for t in things}
    for t in sorted(things, key=lambda t: float(order[t.name].min() + 0.3 * order[t.name].mean())):
        with _work(t):
            _seat(t, done, n, d, E, str(meta[t.name].get("stands_on")))
        done.append(t)
    solid = [q for _, _, q, _ in fixed]
    for t in done:
        if t.stand_in:
            with _work(t):
                _give_way(t, done, solid, n, E)
    before = {t.name: t.pieces for t in done}
    _part(done, solid, n)
    for t in done:
        t.pieces = [p for p in t.pieces if len(p["points"])] or before[t.name][:]
    by = {t.name: t for t in done}
    for t in done:
        with _work(t):
            _stand(t, by, solid, n, E)

    pieces = table_pieces((meta.get("support") or {}).get("outline") or [], n, d)
    if not pieces:                                                               # a scan that tells no outline
        top = _corners(np.concatenate(outline), 32) @ E[:2] - d * n
        pieces = [{"hull": _r(np.concatenate([top, top - SLAB * n]))}]
    whole = {"version": VERSION, "tool": TOOL,
             "table": {"normal": _r(n, 6), "d": round(d, 5), "pieces": pieces},
             "floor": {"height": round(floor, 4)},
             "friction": {"static": FRICTION_STATIC, "dynamic": FRICTION_DYNAMIC, "restitution": RESTITUTION},
             "friction_source": "assumed", "mass_source": "assumed"}
    out = {}
    for name, piece, _, why in fixed:
        out[name] = {"movable": False, "pieces": [piece]}
        if why:
            out[name]["notes"] = {"stand_in": ONLY_BOX + why}
    for t in things:
        with _work(t):
            out[t.name] = _block(t)
    return whole, out


def _block(t):
    """The thing's block, checked by the reader's own rules."""
    extra = [_piece({"points": q}, True) for q in _join(t.unseen)]
    seen = [_piece(p) for p in (t.pieces if t.stand_in else _fewer(t.pieces, MAX_PIECES - len(extra)))]
    _need(any(seen), NOTHING_LEFT)                                               # a foot or a plate alone is not the thing
    notes = {"sort": t.sort, "fit_p95_mm": round(t.fit_mm, 2), "overlap_mm": round(t.overlap * 1000, 2), "cut_mm": round(max(0.0, t.cut) * 1000, 2),
             "com_inside_foot_mm": round(t.margin * 1000, 1) if math.isfinite(t.margin) else None, "com_moved_mm": round(t.com_moved * 1000, 1), "prop": t.prop}
    if t.overlap_with:
        notes["overlap_with"] = t.overlap_with
    if t.stand_in:
        notes["stand_in"] = ONLY_BOX + t.stand_in
    b = {"movable": True, "pieces": [p for p in seen + extra if p], "mass_kg": round(float(np.clip(t.volume * DENSITY, MASS_MIN, MASS_MAX)), 4),
         "com": _r(t.com), "stands_on": t.stands_on, "start": _r(t.start), "notes": notes}
    _check_part(t.name, b)
    return b


def _join(unseen, most=8):
    """The unseen pieces, at most ``most``: a thing that carries many others keeps the first ones (the lowest of them)."""
    return unseen[:most]


def add(scan):
    """Writes the blocks into ``scan.manifest`` (scan_file.Scan); old ones are replaced. The scan's own dicts are not shared."""
    whole, parts = blocks(scan)
    man = dict(scan.manifest)
    man["physics"] = whole
    man["part_meta"] = {k: {a: b for a, b in (v or {}).items() if a != "physics"} for k, v in (man.get("part_meta") or {}).items()}
    for name, b in parts.items():
        man["part_meta"][name]["physics"] = b
    check(man)
    scan.manifest = man
    return scan


def stand_ins(parts):
    """[(name, why)] of the parts that have only their box."""
    return [(k, b["notes"]["stand_in"]) for k, b in parts.items() if "stand_in" in (b.get("notes") or {})]


def add_or_say_why(scan, log=print):
    """For the build: a scan whose blocks cannot be made is still written, and the log says why."""
    try:
        add(scan)
        b = {k: v["physics"] for k, v in scan.manifest["part_meta"].items() if "physics" in v}
        for name, why in stand_ins(b):
            log(f"  physics: {name} is {why}")
        b = b.values()
        log(f"  physics: {sum(x['movable'] for x in b)} things and {sum(not x['movable'] for x in b)} fixed parts, {sum(len(x['pieces']) for x in b)} pieces")
        return True
    except Exception as e:  # noqa: BLE001 - whatever goes wrong here must not cost the scan
        log(f"  physics: NOT written, the scan cannot be simulated: {type(e).__name__}: {e}")
        return False


# --- reading -----------------------------------------------------------------------------------------------------------


def _need(ok, text):
    if not ok:
        raise PhysicsError(text)


def _vector(v, what):
    try:
        a = np.array(v, float)
    except (TypeError, ValueError):
        a = np.zeros(0)
    _need(a.shape == (3,) and np.isfinite(a).all(), f"{what} is not three numbers")
    return a


def _check_pieces(pieces, what):
    _need(isinstance(pieces, list) and pieces, f"{what} has no pieces")
    _need(len(pieces) <= MAX_PIECES, f"{what} has {len(pieces)} pieces, at most {MAX_PIECES} are allowed")
    for i, p in enumerate(pieces):
        w = f"{what}, piece {i}"
        _need(isinstance(p, dict) and ("box" in p) != ("hull" in p), f"{w} is neither a box nor a hull")
        if "box" in p:
            _vector(p["box"].get("center"), w)
            ax = np.array([_vector(a, w) for a in p["box"].get("axes") or []])
            _need(ax.shape == (3, 3) and np.abs(ax @ ax.T - np.eye(3)).max() < 1e-3 and np.linalg.det(ax) > 0, f"{w}: its axes are not three right-handed unit vectors")
            _need((_vector(p["box"].get("half"), w) > 0).all(), f"{w} has no volume")
        else:
            q = np.array([_vector(a, w) for a in p["hull"]])
            _need(4 <= len(q) <= MAX_POINTS, f"{w} has {len(q)} points, 4 to {MAX_POINTS} are allowed")
            try:
                v = ConvexHull(q).volume
            except QhullError:
                v = 0.0
            _need(v > 1e-12 and _thickness(q) >= FLAT, f"{w} has no volume")


def _check_part(name, b):
    _check_pieces(b.get("pieces"), f"part {name}")
    if b.get("movable"):
        _need(isinstance(b.get("mass_kg"), (int, float)) and b["mass_kg"] > 0, f"part {name} has no mass")
        _vector(b.get("com"), f"part {name}: its centre of mass")
        _need(np.linalg.norm(_vector(b.get("start"), f"part {name}: its start")) <= 0.002 + 1e-9, f"part {name} starts more than 2 mm from where it was scanned")


def check(manifest) -> Dict[str, Any]:
    """{"physics": the whole scan's block, "parts": {name: block}} of a manifest, or PhysicsError with what is wrong."""
    w = manifest.get("physics")
    _need(w is not None, "the scan has no physics blocks: add them with `python -m teleop_recon physics <scan> -o <new scan>`")
    _need(w.get("version") == VERSION, f"the scan's physics blocks have version {w.get('version')}, this reader knows {VERSION}")
    n = _vector((w.get("table") or {}).get("normal"), "the table's normal")
    _need(abs(np.linalg.norm(n) - 1) < 1e-3, "the table's normal is not a unit vector")
    _check_tilt(n)
    _check_pieces(w["table"].get("pieces"), "the table")
    parts = {}
    for name, meta in (manifest.get("part_meta") or {}).items():
        b = (meta or {}).get("physics")
        if b is None:
            _need((meta or {}).get("kind") != "object", f"part {name} can move but has no physics block: write the blocks again")
            continue
        _check_part(name, b)
        parts[name] = b
    return {"physics": w, "parts": parts}


def read(decoded):
    """``check`` for a scan_file.DecodedScan, and whether its things can be numbered."""
    b = check(decoded.manifest)
    movable = [i for i, p in enumerate(decoded.parts) if (b["parts"].get(p.name) or {}).get("movable")]
    _need(len(movable) <= MAX_THINGS, f"the scan has {len(movable)} things that can move, at most {MAX_THINGS} are allowed")
    _need(not movable or movable[-1] < LAST_PLACE, f"a thing that can move is part {movable[-1] if movable else 0} of the file; its place must be under {LAST_PLACE}")
    return b


def to_scan(d) -> scan_file.Scan:
    """What was read, to be written again."""
    parts = [scan_file.Part(p.name, p.label, p.tag, p.positions, p.normals, p.uvs, p.indices, p.texture_png, p.class_texture_png, p.classes,
                            p.optional, p.unlit, p.max_mip_levels, p.texel_completed_share) for p in d.parts]
    return scan_file.Scan(d.scan_id, d.built_utc_ms, d.captured_utc_ms, d.joints, parts, d.environment, d.frame, d.manifest)


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python -m teleop_recon physics", description="Adds the physics blocks to a scan: a new file, the old one stays.")
    ap.add_argument("scan", help="a .tscan file")
    ap.add_argument("-o", "--out", required=True, help="the new file; it must not exist yet")
    a = ap.parse_args(argv)
    if os.path.exists(a.out):
        print(f"{a.out} is there already: nothing written", file=sys.stderr)
        return 1
    try:
        scan = add(to_scan(scan_file.load(a.scan)))
    except (OSError, PhysicsError, scan_file.ScanFormatError) as e:
        print(f"{a.scan}: {e}", file=sys.stderr)
        return 1
    size = scan_file.save(a.out, scan)
    b = check(scan.manifest)["parts"]
    for name, why in stand_ins(b):
        print(f"{name} is {why}")
    print(f"{a.out}: {size / 1e6:.2f} MB; {sum(x['movable'] for x in b.values())} things, {sum(not x['movable'] for x in b.values())} fixed parts, "
          f"{sum(len(x['pieces']) for x in b.values())} pieces, {sum((x.get('notes') or {}).get('prop', False) for x in b.values())} with an unseen foot")
    return 0


if __name__ == "__main__":
    sys.exit(main())
