"""The network's bodies set to the cameras, and the choice: which of them takes a part's place.

The network builds a whole body from one picture; its shape is good, its place, turn and size are off by a few per cent. Each
body is started from its own place and from the measured points, turned and set upright in several ways; the best starts by
the score of explain.py have their sides moved to where the pictures want them (sides.py), and the best end counts. A part gives
way only to its best body, and only where that explains the pictures clearly better, a second body has the same size, and most of
the depth pictures speak for it: a score alone also falls for a body of a wrong size. None is taken that reaches into the table,
which no picture shows. The bodies are fitted beside the scan as it is; then the largest gain goes first and the others are
scored, and asked, again beside what stands by then.
"""
import copy
import os
from dataclasses import dataclass, field
from itertools import combinations

import cv2
import numpy as np
from scipy.spatial import ConvexHull, QhullError
from scipy.spatial.transform import Rotation

from . import explain, sides
from .helpers import each

CLEARLY = 0.135          # a gain in the score over the scatter of things that are right
AGREE = 2                # another body of the part has every edge within so many tolerances (apart())
SPEAK = 0.75             # of the depth pictures, so many at least are explained better than by the part
UNDER_M = 0.010          # a body that reaches further under the table is not what stands on it
TRIANGLES = 8000         # a body is fitted, and kept, with so many
CRUMB = 0.02             # a loose piece under this share of the surface is a crumb
MOST = np.log(1.25)      # no side of a body goes further than this from its common size: the network's proportions are good
TURNS = 0, -15, 15, -30, 30, 90, 180, -90       # degrees: starts from the body's own place
TURNS_ON = 0, -15, 15                           # ... and from the measured points
BEST = 5                 # so many starts go on
AXES = 0, 30, 60         # degrees beside the smallest box: the ways a body is stretched along
AGAIN = 7                # degrees: the best is turned by this both ways and moved once more
BETTER = 0.005           # ... for as long as that brings so much
UPRIGHT = 20             # degrees: a body leaning less than this on a flat side is also tried standing on it
FLAT = np.cos(np.radians(4))
SNUG_M = .04, .03, .02, .02, .015, .012, .01, .008, .008, .006, .006, .006      # snug(): what counts as near, round by round
STEP = np.r_[np.full(3, .2), np.full(3, .03), .15]                              # ... and the most of a round: rad, m, log size
ROOM_M = 0.035           # the pictures are cut this much wider than the thing


@dataclass
class Choice:
    """A body in a part's place. gain: by how much the score falls, over the pictures that judge both; before and after: the
    scores of the part and of the body; body: its name; gone: other parts it stands for too."""
    V: np.ndarray
    F: np.ndarray
    gain: float
    before: float
    after: float
    body: str
    gone: list = field(default_factory=list)


# ------------------------------------------------------------------------------------------------------ one body
def light(V, F):
    """The body with TRIANGLES at most and without crumbs."""
    import open3d as o3d
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(np.asarray(V, float)), o3d.utility.Vector3iVector(np.asarray(F, np.int32)))
    m.merge_close_vertices(1e-5)
    m.remove_degenerate_triangles()
    m.remove_duplicated_triangles()
    if len(m.triangles) > TRIANGLES:
        m = m.simplify_quadric_decimation(TRIANGLES)
    piece, _, area = m.cluster_connected_triangles()
    piece, area = np.asarray(piece), np.asarray(area)
    m.remove_triangles_by_mask(area[piece] < CRUMB * area.sum())
    m.remove_unreferenced_vertices()
    return np.asarray(m.vertices), np.asarray(m.triangles).astype(np.int64)


def turn(V, degrees):
    c = (V.min(0) + V.max(0)) / 2
    return (V - c) @ Rotation.from_euler("z", degrees, degrees=True).as_matrix().T + c


def onto(V, Q):
    """The body as a whole on the measured points Q: its size from their spread, middle on middle."""
    a, b = np.percentile(V, [2, 98], 0), np.percentile(Q, [2, 98], 0)
    k = np.clip(np.median((b[1] - b[0]) / np.maximum(a[1] - a[0], 1e-4)), .4, 2.5)
    return (V - a.mean(0)) * k + b.mean(0)


def snug(V, F, Q):
    """The body with place, turn, tilt and one size such that its surface lies on the measured points Q."""
    import open3d as o3d
    V, points = V.copy(), o3d.core.Tensor(np.asarray(Q, np.float32))
    for cut in SNUG_M:
        a = explain.caster([(V, F)]).compute_closest_points(points, nthreads=2)
        C, N = a["points"].numpy().astype(float), a["primitive_normals"].numpy().astype(float)
        v = Q - C
        far, side = np.linalg.norm(v, axis=1), np.sign((v * N).sum(1))
        N = np.where((far > 1e-5)[:, None], v / np.maximum(far, 1e-9)[:, None] * np.where(side == 0, 1, side)[:, None], N)
        r = (v * N).sum(1)
        w = 1 / (1 + (r / cut) ** 2) ** 2
        c = V.mean(0)
        q = C - c
        J = np.c_[np.cross(q, N), N, (q * N).sum(1)]
        hold = np.r_[np.full(3, (.003 / .3) ** 2), np.full(3, 1e-5), (.003 / .3) ** 2]
        x = np.linalg.solve((J * w[:, None]).T @ J + len(Q) * np.diag(hold), (J * w[:, None]).T @ r)
        x = np.clip(x, -STEP, STEP)
        V = (V - c) @ Rotation.from_rotvec(x[:3]).as_matrix().T * np.exp(x[6]) + c + x[3:6]
    return V


def upright(V):
    """The body set on the flat side of its hull it nearly stands on, None without one or when it stands there already."""
    try:
        h = ConvexHull(V)
    except QhullError:
        return None
    N, T = h.equations[:, :3], V[h.simplices]
    area = np.linalg.norm(np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]), axis=1) / 2
    i = np.nonzero(-N[:, 2] > np.cos(np.radians(UPRIGHT)))[0]
    if not len(i):
        return None
    flat = (N[i] @ N[i].T > FLAT) @ area[i]
    k = int(np.argmax(flat))
    if flat[k] < .15 * area[i].sum():
        return None
    n = ((N[i] @ N[i][k] > FLAT) * area[i]) @ N[i]
    n /= np.linalg.norm(n)
    axis = np.cross(n, [0, 0, -1.])
    s = np.linalg.norm(axis)
    if s < .002:
        return None
    c = V.mean(0)
    out = (V - c) @ Rotation.from_rotvec(axis / s * np.arcsin(s)).as_matrix().T + c
    out[:, 2] += V[:, 2].min() - out[:, 2].min()
    return out


def uneven(A, B):
    """How unevenly B is A stretched: the largest of the three log sizes from their middle one; the common size itself may go to
    1.4 times before it counts as much as MOST."""
    M = np.linalg.lstsq(np.c_[A - A.mean(0), np.ones(len(A))], B, rcond=None)[0][:3]
    q = np.log(np.maximum(np.linalg.svd(M)[1], 1e-6))
    return float(max(np.abs(q - q[1]).max(), abs(q[1]) * 2 / 3))


def moved(region, points, ground, V, F):
    """The body moved by the pictures (sides.py) in several ways: with one size, and with three along each of AXES."""
    box = cv2.minAreaRect(V[:, :2].astype(np.float32))[2]
    ways = [sides.moved(region, points, ground, V, F, box, one=True)] + [sides.moved(region, points, ground, V, F, box + a) for a in AXES]
    return [B for B in ways if B is not None and uneven(V, B) <= MOST]


def placed(region, points, ground, V, F, Q):
    """(V, F) of a body of the network, light and where the score is best. Q: measured points of the thing."""
    V, F = light(V, F)

    def scores(L):
        scenes = [[(A, F)] for A in L]
        return [explain.total(e) for e in region.frame(scenes).scores(scenes)]
    starts = []
    for V0, turns in ((V, TURNS), (onto(V, Q), TURNS_ON)):
        for a in turns:
            A = turn(V0, a)
            starts += [A, snug(A, F, Q)]
    starts = [A for A in starts if uneven(V, A) <= MOST] or starts
    starts += [B for B in map(upright, starts) if B is not None]
    ends = []
    for i in np.argsort(scores(starts))[:BEST]:
        ends += [starts[i], *moved(region, points, ground, starts[i], F)]
    q = scores(ends)
    i = int(np.argmin(q))
    least, best = q[i], ends[i]
    for _ in range(2):
        ends = [B for a in (-AGAIN, AGAIN) for B in moved(region, points, ground, turn(best, a), F) if uneven(V, B) <= MOST]
        if not ends:
            break
        q = scores(ends)
        i = int(np.argmin(q))
        if q[i] > least - BETTER:
            break
        least, best = q[i], ends[i]
    return best.astype(np.float32).astype(float), F


# ------------------------------------------------------------------------------------------------------ may it be taken
def apart(A, B):
    """The largest difference between the edges of two bodies, in tolerances: 3 mm, or 2 % of B's edge where that is more. The
    edges are those of the smallest upright box round A or round B, whichever makes them more alike."""
    out = []
    for V in (A, B):
        a = np.radians(cv2.minAreaRect(V[:, :2].astype(np.float32))[2])
        U = np.array([[np.cos(a), np.sin(a), 0], [-np.sin(a), np.cos(a), 0], [0, 0, 1]])
        p, q = np.ptp(A @ U.T, axis=0) * 1000, np.ptp(B @ U.T, axis=0) * 1000
        out.append(float((np.abs(p - q) / np.maximum(3, .02 * q)).max()))
    return min(out)


def speaking(old, new):
    """The share of the depth pictures that new explains better than old (both from one scores()), of those that judge both."""
    better = []
    for k in old:
        if k[0] == "depth" and k in new:
            now = {e[0]: e[1] / e[2] for e in new[k]}
            better += [e[1] / e[2] > now[e[0]] for e in old[k] if e[0] in now]
    return float(np.mean(better)) if better else 0.0


# ------------------------------------------------------------------------------------------------------ one table
@dataclass
class Place:
    """A doubted part, and the cut-outs that are one body with its own."""
    part: str
    seed: int
    seeds: list
    P: np.ndarray        # the measured points of them all, and the parts made of them


def places(case, belongs, bodies):
    """The doubted parts, those that are one body as one: the one with the largest cut-out speaks for it."""
    by, seeds, out, gone = {n: i for i, n in case.name.items()}, {s.id: s for s in case.seeds}, [], set()
    for part in sorted(case.doubted, key=lambda n: -len(seeds[by[n]].P)):
        i = by[part]
        if i in gone:
            continue
        one = [k for k in sorted({i, *belongs.get(i, ())}) if k in seeds and k not in gone]
        gone |= set(one)
        P = np.concatenate([seeds[k].P for k in one] + [bodies[k][0] for k in one if k in bodies])
        out.append(Place(part, i, one, P))
    return out


def with_masks(case, masks):
    """case.inputs with the new masks {seed id: [(view's name, mask, ignore)]}; a cut-out without new ones keeps its own."""
    from ..prim import PinView
    views, out = {}, dict(case.inputs)
    for L in case.inputs.values():
        for v, _, _ in L:
            views.setdefault(v.name, v)
    for i, L in masks.items():
        old, new = {v.name: (v, g) for v, _, g in case.inputs.get(i, [])}, []
        for name, m, ignore in L:
            v = views.get(name) or PinView(*(case.views[name][k] for k in ("name", "group", "K", "T", "w", "h")))
            if m.shape != (v.h, v.w):
                raise ValueError(f"the mask of cut-out {i} in '{name}' is {m.shape}, the picture {(v.h, v.w)}")
            before, g = old.get(name, (None, None))
            unseen = getattr(before, "unseen", None)
            if unseen is not None:              # what the scan ignores only because its own mask missed it by the depth counts
                ignore = ignore & ~(g & ~unseen) | unseen
            new.append((PinView(v.name, v.group, v.K, v.T, v.w, v.h), m, ignore & ~m))
        if new:
            out[i] = new
    return out


class Table:
    """The case with the new masks and the bodies that stand on it now."""

    def __init__(self, case, inputs, bodies):
        self.case, self.inputs, self.seeds = case, inputs, {s.id: s for s in case.seeds}
        self.stand(bodies)

    def stand(self, bodies):
        self.bodies, self.trust = bodies, explain.trusted(self.case, bodies, self.inputs)

    def region(self, place):
        room = np.array([np.percentile(place.P, .5, 0) - ROOM_M, np.percentile(place.P, 99.5, 0) + ROOM_M])
        return explain.around(self.case, [self.seeds[i] for i in place.seeds], self.bodies, self.inputs, self.trust, also=[room])

    @staticmethod
    def judged(region, V, F):
        """(gain, before, after, speaking()) of the body in place of what the region has now."""
        scenes = [region.scene, [(V, F)]]
        a, b = region.frame(scenes).scores(scenes)
        return float(explain.gain(a, b)), explain.total(a), explain.total(b), speaking(a, b)

    def fitted(self, place, V, F):
        region = self.region(place)
        points, P = sides.measured(region), place.P
        Q = np.concatenate([p[0] for p in points]) if points else np.zeros((0, 3))
        Q = Q[((Q > np.percentile(P, .5, 0) - .015) & (Q < np.percentile(P, 99.5, 0) + .015)).all(1)]
        if len(Q) <= 100:
            Q = P[::max(1, len(P) // 2000)]
        V, F = placed(region, points, sides.floor(region), V, F, Q)
        return V, F, self.judged(region, V, F)


_TABLE = None            # a worker process' own


def _start(table):
    global _TABLE
    _TABLE = table


def _fitted(job):
    return _TABLE.fitted(*job)


def _all_fitted(table, jobs, workers):
    """Table.fitted of every job. Each stands for itself, so how many processes share them changes nothing."""
    workers = min(workers, len(jobs))
    if workers <= 1:
        return [table.fitted(*j) for j in jobs]
    was = os.environ.get("OMP_NUM_THREADS")
    os.environ["OMP_NUM_THREADS"] = "2"         # read by a new process when it starts: they share the cores already
    try:
        return each(_fitted, jobs, workers, _start, table)
    finally:
        if was is None:
            del os.environ["OMP_NUM_THREADS"]
        else:
            os.environ["OMP_NUM_THREADS"] = was


def choose(case, masks, belongs, bodies, workers=8, log=print):
    """{part name: Choice} of the doubted parts that give way, the largest gain first; log hears once why a better body wasn't taken.

    masks    {seed id: [(view's name, mask, ignore)]}: whole outlines, in place of the scan's own
    belongs  {seed id: [seed ids that are one body with it]}
    bodies   {part name: {body's name: (V, F)}}: the network's, in the base frame
    """
    small = copy.copy(case)                     # the workers need no pictures
    small.views = {n: {k: v[k] for k in v if k not in ("jpg", "depth_png", "valid")} for n, v in case.views.items()}
    table = Table(small, with_masks(case, masks), explain.bodies_of(case))
    todo = places(case, belongs, table.bodies)
    jobs = [(p, n) for p in todo for n, (_, F) in sorted(bodies.get(p.part, {}).items()) if len(F) > 50]
    done = _all_fitted(table, [(p, *bodies[p.part][n]) for p, n in jobs], workers)
    left = {}                                   # {part: (its place, {body's name: [V, F, what judged() says]})}
    for (p, n), x in zip(jobs, done):
        left.setdefault(p.part, (p, {}))[1][n] = list(x)
    for p in todo:
        log(f"[{p.part}] doubted, " + (", ".join(f"body {n} gains {x[2][0]:.2f}" for n, x in left[p.part][1].items()) if p.part in left else "no body"))
    out, kept = {}, {}                          # kept: {part: why its best body, with gain enough, was last refused}
    while left:
        may = {}                                # {part: (gain, body's name, apart() of the nearest other)} of those that could go now
        for part, (_, own) in left.items():
            name = max(own, key=lambda n: own[n][2][0])
            g, _, _, share = own[name][2]
            if g <= CLEARLY:
                continue
            near = min((apart(own[b][0], own[a][0]) for a, b in combinations(own, 2) if name in (a, b)), default=np.inf)
            under = -float((own[name][0] @ np.asarray(case.plane[0], float) + case.plane[1]).min())
            no = []
            if near > AGREE:
                no.append(f"the nearest other body's edges are {near:.2f} tolerances off, more than {AGREE}" if len(own) > 1 else "there is no second body")
            if share < SPEAK:
                no.append(f"only {share:.0%} of the depth pictures speak for it, less than {SPEAK:.0%}")
            if under > UNDER_M:
                no.append(f"it reaches {under * 1000:.0f} mm under the table")
            if no:
                kept[part] = f"body {name} gains {g:.2f} but isn't taken: " + "; ".join(no)
            else:
                may[part] = g, name, near
        if not may:
            break
        part = max(may, key=lambda k: may[k][0])
        name, near = may[part][1:]
        p, own = left.pop(part)
        kept.pop(part, None)
        V, F, (g, before, after, share) = own[name]
        out[part] = Choice(V, F, g, before, after, name, [case.name[i] for i in p.seeds if i in case.name and case.name[i] != part])
        log(f"[{part}] body {name} takes its place: score {before:.2f} -> {after:.2f}, gain {g:.2f}, "
            f"the nearest other body {near:.2f} tolerances off, {share:.0%} of the depth pictures for it")
        table.stand({**{i: b for i, b in table.bodies.items() if i not in p.seeds}, p.seed: (V, F)})
        for q, others in left.values():
            region = table.region(q)
            for x in others.values():
                x[2] = table.judged(region, x[0], x[1])
    for part, why in kept.items():
        log(f"[{part}] {why}")
    return out
