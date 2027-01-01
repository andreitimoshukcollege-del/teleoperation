"""What stands on the table that the scan doesn't have: a rough shape at once, from what ``state`` leaves over, and whether a person
is over the table.

Both cameras' pixels in front of all that is known go into one map of the table seen from above. What hangs together there is a group.
A group is a new thing when it is wide and high enough for one, stands on the table or on a known thing, stands still for several
pairs, isn't the robot's edge and isn't joined to what comes in from outside the table. Rather a second late than a thing nobody put
there.

One that is no longer where it was listed is looked for: it stays in the list as "unsure", and the next group that comes to rest and has
its shape is it, under the same number and with the move between the two. It leaves the list when nothing is left that could be it.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from functools import partial
from itertools import combinations

import cv2
import numpy as np
from scipy.spatial import ConvexHull, QhullError, cKDTree        # report.convex's too: loaded now, not with the first new thing

from .report import GONE, MOVED, THERE, UNSURE, convex, new_thing, unsure
from .state import pause
from .view import table_top

CELL_M = 0.006              # of the map; what is nearer to each other than about two of them is one group
MARGIN_M = 0.15             # the map goes this far beyond the table
OUTSIDE_M = 0.10            # what reaches this far beyond the table's edge comes from outside; a thing may hang over it
LOW_M, HIGH_M = 0.006, 0.60                     # above the table's top: below this it can't be told from it
AREA_M2 = 4e-4              # a group smaller than this in every camera is noise
WIDE_M, TALL_M = 0.012, 0.010                   # a thing is at least so wide and stands out so much
STILL = 0.7                 # this share of a group stands still
STEP_M = 0.005              # ... and its middle moves no more than this from pair to pair
PAIRS, STAND_S = 3, 0.35    # ... over so many pairs and so long
WAIT_S = 3.0                # so long it may still be a known thing that is missing
LARGER, SMALLER = 1.3, 0.6  # it may be when it is no larger than this times the thing, and as only a part of it is seen, no smaller than this
CRUMB_M2 = 2.5e-3           # ... but so little may be a piece of any larger one: a dark or shining thing is measured in patches
LONGER = 1.2                # no two points of a thing are further apart than its farthest two, however it lies: times this, for the scan's errors
FLATTER = 0.6               # ... and no thing is lower than it is thin: times this
REST_M = 0.035              # its lowest reading is at most this far above what it stands on
BESIDE_PX = 4               # this near the robot's pixels it may be the robot
BESIDE = 0.03               # ... when this share of its pixels are
PERSON_M2 = 2e-3            # so much that moves, or comes from outside, is a person
RIM_M = 0.015               # what stands out no further than this from a thing that moved is that thing, not quite where it was found; and from one
                            # that stands, a side of it that was covered when the scan was made
THICK_M = 0.004             # a hull thinner than this gets so thick: seen from one side a thing is a sheet, and nothing collides with one
SHIFTED = 0.3               # so much of a new thing's pixels no longer in front of what is known: it isn't quite there any more, and is looked for
LEFT = 0.6                  # ... and so much: nothing of it is there
BACK = 0.15                 # ... and so little again: it never left
PUSHED_M = 0.008            # its middle this far from where it was, and as much of it seen as before: it was pushed a little
SAME_SEEN = 0.15            # ... as much as before: to this share
GRACE_S = 1.5               # looked for so long after the last moment something could be it: PAIRS at 5 a second and STAND_S, twice over;
                            # with slow pictures state.pause
END_S = 12.0                # ... and never longer than this: the slowest in the recorded runs took 7.8 s to be let go and to stand again
PART, WHOLE = 0.3, 2.5      # a group of this share of its area, up to so many times it, could be it or a part of it, in a gripper too
NEAR_M = 0.12               # it is pushed no further than this while the robot hides it from every camera
FIT_M = 0.002               # its shape and a group's lie so far from each other at most, on average: in the recorded runs 0.8 to 0.9 mm
                            # of the same thing, and more than this of any other
BULK = 1.4                  # ... and the one's hull is at most so many times as large as the other's
FAR_M = 0.012               # ... and the worst twentieth no more than this
ALIKE_M = 0.0007            # two turns whose distances differ by less than this can't be told apart
TURNS, APART = 36, np.radians(20)               # turns tried about the vertical; two that are nearer than this are one
TOLD = 7                    # other poses told at most: a reader holds eight
ERROR_MM, ERROR_DEG = 2.0, 2.0                  # one sigma of a new thing's move: two looks at a thing that rests, through its hulls
GAP_M, FEW = 0.030, 0.02    # what lies over a gap of this height and is so small a share of a group is no part of the thing
MISSED_S = 1.0              # a group not seen so long starts again; with slow pictures state.pause
COVER_PX, COVER_M = 4, 0.02  # a point so far behind the nearest thing in its square of the colour picture is not what that picture shows there
LIGHTER = 0.1               # so much nearer the scan's light (|ln|) a picture is when its colours replace those of an earlier one


def _size(P, floor=None):
    """The three sides of the box round points that stands upright, the shortest first."""
    return np.sort([*cv2.minAreaRect(P[:, :2].astype(np.float32))[1], P[:, 2].max() - (P[:, 2].min() if floor is None else floor)])


def _long(P):
    """How far the farthest two points are from each other, without the outermost hundredth each way: strays."""
    P = P[::len(P) // 2000 + 1]
    lo, hi = np.percentile(P, (1, 99), 0)
    P = P[((P >= lo) & (P <= hi)).all(1)]
    return float(np.ptp(P @ DIRECTIONS, axis=0).max()) if len(P) else 0.0


def _directions(n=200):
    """(3, n) unit vectors spread over the half sphere, about 10 degrees apart: a length is told to 1 %."""
    z, a = (np.arange(n) + 0.5) / n, np.arange(n) * np.pi * (3 - 5 ** 0.5)
    return np.array([np.cos(a) * np.sqrt(1 - z * z), np.sin(a) * np.sqrt(1 - z * z), z])


DIRECTIONS = _directions()


def _front(v):
    """The depth of the nearest thing in each COVER_PX square of the colour picture, as the depth picture has it, m; inf: none. The two
    lenses stand a few cm apart, so behind an edge the one sees what the other doesn't."""
    d = v.depth if v.robot_depth is None else np.where(np.isfinite(v.robot_depth), v.robot_depth, v.depth)      # depth is 0 on the robot
    every = np.zeros(d.shape, bool)
    every[::2, ::2] = True
    X = v.points(every, d)[0] @ v.T_rgb[:3, :3].T + v.T_rgb[:3, 3]
    x, y, z = (X[X[:, 2] > 0] @ v.K_rgb.T).T
    h, w = (n // COVER_PX + 1 for n in v.rgb.shape[:2])
    x, y = np.floor(x / z / COVER_PX).astype(int), np.floor(y / z / COVER_PX).astype(int)
    m = (x >= 0) & (y >= 0) & (x < w) & (y < h)
    out = np.full(h * w, np.inf)
    np.minimum.at(out, (y * w + x)[m], z[m])
    return cv2.erode(out.reshape(h, w), np.ones((3, 3), np.uint8))         # a square further: neither the robot's place nor the lens's is that exact


def _colours(P, cam, views, fronts):
    """(n, 3) red, green, blue of points, each from the colour picture of the camera that saw it (cam: which of views); one outside of
    it, or behind something there, has its nearest neighbour's. fronts: {which of views: its _front}, filled here. None: no picture has any."""
    out, has = np.zeros((len(P), 3), np.uint8), np.zeros(len(P), bool)
    for n, v in enumerate(views):
        i = np.flatnonzero(cam == n)
        if v.rgb is None or not len(i):
            continue
        X = P[i] @ v.T_rgb[:3, :3].T + v.T_rgb[:3, 3]
        x, y, z = (X @ v.K_rgb.T).T
        i, x, y, z = (a[z > 0] for a in (i, x, y, z))
        x, y = np.round(x / z).astype(int), np.round(y / z).astype(int)
        m = (x >= 0) & (y >= 0) & (x < v.rgb.shape[1]) & (y < v.rgb.shape[0])
        out[i[m]] = v.rgb[y[m], x[m]]
        if n not in fronts:
            fronts[n] = _front(v)
        has[i[m]] = out[i[m]].any(1) & (z[m] < fronts[n][y[m] // COVER_PX, x[m] // COVER_PX] + COVER_M)    # quite black: beyond the straightened picture's edge
    if not has.any():
        return None
    if not has.all():
        out[~has] = out[has][cKDTree(P[has]).query(P[~has])[1]]
    return out


def _light(v):
    """How far the light of a colour picture is from that of the scan's own, as |ln| of what most pixels were multiplied by; 0: can't tell."""
    if v.rgb is None or v.rgb_ref is None or v.rgb.shape != v.rgb_ref.shape:
        return 0.0
    now, ref = (x[::8, ::8].astype(np.float32) for x in (v.rgb, v.rgb_ref))
    m = ref.any(2) & (ref.max(2) < 250)
    return float(abs(np.median(np.log((now[m].sum(1) + 3) / (ref[m].sum(1) + 3))))) if m.any() else 0.0


def _stray(z, beside):
    """From which height on the points of a group are no part of the thing: over a gap, and few or most of them beside the robot. inf: none."""
    o = np.argsort(z)
    z = z[o]
    for i in np.flatnonzero(np.diff(z) > GAP_M) + 1:
        if len(z) - i < FEW * len(z) or beside[o[i:]].mean() > 0.5:
            return z[i]
    return np.inf


def _hull(P, rest):
    """The closed hull of points and of where they stand, never a sheet."""
    P = np.concatenate([P, np.c_[P[:, :2], np.full(len(P), rest)]])
    n = np.linalg.svd(P - P.mean(0), full_matrices=False)[2][2]
    if np.ptp(P @ n) < THICK_M:
        P = np.concatenate([P - n * THICK_M / 2, P + n * THICK_M / 2])
    return convex(P)


def _bulk(P, rest):
    return ConvexHull(_hull(P, rest)[0]).volume


def _planes(V):
    """(m, 4) outward planes of the hull of points, those that are nearly the same once."""
    E = ConvexHull(V).equations
    return E[np.unique(np.round(E * (20, 20, 20, 1000)), axis=0, return_index=True)[1]]


def _off(X, E):
    """Of points (k, n, 3): how far outside (+) or inside the hull with planes E, and the normal of the nearest one."""
    d = X @ E[:, :3].T + E[:, 3]
    i = d.argmax(-1)
    return np.take_along_axis(d, i[..., None], -1)[..., 0], E[i, :3]


def _about_z(a):
    a = np.atleast_1d(a)
    R = np.zeros((len(a), 3, 3))
    R[:, 0, 0] = R[:, 1, 1] = np.cos(a)
    R[:, 1, 0] = np.sin(a)
    R[:, 0, 1] = -R[:, 1, 0]
    R[:, 2, 2] = 1
    return R


def _angle(A, B):
    return float(np.arccos(np.clip((np.trace(A[:3, :3].T @ B[:3, :3]) - 1) / 2, -1, 1)))


LYING = [np.eye(3), *(np.array(R, float) for R in ([[1, 0, 0], [0, 0, -1], [0, 1, 0]], [[1, 0, 0], [0, 0, 1], [0, -1, 0]], [[0, 0, 1], [0, 1, 0], [-1, 0, 0]],
                                                   [[0, 0, -1], [0, 1, 0], [1, 0, 0]], [[1, 0, 0], [0, -1, 0], [0, 0, -1]]))]    # on each of its six sides


@dataclass
class _Move:
    """Where a new thing went: T moves its first shape there."""
    T: np.ndarray
    off: float                                  # how far the two shapes lie apart, m
    others: list = field(default_factory=list)  # the turns that fit as well
    free_axis: tuple = None


def _fit(P, rest, Q, rest_to, last, whole=True):
    """The move that brings points P, that stood on rest, onto Q, that stand on rest_to, or None: another shape. last: the move before, for
    the choice between turns that fit alike. whole: Q is seen from every side that P was, so P has to lie on Q as well.
    A point lies as deep in the one's hull as in the other's, whichever side each was seen from."""
    def foot(X, z):
        lo, hi = X.min(0), X.max(0)
        return np.r_[(lo[:2] + hi[:2]) / 2, z]

    thin = lambda X: X[np.linspace(0, len(X) - 1, min(len(X), 120)).round().astype(int)]
    try:
        VP, VQ = _hull(P, rest)[0], _hull(Q, rest_to)[0]
        if whole and not 1 / BULK < ConvexHull(VP).volume / ConvexHull(VQ).volume < BULK:
            return None
        EQ, c1 = _planes(VQ - foot(VQ, rest_to)), foot(VQ, rest_to)
        B = thin(Q) - c1
        deep_q = _off(B[None], EQ)[0]
        best = None
        for L in LYING:
            c0 = foot(VP, rest)
            V = (VP - c0) @ L.T
            c = foot(V, V[:, 2].min())
            if whole and abs(np.ptp(V[:, 2]) - np.ptp(VQ[:, 2])) > FAR_M:
                continue                        # not as high on this side
            EP, A = _planes(V - c), (thin(P) - c0) @ L.T - c
            deep_p = _off(A[None], EP)[0]
            a, xy = np.arange(TURNS) * 2 * np.pi / TURNS, np.zeros((TURNS, 2))

            def look():
                R, t = _about_z(a), np.c_[xy, np.zeros(TURNS)][:, None]
                X = A @ R.transpose(0, 2, 1) + t
                Y = (B - t) @ R
                (d, n), (e, m) = _off(X, EQ), _off(Y, EP)
                return R, X, d - deep_p, n, e - deep_q, m

            def cost():
                _, _, d, _, e, _ = look()
                (m, w), (n, v) = ((np.abs(x).mean(1), np.percentile(np.abs(x), 95, 1)) for x in (e, d))
                return (np.maximum(m, n), np.maximum(w, v)) if whole else (m, w)

            for turn in (False, True):          # first only moved, at each of the turns; then turned as well
                for _ in range(6):
                    R, X, d, n, e, m = look()
                    # the planes of the one from the points of the other, and the other way round: both in x, y and the turn
                    nx = np.einsum("kij,knj->kni", R, m)
                    J1 = np.stack([n[..., 0], n[..., 1], n[..., 1] * (X[..., 0] - xy[:, None, 0]) - n[..., 0] * (X[..., 1] - xy[:, None, 1])], -1)
                    Z = B - np.c_[xy, np.zeros(TURNS)][:, None]
                    J2 = -np.stack([nx[..., 0], nx[..., 1], nx[..., 1] * Z[..., 0] - nx[..., 0] * Z[..., 1]], -1)
                    J, y = (np.concatenate([J1, J2], 1), np.concatenate([d, e], 1)) if whole else (J2, e)
                    w = 1 / np.maximum(np.abs(y), 0.002)                                    # a stray counts little
                    k = 3 if turn else 2
                    J = J[..., :k]
                    s = -np.linalg.solve(np.einsum("kni,kn,knj->kij", J, w, J) + np.eye(k) * 1e-3 * np.r_[1, 1, 1e-2][:k], np.einsum("kni,kn,kn->ki", J, w, y)[..., None])[..., 0]
                    xy = xy + np.clip(s[:, :2], -0.02, 0.02)
                    if turn:
                        a = a + np.clip(s[:, 2], -0.2, 0.2)
                if not turn:
                    round_ = cost()[0]
            off, worst = cost()
            off = np.where(worst < FAR_M, off, np.inf)
            i = int(off.argmin())
            if off[i] < FIT_M and (best is None or off[i] < best[0] - 2 * ALIKE_M):
                move = np.tile(np.eye(4), (TURNS, 1, 1))
                move[:, :3, :3] = _about_z(a) @ L
                move[:, :3, 3] = c1 + np.c_[xy, np.zeros(TURNS)] - (_about_z(a) @ (L @ c0 + c)[:, None])[..., 0]
                best = off[i], off, move, (round_ < round_.min() + 2 * ALIKE_M).mean() > 0.8 and round_.min() < FIT_M, c1 + np.r_[xy[i], 0]
            if best is not None and best[0] < 0.75 * FIT_M:
                break                           # it stands as it stood: no need to turn it over
    except (np.linalg.LinAlgError, QhullError, ValueError):
        return None
    if best is None:
        return None
    least, off, move, turns, middle = best
    those = []
    for i in sorted(range(TURNS), key=lambda i: off[i]):
        if off[i] < least + ALIKE_M and all(_angle(move[i], M) > APART for M in those):
            those.append(move[i])
    those.sort(key=lambda M: _angle(M, last))
    if not turns:
        return _Move(those[0], float(least), those[1:TOLD + 1])
    i = min((i for i in range(TURNS) if off[i] < least + 2 * ALIKE_M), key=lambda i: _angle(move[i], last))
    return _Move(move[i], float(least), [], (middle, np.array([0.0, 0, 1])))


@dataclass
class _Track:
    cells: np.ndarray                           # of the map
    points: np.ndarray
    area: float
    rest: float                                 # what it stands on, z
    since: float
    last: float
    middle: np.ndarray
    pixels: dict = field(default_factory=dict)  # {camera: where it is in the picture}
    colours: np.ndarray = None                  # of points, red first; None: there was no colour picture
    light: float = 0                            # _light of the picture they came from: a camera that has just started, or a lamp, changes it
    pairs: int = 1
    middles: dict = field(default_factory=dict)  # {cameras: the middle of what they last saw of it}: slow ones see it in turn, each another side
    id: int = 0
    out: dict = None
    may: set = field(default_factory=set)       # the missing known things it could be, by their place in the scene
    empty: int = 0                              # so many times running its place was empty, or partly
    off: int = 0                                # ... or its middle was elsewhere
    lost: float = None                          # looked for since then; None: it is where its points are
    gone: bool = False                          # ... and nothing of it is there any more
    claimed: bool = False                       # most of what is measured of it is a known thing's that one look alone put there
    maybe: float = 0                            # when something could last be it
    home: tuple = None                          # once it was moved: the points it had before, and what it stood on
    move: _Move = None                          # ... and from there to where it is
    shape: tuple = (None,)                      # its points, their _size, how high they reach and how far they lie apart


class New:
    """step() with every pair, after ``state.States``: (new things as the report has them, person)."""

    def __init__(self, scene):
        V = np.concatenate([p.V[p.F].reshape(-1, 3) for p in scene.parts if p.kind == "support"] or [np.zeros((0, 3))])
        self.scene, self.tracks, self.count, self.cams = scene, [], 0, {}
        self.slow = 0.0                         # state.pause of these cameras
        self.deepest = {}                       # {camera: the farthest each of its pixels ever measured twice running, m}
        self.sides = {}                         # the planes of the known things' hulls
        self.sizes, self.near, self.rough_box, self.since, self.moves, self.seen_any = {}, {}, {}, {}, False, False   # since: when a known thing went missing
        self.loose = []                         # what hangs together in the last pictures, groups or not: (cells, area)
        self.ok = len(V) > 0
        if not self.ok:
            return
        self.top = table_top(scene)
        self.lo = V[:, :2].min(0) - MARGIN_M
        self.shape = tuple(np.ceil((V[:, :2].max(0) + MARGIN_M - self.lo) / CELL_M).astype(int))
        table = np.zeros(self.shape, np.uint8)
        hull = cv2.convexHull(((V[:, :2] - self.lo) / CELL_M).astype(np.float32)[:, ::-1])
        cv2.fillConvexPoly(table, hull.round().astype(np.int32), 1)
        self.table = table > 0
        r = round(OUTSIDE_M / CELL_M)
        self.outside = cv2.dilate(table, np.ones((2 * r + 1,) * 2, np.uint8)) == 0

    def step(self, cams, unexplained, things, t, sought=frozenset(), once=(), standing=frozenset()):
        """cams: state's; things: the report's, in the scene's order; sought: ``States.sought``: while one is, what could be it waits;
        once: ``States.placed_once``: where these stand isn't sure, so it says nothing against a new thing;
        standing: ``States.seen_standing``: of these only what is right beside them may be a part, where they made a step."""
        if not self.ok:
            return [], False
        self.cams.update({c.v.cam: c for c in cams})
        self.slow = pause(self.cams.values(), t)
        px = self._pixels(cams, unexplained)
        groups, person = self._groups(px) if px is not None else ([], np.zeros(self.shape, bool))
        self._taken(cams, unexplained, t, once)
        # what one look alone placed is as good as missing, also while it is hidden there
        gone = {i: th.state == GONE for k, (i, th) in enumerate(zip(self.scene.objects, things)) if th.state in (GONE, UNSURE) or k in once}
        self.since = {i: self.since.get(i, t if self.seen_any else -np.inf) for i in gone}
        self.seen_any = True
        # one that is unsure for long stands where it was; two that touched may be one thing the scan has in two
        missing = [((i,), gone[i], t0) for i, t0 in self.since.items()]
        missing += [(a + b, ga or gb, max(ta, tb)) for (a, ga, ta), (b, gb, tb) in combinations(missing, 2) if self._touch(*a, *b)]
        recent = [m for m in missing if all(gone[i] or i in sought or t - self.since[i] < WAIT_S for i in m[0])]
        # round these nothing is new: a thing that moved, and a finished part that isn't quite what stands there
        moved = [i for i, th in zip(self.scene.objects, things) if i not in gone and
                 (th.state == MOVED or self.scene.parts[i].built and th.state == THERE)]
        # found there. One that is looked for has left its place: only a thing that it could have been takes it off the list
        found = lambda k: any(self._rim(k.points, i, SHIFTED) for i in k.may - set(gone)) if k.lost is not None else \
            any(self._rim(k.points, i) for i in {*moved, *(k.may - set(gone))})
        self.tracks = [k for k in self.tracks if not found(k)]
        for g in groups:
            bare, here = g.pop("bare"), [i for i in self.scene.objects if i not in gone]
            if not any(self._rim(g["points"], i) for i in moved) and not self._uncovered(g["points"], bare, here):
                self._follow(g, recent, t, sought)
        self._look_for(cams, t, bool(person.any()))
        self.tracks = [k for k in self.tracks if k.id or t - k.last < max(MISSED_S, self.slow)]
        touched = lambda k: (k.cells & person).any()
        for k in self.tracks:
            if k.id and k.out is None and not touched(k):
                k.out = new_thing(k.id, k.points, _hull(k.points, k.rest), colours=k.colours, move=k.move and dict(
                    T=k.move.T, others=k.move.others, error_mm=ERROR_MM, error_deg=ERROR_DEG, free_axis=k.move.free_axis))
            if k.id:
                k.may = {i for which, *_ in missing if self._alike(k, which)
                         and all(i not in standing or self._rim(k.points, i, SHIFTED) for i in which) for i in which}
        return ([unsure(k.out) if k.lost is not None or k.claimed else dict(k.out, could_be=[self.scene.parts[i].name for i in sorted(k.may)])
                 for k in self.tracks if k.out is not None and (k.lost is not None or not touched(k))], bool(person.any()))

    def standing(self):
        """(points, the height it stands on, since when) of each new thing that isn't looked for: a known one seen later elsewhere isn't there."""
        return [(k.points, k.rest, k.since) for k in self.tracks if k.id and k.lost is None]

    def rough(self):
        """{new_id: (since when it stands there, its hull's vertices)} of those that are no missing known thing and stand where they are listed."""
        return {k.id: (k.since, np.asarray(k.out["hull"]["vertices"])) for k in self.tracks if k.id and k.out is not None and not k.may and k.lost is None}

    def finished(self, new_id, n):
        """It is n things of the scene from now on: their ids. The first keeps its own; two that touch were one here."""
        k = next(k for k in self.tracks if k.id == new_id)
        self.rough_box[new_id] = np.array([np.r_[k.points.min(0)[:2], k.rest], k.points.max(0)])
        self.tracks = [k for k in self.tracks if k.id != new_id]
        self.count += n - 1
        return [new_id, *range(self.count - n + 2, self.count + 1)]

    def _pixels(self, cams, unexplained):
        """Every pixel in front of what is known and over the table: (points, cell, area, camera, still, beside the robot, its pixel, clean,
        how many it stands for, first seen when what had covered it left)."""
        out = []
        for n, c in enumerate(cams):
            front = unexplained[c.v.cam] | (c.label == 3)
            w = c.robot.shape[1]
            blank = np.zeros_like(front)                        # beside the table it may never have seen anything: every other pixel will do
            blank[::2, ::2] = c.base[::2, ::2] <= 0
            at = np.flatnonzero((front | blank) & (c.depth > 0) & ~c.robot)
            far = self.deepest[c.v.cam] = np.maximum(self.deepest.get(c.v.cam, c.ref), np.where(c.steady & ~c.robot, c.depth, 0))
            bare = (c.ref > 0) & (c.ref < c.depth - c.thr) & (far < c.depth + c.thr)       # the scan saw something nearer, and nobody ever saw deeper
            d, front = c.depth.ravel()[at], front.ravel()[at]
            P = c.ray.reshape(-1, 3)[at] * d[:, None] - c.T[:3, 3] @ c.T[:3, :3]
            ij = np.floor((P[:, :2] - self.lo) / CELL_M).astype(int)
            z = P[:, 2] - self.top
            k = (z > LOW_M) & (z < HIGH_M) & (ij[:, 0] >= 0) & (ij[:, 1] >= 0) & (ij[:, 0] < self.shape[0]) & (ij[:, 1] < self.shape[1])
            cell = ij @ (self.shape[1], 1)
            k[k] = front[k] | ~self.table.ravel()[cell[k]]
            if not k.any():
                continue
            arm = cv2.dilate(c.robot.astype(np.uint8), np.ones((2 * BESIDE_PX + 1,) * 2, np.uint8)) > 0
            deep = cv2.dilate(c.depth, np.ones((3, 3), np.uint8)) - cv2.erode(np.where(c.depth > 0, c.depth, 9).astype(np.float32), np.ones((3, 3), np.uint8))
            at, d, front = at[k], d[k], front[k]
            out.append((P[k], cell[k], d * d / (c.K[0, 0] * c.K[1, 1]) * front, np.full(len(at), n), (unexplained[c.v.cam] & c.steady).ravel()[at],
                        arm.ravel()[at], at, deep.ravel()[at] < 0.03, np.where(front, 1, 2), bare.ravel()[at]))
        if not out:
            return None
        self.names, self.views = [c.v.cam for c in cams], [c.v for c in cams]
        return [np.concatenate(x) for x in zip(*out)]

    def _groups(self, px):
        """The groups that could be things, and the cells of what a person is over."""
        P, cell, area, cam, still, beside, pixel, clean, many, bare = px
        full = np.bincount(cell, many, np.prod(self.shape)).reshape(self.shape) >= 2
        n, lab = cv2.connectedComponents(cv2.dilate(full.astype(np.uint8), np.ones((2, 2), np.uint8)), connectivity=8)
        g = lab.reshape(-1)[cell]
        nc = len(self.names)
        by = lambda w: np.bincount(g * nc + cam, w, n * nc).reshape(n, nc)
        A, S, B = by(area), by(area * still), by(area * beside)
        out_ = np.bincount(lab[full & self.outside], minlength=n) >= 3
        free = (B < BESIDE * A) & (A > 0)
        over = np.bincount(lab[full & self.table], minlength=n) >= 3
        a, s = A.sum(1), S.sum(1)
        moves = over & ((A * free).max(1) > PERSON_M2) & (s < 0.5 * a)
        moves[0] = False
        who = over & ((A * free).max(1) > PERSON_M2) & out_ | moves & self.moves
        who[0], self.moves = False, moves.any()
        self.loose = [(lab == i, a[i]) for i in np.flatnonzero(over & ~out_ & (a > AREA_M2)) if i] if any(k.lost is not None for k in self.tracks) else []
        groups, fronts = [], {}
        for i in np.flatnonzero(((S * free).max(1) > AREA_M2) & (s > STILL * a) & ~out_ & over):
            if not i:
                continue
            m = (g == i) & still
            its = m & clean if (m & clean).sum() > 20 else m
            top = _stray(P[its, 2], beside[its])                # one pixel of the arm made a thing of 78 mm 320 mm high
            stray = m & (P[:, 2] >= top)
            m, its = m & ~stray, its & ~stray
            q = P[its]
            rest = self._rest(q)
            size = np.percentile(q, 97, 0) - np.percentile(q, 3, 0)
            if rest is None or sorted(size[:2])[1] < WIDE_M or np.percentile(q[:, 2], 95) - rest < TALL_M:
                continue
            cells = np.zeros(self.shape, bool)
            cells.reshape(-1)[cell[m]] = True
            colours = partial(_colours, q, cam[its], self.views, fronts)       # asked for only when a thing will have them
            light = max((_light(self.views[c]) for c in np.unique(cam[its]) if self.views[c].rgb is not None), default=0.0)
            groups.append(dict(cells=cells, points=q, colours=colours, light=light, area=s[i] - area[stray].sum(), rest=rest, middle=np.median(q, 0),
                               bare=bare[its].mean(),
                               pixels={self.names[c]: pixel[m & (cam == c)] for c in range(nc) if (m & (cam == c)).any()}))
        return groups, np.isin(lab, np.flatnonzero(who))

    def _known(self, which):
        """The three sides of these parts of the scan together, how thin and how long they are."""
        if which not in self.sizes:
            V = np.concatenate([self.scene.parts[i].V for i in which])
            H = convex(V)[0]
            e = ConvexHull(H).equations[:, :3]
            self.sizes[which] = _size(V), np.ptp(H @ e.T, axis=0).min(), np.ptp(H @ DIRECTIONS, axis=0).max()
        return self.sizes[which]

    def _touch(self, i, j):
        """In the scan."""
        if (i, j) not in self.near:
            a, b = self.scene.parts[i].V, self.scene.parts[j].V
            self.near[i, j] = (np.maximum(a.min(0), b.min(0)) - np.minimum(a.max(0), b.max(0)) < 0.01).all()
        return self.near[i, j]

    def _rim(self, q, i, share=0.5):
        """More than this share of these points are within RIM_M of thing i's box, as it lies now (of a finished one: and of what was seen of it before)."""
        p = self.scene.parts[i]
        x, V = (q - p.T[:3, 3]) @ p.T[:3, :3], np.concatenate([p.V, self.rough_box.get(p.new_id, p.V[:0])])
        return ((x > V.min(0) - RIM_M) & (x < V.max(0) + RIM_M)).all(1).mean() > share

    def _uncovered(self, q, bare, things):
        """These points, this share of them bare, are a side of one of these things that the scan never saw, for something stood in front of it:
        it was there as soon as that had left, and lies right beside the thing's shape, which ends too early there."""
        if bare <= 0.5:
            return False
        for i in things:
            p = self.scene.parts[i]
            if i not in self.sides:
                self.sides[i] = _planes(convex(p.V)[0])
            if (_off(((q - p.T[:3, 3]) @ p.T[:3, :3])[None], self.sides[i])[0] < RIM_M).mean() > 0.5:
                return True
        return False

    def _box(self, i):
        p = self.scene.parts[i]
        X = p.V @ p.T[:3, :3].T + p.T[:3, 3]
        return X.min(0), X.max(0)

    def _rest(self, q):
        """The height of what these points stand on: the table's top, or a known thing's; None: on nothing."""
        low = np.percentile(q[:, 2], 3)
        if low - self.top < REST_M:
            return self.top
        c = np.median(q[:, :2], 0)
        for i in self.scene.objects:
            if self.scene.parts[i].name not in self.scene.away:
                lo, hi = self._box(i)
                if (c > lo[:2] - 0.01).all() and (c < hi[:2] + 0.01).all() and -0.02 < low - hi[2] < REST_M:
                    return float(hi[2])
        return None

    def _taken(self, cams, unexplained, t, once):
        """New things whose pixels show what is known again, twice running, are looked for from then on. A pixel where a known thing is drawn
        that one look alone put there says neither, whether that fits or is seen through: what is measured may be the new thing."""
        for k in self.tracks:
            here = away = open_ = all_ = 0
            for c in cams:
                p = k.pixels.get(c.v.cam)
                if p is not None:
                    f = (unexplained[c.v.cam] | (c.label == 3)).reshape(-1)[p]
                    known = (c.label.reshape(-1)[p] > 0) & ~c.robot.reshape(-1)[p]
                    either = known & ~f & np.isin(c.who, once).reshape(-1)[p]
                    here, away, open_, all_ = here + f.sum(), away + (known & ~f & ~either).sum(), open_ + either.sum(), all_ + len(p)
            k.claimed = open_ > here + away
            told, now = here + away > 0.3 * all_, away / max(here + away, 1)
            k.empty = k.empty + 1 if told and now > (SHIFTED if k.lost is None else LEFT) else 0
            if k.empty >= 2 and (k.lost is None or not k.gone):
                self._lose(k, t)
                k.gone = now > LEFT
            elif k.lost is not None and not k.gone and told and now < BACK:
                k.lost = None
        self.tracks = [k for k in self.tracks if k.id or k.lost is None]         # no one was told of it

    @staticmethod
    def _lose(k, t):
        if k.lost is None:
            k.lost = k.maybe = t
            k.gone = False
        if k.home is None:
            k.home = k.points, k.rest

    def _look_for(self, cams, t, person):
        """Those that are looked for and that nothing is left to be leave the list."""
        rest = []
        for k in self.tracks:
            if k.lost is not None:
                if person:
                    k.lost = k.maybe = t        # no one reads a report with a person in it as the table's
                elif not k.gone or self._could_be(k) or self._hidden(k, cams):
                    k.maybe = t
                if t - k.maybe >= max(GRACE_S, self.slow) or t - k.lost >= END_S:
                    continue
            rest.append(k)
        self.tracks = rest

    def _could_be(self, k):
        """Something hangs together, in motion or beside the robot too, that no other thing accounts for and that has its size."""
        others = [x for x in self.tracks if x.id and x.lost is None]
        return any(PART * k.area < area < WHOLE * k.area and not any((x.cells & cells).sum() > 0.4 * min(cells.sum(), x.cells.sum()) for x in others)
                   for cells, area in self.loose)

    def _hidden(self, k, cams):
        """The robot hides a place near its last one from every camera, large enough for half of it."""
        step = 0.02
        g = np.mgrid[-NEAR_M:NEAR_M + step / 2:step, -NEAR_M:NEAR_M + step / 2:step].reshape(2, -1).T
        g = g[np.linalg.norm(g, axis=1) <= NEAR_M]
        X = np.c_[k.points[:, :2].mean(0) + g, np.full(len(g), (k.rest + np.percentile(k.points[:, 2], 95)) / 2)]
        behind = np.ones(len(X), bool)
        for c in cams:
            x, y, z = ((X @ c.T[:3, :3].T + c.T[:3, 3]) @ c.K.T).T
            x, y = np.round(x / np.maximum(z, 1e-6)).astype(int), np.round(y / np.maximum(z, 1e-6)).astype(int)
            m = (z > 0) & (x >= 0) & (y >= 0) & (x < c.robot.shape[1]) & (y < c.robot.shape[0])
            behind[~m] = False
            behind[m] &= c.robot[y[m], x[m]]
        return behind.sum() * step ** 2 > 0.5 * k.cells.sum() * CELL_M ** 2

    def _is_lost(self, k):
        """k stands: the one that is looked for and has its shape goes on from there. False: there is none."""
        fits = []
        for x in self.tracks:
            if x.id and x.lost is not None:
                last = np.eye(4) if x.move is None else x.move.T
                m = _fit(*x.home, k.points, k.rest, last, set(k.pixels) >= set(x.pixels))
                if m is not None:
                    fits.append((m, x))
        if not fits:
            return False
        least = min(m.off for m, _ in fits)
        m, x = min((f for f in fits if f[0].off < least + 2 * ALIKE_M), key=lambda f: np.linalg.norm(f[1].middle - k.middle))    # alike: the nearer one
        for name in ("cells", "points", "area", "rest", "since", "last", "middle", "middles", "pixels", "colours", "light"):
            setattr(x, name, getattr(k, name))
        x.move, x.lost, x.out, x.empty, x.off = m, None, None, 0, 0
        self.tracks = [y for y in self.tracks if y is not k]
        return True

    def _paint(self, k, g, had):
        """k's colours after another picture g of it; had: k's points before. Those of the picture in the light nearest to the scan's stay."""
        C = g["colours"]() if k.colours is None or g["light"] < k.light - LIGHTER else None
        better = C is not None
        P, C = (g["points"], C) if better else (had, k.colours)
        if C is not None and (better or k.points is not had):
            k.colours, k.out = C if k.points is P else C[cKDTree(P).query(k.points)[1]], None
        if better:
            k.light = g["light"]

    def _follow(self, g, missing, t, sought):
        n, by = g["cells"].sum(), frozenset(g["pixels"])
        mine = [k for k in self.tracks if k.lost is None and (k.cells & g["cells"]).sum() > 0.4 * min(n, k.cells.sum())]
        if any(k.id for k in mine):
            k = max((k for k in mine if k.id), key=lambda k: (k.cells & g["cells"]).sum())
            k.last, had = t, k.points
            alone = sum(1 for k in mine if k.id) == 1
            was = k.middles.setdefault(by, g["middle"]) if self.slow else k.middle
            aside = alone and abs(g["area"] / k.area - 1) < SAME_SEEN and np.linalg.norm(was - g["middle"]) > PUSHED_M
            k.off = k.off + 1 if aside else 0
            if k.off >= 2:
                self._lose(k, t)
                return
            # seen better than when it was reported, or as well and much smaller: something was taken for a part of it
            if alone and (g["area"] > 1.1 * k.area or g["area"] >= 0.9 * k.area and _bulk(k.points, k.rest) > BULK * _bulk(g["points"], g["rest"])):
                m = k.home and _fit(*k.home, g["points"], g["rest"], k.move.T)
                if not k.home or m:
                    k.cells, k.points, k.area, k.rest, k.pixels, k.out = g["cells"], g["points"], g["area"], g["rest"], g["pixels"], None
                    k.middle, k.middles, k.move = g["middle"], {by: g["middle"]}, m
            self._paint(k, g, had)
            return
        k = min(mine, key=lambda k: np.linalg.norm(k.middle - g["middle"]), default=None)
        was = k and (k.middles.get(by) if self.slow else k.middle)
        if k is None or was is not None and np.linalg.norm(was - g["middle"]) > STEP_M:
            self.tracks = [x for x in self.tracks if x is not k]
            self.tracks.append(_Track(since=t, last=t, middles={by: g["middle"]}, **dict(g, colours=g["colours"]())))
            return
        k.pairs, k.last, k.middle, had = k.pairs + (was is not None), t, g["middle"], k.points
        k.middles[by] = g["middle"]
        if g["area"] > k.area:
            k.cells, k.points, k.area, k.rest, k.pixels = g["cells"], g["points"], g["area"], g["rest"], g["pixels"]
        self._paint(k, g, had)
        if k.pairs >= PAIRS and t - k.since >= STAND_S and not self._may_be(k, missing, t, sought) and not self._is_lost(k):
            self.count += 1
            k.id = self.count

    def _alike(self, k, which):
        """This group may be these parts of the scan, or what is seen of them."""
        if k.shape[0] is not k.points:
            k.shape = k.points, _size(k.points, k.rest), np.percentile(k.points[:, 2], 99) - k.rest, _long(k.points)
        (_, size, high, far), (of, thin, long) = k.shape, self._known(which)
        if (size >= LARGER * of + 0.01).any():
            return False
        if k.area < CRUMB_M2:
            return True
        return size[2] > SMALLER * of[2] and far < LONGER * long and high > FLATTER * thin

    def _may_be(self, k, missing, t, sought):
        """A known thing that is missing since a moment ago, or is being searched for, may be this one."""
        return any((t - (max(t0, k.since) if gone else t0) < WAIT_S or not sought.isdisjoint(which)) and self._alike(k, which)
                   for which, gone, t0 in missing)
