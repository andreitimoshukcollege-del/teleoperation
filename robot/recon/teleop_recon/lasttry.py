"""The last try for an object that nothing fitted, which the scan would show as its raw surface (the visual hull or the
fused depth, torn and swollen): one of the closed shapes that were refused, where it foretells a camera better.

A raw surface fits what it was made from. So each camera (the arm's counts as one) is left out in turn, the raw surface
and the shape are both made again without it, and both are held against it. A shape stands where all cameras that judge
the raw surface, two at least, judge it too and none speaks against it. It may neither leave out nor bury what the
object's own points show (a handle, a slope). A box or a turned body goes before a union of solids."""
import itertools

import numpy as np

from . import depthcheck, fitpool, heldout, hull, solids, turned
from .prim import PinView

IOU_LEAST = 0.60        # with each left-out camera's outline
IOU_GAIN, IOU_LOSS = 0.02, 0.06     # over the raw surface: on average at least, with one camera at most
DEPTH_GAIN, DEPTH_LOSS = 0.05, 0.07     # the same of its error against the left-out depth, as a share of the raw one's
POINTS_MORE = 0.05      # share of the object's points farther than DEEP_MM outside or inside, above the raw surface's
DEEP_MM = 10.0
ARM_FRAMES, ARM_VIEWS = 3, 6        # of the arm camera: the nearest depth frames, the outlines looked at
STEP_M = 0.012          # neighbouring pixels of a depth image farther apart are no surface


class Judges:
    """What each camera says of a mesh that was made without it."""

    def __init__(self, build, s, sil, dep, raw):
        self.b, self.s, self.carved = build, s, None      # carved: camera left out -> the hull, where that is kept
        self.L, self.P = solids.Looks(sil, dep, raw, s.plane), s.P[::max(1, len(s.P) // 4000)]
        self.depth = {c: [q] for c, q in build.median_depth.items()}
        if getattr(build, "arm_kept", None):
            (K, frames), at = build.arm_kept, s.P.mean(0)
            near = sorted(frames, key=lambda q: np.linalg.norm(q[0][:3, :3] @ at + q[0][:3, 3]))[:ARM_FRAMES]
            self.depth["wrist"] = [(PinView("arm", "wrist", K, T, d.shape[1], d.shape[0]), d) for T, d in near]
        self.made, self.views, self.most = {}, {}, self.points(raw) + POINTS_MORE
        for g in sorted({v.group for v, *_ in [*sil, *dep]}):
            k = [j for j, x in enumerate(self.L.sil) if x[0].group == g]
            self.views[g] = [k[int(i)] for i in np.linspace(0, len(k) - 1, min(len(k), ARM_VIEWS))]

    def raw(self, g):
        """The raw surface that the other cameras alone give."""
        if g not in self.made:
            self.made[g] = (self.carved or self.fused)(g)
        return self.made[g]

    def fused(self, g):
        Vs, Fs, n = [], [], 0
        for v, d in itertools.chain(*(q for c, q in self.depth.items() if c != g)):
            z, i = d.ravel().astype(float), np.arange(d.size).reshape(d.shape)
            X = v.backproject(*np.indices(d.shape)[::-1].reshape(2, -1).astype(float), z)
            own = (z > 0) & self.s.footprint_fn(0.01)(X) & (X @ self.s.plane[0] + self.s.plane[1] > 0.003)
            a, b, c, e = (q.ravel() for q in (i[:-1, :-1], i[:-1, 1:], i[1:, :-1], i[1:, 1:]))
            F = np.concatenate([np.stack([a, c, b], 1), np.stack([b, c, e], 1)])
            used, F = np.unique(F[own[F].all(1) & (np.ptp(z[F], axis=1) < STEP_M)], return_inverse=True)
            Vs, Fs, n = Vs + [X[used]], Fs + [F.reshape(-1, 3) + n], n + len(used)
        return (np.concatenate(Vs), np.concatenate(Fs)) if n else None

    def iou(self, g, m):
        return float(np.median([solids.stray(m, self.L, k)[0] for k in self.views[g]]))

    def points(self, m):
        """The shares of the object's own points far outside m and far inside it."""
        X = (self.P - self.L.C) * 1000
        far, inside = solids.away(m, self.L, X) > DEEP_MM, solids.away(m, self.L, X, inside=True)
        return np.array([(far & ~inside).mean(), (far & inside).mean()])

    def allowed(self, kinds):
        """Those of these (what, mesh, ...) that neither leave out nor bury what the object's points show."""
        return [q for q in kinds if q[1] is not None and len(q[1][1]) and (self.points(q[1]) <= self.most).all()]

    def gain(self, make):
        """How much better make(camera left out) meets the left-out outlines than the raw surface does, on average; None
        where it may not stand. The first camera that speaks against it ends it."""
        more, less, near = [], [], [o.P for o, _ in self.b.neighbours(self.s)]
        for g, views in self.views.items():
            m = make(g)
            a = self.iou(g, m) if views and m is not None and len(m[1]) else 0.0
            if views and a < IOU_LEAST:
                return None
            if (raw := self.raw(g)) is None:
                continue
            if views:
                more.append(a - self.iou(g, raw))
                if more[-1] < -IOU_LOSS:
                    return None
            got = depthcheck.scores(dict(raw=raw, shape=m), self.s.P, near, self.s.plane, self.depth.get(g, [])) if m is not None else {}
            if len(got) == 2 and got["raw"]["err_mm"] > 0:
                less.append(1 - got["shape"]["err_mm"] / got["raw"]["err_mm"])
                if less[-1] < -DEPTH_LOSS:
                    return None
        return float(np.mean(more)) if len(more) > 1 and less and np.mean(more) >= IOU_GAIN and np.mean(less) >= DEPTH_GAIN else None


def box(P, shift, sil, dep, Tbp, g):
    """The box fitted without camera g, from the points P that the others measured."""
    try:
        return heldout.fit_without("", dict(shift_groups=shift, shift_search=bool(shift)), sil, dep, Tbp, heldout.start_box(P, Tbp), P, g)
    except ValueError:                          # the cameras that are left have no depth of it: no box without this one
        return None


def pieces(build, s, r, sil, dep, Tbp, L, kinds):
    """{(what, camera left out): (function, arguments)}: the long steps of one object, for the fit workers or for here, in
    the order they are wanted. L: its solids.Looks; kinds: the simple shapes that may stand (Judges.allowed)."""
    out, shift = {}, tuple({v.group for v, *_ in sil} & {"wrist"})
    if r.get("hull") is not None and not r.get("found"):        # else by the search that was refused
        out["solids", ""] = solids.search, r["hull"], L
    for g in sorted({v.group for v, *_ in [*sil, *dep]}):
        rest = [[x for x in q if x[0].group != g] for q in (sil, dep)]
        if "a box" in [what for what, *_ in kinds]:
            out["box", g] = box, build._solid_points(s, rest[1]), shift, sil, dep, Tbp, g
        if r["keep"] == "hull":
            out["raw", g] = hull.carve, s, *rest, build._scene_depths(sil)
    return out


def unions(J, found):
    """(what, mesh, solids) of the two best unions among those found."""
    found = sorted([m for m in found if not m.flat] or found, key=lambda m: m.score)
    found = {solids.describe(m): m for m in [m.but(c=m.c - m.lowest(J.L) * J.L.n) for m in found][::-1]}
    return J.allowed([(what, solids.mesh_of(m, J.L), m) for what, m in [*found.items()][::-1][:2]])


def begin(build, s, r, sil, dep, Tbp):
    """What is quickly known of seed s's last try, r keeping its raw surface: (its judges, the simple shapes that its points
    allow, the unions among the refused solids or None, its pieces(), which of them are surely wanted)."""
    raw = r["hull"] if r["keep"] == "hull" else build.measured_mesh(s)
    if len({v.group for v, m, _ in sil if m.sum() >= heldout.MIN_HELD_PX}) < 2 or raw is None:
        return None
    J = Judges(build, s, sil, dep, raw)
    made = heldout.shape_mesh(r["res"], r["hyp"], n=28) if r.get("hyp") is not None else None
    kinds = J.allowed([("a box", made), ("a turned body", (turned.fit(s.P, sil, dep, Tbp) or [None])[0])])
    others = unions(J, r["found"][0]) if r.get("found") else None
    todo = pieces(build, s, r, sil, dep, Tbp, J.L, kinds)
    return J, kinds, others, todo, [k for k in todo if (not kinds if k[0] == "solids" else kinds or others)]


def shape_for(build, s, r, sil, dep, Tbp, ahead=None, begun=None):
    """(mesh, what it is) of the closed shape to put in the place of the raw surface r keeps for seed s; None: it stays.
    ahead: {of pieces(): its future} in the fit workers; what none has begun is done here. begun: begin()'s."""
    if not (begun := begun or begin(build, s, r, sil, dep, Tbp)):
        return None
    J, kinds, others, todo, _ = begun

    def do(*key):
        f = (ahead or {}).get(key)
        if f and not f.cancel():
            try:
                return fitpool.result(f)
            except Exception as ex:
                heldout._pool_failed(ex, ahead, lambda text: build.warn(f"object_{s.id}", text), "", "the last try")
        return todo[key][0](*todo[key][1:])
    J.carved = (lambda g: do("raw", g)) if r["keep"] == "hull" else None

    def best(kinds):
        got = [(m, what, gain) for what, m, make in kinds if (gain := J.gain(make)) is not None]
        return max(got, key=lambda q: round(q[2], 2))[:2] if got else None      # the first of equals

    def body(g):
        return (turned.fit(s.P, *[[x for x in q if x[0].group != g] for q in (sil, dep)], Tbp) or [None])[0]
    got = best([(what, m, body if what == "a turned body" else lambda g: do("box", g)) for what, m in kinds])
    if got or r.get("hull") is None:
        return got

    def union(m):
        again, L, groups = [], J.L, [*J.views]

        def make(g):
            again.extend([] if again else solids.refine([m] * len(groups), L, 80, drop=[
                np.array([x[0].group == q for x in L.sil]) for q in groups]))
            return solids.mesh_of(again[groups.index(g)], L, 2.0)
        return make
    return best([(what, m, union(q)) for what, m, q in (unions(J, do("solids", "")) if others is None else others)])
