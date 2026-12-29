"""The last try for an object that nothing fitted, which the scan would show as its raw surface (the visual hull or the
fused depth, torn and swollen): one of the closed shapes that were refused, where it foretells a camera better.

A raw surface fits what it was made from. So each camera (the arm's counts as one) is left out in turn, the raw surface
and the shape are both made again without it, and both are held against it. A shape stands where all cameras that judge
the raw surface, two at least, judge it too and none speaks against it. It may neither leave out nor bury what the
object's own points show (a handle, a slope). A box or a turned body goes before a union of solids."""
import itertools

import numpy as np

from . import depthcheck, heldout, hull, solids, turned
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

    def __init__(self, build, s, sil, dep, raw, fused):
        self.b, self.s, self.sil, self.dep, self.fused = build, s, sil, dep, fused
        self.L, self.P = solids.Looks(sil, dep, raw, s.plane), s.P[::max(1, len(s.P) // 4000)]
        self.depth = {c: [q] for c, q in build.median_depth.items()}
        if getattr(build, "arm_kept", None):
            (K, frames), at = build.arm_kept, s.P.mean(0)
            near = sorted(frames, key=lambda q: np.linalg.norm(q[0][:3, :3] @ at + q[0][:3, 3]))[:ARM_FRAMES]
            self.depth["wrist"] = [(PinView("arm", "wrist", K, T, d.shape[1], d.shape[0]), d) for T, d in near]
        self.raw, self.views = {}, {}
        for g in sorted({v.group for v, *_ in [*sil, *dep]}):
            k = [j for j, x in enumerate(self.L.sil) if x[0].group == g]
            self.views[g] = [k[int(i)] for i in np.linspace(0, len(k) - 1, min(len(k), ARM_VIEWS))]
            self.raw[g] = self.raw_without(g)
        self.raw = {g: m for g, m in self.raw.items() if m is not None}
        self.overlap = {g: self.iou(g, m) for g, m in self.raw.items() if self.views[g]}

    def without(self, g):
        return [[x for x in q if x[0].group != g] for q in (self.sil, self.dep)]

    def raw_without(self, g):
        """The raw surface that the other cameras alone give."""
        if not self.fused:
            return hull.carve(self.s, *self.without(g), self.b._scene_depths(self.sil))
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

    def gain(self, make):
        """How much better make(camera left out) meets the left-out outlines than the raw surface does, on average; None
        where it may not stand. The first camera that speaks against it ends it."""
        more, less, near = [], [], [o.P for o, _ in self.b.neighbours(self.s)]
        for g, raw in self.raw.items():
            m = make(g)
            made = m is not None and len(m[1]) > 0
            if g in self.overlap:
                a = self.iou(g, m) if made else 0.0
                more.append(a - self.overlap[g])
                if a < IOU_LEAST or more[-1] < -IOU_LOSS:
                    return None
            got = depthcheck.scores(dict(raw=raw, shape=m), self.s.P, near, self.s.plane, self.depth.get(g, [])) if made else {}
            if len(got) == 2 and got["raw"]["err_mm"] > 0:
                less.append(1 - got["shape"]["err_mm"] / got["raw"]["err_mm"])
                if less[-1] < -DEPTH_LOSS:
                    return None
        return float(np.mean(more)) if len(more) > 1 and less and np.mean(more) >= IOU_GAIN and np.mean(less) >= DEPTH_GAIN else None


def shape_for(build, s, r, sil, dep, Tbp):
    """(mesh, what it is) of the closed shape to put in the place of the raw surface r keeps for seed s; None: it stays."""
    if len({v.group for v, m, _ in sil if m.sum() >= heldout.MIN_HELD_PX}) < 2:
        return None
    raw = r["hull"] if r["keep"] == "hull" else build.measured_mesh(s)
    J = raw is not None and Judges(build, s, sil, dep, raw, r["keep"] != "hull")
    if not J or len(J.overlap) < 2 or np.mean([*J.overlap.values()]) > 1 - IOU_GAIN:
        return None
    most, L = J.points(raw) + POINTS_MORE, J.L

    def best(kinds):
        got = [(m, what, gain) for what, m, make in kinds
               if m is not None and len(m[1]) and (J.points(m) <= most).all() and (gain := J.gain(make)) is not None]
        return max(got, key=lambda q: round(q[2], 2))[:2] if got else None      # the first of equals

    def box(sil, dep, t=None, tall=None):
        try:
            t = t or heldout.fit_and_test("", sil, dep, Tbp, build._solid_points(s, dep), build.mode, log=lambda *a: None,
                                          tall=tall, test=False)
        except ValueError:                      # the cameras that are left have no depth of it: no box without this one
            return None
        return heldout.shape_mesh(t["res"], t["hyp"], n=28)

    def body(sil, dep):
        return (turned.fit(s.P, sil, dep, Tbp) or [None])[0]
    made = box(sil, dep, r if r.get("hyp") is not None else None, build.arm_height(s))
    got = best([("a box", made, lambda g: box(*J.without(g))), ("a turned body", body(sil, dep), lambda g: body(*J.without(g)))])
    if got or r.get("hull") is None:
        return got
    found = solids.solve(r["hull"], L, [*range(solids.SEARCHES), None], solids.PACE)
    found = sorted([m for m in found if not m.flat] or found, key=lambda m: m.score)
    found = {solids.describe(m): m for m in [m.but(c=m.c - m.lowest(L) * L.n) for m in found][::-1]}
    return best([(what, solids.mesh_of(m, L), lambda g, m=m: solids.mesh_of(solids.refine(
        [m], L, 80, drop=[np.array([x[0].group == g for x in L.sil])])[0], L, 2.0)) for what, m in [*found.items()][::-1][:2]])
