"""Can a scene stand like this, and moves that put things together exactly.

``check`` finds what sinks into something, floats or would fall over. ``slide`` and ``drop`` move one thing of a scene
description along a line until it touches: against its neighbour, into a bowl, onto a tray. ``hang`` and ``lay`` give a
cable its path: between two points, or over the table and what stands in its way.
"""
from __future__ import annotations

import math

import numpy as np

from . import scene, shapes
from .rays import _tensor
from .truth import _scene

SINK_MM = 0.3       # deeper than this in something is a mistake
TOUCH_MM = 0.4      # nearer than this counts as carried
LEAN_MM = 3.0       # how far the middle may lie outside what carries it
STEP = 0.002        # metres between the points a surface is tested at


class Solid:
    """A body at its place, ready to be asked."""

    def __init__(self, body):
        V, self.F, _ = shapes.joined(body.parts)
        self.name, self.kind, self.cable = body.name, body.kind, body.info.get("kind") == "cable"
        self.ends = body.info["line_m"][[0, -1]] if self.cable else np.empty((0, 3))       # they may go into a plug or a hub
        self.plugged = 1.5e-3 * body.info.get("thick_mm", 0.0)
        self.V = V @ body.T[:3, :3].T + body.T[:3, 3]
        self.lo, self.hi, self.scene = self.V.min(0), self.V.max(0), _scene(self.V, self.F)

    @property
    def points(self):
        """Its corners, points along its edges and over its faces (objects only: a wall has too many)."""
        if not hasattr(self, "_points"):
            t, out = self.V[self.F], [self.V]
            for a, b in ((0, 1), (1, 2), (2, 0)):
                n = np.ceil(np.linalg.norm(t[:, b] - t[:, a], axis=1) / STEP).astype(int)
                k = np.repeat(np.arange(len(n)), n)
                s = (np.arange(len(k)) - np.repeat(np.cumsum(n) - n, n)) / n[k]
                out.append(t[k, a] + (t[k, b] - t[k, a]) * s[:, None])
            area = np.linalg.norm(np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]), axis=1)
            r = np.random.default_rng(0)
            k = r.choice(len(t), int(min(2e5, 2 * area.sum() / 2 / STEP ** 2)) + 1, p=area / area.sum())
            u, v = np.sqrt(r.random(len(k)))[:, None], r.random(len(k))[:, None]
            P = np.vstack(out + [t[k, 0] * (1 - u) + t[k, 1] * (u * (1 - v)) + t[k, 2] * (u * v)])
            self._points = P[np.unique(np.floor(P / (STEP / 2)).astype(int), axis=0, return_index=True)[1]]
        return self._points

    def middle(self):
        """Its centre of mass, as if solid all through its walls."""
        a, b, c = self.V[self.F].transpose(1, 0, 2)
        v = np.einsum("ij,ij->i", a, np.cross(b, c))
        return ((a + b + c) / 4 * v[:, None]).sum(0) / v.sum()

    def depth(self, P):
        """Signed distance of points to its surface in metres, less than 0 inside."""
        return self.scene.compute_signed_distance(_tensor(P), nthreads=1, nsamples=3).numpy()


def _near(P, s, d):
    return P[((P > s.lo - d) & (P < s.hi + d)).all(1)]


def _outside(hull_of, p):
    """How far point p lies outside the hull of level points, metres."""
    q = np.unique(np.round(hull_of, 5), axis=0)
    if len(q) > 2 and np.linalg.matrix_rank(q - q[0], 1e-5) == 2:
        h = shapes._hull(q)
        e = np.roll(h, -1, 0) - h
        if ((e[:, 0] * (p - h)[:, 1] - e[:, 1] * (p - h)[:, 0]) >= 0).all():
            return 0.0
    else:
        h = q[[np.argmin(q @ [1, 1e-3]), np.argmax(q @ [1, 1e-3])]] if np.ptp(q[:, 0]) > np.ptp(q[:, 1]) else q[[np.argmin(q[:, 1]), np.argmax(q[:, 1])]]
        e = np.roll(h, -1, 0) - h
    s = np.clip(((p - h) * e).sum(1) / np.maximum((e * e).sum(1), 1e-12), 0, 1)
    return float(np.linalg.norm(h + e * s[:, None] - p, axis=1).min())


def check(bodies):
    """[a sentence for every fault] of the objects among bodies; a cable may hang from anything and end in it, but not run through it."""
    solids, out = [Solid(b) for b in bodies], []
    for i, a in enumerate(solids):
        if a.kind != "object" and not a.cable:
            continue
        carried = []
        for j, b in enumerate(solids):
            if i == j or (a.lo > b.hi + 1e-3).any() or (a.hi < b.lo - 1e-3).any() or (a.cable and b.cable and j < i):
                continue
            P = _near(a.points, b, 1e-3)
            for c in (a, b):
                for e in c.ends:
                    P = P[np.linalg.norm(P - e, axis=1) > c.plugged]
            if len(P):
                d = b.depth(P)
                carried.append(P[d < 1e-3 * TOUCH_MM])
                if d.min() < -1e-3 * SINK_MM:
                    out.append(f"{a.name} sinks {-1e3 * d.min():.1f} mm into {b.name}")
            if b.kind == "object" and len(Q := _near(b.points, a, 1e-3)):
                carried.append(Q[a.depth(Q) < 1e-3 * TOUCH_MM])
        if a.cable:
            continue
        at = np.vstack(carried) if carried else np.empty((0, 3))
        if not len(at):
            out.append(f"{a.name} floats")
        elif (far := _outside(at[:, :2], a.middle()[:2])) > 1e-3 * LEAN_MM:
            out.append(f"{a.name} would fall: its middle lies {1e3 * far:.0f} mm outside what carries it")
    return out


def cast(s, P, d):
    """The shortest way from one of the points P along the unit vector d to the surface s."""
    return float(s.cast_rays(_tensor(np.hstack([P, np.broadcast_to(d, P.shape)])), nthreads=1)["t_hit"].numpy().min()) if len(P) else math.inf


def travel(a, others, way):
    """How far (metres) Solid a can move along ``way`` before it touches one of the others; inf when it never does."""
    way, best = np.asarray(way, float) / np.linalg.norm(way), math.inf
    for b in others:
        best = min(best, cast(b.scene, a.points, way))
        if b.kind == "object":
            best = min(best, cast(a.scene, b.points, -way))
    return best


def _pick(d, name):
    bodies = scene.build(d, pictures=False)
    S = {b.name: Solid(b) for b in bodies}
    return next(t for t in d["objects"] if t["name"] == name), S.pop(name), S


def slide(d, name, toward_deg, gap_mm=0.0, against=None):
    """Move an object of description d level along a direction until gap_mm is left to the nearest thing (or to
    ``against``); returns the thing's new place."""
    t, a, S = _pick(d, name)
    way = np.array([math.cos(math.radians(toward_deg)), math.sin(math.radians(toward_deg)), 0.0])
    s = travel(a, [S[against]] if against else [b for b in S.values() if b.name != "table"], way)
    if not math.isfinite(s):
        raise ValueError(f"{name} meets nothing at {toward_deg} degrees")
    t["at"] = [round(float(x), 5) for x in np.asarray(t["at"]) + way[:2] * (s - 1e-3 * gap_mm)]
    return t["at"]


def drop(d, name):
    """Let an object of description d sink from where it is until something carries it; returns its new raise_m."""
    t, a, S = _pick(d, name)
    s = travel(a, list(S.values()), [0, 0, -1.0])
    t["raise_m"] = round(float(t.get("raise_m", 0.0)) - s, 5)
    return t["raise_m"]


def hang(a, b, length_m, points=25):
    """The path of a slack cable of this length between two points: a catenary."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    d, h = float(np.hypot(*(b - a)[:2])), float(b[2] - a[2])
    if d < 5e-3 or length_m <= math.hypot(d, h):
        raise ValueError(f"a cable of {length_m} m cannot hang between points {d:.3f} m apart level and {h:.3f} m in height")
    want, lo, hi = math.sqrt(length_m ** 2 - h ** 2) / d, 1e-6, 60.0          # sinh(x) / x = want, x = d / (2 c)
    for _ in range(80):
        x = (lo + hi) / 2
        lo, hi = (x, hi) if math.sinh(x) / x < want else (lo, x)
    c = d / (2 * x)
    s0 = d / 2 - c * math.asinh(h / (2 * c * math.sinh(x)))                   # where its lowest point is
    s = np.linspace(0, d, points)
    z = c * (np.cosh((s - s0) / c) - math.cosh(s0 / c))
    return [[round(float(v), 5) for v in (*(a[:2] + (b - a)[:2] * k / d), a[2] + zz)] for k, zz in zip(s, z)]


def lay(d, path_xy, thick_mm, bend_mm=25.0, step=0.004):
    """The path of a cable that lies on whatever of description d is below a level line [[x, y], ...], cables too."""
    q = shapes.along([[*p, 0.0] for p in path_xy], step)
    r, S = thick_mm / 2e3, [Solid(b) for b in scene.build(d, pictures=False)]
    across = np.gradient(q, axis=0)[:, [1, 0]] * [-1, 1]
    across /= np.linalg.norm(across, axis=1, keepdims=True)
    under = np.full(len(q), -np.inf)
    for s in S:
        for k in np.linspace(-1, 1, 9):                                       # its round underside, not only its middle
            P = np.hstack([q[:, :2] + across * k * r, np.full((len(q), 1), 2.0)])
            t = s.scene.cast_rays(_tensor(np.hstack([P, np.broadcast_to([0, 0, -1.0], P.shape)])), nthreads=1)["t_hit"].numpy()
            under = np.maximum(under, 2.0 - t + r * math.sqrt(1 - k * k))
    x = np.arange(len(q)) * step
    z = (under[None] - (x[:, None] - x[None]) ** 2 / (2e-3 * bend_mm)).max(1)  # it bends no sharper than bend_mm over an edge
    return [[round(float(v), 5) for v in p] for p in np.column_stack([q[:, :2], z + 1e-4])]
