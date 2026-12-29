"""Loose cables that fall where they would: a small rope simulation for scene descriptions.

A cable starts along a rough path and sinks until it rests: it keeps its length, bends no sharper than its stiffness lets it,
lies on the table, over things and over other cables, and hangs from the ends that are held. ``settle`` writes the result into
the description as cables with a path (``scene``), so the scene itself needs no simulation and stays the same for ever.
"""
from __future__ import annotations

import numpy as np

from . import compose, scene, shapes

SPACING = 0.004         # metres between a cable's points
FALL = 0.00025          # metres a step


def _closest(p, u, q, v):
    """Shares (s, t) along the segments p + s u and q + t v where they are nearest to each other."""
    w, a, b, c = p - q, (u * u).sum(1), (u * v).sum(1), (v * v).sum(1)
    d, e = (u * w).sum(1), (v * w).sum(1)
    n = np.maximum(a * c - b * b, 1e-18)
    s = np.clip((b * e - c * d) / n, 0, 1)
    t = np.clip((b * s + e) / np.maximum(c, 1e-18), 0, 1)
    s = np.clip((b * t - d) / np.maximum(a, 1e-18), 0, 1)
    return s, t


class Ropes:
    def __init__(self, cables, solids):
        self.X, self.r, self.of, self.free, self.stiff, self.ends = [], [], [], [], [], [0]
        for k, c in enumerate(cables):
            P = shapes.along(c["path_m"], SPACING)
            f = np.ones(len(P))
            hold = c.get("held", "none")
            if hold not in ("none", "first", "last", "both"):
                raise ValueError(f"held is none, first, last or both, not {hold!r}")
            if hold in ("first", "both"):
                f[:2] = 0
            if hold in ("last", "both"):
                f[-2:] = 0
            self.X.append(P), self.r.append(np.full(len(P), c["thick_mm"] / 2e3)), self.of.append(np.full(len(P), k)), self.free.append(f)
            self.stiff.append(np.full(len(P), c.get("stiff", 0.4)))
            self.ends.append(self.ends[-1] + len(P))
        self.X, self.r, self.of, self.free, self.stiff = np.vstack(self.X), *(np.concatenate(x) for x in (self.r, self.of, self.free, self.stiff))
        i = np.arange(len(self.X) - 1)
        self.i = i[self.of[:-1] == self.of[1:]]
        self.L = np.linalg.norm(self.X[self.i + 1] - self.X[self.i], axis=1)
        self.solids, self.V, self.pairs = solids, np.zeros_like(self.X), None

    def _spread(self, i, d):
        """Add moves d to points i; several moves of one point are averaged."""
        S, n = np.zeros_like(self.X), np.zeros(len(self.X))
        np.add.at(S, i, d), np.add.at(n, i, 1)
        self.X += S / np.maximum(n, 1)[:, None] * self.free[:, None]

    def _lengths(self):
        for odd in (0, 1):
            m = self.i % 2 == odd
            a, b, L = self.i[m], self.i[m] + 1, self.L[m]
            d = self.X[b] - self.X[a]
            n = np.maximum(np.linalg.norm(d, axis=1), 1e-9)
            w = np.maximum(self.free[a] + self.free[b], 1e-9)
            c = ((n - L) / n / w)[:, None] * d
            self.X[a] += c * self.free[a][:, None]
            self.X[b] -= c * self.free[b][:, None]

    def _bend(self, m, k):
        j = np.arange(m, len(self.X) - m)
        j = j[self.of[j - m] == self.of[j + m]]
        c = ((self.X[j - m] + self.X[j + m]) / 2 - self.X[j]) * (k * self.stiff[j])[:, None]
        self._spread(np.r_[j, j - m, j + m], np.vstack([c, -c / 2, -c / 2]))

    def _look(self):
        """Pairs of segments that may touch."""
        from scipy.spatial import cKDTree

        mid = (self.X[self.i] + self.X[self.i + 1]) / 2
        P = cKDTree(mid).query_pairs(2 * self.r.max() + SPACING + 0.004, output_type="ndarray")
        a, b = self.i[P[:, 0]], self.i[P[:, 1]]
        near = (self.of[a] == self.of[b]) & (np.abs(a - b) * SPACING < 6 * self.r[a] + 2 * SPACING)
        self.pairs = a[~near], b[~near]

    def _apart(self):
        """Cables push each other apart; returns how deep they were in each other."""
        a, b = self.pairs
        if not len(a):
            return 0.0
        X = self.X
        s, t = _closest(X[a], X[a + 1] - X[a], X[b], X[b + 1] - X[b])
        d = X[a] + s[:, None] * (X[a + 1] - X[a]) - X[b] - t[:, None] * (X[b + 1] - X[b])
        n = np.linalg.norm(d, axis=1)
        deep = self.r[a] + self.r[b] + 5e-5 - n
        m = deep > 0
        if not m.any():
            return 0.0
        a, b, s, t, d, n, g = a[m], b[m], s[m], t[m], d[m], n[m], deep[m]
        d = np.where(n[:, None] > 1e-6, d / np.maximum(n, 1e-6)[:, None], [0, 0, 1.0]) * g[:, None] / 2
        self._spread(np.r_[a, a + 1, b, b + 1], np.vstack([d * (2 * (1 - s))[:, None], d * (2 * s)[:, None], -d * (2 * (1 - t))[:, None], -d * (2 * t)[:, None]]))
        return float(g.max())

    def _out(self):
        """Out of the table and the things, points and the middles between them; returns how deep they were."""
        a, worst = self.i, 0.0
        P, R = np.vstack([self.X, (self.X[a] + self.X[a + 1]) / 2]), np.r_[self.r, self.r[a]]
        loose = np.r_[self.free > 0, (self.free[a] > 0) & (self.free[a + 1] > 0)]         # an end that is held may touch its plug
        idx = [np.arange(len(self.X)), a, a + 1]
        for s in self.solids:
            m = np.flatnonzero(((P > s.lo - R[:, None] - 1e-3) & (P < s.hi + R[:, None] + 1e-3)).all(1))
            if not len(m):
                continue
            g = R[m] + 5e-5 - s.depth(P[m])
            hit = (g > 0) & loose[m]
            if not hit.any():
                continue
            m, g = m[hit], g[hit]
            q = s.scene.compute_closest_points(compose._tensor(P[m]), nthreads=1)["points"].numpy()
            d = P[m] - q
            n = np.linalg.norm(d, axis=1)
            d = np.where(n[:, None] > 1e-7, d / np.maximum(n, 1e-7)[:, None], [0, 0, 1.0]) * np.where(s.depth(P[m]) < 0, -1, 1)[:, None] * g[:, None]
            one = m < len(self.X)
            k = m[~one] - len(self.X)
            self._spread(np.r_[idx[0][m[one]], idx[1][k], idx[2][k]], np.vstack([d[one], d[~one], d[~one]]))
            worst = max(worst, float(g.max()))
        return worst

    def run(self, steps, fall=FALL, keep=0.96):
        for n in range(steps):
            old = self.X.copy()
            self.X = self.X + (self.V * keep + [0, 0, -fall * (1 - keep) * 4]) * self.free[:, None]
            if n % 4 == 0:
                self._look()
            for _ in range(4):
                self._bend(1, 0.5), self._bend(4, 0.35)
                self._lengths()
                self._apart(), self._out()
            self.V = np.clip(self.X - old, -2e-3, 2e-3)
        return self

    def rest(self, rounds=400):
        """No more falling: until nothing is in anything any more."""
        for n in range(rounds):
            self._look()
            self._lengths(), self._bend(1, 0.2)
            deep = max(self._apart(), self._out())
            if deep < 1.2e-4 and n > 5:
                break
        return deep


def settle(d, cables, steps=1200):
    """Let cables fall in description d and add them to its room. cables: [{"name", "thick_mm", "path_m": rough points,
    "held": "none|first|last|both" (ends that stay where the path has them), "stiff": 0..1, "look"}]. Returns how deep
    (metres) anything still is in anything."""
    solids = [compose.Solid(b) for b in scene.build(d, pictures=False)]
    R = Ropes(cables, solids).run(steps)
    deep = R.rest()
    things = d["room"].setdefault("things", [])
    for k, c in enumerate(cables):
        P = R.X[R.ends[k]:R.ends[k + 1]]
        things.append({"name": c["name"], "asset": "made/cable", "kind": "cable", "size_mm": [c["thick_mm"]], "path_m": np.round(P, 5).tolist(),
                       "look": {"kind": "plain", "gloss": "satin", **c["look"]}})
    return deep
