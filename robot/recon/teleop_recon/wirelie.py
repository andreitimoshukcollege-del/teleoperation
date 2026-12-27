"""Wires that lie on the table and that only the arm's pictures show (ADR 0040).

A line of one picture cut with the table's plane falls on the same place from every side only if it lies there. That says where
it is, not that it is a wire: a seam or a print lies there, too. So it also has to look like one, and to be bent: what is
straight on a table is an edge."""
import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.spatial import cKDTree

from .wiredepth import FILL, along, runs, unit

HEIGHT = 0.002                  # m of a wire's middle over the table
NEAR = 0.005                    # m between two pictures' lines that are the same
APART = 0.03                    # m between two places of the arm that count as two
SEEN, BORNE_OUT = 3, 5          # so many other places show a point, and in the middle a whole wire
LEAST = 0.12                    # m: a shorter bent line on a table is print or a thing's edge
SURE = 1.2                      # log odds of its look
REACH, AWAY = 0.85, 0.9         # m from the robot's foot and from the camera
THICK = 0.009
EVERY = 2                       # one of so many points of a line is enough
BOW = 0.012                     # a wire leaves the straight line between its ends by this share of its length


def _smooth(X, by):
    return gaussian_filter1d(X, by, axis=0, mode="nearest")


def on_table(pictures, plane, odds):
    """(all points of the arm's lines cut with the table: place, direction, picture, line, thickness, log odds, colour; the
    pictures' places). To be asked before a pass of the arm is moved: on the table the places as read agree best. odds(line,
    thickness in m): how surely a line's look is a wire's."""
    n, d = plane
    rows, count = [], 0
    for i, v in enumerate(pictures):
        for l in v.lines:
            q, count = np.asarray(l["xy"], float), count + 1
            if len(q) < 8:
                continue
            r = v.rays(q)
            z = -(v.C @ n + d - HEIGHT) / np.minimum(r @ n, -1e-6)
            X, thick = v.C + r * z[:, None], FILL * np.asarray(l["w"], float) * z / v.K[0, 0]
            ok = (z > 0.05) & (z < AWAY) & (np.linalg.norm(X[:, :2], axis=1) < REACH) & (thick < THICK)
            if ok.sum() < 8:
                continue
            row = np.c_[X, unit(np.gradient(_smooth(X, 2), axis=0)), np.full(len(X), i), np.full(len(X), count), thick,
                        np.full(len(X), odds(l, float(np.median(thick[ok])))), np.asarray(l["rgb"], float)]
            rows.append(row[ok][::EVERY])
    return np.concatenate(rows) if rows else np.zeros((0, 13)), np.array([v.C for v in pictures]).reshape(-1, 3)


def lying(G, C, plane, done):
    """[dict(X, d, rgb)] of the wires on the table; G, C: from on_table; done: the wires there already, whose lines are
    theirs: beside them on the table, and where a hanging one falls on it as each picture sees it."""
    if len(G) < 10:
        return []
    X, t, of, line = G[:, :3], G[:, 3:6], G[:, 6].astype(int), G[:, 7].astype(int)
    tree, parts, best = cKDTree(X), np.split(np.arange(len(G)), np.flatnonzero(np.diff(line)) + 1), {}
    p = tree.query_pairs(NEAR, output_type="ndarray")
    a, b = np.r_[p[:, 0], p[:, 1]], np.r_[p[:, 1], p[:, 0]]
    k = (np.linalg.norm(C[of[a]] - C[of[b]], axis=1) > APART) & (np.abs((t[a] * t[b]).sum(1)) > 0.9)
    votes = np.zeros((len(G), len(C)), bool)
    votes[a[k], of[b[k]]] = True
    votes, free, out = votes.sum(1), G[:, 9] > 0, []
    n, d = plane

    def theirs(Y, along_it):
        far, i = cKDTree(Y).query(X)
        return (far < 0.007) & (np.abs((t * unit(np.gradient(Y, axis=0))[i]).sum(1)) > along_it)

    for Y in done:
        over = Y @ n + d
        if np.median(over) < 0.03:
            free &= ~theirs(Y, 0.8)
            continue
        for i, c in enumerate(C):
            below, mine = over < c @ n + d - 0.02, np.flatnonzero(of == i)
            if below.any():
                falls = c + (Y - c)[below] * ((c @ n + d) / (c @ n + d - over[below]))[:, None]
                free[mine] &= cKDTree(falls).query(X[mine])[0] > 0.012
    while True:
        for m, part in enumerate(parts):                                    # each line's longest stretch that most others bear out
            if m not in best:
                ok, best[m] = free[part] & (votes[part] >= SEEN), (0, None)
                for r in runs(ok, 3, 25 // EVERY):
                    r = part[r[ok[r]]]
                    size = along(X[r])[-1] if len(r) >= 3 else 0
                    if size > LEAST:
                        best[m] = max(best[m], (size * min(votes[r].mean(), 8), r), key=lambda b: b[0])
        r = max(best.values(), key=lambda b: b[0])[1]
        if r is None:
            return out
        Y = X[r]
        for _ in range(2):                                                  # the middle of all that agree
            e, near = unit(np.gradient(_smooth(Y, 2), axis=0)), tree.query_ball_point(Y, 1.3 * NEAR)
            off = [np.median(X[k] - y, 0) if k else 0 * y for k, y in zip(near, Y)]     # smoothed, it may have left them
            Y = _smooth(Y + np.array([o - (o @ u) * u for o, u in zip(off, e)]), 3)
        k = np.unique(np.concatenate(near)).astype(int)
        g, size = Y - Y[0], along(Y)[-1]
        u = unit(Y[-1] - Y[0])
        bow = np.linalg.norm(g - (g @ u)[:, None] * u, axis=1).max()
        if np.median(votes[r]) >= BORNE_OUT and np.median(G[k, 9]) > SURE and size > LEAST and bow > max(BOW * size, 0.001):
            out.append(dict(X=Y, d=np.median(G[k, 8]) / FILL, rgb=np.median(G[k, 10:], 0)))
        gone = theirs(Y, 0.6)
        gone[r] = True
        best = {m: b for m, b in best.items() if not (gone & free)[parts[m]].any()}
        free &= ~gone
