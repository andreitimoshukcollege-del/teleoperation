"""Things that touch: one cluster of the height map divided into the things it holds.

The height map joins whatever touches: boxes side by side, a box on another one. How many things there are, the pictures
say: SAM, asked at points all over the cluster (ask), gives the same outline again and again for a thing, wherever in it
it was asked. A cluster that one sure outline covers is one thing and stays as it is (whole): a mug with its handle, a
box in two colours. In any other the outlines only propose borders, and the depth decides: a border is real where one
side stands above the other's surface (a step, or an inward bend, as where a box stands on another one or beside it).
Two faces of one box meet in an outward bend and a label lies flat in its face: no border (borders). What only one camera
sees of a thing and what only the other one sees are one when they lie at one height and all between them is hidden or
higher (one_level): a box under a smaller box. Without evidence nothing is divided."""
import cv2
import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

SURE = 0.80             # an outline counts from this score of SAM's own on ...
VOTES = 2               # ... when this many questions gave it ...
SAME = 0.80             # ... (outlines that overlap by this much are the same one) ...
ON = 0.70               # ... and this share of the depth points in it lie on the cluster
WHOLE = 0.90            # one outline with this share of the cluster's points: the cluster is one thing
PIECE = 0.0003          # a piece that shows less than this (m2) is none
SEAM_PX = 1.5           # depth pixels beside a border that say nothing about it ...
NEAR_M, NEAR_PX = 0.010, 4          # ... and two pieces meet where their other points come this close
AROUND_M, AROUND_PX = 0.012, 3      # a point's surface: its piece's points within the larger of the two
ABOVE_M, ABOVE_TAN = 0.003, 0.30    # above the other side's surface: by this, and by this times the distance
BORDER, REAL = 0.10, 5  # a border is real when this share of its point pairs is, and this many of them
FLAT = 0.9              # a top: the surface looks up within 25 degrees
LINK = 0.6              # a piece of one picture is a piece of the other when this share of what both see is
LEVEL_M = 0.005         # tops of one height, and two depth points on one surface
ALIKE = 0.8             # two points of one surface look the same way
OPEN = 0.2              # parts with more low ground than this seen between them are two things
CELL = 0.005


def distinct(masks, score):
    """[(mask, score)] the different sure outlines among SAM's answers (m, h, w), surest first."""
    F = masks.reshape(len(masks), -1).astype(np.float32)
    area = F.sum(1)
    left, out = (score > SURE) & (area > 80), []
    for i in np.argsort(-score):
        if not left[i]:
            continue
        both = F @ F[i]
        same = left & (both > SAME * (area + area[i] - both))
        left &= ~same
        if same.sum() >= VOTES:
            out.append((masks[i], float(score[i])))
    return out


def pieces(found, px, on, area):
    """Per depth point of one picture the piece it is in, -1 for none; None when the cluster is one thing there. found:
    distinct's outlines, px (n, 2): the points' pixels, on (n,): those that lie on the cluster, area (n,): what each of them
    stands for (m2). Of two outlines, one inside the other, the smaller one names the points: whether it is a thing or a
    part of one, the borders say."""
    lab = np.full(len(px), -1)
    inside = [m[px[:, 1], px[:, 0]] for m, _ in found]
    inside = [i & on for i in inside if area[i & on].sum() >= max(PIECE, ON * area[i].sum())]
    if any(area[i].sum() >= WHOLE * area[on].sum() for i in inside):
        return None
    for k, i in enumerate(sorted(inside, key=lambda i: -area[i].sum())):
        lab[i] = k
    for k in range(len(inside)):
        if area[lab == k].sum() < PIECE:
            lab[lab == k] = -1
    return lab


def normals(P, lab, eye, pitch):
    """The surface's direction at every point of a piece, from the piece's own points around it, towards the camera."""
    N = np.zeros_like(P)
    for k in np.unique(lab[lab >= 0]):
        i = np.flatnonzero(lab == k)
        near = cKDTree(P[i]).query_ball_point(P[i], np.maximum(AROUND_M, AROUND_PX * pitch[i]))
        for a, js in zip(i, near):
            if len(js) >= 5:
                Q = P[i[js]] - P[i[js]].mean(0)
                n = np.linalg.eigh(Q.T @ Q)[1][:, 0]
                N[a] = n if n @ (eye - P[a]) > 0 else -n
    return N


def borders(P, N, px, lab, scale, pitch):
    """{(a, b): (point pairs along the border between the pieces a < b, share of them that is real)} in one picture. scale
    (n,): its pixels per metre at the points, pitch (n,): metres between two neighbours of them. The points next to the
    other piece are left out: at a step the depth runs from one side to the other in a ramp."""
    out, ks = {}, np.unique(lab[lab >= 0])
    trees = {k: cKDTree(px[lab == k]) for k in ks}
    for x, a in enumerate(ks):
        for b in ks[x + 1:]:
            i, j = np.flatnonzero(lab == a), np.flatnonzero(lab == b)
            i = i[trees[b].query(px[i])[0] > SEAM_PX * (pitch * scale)[i]]
            j = j[trees[a].query(px[j])[0] > SEAM_PX * (pitch * scale)[j]]
            if len(i) < 5 or len(j) < 5:
                continue
            real = []
            for s, o in ((i, j), (j, i)):
                d, w = cKDTree(px[o]).query(px[s])
                near = d < (NEAR_M + NEAR_PX * pitch[s]) * scale[s]
                s, o = s[near], o[w[near]]
                good = (np.abs(N[s]).sum(1) > 0) & (np.abs(N[o]).sum(1) > 0)
                s, o = s[good], o[good]
                step = P[o] - P[s]
                up = np.maximum((step * N[s]).sum(1), -(step * N[o]).sum(1))
                real.append(up > np.maximum(ABOVE_M, ABOVE_TAN * np.linalg.norm(step, axis=1)))
            real = np.concatenate(real)
            if len(real) >= 8:
                out[int(a), int(b)] = len(real), float(real.mean())
    return out


def tops(h, N, up, lab, area):
    """{piece: the height of its top} for the pieces that show one: h (n,): the points' heights over the ground."""
    out = {}
    for k in np.unique(lab[lab >= 0]):
        i = (lab == k) & (N @ up > FLAT)
        if area[i].sum() >= PIECE:
            out[int(k)] = float(np.median(h[i]))
    return out


def one_surface(A, B, a, b):
    """{(x, y): area (m2)} of the surface that both pictures see, of x in the one and y in the other: points that lie
    together and look the same way. a, b: per point of the views A and B what it belongs to, -1 for nothing."""
    out = {}
    for X, Y, x, y in ((A, B, a, b), (B, A, b, a)):
        i, j = np.flatnonzero(x >= 0), np.flatnonzero(y >= 0)
        d, w = cKDTree(Y["P"][j]).query(X["P"][i], distance_upper_bound=LEVEL_M + 0.5 * float(Y["pitch"].max()))
        i, j = i[np.isfinite(d)], j[w[np.isfinite(d)]]
        same = (X["N"][i] * Y["N"][j]).sum(1) > ALIKE
        for p, q, m2 in zip(x[i[same]], y[j[same]], X["pitch"][i[same]] ** 2):
            k = (int(p), int(q)) if X is A else (int(q), int(p))
            out[k] = out.get(k, 0.0) + 0.5 * float(m2)
    return out


def open_between(XY, low):
    """Share of the ground between the points XY (n, 2; seen from above) where a camera sees something lower: low (m, 2)."""
    lo = XY.min(0) - 2 * CELL
    size = np.ceil((XY.max(0) - lo) / CELL).astype(int) + 3
    def cells(Q):
        c = np.floor((Q - lo) / CELL).astype(int)
        c = c[((c >= 0) & (c < size)).all(1)]
        img = np.zeros(size[::-1], bool)
        img[c[:, 1], c[:, 0]] = True
        return ndimage.binary_dilation(img), c
    mine, c = cells(XY)
    hull = np.zeros(size[::-1], np.uint8)
    cv2.fillConvexPoly(hull, cv2.convexHull(c.astype(np.int32)), 1)
    gap = (hull > 0) & ~mine
    return float((gap & cells(low)[0]).sum() / gap.sum()) if gap.any() else 0.0


def things(views, plan):
    """What the pieces of all pictures make up: [labels (n,) per picture], 0... views: per picture dict(P, N, h over the
    ground, pitch, lab, meet: borders', top: tops'); plan (3, 2): the ground's two directions.

    Pieces of one picture are one thing over a border that is none, the longest first. Pieces of two pictures are one where
    both see one surface. What is left only one camera sees: it is one with another whose top lies at the same height,
    when nothing low shows between them. Never two that a real border parts, or whose tops lie at two heights."""
    top = {(v, k): t for v, w in enumerate(views) for k, t in w["top"].items()}
    group = {(v, int(k)): {(v, int(k))} for v, w in enumerate(views) for k in np.unique(w["lab"][w["lab"] >= 0])}

    def apart(x, y):
        n, real = views[x[0]]["meet"].get(tuple(sorted((x[1], y[1]))), (0, 0)) if x[0] == y[0] else (0, 0)
        return (real >= BORDER and n * real >= REAL) or (x in top and y in top and abs(top[x] - top[y]) > LEVEL_M)

    def join(x, y):
        A, B = group[x], group[y]
        if A is B or any(apart(p, q) for p in A for q in B):
            return False
        A |= B
        group.update({k: A for k in B})
        return True

    def labels():
        gs = sorted({id(g): g for g in group.values()}.values(), key=min)
        name = {x: n for n, g in enumerate(gs) for x in g}
        return gs, [np.array([name.get((v, k), -1) for k in w["lab"].tolist()], int) for v, w in enumerate(views)]

    for v, w in enumerate(views):
        for (a, b), (n, real) in sorted(w["meet"].items(), key=lambda m: -m[1][0] * (1 - m[1][1])):
            join((v, a), (v, b))
    gs, lab = labels()
    for v in range(len(views)):
        for w in range(v + 1, len(views)):
            S = one_surface(views[v], views[w], lab[v], lab[w])
            for (a, b), m2 in sorted(S.items(), key=lambda s: -s[1]):
                if m2 >= PIECE / 2 and m2 >= LINK * min(sum(m for (x, y), m in S.items() if x == a),
                                                        sum(m for (x, y), m in S.items() if y == b)):
                    join(min(gs[a]), min(gs[b]))
    P, h = (np.concatenate([w[k] for w in views]) for k in ("P", "h"))
    more = True
    while more:
        gs, lab = labels()
        L, more = np.concatenate(lab), False
        level = [np.median([top[x] for x in g if x in top]) if any(x in top for x in g) else np.percentile(h[L == n], 97)
                 for n, g in enumerate(gs)]
        for a, b in ((a, b) for a in range(len(gs)) for b in range(a + 1, len(gs)) if abs(level[a] - level[b]) <= LEVEL_M):
            if open_between(P[(L == a) | (L == b)] @ plan, P[h < min(level[a], level[b]) - 2 * LEVEL_M] @ plan) < OPEN \
                    and join(min(gs[a]), min(gs[b])):
                more = True
                break
    return lab
