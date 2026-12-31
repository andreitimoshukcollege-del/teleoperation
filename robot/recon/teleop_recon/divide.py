"""Things that touch: one cluster of the height map divided into the things it holds.

The height map joins whatever touches: boxes side by side, a box on another one. How many things there are, the fixed
cameras' pictures say: SAM, asked at points all over the cluster, gives the same outline again and again for a thing,
wherever in it it was asked. A cluster that one sure outline covers is one thing and stays as it is (pieces; of what is
hidden from that picture it says nothing: heard): a mug with its handle, a box in two colours. In any other the outlines
only propose borders, and the depth decides: a border is real where one side stands above the other's surface (a step, or an
inward bend, as where a box stands on another one or beside it). Two faces of one box meet in an outward bend and a label
lies flat in its face: no border (borders). What only one camera sees of a thing and what only the other one sees are one
when they lie at one height and all between them is hidden or higher (things): a box under a smaller box. Without evidence
nothing is divided.

Things that lie flush on each other show a border but no top of the lower one, so the height map can't give them their
shapes: what stays in one piece here keeps the heights of such borders (joints), and the build makes levels of a stack of
it (stack.py). A camera that sees only the top of a stack sees one thing: for a joint, one that sees the side is enough.

A few questions in the whole picture tell for every cluster of the table whether it is one thing; only what fails that, or
where an answer less sure takes a part of it for a thing, is asked all over, in an enlarged crop."""
import copy

import cv2
import numpy as np
import torch
from scipy import ndimage
from scipy.spatial import cKDTree

from . import objects as ob, sharp, stack
from .prim import flying_free

FEW, ASK_PX = 12, 36    # points asked per cluster at first; then one in every so many pixels of the enlarged crop
LOW_M = 0.008           # depth points nearer than this to the ground say nothing about what stands on it
SURE = 0.80             # an outline counts from this score of SAM's own on ...
VOTES = 2               # ... when this many questions gave it ...
SAME = 0.80             # ... (outlines that overlap by this much are the same one) ...
ON = 0.70               # ... and this share of the depth points in it lie on the cluster
HINT, PART = 0.60, 0.2  # a few questions' answer from this score that holds between this share of the cluster and all but
                        # this share, VOTES times, is worth asking all over: it decides nothing
WHOLE = 0.90            # one outline with this share of the cluster's points: the cluster is one thing
PIECE = 0.0003          # a piece that shows less than this (m2) is none
ASIDE = 0.2             # an outline of which no more than this lies in the one that holds the cluster is something beside it
HIDDEN, AWAY_M = 0.5, 0.010          # a picture that shows one thing says nothing about a piece of which this share lies,
                                    # in plan, further than this outside what it shows of that thing (a depth's edge is 3-9 mm off)
EDGE_PX = 4             # a piece that comes this close (depth pixels) to where its picture ends is cut off there: an outline ends a
                        # few pixels before that
CLEAR = 0.75            # ... and such a piece is another thing when this share of its border is real: a mallet's head is not
SEAM_PX = 1.5           # depth pixels beside a border that say nothing about it ...
NEAR_M, NEAR_PX = 0.010, 4          # ... and two pieces meet where their other points come this close
AROUND_M, AROUND_PX = 0.012, 3      # a point's surface: its piece's points within the larger of the two
ABOVE_M, ABOVE_TAN = 0.003, 0.30    # above the other side's surface: by this, and by this times the distance
BORDER, REAL = 0.10, 5  # a border is real when this share of its point pairs is, and this many of them
JOINT_M = 0.012         # one piece lies on another: the lower's highest points and the upper's lowest are this close (6 mm
                        # loses joints: an outline ends a few mm before the seam; 20 and 24 mm change nothing on the known tables)
FLAT = 0.9              # a top: the surface looks up within 25 degrees
LINK = 0.6              # a piece of one picture is a piece of the other when this share of what both see is
LEVEL_M = 0.005         # tops of one height, and two depth points on one surface
ALIKE = 0.8             # two points of one surface look the same way
OPEN = 0.2              # parts with more low ground than this seen between them are two things
CELL = 0.005
REST_M, UNDER = 0.008, 0.5          # a thing stands on another whose top is no more than this over its lowest visible
                                    # point, and which reaches under this share of it
HANG_M, HANG = 0.02, 0.5            # what begins this high over ground of which this share is seen stands on nothing
BELOW = 0.10            # what shows this share of its outline under the level it was cut at stands beside it, not on it


def eyes(s, cams):
    """What each fixed camera measures around seed s: [dict(v: its picture; per depth point P, px: its pixel there, h: its
    height over the seed's ground, pitch: metres between two of them, area (m2), scale: pixels per metre, on: it lies on s,
    within: or in a hollow of it, however low; edge: its picture ends there; eye, crop)]. cams: [(v, P, px, z, focal length, eye)]
    of whole pictures (points)."""
    out, hole = [], copy.copy(s)
    hole.cells = (ndimage.binary_fill_holes(s.cells[0]) & ~s.cells[0], s.cells[1])
    for v, P, px, z, f, eye in cams:
        h = P @ s.plane[0] + s.plane[1]
        on = (h > LOW_M) & (h < s.height + 0.01) & s.footprint_fn(0.01)(P)
        if on.sum() < 50:
            continue
        crop = sharp.crop_box(np.percentile(px[on], (1, 99), 0).ravel(), v["w"], v["h"])
        i = ((px > crop[:2]) & (px < np.array(crop[2:]) - 1)).all(1)
        q, seen = np.rint(px[i]).astype(int), np.pad(np.asarray(v["near"]["valid"], np.uint8), 1)
        edge = cv2.distanceTransform(seen, cv2.DIST_L2, 5)[q[:, 1] + 1, q[:, 0] + 1] < EDGE_PX * v["K"][0, 0] / f
        out.append(dict(v=v, P=P[i], px=px[i], h=h[i], on=on[i], edge=edge, within=on[i] | hole.footprint_fn(0)(P[i]),
                        pitch=z[i] / f, area=(z[i] / f) ** 2, scale=v["K"][0, 0] / z[i], eye=eye, crop=crop))
    return out


def points(v, view, med):
    """(v, P, px, z, focal length, eye): a fixed camera's own depth points (median picture med) that its colour picture v
    shows, flying pixels dropped."""
    y, x = np.nonzero(flying_free(med, view.K[0, 0]))
    P = view.backproject(x + 0.0, y + 0.0, med[y, x])
    Pc = P @ v["T"][:3, :3].T + v["T"][:3, 3]
    px = Pc[:, :2] / Pc[:, 2:] * np.diag(v["K"])[:2] + v["K"][:2, 2]
    i = np.flatnonzero(((px > 0) & (px < (v["w"] - 1, v["h"] - 1))).all(1))
    q = np.rint(px[i]).astype(int)
    i = i[np.asarray(v["near"]["valid"], bool)[q[:, 1], q[:, 0]]]
    return v, P[i], px[i], Pc[i, 2], view.K[0, 0], view.C


def ask(sam, e, few):
    """SAM's answers around one seed in one picture (eyes): [(which depth points it holds, the answer (256, 256) over ...,
    its score)] of the different sure ones, and what it covers of the picture (x0, y0, x1, y1)."""
    v, box, px = e["v"], (0, 0, e["v"]["w"], e["v"]["h"]) if few else e["crop"], e["px"][e["on"]]
    o, size = np.array(box[:2]), np.array(box[2:]) - box[:2]
    if few:
        im, keep, pts = v["img"], v, np.array(sharp._spread(px, FEW))
    else:
        z = sharp.SAM_PX / size.max()
        im, keep = cv2.resize(v["near"]["img"][box[1]:box[3], box[0]:box[2]], None, fx=z, fy=z,
                              interpolation=cv2.INTER_CUBIC), {}
        pts = np.unique(np.round((px - o) * z / ASK_PX), axis=0) * ASK_PX
        pts = pts[((pts > 4) & (pts < np.array(im.shape[1::-1]) - 4)).all(1)]
    m, score = sam.ask(im, pts, keep)
    at = torch.as_tensor((e["px"] - o + 0.5) / size * 2 - 1, dtype=m.dtype, device=m.device)
    M = (torch.nn.functional.grid_sample(m[None], at[None, None], align_corners=False)[0, :, 0] > 0).cpu().numpy()
    if few:
        a, all_ = M @ (e["area"] * e["on"]), e["area"][e["on"]].sum()
        e["rest"] = left_out(e, M[distinct(M, score)])
        e["hint"] = ((np.asarray(score) > HINT) & (a >= ON * (M @ e["area"])) & (a >= PART * all_)
                     & (a <= (1 - PART) * all_)).sum() >= VOTES or e["rest"]
    e["sure"] = M[np.asarray(score) > SURE]
    return [(M[i], m[i], score[i]) for i in distinct(M, score)], box


def left_out(e, found):
    """Whether the outlines found leave out as much of the seed as a thing shows, away from their edge."""
    out = e["on"] & ~found.any(0)
    if e["area"][out].sum() < PIECE or not found.any():
        return False
    away = cKDTree(e["P"][found.any(0)]).query(e["P"][out])[0] > AWAY_M
    return e["area"][out][away].sum() >= PIECE


def distinct(M, score):
    """The different sure outlines among SAM's answers, surest first: [index]. M (m, n): the depth points each holds."""
    F = M.astype(np.float32)
    area = F.sum(1)
    left, out = (score > SURE) & (area >= 10), []
    for i in np.argsort(-score):
        if not left[i]:
            continue
        both = F @ F[i]
        same = left & (both > SAME * (area + area[i] - both))
        left &= ~same
        if same.sum() >= VOTES:
            out.append(int(i))
    return out


def pieces(found, on, area, within=None, sure=()):
    """(per depth point of one picture the piece it is in, -1 for none; the points of the one outline that holds the cluster, or
    None). The labels are None when that outline is all there is: the cluster is one thing there. An outline holds the
    cluster when it lies on it, has WHOLE of it and no surer ones share it out between them. Another one may still lie
    beside it: a pen before a box is a tenth of what shows. found: per outline, surest first, the points it holds, on (n,):
    those that lie on the cluster, area (n,): what each of them stands for (m2), within (n,): those on it or in a hollow of
    it (a plate's inside lies as low as the table), sure: every sure answer, before like ones were made one: a mug's outline
    with and without its handle. Of two outlines, one inside the other, the smaller one names the points: whether it is a
    thing or a part of one, the borders say."""
    lab, held = np.full(len(on), -1), np.zeros(len(on), bool)
    within = on if within is None else within
    inside = [i for i in found if area[i & on].sum() >= PIECE and area[i & within].sum() >= ON * area[i].sum()]
    whole = None
    for i in inside:
        a = area[i & on].sum()
        if a >= ON * area[i].sum() and a >= WHOLE * area[on].sum() > area[held].sum():
            whole = i & on
            inside = [i] + [j for j in inside if area[j & on].sum() >= max(PIECE, ON * area[j].sum())
                            and area[i & j].sum() <= ASIDE * area[j].sum() and not around(area, sure, i & on, j & on)]
            break
        held = held | i & on
    if whole is not None and len(inside) == 1:
        return None, whole
    inside = [i & on for i in inside]
    for k, i in enumerate(sorted(inside, key=lambda i: -area[i].sum())):
        lab[i] = k
    for k in range(len(inside)):
        if area[lab == k].sum() < PIECE:
            lab[lab == k] = -1
    return lab, whole


def heard(views, plan):
    """The pictures (look) with what each in which one outline holds the cluster (held) has to say: what it sees of the others'
    pieces in there is one there too, and one with that. A piece it doesn't see there (HIDDEN) stays what it is. Where the
    picture shows nothing beside its one thing, that piece lies behind it, and only the other picture tells the two apart:
    that one must do so clearly, with no outline around both and a border that is real nearly everywhere."""
    if all(e["one"] for e in views):
        return []
    out = []
    for e in views:
        lab, told = np.where(e["on"], 0, -1) if e["one"] else e["lab"].copy(), np.zeros(len(e["on"]), bool)
        if e["held"] is not None:
            told |= np.isin(lab, held_by(e["held"], lab, e["area"]))
        for o in () if e["one"] else [o for o in views if o is not e and o["held"] is not None]:
            away = ~near_hull(o["P"][o["held"]] @ plan, e["P"] @ plan)
            share = {k: away[lab == k].mean() for k in np.unique(lab[lab >= 0])}
            seen = np.isin(lab, [k for k, a in share.items() if a < max(HIDDEN, 1e-6 + min(share.values()))])
            for k in np.unique(lab[(lab >= 0) & ~seen]) if o["one"] else ():
                n, real = np.array([(0, 0.0)] + [b for q, b in e["meet"].items() if k in q and seen[np.isin(e["lab"], q)].any()]).T
                if around(e["area"], e["sure"], lab == k, seen) or n @ real < CLEAR * n.sum():
                    seen |= lab == k
            lab[seen], told = lab[seen].min(initial=len(e["found"])), told | seen
        out.append(judged(dict(e, lab=lab, told=[int(k) for k in np.unique(lab[told & (lab >= 0)])]), np.cross(*plan.T)))
    return out if any(len(np.unique(e["lab"][e["lab"] >= 0])) > 1 for e in out) else []


def near_hull(A, B):
    """Which of the points B (n, 2) lie in the hull of the points A, or no further than AWAY_M outside it."""
    hull = cv2.convexHull(A.astype(np.float32))
    return np.array([cv2.pointPolygonTest(hull, p, True) for p in B.tolist()]) >= -AWAY_M


def held_by(held, lab, area):
    """The pieces lab that the points held hold."""
    return [k for k in np.unique(lab[lab >= 0]) if area[held & (lab == k)].sum() >= ON * area[lab == k].sum()]


def around(m2, found, *sets):
    """Whether VOTES of the answers found hold ON of each of the sets of the picture's points; each stands for m2."""
    return sum(all(m2[m & a].sum() >= ON * m2[a].sum() for a in sets) for m in found) >= VOTES


def judged(e, up):
    """The picture e (look) with its pieces' normals (N), borders (meet) and tops (top)."""
    e["N"] = normals(e["P"], e["lab"], e["eye"], e["pitch"])
    e["meet"] = borders(e["P"], e["N"], e["px"], e["lab"], e["scale"], e["pitch"])
    e["top"] = tops(e["h"], e["N"], up, e["lab"], e["area"])
    return e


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
    other piece are left out: at a step the depth runs from one side to the other in a ramp. Where a piece is too narrow for
    that they count too, a ramp also rises above the other side; a border that even they can't judge is none."""
    def judge(i, j):
        real = [np.zeros(0, bool)]
        for s, o in ((i, j), (j, i)) if min(len(i), len(j)) >= 5 else ():
            d, w = cKDTree(px[o]).query(px[s])
            near = d < (NEAR_M + NEAR_PX * pitch[s]) * scale[s]
            s, o = s[near], o[w[near]]
            good = (np.abs(N[s]).sum(1) > 0) & (np.abs(N[o]).sum(1) > 0)
            s, o = s[good], o[good]
            step = P[o] - P[s]
            up = np.maximum((step * N[s]).sum(1), -(step * N[o]).sum(1))
            real.append(up > np.maximum(ABOVE_M, ABOVE_TAN * np.linalg.norm(step, axis=1)))
        return np.concatenate(real)

    out, ks = {}, np.unique(lab[lab >= 0])
    trees = {k: cKDTree(px[lab == k]) for k in ks}
    for x, a in enumerate(ks):
        for b in ks[x + 1:]:
            all_ = np.flatnonzero(lab == a), np.flatnonzero(lab == b)
            far = [i[trees[o].query(px[i])[0] > SEAM_PX * (pitch * scale)[i]] for i, o in zip(all_, (b, a))]
            real, touch = judge(*far), sum(map(len, far)) < sum(map(len, all_))
            if touch and len(real) < 8:
                real = judge(*all_)
            if touch or len(real) >= 8:
                out[int(a), int(b)] = len(real), float(real.mean()) if len(real) >= 8 else 0.0
    return out


def joints(e):
    """{(lower, upper): (height, real point pairs)} in one picture (look): its pieces that lie one on the other over a real
    border. The largest pieces that together hold the cluster (WHOLE) are its layers, what is left over is a detail of one:
    a book's board, a label. Where one border is real, a layer's with fewer real pairs counts too."""
    on, held, layers = e["area"][e["on"]].sum(), 0.0, set()
    for m2, k in sorted(((e["area"][e["lab"] == k].sum(), int(k)) for k in np.unique(e["lab"][e["lab"] >= 0])), reverse=True):
        if held < WHOLE * on:
            layers.add(k)
            held += m2
    out, sure = {}, False
    for (a, b), (n, real) in e["meet"].items():
        if n * real < REAL or not {a, b} <= layers:
            continue
        a, b = sorted((a, b), key=lambda k: np.median(e["h"][e["lab"] == k]))
        lo, hi = np.percentile(e["h"][e["lab"] == a], 98), np.percentile(e["h"][e["lab"] == b], 2)
        if abs(hi - lo) <= JOINT_M:
            out[a, b] = float(e["top"].get(a, (lo + hi) / 2)), n * real
            sure |= real >= BORDER
    return out if sure else {}


def beside(views, plan):
    """Take away every joint whose lower piece shows no top and stands out from under the upper thing, in plan, with most of
    its points: an open bin or a round thing before a taller one. plan: things()'s."""
    lab = things(views, plan) if any(w["joints"] for w in views) else []
    for w, l in zip(views, lab):
        for a, b in [k for k in w["joints"] if k[0] not in w["top"]]:
            upper = np.concatenate([v["P"][k == l[w["lab"] == b][0]] for v, k in zip(views, lab)]) @ plan
            hull = cv2.convexHull(upper.astype(np.float32))
            if np.median([cv2.pointPolygonTest(hull, p, True) for p in (w["P"][w["lab"] == a] @ plan).tolist()]) < -JOINT_M:
                del w["joints"][a, b]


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


def _over(s, P):
    """The share of the points P that lie over seed s's cells."""
    ij, ok = ob._cells_of(s, P, s.grid)
    return s.cells[0][ij[ok, 0], ij[ok, 1]].sum() / len(P)


def things(views, plan):
    """What the pieces of all pictures make up: [labels (n,) per picture], 0... views: per picture dict(P, N, h over the
    ground, pitch, lab, meet: borders', top: tops', core: the core a piece lies in); plan (3, 2): the ground's two directions.

    What one outline held (told, heard()'s) is one thing whatever the borders say. Pieces of one picture are one thing over a
    border that is none, the longest first. Pieces of two pictures are one where both see one surface, or where they lie in
    one core. What is left only one camera sees: it is one with another whose top lies at the same height, when nothing low
    shows between them. A piece that its picture's end cuts off shows no outline of a thing, only where one goes on: it is one
    with what another picture shows at its place. Never two that a real border parts, or whose tops lie at two heights."""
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

    told = [(v, k) for v, w in enumerate(views) for k in w.get("told", ())]
    group.update({x: set(told) for x in told[:1]})
    group.update({x: group[told[0]] for x in told})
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
    core = [((v, k), j) for v, w in enumerate(views) for k, j in w.get("core", {}).items()]
    for (x, i), (y, j) in ((a, b) for n, a in enumerate(core) for b in core[:n]):
        if i == j:
            join(x, y)
    gs, lab = labels()
    for g in gs:
        if all((views[v].get("edge", False) & (views[v]["lab"] == k)).any() for v, k in g):
            Q = np.concatenate([views[v]["P"][views[v]["lab"] == k] for v, k in g]) @ plan
            at = [(near_hull(w["P"][l == n] @ plan, Q).mean(), min(o)) for n, o in enumerate(gs) if o is not g
                  for v, (w, l) in enumerate(zip(views, lab)) if v not in {x[0] for x in g} and (l == n).any()]
            for share, o in sorted(at, reverse=True):
                if share > HIDDEN and join(min(g), o):
                    break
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


def standing(s, P, L, P_fused, L_fused, top, level):
    """[(number, Seed)] of the things 0 ... of seed s, the lower ones first, each on the ground or on the one it stands on.
    P, L: depth points and the thing each belongs to; P_fused, L_fused: the same of the fused surface; top: their heights,
    level: whether a level top was seen of them. A thing that lies inside another's area can only be on it, however flat."""
    n, d = s.plane
    K, none = len(top), np.zeros(s.cells[0].shape, bool)

    def cells(X):
        c, (ij, ok) = none.copy(), ob._cells_of(s, X, s.grid)
        c[ij[ok, 0], ij[ok, 1]] = True
        return ndimage.binary_fill_holes(ndimage.binary_closing(np.pad(c, 1))[1:-1, 1:-1] | c)

    def hull(c):
        out = np.zeros(c.shape, np.uint8)
        cv2.fillConvexPoly(out, cv2.convexHull(np.argwhere(c)[:, ::-1].astype(np.int32)), 1)
        return out > 0
    own = [cells(np.concatenate([P[L == k], P_fused[L_fused == k]])) for k in range(K)]
    out, foot, on = {}, [np.percentile(P[L == k] @ n + d, 2) for k in range(K)], []
    for k in range(K):
        under = [j for j in range(K) if top[j] < min(top[k] - REST_M, foot[k] + REST_M)
                 and (own[k] & hull(own[j])).sum() >= UNDER * own[k].sum()
                 or level[j] and top[j] < top[k] and (own[k] & own[j]).sum() >= WHOLE * own[k].sum()]
        on.append(max(under, key=lambda j: top[j], default=None))
    for k in sorted(range(K), key=lambda k: -top[k]):       # what a thing stands on reaches under it
        if on[k] is not None:
            own[on[k]] |= own[k] & hull(own[on[k]])
    for k in sorted(range(K), key=lambda k: top[k]):
        beside = [j for j in range(K) if on[j] == on[k]]
        all_ = np.any([own[j] for j in beside], 0) | (s.cells[0] if on[k] is None else none)
        mine = all_ & (np.argmin([ndimage.distance_transform_edt(~own[j]) for j in beside], 0) == beside.index(k))
        X = P_fused[L_fused == k]
        base = 0.0 if on[k] is None else top[on[k]]
        a = out[k] = ob.Seed(s.id, X if len(X) >= 30 else P[L == k], (mine, s.cells[1]), (n, d - base), s.grid)
        a.level, a.on = (s.level, s.on) if on[k] is None else (out[on[k]].level + 1, out[on[k]])
        if on[k] is not None:
            b = out[on[k]]
            b.platform, b.top_m = True, base - (0.0 if on[on[k]] is None else top[on[on[k]]])
    return list(out.items())


def outline(e, answers):
    """(h, w) bool: SAM's answers to a question asked in the box e["box"], together, in the whole picture."""
    x0, y0, x1, y1 = e["box"]
    m = torch.nn.functional.interpolate(torch.stack(answers)[None], (y1 - y0, x1 - x0), mode="bilinear", align_corners=False)
    out = np.zeros((e["v"]["h"], e["v"]["w"]), bool)
    out[y0:y1, x0:x1] = m[0].amax(0).cpu().numpy() > 0
    return out


def goes_on(s, cams, sam):
    """Whether seed s, which stands on a platform, is only the upper part of something that leans on it or stands beside it:
    a picture shows it inside an outline most of which is not s, and gives none of its own, or its own goes on under the
    level it was cut at, where what stands on something shows nothing (where the lower part is hidden behind the platform
    the outline ends there, so another picture's is no objection)."""
    for e in eyes(s, cams):
        a, on = e["area"], e["on"]
        mine = max(((a[held & on].sum() / a[held].sum(), a[held & (e["h"] < -LEVEL_M)].sum() / a[held].sum())
                    for held, _, _ in ask(sam, e, True)[0] if a[held & on].sum() >= WHOLE * a[on].sum()), default=None)
        if mine and (mine[0] < 0.5 or mine[1] > BELOW):
            return True
    return False


def look(s, cams, sam):
    """eyes() with what SAM's answers make of seed s in each picture: its pieces (lab; one: they are one), their borders (meet),
    tops (top) and joints; none when all pictures show one thing. s.joints: the flush ones (the lower piece shows no top),
    of a platform all, for flush(). What was one thing to the few questions stays one: what a picture answers when asked all
    over gives only joints within it, for a mallet's head and handle are no two things; but what the few questions' outline
    left out may be another one."""
    views, s.joints = eyes(s, cams), []
    for few in (True, False):
        for e in views:
            e["found"], e["box"] = ask(sam, e, few)
            e["lab"], whole = pieces([m for m, _, _ in e["found"]], e["on"], e["area"], e["within"], e["sure"])
            e["one"] = e.get("one", False) or e["lab"] is None and not (few and e["rest"])
            e["held"] = whole if e.get("held") is None else e["held"]
            if not e["one"] and e["lab"] is not None and e["held"] is not None:
                of = held_by(e["held"], e["lab"], e["area"])
                e["lab"][np.isin(e["lab"], of)] = min(of, default=0)
        one = [e["lab"] is None for e in views]
        more = few and any(e["hint"] or e["lab"] is not None and e["lab"].max() > 0 and not around(
            e["area"], e["sure"], *(e["lab"] == k for k in np.unique(e["lab"][e["lab"] >= 0]))) for e in views)
        if any(one) and not more and (few or all(one)):
            return []
    parted = [e for e in views if e["lab"] is not None]
    for e in parted:
        e["joints"] = joints(judged(e, s.plane[0]))
    beside(parted, np.stack(ob.plane_basis(s.plane[0]), 1))
    s.joints = [j for e in parted for (a, _), j in e["joints"].items() if s.platform or a not in e["top"]]
    # for levels.outlines, until the flush pass is through; copies: an answer is cut from the tensor of all of them on the card
    s.views = [dict(e, found=[(m, a.cpu(), q) for m, a, q in e["found"]]) for e in views] if s.joints else None
    return views


def flush(s, top):
    """The heights between 0 and top (m), highest first, at which seed s is one thing lying on another: its joints
    (look), those of one height together."""
    groups = []
    for h, n in sorted(s.joints):
        if stack.COVER_GAP < h < top - stack.COVER_GAP:
            if not groups or h - groups[-1][-1][0] > stack.COVER_GAP:
                groups.append([])
            groups[-1].append((h, n))
    return [float(np.average([h for h, _ in g], weights=[n for _, n in g])) for g in groups][::-1]


def split(s, cams, sam, log=print, cores=()):
    """The things seed s holds: [(Seed, [(picture, its outline there (h, w) bool, SAM's score)])]; none when it is one.
    cores: the seeds that a level cut out of it: what stands free above the level is one thing where nothing parts it.
    Joints cut nothing here: they are for what stays in one piece (flush)."""
    plan = np.stack(ob.plane_basis(s.plane[0]), 1)
    views = heard(look(s, cams, sam), plan)
    if not views:
        return []
    for e in views:
        e["core"] = {k: j for j, o in enumerate(cores) for k in np.unique(e["lab"][e["lab"] >= 0]).tolist()
                     if _over(o, e["P"][e["lab"] == k]) >= WHOLE}
    lab = things(views, plan)
    area = np.array([[e["area"][l == k].sum() for k in range(max(x.max() for x in lab) + 1)] for e, l in zip(views, lab)])
    P, L, h = (np.concatenate(x) for x in zip(*((e["P"][e["on"]], l[e["on"]], e["h"][e["on"]]) for e, l in zip(views, lab))))
    ground = cKDTree(np.concatenate([e["P"][abs(e["h"]) < LEVEL_M] for e in views]) @ plan)
    # a thing is told from another one where one picture shows both; what is too small for a thing is part of its neighbour,
    # and so is what hangs in the air beside it: a strut, a handle
    keep = [k for k in range(area.shape[1]) if any(a[k] > 0 and (np.delete(a, k) > 0).any() for a in area)
            and area[:, k].sum() >= ob.MIN_AREA and (np.percentile(h[L == k], 2) < HANG_M
                                                     or (ground.query(P[L == k] @ plan)[0] < CELL).mean() < HANG)]
    top, level = {}, {}
    for k in keep:
        t = [e["top"][x] for e, l in zip(views, lab) for x in np.unique(e["lab"][l == k]) if x in e["top"]]
        top[k], level[k] = float(np.median(t) if t else np.percentile(h[L == k], 97)), bool(t)
    of, got = L, None
    while got is None:
        if len(keep) < 2:
            return []
        sure = np.isin(of, keep)
        L, tree = np.searchsorted(keep, of[sure]), cKDTree(P[sure])
        got = standing(s, P[sure], L, s.P, L[tree.query(s.P)[1]], [top[k] for k in keep], [level[k] for k in keep])
        bare = [keep[i] for i, a in got if a.cells[0].sum() * a.grid ** 2 < ob.MIN_AREA]
        if bare:            # a bottle's cap: it has no ground of its own and nothing level under it
            keep, got = [k for k in keep if k not in bare], None
    out = []
    for i, a in got:
        a.add_measured(P[L[tree.query(P)[1]] == i])
        shown = []
        for e, l in zip(views, lab):
            of = [(m, float(q)) for held, m, q in e["found"] if (held & e["on"]).any() and
                  e["area"][held & (l == keep[i])].sum() >= WHOLE * e["area"][held & e["on"]].sum()]
            if of:
                shown.append((e["v"], outline(e, [m for m, _ in of]), max(q for _, q in of)))
        out.append((a, shown))
    log(f"    object {s.id} is {len(out)} things that touch: " + ", ".join(
        f"{np.round(a.centre, 3).tolist()} {a.cells[0].sum() * a.grid ** 2 * 1e4:.0f} cm2, {a.height * 100:.1f} cm high"
        + (" on another" if a.on is not s.on else "") for a, _ in out))
    return out
