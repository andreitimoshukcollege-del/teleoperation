"""Ordinary mixed tables drawn from a seed: what somebody leaves on a table, where it lies, the room, the light, and how well
the cameras are known. All of it is drawn before anything is rendered. A table that can't stand as drawn gets new places,
never other things, inside :func:`table`, so the seeds in the description repeat it to the last digit.

    scan_set.py mix practice-29 --count 6 --seed 2712        # writes scenes/practice-29.json ... practice-34.json
    scan_set.py mix practice-41 --count 6 --seed 4141 --evenings      # each an evening of its own; rich, plain or between; some with cables
    scan_set.py mix practice-65 --count 12 --seed 4652 --evenings --flush     # flush stacks, flush pairs and letters too (``flush``)
"""
from __future__ import annotations

import math

import cv2
import numpy as np

from . import compose, flush, scene, shapes
from .rig import rng

# dealt out over a group of tables, so that a small group has the spread that was measured on the real recordings
CARDS = {
    "mode": ["wfov_binned", "wfov_binned", "nfov_unbinned"],
    "errors": ["1220", "1215", "1215", "board", "board", "board"],      # 4.1, 2.4 and 0.3 degrees between the Femtos
    "places": ["1220", "1215"],
    "thin": [2, 1, 1, 0, 0, 0],                                         # how many things of THIN
    "crowd": [True, False, False, False, False, False],
    "top": [("wood", (0.60, 0.43, 0.27), "satin"), ("wood", (0.74, 0.60, 0.43), "matt"), ("laminate", (0.72, 0.71, 0.68), "satin"),
            ("laminate", (0.45, 0.47, 0.50), "satin"), ("plain", (0.86, 0.85, 0.82), "satin"), ("speckle", (0.50, 0.46, 0.40), "matt")],
}
DETAIL = ["rich", "rich", "between", "between", "plain", "plain"]         # with --evenings: how much print there is for points to be found on
PICTURES = ("print", "label", "shapes", "stripes", "checks", "wood", "speckle")
PAINT = [(0.80, 0.70, 0.52), (0.86, 0.84, 0.79), (0.20, 0.33, 0.56), (0.66, 0.19, 0.17), (0.20, 0.42, 0.31), (0.84, 0.62, 0.20),
         (0.27, 0.28, 0.32), (0.55, 0.36, 0.50), (0.35, 0.55, 0.62), (0.82, 0.46, 0.22)]
CLAY = [(0.90, 0.89, 0.86), (0.84, 0.78, 0.66), (0.36, 0.46, 0.55), (0.26, 0.36, 0.32), (0.66, 0.38, 0.27), (0.22, 0.23, 0.27)]
CLOTH = [(0.45, 0.47, 0.50), (0.17, 0.22, 0.36), (0.38, 0.41, 0.27), (0.70, 0.45, 0.46), (0.78, 0.74, 0.66), (0.24, 0.42, 0.44)]
WOOD = [(0.72, 0.55, 0.36), (0.58, 0.40, 0.25), (0.45, 0.31, 0.20)]
DARK = [(0.07, 0.07, 0.08), (0.12, 0.14, 0.18), (0.30, 0.31, 0.33)]
WALLS = [(0.86, 0.85, 0.81), (0.78, 0.76, 0.70), (0.68, 0.73, 0.74), (0.82, 0.77, 0.66)]


def _wide(d, h):
    return lambda u: (lambda D: [D, D, u(*h)])(u(*d))


def _block(x, y, z):
    return lambda u: [u(*x), u(*y), u(*z)]


# name: (recipe, size in mm, colours, looks, more of the look)
KINDS = {
    "carton": ("box", _block((90, 190), (60, 130), (45, 110)), PAINT, ("print matt", "print satin", "label matt", "shapes satin"), {}),
    "tin": ("can", _wide((56, 98), (45, 125)), PAINT, ("label satin", "print satin", "shapes satin"), {}),
    "mug": ("mug", lambda u: (lambda D: [D + u(30, 36), D, u(82, 100)])(u(78, 88)), CLAY, ("plain glossy", "stripes satin", "label glossy"), {}),
    "cup": ("cup", _wide((74, 92), (84, 112)), CLAY, ("plain satin", "print matt"), {}),
    "book": ("book", _block((175, 230), (120, 158), (21, 38)), PAINT, ("print satin", "label satin", "shapes matt"), {}),
    "bowl": ("bowl", _wide((125, 170), (48, 70)), CLAY, ("plain glossy", "plain satin", "label glossy"), {}),
    "bottle": ("bottle", _wide((62, 78), (175, 245)), PAINT, ("label satin", "shapes satin"), {}),
    "ball": ("ball", lambda u: [u(58, 92)] * 3, PAINT, ("plain matt", "shapes satin"), {}),
    "tape": ("ring", _wide((92, 116), (24, 50)), PAINT, ("plain satin",), {}),
    "torch": ("torch", _wide((36, 48), (140, 210)), DARK + PAINT[3:6], ("plain satin",), {}),
    "screwdriver": ("screwdriver", _wide((28, 36), (190, 240)), PAINT[2:6], ("plain satin",), {}),
    "mallet": ("mallet", _block((230, 290), (90, 125), (26, 36)), WOOD, ("wood matt",), {}),
    "measure": ("box", _block((66, 78), (60, 72), (32, 40)), PAINT[3:6] + DARK, ("plain satin", "label satin"), {"round_mm": 8}),
    "pouch": ("pouch", _block((180, 230), (75, 115), (38, 62)), CLOTH, ("plain matt", "speckle matt", "stripes matt"), {}),
    "cloth": ("box", _block((150, 210), (110, 150), (24, 42)), CLOTH, ("stripes matt", "checks matt", "plain matt"), {"round_mm": 9}),
    "sponge": ("box", _block((95, 120), (62, 76), (28, 42)), PAINT[4:6] + CLOTH[3:4], ("speckle matt",), {"round_mm": 4}),
    "plate": ("plate", _wide((180, 230), (18, 24)), CLAY, ("plain glossy", "plain satin"), {}),
    "vase": ("vase", _wide((88, 112), (150, 205)), CLAY, ("plain satin", "plain matt", "stripes satin"), {}),
    "bin": ("open_box", _block((150, 210), (100, 140), (50, 80)), PAINT, ("plain satin", "plain matt", "shapes matt"), {}),
    "stand": ("bracket", _block((85, 120), (60, 85), (60, 85)), DARK + CLAY[:3], ("plain satin",), {}),
}
THIN = {
    "notebook": ("book", _block((185, 215), (130, 150), (11, 19)), PAINT, ("print satin", "shapes satin", "label matt"), {}),
    "phone": ("box", _block((148, 162), (70, 78), (10, 13)), DARK, ("plain glossy",), {"round_mm": 4}),
    "bar": ("box", _block((150, 178), (74, 86), (11, 17)), PAINT, ("print satin", "label satin"), {"round_mm": 1.5}),
    "board": ("box", _block((220, 265), (140, 175), (14, 19)), WOOD, ("wood matt",), {"round_mm": 3}),
    "case": ("box", _block((188, 192), (134, 137), (14, 15)), PAINT, ("print glossy", "shapes glossy"), {"round_mm": 1}),
}
COMMON = ("carton", "tin", "book", "mug", "cup", "bottle")
LIES, MAY_LIE = ("torch", "screwdriver"), ("tin", "bottle")
FLAT = ("carton", "book", "cloth", "notebook", "board", "case")         # something may stand on them
SMALL = ("mug", "cup", "tin", "tape", "measure", "sponge", "carton")    # what may stand on something

# where things are put: the middle of each, in metres; the arm of the recorded sweep comes down to 147 mm over the table
# for x 0 to 0.35 and y -0.35 to 0.35, and nowhere below 250 mm outside of it
REACH = ((0.10, -0.38), (0.66, 0.42))
ARM_LOW, FREE_MM = ((-0.3, -0.38), (0.38, 0.38)), 120.0
ROBOT = np.array([[-0.21, -0.13], [0.135, -0.13], [0.135, 0.13], [-0.21, 0.13]])
CELL, CORNER, CELLS = 0.002, np.array([-0.35, -0.70]), 700


def hand(count, seed, evenings=False):
    """The cards of every table of a group. evenings: the cards ``detail`` and ``cables`` too, from random numbers of their own."""
    r = rng(seed, "hand")
    dealt = {k: [c[i % len(c)] for i in r.permutation(count)] for k, c in CARDS.items()}
    many = r.permutation(np.resize(np.arange(4, 10), count))
    out = [{**{k: v[i] for k, v in dealt.items()}, "many": int(r.integers(10, 13)) if dealt["crowd"][i] else int(many[i])} for i in range(count)]
    if evenings:
        for c, i in zip(out, rng(seed, "detail").permutation(count)):
            c.update(errors="evening", detail=DETAIL[i % len(DETAIL)], cables=False)
        r = rng(seed, "cables")
        for some in ([c for c in out if c["detail"] == "plain"], [c for c in out if c["detail"] != "plain"]):      # one of the plain ones, one of the rest
            if some:
                some[r.integers(len(some))]["cables"] = True
    return out


def lying(recipe, size_mm):
    """turned_deg of a round thing on its side: it rests on the two rims on either side of its middle."""
    V, F, _ = shapes.joined(shapes.MADE[recipe](size_mm, {}, np.random.default_rng(0)))
    a, b, c = V[F].transpose(1, 0, 2)
    v = np.einsum("ij,ij->i", a, np.cross(b, c))
    middle = float(((a + b + c)[:, 2] / 4 * v).sum() / v.sum())
    P = np.unique(np.round(np.c_[V[:, 2], np.hypot(V[:, 0], V[:, 1])], 7), axis=0)
    tilt = [(P[P[:, 0] > middle, 1] - r) / (P[P[:, 0] > middle, 0] - z) for z, r in P[P[:, 0] <= middle]]
    return [round(90 - math.degrees(math.atan(min(t.max() for t in tilt))), 4), 0.0]


def _thing(r, name, of):
    recipe, size, colours, looks, more = of
    colour = np.clip(np.array(colours[r.integers(len(colours))]) + r.uniform(-0.05, 0.05, 3), 0.03, 0.93)
    kind, gloss = looks[r.integers(len(looks))].split()
    return {"name": name, "asset": f"made/{recipe}", "size_mm": size(lambda lo, hi: float(round(r.uniform(lo, hi)))), "at": [0.0, 0.0],
            "yaw_deg": 0.0, "look": {"kind": kind, "colour": colour.round(3).tolist(), "gloss": gloss, **more}}


def _things(r, many, thin):
    """[(kind, thing)], every one of another kind; the everyday ones come twice as often."""
    share = np.array([2.0 if k in COMMON else 1.0 for k in KINDS])
    names = [(k, THIN[k]) for k in r.permutation(list(THIN))[:thin]]
    names += [(k, KINDS[k]) for k in r.choice(list(KINDS), many - thin, replace=False, p=share / share.sum())]
    out, seen = [], {}
    for k, of in names:
        seen[k] = seen.get(k, 0) + 1
        t = _thing(r, f"{k}-{seen[k]}", of)
        if k in LIES or (k in MAY_LIE and r.random() < 0.15):
            t["turned_deg"] = lying(of[0], t["size_mm"])
        out.append((k, t))
    if r.random() < 0.45:           # one small thing stands on a flat one
        fits = [(a, b) for k, b in out if k in FLAT for j, a in out
                if j in SMALL and a is not b and "turned_deg" not in a and math.hypot(*a["size_mm"][:2]) < min(b["size_mm"][:2]) - 8]
        if fits:
            a, b = fits[r.integers(len(fits))]
            a["on"] = b["name"]
            out.sort(key=lambda x: "on" in x[1])
    return out


def _cells(P):
    m = np.zeros((CELLS, CELLS), np.uint8)
    cv2.fillConvexPoly(m, np.round((cv2.convexHull(np.asarray(P, np.float32))[:, 0] - CORNER) / CELL)[:, ::-1].astype(np.int32), 1)
    return m > 0


def _far(m):
    """Metres from every cell to the nearest one of m."""
    return cv2.distanceTransform((~m).astype(np.uint8), cv2.DIST_L2, 5) * CELL


def _put(d, r, crowd, rel={}):
    """Places for all things of d; False if there is no room. A crowd stands close round one spot, the rest where it falls.
    rel: how a thing lies on the one that carries it (x mm, y mm, degrees, in that one's axes), where it is not left to chance."""
    bodies = {b.name: b for b in scene.build(d, pictures=False)}
    T = bodies["table"]
    edge = np.asarray(T.info["outline_m"]) @ T.T[:2, :2].T + T.T[:2, 3]
    room = np.minimum(_far(~_cells(edge)) - 0.008, _far(_cells(ROBOT)) - 0.03)
    taken, spot = np.zeros((CELLS, CELLS), bool), r.uniform((0.34, 0.0), (0.44, 0.14))
    low = np.zeros((CELLS, CELLS), bool)
    a, b = (((np.array(p) - CORNER) / CELL).astype(int) for p in ARM_LOW)
    low[max(0, a[0]):b[0], a[1]:b[1]] = True
    things, S = {t["name"]: t for t in d["objects"]}, {}
    for n, t in things.items():
        S[n] = bodies[n].points() - bodies[n].T[:3, 3]
    for n in reversed(list(rel)):           # a pile is placed as one, by its lowest thing
        on, (x, y, deg) = things[n]["on"], rel[n]
        S[on] = np.vstack([S[on], S[n] @ scene.turned(deg).T + [1e-3 * x, 1e-3 * y, S[on][:, 2].max()]])
    high = {n: np.ptp(S[n][:, 2]) for n in S}
    for t in things.values():
        if "on" in t and t["name"] not in rel:
            high[t["on"]] += high[t["name"]]
    for n in sorted((n for n, t in things.items() if "on" not in t), key=lambda n: -np.prod(np.ptp(S[n][:, :2], axis=0))):
        near, found, gap = _far(taken), [], r.uniform(0.005, 0.015) if crowd else 0.022
        for _ in range(600):
            at, yaw = r.uniform(*REACH), float(round(r.uniform(-180, 180)))
            m = _cells(S[n][:, :2] @ scene.turned(yaw)[:2, :2].T + at)
            if m.any() and room[m].min() >= 0 and near[m].min() >= gap and not (1e3 * high[n] > FREE_MM and low[m].any()):
                found.append((float(np.hypot(*(at - spot))) if crowd else 0.0, at, yaw, m))
                if len(found) == (40 if crowd else 1):
                    break
        if not found:
            return False
        _, at, yaw, m = min(found, key=lambda x: x[0])
        things[n].update(at=[round(float(x), 4) for x in at], yaw_deg=yaw)
        taken |= m
    for t in things.values():
        if t["name"] in rel:
            on, (x, y, deg) = things[t["on"]], rel[t["name"]]
            to = np.array([x, y]) * 1e-3 @ scene.turned(on["yaw_deg"])[:2, :2].T
            t.update(at=[round(float(v), 5) for v in np.array(on["at"]) + to], yaw_deg=round(on["yaw_deg"] + deg, 2))
        elif "on" in t:
            t.update(at=[round(x + float(r.uniform(-0.006, 0.006)), 4) for x in things[t["on"]]["at"]], yaw_deg=float(round(r.uniform(-180, 180))))
    return True


def _touch(d, r, pairs):
    """Push things level against their nearest neighbour until they touch."""
    alone = [t for t in d["objects"] if "on" not in t and t["name"] not in {x.get("on") for x in d["objects"]}]
    for i in r.permutation(len(alone))[:pairs]:
        t = alone[i]
        to = min((o for o in d["objects"] if o is not t and "on" not in o), key=lambda o: math.dist(o["at"], t["at"]))
        compose.slide(d, t["name"], math.degrees(math.atan2(to["at"][1] - t["at"][1], to["at"][0] - t["at"][0])), 0.0)


def _room(r, far, left):
    """A closed room round the table with one to three pieces in it."""
    paint = lambda c, k="plain", g="matt": {"kind": k, "colour": [round(float(x), 3) for x in np.clip(np.array(c) + r.uniform(-0.04, 0.04, 3), 0, 0.92)], "gloss": g}
    east, north, west, south = far + r.uniform(0.9, 1.8), left + r.uniform(0.9, 1.7), -r.uniform(1.7, 2.6), -r.uniform(1.6, 2.6)
    look = paint(WALLS[r.integers(len(WALLS))])
    out = [{"name": f"wall-{n}", "asset": "made/slab", "kind": "wall", "size_mm": list(s), "at": [round(float(x), 3) for x in at], "look": look}
           for n, s, at in (("east", (60, 5600, 2700), (east + 0.03, 0)), ("north", (5600, 60, 2700), (0, north + 0.03)),
                            ("west", (60, 5600, 2700), (west - 0.03, 0)), ("south", (5600, 60, 2700), (0, south - 0.03)))]
    pieces = {
        "cupboard": ("slab", "shelf", (450, 900, 1900), (east - 0.24, r.uniform(-0.8, 0.9)), 0.0, paint(WOOD[r.integers(3)], "wood")),
        "sideboard": ("slab", "shelf", (1500, 420, 800), (r.uniform(-0.5, 0.9), north - 0.23), 0.0, paint(CLAY[r.integers(4)], "laminate", "satin")),
        "poster-east": ("box", "other", (10, 700, 500), (east - 0.006, r.uniform(-0.7, 0.7)), r.uniform(0.8, 1.3), paint(PAINT[r.integers(10)], "print", "satin")),
        "poster-north": ("box", "other", (600, 10, 800), (r.uniform(-0.3, 1.0), north - 0.006), r.uniform(0.9, 1.3), paint(PAINT[r.integers(10)], "shapes", "satin")),
        "crate": ("box", "other", (520, 390, 340), (east - 0.4, r.uniform(-0.9, 0.9)), 0.0, paint(PAINT[0], "label")),
    }
    for n in sorted(r.permutation(list(pieces))[:r.integers(1, 4)]):
        recipe, kind, size, at, up, look = pieces[n]
        if n == "crate" and any(x["name"] == "cupboard" for x in out):
            continue
        out.append({"name": str(n), "asset": f"made/{recipe}", "kind": kind, "size_mm": list(size), "at": [round(float(x), 3) for x in at], "look": look,
                    **({"raise_m": round(float(up), 3)} if up else {})})
    return out


def _detail(d, r, detail):
    """Make the table rich in print or plain."""
    looks = lambda t: (KINDS | THIN)[t["name"].rsplit("-", 1)[0]][3]
    tops = [c for c in CARDS["top"] if (c[0] in ("wood", "speckle")) == (detail == "rich")]
    top = d["table"]["look"]
    if top["kind"] not in {c[0] for c in tops}:
        kind, colour, gloss = tops[r.integers(len(tops))]
        top.update(kind=kind, colour=[round(float(x), 3) for x in np.array(colour) + r.uniform(-0.03, 0.03)], gloss=gloss)
    if detail == "rich":
        for t in d["objects"]:
            some = [x.split() for x in looks(t) if x.split()[0] in PICTURES]
            if some and t["look"]["kind"] not in PICTURES:
                t["look"]["kind"], t["look"]["gloss"] = some[r.integers(len(some))]
        return
    some = [t for t in d["objects"] if any(x.startswith("label") for x in looks(t))] or d["objects"]
    one = some[r.integers(len(some))]
    for t in d["objects"]:
        t["look"]["kind"] = "label" if t is one else "plain"
    d["room"]["things"] = [t for t in d["room"]["things"] if not t["name"].startswith("poster")]


def _bend(at, heading_deg, parts, step=0.004):
    """A level line from at: parts are (metres, degrees it turns over them)."""
    a, out = math.radians(heading_deg), [np.asarray(at, float)]
    for length, turn in parts:
        n = max(1, round(length / step))
        for _ in range(n):
            a += math.radians(turn) / n / 2
            out.append(out[-1] + length / n * np.array([math.cos(a), math.sin(a)]))
            a += math.radians(turn) / n / 2
    return np.array(out)


def _values(m, P):
    i, j = np.clip(np.round((np.asarray(P) - CORNER) / CELL).astype(int), 0, CELLS - 1).T
    return m[i, j]


def _cable(d, name, thick, colour, path):
    t = {"name": name, "asset": "made/cable", "kind": "cable", "size_mm": [thick], "path_m": path, "look": {"kind": "plain", "colour": list(colour), "gloss": "satin"}}
    d["room"]["things"].append(t)
    return t


def _cables(d, r):
    """Three cables among the things that stand: a black one in a loop over itself, a blue one across it and close by a thing, a
    thin one that hangs from a post. False if this draw finds no way."""
    bodies = {b.name: b for b in scene.build(d, pictures=False)}
    T = bodies["table"]
    edge = _far(~_cells(np.asarray(T.info["outline_m"]) @ T.T[:2, :2].T + T.T[:2, 3])) - 0.010
    things = np.zeros((CELLS, CELLS), bool)
    for t in d["objects"]:
        things |= _cells(bodies[t["name"]].points()[:, :2])
    near, robot, black = _far(things), _far(_cells(ROBOT)), np.zeros((CELLS, CELLS), bool)
    room = np.minimum(edge, np.minimum(near, robot - 0.02) - 0.002)
    some = lambda draw, good: next((x for x in (draw() for _ in range(3000)) if good(x)), None)
    thick = [round(float(r.uniform(*x)), 1) for x in ((7, 9), (5, 6), (3, 4.5))]
    half = [x / 2e3 for x in thick]
    place = lambda: (r.uniform(*REACH), r.uniform(-180, 180))

    def loop():
        R, turn = r.uniform(0.056, 0.075), r.uniform(245, 285) * r.choice([-1, 1])
        ends = R + r.uniform(0.05, 0.12, 2)
        return _bend(*place(), [(ends[0], 0), (R * math.radians(abs(turn)), turn), (ends[1], 0)]), ends
    got = some(loop, lambda x: _values(room, x[0]).min() >= half[0])
    if got is None:
        return False
    q, ends = got
    i, j = int(ends[0] / 0.004), len(q) - int(ends[1] / 0.004)
    under = int(np.argmin(np.linalg.norm(q[:i, None] - q[None, j:], axis=2).min(1)))
    path = compose.lay(d, q.tolist(), thick[0], 6 * thick[0])
    cut = under + 20                                      # what comes later is laid over the first part, which ends well before it
    first = _cable(d, "cable-black", thick[0], (0.05, 0.05, 0.06), path[:under + 11])
    first["path_m"] = path[:cut] + compose.lay(d, [p[:2] for p in path[cut:]], thick[0], 6 * thick[0])
    for a, b in zip(q, q[1:]):
        black |= _far_line(a, b)
    length = lambda: r.uniform(0.45, 0.9)
    q = some(lambda: _bend(*place(), [(length(), r.uniform(25, 110) * r.choice([-1, 1]))]),
             lambda q: _values(room, q).min() >= half[1] and _values(near, q).min() <= half[1] + 0.014 and _values(black, q[8:-8]).any())
    if q is None:
        return False
    _cable(d, "cable-blue", thick[1], (0.16, 0.30, 0.50), compose.lay(d, q.tolist(), thick[1], 6 * thick[1]))
    for a, b in zip(q, q[1:]):
        black |= _far_line(a, b)
    room = np.minimum(room, _far(black) - 0.006)
    low = np.array(ARM_LOW)

    def hung():
        (at, way), high = place(), r.uniform(0.060, 0.160)
        u = np.array([math.cos(math.radians(way)), math.sin(math.radians(way))])
        level, lies = r.uniform(0.9, 1.6) * high, r.uniform(0.10, 0.25)
        q = _bend(at + u * (0.026 + level), way, [(lies, r.uniform(-60, 60))])
        return at, u, way, high, level, np.vstack([at + u * k for k in np.arange(0.026, 0.026 + level, 0.004)] + [q]), q
    inside = lambda at: ((at > low[0] - 0.02) & (at < low[1] + 0.02)).all()
    got = some(hung, lambda x: _values(room, x[0][None]).min() >= 0.024 and _values(room, x[5]).min() >= half[2] and not (inside(x[0]) and x[3] > 0.105))
    if got is None:
        return False
    at, u, way, high, level, _, q = got
    d["room"]["things"].append({"name": "post", "asset": "made/box", "kind": "other", "size_mm": [28, 28, round(1e3 * high) + 10], "at": [round(float(x), 4) for x in at],
                                "yaw_deg": round(float(way), 1), "look": {"kind": "plain", "colour": [0.3, 0.3, 0.32], "gloss": "satin"}, "on": "table"})
    flat = compose.lay(d, q.tolist(), thick[2], 6 * thick[2])
    top = [*(at + 0.026 * u), scene.TABLE_Z + round(high, 3)]
    fall, lo, hi = top[2] - flat[0][2], 1e-3, 50.0        # the catenary that comes down level: fall = c (cosh(level / c) - 1)
    for _ in range(60):
        c = (lo + hi) / 2
        lo, hi = (c, hi) if c * (math.cosh(min(level / c, 50)) - 1) > fall else (lo, c)
    path = compose.hang(top, flat[0], c * math.sinh(level / c))
    out = [[round(float(x), 5) for x in (*(at + k * u), top[2])] for k in (0.0145, 0.020)]
    _cable(d, "cable-thin", thick[2], [(0.86, 0.86, 0.84), (0.05, 0.05, 0.06)][r.integers(2)], out + path[:-1] + flat)
    return True


def _far_line(a, b):
    m = np.zeros((CELLS, CELLS), np.uint8)
    p, q = (tuple(int(x) for x in np.round((np.asarray(k) - CORNER) / CELL)[::-1]) for k in (a, b))
    cv2.line(m, p, q, 1)
    return m > 0


def table(name, seed, card, tags=()):
    """The description of one table, drawn from its seed; card: what the group's deal gave it."""
    r = rng(seed, "mixed table")
    far, left, size = r.uniform(0.70, 0.95), r.uniform(0.42, 0.54), [round(float(r.uniform(*x)), 2) for x in ((1.25, 1.75), (0.82, 1.0))]
    kind, colour, gloss = card["top"]
    things = [t for _, t in _things(r, card["many"] - (flush.count(card["flush"]) if "flush" in card else 0), card["thin"])]
    d = {"scene": name, "set": name.rsplit("-", 1)[0], "seed": int(seed), "tags": ["mixed", *(["crowd"] if card["crowd"] else []), *(["thin-things"] if card["thin"] else []), *tags],
         "sweep": "real-20261220", "femto_mode": card["mode"],
         "cameras": {"places": card["places"], "move_mm": float(round(r.uniform(0, 40))), "turn_deg": round(float(r.uniform(0, 3)), 1)}, "errors": card["errors"],
         "table": {"size_m": [*size, round(float(r.uniform(0.02, 0.045)), 3)], "at": [round(float(far - size[0] / 2), 3), round(float(left - size[1] / 2), 3)],
                   "yaw_deg": round(float(r.uniform(-4, 4)), 1), "top_z": scene.TABLE_Z,
                   "look": {"kind": kind, "colour": [round(float(x), 3) for x in np.array(colour) + r.uniform(-0.03, 0.03)], "gloss": gloss}},
         "room": {"floor_below_m": round(float(r.uniform(0.70, 0.97)), 3), "floor": {"kind": ["speckle", "tiles", "wood"][r.integers(3)], "colour": [round(float(x), 3) for x in np.array(CLOTH[r.integers(6)]) * 0.9], "gloss": "matt"},
                  "things": _room(r, far, left)},
         "light": {"lamp": [round(float(x), 2) for x in r.uniform((-0.6, -1.1, 1.4), (1.3, 1.2, 2.0))], "lamp_share": round(float(r.uniform(0.25, 0.55)), 2), "level": round(float(r.uniform(0.7, 1.05)), 2)},
         "objects": things}
    if "detail" in card:
        d["evening"] = "drawn"
        d["tags"] += [card["detail"], *(["cables"] if card["cables"] else [])]
        if card["detail"] != "between":
            _detail(d, rng(seed, "detail"), card["detail"])
    rel = {}
    if "flush" in card:
        more, rel = flush.things(card["flush"], seed, [t["name"] for t in things], card["detail"] == "plain")
        d["objects"] += more
    pairs = 3 if card["crowd"] else int(r.random() < 0.3)
    for k in range(60):
        r = rng(seed, f"mixed places {k}")
        if _put(d, r, card["crowd"], rel):
            _touch(d, r, pairs)
            if not compose.check(scene.build(d, pictures=False)):
                break
    else:
        raise ValueError(f"{name}: these things find no place on this table in 60 draws")
    if not card.get("cables"):
        return d
    bare = d["room"]["things"]
    for k in range(60):
        d["room"]["things"] = list(bare)
        if _cables(d, rng(seed, f"cables {k}")) and not compose.check(scene.build(d, pictures=False)):
            return d
    raise ValueError(f"{name}: three cables find no way over this table in 60 draws")


def tables(first, count, seed, evenings=False, flat=False):
    """Descriptions first, first + 1, ... ("practice-29"), one for each card of the group's deal. flat: with ``flush``'s things."""
    cards = hand(count, seed, evenings or flat)
    if flat:
        flush.deal(cards, seed)
    of, n = first.rsplit("-", 1)
    return [table(f"{of}-{int(n) + i:02d}", 100 * seed + int(n) + i, c, [f"drawn-{seed}"]) for i, c in enumerate(cards)]
