"""Flat things that are hard to tell apart: stacks of three that lie nearly flush, flush pairs, and flat letters. A group of
twelve is dealt them by ``deal`` (``scan_set.py mix ... --count 12 --evenings --flush``); ``mixed.table`` puts them on the table.

A step is how far the upper thing's side stands out over (+) or in from (-) the lower one's, at the middle of the lower one's side.
"""
from __future__ import annotations

import math

import numpy as np

from . import mixed
from .rig import rng

STEP_MM, TURN_DEG, HIGH_MM, SIDES = (1.0, 8.0), 3.0, 115.0, 0.50
EASE = 0.03                                 # mm the draw keeps inside the limits, for rounding
# what: (name, recipe, size in mm: length, width, height; a round thing: diameter, height)
SORTS = {"books": ("book", "book", ((150, 222), (105, 151), (20, 38))), "boxes": ("carton", "box", ((90, 190), (65, 130), (22, 45))),
         "small boxes": ("carton", "box", ((60, 110), (50, 80), (28, 50))), "tins": ("tin", "can", ((56, 98), (45, 70)))}
LETTER_MM, STROKE, STROKE_MM, THICK_MM, FILLS = (40, 80), (0.26, 0.38), 12.0, ((12.5, 15.0), (8.0, 12.0)), 0.78
OTHERS = 3                                  # at least so many other things lie on the table too


def count(what):
    return 3 * bool(what["stack"]) + 2 * bool(what["pair"]) + len(what["letters"])


def deal(cards, seed):
    """Six of twelve tables get a stack of three, two others a pair; letters lie on three of the six, one of the two and two of the
    rest; six have cables. "many" stays the number of all things on the table, but for ``OTHERS``."""
    if len(cards) != 12:
        raise ValueError("flush stacks, pairs and letters are dealt over twelve tables")
    r = rng(seed, "flush deal")
    p = [int(i) for i in r.permutation(12)]
    stacks = dict(zip(p[:6], (str(k) for k in r.permutation(["books"] * 3 + ["boxes"] * 2 + ["mixed"]))))
    pairs = dict(zip(p[6:8], ("tins", "small boxes")))
    some = [int(i) for of, n in ((p[:6], 3), (p[6:8], 1), (p[8:], 2)) for i in r.permutation(of)[:n]]
    letters = dict(zip(some, [("tl", "lu", "ut")[i % 3] for i in r.permutation(6)]))
    cables = set(rng(seed, "flush cables").permutation(12)[:6].tolist())
    for i, c in enumerate(cards):
        c["flush"] = {"stack": stacks.get(i), "pair": pairs.get(i), "letters": letters.get(i, "")}
        c.update(cables=i in cables, many=max(c["many"], count(c["flush"]) + OTHERS))
    return cards


def steps(low, up, at, deg):
    """[+x, -x, +y, -y] in mm: sizes of two rectangles, the upper one's middle in the lower one's axes and its turn; one size: discs."""
    if len(low) == 1:
        return [math.sqrt((up[0] / 2) ** 2 - at[1 - k] ** 2) + s * at[k] - low[0] / 2 for k in (0, 1) for s in (1, -1)]
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return [(up[k] / 2 + way * (n[0] * at[0] + n[1] * at[1])) / c - low[k] / 2 for k, n in ((0, (c, s)), (1, (-s, c))) for way in (1, -1)]


def _sides(L, W, H):
    return 2 * (L + W) * H / (L * W + 2 * (L + W) * H)


def _pile(r, sorts):
    """([size], [(x mm, y mm, degrees) of each upper one on its lower one]), drawn again until every rule is kept."""
    inside = lambda size, sort: all(lo <= x <= hi for x, (lo, hi) in zip(size, SORTS[sort][2]))
    for _ in range(100000):
        sizes, rel = [[round(float(r.uniform(*x)), 1) for x in SORTS[sorts[0]][2]]], []
        for sort in sorts[1:]:
            low = sizes[-1][:-1]
            up = [round(x + float(r.uniform(-14, 14)), 1) for x in low]
            at, deg = [round(float(x), 2) for x in r.uniform(-7, 7, 2)], round(float(r.uniform(-TURN_DEG, TURN_DEG)), 2)
            size = up + [round(float(r.uniform(*SORTS[sort][2][-1])), 1)]
            if not inside(size, sort) or not all(STEP_MM[0] + EASE <= abs(s) <= STEP_MM[1] - EASE for s in steps(low, up, at, deg)):
                break
            sizes.append(size), rel.append((*at, deg))
        else:
            if sum(s[-1] for s in sizes) <= HIGH_MM and (len(sizes) < 3 or min(_sides(*s) for s in sizes) >= SIDES):
                return sizes, rel
    raise ValueError(f"no flush pile of {sorts}")


def _colour(r, near=None, off=0.05):
    c = np.array(mixed.PAINT[r.integers(len(mixed.PAINT))] if near is None else near) + r.uniform(-off, off, 3)
    return np.clip(c, 0.03, 0.93).round(3).tolist()


def _looks(r, sorts, alike):
    """Every thing's look; of three, two alike and the third clearly different."""
    draw = lambda sort, colour: dict(zip(("kind", "gloss"), r.choice(mixed.KINDS[SORTS[sort][0]][3]).split()), colour=colour)
    out = [draw(s, _colour(r)) for s in sorts]
    if alike:
        a, b, other = (int(i) for i in r.permutation(3))
        out[b] = {**out[a], "colour": _colour(r, out[a]["colour"], 0.012)}
        while np.abs(np.subtract(out[other]["colour"], out[a]["colour"])).max() < 0.3:
            out[other]["colour"] = _colour(r)
    return [{"kind": str(x["kind"]), "colour": x["colour"], "gloss": str(x["gloss"])} for x in out]


def _letter(r, form, thick, white):
    form, u = f"letter_{form}", lambda x: round(float(r.uniform(*x)), 1)
    while True:
        L, W = u(LETTER_MM), u(LETTER_MM)
        t = round(float(r.uniform(*STROKE)) * min(L, W), 1)
        fills = {"letter_t": t * L + t * (W - t), "letter_l": t * L + t * (W - t), "letter_u": 2 * t * W + t * (L - 2 * t)}[form] / (L * W)
        if t >= STROKE_MM and STROKE[0] <= t / min(L, W) <= STROKE[1] and fills <= FILLS:
            break
    colour = r.uniform(0.88, 0.93, 3).round(3).tolist() if white else _colour(r)
    return {"asset": f"made/{form}", "size_mm": [L, W, u(thick)], "look": {"kind": "plain", "colour": colour, "gloss": str(r.choice(["matt", "satin"])), "thick_mm": t}}


def things(what, seed, others, plain):
    """([thing], {name: (x mm, y mm, degrees) on what carries it}), the lower ones first; others: the names that are taken;
    plain: no print on them, for a plain table."""
    r, out, rel, taken = rng(seed, "flush"), [], {}, list(others)

    def named(kind, t, **more):
        n = 1 + max([int(x.rsplit("-", 1)[1]) for x in taken if x.rsplit("-", 1)[0] == kind], default=0)
        taken.append(f"{kind}-{n}")
        out.append({"name": taken[-1], **t, "at": [0.0, 0.0], "yaw_deg": 0.0, **more})
        return taken[-1]

    for pile, n in ((what["stack"], 3), (what["pair"], 2)):
        if not pile:
            continue
        sorts = [pile] * n if pile != "mixed" else [str(x) for x in r.permutation(["books", "boxes", ("books", "boxes")[r.integers(2)]])]
        sizes, moved = _pile(r, sorts)
        low = None
        for sort, size, look, m in zip(sorts, sizes, _looks(r, sorts, n == 3), [None, *moved]):
            name, recipe, _ = SORTS[sort]
            size = size if len(size) == 3 else [size[0], *size]
            on = low
            low = named(name, {"asset": f"made/{recipe}", "size_mm": size, "look": {**look, "kind": "plain"} if plain else look}, **({"on": on} if on else {}))
            if on:
                rel[low] = m
    if what["letters"]:
        thick, white = r.permutation(2), r.permutation(2)
        for i, form in enumerate(what["letters"]):
            named("letter", _letter(r, form, THICK_MM[thick[i]], bool(white[i])))
    return out, rel
