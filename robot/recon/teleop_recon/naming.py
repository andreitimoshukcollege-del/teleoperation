"""Names a person reads: an object or obstacle part is called by its colour and shape ("teal box", "purple block",
"white column", "white overhang"), not object_3.

The colour is the median of the part's measured texels, named from a small palette in HSV; a part whose saturated texels
spread over three hues or more (a book cover, a printed box) is "multicoloured". The shape word comes from the part's own
extent on the support (the minimum-area rectangle of its vertices there, and its height above it), so it reads the same
whichever fit produced the mesh. Names are unique in a scan (a second "teal box" is "teal box 2"); the part's name is
the snake_case form ("teal_box"), its label the words then the old description in brackets, which the headset cuts at
" (" for what it shows. The old id stays in the part's meta as "id", and references to it (stands_on, the support's
dips) are renamed with it.
"""
import colorsys

import numpy as np

from .geom import plane_basis

SAT_MIN = 0.22          # a texel this saturated has a hue worth naming
GREY_SAT = 0.18         # a part whose median colour is less saturated than this is white, grey or black,
GREY_SPREAD = 0.11      # ... unless its channels lie farther apart than this: a pale colour in bright light
MULTI_SAT_SHARE = 0.12  # multicoloured: at least this share of its texels saturated (a book's pages are not) ...
MULTI_HUE_SHARE = 0.08  # ... and at least MULTI_HUES hue bins each holding this share of them
MULTI_HUES = 3
SMALL_M = 0.09          # every side under this: a block
FLAT = 0.35             # height under this share of the footprint's short side: flat

# hue bins, degrees: (upper bound, name); brown and tan are dark or pale oranges
_HUES = ((15, "red"), (40, "orange"), (68, "yellow"), (150, "green"), (200, "teal"), (255, "blue"), (290, "purple"),
         (335, "pink"), (360, "red"))


def _hue_name(h_deg):
    for top, name in _HUES:
        if h_deg < top:
            return name
    return "red"


def colour_name(rgb):
    """A colour word for texels rgb (k, 3) uint8 (the part's measured ones)."""
    rgb = np.asarray(rgb, float).reshape(-1, 3) / 255.0
    if len(rgb) == 0:
        return "grey"
    hsv = np.array([colorsys.rgb_to_hsv(*c) for c in rgb[:: max(1, len(rgb) // 4000)]])
    sat = (hsv[:, 1] >= SAT_MIN) & (hsv[:, 2] >= 0.25)
    if sat.mean() >= MULTI_SAT_SHARE:
        names = np.array([_hue_name(h * 360) for h in hsv[sat, 0]])
        _, counts = np.unique(names, return_counts=True)
        if (counts / counts.sum() >= MULTI_HUE_SHARE).sum() >= MULTI_HUES:
            return "multicoloured"
    med = np.median(rgb, 0)
    h, s, v = colorsys.rgb_to_hsv(*med)
    if s < GREY_SAT and s * v < GREY_SPREAD:
        return "white" if v > 0.68 else "black" if v < 0.22 else "grey"
    name = _hue_name(h * 360)
    if name in ("orange", "yellow") and h * 360 < 50:
        if v < 0.55:
            return "brown"
        if s < 0.5:
            return "tan"
    return name


def extent(V, n, d):
    """(long, short, height) of a part's vertices V on the plane (n, d): its footprint's sides and its own height
    (top to bottom along n, so an object on another reads its own), m."""
    import cv2
    n = np.asarray(n, float)
    u, v = plane_basis(n)
    o = -d * n
    q = np.stack([(V - o) @ u, (V - o) @ v], 1).astype(np.float32)
    (_, _), (w, l), _ = cv2.minAreaRect(q)
    hv = V @ n + d
    return float(max(w, l)), float(min(w, l)), float(hv.max() - hv.min())


def shape_word(long_m, short_m, h_m, kind="object", fit="", hangs=False):
    """The noun: column, wall or (hanging over the table) overhang for an obstacle, else cylinder, block, flat piece,
    flat box or box."""
    if kind == "obstacle":
        if hangs:
            return "overhang"
        return "column" if h_m >= 1.5 * long_m or long_m < 0.5 else "wall"
    if "cyl" in fit:
        return "cylinder"
    if max(long_m, short_m, h_m) < SMALL_M:
        return "block"
    if h_m < FLAT * short_m:
        return "flat piece" if long_m < 0.1 else "flat box"
    return "box"


def name_parts(parts, n, d, log=print):
    """Rename the object and obstacle parts (dicts with name, label, V, tex, cls_tex, meta) in place; returns
    {old: new}."""
    words, ren = {}, {}
    kept = {p["name"] for p in parts if "kept" in p["meta"]}       # from the scan before (keep.py): they have their names
    for p in parts:
        kind = p["meta"].get("kind")
        if kind not in ("object", "obstacle") or p["name"] in kept:
            continue
        tex, ctex = np.asarray(p["tex"]), np.asarray(p["cls_tex"])
        seen = tex[ctex < 128] if (ctex < 128).any() else tex.reshape(-1, 3)
        colour = colour_name(seen)
        fit = p["label"][p["label"].find("(") + 1:].split(",")[0] if "(" in p["label"] else ""
        long_m, short_m, h_m = extent(np.asarray(p["V"], float), n, d)
        w = f"{colour} {shape_word(long_m, short_m, h_m, kind, fit, 'bottom_m' in p['meta'])}"
        words.setdefault(w, []).append(p)
    for w, ps in words.items():
        free = (x for x in (w if i == 0 else f"{w} {i + 1}" for i in range(len(parts) + 1)) if x.replace(" ", "_") not in kept)
        for p, new in zip(ps, free):
            old = p["name"]
            desc = p["label"][p["label"].find("("):] if "(" in p["label"] else ""
            p["meta"]["id"] = old
            p["name"] = new.replace(" ", "_")
            p["label"] = f"{new} {desc}".strip()
            ren[old] = p["name"]
    for p in parts:
        m = p["meta"]
        if m.get("stands_on") in ren:
            m["stands_on"] = ren[m["stands_on"]]
        for dip in m.get("dips", []) or []:
            if isinstance(dip, dict) and dip.get("object") in ren:
                dip["object"] = ren[dip["object"]]
        for piece in m.get("outline") or []:                       # "carried on under <thing>" (tableoutline)
            what, _, of = piece.get("why", "").rpartition(" ")
            if of in ren:
                piece["why"] = f"{what} {ren[of]}"
    if ren:
        log(f"  names: {ren}")
    return ren
