"""The chosen bodies go into the finished scan.

    scan = put("scan.tscan", case, fit.choose(...), network="...")
    scan_file.save("new.tscan", scan)

A thing stays the same thing: its name, its place in the file and what the manifest says it is. New are its shape, its paint, its pieces for
the simulation, what it stands on and one field, ``second_pass``. Every other part is written as it was, byte for byte, but for a rough
one that holds pieces of the same thing: those go (_leftovers).

The paint is made by the build's own code (Build.texture_labels, texture.bake), from what the state kept: the pictures as JPEG and one mask
a picture. Not in the state are the sharp and the first outline apart, which arm frames the fixed cameras confirmed and the wires' own depth.
So a picture's one mask stands for both outlines, an arm frame without ``pose_ok`` paints only what no fixed camera sees, and the drawn
wires hide what is behind them.
"""
import copy

import cv2
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

from .. import export, physics, scan_file
from . import explain

FIELD = "second_pass"
OF_OLD_SHAPE = ("shape", "solids", "fixed_iou", "heldout", "sdf_med_mm", "thresholds", "on_top", "physics")   # not true of the new one
DRAWN = ("object", "obstacle", "support", "scene")      # the kinds of part the build has when it paints
MEASURED_M = 0.008                                      # Build.parts_geometry: a fitted shape's corner this near a measured point is measured
SAME_M = 0.004                                          # a neighbour's measured surface this near the new body, facing the same way, is the body's
STRIP_M = 0.008                                         # ... but not where the neighbour's own surface begins within this: two things side by side
CUT_M = 0.006                                           # what goes round such a place: all this near the body
HANG_M = 0.025                                          # ... and this near the place; and what is cut off by it and reaches no further
LEAST = 0.1                                             # with less than this share of its surface left, a part would be gone: it stays whole


def put(scan, case, choices, log=print, *, network, masks=None):
    """The scan (a path or scan_file.load's) with the bodies of choices {part name: fit.Choice} in it, as a scan_file.Scan. network: whose
    bodies they are, for the manifest. masks {seed id: [(picture's name, mask, ignore)]}: whole outlines, taken before those of the fit."""
    d = scan if isinstance(scan, scan_file.DecodedScan) else scan_file.load(str(scan))
    out = physics.to_scan(d)
    if not choices:
        return out
    names = [p.name for p in out.parts]
    stands_for = {g: n for n, c in choices.items() for g in c.gone}         # {a part that leaves: whose body is there instead}
    odd = [n for n in [*choices, *stands_for] if n not in names] + [n for n in choices if n in stands_for]
    if odd:
        raise ValueError(f"no part of the scan can be replaced under these names: {odd}")
    out.manifest = _manifest(out.manifest, {p.name: p.label for p in out.parts}, choices, stands_for, network)
    out.parts = [p for p in out.parts if p.name not in stands_for]
    _leftovers(out, choices, log)
    new = _painted(out, case, choices, stands_for, masks or {}, log)
    out.parts = [new.get(p.name, p) for p in out.parts]
    physics.add_or_say_why(out, log)
    _stand(out.manifest, choices)
    return out


def _stand(man, choices):
    """What the new shapes stand on is what the simulation found under them; without its blocks the scan's old word stays."""
    for name in choices:
        m = man["part_meta"][name]
        if "physics" in m:
            for x in [m] + [o for o in (man.get("scores") or {}).get("objects") or [] if o.get("name") == name]:
                x["stands_on"] = m["physics"]["stands_on"]


def _leftovers(scan, choices, log):
    """Takes out of the rough neighbours what the new bodies stand for: where the cut-outs were wrong, one holds a ring of this thing's walls.

    Being inside a body is no reason to go: a ball lies in its bowl. But two things that touch face each other, and no camera sees where they
    do. So a neighbour's surface is the body's own only where it was measured, lies on the body and faces the same way, over more than a strip.
    Fitted shapes are whole things and stay."""
    meta = scan.manifest["part_meta"]
    for k, p in enumerate(scan.parts):
        m = meta.get(p.name) or {}
        if p.name in choices or m.get("kind") != "object" or physics.sort_of(p.label or "", str(m.get("shape") or "")) != "measured":
            continue
        V, F = np.asarray(p.positions, float).reshape(-1, 3), np.asarray(p.indices, np.int64).reshape(-1, 3)
        c = np.asarray(np.frombuffer(p.classes, np.uint8) if isinstance(p.classes, bytes) else p.classes)
        measured, stays = c[F].mean(1) < .5, np.ones(len(F), bool)
        for name, new in choices.items():
            gone = _of_body(V, F, measured, *_outward(np.asarray(new.V, float), np.asarray(new.F, np.int64)))
            area = np.linalg.norm(np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]), axis=1) / 2
            if not (gone & stays).any():
                continue
            if area[stays & ~gone].sum() < LEAST * area.sum():
                log(f"  {p.name}: nearly all of it is {name}'s surface; it stays as it is")
                continue
            log(f"  {p.name}: {area[gone & stays].sum() * 1e4:.0f} of its {area.sum() * 1e4:.0f} cm2 are {name}'s surface, or hang on to that, and go")
            stays &= ~gone
        if not stays.all():
            used, f = np.unique(F[stays], return_inverse=True)
            part = copy.copy(p)
            part.positions, part.normals = (np.asarray(x, "<f4").reshape(-1, 3)[used] for x in (p.positions, p.normals))
            part.uvs, part.indices, part.classes = np.asarray(p.uvs, "<f4").reshape(-1, 2)[used], f.ravel().astype("<u4"), c[used]
            scan.parts[k] = part


def _of_body(V, F, measured, BV, BF):
    """Which triangles F of a rough part are the body's (BV, BF; facing outward)."""
    import open3d as o3d
    mid, N = V[F].mean(1), np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    at = explain.caster([(BV, BF)]).compute_closest_points(o3d.core.Tensor(mid.astype(np.float32)), nthreads=4)
    far = np.linalg.norm(at["points"].numpy() - mid, axis=1)
    same = measured & (far < SAME_M) & ((at["primitive_normals"].numpy() * N).sum(1) > .5 * np.linalg.norm(N, axis=1))
    own, none = measured & (far >= SAME_M), np.zeros(len(F), bool)
    if same.any() and own.any():
        same[same] = cKDTree(mid[own]).query(mid[same])[0] > STRIP_M
    if not same.any():
        return none
    gone = (far < CUT_M) & (cKDTree(mid[same]).query(mid)[0] < HANG_M)
    corner = np.unique(np.round(V, 6), axis=0, return_inverse=True)[1].ravel()[F]           # one corner may have several vertices, for its paint

    def pieces(f):
        ends = f[:, [0, 1]].ravel(), f[:, [1, 2]].ravel()
        return connected_components(coo_matrix((np.ones(len(ends[0])), ends), shape=(len(V), len(V))), directed=False)[1][f[:, 0]]
    was, rest = pieces(corner), np.flatnonzero(~gone)
    if len(rest):
        now, reach = pieces(corner[rest]), np.zeros(len(V))
        np.maximum.at(reach, now, cKDTree(mid[gone]).query(mid[rest])[0])
        gone[rest] = np.isin(was[rest], was[gone]) & (reach[now] < HANG_M)
    return gone


def _words(label):
    """'blue box (visual hull)': the thing without how its old shape came about."""
    return label.split(" (")[0]


def _manifest(man, labels, choices, stands_for, network):
    man = copy.deepcopy(man)
    meta = {k: v for k, v in (man.get("part_meta") or {}).items() if k not in stands_for}
    man["part_meta"] = meta
    scores = [o for o in (man.get("scores") or {}).get("objects") or [] if o.get("name") not in stands_for]
    for name, c in choices.items():
        note = dict(network=network, body=c.body, score_before=round(float(c.before), 2), score_after=round(float(c.after), 2), was=labels[name])
        if c.gone:
            note["stands_for"] = list(c.gone)
        for m in [meta.setdefault(name, {"kind": "object"})] + [o for o in scores if o.get("name") == name]:
            for k in OF_OLD_SHAPE:
                m.pop(k, None)
            m.update(accepted=False, keep="second pass", why="the second pass's body fits the pictures better", **{FIELD: note})
    for m in [*meta.values(), *scores]:
        m.pop("physics", None)                          # all are made again: things stand on each other
        on = m.get("stands_on")
        if on in stands_for:
            m["stands_on"] = stands_for[on]
        for piece in m.get("outline") or []:            # "carried on under <thing>", as in naming.py; the rest of the table stays
            what, _, of = piece.get("why", "").rpartition(" ")
            if of in stands_for:
                piece["why"] = f"{what} {stands_for[of]}"
    for name in choices:                                # it can't stand on itself
        for m in [meta[name]] + [o for o in scores if o.get("name") == name]:
            if m.get("stands_on") == name:
                m["stands_on"] = "support"
    man.pop("physics", None)
    if "objects" in (man.get("scores") or {}):
        man["scores"]["objects"] = scores
    return man


def _painted(scan, case, choices, stands_for, masks, log):
    """{name: scan_file.Part} of the chosen bodies. All that stood round them when the build painted is painted once more: the pictures'
    exposures come from the table, and what hides what from all of it. Only the new bodies' paint is used."""
    from .. import build, texture as tx
    from ..geom import plane_basis
    meta, ident = scan.manifest["part_meta"], {n: f"object_{i}" for i, n in case.name.items()}
    parts, wires = [], []
    for p in scan.parts:
        kind = (meta.get(p.name) or {}).get("kind")
        if p.name in choices:
            V, F = _outward(np.asarray(choices[p.name].V, float), np.asarray(choices[p.name].F, np.int64))
        else:
            V, F = np.asarray(p.positions, float).reshape(-1, 3), np.asarray(p.indices, np.int64).reshape(-1, 3)
        if kind == "wire":
            wires.append((V, F))
        elif kind in DRAWN:
            parts.append(dict(name=ident.get(p.name, p.name), part=p, V=V, F=F, texel=build.TEXEL.get(kind, build.TEXEL["scene"]),
                              basis=plane_basis(np.asarray(case.plane[0], float)) if kind == "support" else None, kind=kind))
    of = lambda kind: [i for i, p in enumerate(parts) if p["kind"] == kind]
    views, labels = _labels(case, parts, ident, choices, stands_for, masks, scan.manifest.get("scores") or {}, log)
    atlas = tx.Atlas(parts)
    judged = "arm_camera" in (scan.manifest.get("scores") or {})
    looks = [tx.View(v["name"], v["img"], v["valid"], v["K"], v["T"], v["plate"], labels.get(v["name"]),
                     last=judged and v["group"] == "wrist" and v.get("pose_ok") is None) for v in views]
    rgb, cls, _ = tx.bake(atlas, looks, [(p["V"], p["F"]) for p in parts] + wires, object_parts=of("object"), support_parts=of("support"),
                          obstacle_parts=of("obstacle"), log=log)
    which = atlas.texels()[2].cpu().numpy()
    out = {}
    for i, p in enumerate(parts):
        name = p["part"].name
        if name not in choices:
            continue
        # what no picture saw keeps the bake's own fill, as on a hull or a measured mesh in Build.texture
        mine = which == i
        share = float((cls[mine] > 127).mean()) if mine.any() else 1.0
        (tex, UV), (ctex, _), o = atlas.crop(i, rgb), atlas.crop(i, cls), atlas.out[i]
        ids = {k for k, n in case.name.items() if n == name or stands_for.get(n) == name}
        near = [s.P for s in case.seeds if s.id in ids and len(s.P)]
        far = cKDTree(np.concatenate(near)).query(p["V"])[0] >= MEASURED_M if near else np.ones(len(p["V"]), bool)
        new = dict(name=name, V=o["V"], F=o["F"], N=build.vertex_normals(p["V"], p["F"])[o["src_vert"]], UV=UV)
        export.check_part(new)
        c, old = far.astype(np.uint8)[o["src_vert"]], p["part"]
        out[name] = scan_file.Part(name, f"{_words(old.label)} (second pass)", export.tag_of(c, share), np.asarray(new["V"], "<f4"),
                                   np.asarray(new["N"], "<f4"), np.asarray(UV, "<f4"), np.asarray(o["F"], "<u4").ravel(), export.png_rgb(tex),
                                   export.png_gray(ctex), c, old.optional, old.unlit, old.max_mip_levels, share)
        log(f"  {name}: {len(p['F'])} triangles, {100 * (1 - share):.0f} % of its paint from the pictures")
    return out


def _outward(V, F):
    a, b, c = (V[F[:, k]] - V.mean(0) for k in range(3))
    return (V, F) if (a * np.cross(b, c)).sum() >= 0 else (V, F[:, ::-1])


def _labels(case, parts, ident, choices, stands_for, masks, scores, log):
    """(the pictures as Build.views() has them, {picture's name: which part may take paint from which pixel}) by Build.texture_labels, on
    masks from the state."""
    from .. import build
    views = {n: dict(v, img=cv2.cvtColor(cv2.imdecode(np.frombuffer(v["jpg"], np.uint8), cv2.IMREAD_COLOR), cv2.COLOR_BGR2RGB))
             for n, v in case.views.items()}
    number = {n: i for i, n in case.name.items()}
    whose = {number[g]: number[n] for g, n in stands_for.items() if g in number and n in number}
    new, seen = {number[n] for n in choices if n in number}, {}
    for i, sil in case.inputs.items():
        by_view = {v.name: m for v, m, _ in sil}
        if whose.get(i, i) in new:
            by_view.update({n: m for n, m, _ in masks.get(i, ())})
        mine = seen.setdefault(whose.get(i, i), {})
        for n, m in by_view.items():                    # a body for two cut-outs has the pixels of both
            if n in views:
                mine[n] = mine[n] | np.asarray(m, bool) if n in mine else np.array(m, bool)
    seeds = {s.id: copy.copy(s) for s in case.seeds if s.id not in whose}
    for s in seeds.values():
        on = getattr(s, "on", None)
        on = None if on is None else whose.get(on.id, on.id)
        s.on = seeds.get(on) if on != s.id else None
    b = build.Build.__new__(build.Build)                # only what the labels are made from; no recording is opened
    b.log, b.warnings, b.scores, b.results, b.seeds = log, [], scores, {}, list(seeds.values())
    b.view_list, b.median_depth = list(views.values()), {v.group: (v, d) for v, d in case.fixed}
    b.masks = {i: [dict(view=views[n], mask=m, raw=m.copy(), ok=True) for n, m in by.items()] for i, by in seen.items()}
    return b.view_list, b.texture_labels(b.view_list, parts)
