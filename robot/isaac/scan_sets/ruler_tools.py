"""The ruler's third part: what the scan's own tools make of a made-up picture, beside the real picture of the same table.

A painted copy of a real table (``scenes/copy-1220.json``) says which body is at each pixel and where each cable runs, for the
real pictures as well: the copy stands where the real things stood. So SAM's outlines, the points matched between pictures and
the lines found by ``wirelines`` can be held against the same truth in both. The scan's code is called as it is.

  in the scan's Python, on the machine with the recordings:
    measure(copy's description, job, view)   -> what the tools say to one recording
  anywhere:
    judge(real, made_up, other)              -> rows against LIMITS, which were fixed before the first run

An arm picture's outlines may be moved by a whole shift of up to MOVE px, the one at which most of them lie on the picture's
own edges, found the same way for real and made-up: the real arm's pose is known to 2 or 3 px only."""
from __future__ import annotations

import argparse
import dataclasses
import os
import zlib

import cv2
import numpy as np

LIMITS = {"overlap": 0.03, "score": 0.03, "near": 0.06, "share": 80.0, "outlines": (0.67, 1.5), "matches": (60, 170), "turn_deg": 0.4,
          "shift_mm": 4.0, "arm_matched": (27.0, 69.0), "cable": 15.0, "contrast": 0.25, "width": 0.20, "plain": (0.5, 2.0), "points": 100}
OWN = 28                            # px: as MOVE, for one thing alone
MOVE = 4                            # px an arm picture's outlines may be moved
LEAST_PX, LEAST_SHARE = 400, 0.25   # a thing is asked for when so much of it is seen
DRAWS, JITTER = 5, 0.03
SAME = 0.8                          # two outlines that overlap so much are one
NEAR = {"left": 2.0, "right": 2.0, "arm": 1.5}      # px from a cable's middle line to a found line
AWAY = 12                           # px from every cable and thing: plain table


# ------------------------------------------------------------------------------------------------------------ pure parts
def iou(a, b):
    return float((a & b).sum() / max((a | b).sum(), 1))


def onto(m, found, most):
    """(x, y): the whole shift within `most` px at which m covers `found` best."""
    f = found.astype(np.float32)
    pad = cv2.copyMakeBorder(f, most, most, most, most, cv2.BORDER_CONSTANT, value=0)
    over = cv2.matchTemplate(pad, m.astype(np.float32), cv2.TM_CCORR)
    y, x = np.unravel_index(int(np.argmax(over)), over.shape)
    return int(x) - most, int(y) - most


def moved(m, by):
    """The mask m moved by whole pixels (x, y); what comes in from outside is False."""
    return cv2.warpAffine(m.astype(np.uint8), np.float32([[1, 0, by[0]], [0, 1, by[1]]]), m.shape[::-1], flags=cv2.INTER_NEAREST) > 0


def distance(m, exact):
    """Median distance in px of outline m's rim from the exact one's, positive outside it."""
    e = np.asarray(exact, np.uint8)
    if not m.any() or not e.any():
        return None
    out, ins = (cv2.distanceTransform(x, cv2.DIST_L2, 5) for x in (1 - e, e))
    d = np.where(e > 0, 0.5 - ins, out - 0.5)
    rim = m & (cv2.erode(m.astype(np.uint8), np.ones((3, 3), np.uint8), borderValue=1) == 0)
    return float(np.median(d[rim])) + 0.5


def shift(img, masks, most=MOVE):
    """(x, y): the whole shift within `most` px at which the masks' rims lie on the picture's strongest edges."""
    g = cv2.GaussianBlur(cv2.cvtColor(img, cv2.COLOR_RGB2GRAY).astype(np.float32), (0, 0), 1.0)
    e = np.sqrt(cv2.magnitude(cv2.Sobel(g, -1, 1, 0), cv2.Sobel(g, -1, 0, 1)))      # the root: many edges, not one strong one
    y, x = np.nonzero(np.any([cv2.morphologyEx(m.astype(np.uint8), cv2.MORPH_GRADIENT, np.ones((3, 3), np.uint8)) > 0 for m in masks], 0))
    h, w = g.shape
    k = (x >= most) & (y >= most) & (x < w - most) & (y < h - most)
    x, y = x[k], y[k]
    if len(x) < 50:
        return 0, 0
    by = [(i, j) for i in range(-most, most + 1) for j in range(-most, most + 1)]
    return max(by, key=lambda s: (e[y + s[1], x + s[0]].mean(), -abs(s[0]) - abs(s[1])))


def prompts(m, name, n=DRAWS):
    """[(box, three points)] for the outline m: its box moved by up to JITTER of its size, the same draws for the same name."""
    y, x = np.nonzero(m)
    lo, hi = np.array([x.min(), y.min()]), np.array([x.max(), y.max()])
    e = cv2.erode(m.astype(np.uint8), np.ones((7, 7), np.uint8)) > 0
    p = np.argwhere(e if e.sum() > 30 else m)[:, ::-1]
    r = np.random.default_rng(zlib.crc32(name.encode()))
    size = np.tile(hi - lo, 2)
    return [((np.r_[lo, hi] + r.uniform(-JITTER, JITTER, 4) * size).tolist(), p[r.integers(len(p), size=3)].astype(float).tolist()) for _ in range(n)]


def different(masks, same=SAME):
    """How many different outlines there are among them."""
    kept = []
    for m in masks:
        if m.any() and all(iou(m, k) <= same for k in kept):
            kept.append(m)
    return len(kept)


def cable_figures(points, lines, near):
    """points (n, 2) px of a cable that can be seen, lines as wirelines.find gives them: found (n,) bool, |contrast| and width
    of the line there."""
    from scipy.spatial import cKDTree

    if not len(points) or not lines:
        return np.zeros(len(points), bool), np.zeros(0), np.zeros(0)
    xy, c, w = (np.concatenate([ln[k] for ln in lines]) for k in ("xy", "c", "w"))
    d, i = cKDTree(xy).query(points)
    ok = d <= near
    return ok, np.abs(c[i[ok]]), w[i[ok]]


def on_plain(lines, plain, step=2.0):
    """px of found line per 10,000 px of plain table."""
    n = sum(int(plain[tuple(np.clip(np.round(ln["xy"]).astype(int), 0, np.array(plain.shape[::-1]) - 1).T[::-1])].sum()) for ln in lines)
    return 1e4 * step * n / max(int(plain.sum()), 1)


def off(T_found, T_exact, at):
    """(degrees, mm at the place `at`) between two corrections."""
    R = T_found[:3, :3] @ T_exact[:3, :3].T
    a = np.degrees(np.arctan2(np.linalg.norm([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]), np.trace(R) - 1))
    p = np.r_[np.asarray(at, float), 1.0]
    return float(a), float(1e3 * np.linalg.norm((T_found @ p - T_exact @ p)[:3]))


# ----------------------------------------------------------------------------------------------------------- the verdicts
def _of(t, cam):
    return {v: x for v, x in t["views"].items() if v.split("-")[0] == cam and "+" not in v}


def judge(real, made, other=None):
    """[(camera, what, real, made-up, what two real ones differ by, limit, "pass" | "MISS" | "")]. other: a second real
    recording (fixed cameras); for the arm the pictures a little later ("arm-464+3") of the real one stand for it."""
    L, rows = LIMITS, []

    def pairs(A, B, key):
        return np.array([(A[v][key[0]][n][key[1]], B[v][key[0]][n][key[1]]) for v in A if v in B for n in A[v][key[0]] if n in B[v][key[0]]]).reshape(-1, 2)

    def add(cam, what, a, b, two, lim, ok):
        rows.append((cam, what, a, b, two, lim, "" if ok is None else "pass" if ok else "MISS"))
    for cam in ("left", "right", "arm"):
        A, B = _of(real, cam), _of(made, cam)
        if not A or not B:
            continue
        if cam == "arm":
            C = {v[:-2]: x for v, x in real["views"].items() if v.endswith("+3")}
        else:
            C = _of(other, cam) if other else {}
        for what, k in (("SAM's overlap with the thing", "iou"), ("how sure SAM is", "score")):
            p, q = pairs(A, B, ("things", k)), pairs(A, C, ("things", k))
            if not len(p):
                continue
            m = np.median(p, 0)
            lim = L["overlap" if k == "iou" else "score"]
            near = lambda z: 100 * float((np.abs(z[:, 1] - z[:, 0]) <= L["near"]).mean()) if len(z) else None
            add(cam, what + ", median", m[0], m[1], abs(float(np.diff(np.median(q, 0))[0])) if len(q) else None, f"within {lim}", abs(m[1] - m[0]) <= lim)
            add(cam, what + f", % within {L['near']}", None, near(p), near(q), f"{L['share']:.0f} %", near(p) >= L["share"])
        if cam == "arm" and all("own" in t for X in (A, B, C) for v in X.values() for t in v["things"].values()):
            p, q = pairs(A, B, ("things", "own")), pairs(A, C, ("things", "own"))
            m = np.median(p, 0)
            add(cam, f"SAM's overlap, each thing moved by itself (up to {OWN} px), median", m[0], m[1], abs(float(np.diff(np.median(q, 0))[0])) if len(q) else None, "none set", None)
        p, q = pairs(A, B, ("things", "outlines")).sum(0), pairs(A, C, ("things", "outlines")).sum(0)
        add(cam, "different outlines from single points", *p, q[1] / q[0] if q[0] else None, "%.2f to %.2f times" % L["outlines"], L["outlines"][0] <= p[1] / max(p[0], 1) <= L["outlines"][1])
        both = lambda X, Y: [v for v in X if v in Y]
        for find in ("wires", "wires, newer finder"):
            for tone in ("blue", "dark", "light"):
                s = []
                for X, vs in ((A, both(A, B)), (B, both(A, B)), (A, both(A, C)), (C, both(A, C))):
                    w = [X[v][find][tone] for v in vs if find in X[v]]
                    n = sum(x["points"] for x in w)
                    cat = lambda k: np.concatenate([x[k] for x in w]) if w else np.zeros(0)
                    s.append((n, 100 * sum(x["found"] for x in w) / max(n, 1), *(float(np.median(cat(k))) if len(cat(k)) else np.nan for k in ("c", "w"))))
                if min(s[0][0], s[1][0]) == 0:
                    continue
                on = s[0][0] >= L["points"] and tone != "light" and find == "wires"
                two = [abs(s[3][i] - s[2][i]) if i == 1 else abs(s[3][i] / s[2][i] - 1) if s[2][i] else np.nan for i in (1, 2, 3)] if s[2][0] and s[3][0] else [None] * 3
                add(cam, f"{find}: {tone} cable found, % of {s[0][0]} points", s[0][1], s[1][1], two[0], f"within {L['cable']:.0f}", abs(s[0][1] - s[1][1]) <= L["cable"] if on else None)
                for i, k in ((2, "contrast"), (3, "width")):
                    if np.isfinite([s[0][i], s[1][i]]).all():
                        add(cam, f"{find}: {tone}, {k}", s[0][i], s[1][i], two[i - 1], f"within {100 * L[k]:.0f} %", abs(s[1][i] / s[0][i] - 1) <= L[k] if on else None)
            p = [float(np.mean([X[v][find]["plain"] for v in vs])) if vs and all(find in X[v] for v in vs) else None for X, vs in ((A, both(A, B)), (B, both(A, B)), (A, both(A, C)), (C, both(A, C)))]
            if p[0] is not None and p[1] is not None:
                r = p[1] / max(p[0], 1e-9)
                add(cam, f"{find}: line on plain table, px in 10,000", p[0], p[1], p[3] / p[2] if p[3] is not None and p[2] else None, "%.1f to %.1f times" % L["plain"], L["plain"][0] <= r <= L["plain"][1] if find == "wires" else None)
    a, b = real.get("pair"), made.get("pair")
    if a and b:
        c = (other or {}).get("pair") or {}
        add("pair", "status", a["status"], b["status"], c.get("status"), "as the real one", a["status"] == b["status"])
        add("pair", "matches left to right", a["matches"], b["matches"], c.get("matches"), "%d to %d" % L["matches"], L["matches"][0] <= (b["matches"] or 0) <= L["matches"][1])
        t, s = b.get("off_deg"), b.get("off_mm")
        add("pair", "turn off the exact one, degrees", None, t, None, f"{L['turn_deg']}", t is not None and t <= L["turn_deg"])
        add("pair", "shift off the exact one, mm", None, s, None, f"{L['shift_mm']}", s is not None and s <= L["shift_mm"])
    a, b = real.get("arm"), made.get("arm")
    if a and b:
        add("arm", "pictures matched to a fixed one, %", a["matched"], b["matched"], None, "%d to %d" % L["arm_matched"], L["arm_matched"][0] <= b["matched"] <= L["arm_matched"][1])
    return rows


# ------------------------------------------------------------------------------------------- the scan's tools on a recording
def truth_of(description):
    """The copy's world, with the cameras where they truly stood: scan_set's J."""
    import scan_set

    scan_set._setup(argparse.Namespace(name="", perfect=False, no_arm_depth=True, thin=1), description)
    scan_set._world()
    cv2.setNumThreads(0)
    return scan_set.J


def _exact(J, side, k, K, size, q=None):
    """(Layers, T_base_cam) of the picture with its lens taken out; q: the arm's joints, None: as in the copy."""
    from . import rig as rig_mod, scene

    key = ("take", "arm_color") if side == "arm" else ("still", side + "_color")
    s, cam = J["stream"][key], J["rig"][side + "_color"]
    c = dataclasses.replace(cam, K=np.asarray(K, float), dist=np.zeros(8), size=tuple(size))
    q = s.q[k] if q is None else q
    T = rig_mod.camera_poses(cam, q)[0]
    return J["world"].cast(c, T, scene.link_poses(q)), T


def _tone(rgb):
    return "blue" if rgb[2] - rgb[0] > 0.1 else "light" if min(rgb) > 0.45 else "dark"


def look(J, side, k, img, K, valid, still, sam, finders, name, note=None, q=None):
    """What SAM and the wire finders say to one picture without distortion."""
    from teleop_recon import sharp, wirelines
    from .rays import World

    h, w = img.shape[:2]
    L, T = _exact(J, side, k, K, (w, h), q)
    B = J["world"].bodies
    things = {b.name: i for i, b in enumerate(B) if b.kind == "object"}
    M = {n: L.body == i for n, i in things.items()}
    by = shift(img, [m for m in M.values() if m.any()]) if side == "arm" else (0, 0)
    found_by = shift(img, [m for m in M.values() if m.any()])
    out = {"shift": list(by), "edges at": list(found_by), "things": {}}
    alone = J.setdefault("alone", {})
    cam = dataclasses.replace(J["rig"][side + "_color"], K=np.asarray(K, float), dist=np.zeros(8), size=(w, h))
    for n, m in M.items():
        if m.sum() < LEAST_PX:
            continue
        wld = alone.setdefault(n, World([B[things[n]]]))
        if m.sum() < LEAST_SHARE * (wld.cast(cam, T).z > 0).sum():
            continue
        s = np.array([*by, *by], float)
        e = moved(m, by)
        asked = prompts(m, name + "|" + n)
        r = [sharp.segment(sam, img, [((np.array(b) + s).tolist(), (np.array(p) + by).tolist(), [1, 1, 1])], whole=True) for b, p in asked]
        inner = cv2.erode(m.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
        p9 = sharp._spread(np.argwhere(inner if inner.sum() > 30 else m)[:, ::-1].astype(float), 9)
        y, x = np.nonzero(e)
        box = [float(v) for v in (x.min(), y.min(), x.max(), y.max())]
        own = {}
        if side == "arm":           # the copy's arm stands some mm beside the real one: each thing once more, set on SAM's own outline
            to = np.array(by)
            for _ in range(3):
                b, p = asked[0]
                a = sharp.segment(sam, img, [((np.array(b) + np.array([*to, *to], float)).tolist(), (np.array(p) + to).tolist(), [1, 1, 1])], whole=True)[0][0]
                last, to = to, np.array(onto(m, a, OWN))
                if (last == to).all():
                    break
            own = dict(own=iou(a, moved(m, to)), own_shift=to.tolist())
        nine, _ = sharp.segment(sam, img, [(box, [(np.array(p) + by).tolist()], [1]) for p in p9], whole=True, boxes=False, keep={})
        d = [distance(a[0], e) for a, _ in r]
        out["things"][n] = dict(px=int(m.sum()), iou=float(np.median([iou(a[0], e) for a, _ in r])), score=float(np.median([b[0] for _, b in r])),
                                dist=float(np.median([v for v in d if v is not None] or [np.nan])), outlines=different(nine), best=max(iou(a, e) for a in nine), **own)
    # wires: where the scan would look, with the exact outlines as the things'
    t = next(b for b in B if b.name == "table")
    V, F, at = [], [], 0
    for p in t.parts:
        V.append(p.V @ t.T[:3, :3].T + t.T[:3, 3])
        F.append(p.F + at)
        at += len(p.V)
    V, F, n = np.concatenate(V), np.concatenate(F), t.T[:3, 2]
    d = -float(np.max(V @ n))
    v = dict(name="x", img=img, K=np.asarray(K, float), T=np.linalg.inv(T), w=w, h=h, valid=valid, **({} if still is None else {"still": still}))
    st = dict(V=V, F=F, plane=(n, d), plate={}, keys=[v], masks={"x": {k_: {"mask": moved(m, by)} for k_, m in M.items() if m.any()}})
    asked = wirelines.views(st)
    if not asked:
        return out
    _, _, ok, zoom = asked[0]
    colours = {t_["name"]: t_["look"]["colour"] for t_ in J["d"]["room"]["things"] if t_["asset"] == "made/cable"}
    keep, tone = [], []
    for b in B:
        path = b.info.get("line_m")
        if path is None:
            continue
        P = np.asarray(path, float)
        s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
        P = np.stack([np.interp(np.arange(0, s[-1], 0.001), s, P[:, a]) for a in range(3)], 1)
        X = (P - T[:3, 3]) @ T[:3, :3]
        f = X[:, 2] > 0.05
        uv = (X @ np.asarray(K).T)[:, :2] / np.maximum(X[:, 2:], 1e-3)
        i = np.round(uv).astype(int)
        f &= (i[:, 0] >= 2) & (i[:, 1] >= 2) & (i[:, 0] < w - 2) & (i[:, 1] < h - 2)
        r = 0.0005 * float(b.info["thick_mm"])
        j = np.flatnonzero(f)
        z = L.z[i[j, 1], i[j, 0]]
        j = j[(z == 0) | (z > X[j, 2] - r - 0.004)]
        keep.append(uv[j] + by)
        tone.append(_tone(colours[b.name]))
    all_ = np.concatenate(keep) if keep else np.zeros((0, 2))
    near = np.zeros((h, w), np.uint8)
    q = np.round(all_).astype(int)
    q = q[(q >= 0).all(1) & (q[:, 0] < w) & (q[:, 1] < h)]
    near[q[:, 1], q[:, 0]] = 1
    cable = [i for i, b in enumerate(B) if b.info.get("line_m") is not None]
    near |= np.isin(L.body, cable).astype(np.uint8)
    for m in M.values():
        near |= moved(m, by).astype(np.uint8)
    tb = moved(L.body == B.index(t), by)
    plain = ok & (cv2.erode(tb.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0) & (cv2.distanceTransform(1 - near, cv2.DIST_L2, 5) > AWAY)
    for what, find in finders.items():
        ln = find(img, ok, zoom)
        r = {}
        for c in ("blue", "dark", "light"):
            p = np.concatenate([x for x, y in zip(keep, tone) if y == c] or [np.zeros((0, 2))])
            i = np.clip(np.round(p).astype(int), 0, (w - 1, h - 1))
            p = p[ok[i[:, 1], i[:, 0]]]
            f, cc, ww = cable_figures(p, ln, NEAR[side])
            r[c] = dict(points=len(p), found=int(f.sum()), c=cc.round(1).tolist(), w=ww.round(2).tolist())
        r["plain"], r["plain_px"] = on_plain(ln, plain), int(plain.sum())
        out[what] = r
        if note is not None and what == "wires":
            note[name] = (img, [x["xy"] for x in ln], plain, np.concatenate([a for a, y in zip(keep, tone)]), moved(np.isin(L.body, [B.index(t), *things.values()]), by))
    return out


def measure(J, recordings, calib, takes, tmp, frames=(), later=0, newer=None, note=None):
    """One recording through the scan's tools. J: truth_of(the copy). recordings: still, or still and sweep. frames: the arm's
    pictures by their number in the sweep; later: also those so many further on. newer: another version's wirelines.find."""
    from . import ruler_color as rc
    from .rig import recon_path

    recon_path()
    from teleop_recon import build, wirelines
    from teleop_recon.sam import Sam

    got = {}
    old = build.Build.measure_pair, build.Build.plates, build.Build.arm_fix

    def pair(self, *a, **k):
        got["pair"], got["fixed"] = old[0](self, *a, **k), a[0]
        return got["pair"]

    def plates(self):
        got["b"] = self
        return old[1](self)
    build.Build.measure_pair, build.Build.plates = pair, plates
    try:
        F = rc.matching(recordings, calib, takes, tmp)
    finally:
        build.Build.measure_pair, build.Build.plates = old[:2]
    b, p = got["b"], got["pair"]
    side = lambda c: "left" if "left" in c else "right"
    told, C = J["errors"].told(J["rig"]), None
    if p.get("T_correction") is not None:
        x, y = (side(c) + "_color" for c in got["fixed"])
        C = told[x] @ np.linalg.inv(J["rig"][x].T_parent_cam) @ J["rig"][y].T_parent_cam @ np.linalg.inv(told[y])
    o = off(np.asarray(p["T_correction"], float), C, p["pivot"]) if C is not None else (None, None)
    out = {"pair": dict(status=p["status"], why=p.get("why"), matches=p.get("inliers"), all_matches=p.get("matches"), off_deg=o[0], off_mm=o[1], rotation_deg=p.get("rotation_deg"), shift_mm=p.get("shift_mm")), "views": {}}
    if len(recordings) > 1:
        g = {k: v["v"] for k, v in F["arm"].items()}
        out["arm"] = dict(matched=g["arm to fixed|pictures with matches"], figures=g, info=F["arm"].info)
    out["pair figures"] = {k: v["v"] for k, v in F["pair"].items()}
    sam, finders = Sam(), {"wires": wirelines.find, **({"wires, newer finder": newer} if newer else {})}
    rest = {side(c.cam.id): np.median(c.qc, 0) for c in b.frames if c.fixed and len(recordings) == 1 and len(c.qc)}      # an only still: its own arm pose
    for c, q in sorted(b.plate.items()):
        out["views"][side(c)] = look(J, side(c), 0, q["img"], q["K"], q["valid"], None, sam, finders, side(c), note, rest.get(side(c)))
    cf = next((c for c in b.frames if not c.fixed and len(c.color_t)), None)
    if cf is None or not frames:
        return out
    where = lambda x: (os.path.basename(x[0]), *x[1:]) if not isinstance(x, str) else os.path.basename(x)
    real = {where(x): i for i, x in enumerate(J["stream"]["take", "arm_color"].source)}         # the sweep's own: a take can begin before it
    if where(cf.color_paths[0]) not in real:            # a made-up one: its take holds the sweep and no more
        real = {where(x): i for i, x in enumerate(rc.reel(os.path.dirname(cf.jlog)).parts)}
    number = {real[where(x)]: i for i, x in enumerate(cf.color_paths) if where(x) in real}
    for k in [x for f in frames for x in ([f, f + later] if later else [f])]:
        i = number[k]
        key = dict(q=np.array(cf.qc[i], float), T=cf.T_color_base(b.robot, [i])[0], K=cf.cam.color.K, w=cf.cam.color.w, h=cf.cam.color.h, cf=cf, still=b.keys[0]["still"])
        n = f"arm-{k}" if k in frames else f"arm-{k - later}+{later}"
        out["views"][n] = look(J, "arm", k, cf.color([i])[0], key["K"], b._key_valid(key), key["still"], sam, finders, n.split("+")[0], note)
    return out
