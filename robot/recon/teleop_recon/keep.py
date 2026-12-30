"""A re-scan stands on the scan made before it (ADR 0040): what the fixed cameras still see where it was keeps its shape and its paint, what
moved keeps them at its new place, and only what is new or was contradicted is built. A re-scan has a still of the two fixed cameras, the
full scan had the arm's sweep too: whatever a re-scan builds itself is the poorer shape.

A full scan leaves its file and each fixed camera's depth (with its spread) and colours beside what else it keeps for its re-scans
(``--pair-dir``, by the calibration's hash). ``live.state`` says what became of every thing, from each camera's depth now beside its own depth
then. A re-scan leaves the same for the next one. A moved thing's own mesh stays with the movement that brings it where it is, so that a
shape is never the copy of a copy.
"""
from __future__ import annotations

import json
import os
from dataclasses import dataclass, field, replace

import cv2
import numpy as np
import torch
from scipy.ndimage import binary_closing, binary_fill_holes
from scipy.spatial import cKDTree

from . import objects as ob, scan_file, wirekeep
from .geom import plane_basis
from .live import state
from .live.view import Part, Scene, View

VERSION = 1                 # of the file (it is in its name)
ROUNDS, STEP_S = 12, 0.2    # the one pair of pictures is shown so often: states wants every finding twice, some later again
SHIFTED_PX = 1.0            # a camera whose picture moved this much doesn't stand where it stood
COLOUR_W = 640
LEAST = 0.3                 # a pixel's depth counts when this share of the frames has one
SAMPLE_M = 0.003
SAME_M = 0.020              # a point this near what a camera measures at its pixel is what the camera sees
OF_M = 0.025                # measured this near a thing's mesh then: it was the thing (as live.state's FITS_M)
NEAR_M = 0.010              # measured this near a kept thing: it is of the thing
FITS_M, OFF_M = 0.008, 0.012    # a place is asked again: the depth there is the thing's; it is something else
FITS, SEEN_PX = 0.85, 60    # ... over this share of so many pixels at least
NO_WORSE = 1.1              # of a thing's ends that look alike, one this near the best by the depth is as good as it
PAST_M, PAST = 0.003, 0.15  # a still's median sees this much past where a thing was, over this share of it: it is not as it was, however flat
ON_M = 0.015                # a thing's foot this near another's top stands on it


class _States(state.States):
    """Also says what was found last of each thing: nothing can be told, or something changed and no new place was found."""

    def _look(self, cams, k):
        r = super()._look(cams, k)
        self.__dict__.setdefault("verdict", {})[k] = r
        return r


@dataclass
class Thing:
    """A part of the scan before that stays. V, N: as they were built; T brings them where they are now."""
    part: dict                          # as Build.texture() gives one, with its pictures as they are in the file (png)
    V: np.ndarray
    N: np.ndarray
    T: np.ndarray
    seed: ob.Seed = None                # its surface as a seed: footprint, plane, top
    own: np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))       # what the cameras measured of it then, moved with it: a shape can be off

    @property
    def bottom(self):
        return float(self.seed.h.min())


@dataclass
class Kept:
    things: list = field(default_factory=list)
    dropped: dict = field(default_factory=dict)         # name: why
    base: dict = field(default_factory=dict)            # camera: (its earlier depth, brought up to date; its spread; K, T of the scan before)
    scan: str = ""                                      # the scan before
    as_was: list = field(default_factory=list)          # [(view, (h, w) bool)]: a camera measures there what it did then, and nothing dropped

    def __post_init__(self):
        self._drawn = {}
        X = [x for t in self.things for x in (t.seed.P, t.own)]
        self.tree = cKDTree(np.concatenate(X)) if X else None
        self.scene = Scene([Part(t.part["name"], "object", np.asarray(t.part["V"], float), t.part["F"], np.asarray(t.part["N"], float), np.eye(4))
                            for t in self.things])

    @property
    def parts(self):
        return [t.part for t in self.things]

    def near(self, P, m=NEAR_M):
        """(n,) bool: points at a kept thing's surface, or under its top over its footprint."""
        P = np.asarray(P, float)
        if self.tree is None or not len(P):
            return np.zeros(len(P), bool)
        out = np.isfinite(self.tree.query(P, distance_upper_bound=m)[0])
        for t in self.things:
            out |= t.seed.footprint_fn(0.0)(P) & (P @ t.seed.plane[0] + t.seed.plane[1] < t.seed.top_m) & (P @ t.seed.plane[0] + t.seed.plane[1] > 0.003)
        return out

    def known(self, P):
        """(n,) bool: points that are no new thing's: a kept one's, or measured where the same camera measured the same before."""
        P = np.asarray(P, float)
        out = self.near(P)
        for v, m in self.as_was:
            X = P @ v.T[:3, :3].T + v.T[:3, 3]
            x, y = (np.rint(X[:, i] / np.maximum(X[:, 2], 1e-6) * v.K[i, i] + v.K[i, 2]).clip(-1, v.depth.shape[1 - i]).astype(int) for i in (0, 1))
            ok = (X[:, 2] > 0.05) & (x >= 0) & (y >= 0) & (x < v.depth.shape[1]) & (y < v.depth.shape[0])
            out[ok] |= m[y[ok], x[ok]] & (np.abs(v.depth[y[ok], x[ok]] - X[ok, 2]) < SAME_M)
        return out

    def drawn(self, v):
        """(depth, 0 = none; index of the kept thing, -1 = none), each (h, w), a picture (T, K, w, h) has, as if nothing else stood there."""
        if v["name"] not in self._drawn:
            self._drawn[v["name"]] = self.scene.render(v["T"], v["K"], v["w"], v["h"])[:2]
        return self._drawn[v["name"]]

    def before(self, v, s):
        """(h, w) bool: where a picture has a kept thing nearer than seed s, but for the one s stands on."""
        z, who = self.drawn(v)
        on = next((i for i, t in enumerate(self.things) if t.seed is s.on), -2)
        return (who >= 0) & (who != on) & (z < s.centre @ v["T"][2, :3] + v["T"][2, 3])

    def summary(self):
        by = {s: [t.part["name"] for t in self.things if t.part["meta"]["kept"]["state"] == s] for s in ("there", "moved", "unseen")}
        return dict(scan=self.scan, **by, dropped=self.dropped)

    def settle(self, parts):
        """What a kept thing stands on, where that was built anew."""
        new = [as_seed(p["name"], np.asarray(p["V"], float), p["F"], self.things[0].seed.plane, 0) for p in parts
               if self.things and p["meta"].get("kind") == "object" and "kept" not in p["meta"]]
        for t in self.things:
            if new and t.part["meta"]["stands_on"] == "support" and t.bottom > ON_M:
                t.part["meta"]["stands_on"] = under(t, new)


def path_of(folder, sha):
    return f"{folder}/{sha}-things-v{VERSION}.npz"


def spread(D, ok):
    """(h, w): one sigma of a camera's readings D (n, h, w; NaN = none, ok = there is one), NaN where too few frames have one."""
    n = ok.sum(0)
    S = torch.sort(D, 0).values                     # NaN last
    at = lambda q: S.gather(0, ((n - 1).clamp(min=0) * q).round().long()[None])[0]
    return torch.where(n >= LEAST * len(D), (at(0.84) - at(0.16)) / 2, torch.full_like(S[0], float("nan"))).cpu().numpy()


def save(path, scan, cameras, kept=None):
    """scan: the finished file. cameras: {id: dict(K, T, depth, spread, rgb, valid, K_rgb, T_rgb)}. kept: what a re-scan kept."""
    for c, (base, sp, K, T) in (kept.base if kept is not None else {}).items():     # the kept things lie as these cameras saw them
        d = cameras[c]
        no = (d["depth"] <= 0) | ~np.isfinite(d["spread"])
        cameras[c] = dict(d, K=K, T=T, depth=np.where(no, base, d["depth"]), spread=np.where(no, sp, d["spread"]))
    with open(scan, "rb") as f:
        out = dict(scan=np.frombuffer(f.read(), np.uint8), cameras=json.dumps(list(cameras)))
    for c, d in cameras.items():
        out.update({f"{c} {k}": x for k, x in d.items()})
    for t in kept.things if kept is not None else ():
        if np.abs(t.T - np.eye(4)).max() > 0:
            out.update({f"{t.part['name']} {k}": getattr(t, k) for k in "VNT"})
    os.makedirs(os.path.dirname(path), exist_ok=True)
    np.savez(tmp := f"{path}.{os.getpid()}.npz", **out)
    os.replace(tmp, path)


def _small(rgb, K):
    h, w = rgb.shape[:2]
    s = min(1.0, COLOUR_W / w)
    K = np.array(K, float)
    K[:2] *= s
    K[:2, 2] += (s - 1) / 2
    return cv2.resize(rgb, (round(w * s), round(h * s)), interpolation=cv2.INTER_AREA), K


def views_of(old, now):
    """The cameras' pictures now beside those in the file. now: as save()'s cameras, with the robot's pixels (robot). The cameras stand where the
    scan before has them, so its things are compared in its own frame."""
    out = []
    for c, d in now.items():
        o, a, b = old[c], d["rgb"].copy(), old[c]["rgb"].copy()
        no = ~(np.asarray(d["valid"], bool) & np.asarray(o["valid"], bool))
        a[no] = b[no] = 0                       # not told from what one of them doesn't show
        (a, K), (b, _) = _small(a, d["K_rgb"]), _small(b, o["K_rgb"])
        few = ~np.isfinite(o["spread"])
        out.append(View(c, 0.0, o["K"], o["T"], d["depth"], d["robot"], np.where(few, 0, o["depth"]).astype(np.float32), np.where(few, 0, o["spread"]).astype(np.float32),
                        a, b, K, o["T_rgb"]))
    return out


def fits(view, scene, i):
    """(pixels of part i that a camera should see and measures as its surface, those where it sees past it)."""
    z, who, _ = scene.render(view.T, view.K, *view.ref.shape[::-1], without=scene.mount(view.cam))
    m = (who == i) & (view.depth > 0) & ~view.robot
    e = (view.depth - z)[m]
    return int((np.abs(e) < FITS_M).sum()), int((e > OFF_M).sum())


def best_end(views, scene, i, place):
    """The place of a moved thing, with that of its ends that the depth speaks for. The finder gives all that fit about alike, the one that turned
    least first: true of a thing that was just pushed, but between two scans it can have been turned anyhow. So each end is held against the
    still's median depth, on the same pixels: all where any of them shows the thing. Only between ends that are as good does the order decide."""
    ends, was = (place.T, *place.others), scene.parts[i].T
    if len(ends) < 2:
        return place
    drawn = []
    for T in ends:
        scene.parts[i].T = T
        drawn.append([scene.render(v.T, v.K, *v.ref.shape[::-1], without=scene.mount(v.cam))[:2] for v in views])
    scene.parts[i].T = was
    off = [[] for _ in ends]
    for v, of in zip(views, zip(*drawn)):
        m = np.any([who == i for _, who in of], 0) & np.all([z > 0 for z, _ in of], 0) & (v.depth > 0) & ~v.robot
        for o, (z, _) in zip(off, of):
            o.append(np.minimum(np.abs(v.depth - z)[m], SAME_M))
    off = [np.concatenate(o) for o in off]
    if len(off[0]) < SEEN_PX:
        return place
    e = [o.mean() for o in off]
    j = next(j for j, x in enumerate(e) if x <= NO_WORSE * min(e))
    return replace(place, T=ends[j], others=tuple(T for o, T in enumerate(ends) if o != j))


def seen_past(view, z, who, i):
    """Whether a camera now sees past a thing that seems to be where it was. z, who: the scan before drawn in it. A median of a whole still is
    steadier than the single pictures live.state judges, so a flat thing that was turned or taken shows here."""
    m = (who == i) & (view.ref > 0) & (view.depth > 0) & ~view.robot & (np.abs(view.ref - z) < OF_M)
    return m.sum() >= SEEN_PX and (view.depth - view.ref > PAST_M + view.spread)[m].mean() > PAST


def _surface(V, F, seed=0):
    """Points all over a mesh, one per SAMPLE_M squared."""
    a, b, c = (V[F[:, i]] for i in range(3))
    area = np.linalg.norm(np.cross(b - a, c - a), axis=1) / 2
    rng = np.random.default_rng(seed)
    n = int(np.clip(area.sum() / SAMPLE_M ** 2, 200, 60000))
    k = rng.choice(len(F), n, p=area / area.sum())
    r = rng.random((n, 2))
    r = np.where(r.sum(1, keepdims=True) > 1, 1 - r, r)
    return np.concatenate([V, a[k] + r[:, :1] * (b - a)[k] + r[:, 1:] * (c - a)[k]])


def as_seed(name, V, F, plane, k):
    """A kept thing as a seed that others can stand on."""
    P, (n, d) = _surface(V, F), plane
    u, v = plane_basis(n)
    ij = np.floor(np.stack([P @ u, P @ v], 1) / ob.GRID).astype(int)
    i0 = ij.min(0) - 2
    cells = np.zeros(ij.max(0) - i0 + 3, bool)
    cells[tuple((ij - i0).T)] = True
    s = ob.Seed(1000 + k, P, (binary_fill_holes(binary_closing(cells) | cells), i0), plane, ob.GRID)
    s.name, s.platform, s.top_m = name, True, float((P @ n + d).max())
    return s


def take(path, now, plane, log=print, warn=lambda *a: None, place=None):
    """What of the scan in the file stays, or None: there is none, or the cameras don't stand as they did, and all is built as without it."""
    if not os.path.exists(path):
        return None
    with np.load(path) as z:
        f = {k: z[k] for k in z.files}
    ids = json.loads(str(f["cameras"]))
    old = {c: {k: f[f"{c} {k}"] for k in ("K", "T", "depth", "spread", "rgb", "valid", "K_rgb", "T_rgb")} for c in ids}
    if set(ids) != set(now) or any(old[c]["depth"].shape != now[c]["depth"].shape or old[c]["rgb"].shape != now[c]["rgb"].shape for c in ids):
        warn("kept things", "not the scan before's cameras: everything is built anew")
        return None
    grey = lambda d: (cv2.cvtColor(np.uint8(d["rgb"]), cv2.COLOR_RGB2GRAY), np.uint8(d["valid"]))
    px = {c: wirekeep.shifted(grey(old[c]), grey(now[c])) for c in ids}
    scan = scan_file.read_scan(f["scan"].tobytes())
    scene, views = Scene.of(scan), views_of(old, now)
    st = _States(scene, place if place is not None else state.finder())
    for j in range(ROUNDS):
        st.step([replace(v, t=j * STEP_S) for v in views])
    bumped = [c for c in ids if st.cams[c].bumped() or px[c] > SHIFTED_PX]
    if bumped:
        warn("kept things", f"{', '.join(bumped)} doesn't stand where it stood at the scan before: everything is built anew")
        return None
    meta, sid = scan.manifest.get("part_meta") or {}, scan.scan_id
    things, dropped = {}, {}
    first = Scene.of(scan)
    drawn = [(w, *first.render(w.T, w.K, *w.ref.shape[::-1], without=first.mount(w.cam))[:2]) for w in views]
    said = {}
    for k, i in enumerate(scene.objects):
        p, name = scan.parts[i], scene.parts[i].name
        v, at = st.verdict.get(k), st.at[k]
        seen = st._seen(list(st.cams.values()), k)
        if at == state.GONE:
            dropped[name] = "not there any more, and nowhere found"
            continue
        if v in ("changed", "empty", "back"):
            dropped[name] = "not as it was, and nowhere found"
            continue
        if at == state.MOVED:
            st.found[k] = best_end(views, scene, i, st.found[k])
            scene.parts[i].T = st.found[k].T
            ok, past = (sum(x) for x in zip(*(fits(w, scene, i) for w in views)))
            if ok < SEEN_PX or ok < FITS * (ok + past):
                dropped[name] = f"moved, but its new place doesn't hold ({ok} pixels of it, {past} past it)"
                continue
        elif any(seen_past(w, z, who, i) for w, z, who in drawn):
            dropped[name] = "a camera sees past where it was"
            continue
        said[name] = "moved" if at == state.MOVED else "there" if v == state.THERE else "unseen"
        things[name] = (p, i, st.found[k] if at == state.MOVED else None, seen)
    for name in [n for n in things if said[n] == "unseen"]:             # nobody sees it: as long as what it stands on is where it was
        on = (meta.get(name) or {}).get("stands_on", "support")
        if on in dropped or said.get(on) == "moved":
            dropped[name] = f"not seen, and {on} isn't where it was"
            del things[name]
    out = []
    for j, (name, (p, i, pl, seen)) in enumerate(things.items()):
        V, N = (np.asarray(x, np.float32).reshape(-1, 3) for x in (p.positions, p.normals))
        F, T0 = np.asarray(p.indices, np.int64).reshape(-1, 3), np.eye(4)
        if f"{name} T" in f:
            V0, N0, T0 = f[f"{name} V"], f[f"{name} N"], f[f"{name} T"]
        else:
            V0, N0 = V, N
        T = T0 if pl is None else pl.T @ T0
        if pl is not None:
            V, N = (V0 @ T[:3, :3].T + T[:3, 3]).astype(np.float32), (N0 @ T[:3, :3].T).astype(np.float32)
        m = dict(meta.get(name) or {})
        was = m.get("kept") or {}
        mid = (V0.min(0) + V0.max(0)) / 2.0
        m["kept"] = dict(scan=was.get("scan", sid), state=said[name], seen=round(seen, 3), T=np.round(T, 7).tolist(),
                         moved_mm=round(float(np.linalg.norm(T[:3, :3] @ mid + T[:3, 3] - mid)) * 1000, 1),
                         turned_deg=round(float(np.degrees(np.arccos(np.clip((np.trace(T[:3, :3]) - 1) / 2, -1, 1)))), 1),
                         error_mm=round(pl.error_mm, 1) if pl is not None else was.get("error_mm", 0.0))
        part = dict(name=name, label=p.label, V=V, N=N, UV=np.asarray(p.uvs, np.float32).reshape(-1, 2), F=F, cls=np.frombuffer(p.classes, np.uint8),
                    png=(p.texture_png, p.class_texture_png), optional=p.optional, unlit=p.unlit, tag=p.tag, texel_completed_share=p.texel_completed_share, meta=m)
        out.append(Thing(part, V0, N0, T, as_seed(name, V.astype(float), F, plane, j)))
    for t in out:
        i, own = first.index(t.part["name"]), []
        tree = cKDTree(_surface(first.parts[i].V, first.parts[i].F))
        for v, _, who in drawn:
            X, _ = v.points(cv2.dilate(np.uint8(who == i), np.ones((9, 9), np.uint8)) > 0, v.ref)
            own.append(X[(X @ plane[0] + plane[1] > 0.004) & np.isfinite(tree.query(X, distance_upper_bound=OF_M)[0])])
        T = scene.parts[i].T
        t.own = np.concatenate(own) @ T[:3, :3].T + T[:3, 3]
    lost = [_surface(first.parts[i].V, first.parts[i].F) for i in map(first.index, dropped)]
    lost = cKDTree(np.concatenate(lost)) if lost else None
    as_was = []
    for v in views:
        m = (v.ref > 0) & (v.depth > 0) & ~v.robot & (np.abs(v.depth - v.ref) <= state.FLOOR_M + state.PER_M * v.ref + state.SIGMAS * np.maximum(v.spread, 0.0005))
        if lost is not None:                    # a thing that changed is looked for again where it was, too
            X, at_ = v.points(m)
            m[tuple(at_[np.isfinite(lost.query(X, distance_upper_bound=OF_M)[0])].T)] = False
        as_was.append((v, m))
    kept = Kept(out, dropped, {c: (st.cams[c].base, old[c]["spread"], old[c]["K"], old[c]["T"]) for c in ids}, sid, as_was)
    for t in kept.things:
        if said[t.part["name"]] == "moved" or t.part["meta"].get("stands_on") not in ("support", *(n for n in said if said[n] != "moved" and n in things)):
            t.part["meta"]["stands_on"] = under(t, [o.seed for o in kept.things])
    log(f"  kept from {sid}: " + "; ".join(f"{s}: {', '.join(n for n in things if said[n] == s) or 'none'}" for s in ("there", "moved", "unseen"))
        + f"; not kept: {dropped or 'none'}")
    return kept


def under(t, others):
    """The name of the seed (as_seed) that thing t stands on."""
    n, d = t.seed.plane
    h = t.seed.P @ n + d
    foot = t.seed.P[h < h.min() + 0.005]
    for o in others:
        if o is not t.seed and abs(h.min() - o.top_m) < ON_M and o.footprint_fn(0.0)(foot).mean() > 0.3:
            return o.name
    return "support"


def on_top(kept, P, box_top, exclude):
    """[seed]: what is new on the kept things, found over each one's top."""
    out = []
    for t in kept.things:
        s = t.seed
        n, d = s.plane
        h = P @ n + d
        X = P[(h > s.top_m + ob.PLATFORM_BAND) & s.footprint_fn(0.08)(P)]
        if not (s.footprint_fn(0.0)(X)).sum() > 20:
            continue
        for a in ob.clusters(X, (n, d - s.top_m), exclude, box_top - s.top_m, log=lambda *a: None, stacks=False):
            if s.footprint_fn(0.0)(a.P).mean() > 0.5:
                a.level, a.on = 1, s
                out.append(a)
    return out
