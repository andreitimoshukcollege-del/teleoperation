"""meshcheck: how far a scan's objects are from reference models of the real ones, in millimetres, and pictures of
the bare meshes. A checking tool: the build never imports it. The figures are defined in docs/metrics.md section 12.

    python -m teleop_recon.meshcheck SCAN [SCAN ...] --scene 1220 --reference DIR [--calib TEXT] [--json F] [--sheet F.jpg]

SCAN is a build's folder or a .tscan file. DIR holds one <object>.json per real object: a union of simple solids, with
its place in each scene. --sheet writes one picture per object: a row for each scan, then the reference.
Everything inside is in mm, in the base frame the reference was placed in."""
import argparse
import glob
import json
import os
import sys

import cv2
import numpy as np
import open3d as o3d
from scipy.optimize import linear_sum_assignment
from scipy.spatial import ConvexHull, cKDTree
from scipy.spatial.transform import Rotation

from . import evaluate as ev, scan_file
from .geom import apply, inv

SAMPLES = 20000         # per surface, for the distances
FIT_SAMPLES = 1500      # per surface, for the best rigid move
FOOT_MM = 3.0           # this close to an object's lowest point is its foot
DOWN = -0.7             # and so is what faces down more than this (normal . up)
GRAZE = 0.1             # a camera sees a surface only when cos(angle to its normal) is above this
NORMAL_MM = 10.0        # nearest points are sought by place and side: normals one apart count as this far
CLASSES = ("seen", "unseen", "foot")


# ------------------------------------------------------------------------------------------------------- the reference
class Solid:
    """One convex solid of the format, with its exact signed distance and a fine mesh of its surface."""

    def __init__(self, s):
        self.kind, self.T = s["type"], np.asarray(s.get("T", np.eye(4)), float)
        if self.kind == "box":
            self.half, self.ax = np.asarray(s["size_mm"], float) / 2, "xyz".index(s.get("corner_axis", "z"))
            self.r = min(float(s.get("edge_mm", 0)), self.half.min())
            self.R = min(max(float(s.get("corner_mm", 0)), self.r), np.delete(self.half, self.ax).min())
        elif self.kind == "cylinder":
            self.R, self.h = float(s["radius_mm"]), float(s["length_mm"]) / 2
            self.r = min(float(s.get("edge_mm", 0)), self.R, self.h)
        elif self.kind in ("sphere", "capsule"):
            self.R, self.h = float(s["radius_mm"]), float(s.get("length_mm", 0)) / 2
        else:
            raise ValueError(f"unknown solid {self.kind!r}")
        P = self._points()
        hull = ConvexHull(P)
        F = hull.simplices.copy()
        n = np.cross(P[F[:, 1]] - P[F[:, 0]], P[F[:, 2]] - P[F[:, 0]])
        flip = (n * hull.equations[:, :3]).sum(1) < 0
        F[flip] = F[flip][:, ::-1]
        self.V, self.F = apply(self.T, P), F

    def _points(self):
        a = np.linspace(0, np.pi / 2, 17)
        if self.kind in ("sphere", "capsule"):
            az, el = np.meshgrid(np.arange(64) * np.pi / 32, np.linspace(-np.pi / 2, np.pi / 2, 33))
            d = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], -1).reshape(-1, 3)
            return np.vstack([d * self.R + [0, 0, z] for z in (-self.h, self.h)])
        out = []
        for t in a if self.r > 0 else a[:1]:            # rings, each further in and further up the rounded edge
            inset, up = self.r * (1 - np.cos(t)), self.r * (1 - np.sin(t))
            if self.kind == "cylinder":
                w = np.arange(128) * np.pi / 64
                ring, h = (self.R - inset) * np.stack([np.cos(w), np.sin(w)], 1), self.h
            else:
                hu, hv = np.delete(self.half, self.ax)
                ring = np.vstack([np.stack([su * (hu - self.R) + (self.R - inset) * np.cos(a + q),
                                            sv * (hv - self.R) + (self.R - inset) * np.sin(a + q)], 1)
                                  for su, sv, q in ((1, 1, 0), (-1, 1, np.pi / 2), (-1, -1, np.pi), (1, -1, 1.5 * np.pi))])
                h = self.half[self.ax]
            for z in (-(h - up), h - up):
                out.append(np.insert(ring, 2 if self.kind == "cylinder" else self.ax, z, axis=1))
        return np.unique(np.vstack(out).round(6), axis=0)

    def sdf(self, P):
        P = apply(inv(self.T), P)
        if self.kind in ("sphere", "capsule"):
            P = np.c_[P[:, :2], P[:, 2] - np.clip(P[:, 2], -self.h, self.h)]
            return np.linalg.norm(P, axis=1) - self.R
        if self.kind == "cylinder":
            side, along, h = np.linalg.norm(P[:, :2], axis=1) - self.R, np.abs(P[:, 2]), self.h
        else:
            q = np.abs(np.delete(P, self.ax, 1)) - (np.delete(self.half, self.ax) - self.R)
            side = np.linalg.norm(np.maximum(q, 0), axis=1) + np.minimum(q.max(1), 0) - self.R
            along, h = np.abs(P[:, self.ax]), self.half[self.ax]
        w = np.stack([side + self.r, along - (h - self.r)], 1)
        return np.linalg.norm(np.maximum(w, 0), axis=1) + np.minimum(w.max(1), 0) - self.r


def sample(V, F, n, seed=0):
    """n points spread evenly by area over a mesh, and the normals of their triangles."""
    rng = np.random.default_rng(seed)
    N = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    A = np.linalg.norm(N, axis=1)
    f = np.searchsorted(np.cumsum(A), (np.arange(n) + rng.random(n)) / n * A.sum()).clip(max=len(F) - 1)
    u, v = np.sqrt(rng.random(n))[:, None], rng.random(n)[:, None]
    P = V[F[f, 0]] * (1 - u) + V[F[f, 1]] * u * (1 - v) + V[F[f, 2]] * u * v
    return P, N[f] / np.maximum(A[f], 1e-12)[:, None]


def ray_scene(meshes):
    s = o3d.t.geometry.RaycastingScene()
    for V, F in meshes:
        s.add_triangles(o3d.core.Tensor(np.asarray(V, np.float32)), o3d.core.Tensor(np.asarray(F, np.uint32)))
    return s


class Reference:
    """One real object in one scene: V, F its solids' surface in the base frame, P, N samples of the union's surface."""

    def __init__(self, d, T_base_obj):
        self.name, self.d = d["object"], d
        self.T = np.asarray(T_base_obj, float).copy()
        self.T[:3, 3] *= 1000.0
        self.solids = [Solid(s) for s in d["solids"]]
        off = np.cumsum([0] + [len(s.V) for s in self.solids])
        Vo, F = np.vstack([s.V for s in self.solids]), np.vstack([s.F + o for s, o in zip(self.solids, off)])
        P, N = sample(Vo, F, SAMPLES)
        # a face between two solids lies inside the object: just outside its own solid it is still in another
        keep = self._sdf_obj(P + 0.3 * N) > 0
        P, N = P[keep], N[keep]
        area = np.linalg.norm(np.cross(Vo[F[:, 1]] - Vo[F[:, 0]], Vo[F[:, 2]] - Vo[F[:, 0]]), axis=1).sum() / 2
        self.gap = 3 * np.sqrt(area / SAMPLES)
        self.lo, self.hi = Vo.min(0), Vo.max(0)
        self.V, self.F = apply(self.T, Vo), F
        self.P, self.N = apply(self.T, P), N @ self.T[:3, :3].T
        self.centre = apply(self.T, ((self.lo + self.hi) / 2)[None])[0]
        self.tree, self.side_tree = cKDTree(self.P), cKDTree(np.hstack([self.P, NORMAL_MM * self.N]))
        self.cls = None

    def _sdf_obj(self, P):
        return np.min([s.sdf(P) for s in self.solids], 0)

    def distance(self, P):
        """Distance to the object's surface. Inside a union the solids' own distance ends at faces that are not
        surface; there the nearest sample counts, when it is clearly further."""
        s = self._sdf_obj(apply(inv(self.T), P))
        d = np.abs(s)
        k = s < 1e-3
        if len(self.solids) > 1 and k.any():
            near = self.tree.query(P[k])[0]
            d[k] = np.where(near > d[k] + self.gap, near, d[k])
        return d

    def classify(self, cams, rays, up):
        h = self.P @ up
        foot = (h < h.min() + FOOT_MM) | (self.N @ up < DOWN)
        seen = np.zeros(len(self.P), bool)
        for K, T, w, hgt in cams:
            C = apply(T, self.P)
            u, v = K[0, 0] * C[:, 0] / C[:, 2] + K[0, 2], K[1, 1] * C[:, 1] / C[:, 2] + K[1, 2]
            to = inv(T)[:3, 3] - self.P
            dist = np.linalg.norm(to, axis=1)
            to /= dist[:, None]
            ok = (C[:, 2] > 0) & (u >= 0) & (v >= 0) & (u < w) & (v < hgt) & ((to * self.N).sum(1) > GRAZE)
            hit = rays.cast_rays(o3d.core.Tensor(np.hstack([self.P + 0.3 * self.N, to]).astype(np.float32)))
            seen |= ok & (hit["t_hit"].numpy() > dist)
        self.cls = np.where(foot, 2, np.where(seen, 0, 1))


def read_calib_cameras(path):
    """[(K, T_cam_base in mm, width, height)] of the fixed cameras' colour pictures."""
    out = []
    for c in json.load(open(path))["cameras"].values():
        s = c["streams"].get("color")
        if s and "T_base_cam" in s.get("pose", {}):
            k = s["K"]
            T = np.vstack([np.asarray(s["pose"]["T_base_cam"], float).reshape(-1, 4)[:3], [0, 0, 0, 1]])
            T[:3, 3] *= 1000.0
            w, h = s.get("size") or (s.get("width"), s.get("height"))
            out.append((np.array([[k[0], 0, k[2]], [0, k[1], k[3]], [0, 0, 1.0]]), inv(T), w, h))
    return out


def load_references(folder, scene, calib=None):
    """The scene's reference objects, and the calibration they were placed with: the one whose path holds `calib`,
    else the one a build ended with (calib-used.json), else the first."""
    refs, used = [], set()
    for path in sorted(glob.glob(os.path.join(folder, "*.json"))):
        d = json.load(open(path))
        es = d.get("scenes", {}).get(scene) if "solids" in d else None
        if not es:
            continue
        want = [e for e in es if (calib or "calib-used.json") in e["calib"]]
        if calib and not want:
            print(f"note: {d['object']} has no place with calibration {calib!r}: left out")
            continue
        e = (want or es)[0]
        refs.append(Reference(d, e["T_base_obj"]))
        used.add(e["calib"])
    if len(used) > 1:
        raise SystemExit(f"the references of {scene} are placed with different calibrations: {sorted(used)}")
    return refs, used.pop() if used else None


# ------------------------------------------------------------------------------------------------------------ the scan
class Piece:
    """One object part of a scan, in mm."""

    def __init__(self, name, V, F):
        self.name, self.V, self.F = name, np.asarray(V, float), np.asarray(F)
        self.P, self.N = sample(self.V, self.F, SAMPLES)
        self.rays = ray_scene([(self.V, self.F)])
        out = ~self._inside(self.P + 0.3 * self.N)      # where closed pieces run into each other: not surface
        self.P, self.N = self.P[out], self.N[out]
        self.lo, self.hi = self.V.min(0), self.V.max(0)

    def _inside(self, P):
        """Is a point in the material: along a ray, more surfaces left than entered. The best two of three rays, as a
        mesh may have a gap."""
        votes = np.zeros(len(P), int)
        A = np.cross(self.V[self.F[:, 1]] - self.V[self.F[:, 0]], self.V[self.F[:, 2]] - self.V[self.F[:, 0]])
        for d in np.array([[0.31, 0.22, 0.93], [-0.83, 0.41, 0.38], [0.36, -0.88, 0.31]]):
            hit = self.rays.list_intersections(o3d.core.Tensor(np.hstack([P, np.tile(d, (len(P), 1))]).astype(np.float32)))
            way = np.sign(A[hit["primitive_ids"].numpy()] @ d)
            votes += np.bincount(hit["ray_ids"].numpy().astype(int), way, len(P)) > 0.5
        return votes >= 2

    def distance(self, P):
        return self.rays.compute_distance(o3d.core.Tensor(np.asarray(P, np.float32))).numpy()


def load_scan(path):
    f = os.path.join(path, "scan.tscan") if os.path.isdir(path) else path
    parts = ev.decode_parts(scan_file.load(f))
    return [Piece(p["name"], 1000.0 * p["V"], p["F"]) for p in parts if p["kind"] == "object"], ev.scan_up(parts)


def best_move(piece, ref, start=np.eye(4)):
    """(T, rms mm): the rigid move of the part that brings the two surfaces nearest to each other, both ways, by least
    squares. Tried from several starts; of equally good ends (a box turned over) the smallest move is taken."""
    k = max(1, SAMPLES // FIT_SAMPLES)
    S, NS, R, NR = piece.P[::k], piece.N[::k], ref.P[::k], ref.N[::k]
    tree = cKDTree(np.hstack([S, NORMAL_MM * NS]))
    c, size = ref.centre, np.linalg.norm(ref.hi - ref.lo) / 2
    mid = apply(start, ((piece.lo + piece.hi) / 2)[None])[0]
    centred = np.eye(4)
    centred[:3, 3] = c - mid
    starts = [start, centred @ start]
    for w in np.vstack([np.eye(3), -np.eye(3)]) * np.radians(12):
        T = np.eye(4)
        T[:3, :3] = Rotation.from_rotvec(w).as_matrix()
        T[:3, 3] = c - T[:3, :3] @ c
        starts.append(T @ centred @ start)
    ends = []
    for T in starts:
        for _ in range(60):
            A = apply(T, S)
            NA = NS @ T[:3, :3].T
            j = ref.side_tree.query(np.hstack([A, NORMAL_MM * NA]))[1]
            i = tree.query(np.hstack([apply(inv(T), R), NORMAL_MM * NR @ T[:3, :3]]))[1]
            p, q, n = np.vstack([A, A[i]]), np.vstack([ref.P[j], R]), np.vstack([ref.N[j], NA[i]])
            r = ((p - q) * n).sum(1)
            w = np.minimum(1, 10.0 / np.maximum(np.abs(r), 1e-9))
            J = np.hstack([np.cross(p - c, n) / size, n])
            # the small damping holds what the surfaces leave free, such as a disk's turn about its axis
            x = np.linalg.solve((J * w[:, None]).T @ J + 1e-3 * len(J) * np.eye(6), -J.T @ (w * r))
            D = np.eye(4)
            D[:3, :3] = Rotation.from_rotvec(x[:3] / size).as_matrix()
            D[:3, 3] = c + x[3:] - D[:3, :3] @ c
            T = D @ T
            if np.linalg.norm(x) < 1e-3:
                break
        d = np.r_[ref.distance(apply(T, S)), piece.distance(apply(inv(T), R))]
        M = T @ inv(start)
        ends.append((np.sqrt(np.mean(d ** 2)), np.linalg.norm(apply(M, c[None])[0] - c)
                     + size * Rotation.from_matrix(M[:3, :3]).magnitude(), T))
    lim = min(e[0] for e in ends) * 1.02 + 0.05
    e = min((e for e in ends if e[0] <= lim), key=lambda e: e[1])
    return e[2], float(e[0])


def pair_up(refs, pieces, common, reach):
    """[(ref index, piece index)]: each real object with the part nearest in place and size, one part each."""
    if not refs or not pieces:
        return []
    cost = np.full((len(refs), len(pieces)), 1e6)
    for i, r in enumerate(refs):
        for j, p in enumerate(pieces):
            V = apply(common, p.V)
            size_r, size_p = np.sort(np.ptp(r.V, axis=0)), np.sort(np.ptp(V, axis=0))
            off = np.linalg.norm((V.min(0) + V.max(0)) / 2 - (r.V.min(0) + r.V.max(0)) / 2)
            if off < reach and (np.abs(size_p - size_r) < np.maximum(25, 0.5 * size_r)).all():
                cost[i, j] = off + np.abs(size_p - size_r).sum()
    return [(i, j) for i, j in zip(*linear_sum_assignment(cost)) if cost[i, j] < 1e6]


def common_move(pieces, moves):
    """One rigid move for the whole scene that fits every object's own best move, each object counting alike and one
    that stands wrong counting less. With fewer than three objects it would hide their errors: none is made."""
    if len(moves) < 3:
        return np.eye(4)
    X = [p.P[::100] for p in pieces]
    Y = [apply(M, x) for M, x in zip(moves, X)]
    w, C = np.ones(len(X)), np.eye(4)
    for _ in range(30):
        W = np.concatenate([np.full(len(x), a) for x, a in zip(X, w / w.sum())])[:, None]
        A, B = np.vstack(X), np.vstack(Y)
        a, b = (W * A).sum(0) / W.sum(), (W * B).sum(0) / W.sum()
        U, _, Vt = np.linalg.svd((W * (A - a)).T @ (B - b))
        R = Vt.T @ np.diag([1, 1, np.linalg.det(Vt.T @ U.T)]) @ U.T
        C[:3, :3], C[:3, 3] = R, b - R @ a
        w = np.array([1 / max(1.0, np.sqrt(np.mean(((apply(C, x) - y) ** 2).sum(1)))) for x, y in zip(X, Y)])
    return C


# --------------------------------------------------------------------------------------------------------- the figures
def split_move(M, at, up):
    """A move told as a person would: how far the point `at` goes, along and across the table, and the turns."""
    t = apply(M, at[None])[0] - at
    r = Rotation.from_matrix(M[:3, :3])
    tilt = np.degrees(np.arccos(np.clip(up @ M[:3, :3] @ up, -1, 1)))
    return dict(shift_mm=float(np.linalg.norm(t)), up_mm=float(t @ up), sideways_mm=float(np.linalg.norm(t - up * (t @ up))),
                turn_deg=float(np.degrees(r.magnitude())), yaw_deg=float(np.degrees(r.as_rotvec() @ up)), tilt_deg=float(tilt))


def surface(piece, ref, T):
    """Distances both ways with the part moved by T: median, 95th percentile and share of the points, by class."""
    S = apply(T, piece.P)
    cls = ref.cls[ref.side_tree.query(np.hstack([S, NORMAL_MM * piece.N @ T[:3, :3].T]))[1]]
    out = {}
    for way, d, c in (("scan_to_reference", ref.distance(S), cls), ("reference_to_scan", piece.distance(apply(inv(T), ref.P)), ref.cls)):
        out[way] = {n: dict(median_mm=float(np.median(d[c == k])), p95_mm=float(np.percentile(d[c == k], 95)),
                            share=float(np.mean(c == k))) if (c == k).any() else None for k, n in enumerate(CLASSES)}
    return out


def sizes(piece, ref, best):
    """The part's extents along the reference's axes, after the best move; for a single box also the tightest box."""
    X = apply(inv(ref.T) @ best, piece.V)
    want, got = ref.hi - ref.lo, np.ptp(X, axis=0)
    names, dims = list("xyz"), dict(ref.d.get("dims_mm") or {})
    for a in range(3):                      # an axis is called length, width, ... when the reference's size says so
        k = min(dims, key=lambda k: abs(dims[k] - want[a]), default=None)
        if k is not None and abs(dims[k] - want[a]) < 1.5:
            names[a] = k
            del dims[k]
    out = dict(axes={n: dict(reference=float(w), scan=float(g), error=float(g - w)) for n, w, g in zip(names, want, got)})
    if len(ref.solids) == 1 and ref.solids[0].kind == "box":
        b = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(X)).get_minimal_oriented_bounding_box()
        o = np.argsort(-want)
        out["calipers"] = {names[a]: dict(reference=float(want[a]), scan=float(g), error=float(g - want[a]))
                           for a, g in zip(o, np.sort(b.extent)[::-1])}
    return out


def check(refs, pieces, up, cams):
    """The whole comparison: (result as plain data, {reference name: (piece, its best move)}, the surplus pieces)."""
    C, pairs = np.eye(4), None
    for reach in (80.0, 50.0):              # the first pairs give the common move, the second look uses it
        last, pairs = pairs, pair_up(refs, pieces, C, reach)
        if pairs == last and np.abs(C[:3, 3]).max() < 2 and np.trace(C[:3, :3]) > 2.9999:
            break
        fits = [best_move(pieces[j], refs[i], C) for i, j in pairs]
        C = common_move([pieces[j] for _, j in pairs], [f[0] for f in fits])
    up = C[:3, :3] @ up
    rays = ray_scene([(r.V, r.F) for r in refs])
    for r in refs:
        r.classify(cams, rays, up)
    mid = np.mean([r.centre for r in refs], 0)
    res = dict(objects={}, between=[], common_move=dict(split_move(C, mid, up), fitted=len(pairs) >= 3, objects=len(pairs)))
    centre, yaw = {}, {}
    for (i, j), (M, rms) in zip(pairs, fits):
        r, p, D = refs[i], pieces[j], M @ inv(C)
        centre[r.name] = apply(inv(D), r.centre[None])[0]
        mv = split_move(D, centre[r.name], up)
        yaw[r.name] = mv["yaw_deg"]
        res["objects"][r.name] = dict(part=p.name, reference_pm_mm=r.d.get("surface_pm_mm"), size=sizes(p, r, M), move=mv, rms_after_mm=rms,
                                      as_it_stands=surface(p, r, C), after_move=surface(p, r, M))
    by = {r.name: r for r in refs}
    names = list(centre)
    for k, a in enumerate(names):
        for b in names[k + 1:]:
            want, got = (float(np.linalg.norm(c[a] - c[b])) for c in ({n: by[n].centre for n in names}, centre))
            res["between"].append(dict(a=a, b=b, reference_mm=want, scan_mm=got, error_mm=got - want, yaw_error_deg=yaw[a] - yaw[b]))
    res["without_part"] = [r.name for i, r in enumerate(refs) if i not in {i for i, _ in pairs}]
    surplus = [p for j, p in enumerate(pieces) if j not in {j for _, j in pairs}]
    res["surplus_parts"] = [p.name for p in surplus]
    return res, {refs[i].name: (pieces[j], f[0]) for (i, j), f in zip(pairs, fits)}, surplus


def report(res):
    c = res["common_move"]
    L = [f"common move of the scene: {c['shift_mm']:.1f} mm, {c['turn_deg']:.2f} deg, from {c['objects']} objects" if c["fitted"] else
         f"no common move fitted ({c['objects']} objects, 3 needed): place errors hold the cameras' correction too"]
    for n, o in res["objects"].items():
        m = o["move"]
        L.append(f"\n{n}  <-  part {o['part']}" + (f"   (the reference's own surface: +-{o['reference_pm_mm']} mm)" if o["reference_pm_mm"] else ""))
        for k, t in (("axes", "size along its axes"), ("calipers", "size by calipers")):
            if k in o["size"]:
                L.append(f"  {t:20s}" + ",  ".join(f"{a} {v['scan']:.1f} for {v['reference']:.1f} ({v['error']:+.1f})" for a, v in o["size"][k].items()))
        L.append(f"  put right by moving  {m['shift_mm']:.1f} mm ({m['sideways_mm']:.1f} sideways, {m['up_mm']:+.1f} up), turning {m['turn_deg']:.1f} deg "
                 f"(yaw {m['yaw_deg']:+.1f}, tilt {m['tilt_deg']:.1f})")
        for k, t in (("as_it_stands", "as it stands"), ("after_move", "after the best move")):
            for way, w in o[k].items():
                L.append(f"  {t:20s}{way.replace('_', ' '):19s}" + "".join(f"  {q} {v['median_mm']:.1f} / {v['p95_mm']:.1f} mm ({100 * v['share']:.0f} %)" if v
                                                                     else f"  {q} -" for q, v in w.items()))
    if res["objects"]:
        L.append("(surface: median / 95th percentile, share of the points)")
    for b in res["between"]:
        L.append(f"{b['a']} - {b['b']}: {b['scan_mm']:.1f} mm apart for {b['reference_mm']:.1f} ({b['error_mm']:+.1f}), yaw between them {b['yaw_error_deg']:+.1f} deg off")
    L.append("real objects without a part: " + (", ".join(res["without_part"]) or "none"))
    L.append("parts without a reference:   " + (", ".join(res["surplus_parts"]) or "none"))
    return "\n".join(L)


# --------------------------------------------------------------------------------------------------------- the pictures
def draw_row(V, F, centre, radius, up, px=240):
    """[9 pictures] of a bare mesh, one grey a triangle, lit from the side: from 8 sides 25 degrees above, then from above."""
    rays, out = ray_scene([(V, F)]), []
    f, n = 3.0 * px, 2 * px
    dist = 1.05 * radius * f / (0.5 * px)
    v, u = np.mgrid[0:n, 0:n] / 2.0 + 0.25 - px / 2
    for k in range(9):
        az, el = (np.radians(45 * k), np.radians(25)) if k < 8 else (0.0, np.radians(89))
        c2w = inv(ev.look_at_up(centre + dist * np.array([np.cos(az) * np.cos(el), np.sin(az) * np.cos(el), np.sin(el)]), centre, up))
        d = np.stack([u, v, np.full_like(u, f)], -1) @ c2w[:3, :3].T
        hit = rays.cast_rays(o3d.core.Tensor(np.concatenate([np.broadcast_to(c2w[:3, 3], d.shape), d], -1).astype(np.float32)))
        N = hit["primitive_normals"].numpy() @ c2w[:3, :3]
        N *= -np.sign((N * (d @ c2w[:3, :3])).sum(-1, keepdims=True))
        light = np.array([-0.80, -0.50, -0.33])
        g = np.where(np.isfinite(hit["t_hit"].numpy()), 45 + 200 * (0.5 + 0.5 * np.clip(N @ light, -1, 1)) ** 1.5, 20)
        im = cv2.cvtColor(cv2.resize(g.astype(np.uint8), (px, px), interpolation=cv2.INTER_AREA), cv2.COLOR_GRAY2BGR)
        out.append(cv2.putText(im, f"{45 * k} deg" if k < 8 else "from above", (6, 14), 0, 0.4, (200, 200, 200), 1, cv2.LINE_AA))
    return out


def sheet(path, rows, centre, radius, px=240):
    """rows: [(title, V, F) or (title, None, None)], drawn with one camera and one scale, 5 + 4 pictures wide."""
    ims = [(t, draw_row(V, F, centre, radius, np.array([0.0, 0, 1]), px) if V is not None else None) for t, V, F in rows]
    out = []
    for part in (slice(0, 5), slice(5, 9)):
        for t, im in ims:
            head = np.full((20, 5 * px, 3), 60, np.uint8)
            out.append(cv2.putText(head, t, (6, 14), 0, 0.45, (0, 255, 255), 1, cv2.LINE_AA))
            if im is not None:
                r = np.hstack(im[part])
                out.append(np.pad(r, ((0, 0), (0, 5 * px - r.shape[1]), (0, 0)), constant_values=20))
    cv2.imwrite(path, np.vstack(out), [cv2.IMWRITE_JPEG_QUALITY, 88])


def write_sheets(stem, refs, runs):
    """One picture per real object, each part laid on the reference by its best move; then one per part without one."""
    os.makedirs(os.path.dirname(os.path.abspath(stem)), exist_ok=True)
    out = []

    def one(name, rows, V):
        lo, hi = V.min(0), V.max(0)
        sheet(f"{stem}-{name}.jpg", rows, (lo + hi) / 2, np.linalg.norm(V - (lo + hi) / 2, axis=1).max())
        out.append(f"{stem}-{name}.jpg")

    for r in refs:
        rows = []
        for title, pairs, _ in runs:
            p, M = pairs.get(r.name, (None, None))
            rows.append((f"{r.name}: {title}, {p.name}", apply(M, p.V), p.F) if p else (f"{r.name}: {title}, NO PART", None, None))
        one(r.name, rows + [(f"{r.name}: reference", r.V, r.F)], r.V)
    for k, (title, _, surplus) in enumerate(runs):
        for p in surplus:
            one(f"scan{k + 1}-{p.name}", [(f"{p.name}: {title}, no reference", p.V, p.F)], p.V)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(prog="teleop_recon.meshcheck", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scan", nargs="+")
    ap.add_argument("--scene", required=True)
    ap.add_argument("--reference", required=True)
    ap.add_argument("--calib", help="use the places made with the calibration whose path holds this text")
    ap.add_argument("--json")
    ap.add_argument("--sheet")
    a = ap.parse_args(argv)
    refs, calib = load_references(a.reference, a.scene, a.calib)
    cams = read_calib_cameras(calib) if calib else []
    if refs and not cams:
        raise SystemExit(f"no fixed camera in {calib}: seen and unseen cannot be told apart")
    runs, results = [], []
    for path in a.scan:
        pieces, up = load_scan(path)
        title = os.sep.join(os.path.abspath(path).split(os.sep)[-2:])
        if refs:
            res, pairs, surplus = check(refs, pieces, up, cams)
            results.append(dict(scan=os.path.abspath(path), scene=a.scene, reference=os.path.abspath(a.reference), calib=calib, **res))
            print(f"=== {path}, scene {a.scene}\n{report(res)}\n")
        else:
            pairs, surplus = {}, pieces
        runs.append((title, pairs, surplus))
    if a.json and results:
        with open(a.json, "w") as f:
            json.dump(results, f, indent=1)
    if a.sheet:
        print("\n".join(write_sheets(os.path.splitext(a.sheet)[0], refs, runs)))
    if not refs:
        print(f"NOTHING COMPARED: no reference in {a.reference} has a place in scene {a.scene}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
