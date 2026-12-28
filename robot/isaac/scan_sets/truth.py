"""The truth beside a recording: every mesh as it stood, how much of each object the cameras saw, and what is fair to ask.

"Seen" is worked out from about 20,000 points spread evenly over each object: a camera sees a point when it lies in its
picture, faces it, and nothing (the robot included) stands between. The Femtos' and the arm's depth lenses count.
"""
from __future__ import annotations

import hashlib
import json
import os
import subprocess

import numpy as np

from . import evening, scene, shapes
from .rays import BEHIND_ARM_CAMERA, _free, _tensor
from .rig import inv, rng

POINTS = 20000
BIT = {"left": 1, "right": 2, "arm": 4}
MIN_GAP_M = 0.010                       # the arm keeps at least this far from every object
AREA = ((-0.10, 0.70), (-0.50, 0.50))   # the scan's work area


def _scene(V, F):
    import open3d as o3d

    s = o3d.t.geometry.RaycastingScene(nthreads=1)
    s.add_triangles(_tensor(V), o3d.core.Tensor(np.ascontiguousarray(F, np.uint32)))
    return s


def surface_points(body, seed, n=POINTS):
    """(P, N, foot) spread evenly over a body's outer surface, base frame; foot: on what it stands on. Points where one
    part is stuck into another are left out."""
    V, F, part = shapes.joined(body.parts)
    r = rng(seed, f"surface {body.name}")
    t = V[F]
    N = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    a = np.linalg.norm(N, axis=1)
    c = np.cumsum(a) / a.sum()
    k = np.minimum(np.searchsorted(c, (np.arange(n) + r.random(n)) / n), len(F) - 1)
    u, v = np.sqrt(r.random(n)), r.random(n)
    P = t[k, 0] * (1 - u)[:, None] + t[k, 1] * (u * (1 - v))[:, None] + t[k, 2] * (u * v)[:, None]
    N = N[k] / a[k, None]
    keep = np.ones(n, bool)
    for i in range(len(body.parts)):
        f = F[part == i]
        if len(body.parts) > 1 and shapes.is_closed(f):
            keep &= (part[k] == i) | (_scene(V, f).compute_occupancy(_tensor(P + 3e-4 * N), nthreads=1).numpy() < 0.5)
    P, N = P[keep] @ body.T[:3, :3].T + body.T[:3, 3], N[keep] @ body.T[:3, :3].T
    return P, N, (P[:, 2] < P[:, 2].min() + 1e-3) & (N[:, 2] < -0.9)


def cable_points(body, around=8):
    """(P, N) points round every point of a cable's middle line: the cameras see a piece of it when they see one of them."""
    L = body.info["line_m"]
    t = np.gradient(L, axis=0)
    t /= np.linalg.norm(t, axis=1)[:, None]
    u = np.cross(t, np.eye(3)[np.abs(t).argmin(1)])
    u /= np.linalg.norm(u, axis=1)[:, None]
    a = np.arange(around) * 2 * np.pi / around
    N = (np.cos(a)[None, :, None] * u[:, None] + np.sin(a)[None, :, None] * np.cross(t, u)[:, None]).reshape(-1, 3)
    return np.repeat(L, around, axis=0) + body.info["thick_mm"] / 2e3 * N, N


def sees(world, camera, poses, P, N, rays=None):
    """Which points the camera sees free from at least one of ``poses`` [(T_base_cam, link_T)]."""
    seen, (w, h) = np.zeros(len(P), bool), camera.size
    rays = camera.rays() if rays is None else rays
    widest = np.nanmax(np.hypot(rays[..., 0], rays[..., 1]))
    still = {}
    for T, link_T in poses:
        i = np.flatnonzero(~seen)
        C = inv(T)
        X = P[i] @ C[:3, :3].T + C[:3, 3]
        ok = X[:, 2] > 0.01
        ok[ok] = np.hypot(X[ok, 0], X[ok, 1]) / X[ok, 2] <= widest
        ok &= ((T[:3, 3] - P[i]) * N[i]).sum(1) > 0
        i, X = i[ok], X[ok]
        uv = camera.project(X)
        i = i[(uv[:, 0] > -0.5) & (uv[:, 0] < w - 0.5) & (uv[:, 1] > -0.5) & (uv[:, 1] < h - 0.5)]
        key = T.tobytes()
        if key not in still:
            still = {key: _free(world.still_scene, P + 5e-4 * N, T[:3, 3], 0.0)}
        i = i[still[key][i]]
        if link_T is not None and world.robot is not None and len(i):
            s = world.robot.scene(link_T, BEHIND_ARM_CAMERA)[0] if camera.parent == "wrist_link" else world.posed(link_T)
            i = i[_free(s, P[i], T[:3, 3], 0.0)]
        seen[i] = True
    return seen


def arm_gaps(bodies, robot, Q, step=0.004):
    """{object or cable: (gap in metres, joints there)}: how near the moving arm comes to each at TRUE joints Q."""
    near, pts = {}, {}
    for b in robot:
        if b.link == "base_link":
            continue
        V, F, _ = shapes.joined(b.parts)
        t = V[F]
        a = np.linalg.norm(np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]), axis=1)
        r = np.random.default_rng(0)
        k = r.choice(len(F), int(min(3e5, 6 * a.sum() / 2 / step ** 2)) + 1, p=a / a.sum())
        u, v = np.sqrt(r.random(len(k))), r.random(len(k))
        p = np.vstack([V, t[k, 0] * (1 - u)[:, None] + t[k, 1] * (u * (1 - v))[:, None] + t[k, 2] * (u * v)[:, None]])
        pts[b.link] = p[np.unique(np.floor(p / step).astype(int), axis=0, return_index=True)[1]]
    things = []
    for b in bodies:
        if b.kind == "object" or b.info.get("kind") == "cable":
            V, F, _ = shapes.joined(b.parts)
            V = V @ b.T[:3, :3].T + b.T[:3, 3]
            things.append((b.name, V.min(0), V.max(0), _scene(V, F)))
            near[b.name] = (np.inf, None)
    for q in Q:
        T = scene.link_poses(q)
        P = np.vstack([p @ T[l][:3, :3].T + T[l][:3, 3] for l, p in pts.items()])
        for name, lo, hi, s in things:
            m = min(near[name][0], 0.05)
            i = np.flatnonzero(((P > lo - m) & (P < hi + m)).all(1))
            if len(i):
                d = float(s.compute_signed_distance(_tensor(P[i]), nthreads=1, nsamples=3).numpy().min())
                if d < near[name][0]:
                    near[name] = (d, np.degrees(q).round(1).tolist())
    return near


def touching(bodies, points, gap=1e-3):
    """{object: [the others within ``gap`` of it]}."""
    out, S = {b.name: [] for b in bodies}, {}
    for b in bodies:
        V, F, _ = shapes.joined(b.parts)
        S[b.name] = (_scene(V @ b.T[:3, :3].T + b.T[:3, 3], F), points[b.name].min(0) - gap, points[b.name].max(0) + gap)
    for a in bodies:
        for b in bodies:
            if a.name < b.name:
                P = points[a.name]
                P = P[((P > S[b.name][1]) & (P < S[b.name][2])).all(1)]
                if len(P) and S[b.name][0].compute_distance(_tensor(P), nthreads=1).numpy().min() < gap:
                    out[a.name].append(b.name), out[b.name].append(a.name)
    return out


def generator():
    """The code's git hash, or a hash of the package where there is no git."""
    here = os.path.dirname(os.path.abspath(__file__))
    try:
        r = subprocess.run(["git", "-C", here, "rev-parse", "HEAD"], capture_output=True, text=True, timeout=10)
        if r.returncode == 0:
            return r.stdout.strip()
    except OSError:
        pass
    h = hashlib.sha256()
    for f in sorted(os.listdir(here)):
        if f.endswith((".py", ".json")):
            h.update(open(os.path.join(here, f), "rb").read())
    return f"package-{h.hexdigest()[:16]}"


def _cam(c, key="T_base"):
    d = {"K": c.K.tolist(), "distortion": c.dist.tolist(), "size": list(c.size), "depth_bias": list(getattr(c, "bias", (1.0, 0.0)))}
    return {**d, key: c.T_parent_cam.tolist()}


def _shares(bits):
    return {k: round(float((bits & v > 0).mean()), 4) for k, v in {"left": 1, "right": 2, "either": 3, "arm": 4, "any": 7}.items()}


def write(folder, d, bodies, rig, errors, points, seen, touch, models, gaps, git=""):
    """truth/: truth.json, objects/*.npz, static/*.npz, surface.npz. points {name: (P, N, foot)}, seen {name: bits, for a cable
    one for each point of its middle line}."""
    os.makedirs(os.path.join(folder, "objects"), exist_ok=True)
    os.makedirs(os.path.join(folder, "static"), exist_ok=True)
    objects, static, surface = [], [], {}
    for b in bodies:
        V, F, _ = shapes.joined(b.parts)
        V = V @ b.T[:3, :3].T + b.T[:3, 3]
        rel = f"{'objects' if b.kind == 'object' else 'static'}/{b.name}.npz"
        line, more = {}, {}
        if b.info.get("kind") == "cable":
            P, bits = b.info["line_m"], seen[b.name]
            line = {"P": P, "r": b.info["thick_mm"] / 2e3, "seen": bits.astype(np.uint8)}       # its middle line, and who sees it where
            more = {"thick_mm": b.info["thick_mm"], "length_mm": round(1e3 * float(np.linalg.norm(np.diff(P, axis=0), axis=1).sum()), 1), "seen": _shares(bits)}
        np.savez_compressed(os.path.join(folder, rel), V=V.astype(np.float64), F=F.astype(np.int32), **line)
        if b.kind != "object":
            c = [(V[:, k].max() > lo) and (V[:, k].min() < hi) for k, (lo, hi) in enumerate(AREA)]
            static.append({"name": b.name, "kind": b.info["kind"], "mesh": rel, "within_reach": bool(all(c) and V[:, 2].max() > -0.3), **more})
            continue
        P, _, foot = points[b.name]
        bits = seen[b.name]
        surface[f"{b.name}/P"], surface[f"{b.name}/seen"] = P, bits.astype(np.uint8)
        share = _shares(bits[~foot])
        L, W, H = (x * 1e3 for x in shapes.tight_box(V))
        mats = [p.material for p in b.parts]
        worst = max(mats, key=lambda m: list(shapes.GLOSS).index(m.gloss))
        clear = any(m.transparent for m in mats)
        mid = (V.min(0) + V.max(0)) / 2
        fair = (not clear and worst.gloss != "mirror" and min(L, W, H) >= 12 and sorted((L, W, H))[1] >= 30 and share["any"] >= 0.25
                and all(lo <= m <= hi for m, (lo, hi) in zip(mid, AREA)))
        area = [np.linalg.norm(np.cross(p.V[p.F[:, 1]] - p.V[p.F[:, 0]], p.V[p.F[:, 2]] - p.V[p.F[:, 0]]), axis=1).sum() for p in b.parts]
        main = mats[int(np.argmax(area))]
        objects.append({"name": b.name, "class": b.info["class"], "asset": b.info["asset"], "size_mm": [round(x, 3) for x in (L, W, H)],
                        "T_base_obj": b.T.tolist(), "mesh": rel, "rests_on": b.info["rests_on"], "touches": sorted(touch[b.name]),
                        "surface": {"gloss": worst.gloss, "transparent": clear, "dark_ir": bool(main.ir is not None and main.ir < 0.15),
                                    "colour": [round(float(x), 3) for x in main.colour]},
                        "seen": share, "fair": bool(fair),
                        "arm_gap_mm": None if not np.isfinite(gaps[b.name][0]) else round(gaps[b.name][0] * 1e3, 1)})
    np.savez_compressed(os.path.join(folder, "surface.npz"), **surface)
    table = next(b for b in bodies if b.name == "table")
    cams = {s: {"color": _cam(rig[f"{s}_color"]), "depth": _cam(rig[f"{s}_depth"]), "T_base_color": rig[f"{s}_color"].T_parent_cam.tolist(),
                "T_base_depth": rig[f"{s}_depth"].T_parent_cam.tolist(), "K": rig[f"{s}_color"].K.tolist(),
                "distortion": rig[f"{s}_color"].dist.tolist()} for s in ("left", "right")}
    a, b = rig["arm_color"], rig["arm_depth"]
    cams["wrist"] = {"color": _cam(a, "T_link"), "depth": _cam(b, "T_link"), "T_link_color": a.T_parent_cam.tolist(), "T_link_depth": b.T_parent_cam.tolist(),
                     "K": a.K.tolist(), "distortion": a.dist.tolist()}
    out = {"format": "teleop-scan-truth", "version": 1, "scene": d["scene"], "set": d["set"], "seed": d["seed"], "generator": git or generator(),
           "camera_model": models, "tags": d.get("tags", []), "sweep": d.get("sweep", "real-20261220"),
           "femto_mode": d.get("femto_mode", "nfov_unbinned"),
           "table": {"T_base": table.T.tolist(), "outline_m": table.info["outline_m"], "look": table.info["look"]},
           "objects": objects, "static": static, "cameras": cams, "errors": errors.as_dict(rig)}
    if evening.NOW:
        out["evening"] = {k: {"value": v, "does": evening.rows()[k]["does"]} for k, v in evening.NOW.items()}
    with open(os.path.join(folder, "truth.json"), "w", encoding="utf-8") as f:
        json.dump(out, f, indent=1)
    return out
