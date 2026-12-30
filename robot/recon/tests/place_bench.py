"""How well live/place.py finds the things of a scan again: a checking tool, it reads the truth.

    python tests/place_bench.py gather SCENE_DIR SCAN_DIR OUT.npz [--base SCENE_DIR]     a still's pictures as Views' arrays, once
    python tests/place_bench.py run CASE ... [--made N] [--mesh scan|true] [--start KIND] [--json F]     find what moved, and judge it

SCENE_DIR has rec/*-scan-still, calib.json and truth/; --base: the table as it was scanned, when SCENE_DIR is a later still of it.
SCAN_DIR has the finished scan and its calib.json. CASE: a folder with gather's views.npz, truth/ and scan/ (scan.tscan, calib.json,
truth.json = truthcheck's result, which says which part is which thing); when things were moved truth/ has moves.json, and before/
is the truth of the table as it was scanned. The finder is told which things left their place.
--made N: for a CASE where nothing moved: each thing is moved in turn, N times for each kind of change, by drawing the true shapes
into the measured pictures.
Right: the middle within 10 mm and the turn within 5 degrees, a round thing's own axis left out. Other end: the middle right and the
surface too, but turned so that only its print differs. "with others": the same when the best of all poses that were told counts.
--start: what a simulation would say (sim_guess.py) is given to the search.
"""
import argparse
import glob
import json
import os
import sys
import time

import cv2
import numpy as np

sys.path[:0] = [os.path.dirname(os.path.dirname(os.path.abspath(__file__))), os.path.dirname(os.path.abspath(__file__))]
import sim_guess  # noqa: E402
from teleop_recon import scan_file, truthcheck as tc  # noqa: E402
from teleop_recon.geom import apply, inv  # noqa: E402
from teleop_recon.live.view import Scene, View  # noqa: E402


# ------------------------------------------------------------------------------------------------------------- gather
def still(scene, calib, reg):
    """{camera: dict} of a scene's still: every depth frame without the robot, the robot, the pictures, the poses."""
    import torch
    from teleop_recon import robotmask as rm
    from teleop_recon.build import Build
    rec = sorted(glob.glob(os.path.join(scene, "rec", "*-scan-still")))[0]
    b = Build([rec], calib, None, takes_root=None, allow_failed_calib=True, room=False, log=lambda *a: None)
    b.load()
    b.plate = {}
    b.apply_registration(reg)
    out = {}
    for cf in b.frames:
        if not cf.fixed:
            continue
        idx = np.arange(len(cf.depth_t))
        D, R = [], []
        for s in range(0, len(idx), 16):
            ii = idx[s:s + 16]
            d, _, Td, rob = b._process(cf, ii)
            grown = rm.drop(torch.zeros_like(d), b.rr.depth(cf.qd[ii], Td, cf.rect.K, cf.rect.w, cf.rect.h),
                            rm.grow_px(cf.rect.K, b.rr.depth(cf.qd[ii], Td, cf.rect.K, cf.rect.w, cf.rect.h), np.zeros(len(ii))))[1]
            D.append(d.cpu().numpy())
            R.append(grown.cpu().numpy())
        ci = np.unique(np.linspace(0, len(cf.color_t) - 1, 9).round().astype(int))
        rgb = np.stack(cf.color(ci))
        out[cf.cam.id] = dict(D=np.concatenate(D), robot=np.concatenate(R), t=np.asarray(cf.depth_t), K=cf.rect.K,
                              T=cf.cam.T_depth_base(), rgb=rgb, K_rgb=cf.cam.color.K, T_rgb=cf.cam.T_color_base())
    return out


def gather(a):
    sc = scan_file.load(os.path.join(a.scan, "scan.tscan"))
    calib, reg = os.path.join(a.scan, "calib.json"), sc.manifest.get("registration") or {}
    now, base = still(a.scene, calib, reg), still(a.base or a.scene, calib, reg)
    o = {}
    for c, s in now.items():
        B = np.where(base[c]["D"][::2] > 0, base[c]["D"][::2], np.nan)
        with np.errstate(all="ignore"):
            import warnings
            warnings.simplefilter("ignore")
            ref = np.nanmedian(B, 0)
            sp = 1.4826 * np.nanmedian(np.abs(B - ref), 0)
            few = np.isfinite(B).mean(0) < 0.3
        ref[few] = 0
        k = np.linspace(1, len(s["D"]) - 2, 6).round().astype(int) // 2 * 2 + 1        # none of those behind ref
        k = k[k < len(s["D"])]
        o.update({f"{c}/depth": np.rint(s["D"][k] * 1e4).astype(np.uint16), f"{c}/robot": s["robot"][k], f"{c}/t": s["t"][k],
                  f"{c}/ref": np.nan_to_num(ref).astype(np.float32), f"{c}/spread": np.nan_to_num(sp).astype(np.float32),
                  f"{c}/K": s["K"], f"{c}/T": s["T"], f"{c}/K_rgb": s["K_rgb"], f"{c}/T_rgb": s["T_rgb"],
                  f"{c}/rgb": cv2.imencode(".png", s["rgb"][4])[1], f"{c}/rgb_ref": cv2.imencode(".png", np.median(base[c]["rgb"], 0).astype(np.uint8))[1]})
        print(c, s["D"].shape, s["rgb"].shape, "ref", float((ref > 0).mean()), "spread mm", float(np.median(sp[ref > 0]) * 1e3))
    np.savez_compressed(a.out, **o)
    print("RESULT", json.dumps(dict(out=os.path.basename(a.out), mb=os.path.getsize(a.out) / 1e6)))


# ---------------------------------------------------------------------------------------------------------------- run
def rot(axis, deg):
    from scipy.spatial.transform import Rotation
    a = np.asarray(axis, float)
    return Rotation.from_rotvec(np.radians(deg) * a / np.linalg.norm(a)).as_matrix()


def about(R, c, shift=(0, 0, 0)):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, np.asarray(c) + shift - R @ c
    return T


def metres(T):
    T = np.array(T, float)
    T[:3, 3] /= 1000
    return T


class Case:
    def __init__(self, folder, mesh):
        from teleop_recon import calib_io
        self.name = os.path.basename(os.path.normpath(folder))
        z = self.z = np.load(os.path.join(folder, "views.npz"))
        self.scan = scan_file.load(os.path.join(folder, "scan", "scan.tscan"))
        rig = calib_io.load_rig(os.path.join(folder, "scan", "calib.json"), urdf=None, allow_failed=True)
        path = os.path.join(folder, "truth", "moves.json")
        self.moves = json.load(open(path)) if os.path.exists(path) else None
        self.truth = tr = tc.Truth(os.path.join(folder, "before" if self.moves else "truth"), rig)
        self.after = tc.Truth(os.path.join(folder, "truth"), rig) if self.moves else tr
        M, _ = tc.camera_move(rig, self.scan.manifest, tr)
        self.E = metres(inv(tr.L) @ M @ tr.L)                       # the scan's base_link to the true one
        self.toscan = lambda V: apply(inv(self.E), apply(metres(inv(tr.L)), V / 1000))
        self.camsT = {c: metres(inv(inv(tr.L) @ T)) for c, T in tr.cams.items()}
        with open(os.path.join(folder, "scan", "truth.json")) as f:
            self.match = {o["name"]: o for o in json.load(f)["objects"] if o.get("part")}
        self.scene, self.rgb, self.axes, self.points = Scene.of(self.scan), {}, {}, {}
        self.things = {o.name: o for o in tr.objects}
        share = [o["part"] for o in self.match.values()]
        self.joined = {n for n, o in self.match.items() if share.count(o["part"]) > 1 or "joined" in o["faults"]}
        self.true = {}
        for n, o in self.match.items():
            t = self.things[n]
            self.true[n] = self.toscan(t.V)
            if mesh == "true":
                p, F = self.scene.parts[self.scene.index(o["part"])], np.asarray(t.F)
                fn = np.cross(self.true[n][F[:, 1]] - self.true[n][F[:, 0]], self.true[n][F[:, 2]] - self.true[n][F[:, 0]])
                N = np.zeros_like(self.true[n])
                np.add.at(N, F.ravel(), np.repeat(fn, 3, 0))
                p.V, p.F, p.N = self.true[n], F, N / np.maximum(np.linalg.norm(N, axis=1, keepdims=True), 1e-12)
        self.cams = [c for c in ("left", "right") if f"{c}/depth" in z]
        for c in self.cams:
            self.rgb[c] = [cv2.imdecode(z[f"{c}/{k}"], cv2.IMREAD_COLOR) for k in ("rgb", "rgb_ref")]

    def surface(self, n):
        """Points all over the true thing as it was scanned (scan's frame)."""
        if n not in self.points:
            import open3d as o3d
            m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(self.true[n]), o3d.utility.Vector3iVector(np.asarray(self.things[n].F)))
            o3d.utility.random.seed(0)
            self.points[n] = np.random.default_rng(0).permutation(np.asarray(m.sample_points_uniformly(20000).points))
        return self.points[n]

    def axis(self, n):
        """The direction (scan's frame) round which any turn leaves the thing as it is, or None."""
        if n not in self.axes:
            V, F, P = self.true[n], np.asarray(self.things[n].F), self.surface(n)[:3000]
            rays = tc.rays_of([(V * 1000, F)])
            c, up = P.mean(0), inv(self.E)[:3, :3] @ (inv(self.truth.L)[:3, :3] @ [0, 0, 1.0])
            self.axes[n], far = None, np.linalg.norm(P - c, axis=1)
            if far.std() < 0.03 * far.mean():
                self.axes[n] = "ball"
                return "ball"
            for u in [up, *np.linalg.svd(P - c, full_matrices=False)[2]]:
                d = [np.percentile(tc.distance(rays, 1000 * apply(about(rot(u, g), c), P)), 95) for g in (17, 40, 95, 180)]
                if max(d) < 2:
                    self.axes[n] = u
                    break
        return self.axes[n]

    def views(self, k=0, depth=None, colour=None):
        z, out = self.z, []
        for c in self.cams:
            g = lambda n: z[f"{c}/{n}"]
            d = depth[c] if depth else g("depth")[k].astype(np.float32) / 1e4
            rgb = [colour[c] if colour else self.rgb[c][0], self.rgb[c][1]]
            out.append(View(c, float(g("t")[k]), g("K"), g("T"), d, g("robot")[k], g("ref"), g("spread"), rgb[0], rgb[1], g("K_rgb"), g("T_rgb")))
        return out

    def drawn(self, T, colour=False, things=None):
        """{camera: (depth, which thing)} of the true shapes, with the things of T ({name: movement in the true base, m}) moved."""
        from teleop_recon import raster
        tr, Vs, Fs, off, out = self.truth, [], [], 0, {}
        for t in things or tr.objects + tr.static:
            V = apply(metres(inv(tr.L)), t.V / 1000)
            Vs.append(apply(T[t.name], V) if t.name in T else V)
            Fs.append(np.asarray(t.F) + off)
            off += len(V)
        who = np.repeat(np.arange(len(Fs)), [len(F) for F in Fs])
        for c in self.cams:
            z = self.z
            K, size, M = (z[f"{c}/K_rgb"], self.rgb[c][0].shape[:2], self.colourT(c)) if colour else (z[f"{c}/K"], z[f"{c}/ref"].shape, self.camsT[c])
            d, tri, _ = raster.render(np.vstack(Vs), np.vstack(Fs), M, K, size[1], size[0])
            tri = tri[0].cpu().numpy()
            out[c] = d[0].cpu().numpy(), np.where(tri >= 0, who[tri], -1)
        return out

    def colourT(self, c):
        return self.z[f"{c}/T_rgb"] @ inv(self.z[f"{c}/T"]) @ self.camsT[c]

    def made(self, T, rng, k=0):
        """(depth, colour) with the true change drawn in: each spot of a thing measured as wrongly as it was before, and noise."""
        if not hasattr(self, "before"):
            self.before = self.drawn({}), self.drawn({}, True)
        after, D, C = self.drawn(T), {}, {}
        for colour, (new, old) in enumerate(((after, self.before[0]), (self.drawn(T, True), self.before[1]))):
            for c in self.cams:
                K, M = (self.z[f"{c}/K_rgb"], self.colourT(c)) if colour else (self.z[f"{c}/K"], self.camsT[c])
                (a, who), (b, was) = new[c], old[c]
                h, w = a.shape
                src = self.rgb[c][0].astype(np.float32) if colour else self.z[f"{c}/depth"][k].astype(np.float32)[..., None] / 1e4
                y, x = np.nonzero(np.abs(a - b) > 1e-3)
                z = a[y, x]
                X = apply(inv(M), np.stack([(x - K[0, 2]) / K[0, 0] * z, (y - K[1, 2]) / K[1, 1] * z, z], 1))
                for n, Tn in T.items():
                    m = who[y, x] == [o.name for o in self.truth.objects].index(n)
                    X[m] = apply(inv(Tn), X[m])
                Y = apply(M, X)
                u, v = np.rint(Y[:, 0] / Y[:, 2] * K[0, 0] + K[0, 2]).astype(int), np.rint(Y[:, 1] / Y[:, 2] * K[1, 1] + K[1, 2]).astype(int)
                ok = (u >= 0) & (u < w) & (v >= 0) & (v < h)
                u, v = u.clip(0, w - 1), v.clip(0, h - 1)
                value = src[v, u] if colour else src[v, u] - b[v, u][:, None]
                ok &= (np.abs(b[v, u] - Y[:, 2]) < 0.004) & (was[v, u] == who[y, x])
                ok &= True if colour else (src[v, u, 0] > 0) & (np.abs(value[:, 0]) < 0.025)
                for i in np.unique(who[y, x]):                      # what was hidden: like the rest of it
                    m = who[y, x] == i
                    all_ = (was == i) & ((np.abs(src[..., 0] - b) < 0.025) | bool(colour))
                    value[m & ~ok] = np.median(src[all_] if colour else (src[..., 0] - b)[all_][:, None], 0) if all_.sum() > 50 else 0
                if colour:
                    C[c] = self.rgb[c][0].copy()
                    C[c][y, x] = value.clip(0, 255)
                else:
                    n = cv2.GaussianBlur(rng.normal(0, 1, a.shape).astype(np.float32), (0, 0), 1.0) * 3.5 * 0.0007 + rng.normal(0, 0.0003, a.shape)
                    jump = cv2.dilate(a, np.ones((3, 3))) - cv2.erode(a, np.ones((3, 3))) > 0.03
                    D[c] = src[..., 0].copy()
                    D[c][y, x] = np.where(jump & (rng.random(a.shape) < 0.5), 0, a + n)[y, x] + value[:, 0] * ~jump[y, x]
        return D, C, {c: v[0] for c, v in after.items()}


def seen(case, n, T, depth):
    """The larger of the two cameras' shares of the thing's surface that is seen in its new place."""
    t = case.things[n]
    V = apply(T, apply(metres(inv(case.truth.L)), t.V / 1000))
    F = np.asarray(t.F)
    fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    a, mid, best = np.linalg.norm(fn, axis=1), V[F].mean(1), 0.0
    for c in case.cams:
        Tc, K = case.camsT[c], case.z[f"{c}/K"]
        X = apply(Tc, mid)
        u = np.rint(X[:, :2] / X[:, 2:] * [K[0, 0], K[1, 1]] + [K[0, 2], K[1, 2]]).astype(int)
        h, w = depth[c].shape
        ok = (u >= 0).all(1) & (u[:, 0] < w) & (u[:, 1] < h)
        u = np.clip(u, 0, [w - 1, h - 1])
        ok &= ~case.z[f"{c}/robot"][0][u[:, 1], u[:, 0]]
        s = ok & (((inv(Tc)[:3, 3] - mid) * fn).sum(1) > 0) & (np.abs(depth[c][u[:, 1], u[:, 0]] - X[:, 2]) < 0.006)
        best = max(best, float(a[s].sum() / a.sum()))
    return best


def judge(case, n, T, p):
    """(mm off at the middle, degrees off without what a round thing can't show, the same shape though?) T: in the scan's frame."""
    V = case.surface(n)
    c = V.mean(0)
    off = np.linalg.norm(apply(p, c[None])[0] - apply(T, c[None])[0]) * 1e3
    D = T[:3, :3].T @ p[:3, :3]
    ax = case.axis(n)
    if isinstance(ax, str):
        deg = 0.0
    elif ax is not None:
        deg = np.degrees(np.arccos(np.clip(ax @ D @ ax, -1, 1)))
    else:
        deg = np.degrees(np.arccos(np.clip((np.trace(D) - 1) / 2, -1, 1)))
    from scipy.spatial import cKDTree
    A, B = apply(p, V[:2000]), apply(T, V)
    return off, deg, float(np.quantile(cKDTree(B).query(A)[0], 0.9) * 1e3)


def at_truth(fit, T):
    """The fit's own figures when it starts from the true place: is it a miss of the search, or of the choice?"""
    from teleop_recon.live.place import _t
    R, t = _t(T[:3, :3])[None], _t(T[:3, :3] @ fit.s.c + T[:3, 3])[None]
    b = fit.level(R)
    out = []
    for lims in ((), (0.012, 0.01, 0.008, 0.008, 0.006, 0.006)):
        if lims:
            R, t, b, *_ = fit.refine(R, t, b, 1500, 2048, lims, exact=True)
        v = fit.score(R, t, b, 1500, 2048, full=True, exact=True)
        v["print"] = fit.print_off(R, t, b)[0]
        P = np.eye(4)
        P[:3, :3] = R[0].cpu().numpy()
        P[:3, 3] = t[0].cpu().numpy() - P[:3, :3] @ fit.s.c
        out.append({k: round(float(x[0]), 3) for k, x in v.items()} | dict(b=str(np.round(1e3 * b[0].cpu().numpy(), 1)), moved=round(float(1e3 * np.linalg.norm(t[0].cpu().numpy() - T[:3, :3] @ fit.s.c - T[:3, 3])), 1)))
    return out


def changes(case, n, rng, count):
    """Made changes of a thing that nothing stands on: {kind: [movement in the true base, m]}. It ends on the table."""
    from teleop_recon.live.place import _down, _rests
    V = apply(metres(inv(case.truth.L)), case.things[n].V / 1000)
    up = inv(case.truth.L)[:3, :3] @ [0, 0, 1.0]
    others = [apply(metres(inv(case.truth.L)), o.V / 1000) for o in case.truth.objects if o.name != n]
    c, z0, out = (V.min(0) + V.max(0)) / 2, min(float((W @ up).min()) for W in others + [V]), {}
    if any(((W.min(0) < V.max(0)) & (W.max(0) > V.min(0)))[:2].all() and (W @ up).min() > (V @ up).max() - 0.01 for W in others):
        return out
    stand = _rests(V - c)
    for kind in ("slide", "turn", "both", "face"):
        for _ in range(count):
            for _ in range(60):
                a, r = rng.uniform(0, 2 * np.pi), 0 if kind == "turn" else rng.uniform(0.03, 0.2)
                R = rot(up, 0 if kind == "slide" else rng.uniform(20, 340))
                if kind == "face":
                    d = [x for x in _down(stand, up) if x[2] @ np.eye(3)[2] < 0.94]
                    if not d:
                        break
                    R = R @ d[rng.integers(len(d))]
                T = about(R, c, (r * np.cos(a), r * np.sin(a), 0))
                X = apply(T, V)
                T[:3, 3] += up * (z0 - (X @ up).min())
                X = apply(T, V)
                clear = all(((X.min(0) > W.max(0) + 0.01) | (X.max(0) < W.min(0) - 0.01))[:2].any() for W in others)
                tab = apply(metres(inv(case.truth.L)), case.truth.outline / 1000)
                if clear and (X[:, :2] > tab[:, :2].min(0) + 0.02).all() and (X[:, :2] < tab[:, :2].max(0) - 0.02).all():
                    out.setdefault(kind, []).append(T)
                    break
    return out


def run(a):
    import torch
    from teleop_recon.live.place import Finder
    rows, prep, pics = [], [], []

    def clock(f, *x, **k):
        if torch.cuda.is_available():
            torch.cuda.synchronize()
        t = time.perf_counter()
        r = f(*x, **k)
        if torch.cuda.is_available():
            torch.cuda.synchronize()
        return r, (time.perf_counter() - t) * 1e3
    for folder in a.case:
        case = Case(folder, a.mesh)
        rng, rs, E = np.random.default_rng(1), np.random.default_rng(2), case.E
        finder = Finder(case.scene)
        prep.append(clock(finder.prepare, case.views())[1])
        todo = []                                                    # (views, true depth, {thing: (kind, T true or None)})
        if case.moves is None:
            for n in case.match:
                for kind, Ts in changes(case, n, rng, a.made).items():
                    for T in Ts:
                        d, rgb, after = case.made({n: T}, rng)
                        todo.append((case.views(0, d, rgb), after, {n: (kind, T)}))
        else:
            todo.append((case.views(a.frame), *moved_things(case)))
        for views, after, what in todo:
            away = {case.match[n]["part"] for n in what if n in case.match}
            case.scene.away = away
            pics.append(clock(finder._pictures, views, case.scene.index(sorted(away)[0]))[1] if away else 0)
            ids = [case.scene.index(x) for x in sorted(away)]
            starts = guesses(case, what, a.start, rs)
            if len(ids) > 1 and not a.alone:
                (found, lasts), all_ms = clock(finder.place_all, ids, views, starts)
            for n, (kind, T) in what.items():
                if n not in case.match:
                    rows.append(dict(table=case.name, thing=n, kind=kind, got="no part"))
                    continue
                i = case.scene.index(case.match[n]["part"])
                if len(ids) > 1 and not a.alone:
                    (p, why), finder.last, ms = found[i], lasts[i], all_ms / len(ids)
                else:
                    (p, why), ms = clock(finder.place, i, views, starts.get(i))
                r = dict(table=case.name, thing=n, cls=case.things[n].e.get("class"), kind=kind, joined=n in case.joined, good_part=bool(case.match[n].get("right")), ms=ms, why=why,
                         last={k: (v if isinstance(v, str) else round(float(v), 4)) for k, v in finder.last.items() if isinstance(v, (str, float))})
                Tl = finder.last.get("T")
                if T is not None:
                    Ts = inv(E) @ T @ E
                    r["seen"] = seen(case, n, T, after)
                    if Tl is not None:
                        told = [judge(case, n, Ts, M) for M in [Tl, *finder.last["others"]]]
                        (r["mm"], r["deg"], r["shape"]), r["others"] = told[0], told[1:]
                        r["best"] = min(told, key=lambda x: (verdict(x) != "right", x[0] + x[1]))
                        r["got"], r["got_any"] = verdict(told[0]), verdict(r["best"])
                    if a.v and r.get("got") in ("wrong", None) and Tl is not None and finder.last.get("fit"):
                        r["truth"] = at_truth(finder.last["fit"], Ts)
                if p is None:
                    r["was"], r["got"], r["got_any"] = r.get("got"), "refused", "refused"
                else:
                    r["got"], r["got_any"] = r.get("got", "wrong"), r.get("got_any", "wrong")                  # it is gone, but was found
                    r["e_mm"], r["e_deg"], r["free"] = p.error_mm, p.error_deg, p.free_axis is not None
                rows.append(r)
    tell(rows, prep, pics, a)


def verdict(x):
    mm, deg, shape = x
    return "right" if mm < 10 and deg < 5 else "end" if mm < 10 and shape < 6 else "wrong"


def guesses(case, what, kind, rng):
    """{part index: where a simulation would say it went}"""
    out, T = {}, {case.scene.index(case.match[n]["part"]): inv(case.E) @ T @ case.E for n, (_, T) in what.items() if n in case.match and T is not None}
    mid = {j: apply(T.get(j, np.eye(4)), case.scene.parts[j].V).mean(0) for j in case.scene.objects}
    for i, Ti in T.items() if kind != "none" else ():
        out[i] = sim_guess.guess(kind, rng, Ti, case.scene.parts[i].V, [m for j, m in mid.items() if j != i])
    return out


def moved_things(case):
    """(the true depth after the moves, {thing: (what happened, movement in the true base, None = taken away)}) of moves.json."""
    what = {m["name"]: (m["what"], None if m["T"] is None else np.array(m["T"])) for m in case.moves["things"] if m["what"] not in ("still", "new")}
    return {c: v[0] for c, v in case.drawn({}, things=case.after.objects + case.after.static).items()}, what


def tell(rows, prep, pics, a):
    q = lambda x, f: float(np.quantile(x, f)) if len(x) else float("nan")
    if a.v:
        for r in rows:
            print(f"{r['table']:12} {r['thing']:14} {r['kind']:7} {r['got']:8} was {r.get('was')} {r.get('mm', -1):6.1f} mm {r.get('deg', -1):6.1f} deg shape {r.get('shape', -1):5.1f}"
                  f" seen {r.get('seen', -1):.2f} err {r.get('e_mm', -1):.1f}/{r.get('e_deg', -1):.1f} {r.get('ms', 0):.0f} ms {r.get('why')} others {[tuple(round(y, 1) for y in x) for x in r.get('others', [])]} {r.get('last')}{' JOINED' if r.get('joined') else ''}")
            for x in r.get("truth", []):
                print("      at the truth:", x)
    ok = [r for r in rows if not r.get("joined")]
    for title, some in (("all", ok), ("a Femto sees a quarter", [r for r in ok if r.get("seen", 0) >= 0.25])):
        print(f"--- {title}")
        for kind in sorted({r["kind"] for r in some}) + ["(all)"]:
            x = [r for r in some if kind in (r["kind"], "(all)")]
            g = [r for r in x if r["got"] == "right"]
            n = {k: sum(r["got"] == k for r in x) for k in ("right", "end", "wrong", "refused", "no part")}
            print(f"{kind:9} n {len(x):3}  right {n['right']:3} other end {n['end']:2} wrong {n['wrong']:3} refused {n['refused']:3} no part {n['no part']:2}"
                  f"  mm {q([r['mm'] for r in g], .5):5.2f} / {q([r['mm'] for r in g], .9):5.2f}  deg {q([r['deg'] for r in g], .5):5.2f} / {q([r['deg'] for r in g], .9):5.2f}")
        n = {k: sum(r.get("got_any", r["got"]) == k for r in some) for k in ("right", "end", "wrong", "refused")}
        print(f"with others          right {n['right']:3} other end {n['end']:2} wrong {n['wrong']:3} refused {n['refused']:3}")
    f = [r for r in ok if "e_mm" in r and "best" in r]
    share = {s: [np.mean([r["best"][k] <= s * r[e] for r in f]) if f else float("nan") for k, e in enumerate(("e_mm", "e_deg"))] for s in (1, 2)}
    print("accepted over 10 mm off and claiming less than half:", [(r["table"], r["thing"], r["kind"], round(r["best"][0], 1), round(r["e_mm"], 1)) for r in f if r["best"][0] > 10 and r["e_mm"] < r["best"][0] / 2])
    print("found: true error within one sigma (mm, deg)", np.round(share[1], 2), "two", np.round(share[2], 2))
    ms = [r["ms"] for r in rows if "ms" in r]
    print(f"ms: once per scan {q(prep, .5):.0f}, pictures {q(pics, .5):.0f} / {q(pics, 1):.0f}, search {q(ms, .5):.0f} / {q(ms, 1):.0f}")
    if a.json:
        with open(a.json, "w") as fh:
            json.dump(rows, fh, default=float)
    print("RESULT", json.dumps(dict(n=len(rows))))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    s = p.add_subparsers(dest="cmd", required=True)
    g = s.add_parser("gather")
    g.add_argument("scene")
    g.add_argument("scan")
    g.add_argument("out")
    g.add_argument("--base")
    r = s.add_parser("run")
    r.add_argument("case", nargs="+")
    r.add_argument("--made", type=int, default=2)
    r.add_argument("--mesh", choices=("scan", "true"), default="scan")
    r.add_argument("--frame", type=int, default=0)
    r.add_argument("--alone", action="store_true", help="each thing by itself, also where several left")
    r.add_argument("--start", choices=("none", *sim_guess.KINDS), default="none")
    r.add_argument("--json")
    r.add_argument("-v", action="store_true")
    a = p.parse_args()
    dict(gather=gather, run=run)[a.cmd](a)


if __name__ == "__main__":
    main()
