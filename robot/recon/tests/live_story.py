"""A made-up minute of the live scan, for whoever reads its report before there is one: a finished scan's things are hidden, moved,
slid, taken away and laid down, a new one comes, by a script and not by pictures; with the exact truth beside it.

    python tests/live_story.py <scan.tscan> <another scan.tscan> <part of it that comes as new> <out folder> [story.json]

story.json: which part does what (STORY below is for the simulated table practice-66). Every place is searched and checked: the mesh
stands on the scanned support and touches nothing, or the script ends without a file.
"""
import json
import math
import os
import shutil
import sys

import numpy as np
from scipy.interpolate import LinearNDInterpolator
from scipy.spatial import ConvexHull, cKDTree

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from teleop_recon import scan_file                                       # noqa: E402
from teleop_recon.live import report as rp                               # noqa: E402
from teleop_recon.live.view import Place, Scene                          # noqa: E402

STORY = dict(moves="pink_flat_box", hidden=["teal_block", "teal_flat_box"], slides="teal_block", taken="green_box", lies="black_box",
             round="teal_box")
JOINTS = [(1, 0.025), (2, 1.591), (3, -1.405), (4, -2.068), (5, 0.101), (10, 0.5)]       # parked: the arm stands still in this story
T0, RATE, SECONDS = 5123 * 10 ** 9, 5.0, 60.0                             # ns, the robot's monotonic clock
GAP_M = 0.006                                                            # least distance from everything else


def rot(axis, deg):
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(math.radians(deg)) * K + (1 - math.cos(math.radians(deg))) * K @ K


def about(R, c, shift=(0, 0, 0)):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, c - R @ c + np.asarray(shift, float)
    return T


def at(T, X):
    return X @ T[:3, :3].T + T[:3, 3]


def surface(V, F, n, rng):
    A = V[F]
    a = np.linalg.norm(np.cross(A[:, 1] - A[:, 0], A[:, 2] - A[:, 0]), axis=1)
    k, r, s = rng.choice(len(F), n, p=a / a.sum()), np.sqrt(rng.random(n))[:, None], rng.random(n)[:, None]
    return (1 - r) * A[k, 0] + r * (1 - s) * A[k, 1] + r * s * A[k, 2]


class Table:
    """The support's height, and which places are free."""

    def __init__(self, scene, rng):
        self.scene, self.rng = scene, rng
        S = scene.parts[scene.index("support")].V
        S = S[np.unique(np.round(S[:, :2], 4), axis=0, return_index=True)[1]]
        self.height = LinearNDInterpolator(S[:, :2], S[:, 2])
        self.up = np.linalg.lstsq(np.c_[S[:, :2], np.ones(len(S))], S[:, 2], rcond=None)[0]
        self.up = np.array([-self.up[0], -self.up[1], 1.0]) / np.linalg.norm([self.up[0], self.up[1], 1])
        self.X = {p.name: surface(p.V, p.F, 20000, rng) for p in scene.parts if p.kind not in ("support", "support_extension", "floor", "backdrop")}

    def stand(self, X, T):
        """T with the points X let down until they touch the support (None: beyond its edge)."""
        Y = at(T, X)
        g = Y[:, 2] - self.height(Y[:, :2])
        if not np.isfinite(g).all():
            return None
        return about(np.eye(3), np.zeros(3), (0, 0, -np.percentile(g, 0.1))) @ T

    def find(self, X, turn, others, near=None, tries=500):
        """A place for the points X, turned by turn (3, 3): on the support, GAP_M from all others seen from above; near: metres it
        moves by. The one with the most room."""
        c, best, tree = X.mean(0), (GAP_M, None), cKDTree(np.vstack([o[::7, :2] for o in others]))
        for _ in range(tries):
            if near is not None:
                a = self.rng.uniform(0, 2 * math.pi)
                d = np.array([math.cos(a), math.sin(a), 0]) * near
            else:
                d = np.array([*self.rng.uniform([0.02, -0.25], [0.66, 0.42]), 0]) - [c[0], c[1], 0]
            T = self.stand(X[::40], about(turn, c, d))
            if T is not None:
                g = float(tree.query(at(T, X[::20])[:, :2])[0].min())
                if g > best[0] and np.isfinite(self.height(at(T, X)[:, :2])).all():
                    best = (g, self.stand(X, T))
        if best[1] is None:
            raise SystemExit("no free place found")
        return best[1]


def flat_on(X, turn, up):
    """turn, corrected so that the side of the points X it turns down lies flat (their hull's faces within 12 deg of it)."""
    h = ConvexHull(X)
    n = h.equations[:, :3] @ turn.T
    k = n @ up < -math.cos(math.radians(12))
    A = X[h.simplices[k]]
    d = (n[k] * np.linalg.norm(np.cross(A[:, 1] - A[:, 0], A[:, 2] - A[:, 0]), axis=1)[:, None]).sum(0)
    d /= np.linalg.norm(d)
    a = np.cross(d, -up)
    return (rot(a, math.degrees(math.asin(np.linalg.norm(a)))) if np.linalg.norm(a) > 1e-9 else np.eye(3)) @ turn


def noisy(rng, bias, T, c, mm, deg):
    """T as the scan would say it: off by an error of its own, most of it the same from report to report."""
    e = 0.8 * bias + 0.6 * rng.normal(size=6)
    return about(rot(e[3:], deg / math.sqrt(3) * np.linalg.norm(e[3:])), at(T, c[None])[0], e[:3] * mm / 1000 / math.sqrt(3)) @ T


def between(A, B, s, c, lift):
    """On the way from A to B, share s, lifted."""
    from scipy.spatial.transform import Rotation
    v = Rotation.from_matrix(B[:3, :3] @ A[:3, :3].T).as_rotvec()
    a, b = at(A, c[None])[0], at(B, c[None])[0]
    M = about(Rotation.from_rotvec(s * v).as_matrix(), a, s * (b - a) + [0, 0, lift * math.sin(math.pi * s)])
    return M @ A


def main(argv):
    src, other, part, out = argv[:4]
    story = json.load(open(argv[4])) if len(argv) > 4 else STORY
    rng = np.random.default_rng(66)
    os.makedirs(out, exist_ok=True)
    shutil.copyfile(src, os.path.join(out, "scan.tscan"))
    scene = Scene.of(scan_file.load(src))
    table = Table(scene, rng)
    names = [scene.parts[i].name for i in scene.objects]
    X = table.X
    mid = {n: (X[n].min(0) + X[n].max(0)) / 2 for n in X}

    # the places, one after the other, each against everything that stands there then (and stood there before)
    def rest(*without):
        return [table.X[k] for k in table.X if k not in without] + placed
    placed, goal = [], {}
    m = story["moves"]
    goal[m] = table.find(X[m], rot(table.up, 35), rest(m), near=0.120)
    placed.append(at(goal[m], X[m]))
    s = story["slides"]
    goal[s] = table.find(X[s], rot(table.up, 3), rest(s), near=0.025)
    placed.append(at(goal[s], X[s]))
    r = story["round"]
    goal[r] = table.find(X[r], rot(table.up, 70), rest(r), near=0.070)
    placed.append(at(goal[r], X[r]))
    lie = story["lies"]
    goal[lie] = table.find(X[lie], rot(table.up, 25) @ flat_on(X[lie], rot([1, 0, 0], 90), table.up), rest(lie))
    placed.append(at(goal[lie], X[lie]))
    dec = next(p for p in scan_file.load(other).parts if p.name == part)
    man = scan_file.load(other).manifest
    Vn, Fn = np.asarray(dec.positions, float).reshape(-1, 3), np.asarray(dec.indices, int).reshape(-1, 3)
    Xn = surface(Vn, Fn, 20000, rng)
    Tn = table.find(Xn, rot(table.up, 50), rest())

    checks = {}
    for n, T, P in [(n, goal[n], X[n]) for n in goal] + [("new " + part, Tn, Xn)]:
        Y = at(T, P)
        g = Y[:, 2] - table.height(Y[:, :2])
        others = [X[k] for k in X if k not in (n, story["taken"])] + [at(goal[k], X[k]) for k in goal if k != n] + ([at(Tn, Xn)] if n in goal else [])
        g0 = P[:, 2] - table.height(P[:, :2]) if n in goal else np.zeros(1)
        checks[n] = dict(lowest_mm=round(1e3 * float(g.min()), 2), touching_share=round(float((g < 0.004).mean()), 3),
                         lowest_as_scanned_mm=round(1e3 * float(np.nanmin(g0)), 2),
                         nearest_other_mm=round(1e3 * min(float(cKDTree(o).query(Y)[0].min()) for o in others), 1),
                         moved_mm=round(1e3 * float(np.linalg.norm(at(T, P.mean(0)[None])[0] - P.mean(0))), 1),
                         turned_deg=round(math.degrees(math.acos(np.clip((np.trace(T[:3, :3]) - 1) / 2, -1, 1))), 1))
        print(n, checks[n])
        if checks[n]["lowest_mm"] < -3 or checks[n]["touching_share"] < 0.01 or checks[n]["nearest_other_mm"] < 1e3 * GAP_M * 0.9:
            raise SystemExit(f"{n}: does not stand free on the support")

    # the finished part of the new thing, where the scan has fitted it; the truth is a little off it
    eps = noisy(rng, rng.normal(size=6), np.eye(4), at(Tn, Vn).mean(0), 1.5, 0.8)
    built = eps @ Tn
    q = scan_file.Part(**{k: getattr(dec, k) for k in ("label", "tag", "optional", "unlit", "max_mip_levels", "texel_completed_share",
                                                       "uvs", "classes", "indices", "texture_png", "class_texture_png")},
                       name="new_1", positions=at(built, Vn).ravel(), normals=(np.asarray(dec.normals, float).reshape(-1, 3) @ built[:3, :3].T).ravel())
    sc = scan_file.load(src)
    file = os.path.join(out, "new-1.tscan")
    scan_file.save(file, scan_file.Scan(scan_id=sc.scan_id + "-new-1", built_utc_ms=sc.built_utc_ms, captured_utc_ms=sc.captured_utc_ms,
                                        joints=sc.joints, parts=[q], environment=sc.environment, manifest={"part_meta": {"new_1": man["part_meta"][part]}}))
    top = at(Tn, Xn)
    top = top[rng.permutation(np.flatnonzero(top[:, 2] > np.percentile(top[:, 2], 35)))[:400]]

    # time table (s): what happens in truth, and what the live scan says of it
    truth = {m: (5.6, 7.6, goal[m], "moved behind the arm", 0.06), s: (12.0, 12.6, goal[s], "slid", 0.0), r: (18.0, 19.0, goal[r], "moved", 0.05),
             lie: (24.0, 25.5, goal[lie], "laid on its side", 0.08), story["taken"]: (32.0, 33.0, None, "taken away", 0.0)}
    hidden = {n: [(5.0, 8.0)] for n in [m] + story["hidden"]}
    for n in (r, lie, story["taken"]):
        hidden.setdefault(n, []).append((truth[n][0] - 0.2, truth[n][1] + 0.3))
    unsure = {n: [(b, b + 0.6)] for n, b in ((m, 8.0), (s, 12.1), (r, 19.3), (lie, 25.8), (story["taken"], 33.3))}
    unsure[s] = [(12.1, 13.0)]
    new_from, new_true = 40.7, 40.0
    size = {m: (1.6, 0.9), s: (2.4, 2.1), r: (1.8, 0.7), lie: (2.0, 1.2)}
    bias, seen = {n: rng.normal(size=6) for n in names}, {n: rng.uniform(0.22, 0.45) for n in names}
    axis = {}
    if r:                                       # its own axis: the up of a turned body, through its middle
        axis[r] = (at(goal[r], mid[r][None])[0], goal[r][:3, :3] @ table.up)
    live = rp.Writer(os.path.join(out, "live.jsonl"), rp.scan_sha256(src), names)
    tf = open(os.path.join(out, "live-truth.jsonl"), "w", encoding="utf-8")
    missing = {61, 62, 118, 187, 188, 189, 244}
    sha_built = rp.scan_sha256(file)
    for k in range(int(SECONDS * RATE)):
        if k in missing:
            continue
        t = k / RATE + rng.uniform(-0.004, 0.004) + 0.01
        pic = {"left": int(T0 + t * 1e9), "right": int(T0 + (t - 0.033) * 1e9)}
        if k in (90, 91, 200):
            pic["right"] = None
        out_t = max(x for x in pic.values() if x) + int(rng.uniform(0.100, 0.300) * 1e9)
        things, tt = [], []
        for n in names:
            on = lambda spans: any(a <= t < b for a, b in spans.get(n, ()))
            T, st, what = np.eye(4), "there", ""
            if n in truth and t >= truth[n][0]:
                a, b, G, what, lift = truth[n]
                st = "moved" if G is not None or t < b else "gone"
                T = None if G is None else G if t >= b else between(np.eye(4), G, (t - a) / (b - a), mid[n], lift)
            tt.append(dict(part=n, state=st, pose=None if T is None else np.round(T, 9).tolist(), what=what))
            sees = float(np.clip(seen[n] + rng.normal(0, 0.01), 0, 1))
            way = n in truth and truth[n][0] <= t < truth[n][1] + 1 / RATE    # seen to change until the pair after it came to rest
            if on(hidden):
                things.append(rp.Thing(n, rp.HIDDEN, seen=0.05 * sees, moving=way))
            elif on(unsure):
                things.append(rp.Thing(n, rp.UNSURE, seen=0.5 * sees, moving=way))
            elif st == "gone":
                things.append(rp.Thing(n, rp.GONE))
            elif st == "moved":
                mm, deg = size[n]
                N = noisy(rng, bias[n], T, mid[n], mm, deg)
                ax = None
                if n in axis:                   # its turn round the axis is anybody's guess: 0 here, the truth has 70
                    c = at(N, mid[n][None])[0]
                    N = about(rot(axis[n][1], -70), c) @ N
                    ax = (c, N[:3, :3] @ table.up)
                things.append(rp.Thing(n, rp.MOVED, sees, Place(N, mm, deg, ax), moving=way))
            else:
                things.append(rp.Thing(n, rp.THERE, sees, error_mm=1.5, error_deg=1.0))
        new = []
        if t >= new_from:
            P = top + rng.normal(0, 0.0015, top.shape)
            foot = np.c_[P[:, :2], table.height(P[:, :2])]
            new = [rp.new_thing(1, P, rp.convex(np.vstack([P, foot])), (os.path.basename(file), sha_built) if t >= new_from + 8 else None)]
        d = live(pic, out_t, things, new, JOINTS)
        tf.write(json.dumps(dict(n=d["n"], picture_time=d["picture_time"], things=tt,
                                 new=[dict(name=f"{part} of the other scan", T=np.round(Tn @ np.linalg.inv(built), 9).tolist())] if t >= new_true else [])) + "\n")
    live.close(), tf.close()
    with open(os.path.join(out, "story.json"), "w") as f:
        json.dump(dict(story=story, checks=checks, hidden_s=hidden, truth_s={n: v[:2] + (v[3],) for n, v in truth.items()}, new_s=[new_true, new_from, new_from + 8],
                       note="truth new[].T moves the mesh of new-1.tscan, as the file has it, to where the thing truly stands"), f, indent=1)
    print(len(rp.read(os.path.join(out, "live.jsonl"), names)), "reports read back and checked")


if __name__ == "__main__":
    main(sys.argv[1:])
