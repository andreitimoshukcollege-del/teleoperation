"""truthcheck: a finished scan against the exact truth of a simulated scene, in millimetres and object by object. A
checking tool: the build never imports it. The figures are defined in docs/metrics.md section 12.

    python -m teleop_recon.truthcheck SCAN.tscan --truth TRUTH_DIR [--calib CALIB.json] [--json F] [--sheet F.jpg]
    python -m teleop_recon.truthcheck --table RESULTS ... [--against RESULTS ...]

TRUTH_DIR holds truth.json, objects/*.npz and static/*.npz; surface.npz (what each camera saw) and frames.npz (where
the arm's camera was) are used if they are there. CALIB is what the scan was built with (calib.json beside it).
Exit code 0 whatever the score, 2 when something cannot be read. RESULTS: files written by --json, or folders of them.

Inside, everything is in mm in the level frame: the robot's base frame, turned upright on the true table, whose top is
z = 0. The scan is brought there by the common move, which comes from the camera poses alone."""
import argparse
import json
import os
import sys
import zipfile
from pathlib import Path

import cv2
import numpy as np
import open3d as o3d
from scipy.optimize import linear_sum_assignment
from scipy.spatial import ConvexHull, QhullError, cKDTree
from scipy.spatial.transform import Rotation

from . import calib_io, meshcheck as mc, scan_file
from .geom import apply, inv

# ---- when an object is right (docs/metrics.md section 12: a changed limit makes old and new figures incomparable)
EDGE_MM, EDGE_SHARE = 3.0, 0.02     # each edge of the tightest box: this much, or this share of the edge if that is more
MIDDLE_MM = 10.0                    # the middle of the box, after the common move
YAW_DEG = 5.0                       # the yaw, where the shape has a direction
NEAR_MM, NEAR_UNSEEN_MM = 5.0, 10.0  # surface to surface; the second on sides that no camera saw
NEAR_SHARE = 0.95                   # this share of each surface has to be that near
# ---- which part is which object
HOLD_MM = 10.0                      # a part holds a point of an object that is nearer than this to it ...
HOLD_REST = 0.5                     # ... and nearer than this share of the way to the thing the part really is
OWN_SHARE = 0.5                     # a part that holds this much of an object's seen surface has the object
PIECE_SHARE = 0.15                  # another part with this much of it that the best part lacks: the object is in pieces
# ---- false things
FALSE_NEAR_MM = 20.0                # an object part with most of its surface further than this from every true object
STATIC_FAR_MM = 50.0                # static surface further than this from every true surface
STATIC_NEAR_MM = 20.0               # the scan has a point of the table or of a static thing when it is this near
REACH = np.array([[-100.0, 700.0], [-500.0, 500.0], [-50.0, 500.0]])   # x, y, height over the table
# ---- the table's outline
SIDE_MM = 3.0                       # a side is right when every seen place of it is this near to the true edge
SIDE_LEAST_MM = 300.0               # a side counts with at least this much of it seen
OUTLINE_REACH = np.array([[-100.0, 700.0], [-550.0, 550.0]])
NOTHING = "nothing"
SAID = ("found", "measured", "not_seen", NOTHING)   # what the scan says of its own border there
PLACE_MM, CORNER_MM = 5.0, 10.0     # a place every so far along a side; none this near to a corner
LOOK_IN_MM, LOOK_OUT_MM = 60.0, 150.0   # how far from the true edge a place's error is looked for
CRACK_MM, APART_MM = 1.0, 2.0       # a wider gap ends the table at a place; a gap this wide parts two pieces
FLAT_MM = 15.0                      # a face of the scan's table lies on the plane when all of it is this near
INSIDE_MM, OVER_MM, BORDER_PX = 3.0, 1.0, 3     # the point a camera has to see: inside the edge, over the table; and the picture's border
CELL_MM = 0.5                       # areas, pieces and holes are counted in squares of this size, by their middles
# ---- what a camera sees, when surface.npz does not say it
GRAZE = np.sin(np.radians(10))
ARM_FRAMES, ARM_RANGE_MM = 40, (200.0, 1200.0)
# ---- the names inside truth/frames.npz and truth/surface.npz
ARM_POSES = "front_depth_T_base_cam"
SURFACE_P, SURFACE_SEEN = "{}/P", "{}/seen"
LEFT, RIGHT, ARM = 1, 2, 4

FEMTO, ONLY_ARM, UNSEEN, FOOT = range(4)
CLASSES = ("femto", "only_arm", "unseen", "foot")
FAULTS = ("missing", "joined", "pieces", "size", "surface", "place", "yaw")
APART = ("camera", "rig", "floor", "backdrop")      # kinds that are never judged
Z = np.array([0.0, 0.0, 1.0])
FORMAT = "teleop-truthcheck"


class Unreadable(Exception):
    pass


# ----------------------------------------------------------------------------------------------------------- the inputs
def distance(rays, P):
    if rays is None or not len(P):
        return np.full(len(P), np.inf)
    return rays.compute_distance(o3d.core.Tensor(np.asarray(P, np.float32))).numpy()


def rays_of(meshes):
    return mc.ray_scene(meshes) if meshes else None


def moved(T, V):
    """Metres in the base frame to mm in the frame T leads to."""
    return apply(T, 1000.0 * np.asarray(V, float))


def in_mm(T):
    T = np.array(T, float).reshape(4, 4)
    T[:3, 3] *= 1000.0
    return T


class Thing:
    """A true object or static thing: its mesh, samples of its surface and, for each, who saw it."""

    def __init__(self, entry, folder, L):
        self.e, self.name = entry, entry["name"]
        with np.load(os.path.join(folder, entry["mesh"])) as z:
            self.V, self.F = moved(L, z["V"]), np.asarray(z["F"], int)
        a, b, c = (self.V[self.F[:, k]] for k in range(3))
        if (a * np.cross(b, c)).sum() < 0:              # wound inside out
            self.F = self.F[:, ::-1]
        self.rays = rays_of([(self.V, self.F)])
        self.P = self.N = self.seen = None

    def look(self, surface, L, eyes, world):
        if surface is not None and SURFACE_P.format(self.name) in surface:
            self.P, self.seen = moved(L, surface[SURFACE_P.format(self.name)]), surface[SURFACE_SEEN.format(self.name)].astype(int)
            hit = self.rays.compute_closest_points(o3d.core.Tensor(self.P.astype(np.float32)))
            self.N = hit["primitive_normals"].numpy().astype(float)
        else:
            self.P, self.N = mc.sample(self.V, self.F, mc.SAMPLES)
            self.seen = seen_by_rays(self.P, self.N, eyes, world)

    def prepare(self):
        """What only an object needs: the classes of its samples, its box, and the turns that leave it as it is."""
        self.cls = np.where(self.seen & (LEFT | RIGHT), FEMTO, np.where(self.seen & ARM, ONLY_ARM, UNSEEN))
        self.cls[self.P[:, 2] < self.V[:, 2].min() + mc.FOOT_MM] = FOOT
        s = self.cls <= ONLY_ARM
        # what has to be there: the seen surface; of a thing that nobody really saw, all of it
        self.basis = np.flatnonzero(s if s.mean() > 0.03 else self.cls != FOOT)
        if not len(self.basis):
            self.basis = np.arange(len(self.P))
        self.side_tree = cKDTree(np.hstack([self.P, mc.NORMAL_MM * self.N]))
        self.box = Box(self.V)
        self.period = self._period()

    def _period(self):
        """Degrees after which a turn about the vertical leaves the shape as it is: 360 never, 0 any turn."""
        P = self.P[::max(1, len(self.P) // 2000)]
        c = np.r_[self.P[:, :2].mean(0), 0]
        lim = np.clip(0.05 * np.linalg.norm((self.P - c)[:, :2], axis=1).max(), 0.5, 2.0)

        def same(deg):
            return np.percentile(distance(self.rays, apply(turn(deg, c), P)), 95) < lim
        if all(same(a) for a in (7.5, 15, 30, 45, 60, 75, 90, 135, 180)):
            return 0.0
        return next((360.0 / n for n in (8, 6, 5, 4, 3, 2) if same(360.0 / n)), 360.0)


def turn(deg, at):
    T = np.eye(4)
    T[:3, :3] = Rotation.from_rotvec(np.radians(deg) * Z).as_matrix()
    T[:3, 3] = at - T[:3, :3] @ at
    return T


def seen_by_rays(P, N, eyes, world):
    """For each surface point the cameras with a free line to it. The robot is not in the way here."""
    seen = np.zeros(len(P), int)
    for bit, T, cam, near, far in eyes:
        to = T[:3, 3] - P
        dist = np.linalg.norm(to, axis=1)
        to = to / dist[:, None]
        ok = (dist > near) & (dist < far) & ((to * N).sum(1) > GRAZE)
        if cam is not None:
            C = apply(inv(T), P)
            ok &= C[:, 2] > 0.4 * dist                  # past 66 degrees the lens model says nothing
            k = np.flatnonzero(ok)
            if len(k):
                uv = cv2.projectPoints(C[k], np.zeros(3), np.zeros(3), cam.K, cam.dist)[0][:, 0]
                ok[k] = (uv >= 0).all(1) & (uv < [cam.w, cam.h]).all(1)
        k = np.flatnonzero(ok & (seen & bit == 0))
        if len(k):
            t = world.cast_rays(o3d.core.Tensor(np.hstack([P[k] + 0.3 * N[k], to[k]]).astype(np.float32)))["t_hit"].numpy()
            seen[k[t > dist[k] - 1]] |= bit
    return seen


class Truth:
    def __init__(self, folder, rig):
        with open(os.path.join(folder, "truth.json")) as f:
            self.d = d = json.load(f)
        if d.get("format") != "teleop-scan-truth":
            raise Unreadable(f"{folder}: not a teleop-scan-truth (format {d.get('format')!r})")
        T = in_mm(d["table"]["T_base"])
        n = T[:3, 2] / np.linalg.norm(T[:3, 2])
        self.L = L = np.eye(4)                          # base frame to level frame, both in mm
        L[:3, :3] = Rotation.align_vectors([Z], [n])[0].as_matrix() if n[2] < 1 - 1e-12 else np.eye(3)
        L[2, 3] = -(L[:3, :3] @ T[:3, 3])[2]
        self.notes = []
        self.objects = [Thing(e, folder, L) for e in d.get("objects", [])]
        self.static = [Thing(e, folder, L) for e in d.get("static", [])]
        self.cams = {c: L @ in_mm(v["T_base_depth"]) for c, v in d["cameras"].items() if "T_base_depth" in v}
        O = np.asarray(d["table"].get("outline_m") or [], float).reshape(-1, 2)
        self.outline = moved(L @ T, np.c_[O, np.zeros(len(O))])
        self.meshes = [(t.V, t.F) for t in self.objects + self.static]
        if len(O) >= 3:
            self.meshes.append((self.outline, np.array([[0, i, i + 1] for i in range(1, len(O) - 1)])))
        self.world = rays_of(self.meshes)
        self.static_rays = rays_of(self.meshes[len(self.objects):])
        self.object_rays = rays_of(self.meshes[:len(self.objects)])
        self._look(folder, rig)
        self.pictures = {}                              # {(camera, stream): (true pose in the level frame, lens)}
        for c, v in d["cameras"].items():
            cam = rig.cameras.get(c)
            if c in ("left", "right") and c in self.cams and cam is not None:
                self.pictures[c, "colour"] = L @ in_mm(v["T_base_color"]) if "T_base_color" in v else self.cams[c] @ inv(in_mm(cam.T_color_depth)), cam.color
                if cam.depth is not None:
                    self.pictures[c, "depth"] = self.cams[c], cam.depth
        for o in self.objects:
            o.prepare()
            want = np.asarray(o.e.get("size_mm") or o.box.size, float)
            if np.abs(np.r_[np.sort(o.box.size[:2])[::-1], o.box.size[2]] - want).max() > 1:
                self.notes.append(f"truth: {o.name} is {fmt(o.box.size)} by its mesh, {fmt(want)} by size_mm")

    def _look(self, folder, rig):
        path = os.path.join(folder, "surface.npz")
        surface = np.load(path) if os.path.exists(path) else None
        eyes = [(b, self.cams[c], getattr(rig.cameras.get(c), "depth", None), 0, np.inf) for b, c in ((LEFT, "left"), (RIGHT, "right")) if c in self.cams]
        path, arm = os.path.join(folder, "frames.npz"), None
        if os.path.exists(path):
            with np.load(path) as z:
                arm = z[ARM_POSES] if ARM_POSES in z else None
        if arm is not None and len(arm):
            w = rig.wrist()
            for i in np.unique(np.linspace(0, len(arm) - 1, ARM_FRAMES).round().astype(int)):
                eyes.append((ARM, self.L @ in_mm(arm[i]), w.depth if w else None, *ARM_RANGE_MM))
        if surface is None:
            self.notes.append("seen worked out by rays, the robot hides nothing" + ("" if arm is not None and len(arm) else "; no poses of the arm's camera: seen by the Femtos only"))
        for t in self.objects + [s for s in self.static if s.e.get("within_reach")]:
            t.look(surface, self.L, eyes, self.world)


def load_parts(path, L):
    """[dict(name, kind, V, F, invented: per triangle)] of a scan, in the level frame, and its manifest."""
    sc = scan_file.load(path)
    man = sc.manifest or {}
    meta, out = man.get("part_meta") or {}, []
    for p in sc.parts:
        F = np.asarray(p.indices, int).reshape(-1, 3)
        c = np.frombuffer(p.classes, np.uint8) if p.classes else np.full(p.vertex_count, int(p.tag == "completed"))
        kind = (meta.get(p.name) or {}).get("kind") or ("object" if p.name.startswith("object_") else "scene")
        out.append(dict(name=p.name, kind=kind, outline=(meta.get(p.name) or {}).get("outline"), V=moved(L, np.asarray(p.positions, float).reshape(-1, 3)), F=F, invented=(c[F] > 0).all(1)))
    return out, man


def camera_move(rig, man, truth):
    """The move of the scan's frame onto the truth's: what takes each fixed camera's depth pose, as the scan used it, to
    the true one; the mean over the cameras at the table's middle. No object has a say in it."""
    calib_io.apply_registration(rig.cameras, man.get("registration"))
    at, Ms = np.array([300.0, 0, 0]), {}
    for c, cam in rig.cameras.items():
        if cam.fixed and c in truth.cams:
            Ms[c] = truth.cams[c] @ inv(truth.L @ in_mm(inv(cam.T_depth_base())))
    if not Ms:
        raise Unreadable("no fixed camera stands in both the calibration and the truth: the scan cannot be laid on the truth")
    M = np.eye(4)
    M[:3, :3] = Rotation.from_matrix([m[:3, :3] for m in Ms.values()]).mean().as_matrix()
    M[:3, 3] = np.mean([apply(m, at[None])[0] for m in Ms.values()], 0) - M[:3, :3] @ at
    return M, {c: mc.split_move(m, at, Z) for c, m in Ms.items()}


# ----------------------------------------------------------------------------------------------------------- the shapes
class Box:
    """The tightest box: the smallest rectangle in the table's plane, and the height over it. axes: its long side, its
    short side, up. toward: the first axis of another box; a rectangle along it is taken when it is hardly larger, as
    many shapes have two rectangles of nearly one size and noise would choose between them."""

    def __init__(self, V, toward=None):
        X = V[:, :2]
        try:
            X = X[ConvexHull(X).vertices]
        except QhullError:                              # flat as a line from above
            pass
        E = np.roll(X, -1, 0) - X
        E = E[np.linalg.norm(E, axis=1) > 1e-6]
        E = E / np.linalg.norm(E, axis=1)[:, None] if len(E) else np.array([[1.0, 0]])
        a, b = X @ E.T, X @ np.stack([-E[:, 1], E[:, 0]])
        area = np.ptp(a, axis=0) * np.ptp(b, axis=0)
        u = E[area.argmin()]
        if toward is None:
            if np.ptp(X @ u) < np.ptp(X @ [-u[1], u[0]]):
                u = np.array([-u[1], u[0]])
        else:
            t = np.asarray(toward[:2])
            if np.ptp(X @ t) * np.ptp(X @ [-t[1], t[0]]) <= 1.02 * area.min():
                u = t
            elif abs(u @ t) < np.sqrt(0.5):             # its side that runs along the other box's long one
                u = np.array([-u[1], u[0]])
        self.axes = np.array([[u[0], u[1], 0], [-u[1], u[0], 0], Z])
        C = V @ self.axes.T
        self.lo, self.hi = C.min(0), C.max(0)
        self.size, self.middle = self.hi - self.lo, (self.lo + self.hi) / 2 @ self.axes


def own_move(piece, o):
    """(D, rms mm, yaw deg): the object's own best small move in x, y, z and yaw, never tilt, that brings the part's
    surface and the object's seen surface nearest to each other, by least squares. Of equally good ends the smallest
    turn is taken."""
    tree = piece.side_tree
    c = o.box.middle
    lim = 180 if o.period == 360 else o.period / 2
    turns = [a for a in (0, 12, -12, 30, -30, 60, -60, 90, -90, 135, -135, 180) if abs(a) <= lim]
    centred = np.eye(4)
    centred[:3, 3] = c - (piece.lo + piece.hi) / 2
    starts = [np.eye(4)] + [turn(a, c) @ centred for a in turns]

    def run(T, n, steps):
        i, j = piece.P[::max(1, len(piece.P) // n)], piece.N[::max(1, len(piece.P) // n)]
        k = o.basis[::max(1, len(o.basis) // n)]
        R, NR = o.P[k], o.N[k]
        size = max(np.linalg.norm(o.box.size) / 2, 1)
        for _ in range(steps):
            A, NA = apply(T, i), j @ T[:3, :3].T
            q = o.side_tree.query(np.hstack([A, mc.NORMAL_MM * NA]))[1]
            s = tree.query(np.hstack([apply(inv(T), R), mc.NORMAL_MM * NR @ T[:3, :3]]))[1]
            p = np.vstack([A, apply(T, piece.P[s])])
            n_ = np.vstack([o.N[q], piece.N[s] @ T[:3, :3].T])
            r = ((p - np.vstack([o.P[q], R])) * n_).sum(1)
            w = np.r_[np.full(len(A), 1 / len(A)), np.full(len(R), 1 / len(R))] * np.minimum(1, 5.0 / np.maximum(np.abs(r), 1e-9))
            J = np.c_[(np.cross(Z, p - c) * n_).sum(1) / size, n_]
            # the small damping holds what the surfaces leave free, such as a can's turn about its axis
            x = np.linalg.solve((J * w[:, None]).T @ J + 2e-3 * np.eye(4), -J.T @ (w * r))
            D = turn(np.degrees(x[0] / size), c)
            D[:3, 3] += x[1:]
            T = D @ T
            if np.linalg.norm(x) < 2e-3:
                break
        d = np.r_[np.sqrt(np.mean(np.minimum(distance(o.rays, apply(T, i)), 20) ** 2)),
                  np.sqrt(np.mean(np.minimum(piece.distance(apply(inv(T), R)), 20) ** 2))]
        return float(np.sqrt(np.mean(d ** 2))), T

    coarse = [run(T, 300, 12) for T in starts]          # the first one starts from where the part stands: always kept
    ends = [run(T, 1500, 40) for _, T in coarse[:1] + sorted(coarse[1:], key=lambda e: e[0])[:2]]
    best = min(e[0] for e in ends)

    def yaw(T):
        a = np.degrees(np.arctan2(T[1, 0], T[0, 0]))
        return 0.0 if o.period == 0 else float((a + o.period / 2) % o.period - o.period / 2)
    rms, T = min((e for e in ends if e[0] <= 1.02 * best + 0.2), key=lambda e: (round(abs(yaw(e[1]))), e[0]))
    return T, rms, yaw(T)


# ---------------------------------------------------------------------------------------------- which part is which one
def likeness(piece, o):
    """0 to 1: how alike a part and an object are in place and form, the surfaces looked at from both sides."""
    k = o.basis[::max(1, len(o.basis) // 600)]
    if (np.maximum(piece.lo - o.V.max(0), o.V.min(0) - piece.hi) > 40).any():
        return 0.0
    n = max(1, len(piece.P) // 600)
    a = piece.side_tree.query(np.hstack([o.P[k], mc.NORMAL_MM * o.N[k]]))[0]
    b = o.side_tree.query(np.hstack([piece.P[::n], mc.NORMAL_MM * piece.N[::n]]))[0]
    return float(np.sqrt(np.mean(np.exp(-(a / 15) ** 2)) * np.mean(np.exp(-(b / 15) ** 2))))


def assign(gain, least):
    if not gain.size:
        return {}
    i, j = linear_sum_assignment(-gain)
    return {int(a): int(b) for a, b in zip(i, j) if gain[a, b] >= least}


def pair(objects, pieces):
    """{object: part}, one part each: by place and form, then what is left by size, if it is not far away."""
    p = assign(np.array([[likeness(q, o) for q in pieces] for o in objects]).reshape(len(objects), len(pieces)), 0.25)
    left = [i for i in range(len(objects)) if i not in p]
    free = [j for j in range(len(pieces)) if j not in p.values()]
    G = np.zeros((len(left), len(free)))
    for a, i in enumerate(left):
        for b, j in enumerate(free):
            want, box = objects[i].box, Box(pieces[j].V)
            off = np.linalg.norm(box.middle - want.middle)
            if off < 80 and (np.abs(np.r_[np.sort(box.size[:2]), box.size[2]] - np.r_[np.sort(want.size[:2]), want.size[2]])
                             < np.maximum(10, 0.25 * want.size[[1, 0, 2]])).all():
                G[a, b] = 100 - off
    p.update({left[a]: free[b] for a, b in assign(G, 1).items()})
    return p


class Holding:
    """What share of an object's seen surface a part has, beyond what the thing explains that the part really is."""

    def __init__(self, objects, pieces, others, static_rays):
        self.objects, self.pieces, self.others, self.static_rays = objects, pieces, others, static_rays
        self.points = [o.P[o.basis[::max(1, len(o.basis) // 1500)]] for o in objects]
        self.owner, self.D = {}, {}
        self.memo = {}

    def own(self, i, j):
        """Points of object i that its own part j holds, where it stands or after its own move."""
        d = np.minimum(self.pieces[j].distance(self.points[i]), self.pieces[j].distance(apply(inv(self.D[i]), self.points[i])))
        return d < HOLD_MM

    def by(self, i, j):
        """(points held by the object part j that is not object i's own, points that count)."""
        if (i, j) not in self.memo:
            P, a = self.points[i], self.owner.get(j)
            d = self.pieces[j].distance(P)
            rest = np.full(len(P), np.inf)
            if a is not None:
                d = np.minimum(d, self.pieces[j].distance(apply(inv(self.D[a]), P)))
                rest = distance(self.objects[a].rays, P)
            self.memo[i, j] = (d < np.minimum(HOLD_MM, HOLD_REST * rest), rest > HOLD_MM / 2)
        return self.memo[i, j]

    def share(self, i, j):
        held, counts = self.by(i, j)
        return float(held[counts].mean()) if counts.mean() > 0.1 else 0.0

    def other(self, i, k):
        """Points of object i that a part of another kind holds, the table, a wall ..."""
        P = self.points[i]
        return distance(self.others[k]["rays"], P) < np.minimum(HOLD_MM, HOLD_REST * distance(self.static_rays, P))


# ----------------------------------------------------------------------------------------------------------- the figures
def spread(d):
    if not len(d):
        return None
    return dict(points=len(d), median_mm=float(np.median(d)), p95_mm=float(np.percentile(d, 95)),
                within={str(k): float(np.mean(d <= k)) for k in (3, 5, 8, 10, 15)})


def measure(piece, o, D, yaw):
    """Every figure of one object that has a part, and its faults."""
    box = Box(apply(D, piece.V), o.box.axes[0])
    off = apply(inv(D), box.middle[None])[0] - o.box.middle
    r = dict(size_mm=box.size.tolist(), edges={}, yaw_deg=yaw,
             middle=dict(off_mm=float(np.linalg.norm(off)), sideways_mm=float(np.linalg.norm(off[:2])), up_mm=float(off[2]), xyz_mm=off.tolist()))
    C, s = o.P @ o.box.axes.T, o.cls <= ONLY_ARM
    for a, n in enumerate("LWH"):
        err = float(box.size[a] - o.box.size[a])
        ends = []
        for way, e in ((-1, C[:, a] < o.box.lo[a] + 5), (1, C[:, a] > o.box.hi[a] - 5)):
            faces = e & (way * (o.N @ o.box.axes[a]) > 0.7)     # not the rim of the top, which is seen from the other side too
            ends.append(float(s[faces if faces.any() else e].mean()) if e.any() else 0.0)
        # the lower end of the height stands on something, whose own height is known
        r["edges"][n] = dict(true_mm=float(o.box.size[a]), scan_mm=float(box.size[a]), error_mm=err, end_seen=ends,
                             ends_never_seen=sum(e < 0.1 for e in (ends[1:] if n == "H" else ends)),
                             right=bool(abs(err) <= max(EDGE_MM, EDGE_SHARE * o.box.size[a])))
    S = apply(D, piece.P)
    near = o.cls[o.side_tree.query(np.hstack([S, mc.NORMAL_MM * piece.N @ D[:3, :3].T]))[1]]
    to_true, to_scan = distance(o.rays, S), piece.distance(apply(inv(D), o.P))
    r["scan_to_truth"] = {n: spread(to_true[near == k]) for k, n in enumerate(CLASSES)}
    r["truth_to_scan"] = {n: spread(to_scan[o.cls == k]) for k, n in enumerate(CLASSES)}
    b = o.basis
    r["seen_surface_near"] = float(np.mean(to_scan[b] <= NEAR_MM))
    r["part_surface_near"] = float(np.mean(to_true <= np.where(near <= ONLY_ARM, NEAR_MM, NEAR_UNSEEN_MM)))
    u = o.cls == UNSEEN
    r["unseen_has"] = float(np.mean(to_scan[u] <= NEAR_UNSEEN_MM)) if u.any() else None
    f = []
    if not all(e["right"] for e in r["edges"].values()):
        f.append("size")
    if min(r["seen_surface_near"], r["part_surface_near"]) < NEAR_SHARE:
        f.append("surface")
    if r["middle"]["off_mm"] > MIDDLE_MM:
        f.append("place")
    if abs(yaw) > YAW_DEG:
        f.append("yaw")
    return r, f


def score_objects(truth, pieces, others):
    O = truth.objects
    own = pair(O, pieces)
    H = Holding(O, pieces, others, truth.static_rays)
    fits = {}

    def take(i, j):
        fits[i] = own_move(pieces[j], O[i])
        own[i], H.owner[j], H.D[i] = j, i, fits[i][0]
        H.memo.clear()
    for i, j in list(own.items()):
        take(i, j)
    for i in range(len(O)):                             # a part far larger than the object may be nobody's yet
        free = [j for j in range(len(pieces)) if j not in H.owner]
        if i not in own and free:
            j = max(free, key=lambda j: H.share(i, j))
            if H.share(i, j) >= OWN_SHARE:
                take(i, j)
    has = {i: float(H.own(i, j).mean()) for i, j in own.items()}
    # joined: a part with its own object and most of another one's surface
    joined = {}
    for j, a in H.owner.items():
        for b in range(len(O)):
            if b != a and H.share(b, j) >= OWN_SHARE:
                joined.setdefault(a, set()).add(b)
                if has.get(b, 0) < OWN_SHARE:           # one that has a good part of its own beside this one stays its own
                    joined.setdefault(b, set()).add(a)
    out = []
    for i, o in enumerate(O):
        j = own.get(i)
        r = dict(name=o.name, **{"class": o.e.get("class")}, fair=bool(o.e.get("fair", True)), true_size_mm=o.box.size.tolist(), true_middle_mm=o.box.middle.tolist(),
                 direction_repeats_deg=o.period, seen={n: float(np.mean(o.cls == k)) for k, n in enumerate(CLASSES)},
                 part=pieces[j].name if j is not None else None, holds=has.get(i, 0.0), faults=[])
        others_hold = {others[k]["name"]: H.other(i, k) for k in range(len(others))}
        if j is not None:
            m, faults = measure(pieces[j], o, *fits[i][::2])
            r.update(m, own_move=dict(mc.split_move(fits[i][0], o.box.middle, Z), rms_after_mm=fits[i][1]))
            mine = H.own(i, j)
            more = {pieces[k].name: H.by(i, k)[0] for k in range(len(pieces)) if k != j}
            r["pieces"] = {n: float(np.mean(h & ~mine)) for n, h in {**more, **others_hold}.items() if np.mean(h & ~mine) >= PIECE_SHARE}
            if r["pieces"]:
                faults = ["pieces"]
                has[i] = float(np.mean(np.any([mine] + [h for n, h in {**more, **others_hold}.items() if n in r["pieces"]], 0)))
        if i in joined:
            r["joined_with"] = sorted(O[b].name for b in joined[i])
            faults = ["joined"]
        elif has.get(i, 0) < OWN_SHARE:
            faults = ["missing"]
            where = {n: float(h.mean()) for n, h in others_hold.items()}
            where.update({pieces[k].name: H.share(i, k) for k in range(len(pieces)) if k != j})
            if j is not None:
                where[pieces[j].name] = has[i]
            r["surface_is_in"] = {n: s for n, s in sorted(where.items(), key=lambda e: -e[1]) if s >= PIECE_SHARE}
            if j is not None:                           # too little of it to be this object
                r["part"] = None
                del H.owner[j]
        r["faults"], r["right"] = faults, not faults
        out.append(r)
    good = [i for i in own if out[i]["faults"] not in (["joined"], ["missing"], ["pieces"])]
    C = mc.common_move([pieces[own[i]] for i in good], [fits[i][0] for i in good])
    info = dict(mc.split_move(C, np.array([300.0, 0, 0]), Z), objects=len(good), fitted=len(good) >= 3)
    return out, H.owner, info


def inside_reach(P):
    return ((P >= REACH[:, 0]) & (P <= REACH[:, 1])).all(1)


def false_objects(truth, pieces, owner, objects):
    """The object parts that are no object's own: false ones, true static things, and second copies or scraps."""
    out = []
    in_pieces = {n for r in objects if r["faults"] == ["pieces"] for n in r["pieces"]}
    ground = {t.name for t in truth.static if t.e.get("kind") == "floor" or is_table(t)}
    for j, p in enumerate(pieces):
        if j in owner:
            continue
        near = np.mean(distance(truth.object_rays, p.P) <= FALSE_NEAR_MM) if len(p.P) else 0.0
        b = Box(p.V)
        r = dict(part=p.name, size_mm=b.size.tolist(), middle_mm=b.middle.tolist(), near_objects=float(near))
        if near >= 0.5:
            o = min(truth.objects, key=lambda o: np.median(distance(o.rays, p.P)))
            mine = next(r["part"] for r in objects if r["name"] == o.name)
            r.update(what="piece" if p.name in in_pieces else "double" if mine else "scrap", of=o.name)
        else:
            st = {t.name: float(np.mean(distance(t.rays, p.P) <= STATIC_NEAR_MM)) for t in truth.static if t.name not in ground}
            n = max(st, key=st.get, default=None)
            r.update(dict(what="static", of=n) if n is not None and st[n] >= 0.5 else dict(what="false", of=None))
        out.append(r)
    return out


def is_table(t):
    """The table the scene stands on: a table whose top is the plane z = 0."""
    return t.e.get("kind") == "table" and abs(t.V[:, 2].max()) < 10


def score_static(truth, parts):
    """The table, the true static things inside the reach, and static surface where nothing is."""
    judged = [p for p in parts if p["kind"] not in APART + ("object",)]
    false, invented, pts = {}, {}, []
    for p in judged:
        a = p["V"][p["F"]]
        area = np.linalg.norm(np.cross(a[:, 1] - a[:, 0], a[:, 2] - a[:, 0]), axis=1).sum() / 2
        for flag, into in ((False, false), (True, invented)):
            F = p["F"][p["invented"] == flag]
            if not len(F):
                continue
            a = p["V"][F]
            part = np.linalg.norm(np.cross(a[:, 1] - a[:, 0], a[:, 2] - a[:, 0]), axis=1).sum() / 2
            if part <= 0:
                continue
            P, _ = mc.sample(p["V"], F, int(np.clip(part / 25, 500, 40000)))
            bad = inside_reach(P) & (distance(truth.world, P) > STATIC_FAR_MM)
            if bad.any():
                into[p["name"]] = float(bad.mean() * part / 100)
                if not flag:
                    pts.append(P[bad])
    rays = rays_of([(p["V"], p["F"]) for p in judged])
    out = dict(false_static_cm2=float(sum(false.values())), false_static=false, invented_apart_cm2=invented, table=None, static={})
    sup = [p for p in parts if p["kind"] == "support"]
    if sup:
        P, N = (np.vstack(a) for a in zip(*(mc.sample(p["V"], p["F"], 20000) for p in sup)))
        P = P[N[:, 2] > 0.7] if (N[:, 2] > 0.7).mean() > 0.2 else P      # its top, where it has an underside too
        P = P[inside_reach(P) & (np.abs(P[:, 2]) < 100)]
        if len(P) > 100:
            A = np.c_[P[:, 0] - 300, P[:, 1], np.ones(len(P))]
            w = np.ones(len(P), bool)
            for _ in range(5):                          # what stands up from the plane is no part of it
                x = np.linalg.lstsq(A[w], P[w, 2], rcond=None)[0]
                r = np.abs(P[:, 2] - A @ x)
                w = r <= max(3 * np.median(r), 1.0)
            out["table"] = dict(height_mm=float(x[2]), tilt_deg=float(np.degrees(np.arctan(np.hypot(*x[:2])))))
    g = np.stack(np.meshgrid(np.arange(-95, 700, 10.0), np.arange(-495, 500, 10.0)), -1).reshape(-1, 2)
    if len(truth.outline) >= 3:
        c = truth.outline[:, :2].astype(np.float32)
        g = g[[cv2.pointPolygonTest(c, (float(x), float(y)), False) >= 0 for x, y in g]]
        G = np.c_[g, np.zeros(len(g))]
        G = G[distance(truth.object_rays, G) > 5]       # where an object stands there is no table to see
        if len(G):
            out["table"] = dict(out["table"] or dict(height_mm=None, tilt_deg=None), has=float(np.mean(distance(rays, G) <= STATIC_NEAR_MM)))
    for t in truth.static:
        if t.e.get("within_reach") and not is_table(t) and t.e.get("kind") != "floor":
            P = t.P[(t.seen > 0) & inside_reach(t.P)]
            out["static"][t.name] = dict(kind=t.e.get("kind"), seen_points=len(P), has=float(np.mean(distance(rays, P) <= STATIC_NEAR_MM)) if len(P) else None)
    return out, np.vstack(pts) if pts else np.zeros((0, 3))


# --------------------------------------------------------------------------------------------------- the table's outline
def rim(T):
    """The edges (from, to) of triangles (n, 3, 2), all turned the same way round, so that a shared edge cancels."""
    u, v = T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]
    T = np.where((u[:, 0] * v[:, 1] - u[:, 1] * v[:, 0] < 0)[:, None, None], T[:, ::-1], T)
    return T.reshape(-1, 2), np.roll(T, -1, 1).reshape(-1, 2)


def crossings(A, B, first, step, n):
    """Where the edges A to B cross the lines y = first + k * step, k < n: (k, x, +1 upwards or -1). Exact. The sum of the
    signs left of a point on such a line is not 0 when the point is covered."""
    up = B[:, 1] > A[:, 1]
    lo, hi = np.where(up[:, None], A, B), np.where(up[:, None], B, A)
    a, b = (np.clip(np.ceil((e[:, 1] - first) / step), 0, n).astype(int) for e in (lo, hi))
    e = np.repeat(np.arange(len(A)), b - a)
    k = np.arange(len(e)) - np.repeat(np.cumsum(b - a) - (b - a), b - a) + a[e]
    lo, hi = lo[e], hi[e]
    return k, lo[:, 0] + (first + step * k - lo[:, 1]) / (hi[:, 1] - lo[:, 1]) * (hi[:, 0] - lo[:, 0]), np.where(up[e], 1, -1)


def cells(A, B, at, shape):
    """Mask of what the edges enclose: a cell is in when its middle is. at: the outer corner of cell (0, 0)."""
    k, x, sign = crossings(A, B, at[1] + CELL_MM / 2, CELL_MM, shape[0])
    i = np.clip(np.ceil((x - at[0]) / CELL_MM - 0.5), 0, shape[1]).astype(int)
    n = np.bincount(k * (shape[1] + 1) + i, sign, shape[0] * (shape[1] + 1)).reshape(shape[0], -1)
    return np.abs(np.cumsum(n, 1)[:, :-1]) > 0.5


def place_error(runs):
    """The error of one place, mm. runs: the covered stretches in order along the outward normal, the true edge at 0."""
    runs = [(max(a, -LOOK_IN_MM), min(b, LOOK_OUT_MM)) for a, b in runs if b > -LOOK_IN_MM and a < LOOK_OUT_MM]
    past, end = max([0.0] + [b for _, b in runs]), -LOOK_IN_MM
    for a, b in runs:
        if a - end > CRACK_MM or end >= 0:
            break
        end = max(end, b)
    short = max(0.0, -end)
    return past if past >= short else -short


def looked_at(truth, P, n):
    """For each place at a side with outward normal n, the pictures that show it: {(camera, stream): mask}. It lies in the
    picture, and no true thing but the table stands before the point just inside the edge. The robot is not in the truth
    and hides nothing here."""
    things = rays_of([(t.V, t.F) for t in truth.objects + truth.static if not is_table(t)])
    Q, out = np.c_[P - INSIDE_MM * n, np.full(len(P), OVER_MM)], {}
    for key, (T, cam) in truth.pictures.items():
        C = apply(inv(T), np.c_[P, np.zeros(len(P))])
        ok = C[:, 2] > 0.4 * np.linalg.norm(C, axis=1)  # past 66 degrees the lens model says nothing
        if ok.any():
            uv = cv2.projectPoints(C[ok], np.zeros(3), np.zeros(3), cam.K, cam.dist)[0][:, 0]
            ok[ok] = ((uv >= BORDER_PX) & (uv <= [cam.w - 1 - BORDER_PX, cam.h - 1 - BORDER_PX])).all(1)
        to = T[:3, 3] - Q
        far = np.linalg.norm(to, axis=1)
        if things is not None:
            ok &= things.cast_rays(o3d.core.Tensor(np.hstack([Q, to / far[:, None]]).astype(np.float32)))["t_hit"].numpy() > far
        out[key] = ok
    return out


def against_true(T, O):
    """Triangles seen from above against the true outline: (their cells, the true ones, the grid's corner, figures)."""
    X = np.vstack([T.reshape(-1, 2), O])
    lo = X.min(0) - 5.137                               # odd, so that no straight edge of a round size runs through middles
    shape = tuple(np.ceil((X.max(0) + 5 - lo) / CELL_MM).astype(int)[::-1])
    have, true = cells(*rim(T), lo, shape), cells(O, np.roll(O, -1, 0), lo, shape)
    x, y = (lo[i] + CELL_MM * (np.arange(shape[1 - i]) + 0.5) for i in (0, 1))
    r = ((y >= OUTLINE_REACH[1, 0]) & (y <= OUTLINE_REACH[1, 1]))[:, None] & (x >= OUTLINE_REACH[0, 0]) & (x <= OUTLINE_REACH[0, 1])
    cm2, ring = CELL_MM ** 2 / 100, O.astype(np.float32)
    far = [-cv2.pointPolygonTest(ring, (float(a), float(b)), True) for a, b in np.unique(T.reshape(-1, 2), axis=0)]
    return have, true, lo, dict(past_cm2=float((have & ~true).sum() * cm2), farthest_mm=float(max([0.0] + far)), lacks_cm2=float((true & r & ~have).sum() * cm2))


def rings(mask, at):
    """The borders of a mask as polygons in mm, holes too."""
    c = cv2.findContours(mask.astype(np.uint8), cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)[0]
    return [np.round(at + CELL_MM * (cv2.approxPolyDP(x, 1.0, True)[:, 0] + 0.5), 1).tolist() for x in c]


def upper_faces(piece):
    """The top of one convex piece, as triangles from above."""
    try:
        h = ConvexHull(piece)
    except QhullError:
        return np.zeros((0, 3, 2))
    return piece[h.simplices[h.equations[:, 2] > 0.99]][:, :, :2]


def said_border(truth, parts, M):
    """The border as the scan itself describes it (`outline` in the support's meta): (from, to, kind) in the level frame, mm,
    seen from above. Nothing for a scan that says nothing."""
    L = [x for p in parts if p["kind"] == "support" for x in p.get("outline") or []]
    A, B = (apply(M, moved(truth.L, np.array([x[k] for x in L], float).reshape(-1, 3)))[:, :2] for k in ("from", "to"))
    return A, B, np.array([x["kind"] for x in L], object)


def nearest_said(P, A, B, kind):
    """For each place the kind of the piece of the border nearest to it, however far."""
    if not len(A):
        return np.full(len(P), NOTHING, object)
    d = B - A
    t = np.clip(((P[:, None] - A) * d).sum(2) / np.maximum((d * d).sum(1), 1e-9), 0, 1)
    return kind[np.linalg.norm(P[:, None] - A - t[:, :, None] * d, axis=2).argmin(1)]


def score_outline(truth, parts, M, physics):
    """How right the outline of the scan's table is, side by side and as a whole, and that of the simulation's table.
    physics: the manifest's block, or nothing."""
    O = truth.outline[:, :2]
    O = O[np.linalg.norm(O - np.roll(O, 1, 0), axis=1) > 1e-6]
    if len(O) < 3:
        return None
    N = np.roll(O, -1, 0)
    if (O[:, 0] * N[:, 1] - O[:, 1] * N[:, 0]).sum() < 0:
        O = O[::-1]
    F = [p["V"][p["F"]] for p in parts if p["kind"] in ("support", "support_extension")]
    T = np.vstack([np.zeros((0, 3, 3))] + F)
    T = T[(np.abs(T[:, :, 2]) <= FLAT_MM).all(1)][:, :, :2]
    A, B = rim(T)
    border, sides = said_border(truth, parts, M), []
    for i, (a, b) in enumerate(zip(O, np.roll(O, -1, 0))):
        length = np.linalg.norm(b - a)
        e = (b - a) / length
        n = np.array([e[1], -e[0]])
        t = np.arange(PLACE_MM / 2, length, PLACE_MM)
        P = a + t[:, None] * e
        keep = ((P >= OUTLINE_REACH[:, 0]) & (P <= OUTLINE_REACH[:, 1])).all(1) & (np.linalg.norm(P[:, None] - O, axis=2).min(1) > CORNER_MM)
        E = np.stack([n, e], 1)                         # x out over the edge, y along it
        k, x, sign = crossings((A - a) @ E, (B - a) @ E, PLACE_MM / 2, PLACE_MM, len(t))
        o = np.lexsort((x, k))
        k, x, sign = k[o], x[o], sign[o]
        err = []
        for j in np.flatnonzero(keep):
            u = slice(*np.searchsorted(k, (j, j + 1)))
            on = np.r_[False, np.cumsum(sign[u]) != 0]
            err.append(place_error(zip(x[u][~on[:-1] & on[1:]], x[u][on[:-1] & ~on[1:]])))
        err, by = np.array(err), looked_at(truth, P[keep], n) if keep.any() else {}
        seen = {s: np.any([m for (_, w), m in by.items() if w == s] or [np.zeros(len(err), bool)], 0) for s in ("colour", "depth")}
        z, ax = err[seen["colour"]], int(np.abs(n).argmax())
        said = nearest_said(P[keep][seen["colour"]], *border)
        sides.append(dict(side=i, faces="-+"[int(n[ax] > 0)] + "xy"[ax], length_mm=float(length), places=len(err), seen=len(z), seen_in_depth=int(seen["depth"].sum()),
                          counts=bool(len(z) * PLACE_MM >= SIDE_LEAST_MM), right=bool(len(z) and (np.abs(z) <= SIDE_MM).all()),
                          near=float(np.mean(np.abs(z) <= SIDE_MM)) if len(z) else None,
                          **{f"p{q}_mm": float(np.percentile(z, q)) if len(z) else None for q in (10, 50, 90)},
                          lowest_mm=float(z.min()) if len(z) else None, highest_mm=float(z.max()) if len(z) else None,
                          said={k: int((said == k).sum()) for k in SAID},
                          at_mm=np.round(P[keep], 1).tolist(), error_mm=np.round(err, 2).tolist(), at_seen=seen["colour"].astype(int).tolist()))
    have, _, lo, whole = against_true(T, O)
    k, s = np.ones((int(APART_MM / CELL_MM),) * 2, np.uint8), int(APART_MM / CELL_MM) // 2      # closes gaps of up to 3 cells
    closed = cv2.erode(cv2.dilate(have.astype(np.uint8), k, anchor=(s, s)), k, anchor=(s - 1, s - 1))
    n, _, st, _ = cv2.connectedComponentsWithStats(closed, connectivity=8)
    whole["pieces"], whole["pieces_cm2"] = n - 1, sorted((st[1:, 4] * CELL_MM ** 2 / 100).round(2).tolist(), reverse=True)
    n, _, st, _ = cv2.connectedComponentsWithStats(1 - closed, connectivity=4)      # the first cell lies outside everything
    holes = [a for x, y, _, _, a in st[1:] if (x, y) != (0, 0) and a * CELL_MM ** 2 > 100]
    whole.update(holes=len(holes), holes_cm2=float(sum(holes) * CELL_MM ** 2 / 100))
    sim, top = None, [upper_faces(apply(M, moved(truth.L, p["hull"]))) for p in ((physics or {}).get("table") or {}).get("pieces") or []]
    if top:
        S = np.vstack(top)
        have_s, _, lo_s, sim = against_true(S, O)
        sim["outline_mm"] = rings(have_s, lo_s)
    return dict(sides=sides, **whole, simulation=sim, true_outline_mm=np.round(O, 2).tolist(), scan_outline_mm=rings(have, lo),
                things_mm={p["name"]: footprint(p["V"]) for p in parts if p["kind"] == "object"})


def footprint(V):
    """The hull of a part from above, for the picture; nothing when it is flat as a line."""
    try:
        return np.round(V[ConvexHull(V[:, :2]).vertices, :2], 1).tolist()
    except (QhullError, ValueError):
        return []


def outline_line(o):
    s = [x for x in o["sides"] if x["counts"]]
    L = [f"{sum(x['right'] for x in s)} of {len(s)} sides right" + (" (" + ", ".join(f"{x['faces']} {100 * x['near']:.0f} %, {x['lowest_mm']:+.1f} to {x['highest_mm']:+.1f} mm" for x in s) + ")" if s else ""),
         f"{o['past_cm2']:.0f} cm2 past the edge, by up to {o['farthest_mm']:.0f} mm", f"{o['lacks_cm2']:.0f} cm2 lacking", f"pieces {o['pieces']}, holes {o['holes']}"]
    if o["simulation"]:
        L.append(f"the simulation's: {o['simulation']['past_cm2']:.0f} cm2 past, by up to {o['simulation']['farthest_mm']:.0f} mm, {o['simulation']['lacks_cm2']:.0f} lacking")
    return "outline: " + "; ".join(L)


def score(truth, parts, M, moves, physics=None):
    """(the result as plain data, what the picture needs). physics: that block of the scan's manifest."""
    for p in parts:
        p["V"] = apply(M, p["V"])
        p["rays"] = rays_of([(p["V"], p["F"])])
    pieces = [mc.Piece(p["name"], p["V"], p["F"]) for p in parts if p["kind"] == "object"]
    for p in pieces:
        if not len(p.P):
            p.P, p.N = mc.sample(p.V, p.F, mc.SAMPLES)
        p.side_tree = cKDTree(np.hstack([p.P, mc.NORMAL_MM * p.N]))
    others = [p for p in parts if p["kind"] not in APART + ("object",)]
    objects, owner, by_objects = score_objects(truth, pieces, others)
    surplus = false_objects(truth, pieces, owner, objects)
    static, pts = score_static(truth, parts)
    edge = score_outline(truth, parts, M, physics)
    if edge:
        static["table"] = dict(static["table"] or dict(height_mm=None, tilt_deg=None), outline=edge)
    fair, rest = [r for r in objects if r["fair"]], [r for r in objects if not r["fair"]]
    count = {w: sum(s["what"] == w for s in surplus) for w in ("false", "static", "double")}
    total = dict(scene=truth.d.get("scene"), right=sum(r["right"] for r in fair), fair=len(fair),
                 wrong={f: n for f in FAULTS if (n := sum(f in r["faults"] for r in fair))},
                 not_fair=dict(all=len(rest), right=sum(r["right"] for r in rest), missing=sum(r["faults"] == ["missing"] for r in rest),
                               wrong=sum(bool(r["faults"]) and r["faults"] != ["missing"] for r in rest)),
                 false_objects=count["false"], static_as_object=count["static"], doubles=count["double"], false_static_cm2=round(static["false_static_cm2"], 1))
    res = dict(format=FORMAT, version=1, scene=truth.d.get("scene"), set=truth.d.get("set"), tags=truth.d.get("tags"), result=total,
               limits={k: v for k, v in globals().items() if k in ("EDGE_MM", "EDGE_SHARE", "MIDDLE_MM", "YAW_DEG", "NEAR_MM", "NEAR_UNSEEN_MM", "NEAR_SHARE", "HOLD_MM",
                                                                   "HOLD_REST", "OWN_SHARE", "PIECE_SHARE", "FALSE_NEAR_MM", "STATIC_FAR_MM", "STATIC_NEAR_MM", "SIDE_MM", "SIDE_LEAST_MM")},
               common_move=dict(mc.split_move(M, np.array([300.0, 0, 0]), Z), of_each_camera=moves), move_by_objects=by_objects,
               objects=objects, surplus_parts=surplus, **static, notes=truth.notes)
    return res, (pieces, pts)


# ------------------------------------------------------------------------------------------------------------ the report
def fmt(size):
    return " x ".join(f"{s:.0f}" for s in size)


def why(r):
    """What is wrong with an object, in numbers."""
    f, L = r["faults"], []
    if f == ["missing"]:
        return "missing; its surface is in " + (", ".join(f"{n} ({100 * s:.0f} %)" for n, s in list(r["surface_is_in"].items())[:2]) or "no part")
    if f == ["joined"]:
        return f"joined with {', '.join(r['joined_with'])}" + (f" in {r['part']}" if r["part"] else "")
    if f == ["pieces"]:
        return f"in pieces: {r['part']} and " + ", ".join(f"{n} ({100 * s:.0f} %)" for n, s in list(r["pieces"].items())[:3])
    if "size" in f:
        L.append("size " + ", ".join(f"{n} {e['error_mm']:+.1f}" + (" (its end was never seen)" if e["ends_never_seen"] else "")
                                     for n, e in r["edges"].items() if not e["right"]))
    if "surface" in f:
        w = [f"{100 * (1 - r[k]):.0f} % of {t}" for k, t in (("seen_surface_near", "its seen surface"), ("part_surface_near", "the part")) if r[k] < NEAR_SHARE]
        L.append("surface: " + " and ".join(w) + " too far off")
    if "place" in f:
        L.append(f"place {r['middle']['off_mm']:.0f} mm off ({r['middle']['sideways_mm']:.0f} sideways, {r['middle']['up_mm']:+.0f} up)")
    if "yaw" in f:
        L.append(f"yaw {r['yaw_deg']:+.0f} deg")
    return "; ".join(L)


def report(res, most=40):
    t, c, b = res["result"], res["common_move"], res["move_by_objects"]
    tail = []
    for what, text in (("false", "FALSE OBJECTS"), ("static", "static things as objects"), ("double", "second parts of one object")):
        s = [x for x in res["surplus_parts"] if x["what"] == what]
        if s:
            tail.append(f"{text}: " + ", ".join(f"{x['part']} {fmt(x['size_mm'])}" + (f" ({x['of']})" if x["of"] else "") for x in s[:6]) + (f" and {len(s) - 6} more" if len(s) > 6 else ""))
    tail.append(f"false static surface: {res['false_static_cm2']:.0f} cm2" + "".join(f", {n} {a:.0f}" for n, a in list(res["false_static"].items())[:6])
                + (f" (marked as invented, not counted: {sum(res['invented_apart_cm2'].values()):.0f})" if res["invented_apart_cm2"] else ""))
    if res["static"]:
        tail.append("static in reach: " + ", ".join(f"{n} {'not seen' if s['has'] is None else format(100 * s['has'], '.0f') + ' %'}" for n, s in list(res["static"].items())[:8]))
    tb = res["table"]
    tail.append("table: " + ("not in the scan" if not tb or tb["height_mm"] is None else f"height {tb['height_mm']:+.1f} mm, tilt {tb['tilt_deg']:.2f} deg")
                + (f", {100 * tb['has']:.0f} % of its top" if tb and "has" in tb else ""))
    edge = len(tail) if tb and tb.get("outline") else 0   # a result from before 31 December 2026 has none
    tail.append(f"common move: {c['shift_mm']:.1f} mm ({c['sideways_mm']:.1f} sideways, {c['up_mm']:+.1f} up), {c['turn_deg']:.2f} deg, from the camera poses"
                + (f"; the objects would add {b['shift_mm']:.1f} mm, {b['turn_deg']:.2f} deg" if b["fitted"] else ""))
    tail += [f"note: {n}" for n in res["notes"][:4]]
    tail.append("RESULT " + json.dumps(t))
    fair, rest = [r for r in res["objects"] if r["fair"]], [r for r in res["objects"] if not r["fair"]]
    head = [f"{t['scene']}: {t['right']} of {t['fair']} objects right"]
    w = max([len(r["name"]) for r in res["objects"]], default=0)

    def line(r):
        return f"{r['name']:{w}s}  {fmt(r['true_size_mm']):>15s}  {'right' if r['right'] else 'WRONG ' + why(r)}"
    room = most - len(tail) - len(head) - bool(rest)
    if len(fair) + len(rest) > room:                    # the right ones on one line, then the wrong ones as far as they go
        head.append("right: " + ", ".join(r["name"] for r in fair + rest if r["right"]))
        fair, rest = [r for r in fair if not r["right"]], [r for r in rest if not r["right"]]
        room -= 2
    body = [line(r) for r in fair] + (["not counted (clear, mirror, tiny or nearly hidden):"] + [line(r) for r in rest] if rest else [])
    if len(body) > room + bool(rest):
        body = body[:room] + [f"... and {len(body) - room} more lines, see the JSON"]
    if edge:                                            # its own line, unless that would push out one of the others
        if len(head) + len(body) + len(tail) < most:
            tail.insert(edge, outline_line(tb["outline"]))
        else:
            tail[edge - 1] += "; " + outline_line(tb["outline"])
    return "\n".join(head + body + tail)


# ----------------------------------------------------------------------------------------------------------- the picture
GREEN, RED, ORANGE, GREY = (80, 200, 80), (70, 70, 240), (0, 150, 255), (150, 150, 150)


def shadow(V, F, at, scale, w, h):
    """Mask of a mesh seen along the third axis; at: the point in the picture's middle; v runs up."""
    x = np.stack([w / 2 + (V[:, 0] - at[0]) * scale, h / 2 - (V[:, 1] - at[1]) * scale], 1)
    im = np.zeros((h, w), np.uint8)
    for t in np.round(np.clip(x, -5000, 5000) * 8).astype(np.int32)[F]:
        cv2.fillConvexPoly(im, t, 255, cv2.LINE_8, 3)
    return im


def outline(im, mask, colour, thick=1):
    cv2.drawContours(im, cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)[0], -1, colour, thick)


def text(im, s, x, y, colour=(230, 230, 230), size=0.4):
    cv2.putText(im, s, (x, y), 0, size, colour, 1, cv2.LINE_AA)


def sheet(path, res, truth, pieces, pts):
    by = {p.name: p for p in pieces}
    top, s, at = np.full((660, 1200, 3), 25, np.uint8), 0.64, (300.0, 0.0)
    if len(truth.outline) >= 3:
        cv2.polylines(top, [np.round(np.c_[600 + (truth.outline[:, 0] - at[0]) * s, 330 - (truth.outline[:, 1] - at[1]) * s]).astype(np.int32)], True, (90, 90, 90), 1)
    for x, y in pts[:: max(1, len(pts) // 3000)][:, :2]:
        cv2.circle(top, (int(600 + (x - at[0]) * s), int(330 - (y - at[1]) * s)), 1, (0, 100, 170), -1)
    names = []
    for o, r in zip(truth.objects, res["objects"]):
        m = shadow(o.V, o.F, at, s, 1200, 660)
        top[m > 0] = (60, 60, 60)
        outline(top, m, (230, 230, 230) if r["fair"] else GREY)
        names.append((o.name, int(600 + (o.box.middle[0] - at[0]) * s), int(330 - (o.box.middle[1] - at[1]) * s)))
    for r in res["objects"]:
        if r["part"]:
            outline(top, shadow(by[r["part"]].V, by[r["part"]].F, at, s, 1200, 660), GREEN if r["right"] else RED)
    for x in res["surplus_parts"]:
        outline(top, shadow(by[x["part"]].V, by[x["part"]].F, at, s, 1200, 660), ORANGE, 2)
    for n, x, y in names:
        text(top, n, x - 4 * len(n) // 2, y, size=0.35)
    text(top, f"{res['scene']}: {res['result']['right']} of {res['result']['fair']} right. From above, x to the right, 10 cm = 64 px", 8, 18)
    text(top, "grey: truth   green: right   red: wrong   orange: false or second", 8, 36)
    tiles, n = [], 128
    for o, r in zip(truth.objects, res["objects"]):
        im = np.full((n + 36, 400, 3), 25, np.uint8)
        A, p = o.box.axes, by.get(r["part"])
        k = 0.8 * n / max(o.box.size.max(), 1)
        for c, (u, v) in enumerate(((0, 1), (0, 2), (1, 2))):
            sub, mid = im[:n, c * 133:c * 133 + 132], (o.box.middle @ A[u], o.box.middle @ A[v])
            m = shadow(np.c_[o.V @ A[u], o.V @ A[v]], o.F, mid, k, 132, n)
            sub[m > 0] = (90, 90, 90)
            if p:
                outline(sub, shadow(np.c_[p.V @ A[u], p.V @ A[v]], p.F, mid, k, 132, n), GREEN if r["right"] else RED)
        text(im, f"{r['name']}  {fmt(r['true_size_mm'])}" + ("" if r["fair"] else "  (not counted)"), 4, n + 13, size=0.38)
        text(im, ("right" if r["right"] else why(r))[:66], 4, n + 28, GREEN if r["right"] else (120, 120, 255), 0.33)
        tiles.append(im)
    while len(tiles) % 3:
        tiles.append(np.full((n + 36, 400, 3), 25, np.uint8))
    im = np.vstack([top] + [np.hstack(tiles[i:i + 3]) for i in range(0, len(tiles), 3)])
    for q in (85, 70, 55, 40, 25):
        jpg = cv2.imencode(".jpg", im, [cv2.IMWRITE_JPEG_QUALITY, q])[1]
        if len(jpg) < 300_000:
            break
    Path(path).write_bytes(jpg.tobytes())


# ------------------------------------------------------------------------------------------------------ several results
def read_results(paths):
    out = []
    for p in map(Path, paths):
        for f in [p] if p.is_file() else sorted(p.rglob("*.json")):
            try:
                d = json.loads(f.read_text())
            except ValueError:
                d = None
            if isinstance(d, dict) and d.get("format") == FORMAT:
                out.append(d)
            elif p.is_file():
                raise Unreadable(f"{p}: not a result of truthcheck")
    if not out:
        raise Unreadable(f"no result of truthcheck in {', '.join(map(str, paths))}")
    return out


def keyed(results):
    """{(scene, how many-eth result of it): result}: two seeds of one scene stay two."""
    out = {}
    for d in results:
        k = 0
        while (d["scene"], k) in out:
            k += 1
        out[d["scene"], k] = d
    return out


def table(results, against=None):
    cols = [("right/fair", lambda t: f"{t['right']}/{t['fair']}")] + [(f, lambda t, f=f: t["wrong"].get(f, 0)) for f in FAULTS] + [
        ("false", lambda t: t["false_objects"]), ("static", lambda t: t["static_as_object"]), ("double", lambda t: t["doubles"]),
        ("false cm2", lambda t: round(t["false_static_cm2"])), ("others wrong", lambda t: t["not_fair"]["wrong"])]
    T = [d["result"] for d in results]
    total = dict(right=sum(t["right"] for t in T), fair=sum(t["fair"] for t in T), wrong={f: sum(t["wrong"].get(f, 0) for t in T) for f in FAULTS},
                 not_fair=dict(wrong=sum(t["not_fair"]["wrong"] for t in T)), **{k: sum(t[k] for t in T) for k in ("false_objects", "static_as_object", "doubles", "false_static_cm2")})
    w = max([len(str(t["scene"])) for t in T] + [5])
    L = [" " * w + "".join(f"  {n}" for n, _ in cols)]
    L += [f"{n:{w}s}" + "".join(f"  {str(f(t)):>{len(c)}s}" for c, f in cols) for n, t in [(str(t["scene"]), t) for t in T] + [("total", total)]]
    L.append("(an object with two faults stands in two columns)")
    for f in FAULTS:
        x = [f"  {d['scene']} {r['name']} ({r['class']}): {why(r)}" for d in results for r in d["objects"] if r["fair"] and f in r["faults"]]
        L += [f"\n{f}: {len(x)}"] + x if x else []
    if against is not None:
        old, new, up, down, grown = keyed(against), keyed(results), [], [], []
        for k, d in new.items():
            was = {r["name"]: r for r in old[k]["objects"]} if k in old else {}
            for r in d["objects"]:
                o = was.get(r["name"])
                if o is None or not r["fair"]:
                    continue
                n = f"  {k[0]} {r['name']} ({r['class']})"
                if r["right"] and not o["right"]:
                    up.append(f"{n}: was {why(o)}")
                if o["right"] and not r["right"]:
                    down.append(f"{n}: {why(r)}")
                if "edges" in r and "edges" in o:
                    e = {a: (abs(o["edges"][a]["error_mm"]), abs(r["edges"][a]["error_mm"])) for a in r["edges"]}
                    e = [f"{a} {x:.1f} -> {y:.1f}" for a, (x, y) in e.items() if y > x + 1]
                    if e:
                        grown.append(f"{n}: {', '.join(e)} mm")
        for t, x in (("became right", up), ("became wrong", down), ("size error grew by over 1 mm", grown)):
            L += [f"\n{t}: {len(x)}"] + x
        odd = [f"{k[0]}" for k in new if k not in old], [f"{k[0]}" for k in old if k not in new]
        if any(odd):
            L.append(f"\nnot compared: only here {', '.join(odd[0]) or 'none'}; only in the other {', '.join(odd[1]) or 'none'}")
    return "\n".join(L)


def main(argv=None):
    ap = argparse.ArgumentParser(prog="teleop_recon.truthcheck", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scan", nargs="?")
    ap.add_argument("--truth")
    ap.add_argument("--calib")
    ap.add_argument("--json")
    ap.add_argument("--sheet")
    ap.add_argument("--table", nargs="+")
    ap.add_argument("--against", nargs="+")
    a = ap.parse_args(argv)
    if bool(a.table) == bool(a.scan) or (a.scan and not a.truth) or (a.against and not a.table):
        ap.error("give a scan and --truth, or --table")
    try:
        if a.table:
            print(table(read_results(a.table), read_results(a.against) if a.against else None))
            return 0
        rig = calib_io.load_rig(a.calib or os.path.join(os.path.dirname(os.path.abspath(a.scan)), "calib.json"), urdf=None, allow_failed=True)
        truth = Truth(a.truth, rig)
        parts, man = load_parts(a.scan, truth.L)
        M, moves = camera_move(rig, man, truth)
    except (OSError, ValueError, KeyError, zipfile.BadZipFile, Unreadable) as e:
        print(f"CANNOT READ: {type(e).__name__}: {e}")
        return 2
    res, (pieces, pts) = score(truth, parts, M, moves, man.get("physics"))
    print(report(res))
    if a.json:
        with open(a.json, "w") as f:
            json.dump(res, f, indent=1)
    if a.sheet:
        sheet(a.sheet, res, truth, pieces, pts)
    return 0


if __name__ == "__main__":
    sys.exit(main())
