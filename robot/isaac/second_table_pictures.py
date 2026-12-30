"""The second table's pictures: what its two fixed cameras see when the arm and the things stand where its physics has them now.

They come from the maker of the simulated recordings (``scan_set.py``, ``scan_sets/``), with the same cameras, light, sensor errors and
noise as the recording the scan was built from. Only the places differ: a thing the physics can move is posed like a link of the arm
(``rays.World`` puts links at their places for each picture), so nothing in ``scan_sets/`` had to change for it.

Runs in the scan's own Python (Open3D, OpenCV); no Isaac.
"""
from __future__ import annotations

import argparse
import os
import sys
from dataclasses import dataclass, replace

for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")          # several processes draw at once
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import cv2  # noqa: E402
import numpy as np  # noqa: E402

import scan_set  # noqa: E402
from scan_sets import evening, femto, rays, rig as rig_mod, scene, sensors  # noqa: E402

SIDES = ("left", "right")
THING = "thing:"                            # a thing's link is this and its name: no link of the arm is called so
SEED = 400000                               # added to a picture's number: its noise is none of the recordings' (scan_set.SEEDS)
SAME_M = 5e-5                              # a thing none of whose corners went further than this stands where it stood
SETTLED_S = 60.0                            # the colour cameras' exposure has found its aim (colour.hunt)


def quaternion_matrix(x, y, z, w):
    n = np.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def pose_matrix(pose):
    """(4, 4) of x y z qx qy qz qw."""
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = quaternion_matrix(*pose[3:7]), pose[:3]
    return T


def _ray_tensor(o, d):
    import open3d as o3d

    r = np.empty((len(d), 6), np.float32)
    r[:, :3], r[:, 3:] = o, d
    return o3d.core.Tensor(r)


class QuickWorld(rays.World):
    """``rays.World`` for fixed cameras, several times as quick when little moves: the same pictures (a test compares them).

    Every link has a scene of its own, built once, and the rays are turned into the link's frame, where ``rays.World`` builds the moved
    robot anew for each picture. Only rays that can meet a link are cast at it: those in its box in the picture, or in the cone round it.
    A thing that rests is drawn once, with its shadow, into what each camera keeps of the still world (``settle``); from then on only the
    arm and what moves are drawn, and where their shadows fall. While the arm rests too, the whole picture is kept and only its noise is new.
    The physics never holds still to the last bit: what went less than SAME_M is taken to rest, and is drawn where it was.
    """

    def __init__(self, bodies):
        super().__init__(bodies)
        import open3d as o3d

        m, self.pieces, self._dirs = self.robot, [], (None, None)
        self.resting, self._last, self._base, self._bare = {}, {}, {}, {}   # by camera: {thing: pose} in what is kept; the last picture's poses; of the one being drawn; the world without things
        of = m.L[m.F[:, 0]]
        for i, name in enumerate(m.links):
            ids = np.flatnonzero(of == i)
            V, F = np.unique(m.F[ids], return_inverse=True)
            V = m.V[V].astype(np.float32)
            s = o3d.t.geometry.RaycastingScene(nthreads=1)
            s.add_triangles(o3d.core.Tensor(V), o3d.core.Tensor(F.reshape(-1, 3).astype(np.uint32)))
            lo, hi = V.min(0), V.max(0)
            corners = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])], float)
            mid = (lo + hi).astype(float) / 2
            self.pieces.append((name, s, ids, corners, mid, float(np.linalg.norm(V - mid, axis=1).max()) + 1e-3))
        self.corners = {p[0]: p[3] for p in self.pieces}

    def same(self, n, A, B):
        """Whether the link n stands at pose B where it stood at A."""
        return np.abs(self.corners[n] @ (A[:3, :3] - B[:3, :3]).T + A[:3, 3] - B[:3, 3]).max() < SAME_M

    def settle(self, camera, link_T):
        """Before a camera's picture: which things stand where its kept picture has them. One that left is taken out of it, one that stands
        where it stood in the last picture comes in; the still world is then drawn anew."""
        name, corners = camera.name, {n: c for n, c in self.corners.items() if n.startswith(THING)}

        def same(n, A):
            return A is not None and self.same(n, A, link_T[n])
        kept, last = self.resting.get(name, {}), self._last.get(name, {})
        now = {n: kept[n] if same(n, kept.get(n)) else link_T[n] for n in corners if same(n, kept.get(n)) or same(n, last.get(n))}
        self._last[name] = {n: link_T[n] for n in corners}
        if now.keys() != kept.keys() or any(now[n] is not kept[n] for n in now):
            self.resting[name] = now
            for of in (self._views, self._fine):
                for key in [k for k in of if k[0] == name]:
                    del of[key]
        self._base = self.resting.setdefault(name, {})

    def _standing(self, o, D, camera, lamp):
        if D.shape[:2] == (camera.size[1], camera.size[0]):     # the whole picture without any thing: once for each camera
            if camera.name not in self._bare:
                self._bare[camera.name] = super()._standing(o, D, camera, lamp)
            S, P = self._bare[camera.name]
        else:
            S, P = super()._standing(o, D, camera, lamp)
        if self._base:
            S, near, Q = self._put(S, P, o, D, camera, self._base, lamp)
            if P is not None:
                P = P.copy()
                P.reshape(-1, 3)[near] = Q
        return S, P

    @staticmethod
    def _cone(dirs, o, c, r):
        """Which unit directions from o can meet the ball (c, r)."""
        v = c - o
        far = float(np.linalg.norm(v))
        if far <= r:
            return np.arange(len(dirs))
        return np.flatnonzero(dirs @ (v / far).astype(np.float32) >= np.sqrt(1 - (r / far) ** 2) - 1e-5)

    def _shaded(self, P, dirs, lamp, link_T, among=None):
        """bool: which points a link (among: one of these) keeps the lamp's light from; dirs: from the lamp to each, unit."""
        out = np.zeros(len(P), bool)
        for name, scene_, _, _, mid, r in self.pieces:
            if name not in (link_T if among is None else among):
                continue
            T = link_T[name]
            i = self._cone(dirs, np.asarray(lamp, float), T[:3, :3] @ mid + T[:3, 3], r)
            i = i[~out[i]]
            if len(i):
                p = P[i]
                d = (np.asarray(lamp) - p) @ T[:3, :3]
                out[i] = scene_.test_occlusions(_ray_tensor((p - T[:3, 3]) @ T[:3, :3], d), 1e-3, 1.0, nthreads=1).numpy()
        return out

    @staticmethod
    def _towards(P, lamp):
        d = P - np.asarray(lamp, np.float32)
        return (d / np.maximum(np.linalg.norm(d, axis=-1, keepdims=True), 1e-9)).astype(np.float32)

    def _with_robot(self, S, P, o, D, camera, link_T, lamp):
        if link_T is None:
            return replace(S)
        return self._put(S, P, o, D, camera, {n: self._base.get(n, T) for n, T in link_T.items()}, lamp, link_T.keys() - self._base.keys())[0]

    def _put(self, S, P, o, D, camera, link_T, lamp, among=None):
        """(S with the links of link_T, or those among them, before it; which rays meet one; and where)."""
        shape, whole = S.z.shape, D.shape[:2] == (camera.size[1], camera.size[0])
        z = np.where(S.z > 0, S.z, np.inf).astype(np.float32).ravel()
        flat = np.nan_to_num(D.reshape(-1, 3))
        good = np.isfinite(D[..., 0]).ravel()
        dirs = None if whole else flat / np.maximum(np.linalg.norm(flat, axis=1, keepdims=True), 1e-9)
        tri, uvs, normals = np.full(z.size, -1, np.int64), np.zeros((z.size, 2), np.float32), np.zeros((z.size, 3), np.float32)
        for name, scene_, ids, corners, mid, r in self.pieces:
            if name not in (link_T if among is None else among):
                continue
            T = link_T[name]
            R, t = T[:3, :3], T[:3, 3]
            if whole:
                C = (corners @ R.T + t - camera.T_parent_cam[:3, 3]) @ camera.T_parent_cam[:3, :3]
                x0, y0, x1, y1 = 0, 0, *camera.size
                if C[:, 2].min() > 0.1:
                    p = camera.project(C)
                    more = 16 + 0.05 * float(np.ptp(p, 0).max())        # the lens bends the box's straight edges
                    (x0, y0), (x1, y1) = np.clip(p.min(0) - more, 0, camera.size).astype(int), np.clip(p.max(0) + more, 0, camera.size).astype(int)
                if x1 <= x0 or y1 <= y0:
                    continue
                i = (np.arange(y0, y1)[:, None] * camera.size[0] + np.arange(x0, x1)).ravel()
            else:
                i = self._cone(dirs, o, R @ mid + t, r)
            i = i[good[i]]
            if not len(i):
                continue
            a = scene_.cast_rays(_ray_tensor((o - t) @ R, flat[i] @ R), nthreads=1)
            hit = a["t_hit"].numpy()
            n = np.flatnonzero(hit < z[i])
            j = i[n]
            z[j], tri[j] = hit[n], ids[a["primitive_ids"].numpy()[n]]
            uvs[j], normals[j] = a["primitive_uvs"].numpy()[n], a["primitive_normals"].numpy()[n] @ R.T
        near = np.flatnonzero(tri >= 0)
        out = {n: getattr(S, n).copy() for n in ("z", "cos", "body", "part", "rgb", "ir", "uv", "normal")}
        m, tri, zn, d, N, b = self.robot, tri[near], z[near], flat[near], normals[near], uvs[near]
        c = -(N * d).sum(1) / np.maximum(np.linalg.norm(d, axis=1), 1e-9)
        N[c < 0] *= -1
        c = np.abs(c)
        U = m.uv[tri]
        uv = U[:, 0] + b[:, :1] * (U[:, 1] - U[:, 0]) + b[:, 1:] * (U[:, 2] - U[:, 0])
        rgb = m.colour(tri, uv, zn / camera.K[0, 0] / np.sqrt(np.maximum(c, 0.05)))
        own, bright = rgb / 255, None
        if m.bright is not None:
            bright = m.bright[m.mat[tri]]
            own = np.where(bright[:, None] != 1, rays._brighter(own, bright), own)
        ir = m.irs[m.mat[tri]]
        for n, x in dict(z=zn, cos=c, body=m.body[tri], part=m.part[tri], rgb=np.round(rgb), ir=np.where(np.isnan(ir), rays.ir_guess(own), ir), uv=uv, normal=N).items():
            out[n].reshape(z.size, *out[n].shape[len(shape):])[near] = x
        L, Q = rays.Layers(**out), (o + d * zn[:, None]).astype(np.float32)
        if S.bright is not None or bright is not None:
            L.bright = np.ones(shape, np.float32) if S.bright is None else S.bright.copy()
            L.bright.reshape(-1)[near] = 1 if bright is None else bright
        if lamp is not None:
            L.lamp = S.lamp.copy()
            lit = L.lamp.reshape(-1)
            lit[near] = 0
            i = np.flatnonzero(lit > 0)
            flatP = P.reshape(-1, 3)
            if whole:
                if self._dirs[0] is not P:
                    self._dirs = (P, self._towards(flatP, lamp))
                dirs = self._dirs[1][i]
            else:
                dirs = self._towards(flatP[i], lamp)
            lit[i[self._shaded(flatP[i], dirs, lamp, link_T, among)]] = 0
            light, up = self._lit(Q, N, lamp, self.still_scene), Q + 1e-3 * N
            k = np.flatnonzero(light > 0)
            light[k[self._shaded(up[k], self._towards(up[k], lamp), lamp, link_T)]] = 0
            lit[near] = light
        return L, near, Q


@dataclass
class Moment:
    """What a picture shows: the arm's TRUE joints (6,) and how far each movable thing went from its place in the recording, (4, 4)."""
    q: np.ndarray
    moved: dict

    def key(self):
        return self.q.tobytes() + b"".join(n.encode() + self.moved[n].tobytes() for n in sorted(self.moved))


class Pictures:
    def __init__(self, description, movable=(), quick=True):
        """description: the simulated table's (a path); movable: names of the bodies that the physics moves, the rest stands still; quick False: with ``rays.World`` itself."""
        a = argparse.Namespace(name="", perfect=False, no_arm_depth=True, thin=1)
        self.d = scan_set._setup(a, description)
        J = scan_set.J
        self.seed, self.rig, self.light, self.errors, self.streams = J["seed"], J["rig"], J["light"], J["errors"], J["stream"]
        self.bodies = J["bodies"]
        unknown = set(movable) - {b.name for b in self.bodies if b.kind == "object"}
        if unknown:
            raise ValueError(f"no such things on {description}: {sorted(unknown)}")
        self.movable = tuple(movable)
        for b in self.bodies:
            if b.name in self.movable:
                b.link = THING + b.name         # its mesh stays where the recording has it; the link's pose is how far it went
        cv2.setNumThreads(1)
        self.world = (QuickWorld if quick else rays.World)(self.bodies + J["robot"])
        self.own = femto.things(self.world, self.seed)
        self.rays = {f"{s}_{k}": self.rig[f"{s}_{k}"].rays() for s in SIDES for k in ("depth", "color")}
        self._links, self._layers = (None, None), {}

    def warm(self):
        """Casts what stands still once for each camera, so that the first picture is as quick as the others."""
        at = Moment(np.asarray(self.streams["still", "left_depth"].q[0], float), {n: np.eye(4) for n in self.movable})
        for s in SIDES:
            self.depth(s, at, 0)
            self.colour(s, at, 0)
        return at

    def links(self, at):
        """Every link's pose at that moment; the same object as long as nothing moved (``rays`` keeps by that)."""
        key = at.key()
        if self._links[0] != key:
            T = dict(scene.link_poses(at.q))
            T.update({THING + n: at.moved[n] for n in self.movable})
            old = self._links[1]
            if old and hasattr(self.world, "same") and all(self.world.same(n, old[n], T[n]) for n in self.world.corners):
                T = old
            self._links = (key, T)
        return self._links[1]

    def cast(self, name, at):
        """Layers of one camera, kept while nothing moves."""
        links = self.links(at)
        if self._layers.get(name, (None,))[0] is not links:
            cam = self.rig[name]
            lamp = self.light["lamp"] if name.endswith("color") else None
            if hasattr(self.world, "settle"):
                self.world.settle(cam, links)
            self._layers[name] = (links, self.world.cast(cam, cam.T_parent_cam, links, self.rays[name], lamp))
        return self._layers[name][1]

    def depth(self, side, at, k):
        """uint16 (576, 640) mm, 0 = no reading."""
        name = f"{side}_depth"
        return sensors.femto_depth(self.cast(name, at), self.rig[name], self.seed, SEED + k, self.rays[name], self.own)

    def colour(self, side, at, k):
        """uint8 (720, 1280, 3) RGB."""
        name = f"{side}_color"
        cam, L = self.rig[name], self.cast(name, at)
        if self._layers[name][0] is not self._layers.get("fine " + name, (None,))[0]:
            if hasattr(self.world, "settle"):
                self.world._base = self.world.resting[name]
            self._layers["fine " + name] = (self._layers[name][0], self.world.fine(cam, cam.T_parent_cam, L, self._layers[name][0], self.rays[name], self.light["lamp"]))
        where, near, D = self._layers["fine " + name][1]
        toward, fine = None, (where, near)
        if self.light.get("sheen"):
            def to(d):
                return -d / np.maximum(np.linalg.norm(d, axis=-1, keepdims=True), 1e-9)
            toward = to(np.nan_to_num(self.rays[name]) @ cam.T_parent_cam[:3, :3].T)
            if not hasattr(self, "gloss"):
                self.gloss = scan_set.arm_dcw.things(self.world)["gloss"]
            fine = (where, near, to(D), self.gloss[near.body, near.part])
        gloss = self.gloss[L.body, L.part] if self.light.get("sheen") else None
        label = f"still {name}"                 # the name the recording's still drew its lasting errors by
        noise = [sensors.frame_rng(self.seed, label, SEED + k - i) for i in range(3)]
        return sensors.colour(L, cam, noise[0], self.light, False, noise[1:], self.seed, label, SETTLED_S, None, toward, gloss, fine)

    def jpeg(self, side, at, k, quality=90):
        ok, b = cv2.imencode(".jpg", self.colour(side, at, k)[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, quality])
        if not ok:
            raise RuntimeError("the colour picture could not be packed")
        return b.tobytes()
