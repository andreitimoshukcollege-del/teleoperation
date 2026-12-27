"""What each pixel of a camera sees, exactly: rays cast at the very meshes that are the truth (Open3D's RaycastingScene).

Two meshes: the world that stands still, and the robot, whose links are put at their places for each picture. A fixed
camera's view of the still world is cast once and kept. Rays are (x, y, 1), so a hit's distance along the ray is its depth.
"""
from __future__ import annotations

from dataclasses import dataclass, fields, replace

import numpy as np

# the arm's camera sits inside its own box, and the scan draws none of these in its pictures (urdf.RIGID_WITH_WRIST_CAMERA)
BEHIND_ARM_CAMERA = ("wrist_link", "gripper_link", "left_finger", "right_finger")
# four places in a pixel, none above or beside another
CORNERS = np.float32([(-1, -3), (3, -1), (1, 3), (-3, 1)]) / 8


@dataclass
class Layers:
    z: np.ndarray       # (h, w) float32 metres, 0 = nothing there
    cos: np.ndarray     # between the ray and the surface's normal
    body: np.ndarray    # int16, -1 none
    part: np.ndarray
    rgb: np.ndarray     # (h, w, 3) uint8, the surface's own colour
    ir: np.ndarray      # float32 0..1
    uv: np.ndarray      # (h, w, 2)
    normal: np.ndarray  # (h, w, 3) base frame, towards the camera
    lamp: object = None  # (h, w) light of the lamp on the surface, 0..1, 0 in its shadow; only with cast(lamp=)
    bright: object = None  # (h, w) times more light than rgb says; None: nothing here does


def edges(L, K, turn_deg=20.0, jump_m=0.002):
    """(h, w) bool: pixels beside one that shows another thing or part, lies deeper than the surface's own slope says, or faces
    another way."""
    c = np.clip(L.cos, 0.05, 1)
    slope, m = L.z / np.float32(K[0, 0]) * np.sqrt(1 / c ** 2 - 1), np.zeros(L.z.shape, bool)
    for a, b in ((np.s_[1:], np.s_[:-1]), (np.s_[:, 1:], np.s_[:, :-1])):
        d = (L.body[a] != L.body[b]) | (L.part[a] != L.part[b]) | (np.abs(L.z[a] - L.z[b]) > 3 * np.maximum(slope[a], slope[b]) + jump_m)
        d |= ((L.normal[a] * L.normal[b]).sum(-1) < np.cos(np.radians(turn_deg))) & (L.body[a] >= 0)
        m[a] |= d
        m[b] |= d
    return m


def ir_guess(rgb):
    """Brightness at 850 nm from a colour 0..1: dyes let near infrared through, so the brightest channel counts most."""
    return np.clip(0.12 + 0.75 * rgb.max(-1), 0, 1)


def _brighter(rgb, k):
    """Colours 0..1 that send back k times the light, as far as a colour can."""
    return np.minimum((np.maximum(rgb, 0) ** 2.2 * k[:, None]) ** (1 / 2.2), 1)


class _Mesh:
    """Parts put together: tables by triangle, and the pictures in ever smaller copies in one long list of pixels."""

    def __init__(self, bodies, first=0):
        V, F, L, self.links, k = [], [], [], [], 0
        cols = {n: [] for n in ("body", "part", "mat", "uv", "dens")}
        self.tex, self.start, self.shape, self.irs, self.bright, at, nmat = [], [], [], [], [], 0, 0
        for bi, b in enumerate(bodies):
            li = self.links.index(b.link) if b.link in self.links else len(self.links)
            if li == len(self.links):
                self.links.append(b.link)
            for pi, p in enumerate(b.parts):
                P = p.V if b.T is None else p.V @ b.T[:3, :3].T + b.T[:3, 3]
                V.append(P), F.append(p.F + k), L.append(np.full(len(P), li))
                k += len(P)
                im = p.material.texture
                if im is None or p.UV is None:
                    im = np.full((1, 1, 3), np.round(np.asarray(p.material.colour) * 255), np.uint8)
                elif isinstance(im, str):
                    from PIL import Image

                    im = np.asarray(Image.open(im).convert("RGB"))
                uv = np.zeros((len(p.F), 3, 2)) if p.UV is None else np.asarray(p.UV, float)
                t = p.V[p.F]
                area = np.linalg.norm(np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]), axis=1)
                a, c = uv[:, 1] - uv[:, 0], uv[:, 2] - uv[:, 0]
                px = np.abs(a[:, 0] * c[:, 1] - a[:, 1] * c[:, 0]) * im.shape[0] * im.shape[1]
                for n, x in zip(cols, (np.full(len(t), bi + first), np.full(len(t), pi), np.full(len(t), nmat), uv, np.sqrt(px / np.maximum(area, 1e-14)))):
                    cols[n].append(x)
                st, sh, f = [], [], im.astype(np.float32)
                while True:
                    self.tex.append(np.round(f).astype(np.uint8).reshape(-1, 3)), st.append(at), sh.append(f.shape[:2])
                    at += f.shape[0] * f.shape[1]
                    if min(f.shape[:2]) < 8 or len(st) == 10:
                        break
                    f = f[:f.shape[0] // 2 * 2, :f.shape[1] // 2 * 2]
                    f = (f[::2, ::2] + f[1::2, ::2] + f[::2, 1::2] + f[1::2, 1::2]) / 4
                self.start.append(st + st[-1:] * (10 - len(st))), self.shape.append(sh + sh[-1:] * (10 - len(sh)))
                self.irs.append(np.nan if p.material.ir is None else float(p.material.ir))
                self.bright.append(float(p.material.bright))
                nmat += 1
        self.V, self.F, self.L = np.vstack(V), np.vstack(F).astype(np.uint32), np.concatenate(L)
        self.body, self.part, self.mat = (np.concatenate(cols[n]).astype(np.int32) for n in ("body", "part", "mat"))
        self.uv, self.dens = np.concatenate(cols["uv"]).astype(np.float32), np.concatenate(cols["dens"]).astype(np.float32)
        self.tex, self.start, self.shape, self.irs = np.concatenate(self.tex), np.array(self.start), np.array(self.shape), np.array(self.irs, np.float32)
        self.bright = np.array(self.bright, np.float32) if set(self.bright) != {1.0} else None

    def scene(self, link_T=None, without=()):
        import open3d as o3d

        V, F, ids = self.V, self.F, None
        if link_T is not None:
            T = np.stack([link_T[n] for n in self.links])[self.L]
            V = np.einsum("nij,nj->ni", T[:, :3, :3], V) + T[:, :3, 3]
            if without:
                ids = np.flatnonzero(~np.isin(self.L[F[:, 0]], [i for i, n in enumerate(self.links) if n in without]))
                F = F[ids]
        s = o3d.t.geometry.RaycastingScene(nthreads=1)
        s.add_triangles(o3d.core.Tensor(V.astype(np.float32)), o3d.core.Tensor(F))
        return s, ids

    def colour(self, tri, uv, px_m):
        """The picture's colour at texture coordinates uv, from the copy whose pixels are about px_m (metres) wide."""
        m = self.mat[tri]
        lv = np.clip(np.round(np.log2(np.maximum(self.dens[tri] * px_m, 1e-6))), 0, 9).astype(int)
        at, sh = self.start[m, lv], self.shape[m, lv]
        x, y = (uv[:, 0] % 1) * sh[:, 1] - 0.5, ((1 - uv[:, 1]) % 1) * sh[:, 0] - 0.5
        i, j = np.floor(x).astype(int), np.floor(y).astype(int)
        fx, fy = (x - i)[:, None].astype(np.float32), (y - j)[:, None].astype(np.float32)
        i0, i1, j0, j1 = i % sh[:, 1], (i + 1) % sh[:, 1], (j % sh[:, 0]) * sh[:, 1], ((j + 1) % sh[:, 0]) * sh[:, 1]
        t = self.tex
        return (t[at + j0 + i0] * (1 - fx) + t[at + j0 + i1] * fx) * (1 - fy) + (t[at + j1 + i0] * (1 - fx) + t[at + j1 + i1] * fx) * fy


def _tensor(a):
    import open3d as o3d

    return o3d.core.Tensor(np.ascontiguousarray(a, np.float32))


def _free(scene, P, light, near=1e-3):
    """Which points see the light: nothing between them, from a thousandth of the way on."""
    r = np.empty((len(P), 6), np.float32)
    r[:, :3], r[:, 3:] = P, np.asarray(light) - P
    return ~scene.test_occlusions(_tensor(r), near, 1.0, nthreads=1).numpy()


class World:
    def __init__(self, bodies):
        self.bodies = list(bodies)
        still = [b for b in self.bodies if b.link is None]
        self.bodies = still + [b for b in self.bodies if b.link is not None]
        self.still = _Mesh(still)
        self.robot = _Mesh(self.bodies[len(still):], len(still)) if len(still) < len(self.bodies) else None
        self.still_scene = self.still.scene()[0]
        self._views, self._posed, self._fronts, self._fine = {}, (None, None), (None, None), {}

    def posed(self, link_T):
        """The robot's scene at these places (the last one is kept)."""
        if self._posed[0] is not link_T:
            self._posed = (link_T, self.robot.scene(link_T)[0])
        return self._posed[1]

    def _view(self, mesh, scene, ids, o, D, camera):
        """Layers of one mesh, and the points hit; D: each pixel's ray in the base frame."""
        h, w = D.shape[:2]
        r = np.empty((h, w, 6), np.float32)
        r[..., :3], r[..., 3:] = o, np.nan_to_num(D)
        a = scene.cast_rays(_tensor(r), nthreads=1)
        z = a["t_hit"].numpy().copy()
        hit = np.isfinite(z) & np.isfinite(D[..., 0])
        z[~hit] = 0
        L = Layers(z, np.zeros((h, w), np.float32), np.full((h, w), -1, np.int16), np.full((h, w), -1, np.int16), np.zeros((h, w, 3), np.uint8),
                   np.zeros((h, w), np.float32), np.zeros((h, w, 2), np.float32), np.zeros((h, w, 3), np.float32))
        tri = a["primitive_ids"].numpy()[hit].astype(np.int64)
        tri = tri if ids is None else ids[tri]
        N, d, zh = a["primitive_normals"].numpy()[hit], D[hit], z[hit]
        c = -(N * d).sum(1) / np.linalg.norm(d, axis=1)
        N[c < 0] *= -1
        c = np.abs(c)
        b = a["primitive_uvs"].numpy()[hit]
        T = mesh.uv[tri]
        uv = T[:, 0] + b[:, :1] * (T[:, 1] - T[:, 0]) + b[:, 1:] * (T[:, 2] - T[:, 0])
        rgb = mesh.colour(tri, uv, zh / camera.K[0, 0] / np.sqrt(np.maximum(c, 0.05)))
        ir = mesh.irs[mesh.mat[tri]]
        L.cos[hit], L.body[hit], L.part[hit], L.rgb[hit], L.uv[hit], L.normal[hit] = c, mesh.body[tri], mesh.part[tri], np.round(rgb), uv, N
        own = rgb / 255
        if mesh.bright is not None:
            k = mesh.bright[mesh.mat[tri]]
            L.bright = np.ones((h, w), np.float32)
            L.bright[hit] = k
            own = np.where(k[:, None] != 1, _brighter(own, k), own)
        L.ir[hit] = np.where(np.isnan(ir), ir_guess(own), ir)
        return L

    def cast(self, camera, T_base_cam, link_T=None, rays=None, lamp=None):
        """Layers of a camera (its rays() given or worked out) at a place; link_T: scene.link_poses at TRUE joints, None:
        without the robot. lamp: where the lamp stands (3,), for ``Layers.lamp``."""
        fixed = camera.parent == "base"
        key = (camera.name, camera.size, camera.K.tobytes(), np.asarray(T_base_cam).tobytes(), None if lamp is None else tuple(lamp))
        o = np.asarray(T_base_cam)[:3, 3]
        if fixed and key in self._views:
            D, S, P = self._views[key]
        else:
            D = ((camera.rays() if rays is None else rays) @ np.asarray(T_base_cam)[:3, :3].T).astype(np.float32)
            S, P = self._standing(o, D, camera, lamp)
            if fixed:
                self._views[key] = (D, S, P)
        return self._with_robot(S, P, o, D, camera, link_T, lamp)

    def fine(self, camera, T_base_cam, L, link_T=None, rays=None, lamp=None):
        """((h, w) bool, (n, 4) Layers, (n, 4, 3) rays in the base frame): four looks into each pixel of L (``cast``'s, with the same
        camera, place and lamp) that has an edge, for its colour. What stands still is kept for a fixed camera."""
        r, T = camera.rays() if rays is None else rays, np.asarray(T_base_cam)
        h, w = L.z.shape
        good = np.isfinite(r).all(-1)

        def looks(m):
            j, i = np.nonzero(m)
            step = [np.nan_to_num((r[b] - r[a]) / np.maximum(n, 1)[:, None], nan=0.0) for a, b, n in (
                ((j, np.maximum(i - 1, 0)), (j, np.minimum(i + 1, w - 1)), np.minimum(i + 1, w - 1) - np.maximum(i - 1, 0)),
                ((np.maximum(j - 1, 0), i), (np.minimum(j + 1, h - 1), i), np.minimum(j + 1, h - 1) - np.maximum(j - 1, 0)))]
            return ((r[j, i][:, None] + CORNERS[:, :1] * step[0][:, None] + CORNERS[:, 1:] * step[1][:, None]) @ T[:3, :3].T).astype(np.float32)

        m, o = edges(L, camera.K) & good, T[:3, 3]
        D = looks(m)
        if camera.parent == "base":
            key = (camera.name, camera.size, camera.K.tobytes(), T.tobytes(), None if lamp is None else tuple(lamp))
            if key not in self._fine:
                m0 = edges(self.cast(camera, T, None, rays, lamp), camera.K) & good
                at = np.full((h, w), -1)
                at[m0] = np.arange(m0.sum())
                self._fine[key] = (at, *self._standing(o, looks(m0), camera, lamp))
            at, S0, P0 = self._fine[key]
            at = at[m]
            S1, P1 = self._standing(o, D[at < 0], camera, lamp)     # edges of the robot over what is plain without it
            n0 = len(S0.z)
            at[at < 0] = n0 + np.arange((at < 0).sum())
            put = lambda a, b: None if a is None else np.concatenate([a, b])[at]
            S, P = Layers(**{f.name: put(getattr(S0, f.name), getattr(S1, f.name)) for f in fields(Layers)}), put(P0, P1)
        else:
            S, P = self._standing(o, D, camera, lamp)
        return m, self._with_robot(S, P, o, D, camera, link_T, lamp), D

    def _standing(self, o, D, camera, lamp):
        """The still world along the rays D, and with a lamp the points hit."""
        S, P = self._view(self.still, self.still_scene, None, o, D, camera), None
        if lamp is not None:
            P = o + D * S.z[..., None]
            S.lamp = np.zeros_like(S.z)
            S.lamp[S.z > 0] = self._lit(P[S.z > 0], S.normal[S.z > 0], lamp, self.still_scene)
        return S, P

    def _front(self, link_T):
        """The robot as the arm's own camera sees it (the last one is kept)."""
        if self._fronts[0] is not link_T:
            self._fronts = (link_T, self.robot.scene(link_T, BEHIND_ARM_CAMERA))
        return self._fronts[1]

    def _with_robot(self, S, P, o, D, camera, link_T, lamp):
        if link_T is None or self.robot is None:
            return replace(S)
        posed = self.posed(link_T)
        scene, ids = self._front(link_T) if camera.parent == "wrist_link" else (posed, None)
        R = self._view(self.robot, scene, ids, o, D, camera)
        near = (R.z > 0) & ((S.z == 0) | (R.z < S.z))
        out = {}
        for n in ("z", "cos", "body", "part", "rgb", "ir", "uv", "normal"):
            x = getattr(S, n).copy()
            x[near] = getattr(R, n)[near]
            out[n] = x
        L = Layers(**out)
        if S.bright is not None or R.bright is not None:
            L.bright = np.where(near, 1 if R.bright is None else R.bright, 1 if S.bright is None else S.bright).astype(np.float32)
        if lamp is not None:
            L.lamp = S.lamp.copy()
            m = (S.lamp > 0) & ~near
            L.lamp[m] *= _free(posed, P[m], lamp)
            Q = o + D[near] * R.z[near][:, None]
            L.lamp[near] = self._lit(Q, R.normal[near], lamp, self.still_scene) * _free(posed, Q + 1e-3 * R.normal[near], lamp)
        return L

    def _lit(self, P, N, lamp, scene):
        d = np.asarray(lamp) - P
        c = np.clip((N * d).sum(1) / np.linalg.norm(d, axis=1), 0, 1).astype(np.float32)
        m = c > 0
        c[m] *= _free(scene, (P + 1e-3 * N)[m], lamp)
        return c

    def blocked(self, points, light, link_T=None):
        """Which points (n, 3) do not see the point ``light``, for the still world or also the robot."""
        P = np.asarray(points, float)
        out = ~_free(self.still_scene, P, light)
        return out if link_T is None or self.robot is None else out | ~_free(self.posed(link_T), P, light)
