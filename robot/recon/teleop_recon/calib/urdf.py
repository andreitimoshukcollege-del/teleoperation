"""The JetRover's URDF: forward kinematics (batched, numpy) and its visual meshes by link.

Joint vector (6): yaw, proximal, distal, wrist, roll, gripper -- the joint-state readings; offsets (radians, same order)
are added. The fingers are frozen (the real jaws do not follow motor 10, calib4 2026-12-15): the prismatic joints sit at
FINGER_FIXED_M whatever the reading. The DaBai and its bracket are not in the URDF: `camera_box` adds a box around the
wrist depth camera (the spike's: camera frame lo (-0.04, -0.02, -0.035), hi (0.07, 0.02, 0.004) m) as link "camera_box"
attached to wrist_link.
"""
import os
import xml.etree.ElementTree as ET

import numpy as np

from .geom import rot_axis

URDF = os.path.normpath(os.path.join(os.path.dirname(__file__), "..", "..", "..", "jetrover", "urdf", "jetrover.urdf"))
LINKS = ("base_link", "turntable", "proximal_link", "distal_link", "wrist_link", "gripper_link", "left_finger",
         "right_finger", "camera_box")
JOINT_SLOT = {"base_yaw": 0, "proximal": 1, "distal": 2, "wrist": 3, "roll": 4, "gripper": 5, "gripper_mirror": 5}
ARM_LINKS = ("proximal_link", "distal_link")          # the green links: the outline check
MOVING_LINKS = ("proximal_link", "distal_link", "wrist_link", "camera_box")  # rigid, trusted, move with the joints
GRIPPER_LINKS = ("gripper_link", "left_finger", "right_finger")  # wrong in the URDF: masked, never fitted
FINGER_FIXED_M = 0.0
BOX_LO, BOX_HI = np.array([-0.04, -0.02, -0.035]), np.array([0.07, 0.02, 0.004])


def _origin_T(o):
    T = np.eye(4)
    if o is None:
        return T
    x, y, z = (float(v) for v in o.get("xyz", "0 0 0").split())
    r, p, w = (float(v) for v in o.get("rpy", "0 0 0").split())
    T[:3, :3] = rot_axis((0, 0, 1), w) @ rot_axis((0, 1, 0), p) @ rot_axis((1, 0, 0), r)
    T[:3, 3] = (x, y, z)
    return T


def load_obj(path):
    V, F = [], []
    with open(path) as f:
        for line in f:
            if line.startswith("v "):
                V.append([float(x) for x in line.split()[1:4]])
            elif line.startswith("f "):
                idx = [int(tok.split("/")[0]) for tok in line.split()[1:]]
                idx = [i - 1 if i > 0 else len(V) + i for i in idx]
                for k in range(1, len(idx) - 1):
                    F.append([idx[0], idx[k], idx[k + 1]])
    return np.asarray(V, float).reshape(-1, 3), np.asarray(F, np.int64).reshape(-1, 3)


def box_mesh(lo, hi):
    V = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])], float)
    F = np.array([[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1], [2, 3, 7], [2, 7, 6], [0, 2, 6],
                  [0, 6, 4], [1, 5, 7], [1, 7, 3]])
    return V, F


class Robot:
    def __init__(self, urdf=URDF, X_depth=None):
        """X_depth: T_wrist_depth (4x4), places the camera box; None leaves the box out."""
        root = ET.parse(urdf).getroot()
        self.joints = {}
        for j in root.findall("joint"):
            ax, lim = j.find("axis"), j.find("limit")
            self.joints[j.find("child").get("link")] = (
                j.get("name"), j.find("parent").get("link"), _origin_T(j.find("origin")),
                np.array([float(v) for v in (ax.get("xyz") if ax is not None else "1 0 0").split()]), j.get("type"),
                (float(lim.get("lower")), float(lim.get("upper"))) if lim is not None else (-1e9, 1e9))
        self.meshes = {}
        d = os.path.dirname(urdf)
        for link in root.findall("link"):
            name = link.get("name")
            for vis in link.findall("visual"):
                V, F = load_obj(os.path.join(d, vis.find("geometry/mesh").get("filename")))
                To = _origin_T(vis.find("origin"))
                self.meshes.setdefault(name, []).append((V @ To[:3, :3].T + To[:3, 3], F))
        self.X_depth = None if X_depth is None else np.asarray(X_depth, float)
        if self.X_depth is not None:
            self.joints["camera_box"] = ("camera_box", "wrist_link", self.X_depth, np.array([1.0, 0, 0]), "fixed", (0, 0))
            self.meshes["camera_box"] = [box_mesh(BOX_LO, BOX_HI)]

    def decimate(self, grid=0.0015):
        """Vertex clustering on every mesh (merge vertices in grid-sized cells, drop collapsed faces): fewer triangles
        for rendering, outline moved by at most ~grid. Returns self."""
        for link, parts in self.meshes.items():
            out = []
            for V, F in parts:
                key = np.floor(V / grid).astype(np.int64)
                _, first, inv_ = np.unique(key, axis=0, return_index=True, return_inverse=True)
                inv_ = inv_.reshape(-1)
                sums = np.zeros((len(first), 3))
                np.add.at(sums, inv_, V)
                cnt = np.bincount(inv_, minlength=len(first))[:, None]
                V2 = sums / cnt
                F2 = inv_[F]
                F2 = F2[(F2[:, 0] != F2[:, 1]) & (F2[:, 1] != F2[:, 2]) & (F2[:, 0] != F2[:, 2])]
                _, ui = np.unique(np.sort(F2, axis=1), axis=0, return_index=True)
                F2 = F2[np.sort(ui)]
                out.append((V2, F2))
            self.meshes[link] = out
        return self

    def fk(self, q, offsets=None):
        """{link: (B, 4, 4) T_base_link} at readings q (B, 6) (or (6,) -> B = 1), offsets (6,) radians added."""
        q = np.atleast_2d(np.asarray(q, float))[:, :6]
        if offsets is not None:
            q = q + np.asarray(offsets, float)[:6][None]
        B = len(q)
        out = {"base_link": np.broadcast_to(np.eye(4), (B, 4, 4)).copy()}

        def get(link):
            if link in out:
                return out[link]
            name, parent, To, axis, typ, (lo, hi) = self.joints[link]
            Tj = np.broadcast_to(np.eye(4), (B, 4, 4)).copy()
            if typ in ("revolute", "continuous"):
                a = axis / np.linalg.norm(axis)
                th = q[:, JOINT_SLOT[name]]
                K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
                Tj[:, :3, :3] = (np.eye(3)[None] + np.sin(th)[:, None, None] * K[None]
                                 + (1 - np.cos(th))[:, None, None] * (K @ K)[None])
            elif typ == "prismatic":
                Tj[:, :3, 3] = axis * min(max(FINGER_FIXED_M, lo), hi)
            out[link] = get(parent) @ To[None] @ Tj
            return out[link]

        for link in self.joints:
            get(link)
        return out

    def mesh(self, links):
        """(V (n, 3) link frame, F (m, 3), link index per vertex into `links`)."""
        Vs, Fs, Ls, n = [], [], [], 0
        for li, link in enumerate(links):
            for V, F in self.meshes.get(link, []):
                Vs.append(V)
                Fs.append(F + n)
                Ls.append(np.full(len(V), li))
                n += len(V)
        if not Vs:
            return np.zeros((0, 3)), np.zeros((0, 3), np.int64), np.zeros(0, int)
        return np.vstack(Vs), np.vstack(Fs), np.concatenate(Ls)

    def surface_samples(self, links, spacing=0.004, seed=0):
        """Points on the links' visual surfaces, about one per spacing^2 of area, with their face normals:
        (P (n, 3) link frame, N (n, 3), link index (n,)). Seeded: the same call gives the same points."""
        rng = np.random.default_rng(seed)
        Ps, Ns, Ls = [], [], []
        for li, link in enumerate(links):
            for V, F in self.meshes.get(link, []):
                A, B, C = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
                cr = np.cross(B - A, C - A)
                area = 0.5 * np.linalg.norm(cr, axis=1)
                ok = area > 1e-12
                A, B, C, cr, area = A[ok], B[ok], C[ok], cr[ok], area[ok]
                n = rng.poisson(area / spacing ** 2)
                idx = np.repeat(np.arange(len(area)), n)
                r1, r2 = rng.random(len(idx)), rng.random(len(idx))
                s = np.sqrt(r1)
                P = (1 - s)[:, None] * A[idx] + (s * (1 - r2))[:, None] * B[idx] + (s * r2)[:, None] * C[idx]
                Ps.append(P)
                Ns.append(cr[idx] / (2 * area[idx])[:, None])
                Ls.append(np.full(len(idx), li))
        return np.vstack(Ps), np.vstack(Ns), np.concatenate(Ls)

    def support_z(self):
        """z (base frame) of the plane the robot stands on: the lowest point of base_link's meshes."""
        return float(min(V[:, 2].min() for V, _ in self.meshes["base_link"]))


def posed(fk, links, P, L):
    """Points P (n, 3) in their links' frames (link index L into links) -> base frame for each pose: (B, n, 3)."""
    B = len(fk["base_link"])
    out = np.empty((B, len(P), 3))
    for li, link in enumerate(links):
        m = L == li
        if m.any():
            T = fk[link]
            out[:, m] = np.einsum("bij,nj->bni", T[:, :3, :3], P[m]) + T[:, None, :3, 3]
    return out
