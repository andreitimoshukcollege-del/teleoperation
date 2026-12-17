"""URDF forward kinematics of the JetRover arm and the meshes used to mask the robot out of the camera frames.

Joint vector order (slots): yaw (motor 1), proximal (2), distal (3), wrist (4), roll (5), gripper (10). Readings are
RobotHost's (jlog FR lines); the calibration's joint offsets are added before FK.

Two corrections to the URDF, both measured (calib4, 2026-12-15):
- The URDF fingers are not this robot's: the real pads end at x 0.133-0.140 m in wrist_link, the URDF's at 0.163, and
  motor 10 does not move the jaws in the footage. The finger joints are frozen and their meshes replaced by the fitted
  gripper model (three slabs: two fingers and the bracket, rigid with the wrist camera; data/gripper_model.obj, in
  gripper_link, which equals wrist_link at roll 0). The gripper_link faces the wrist camera sees are dropped.
- The wrist camera (DaBai) and its bracket are not in the URDF: a box around the depth camera, in wrist_link.
"""
import os
import xml.etree.ElementTree as ET
import numpy as np

from .geom import inv, rot, rpy_T, apply

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_URDF = os.path.normpath(os.path.join(HERE, "..", "..", "jetrover", "urdf", "jetrover.urdf"))
GRIPPER_MODEL = os.path.join(HERE, "data", "gripper_model.obj")
MOTORS = (1, 2, 3, 4, 5, 10)
SLOT_OF_JOINT = {"base_yaw": 0, "proximal": 1, "distal": 2, "wrist": 3, "roll": 4, "gripper": 5, "gripper_mirror": 5}
LINKS = ["base_link", "turntable", "proximal_link", "distal_link", "wrist_link", "gripper_link", "left_finger",
         "right_finger", "gripper_model"]
# "gripper_model" is not a URDF link: the fitted gripper, carried by gripper_link
# URDF parts that move with the wrist camera. Left out of wrist-frame robot renders (the camera sits inside the DaBai
# box; the gripper model, also rigid with the camera, stays in)
RIGID_WITH_WRIST_CAMERA = ("wrist_link", "gripper_link", "left_finger", "right_finger")
DABAI_BOX = (np.array([-0.04, -0.02, -0.035]), np.array([0.07, 0.02, 0.004]))  # depth-camera frame, metres


def load_obj(path):
    """(V (n,3), F (m,3)) of a Wavefront OBJ (polygons fanned into triangles; extra vertex columns ignored)."""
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
    return np.array(V, float).reshape(-1, 3), np.array(F, np.int64).reshape(-1, 3)


def box_mesh(lo, hi):
    V = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])], float)
    F = np.array([[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1], [2, 3, 7], [2, 7, 6], [0, 2, 6],
                  [0, 6, 4], [1, 5, 7], [1, 7, 3]])
    return V, F


def _origin(o):
    if o is None:
        return np.eye(4)
    return rpy_T([float(v) for v in o.get("xyz", "0 0 0").split()], [float(v) for v in o.get("rpy", "0 0 0").split()])


class Robot:
    """FK and masking meshes. offsets_rad: (6,) added to readings (slot order). X_depth: T_wrist_link_depth of the wrist
    camera (for its box), T_link_color: T_wrist_link_colour (to drop the gripper faces it sees), color_K/size likewise."""

    def __init__(self, urdf=REPO_URDF, offsets_rad=None, X_depth=None, T_link_color=None, color_K=None,
                 color_size=None, gripper_model=GRIPPER_MODEL, frozen_gripper=0.0):
        root = ET.parse(urdf).getroot()
        self.urdf = urdf
        self.offsets = np.zeros(6) if offsets_rad is None else np.asarray(offsets_rad, float).reshape(6)
        self.frozen_gripper = float(frozen_gripper)
        self.joints = {}
        for j in root.findall("joint"):
            ax = j.find("axis")
            lim = j.find("limit")
            self.joints[j.find("child").get("link")] = (
                j.get("name"), j.find("parent").get("link"), _origin(j.find("origin")),
                np.array([float(v) for v in (ax.get("xyz") if ax is not None else "1 0 0").split()]), j.get("type"),
                (float(lim.get("lower")), float(lim.get("upper"))) if lim is not None else (-1e9, 1e9))
        self.meshes = {}  # link -> [(V link frame, F)]
        self.colours = {}  # link -> [rgb 0..1 per mesh in self.meshes[link]] (the URDF's material colour; drawing only)
        d = os.path.dirname(urdf)
        for link in root.findall("link"):
            name = link.get("name")
            if name in ("left_finger", "right_finger") and gripper_model:
                continue
            for vis in link.findall("visual"):
                g = vis.find("geometry/mesh")
                if g is None:
                    continue
                V, F = load_obj(os.path.join(d, g.get("filename")))
                self.meshes.setdefault(name, []).append((apply(_origin(vis.find("origin")), V), F))
                c = vis.find("material/color")
                self.colours.setdefault(name, []).append(
                    np.array([float(v) for v in c.get("rgba").split()[:3]]) if c is not None else np.full(3, 0.5))
        if gripper_model:
            Vg, Fg = load_obj(gripper_model)
            if T_link_color is not None and color_K is not None and "gripper_link" in self.meshes:
                self.meshes["gripper_link"] = [self._drop_seen(V, F, inv(T_link_color), color_K, color_size)
                                               for V, F in self.meshes["gripper_link"]]
            self.meshes["gripper_model"] = [(Vg, Fg)]
            self.colours["gripper_model"] = [np.array([0.07, 0.072, 0.078])]
        if X_depth is not None:
            V, F = box_mesh(*DABAI_BOX)
            self.meshes.setdefault("wrist_link", []).append((apply(X_depth, V), F))
            self.colours.setdefault("wrist_link", []).append(np.array([0.12, 0.12, 0.13]))

    @staticmethod
    def _drop_seen(V, F, T_cam_link, K, size):
        """Faces of a gripper_link mesh whose centre lies in the wrist colour camera's image, in front of it, dropped."""
        w, h = size
        c = apply(T_cam_link, V[F].mean(1))
        z = np.maximum(c[:, 2], 1e-6)
        u, v = K[0, 0] * c[:, 0] / z + K[0, 2], K[1, 1] * c[:, 1] / z + K[1, 2]
        seen = (c[:, 2] > 0.01) & (u >= 0) & (u < w) & (v >= 0) & (v < h)
        return V, F[~seen]

    def link_transforms(self, q):
        """{link: T_base_link} at readings q (6,), offsets added; the finger joints frozen."""
        q = np.asarray(q, float)[:6] + self.offsets
        out = {"base_link": np.eye(4)}

        def get(link):
            if link in out:
                return out[link]
            name, parent, To, axis, typ, (lo, hi) = self.joints[link]
            Tj = np.eye(4)
            if typ == "revolute" or typ == "continuous":
                Tj[:3, :3] = rot(axis, q[SLOT_OF_JOINT[name]])
            elif typ == "prismatic":
                Tj[:3, 3] = axis * min(max(self.frozen_gripper, lo), hi)
            out[link] = get(parent) @ To @ Tj
            return out[link]

        for link in LINKS:
            if link in self.joints or link == "base_link":
                get(link)
        out["gripper_model"] = out.get("gripper_link", np.eye(4))
        return out

    def mesh_arrays(self, exclude=()):
        """Concatenated mesh: V (n,3) in link frames, F (m,3), link index per vertex (into LINKS)."""
        Vs, Fs, Ls, n = [], [], [], 0
        for li, link in enumerate(LINKS):
            if link in exclude:
                continue
            for V, F in self.meshes.get(link, []):
                Vs.append(V)
                Fs.append(F + n)
                Ls.append(np.full(len(V), li))
                n += len(V)
        return np.vstack(Vs), np.vstack(Fs), np.concatenate(Ls)

    def mesh_colours(self, exclude=()):
        """rgb 0..1 per vertex of mesh_arrays(exclude): the URDF's material colours (for drawing the robot only)."""
        Cs = []
        for link in LINKS:
            if link in exclude:
                continue
            cols = self.colours.get(link, [])
            for k, (V, _) in enumerate(self.meshes.get(link, [])):
                Cs.append(np.tile(cols[k] if k < len(cols) else np.full(3, 0.5), (len(V), 1)))
        return np.vstack(Cs)

    def posed(self, q, exclude=()):
        """(V base frame, F) of the robot at readings q."""
        V, F, L = self.mesh_arrays(exclude)
        T = self.link_transforms(q)
        Ts = np.stack([T.get(l, np.eye(4)) for l in LINKS])[L]
        return np.einsum("nij,nj->ni", Ts[:, :3, :3], V) + Ts[:, :3, 3], F

    def links_at_zero(self):
        """T_base_link of every link with every joint 0 and no offsets (pure URDF)."""
        saved, self.offsets = self.offsets, np.zeros(6)
        try:
            return self.link_transforms(np.zeros(6))
        finally:
            self.offsets = saved
