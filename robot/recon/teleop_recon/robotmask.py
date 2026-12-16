"""The robot masked out of the camera frames by kinematics (ADR 0040 amendment 3 item 1).

The posed URDF, with the calibration's joint offsets and the fitted gripper model in place of the URDF fingers, is
rendered into every frame. Measured pixels inside its silhouette, grown by 15 mm plus the arm's speed times the timing
uncertainty, and not clearly behind it, are dropped. The wrist camera rides on the arm: its renders leave out the URDF
links rigid with it (the camera sits inside its own box) but keep the gripper model, and a data-driven self-mask
(pixels with depth in under a quarter of the frames) covers what the model misses.
"""
import numpy as np
import torch
import torch.nn.functional as Fn

from .device import DEV
from . import raster
from .urdf import LINKS, RIGID_WITH_WRIST_CAMERA

GROW_M = 0.015
TIMING_SIGMA_S = 0.03
MARGIN_M = 0.03


def min_pool(x, r):
    """Min over a (2r+1)^2 window; x (B, h, w), inf = empty."""
    if r <= 0:
        return x
    y = -Fn.max_pool2d(-x[:, None], (1, 2 * r + 1), 1, (0, r))
    y = -Fn.max_pool2d(-y, (2 * r + 1, 1), 1, (r, 0))
    return y[:, 0]


def dilate(m, r):
    if r <= 0:
        return m
    return Fn.max_pool2d(m.float()[:, None], 2 * r + 1, 1, r)[:, 0] > 0


class RobotRaster:
    """Batched renders of the posed robot: metric depth (inf = no robot)."""

    def __init__(self, robot, exclude=()):
        V, F, L = robot.mesh_arrays(exclude)
        self.robot = robot
        self.V = torch.as_tensor(V, dtype=torch.float32, device=DEV)
        self.L = torch.as_tensor(L, device=DEV)
        self.F = torch.as_tensor(F, dtype=torch.int64, device=DEV)

    def link_T(self, qs):
        out = np.zeros((len(qs), len(LINKS), 4, 4), np.float32)
        for b, q in enumerate(qs):
            T = self.robot.link_transforms(q)
            for li, link in enumerate(LINKS):
                out[b, li] = T.get(link, np.eye(4))
        return torch.as_tensor(out, device=DEV)

    def posed(self, qs):
        T = self.link_T(qs)[:, self.L]
        return torch.einsum("bnij,nj->bni", T[..., :3, :3], self.V) + T[..., :3, 3]

    def depth(self, qs, T_cam_base, K, w, h):
        """qs (B, 6) readings, T_cam_base (B, 4, 4) numpy -> (B, h, w) depth, inf where no robot."""
        d, tri, _ = raster.render(self.posed(qs), self.F, np.asarray(T_cam_base), K, w, h)
        return torch.where(tri >= 0, d, torch.full_like(d, float("inf")))


def tip_speed(robot, joints, t, dt=0.1):
    """Linear speed (m/s) of the gripper tip at times t."""
    pts = []
    for tt in (np.asarray(t) - dt / 2, np.asarray(t) + dt / 2):
        q = joints(tt)
        pts.append(np.stack([robot.link_transforms(qq)["gripper_link"][:3, 3] for qq in q]))
    return np.linalg.norm(pts[1] - pts[0], axis=1) / dt


def grow_px(K, rob_depth, speed):
    """Growth in px per frame: (15 mm + speed * timing sigma) at the robot's median depth in that frame."""
    f = float(K[0, 0])
    out = []
    for b in range(rob_depth.shape[0]):
        z = rob_depth[b][torch.isfinite(rob_depth[b])]
        zm = float(z.median()) if z.numel() else 1.0
        out.append(int(np.ceil(f * (GROW_M + float(speed[b]) * TIMING_SIGMA_S) / max(zm, 0.1))))
    return out


def drop(d, rob_depth, r_px, margin=MARGIN_M):
    """Measured depth d (B, h, w) without the robot: pixels in the silhouette grown by r_px (per frame) whose depth is
    not behind the nearest robot surface there plus margin. Returns (depth, dropped mask)."""
    out, masks = [], []
    for b in range(d.shape[0]):
        near = min_pool(rob_depth[b:b + 1], r_px[b])[0]
        m = torch.isfinite(near) & ((d[b] < near + margin) | (d[b] <= 0))
        masks.append(m)
        out.append(torch.where(m, torch.zeros_like(d[b]), d[b]))
    return torch.stack(out), torch.stack(masks)


def self_mask_from_depth(valid_frac, grow=8, min_frac=0.25):
    """Wrist self-mask: pixels with depth in fewer than min_frac of the frames, grown (the gripper is too close to
    measure)."""
    m = (valid_frac < min_frac)[None]
    return dilate(m, grow)[0]


def wrist_exclude():
    return RIGID_WITH_WRIST_CAMERA


CARVE_LINKS = ("base_link", "turntable", "proximal_link", "distal_link", "wrist_link")   # the gripper approaches objects
CARVE_M = 0.012


def swept_samples(robot, qs, links=CARVE_LINKS, n=20000, rng=None):
    """Points on the robot's surface (the named links) at every reading in qs (B, 6), base frame, (B * n, 3). Where the
    arm's body has been, nothing static can be: fused surface there is the arm left behind (cables, timing, a model
    edge), not scene."""
    rng = rng if rng is not None else np.random.default_rng(0)
    exclude = [l for l in LINKS if l not in links]
    V, F, L = robot.mesh_arrays(exclude)
    A = V[F]
    area = 0.5 * np.linalg.norm(np.cross(A[:, 1] - A[:, 0], A[:, 2] - A[:, 0]), axis=1)
    fi = rng.choice(len(F), n, p=area / area.sum())
    r1, r2 = rng.random(n), rng.random(n)
    s = np.sqrt(r1)
    P = (1 - s)[:, None] * A[fi, 0] + (s * (1 - r2))[:, None] * A[fi, 1] + (s * r2)[:, None] * A[fi, 2]
    Li = L[F[fi, 0]]
    out = []
    for q in qs:
        T = robot.link_transforms(q)
        Ts = np.stack([T.get(l, np.eye(4)) for l in LINKS])[Li]
        out.append(np.einsum("nij,nj->ni", Ts[:, :3, :3], P) + Ts[:, :3, 3])
    return np.concatenate(out) if out else np.zeros((0, 3))
