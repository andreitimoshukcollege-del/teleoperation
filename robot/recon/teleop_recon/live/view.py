"""What the live scan's steps share: a fixed camera's pictures now beside what it saw when the scan was made (``View``), the scan's
parts as they stand now (``Scene``), and the answer to "where is it" (``Place``).

Everything is in the scan's ``base_link``, metres. The cameras stand where the scan ended up with them (its ``registration``).
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import numpy as np

from .. import raster

COLUMN_M, FAR_M = 0.003, 10.0   # two things' shapes are compared in columns so wide, as an eye so far away sees them


@dataclass
class View:
    """One fixed camera. ``ref`` and ``spread`` are its own depth from before anything moved, so comparing with them needs
    neither the scan's shapes nor the camera's place to be right."""
    cam: str                                # the calibration's camera id
    t: float                                # when the picture was taken, s, the robot's clock
    K: np.ndarray                           # (3, 3) of the undistorted depth
    T: np.ndarray                           # (4, 4) T_cam_base of the depth
    depth: np.ndarray                       # (h, w) float32, m; 0 = no reading
    robot: np.ndarray                       # (h, w) bool: the robot now, grown; its pixels say nothing
    ref: np.ndarray                         # (h, w) float32, m: the median depth when the scan was made, robot-free; 0 = none
    spread: np.ndarray                      # (h, w) float32, m: how much the readings behind ref differed (one sigma)
    rgb: Optional[np.ndarray] = None        # (H, W, 3) uint8 now, undistorted to K_rgb
    rgb_ref: Optional[np.ndarray] = None    # ... and when the scan was made
    K_rgb: Optional[np.ndarray] = None
    T_rgb: Optional[np.ndarray] = None      # (4, 4) T_colourcam_base
    robot_depth: Optional[np.ndarray] = None    # (h, w) m, inf beside it: the robot as its joints say it stands in the depth picture

    def points(self, mask, depth=None):
        """((n, 3) points in base_link, (n, 2) their (row, column)) of the pixels in mask, from depth (now's if None)."""
        d = self.depth if depth is None else depth
        v, u = np.nonzero(mask & (d > 0))
        z = d[v, u].astype(np.float64)
        X = np.stack([(u - self.K[0, 2]) / self.K[0, 0] * z, (v - self.K[1, 2]) / self.K[1, 1] * z, z], 1)
        return (X - self.T[:3, 3]) @ self.T[:3, :3], np.stack([v, u], 1)


@dataclass
class Part:
    """A part of the scan. T: how its mesh, as the scan file has it, must be moved to lie where it is now."""
    name: str
    kind: str                               # part_meta's kind; "object" is what can move
    V: np.ndarray
    F: np.ndarray
    N: np.ndarray
    T: np.ndarray
    new_id: Optional[int] = None            # of a new thing that got its finished part while the live scan ran, and
    built: Optional[Tuple[str, str]] = None # that part's file and sha256


@dataclass
class Place:
    """Where a thing is. T as in ``Part``; the errors are one sigma, from the fit itself: of the thing's middle, and of its turn.
    others: where nobody can see which end is which, the other poses that fit as well; the errors are those of the right one of all."""
    T: np.ndarray
    error_mm: float
    error_deg: float
    free_axis: Optional[Tuple[np.ndarray, np.ndarray]] = None      # (point, direction): its turn round this can't be seen
    explained: float = 0.0                  # the share of what should be seen of it that is measured there
    why: str = ""
    others: Tuple[np.ndarray, ...] = ()


class Scene:
    """The scan's parts. ``away``: names of things that aren't where ``T`` says and whose place isn't known: not drawn."""

    def __init__(self, parts: List[Part]):
        self.parts = parts
        self.away = set()

    @classmethod
    def of(cls, scan):
        """From a decoded scan file (``scan_file.load``)."""
        meta = scan.manifest.get("part_meta") or {}
        a = lambda x, t: np.asarray(x, t).reshape(-1, 3)
        return cls([Part(p.name, str((meta.get(p.name) or {}).get("kind", "")), a(p.positions, np.float64), a(p.indices, np.int64),
                         a(p.normals, np.float64), np.eye(4)) for p in scan.parts])

    def index(self, name):
        return next(i for i, p in enumerate(self.parts) if p.name == name)

    @property
    def objects(self) -> List[int]:
        return [i for i, p in enumerate(self.parts) if p.kind == "object"]

    def mount(self, cam) -> List[int]:
        """The fixed camera's own body and tripod: its eye is inside them, and it never sees them. Leave them out of what it should see."""
        return [i for i, p in enumerate(self.parts) if p.kind == "rig" and p.name == f"rig_{cam}"]

    def render(self, T, K, w, h, only=None, without=(), poses: Optional[Dict[int, np.ndarray]] = None):
        """(depth, 0 = nothing; part index, -1 = none; unit normals in base_link), all (h, w), of the parts from a camera.
        only / without: part indices; poses: {index: 4x4} in place of the part's own."""
        poses, Vs, Fs, Ns, ids, off = poses or {}, [], [], [], [], 0
        for i, p in enumerate(self.parts):
            if i in without or (only is not None and i not in only) or (p.name in self.away and i not in poses and only is None):
                continue
            M = poses.get(i, p.T)
            Vs.append(p.V @ M[:3, :3].T + M[:3, 3])
            Ns.append(p.N @ M[:3, :3].T)
            Fs.append(p.F + off)
            ids.append(np.full(len(p.F), i))
            off += len(p.V)
        if not Vs:
            return np.zeros((h, w), np.float32), np.full((h, w), -1), np.zeros((h, w, 3), np.float32)
        d, tri, n = raster.render(np.vstack(Vs), np.vstack(Fs), T, K, w, h, attrs=np.vstack(Ns))
        tri, n = tri[0].cpu().numpy(), n[0].cpu().numpy()
        return (d[0].cpu().numpy(), np.where(tri >= 0, np.concatenate(ids)[np.clip(tri, 0, None)], -1),
                n / np.maximum(np.linalg.norm(n, axis=-1, keepdims=True), 1e-9))

    def columns(self, i, T, c, n):
        """Part i at T in n x n upright columns round the point c, seen from far above and from far below: the heights where it begins and ends
        in each (nan: not there), m."""
        out, K = [], np.array([[FAR_M / COLUMN_M, 0, n / 2], [0, FAR_M / COLUMN_M, n / 2], [0, 0, 1.0]])
        for s in (-1, 1):
            M = np.eye(4)
            M[:3, :3] = np.diag([1.0, -s, -s])
            M[:3, 3] = -M[:3, :3] @ (np.asarray(c) + [0, 0, s * FAR_M])
            d = self.render(M, K, n, n, only=(i,), poses={i: T})[0][::s]
            out.append(np.where(d > 0, c[2] + s * (FAR_M - d), np.nan))
        return out

    def shared(self, i, T, j, U):
        """The share of part i at T that lies inside part j at U: a thing that stands has next to none in another."""
        V = self.parts[i].V @ T[:3, :3].T + T[:3, 3]
        c, n = (V.min(0) + V.max(0)) / 2, int(np.linalg.norm(np.ptp(V, axis=0)) / COLUMN_M) + 4
        (a, b), (p, q) = self.columns(i, T, c, n), self.columns(j, U, c, n)
        return float(np.nansum(np.clip(np.minimum(b, q) - np.maximum(a, p), 0, None)) / max(np.nansum(b - a), 1e-9))


def table_top(scene):
    """The height most of the table's upward surface has; None: the scan has no table."""
    z, a = [], []
    for p in scene.parts:
        if p.kind == "support":
            t = p.V[p.F]
            n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
            up = np.abs(n[:, 2]) > 0.9 * np.linalg.norm(n, axis=1)
            z.append(t[up].mean(1)[:, 2])
            a.append(np.abs(n[up, 2]))
    if not sum(map(len, z)):
        return None
    z, a = np.concatenate(z), np.concatenate(a)
    h, e = np.histogram(z, np.arange(z.min() - 0.005, z.max() + 0.01, 0.005), weights=a)
    k = h.argmax()
    m = (z >= e[k] - 0.003) & (z <= e[k + 1] + 0.003)
    return float(np.average(z[m], weights=a[m]))
