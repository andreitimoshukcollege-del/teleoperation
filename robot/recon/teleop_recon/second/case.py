"""A finished scan together with the state its build kept (state.py): all that the second pass looks at.

    case = Case("scan.tscan", State("scan.state"))
    case.doubted            # names of the parts the pictures speak against

Everything is in the robot's base frame, in metres.
"""
from functools import cached_property

import numpy as np

from .. import scan_file
from .state import DEPTH_UNITS, StateError


class V:
    """A camera's place: K, T (camera <- base) and its centre C."""

    def __init__(self, K, T):
        self.K, self.T = np.asarray(K, float), np.asarray(T, float)
        self.C = -self.T[:3, :3].T @ self.T[:3, 3]


def surface(view, depth, jump=0.03):
    """(V, F) of a depth picture in the base frame; no triangles over jumps of more than this share of the depth, or over holes."""
    h, w = depth.shape
    K, T = np.asarray(view.K, float), np.asarray(view.T, float)
    y, x = np.mgrid[:h, :w]
    P = np.stack([(x - K[0, 2]) / K[0, 0] * depth, (y - K[1, 2]) / K[1, 1] * depth, depth], -1).reshape(-1, 3)
    P = (P - T[:3, 3]) @ T[:3, :3]
    i = np.arange(h * w).reshape(h, w)
    a, b, c, d = i[:-1, :-1].ravel(), i[:-1, 1:].ravel(), i[1:, :-1].ravel(), i[1:, 1:].ravel()
    F = np.concatenate([np.c_[a, b, c], np.c_[b, d, c]])
    z = depth.ravel()[F]
    return P, F[(z.min(1) > 0) & (np.ptp(z, axis=1) < jump * z.min(1))]


def seen_from(K, T, w, h, mesh):
    """The depth picture (h, w) a camera takes of mesh (V, F); 0 where it meets nothing."""
    import open3d as o3d
    scene = o3d.t.geometry.RaycastingScene(nthreads=4)
    scene.add_triangles(o3d.core.Tensor(mesh[0].astype(np.float32)), o3d.core.Tensor(mesh[1].astype(np.uint32)))
    K, T = np.asarray(K, float), np.asarray(T, float)
    y, x = np.mgrid[:h, :w]
    D = np.stack([(x - K[0, 2]) / K[0, 0], (y - K[1, 2]) / K[1, 1], np.ones((h, w))], -1) @ T[:3, :3]
    C = -T[:3, :3].T @ T[:3, 3]
    rays = np.concatenate([np.broadcast_to(C, D.shape), D], -1).astype(np.float32)
    t = scene.cast_rays(o3d.core.Tensor(rays), nthreads=4)["t_hit"].numpy()
    return np.where(np.isfinite(t), t, 0)


class Case:
    """
    parts    {part name: (V, F)}: the scan's objects as they were written
    seeds    the build's cut-outs (id, P: their measured points, ...), in its order
    inputs   {seed id: [(view, mask, ignore)]}: the masks its fit was made from
    views    {picture's name: its entry of the state: name, group, K, T, w, h, plate, jpg, depth_png, ...}
    plane    (n, d) of the table
    fixed    [(view, depth)] of the fixed cameras; frames the fit was not made from, where such were kept. view.group: which camera
    armd     [(view, depth)] of the arm's camera, one for each kept frame whose place was checked sideways too: an unchecked one is right
             in height and may stand some mm beside the thing, so it would speak against what is right. Empty where none was checked
    arm      the state's entry "arm", None without one
    name     {seed id: name of the part made of it}
    lost     parts no cut-out belongs to
    """

    def __init__(self, scan_path, state):
        scan = scan_file.load(str(scan_path))
        meta = (scan.manifest or {}).get("part_meta") or {}
        self.parts, ident = {}, {}
        for p in scan.parts:
            m = meta.get(p.name) or {}
            if (m.get("kind") or ("object" if p.name.startswith("object_") else "scene")) == "object":
                self.parts[p.name] = np.asarray(p.positions, float).reshape(-1, 3), np.asarray(p.indices, int).reshape(-1, 3)
                ident[p.name] = str(m.get("id", p.name))
        self.seeds = state.get("others")["seeds"]
        self.inputs = {s.id: state.get(f"seed/{s.id}")["sil"] for s in self.seeds}
        self.views = state.get("views")
        ids = {f"object_{s.id}": s.id for s in self.seeds}
        self.name = {ids[i]: n for n, i in ident.items() if i in ids}
        self.lost = [n for n, i in ident.items() if i not in ids]
        table = state.get("table")
        self.plane, held = table["plane"], table["held_depth"] or {}
        self.fixed = [(v, held[c][1] if c in held else d) for c, (v, d) in table["median_depth"].items()]
        self.arm = state.get("arm") if state.has("arm") else None
        if self.arm and "sure" not in self.arm:
            raise StateError(f"the build state {state.path} doesn't say which of the arm's depth pictures had their place checked, an older "
                             "version wrote it: build the scan again with its state kept")
        self.armd = self._arm() if self.arm else []

    def _arm(self):
        from ..prim import PinView
        return [(PinView(f"arm{i}", "wrist", self.arm["K"], T, d.shape[1], d.shape[0]), d.astype(np.float32) / DEPTH_UNITS)
                for i, (T, d) in enumerate(self.arm["frames"]) if self.arm["sure"][i]]

    @cached_property
    def scores(self):
        """{seed id: how badly the part made of it explains the pictures, None where no picture says anything} (explain.py)."""
        from . import explain
        return explain.scores(self)

    @property
    def doubted(self):
        """The parts whose score says that something else stands there, in the order of the seeds."""
        from . import explain
        return [self.name[i] for i, x in self.scores.items() if x is not None and x > explain.DOUBTFUL]
