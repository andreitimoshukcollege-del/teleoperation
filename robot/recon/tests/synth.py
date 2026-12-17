"""A small synthetic scene for the CPU tests: a table plane at z = -0.19 (base frame), a rounded box and a tapered
cylinder standing on it, seen by fixed pinhole cameras. Rendered with the package's own rasteriser (torch on CPU)."""
import math
import numpy as np

from teleop_recon import raster
from teleop_recon.geom import look_at

TABLE_Z = -0.19
W, H = 160, 120
K = np.array([[150.0, 0, 79.5], [0, 150.0, 59.5], [0, 0, 1]])


def box(c, size, yaw=0.0, r=0.0, n=8):
    """Rounded box (corner radius r in the horizontal plane) standing at c (x, y, z bottom); V, F outward CCW."""
    a, b, h = size[0] / 2, size[1] / 2, size[2]
    ring = []
    for k, (sx, sy) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        cx, cy = sx * (a - r), sy * (b - r)
        a0 = k * math.pi / 2
        for j in range(n + 1 if r > 0 else 1):
            t = a0 + (j / n if r > 0 else 0.5) * math.pi / 2
            ring.append((cx + r * math.cos(t) if r > 0 else sx * a, cy + r * math.sin(t) if r > 0 else sy * b))
    ring = np.array(ring)
    return _prism(ring, ring, h, c, yaw)


def cylinder(c, r0, r1, h, n=40):
    t = np.linspace(0, 2 * math.pi, n, endpoint=False)
    return _prism(np.stack([r0 * np.cos(t), r0 * np.sin(t)], 1), np.stack([r1 * np.cos(t), r1 * np.sin(t)], 1), h, c, 0)


def _prism(bot, top, h, c, yaw):
    m = len(bot)
    cs, sn = math.cos(yaw), math.sin(yaw)
    R = np.array([[cs, -sn], [sn, cs]])
    b2, t2 = bot @ R.T, top @ R.T
    V = np.vstack([np.c_[b2, np.zeros(m)], np.c_[t2, np.full(m, h)], [[0, 0, 0], [0, 0, h]]]) + np.asarray(c)
    F = []
    for i in range(m):
        j = (i + 1) % m
        F += [(i, j, m + j), (i, m + j, m + i), (2 * m + 1, m + i, m + j), (2 * m, j, i)]
    return V, np.array(F)


def plane(x0=-0.1, x1=0.75, y0=-0.45, y1=0.45, z=TABLE_Z, step=0.05):
    xs, ys = np.arange(x0, x1 + 1e-9, step), np.arange(y0, y1 + 1e-9, step)
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    V = np.c_[X.ravel(), Y.ravel(), np.full(X.size, z)]
    nx, ny = len(xs), len(ys)
    F = []
    for i in range(nx - 1):
        for j in range(ny - 1):
            a, b, c, d = i * ny + j, (i + 1) * ny + j, (i + 1) * ny + j + 1, i * ny + j + 1
            F += [(a, b, c), (a, c, d)]
    return V, np.array(F)


class Scene:
    def __init__(self):
        self.objects = {"box": box((0.42, 0.10, TABLE_Z), (0.12, 0.08, 0.05), yaw=0.4, r=0.01),
                        "jar": cylinder((0.45, -0.12, TABLE_Z), 0.035, 0.03, 0.09)}
        self.colors = {"table": (150, 120, 90), "box": (40, 150, 140), "jar": (140, 60, 160)}
        self.table = plane()

    def mesh(self):
        parts = [("table", *self.table)] + [(k, *v) for k, v in self.objects.items()]
        Vs, Fs, ids, n = [], [], [], 0
        for i, (name, V, F) in enumerate(parts):
            Vs.append(V)
            Fs.append(F + n)
            ids.append(np.full(len(F), i))
            n += len(V)
        return np.vstack(Vs), np.vstack(Fs), np.concatenate(ids), [p[0] for p in parts]

    def cameras(self):
        eyes = [(0.05, 0.55, 0.25), (0.05, -0.55, 0.25), (0.85, 0.0, 0.30)]
        return [look_at(e, (0.43, 0.0, TABLE_Z)) for e in eyes]  # T_cam_base

    def render(self, T):
        """depth (H, W) m (0 = nothing), colour (H, W, 3) uint8, part id (H, W) (-1 none)."""
        V, F, fid, names = self.mesh()
        d, tri, _ = raster.render(V, F, T, K, W, H)
        d, tri = d[0].cpu().numpy(), tri[0].cpu().numpy()
        pid = np.where(tri >= 0, fid[np.clip(tri, 0, None)], -1)
        col = np.zeros((H, W, 3), np.uint8)
        for i, nm in enumerate(names):
            col[pid == i] = self.colors[nm]
        return d, col, pid, names
