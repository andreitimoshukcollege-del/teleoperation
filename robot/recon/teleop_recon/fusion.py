"""TSDF fusion over the workspace box with per-pixel weights (ADR 0040 decision 6 and amendment 2).

The voxels are an Open3D tensor VoxelBlockGrid whose blocks are all activated over the box up front; the TSDF update
itself is a torch function of (voxel centres, depth, weight, pose), so every pixel carries its own weight (incidence,
distance to a depth edge) and the result is the same on the GPU and the CPU. Open3D extracts the surface
(marching cubes, with normals).
"""
import numpy as np
import torch
import open3d as o3d
import open3d.core as o3c

from .device import DEV

o3d.utility.set_verbosity_level(o3d.utility.VerbosityLevel.Error)


class TSDF:
    def __init__(self, lo, hi, voxel=0.005, trunc_vox=4.0, block_res=8):
        self.voxel, self.trunc = float(voxel), float(trunc_vox) * float(voxel)
        lo, hi = np.asarray(lo, float), np.asarray(hi, float)
        bs = voxel * block_res
        b0, b1 = np.floor(lo / bs).astype(int), np.ceil(hi / bs).astype(int)
        g = np.stack(np.meshgrid(*[np.arange(b0[i], b1[i]) for i in range(3)], indexing="ij"), -1).reshape(-1, 3)
        self.vbg = o3d.t.geometry.VoxelBlockGrid(attr_names=("tsdf", "weight"), attr_dtypes=(o3c.float32, o3c.float32),
                                                 attr_channels=((1), (1)), voxel_size=voxel, block_resolution=block_res,
                                                 block_count=int(len(g) + 16), device=o3c.Device("CPU:0"))
        keys = o3c.Tensor(g.astype(np.int32))
        hm = self.vbg.hashmap()
        hm.activate(keys)
        buf, _ = hm.find(keys)
        coords, idx = self.vbg.voxel_coordinates_and_flattened_indices(buf.to(o3c.int32))
        self.idx = idx.numpy()
        self.X = torch.as_tensor(coords.numpy(), device=DEV)          # (N, 3) voxel centres, base frame
        n = len(self.idx)
        self.tsdf = torch.ones(n, device=DEV)
        self.w = torch.zeros(n, device=DEV)
        self.seen = None                                             # frames that measured each voxel, if a caller counts them
        self.frames = 0
        self._view = None                                             # integrate_still's last camera
        self.lo, self.hi = lo, hi

    @property
    def nbytes(self):
        return int(self.X.numel() * 4 + self.tsdf.numel() * 8)

    @torch.no_grad()
    def integrate(self, depth, weight, K, T_cam_base, chunk=1 << 23):
        """depth (h, w) metres (0 = none), weight (h, w), K (3,3), T_cam_base (4,4) numpy."""
        h, w = depth.shape
        R = torch.as_tensor(T_cam_base[:3, :3], dtype=torch.float32, device=DEV)
        t = torch.as_tensor(T_cam_base[:3, 3], dtype=torch.float32, device=DEV)
        fx, fy, cx, cy = (float(K[0, 0]), float(K[1, 1]), float(K[0, 2]), float(K[1, 2]))
        df, wf = depth.reshape(-1), weight.reshape(-1)
        for s in range(0, len(self.X), chunk):
            Xc = self.X[s:s + chunk] @ R.T + t
            z = Xc[:, 2]
            zs = z.clamp(min=1e-6)
            u = torch.round(fx * Xc[:, 0] / zs + cx).long()
            v = torch.round(fy * Xc[:, 1] / zs + cy).long()
            ok = (z > 0.05) & (u >= 0) & (u < w) & (v >= 0) & (v < h)
            pix = torch.where(ok, v * w + u, torch.zeros_like(u))
            d = df[pix]
            wp = wf[pix]
            # projective signed distance along the ray, scaled to the ray length
            sdf = (d - z) * torch.sqrt(1 + (Xc[:, 0] / zs) ** 2 + (Xc[:, 1] / zs) ** 2)
            upd = ok & (d > 0) & (wp > 0) & (sdf > -self.trunc)
            tv = torch.clamp(sdf / self.trunc, max=1.0)
            tw = torch.where(upd, wp, torch.zeros_like(wp))
            W0 = self.w[s:s + chunk]
            Wn = W0 + tw
            self.tsdf[s:s + chunk] = torch.where(upd, (self.tsdf[s:s + chunk] * W0 + tv * tw) / Wn.clamp(min=1e-9),
                                                 self.tsdf[s:s + chunk])
            self.w[s:s + chunk] = Wn
            if self.seen is not None:
                self.seen[s:s + chunk] += upd
        self.frames += 1

    def _seen(self, K, T_cam_base, h, w, chunk):
        """The voxels inside one camera's picture: (ids, pixel, depth, ray length per depth), kept for the next call."""
        key = (np.asarray(K).tobytes(), np.asarray(T_cam_base).tobytes(), h, w)
        if self._view is None or self._view[0] != key:
            self._view = None
            R = torch.as_tensor(T_cam_base[:3, :3], dtype=torch.float32, device=DEV)
            t = torch.as_tensor(T_cam_base[:3, 3], dtype=torch.float32, device=DEV)
            fx, fy, cx, cy = (float(K[0, 0]), float(K[1, 1]), float(K[0, 2]), float(K[1, 2]))
            out = []
            for s in range(0, len(self.X), chunk):
                Xc = self.X[s:s + chunk] @ R.T + t
                z = Xc[:, 2]
                zs = z.clamp(min=1e-6)
                u = torch.round(fx * Xc[:, 0] / zs + cx).long()
                v = torch.round(fy * Xc[:, 1] / zs + cy).long()
                i = torch.nonzero((z > 0.05) & (u >= 0) & (u < w) & (v >= 0) & (v < h))[:, 0]
                ray = torch.sqrt(1 + (Xc[:, 0] / zs) ** 2 + (Xc[:, 1] / zs) ** 2)
                out.append((i + s, (v * w + u)[i], z[i], ray[i]))
            self._view = (key, *(torch.cat(o) for o in zip(*out)))
        return self._view[1:]

    @torch.no_grad()
    def integrate_still(self, depth, weight, K, T_cam_base, chunk=1 << 23):
        """integrate() for the frames depth, weight (B, h, w) of a camera that does not move, in their order: the same
        sums, but the voxels are projected once and only those inside the picture are touched."""
        if len(depth) == 0:
            return
        i, pix, z, ray = self._seen(K, T_cam_base, *depth.shape[1:], chunk)
        for s in range(0, len(i), chunk):
            c = slice(s, s + chunk)
            T, W = self.tsdf[i[c]], self.w[i[c]]
            for df, wf in zip(depth, weight):
                d, wp = df.reshape(-1)[pix[c]], wf.reshape(-1)[pix[c]]
                sdf = (d - z[c]) * ray[c]
                upd = (d > 0) & (wp > 0) & (sdf > -self.trunc)
                tw = torch.where(upd, wp, torch.zeros_like(wp))
                Wn = W + tw
                T = torch.where(upd, (T * W + torch.clamp(sdf / self.trunc, max=1.0) * tw) / Wn.clamp(min=1e-9), T)
                W = Wn
            self.tsdf[i[c]], self.w[i[c]] = T, W
        self.frames += len(depth)

    def forget_view(self):
        """Free what integrate_still keeps of its last camera (some 24 bytes a voxel in its picture)."""
        self._view = None

    def mesh(self, weight_threshold):
        """(V (n,3), F (m,3), N (n,3)) numpy: the zero crossing where the weight reaches weight_threshold."""
        T = self.vbg.attribute("tsdf").reshape((-1, 1))
        W = self.vbg.attribute("weight").reshape((-1, 1))
        T[self.idx] = o3c.Tensor(self.tsdf.cpu().numpy()[:, None].astype(np.float32))
        W[self.idx] = o3c.Tensor(self.w.cpu().numpy()[:, None].astype(np.float32))
        m = self.vbg.extract_triangle_mesh(weight_threshold=float(weight_threshold))
        if m.vertex.positions.shape[0] == 0:
            return np.zeros((0, 3)), np.zeros((0, 3), np.int64), np.zeros((0, 3))
        V = m.vertex.positions.numpy().astype(np.float64)
        F = m.triangle.indices.numpy().astype(np.int64)
        N = m.vertex.normals.numpy().astype(np.float64) if "normals" in m.vertex else np.zeros_like(V)
        return canonical(V, F, N)


def canonical(V, F, N):
    """The mesh in a fixed order (vertices by position, faces by their sorted vertex ids): Open3D's threaded marching
    cubes emits the same surface in a different order each run, and the order reaches every later seeded step."""
    o = np.lexsort((V[:, 2], V[:, 1], V[:, 0]))
    r = np.empty(len(o), np.int64)
    r[o] = np.arange(len(o))
    F = r[F]
    k = F.argmin(1)                                   # each face rotated to start at its smallest id (winding kept)
    F = np.stack([F[np.arange(len(F)), k], F[np.arange(len(F)), (k + 1) % 3], F[np.arange(len(F)), (k + 2) % 3]], 1)
    F = F[np.lexsort((F[:, 2], F[:, 1], F[:, 0]))]
    return V[o], F, N[o]
