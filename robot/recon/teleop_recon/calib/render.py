"""A small CPU triangle rasterizer (numpy): depth and a per-triangle label at pixel centres, z-buffered.

No GPU and no rendering library: the calibration has to run anywhere the scan runs. Pixel (u, v) has its centre at
integer coordinates (OpenCV). Depth is perspective-correct (1/z interpolated in the image). No back-face culling: the
meshes are closed and the z-buffer keeps the nearest surface.
"""
import numpy as np

CHUNK = 3_000_000  # candidate pixels per batch


def raster(Vc, F, tri_label, K4, w, h, near=0.05):
    """Vc (n, 3) camera-frame vertices, F (m, 3), tri_label (m,) int -> depth (h, w) float (inf = empty), label (h, w)
    int (-1 = empty)."""
    fx, fy, cx, cy = K4
    depth = np.full(h * w, np.inf)
    label = np.full(h * w, -1, np.int64)
    if len(F) == 0:
        return depth.reshape(h, w), label.reshape(h, w)
    z = Vc[:, 2]
    zf = z[F]
    ok = (zf > near).all(1)
    F, tri_label, zf = F[ok], np.asarray(tri_label)[ok], zf[ok]
    zs = np.where(z > near, z, 1.0)
    u = fx * Vc[:, 0] / zs + cx
    v = fy * Vc[:, 1] / zs + cy
    U, Vv = u[F], v[F]
    u0 = np.ceil(U.min(1)).astype(np.int64)
    u1 = np.floor(U.max(1)).astype(np.int64)
    v0 = np.ceil(Vv.min(1)).astype(np.int64)
    v1 = np.floor(Vv.max(1)).astype(np.int64)
    u0, v0 = np.maximum(u0, 0), np.maximum(v0, 0)
    u1, v1 = np.minimum(u1, w - 1), np.minimum(v1, h - 1)
    keep = (u1 >= u0) & (v1 >= v0)
    if not keep.any():
        return depth.reshape(h, w), label.reshape(h, w)
    U, Vv, zf, tri_label, u0, v0, u1, v1 = U[keep], Vv[keep], zf[keep], tri_label[keep], u0[keep], v0[keep], u1[keep], v1[keep]
    # edge functions: area2 = (x1-x0)(y2-y0) - (x2-x0)(y1-y0)
    area2 = (U[:, 1] - U[:, 0]) * (Vv[:, 2] - Vv[:, 0]) - (U[:, 2] - U[:, 0]) * (Vv[:, 1] - Vv[:, 0])
    good = np.abs(area2) > 1e-12
    U, Vv, zf, tri_label, u0, v0, u1, v1, area2 = (a[good] for a in (U, Vv, zf, tri_label, u0, v0, u1, v1, area2))
    size = np.maximum(u1 - u0 + 1, v1 - v0 + 1)
    pix_all, z_all, l_all = [], [], []
    S = 1
    while True:
        sel = np.flatnonzero((size <= S) & (size > S // 2)) if S > 1 else np.flatnonzero(size <= 1)
        if len(sel):
            dy, dx = np.divmod(np.arange(S * S), S)
            per = max(1, CHUNK // (S * S))
            for c0 in range(0, len(sel), per):
                t = sel[c0:c0 + per]
                px = u0[t, None] + dx[None]
                py = v0[t, None] + dy[None]
                inb = (px <= u1[t, None]) & (py <= v1[t, None])
                x0, x1, x2 = U[t, 0:1], U[t, 1:2], U[t, 2:3]
                y0, y1, y2 = Vv[t, 0:1], Vv[t, 1:2], Vv[t, 2:3]
                a = area2[t, None]
                b0 = ((x1 - px) * (y2 - py) - (x2 - px) * (y1 - py)) / a
                b1 = ((x2 - px) * (y0 - py) - (x0 - px) * (y2 - py)) / a
                b2 = 1.0 - b0 - b1
                inside = inb & (b0 >= -1e-9) & (b1 >= -1e-9) & (b2 >= -1e-9)
                if not inside.any():
                    continue
                iz = b0 / zf[t, 0:1] + b1 / zf[t, 1:2] + b2 / zf[t, 2:3]
                ii, jj = np.nonzero(inside)
                pix_all.append(py[ii, jj] * w + px[ii, jj])
                z_all.append(1.0 / iz[ii, jj])
                l_all.append(tri_label[t][ii])
        if S >= size.max():
            break
        S *= 2
    if pix_all:
        pix = np.concatenate(pix_all)
        zz = np.concatenate(z_all)
        ll = np.concatenate(l_all)
        o = np.lexsort((zz, pix))
        pix, zz, ll = pix[o], zz[o], ll[o]
        first = np.r_[True, pix[1:] != pix[:-1]]
        depth[pix[first]] = zz[first]
        label[pix[first]] = ll[first]
    return depth.reshape(h, w), label.reshape(h, w)


class MeshScene:
    """A robot mesh (links, vertices in link frames) that renders at any joint pose from any camera."""

    def __init__(self, robot, links):
        self.robot, self.links = robot, tuple(links)
        self.V, self.F, self.L = robot.mesh(self.links)
        self.tri_link = self.L[self.F[:, 0]]

    def base_vertices(self, fk, b=0):
        out = np.empty_like(self.V)
        for li, link in enumerate(self.links):
            m = self.L == li
            if m.any():
                T = fk[link][b]
                out[m] = self.V[m] @ T[:3, :3].T + T[:3, 3]
        return out

    def render(self, fk, b, T_cam_base, K4, w, h):
        """depth (h, w), link index (h, w) into self.links (-1 = none) for pose b of fk."""
        Vb = self.base_vertices(fk, b)
        Vc = Vb @ T_cam_base[:3, :3].T + T_cam_base[:3, 3]
        return raster(Vc, self.F, self.tri_link, K4, w, h)


def boundary(sil):
    """Silhouette pixels with a 4- or 8-neighbour outside it (the spike's sil + maxpool(-sil) > 0, 3x3)."""
    import cv2
    s = sil.astype(np.uint8)
    return sil & (cv2.erode(s, np.ones((3, 3), np.uint8), borderType=cv2.BORDER_CONSTANT, borderValue=1) == 0)
