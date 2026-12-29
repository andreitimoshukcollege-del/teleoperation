"""Triangle rasterisation into OpenCV pinhole cameras and into UV space.

nvdiffrast on CUDA when it is installed; otherwise a vectorised torch rasteriser (exact, per-pixel z-buffer; meant for
the CPU tests and small meshes, not for the build's frame counts).
"""
import threading

import numpy as np
import torch

from .device import DEV, CUDA, gpu_error

try:
    if CUDA:
        import nvdiffrast.torch as dr
    else:
        dr = None
except ImportError:
    dr = None
_CTX = threading.local()


def _ctx():
    """nvdiffrast's context, one per thread: a context keeps its buffers between calls, so two threads must not share
    one (device.parallel). The image a context rasterises does not depend on which context it is."""
    c = getattr(_CTX, "ctx", None)
    if c is None:
        c = _CTX.ctx = dr.RasterizeCudaContext()
    return c


def _rasterize(clip, F, size):
    """dr.rasterize. nvdiffrast allocates its buffers beside torch, so on a full card it fails while torch's cache holds
    memory; and a context whose allocation failed must not be used again: the next call with it reads an illegal address,
    which breaks the process's CUDA. So: give the cache back, a new context, and once more."""
    try:
        return dr.rasterize(_ctx(), clip, F, size)[0]
    except RuntimeError as ex:
        if gpu_error(ex) != "oom":
            raise
    _CTX.ctx = None                 # out here, where ex and its traceback no longer hold the context and its buffers
    torch.cuda.empty_cache()
    try:
        return dr.rasterize(_ctx(), clip, F, size)[0]
    except RuntimeError:
        _CTX.ctx = None             # gpu_error knows it: "oom"
        raise


def backend():
    return "nvdiffrast" if dr is not None else "torch"


def _t(x, dtype=torch.float32):
    return x.to(DEV, dtype) if torch.is_tensor(x) else torch.as_tensor(np.asarray(x), dtype=dtype, device=DEV)


def _clip(Vc, K, w, h, near=0.01, far=30.0):
    x, y, z = Vc.unbind(-1)
    fx, fy, cx, cy = (float(K[0, 0]), float(K[1, 1]), float(K[0, 2]), float(K[1, 2]))
    return torch.stack([2 * fx / w * x + ((2 * cx + 1) / w - 1) * z, 2 * fy / h * y + ((2 * cy + 1) / h - 1) * z,
                        (far + near) / (far - near) * z - 2 * far * near / (far - near), z], -1)


def render(V, F, T_cam_base, K, w, h, attrs=None):
    """Depth (B, h, w) (0 = nothing), triangle id (B, h, w) (-1 = none) and optional interpolated vertex attributes
    (B, h, w, C) of mesh V (n,3) or (B, n, 3) base frame, F (m,3), seen from T_cam_base (4,4) or (B,4,4)."""
    V, F = _t(V), _t(F, torch.int32)
    T = _t(T_cam_base)
    if T.dim() == 2:
        T = T[None]
    if V.dim() == 2:
        V = V[None].expand(T.shape[0], -1, -1)
    Vc = torch.einsum("bij,bnj->bni", T[:, :3, :3], V) + T[:, None, :3, 3]
    if dr is not None:
        clip = _clip(Vc, K, w, h).contiguous()
        rast = _rasterize(clip, F.contiguous(), (h, w))
        z, _ = dr.interpolate(Vc[..., 2:3].contiguous(), rast, F)
        tri = rast[..., 3].long() - 1
        d = torch.where(tri >= 0, z[..., 0], torch.zeros_like(z[..., 0]))
        a = None
        if attrs is not None:
            A = _t(attrs)
            if A.dim() == 2:
                A = A[None].expand(T.shape[0], -1, -1)
            a, _ = dr.interpolate(A.contiguous(), rast, F)
        return d, tri, a
    outs = [_render_torch(Vc[b], F.long(), K, w, h, None if attrs is None else _t(attrs)[b] if _t(attrs).dim() == 3
                          else _t(attrs)) for b in range(Vc.shape[0])]
    d = torch.stack([o[0] for o in outs])
    tri = torch.stack([o[1] for o in outs])
    a = torch.stack([o[2] for o in outs]) if attrs is not None else None
    return d, tri, a


def _render_torch(Vc, F, K, w, h, attrs, near=0.01):
    """Per-pixel z-buffer by scattering every covered (pixel, triangle) pair; perspective-correct barycentrics."""
    z = Vc[:, 2]
    ok = (z[F] > near).all(1)
    fidx = torch.nonzero(ok)[:, 0]
    Ft = F[fidx]
    zc = z.clamp(min=near)
    u = float(K[0, 0]) * Vc[:, 0] / zc + float(K[0, 2])
    v = float(K[1, 1]) * Vc[:, 1] / zc + float(K[1, 2])
    pu, pv = u[Ft], v[Ft]  # (m, 3)
    x0 = pu.min(1).values.floor().clamp(0, w - 1).long()
    x1 = pu.max(1).values.ceil().clamp(0, w - 1).long()
    y0 = pv.min(1).values.floor().clamp(0, h - 1).long()
    y1 = pv.max(1).values.ceil().clamp(0, h - 1).long()
    inside = (pu.max(1).values >= 0) & (pu.min(1).values <= w - 1) & (pv.max(1).values >= 0) & (pv.min(1).values <= h - 1)
    zbuf = torch.full((h * w,), float("inf"), device=Vc.device)
    best = torch.full((h * w,), -1, dtype=torch.long, device=Vc.device)
    bw, bh = (x1 - x0 + 1), (y1 - y0 + 1)
    cnt = (bw * bh) * inside
    # process triangles in chunks of similar pixel count
    order = torch.argsort(cnt)
    tot = torch.cumsum(cnt[order], 0)
    start = 0
    chunk = 4_000_000
    cand_pix, cand_tri, cand_z, cand_b = [], [], [], []
    while start < len(order):
        base = tot[start - 1] if start > 0 else 0
        end = int(torch.searchsorted(tot, base + chunk, right=True))
        end = max(end, start + 1)
        sel = order[start:end]
        sel = sel[cnt[sel] > 0]
        start = end
        if len(sel) == 0:
            continue
        n = cnt[sel]
        rep = torch.repeat_interleave(torch.arange(len(sel), device=Vc.device), n)
        off = torch.arange(int(n.sum()), device=Vc.device) - torch.repeat_interleave(torch.cumsum(n, 0) - n, n)
        t = sel[rep]
        px = x0[t] + off % bw[t]
        py = y0[t] + off // bw[t]
        cx, cy = px.float(), py.float()
        a_u, a_v = pu[t], pv[t]
        den = (a_v[:, 1] - a_v[:, 2]) * (a_u[:, 0] - a_u[:, 2]) + (a_u[:, 2] - a_u[:, 1]) * (a_v[:, 0] - a_v[:, 2])
        den = torch.where(den.abs() < 1e-12, torch.full_like(den, 1e-12), den)
        l0 = ((a_v[:, 1] - a_v[:, 2]) * (cx - a_u[:, 2]) + (a_u[:, 2] - a_u[:, 1]) * (cy - a_v[:, 2])) / den
        l1 = ((a_v[:, 2] - a_v[:, 0]) * (cx - a_u[:, 2]) + (a_u[:, 0] - a_u[:, 2]) * (cy - a_v[:, 2])) / den
        l2 = 1 - l0 - l1
        eps = -1e-6
        cov = (l0 >= eps) & (l1 >= eps) & (l2 >= eps)
        zt = zc[Ft[t]]
        inv_z = l0 / zt[:, 0] + l1 / zt[:, 1] + l2 / zt[:, 2]
        zz = 1.0 / inv_z.clamp(min=1e-9)
        cov = cov & (zz > near)
        cand_pix.append((py * w + px)[cov])
        cand_tri.append(fidx[t[cov]])
        cand_z.append(zz[cov])
        cand_b.append(torch.stack([l0 / zt[:, 0], l1 / zt[:, 1], l2 / zt[:, 2]], 1)[cov] * zz[cov, None])
    if cand_pix:
        pix, tri, zz, bary = (torch.cat(c) for c in (cand_pix, cand_tri, cand_z, cand_b))
        zbuf.scatter_reduce_(0, pix, zz, reduce="amin")
        win = zz <= zbuf[pix]
        best[pix[win]] = torch.arange(len(pix), device=Vc.device)[win]
        has = best >= 0
        d = torch.where(has, zbuf, torch.zeros_like(zbuf))
        trimap = torch.full((h * w,), -1, dtype=torch.long, device=Vc.device)
        trimap[has] = tri[best[has]]
        a = None
        if attrs is not None:
            a = torch.zeros(h * w, attrs.shape[-1], device=Vc.device)
            b = bary[best[has]]
            Fa = F[tri[best[has]]]
            a[has] = (attrs[Fa] * b[..., None]).sum(1)
            a = a.reshape(h, w, -1)
        return d.reshape(h, w), trimap.reshape(h, w), a
    return torch.zeros(h, w, device=Vc.device), torch.full((h, w), -1, dtype=torch.long, device=Vc.device), (
        torch.zeros(h, w, attrs.shape[-1], device=Vc.device) if attrs is not None else None)


def depth(V, F, T_cam_base, K, w, h):
    return render(V, F, T_cam_base, K, w, h)[0]


def rasterize_uv(UV, F, attrs, W, H):
    """Interpolated vertex attributes (H, W, C) over UV space (u right, v up; row 0 = v 1) and coverage (H, W) bool."""
    UV, A = _t(UV), _t(attrs)
    # a UV raster is an orthographic camera: x = u * W - 0.5, y = (1 - v) * H - 0.5 at depth 1
    K = np.array([[W, 0, -0.5], [0, H, -0.5], [0, 0, 1.0]])
    Vc = torch.stack([UV[:, 0], 1 - UV[:, 1], torch.ones_like(UV[:, 0])], 1)
    _, tri, a = render(Vc, F, np.eye(4), K, W, H, A)
    return a[0], tri[0] >= 0
