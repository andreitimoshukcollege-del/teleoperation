"""Where a thing of the scan that has left its place is now: the movement of a known shape, fitted to one picture of each fixed camera.

The shape (``_Shape``) is made of what each camera itself measured of the thing when the scan was made, and of the scan's mesh
where no camera measured it; every sample has its own trust. A camera's own old points against its new ones: the errors of the
shape, of the camera's place and of its depth are in both and mostly drop out.

1. ``_Now``: the readings that stand in front of everything known (the fixed cameras' depth from scan time, the scan's parts
   where a thing has gone), with normals, in clusters. The same for every thing that is looked for in one pair of pictures.
2. Guesses: the thing slid or turned on the spot, at its old height or on top of something; then on its other resting faces.
3. All guesses are scored at once, in both directions: do the readings lie on the shape, is the shape measured where it should
   be seen. The best are refined: point to plane, and outline to outline.
4. Of the poses that fit equally the print decides. What can't be decided is refused, with the reason, or said in the errors.
"""
from __future__ import annotations

from typing import List, Optional

import numpy as np
import torch
import torch.nn.functional as nnf

from .. import raster
from ..device import DEV
from .view import COLUMN_M, Place, Scene, View

TABLE = ("support", "support_extension")
FRONT_M = 0.005             # a reading this much in front of what is known is new (and three times the camera's own spread);
SHAPE_M = 0.004             # ... and by this more where only the scan's shapes tell what is known
SIG_OWN, SIG_OTHER, SIG_MESH = 0.0015, 0.003, 0.005     # trust: seen by this camera at scan time, by the other one, by neither
SIG_LEAN = 0.004            # a camera measures each thing too near or too far, by what it is made of: how well the scan says how much
SIG_STAND = 0.002           # things stand on the table
SAME_SIDE_M = 0.008         # a mesh sample this near a measured one, facing alike, is the same surface
SAMPLES, POINTS = 4096, 3000
GRID, PAD_M = 40, 0.03      # nearest-sample table: cells along the longest side
CLUSTER_M = 0.012
NEAR_M = 0.02               # readings this near the thing have to be explained by it
MIN_POINTS = 40
CHUNK = 32768               # guesses scored at once
YAWS, STEP_M = 24, 0.025
FACE = 0.25                 # cosine: a surface turned further from the camera isn't judged
TIP_DEG, MOST_RESTS = 6, 24  # a thing rests on a face when tilted this much its middle isn't lower; a lying cylinder: a face every 20 degrees, and two ends
AXES = np.array([[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]], float)
NOT_ALONE = 20              # neighbouring readings err together: this many count as one
# --- acceptance
MIN_EXPLAINED, MIN_VISIBLE, MAX_THROUGH, MAX_RMS = 0.80, 0.80, 0.10, 0.003
MIN_FRONT = 0.15            # share of what faces the cameras that is measured: less is mostly hidden
NEXT, NEXT_ALIKE, NEXT_UNSEEN = 0.05, 0.12, 0.2      # another pose has to score this much less; somewhere else, or the same surface turned: this much
APART_M, ELSE_M = 0.010, 0.03   # two poses differ when a tenth of the surface lies further apart than this; they are two places
ROUND_MEET, ROUND_SEEN = 0.83, 0.3      # a measured side is a round body's: share of its normals that meet one axis; share of the turn seen
GUESS_OFF_M = 0.02          # a guessed back may be this wrong; what stands out further from a round body is a handle: a finger goes through
UNSEEN = 0.1                # so much a side that no camera has seen may differ in colour from the rest
GOOD_FIT, LESS_SURE = 2.0, 8.0  # score (2.1 at most) of a shape that fits; the error is so much larger for each point less
CLEAR_PRINT = 2.0           # the print tells the ends of a thing when the other end's is so many times further off
SURE_MM = 25.0              # a place that may be further off than this isn't given: a wrong place is worse than none
START = 0.03, 0.025, 0.02, 0.015, 0.012       # reach of the steps from a start that was given
FLOATS_M, MIN_COLUMNS = 0.010, 12       # a thing found less than this over another thing, over so many columns of view.py, stands on it
SIG_FIT = 0.0012            # what no fit is better than, each way


def _t(x, dtype=torch.float32):
    return torch.as_tensor(np.asarray(x), dtype=dtype, device=DEV)


def _exp(w):
    """Rotation matrices of rotation vectors (B, 3)."""
    a = w.norm(dim=1).clamp(min=1e-9)[:, None, None]
    x, y, z = (w / a[:, 0]).unbind(1)
    o = torch.zeros_like(x)
    K = torch.stack([o, -z, y, z, o, -x, -y, x, o], -1).view(-1, 3, 3)
    return torch.eye(3, device=w.device) + torch.sin(a) * K + (1 - torch.cos(a)) * (K @ K)


def _turns(n, angles):
    """(k, 3, 3) rotations about the unit vector n."""
    return _exp(_t(angles)[:, None] * _t(n)[None])


def _onto(u):
    """A rotation that takes the unit vector u to z."""
    a = nnf.normalize(torch.linalg.cross(u, _t([1.0, 0, 0]) if abs(float(u[0])) < 0.8 else _t([0, 1.0, 0])), dim=0)
    return torch.stack([a, torch.linalg.cross(u, a), u])


def _plane(P):
    """(n, d), n up: the plane most of P lies in."""
    P = P[:: max(1, len(P) // 4000)]
    w = np.ones(len(P))
    for _ in range(12):
        c = (P * w[:, None]).sum(0) / w.sum()
        n = np.linalg.svd((P - c) * np.sqrt(w)[:, None], full_matrices=False)[2][2]
        w = 1 / (1 + (((P - c) @ n) / 0.002) ** 2) ** 2
    n = n if n[2] > 0 else -n
    return n, -float(n @ c)


# ------------------------------------------------------------------------------------------------------------ the cameras
class _Cam:
    """A fixed camera and what it saw at scan time, on the device."""

    def __init__(self, v: View, scene: Scene, mesh):
        self.h, self.w = v.depth.shape
        self.K, self.T = v.K, _t(v.T)
        self.fx, self.fy, self.cx, self.cy = (float(v.K[0, 0]), float(v.K[1, 1]), float(v.K[0, 2]), float(v.K[1, 2]))
        self.eye = _t(-v.T[:3, :3].T @ v.T[:3, 3])
        self.ref, self.spread = _t(v.ref), _t(v.spread)
        self.mesh, self.parts, self.mount = mesh, scene.parts, set(scene.mount(v.cam))
        self.z0, self.idx = self.draw(range(len(scene.parts)), still=True)
        # the table as this camera measured it against the scan's, as a plane over the picture
        vv, uu = torch.meshgrid(torch.arange(self.h, device=DEV, dtype=torch.float32), torch.arange(self.w, device=DEV, dtype=torch.float32), indexing="ij")
        self.uv = torch.stack([(uu - self.cx) / self.fx, (vv - self.cy) / self.fy, torch.ones_like(uu)], -1)
        table = [i for i, p in enumerate(scene.parts) if p.kind in TABLE]
        d = self.z0
        m = torch.isin(self.idx, torch.as_tensor(table, device=DEV)) & (self.ref > 0) & ((self.ref - d).abs() < 0.03)
        self.off = torch.zeros_like(d)
        if int(m.sum()) > 500:
            A, y = self.uv[m], (self.ref - d)[m]
            w = torch.ones_like(y)
            for _ in range(8):
                x = torch.linalg.solve((A * w[:, None]).T @ A + 1e-6 * torch.eye(3, device=DEV), (A * w[:, None]).T @ y)
                w = 1 / (1 + ((y - A @ x) / 0.003) ** 2) ** 2
            self.off = (self.uv @ x).clamp(-0.03, 0.03)
        self.rgb_ref = _colour(v.rgb_ref)
        self.K_rgb, self.T_rgb = v.K_rgb, None if v.T_rgb is None else _t(v.T_rgb)

    def draw(self, ids, still=False):
        """(depth, part index or -1) of the parts ``ids`` where they are now, or where they stood in the scan."""
        ids = sorted(set(ids) - self.mount)
        if not ids:
            return torch.zeros((self.h, self.w), device=DEV), torch.full((self.h, self.w), -1, device=DEV)
        V, F, at = [], [], 0
        for i in ids:
            v, f = self.mesh[i]
            V.append(v if still else v @ _t(self.parts[i].T[:3, :3]).T + _t(self.parts[i].T[:3, 3]))
            F.append(f + at)
            at += len(v)
        d, tri, _ = raster.render(torch.cat(V), torch.cat(F), self.T, self.K, self.w, self.h)
        of = torch.repeat_interleave(torch.as_tensor(ids, device=DEV), torch.as_tensor([len(f) for f in F], device=DEV))
        return d[0], torch.where(tri[0] >= 0, of[tri[0].clamp(min=0)], torch.full_like(tri[0], -1))

    def back(self, r, c, z):
        return (self.uv[r, c] * z[:, None] - self.T[:3, 3]) @ self.T[:3, :3]

    def pixel(self, X):
        """(row, column, depth, in the picture) of points (..., 3)."""
        Y = X @ self.T[:3, :3].T + self.T[:3, 3]
        z = Y[..., 2].clamp(min=1e-3)
        c, r = (Y[..., 0] / z * self.fx + self.cx).round().long(), (Y[..., 1] / z * self.fy + self.cy).round().long()
        ok = (c >= 0) & (c < self.w) & (r >= 0) & (r < self.h) & (Y[..., 2] > 0.05)
        return r.clamp(0, self.h - 1), c.clamp(0, self.w - 1), Y[..., 2], ok

    def without(self, out, moved):
        """The depth of what is known, 0 = nothing known: this camera's own from scan time, but where a thing of ``out`` (part
        indices) stood the scan's other parts; the things of ``moved`` stand where they are now."""
        gone = torch.isin(self.idx, torch.as_tensor(sorted(out | moved), device=DEV))
        gone = nnf.max_pool2d(gone.float()[None, None], 7, 1, 3)[0, 0] > 0
        d = self.draw(set(range(len(self.parts))) - out)[0]
        d = torch.where(d > 0.1, d + self.off, torch.zeros_like(d))
        bg = torch.where(gone | (self.ref <= 0), (d - SHAPE_M).clamp(min=0), self.ref)
        if moved:
            e = self.draw(moved)[0]
            bg = torch.where((e > 0) & (e < bg), e - 0.004, bg)
        return bg

    def normals(self, d, r, c):
        """Unit normals towards the camera at the pixels: 1/z of a plane is linear in the pixel. (n, good)"""
        k = torch.arange(-3, 4, device=DEV)
        dr, dc = torch.meshgrid(k, k, indexing="ij")
        R, C = (r[:, None] + dr.flatten()).clamp(0, self.h - 1), (c[:, None] + dc.flatten()).clamp(0, self.w - 1)
        z, z0 = d[R, C], d[r, c][:, None]
        w = ((z > 0) & ((z - z0).abs() < 0.012)).double()
        A = self.uv[R, C].double()
        M = torch.einsum("ni,nij,nik->njk", w, A, A) + 1e-9 * torch.eye(3, device=DEV, dtype=torch.float64)
        n = torch.linalg.solve(M, torch.einsum("ni,nij,ni->nj", w, A, 1 / z.clamp(min=1e-3).double())[..., None])[..., 0].float()
        n = -nnf.normalize(n, dim=-1)
        return n @ self.T[:3, :3], w.sum(1) >= 12


def _colour(rgb):
    """(H, W, 3) blurred a little, lightness and two colour differences, or None."""
    if rgb is None:
        return None
    x = _t(rgb).permute(2, 0, 1)[None] / 255
    x = nnf.avg_pool2d(x, 5, 1, 2)[0]
    return torch.stack([x.mean(0), x[0] - x[1], x[1] - x[2]], -1)


def _look(img, cam, X):
    """(colours (..., 3), in the picture) of points in a colour picture of cam."""
    Y = X @ cam.T_rgb[:3, :3].T + cam.T_rgb[:3, 3]
    z, K = Y[..., 2].clamp(min=1e-3), cam.K_rgb
    c, r = (Y[..., 0] / z * float(K[0, 0]) + float(K[0, 2])).round().long(), (Y[..., 1] / z * float(K[1, 1]) + float(K[1, 2])).round().long()
    h, w = img.shape[:2]
    ok = (c >= 0) & (c < w) & (r >= 0) & (r < h) & (Y[..., 2] > 0.05)
    return img[r.clamp(0, h - 1), c.clamp(0, w - 1)], ok


# -------------------------------------------------------------------------------------------------------------- the shape
class _Side:
    """The thing as one camera should see it: samples about the middle, normals, trust, colour, and the nearest one to a point."""

    def __init__(self, X, N, sig, src, ray, col, half):
        self.X, self.N, self.sig, self.col = X, N, sig, col         # col: nan where no camera saw it
        self.half = _t(half)
        self.src, self.ray = src, ray                               # one-hot: the camera that measured it, along which ray
        self.guess = src.sum(1) == 0                                # no camera measured it: the scan's mesh alone says where it is
        lo = -(half + PAD_M)
        self.cell = float(2 * half.max() + 2 * PAD_M) / GRID
        self.dim = np.ceil(-2 * lo / self.cell).astype(int) + 1
        self.lo, self.dims = _t(lo), torch.as_tensor(self.dim, device=DEV)
        g = np.stack(np.meshgrid(*[np.arange(k) for k in self.dim], indexing="ij"), -1).reshape(-1, 3) * self.cell + lo
        self.nn = torch.full((6, len(g)), -1, dtype=torch.long, device=DEV)
        ax = _t(AXES)
        for b in range(6):                                          # one table for each way a surface can face
            m = torch.nonzero(N @ ax[b] > 0.5)[:, 0]
            if len(m):
                self.nn[b] = m[_nearest(_t(g), X[m])]
        d = _nearest(X[:512], X, 1)
        self.step = float((X[:512] - X[d]).norm(dim=1).median())

    def near(self, q, n):
        """q, n (B, p, 3) about the middle: (sample, off its plane, along the surface beyond the samples' step, faces alike)."""
        i = torch.minimum(((q - self.lo) / self.cell).round().long().clamp(min=0), self.dims - 1)
        a = n.abs().argmax(-1)
        b = 2 * a + (n.gather(-1, a[..., None])[..., 0] < 0)
        k = self.nn[b, (i[..., 0] * self.dims[1] + i[..., 1]) * self.dims[2] + i[..., 2]]
        return self._to(q, n, k, self.step / 2 + self.cell / 2)

    def exact(self, q, n):
        C = torch.cdist(torch.cat([q, 0.02 * n], -1), torch.cat([self.X, 0.02 * self.N], -1)[None].expand(len(q), -1, -1))
        return self._to(q, n, C.argmin(-1), self.step)

    def _to(self, q, n, k, slack):
        v = q - self.X[k]
        m = self.N[k]
        r = (v * m).sum(-1)
        tan = v - r[..., None] * m
        return k, r, tan, (tan.norm(dim=-1) - slack).clamp(min=0), (k >= 0) & ((m * n).sum(-1) > 0.5)


def _nearest(A, B, skip=0):
    """Index of the point of B nearest to each of A (skip=1: not itself, for A = B's first ones)."""
    if DEV == "cpu" or getattr(DEV, "type", "") == "cpu":
        from scipy.spatial import cKDTree
        k = cKDTree(B.numpy()).query(A.numpy(), min(skip + 1, len(B)))[1]
        return torch.as_tensor(k if k.ndim == 1 else k[:, -1])
    return torch.cat([torch.cdist(a, B).topk(min(skip + 1, len(B)), largest=False)[1][:, -1] for a in A.split(32768)])


def _hull(V, most=200):
    """Corners of the convex hull, the outermost ones in ``most`` directions."""
    from scipy.spatial import ConvexHull
    V = V[ConvexHull(V).vertices]
    k = np.arange(most) + 0.5
    z, a = 1 - 2 * k / most, np.pi * (1 + 5 ** 0.5) * k
    d = np.stack([np.cos(a) * np.sqrt(1 - z * z), np.sin(a) * np.sqrt(1 - z * z), z], 1)
    return V[np.unique((V @ d.T).argmax(0))]


def _rests(V):
    """Unit "down" directions the shape can rest on: faces of its hull that it doesn't tip from, the lowest of those alike."""
    from scipy.spatial import ConvexHull
    h = ConvexHull(V)
    P, tri = V[h.vertices], V[h.simplices]
    a = P.mean(0)
    vol = np.abs(np.einsum("ij,ij->i", tri[:, 0] - a, np.cross(tri[:, 1] - a, tri[:, 2] - a)))
    com = (vol[:, None] * (tri.sum(1) + a) / 4).sum(0) / vol.sum()
    n = np.unique(np.round(h.equations[:, :3], 2), axis=0)
    n = (n / np.linalg.norm(n, axis=1, keepdims=True))[:: len(n) // 2500 + 1]
    e = ((P - com) @ n.T).max(0)
    low = e <= np.where(n @ n.T > np.cos(np.radians(12)), e[None], np.inf).min(1) + 5e-4
    a = np.cross(n, np.eye(3)[np.abs(n).argmin(1)])
    a /= np.linalg.norm(a, axis=1, keepdims=True)
    for t in np.radians(np.arange(0, 360, 30)):                     # a rounded edge is a face of the hull too, but no rest
        q = np.cos(np.radians(TIP_DEG)) * n + np.sin(np.radians(TIP_DEG)) * (np.cos(t) * a + np.sin(t) * np.cross(n, a))
        low &= ((P - com) @ q.T).max(0) >= e - 5e-4
    out = []
    for k in np.flatnonzero(low)[np.argsort(e[low])]:
        if all(n[k] @ m < np.cos(np.radians(20)) for m in out):
            out.append(n[k])
    return np.array(out[:MOST_RESTS])


class _Shape:
    def __init__(self, i, scene: Scene, cams: List[_Cam], plane):
        p, rng = scene.parts[i], np.random.default_rng(0)
        V, F, self.i = p.V, p.F, i
        self.c = (V.min(0) + V.max(0)) / 2
        self.half = (V.max(0) - V.min(0)) / 2
        self.rests = _rests(V - self.c)
        self.on_table = float((V @ plane[0]).min() + plane[1]) < 0.012
        fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
        a = np.linalg.norm(fn, axis=1)
        f = np.clip(np.searchsorted(np.cumsum(a) / a.sum(), (rng.permutation(SAMPLES) + rng.random(SAMPLES)) / SAMPLES), 0, len(F) - 1)
        b = rng.dirichlet((1, 1, 1), SAMPLES)
        c = _t(self.c)
        X, N = _t((V[F[f]] * b[:, :, None]).sum(1)) - c, _t(fn[f] / np.maximum(a[f], 1e-12)[:, None])
        self.hull = _t(_hull(V - self.c))
        self.foot = (self.hull @ _t(plane[0]) + float(self.c @ plane[0] + plane[1])).clamp(-0.01, 0.01)      # their heights, near the table
        self.b0 = []                                                # how much too far each camera measures it, by the scan's mesh
        own, keep = [], torch.ones(len(X), dtype=torch.bool, device=DEV)
        for cam in cams:
            bg = cam.without({i}, set())
            m = (cam.idx == i) & (cam.ref > 0) & ((bg <= 0) | (cam.ref < bg - FRONT_M - 3 * cam.spread))
            r, q = torch.nonzero(m, as_tuple=True)
            n, good = cam.normals(cam.ref, r, q)
            e = (cam.ref - cam.z0)[m]
            e = e[e.abs() < 0.025]
            self.b0.append(float(e.median()) if len(e) > 100 else 0.0)
            P = cam.back(r, q, cam.ref[r, q])
            j = torch.as_tensor(rng.permutation(int(good.sum()))[:SAMPLES], device=DEV)
            own.append((P[good][j] - c, n[good][j]))
            r, q, z, ok = cam.pixel(X + c)                          # mesh that this camera saw through isn't there
            keep &= ~(ok & (cam.ref[r, q] > z + 0.008) & (((cam.eye - c - X) * N).sum(1) > 0) & (_near_max(cam.ref)[r, q] > z + 0.008))
        self._turns_onto_itself(X, N, *(torch.cat(x) for x in zip(*own)))
        mesh = (X[keep], N[keep])
        self.cams, self.sides = cams, []
        for k in range(len(cams)):
            sets = [(own[k], SIG_OWN, k)] + [(o, SIG_OTHER, j) for j, o in enumerate(own) if j != k] + [(mesh, SIG_MESH, len(cams))]
            Xs, Ns, S, C_ = torch.zeros((0, 3), device=DEV), torch.zeros((0, 3), device=DEV), torch.zeros(0, device=DEV), []
            for (x, n), sig, source in sets:
                if len(Xs) and len(x):
                    C = torch.cdist(x, Xs) + 0.05 * (n @ Ns.T < 0.7)
                    x, n = x[C.min(1).values > SAME_SIDE_M], n[C.min(1).values > SAME_SIDE_M]
                Xs, Ns, S = torch.cat([Xs, x]), torch.cat([Ns, n]), torch.cat([S, torch.full((len(x),), sig, device=DEV)])
                C_.append(torch.full((len(x),), source, device=DEV))
            j = torch.as_tensor(rng.permutation(len(Xs))[:SAMPLES], device=DEV)
            Xs, Ns, S, src = Xs[j], Ns[j], S[j], torch.cat(C_)[j]
            eyes = torch.stack([cam.eye for cam in cams] + [cams[k].eye]) - c
            ray = nnf.normalize(Xs - eyes[src], dim=1)
            self.sides.append(_Side(Xs, Ns, S, nnf.one_hot(src, len(cams) + 1)[:, :len(cams)].float(), ray, self._paint(Xs, Ns, i, k), self.half))

    def _turns_onto_itself(self, X, N, P, M):
        """Its own axes, and of these the one (point, direction) round which any turn leaves it as it is, or none; ball: all do.
        X, N: its whole mesh. P, M: what the cameras measured of it, which decides where the mesh, half of it guessed, isn't round."""
        g = X.mean(0)
        self.axes = torch.linalg.svd(X - g, full_matrices=False)[2].double()
        self.axes = (self.axes * torch.linalg.det(self.axes)).float()
        lim = max(0.0025, 0.03 * float(np.linalg.norm(self.half)))
        A = _turns([0, 0, 1], np.radians([25, 50, 90, 140, 180]))
        axes = list(self.axes) + [_t([0, 0, 1])]

        def turned(u, g):                                           # how far it is then from itself
            B = _onto(u).T @ A @ _onto(u)
            q, m = ((X[:600] - g) @ B.transpose(1, 2)).reshape(-1, 3) + g, (N[:600] @ B.transpose(1, 2)).reshape(-1, 3)
            k = _nearest(torch.cat([q, 0.02 * m], 1), torch.cat([X, 0.02 * N], 1))
            off = ((q - X[k]) * N[k]).sum(1).abs() + 0.02 * ((m * N[k]).sum(1) < 0.5)
            return float(torch.quantile(off.view(len(A), -1), 0.9, dim=1).max())

        bad = [turned(u, g) for u in axes]
        self.ball = max(bad[:3]) < lim
        self.free = (g, axes[int(np.argmin(bad))]) if min(bad) < lim else None
        if self.free is None:
            # A dent in the guessed back is no measurement of its turn. A handle is: it stands out further than GUESS_OFF_M.
            fits = [(off, at, u) for u in axes for off, at in [_round(P, M, u)] if off < lim and turned(u, at) < GUESS_OFF_M]
            self.free = min(fits, key=lambda x: x[0])[1:] if fits else None

    def _paint(self, X, N, i, first):
        """What the cameras' colour pictures of scan time show at the samples, ``first``'s where it saw them."""
        col = torch.full((len(X), 3), float("nan"), device=DEV)
        P = X + _t(self.c)
        for cam in [self.cams[first]] + [c for k, c in enumerate(self.cams) if k != first]:
            if cam.rgb_ref is None or cam.T_rgb is None:
                continue
            r, q, _, ok = cam.pixel(P)
            see = ok & (cam.idx[r, q] == i) & ((nnf.normalize(cam.eye - P, dim=1) * N).sum(1) > FACE)
            c, ok = _look(cam.rgb_ref, cam, P)
            m = see & ok & torch.isnan(col[:, 0])
            col[m] = c[m]
        return col


def _round(P, M, u):
    """How far measured samples are from a body turned on the axis ``u`` (inf: they don't show one), and a point of that axis."""
    side = (M @ u).abs() < 0.7
    p, m = (P[side] @ _onto(u).T).double(), (M[side] @ _onto(u).T).double()
    if len(p) < 100:
        return np.inf, None
    A, r, w = torch.stack([m[:, 1], -m[:, 0]], 1), p[:, 0] * m[:, 1] - p[:, 1] * m[:, 0], torch.ones(len(p), 1, device=DEV, dtype=torch.float64)
    for _ in range(10):                                             # the axis that the normals meet
        g = torch.linalg.pinv(A * w) @ (r[:, None] * w)
        w = 1 / (1 + ((r[:, None] - A @ g) / 0.004) ** 2)
    q = p[:, :2] - g.T
    far = q.norm(dim=1).clamp(min=0.005)
    out = (q * m[:, :2]).sum(1) > 0                                 # its outside: the inner wall has a radius of its own
    if out.sum() < 100:
        return np.inf, None
    meets = ((r - (A @ g)[:, 0]).abs() / far < 0.35)[out].float().mean()
    seen = torch.unique(torch.floor(torch.atan2(q[out, 1], q[out, 0]) / np.radians(10))).numel() / 36
    q, high = far[out], torch.round(p[out, 2] / 0.006)
    off = torch.cat([(q[high == h] - q[high == h].median()).abs() for h in torch.unique(high)])
    at = torch.cat([g[:, 0], p.new_zeros(1)]).float() @ _onto(u)
    return (float(torch.quantile(off, 0.9)) if meets > ROUND_MEET and seen > ROUND_SEEN else np.inf), at


def _near_max(d):
    """The least depth round each pixel (0 = none counts as near): seen through only where all of them are behind."""
    return -nnf.max_pool2d(-d[None, None], 3, 1, 1)[0, 0]


# ------------------------------------------------------------------------------------------------------------ the pictures
class _Now:
    """What the pictures show that nothing known explains. The same for all things of ``out``."""

    def __init__(self, views, cams, out, moved, plane, area):
        self.cams, self.d, self.dmin, self.hit, self.rgb = cams, [], [], [], []
        P, N, S, W, A, C = [], [], [], [], [], []
        n, off = _t(plane[0]), plane[1]
        rng = np.random.default_rng(0)
        for k, (v, cam) in enumerate(zip(views, cams)):
            rob = torch.as_tensor(np.asarray(v.robot, bool), device=DEV)
            d = torch.where(rob, torch.zeros_like(cam.ref), _t(v.depth))
            bg = cam.without(out, moved)
            m = (d > 0) & (bg > 0) & (d < bg - FRONT_M - 3 * cam.spread.clamp(max=0.004))
            m &= nnf.avg_pool2d(m.float()[None, None], 3, 1, 1)[0, 0] > 0.5
            r, c = torch.nonzero(m, as_tuple=True)
            X = cam.back(r, c, d[r, c])
            hgt = X @ n + off
            ok = (hgt > 0.002) & (hgt < 0.8) & (X[:, :2] > _t(area[0])).all(1) & (X[:, :2] < _t(area[1])).all(1)
            r, c, X = r[ok], c[ok], X[ok]
            nr, good = cam.normals(d, r, c)
            r, c, X, nr = r[good], c[good], X[good], nr[good]
            z = d[r, c]
            cos = (nnf.normalize(cam.eye - X, dim=1) * nr).sum(1).clamp(min=0.2)
            P.append(X); N.append(nr); C.append(torch.full((len(X),), k, device=DEV))
            A.append(z * z / (cam.fx * cam.fy) / cos)               # the surface a reading stands for
            S.append(0.001 + 0.001 / cos)
            self.d.append(d); self.rgb.append(_colour(v.rgb))
            self.dmin.append(_near_max(torch.where(d > 0, d, torch.full_like(d, 9.0))))
            lab = torch.full_like(cam.idx, -1)
            lab[r, c] = torch.arange(len(r), device=DEV)
            self.hit.append(_spread(lab))
        self.P, self.N, self.cam, self.area, self.sig = (torch.cat(x) for x in (P, N, C, A, S))
        self.ray = nnf.normalize(self.P - torch.stack([c.eye for c in cams])[self.cam], dim=1)
        self.start = np.cumsum([0] + [len(x) for x in P])
        self.lab = _clusters(self.P)
        self.used = torch.zeros(len(self.P), dtype=torch.bool, device=DEV)          # explained by a thing that was placed
        self.order = torch.as_tensor(rng.permutation(len(self.P)), device=DEV)


def _spread(lab, reach=5):
    """Index of a labelled pixel near each pixel within about ``reach`` (-1 = none)."""
    out = lab.clone()
    for _ in range(reach):
        g = nnf.pad(out[None, None].float(), (1, 1, 1, 1), value=-1)[0, 0].long()
        for s in (g[:-2, 1:-1], g[2:, 1:-1], g[1:-1, :-2], g[1:-1, 2:]):
            out = torch.where(out < 0, s, out)
    return out


def _clusters(P):
    from scipy.ndimage import label
    if not len(P):
        return torch.zeros(0, dtype=torch.long, device=DEV)
    i = np.floor(P.cpu().numpy() / CLUSTER_M).astype(int)
    i -= i.min(0)
    occ = np.zeros(i.max(0) + 1, bool)
    occ[tuple(i.T)] = True
    lab = label(occ, np.ones((3, 3, 3)))[0][tuple(i.T)] - 1
    return torch.as_tensor(lab, device=DEV)


# --------------------------------------------------------------------------------------------------------------- the search
class _Fit:
    """Poses are (R (B, 3, 3), t (B, 3)): X_now = R x + t, x about the shape's middle. b (B, cameras): how much too far each camera
    measures this thing, along its rays. It depends on what the thing is made of, is in the shape as it is in the readings, and
    turns with the shape: only when the thing has turned do the two not cancel, and then it can be told from the movement."""

    def __init__(self, shape: _Shape, now: _Now, plane, use):
        self.s, self.now, self.n, self.off = shape, now, _t(plane[0]), float(plane[1])
        self.use = use                              # (points,) bool: the clusters that count
        ids = torch.unique(now.lab[use])
        self.ncl = len(ids)
        self.cl = torch.searchsorted(ids, now.lab.clamp(max=int(ids.max())))
        self.per, nc = {}, len(shape.sides)
        self.b0, self.prior, self.damp = _t(shape.b0), _t([0.0] * 6 + [1 / SIG_LEAN ** 2] * nc), _t([1.0] * 3 + [1e3] * 3 + [0.0] * nc)

    def level(self, like):
        """The b to start from: by how much the cameras' old readings lie off the scan's mesh."""
        return self.b0.expand(len(like), -1)

    def heights(self, R, t):
        """(B, corners): how much too high the hull's corners are for a thing that stands on the table: as in the scan, or on it."""
        h = torch.einsum("bij,nj,i->bn", R, self.s.hull, self.n) + (t @ self.n)[:, None] + self.off
        return h - self.stood(R).float()[:, None] * self.s.foot

    def stood(self, R):
        """(B,) bool: upright on the table as in the scan: which corners touch it is known."""
        return ((R @ self.n) @ self.n > 0.98) & self.s.on_table

    def points(self, most):
        """Per camera (indices of at most ``most`` readings, weights to stand for all)."""
        if most not in self.per:
            o = self.now.order[self.use[self.now.order]]
            out = []
            for k in range(len(self.s.sides)):
                a = o[self.now.cam[o] == k]
                out.append((a[:most], max(1.0, len(a) / most)))
            self.per[most] = out
        return self.per[most]

    def score(self, R, t, b, most, m, tol=0.006, full=False, exact=False):
        """How well each pose fits, both ways; full: every figure (dict)."""
        now, B = self.now, len(R)
        hit, tot = torch.zeros((B, self.ncl), device=DEV), torch.zeros(self.ncl, device=DEV)
        spill, rr, rw, front, good, new, through, due, box, inbox = (torch.zeros(B, device=DEV) for _ in range(10))
        for k, (side, (a, up)) in enumerate(zip(self.s.sides, self.points(most))):
            if len(a):
                q = torch.einsum("bji,bnj->bni", R, now.P[a][None] - t[:, None])
                n = torch.einsum("bji,nj->bni", R, now.N[a])
                j, r, _, tan, like = side.exact(q, n) if exact else side.near(q, n)
                r = r - (self.lean(side, j, R, k, a) * b[:, None]).sum(-1)
                d, w = torch.sqrt(r * r + tan * tan), now.area[a] * up
                lim = tol + side.sig[j]
                on = like & (d < lim)
                close = ((q.abs() - side.half - NEAR_M) < 0).all(-1)
                box += (close * w).sum(1); inbox += (close * on * w).sum(1)
                L = nnf.one_hot(self.cl[a], self.ncl).float() * w[:, None]
                tot += L.sum(0)
                hit += (on * (1 - 0.5 * (d / lim) ** 2)) @ L
                spill += ((like & ~on & (r.abs() < lim) & (tan < 0.015)) * w).sum(1)
                rr += (on * r * r * w).sum(1); rw += (on * w).sum(1)
            cam, X = now.cams[k], torch.einsum("bij,nj->bni", R, side.X[:m]) + t[:, None]
            f = (nnf.normalize(cam.eye - X, dim=-1) * torch.einsum("bij,nj->bni", R, side.N[:m])).sum(-1) > FACE
            r, c, z, ok = self.pixel(k, m, R, X, b)
            d, w = now.d[k][r, c], (SIG_OWN / side.sig[:m]).clamp(min=0.25)
            f = f & ok & (d > 0)
            lim = tol + 0.002 + side.sig[:m]
            front += (f * w).sum(1); g = (f & ((z - d).abs() < lim)) * w
            good += g.sum(1); new += (g * (now.hit[k][r, c] >= 0)).sum(1)
            through += ((f & (z + lim < now.dmin[k][r, c])) * w).sum(1); due += ((f & (z < d + lim)) * w).sum(1)
        touched = hit > 0.15 * tot
        all_ = (hit * touched).sum(1) / (touched * tot).sum(1).clamp(min=1e-9)     # of all that is new there: something else may be, too
        e = 0.5 * all_ + 0.5 * inbox / box.clamp(min=1e-9)
        see, thr, sp = good / due.clamp(min=1e-6), through / front.clamp(min=1e-6), spill / hit.sum(1).clamp(min=1e-9)
        s = e + 0.7 * see + 0.4 * new / front.clamp(min=1e-6) - thr - 0.5 * sp.clamp(max=1)
        s = s - ((-self.heights(R, t).amin(1) - 0.004) / 0.01).clamp(0, 1)          # nothing sinks into the table
        s = torch.where((due > 0) & touched.any(1), s, torch.full_like(s, -2.0))
        if not full:
            return s
        return dict(score=s, explained=inbox / box.clamp(min=1e-9), whole=all_, visible=see, through=thr, spill=sp, front=new / front.clamp(min=1e-6), rms=torch.sqrt(rr / rw.clamp(min=1e-9)), area=rw)

    def pixel(self, k, m, R, X, b):
        """_Cam.pixel of camera k's first m samples, at X now: with the depth that this camera should measure there."""
        side, cam = self.s.sides[k], self.now.cams[k]
        r, c, z, ok = cam.pixel(X)
        own = (torch.einsum("bij,nj->bni", R, side.ray[:m]) * nnf.normalize(X - cam.eye, dim=-1)).sum(-1)
        return r, c, z + b[:, k, None] - (b[:, None] * side.src[:m]).sum(-1) * own, ok

    def lean(self, side, j, R, k, a):
        """(B, p, cameras): how far reading a lies off sample j's plane for each metre a camera measures too far."""
        m = side.N[j]
        out = -side.src[j] * (m * side.ray[j]).sum(-1, keepdim=True)
        out[..., k] += (m * torch.einsum("bji,nj->bni", R, self.now.ray[a])).sum(-1)
        return out

    def refine(self, R, t, b, most, m, reach, exact=False):
        """Steps with falling reach: readings to the shape's surface, outline to outline. Returns R, t, b, the normal matrix and,
        for each of six ways to face, how much it pulls when all surface that no camera measured lies off by 1 m that way."""
        now, nc = self.now, len(self.s.sides)
        for lim in reach:
            rows = []

            def add(X, e, r, w, guess, lean=None):
                """X (B, n, 3) on the thing, r = how far it has to go along e, w = its weight, guess: no camera measured it."""
                rows.append((X, e, r, w, (w * guess), torch.zeros((*r.shape, nc), device=DEV) if lean is None else lean))
            for k, (side, (a, up)) in enumerate(zip(self.s.sides, self.points(most))):
                if len(a):
                    q = torch.einsum("bji,bnj->bni", R, now.P[a][None] - t[:, None])
                    j, r, tv, tan, like = (side.exact if exact else side.near)(q, torch.einsum("bji,nj->bni", R, now.N[a]))
                    X = torch.einsum("bij,bnj->bni", R, q - r[..., None] * side.N[j]) + t[:, None]
                    lean = self.lean(side, j, R, k, a)
                    r = r - (lean * b[:, None]).sum(-1)
                    d = torch.sqrt(r * r + tan * tan)
                    w = like * (1 - (d / lim) ** 2).clamp(min=0) ** 2 * up / (now.sig[a] ** 2 + side.sig[j] ** 2)
                    e = torch.einsum("bij,bnj->bni", R, side.N[j])
                    add(X, e, r, w * (tan < 0.5 * lim), side.guess[j], lean)
                    over = like & (tan > 0) & (r.abs() < 0.006)
                    e = torch.einsum("bij,bnj->bni", R, nnf.normalize(tv, dim=-1))
                    add(X, e, tan, 0.3 * w * over, side.guess[j])
                cam, x = now.cams[k], side.X[:m]
                X = torch.einsum("bij,nj->bni", R, x) + t[:, None]
                N = torch.einsum("bij,nj->bni", R, side.N[:m])
                r, c, z, ok = cam.pixel(X)
                h = now.hit[k][r, c]
                f = ok & ((nnf.normalize(cam.eye - X, dim=-1) * N).sum(-1) > FACE) & (now.d[k][r, c] > z + 0.006) & (h >= 0)
                v = now.P[(now.start[k] + h.clamp(min=0)).clamp(max=len(now.P) - 1)] - X
                v = v - (v * N).sum(-1, keepdim=True) * N
                far = v.norm(dim=-1)
                w = f * (1 - (far / lim) ** 2).clamp(min=0) ** 2 * (0.3 * max(1.0, len(side.X) / m)) / (0.002 ** 2 + side.sig[:m] ** 2)
                add(X, nnf.normalize(v, dim=-1), far, w, side.guess[:m])
            h = self.heights(R, t)
            w = (h < h.amin(1, keepdim=True).clamp(max=0.004) + 0.002 + 0.006 * self.stood(R)[:, None]).float()           # what is so near the table stands on it
            w = w / w.sum(1, keepdim=True).clamp(min=1) * sum(len(a) * up for a, up in self.points(most)) * 0.2 / SIG_STAND ** 2
            add(torch.einsum("bij,nj->bni", R, self.s.hull) + t[:, None], self.n.expand(len(R), h.shape[1], 3), -h, w, ~self.stood(R)[:, None])
            X, e, r, w, wg, lean = (torch.cat(x, 1) for x in zip(*rows))
            J = torch.cat([torch.linalg.cross(X - t[:, None], e, dim=-1), e, lean], -1)
            Jw = (J * w[..., None]).transpose(1, 2)
            H, g = Jw @ J + torch.diag(self.prior), (Jw @ r[..., None])[..., 0] - self.prior * nnf.pad(b - self.b0, (6, 0))
            q = e @ R
            pull = torch.cat([q, -q], -1).clamp(min=0).transpose(1, 2) @ (J * wg[..., None])
            D = torch.diag_embed(1e-4 * torch.diagonal(H, dim1=1, dim2=2) + self.damp)
            L, bad = torch.linalg.cholesky_ex(H + D)
            x = torch.cholesky_solve(g[..., None], L)[..., 0]
            x = torch.where((bad == 0)[:, None] & torch.isfinite(x).all(1, keepdim=True), x, torch.zeros_like(x))
            x = torch.cat([x[:, :3].clamp(-0.2, 0.2), x[:, 3:].clamp(-0.02, 0.02)], 1)
            R, t, b = _exp(x[:, :3]) @ R, t + x[:, 3:6], b + x[:, 6:]
        return R, t, b, H, pull

    def apart(self, Ra, ta, R, t, m=512):
        """How far a tenth of the shape's surface lies from its surface in the pose a: 0 for a symmetry."""
        out = []
        for side in self.s.sides:
            q = (torch.einsum("bij,nj->bni", R, side.X[:m]) + t[:, None] - ta) @ Ra
            n = torch.einsum("bij,nj->bni", R, side.N[:m]) @ Ra
            _, r, _, tan, like = side.near(q, n)
            d = torch.where(like, torch.sqrt(r * r + tan * tan), torch.full_like(r, 0.05))
            out.append(torch.quantile(d, 0.9, dim=1))
        return torch.stack(out).amin(0)

    def own(self, last, around):
        """(points,) bool: the readings that lie on the thing in this pose, or all in the box around it."""
        now, R, t, out = self.now, last["R"], last["t"], torch.zeros_like(self.now.used)
        for k, side in enumerate(self.s.sides):
            a = torch.nonzero(now.cam == k)[:, 0]
            if len(a):
                j, r, _, tan, _ = side.near(((now.P[a] - t) @ R)[None], (now.N[a] @ R)[None])
                r = r - (self.lean(side, j, R[None], k, a) * last["bias"]).sum(-1)
                close = (((now.P[a] - t) @ R).abs() < side.half + NEAR_M).all(1)
                out[a] = close if around else close & (torch.sqrt(r * r + tan * tan)[0] < 0.007) & (j[0] >= 0)
        return out

    def print_off(self, R, t, b, m=2048):
        """How far off the colours are in each pose (B,), 0-1, but for one factor for the light, and whether enough of what is seen was seen
        before; what wasn't is taken to be much like the rest of the thing. nan: no colours."""
        e, cnt, known = (torch.zeros(len(R), device=DEV) for _ in range(3))
        for k, side in enumerate(self.s.sides):
            cam, rgb = self.now.cams[k], self.now.rgb[k]
            if rgb is None or cam.T_rgb is None:
                continue
            X, has = torch.einsum("bij,nj->bni", R, side.X[:m]) + t[:, None], ~torch.isnan(side.col[:m, 0])
            old = torch.where(has[:, None], side.col[:m], side.col.nanmean(0))
            f = ~torch.isnan(old[:, 0]) & ((nnf.normalize(cam.eye - X, dim=-1) * torch.einsum("bij,nj->bni", R, side.N[:m])).sum(-1) > FACE)
            r, c, z, ok = self.pixel(k, m, R, X, b)
            col, ok2 = _look(rgb, cam, X)
            w = (f & ok & ok2 & ((self.now.d[k][r, c] - z).abs() < 0.01)).float()[..., None]
            was, new = torch.nan_to_num(old)[None] * w, col * w
            known += (w[..., 0] * has).sum(1)
            gain = ((was * new).sum((1, 2)) / (was * was).sum((1, 2)).clamp(min=1e-6)).clamp(0.5, 2)
            d2 = ((new - gain[:, None, None] * was) ** 2).sum(2)
            e += torch.where(has, d2, (d2 - UNSEEN ** 2).clamp(min=0)).sum(1); cnt += w.sum((1, 2))
        return torch.where(cnt > 60, torch.sqrt(e / cnt.clamp(min=1)), torch.full_like(e, float("nan"))), known > 60


def _down(rests, n):
    """(k, 3, 3) rotations that take each resting direction to -n."""
    out = []
    for a in rests:
        v, c = np.cross(a, -n), float(a @ -n)
        if c < -0.99999:
            p = np.cross(a, [1, 0, 0] if abs(a[0]) < 0.9 else [0, 1, 0])
            out.append(2 * np.outer(p, p) / (p @ p) - np.eye(3))
        else:
            K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
            out.append(np.eye(3) + K + K @ K / (1 + c))
    return np.array(out).reshape(-1, 3, 3)


class Finder:
    """What can be prepared once for a scan, and the answers. One for each ``Scene``."""

    def __init__(self, scene: Scene):
        self.scene, self.cams, self.shapes, self.now = scene, {}, {}, None
        self.mesh = [(_t(p.V), _t(p.F, torch.long)) for p in scene.parts]
        V = np.vstack([p.V for p in scene.parts if p.kind in TABLE] or [p.V for p in scene.parts])
        self.area = V[:, :2].min(0) - 0.05, V[:, :2].max(0) + 0.05
        self.plane = _plane(np.vstack([p.V[p.N[:, 2] > 0.7] for p in scene.parts if p.kind == "support"] or [V]))

    def _cams(self, views):
        for v in views:
            if v.cam not in self.cams or self.cams[v.cam][0] is not v.ref:
                self.cams[v.cam] = v.ref, _Cam(v, self.scene, self.mesh)
                self.shapes = {}
        return [self.cams[v.cam][1] for v in views]

    def _pictures(self, views, i):
        parts = self.scene.parts
        out = {k for k, p in enumerate(parts) if p.name in self.scene.away} | {i}
        moved = {k for k, p in enumerate(parts) if k not in out and np.abs(p.T - np.eye(4)).max() > 1e-6}
        key = [id(v) for v in views], out, [parts[k].T.tobytes() for k in sorted(moved)]
        if self.now is None or self.now[0] != key:
            self.now = key, _Now(views, self._cams(views), out, moved, self.plane, self.area), views       # views: kept, so that no id comes twice
        return self.now[1]

    def prepare(self, views):
        """The shapes of all things that can move, before one does (else each is made when it is first asked for)."""
        for i in self.scene.objects:
            self.shape(i, self._cams(views))

    def shape(self, i, cams):
        key = i, tuple(id(c) for c in cams)
        if key not in self.shapes:
            self.shapes[key] = _Shape(i, self.scene, cams, self.plane)
        return self.shapes[key]

    @torch.no_grad()
    def place(self, i, views, start=None):
        """(Place or None, why). start: a 4x4 as in ``Part.T``, a guess of where it is; it may be wrong."""
        now, s, first = self._pictures(views, i), self.shape(i, self._cams(views)), None
        size = torch.bincount(now.lab[~now.used], minlength=1).cpu().numpy()
        big = [k for k in np.argsort(-size, kind="stable")[:8] if size[k] >= MIN_POINTS]
        self.last = {}
        if not big:
            return None, "nothing new is seen"
        f = _Fit(s, now, self.plane, torch.isin(now.lab, torch.as_tensor(np.array(big), device=DEV)) & ~now.used)
        R, t = self._guess(f, big)
        for most, m, keep in ((32, 48, 800), (96, 192, 96)):
            k = torch.cat([f.score(R[a:a + CHUNK], t[a:a + CHUNK], f.level(R[a:a + CHUNK]), most, m, tol=0.018) for a in range(0, len(R), CHUNK)]).topk(min(keep, len(R)))[1]
            R, t = R[k], t[k]
        R, t, b, *_ = f.refine(R, t, f.level(R), 160, 192, (0.03, 0.03, 0.025, 0.025, 0.02, 0.02, 0.015, 0.012))
        k = self._different(R, t, f.score(R, t, b, 256, 384), 12)
        best = R[k[0]]                                              # and the best one from its other ends: for the print to decide
        half = torch.cat([_exp(np.pi * s.axes)] + [_exp(a * u) for u in (s.axes[2:], s.axes[:1]) for a in (np.pi / 2, -np.pi / 2)])
        R, t, b = torch.cat([R[k], best @ half]), torch.cat([t[k], t[k[0]].expand(len(half), -1)]), torch.cat([b[k], f.level(half)])
        if start is not None:                                       # one more guess: it has to win by its fit, like the others
            M = np.asarray(start, float)
            first = _t(M[:3, :3])
            R1, t1, b1, *_ = f.refine(first[None], _t(M[:3, :3] @ s.c + M[:3, 3])[None], f.level(first[None]), 800, 512, START)
            R, t, b = torch.cat([R, R1, R1 @ half]), torch.cat([t, t1.expand(1 + len(half), -1)]), torch.cat([b, b1, f.level(half)])      # and its other ends
        R, t, b, *_ = f.refine(R, t, b, 600, 512, (0.015, 0.012, 0.01, 0.008))
        k = int(f.score(R, t, b, 1000, 1024).argmax())              # the best may only have shown up here: its other ends too
        R1, t1, b1, *_ = f.refine(R[k] @ half, t[k].expand(len(half), -1), b[k].expand(len(half), -1), 600, 512, (0.015, 0.012, 0.01, 0.008))
        R, t, b = torch.cat([R, R1]), torch.cat([t, t1]), torch.cat([b, b1])
        sc = f.score(R, t, b, 1000, 1024)
        k = [j for j in self._different(R, t, sc, 12, 0.001, 1) if sc[j] > sc.max() - 0.3]
        return self._judge(f, R[k], t[k], b[k], first)

    @torch.no_grad()
    def place_all(self, ids, views, starts=None):
        """({i: (Place or None, why)}, {i: figures}) of several things at once: the surest first, and what it explains is no longer there for the
        others. So two things that look alike don't take one place, and what stands on a moved thing is told from it."""
        now, got, sure = self._pictures(views, ids[0]), {}, []
        while True:
            for i in ids:
                if i not in got:
                    p, why = self.place(i, views, (starts or {}).get(i))
                    got[i] = p, why, self.last, self.last["fit"].own(self.last, not p) if self.last else now.used & False
            left = [i for i in ids if got[i][0] and i not in sure]
            if not left:
                break
            sure.append(max(left, key=lambda i: got[i][2]["area"] * got[i][2]["explained"] * (1 - 2 * got[i][2]["print"])))
            mine = got[sure[-1]][3]
            now.used |= mine
            for i in ids:                                           # look again for what stood on the same readings
                if i not in sure and (got[i][3] & mine).sum() > 0.1 * got[i][3].sum():
                    del got[i]
        now.used[:] = False
        return {i: got[i][:2] for i in ids}, {i: got[i][2] for i in ids}

    def _guess(self, f, big):
        """All first guesses: the thing as it stood and on its other faces, turned, on the table or as high as what is seen."""
        s, n, now = f.s, self.plane[0], f.now
        Rz = _turns(n, np.arange(YAWS) * 2 * np.pi / YAWS)
        R = torch.cat([_t(np.eye(3))[None], _t(_down(s.rests, n))])
        kind = torch.arange(len(R), device=DEV).repeat_interleave(YAWS)
        R = (Rz[None] @ R[:, None]).reshape(-1, 3, 3)
        e1 = nnf.normalize(torch.linalg.cross(f.n, _t([0.0, 1.0, 0.0])), dim=0)
        e2 = torch.linalg.cross(f.n, e1)
        o = torch.arange(-2, 3, device=DEV).float() * STEP_M
        off = (o[:, None, None] * e1 + o[None, :, None] * e2).reshape(-1, 3)
        X = torch.einsum("bij,nj->bni", R, s.sides[0].X[:768])
        h = X @ f.n
        stand = -h.amin(1) - f.off                                  # the middle's n . x when it stands on the table
        if not s.on_table:
            stand = torch.where(kind == 0, _t(s.c) @ f.n, stand)
        Rs, ts = [], []
        for c in big:
            a = (now.lab == c) & ~now.used
            P, share = now.P[a], [float((now.cam[a] == k).float().mean()) for k in range(len(s.sides))]
            mid, top = P.mean(0), torch.quantile((P @ f.n)[:50000], 0.98)
            vis = torch.zeros((len(R), 3), device=DEV)
            for k, side in enumerate(s.sides):
                x = torch.einsum("bij,nj->bni", R, side.X[:768])
                m = ((torch.einsum("bij,nj->bni", R, side.N[:768]) @ nnf.normalize(now.cams[k].eye - mid, dim=0)) > FACE).float()
                vis += share[k] * (x * m[..., None]).sum(1) / m.sum(1, keepdim=True).clamp(min=1)
            t = mid - vis
            on = top - torch.quantile(h, 0.98, dim=1)
            for z, m in ((stand, torch.ones_like(stand, dtype=torch.bool)), (on, (on - stand).abs() > 0.006)):
                tz = (t + (z - t @ f.n)[:, None] * f.n)[m]
                Rs.append(R[m].repeat_interleave(len(off), 0))
                ts.append((tz[:, None] + off).reshape(-1, 3))
        return torch.cat(Rs), torch.cat(ts)

    def _different(self, R, t, sc, most, m=0.008, deg=8):
        """The best ones that aren't the same pose twice."""
        keep = []
        cos = torch.einsum("aij,bij->ab", R, R).cpu().numpy()
        d, sc_ = torch.cdist(t, t).cpu().numpy(), sc.cpu().numpy()
        for k in np.argsort(-sc_, kind="stable"):
            if all(d[k, j] > m or cos[k, j] < 1 + 2 * np.cos(np.radians(deg)) for j in keep):
                keep.append(k)
                if len(keep) == most:
                    break
        return keep

    def _judge(self, f, R, t, b, first=None):
        """first: the turn of the start that was given. Of the ends that fit alike it only says which is told first."""
        given, first = first is not None, torch.eye(3, device=DEV) if first is None else first
        s, note, open_, clear, ends = f.s, "", "", 0.0, []
        R, t, b, H, pull = f.refine(R, t, b, 1500, 2048, (0.008, 0.006, 0.006)[-len(R) - 1:], exact=True)
        v = f.score(R, t, b, 1500, 2048, full=True, exact=True)
        sc = v["score"]
        k = int(sc.argmax())
        gap = f.apart(R[k], t[k], R, t)
        away = (lambda A, B: _angle(A, B)) if s.free is None else (lambda A, B: torch.rad2deg(torch.arccos((B @ s.free[1] @ (A @ s.free[1])).clamp(-1, 1))) * (not s.ball))
        e, known = f.print_off(R, t, b)
        much = NEXT_ALIKE if known[k] else NEXT_UNSEEN  # a side that no camera has seen before: its shape is a guess
        near = torch.nonzero((sc > sc[k] - NEXT) | (sc > sc[k] - much) & ((gap < APART_M) | (gap > ELSE_M) | (away(R[k], R) > 60))
                             | (sc > sc[k] - NEXT_UNSEEN) & (e < 0.5 * e[k]) & ((t - t[k]).norm(dim=1) < ELSE_M))[:, 0]    # there, but turned: a little worse, with a far better print
        if bool(((gap > ELSE_M) | (away(R[k], R) > 25))[near].any()):
            best = float(torch.nan_to_num(e[near], nan=9.0).min())
            keep = near[~(e[near] > 1.4 * best + 0.015)]            # the print speaks against the others
            if len(keep) < len(near) and k not in keep:
                note = "the print decided"
            k = k if k in keep else int(keep[sc[keep].argmax()])
            if bool((f.apart(R[k], t[k], R[keep], t[keep]) > ELSE_M).any()):
                open_ = "two places fit alike"
            elif bool((away(R[k], R[keep]) > 25).any()):            # the same place, turned: first what turned least
                k, note = int(keep[away(first, R[keep]).argmin()]), "which end is which isn't seen"
                same = keep[away(R[k], R[keep]) < 25]
                k = int(same[sc[same].argmax()])
            else:
                note = "the print decided"
            rest = near[away(R[k], R[near]) > 25]
            clear = float((e[rest] / e[k].clamp(min=0.02)).min()) if len(rest) else 9.0
            here = (f.apart(R[k], t[k], R[rest], t[rest]) <= ELSE_M) & ((t[rest] - t[k]).norm(dim=1) < ELSE_M) if len(rest) else rest > 0
            open2 = ~(e[rest] > max(1.4 * best + 0.015, CLEAR_PRINT * max(float(e[k]), 0.02)))                # the print doesn't speak clearly against them
            if bool((open2 & ~here).any()):
                open_ = "two places fit alike"
            for j in sorted(rest[open2 & here].tolist(), key=lambda j: -float(sc[j])):
                if all(float(away(R[o], R[j:j + 1])) > 25 for o in ends):
                    ends.append(j)
        v = dict(zip(v, torch.stack([x[k] for x in v.values()]).tolist()))
        # how well it is known: the least known of the ends that fit alike, and half of how far apart their middles are
        told, mm, deg, free = [k] + ends, 0.0, 0.0, None
        for j in told:
            # other poses that fit nearly as well, about the same way round
            like = torch.exp(-((sc - sc[j]) / 0.02).clamp(max=0).abs()) * (away(R[j], R) < 25) * ((t - t[j]).norm(dim=1) < ELSE_M)
            wide = [float((like * x ** 2).sum() / like.sum()) for x in ((t - t[j]).norm(dim=1), torch.deg2rad(away(R[j], R)))]
            C = torch.linalg.inv(H[j].double() / NOT_ALONE + 100 * torch.eye(H.shape[1], device=DEV))
            w = pull[j].double() @ C / NOT_ALONE * SIG_MESH         # the shape itself may be wrong where it was only guessed
            C = C + w.T @ w
            turned = C[:3, :3]
            if s.free is not None:
                P = torch.eye(3, device=DEV, dtype=torch.float64) - torch.outer(R[j] @ s.free[1], R[j] @ s.free[1]).double()
                turned = P @ turned @ P
            worse = 1 + LESS_SURE * max(0.0, GOOD_FIT - float(sc[j]))       # the shape or the readings are not what they should be
            mm = max(mm, 1e3 * worse * (float(torch.trace(C[3:6, 3:6])) + 3 * SIG_FIT ** 2 + wide[0]) ** 0.5)
            deg = max(deg, np.degrees((float(torch.trace(turned)) + (SIG_FIT / np.sort(s.half)[1]) ** 2 + wide[1]) ** 0.5))
        mm = float(np.hypot(mm, 500 * float(torch.cdist(t[told], t[told]).max())))
        if s.ball:
            deg, note = float(np.hypot(deg, 90)), "a ball: how it is turned isn't seen"
        T, *others = [_movement(s, R[j], t[j], first) for j in told]
        R, t = R[k], t[k]
        why = ("not enough of the new surface" if v["explained"] < MIN_EXPLAINED else "seen through" if v["through"] > MAX_THROUGH
               else "not measured where it should be" if v["visible"] < MIN_VISIBLE else "mostly hidden" if v["front"] < MIN_FRONT
               else "another shape" if v["rms"] > MAX_RMS else open_ or ("not sure enough" if mm > SURE_MM else ""))
        if given and others:
            T, *others = sorted([T] + others, key=lambda M: np.linalg.norm(M[:3, :3] - first.cpu().numpy()))
        T, *others = [self._let_down(s.i, M) for M in (T, *others)] if not why else [T] + others
        if s.free is not None:
            free = tuple((T[:3, :3] @ x.cpu().numpy() + y).astype(float) for x, y in ((s.free[0], T[:3, :3] @ s.c + T[:3, 3]), (s.free[1], 0)))
        self.last = dict(v, clear=clear, print=float(torch.nan_to_num(e[k], nan=0.2)), fit=f, R=R, t=t, bias=b[k], T=T, others=others, mm=mm, deg=deg, note=note, b=str(np.round(1e3 * b[k].cpu().numpy(), 1)), b0=str(np.round(1e3 * np.array(s.b0), 1)))
        if why:
            return None, why
        return Place(T, mm, deg, free, v["visible"], note or "found", tuple(others)), note or "found"


    def _let_down(self, i, T):
        """The pose, let down on the thing under it if it floats: the table's height is known to the fit, another thing's top isn't.
        Nothing is lifted: the other thing may have been scanned too high."""
        scene = self.scene
        V = scene.parts[i].V @ T[:3, :3].T + T[:3, 3]
        c, n = (V.min(0) + V.max(0)) / 2, int(np.linalg.norm(np.ptp(V, axis=0)) / COLUMN_M) + 4
        low, gaps = scene.columns(i, T, c, n)[0], []
        for j in scene.objects:
            if j != i and scene.parts[j].name not in scene.away:
                d = low - scene.columns(j, scene.parts[j].T, c, n)[1]
                d = d[np.abs(d) < FLOATS_M]                         # not there: nan
                if len(d) >= MIN_COLUMNS:
                    gaps.append(float(np.quantile(d, 0.05)))
        T = T.copy()
        T[2, 3] -= max(0.0, min(gaps + [float((V @ self.plane[0]).min() + self.plane[1])])) if gaps else 0.0
        return T


def _movement(s, R, t, first):
    """The pose as in ``Part.T``; a round thing is turned round its own axis as little as can be."""
    if s.free is not None:
        g, u = s.free
        A, K = first.T @ R, torch.linalg.cross(u[None].expand(3, 3), torch.eye(3, device=DEV)).T
        R1 = R @ _exp((torch.atan2((A.T * K).sum(), torch.trace(A) - u @ A @ u) * u)[None])[0]
        R, t = R1, t + R @ g - R1 @ g
    T = np.eye(4)
    U, _, Vh = np.linalg.svd(R.double().cpu().numpy())
    T[:3, :3] = U @ Vh
    T[:3, 3] = t.double().cpu().numpy() - T[:3, :3] @ s.c
    return T


def _angle(A, B):
    """Degrees between a rotation and each of (B, 3, 3)."""
    return torch.rad2deg(torch.arccos(((torch.einsum("ij,bij->b", A, B) - 1) / 2).clamp(-1, 1)))


def finder(scene: Scene) -> Finder:
    """The scan's own finder: what was prepared is kept with the scene."""
    if not hasattr(scene, "_finder"):
        scene._finder = Finder(scene)
    return scene._finder


def place(i, views: List[View], scene: Scene, start=None) -> Optional[Place]:
    """Where part i is now, or None. start: a 4x4 as in ``Part.T`` to begin from. Why not: ``finder(scene).place`` says it."""
    return finder(scene).place(i, views, start)[0]


def places(ids, views: List[View], scene: Scene, starts=None):
    """{i: (Place or None, why)} of all parts ``ids`` that left their places, at once. starts: {i: 4x4 as in ``Part.T``}, guesses of where they
    are, not for all: one more guess each, that has to win by its fit."""
    return finder(scene).place_all(list(ids), views, starts)[0] if len(ids) else {}
