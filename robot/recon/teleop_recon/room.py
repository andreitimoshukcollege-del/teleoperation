"""The room beyond the workspace box (optional parts): a floor and a backdrop cylinder, textured from the fixed
cameras' far field, so the scan is not a table floating in a void (the 12-03 v7 reference's look, made general).

    floor     a square on the floor plane: its height measured from the fixed cameras' median depth (the largest
              horizontal peak 0.4 to 1.2 m below the support), else FLOOR_FALLBACK_M below it
    backdrop  a vertical cylinder around the support's centre, from the floor up BACKDROP_H_M; its radius the median
              horizontal distance of the far-field points (clamped to RADIUS_M)

Texture: winner-takes-all per texel among the plates (blending two cameras' parallax doubles the room), from pixels that
show the far field only: no scan surface in front, robot-free, and measured depth beyond FAR_BACKDROP_M (the floor:
depth that agrees with the floor plane), or no depth and bright (the Femtos measure nothing past 3 m; dark pixels without
depth are near things they do not measure, such as a black mount). Small seen islands far from the rest are dropped;
unseen texels are inpainted near the seen ones and fade to a neutral fog (backdrop) or grey (floor). Both parts are
assumed geometry with completed colour: optional, unlit, tag completed.
"""
import numpy as np
import torch
import torch.nn.functional as Fn
from scipy import ndimage

from .device import DEV
from . import raster
from .texture import push_pull

FAR_BACKDROP_M = 1.6
FAR_FLOOR_TOL = 0.08          # floor pixels: measured depth within this share of the floor plane's
NO_DEPTH_BRIGHT = 0.25
FLOOR_SEARCH_M = (-1.2, -0.4)
FLOOR_FALLBACK_M = 0.75
RADIUS_M = (2.5, 6.0)
BACKDROP_H_M = 2.9
TEXEL_BACKDROP = 0.01
TEXEL_FLOOR = 0.012
EDGE_PX = 3
ISLAND_SHARE, ISLAND_M = 0.05, 0.3
FOG = (206, 208, 212)
FLOOR_GREY = (200, 200, 198)
FOG_START_M, FOG_RAMP_M = 0.25, 0.9
FLOOR_FADE_START_M, FLOOR_FADE_M = 0.05, 0.5
LUM = np.array([0.299, 0.587, 0.114])


def depth_points(view, D, step=2):
    """Base-frame points of a depth image (h, w) metres seen from PinView `view`, every `step` pixels."""
    v, u = np.mgrid[0:D.shape[0]:step, 0:D.shape[1]:step]
    d = D[v, u]
    ok = d > 0
    return view.backproject(u[ok].astype(float), v[ok].astype(float), d[ok].astype(float))


def floor_height(P, n, d):
    """(height of the floor relative to the support (negative), source text)."""
    h = P @ n + d
    sel = h[(h > FLOOR_SEARCH_M[0]) & (h < FLOOR_SEARCH_M[1])]
    if len(sel) > 300:
        hist, edges = np.histogram(sel, 160, FLOOR_SEARCH_M)
        if hist.max() > 150:
            k = int(hist.argmax())
            return float(0.5 * (edges[k] + edges[k + 1])), f"measured ({int(hist.max())} points in the peak)"
    return -FLOOR_FALLBACK_M, f"assumed {FLOOR_FALLBACK_M} m below the support (no floor peak in the fixed cameras' depth)"


def grid_mesh(view, D, step=2, jump=0.03):
    """A triangle mesh over a depth image (base frame): neighbours joined where their depths agree within `jump`
    (relative), so depth edges stay open."""
    h, w = D.shape
    v, u = np.mgrid[0:h:step, 0:w:step]
    d = D[v, u]
    H, W = d.shape
    P = view.backproject(u.ravel().astype(float), v.ravel().astype(float), np.maximum(d.ravel(), 1e-3).astype(float))
    idx = np.arange(H * W).reshape(H, W)
    a, b, c, e = idx[:-1, :-1], idx[:-1, 1:], idx[1:, :-1], idx[1:, 1:]
    da, db, dc, de = d[:-1, :-1], d[:-1, 1:], d[1:, :-1], d[1:, 1:]
    Q = np.stack([da, db, dc, de])
    ok = (Q > 0).all(0) & (Q.max(0) - Q.min(0) < jump * Q.min(0).clip(1e-3))
    F = np.concatenate([np.stack([a[ok], c[ok], b[ok]], 1), np.stack([b[ok], c[ok], e[ok]], 1)])
    return P, F


class Room:
    def __init__(self, support, plates, depth_views, scan_meshes, plate_gains=None, inpaint=None, wires=None,
                 log=print):
        """support: surfaces.Support; plates {cid: dict(img, valid, K, T, w, h)}; depth_views {cid: (PinView, D)}
        (the fixed cameras' median depth); scan_meshes [(V, F)] (what stands in front of the room); plate_gains
        {cid: (3,)}; wires: wirestep.Tubes or None (a tube's own picture is not painted on the room behind it)."""
        self.sp, self.plates, self.depth_views, self.meshes = support, plates, depth_views, scan_meshes
        self.gains = plate_gains or {}
        self.inpaint, self.wires = inpaint, wires
        self.log = log
        self.info = {}

    # -------------------------------------------------------------------------------------------- the geometry
    def measure(self):
        n, d = self.sp.n, self.sp.d
        P = np.concatenate([depth_points(v, D) for v, D in self.depth_views.values()] or [np.zeros((0, 3))])
        self.floor_h, src = floor_height(P, n, d)
        cells = self.sp.observed | self.sp.completed
        C = self.sp.cell_centres()[cells]
        ctr = C.mean(0) if len(C) else self.sp.o
        self.centre = ctr - (ctr @ n + d) * n + self.floor_h * n      # on the floor, under the support's middle
        far = []
        for v, D in self.depth_views.values():
            Pv = depth_points(v, np.where(D > FAR_BACKDROP_M, D, 0))
            if len(Pv):
                far.append(Pv)
        if far:
            Q = np.concatenate(far) - self.centre
            r = np.linalg.norm(Q - (Q @ n)[:, None] * n, axis=1)
            R, rsrc = float(np.clip(np.median(r), *RADIUS_M)), f"median far-field distance ({len(r)} points)"
        else:
            R, rsrc = RADIUS_M[0], "no far-field depth: the smallest radius"
        self.R = R
        self.info = dict(floor=dict(height_below_support_m=round(-self.floor_h, 3), source=src),
                         backdrop=dict(radius_m=round(R, 3), radius_source=rsrc, height_m=BACKDROP_H_M,
                                       centre=np.round(self.centre, 4).tolist()))
        self.log(f"  room: floor {-self.floor_h:.3f} m below the support ({src}); backdrop radius {R:.2f} m ({rsrc})")

    # -------------------------------------------------------------------------------------------- per plate
    def _plate_maps(self):
        """Per plate: (img float (h, w, 3) torch with its gain, far-field ok (h, w) bool torch for the backdrop,
        measured depth Dm (h, w) torch, scan depth Ds (h, w) torch, K, T, w, h)."""
        V = np.vstack([m[0] for m in self.meshes])
        off = np.cumsum([0] + [len(m[0]) for m in self.meshes[:-1]])
        F = np.vstack([m[1] + o for m, o in zip(self.meshes, off)])
        out = {}
        for cid, p in self.plates.items():
            K, T, w, h = np.asarray(p["K"]), np.asarray(p["T"]), int(p["w"]), int(p["h"])
            Ds = raster.render(V, F, T, K, w, h)[0][0]
            if cid in self.depth_views:
                Pm, Fm = grid_mesh(*self.depth_views[cid])
                Dm = raster.render(Pm, Fm, T, K, w, h)[0][0] if len(Fm) else torch.zeros(h, w, device=DEV)
            else:
                Dm = torch.zeros(h, w, device=DEV)
            img = torch.as_tensor(p["img"], device=DEV).float() / 255.0
            g = torch.as_tensor(np.asarray(self.gains.get(cid, (1.0, 1.0, 1.0)), float), device=DEV).float()
            lum = img @ torch.as_tensor(LUM, device=DEV).float()
            valid = torch.as_tensor(p["valid"], device=DEV)
            free = base = valid & (Ds <= 0)
            if self.wires is not None:
                base = free & torch.as_tensor(np.isinf(self.wires.hidden[f"{cid} plate"]), device=DEV)
            far = base & ((Dm > FAR_BACKDROP_M) | ((Dm <= 0) & (lum > NO_DEPTH_BRIGHT)))
            out[cid] = dict(img=(img * g).clamp(0, 1), far=self._erode(far), joined=self._erode(far | (free & ~base)),
                            base=base, lum=lum, Dm=Dm, K=K, T=T, w=w, h=h)
        return out

    @staticmethod
    def _erode(m, r=EDGE_PX):
        return -Fn.max_pool2d(-m.float()[None, None], 2 * r + 1, 1, r)[0, 0] > 0.5

    @staticmethod
    def _sample(X, pm, okmap):
        """Score (n,) and colour (n, 3) of points X (n, 3) torch in one plate: score 0 where not ok; else how central
        the pixel is (1 in the middle, 0 at the border)."""
        R = torch.as_tensor(pm["T"][:3, :3], device=DEV).float()
        t = torch.as_tensor(pm["T"][:3, 3], device=DEV).float()
        Xc = X @ R.T + t
        z = Xc[:, 2]
        K = pm["K"]
        u = float(K[0, 0]) * Xc[:, 0] / z.clamp(min=1e-6) + float(K[0, 2])
        v = float(K[1, 1]) * Xc[:, 1] / z.clamp(min=1e-6) + float(K[1, 2])
        w, h = pm["w"], pm["h"]
        inside = (z > 0.05) & (u >= 0) & (u <= w - 1) & (v >= 0) & (v <= h - 1)
        ui, vi = u.round().long().clamp(0, w - 1), v.round().long().clamp(0, h - 1)
        ok = inside & okmap[vi, ui]
        cen = 1 - torch.maximum((u / (w - 1) * 2 - 1).abs(), (v / (h - 1) * 2 - 1).abs())
        sc = torch.where(ok, 0.05 + cen.clamp(min=0), torch.zeros_like(cen))
        g = torch.stack([(u + 0.5) / w * 2 - 1, (v + 0.5) / h * 2 - 1], -1)[None, None]
        col = Fn.grid_sample(pm["img"].permute(2, 0, 1)[None], g, mode="bilinear", align_corners=False)[0, :, 0].T
        return sc, col, z

    def _wta(self, X, maps, okfn):
        best = torch.zeros(len(X), device=DEV)
        col = torch.zeros(len(X), 3, device=DEV)
        src = torch.full((len(X),), -1, dtype=torch.long, device=DEV)
        for k, (cid, pm) in enumerate(sorted(maps.items())):
            sc, c, z = self._sample(X, pm, okfn(pm, X))
            better = sc > best
            best = torch.where(better, sc, best)
            col[better] = c[better]
            src[better] = k
        return col, best > 0, src

    # -------------------------------------------------------------------------------------------- the parts
    def parts(self):
        """[part dict(name, label, V, N, UV, F, cls, tex, cls_tex, optional, unlit, texel_completed_share, meta)]."""
        self.measure()
        maps = self._plate_maps()
        n, e1, e2 = self.sp.n, self.sp.u, self.sp.v
        out = []
        # ---- backdrop
        R, Hb = self.R, BACKDROP_H_M
        texel = max(TEXEL_BACKDROP, 2 * np.pi * R / 4000)
        Wt, Ht = int(np.ceil(2 * np.pi * R / texel)), int(np.ceil(Hb / texel))
        th = (np.arange(Wt) + 0.5) / Wt * 2 * np.pi
        zz = Hb * (1 - (np.arange(Ht) + 0.5) / Ht)
        ring = np.cos(th)[:, None] * e1 + np.sin(th)[:, None] * e2
        X = self.centre + R * ring[None] + zz[:, None, None] * n
        Xt = torch.as_tensor(X.reshape(-1, 3), device=DEV).float()
        col, seen, src = self._wta(Xt, maps, lambda pm, X: pm["far"])
        col, seen = col.reshape(Ht, Wt, 3), seen.reshape(Ht, Wt)
        # what only a wire's hidden pixels part from the rest is no island
        joined = seen if self.wires is None else self._wta(Xt, maps, lambda pm, X: pm["joined"])[1].reshape(Ht, Wt)
        dropped = self._drop_islands(joined.cpu().numpy(), texel) & seen.cpu().numpy()
        seen = seen & ~torch.as_tensor(dropped, device=DEV)
        tex = self._fill(col, seen, texel, FOG, FOG_START_M, FOG_RAMP_M, vertical=True)
        NS = 256
        tb = np.linspace(0, 2 * np.pi, NS + 1)
        rb = self.centre + R * (np.cos(tb)[:, None] * e1 + np.sin(tb)[:, None] * e2)
        V = np.vstack([rb, rb + Hb * n])
        Fb = np.concatenate([np.stack([np.arange(NS), np.arange(NS) + 1, np.arange(NS) + NS + 2], 1),
                             np.stack([np.arange(NS), np.arange(NS) + NS + 2, np.arange(NS) + NS + 1], 1)])
        N = -np.vstack([np.cos(tb)[:, None] * e1 + np.sin(tb)[:, None] * e2] * 2)
        Fb = self._orient(V, Fb, N)
        UV = np.vstack([np.stack([tb / (2 * np.pi), np.zeros(NS + 1)], 1), np.stack([tb / (2 * np.pi), np.ones(NS + 1)], 1)])
        share = float(seen.float().mean())
        self.info["backdrop"].update(texture=[Wt, Ht], texel_m=round(texel, 4), seen_share=round(share, 4),
                                     islands_dropped_texels=int(dropped.sum()))
        out.append(self._part("backdrop", "the room beyond the box (a cylinder textured from the far field)", V, N, UV,
                              Fb, tex, seen.cpu().numpy(), dict(kind="backdrop", **self.info["backdrop"])))
        # ---- floor
        texel = TEXEL_FLOOR
        S = int(np.ceil(2 * R / texel))
        a = -R + (np.arange(S) + 0.5) * texel
        A, B = np.meshgrid(a, a[::-1], indexing="xy")          # row 0 = +e2 (v = 1)
        X = self.centre + A[..., None] * e1 + B[..., None] * e2
        Xt = torch.as_tensor(X.reshape(-1, 3), device=DEV).float()
        measured = self.info["floor"]["source"].startswith("measured")

        if measured:
            for pm in maps.values():
                pm["floor_ok"] = self._floor_pixels(pm, n, self.sp.d - self.floor_h)

        def floor_ok(pm, Xq):
            if measured:
                return pm["floor_ok"]
            return self._erode(pm["base"] & ((pm["Dm"] > 1.2) | ((pm["Dm"] <= 0) & (pm["lum"] > NO_DEPTH_BRIGHT))))
        col, seen, _ = self._wta(Xt, maps, floor_ok)
        inside = torch.as_tensor((A ** 2 + B ** 2 <= R ** 2).reshape(-1), device=DEV)
        seen = (seen & inside).reshape(S, S)
        tex = self._fill(col.reshape(S, S, 3), seen, texel, FLOOR_GREY, FLOOR_FADE_START_M, FLOOR_FADE_M)
        c0 = self.centre
        V = np.array([c0 - R * e1 - R * e2, c0 + R * e1 - R * e2, c0 + R * e1 + R * e2, c0 - R * e1 + R * e2])
        UV = np.array([[0, 0], [1, 0], [1, 1], [0, 1.0]])
        Ff = self._orient(V, np.array([[0, 1, 2], [0, 2, 3]]), np.repeat(n[None], 4, 0))
        self.info["floor"].update(texture=[S, S], texel_m=texel, seen_share=round(float(seen.float().mean()), 4),
                                  side_m=round(2 * R, 3))
        out.append(self._part("floor", "the floor (its height measured or assumed, colour from the far field)", V,
                              np.repeat(n[None], 4, 0), UV, Ff, tex, seen.cpu().numpy(), dict(kind="floor", **self.info["floor"])))
        return out

    def _floor_pixels(self, pm, n, d_floor):
        """Pixels whose measured depth lies on the floor plane (n.x + d_floor = 0) within FAR_FLOOR_TOL of the
        distance, or have no depth and are bright; and nothing of the scan in front."""
        K, T, w, h = pm["K"], pm["T"], pm["w"], pm["h"]
        vv, uu = torch.meshgrid(torch.arange(h, device=DEV).float(), torch.arange(w, device=DEV).float(), indexing="ij")
        x = (uu - float(K[0, 2])) / float(K[0, 0])
        y = (vv - float(K[1, 2])) / float(K[1, 1])
        R = torch.as_tensor(T[:3, :3], device=DEV).float()
        C = torch.as_tensor(-T[:3, :3].T @ T[:3, 3], device=DEV).float()
        ray = torch.stack([x, y, torch.ones_like(x)], -1) @ R            # base direction with z_cam = 1
        nt = torch.as_tensor(n, device=DEV).float()
        den = ray @ nt
        zf = -(C @ nt + float(d_floor)) / torch.where(den.abs() > 1e-6, den, torch.full_like(den, 1e-6))
        Dm = pm["Dm"]
        agree = (zf > 0) & (Dm > 0) & ((Dm - zf).abs() < FAR_FLOOR_TOL * zf)
        nodepth = (Dm <= 0) & (pm["lum"] > NO_DEPTH_BRIGHT) & (zf > 0)
        return self._erode(pm["base"] & (agree | nodepth))

    @staticmethod
    def _drop_islands(seen, texel):
        lab, nl = ndimage.label(seen)
        if nl <= 1:
            return np.zeros_like(seen)
        sz = np.asarray(ndimage.sum(np.ones_like(lab), lab, range(1, nl + 1)))
        big = np.isin(lab, 1 + np.flatnonzero(sz >= ISLAND_SHARE * sz.max()))
        dist = ndimage.distance_transform_edt(~big) * texel
        mind = np.asarray(ndimage.minimum(dist, lab, range(1, nl + 1)))
        far = (sz < ISLAND_SHARE * sz.max()) & (mind > ISLAND_M)
        return np.isin(lab, 1 + np.flatnonzero(far))

    def _fill(self, col, seen, texel, grey, start_m, ramp_m, vertical=False):
        """(H, W, 3) uint8: seen texels kept; the rest inpainted, then faded to `grey` with the distance from the seen."""
        grey_t = torch.as_tensor(np.asarray(grey, float) / 255.0, device=DEV).float()
        if not bool(seen.any()):
            img = grey_t.expand(*seen.shape, 3).clone()
        else:
            filled = self.inpaint(col, seen) if self.inpaint is not None else push_pull(col, seen)
            dist = torch.as_tensor(ndimage.distance_transform_edt(~seen.cpu().numpy()) * texel, device=DEV).float()
            k = ((dist - start_m) / ramp_m).clamp(0, 1)[..., None]
            g = grey_t
            if vertical:
                vg = torch.linspace(1, 0, seen.shape[0], device=DEV)[:, None, None]   # row 0 is the top
                g = grey_t * (0.92 + 0.08 * vg)
            img = torch.where(seen[..., None], col, filled * (1 - k) + g * k)
        return (img.clamp(0, 1) * 255 + 0.5).byte().cpu().numpy()

    @staticmethod
    def _orient(V, F, N):
        fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
        flip = (fn * N[F[:, 0]]).sum(1) < 0
        F = F.copy()
        F[flip] = F[flip][:, [0, 2, 1]]
        return F

    @staticmethod
    def _part(name, label, V, N, UV, F, tex, seen, meta):
        """seen: (H, W) bool in the texture's orientation (row 0 = top): the texels a view measured. The class texture
        marks the rest completed (255), as on every other part; the tag stays completed (the geometry is assumed and
        the part is optional backdrop, whatever share of it a camera saw)."""
        seen = np.asarray(seen, bool)
        assert seen.shape == tex.shape[:2], (seen.shape, tex.shape)
        cls_tex = np.where(seen, 0, 255).astype(np.uint8)
        return dict(name=name, label=label, V=np.asarray(V, float), N=np.asarray(N, float), UV=np.asarray(UV, float),
                    F=np.asarray(F, np.int64), cls=np.full(len(V), 2, np.uint8), tex=np.ascontiguousarray(tex),
                    cls_tex=cls_tex, optional=True, unlit=True, tag="completed",
                    texel_completed_share=1.0 - float(seen.mean()), meta=meta)
