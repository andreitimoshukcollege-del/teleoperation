"""One texture atlas for the whole scan, each surface coloured from its best view (ADR 0040 amendment 3 item 4).

Charts: a part's faces grouped by the dominant axis of their normal (six directions; a plane part is one chart in its
own basis), split into connected pieces, projected flat, and shelf-packed into one atlas. Each texel's best view
maximises visibility x cos(incidence) x (f / z) x distance from the image border x not-robot; a fixed camera's
robot-free median image ("plate") gets a 1.4x preference. A chart takes its single best view; texels that view cannot
see fall back to their own best view. Per-view gains match the moving camera's exposure to the plates. Texels no view
sees are filled by push-pull and marked completed in the class texture (255 = completed, 0 = seen).
"""
import numpy as np
import torch
import torch.nn.functional as Fn
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

from .device import DEV
from . import raster

SPEC_RATIO, SPEC_ADD = 1.15, 0.03     # support: a sample this much brighter than the views' median is a highlight
DARK_RATIO, DARK_SUB = 0.55, 0.02     # ... a moving view's sample this much darker is the robot or its shadow
SPEC_REF_Q = 0.3                      # ... both against this quantile of the views' luminance (a glossy table reflects
                                      # the room in most views, so the darker views are nearer its own colour)
SPEC_MIN_VIEWS = 3                    # ... judged only where at least this many views see the texel
SUPPORT_BLEND_POW = 3                 # support texels: the views blended with weight score^this
AXES = np.array([[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]], float)
PAD = 3


class View:
    """A colour view to texture from: image (h, w, 3) uint8 RGB, valid (h, w) bool (not robot, inside the image),
    K, T_cam_base, plate (fixed camera median) or not, and a gain group."""

    def __init__(self, name, img, valid, K, T, plate, lab=None):
        v = np.asarray(valid, bool).copy()             # eroded by a pixel: bilinear colour never mixes in a masked one
        v[1:] &= valid[:-1]
        v[:-1] &= valid[1:]
        v[:, 1:] &= valid[:, :-1]
        v[:, :-1] &= valid[:, 1:]
        self.name, self.img, self.valid, self.K, self.T, self.plate = name, img, v, np.asarray(K), np.asarray(T), plate
        self.h, self.w = img.shape[:2]
        # lab (h, w) int: the atlas part index whose mask covers the pixel, -1 none, -2 a mask's edge band; None = the
        # view was not segmented (no restriction)
        self.lab = lab


def face_normals(V, F):
    n = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    return n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-15)


def charts_of(V, F, basis=None):
    """[(face indices, (e1, e2))] for one part."""
    if basis is not None:
        return [(np.arange(len(F)), basis)]
    fn = face_normals(V, F)
    g = np.argmax(fn @ AXES.T, 1)
    out = []
    for a in range(6):
        fi = np.flatnonzero(g == a)
        if not len(fi):
            continue
        sub = F[fi]
        rows = np.repeat(np.arange(len(fi)), 3)
        A = coo_matrix((np.ones(len(rows)), (rows, sub.ravel())), shape=(len(fi), len(V))).tocsr()
        adj = A @ A.T
        nc, lab = connected_components(adj, directed=False)
        ax = AXES[a]
        e1 = np.array([0, 1.0, 0]) if abs(ax[0]) > 0.5 else np.array([1.0, 0, 0])
        e2 = np.cross(ax, e1)
        for c in range(nc):
            out.append((fi[lab == c], (e1, e2)))
    return out


def pack(sizes, max_side=4096):
    """Shelf packing: sizes [(w, h)] texels -> offsets [(x, y)], (W, H)."""
    order = sorted(range(len(sizes)), key=lambda i: -sizes[i][1])
    area = sum(w * h for w, h in sizes)
    W = int(max(max(w for w, _ in sizes), np.ceil(np.sqrt(area) * 1.15)))
    W = max(min(max_side, (W + 3) // 4 * 4), max(w for w, _ in sizes))
    x = y = sh = 0
    offs = [None] * len(sizes)
    for i in order:
        w, h = sizes[i]
        if x + w > W:
            x, y, sh = 0, y + sh, 0
        offs[i] = (x, y)
        x += w
        sh = max(sh, h)
    H = (y + sh + 3) // 4 * 4
    return offs, (W, H)


class Atlas:
    """Parts unwrapped into one atlas. parts: [dict(name, V, F, texel (m), basis or None)]. Each part's charts are
    shelf-packed into their own block and the blocks are stacked vertically, so a part's texture is a crop of the
    atlas (the headset file carries one texture per part). After construction, per part in self.out: V, F (vertices
    split at chart seams), UV over the whole atlas (v up: row 0 = v 1), src_vert (index into the part's V) and its
    block (x0, y0, w, h)."""

    def __init__(self, parts, max_side=4096):
        self.parts = parts
        scale = 1.0
        while True:
            charts, blocks, y = [], [], 0
            for pi, p in enumerate(parts):
                V, F = p["V"], p["F"]
                pc = []
                for fi, (e1, e2) in charts_of(V, F, p.get("basis")):
                    vi, inv_ = np.unique(F[fi], return_inverse=True)
                    xy = np.stack([V[vi] @ e1, V[vi] @ e2], 1) / (p["texel"] * scale)
                    xy = xy - xy.min(0) + PAD
                    size = tuple(np.ceil(xy.max(0) + PAD).astype(int) + 1)
                    pc.append(dict(part=pi, faces=fi, verts=vi, F=inv_.reshape(-1, 3), xy=xy, size=size))
                offs, (bw, bh) = pack([c["size"] for c in pc], max_side)
                for c, o in zip(pc, offs):
                    c["off"] = (o[0], o[1] + y)
                blocks.append((0, y, bw, bh))
                y += bh
                charts += pc
            W = max(b[2] for b in blocks)
            if y <= max_side and W <= max_side:
                break
            scale *= 1.15
        self.scale, self.W, self.H, self.charts, self.blocks = scale, W, y, charts, blocks
        self.out = []
        for pi, p in enumerate(parts):
            Vs, Fs, UVs, Cid, src, n = [], [], [], [], [], 0
            for ci, c in enumerate(charts):
                if c["part"] != pi:
                    continue
                Vs.append(p["V"][c["verts"]])
                Fs.append(c["F"] + n)
                px = c["xy"] + np.array(c["off"])
                UVs.append(np.stack([px[:, 0] / W, 1 - px[:, 1] / y], 1))
                Cid.append(np.full(len(c["F"]), ci))
                src.append(c["verts"])
                n += len(c["verts"])
            self.out.append(dict(name=p["name"], V=np.vstack(Vs), F=np.vstack(Fs), UV=np.vstack(UVs),
                                 chart=np.concatenate(Cid), src_vert=np.concatenate(src), block=blocks[pi]))

    def crop(self, pi, img):
        """Part pi's block of an atlas image, and its UVs remapped to the crop."""
        x0, y0, w, h = self.out[pi]["block"]
        UV = self.out[pi]["UV"]
        px = np.stack([UV[:, 0] * self.W, (1 - UV[:, 1]) * self.H], 1) - [x0, y0]
        return img[y0:y0 + h, x0:x0 + w], np.stack([px[:, 0] / w, 1 - px[:, 1] / h], 1).clip(0, 1)

    def texels(self):
        """Per texel (H, W): position (3), normal (3), part index, chart index; covered mask."""
        P = torch.zeros(self.H, self.W, 3, device=DEV)
        N = torch.zeros(self.H, self.W, 3, device=DEV)
        part = torch.full((self.H, self.W), -1, dtype=torch.long, device=DEV)
        chart = torch.full((self.H, self.W), -1, dtype=torch.long, device=DEV)
        for pi, o in enumerate(self.out):
            fn = face_normals(o["V"], o["F"])
            vn = np.zeros_like(o["V"])
            np.add.at(vn, o["F"].ravel(), np.repeat(fn, 3, 0))
            vn /= np.maximum(np.linalg.norm(vn, axis=1, keepdims=True), 1e-12)
            # chart id carried as a flat attribute (all three corners share it)
            Fe = np.arange(len(o["F"]) * 3).reshape(-1, 3)
            UVe = o["UV"][o["F"]].reshape(-1, 2)
            A = np.concatenate([o["V"][o["F"]].reshape(-1, 3), vn[o["F"]].reshape(-1, 3),
                                np.repeat(o["chart"], 3)[:, None].astype(float)], 1)
            a, cov = raster.rasterize_uv(UVe, Fe, A, self.W, self.H)
            P[cov] = a[cov][:, :3]
            nn = a[cov][:, 3:6]
            N[cov] = nn / nn.norm(dim=-1, keepdim=True).clamp(min=1e-9)
            part[cov] = pi
            chart[cov] = torch.round(a[cov][:, 6]).long()
        return P, N, part, chart, part >= 0


MATTE_BASE_M = 0.05                   # support's matte finish: its shading taken as a median filter this wide (keeps a
                                      # seam between views or a glare patch as a step, so it is removed whole) ...
MATTE_DETAIL = (-0.6, 0.25)           # ... the detail left over (cables, tape, texture), clamped to this share of the
                                      # median luminance, laid on the median luminance
MATTE_FAINT = 0.1                     # ... detail fainter than this share of it is dropped (soft threshold): the
                                      # traces of misaligned views, not marks on the table
MATTE_CHROMA = 0.25                   # ... colour: this share the texel's own, the rest the median colour
MATTE_DARK = 0.6                      # ... a dark blob (below this x the median) at least MATTE_BLOB_M across is a
MATTE_BLOB_M = 0.015                  # shadow or a footprint and becomes the median colour; thinner dark lines (cables,
                                      # tape) stay
MATTE_FEATHER_M = 0.006               # ... replaced blobs and the unseen texels blended in over this width


def matte_support(rgb, known, texel_m, flat=None):
    """A support's texture as a matte, evenly lit surface (rgb (h, w, 3) uint8, known (h, w) seen texels, texel_m
    metres per texel). The shading (a median filter MATTE_BASE_M wide: seams between views, glare, shadows) is replaced
    by the median luminance and only the finer detail (cables, tape) kept; dark blobs wider than MATTE_BLOB_M become
    the median colour, and every texel not seen is the median colour (a flat grey rather than an invented pattern).
    flat (h, w) bool, when given: where the depth says the surface is flat (surroundings.support_flat); a dark blob is
    made the median colour only there, so a heap of cable the depth sees rise off the table keeps its colour.
    Returns uint8 rgb and the median colour (or None when too little is seen)."""
    import cv2
    known = np.asarray(known, bool)
    if known.sum() < 16:
        return rgb.copy(), None
    img = rgb.astype(np.float32) / 255.0
    med = np.median(img[known], 0)
    L = img @ np.array([0.299, 0.587, 0.114], np.float32)
    Lm = float(np.median(L[known]))
    L = np.where(known, L, Lm)
    k = max(3, int(round(MATTE_BASE_M / texel_m)) | 1)
    base = cv2.medianBlur((L.clip(0, 1) * 255 + 0.5).astype(np.uint8), k).astype(np.float32) / 255.0
    det = L - base
    det = np.sign(det) * np.maximum(np.abs(det) - MATTE_FAINT * Lm, 0)      # faint lines (seams, blur) dropped
    det = np.clip(det, MATTE_DETAIL[0] * Lm, MATTE_DETAIL[1] * Lm)
    t = Lm + det
    own = img * (t / np.maximum(L, 1e-3))[..., None]
    img = MATTE_CHROMA * own + (1 - MATTE_CHROMA) * med[None, None] * (t / max(Lm, 1e-3))[..., None]
    r = max(1, int(round(MATTE_BLOB_M / texel_m / 2)))
    ker = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))
    dark = (known & (t < MATTE_DARK * Lm)).astype(np.uint8)
    blob = cv2.dilate(cv2.morphologyEx(dark, cv2.MORPH_OPEN, ker), ker) > 0
    if flat is not None:
        blob &= np.asarray(flat, bool)
    flat = blob | ~known
    w = np.maximum(cv2.GaussianBlur(flat.astype(np.float32), (0, 0), max(0.5, MATTE_FEATHER_M / texel_m)), flat)
    img = img * (1 - w[..., None]) + med[None, None] * w[..., None]
    return (img.clip(0, 1) * 255 + 0.5).astype(np.uint8), med


def push_pull(img, known, levels=12):
    """Fill unknown texels (img (H, W, C) torch, known (H, W) bool) from known ones by a push-pull pyramid."""
    x = torch.where(known[..., None], img, torch.zeros_like(img)).permute(2, 0, 1)[None]
    w = known.float()[None, None]
    pyr = [(x, w)]
    for _ in range(levels):
        if min(x.shape[-2:]) < 2:
            break
        x = Fn.avg_pool2d(x * 1.0, 2, ceil_mode=True) * 4
        w = Fn.avg_pool2d(w, 2, ceil_mode=True) * 4
        pyr.append((x, w))
    xs, ws = pyr[-1]
    cur = xs / ws.clamp(min=1e-9)
    for x, w in reversed(pyr[:-1]):
        up = Fn.interpolate(cur, size=x.shape[-2:], mode="bilinear", align_corners=False)
        cur = torch.where(w > 0, x / w.clamp(min=1e-9), up)
    return cur[0].permute(1, 2, 0)


def scene_depth(meshes, K, T, w, h):
    """Depth (h, w) of the scan's meshes [(V, F)] in one view (0 = nothing)."""
    V = np.vstack([m[0] for m in meshes])
    off = np.cumsum([0] + [len(m[0]) for m in meshes[:-1]])
    F = np.vstack([m[1] + o for m, o in zip(meshes, off)])
    return raster.render(V, F, T, K, w, h)[0][0]


@torch.no_grad()
def bake(atlas, views, meshes, plate_bias=1.4, border_px=20, vis_tol=0.012, object_parts=(), support_parts=(), log=print):
    """Colour (H, W, 3) uint8 sRGB and class (H, W) uint8 (255 completed) for the atlas from the views. With masks
    (View.lab), an object part's texel takes colour only from inside that object's mask, and any other texel only from
    outside every object mask, so the table's colour never lands on an object's edge nor an object's on the table.

    Exposure: each plate gets a per-channel gain to the plates' mean on support texels two plates see; each moving
    view a gain to the plates. On support parts only (support_parts), a view's colour is not used where it is a
    highlight (luminance above SPEC_RATIO x the SPEC_REF_Q quantile of the views that see the texel, plus SPEC_ADD) or, for a moving
    view, far darker than that (DARK_RATIO: the robot's chassis or its shadow in a wrist frame; where fewer than
    SPEC_MIN_VIEWS see the texel, far darker than the whole support's reference): a flat table's
    specular streak moves with the camera, so the views that see the texel without it outvote the one that does.
    Objects keep their single best view (a consensus there blurs edges and ghosts thin things)."""
    P, N, part, chart, cov = atlas.texels()
    H, W = cov.shape
    idx = torch.nonzero(cov.reshape(-1))[:, 0]
    Pc, Nc, Cc = P.reshape(-1, 3)[idx], N.reshape(-1, 3)[idx], chart.reshape(-1)[idx]
    Pt = part.reshape(-1)[idx].long()
    isobj = torch.zeros(len(idx), dtype=torch.bool, device=DEV)
    for p in object_parts:
        isobj |= Pt == int(p)
    nv = len(views)
    score = torch.zeros(nv, len(idx), device=DEV)
    cols = []
    for k, v in enumerate(views):
        R = torch.as_tensor(v.T[:3, :3], dtype=torch.float32, device=DEV)
        t = torch.as_tensor(v.T[:3, 3], dtype=torch.float32, device=DEV)
        X = Pc @ R.T + t
        z = X[:, 2]
        u = float(v.K[0, 0]) * X[:, 0] / z.clamp(min=1e-6) + float(v.K[0, 2])
        vv = float(v.K[1, 1]) * X[:, 1] / z.clamp(min=1e-6) + float(v.K[1, 2])
        inside = (z > 0.05) & (u >= 0) & (u <= v.w - 1) & (vv >= 0) & (vv <= v.h - 1)
        ui, vi = u.round().long().clamp(0, v.w - 1), vv.round().long().clamp(0, v.h - 1)
        sd = torch.as_tensor(scene_depth(meshes, v.K, v.T, v.w, v.h), device=DEV)
        vis = inside & (sd[vi, ui] > 0) & (z < sd[vi, ui] + vis_tol)
        valid = torch.as_tensor(v.valid, device=DEV)[vi, ui]
        Cw = -R.T @ t
        ray = Cw - Pc
        cos = (Nc * ray).sum(-1) / ray.norm(dim=-1).clamp(min=1e-9)
        bd = torch.minimum(torch.minimum(u, v.w - 1 - u), torch.minimum(vv, v.h - 1 - vv)).clamp(min=0)
        s = vis & valid & (cos > 0.08)
        if v.lab is not None:
            lab = torch.as_tensor(np.asarray(v.lab, np.int64), device=DEV)[vi, ui]
            s &= torch.where(isobj, lab == Pt, lab == -1)
        sc = cos.clamp(min=0) * float(v.K[0, 0]) / z.clamp(min=0.05) * (bd / border_px).clamp(max=1.0) * \
            (plate_bias if v.plate else 1.0)
        score[k] = torch.where(s, sc, torch.zeros_like(sc))
        img = torch.as_tensor(v.img, device=DEV).float().permute(2, 0, 1)[None] / 255.0
        g = torch.stack([(u + 0.5) / v.w * 2 - 1, (vv + 0.5) / v.h * 2 - 1], -1)[None, None]
        cols.append(Fn.grid_sample(img, g, mode="bilinear", align_corners=False)[0, :, 0].T.half())
    lum_w = torch.tensor([0.299, 0.587, 0.114], device=DEV)
    issup = torch.zeros(len(idx), dtype=torch.bool, device=DEV)
    for p in support_parts:
        issup |= Pt == int(p)
    gains = torch.ones(nv, 3, device=DEV)
    plates = [k for k, v in enumerate(views) if v.plate]
    # plate gains: each plate to the plates' mean where two or more see the support (else where they see anything)
    if len(plates) >= 2:
        Sp = torch.stack([score[k] > 0 for k in plates])
        both = Sp.sum(0) >= 2
        m_ref = both & issup if (both & issup).sum() >= 500 else both
        if m_ref.sum() >= 500:
            Cp = torch.stack([cols[k].float() for k in plates])
            ref = (Cp * Sp[..., None]).sum(0) / Sp.sum(0).clamp(min=1)[:, None]
            for j, k in enumerate(plates):
                mk = m_ref & Sp[j]
                gains[k] = (ref[mk].median(0).values.clamp(min=1e-3) /
                            Cp[j][mk].median(0).values.clamp(min=1e-3)).clamp(0.7, 1.4)
    # moving views: each matched to the (gained) plates on the texels both see
    if plates:
        pbest = torch.stack([score[k] for k in plates]).argmax(0)
        pscore = torch.stack([score[k] for k in plates]).max(0).values
        pg = torch.stack([gains[k] for k in plates])[pbest]
        pcol = torch.stack([cols[k] for k in plates]).float()[pbest, torch.arange(len(idx), device=DEV)] * pg
        for k, v in enumerate(views):
            if v.plate:
                continue
            both = (score[k] > 0) & (pscore > 0)
            if both.sum() < 200:
                continue
            a = pcol[both].clamp(min=1e-3)
            b = cols[k].float()[both].clamp(min=1e-3)
            gains[k] = (a.median(0).values / b.median(0).values).clamp(0.6, 1.6)
    # support: highlights (any view) and much darker samples (moving views) left out where enough views see the texel
    rejected = {}
    if issup.any() and nv >= 2:
        si = torch.nonzero(issup)[:, 0]
        L = torch.stack([(cols[k][si].float() * gains[k]) @ lum_w for k in range(nv)])
        S = torch.stack([score[k][si] > 0 for k in range(nv)])
        Ln = torch.where(S, L, torch.full_like(L, float("nan")))
        med = torch.nanquantile(Ln, SPEC_REF_Q, dim=0)
        nseen = S.sum(0)
        ok3 = nseen >= SPEC_MIN_VIEWS
        # where fewer views see a texel, a moving view's much darker sample is judged against the whole support's
        # reference instead (the chassis or its shadow at the robot's foot, which only wrist frames see)
        gref = med[ok3].median() if ok3.any() else torch.nanquantile(Ln.flatten(), 0.5)
        for k in range(nv):
            bad = S[k] & ok3 & (L[k] > med * SPEC_RATIO + SPEC_ADD)
            if not views[k].plate:
                bad |= S[k] & ok3 & (L[k] < med * DARK_RATIO - DARK_SUB)
                bad |= S[k] & ~ok3 & (L[k] < gref * DARK_RATIO - DARK_SUB)
            if bad.any():
                score[k][si[bad]] = 0
                rejected[views[k].name] = int(bad.sum())
        log(f"    support consensus: {sum(rejected.values())} samples left out in {len(rejected)} views "
            f"({int(ok3.sum())} of {len(si)} support texels seen by {SPEC_MIN_VIEWS}+ views)")
    seen = (score > 0).any(0)
    # a chart's single best view: the most total score
    nch = int(Cc.max()) + 1 if len(Cc) else 0
    tot = torch.zeros(nv, max(nch, 1), device=DEV)
    for k in range(nv):
        tot[k].index_add_(0, Cc, score[k])
    chart_best = tot.argmax(0)
    best = chart_best[Cc]
    own = score.argmax(0)
    use = torch.where(score.gather(0, best[None])[0] > 0, best, own)
    colsel = torch.zeros(len(idx), 3, device=DEV)
    for k in range(nv):
        m = use == k
        if m.any():
            colsel[m] = cols[k].float()[m] * gains[k]
    if issup.any():
        # support texels: the views that see them blended (weight score^SUPPORT_BLEND_POW) rather than one view per
        # chart; on a flat table the seams between views and their exposure steps show more than a slight softening
        si = torch.nonzero(issup)[:, 0]
        num = torch.zeros(len(si), 3, device=DEV)
        den = torch.zeros(len(si), device=DEV)
        for k in range(nv):
            wk = score[k][si] ** SUPPORT_BLEND_POW
            num += wk[:, None] * cols[k][si].float() * gains[k]
            den += wk
        colsel[si] = torch.where(den[:, None] > 0, num / den.clamp(min=1e-20)[:, None], colsel[si])
    out = torch.zeros(H * W, 3, device=DEV)
    known = torch.zeros(H * W, dtype=torch.bool, device=DEV)
    out[idx[seen]] = colsel[seen]
    known[idx[seen]] = True
    out = out.reshape(H, W, 3)
    known = known.reshape(H, W)
    if known.any():
        # each part's block filled from its own seen texels only (a neighbouring block's colour never bleeds in)
        filled = push_pull(out, known)
        part2 = part.reshape(H, W)
        for pi, (x0, y0, bw, bh) in enumerate(atlas.blocks):
            kb = known[y0:y0 + bh, x0:x0 + bw] & (part2[y0:y0 + bh, x0:x0 + bw] == pi)
            if kb.any():
                filled[y0:y0 + bh, x0:x0 + bw] = push_pull(out[y0:y0 + bh, x0:x0 + bw], kb)
        out = torch.where(known[..., None], out, filled)
    cls = cov & ~known
    used = {views[k].name: int((use[seen] == k).sum()) for k in range(nv)}
    use_map = torch.full((H * W,), -1, dtype=torch.int16, device=DEV)
    use_map[idx[seen]] = use[seen].to(torch.int16)
    log(f"    atlas {W}x{H}: {int(cov.sum())} texels, {float(seen.float().mean()) * 100 if len(idx) else 0:.1f} % seen; "
        f"views used {sum(1 for x in used.values() if x)} of {nv}")
    rgb = (out.clamp(0, 1) * 255 + 0.5).byte().cpu().numpy()
    return rgb, (cls.cpu().numpy() * 255).astype(np.uint8), dict(views_used=used, use_map=use_map.reshape(H, W).cpu().numpy(),
                                                                  seen_share=float(seen.float().mean())
                                                                  if len(idx) else 0.0,
                                                                  gains={views[k].name: gains[k].tolist() for k in range(nv)
                                                                         if not views[k].plate},
                                                                  plate_gains={views[k].name: gains[k].tolist()
                                                                               for k in plates},
                                                                  support_rejected=rejected)


def vertex_class(UV, cls_img):
    """Per vertex 0 measured / 1 completed: the class texture at the vertex's UV."""
    H, W = cls_img.shape
    x = np.clip((UV[:, 0] * W).astype(int), 0, W - 1)
    y = np.clip(((1 - UV[:, 1]) * H).astype(int), 0, H - 1)
    return (cls_img[y, x] > 127).astype(np.uint8)
