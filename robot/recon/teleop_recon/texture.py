"""One texture atlas for the whole scan, each surface coloured from its best view (ADR 0040 amendment 3 item 4).

Charts: a part's faces grouped by the dominant axis of their normal (six directions; a plane part is one chart in its
own basis), split into connected pieces, projected flat, and shelf-packed into one atlas. Each texel's best view
maximises visibility x cos(incidence) x (f / z) x distance from the image border x not-robot; a fixed camera's
robot-free median image ("plate") counts PLATE_BIAS times. A chart takes its single best view; texels that view cannot
see fall back to their own best view. Per-view gains match the moving camera's exposure to the plates. Texels no view
sees are filled by push-pull and marked completed in the class texture (255 = completed, 0 = seen); a fitted shape's
unseen sides and top are then filled from its seen ones around it (object_fill), a union of solids' from the seen ones that
face the same way (solids_fill). On an object, the step of brightness between two views' patches is levelled (level_seams).
"""
import numpy as np
import torch
import torch.nn.functional as Fn
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

from .device import DEV
from .geom import plane_basis
from . import raster

PLATE_BIAS = 3.0                      # a plate against a frame of the arm camera of the same f / z and angle: that one is
                                      # near, but blurred and its place less sure (4 mm on 12-20). At 1.4 it took most of
                                      # what the plates see sharply; without a limit a plate paints at grazing angles, in dots
OBJ_MIN_COS = 0.17                    # an object's side seen flatter than 10 degrees is unseen: one pixel is a streak of over
                                      # a centimetre there (12-15 stack: white and grey streaks over the end that points away)
ARM_MIN_SIDE = 0.25                   # a side (chart) of an object or an obstacle the fixed cameras see less of than this gets no
                                      # paint from the moving camera: it is plain, not a patchwork of glare and torn prints
SPEC_RATIO, SPEC_ADD = 1.15, 0.03     # support: a sample this much brighter than the views' median is a highlight
DARK_RATIO, DARK_SUB = 0.55, 0.02     # ... a moving view's sample this much darker is the robot or its shadow
SPEC_REF_Q = 0.3                      # ... both against this quantile of the views' luminance (a glossy table reflects
                                      # the room in most views, so the darker views are nearer its own colour)
SPEC_MIN_VIEWS = 3                    # ... judged only where at least this many views see the texel
AIR_M = 0.03                          # a wire this far before the table, along the view's ray, hangs
SUPPORT_NEAR_M = 0.03                 # support: this close to an object the moving camera paints nothing. Its pose (10-15 mm)
                                      # and the shapes are off by enough that the object's edge lands there, and 2-6 such
                                      # dark frames outvoted the fixed camera's clean table as a highlight (12-20)
ARM_MIN_WIDTH_M = 2 * SUPPORT_NEAR_M  # ... nor a fitted object's side narrower than this: for the same reason all of it is edge
SUPPORT_BLEND_POW = 3                 # support texels: the views blended with weight score^this
AXES = np.array([[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]], float)
SIDE_MAX_NZ = 0.7                     # object_fill: a texel whose normal points up at least this much (n . up) is the
                                      # top's; any other (a side, a hull's rounded foot) goes into the side strip
STRIP_MAX_OFF_M = 0.02                # ... a side texel farther than this inside the footprint's convex hull (a concave
                                      # part) keeps the bake's colour
FILL_MIN_PX = 64                      # ... a strip or top image smaller than this across is filled enlarged to it
ROW_SAME = 40.0                       # ... two colours of a strip's row this near (0..255, over the channels) are one
ROW_SAMPLES = 128                     # ... looked for among this many of the row's seen pixels
ROW_MIN_SHARE = 0.25                  # ... a row with less than this share of the fullest row's seen pixels takes its neighbours'
ROW_SIDE_SHARE = 0.5                  # ... but on one of the four sides seen over this share of the row, it takes that side's own
ROW_FADE_M = 0.008                    # ... the seen border fades into the row's colour over this
ROW_PLAIN = 0.6                       # ... an object with this share of its seen sides near (ROW_SAME) one colour is plain:
                                      # its unseen sides take that colour, not the rows of a flap or a shadow (12-03 parcel)
TURN_M = 0.01                         # level_seams, solids_fill: two texels whose normals differ by a unit vector count as this
                                      # much farther apart, so a box's next face is not a texel's neighbour
LEVEL_M = 0.015                       # level_seams: a patch's correction falls off over about this from its border
LEVEL_NEAR_M = 0.006                  # ... the step at a border is the median over the texels this near it (or 3 texels, if
                                      # those are larger: neighbours are the texels within half of it)
LEVEL_MIN = 6                         # ... of which there must be this many
LEVEL_MAX = 0.25                      # ... a difference of two views (0..1, any channel) above this is no sheen: they show two
                                      # different things there, and the border stays as it is
LEVEL_HOLD = 4.0                      # ... a border's texel pairs weigh this much against pairs inside a patch
FILL_NEAR = 200                       # solids_fill: the colour of this many seen texels
FILL_TURN_M = 0.03                    # ... with this for TURN_M
PAD = 3


class View:
    """A colour view to texture from: image (h, w, 3) uint8 RGB, valid (h, w) bool (not robot, inside the image),
    K, T_cam_base, plate (fixed camera median) or not; last: it paints only what no other view sees; hide (h, w): the
    depth beyond which the pixel paints nothing, a wire's (wirestep.Tubes.hide; the exposures still use it); flat, a
    function of points (n, 3): does the view's own depth say the table is there? None: not known, no rule."""

    def __init__(self, name, img, valid, K, T, plate, lab=None, last=False, hide=None, flat=None):
        v = np.asarray(valid, bool).copy()             # eroded by a pixel: bilinear colour never mixes in a masked one
        v[1:] &= valid[:-1]
        v[:-1] &= valid[1:]
        v[:, 1:] &= valid[:, :-1]
        v[:, :-1] &= valid[:, 1:]
        self.name, self.img, self.valid, self.K, self.T, self.plate = name, img, v, np.asarray(K), np.asarray(T), plate
        self.h, self.w = img.shape[:2]
        # lab (h, w) int: the atlas part index whose mask covers the pixel, -1 none, -2 a mask's edge band; None = the
        # view was not segmented (no restriction)
        self.lab, self.last, self.hide, self.flat = lab, last, hide, flat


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
MATTE_WHITE = 0.5                     # ... but a bright mark this far above its surroundings, at least MATTE_WHITE_M across
MATTE_WHITE_M = 0.009                 # and with sharp edges (MATTE_SHARP of it is that bright: glare and mirror images of
MATTE_SHARP = 0.6                     # lamps fade out slowly) is white tape or a label and keeps its brightness
MATTE_FAINT = 0.1                     # ... detail fainter than this share of it is dropped (soft threshold): the
                                      # traces of misaligned views, not marks on the table
OWN_FAINT = 0.02                      # ... the same for support_detail's, whose views have no steps between them: at 0.1 a seam
                                      # or a shaded edge of 12 % was left with 2 %
MATTE_CHROMA = 0.25                   # ... colour: this share the texel's own, the rest the median colour
MATTE_DARK = 0.6                      # ... a dark blob (below this x the median) at least MATTE_BLOB_M across is a
MATTE_BLOB_M = 0.015                  # shadow or a footprint and becomes the median colour; thinner dark lines (cables,
                                      # tape) stay
MATTE_FEATHER_M = 0.006               # ... replaced blobs and the unseen texels blended in over this width
WITNESS_M = 0.006                     # support_detail: so far apart two fixed cameras may see the same mark


def _white_marks(det, known, texel_m, mine, bright):
    """The texels (h, w) bool of the bright marks with sharp edges (MATTE_WHITE*) in det, the detail as a share of the
    median luminance. Not one that reaches the edge of the support (mine (h, w), its texels): that is the floor or wall
    behind a table modelled a little too large. And only a mark that is most (MATTE_SHARP) of what is that bright there
    (bright (h, w) bool, against the whole table, not the 5 cm around): a sheet of paper is its own surroundings in the
    middle, and only its corners would count."""
    import cv2
    k = max(2, int(round(MATTE_WHITE_M / texel_m)))
    top = known & (det > MATTE_WHITE)
    core = cv2.morphologyEx(top.astype(np.uint8), cv2.MORPH_OPEN, np.ones((k, k), np.uint8)) > 0
    n, lab = cv2.connectedComponents((known & (det > MATTE_DETAIL[1])).astype(np.uint8), connectivity=4)
    area, high = np.bincount(lab.ravel(), minlength=n), np.bincount(lab[top], minlength=n)
    ok = (high >= MATTE_SHARP * area) & (np.bincount(lab[core], minlength=n) > 0)
    rim = cv2.erode(np.pad(mine, 1).astype(np.uint8), np.ones((5, 5), np.uint8))[1:-1, 1:-1] == 0
    ok &= np.bincount(lab[rim], minlength=n) == 0
    ok[0] = False
    mark = ok[lab] & (cv2.dilate(core.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0)
    n, lab = cv2.connectedComponents((known & bright).astype(np.uint8), connectivity=4)
    whole = np.bincount(lab[mark], minlength=n) >= MATTE_SHARP * np.bincount(lab.ravel(), minlength=n)
    whole[0] = False
    return mark & whole[lab]


def support_detail(L, seen, w, fixed, texel_m):
    """A support's detail (h, w) in luminance, each view's taken against its own surroundings and only then blended: where one
    view's footprint, exposure or glare ends the blend has a step, and against the blend's median that step is a smear.
    L (views, h, w) the views' luminance, seen (views, h, w) where each sees the support at all, w (views, h, w) its weight in
    the blend, fixed (views,) which cameras stand still: what those see more strongly than the blend is kept as they see it (a
    small mark the arm's blurred views thin out). Light detail in the sight of several of them is a lamp's reflection unless all
    have it within WITNESS_M: a mark looks the same from every side."""
    import cv2
    k = max(3, int(round(MATTE_BASE_M / texel_m)) | 1)
    own = torch.zeros_like(L)
    for i in range(len(L)):
        if seen[i].any():
            mid = L[i][seen[i]].median()                    # push_pull leaves 0 where a whole side is unseen
            near = (push_pull((L[i] - mid)[..., None], seen[i])[..., 0] + mid).clamp(0, 1)
            base = cv2.medianBlur((near * 255 + 0.5).byte().cpu().numpy(), k)
            own[i] = torch.where(seen[i], L[i] - torch.as_tensor(base, device=L.device).float() / 255, own[i])

    def blend(q):
        return (w[q] * own[q]).sum(0) / w[q].sum(0).clamp(min=1e-20)
    det, still = blend(torch.ones_like(fixed)), blend(fixed)
    det = torch.where(still.abs() > det.abs(), still, det)
    used = (w > 0) & fixed[:, None, None]
    r = int(round(WITNESS_M / texel_m))
    light = Fn.max_pool2d(own.clamp(min=0)[:, None], 2 * r + 1, 1, r)[:, 0]
    least = torch.where(used, light, torch.full_like(light, 1e9)).amin(0)
    return torch.where(used.sum(0) > 1, torch.minimum(det, least), det)


def matte_support(rgb, known, texel_m, flat=None, mine=None, detail=None):
    """A support's texture as a matte, evenly lit surface (rgb (h, w, 3) uint8, known (h, w) seen texels, texel_m
    metres per texel). The shading (a median filter MATTE_BASE_M wide: seams between views, glare, shadows) is replaced
    by the median luminance and only the finer detail (cables, tape) kept, clamped to MATTE_DETAIL except, when mine is
    given, for white marks with sharp edges (_white_marks); dark blobs wider than MATTE_BLOB_M become the median
    colour, and every texel not seen is the median colour (a flat grey rather than an invented pattern).
    flat (h, w) bool, when given: where the depth says the surface is flat (surroundings.support_flat); a dark blob is
    made the median colour only there, so a heap of cable the depth sees rise off the table keeps its colour.
    mine (h, w) bool, when given: the support's own texels, seen or not; without it no mark can be told from the floor
    seen past the support's edge, so none is kept.
    detail (h, w), when given: the detail to keep (support_detail) in place of rgb's own; free of the blend's steps it needs
    only OWN_FAINT dropped. Returns uint8 rgb and the median colour (None: too little seen)."""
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
    det = L - base if detail is None else np.where(known, detail, 0)
    white = mine is not None and _white_marks(det / max(Lm, 1e-3), known, texel_m, mine, L > (1 + MATTE_WHITE) * Lm)
    det0 = det
    faint = MATTE_FAINT if detail is None else OWN_FAINT
    det = np.sign(det) * np.maximum(np.abs(det) - faint * Lm, 0)          # faint lines (seams, blur) dropped
    det = np.clip(det, MATTE_DETAIL[0] * Lm, MATTE_DETAIL[1] * Lm)
    det = np.where(white, det0, det)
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


class Outlines:
    """The parts as one mesh, to draw which of them a view shows where."""

    def __init__(self, parts):
        off = np.cumsum([0] + [len(p["V"]) for p in parts[:-1]])
        self.V = np.vstack([p["V"] for p in parts])
        self.F = np.vstack([p["F"] + o for p, o in zip(parts, off)])
        self.part = np.repeat(np.arange(len(parts)), [len(p["F"]) for p in parts])

    def draw(self, v):
        """(part index (h, w), -1 none; depth (h, w), 0 none) in the view v (a dict with T, K, w, h)."""
        d, tri, _ = raster.render(self.V, self.F, v["T"], v["K"], v["w"], v["h"])
        tri = tri[0].cpu().numpy()
        return np.where(tri >= 0, self.part[tri], -1), d[0].cpu().numpy()


def scene_depth(meshes, K, T, w, h):
    """Depth (h, w) of the scan's meshes [(V, F)] in one view (0 = nothing)."""
    V = np.vstack([m[0] for m in meshes])
    off = np.cumsum([0] + [len(m[0]) for m in meshes[:-1]])
    F = np.vstack([m[1] + o for m, o in zip(meshes, off)])
    return raster.render(V, F, T, K, w, h)[0][0]


def level_seams(P, N, c, use, sees):
    """The colours c (n, 3) 0..1 of one object's seen texels (positions P, normals N (n, 3)), use (n,) the view that painted
    each, without the steps of brightness where one view's patch meets another's: a glossy object looks different from two
    sides whatever the views' gains. Each patch gets a smooth offset that closes the step at its border and fades over
    LEVEL_M (seam levelling: Lempitsky and Ivanov 2007), so what is finer (letters) stays from its one view. sees(k) ->
    (seen (n,) bool, colours (n, 3)) of view k. The step is the median difference of the two views at texels BOTH see near
    the border: a colour edge of the object that lies on it is in both and doesn't count. But never more than the paint
    itself steps there: where one view shows a colour edge beside its place (the arm camera's pose is 10 mm off), the two
    differ and the paint has no step to close, only a false bright rim to gain. Where no texel is seen
    by both, the border stays: it may be two colours."""
    from scipy.sparse import diags
    from scipy.sparse.linalg import splu
    X = np.hstack([P, TURN_M * N])
    reach = max(LEVEL_NEAR_M, 3 * np.median(cKDTree(P).query(P, k=2)[0][:, 1]))
    i, j = cKDTree(X).query_pairs(reach / 2, output_type="ndarray").reshape(-1, 2).T
    i, j = np.where(use[i] < use[j], i, j), np.where(use[i] < use[j], j, i)
    seam = np.flatnonzero(use[i] != use[j])
    if not len(seam):
        return c
    step = np.zeros((len(i), 3))
    pair = use[i[seam]].astype(int) * (int(use.max()) + 1) + use[j[seam]]

    def near(pts, vals, at, least):
        """The median of vals (at pts, indices) near each of at, and whether there are at least so many."""
        if len(pts) < least:
            return np.zeros((len(at), 3)), np.zeros(len(at), bool)
        d, q = cKDTree(X[pts]).query(at, k=32, distance_upper_bound=reach)
        got = np.isfinite(d)
        v = np.where(got[..., None], np.vstack([vals, np.zeros((1, 3))])[q], np.nan)
        ok = got.sum(1) >= least
        out = np.zeros((len(at), 3))
        out[ok] = np.nanmedian(v[ok], 1)
        return out, ok
    looks = {k: sees(k) for k in np.unique(use[np.r_[i[seam], j[seam]]])}
    for p in np.unique(pair):
        e = seam[pair == p]
        a, b = use[i[e[0]]], use[j[e[0]]]
        at = (X[i[e]] + X[j[e]]) / 2
        (sa, ca), (sb, cb) = looks[a], looks[b]
        both = np.flatnonzero(sa & sb)
        d, ok = near(both, ca[both] - cb[both], at, LEVEL_MIN)
        ma, mb = (near(np.flatnonzero(use == k), c[use == k], at, 1)[0] for k in (a, b))    # a small patch has few
        ok &= np.abs(d).max(1) < LEVEL_MAX
        step[e] = np.where(ok[:, None], d.clip(-np.abs(ma - mb), np.abs(ma - mb)), 0)
    w = np.ones(len(i))
    w[seam] = LEVEL_HOLD
    n = len(c)
    A = coo_matrix((w, (i, j)), shape=(n, n))
    A = A + A.T
    r = np.bincount(np.r_[i, j], np.tile(((X[i] - X[j]) ** 2).sum(1), 2), n) / (4 * LEVEL_M ** 2)
    M = diags(np.asarray(A.sum(1))[:, 0] + r + 1e-6) - A
    rhs = np.stack([np.bincount(j, w * step[:, k], n) - np.bincount(i, w * step[:, k], n) for k in range(3)], 1)
    return (c + splu(M.tocsc()).solve(rhs)).clip(0, 1)


def chart_widths(P, C):
    """Each chart's width (m): the shorter side of the rectangle whose points spread as its texels P (n, 3) do (C (n,): the
    texel's chart)."""
    m, P = int(C.max()) + 1 if len(C) else 0, P.double()
    n = torch.bincount(C, minlength=m).clamp(min=1).double()[:, None]
    d = P - (torch.zeros(m, 3, dtype=P.dtype, device=P.device).index_add_(0, C, P) / n)[C]
    S = torch.zeros(m, 9, dtype=P.dtype, device=P.device).index_add_(0, C, (d[:, :, None] * d[:, None]).flatten(1)) / n
    return (12 * torch.linalg.eigvalsh(S.reshape(-1, 3, 3))[:, 1].clamp(min=0)).sqrt()


@torch.no_grad()
def bake(atlas, views, meshes, plate_bias=PLATE_BIAS, border_px=20, vis_tol=0.012, object_parts=(), support_parts=(), obstacle_parts=(),
         fitted_parts=(), log=print):
    """Colour (H, W, 3) uint8 sRGB and class (H, W) uint8 (255 completed) for the atlas from the views. With masks
    (View.lab), an object part's texel takes colour only from inside that object's mask, and any other texel only from
    outside every object mask, so the table's colour never lands on an object's edge nor an object's on the table.

    Exposure: each plate gets a per-channel gain to the plates' mean on support texels two plates see; each moving
    view a gain to the plates. On support parts only (support_parts), a view's colour is not used where it is a
    highlight (luminance above SPEC_RATIO x the SPEC_REF_Q quantile of the views that see the texel, plus SPEC_ADD) or, for a moving
    view, far darker than that (DARK_RATIO: the robot's chassis or its shadow in a wrist frame; where fewer than
    SPEC_MIN_VIEWS see the texel, far darker than the whole support's reference), nor a moving view's within
    SUPPORT_NEAR_M of an object: a flat table's
    specular streak moves with the camera, so the views that see the texel without it outvote the one that does.
    Objects keep their single best view (a consensus there blurs edges and ghosts thin things), only the slow part of the
    brightness levelled where two views' patches meet (level_seams). A side of an object or an obstacle (obstacle_parts) takes a
    moving view's colour only where the fixed cameras see that side too, and a fitted object's (fitted_parts)
    only if it is wide (ARM_MIN_WIDTH_M); a hull's charts are splinters of its sides, their width says nothing."""
    P, N, part, chart, cov = atlas.texels()
    H, W = cov.shape
    idx = torch.nonzero(cov.reshape(-1))[:, 0]
    Pc, Nc, Cc = P.reshape(-1, 3)[idx], N.reshape(-1, 3)[idx], chart.reshape(-1)[idx]
    Pt = part.reshape(-1)[idx].long()
    isobj = torch.zeros(len(idx), dtype=torch.bool, device=DEV)
    for p in object_parts:
        isobj |= Pt == int(p)
    issup = torch.zeros(len(idx), dtype=torch.bool, device=DEV)
    for p in support_parts:
        issup |= Pt == int(p)
    nv = len(views)
    score = torch.zeros(nv, len(idx), device=DEV)
    cols, hidden, air = [], {}, torch.zeros_like(issup)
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
        s = vis & valid & (cos > torch.where(isobj, OBJ_MIN_COS, 0.08))
        if v.lab is not None:
            lab = torch.as_tensor(np.asarray(v.lab, np.int64), device=DEV)[vi, ui]
            s &= torch.where(isobj, lab == Pt, lab == -1)
        if v.hide is not None:
            h = torch.as_tensor(v.hide, device=DEV)[vi, ui]
            hidden[k] = (z > h) | (issup & h.isfinite())        # no table is before a wire
            air |= s & issup & (z > h + AIR_M)
        sc = cos.clamp(min=0) * float(v.K[0, 0]) / z.clamp(min=0.05) * (bd / border_px).clamp(max=1.0) * \
            (plate_bias if v.plate else 1.0)
        score[k] = torch.where(s, sc, torch.zeros_like(sc))
        img = torch.as_tensor(v.img, device=DEV).float().permute(2, 0, 1)[None] / 255.0
        g = torch.stack([(u + 0.5) / v.w * 2 - 1, (vv + 0.5) / v.h * 2 - 1], -1)[None, None]
        cols.append(Fn.grid_sample(img, g, mode="bilinear", align_corners=False)[0, :, 0].T.half())
    facing = score[:, issup] > 0
    lum_w = torch.tensor([0.299, 0.587, 0.114], device=DEV)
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
    for k, h in hidden.items():
        score[k][h] = 0
    moving = [k for k, v in enumerate(views) if not v.plate]
    if plates and moving and issup.any() and isobj.any():
        si = torch.nonzero(issup)[:, 0]
        d, _ = cKDTree(Pc[isobj].cpu().numpy()).query(Pc[si].cpu().numpy(), distance_upper_bound=SUPPORT_NEAR_M)
        near = si[torch.as_tensor(np.isfinite(d), device=DEV)]
        for k in moving:
            score[k][near] = 0
    # objects: no moving view's burnt-out paint (after its gain a channel past white, which no camera shows)
    if plates and moving:
        for k in moving:
            score[k][isobj & ((cols[k].float() * gains[k]).amax(1) >= 1)] = 0
        # objects and obstacles: nor any on a side the fixed cameras see next to nothing of. The arm passes centimetres from
        # it, where the few mm its pose and the shape are off put the room behind a narrow side, or the lamps' glare, on
        # it, and each of its frames sees another piece in another light. Nor on a fitted object's narrow side
        isobst, isfit = (torch.isin(Pt, torch.as_tensor(list(q), dtype=torch.long, device=DEV)) for q in (obstacle_parts, fitted_parts))
        n, m = (torch.bincount(Cc, w).float() for w in (None, (score[plates] > 0).any(0).float()))
        alone = (isobj | isobst) & (m < ARM_MIN_SIDE * n)[Cc] | isfit & (chart_widths(Pc, Cc) < ARM_MIN_WIDTH_M)[Cc]
        for k in moving:
            score[k][alone] = 0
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
            # behind a hanging wire, which hides the views that saw the table best: a bright thing beyond the scan's box is
            # no part of it and would be painted flat here. The view's own depth has to say table, or the table's colour fills
            at = torch.nonzero(S[k] & air[si] & (L[k] > gref * SPEC_RATIO + SPEC_ADD))[:, 0]
            if views[k].flat is not None and len(at):
                at = at[torch.as_tensor(~views[k].flat(Pc[si[at]].cpu().numpy()), device=DEV)]
                bad[at] = True
                for m in (m for m, v in enumerate(views) if v.last):
                    score[m][si[at]] = 0
            if bad.any():
                score[k][si[bad]] = 0
                rejected[views[k].name] = int(bad.sum())
        log(f"    support consensus: {sum(rejected.values())} samples left out in {len(rejected)} views "
            f"({int(ok3.sum())} of {len(si)} support texels seen by {SPEC_MIN_VIEWS}+ views)")
    last = [k for k, v in enumerate(views) if v.last]
    if last and len(last) < nv:
        others = (score[[k for k in range(nv) if k not in last]] > 0).any(0)
        for k in last:
            score[k][others] = 0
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
    detail = {}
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
        for p in support_parts:
            q = Pt[si] == int(p)
            if not q.any():
                continue
            x0, y0, bw, bh = atlas.blocks[int(p)]
            at = (idx[si[q]] // W - y0) * bw + idx[si[q]] % W - x0

            def block(a):
                o = torch.zeros(bh * bw, dtype=a.dtype, device=DEV)
                o[at] = a
                return o.reshape(bh, bw)
            detail[int(p)] = support_detail(
                torch.stack([block((cols[k][si[q]].float() * gains[k]) @ lum_w) for k in range(nv)]),
                torch.stack([block(facing[k][q]) for k in range(nv)]),
                torch.stack([block(score[k][si[q]] ** SUPPORT_BLEND_POW) for k in range(nv)]),
                torch.as_tensor([bool(v.plate) for v in views], device=DEV),
                float((Pc[si[q]][1:] - Pc[si[q]][:-1]).norm(dim=-1).median())).cpu().numpy()
    for p in object_parts:
        q = torch.nonzero((Pt == int(p)) & seen)[:, 0]
        if len(q):
            c = level_seams(Pc[q].cpu().numpy(), Nc[q].cpu().numpy(), colsel[q].cpu().numpy(), use[q].cpu().numpy(),
                            lambda k: ((score[k][q] > 0).cpu().numpy(), (cols[k][q].float() * gains[k]).cpu().numpy()))
            colsel[q] = torch.as_tensor(c, dtype=torch.float32, device=DEV)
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
                                                                  support_rejected=rejected, support_detail=detail)


def object_fill(rgb, known, P, N, mine, plane, texel_m, inpaint=None):
    """An object's texels no view saw, filled from the ones a view did, with the object's own neighbours as neighbours.
    In the atlas a part's charts lie side by side without regard to which faces meet, so a fill there (the bake's
    push-pull) smears unrelated charts into an unseen side. Here the sides are unrolled around the footprint's convex
    hull into one strip (arc length x height, wrapping round) and the top is laid out as seen from above; each image is
    filled and read back at the unseen texels. The strip's rows each take their most common seen colour (_fill_rows): a
    stack's page layers run on round it and nothing is invented; interpolated between the seen pixels either side, a label
    or a slot that stood at the seen border ran over the whole unseen side (12-20 teal box). inpaint(img (h, w, 3) float
    0..1 torch, known (h, w) bool torch) fills the top (fill.Inpainter: LaMa; None: push-pull). It is not used on the
    strip: LaMa repeats what it sees on the seen faces (the 12-15 teal box's speaker grille appeared on its unseen
    back) and turns a lumpy hull's mixed texels into foil-like streaks (the demo re-scan's book stack, 2026-12-18).
    The build calls it for fitted shapes only: on a hull the rows themselves drew streaks like chrome round the lumpy
    unseen side, and its rim took the strip's dark bottom row as a flange on the table (the same still).
    rgb (h, w, 3) uint8 and known, mine (h, w) bool: one part's block of the atlas, its seen texels and its
    texels; P, N (h, w, 3): texel positions and normals; plane (n, d): the object's base; texel_m: metres per texel.
    A texel facing down near the outline (a hull's rounded foot) takes the strip's bottom row; the rest of the
    underside, on the table, keeps the bake's colour. Returns (rgb, number of texels filled)."""
    n = np.asarray(plane[0], float)
    d = float(plane[1])
    todo = mine & ~known
    if not todo.any() or not (mine & known).any():
        return rgb, 0
    u, v = plane_basis(n)
    nz = N @ n
    out = rgb.copy()
    side = mine & (nz < SIDE_MAX_NZ)
    top = mine & (nz >= SIDE_MAX_NZ)
    filled = 0
    if (side & todo).any() and (side & known).any():
        filled += _fill_sides(out, known, P, mine, side, n, d, u, v, texel_m)
    if (top & todo).any() and (top & known).any():
        filled += _fill_top(out, known, P, top, u, v, texel_m, inpaint)
    return out, filled


def _middle(c):
    """Of each row of colours c (n, k, 3) the mean of those within ROW_SAME of the one nearest to all others: as calm from
    texel to texel as the median per channel, which can be a colour nobody saw (black for red, green and blue)."""
    out = []
    for r in torch.as_tensor(c, dtype=torch.float32).split(256):
        d = torch.cdist(r, r)
        same = (d[torch.arange(len(r)), d.sum(2).argmin(1)] < ROW_SAME)[..., None]
        out.append((r * same).sum(1) / same.sum(1))
    return torch.cat(out).numpy()


def solids_fill(rgb, known, P, N, mine):
    """object_fill for an object of several solids, which has no one strip of sides: a texel no view saw takes the middle
    colour (_middle) of the FILL_NEAR nearest seen ones, those that face its way first (so no single highlight or
    neighbouring chart), faded in over ROW_FADE_M from the seen border. Same arguments and result."""
    todo = mine & ~known
    if not todo.any() or not (mine & known).any():
        return rgb, 0
    X = np.concatenate([P, FILL_TURN_M * N], -1)
    c = rgb[known].astype(np.float32)
    d, q = cKDTree(X[known]).query(X[todo], k=min(FILL_NEAR, len(c)))
    d, q = d.reshape(len(q), -1), q.reshape(len(q), -1)
    w = np.clip(1 - d[:, :1] / ROW_FADE_M, 0, 1)
    out = rgb.copy()
    out[todo] = (w * c[q[:, :8]].mean(1) + (1 - w) * _middle(c[q]) + 0.5).clip(0, 255).astype(np.uint8)
    return out, int(todo.sum())


def _hull_arc(poly, q, chunk=20000):
    """Arc length along the closed polygon poly (m, 2) of each point q's (n, 2) nearest point on it, and the distance."""
    a, b = poly, np.roll(poly, -1, 0)
    ab = b - a
    L = np.linalg.norm(ab, axis=1)
    cum = np.concatenate([[0.0], np.cumsum(L)[:-1]])
    s = np.zeros(len(q))
    off = np.zeros(len(q))
    for i in range(0, len(q), chunk):
        qq = q[i:i + chunk]
        t = np.clip(((qq[:, None] - a[None]) * ab[None]).sum(-1) / np.maximum(L * L, 1e-12)[None], 0, 1)
        dist = np.linalg.norm(qq[:, None] - (a[None] + t[..., None] * ab[None]), axis=-1)
        e = np.argmin(dist, 1)
        r = np.arange(len(qq))
        s[i:i + chunk] = cum[e] + t[r, e] * L[e]
        off[i:i + chunk] = dist[r, e]
    return s, off, float(L.sum())


def _fill_sides(out, known, P, mine, side, n, d, u, v, texel_m):
    from scipy.spatial import ConvexHull
    Q = P[mine]
    q2 = np.stack([Q @ u, Q @ v], 1)
    try:
        poly = q2[ConvexHull(q2).vertices]
    except Exception:
        return 0
    import cv2
    simple = cv2.approxPolyDP(poly.astype(np.float32)[:, None], 0.5 * texel_m, True)[:, 0].astype(float)
    if len(simple) >= 3:                     # within half a texel: fewer edges to search
        poly = simple
    ys, xs = np.nonzero(side)
    X = P[ys, xs]
    s, off, per = _hull_arc(poly, np.stack([X @ u, X @ v], 1))
    near = off <= STRIP_MAX_OFF_M
    if per <= 0 or not near.any():
        return 0
    ys, xs, s, h = ys[near], xs[near], s[near], X[near] @ n + d
    h1 = float(h.max())
    Ws = max(8, int(np.ceil(per / texel_m)))
    Hs = max(2, int(np.ceil((h1 - float(h.min())) / texel_m)) + 1)
    col = s / per * Ws
    row = (h1 - h) / texel_m
    kn = known[ys, xs]
    if not kn.any() or kn.all():
        return 0
    img, ok = _splat(out[ys[kn], xs[kn]], row[kn], col[kn], Hs, Ws, wrap=True)
    corners = cv2.boxPoints(cv2.minAreaRect(poly.astype(np.float32))).astype(float)
    ring = np.vstack([poly, poly[:1]])
    arc = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(ring, axis=0), axis=1))])
    at = np.stack([np.interp(np.arange(Ws) * per / Ws, arc, ring[:, k]) for k in (0, 1)], 1)
    e = np.roll(corners, -1, 0) - corners
    w = at[:, None] - corners[None]          # (Ws, 4, 2): each column to the four sides of the footprint's rectangle
    away = np.abs(e[:, 0] * w[..., 1] - e[:, 1] * w[..., 0]) / np.maximum(np.linalg.norm(e, axis=1), 1e-9)
    img = _fill_rows(img, ok, ROW_FADE_M / texel_m, np.argmin(away, 1))
    um = ~kn
    out[ys[um], xs[um]] = _sample(img, row[um], col[um], wrap=True)
    return int(um.sum())


def _fill_top(out, known, P, top, u, v, texel_m, inpaint):
    ys, xs = np.nonzero(top)
    X = P[ys, xs]
    a, b = X @ u, X @ v
    col = (a - a.min()) / texel_m
    row = (b - b.min()) / texel_m
    Hs, Ws = int(np.ceil(row.max())) + 1, int(np.ceil(col.max())) + 1
    kn = known[ys, xs]
    img, ok = _splat(out[ys[kn], xs[kn]], row[kn], col[kn], Hs, Ws, wrap=False)
    img = _fill_image(img, ok, inpaint)
    um = ~kn
    out[ys[um], xs[um]] = _sample(img, row[um], col[um], wrap=False)
    return int(um.sum())


def _splat(colours, row, col, H, W, wrap):
    """Mean colour per pixel (nearest) of the samples; then pinholes between them (texels and pixels do not map one to
    one) closed from their 3 x 3 neighbours. Returns (H, W, 3) float 0..255 and the pixels known."""
    import cv2
    ri = np.clip(np.rint(row).astype(int), 0, H - 1)
    ci = np.rint(col).astype(int)
    ci = ci % W if wrap else np.clip(ci, 0, W - 1)
    acc = np.zeros((H, W, 3))
    cnt = np.zeros((H, W))
    np.add.at(acc, (ri, ci), colours.astype(float))
    np.add.at(cnt, (ri, ci), 1.0)
    ok = cnt > 0
    img = (acc / np.maximum(cnt, 1)[..., None]).astype(np.float32)
    k = ok.astype(np.float32)
    sm = cv2.boxFilter(img * k[..., None], -1, (3, 3), normalize=False, borderType=cv2.BORDER_CONSTANT)
    sc = cv2.boxFilter(k, -1, (3, 3), normalize=False, borderType=cv2.BORDER_CONSTANT)
    pin = ~ok & (sc >= 5)
    img[pin] = sm[pin] / sc[pin][:, None]
    return img, ok | pin


def _most_common(c):
    """The mean of the colours c (n, 3) within ROW_SAME of the one most others are like: the average of a label and the box
    would be neither."""
    q = c[np.linspace(0, len(c) - 1, min(len(c), ROW_SAMPLES)).astype(int)]
    near = np.linalg.norm(q[:, None] - q[None], axis=-1) < ROW_SAME
    return q[near[np.argmax(near.sum(1))]].mean(0)


def _row_colours(img, ok, side):
    """(H, W, 3): each row's most common seen colour; a row with few seen pixels takes its neighbours'. side (W,): which of
    the object's sides a column is on. On a side the row is mostly seen on, its own colour: a book's spine ends as spine,
    not as the pages the row shows on the other three. An object of one colour (ROW_PLAIN) has no rows to carry round."""
    n = ok.sum(1)
    good = np.flatnonzero(n >= ROW_MIN_SHARE * n.max())
    col = np.stack([_most_common(img[r, ok[r]]) for r in good])
    col = np.stack([np.interp(np.arange(len(ok)), good, col[:, c]) for c in range(3)], 1)
    one = _most_common(img[ok])
    if (np.abs(img[ok] - one).max(1) < ROW_SAME).mean() >= ROW_PLAIN:
        col[:] = one
    out = np.repeat(col[:, None], ok.shape[1], 1).astype(np.float32)
    for s in np.unique(side):
        m = side == s
        for r in np.flatnonzero(ok[:, m].mean(1) >= ROW_SIDE_SHARE):
            out[r, m] = _most_common(img[r, m & ok[r]])
    return out


def _fill_rows(img, ok, fade, side):
    """Each row's unknown pixels in the row's most common seen colour (_row_colours), faded in over fade pixels from the
    row interpolated between its nearest known pixels either side, wrapping round (a side strip's row goes once round the
    object): a book's page layers run on round it, a label or slot at the seen border ends there."""
    H, W = ok.shape
    out = _row_colours(img, ok, side)
    x = np.arange(W)
    for r in range(H):
        k = np.flatnonzero(ok[r])
        if not len(k):
            continue
        kk = np.concatenate([k - W, k, k + W])
        i = np.searchsorted(kk, x, side="right")
        w = np.clip(1 - np.minimum(x - kk[i - 1], kk[i] - x) / fade, 0, 1)
        for c in range(3):
            out[r, :, c] += w * (np.interp(x, kk, np.tile(img[r, k, c], 3)) - out[r, :, c])
    return out


def _push_pull_sq(img, ok):
    """push_pull of img (H, W, 3) float with ok (H, W) known, on the image padded to a square: on a wide, short image
    the pyramid stops at one row, whose cells over no known pixel are black and fade into the fill."""
    H, W = ok.shape
    S = max(H, W)
    ip = np.zeros((S, S, 3), np.float32)
    kp = np.zeros((S, S), bool)
    ip[:H, :W] = img
    kp[:H, :W] = ok
    t = torch.as_tensor(ip, device=DEV)
    k = torch.as_tensor(kp, device=DEV)
    return torch.where(k[..., None], t, push_pull(t, k, levels=int(np.ceil(np.log2(S))) + 1)).cpu().numpy()[:H, :W]


def _fill_image(img, ok, inpaint):
    """img (H, W, 3) float 0..255 with ok (H, W) known: the rest filled (inpaint, or push-pull)."""
    import cv2
    if ok.all():
        return img
    if inpaint is None:
        return _push_pull_sq(img, ok)
    h, w = ok.shape
    sc = int(np.ceil(FILL_MIN_PX / min(h, w))) if min(h, w) < FILL_MIN_PX else 1
    if sc > 1:
        img = cv2.resize(img, (w * sc, h * sc), interpolation=cv2.INTER_NEAREST)
        ok = cv2.resize(ok.astype(np.uint8), (w * sc, h * sc), interpolation=cv2.INTER_NEAREST) > 0
    t = torch.as_tensor(img / 255.0, dtype=torch.float32, device=DEV)
    res = inpaint(t, torch.as_tensor(ok, device=DEV)).float().cpu().numpy() * 255.0
    if sc > 1:
        res = cv2.resize(res, (w, h), interpolation=cv2.INTER_AREA)
    return res


def _sample(img, row, col, wrap):
    """Bilinear colour (n, 3) uint8 of img (H, W, 3) at pixel coordinates (pixel centres on the integers)."""
    H, W = img.shape[:2]
    y = np.clip(row, 0, H - 1)
    x = col % W if wrap else np.clip(col, 0, W - 1)
    y0 = np.floor(y).astype(int)
    x0 = np.floor(x).astype(int)
    fy, fx = (y - y0)[:, None], (x - x0)[:, None]
    y1 = np.minimum(y0 + 1, H - 1)
    x1 = (x0 + 1) % W if wrap else np.minimum(x0 + 1, W - 1)
    x0 = x0 % W if wrap else x0
    c = (img[y0, x0] * (1 - fx) * (1 - fy) + img[y0, x1] * fx * (1 - fy) + img[y1, x0] * (1 - fx) * fy +
         img[y1, x1] * fx * fy)
    return np.clip(c + 0.5, 0, 255).astype(np.uint8)


def vertex_class(UV, cls_img):
    """Per vertex 0 measured / 1 completed: the class texture at the vertex's UV."""
    H, W = cls_img.shape
    x = np.clip((UV[:, 0] * W).astype(int), 0, W - 1)
    y = np.clip(((1 - UV[:, 1]) * H).astype(int), 0, H - 1)
    return (cls_img[y, x] > 127).astype(np.uint8)
