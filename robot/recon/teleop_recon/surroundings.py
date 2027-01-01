"""What stands around the workspace, measured: the fixed cameras' own bodies, the other things their depth sees (a tripod,
a chair, the cabinets, a cable on the table), and the table past the workspace box. Built after the texture atlas, from
the fixed cameras' median depth and colour plates, and textured outside the atlas (as the room is), so the scan's
object parts are byte for byte what they were without this layer.

    rig_<cid>           kind "rig": each fixed Femto Bolt and its tripod, one mesh and one atlas. The body is a stadium
                        prism at its calibrated colour pose, with the size from Orbbec's drawing (CAMERA_* below; the
                        source in the part's meta), the colour lens at the body's end for every camera (camera_offset):
                        known geometry (cls 2, assumed). Its colour comes from the other cameras' plates where one sees
                        it; the rest is flat, marked completed. The tripod (tripod.py) is a model fitted to the other
                        cameras' views: a hub at the body's 1/4-20 mount, a centre column, three tapered legs to feet on
                        the table's or the floor's plane, fitted to SAM 2.1's silhouette, the steady depth of the upper
                        legs and the plane; never meshed from depth. A camera whose tripod has too little evidence gets
                        its body alone (the meta says why). The tripod's colour is sampled along the fitted tubes inside
                        the view's mask; texels no view sees are completed.
    surroundings_<cid>  kind "surroundings": one camera's median depth as a mesh, where nothing of the scan already
                        stands, above the floor, nearer than the backdrop's far rule (FAR_BACKDROP_M from the camera:
                        beyond it the backdrop paints what the camera sees), inside the backdrop's radius, robot-free (the plate's
                        validity at the projected colour pixel) and person-free (a pretrained person segmenter on the
                        plate), steady (STEADY_MIN of its frames agree with the median). Low clutter on the table
                        (CLUTTER_MIN_M above it) is part of it; over the workspace's table nothing taller than
                        OVER_MAX_M away from a camera's tripod (the space the scan and the arm own). Where two cameras see
                        the same surface the one that sees it better keeps it. Textured from its own camera's plate; the
                        texels the camera sees of it are measured (0), the rest completed (255): occluded, robot, person.
                        What a rig explains is the rig's, not this layer's; a piece that rests on nothing (not the table,
                        the floor, a rig or the backdrop) and is under FLOAT_KEEP_M across is dropped (_drop_floating).
    object_<n>          kind "object": a thing that stands on the table past the workspace box, fitted with a round or a
                        box shape (outside.py); its depth is no longer the surroundings'.
    support_extension   kind "support_extension": the table past the workspace box (cells of the support's own grid
                        whose depth lies on its plane), 1 mm under the support so the two never fight where they meet.
                        Textured winner-takes-all from the plates, made matte as the support is.

All three are not optional (they are measured things) and unlit (the plates' colour carries the light, as on every
other part). The room's backdrop takes these meshes as standing in front of it, so its texture loses exactly the pixels
this layer covers, and its far rule (FAR_BACKDROP_M) is unchanged: this layer stops where it starts.
"""
import os
import threading

import numpy as np
import torch
import torch.nn.functional as Fn
from scipy import ndimage
from scipy.spatial import cKDTree

from .device import DEV, optional, parallel
from . import raster
from . import outside
from . import tableoutline
from . import tripod as tp
from .prim import PinView
from .texture import push_pull, matte_support
from .room import FAR_BACKDROP_M

# ---- the camera body: Orbbec Femto Bolt (drawing "Femto Bolt" V1.0 2024-01-22, OrbbecHardware on GitHub; the datasheet
# 115 x 40 x 65 mm, 335 g; the online hardware spec 115.30 x 64.95 x 40.26 mm, 348 g)
CAMERA_SOURCE = ("Orbbec Femto Bolt 2D drawing V1.0 (2024-01-22), github.com/orbbec/OrbbecHardware 'Femto Bolt/01_2D PDF/"
                 "Femto Bolt.pdf': front 115.30 x 40.26 mm stadium, depth 65.25 mm; lens centres 27.63 mm from one end "
                 "and 32.00 mm apart; also the datasheet (orbbec.com, ORBBEC_Datasheet_Femto-Bolt-0816-v01.pdf: "
                 "115 x 40 x 65 mm) and doc.orbbec.com Femto Bolt Hardware Specifications (115.30 x 64.95 x 40.26 mm)")
CAMERA_L, CAMERA_H, CAMERA_D = 0.11530, 0.04026, 0.06525
CAMERA_FRONT_M = 0.003       # the front face this far ahead of the colour optical centre (an assumption: the lens' pupil
                             # sits a few millimetres behind its glass; the drawing gives no optical centre)
CAMERA_LENS_TO_END = 0.02763
CAMERA_LENS_GAP = 0.03200
# the colour lens is one of the two drawn lenses: the end one (the body reaches 30 mm towards the depth camera's side,
# colour -x) or the middle one (the body about centred). Chosen per camera by the other cameras' depth (camera_offset).
CAMERA_X_END = CAMERA_LENS_TO_END - CAMERA_L / 2              # -0.0300 (colour lens at the end)
CAMERA_X_MID = CAMERA_L / 2 - (CAMERA_LENS_TO_END + CAMERA_LENS_GAP)   # -0.0020 (colour lens in the middle)
CAMERA_SEG = 12              # segments per rounded end
CAMERA_CLEAR_M = 0.015       # surroundings points this close to a camera body are the body (dropped from surroundings)
RIG_GROW_PX = 3              # depth pixels a rig explains (see _classify): within this of its silhouette ...
RIG_FRONT_M = 0.03           # ... from this in front of its nearest surface around them ...
RIG_BEHIND_M = 0.25          # ... to this behind it
RIG_MASK_GROW_PX = 4         # and depth pixels that land in the tripod's SAM mask (grown by this, colour pixels) of the
RIG_MASK_M = 0.10            # camera's own plate within this of the fitted tripod (a real leg the model misses by a few cm)
CAMERA_BODY = (60, 60, 62)   # unseen faces: the median of the seen colour, else this dark grey (the body is dark)
CAMERA_TEX = (192, 192)

# ---- the surroundings
COVER_M = 0.03               # a depth pixel within this of a scan surface along the ray (or behind it) is that surface
NEAR_SCAN_M = 0.02           # ... and a point this close to an object's, obstacle's or scene's surface is that part
CLUTTER_MIN_M = 0.012        # over the support: this far above the table's local level (the depth's own median around
                             # the point: a second, slightly higher or tilted table is still table) is clutter (kept)
CLUTTER_ABS_M = 0.008        # ... and at least this far above the support's plane
OVER_MAX_M = 0.10            # over the support's cells nothing taller than this above its plane ...
TRIPOD_TALL_R_M = 0.30       # ... farther than this from a camera across the plane (its tripod and mount stand nearer;
                             # the arm's leftovers in the depth, 0.4-0.45 m from both cameras on 12-03, do not)
LEVEL_BLOCK, LEVEL_WIN = 4, 11   # the local level: block medians (pixels) then a median over this many blocks
SPLAT_MIN_PX = 12            # kept pixels the decimated quads do not draw (a tripod leg one or two pixels wide, a quad
                             # mesh's half-pixel rim): each becomes its own pixel-footprint quad, in 8-connected pieces
                             # of at least this many pixels
TABLE_TOL_M = 0.010          # outside the support's cells: this near its plane is table (support_extension)
FLOOR_CLEAR_M = 0.05         # points less than this above the floor are the floor (the room's)
HEIGHT_MAX_M = 2.9           # the backdrop's height
NEAR_MAX_M = FAR_BACKDROP_M  # the backdrop's far rule from the other side: measured depth beyond it is the backdrop's
                             # (painted on its cylinder), nearer is this layer's. Far things as 2.5-D fragments look
                             # like shrapnel from any other viewpoint
CARVE_M, CARVE_REL = 0.03, 0.02   # free space: a point another camera sees past (its measured depth, the nearest in a
CARVE_PX = 2                 # (2 CARVE_PX + 1)-pixel square, beyond the point by more than this) is not there
FLY_M, FLY_REL = 0.03, 0.03  # a flying (mixed) depth pixel: strictly between its two neighbours along a line, more than
                             # this from both (a time-of-flight pixel across an edge averages the two surfaces)
STEADY_MIN = 0.8             # a depth pixel is kept only where this share of the frames with depth there agree with
                             # the median (build.median_steady): what moved during the recording (the arm's cables,
                             # which the robot model lacks, its unmasked edge, a person) is not standing there
EDGE_PX = 3                  # plate validity eroded by this (the robot's mask edge, bilinear colour)
PERSON_GROW_PX = 15
JUMP_REL = 0.03              # mesh neighbours joined where their depths agree within this share
MIN_FACES = 60               # connected pieces smaller than this are dropped (speckle)
# ---- the bench: what this layer holds. Beyond it the room's backdrop keeps painting what the cameras see, as before
TRIPOD_R_M = 0.45            # around each calibrated camera (across the support's plane): its tripod's footprint
TABLE_MARGIN_M = 0.10        # ... and the table (the support's cells and the depth on its plane) grown by this
ZONE_CELL_M = 0.02
PIECE_WELD_M = 0.01          # the finished layer's pieces: parts nearer than this to each other are one piece ...
PIECE_MIN_M = 0.06           # ... and a piece whose bounding box is smaller than this across is dropped (confetti: a
PIECE_MIN_FACES = 40         # few pixels of a far edge read as a floating flake), as is one of fewer faces
TOUCH_M = 0.02               # a piece rests on the table, the floor, a rig or another piece it comes this near (_drop_floating)
BACKDROP_TOUCH_M = 0.05      # ... and on the backdrop this far inside its radius or under its top
FLOAT_KEEP_M = 0.40          # a piece that rests on nothing is kept only when at least this across (see _drop_floating)
SCRAP_M = 0.01               # a piece smaller than FLOAT_KEEP_M with over half its points this near a wire is the wire's (_drop_scraps)
FACE_BUDGET = 12000          # per camera: the quad mesh decimated to this (the footprint quads come on top)
SAME_SURF_M, SAME_SURF_REL = 0.02, 0.02
TEX_SCALE = 0.5              # the surroundings' texture: its camera's plate at this scale
SEEN_M, SEEN_REL = 0.02, 0.01  # a texel is seen when the camera's own measured depth there is this near the part
EDGE_STEP_M = 0.05           # a depth step: neighbours this far apart, or one without depth. A pixel at a step mixes both
                             # sides' colour (the white fringe round a dark leg), so it does not colour a texel:
EDGE_TEX_PX = 1              # ... in the surroundings' texture (TEX_SCALE): texels this near a step are filled from inside
CAMERA_EDGE_PX = 4           # ... on a camera body: plate pixels this near its silhouette (the drawn body sits a few
                             # pixels off the real one) do not colour it
OUTSIDE_CLEAR_M = 0.005      # a thing outside the box (outside.py) reaching this deep into a part of the scan is that part
# ---- the table past the box
EXT_TEXEL = 0.003
EXT_MIN_PTS = 2
EXT_DROP_M = 0.001
# ---- the support's matte: dark blobs flattened only where the depth says the table is flat
FLAT_TOL_M = 0.004
FLAT_NEAR_M = 0.03
LUM = np.array([0.299, 0.587, 0.114])


# ------------------------------------------------------------------------------------------------------- people
_PEOPLE = {}   # device -> the person segmenter


class PeopleMasker:
    """Pixels of people, by torchvision's DeepLabV3-MobileNetV3 (VOC classes; person = 15), pretrained (the same model
    and rule as watch_detect's). Only when its weights are in the torch hub cache, unless allow_download; otherwise
    ``available`` is False and says why."""

    PERSON = 15

    def __init__(self, mode="auto", allow_download=False, device="auto"):
        self.available, self.why = False, "off"
        if mode == "off":
            return
        try:
            from torchvision.models.segmentation import deeplabv3_mobilenet_v3_large, DeepLabV3_MobileNet_V3_Large_Weights
            w = DeepLabV3_MobileNet_V3_Large_Weights.DEFAULT
            cache = os.path.join(torch.hub.get_dir(), "checkpoints", os.path.basename(w.url))
            if not os.path.exists(cache) and not allow_download:
                self.why = f"no cached weights ({cache})"
                return
            if device == "auto":
                device = "cuda" if torch.cuda.is_available() else "cpu"
            if device not in _PEOPLE:   # loaded once per process (a warm server keeps it)
                _PEOPLE[device] = deeplabv3_mobilenet_v3_large(weights=w).eval().to(device)
            self.model = _PEOPLE[device]
            self.device = device
            self.mean = torch.tensor([0.485, 0.456, 0.406], device=device)[:, None, None]
            self.std = torch.tensor([0.229, 0.224, 0.225], device=device)[:, None, None]
            self.available, self.why = True, f"deeplabv3_mobilenet_v3_large on {device}"
        except Exception as e:  # torchvision missing or too old
            from .device import gpu_error
            if gpu_error(e):    # out of GPU memory or a broken context: not a missing package; fail the build
                raise
            self.why = f"no person segmenter ({type(e).__name__})"

    def __call__(self, img):
        if not self.available:
            return np.zeros(img.shape[:2], bool)
        with torch.no_grad():
            x = torch.as_tensor(img, device=self.device).permute(2, 0, 1).float() / 255.0
            x = ((x - self.mean) / self.std)[None]
            out = self.model(x)["out"][0]
            return (out.argmax(0) == self.PERSON).cpu().numpy()


# ------------------------------------------------------------------------------------------------------- geometry
def stadium(cx, seg=CAMERA_SEG, L=CAMERA_L, H=CAMERA_H):
    """The front outline (k, 2) (x, y) in the colour optical frame (x right, y down), counter-clockwise seen from the
    front (+z looking back), centred at x = cx, y = 0; and the arc length of each outline point (k,) from the first."""
    r, a = H / 2, L / 2 - H / 2
    t1 = np.linspace(-np.pi / 2, np.pi / 2, seg + 1)          # the right end: centre (cx + a, 0)
    t2 = np.linspace(np.pi / 2, 3 * np.pi / 2, seg + 1)       # the left end
    P = np.vstack([np.stack([cx + a + r * np.cos(t1), r * np.sin(t1)], 1),
                   np.stack([cx - a + r * np.cos(t2), r * np.sin(t2)], 1)])
    s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(np.vstack([P, P[:1]]), axis=0), axis=1))])
    return P, s


def camera_mesh(cx, front=CAMERA_FRONT_M, depth=CAMERA_D):
    """The body in the colour optical frame: V (n, 3), N (n, 3), UV (n, 2), F (m, 3) (outward, CCW), and the three
    faces' texture regions. The texture: the front (top third), the back (middle), the side band unrolled (bottom)."""
    P, s = stadium(cx)
    k = len(P)
    zf, zb = front, front - depth
    x0, x1, y0, y1 = cx - CAMERA_L / 2, cx + CAMERA_L / 2, -CAMERA_H / 2, CAMERA_H / 2
    u = (P[:, 0] - x0) / (x1 - x0)
    w = (P[:, 1] - y0) / (y1 - y0)                    # 0 at the top edge (y = -H/2)
    V, N, UV, F = [], [], [], []
    # front: +z outward; a fan around the centre
    c = np.array([[cx, 0.0, zf]])
    V.append(np.vstack([c, np.c_[P, np.full(k, zf)]]))
    N.append(np.tile([0, 0, 1.0], (k + 1, 1)))
    UV.append(np.vstack([[[0.5, 1 - 0.5 / 3]], np.stack([u, 1 - w / 3], 1)]))
    i = np.arange(k)
    F.append(np.stack([np.zeros(k, int), 1 + i, 1 + (i + 1) % k], 1))
    # back: -z outward
    o = k + 1
    V.append(np.vstack([[[cx, 0.0, zb]], np.c_[P, np.full(k, zb)]]))
    N.append(np.tile([0, 0, -1.0], (k + 1, 1)))
    UV.append(np.vstack([[[0.5, 1 - 1 / 3 - 0.5 / 3]], np.stack([u, 1 - 1 / 3 - w / 3], 1)]))
    F.append(o + np.stack([np.zeros(k, int), 1 + (i + 1) % k, 1 + i], 1))
    # the side band: outward normals in x-y; its own vertices so the seam has u = 0 and u = 1
    o += k + 1
    Pc = np.vstack([P, P[:1]])
    sc = s / s[-1]
    nrm = np.zeros((k + 1, 2))
    a = CAMERA_L / 2 - CAMERA_H / 2
    for j, (x, y) in enumerate(Pc):
        q = np.array([x - (cx + np.clip(x - cx, -a, a)), y])
        nrm[j] = q / max(np.linalg.norm(q), 1e-9)
    Vf = np.c_[Pc, np.full(k + 1, zf)]
    Vb = np.c_[Pc, np.full(k + 1, zb)]
    V.append(np.vstack([Vf, Vb]))
    N.append(np.vstack([np.c_[nrm, np.zeros(k + 1)]] * 2))
    UV.append(np.vstack([np.stack([sc, np.full(k + 1, 1 / 3)], 1), np.stack([sc, np.zeros(k + 1)], 1)]))
    j = np.arange(k)
    # CCW seen from outside: front ring j, j+1 and back ring
    F.append(o + np.concatenate([np.stack([j, k + 1 + j, k + 1 + j + 1], 1), np.stack([j, k + 1 + j + 1, j + 1], 1)]))
    V, N, UV, F = np.vstack(V), np.vstack(N), np.vstack(UV), np.vstack(F)
    fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    flip = (fn * N[F].sum(1)).sum(1) < 0
    F[flip] = F[flip][:, [0, 2, 1]]
    return V, N, np.clip(UV, 0, 1), F


def camera_texel_points(cx, tw, th, front=CAMERA_FRONT_M, depth=CAMERA_D):
    """Per texel of a (th, tw) camera texture: its point in the colour optical frame (th, tw, 3) and whether it lies on
    the body (th, tw) (the front and back regions' corners outside the stadium do not)."""
    vv, uu = np.mgrid[0:th, 0:tw]
    u = (uu + 0.5) / tw
    v = 1 - (vv + 0.5) / th                              # texture v (row 0 = v 1)
    X = np.zeros((th, tw, 3))
    on = np.zeros((th, tw), bool)
    r, a = CAMERA_H / 2, CAMERA_L / 2 - CAMERA_H / 2
    x = cx - CAMERA_L / 2 + u * CAMERA_L
    for lo, z in ((2 / 3, front), (1 / 3, front - depth)):
        m = (v >= lo) & (v < lo + 1 / 3)
        wv = (lo + 1 / 3 - v) * 3                        # 0 at the region's top = y -H/2
        y = -CAMERA_H / 2 + wv * CAMERA_H
        X[m] = np.stack([x[m], y[m], np.full(m.sum(), z)], 1)
        dx = np.abs(x - cx) - a
        on[m] = (np.maximum(dx, 0) ** 2 + y ** 2 <= r * r)[m]
    m = v < 1 / 3
    P, s = stadium(cx)
    Pc = np.vstack([P, P[:1]])
    sc = s / s[-1]
    xs = np.interp(u[m], sc, Pc[:, 0])
    ys = np.interp(u[m], sc, Pc[:, 1])
    z = front - depth + v[m] * 3 * depth
    X[m] = np.stack([xs, ys, z], 1)
    on[m] = True
    return X, on


def T_inv_pos(T_cam_base):
    """The camera's centre in the base frame, from its base-to-camera transform."""
    T = np.asarray(T_cam_base, float)
    return -T[:3, :3].T @ T[:3, 3]


def to_base(T_cam_base, Xc):
    R, t = T_cam_base[:3, :3], T_cam_base[:3, 3]
    return (np.asarray(Xc) - t) @ R


def mount_of(T, n, cx=CAMERA_X_END):
    """Surroundings.mount for a camera at T (colour camera <- base) over a support with normal n."""
    upright = bool(T[1, :3] @ n < 0)
    y = CAMERA_H / 2 if upright else -CAMERA_H / 2
    return to_base(T, np.array([[cx, y, CAMERA_FRONT_M - tp.MOUNT_FROM_FRONT_M]]))[0], upright


def inside_body(Pc, cx, grow=0.0, front=CAMERA_FRONT_M, depth=CAMERA_D):
    """Points (n, 3) in a camera's colour optical frame inside its body grown by `grow`."""
    r, a = CAMERA_H / 2 + grow, CAMERA_L / 2 - CAMERA_H / 2
    dx = np.maximum(np.abs(Pc[:, 0] - cx) - a, 0)
    return (dx ** 2 + Pc[:, 1] ** 2 <= r * r) & (Pc[:, 2] <= front + grow) & (Pc[:, 2] >= front - depth - grow)


def near_step(z, px, step=EDGE_STEP_M):
    """(h, w) bool: pixels of depth image z (0 = none) within px of a depth step (a neighbour more than `step` farther
    or nearer, or one without depth)."""
    if px <= 0:
        return np.zeros(z.shape, bool)
    k = 2 * px + 1
    big = np.where(z > 0, z, np.inf)
    lo = ndimage.minimum_filter(np.where(z > 0, z, 0.0), size=k, mode="nearest")
    hi = ndimage.maximum_filter(z, size=k, mode="nearest")
    lo_d = ndimage.minimum_filter(big, size=k, mode="nearest")
    return (z > 0) & ((lo <= 0) | (hi - z > step) | (z - lo_d > step))


def flying_pixels(D, m=FLY_M, rel=FLY_REL, reach=(1, 2)):
    """Depth pixels strictly between their two neighbours (at 1 and 2 pixels) along a row, a column or a diagonal, and
    more than m + rel * depth from both: what a time-of-flight pixel across an edge measures. A thin thing's own pixels
    (a tripod leg in front of a far wall) are nearer than both neighbours, so they stay."""
    D = np.asarray(D, np.float32)
    h, w = D.shape
    P = np.pad(D, 2)
    out = np.zeros((h, w), bool)
    thr = m + rel * D
    for k in reach:
        for dy, dx in ((0, 1), (1, 0), (1, 1), (1, -1)):
            a = P[2 + k * dy:2 + k * dy + h, 2 + k * dx:2 + k * dx + w]
            b = P[2 - k * dy:2 - k * dy + h, 2 - k * dx:2 - k * dx + w]
            ok = (a > 0) & (b > 0) & (D > 0)
            out |= ok & (np.minimum(np.abs(a - D), np.abs(b - D)) > thr) & ((a - D) * (D - b) > 0)
    return out


def seen_past(P, view, D, px=CARVE_PX, m=CARVE_M, rel=CARVE_REL):
    """(n,) bool: base points P (n, 3) another camera (view, its median depth D) sees past: the nearest measured depth in
    a (2 px + 1) square around the projected pixel is beyond the point's own depth by more than m + rel * z. No
    measurement there, or outside the view, says nothing."""
    D = np.asarray(D, np.float32)
    h, w = D.shape
    Dm = np.where(D > 0, D, np.inf)
    Dm = ndimage.minimum_filter(Dm, size=2 * px + 1, mode="constant", cval=np.inf)
    uv, z = view.project(P)
    ui, vi = np.round(uv[:, 0]).astype(int), np.round(uv[:, 1]).astype(int)
    ins = (z > 0.05) & (ui >= 0) & (ui < w) & (vi >= 0) & (vi < h)
    out = np.zeros(len(P), bool)
    dz = Dm[vi[ins], ui[ins]]
    out[ins] = np.isfinite(dz) & (dz > z[ins] + m + rel * z[ins])
    return out


def masked_grid_mesh(view, D, keep, jump=JUMP_REL):
    """A mesh over every depth pixel (base frame) of the kept ones: a pixel quad joins where all four are kept and their
    depths agree within `jump` (relative). Returns V (h*w, 3), F, and the pixel index of each vertex."""
    h, w = D.shape
    v, u = np.mgrid[0:h, 0:w]
    P = view.backproject(u.ravel() + 0.0, v.ravel() + 0.0, np.maximum(D.ravel(), 1e-3).astype(float))
    idx = np.arange(h * w).reshape(h, w)
    a, b, c, e = idx[:-1, :-1], idx[:-1, 1:], idx[1:, :-1], idx[1:, 1:]
    Q = np.stack([D[:-1, :-1], D[:-1, 1:], D[1:, :-1], D[1:, 1:]])
    K = np.stack([keep[:-1, :-1], keep[:-1, 1:], keep[1:, :-1], keep[1:, 1:]])
    ok = K.all(0) & (Q > 0).all(0) & (Q.max(0) - Q.min(0) < jump * Q.min(0).clip(1e-3))
    F = np.concatenate([np.stack([a[ok], c[ok], b[ok]], 1), np.stack([b[ok], c[ok], e[ok]], 1)])
    return P, F


def local_level(hs, ok, block=LEVEL_BLOCK, win=LEVEL_WIN):
    """The table's local height (h, w) under each pixel: the median of `ok` pixels' heights in block x block cells, then a
    median over win x win cells (cells without any filled from the nearest that has one). 0 where nothing is known."""
    h, w = hs.shape
    H, W = -(-h // block), -(-w // block)
    pad = np.full((H * block, W * block), np.nan)
    pad[:h, :w] = np.where(ok, hs, np.nan)
    with np.errstate(all="ignore"):
        import warnings
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", RuntimeWarning)
            cell = np.nanmedian(pad.reshape(H, block, W, block).transpose(0, 2, 1, 3).reshape(H, W, -1), axis=2)
    known = np.isfinite(cell)
    if not known.any():
        return np.zeros_like(hs)
    idx = ndimage.distance_transform_edt(~known, return_distances=False, return_indices=True)
    cell = cell[idx[0], idx[1]]
    cell = ndimage.median_filter(cell, size=win, mode="nearest")
    return np.repeat(np.repeat(cell, block, 0), block, 1)[:h, :w]


def compact(V, F):
    used, inv = np.unique(F, return_inverse=True)
    return V[used], inv.reshape(-1, 3), used


def components(F, nv):
    """Connected component label per face (faces sharing a vertex)."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    m = len(F)
    if not m:
        return np.zeros(0, int)
    rows = np.repeat(np.arange(m), 3)
    A = coo_matrix((np.ones(3 * m), (rows, F.ravel())), shape=(m, nv)).tocsr()
    G = A @ A.T
    return connected_components(G, directed=False)[1]


def drop_small(V, F, min_faces=MIN_FACES):
    lab = components(F, len(V))
    if not len(lab):
        return V, F
    cnt = np.bincount(lab)
    keep = cnt[lab] >= min_faces
    return compact(V, F[keep])[:2]


def pieces(V, F, weld=PIECE_WELD_M):
    """Piece label per face: faces sharing a vertex, or with vertices within `weld` of each other, are one piece."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    nv = len(V)
    if not len(F):
        return np.zeros(0, int)
    pr = cKDTree(V).query_pairs(weld, output_type="ndarray")
    e = np.concatenate([F[:, [0, 1]], F[:, [1, 2]], pr.reshape(-1, 2)])
    A = coo_matrix((np.ones(len(e)), (e[:, 0], e[:, 1])), shape=(nv, nv))
    lab = connected_components(A, directed=False)[1]
    return lab[F[:, 0]]


def drop_confetti(V, F, min_m=PIECE_MIN_M, min_faces=PIECE_MIN_FACES, weld=PIECE_WELD_M):
    """(V, F, dropped faces) without the pieces (see pieces) smaller than min_m across or of fewer than min_faces."""
    lab = pieces(V, F, weld)
    if not len(lab):
        return V, F, 0
    n = lab.max() + 1
    X = V[F].reshape(-1, 3)
    L = np.repeat(lab, 3)
    lo = np.full((n, 3), np.inf)
    hi = np.full((n, 3), -np.inf)
    np.minimum.at(lo, L, X)
    np.maximum.at(hi, L, X)
    big = (np.linalg.norm(hi - lo, axis=1) >= min_m) & (np.bincount(lab, minlength=n) >= min_faces)
    keep = big[lab]
    if not keep.any():
        return V[:0], F[:0], int(len(F))
    Vk, Fk, _ = compact(V, F[keep])
    return Vk, Fk, int((~keep).sum())


def decimate(V, F, target):
    if len(F) <= target:
        return V, F
    import open3d as o3d
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(V), o3d.utility.Vector3iVector(F))
    m = m.simplify_quadric_decimation(int(target))
    m.remove_degenerate_triangles()
    m.remove_unreferenced_vertices()
    return np.asarray(m.vertices), np.asarray(m.triangles).astype(np.int64)


def vertex_normals_towards(V, F, C):
    fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    vn = np.zeros_like(V)
    np.add.at(vn, F.ravel(), np.repeat(fn, 3, 0))
    n = np.linalg.norm(vn, axis=1, keepdims=True)
    vn = np.where(n > 1e-15, vn / np.maximum(n, 1e-15), (C - V) / np.linalg.norm(C - V, axis=1, keepdims=True))
    flip = ((C - V) * vn).sum(1) < 0
    vn[flip] = -vn[flip]
    return vn


def orient(V, F, N):
    fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    flip = (fn * N[F].sum(1)).sum(1) < 0
    F = F.copy()
    F[flip] = F[flip][:, [0, 2, 1]]
    return F


def erode(m, r):
    if r <= 0:
        return m
    return ndimage.binary_erosion(m, np.ones((2 * r + 1, 2 * r + 1), bool), border_value=0)


def grow(m, r):
    if r <= 0:
        return m
    return ndimage.binary_dilation(m, np.ones((2 * r + 1, 2 * r + 1), bool))


def join(meshes):
    if not meshes:
        return np.zeros((0, 3)), np.zeros((0, 3), np.int64)
    V = np.vstack([m[0] for m in meshes])
    off = np.cumsum([0] + [len(m[0]) for m in meshes[:-1]])
    F = np.vstack([np.asarray(m[1], np.int64) + o for m, o in zip(meshes, off)])
    return V, F


def surface_samples(V, F, step=0.005):
    """Points on a mesh's surface about `step` apart (vertices, face centroids, and points on large faces)."""
    if not len(F):
        return np.zeros((0, 3))
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    out = [V, (a + b + c) / 3]
    n = np.minimum(np.ceil(area / step ** 2).astype(int), 400)
    big = np.flatnonzero(n > 1)
    if len(big):
        rng = np.random.default_rng(0)
        rep = np.repeat(big, n[big])
        r1, r2 = rng.random(len(rep)), rng.random(len(rep))
        s = np.sqrt(r1)
        out.append(a[rep] * (1 - s)[:, None] + b[rep] * (s * (1 - r2))[:, None] + c[rep] * (s * r2)[:, None])
    return np.vstack(out)


# ------------------------------------------------------------------------------------------------------- the layer
class Surroundings:
    def __init__(self, support, plates, depth_views, scan_parts, floor_h, centre, R, plate_gains=None, people=None,
                 steady=None, segmenter=None, wires=None, table=None, log=print, warn=None):
        """support: surfaces.Support; plates {cid: dict(img, valid, K, T, w, h)}; depth_views {cid: (PinView, D)} (the
        fixed cameras' median depth); scan_parts [part dict(name, V, F, meta)] (what the scan already draws, without the
        room); floor_h: the floor's height relative to the support (negative); centre (3,), R: the backdrop's;
        people: a PeopleMasker (None: one is made, mode auto); steady {cid: (h, w)}: the share of each depth pixel's
        frames that agree with the median (None: every pixel steady); segmenter(img uint8, box, points) -> (mask (h, w)
        bool, score): the tripods' and bodies' masks (None: SAM 2.1, loaded only when a view sees a body or a tripod);
        wires: the scan's wirestep.Tubes: depth on one is that wire, and a pixel one covers paints nothing behind it;
        table: ((V, F) of the support's cells, (V, F, cls) of the drawn table past the box or None, and, when a thing out here may
        still ask for more of it, the tableoutline.Table), where the drawn table
        ends at its found sides (tableoutline): what is table and what stands on it is still told from the cells, and
        support_extension is that mesh."""
        self.sp, self.plates, self.depth_views = support, plates, depth_views
        self.scan = [p for p in scan_parts if p["meta"].get("kind") not in ("backdrop", "floor")]
        self.drawn, self.table = self.scan, table
        if table is not None:
            self.scan = [dict(p, V=table[0][0], F=table[0][1]) if p["name"] == "support" else p for p in self.scan]
        self.floor_h, self.centre, self.R = float(floor_h), np.asarray(centre, float), float(R)
        self.gains = plate_gains or {}
        self.steady = steady or {}
        self.wires = wires
        self.warn = warn or (lambda name, text: log(f"WARNING [{name}] {text}"))
        self.people = people if people is not None else PeopleMasker()
        self.segmenter, self._sam = segmenter, None
        self._seg_lock = threading.Lock()
        self._n_outside = 0
        self.log = log
        self.info = dict(people=self.people.why)
        self.debug = {}

    # -------------------------------------------------------------------------------------------- per plate
    def _plate(self, cid):
        p = self.plates[cid]
        img = np.asarray(p["img"])
        valid = erode(np.asarray(p["valid"], bool), EDGE_PX)
        person = self.people(img)
        npers = int(person.sum())
        person = grow(person, PERSON_GROW_PX) if npers else person
        g = np.asarray(self.gains.get(cid, (1.0, 1.0, 1.0)), float)
        col = np.clip(img.astype(np.float32) / 255.0 * g[None, None].astype(np.float32), 0, 1).astype(np.float32)
        ok = valid & ~person
        upto = np.full(ok.shape, np.inf) if self.wires is None else self.wires.hidden[f"{cid} plate"]
        return dict(cid=cid, img=col, img8=img.astype(np.uint8), ok=ok, person_px=npers, K=np.asarray(p["K"], float),
                    T=np.asarray(p["T"], float), w=int(p["w"]), h=int(p["h"]), upto=upto.astype(np.float32),
                    view=PinView(cid, "plate", p["K"], p["T"], p["w"], p["h"]))

    # -------------------------------------------------------------------------------------------- camera bodies
    def _segment(self, img, box, pts):
        with self._seg_lock:                # the tripods fit on worker threads: SAM is made once
            if self.segmenter is None:
                from .sam import Sam
                self._sam = Sam()

                def seg(img, box, pts, sam=self._sam):
                    m, sc = sam.segment(img, [[float(v) for v in box]], [[[float(v) for v in p] for p in pts]],
                                        [[1] * len(pts)])
                    return m[0], float(sc[0])
                self.segmenter = seg
        return self.segmenter(img, box, pts)

    def camera_offset(self, cid):
        """Where the body lies along the colour camera's x axis: one rule for every Femto Bolt (the same model). Orbbec's
        drawing labels the end lens "RGB camera" and the middle one "Depth camera", 32 mm apart; the calibration puts
        each camera's depth centre on the colour frame's -x side (T_color_depth). So the body reaches towards -x:
        centre x = CAMERA_X_END. The rule is checked (not chosen) against every other view that sees the body: the IoU
        of each lens hypothesis with that view's depth pixels around the camera, and with SAM's mask of the body in its
        colour plate. Returns (cx, dict of the check)."""
        T = self.mp[cid]["T"]
        hyp = {"colour lens at the end": CAMERA_X_END, "colour lens in the middle": CAMERA_X_MID}
        ev = {}
        for oc, (view, D) in self.depth_views.items():
            if oc == cid:
                continue
            h, w = D.shape
            vv, uu = np.mgrid[0:h, 0:w]
            ok = D > 0
            P = view.backproject(uu[ok] + 0.0, vv[ok] + 0.0, D[ok].astype(float))
            Pc = P @ T[:3, :3].T + T[:3, 3]
            box = ((Pc[:, 0] > -0.13) & (Pc[:, 0] < 0.10) & (np.abs(Pc[:, 1]) < 0.035) & (Pc[:, 2] < 0.02)
                   & (Pc[:, 2] > -0.09))
            meas = np.zeros((h, w), bool)
            meas[vv[ok][box], uu[ok][box]] = True
            e = dict(depth_px=int(meas.sum()))
            if meas.sum() >= 10:
                for name, x in hyp.items():
                    Vc, _, _, F = camera_mesh(x)
                    m = raster.render(to_base(T, Vc), F, view.T, view.K, w, h)[0][0].cpu().numpy() > 0
                    e[f"depth_iou, {name}"] = round(int((m & meas).sum()) / max(int((m | meas).sum()), 1), 3)
            else:
                e["depth"] = "the body is not in this view's depth"
            if oc in self.mp:
                e.update(self._lens_silhouette(cid, oc, hyp))
            ev[oc] = e
        return CAMERA_X_END, dict(evidence=ev, chosen="colour lens at the end",
                                  chosen_by="one rule for both cameras: Orbbec's drawing labels the end lens the RGB "
                                            "camera, and each calibration puts the depth camera on colour -x",
                                  body_centre_x_m=round(CAMERA_X_END, 4))

    def _lens_silhouette(self, cid, oc, hyp):
        """SAM's mask of camera cid's body in plate oc (prompted with the box around both hypotheses and the point
        both share), and each hypothesis' IoU with it over the plate's valid pixels."""
        T, pm = self.mp[cid]["T"], self.mp[oc]
        rend = {}
        for name, x in hyp.items():
            Vc, _, _, F = camera_mesh(x)
            rend[name] = raster.render(to_base(T, Vc), F, pm["T"], pm["K"], pm["w"], pm["h"])[0][0].cpu().numpy() > 0
        un = np.logical_or.reduce(list(rend.values()))
        if int((un & pm["ok"]).sum()) < 200:
            return dict(silhouette="the body is not in this colour view (or the robot hides it)")
        ys, xs = np.nonzero(un)
        box = [max(0, xs.min() - 6), max(0, ys.min() - 6), min(pm["w"] - 1, xs.max() + 6), min(pm["h"] - 1, ys.max() + 6)]
        both = to_base(T, np.array([[(CAMERA_X_END + CAMERA_X_MID) / 2, 0.0, CAMERA_FRONT_M - CAMERA_D / 2]]))
        uv, _ = pm["view"].project(both)
        mask, score = self._segment(pm["img8"], box, [list(uv[0])])
        out = dict(sam_score=round(score, 3))
        ok = pm["ok"]
        for name, m in rend.items():
            out[f"silhouette_iou, {name}"] = round(int((m & mask & ok).sum()) / max(int(((m | mask) & ok).sum()), 1), 3)
        return out

    def mount(self, cid, cx):
        """The tripod's mount in base: the 1/4-20 hole in the body's bottom face (tp.MOUNT_FROM_FRONT_M behind the front,
        on the centre line; Orbbec's drawing). The bottom is the stadium's flat face that looks down: colour +y when the
        camera stands upright (its colour y axis, row 1 of T_cam_base, points against the support's normal)."""
        return mount_of(self.mp[cid]["T"], self.sp.n, cx)

    def _okc(self, cid, P, h, w):
        """Per depth pixel (points P (h*w, 3) in base): its projection to camera cid's colour plate is robot- and
        person-free."""
        pm = self.mp[cid]
        uv, z = pm["view"].project(P)
        ui, vi = np.round(uv[:, 0]).astype(int), np.round(uv[:, 1]).astype(int)
        ins = (z > 0.05) & (ui >= 0) & (ui < pm["w"]) & (vi >= 0) & (vi < pm["h"])
        okc = np.zeros(h * w, bool)
        okc[ins] = pm["ok"][vi[ins], ui[ins]]
        return okc.reshape(h, w)

    def _scan_depth(self, view, w, h, support):
        sel = [p for p in self.scan if (p["name"] == "support") == support]
        if not sel:
            return np.zeros((h, w), np.float32)
        return raster.render(*join([(p["V"], p["F"]) for p in sel]), view.T, view.K, w, h)[0][0].cpu().numpy()

    # -------------------------------------------------------------------------------------------- tripods
    def _fit_tripods(self, cams):
        """Each camera's tripod (tripod.fit_tripod) from the other fixed cameras' views. Returns {cid: dict(model, x,
        ev, masks, points)}; model None where the evidence is too little (then no tripod is drawn)."""
        out = {}
        bodies = {c: (to_base(T, camera_mesh(cx)[0]), camera_mesh(cx)[3]) for c, (T, cx) in cams.items()}

        def body_fn(P):
            b = np.zeros(len(P), bool)
            for T, cx in cams.values():
                b |= inside_body(P @ T[:3, :3].T + T[:3, 3], cx, CAMERA_CLEAR_M)
            return b
        scan_m = [(p["V"], np.asarray(p["F"])) for p in self.scan]
        inputs = {}
        for oc, (view, D) in self.depth_views.items():
            if oc not in self.mp:
                continue
            D = np.asarray(D, np.float32)
            h, w = D.shape
            vv, uu = np.mgrid[0:h, 0:w]
            P = view.backproject(uu.ravel() + 0.0, vv.ravel() + 0.0, np.maximum(D.ravel(), 1e-3).astype(float))
            Dn = self._scan_depth(view, w, h, False)
            drop = ((Dn > 0) & (D > Dn - COVER_M)) | flying_pixels(D)
            st_ = self.steady.get(oc)
            steady = np.ones((h, w), bool) if st_ is None else np.asarray(st_) >= STEADY_MIN
            inputs[oc] = dict(vid=oc, dview=view, D=D, okc=self._okc(oc, P, h, w), steady=steady, drop=drop,
                              body_fn=body_fn)
        def one(cid, T, cx, log):
            M, upright = self.mount(cid, cx)
            views = []
            for oc, inp in sorted(inputs.items()):
                if oc == cid:
                    continue
                pm = self.mp[oc]
                others = [bodies[c] for c in bodies if c not in (cid, oc)]
                scene = self._zbuf(scan_m + others, pm["K"], pm["T"], pm["w"], pm["h"]).cpu().numpy()
                views.append(dict(inp, pm=pm, scene=scene))
            model, x, ev = tp.fit_tripod(cid, M, self.sp, self.floor_h, views, bodies[cid], self._segment, log=log)
            ev["mount_base_m"] = [round(float(v), 4) for v in M]
            ev["upright"] = upright
            return dict(model=model, x=x, ev=ev, masks=ev.pop("_mask", {}), points=ev.pop("_points", None))
        # each camera's tripod is independent of the others': on worker threads (device.parallel; the same results as
        # one after another), their log lines held back and written in camera order
        order = sorted(cams.items())
        pool = parallel() if len(order) >= 2 else None
        if pool is None:
            for cid, (T, cx) in order:
                out[cid] = one(cid, T, cx, self.log)
            return out
        logs = {cid: [] for cid, _ in order}
        futs = {cid: pool.submit(one, cid, T, cx, lambda *a, _l=logs[cid]: _l.append(a)) for cid, (T, cx) in order}
        for cid, _ in order:
            futs[cid].exception()
        for cid, _ in order:
            for a in logs[cid]:
                self.log(*a)
            out[cid] = futs[cid].result()
        return out

    def _rig_mesh(self, cid, cams, rigs, seg=tp.SEG_FIT):
        T, cx = cams[cid]
        Vc, _, _, Fc = camera_mesh(cx)
        ms = [(to_base(T, Vc), Fc)]
        r = rigs.get(cid)
        if r is not None and r["model"] is not None:
            ms.append(r["model"].mesh(r["x"], seg))
        return join(ms)

    # -------------------------------------------------------------------------------------------- the points
    def _classify(self, cid, cams, rigs=None):
        """Per depth pixel of one fixed camera: surroundings (keep), table past the box (table), and the points. A pixel
        a rig (a body and its fitted tripod) explains is the rig's: inside its silhouette grown by RIG_GROW_PX and from
        RIG_FRONT_M in front of its nearest surface (RIG_GROW_PX around) to RIG_BEHIND_M behind it (an edge pixel mixes
        the rig with what is behind it: the spikes around a body's rim); and inside the tripod's SAM mask in this
        camera's plate (grown by RIG_MASK_GROW_PX) within RIG_MASK_M of the fitted tripod."""
        view, D = self.depth_views[cid]
        D = np.asarray(D, np.float32)
        h, w = D.shape
        n, d = self.sp.n, self.sp.d
        vv, uu = np.mgrid[0:h, 0:w]
        has = D > 0
        P = view.backproject(uu.ravel() + 0.0, vv.ravel() + 0.0, np.maximum(D.ravel(), 1e-3).astype(float))
        hs = (P @ n + d).reshape(h, w)
        Q = P - self.centre
        r = np.linalg.norm(Q - (Q @ n)[:, None] * n, axis=1).reshape(h, w)
        # the colour plate of the same camera: robot-free and person-free
        okc = self._okc(cid, P, h, w)
        # what the scan already draws
        sup = [p for p in self.scan if p["name"] == "support"]
        oth = [p for p in self.scan if p["name"] != "support"]
        Dn = self._scan_depth(view, w, h, False)
        Ds = self._scan_depth(view, w, h, True)
        cells = self.sp.observed | self.sp.completed
        uvp = np.stack([(P - self.sp.o) @ self.sp.u, (P - self.sp.o) @ self.sp.v], 1)
        ij = np.floor(uvp / self.sp.cell).astype(int) - self.sp.ij0
        okij = (ij[:, 0] >= 0) & (ij[:, 0] < self.sp.shape[0]) & (ij[:, 1] >= 0) & (ij[:, 1] < self.sp.shape[1])
        over = np.zeros(h * w, bool)
        over[okij] = cells[ij[okij, 0], ij[okij, 1]]
        over = over.reshape(h, w)
        # on a scan surface (a pixel measured behind one sees past it: the surface is not there for this camera)
        cov_n = (Dn > 0) & (np.abs(D - Dn) < COVER_M)
        level = local_level(hs, has & over)
        clutter = over & (hs - level > CLUTTER_MIN_M) & (hs > CLUTTER_ABS_M)
        cov_s = (Ds > 0) & (D >= Ds - COVER_M) & ~clutter
        near = np.zeros(h * w, bool)
        if oth:
            S = np.vstack([surface_samples(p["V"], np.asarray(p["F"])) for p in oth])
            cand = np.flatnonzero(has.ravel() & ~cov_n.ravel())
            if len(cand):
                dd, _ = cKDTree(S).query(P[cand], distance_upper_bound=NEAR_SCAN_M)
                near[cand] = np.isfinite(dd)
        near = near.reshape(h, w)
        body = np.zeros(h * w, bool)
        for oc, (T, cx) in cams.items():
            body |= inside_body(P @ T[:3, :3].T + T[:3, 3], cx, CAMERA_CLEAR_M)
        body = body.reshape(h, w)
        rig = np.zeros((h, w), bool)
        for oc in cams:
            if oc == cid:
                continue
            Zr = raster.render(*self._rig_mesh(oc, cams, rigs or {}), view.T, view.K, w, h)[0][0].cpu().numpy()
            if not (Zr > 0).any():
                continue
            k = 2 * RIG_GROW_PX + 1
            Zmin = -ndimage.maximum_filter(np.where(Zr > 0, -Zr, -np.inf), size=k)
            rig |= grow(Zr > 0, RIG_GROW_PX) & (D >= Zmin - RIG_FRONT_M) & (D <= Zmin + RIG_BEHIND_M)
            rg = (rigs or {}).get(oc)
            m = rg["masks"].get(cid) if rg is not None and rg.get("model") is not None else None
            if m is not None:
                # the real tripod as SAM sees it in this camera's plate: what of it the fitted model misses (a leg
                # spread a little wider) is still the rig's, not a fragment of the surroundings
                pm = self.mp[cid]
                uv, z = pm["view"].project(P)
                ui, vi = np.round(uv[:, 0]).astype(int), np.round(uv[:, 1]).astype(int)
                ins = has.ravel() & (z > 0.05) & (ui >= 0) & (ui < pm["w"]) & (vi >= 0) & (vi < pm["h"])
                mg = grow(np.asarray(m, bool), RIG_MASK_GROW_PX)
                cand = np.flatnonzero(ins)
                cand = cand[mg[vi[cand], ui[cand]]]
                if len(cand):
                    cand = cand[rg["model"].dist(P[cand], rg["x"]) < RIG_MASK_M]
                    rr = rig.ravel()
                    rr[cand] = True
                    rig = rr.reshape(h, w)
        # not there: a flying pixel, a point another camera sees past, a point in front of a drawn part (the cameras
        # look down on the objects: what stands between one and an object in its own view is an edge's mixed pixel)
        fly = flying_pixels(D)
        past = np.zeros(h * w, bool)
        cand = np.flatnonzero(has.ravel())
        for oc, (oview, oD) in self.depth_views.items():
            if oc != cid and len(cand):
                past[cand] |= seen_past(P[cand], oview, oD)
        past = past.reshape(h, w)
        front = (Dn > 0) & (D < Dn - COVER_M)
        # over the workspace's table and not at a tripod: only low clutter. What stands taller there is the scan's (its
        # objects, the robot, the arm's path); the depth's leftovers of it are flakes in mid-air
        Uc = [np.array([(C - self.sp.o) @ self.sp.u, (C - self.sp.o) @ self.sp.v]) for C in
              (T_inv_pos(T) for T, _ in cams.values())]
        at_tripod = np.zeros(h * w, bool)
        for U in Uc:
            at_tripod |= np.linalg.norm(uvp - U, axis=1) <= TRIPOD_TALL_R_M
        tall = over & (hs > OVER_MAX_M) & ~at_tripod.reshape(h, w)
        st_ = self.steady.get(cid)
        steady = np.ones((h, w), bool) if st_ is None else np.asarray(st_) >= STEADY_MIN
        base = (has & okc & steady & ~tall & ~cov_n & ~cov_s & ~near & ~body & ~rig & ~fly & ~past & ~front & (r <= self.R)
                & (hs - self.floor_h > FLOOR_CLEAR_M) & (hs - self.floor_h < HEIGHT_MAX_M) & (D <= NEAR_MAX_M))
        table = base & ~over & (np.abs(hs) < TABLE_TOL_M)
        keep = base & ~table
        if self.wires is not None:
            keep[keep] = ~self.wires.near(P[keep.ravel()])
        st = dict(depth_px=int(has.sum()), covered_px=int((has & (cov_n | cov_s | near)).sum()),
                  robot_or_person_px=int((has & ~okc).sum()), camera_body_px=int((has & body).sum()), rig_px=int((has & rig & ~body).sum()),
                  flying_px=int((has & fly).sum()), seen_past_px=int((has & past).sum()),
                  in_front_px=int((has & front).sum()), unsteady_px=int((has & ~steady).sum()), tall_over_table_px=int((has & tall).sum()), kept_px=int(keep.sum()), table_px=int(table.sum()), clutter_px=int((keep & over).sum()))
        self.debug[cid] = dict(has=has, ff=has, okc=okc, cov_n=cov_n, cov_s=cov_s, near=near, body=body, rig=rig, fly=fly,
                               past=past, front=front, steady=steady, tall=tall, r=r <= self.R, floor=hs - self.floor_h > FLOOR_CLEAR_M, over=over, keep=keep, table=table)
        return dict(view=view, D=D, P=P.reshape(h, w, 3), keep=keep, table=table, hs=hs, stats=st)

    def _bench(self, cls_, cams):
        """Keep only the bench's pixels: within TRIPOD_R_M of a camera, or within TABLE_MARGIN_M of the table (the
        support's cells and the support_extension's), both across the support's plane. Farther things (a
        door, a box on the floor across the room) seen from two low viewpoints are flakes from anywhere else; the
        backdrop paints them as it did."""
        sp = self.sp
        def uv(X):
            return np.stack([(X - sp.o) @ sp.u, (X - sp.o) @ sp.v], -1)
        I, J = np.nonzero(sp.observed | sp.completed)
        Q = (np.stack([I, J], 1) + sp.ij0 + 0.5) * sp.cell
        if getattr(self, "_ext_cells", None) is not None:
            cells, elo = self._ext_cells
            I, J = np.nonzero(cells)
            Q = np.vstack([Q, (np.stack([I, J], 1) + elo + 0.5) * sp.cell])
        lo = Q.min(0) - TABLE_MARGIN_M - ZONE_CELL_M
        ij = np.floor((Q - lo) / ZONE_CELL_M).astype(int)
        grid = np.zeros(tuple(ij.max(0) + 1 + int(np.ceil(TABLE_MARGIN_M / ZONE_CELL_M)) + 2), bool)
        grid[ij[:, 0], ij[:, 1]] = True
        r = int(np.ceil(TABLE_MARGIN_M / ZONE_CELL_M))
        yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
        grid = ndimage.binary_dilation(grid, structure=(yy ** 2 + xx ** 2) <= r * r)
        self._zone = (grid, lo, [T_inv_pos(T) for T, _ in cams.values()])
        st = {}
        for cid, c in cls_.items():
            h, w = c["keep"].shape
            inz = self._in_zone(c["P"].reshape(-1, 3))
            inz = inz.reshape(h, w)
            st[cid] = int((c["keep"] & ~inz).sum())
            c["keep"] = c["keep"] & inz
            c["stats"]["off_bench_px"] = st[cid]
            c["stats"]["kept_px"] = int(c["keep"].sum())
            self.debug[cid]["keep"] = c["keep"]
        self.info["bench"] = dict(tripod_r_m=TRIPOD_R_M, table_margin_m=TABLE_MARGIN_M, off_bench_px=st)

    def _in_zone(self, P):
        """(n,) bool: base points P (n, 3) on the bench (see _bench)."""
        sp = self.sp
        grid, lo, camC = self._zone
        def uv(X):
            return np.stack([(X - sp.o) @ sp.u, (X - sp.o) @ sp.v], -1)
        U = uv(P)
        g = np.floor((U - lo) / ZONE_CELL_M).astype(int)
        ok = (g[:, 0] >= 0) & (g[:, 1] >= 0) & (g[:, 0] < grid.shape[0]) & (g[:, 1] < grid.shape[1])
        inz = np.zeros(len(U), bool)
        inz[ok] = grid[g[ok, 0], g[ok, 1]]
        for C in camC:
            inz |= np.linalg.norm(U - uv(C), axis=1) <= TRIPOD_R_M
        return inz

    # -------------------------------------------------------------------------------------------- the meshes
    def _mesh(self, cid, c):
        V, F = masked_grid_mesh(c["view"], c["D"], c["keep"])
        V, F, used = compact(V, F)
        return V, F

    def _splats(self, c, rest):
        """Pixel-footprint quads (V, F, n) for the `rest` pixels (kept, but no face draws them), in 8-connected pieces of
        SPLAT_MIN_PX or more."""
        lab, nl = ndimage.label(rest, np.ones((3, 3), bool))
        if not nl:
            return np.zeros((0, 3)), np.zeros((0, 3), np.int64), 0
        sz = np.bincount(lab.ravel())
        sz[0] = 0
        vv, uu = np.nonzero(sz[lab] >= SPLAT_MIN_PX)
        if not len(vv):
            return np.zeros((0, 3)), np.zeros((0, 3), np.int64), 0
        d = c["D"][vv, uu].astype(float)
        w = c["D"].shape[1] + 1
        # the four corners (top-left, top-right, bottom-right, bottom-left) as indices into the (h+1, w+1) corner grid;
        # neighbouring footprints share a corner when their depths fall in the same JUMP_REL-wide (log) bin
        ci = np.stack([vv * w + uu, vv * w + uu + 1, (vv + 1) * w + uu + 1, (vv + 1) * w + uu], 1).ravel()
        dbin = np.floor(np.log(np.maximum(d, 1e-3)) / np.log1p(JUMP_REL)).astype(np.int64)
        key = ci * 4096 + np.repeat(dbin - dbin.min(), 4)
        uk, inv = np.unique(key, return_inverse=True)
        dd = np.bincount(inv, np.repeat(d, 4)) / np.bincount(inv)
        cidx = ((uk // 4096)).astype(np.int64)
        V = c["view"].backproject((cidx % w) - 0.5, (cidx // w) - 0.5, dd)
        q = inv.reshape(-1, 4)
        F = np.concatenate([np.stack([q[:, 0], q[:, 3], q[:, 1]], 1), np.stack([q[:, 1], q[:, 3], q[:, 2]], 1)])
        return V, F, len(vv)

    def _dedupe(self, meshes, cls_):
        """Drop a camera's face where another camera sees the same surface better (|cos| f / z)."""
        out = {}
        for cid, (V, F) in meshes.items():
            if not len(F):
                out[cid] = (V, F)
                continue
            X = V[F].mean(1)
            fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
            fn /= np.maximum(np.linalg.norm(fn, axis=1, keepdims=True), 1e-15)

            def score(view, X=X, fn=fn):
                ray = X - view.C
                z = np.linalg.norm(ray, axis=1)
                return np.abs((ray / z[:, None] * fn).sum(1)) * float(view.K[0, 0]) / z
            own = score(cls_[cid]["view"])
            drop = np.zeros(len(F), bool)
            for oc, c in cls_.items():
                if oc == cid:
                    continue
                view, D, keep = c["view"], c["D"], c["keep"]
                uv, z = view.project(X)
                ui, vi = np.round(uv[:, 0]).astype(int), np.round(uv[:, 1]).astype(int)
                h, w = D.shape
                ins = (z > 0.05) & (ui >= 0) & (ui < w) & (vi >= 0) & (vi < h)
                same = np.zeros(len(F), bool)
                dz = D[vi[ins], ui[ins]]
                same[ins] = keep[vi[ins], ui[ins]] & (dz > 0) & (np.abs(dz - z[ins]) < SAME_SURF_M + SAME_SURF_REL * z[ins])
                other = score(view)
                drop |= same & ((other > own) | ((other == own) & (oc < cid)))
            Vk, Fk, _ = compact(V, F[~drop]) if (~drop).any() else (V[:0], F[:0], None)
            out[cid] = (Vk, Fk)
            self.info.setdefault("dedupe_faces_dropped", {})[cid] = int(drop.sum())
        return out

    # -------------------------------------------------------------------------------------------- table extension
    def _extension(self, cls_):
        """Cells of the support's grid past its kept region whose depth lies on its plane: (V, F) or None."""
        sp = self.sp
        self._ext_cells = None
        pts = [c["P"][c["table"]] for c in cls_.values() if c["table"].any()]
        if not pts:
            return None, dict(cells=0, note="no depth on the support's plane past its cells")
        P = np.vstack(pts)
        ij = np.floor(np.stack([(P - sp.o) @ sp.u, (P - sp.o) @ sp.v], 1) / sp.cell).astype(int)
        lo = np.minimum(ij.min(0), sp.ij0) - 2
        hi = np.maximum(ij.max(0) + 1, sp.ij0 + np.array(sp.shape)) + 2
        shape = tuple(hi - lo)
        cnt = np.zeros(shape, int)
        np.add.at(cnt, (ij[:, 0] - lo[0], ij[:, 1] - lo[1]), 1)
        reg = np.zeros(shape, bool)
        s0 = sp.ij0 - lo
        reg[s0[0]:s0[0] + sp.shape[0], s0[1]:s0[1] + sp.shape[1]] = sp.observed | sp.completed
        ext = (cnt >= EXT_MIN_PTS) & ~reg
        ext = ndimage.binary_opening(ext)
        ext = ndimage.binary_closing(ext | reg, iterations=2) & ~reg
        lab, nl = ndimage.label(ext)
        touch = ndimage.binary_dilation(reg, iterations=2)
        keepl = [k for k in range(1, nl + 1) if (touch & (lab == k)).any()]
        ext = np.isin(lab, keepl)
        if ext.sum() < 20:
            return None, dict(cells=int(ext.sum()), note="too few cells past the support's region")
        ring = ndimage.binary_dilation(ext) & reg
        cells = ext | ring
        I, J = np.nonzero(cells)
        vid = -np.ones((shape[0] + 1, shape[1] + 1), np.int64)
        corners = np.unique(np.concatenate([np.stack([I + a, J + b], 1) for a in (0, 1) for b in (0, 1)]), axis=0)
        vid[corners[:, 0], corners[:, 1]] = np.arange(len(corners))
        uu = (corners[:, 0] + lo[0]) * sp.cell
        vv = (corners[:, 1] + lo[1]) * sp.cell
        V = sp.o - EXT_DROP_M * sp.n + uu[:, None] * sp.u + vv[:, None] * sp.v
        a, b, c, d = vid[I, J], vid[I + 1, J], vid[I + 1, J + 1], vid[I, J + 1]
        F = np.concatenate([np.stack([a, b, c], 1), np.stack([a, c, d], 1)])
        F = orient(V, F, np.tile(sp.n, (len(V), 1)))
        area = float(ext.sum() * sp.cell ** 2)
        self._ext_cells = (cells, lo)
        return (V, F), dict(cells=int(ext.sum()), area_m2=round(area, 3), overlap_cells_under_support=int(ring.sum()))

    def _under_outside(self, things):
        """Where nobody saw the table's end, it goes on under the things outside the box too: the table past the box and what the
        file says of its edge change, the scan's own part stays as it is."""
        tab = self.table[2] if len(self.table) > 2 else None
        was = tab and tab.now
        new = was and tab.under({self._outside_name(k): t["geo"][0] for k, t in enumerate(things)})
        if new is not was:
            past = tableoutline.parts(new)[1]
            self.table = (self.table[0], past, tab)
            next(p for p in self.drawn if p["name"] == "support")["meta"]["outline"] = new.outline

    def _told_extension(self, info):
        """The drawn table past the box (V, F, cls), lowered as the cells' own is, with its area in info; None without one."""
        past = self.table[1]
        if past is None:
            info["note"] = "the drawn table ends at the workspace box"
            return None
        V, F, cls = past
        info["area_m2"] = round(float(np.linalg.norm(np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]), axis=1).sum() / 2), 3)
        return V - EXT_DROP_M * self.sp.n, F, cls

    # -------------------------------------------------------------------------------------------- visibility
    def _outline(self, img, box, pts):
        """SAM's outline of one small thing, from an enlarged crop (sharp.segment): (mask, score)."""
        if self.segmenter is not None and self._sam is None:
            return self.segmenter(img, box, pts)
        from . import sharp
        with self._seg_lock:
            if self._sam is None:
                from .sam import Sam
                self._sam = Sam()
            m, q = sharp.segment(self._sam, img, [(box, pts, [1] * len(pts))], whole=True)
        return m[0], float(q[0])

    def _outside(self, cls_):
        """The things standing on the table past the workspace box that a fitted shape explains (outside.py):
        [dict(cid, s, geo, ev)]. Their depth is taken out of the surroundings of every camera."""
        sp, out, tried = self.sp, [], []
        oth = [np.asarray(p["V"], float) for p in self.scan if p["name"] != "support" and len(p["V"])]
        X = np.vstack(oth) if oth else np.zeros((0, 3))
        flat = lambda P: (np.stack([(P - sp.o) @ sp.u, (P - sp.o) @ sp.v], 1), P @ sp.n + sp.d)
        for cid, c in cls_.items():
            for k in outside.clusters(c, self.debug[cid]["over"]):
                ev = dict(camera=cid, **k["ev"])
                tried.append(ev)
                s, why = None, k["why"]
                if why is None:
                    s, e = outside.shape_of(c, k["mask"], self.mp[cid], sp, self._outline)
                    ev.update(e)
                    why = e.get("why")
                if s is not None:
                    if len(X) and (outside.distance(s["kind"], s["x"], *flat(X)) < -OUTSIDE_CLEAR_M).any():
                        s, why = None, "stands in a part of the scan"
                    elif any(outside.distance(t["s"]["kind"], t["s"]["x"], s["x"][None, :2], np.zeros(1))[0] < 0 for t in out):
                        s, why = None, "another camera's part already"
                ev["why"] = why or "taken"
                if s is not None:
                    out.append(dict(cid=cid, s=s, mask=k["mask"], ev=ev,
                                    geo=outside.surface(s["kind"], s["x"], sp, s["inner"], s["floor"])))
        for t in out:
            for cid, c in cls_.items():
                i = np.flatnonzero(c["keep"].ravel())
                P = c["P"].reshape(-1, 3)[i]
                gone = outside.distance(t["s"]["kind"], t["s"]["x"], *flat(P)) < NEAR_SCAN_M
                if cid == t["cid"]:                   # and what its picture shows inside the outline (its edge's pixels)
                    pm = self.mp[cid]
                    uv, _ = pm["view"].project(P)
                    q = np.clip(np.round(uv).astype(int), 0, [pm["w"] - 1, pm["h"] - 1])
                    gone |= grow(t["s"]["mask"], RIG_MASK_GROW_PX)[q[:, 1], q[:, 0]] | t["mask"].ravel()[i]
                c["keep"].ravel()[i[gone]] = False
                c["stats"]["outside_px"] = c["stats"].get("outside_px", 0) + int(gone.sum())
        self.info["outside"] = tried
        for e in tried:
            self.log(f"  outside the box, {e['camera']} at {e['centre_m']}, {e['depth_px']} px, {1000 * e['height_m']:.0f} mm high: {e['why']}")
        return out

    def _outside_name(self, k):
        """The name of the k-th thing outside the box: its numbers go on after the scan's."""
        return f"object_{1 + k + max([int(p['name'][7:]) for p in self.scan if p['name'].startswith('object_') and p['name'][7:].isdigit()], default=-1)}"

    def _outside_part(self, t, zbs):
        """The part of one thing outside the box (outside.surface), painted from its own camera's picture inside SAM's
        outline: those texels and vertices are measured, the rest (its back, what a cable hides) assumed."""
        s, cid, (V, N, UV, F, X, XN, rows), pm = t["s"], t["cid"], t["geo"], self.mp[t["cid"]]
        own = dict(pm, ok=pm["ok"] & erode(s["mask"], 1))

        def look(P, Pn, m):
            sc, col = self._sample(P, m, zbs[cid], tol=0.0)
            return (sc > 0) & (((pm["view"].C - P) * Pn).sum(1) > 0), col
        seen, col = look(X.reshape(-1, 3), XN.reshape(-1, 3), own)
        seen, col = seen.reshape(X.shape[:2]), col.reshape(X.shape)
        tex, cls_tex = outside.paint(rows, seen, col)
        met = look(V, N, pm)[0]
        name = self._outside_name(self._n_outside)
        self._n_outside += 1
        word = "cylinder" if s["kind"] == "round" else "box"
        return dict(name=name, label=f"{name.replace('_', ' ')} ({word}, fitted, outside the workspace box, seen by the {cid} camera)",
                    V=V, N=N, UV=UV, F=F, cls=np.where(met, 0, 1).astype(np.uint8), tex=tex, cls_tex=cls_tex, optional=False,
                    unlit=True, texel_completed_share=1.0 - float(seen.mean()),
                    meta=dict(kind="object", stands_on="support", accepted=True, outside_workspace=True, camera=cid, shape=word,
                              hollow=s["inner"] is not None, fit=t["ev"], seen_texel_share=round(float(seen.mean()), 3)))

    def _zbuf(self, meshes, K, T, w, h):
        V, F = join(meshes)
        if not len(F):
            return torch.zeros(h, w, device=DEV)
        return raster.render(V, F, T, K, w, h)[0][0]

    def _sample(self, X, pm, zb, tol=0.01, edge_px=0):
        """Score (n,) and colour (n, 3) numpy of base points X (n, 3) in one plate: visible (the z-buffer agrees), on a
        valid pixel, not within edge_px of a step in the z-buffer; the score is how central the pixel is."""
        uv, z = pm["view"].project(X)
        w, h = pm["w"], pm["h"]
        ins = (z > 0.05) & (uv[:, 0] >= 0) & (uv[:, 0] <= w - 1) & (uv[:, 1] >= 0) & (uv[:, 1] <= h - 1)
        ui = np.clip(np.round(uv[:, 0]).astype(int), 0, w - 1)
        vi = np.clip(np.round(uv[:, 1]).astype(int), 0, h - 1)
        zz = zb[vi, ui]
        ok = ins & pm["ok"][vi, ui] & (z <= pm["upto"][vi, ui]) & (zz > 0) & (np.abs(z - zz) < tol + 0.01 * z)
        if edge_px:
            ok &= ~near_step(zb, edge_px)[vi, ui]
        cen = 1 - np.maximum(np.abs(uv[:, 0] / (w - 1) * 2 - 1), np.abs(uv[:, 1] / (h - 1) * 2 - 1))
        sc = np.where(ok, 0.05 + np.clip(cen, 0, None), 0.0)
        g = torch.as_tensor(np.stack([(uv[:, 0] + 0.5) / w * 2 - 1, (uv[:, 1] + 0.5) / h * 2 - 1], -1),
                            device=DEV).float()[None, None]
        img = torch.as_tensor(pm["img"], device=DEV).permute(2, 0, 1)[None]
        col = Fn.grid_sample(img, g, mode="bilinear", align_corners=False)[0, :, 0].T.cpu().numpy()
        return sc, col

    def _on_ext_cells(self, a, b):
        """Which places (a, b) along the support's u and v lie on the cells measured as table past the box."""
        on = np.zeros(a.shape, bool)
        if self._ext_cells is not None:
            cells, lo = self._ext_cells
            i, j = np.floor(a / self.sp.cell).astype(int) - lo[0], np.floor(b / self.sp.cell).astype(int) - lo[1]
            ins = (i >= 0) & (i < cells.shape[0]) & (j >= 0) & (j < cells.shape[1])
            on[ins] = cells[i[ins], j[ins]]
        return on

    def _wta(self, X, zbs, exclude=(), edge_px=0, bare=None):
        """The best camera's colour of the points X and which were seen; bare (n,) bool: points a camera sees only where its
        own depth lies on them (TABLE_TOL_M)."""
        best = np.zeros(len(X))
        col = np.zeros((len(X), 3))
        for cid, pm in sorted(self.mp.items()):
            if cid in exclude:
                continue
            sc, c = self._sample(X, pm, zbs[cid], edge_px=edge_px)
            if bare is not None and bare.any():
                own = {cid: self.depth_views[cid]} if cid in self.depth_views else {}
                sc[np.flatnonzero(bare)[~support_flat(X[bare], own, self.sp.n, self.sp.d, TABLE_TOL_M)]] = 0
            b = sc > best
            best[b] = sc[b]
            col[b] = c[b]
        return col, best > 0

    # -------------------------------------------------------------------------------------------- the parts
    def _carve_faces(self, V, F):
        """Drop faces a fixed camera sees past (its measured depth beyond the face's centre, an edge's midpoint or a corner), or that
        stand in front of an object or obstacle the scan draws, as a fixed camera's plate sees it: in those views the
        camera saw the object, so nothing stood between them. Returns ((V, F), dropped faces)."""
        F = np.asarray(F)
        if not len(F):
            return (V, F), 0
        V = np.asarray(V, float)
        S = ([V[F].mean(1)] + [(V[F[:, a]] + V[F[:, b]]) / 2 for a, b in ((0, 1), (1, 2), (2, 0))]
             + [V[F[:, a]] for a in range(3)])
        bad = np.zeros(len(F), bool)
        for view, D in self.depth_views.values():
            for P in S:
                bad |= seen_past(P, view, D)
        objs = [p for p in self.scan if p["meta"].get("kind") in ("object", "obstacle")]
        if objs:
            Vo, Fo = join([(p["V"], np.asarray(p["F"])) for p in objs])
            for pm in self.mp.values():
                Do = raster.render(Vo, Fo, pm["T"], pm["K"], pm["w"], pm["h"])[0][0].cpu().numpy()
                Dm = ndimage.maximum_filter(Do, size=2 * CARVE_PX + 1)
                for P in S:
                    uv, z = pm["view"].project(P)
                    ui, vi = np.round(uv[:, 0]).astype(int), np.round(uv[:, 1]).astype(int)
                    ins = (z > 0.05) & (ui >= 0) & (ui < pm["w"]) & (vi >= 0) & (vi < pm["h"])
                    d = np.zeros(len(P))
                    d[ins] = Dm[vi[ins], ui[ins]]
                    bad |= (d > 0) & (z < d - COVER_M)
        keep = ~bad
        return (V, F[keep]), int(bad.sum())

    def parts(self):
        cids = sorted(c for c in self.plates if c in self.depth_views)
        self.info["cameras"] = cids
        if not cids:
            self.info["note"] = "no fixed camera with a median depth and a plate"
            return []
        self.mp = {cid: self._plate(cid) for cid in sorted(self.plates)}
        self.info["person_px"] = {cid: pm["person_px"] for cid, pm in self.mp.items()}
        # camera bodies: every plate's camera (its colour pose is calibrated)
        cams, cam_info = {}, {}
        for cid in sorted(self.plates):
            cx, ev = self.camera_offset(cid)
            cams[cid] = (self.mp[cid]["T"], cx)
            cam_info[cid] = ev
        self.info["camera_bodies"] = cam_info
        rigs = self._fit_tripods(cams)
        self.info["tripods"] = {cid: r["ev"] for cid, r in rigs.items()}
        cls_ = {cid: self._classify(cid, cams, rigs) for cid in cids}
        ext, ext_info = self._extension(cls_)
        self.info["support_extension"] = ext_info
        self._bench(cls_, cams)
        old = [(c, c["keep"].copy(), dict(c["stats"])) for c in cls_.values()]
        things = optional("outside", lambda: self._outside(cls_), lambda: [c.update(keep=k, stats=s) for c, k, s in old], self.warn) or []
        self.info["pixels"] = {cid: c["stats"] for cid, c in cls_.items()}
        made = {cid: self._mesh(cid, c) for cid, c in cls_.items()}
        meshes = self._dedupe(made, cls_)
        raw = {cid: len(m[1]) for cid, m in meshes.items()}
        meshes = {cid: decimate(*drop_small(*m), FACE_BUDGET) for cid, m in meshes.items()}
        meshes = {cid: drop_small(*m, min_faces=8) for cid, m in meshes.items()}
        # what a quad mesh cannot hold (a tripod leg one or two depth pixels wide): one footprint quad per pixel
        splat_px = {}
        for cid, c in cls_.items():
            V, F = meshes[cid]
            drawn = (raster.render(V, F, c["view"].T, c["view"].K, c["view"].w, c["view"].h)[0][0].cpu().numpy() > 0
                     if len(F) else np.zeros(c["D"].shape, bool))
            Vs, Fs, n = self._splats(c, c["keep"] & ~drawn)
            splat_px[cid] = n
            if n:
                meshes[cid] = join([meshes[cid], (Vs, Fs)])
        # decimation moves vertices and can join across a depth step: carve the finished faces once more, against every
        # fixed camera's measured depth (its own included) and against the objects as each fixed camera sees them
        carved = {}
        for cid in cls_:
            meshes[cid], carved[cid] = self._carve_faces(*meshes[cid])
        self.info["carved_faces"] = carved
        conf = {}
        for cid in cls_:
            V, F, conf[cid] = drop_confetti(*meshes[cid])
            meshes[cid] = (V, F) if self.wires is None else self._drop_scraps(V, F)
        self.info["splat_pixels"] = splat_px
        self.info["confetti_faces_dropped"] = conf
        rig_meshes = {cid: self._rig_mesh(cid, cams, rigs, tp.SEG_MESH) for cid in cams}
        meshes, self.info["floating"] = self._drop_floating(meshes, rig_meshes, ext)
        if self.table is not None:
            if things:
                optional("the table under what stands outside", lambda: self._under_outside(things), lambda: None, self.warn)
            ext = self._told_extension(ext_info)
        # every mesh that may stand in front of a texel
        cam_meshes = {}
        for cid, (T, cx) in cams.items():
            Vc, Nc, UVc, Fc = camera_mesh(cx)
            cam_meshes[cid] = (to_base(T, Vc), Nc @ T[:3, :3], UVc, Fc)
        allm = ([(p["V"], np.asarray(p["F"])) for p in self.drawn] + [(t["geo"][0], t["geo"][3]) for t in things] + list(rig_meshes.values())
                + [m for m in meshes.values() if len(m[1])] + ([ext[:2]] if ext is not None else []))
        zbs = {cid: self._zbuf(allm, pm["K"], pm["T"], pm["w"], pm["h"]).cpu().numpy() for cid, pm in self.mp.items()}
        out = []
        looks = {cid: self._camera_look(cid, cams[cid][1], zbs) for cid in cam_meshes}
        for cid, (Vb, Nb, UVc, Fc) in cam_meshes.items():
            # an unseen texel takes its face's (front, back, side) colour as this body shows it, else as the other
            # bodies show it (the same model: a dark front, a light housing)
            fallback = [lk for c2, lk in sorted(looks.items()) if c2 != cid]
            body = self._camera_part(cid, cams[cid][1], Vb, Nb, UVc, Fc, looks[cid], fallback, cam_info[cid])
            out.append(self._rig_part(cid, body, looks[cid][2], rigs.get(cid), zbs))
        for cid in cids:
            V, F = meshes[cid]
            if len(F) < 8:
                continue
            out.append(self._surroundings_part(cid, V, F, cls_[cid], raw[cid]))
        if ext is not None:
            out.append(self._extension_part(ext, zbs, ext_info))
        out += [self._outside_part(t, zbs) for t in things]
        tris = {p["name"]: len(p["F"]) for p in out}
        self.info["triangles"] = tris
        self.log(f"  surroundings: {tris} (people: {self.people.why})")
        if self._sam is not None:
            self._sam = self.segmenter = None
            if torch.cuda.is_available():
                torch.cuda.empty_cache()
        return out

    def _drop_scraps(self, V, F):
        """(V, F) without the torn pieces (see pieces) the depth cameras made of the wires, which stand there as tubes."""
        lab, keep = pieces(V, F), np.ones(len(F), bool)
        for k in np.unique(lab):
            X = V[np.unique(F[lab == k])]
            if np.linalg.norm(np.ptp(X, 0)) < FLOAT_KEEP_M and self.wires.near(X, SCRAP_M).mean() > 0.5:
                keep[lab == k] = False
        return (V, F) if keep.all() else compact(V, F[keep])[:2]

    def _drop_floating(self, meshes, rigs, ext):
        """Drop the pieces (see pieces) of the finished surroundings that rest on nothing: a piece is grounded when it
        comes within TOUCH_M of the table (the support, the support_extension), the floor (FLOOR_CLEAR_M + TOUCH_M above
        it), a rig, or the backdrop (BACKDROP_TOUCH_M inside its radius or under its top), or of a grounded piece (any
        camera's). A floating piece is kept only when it is at least FLOAT_KEEP_M across (a large surface whose support
        no camera sees). Returns (meshes, info)."""
        sp = self.sp
        sup = [surface_samples(p["V"], np.asarray(p["F"]), 0.01) for p in self.scan if p["name"] == "support"]
        if ext is not None:
            sup.append(surface_samples(np.asarray(ext[0], float), np.asarray(ext[1]), 0.01))
        table_t = cKDTree(np.vstack(sup)) if sup else None
        rs = [surface_samples(np.asarray(V, float), np.asarray(F), 0.005) for V, F in rigs.values() if len(F)]
        rig_t = cKDTree(np.vstack(rs)) if rs else None

        def near(t, X):
            return t is not None and bool(np.isfinite(t.query(X, distance_upper_bound=TOUCH_M)[0]).any())
        recs = []
        for cid, (V, F) in sorted(meshes.items()):
            if not len(F):
                continue
            lab = pieces(V, F)
            for k in np.unique(lab):
                f = lab == k
                X = V[np.unique(F[f])]
                h = X @ sp.n + sp.d
                Q = X - self.centre
                rad = np.linalg.norm(Q - (Q @ sp.n)[:, None] * sp.n, axis=1)
                touch = dict(table=near(table_t, X), floor=bool((h - self.floor_h < FLOOR_CLEAR_M + TOUCH_M).any()),
                             rig=near(rig_t, X),
                             backdrop=bool((rad >= self.R - BACKDROP_TOUCH_M).any()
                                           or (h - self.floor_h >= HEIGHT_MAX_M - BACKDROP_TOUCH_M).any()))
                recs.append(dict(cid=cid, f=f, X=X, touch=[k_ for k_, v in touch.items() if v],
                                 diag=float(np.linalg.norm(X.max(0) - X.min(0)))))
        n = len(recs)
        parent = list(range(n))

        def find(i):
            while parent[i] != i:
                parent[i] = parent[parent[i]]
                i = parent[i]
            return i
        trees = [cKDTree(r["X"]) for r in recs]
        for i in range(n):
            for j in range(i + 1, n):
                if find(i) != find(j) and np.isfinite(trees[i].query(recs[j]["X"], distance_upper_bound=TOUCH_M)[0]).any():
                    parent[find(i)] = find(j)
        grounded = {find(i) for i, r in enumerate(recs) if r["touch"]}
        keep_f = {cid: np.zeros(len(F), bool) for cid, (V, F) in meshes.items()}
        info = []
        for i, r in enumerate(recs):
            g = find(i) in grounded
            kept = g or r["diag"] >= FLOAT_KEEP_M
            if kept:
                keep_f[r["cid"]] |= r["f"]
            info.append(dict(camera=r["cid"], faces=int(r["f"].sum()), across_m=round(r["diag"], 3),
                             centre_m=[round(float(v), 3) for v in r["X"].mean(0)], touches=r["touch"],
                             grounded=g, kept=kept))
        out = {}
        for cid, (V, F) in meshes.items():
            out[cid] = compact(V, F[keep_f[cid]])[:2] if keep_f[cid].any() else (V[:0], F[:0])
        dropped = sum(1 for r in info if not r["kept"])
        self.log(f"  surroundings: {dropped} floating pieces dropped of {len(info)}")
        return out, info

    def _rig_part(self, cid, body, on, rig, zbs):
        """rig_<cid>: the body (its _camera_part) and its fitted tripod in one mesh and one atlas: the body's texture
        on the left, a strip per tube on the right (tripod.colour_strips). Without a fitted tripod, the body alone."""
        meta = dict(kind="rig", camera=cid)
        bm = {k: v for k, v in body["meta"].items() if k not in ("kind", "camera")}
        meta["body"] = bm
        ev = rig["ev"] if rig is not None else dict(why="not fitted")
        label = f"the {cid} Femto Bolt (its calibrated pose, Orbbec's drawing)"
        if rig is None or rig["model"] is None:
            meta["tripod"] = None
            meta["tripod_why"] = ev.get("why")
            meta["tripod_evidence"] = ev
            return dict(body, name=f"rig_{cid}", label=label + "; no tripod: too little evidence", meta=meta)
        model, x = rig["model"], rig["x"]
        Vt, Nt, Ft, St, strips = tp.tripod_part_geometry(model, x)
        bh, bw = body["tex"].shape[:2]
        x0 = bw + 2
        W, Hs = tp.pack_strips(strips, x0, gap=2)
        H = max(bh, Hs)
        views = [dict(pm=self.mp[v], zb=zbs[v], mask=m) for v, m in sorted(rig["masks"].items())]
        rgb, seen = tp.colour_strips(strips, views, H, W, x0)
        tex = np.zeros((H, W, 3), np.float32)
        cls_tex = np.full((H, W), 255, np.uint8)
        used = np.zeros((H, W), bool)
        tex[:bh, :bw] = body["tex"].astype(np.float32) / 255.0
        cls_tex[:bh, :bw] = body["cls_tex"]
        used[:bh, :bw] = True
        tex[:, x0:] = rgb
        cls_tex[:, x0:] = np.where(seen, 0, 255)
        for s_ in strips:
            used[s_["y"]:s_["y"] + s_["rows"], s_["x"]:s_["x"] + s_["cols"]] = True
        # texels no face samples (the gaps, below the shorter strips) copy their nearest used one: bilinear sampling at a
        # strip's edge reads them
        idx = ndimage.distance_transform_edt(~used, return_distances=False, return_indices=True)
        tex, cls_tex = tex[idx[0], idx[1]], cls_tex[idx[0], idx[1]]
        UVb = body["UV"] * [bw / W, 1.0]
        UVb[:, 1] = 1 - (1 - body["UV"][:, 1]) * bh / H
        k = St[:, 0].astype(int)
        sx = np.array([s_["x"] for s_ in strips])[k]
        sy = np.array([s_["y"] for s_ in strips])[k]
        cols = np.array([s_["cols"] for s_ in strips])[k]
        rows = np.array([s_["rows"] for s_ in strips])[k]
        UVt = np.stack([(sx + St[:, 1] * cols) / W, 1 - (sy + np.clip(St[:, 2] * rows, 0.5, rows - 0.5)) / H], 1)
        P = rig["points"]
        dt = cKDTree(P).query(Vt)[0] if P is not None and len(P) else np.full(len(Vt), np.inf)
        V = np.vstack([body["V"], Vt])
        N = np.vstack([body["N"], Nt])
        F = np.vstack([body["F"], Ft + len(body["V"])])
        cls = np.concatenate([body["cls"], np.where(dt < 0.008, 0, 1).astype(np.uint8)])
        body_seen = int((body["cls_tex"] == 0).sum())
        strip_n = int(sum(s_["rows"] * s_["cols"] for s_ in strips))
        share = 1.0 - (body_seen + int(seen.sum())) / max(int(on.sum()) + strip_n, 1)
        t = {kk: v for kk, v in ev.items() if kk not in ("views",)}
        meta["tripod"] = dict(t, model="a hub under the body's mount (Orbbec's drawing: the 1/4-20 hole "
                                       f"{tp.MOUNT_FROM_FRONT_M * 1000:.1f} mm behind the front face), a centre column, "
                                       "three tapered legs to feet on the table's (or floor's) plane, spreader bars; "
                                       "fitted to SAM 2.1 silhouettes, steady depth points and the plane",
                              views=ev["views"], triangles=int(len(Ft)),
                              seen_texel_share=round(float(seen.sum()) / max(strip_n, 1), 3),
                              colour="sampled from the plates along the fitted tubes inside the view's mask; texels "
                                     "no view sees filled from their strip (completed)")
        return dict(name=f"rig_{cid}", label=label + " on its tripod (fitted to the other cameras' views)",
                    V=V, N=N / np.linalg.norm(N, axis=1, keepdims=True), UV=np.clip(np.vstack([UVb, UVt]), 0, 1), F=F,
                    cls=cls, tex=(np.clip(tex, 0, 1) * 255 + 0.5).astype(np.uint8), cls_tex=cls_tex, optional=False,
                    unlit=True, texel_completed_share=share, meta=meta)

    def _camera_look(self, cid, cx, zbs):
        """The body's texels as the other plates see them: colour (th, tw, 3), seen (th, tw), on-surface (th, tw)."""
        tw, th = CAMERA_TEX
        Xc, on = camera_texel_points(cx, tw, th)
        X = to_base(self.mp[cid]["T"], Xc.reshape(-1, 3))
        col, seen = self._wta(X, zbs, exclude=(cid,), edge_px=CAMERA_EDGE_PX)
        seen = seen.reshape(th, tw) & on
        if seen.sum() < 20:
            seen[:] = False
        return col.reshape(th, tw, 3), seen, on

    def _camera_part(self, cid, cx, V, N, UV, F, look, fallback, ev):
        col, seen, on = look
        th = col.shape[0]
        region = np.repeat((np.arange(th) * 3 // th)[:, None], col.shape[1], 1)   # rows: 0 front, 1 back, 2 side
        tex = col.copy()
        for k in range(3):
            med = None
            for c2, s2, _ in [look] + list(fallback):
                m = s2 & (region == k)
                if m.sum() >= 10:
                    med = np.median(c2[m], 0)
                    break
            if med is None:
                for c2, s2, _ in [look] + list(fallback):
                    if s2.sum() >= 10:
                        med = np.median(c2[s2], 0)
                        break
            if med is None:
                med = np.asarray(CAMERA_BODY, float) / 255.0
            m = ~seen & (region == k)
            tex[m] = med
        tex = (np.clip(tex, 0, 1) * 255 + 0.5).astype(np.uint8)
        share_seen = float(seen[on].mean())
        meta = dict(kind="camera", camera=cid, model="Orbbec Femto Bolt", size_m=[CAMERA_L, CAMERA_H, CAMERA_D],
                    source=CAMERA_SOURCE, pose="the calibrated colour pose (T_base_colour) of this camera",
                    front_face=f"{CAMERA_FRONT_M * 1000:.0f} mm ahead of the colour optical centre (assumed)",
                    lens=ev["chosen"], lens_evidence=ev["evidence"], body_centre_x_m=ev["body_centre_x_m"],
                    seen_texel_share=round(share_seen, 3),
                    colour="from the other cameras' plates where they see it; the rest (marked completed) per face (front, back, "
                           "side) the median of what is seen of that face on this body, else on the other bodies, else dark grey")
        cls_tex = np.where(seen, 0, 255).astype(np.uint8)
        return dict(name=f"camera_{cid}", label=f"the {cid} Femto Bolt (its calibrated pose, Orbbec's drawing)",
                    V=V, N=N / np.linalg.norm(N, axis=1, keepdims=True), UV=UV, F=F,
                    cls=np.full(len(V), 2, np.uint8), tex=tex, cls_tex=cls_tex, optional=False, unlit=True,
                    texel_completed_share=1.0 - share_seen, meta=meta)

    def _surroundings_part(self, cid, V, F, c, raw_faces):
        pm = self.mp[cid]
        stats = c["stats"]
        s = TEX_SCALE
        uv, z = pm["view"].project(V)
        x = s * (uv[:, 0] + 0.5)
        y = s * (uv[:, 1] + 0.5)
        W, H = int(round(pm["w"] * s)), int(round(pm["h"] * s))
        x0, y0 = max(0, int(np.floor(x.min())) - 2), max(0, int(np.floor(y.min())) - 2)
        x1, y1 = min(W, int(np.ceil(x.max())) + 2), min(H, int(np.ceil(y.max())) + 2)
        tw, th = x1 - x0, y1 - y0
        K = pm["K"].copy()
        Kt = np.array([[s * K[0, 0], 0, s * (K[0, 2] + 0.5) - 0.5 - x0], [0, s * K[1, 1], s * (K[1, 2] + 0.5) - 0.5 - y0],
                       [0, 0, 1]])
        zme = raster.render(V, F, pm["T"], Kt, tw, th)[0][0].cpu().numpy()
        cover = zme > 0
        # what this colour camera really sees first: its own measured depth, meshed and rendered into the texture
        Vm, Fm = masked_grid_mesh(c["view"], c["D"], c["D"] > 0)
        zmeas = raster.render(Vm, Fm, pm["T"], Kt, tw, th)[0][0].cpu().numpy()
        import cv2
        img = cv2.resize(pm["img"], (W, H), interpolation=cv2.INTER_AREA)[y0:y1, x0:x1]
        ok, upto = (cv2.resize(m, (W, H), interpolation=cv2.INTER_NEAREST)[y0:y1, x0:x1]
                    for m in (pm["ok"].astype(np.uint8), pm["upto"]))
        ok = (ok > 0) & (zme <= upto)
        seen = (cover & ok & (zmeas > 0) & (np.abs(zme - zmeas) < SEEN_M + SEEN_REL * zme)
                & ~near_step(zmeas, EDGE_TEX_PX))
        t = torch.as_tensor(img, device=DEV).float()
        if seen.any():
            filled = push_pull(t, torch.as_tensor(seen, device=DEV)).cpu().numpy()
            mean = img[seen].mean(0)
        else:
            filled, mean = img, np.asarray(CAMERA_BODY, float) / 255
        tex = np.where(seen[..., None], img, np.where(grow(cover, 2)[..., None], filled, mean[None, None]))
        tex = (np.clip(tex, 0, 1) * 255 + 0.5).astype(np.uint8)
        cls_tex = np.where(seen, 0, 255).astype(np.uint8)
        UV = np.clip(np.stack([(x - x0) / tw, 1 - (y - y0) / th], 1), 0, 1)
        N = vertex_normals_towards(V, F, pm["view"].C)
        F = orient(V, F, N)
        share = 1.0 - float(seen[cover].mean()) if cover.any() else 1.0
        meta = dict(kind="surroundings", camera=cid,
                    source="this camera's median depth (robot-free frames) where the scan draws nothing; colour from its "
                           "plate", faces_before_decimation=int(raw_faces), pixels=stats,
                    splat_pixels=int(self.info.get("splat_pixels", {}).get(cid, 0)),
                    seen_texel_share=round(1 - share, 3))
        return dict(name=f"surroundings_{cid}", label=f"what the {cid} camera's depth sees around the workspace",
                    V=V, N=N, UV=UV, F=F, cls=np.zeros(len(V), np.uint8), tex=tex, cls_tex=cls_tex, optional=False,
                    unlit=True, texel_completed_share=share, meta=meta)

    def _extension_part(self, ext, zbs, info):
        V, F, cls = ext if len(ext) == 3 else (*ext, np.zeros(len(ext[0]), np.uint8))
        sp = self.sp
        a = (V - sp.o) @ sp.u
        b = (V - sp.o) @ sp.v
        a0, a1, b0, b1 = a.min(), a.max(), b.min(), b.max()
        tw, th = int(np.ceil((a1 - a0) / EXT_TEXEL)), int(np.ceil((b1 - b0) / EXT_TEXEL))
        A, B = np.meshgrid(a0 + (np.arange(tw) + 0.5) * EXT_TEXEL, b1 - (np.arange(th) + 0.5) * EXT_TEXEL, indexing="xy")
        X = sp.o - EXT_DROP_M * sp.n + A[..., None] * sp.u + B[..., None] * sp.v
        # where the table was filled up (tableoutline) a camera paints only what its depth has as the table: a thing or the
        # floor it saw there instead may be missing from the scan, and then nothing else keeps its picture off the table
        filled = ~self._on_ext_cells(A, B).ravel() if self.table is not None else np.zeros(tw * th, bool)
        col, seen = self._wta(X.reshape(-1, 3), zbs, bare=filled)
        col, seen = col.reshape(th, tw, 3), seen.reshape(th, tw)
        import cv2
        # coverage: texels on the mesh; one its edge crosses is filled, not painted with what lies past the edge
        fill = np.zeros((th, tw), np.uint8)
        at = np.round(np.stack([(a - a0) / EXT_TEXEL - 0.5, (b1 - b) / EXT_TEXEL - 0.5], 1) * 256).astype(np.int32)
        for t in at[F]:
            cv2.fillConvexPoly(fill, t, 1, shift=8)
        cover = erode(fill > 0, 1)
        seen &= cover
        rgb = (np.clip(col, 0, 1) * 255 + 0.5).astype(np.uint8)
        flat = support_flat(X.reshape(-1, 3), self.depth_views, sp.n, sp.d).reshape(th, tw)
        tex, med = matte_support(rgb, seen, EXT_TEXEL, flat=flat)
        # one table, one tone: this strip's even tone is its own median, another cameras' mix than the scan's table had
        own = next((p for p in self.scan if p["name"] == "support" and p.get("tex") is not None), None)
        if med is not None and own is not None and (own["cls_tex"] == 0).any():
            tone = np.median(own["tex"][own["cls_tex"] == 0], 0) / np.maximum(255 * med, 1)
            tex = (np.clip(tex * tone, 0, 255) + 0.5).astype(np.uint8)
        UV = np.stack([(a - a0) / max(a1 - a0, 1e-9), (b - b0) / max(b1 - b0, 1e-9)], 1)
        share = 1.0 - float(seen[cover].mean()) if cover.any() else 1.0
        meta = dict(kind="support_extension", extends="support",
                    source="the fixed cameras' median depth on the support's plane past its cells (the workspace box)",
                    lowered_m=EXT_DROP_M, seen_texel_share=round(1 - share, 3),
                    depth_flat_share=round(float(flat[cover].mean()), 3) if cover.any() else 0.0, **info)
        return dict(name="support_extension", label="the table past the workspace box (measured)", V=V,
                    N=np.tile(sp.n, (len(V), 1)), UV=np.clip(UV, 0, 1), F=F, cls=cls, tex=tex,
                    cls_tex=np.where(seen, 0, 255).astype(np.uint8), optional=False, unlit=True,
                    texel_completed_share=share, meta=meta)


# ------------------------------------------------------------------------------------------------------- matte rule
def support_flat(X, depth_views, n, d, tol=FLAT_TOL_M, near=FLAT_NEAR_M):
    """Per point X (n, 3) on the support's plane: does the depth say the table is flat there? A fixed camera informs a
    point when its median depth along the ray lands within `near` of it (not an object in front, not past the edge);
    flat when at least one camera informs it and every informing camera's point lies within `tol` of the plane."""
    X = np.asarray(X, float)
    seen = np.zeros(len(X), bool)
    bump = np.zeros(len(X), bool)
    for view, D in depth_views.values():
        D = np.asarray(D)
        h, w = D.shape
        uv, z = view.project(X)
        ui, vi = np.round(uv[:, 0]).astype(int), np.round(uv[:, 1]).astype(int)
        ins = (z > 0.05) & (ui >= 0) & (ui < w) & (vi >= 0) & (vi < h)
        dm = np.zeros(len(X))
        dm[ins] = D[vi[ins], ui[ins]]
        inf = ins & (dm > 0) & (np.abs(dm - z) < near)
        if not inf.any():
            continue
        Pm = view.backproject(uv[inf, 0], uv[inf, 1], dm[inf])
        hm = Pm @ n + d
        seen[inf] = True
        bump[np.flatnonzero(inf)[np.abs(hm) > tol]] = True
    return seen & ~bump
