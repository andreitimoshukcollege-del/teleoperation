"""Scores a scan file against the recordings it was built from (the S0 gate figures) and draws the images to look at.

    objects   per object part, per fixed (Femto) colour view, the IoU of the part's visible silhouette (the pixels where
              it is front-most among all the scan's parts) against a SAM 2.1 mask of the real frame, prompted with the
              silhouette's box (padded) and its innermost point. Views: each recording's own robot-free plate, and one
              raw frame per recording that no plate used (held out). The robot is rendered and its pixels are ignored.
              That reference is taken from the scan itself: it moves with the scan, and an object the scan lacks costs
              nothing. With --outlines the reference is a file of the real objects' outlines, drawn on the pictures alone
              (robot/recon/outlines/): each real object gets at most one part, one without a part scores 0, and what the
              robot leaves of the real outline decides whether a view counts. No SAM then.
    arm       the arm outline: the posed URDF's proximal and distal links' silhouette boundary against the green arm's
              boundary in the real frames (median px; robot/recon/CALIBRATION.md's definition, ported from the spike).
    images    side-by-sides (real | scan + robot), object overlays (SAM in green, scan in magenta), orbit frames and an
              orbit video around the workspace.

metrics.json holds every figure; summary.ok is true when every object reaches IOU_GATE in every Femto view it is seen in.
The figures say how well the scan matches the camera frames, under the calibration given; they are not a held-out test of
the calibration.
"""
import hashlib
import json
import os
import time

import cv2
import numpy as np
import torch

from .device import DEV
from . import raster, robotmask as rm, scan_file
from .calib.femto import green_mask
from .build import Build, vertex_normals, PLATE_FRAMES

IOU_GATE = 0.85
ARM_LINKS = (2, 3)          # urdf.LINKS: proximal_link, distal_link
ARM_STEP = 10
MIN_VIS_PX = 40             # a part with fewer visible, robot-free pixels than this is not scored in that view
MIN_VIS_SHARE = 0.5         # ... or with less than this share of its silhouette free of the robot
BOX_PAD_PX = 4
BOX_PAD_SHARE = 0.1
BG = (40, 40, 40)
REF_SCAN = "SAM masks prompted with the scan's own outline (it moves with the scan; a missing object costs nothing)"
REF_OUTLINES = "fixed outlines of the real objects"


# ----------------------------------------------------------------------------------------------------------- the scan
def decode_parts(sc):
    meta = (getattr(sc, "manifest", None) or {}).get("part_meta") or {}
    out = []
    for p in sc.parts:
        V = np.asarray(p.positions, np.float32).reshape(-1, 3)
        F = np.asarray(p.indices, np.int64).reshape(-1, 3)
        UV = np.asarray(p.uvs, np.float32).reshape(-1, 2)
        tex = cv2.imdecode(np.frombuffer(p.texture_png, np.uint8), cv2.IMREAD_COLOR)[..., ::-1]
        out.append(dict(name=p.name, label=p.label, tag=p.tag, V=V, F=F, UV=UV, tex=np.ascontiguousarray(tex),
                        kind=(meta.get(p.name) or {}).get("kind"),
                        outside=bool((meta.get(p.name) or {}).get("outside_workspace"))))
    return out


class SceneRaster:
    """The scan's parts as one mesh: part id per face, UVs per vertex, each part's texture."""

    def __init__(self, parts):
        Vs, Fs, UVs, pid = [], [], [], []
        off = 0
        for i, p in enumerate(parts):
            Vs.append(p["V"])
            Fs.append(p["F"] + off)
            UVs.append(p["UV"])
            pid.append(np.full(len(p["F"]), i))
            off += len(p["V"])
        self.parts = parts
        self.V = torch.as_tensor(np.concatenate(Vs), dtype=torch.float32, device=DEV)
        self.F = torch.as_tensor(np.concatenate(Fs), dtype=torch.int64, device=DEV)
        self.UV = torch.as_tensor(np.concatenate(UVs), dtype=torch.float32, device=DEV)
        self.fpid = torch.as_tensor(np.concatenate(pid), device=DEV)

    def render(self, T, K, w, h):
        """(depth (h, w) numpy, 0 = nothing; part id (h, w) numpy, -1 = nothing; colour (h, w, 3) uint8 on BG)."""
        d, tri, a = raster.render(self.V, self.F, np.asarray(T, float), K, w, h, self.UV)
        tri = tri[0]
        pid = torch.where(tri >= 0, self.fpid[tri.clamp(min=0)], torch.full_like(tri, -1)).cpu().numpy()
        uv = a[0].cpu().numpy()
        img = np.empty((h, w, 3), np.uint8)
        img[:] = BG
        for i, p in enumerate(self.parts):
            m = pid == i
            if not m.any():
                continue
            th, tw = p["tex"].shape[:2]
            mx = (uv[..., 0] * tw - 0.5).astype(np.float32)
            my = ((1.0 - uv[..., 1]) * th - 0.5).astype(np.float32)
            s = cv2.remap(p["tex"], mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
            img[m] = s[m]
        return d[0].cpu().numpy(), pid, img


# ----------------------------------------------------------------------------------------------------------- the robot
def robot_render(rr, q, T, K, w, h):
    """(depth (h, w) numpy, inf = no robot; link id (h, w) numpy, -1 = none; shade (h, w) float 0..1)."""
    Vp = rr.posed(np.asarray(q, float)[None])
    N = vertex_normals(Vp[0].cpu().numpy().astype(np.float64), rr.F.cpu().numpy())
    d, tri, a = raster.render(Vp, rr.F, np.asarray(T, float), K, w, h, N.astype(np.float32))
    tri = tri[0]
    lid = torch.where(tri >= 0, rr.L[rr.F[tri.clamp(min=0), 0]], torch.full_like(tri, -1)).cpu().numpy()
    n_cam = a[0].cpu().numpy() @ np.asarray(T, float)[:3, :3].T
    shade = np.clip(np.abs(n_cam[..., 2]), 0.0, 1.0)
    dep = np.where(tri.cpu().numpy() >= 0, d[0].cpu().numpy(), np.inf)
    return dep, lid, shade


def composite(scene_img, scene_d, rob_d, shade, colour=(205, 205, 210)):
    """The robot drawn over the scan render where it is nearer (grey, shaded by its normals)."""
    out = scene_img.copy()
    m = np.isfinite(rob_d) & ((scene_d <= 0) | (rob_d < scene_d))
    out[m] = (np.asarray(colour, float)[None] * (0.35 + 0.65 * shade[m, None])).astype(np.uint8)
    return out


# ----------------------------------------------------------------------------------------------------------- the look
SKY_TOP, SKY_HOR = (0.70, 0.73, 0.78), (0.88, 0.89, 0.91)     # linear-ish sRGB 0..1, as the 12-03 v7 orbit
NEAR_CULL_M = 0.30             # scan faces this close to the eye are left out of a look render (a wall the eye is in)
ROOM_KINDS = ("backdrop", "floor")
SOLID_KINDS = ("rig",)         # small closed solids, never near-culled: culling some of their faces shows their inside as
                               # spikes (the orbit passes 0.27 m from the 12-15 right camera)


def s2l(x):
    return torch.where(x <= 0.04045, x / 12.92, ((x + 0.055) / 1.055) ** 2.4)


def l2s(x):
    x = x.clamp(0, 1)
    return torch.where(x <= 0.0031308, x * 12.92, 1.055 * x ** (1 / 2.4) - 0.055)


def robot_colours(rr, exclude=()):
    """Per robot vertex sRGB 0..1: the URDF's material colours (the arm green, chassis, wrist and gripper dark)."""
    return torch.as_tensor(rr.robot.mesh_colours(exclude), dtype=torch.float32, device=DEV)


def scan_up(parts):
    """The support's upward normal (base +z when the scan has no support)."""
    sp = next((p for p in parts if p["name"] == "support"), None)
    if sp is None or len(sp["V"]) < 3:
        return np.array([0.0, 0.0, 1.0])
    X = sp["V"] - sp["V"].mean(0)
    n = np.linalg.svd(X, full_matrices=False)[2][2]
    return n if n[2] >= 0 else -n


def look_centre(parts):
    """What the orbit pictures turn around: the middle of the objects in the workspace box. A thing past the box is not
    counted, or the pictures of two scans would have different views because of it."""
    V = [p["V"] for p in parts if p["kind"] == "object" and not p.get("outside")]
    return np.concatenate(V or [parts[0]["V"]]).mean(0)


class LookRenderer:
    """The scan as a person sees it: the scan's parts as photographed (unlit), the robot in its colours lit by a key
    light, a sky gradient behind; supersampled. Scan faces within NEAR_CULL_M of the eye are left out (never the room's,
    never a rig's)."""

    def __init__(self, parts, rr, centre, up):
        self.sr = SceneRaster(parts)
        self.rr = rr
        self.C = robot_colours(rr)
        self.up = np.asarray(up, float)
        e1 = np.cross(self.up, [1.0, 0, 0]) if abs(self.up[0]) < 0.9 else np.cross(self.up, [0, 1.0, 0])
        e1 /= np.linalg.norm(e1)
        e2 = np.cross(self.up, e1)
        self.key = np.asarray(centre, float) + 3.0 * self.up + 1.5 * e1 + 1.0 * e2
        room = np.array([any(p.get("tag", "").endswith(k) or p["name"] == k for k in ROOM_KINDS)
                         or p.get("kind") in SOLID_KINDS for p in parts])
        self.cullable = torch.as_tensor(~room, device=DEV)[self.sr.fpid]
        self.fc = self.sr.V[self.sr.F].mean(1)
        self.tex = [torch.as_tensor(p["tex"], device=DEV).permute(2, 0, 1)[None].float() / 255 for p in parts]
        self.Vq, self.Nq, self.q = None, None, None

    def _pose(self, q):
        if self.q is not None and np.array_equal(self.q, q):
            return
        Vp = self.rr.posed(np.asarray(q, float)[None])[0]
        self.Vq = Vp
        self.Nq = torch.as_tensor(vertex_normals(Vp.cpu().numpy().astype(np.float64), self.rr.F.cpu().numpy()),
                                  dtype=torch.float32, device=DEV)
        self.q = np.array(q)

    @torch.no_grad()
    def render(self, T, K, w, h, q=None, ss=2, cull=True):
        """(h, w, 3) uint8."""
        T = np.asarray(T, float)
        W, H = w * ss, h * ss
        Ks = np.array(K, float).copy()
        Ks[:2] *= ss
        Ks[0, 2], Ks[1, 2] = (K[0][2] + 0.5) * ss - 0.5, (K[1][2] + 0.5) * ss - 0.5
        eye = np.linalg.inv(T)[:3, 3]
        sr = self.sr
        F = sr.F
        if cull:
            near = (self.fc - torch.as_tensor(eye, dtype=torch.float32, device=DEV)).norm(dim=1) < NEAR_CULL_M
            F = sr.F[~(near & self.cullable)]
        fpid = sr.fpid if not cull else sr.fpid[~(near & self.cullable)]
        nv = len(sr.V)
        if q is not None:
            self._pose(q)
            Vall = torch.cat([sr.V, self.Vq])
            Fall = torch.cat([F, self.rr.F + nv])
            A = torch.cat([torch.cat([sr.UV, torch.zeros(nv, 6, device=DEV)], 1),
                           torch.cat([torch.zeros(len(self.Vq), 2, device=DEV), self.Nq, self.C], 1)])
            kind = torch.cat([fpid, torch.full((len(self.rr.F),), -2, device=DEV, dtype=fpid.dtype)])
        else:
            Vall, Fall, kind = sr.V, F, fpid
            A = torch.cat([sr.UV, torch.zeros(nv, 6, device=DEV)], 1)
        d, tri, a = raster.render(Vall, Fall, T, Ks, W, H, A)
        tri, a = tri[0], a[0]
        hit = tri >= 0
        k = torch.where(hit, kind[tri.clamp(min=0)], torch.full_like(tri, -1))
        col = torch.zeros(H, W, 3, device=DEV)
        for i, tx in enumerate(self.tex):
            m = k == i
            if not bool(m.any()):
                continue
            uv = a[m][:, :2]
            g = torch.stack([uv[:, 0] * 2 - 1, (1 - uv[:, 1]) * 2 - 1], 1)[None, None]
            col[m] = torch.nn.functional.grid_sample(tx, g, mode="bilinear", padding_mode="border",
                                                     align_corners=False)[0, :, 0].T
        col = s2l(col)
        rob = k == -2
        if bool(rob.any()):
            Tt = torch.as_tensor(T, dtype=torch.float32, device=DEV)
            u_, v_ = torch.nonzero(rob, as_tuple=True)[1].float(), torch.nonzero(rob, as_tuple=True)[0].float()
            z = d[0][rob]
            Pc = torch.stack([(u_ - Ks[0, 2]) / Ks[0, 0] * z, (v_ - Ks[1, 2]) / Ks[1, 1] * z, z], 1)
            X = (Pc - Tt[:3, 3]) @ Tt[:3, :3]
            Nn = a[rob][:, 2:5]
            Nn = Nn / Nn.norm(dim=1, keepdim=True).clamp(min=1e-9)
            vd = X - torch.as_tensor(eye, dtype=torch.float32, device=DEV)
            vd = vd / vd.norm(dim=1, keepdim=True).clamp(min=1e-9)
            Nn = torch.where((Nn * vd).sum(1, keepdim=True) > 0, -Nn, Nn)
            Ld = torch.as_tensor(self.key, dtype=torch.float32, device=DEV) - X
            Ld = Ld / Ld.norm(dim=1, keepdim=True).clamp(min=1e-9)
            ndl = (Nn * Ld).sum(1).clamp(0, 1)
            hup = 0.5 + 0.5 * (Nn @ torch.as_tensor(self.up, dtype=torch.float32, device=DEV))
            Hh = Ld - vd
            Hh = Hh / Hh.norm(dim=1, keepdim=True).clamp(min=1e-9)
            spec = 0.22 * (Nn * Hh).sum(1).clamp(0, 1) ** 48
            alb = s2l(a[rob][:, 5:8])
            col[rob] = alb * (0.30 + 0.25 * hup + 0.85 * ndl)[:, None] + spec[:, None]
        uu, vv = torch.meshgrid(torch.arange(W, device=DEV, dtype=torch.float32),
                                torch.arange(H, device=DEV, dtype=torch.float32), indexing="xy")
        Rt = torch.as_tensor(T[:3, :3], dtype=torch.float32, device=DEV)
        rays = torch.stack([(uu - Ks[0, 2]) / Ks[0, 0], (vv - Ks[1, 2]) / Ks[1, 1], torch.ones_like(uu)], -1) @ Rt
        el = (rays / rays.norm(dim=-1, keepdim=True) @ torch.as_tensor(self.up, dtype=torch.float32, device=DEV))
        kk = (el.clamp(0, 0.6) / 0.6)[..., None]
        sky = s2l(torch.tensor(SKY_HOR, device=DEV)) * (1 - kk) + s2l(torch.tensor(SKY_TOP, device=DEV)) * kk
        col = torch.where(hit[..., None], col, sky)
        img = l2s(col)
        if ss > 1:
            img = torch.nn.functional.avg_pool2d(img.permute(2, 0, 1)[None], ss)[0].permute(1, 2, 0)
        return (img * 255 + 0.5).clamp(0, 255).byte().cpu().numpy()


def head_orbit(centre, up, start_dir, n, radius=0.8, height=0.55, bob=0.10, look_above=0.08):
    """The 12-03 v2/v7 head-height orbit: radius 0.8 m around the centre, 0.45-0.65 m above it, looking 8 cm above
    the centre, starting at start_dir's azimuth."""
    up = np.asarray(up, float)
    d0 = np.asarray(start_dir, float) - (np.asarray(start_dir, float) @ up) * up
    d0 = d0 / max(np.linalg.norm(d0), 1e-9)
    e2 = np.cross(up, d0)
    out = []
    for k in range(n):
        th = 2 * np.pi * k / n
        eye = centre + radius * (np.cos(th) * d0 + np.sin(th) * e2) + (height + bob * np.sin(2 * th)) * up
        out.append(look_at_up(eye, centre + look_above * up, up))
    return out


def look_at_up(eye, target, up):
    """T_cam_base (OpenCV: x right, y down, z forward) looking from eye at target with up."""
    f = target - eye
    f = f / np.linalg.norm(f)
    x = np.cross(f, up)
    x /= np.linalg.norm(x)
    y = np.cross(f, x)
    c2w = np.eye(4)
    c2w[:3, 0], c2w[:3, 1], c2w[:3, 2], c2w[:3, 3] = x, y, f, eye
    return np.linalg.inv(c2w)


def arm_edge(lid, img, border=25, trunc=20.0, min_pts=150):
    """Median distance (px) from the rendered arm links' outer boundary to the real green arm's boundary, or None."""
    sil = (lid >= 0).astype(np.uint8)
    bnd = (sil > 0) & (cv2.erode(sil, np.ones((3, 3), np.uint8), borderType=cv2.BORDER_CONSTANT, borderValue=0) == 0)
    bnd &= np.isin(lid, ARM_LINKS)
    bnd[:border] = bnd[-border:] = False
    bnd[:, :border] = bnd[:, -border:] = False
    G = green_mask(np.ascontiguousarray(img))
    ge = G & ~cv2.erode(G.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
    if bnd.sum() < min_pts or ge.sum() < 50:
        return None
    D = cv2.distanceTransform((~ge).astype(np.uint8), cv2.DIST_L2, 3)
    return float(np.median(np.minimum(D[bnd], trunc)))


# ----------------------------------------------------------------------------------------------------------- objects
def prompt_of(vis):
    ys, xs = np.nonzero(vis)
    x0, x1, y0, y1 = xs.min(), xs.max(), ys.min(), ys.max()
    pad = BOX_PAD_PX + BOX_PAD_SHARE * max(x1 - x0, y1 - y0)
    h, w = vis.shape
    box = [float(max(0, x0 - pad)), float(max(0, y0 - pad)), float(min(w - 1, x1 + pad)), float(min(h - 1, y1 + pad))]
    D = cv2.distanceTransform(vis.astype(np.uint8), cv2.DIST_L2, 3)
    y, x = np.unravel_index(int(np.argmax(D)), D.shape)
    return box, [[float(x), float(y)]]


def score_view(sam, img, pid, ignore, objects):
    """{object part index: dict(iou, sam_px, scan_px, ...)} for one view; masks for the overlays."""
    boxes, pts, labels, which, vis_of = [], [], [], [], {}
    out = {}
    for i in objects:
        sil = pid == i
        vis = sil & ~ignore
        if vis.sum() < MIN_VIS_PX or vis.sum() < MIN_VIS_SHARE * max(1, sil.sum()):
            out[i] = dict(iou=None, why=f"{int(vis.sum())} visible robot-free px of {int(sil.sum())}")
            continue
        b, p = prompt_of(vis)
        boxes.append(b)
        pts.append(p)
        labels.append([1])
        which.append(i)
        vis_of[i] = vis
    # the other objects' interior points inside a box are negatives (an object standing on another, a neighbour)
    for k, i in enumerate(which):
        x0, y0, x1, y1 = boxes[k]
        for k2, i2 in enumerate(which):
            px, py = pts[k2][0]
            if k2 != k and x0 <= px <= x1 and y0 <= py <= y1 and not vis_of[i][int(py), int(px)]:
                pts[k].append([px, py])
                labels[k].append(0)
    masks = {}
    if which:
        M, q = sam.segment(img, boxes, pts, labels)
        for k, i in enumerate(which):
            m = M[k] & ~ignore
            v = vis_of[i]
            inter, union = int((m & v).sum()), int((m | v).sum())
            out[i] = dict(iou=round(inter / max(1, union), 4), sam_px=int(m.sum()), scan_px=int(v.sum()),
                          sam_score=round(float(q[k]), 3), box=[round(x, 1) for x in boxes[k]])
            masks[i] = (m, v)
    return out, masks


# ------------------------------------------------------------------------------- objects against the real outlines
def outline_mask(o, w, h):
    """(h, w) bool of one outline: its polygons filled (vertices are pixel centres), then its holes cleared."""
    m = np.zeros((h, w), np.uint8)
    for key, val in (("polygons", 1), ("holes", 0)):
        for p in o.get(key) or []:
            cv2.fillPoly(m, [np.round(np.asarray(p, float)).astype(np.int32)], val)
    return m > 0


def read_outlines(path, recordings):
    """dict(path, sha256, cameras={camera id: {object: mask}}, until={recording: seconds after its first picture}). The
    outlines hold only for the recordings the file names, so any other one is refused."""
    with open(path, "rb") as f:
        raw = f.read()
    j = json.loads(raw)
    other = [r for r in (os.path.basename(os.path.normpath(r)) for r in recordings) if r not in j["recordings"]]
    if other:
        raise ValueError(f"{path} holds the outlines of {j['recordings']}, not of {other}")
    cams = {c: {k: outline_mask(o, *v["size"]) for k, o in v["objects"].items()} for c, v in j["cameras"].items()}
    return dict(path=os.path.abspath(path), sha256=hashlib.sha256(raw).hexdigest(), cameras=cams,
                until=j.get("valid_until_s") or {})


def frames_until(color_t, until):
    """How many of a recording's first colour frames lie within `until` seconds of the first one (None: all)."""
    t = np.asarray(color_t, float)
    return len(t) if until is None else int((t - t[0] <= until).sum()) if len(t) else 0


def outline_view(real, pid, ignore, objects):
    """One view: {real object: dict(real_px, of_px, iou={part index: IoU})}, or dict(..., iou=None, why) when the view
    does not count for it. Only the real outline decides that, never what the scan shows there."""
    out = {}
    for name, full in real.items():
        m = full & ~ignore
        r = dict(real_px=int(m.sum()), of_px=int(full.sum()), iou=None)
        if r["real_px"] < MIN_VIS_PX or r["real_px"] < MIN_VIS_SHARE * r["of_px"]:
            r["why"] = f"{r['real_px']} robot-free px of the real outline's {r['of_px']}"
        else:
            r["iou"] = {}
            for i in objects:
                v = (pid == i) & ~ignore
                r["iou"][i] = float((m & v).sum() / (m | v).sum())
        out[name] = r
    return out


def match_outlines(views, objects):
    """{real object: part index or None}: one part for one object over the whole scan, the summed median IoU as large as
    it can be. `views` are outline_view's. None: no part covers it (its median would be 0); no counted view: left out."""
    from scipy.optimize import linear_sum_assignment
    seen = {}
    for v in views:
        for name, r in v.items():
            if r["iou"] is not None:
                seen.setdefault(name, []).append([r["iou"][i] for i in objects])
    names = sorted(seen)
    out = {n: None for n in names}
    if names and objects:
        S = np.array([np.median(np.array(seen[n]), 0) for n in names])
        for a, b in zip(*linear_sum_assignment(-S)):
            if S[a, b] > 0:
                out[names[a]] = objects[b]
    return out


def outline_distance(a, b, ignore):
    """(mean, 95th percentile) px between two visible outlines' borders, or None when one has none. Mean: of the two
    directions' means; percentile: the larger direction's. A border pixel is a mask pixel beside a robot-free pixel
    outside the mask, so the edges the robot or the picture's edge makes are left out."""
    edge = [m & ~ignore & (cv2.dilate((~m & ~ignore).astype(np.uint8), np.ones((3, 3), np.uint8)) > 0) for m in (a, b)]
    if not edge[0].any() or not edge[1].any():
        return None
    D = [cv2.distanceTransform((~e).astype(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_PRECISE) for e in edge]
    d = (D[1][edge[0]], D[0][edge[1]])
    return float(np.mean([x.mean() for x in d])), float(max(np.percentile(x, 95) for x in d))


def score_outlines(shots, parts, objects):
    """Scores the scan against the real outlines. `shots`: per view dict(view, camera, real={object: mask}, pid, ignore).
    Returns dict(objects={real: summary}, surplus_parts, views=[{view, objects={real: figures}}], ok)."""
    raw = [outline_view(s["real"], s["pid"], s["ignore"], objects) for s in shots]
    match = match_outlines(raw, objects)
    views = []
    for s, rv in zip(shots, raw):
        o = {}
        for name, r in rv.items():
            i = match.get(name)
            f = dict(iou=None, real_px=r["real_px"], of_px=r["of_px"])
            if r["iou"] is None:
                f["why"] = r["why"]
            else:
                v = (s["pid"] == i) if i is not None else np.zeros_like(s["ignore"])
                d = outline_distance(s["real"][name], v, s["ignore"])
                f.update(iou=round(r["iou"][i], 4) if i is not None else 0.0, scan_px=int((v & ~s["ignore"]).sum()),
                         outline_px=round(d[0], 2) if d else None, outline_p95_px=round(d[1], 2) if d else None)
            o[name] = f
        views.append(dict(view=s["view"], camera=s["camera"], objects=o))
    summ = {}
    for name in sorted({n for s in shots for n in s["real"]}):
        lst = [(v["view"], v["objects"][name]) for v in views if name in v["objects"]]
        sc = [(w, f) for w, f in lst if f["iou"] is not None]
        i = match.get(name)
        px = {k: [f[k] for _, f in sc if f[k] is not None] for k in ("outline_px", "outline_p95_px")}
        summ[name] = dict(part=parts[i]["name"] if i is not None else None, views=len(sc),
                          min_iou=min(f["iou"] for _, f in sc) if sc else None,
                          median_iou=round(float(np.median([f["iou"] for _, f in sc])), 4) if sc else None,
                          worst_view=min(sc, key=lambda t: t[1]["iou"])[0] if sc else None,
                          **{k: round(float(np.median(x)), 2) if x else None for k, x in px.items()})
        if not sc:
            summ[name]["why"] = sorted({f["why"] for _, f in lst})
    scored = [s["min_iou"] for s in summ.values() if s["min_iou"] is not None]
    used = {i for i in match.values() if i is not None}
    return dict(objects=summ, surplus_parts=[parts[i]["name"] for i in objects if i not in used], views=views,
                ok=bool(scored) and min(scored) >= IOU_GATE), match


def object_sheet(name, shots, res, path, pw=600, ph=480):
    """One real object as a person judges it: real left, scan left, real right, scan right, each cropped around the real
    outline and enlarged; below, the same with the real outline green and the scan's magenta. A camera's picture is its
    first plate in which the object counts, else its first view."""
    cols = []
    for cid in sorted({s["camera"] for s in shots} | {"left", "right"}):
        has = [k for k, s in enumerate(shots) if s["camera"] == cid and name in s["real"]]
        if not has:
            blank = label(np.full((ph, pw, 3), BG, np.uint8), f"{cid}: no outline of it")
            cols += [np.concatenate([blank, blank], 0)] * 2
            continue
        k = min(has, key=lambda k: (res["views"][k]["objects"][name]["iou"] is None, shots[k]["kind"] != "plate", k))
        s, f = shots[k], res["views"][k]["objects"][name]
        real, part = s["real"][name], s["match"].get(name)
        ys, xs = np.nonzero(real)
        h, w = real.shape
        pad = 14 + 0.25 * max(np.ptp(xs), np.ptp(ys))
        x0, x1 = int(max(0, xs.min() - pad)), int(min(w, xs.max() + pad + 1))
        y0, y1 = int(max(0, ys.min() - pad)), int(min(h, ys.max() + pad + 1))
        z = min(pw / (x1 - x0), ph / (y1 - y0))
        size = (max(1, int((x1 - x0) * z)), max(1, int((y1 - y0) * z)))
        for im, what in ((s["img"], "real"), (s["rimg"], "scan")):
            big = cv2.resize(np.ascontiguousarray(im[y0:y1, x0:x1]), size, interpolation=cv2.INTER_CUBIC)
            drawn = big.copy()
            for mask, col in ((real & ~s["ignore"], (60, 230, 60)),
                              ((s["pid"] == part) & ~s["ignore"] if part is not None else np.zeros_like(real), (230, 40, 230))):
                mb = cv2.resize(mask[y0:y1, x0:x1].astype(np.uint8), size, interpolation=cv2.INTER_NEAREST)
                cs, _ = cv2.findContours(mb, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
                cv2.drawContours(drawn, cs, -1, col, 1)
            score = "not counted" if f["iou"] is None else f"{f['iou']:.2f}" if part is not None else "0, no part"
            tile = []
            for x, t in ((big, f"{name}: {what} {cid}"), (drawn, f"{s['view'].split()[1]}, {score}")):
                p = np.full((ph, pw, 3), BG, np.uint8)
                p[:size[1], :size[0]] = x
                tile.append(label(p, t))
            cols.append(np.concatenate(tile, 0))
    save(path, np.concatenate(cols, 1))


def draw_overlay(img, masks, parts, res, title):
    out = img.copy()
    for i, (m, v) in masks.items():
        for mask, col in ((m, (60, 230, 60)), (v, (230, 40, 230))):
            cs, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
            cv2.drawContours(out, cs, -1, col, 1)
        ys, xs = np.nonzero(v if v.any() else m)
        cv2.putText(out, f"{parts[i]['name']} {res[i]['iou']:.3f}", (int(xs.min()), max(12, int(ys.min()) - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.putText(out, title, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)
    return out


def crop_around(imgs, masks, pad=60):
    """The same crop of each image: the union of the masks' boxes, padded."""
    u = np.zeros(imgs[0].shape[:2], bool)
    for m, v in masks.values():
        u |= m | v
    if not u.any():
        return imgs
    ys, xs = np.nonzero(u)
    h, w = u.shape
    y0, y1 = max(0, ys.min() - pad), min(h, ys.max() + pad)
    x0, x1 = max(0, xs.min() - pad), min(w, xs.max() + pad)
    return [im[y0:y1, x0:x1] for im in imgs]


def zoom_objects(img, rimg, masks, parts, res, path_stem, pad=14, scale=4, ref="sam"):
    """One zoomed crop per scored object: the real image with the reference's outline (green; `ref` names it in the masks
    file) and the scan's (magenta), beside the scan's render of the same crop."""
    for i, (m, v) in masks.items():
        u = m | v
        ys, xs = np.nonzero(u)
        h, w = u.shape
        y0, y1 = max(0, ys.min() - pad), min(h, ys.max() + pad + 1)
        x0, x1 = max(0, xs.min() - pad), min(w, xs.max() + pad + 1)
        big = [cv2.resize(np.ascontiguousarray(im[y0:y1, x0:x1]), None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
               for im in (img, rimg)]
        for mask, col in ((m, (60, 230, 60)), (v, (230, 40, 230))):
            mb = cv2.resize(mask[y0:y1, x0:x1].astype(np.uint8), None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
            cs, _ = cv2.findContours(mb, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
            cv2.drawContours(big[0], cs, -1, col, 1)
        save(f"{path_stem}_{parts[i]['name']}.jpg", label(np.concatenate(big, 1), f"{parts[i]['name']} {res[i]['iou']:.3f}"))
    if masks:  # the masks themselves, for checking a score offline
        np.savez_compressed(f"{path_stem}_masks.npz", **{f"{parts[i]['name']}_{k}": x for i, (m, v) in masks.items()
                                                       for k, x in ((ref, m), ("scan", v))})


def label(im, text):
    im = np.ascontiguousarray(im).copy()
    cv2.putText(im, text, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)
    return im


def write_video(path, frames, fps):
    """H.264 through ffmpeg when it is on the PATH (or imageio-ffmpeg's), else OpenCV's mp4v."""
    import shutil
    import subprocess
    exe = shutil.which("ffmpeg")
    if exe is None:
        try:
            import imageio_ffmpeg
            exe = imageio_ffmpeg.get_ffmpeg_exe()
        except Exception:
            exe = None
    h, w = frames[0].shape[:2]
    if exe:
        p = subprocess.Popen([exe, "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}",
                              "-r", str(fps), "-i", "-", "-c:v", "libx264", "-preset", "fast", "-pix_fmt", "yuv420p",
                              "-crf", "20", path], stdin=subprocess.PIPE)
        for f in frames:
            p.stdin.write(np.ascontiguousarray(f).tobytes())
        p.stdin.close()
        if p.wait() == 0:
            return
    vw = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"mp4v"), fps, (w, h))
    for f in frames:
        vw.write(np.ascontiguousarray(f[..., ::-1]))
    vw.release()


def save(path, rgb, q=90):
    cv2.imwrite(path, np.ascontiguousarray(rgb[..., ::-1]), [cv2.IMWRITE_JPEG_QUALITY, q])


# ----------------------------------------------------------------------------------------------------------- orbit
def look_at(eye, centre):
    z = centre - eye
    z /= np.linalg.norm(z)
    x = np.cross(z, [0.0, 0.0, 1.0])
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    T = np.eye(4)
    T[:3, :3] = np.stack([x, y, z])
    T[:3, 3] = -T[:3, :3] @ eye
    return T


def orbit_poses(centre, n, radius=0.95, elev_deg=35.0, az0_deg=180.0, sweep_deg=360.0):
    out = []
    e = np.radians(elev_deg)
    for k in range(n):
        a = np.radians(az0_deg + sweep_deg * k / n)
        eye = centre + radius * np.array([np.cos(a) * np.cos(e), np.sin(a) * np.cos(e), np.sin(e)])
        out.append(look_at(eye, centre))
    return out


# ----------------------------------------------------------------------------------------------------------- evaluate
def heldout_index(n, used, want=None):
    """A frame index no plate used: `want` if given (and free), else the free frame nearest the middle."""
    used = set(int(i) for i in used)
    free = np.array([i for i in range(n) if i not in used])
    if len(free) == 0:
        return None
    target = n // 2 if want is None else int(want)
    return int(free[np.argmin(np.abs(free - target))])


def evaluate(scan, recordings, calib, out, jlogs=None, takes_root=None, heldout_frames=None, orbit_frames=120,
             video=True, registration=True, outlines=None, log=print):
    t0 = time.perf_counter()
    ol = read_outlines(outlines, recordings) if outlines else None
    log(f"objects are scored against {REF_OUTLINES}: {ol['path']} (sha256 {ol['sha256'][:12]})" if ol else
        f"NOTE: the reference outline is taken from the scan itself: {REF_SCAN}. --outlines scores against the real ones")
    os.makedirs(out, exist_ok=True)
    for sub in ("sidebyside", "objects", "objects/zoom", "orbit"):
        os.makedirs(os.path.join(out, sub), exist_ok=True)
    sc = scan_file.load(scan)
    parts = decode_parts(sc)
    pmeta = sc.manifest.get("part_meta") or {}
    # objects by their kind (named by colour and shape since round 2), or by the old object_N names
    objects = [i for i, p in enumerate(parts)
               if (pmeta.get(p["name"]) or {}).get("kind", "object" if p["name"].startswith("object_") else "") == "object"]
    log(f"scan {sc.scan_id}: {len(parts)} parts ({len(objects)} objects), {sc.total_bytes / 1e6:.2f} MB")
    bd = Build(recordings, calib, None, jlogs=jlogs, takes_root=takes_root, allow_failed_calib=True, log=log)
    bd.load()
    reg = (sc.manifest.get("registration") or {}) if registration else {}
    bd.apply_registration(reg)       # the poses the scan was built with: the scan is in their frame
    if reg:
        log(f"registered poses from the scan: {sorted(k for k, r in reg.items() if r.get('applied'))}")
    scene = SceneRaster(parts)
    look = LookRenderer(parts, bd.rr, look_centre(parts), scan_up(parts))
    sam = None
    if ol is None:
        from .sam import Sam
        sam = Sam()

    by_cam = {}
    for cf in bd.frames:
        if cf.fixed and len(cf.color_t):
            by_cam.setdefault(cf.cam.id, []).append(cf)
    build_used = {}
    for cid, cfs in by_cam.items():                       # the frames the build's own plates took
        per = max(1, PLATE_FRAMES // len(cfs))
        for cf in cfs:
            n = len(cf.color_t)
            build_used[cf.name] = np.unique(np.linspace(0, n - 1, min(n, per)).round().astype(int))

    views, arm, shots = [], {}, []

    def score(tag, img, rimg, pid, ignore, meta):
        """Scores one view and writes its overlays; against the real outlines both wait until every view is there."""
        if ol is not None:
            real = ol["cameras"].get(meta["camera"], {})
            if real and next(iter(real.values())).shape != pid.shape:
                raise ValueError(f"{meta['camera']}: the outlines are for another picture size than {pid.shape[::-1]}")
            shots.append(dict(view=meta["view"], camera=meta["camera"], kind=meta["kind"], tag=tag, img=img, rimg=rimg,
                              pid=pid, ignore=ignore, real=real))
            views.append(dict(meta, objects={}))
            return
        res, masks = score_view(sam, img, pid, ignore, objects)
        views.append(dict(meta, objects={parts[i]["name"]: r for i, r in res.items()}))
        draw(tag, img, rimg, masks, parts, res, meta["view"], "sam")

    def draw(tag, img, rimg, masks, names, res, title, ref):
        ov = draw_overlay(img, masks, names, res, title)
        save(os.path.join(out, "objects", f"{tag}.jpg"), np.concatenate(crop_around([ov, rimg], masks), 1))
        zoom_objects(img, rimg, masks, names, res, os.path.join(out, "objects", "zoom", tag), ref=ref)

    for cid, cfs in sorted(by_cam.items()):
        arm_cam = []
        for k, cf in enumerate(cfs):
            rec = os.path.basename(cf.rec)
            K, w, h = cf.cam.color.K, cf.cam.color.w, cf.cam.color.h
            T = cf.cam.T_color_base()
            # ---- the recording's own plate
            n = len(cf.color_t)
            still = n if ol is None else frames_until(cf.color_t, ol["until"].get(rec))   # the objects stood still so far
            if still < n:
                log(f"  {cid} {rec}: only the first {still} of {n} pictures are scored (the objects moved afterwards)")
            pl = bd.plate_of([cf], first_n=still)
            d, pid, rimg = scene.render(T, K, w, h)
            tag = f"{cid}_{k}_plate"
            score(tag, pl["img"], rimg, pid, ~pl["valid"],
                  dict(view=f"{cid} plate {rec}", camera=cid, recording=rec, kind="plate", frames=pl["frames"]))
            save(os.path.join(out, "sidebyside", f"{tag}.jpg"),
                 np.concatenate([label(pl["img"], f"real: {cid} plate {rec}"),
                                 label(look.render(T, K, w, h, ss=2, cull=False), "scan")], 1), 85)
            # ---- a held-out raw frame
            used = np.union1d(pl["used"][cf.name], build_used.get(cf.name, []))
            want = heldout_frames[min(k, len(heldout_frames) - 1)] if heldout_frames else None
            i = heldout_index(still, used, want)
            if i is not None:
                img = cf.color([i])[0]
                rd, lid, shade = robot_render(bd.rr, cf.qc[i], T, K, w, h)
                spd = rm.tip_speed(bd.robot, cf.joints, cf.color_t[[i]] + cf.t_color_used)
                rob_t = torch.as_tensor(np.isfinite(rd)[None], device=DEV)
                r = rm.grow_px(K, torch.as_tensor(rd[None], device=DEV), spd)[0]
                ignore = rm.dilate(rob_t, r + 4)[0].cpu().numpy()
                tag = f"{cid}_{k}_f{i}"
                score(tag, img, rimg, pid, ignore,
                      dict(view=f"{cid} frame {i} {rec} (held out)", camera=cid, recording=rec, kind="raw", frame=i,
                           arm_edge_px=arm_edge(lid, img)))
                comp = look.render(T, K, w, h, q=cf.qc[i], ss=2, cull=False)
                save(os.path.join(out, "sidebyside", f"{tag}.jpg"),
                     np.concatenate([label(img, f"real: {cid} frame {i} {rec}"), label(comp, "scan + robot")], 1), 85)
            # ---- the arm outline over the recording
            idx = np.arange(3, max(3, n - 3), ARM_STEP)
            ds = []
            for s in range(0, len(idx), 8):
                ii = idx[s:s + 8]
                ims = cf.color(ii)
                for j, im in zip(ii, ims):
                    _, lid, _ = robot_render(bd.rr, cf.qc[j], T, K, w, h)
                    m = arm_edge(lid, im)
                    if m is not None:
                        ds.append(m)
            arm[f"{cid} {rec}"] = dict(median_px=round(float(np.median(ds)), 2) if ds else None, frames=len(ds),
                                       of=int(len(idx)))
            if ds:
                arm_cam.append(float(np.median(ds)))
            log(f"  {cid} {rec}: arm outline {arm[f'{cid} {rec}']}")
        arm[cid] = round(float(np.median(arm_cam)), 2) if arm_cam else None

    # ---- the real outlines: the parts are matched over all views together, then drawn
    against = None
    if ol is not None:
        against, match = score_outlines(shots, parts, objects)
        real_of = {i: n for n, i in match.items() if i is not None}
        for s, v, rv in zip(shots, views, against["views"]):
            s["match"] = match
            # by part, as readers of metrics.json know it; what no part stands for is in `outlines` alone
            v["objects"] = {parts[i]["name"]: dict(rv["objects"][real_of[i]], real=real_of[i]) if real_of.get(i) in rv["objects"]
                            else dict(iou=None, why="no real object's outline in this view belongs to it") for i in objects}
            masks = {n: (s["real"][n] & ~s["ignore"],
                         (s["pid"] == match[n]) & ~s["ignore"] if match[n] is not None else np.zeros_like(s["ignore"]))
                     for n, r in rv["objects"].items() if r["iou"] is not None}
            draw(s["tag"], s["img"], s["rimg"], masks, {n: dict(name=n) for n in masks}, rv["objects"], s["view"], "real")
        for name in against["objects"]:
            object_sheet(name, shots, against, os.path.join(out, "objects", f"sheet_{name}.jpg"))
        against = dict(path=ol["path"], sha256=ol["sha256"], **against)

    # ---- the orbit: head height around the objects (or the support's middle), the 12-03 v7 look
    if orbit_frames > 0:
        sel = [parts[i]["V"] for i in objects] or [p["V"] for p in parts if p["name"] == "support"] or [parts[0]["V"]]
        centre = np.concatenate(sel).mean(0).astype(float)
        q = next((cf.qc[len(cf.qc) // 2] for cf in bd.frames if len(cf.qc)), np.zeros(6))
        start = next((np.linalg.inv(cf.cam.T_color_base())[:3, 3] - centre for cf in sorted(bd.frames, key=lambda c: c.cam.id)
                      if cf.fixed), np.array([1.0, 0, 0]))
        W_, H_ = 1920, 1080
        f_ = 0.5 * W_ / np.tan(np.radians(60.0) / 2)
        Ko = np.array([[f_, 0, W_ / 2 - 0.5], [0, f_, H_ / 2 - 0.5], [0, 0, 1]])
        frames = [look.render(T, Ko, W_, H_, q=q, ss=2) for T in head_orbit(centre, look.up, start, orbit_frames)]
        step = max(1, len(frames) // 12)
        sheet = [cv2.resize(f, (480, 270), interpolation=cv2.INTER_AREA) for f in frames[::step][:12]]
        while len(sheet) % 4:
            sheet.append(np.zeros_like(sheet[0]))
        rows = [np.concatenate(sheet[r:r + 4], 1) for r in range(0, len(sheet), 4)]
        save(os.path.join(out, "orbit_contact.jpg"), np.concatenate(rows, 0), 90)
        for k in range(0, len(frames), max(1, len(frames) // 8)):
            save(os.path.join(out, "orbit", f"orbit_{k:03d}.jpg"), frames[k], 90)
        if video:
            write_video(os.path.join(out, "orbit.mp4"), frames, 30)

    # ---- summary
    per_obj = {}
    for v in views:
        for name, r in v["objects"].items():
            if r.get("iou") is not None:
                per_obj.setdefault(name, []).append((v["view"], r["iou"]))
    obj_sum = {}
    for i in objects:
        name = parts[i]["name"]
        lst = per_obj.get(name, [])
        obj_sum[name] = dict(label=parts[i]["label"], tag=parts[i]["tag"], views=len(lst),
                             min_iou=min(x for _, x in lst) if lst else None,
                             median_iou=round(float(np.median([x for _, x in lst])), 4) if lst else None,
                             worst_view=min(lst, key=lambda t: t[1])[0] if lst else None)
    # an object no Femto view sees robot-free (under the arm's ignore, or out of frame) cannot be scored: it is listed,
    # not counted, and the gate needs at least one scored object
    scored = {k: v for k, v in obj_sum.items() if v["min_iou"] is not None}
    unscored = {k: [r.get("why") for v in views for n2, r in v["objects"].items() if n2 == k] for k in obj_sum
                if k not in scored}
    ok = against["ok"] if against else bool(scored) and all(s["min_iou"] >= IOU_GATE for s in scored.values())
    man = sc.manifest
    stages = (man.get("scores") or {}).get("recon_scan_build_s") or {}
    build_s = round(sum(stages.values()), 1) if stages else None   # every stage before the file was written
    m = dict(scan=os.path.abspath(scan), scan_id=sc.scan_id, scan_bytes=sc.total_bytes, calib=os.path.abspath(calib),
             registration={k: dict(applied=r.get("applied"), rotation_deg=r.get("rotation_deg"),
                                   shift_mm=r.get("shift_mm")) for k, r in reg.items()},
             recordings=[os.path.abspath(r) for r in recordings], iou_gate=IOU_GATE, views=views, arm_outline_px=arm,
             objects=obj_sum, recon_scan_build_s_before_export=build_s, stages_s=stages,
             evaluate_s=round(time.perf_counter() - t0, 1),
             reference=REF_OUTLINES if against else REF_SCAN, **(dict(outlines=against) if against else {}),
             summary=dict(ok=ok, reference=REF_OUTLINES if against else REF_SCAN,
                          **(dict(outlines={k: v["min_iou"] for k, v in against["objects"].items()},
                                  surplus_parts=against["surplus_parts"]) if against else {}),
                          objects={k: v["min_iou"] for k, v in scored.items()},
                          unscored={k: dict(tag=obj_sum[k]["tag"], why=sorted({w for w in ws if w})) for k, ws in unscored.items()},
                          arm_outline_px={k: v for k, v in arm.items() if " " not in k},
                          scan_mb=round(sc.total_bytes / 1e6, 2), recon_scan_build_s_before_export=build_s))
    with open(os.path.join(out, "metrics.json"), "w") as f:
        json.dump(m, f, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
    log(json.dumps(m["summary"], indent=1))
    return m
