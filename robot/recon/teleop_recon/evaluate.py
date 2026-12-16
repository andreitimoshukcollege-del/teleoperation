"""Scores a scan file against the recordings it was built from (the S0 gate figures) and draws the images to look at.

    objects   per object part, per fixed (Femto) colour view, the IoU of the part's visible silhouette (the pixels where
              it is front-most among all the scan's parts) against a SAM 2.1 mask of the real frame, prompted with the
              silhouette's box (padded) and its innermost point. Views: each recording's own robot-free plate, and one
              raw frame per recording that no plate used (held out). The robot is rendered and its pixels are ignored.
    arm       the arm outline: the posed URDF's proximal and distal links' silhouette boundary against the green arm's
              boundary in the real frames (median px; robot/recon/CALIBRATION.md's definition, ported from the spike).
    images    side-by-sides (real | scan + robot), object overlays (SAM in green, scan in magenta), orbit frames and an
              orbit video around the workspace.

metrics.json holds every figure; summary.ok is true when every object reaches IOU_GATE in every Femto view it is seen in.
The figures say how well the scan matches the camera frames, under the calibration given; they are not a held-out test of
the calibration.
"""
import json
import os
import time

import cv2
import numpy as np
import torch

from .device import DEV
from . import raster, robotmask as rm, scan_file
from .build import Build, vertex_normals, PLATE_FRAMES

IOU_GATE = 0.85
ARM_LINKS = (2, 3)          # urdf.LINKS: proximal_link, distal_link
ARM_STEP = 10
MIN_VIS_PX = 40             # a part with fewer visible, robot-free pixels than this is not scored in that view
MIN_VIS_SHARE = 0.5         # ... or with less than this share of its silhouette free of the robot
BOX_PAD_PX = 4
BOX_PAD_SHARE = 0.1
BG = (40, 40, 40)


# ----------------------------------------------------------------------------------------------------------- the scan
def decode_parts(sc):
    out = []
    for p in sc.parts:
        V = np.asarray(p.positions, np.float32).reshape(-1, 3)
        F = np.asarray(p.indices, np.int64).reshape(-1, 3)
        UV = np.asarray(p.uvs, np.float32).reshape(-1, 2)
        tex = cv2.imdecode(np.frombuffer(p.texture_png, np.uint8), cv2.IMREAD_COLOR)[..., ::-1]
        out.append(dict(name=p.name, label=p.label, tag=p.tag, V=V, F=F, UV=UV, tex=np.ascontiguousarray(tex)))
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


def green(im):
    h = cv2.cvtColor(im, cv2.COLOR_RGB2HSV)
    g = ((h[..., 0] > 40) & (h[..., 0] < 90) & (h[..., 1] > 90) & (h[..., 2] > 50)).astype(np.uint8)
    return cv2.morphologyEx(g, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0


def arm_edge(lid, img, border=25, trunc=20.0, min_pts=150):
    """Median distance (px) from the rendered arm links' outer boundary to the real green arm's boundary, or None."""
    sil = (lid >= 0).astype(np.uint8)
    bnd = (sil > 0) & (cv2.erode(sil, np.ones((3, 3), np.uint8), borderType=cv2.BORDER_CONSTANT, borderValue=0) == 0)
    bnd &= np.isin(lid, ARM_LINKS)
    bnd[:border] = bnd[-border:] = False
    bnd[:, :border] = bnd[:, -border:] = False
    G = green(np.ascontiguousarray(img))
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


def draw_overlay(img, masks, parts, res, title):
    out = img.copy()
    for i, (m, v) in masks.items():
        for mask, col in ((m, (60, 230, 60)), (v, (230, 40, 230))):
            cs, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
            cv2.drawContours(out, cs, -1, col, 1)
        ys, xs = np.nonzero(v)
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


def zoom_objects(img, rimg, masks, parts, res, path_stem, pad=14, scale=4):
    """One zoomed crop per scored object: the real image with SAM's outline (green) and the scan's (magenta), beside
    the scan's render of the same crop."""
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
            cs, _ = cv2.findContours(mb, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
            cv2.drawContours(big[0], cs, -1, col, 1)
        save(f"{path_stem}_{parts[i]['name']}.jpg", label(np.concatenate(big, 1), f"{parts[i]['name']} {res[i]['iou']:.3f}"))
    if masks:  # the masks themselves, for checking a score offline
        np.savez_compressed(f"{path_stem}_masks.npz", **{f"{parts[i]['name']}_{k}": x for i, (m, v) in masks.items()
                                                       for k, x in (("sam", m), ("scan", v))})


def label(im, text):
    im = np.ascontiguousarray(im).copy()
    cv2.putText(im, text, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)
    return im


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


def evaluate(scan, recordings, calib, out, jlogs=None, takes_root=None, heldout_frames=None, orbit_frames=72,
             video=True, registration=True, log=print):
    t0 = time.perf_counter()
    os.makedirs(out, exist_ok=True)
    for sub in ("sidebyside", "objects", "objects/zoom", "orbit"):
        os.makedirs(os.path.join(out, sub), exist_ok=True)
    sc = scan_file.load(scan)
    parts = decode_parts(sc)
    objects = [i for i, p in enumerate(parts) if p["name"].startswith("object_")]
    log(f"scan {sc.scan_id}: {len(parts)} parts ({len(objects)} objects), {sc.total_bytes / 1e6:.2f} MB")
    bd = Build(recordings, calib, None, jlogs=jlogs, takes_root=takes_root, allow_failed_calib=True, log=log)
    bd.load()
    reg = (sc.manifest.get("registration") or {}) if registration else {}
    bd.apply_registration(reg)       # the poses the scan was built with: the scan is in their frame
    if reg:
        log(f"registered poses from the scan: {sorted(k for k, r in reg.items() if r.get('applied'))}")
    scene = SceneRaster(parts)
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

    views, arm = [], {}
    for cid, cfs in sorted(by_cam.items()):
        arm_cam = []
        for k, cf in enumerate(cfs):
            rec = os.path.basename(cf.rec)
            K, w, h = cf.cam.color.K, cf.cam.color.w, cf.cam.color.h
            T = cf.cam.T_color_base()
            # ---- the recording's own plate
            pl = bd.plate_of([cf])
            d, pid, rimg = scene.render(T, K, w, h)
            ignore = ~pl["valid"]
            res, masks = score_view(sam, pl["img"], pid, ignore, objects)
            views.append(dict(view=f"{cid} plate {rec}", camera=cid, recording=rec, kind="plate",
                              frames=pl["frames"], objects={parts[i]["name"]: r for i, r in res.items()}))
            tag = f"{cid}_{k}_plate"
            ov = draw_overlay(pl["img"], masks, parts, res, f"{cid} plate {rec}")
            save(os.path.join(out, "objects", f"{tag}.jpg"), np.concatenate(crop_around([ov, rimg], masks), 1))
            zoom_objects(pl["img"], rimg, masks, parts, res, os.path.join(out, "objects", "zoom", tag))
            save(os.path.join(out, "sidebyside", f"{tag}.jpg"),
                 np.concatenate([label(pl["img"], f"real: {cid} plate {rec}"), label(rimg, "scan")], 1), 85)
            # ---- a held-out raw frame
            n = len(cf.color_t)
            used = np.union1d(pl["used"][cf.name], build_used.get(cf.name, []))
            want = heldout_frames[min(k, len(heldout_frames) - 1)] if heldout_frames else None
            i = heldout_index(n, used, want)
            if i is not None:
                img = cf.color([i])[0]
                rd, lid, shade = robot_render(bd.rr, cf.qc[i], T, K, w, h)
                spd = rm.tip_speed(bd.robot, cf.joints, cf.color_t[[i]] + cf.t_color_used)
                rob_t = torch.as_tensor(np.isfinite(rd)[None], device=DEV)
                r = rm.grow_px(K, torch.as_tensor(rd[None], device=DEV), spd)[0]
                ignore = rm.dilate(rob_t, r + 4)[0].cpu().numpy()
                res, masks = score_view(sam, img, pid, ignore, objects)
                views.append(dict(view=f"{cid} frame {i} {rec} (held out)", camera=cid, recording=rec, kind="raw",
                                  frame=i, objects={parts[j]["name"]: rr_ for j, rr_ in res.items()},
                                  arm_edge_px=arm_edge(lid, img)))
                tag = f"{cid}_{k}_f{i}"
                ov = draw_overlay(img, masks, parts, res, f"{cid} frame {i} {rec} (held out)")
                save(os.path.join(out, "objects", f"{tag}.jpg"), np.concatenate(crop_around([ov, rimg], masks), 1))
                zoom_objects(img, rimg, masks, parts, res, os.path.join(out, "objects", "zoom", tag))
                comp = composite(rimg, d, rd, shade)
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

    # ---- the orbit around the objects (or the support's middle)
    if orbit_frames > 0:
        sel = [parts[i]["V"] for i in objects] or [p["V"] for p in parts if p["name"] == "support"] or [parts[0]["V"]]
        centre = np.concatenate(sel).mean(0).astype(float)
        q = next((cf.qc[len(cf.qc) // 2] for cf in bd.frames if len(cf.qc)), np.zeros(6))
        Ko = np.array([[700.0, 0, 479.5], [0, 700.0, 359.5], [0, 0, 1]])
        frames = []
        for T in orbit_poses(centre, orbit_frames):
            d, _, img = scene.render(T, Ko, 960, 720)
            rd, _, shade = robot_render(bd.rr, q, T, Ko, 960, 720)
            frames.append(composite(img, d, rd, shade))
        step = max(1, len(frames) // 12)
        sheet = [cv2.resize(f, (480, 360), interpolation=cv2.INTER_AREA) for f in frames[::step][:12]]
        while len(sheet) % 4:
            sheet.append(np.zeros_like(sheet[0]))
        rows = [np.concatenate(sheet[r:r + 4], 1) for r in range(0, len(sheet), 4)]
        save(os.path.join(out, "orbit_contact.jpg"), np.concatenate(rows, 0), 88)
        for k in range(0, len(frames), max(1, len(frames) // 8)):
            save(os.path.join(out, "orbit", f"orbit_{k:03d}.jpg"), frames[k], 88)
        if video:
            vw = cv2.VideoWriter(os.path.join(out, "orbit.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 24, (960, 720))
            for f in frames:
                vw.write(np.ascontiguousarray(f[..., ::-1]))
            vw.release()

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
    ok = bool(scored) and all(s["min_iou"] >= IOU_GATE for s in scored.values())
    man = sc.manifest
    stages = (man.get("scores") or {}).get("recon_scan_build_s") or {}
    build_s = round(sum(stages.values()), 1) if stages else None   # every stage before the file was written
    m = dict(scan=os.path.abspath(scan), scan_id=sc.scan_id, scan_bytes=sc.total_bytes, calib=os.path.abspath(calib),
             registration={k: dict(applied=r.get("applied"), rotation_deg=r.get("rotation_deg"),
                                   shift_mm=r.get("shift_mm")) for k, r in reg.items()},
             recordings=[os.path.abspath(r) for r in recordings], iou_gate=IOU_GATE, views=views, arm_outline_px=arm,
             objects=obj_sum, recon_scan_build_s_before_export=build_s, stages_s=stages,
             evaluate_s=round(time.perf_counter() - t0, 1),
             summary=dict(ok=ok, objects={k: v["min_iou"] for k, v in scored.items()},
                          unscored={k: dict(tag=obj_sum[k]["tag"], why=sorted({w for w in ws if w})) for k, ws in unscored.items()},
                          arm_outline_px={k: v for k, v in arm.items() if " " not in k},
                          scan_mb=round(sc.total_bytes / 1e6, 2), recon_scan_build_s_before_export=build_s))
    with open(os.path.join(out, "metrics.json"), "w") as f:
        json.dump(m, f, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
    log(json.dumps(m["summary"], indent=1))
    return m
