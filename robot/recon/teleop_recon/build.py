"""The scan build (ADR 0040 amendment 3 items 1, 4 and 5): recordings + calibration -> one scan file.

    load       the rig (calibration file), the robot (URDF, joint offsets, fitted gripper), every camera's frames
    fuse       depth per camera in batches: filters, the robot out by kinematics, interference gate, TSDF
    plates     each fixed camera's robot-free median colour (and median depth, for the fits)
    keyframes  wrist colour frames taken while the arm was slow, spread over viewpoints
    mesh       marching cubes, then planes; the largest horizontal one within reach is the support surface
    objects    clusters above it, then a SAM 2.1 mask per object in every view, prompted from and kept to the pixels the
               view shows (not the robot's), refined
    fit        shape families per object; a shape replaces the measured mesh only if it passes the held-out test, else
               the visual hull or the measured mesh, whose open edges hang walls down to its plane; a platform's shape
               or hull keeps the measured surface of what stands on it with no object of its own (on_top)
    texture    one atlas, each surface from its best view; texels no view saw are marked completed, and a fitted
               shape's are filled from its seen sides around it (texture.object_fill)
    export     the scan file (v1 through S2's writer, else the v0 folder) with its manifest

No scene priors: no table rectangle, no object sizes, places or colours. The workspace box is in the robot's base frame
and its height is measured from the support surface found here.

Timings per stage go to the manifest as recon_scan_build_s (from frames on disk to the written file).
"""
import functools
import json
import os
import socket
import subprocess
import sys
import time
import traceback
from concurrent.futures import Future, ThreadPoolExecutor
from datetime import datetime, timezone

import numpy as np
import torch
import cv2
from scipy.spatial import cKDTree, Delaunay

from .device import DEV, sync, seed_all, kernel_family, gpu_error, optional, parallel
from . import armfix, calib_io, depth as dp, depthcheck, raster, robotmask as rm, surfaces as sf, objects as ob, piles, stack, texture as tx
from . import export, dish, divide, heldout, hollow, hull, lasttry, levels, pair as pr, register as rg, rests, fill, handle, room, sharp, checkpoints, obstacles as obst, naming, prim, solids, turned, twoviews
from . import armdepth as ad, armplace, ball, boards, fitpool, keep as kp, low, standing, surroundings as surr, thinparts, tableoutline, tablesides, tripod, twice, wirekeep, wirestep
from .second import state
from .fusion import TSDF
from .geom import inv, plane_basis
from .inputs import load_frames
from .prim import NARROW_FX, WIDE_FX, PinView, plane_frame, flying_free, describe
from .sam import Ahead, Sam
from .twin import ROBOT as ROBOT_TWIN
from .urdf import Robot, MOTORS, REPO_URDF, GRIPPER_MODEL

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_PROFILE = os.path.normpath(os.path.join(HERE, "..", "..", "..", "core", "RobotProfiles", "jetrover.json"))
ROLES = ("base_yaw", "proximal", "distal", "wrist", "roll", "gripper")

# workspace box (base frame, ADR 0040 amendment 2): x and y absolute, height above the support surface
BOX_X = (-0.10, 0.70)
BOX_Y = (-0.50, 0.50)
BOX_H = (-0.015, 0.50)    # from just under the support (dips, its noise) up: nothing below it is workspace
FUSE_Z = (-0.45, 0.55)     # the generous box fused before the support surface is known
VOXEL = 0.005
BATCH = 24
SLOW_MPS = 0.05            # wrist keyframes: tip slower than this
MAX_KEYFRAMES = 48
PLATE_FRAMES = 40
MEDIAN_FRAMES = 60
STEADY_M, STEADY_REL = 0.015, 0.02  # a frame agrees with the median depth within this (median_steady)
DEPTH_PX_GROW = 2         # a seed's raw depth points, projected, dilated by this many px (fit_inputs)
HELD_DEPTH_FRAMES = 30   # each fixed camera's frames between the median's, for the part choice (depthcheck)
SPLIT_MIN_FRAMES = 4     # a fixed camera with this many depth frames, and too few for the spread above to leave any
                         # between the median's (n < MEDIAN_FRAMES + 2), splits them: even frames to the median, odd to the
                         # held-out depth. Without it a still under 62 frames has no held-out depth and the part choice falls
                         # back to the fixed-view silhouette test, which favours the hull. The still-length study
                         # (recon-scan s0-build look/still-length, 2026-12-17, ADR 0040 amendment 5 item 4): 30 frames split
                         # this way kept the 100-frame still's part choices (books measured, teal box shape) within noise.
PAIR_FRAMES = 25           # pair: colour and depth frames per fixed camera in the still scene's medians
PAIR_MIN_FRAMES = 8        # ... and at least this many of each, or the pair is not measured
PAIR_STILL_DEG = 1.0       # ... from the longest time in which no joint moved more than this
PAIR_MOVED_DEG, PAIR_MOVED_MM = 2.0, 25.0   # a re-scan warns when a camera moved this far since the pair was measured
PAIR_OUTLINE_FRAMES = 3    # frames per fixed camera and recording that check the arm's outline after a correction
ARM_PAIR_DEG, ARM_PAIR_M = 0.75, 0.004     # how wrong the pair is when the arm camera's pictures tell it: the median of 24 made-up tables with known places (pair_by_arm)
PAIR_OUTLINE_PX = 4.3      # ... and the limit that warns
PAIR_KEPT = "the fixed cameras' poses were not corrected against each other"
PAIR_OFF = "the arm's outline is off after the correction"
ARM_UNUSED = "the arm camera's depth was not used"
REG_FRAMES = 16            # register: depth frames per recording in a fixed camera's static median
REG_RANGE_M = 2.5          # ... and its points up to this far from the camera
WEIGHT_MIN = 3.0           # mesh where the fused weight reaches this (about three good observations)
PROPOSAL_WEIGHT_MIN = 1.0  # what stands on a platform is searched for in the fused surface down to this weight: a small
                           # thin object on top of others (the 12-15 T block) is seen by few frames and few voxels
RESIDUAL_TRIS = 80_000
CARVE_FRAMES = 120                      # arm readings sampled for the swept-volume carve
CARVE_ABOVE_M = 0.01                    # never carve the support itself
LAB_INNER_PX = 2                        # texturing: an object's colour from its mask eroded by this
LAB_SHARP_PX = 1                        # ... from its sharp outline (sharp.py), whose border is finer, by this if the mask agrees
LAB_BAND_PX = 3                         # ... and nothing (object or table) from this close outside a mask
LAB_DEPTH_M = 0.025                     # ... a mask's hole is the object's where the depth agrees with its shape to this (the
                                        # Femtos read plastic 6-16 mm too far away)
LAB_SEAM_PX = 5                         # ... a strip up to twice this wide between its mask and that of what it stands on is its
                                        # own (a wider one is a hole like any other)
LAB_SEAM_M = 0.015                      # ... where the depth agrees to this: past a shape that is too large it lies further back
LAB_POSE_M = {True: 0.010, False: 0.015}    # ... an arm frame's pose may be off by this: checked against the fixed cameras
                                        # (armfix.BAD_MM), or not
LAB_AGREE = 0.5                         # ... and its mask paints an object only at this overlap with the drawn outline
                                        # (a small hull is rough: at a right pose the 12-20 ball and T reach 0.55-0.7)
LOOSE_M = 0.008                         # ... what a fixed camera's depth has this high over a platform's level, in patches of
LOOSE_MIN_PX = 12                       # ... this many pixels, stands on it: if it is no part, its pixels are not the cover's
LOOSE_FOOT_M = 0.015                    # ... with any hole in the cover's mask this near: white plastic reads up to 16 mm
                                        # too far away, so the foot of a thing lies in the cover by its depth
LOOSE_SPILL_M = 0.03                    # ... (the depth climbs this far from an object's foot with nothing there)
ROBOT_TOUCH_M = 0.03                    # base_link vertices this close to the support are where the robot stands
SHAPE_SKIN_M = 0.015                    # measured faces this close to an accepted shape belong to it
ARM_BOX_PX = 640                        # a longer thing in the arm's picture gains nothing from a crop
RING_TABLE_M = 0.012                    # a raw surface kept as a part: lower than this round its footprint is the table's reading,
RING_CLEAR_M = 0.006                    # ... and only what stands this much higher there is the thing's
RING_OUTLINE = 0.8                      # an outline with this much of the surface over the footprint cuts the rest
LONE_FILL = 0.5                         # an object with one outline in all: the measured surface fills it to this IoU, or
                                        # it is no object (cable gap, books' shadow: 0.14-0.39)
DIP_FLAT_M, DIP_FADE_M = 0.005, 0.035   # a lowered object base carries the support down with it: flat to 5 mm past
                                        # the footprint, back to the plane 35 mm further out
DENT = 0.2                              # an object whose outline has a dent this large (dent) is no box, cylinder or other
                                        # shape the fit knows: with few outlines its solids are tried before a fit. The
                                        # convex objects of three scenes have up to 0.12, a T 0.23, a ball on a foot 0.59
TEXEL = {"object": 0.002, "support": 0.003, "scene": 0.003}
CHASSIS_MARGIN_M = 0.04                 # wrist keyframes: the chassis (base_link, turntable) masked with this margin
RESIDUAL_MIN_M2 = 0.002                 # the measured scene: pieces smaller than this are dropped,
RESIDUAL_MIN_WIDTH_M = 0.03             # ... and strips narrower than this on average (area over half the perimeter)
SKIRT_MIN_H_M = 0.004                   # a measured object's open edges higher than this above its plane hang a wall down
ON_TOP_MIN_M2 = 0.0004                  # what stands on a platform without an object of its own (the 12-18 toy on the
ON_TOP_MIN_H_M = 0.01                   # ... books: two 3.8 cm^2 clusters, under objects.MIN_AREA) stays on the platform's
                                        # part, in pieces at least this big and reaching this high above its level
ON_TOP_BODY = 0.5                       # ... and facing up over this share of the outline they cover: a scrap of the front of
                                        # something is one steep sheet, and walls down from it make a sliver
PLANE_MIN_M2 = 0.03                     # the measured scene: a flat region at least this big becomes a clean plane patch
PLANE_TOL_M = 0.012                     # ... its points within this of the plane
PLANE_CELL_M = 0.02                     # ... drawn as a grid of cells this size (holes filled, edges smoothed)
SEEN_MIN_PX = 2                         # the measured scene: a face no colour view sees on this many valid pixels (the
                                        # side of a box behind the robot, depth-only geometry) is dropped, not inpainted
RESIDUAL_SPIKE_ROUNDS = 3               # ... after faces hanging off the boundary by two edges are trimmed this often
SCENE_ABOVE_M = 0.25                    # the measured scene: only the bench's own level, faces from this far below to
SCENE_BELOW_M = 0.05                    # ... this far above the support (a column, a wall, a person or a shelf above it
                                        # is the backdrop's; the floor is the room's)
WALL_COS = 0.5                          # ... and faces whose normal is this far from the support's (a wall, a column's
SCENE_WALL_ABOVE_M = 0.03               # ... face) higher than this above it are dropped, plane or not: tall slabs
                                        # beside the arm hide the bench behind them in the operator's view


def depth_split(n, fixed):
    """(median frames, held-out frames) of a camera's n depth frames: indices into them. The median takes up to
    MEDIAN_FRAMES spread over the recording; a fixed camera's held-out depth (depthcheck) takes up to HELD_DEPTH_FRAMES
    between them. A fixed camera with SPLIT_MIN_FRAMES <= n < MEDIAN_FRAMES + 2 gives the median its even frames and the
    held-out depth the odd ones the spread lands on (all of them at n <= HELD_DEPTH_FRAMES). Wrist cameras: no
    held-out frames.
    The held-out count is NOT monotonic in n. From n = MEDIAN_FRAMES + 2 the median takes 60 frames spread over the
    recording, and the held-out frames are only those of the 30-point spread that miss them:
        n          30  59  60  61  62  64  70  80  90  100  120  140  200
        held out   15  29  16  14   1   2   4   6  11   12    9   16   19
    The re-scan default (70 frames) rests on 4 held-out frames per camera; the still-length study measured that N = 70
    passes the accuracy gate under exactly this rule. Changing it changes every scan, full scans included (docs/later.md:
    the proposal to hold out every non-median frame up to HELD_DEPTH_FRAMES, and the checks it needs)."""
    sub = np.unique(np.linspace(0, n - 1, min(n, MEDIAN_FRAMES)).round().astype(int))
    if not fixed:
        return sub, np.zeros(0, int)
    if SPLIT_MIN_FRAMES <= n < MEDIAN_FRAMES + 2:
        sub = np.arange(0, n, 2)
    hsub = np.setdiff1d(np.unique(np.clip(np.round(np.linspace(0, n - 1, min(n, HELD_DEPTH_FRAMES)) +
                                                    (n - 1) / (2 * max(len(sub), 1))), 0, n - 1).astype(int)), sub)
    return sub, hsub


class Timer:
    def __init__(self, log):
        self.s, self.log, self.t0 = {}, log, time.perf_counter()

    def __call__(self, name):
        tm = self

        class _C:
            def __enter__(self):
                sync()
                self.t = time.perf_counter()
                tm.log(f"[{name}]")

            def __exit__(self, *a):
                sync()
                tm.s[name] = round(tm.s.get(name, 0.0) + time.perf_counter() - self.t, 2)
                tm.log(f"[{name}] {tm.s[name]:.1f} s")
        return _C()

    def total(self):
        return round(time.perf_counter() - self.t0, 2)


def profile_zeros(path):
    """{motor id: zeroOffsetRadians in degrees} from the robot profile in force when the readings were taken
    (default: the repo's core/RobotProfiles/jetrover.json). A missing profile is an error, not zeros: the headset takes
    each joint's effective zero as profile_zero - offset, so a silent 0 shows the whole profile zero as an offset."""
    from .scan_file import profile_zeros_deg
    if not path or not os.path.isfile(path):
        raise FileNotFoundError(f"robot profile not found: {path!r} (pass --profile, the profile in force at capture)")
    return profile_zeros_deg(path)


def vertex_normals(V, F):
    fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    vn = np.zeros_like(V)
    np.add.at(vn, F.ravel(), np.repeat(fn, 3, 0))
    n = np.linalg.norm(vn, axis=1, keepdims=True)
    bad = n[:, 0] < 1e-15
    vn = vn / np.maximum(n, 1e-15)
    vn[bad] = [0, 0, 1.0]
    return vn


def submesh(V, F, keep_faces):
    Fk = F[keep_faces]
    used, inv_ = np.unique(Fk, return_inverse=True)
    return V[used], inv_.reshape(-1, 3), used


def drop_small_components(V, F, min_faces=200):
    import open3d as o3d
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(V), o3d.utility.Vector3iVector(F))
    lab, cnt, _ = m.cluster_connected_triangles()
    lab, cnt = np.asarray(lab), np.asarray(cnt)
    return cnt[lab] >= min_faces


def decimate(V, F, target):
    if len(F) <= target:
        return V, F
    import open3d as o3d
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(V), o3d.utility.Vector3iVector(F))
    m = m.simplify_quadric_decimation(int(target))
    m.remove_degenerate_triangles()
    m.remove_unreferenced_vertices()
    return np.asarray(m.vertices), np.asarray(m.triangles).astype(np.int64)


def boundary_edges(F):
    E = np.sort(np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]), 1)
    u, inv_, c = np.unique(E, axis=0, return_inverse=True, return_counts=True)
    return u[c == 1], (c[inv_] == 1).reshape(3, -1).T          # boundary edges, per face which of its edges are


def skirt(V, F, plane, min_h=SKIRT_MIN_H_M):
    """(V, F) of a measured object's fused surface (the fallback when neither a shape nor the hull is kept) with a wall
    hung from each open edge down to the object's plane, wound like the surface: the sides no camera saw become walls
    under the edge's outline instead of an opening, so no view sees into the object or through it to the table. An
    edge within min_h of the plane at both ends (the surface already reaches the table there) gets none."""
    n, d = np.asarray(plane[0], float), float(plane[1])
    F = np.asarray(F, np.int64)
    if not len(F):
        return V, F
    _, fb = boundary_edges(F)
    Eb = np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]])[fb.T.ravel()]   # as wound in their faces
    h = V @ n + d
    Eb = Eb[(h[Eb[:, 0]] > min_h) | (h[Eb[:, 1]] > min_h)]
    if not len(Eb):
        return V, F
    vb = np.unique(Eb)
    low = np.full(len(V), -1, np.int64)
    low[vb] = len(V) + np.arange(len(vb))
    V2 = np.vstack([V, V[vb] - h[vb, None] * n[None]])
    a, c = Eb[:, 0], Eb[:, 1]
    W = np.concatenate([np.stack([c, a, low[a]], 1), np.stack([c, low[a], low[c]], 1)])
    return V2, np.vstack([F, W])


def unmeasured(s):
    """Seed s was found in the pictures alone (find_standing)."""
    return getattr(s, "colour_only", False)


def raw_yet(s, r):
    """Whether seed s shows its raw surface: no shape was accepted, and none was put in its place."""
    return r["keep"] in ("hull", "measured") and not r.get("union") and getattr(s, "slab", None) is None


def rim(s):
    """The rim of seed s when it is a hollow thing (join_hollow), else None."""
    return getattr(s, "ring", None)


def upright(s):
    """The fit's settings for seed s. A hollow thing's rim is level (hollow.LEVEL_M), so it does not lean; the search for a
    lean follows what sticks out of it at one side, a handle."""
    return dict(upright=True) if rim(s) is not None else None


def dent(sil):
    """The seen background within the convex hull of a fixed camera's outline, as a share of the outline: the largest.
    Every shape the box fit knows is convex, and has none."""
    out = [0.0]
    for v, m, ign in sil:
        if v.group != "wrist" and m.any():
            h = np.zeros(m.shape, np.uint8)
            cv2.fillConvexPoly(h, cv2.convexHull(cv2.findNonZero(m.astype(np.uint8))), 1)
            out.append(float(((h > 0) & ~m & ~ign).sum() / m.sum()))
    return max(out)


def on_top(Vs, Fs, cand, plane, top_m, min_m2=ON_TOP_MIN_M2, min_h=ON_TOP_MIN_H_M, body=ON_TOP_BODY):
    """(V, F, cls, dict) of what stands on a platform with no object of its own, or None: the fused faces `cand` (over
    the platform's footprint, above its level, taken by nothing) in connected pieces at least min_m2 in area that reach
    min_h above the level and have a body (what faces up covers `body` of the piece's outline seen from above; the front of
    a thing alone does not), each closed with walls down to the level (skirt), cls 1 on the walls' new vertices. The
    platform's shape or hull ends at its level (hull.TOP_M), so without this a small thing on it that is no object of its
    own (too small for objects.clusters) would leave the scan with the faces the platform's footprint takes."""
    if not cand.any():
        return None
    n, d = np.asarray(plane[0], float), float(plane[1])
    V, F, _ = submesh(Vs, Fs, cand)
    lab = surr.components(F, len(V))
    nl = int(lab.max()) + 1
    N = 0.5 * np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    A = np.bincount(lab, np.linalg.norm(N, axis=1), nl)
    up = np.bincount(lab, N @ n, nl)
    H = np.full(nl, -np.inf)
    np.maximum.at(H, lab, (V[F] @ n).max(1) + d - top_m)
    good = (A >= min_m2) & (H >= min_h)
    uv = np.stack(plane_basis(n), 1)
    for k in np.nonzero(good)[0]:
        q = (V[F[lab == k]].reshape(-1, 3) @ uv).astype(np.float32)
        good[k] = up[k] >= body * cv2.contourArea(cv2.convexHull(q))
    if not good.any():
        return None
    V, F, _ = submesh(V, F, good[lab])
    n0 = len(V)
    V, F = skirt(V, F, (n, d - top_m))
    cls = np.zeros(len(V), np.uint8)
    cls[n0:] = 1
    return V, F, cls, dict(pieces=int(good.sum()), dropped=int((~good).sum()), faces=int(len(F)),
                           m2=round(float(A[good].sum()), 4))


def join(V, F, cls, extra):
    """One mesh of a part and an extra (V, F, cls) piece."""
    if extra is None:
        return V, F, cls
    V2, F2, c2 = extra[:3]
    return np.vstack([V, V2]), np.vstack([np.asarray(F, np.int64), np.asarray(F2, np.int64) + len(V)]), np.concatenate([cls, c2])


def piece_keep(V, F, min_m2=RESIDUAL_MIN_M2, min_width=RESIDUAL_MIN_WIDTH_M):
    """Per face: is its connected piece at least min_m2 and on average at least min_width wide (area over half the
    perimeter)? Returns the mask and dict(pieces, pieces_kept, dropped_small, dropped_thin)."""
    import open3d as o3d
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(V), o3d.utility.Vector3iVector(F))
    lab = np.asarray(m.cluster_connected_triangles()[0])
    area = 0.5 * np.linalg.norm(np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]), axis=1)
    _, fb = boundary_edges(F)
    el = np.stack([np.linalg.norm(V[F[:, (i + 1) % 3]] - V[F[:, i]], axis=1) for i in range(3)], 1)
    per = (el * fb).sum(1)
    nl = int(lab.max()) + 1
    A = np.bincount(lab, area, nl)
    Pm = np.bincount(lab, per, nl)
    width = A / np.maximum(Pm / 2, 1e-9)
    good = (A >= min_m2) & (width >= min_width)
    return good[lab], dict(pieces=nl, pieces_kept=int(good.sum()), dropped_small=int((A < min_m2).sum()),
                           dropped_thin=int(((A >= min_m2) & (width < min_width)).sum()))


def clean_residual(V, F, min_m2=RESIDUAL_MIN_M2, min_width=RESIDUAL_MIN_WIDTH_M, rounds=RESIDUAL_SPIKE_ROUNDS):
    """The measured scene without its ragged edges and fragments: faces with two boundary edges trimmed (teeth along
    a cut), then connected pieces dropped when small or thin (piece_keep), then the boundary loops smoothed
    (surfaces.smooth_boundary). Returns V, F, dict of counts."""
    st = dict(faces_in=int(len(F)))
    for _ in range(rounds):
        if not len(F):
            break
        _, fb = boundary_edges(F)
        keep = fb.sum(1) < 2
        if keep.all():
            break
        V, F, _ = submesh(V, F, keep)
    st["after_trim"] = int(len(F))
    if len(F):
        good, pst = piece_keep(V, F, min_m2, min_width)
        st.update(pst)
        V, F, _ = submesh(V, F, good)
    if len(F):
        V = sf.smooth_boundary(V, F, iters=6)
    st["faces_out"] = int(len(F))
    return V, F, st


def scene_band(V, F, n, d, above=SCENE_ABOVE_M, below=SCENE_BELOW_M, wall_cos=WALL_COS, wall_above=SCENE_WALL_ABOVE_M):
    """Per face: is its centroid within [-below, above] of the plane n.x + d = 0 (the support), and, when higher than
    wall_above, is it no steeper than a wall (|face normal . n| >= wall_cos)?"""
    n = np.asarray(n, float)
    T = V[F]
    h = T.mean(1) @ n + float(d)
    fn = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
    c = np.abs(fn @ n) / np.maximum(np.linalg.norm(fn, axis=1), 1e-12)
    return (h >= -below) & (h <= above) & ((h <= wall_above) | (c >= wall_cos))


def seen_faces(meshes, F_count, views, min_px=SEEN_MIN_PX, rings=1):
    """Per face of the last mesh in meshes [(V, F)]: does any colour view see it, unoccluded by the others, on at least
    min_px valid pixels? Faces next to a seen face (sharing a vertex, rings times) count as seen, so a sliver the
    plates sample sparsely is kept with its neighbours. views: dicts with img/valid/K/T/w/h."""
    V = np.vstack([m[0] for m in meshes])
    off = np.cumsum([0] + [len(m[0]) for m in meshes[:-1]])
    F = np.vstack([m[1] + o for m, o in zip(meshes, off)]).astype(np.int64)
    first = len(F) - F_count
    cnt = np.zeros(F_count, np.int64)
    for v in views:
        _, tri, _ = raster.render(V, F, v["T"], v["K"], v["w"], v["h"])
        t = tri[0].cpu().numpy()
        ok = (t >= first) & np.asarray(v["valid"], bool)
        cnt += np.bincount(t[ok] - first, minlength=F_count)
    seen = cnt >= min_px
    Fl = meshes[-1][1]
    for _ in range(rings):
        vs = np.zeros(len(meshes[-1][0]), bool)
        vs[Fl[seen].ravel()] = True
        seen = seen | vs[Fl].any(1)
    return seen


def planarize_residual(V, F, rng, min_m2=PLANE_MIN_M2, tol=PLANE_TOL_M, cell=PLANE_CELL_M, max_planes=8,
                       max_rest_tris=None, up=(0.0, 0.0, 1.0), wall_cos=WALL_COS):
    """The measured scene's flat regions (a wall, a column's faces, a cabinet's front) as clean plane patches: each
    plane RANSAC finds (seeded) with at least min_m2 of faces on it becomes a grid of its occupied cells (holes filled,
    completed to its convex hull when solid, boundary smoothed: surfaces.Support), and its raw faces leave the mesh.
    A plane whose normal is further than wall_cos from up (a wall, a column's face) is dropped with its faces instead.
    Returns V, F, cls (0 measured, 1 completed per vertex), dict of what was done."""
    st = dict(planes=[], walls_dropped=[])
    up = np.asarray(up, float) / np.linalg.norm(up)
    if len(F) < 100:
        if max_rest_tris and len(F):
            V, F = decimate(V, F, max_rest_tris)
        return V, F, np.zeros(len(V), np.uint8), st
    N = vertex_normals(V, F)
    planes = sf.ransac_planes(V, N, rng, max_planes=max_planes, tol=tol, min_inliers=200, normal_cos=0.8)
    area = 0.5 * np.linalg.norm(np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]), axis=1)
    gone = np.zeros(len(F), bool)
    outV, outF, outC = [], [], []
    for n, d, inl in planes:
        fin = inl[F].all(1) & ~gone
        a = float(area[fin].sum())
        if a < min_m2:
            continue
        if abs(float(np.asarray(n) @ up)) < wall_cos:
            gone |= fin
            st["walls_dropped"].append(dict(normal=np.round(n, 3).tolist(), faces_m2=round(a, 3)))
            continue
        sp = sf.Support("plane", n, d, V[F[fin]].reshape(-1, 3), cell=cell)
        sp.finish()
        if not (sp.observed | sp.completed).any():
            continue
        Vp, Fp, cp = sp.mesh()
        outV.append(Vp)
        outF.append(Fp)
        outC.append(cp)
        gone |= fin
        st["planes"].append(dict(normal=np.round(n, 3).tolist(), faces_m2=round(a, 3),
                                 patch_m2=round(float((sp.observed | sp.completed).sum() * cell * cell), 3),
                                 solidity=round(sp.solidity, 3)))
    Vr, Fr, _ = submesh(V, F, ~gone)
    cr = np.zeros(len(Vr), np.uint8)
    if (outV or st["walls_dropped"]) and len(Fr):
        Vr, Fr, st["rest"] = clean_residual(Vr, Fr)
    if max_rest_tris and len(Fr):
        Vr, Fr = decimate(Vr, Fr, max_rest_tris)
    cr = np.zeros(len(Vr), np.uint8)
    Vs, Fs, Cs, off = [Vr], [Fr], [cr], len(Vr)
    for Vp, Fp, cp in zip(outV, outF, outC):
        Vs.append(Vp)
        Fs.append(Fp + off)
        Cs.append(cp)
        off += len(Vp)
    return np.vstack(Vs), np.vstack(Fs).astype(np.int64), np.concatenate(Cs), st


COMMIT_OVERRIDE = [None]     # ("client", commit): a warm server's build records its client's commit (warm._set_commit)


def git_commit():
    if COMMIT_OVERRIDE[0] is not None:
        return COMMIT_OVERRIDE[0][1]
    try:
        return subprocess.run(["git", "-C", HERE, "rev-parse", "HEAD"], capture_output=True, text=True,
                              timeout=5).stdout.strip() or None
    except Exception:
        return None


def support_dips(V, support, dips, flat=DIP_FLAT_M, fade=DIP_FADE_M):
    """Lower the support's vertices around each object whose fit put its base below the plane (heldout.lower_base), so
    the table meets the object's bottom instead of hiding it. The plane comes from depth over the whole table; the
    silhouettes of one object can place its bottom a few mm lower. Returns V and the dips for the manifest."""
    V = V.copy()
    meta = []
    if not dips:
        return V, meta
    q = np.stack([(V - support.o) @ support.u, (V - support.o) @ support.v], 1).astype(np.float32)
    off = np.zeros(len(V))
    for hull, dz, name in dips:
        dist = np.array([-cv2.pointPolygonTest(hull, (float(x), float(y)), True) for x, y in q])  # > 0 outside
        w = np.clip(1.0 - (dist - flat) / fade, 0.0, 1.0)
        off = np.minimum(off, dz * w)      # neighbours' dips overlap: the deeper one wins
        meta.append(dict(object=name, dz_mm=round(dz * 1000, 1), vertices=int((w > 0).sum())))
    V += off[:, None] * support.n[None]
    return V, meta


class Build:
    arm_later = ()      # the arm camera's recordings whose depth is lined up after the fixed cameras' (arm_frames)
    pair_path = None    # the file in pair_dir with what is known of the two fixed cameras (pair)
    arm_pictures = None # its slow colour pictures (armplace.Pictures), for that and for the wires
    arm_kept = None     # ... its lined-up frames, for the objects' heights (armdepth.keep)
    state_path = None
    arm_line = None     # ... where it then stood: (armplace.line_up's result, recordings, times, their index, which were used)

    def __init__(self, recordings, calib, out, jlogs=None, takes_root=None, cameras=None, environment="",
                 scan_id=None, fmt=None, allow_failed_calib=False, debug_dir=None, profile=REPO_PROFILE, seed=0,
                 weight_min=WEIGHT_MIN, max_frames=None, calib_notes=(), room=True, surroundings=True, pair_dir=None,
                 wires=True, arm_depth=True, keep_state=None, log=print):
        self.recordings, self.calib_path, self.out = list(recordings), calib, out
        self.calib_notes = list(calib_notes or ())
        self.jlogs, self.takes_root, self.only = jlogs, takes_root, cameras
        self.environment, self.fmt, self.allow_failed = environment, fmt, allow_failed_calib
        self.debug = debug_dir
        self.profile, self.rng, self.weight_min, self.max_frames = profile, np.random.default_rng(seed), weight_min, max_frames
        self.profile_zeros = profile_zeros(profile)  # read now: a missing profile fails before the build
        self.log, self.seed = log, seed
        self.state_path = keep_state        # where what the second pass needs is kept (second/state.py)
        self.drop_state()
        self.warnings = []                  # internal errors a build survived (a fit that raised): manifest, summary
        self.room = room                    # the room beyond the table (floor, backdrop) and LaMa hole filling
        self.surroundings = surroundings    # the fixed cameras' bodies, what stands around the box, the whole table
        self.arm_depth = arm_depth          # the arm camera's depth lined up with the fixed cameras' and joined (armdepth.py)
        self.wires = wires                  # the cables as tubes, from the colour pictures (wirestep.py)
        seed_all(seed)
        self.built = datetime.now(timezone.utc)
        self.scan_id = scan_id or self.built.strftime("%Y-%m-%d-%H%M")
        self.T = Timer(log)
        self.scores = {}
        self.registration = {}
        self.still_depth = {}               # static_cloud()'s, emptied by register(); calibrate's comparison asks without a fit
        self.pair_dir = pair_dir            # where the first build with a calibration leaves its pair result for the later
        if debug_dir:
            os.makedirs(debug_dir, exist_ok=True)

    # ------------------------------------------------------------------------------------------------------ load
    def load(self):
        self.rig = calib_io.load_rig(self.calib_path, REPO_URDF, self.allow_failed)
        w = self.rig.wrist()
        # the Isaac twin draws the URDF's fingers and no wrist camera body; the real robot has the fitted gripper
        twin = self.rig.meta.get("robot") == ROBOT_TWIN
        self.robot = Robot(REPO_URDF, self.rig.offsets_rad, X_depth=w.T_link_depth if w and not twin else None,
                           T_link_color=w.T_link_color if w else None, color_K=w.color.K if w else None,
                           color_size=(w.color.w, w.color.h) if w else None,
                           gripper_model=None if twin else GRIPPER_MODEL)
        self.rr = rm.RobotRaster(self.robot)
        self.rr_w = rm.RobotRaster(self.robot, exclude=rm.wrist_exclude())
        from .urdf import LINKS
        self.rr_base = rm.RobotRaster(self.robot, exclude=[l for l in LINKS if l != "base_link"])
        self.rr_arm = rm.RobotRaster(self.robot, exclude=["base_link"])
        self.rr_chassis = rm.RobotRaster(self.robot, exclude=[l for l in LINKS if l not in ("base_link", "turntable")])
        self.frames = load_frames(self.recordings, self.rig, self.jlogs, self.takes_root, self.only, self.log)
        if not self.arm_depth:
            for cf in self.frames:
                if not cf.fixed:                # as a recording without it
                    cf.depth_t, cf.depth_paths, cf.qd = np.zeros(0), [], np.zeros((0, 6))
        if self.max_frames:
            for cf in self.frames:
                for kind in ("depth", "color"):
                    t = getattr(cf, f"{kind}_t")
                    if len(t) > self.max_frames:
                        k = np.linspace(0, len(t) - 1, self.max_frames).round().astype(int)
                        setattr(cf, f"{kind}_t", t[k])
                        setattr(cf, f"{kind}_paths", [getattr(cf, f"{kind}_paths")[i] for i in k])
                        q = cf.qd if kind == "depth" else cf.qc
                        if kind == "depth":
                            cf.qd = q[k]
                        else:
                            cf.qc = q[k]
        if not any(len(cf.depth_t) for cf in self.frames):
            raise RuntimeError("no depth frames: the scan needs at least one depth camera")
        fixed = sorted({cf.cam.id for cf in self.frames if cf.fixed and len(cf.depth_t)})
        wr = sorted({cf.cam.id for cf in self.frames if not cf.fixed and len(cf.color_t)})
        self.mode = "wrist+fixed" if fixed and wr else ("fixed" if fixed else "wrist")
        self.log(f"  cameras: fixed {fixed}, wrist {wr}: mode {self.mode}")
        kernel_family((self.mode, tuple(fixed), tuple(wr)))     # a warm process drops another setup's kernels

    # ------------------------------------------------------------------------------------------------------ pair
    def pair(self):
        """Measure how far the two fixed cameras' colour poses are apart (pair.py) and move each by half of it, colour,
        depth and plate together. Half each: on 2026-12-20 both then keep their arm outline (3.8 and 2.8 px, limit 4.3)
        and the table its level, which the whole correction on one camera tilts by 2.6-2.9 deg.

        self.registration["pair"]: dict(applied, status, why, cameras, moves {camera id: T (base -> base)}, evidence).
        Any other pair stays as it is, with the reason there, in the calibration's build_notes, the scores and the log.
        Nothing that goes wrong here stops the build.

        With pair_dir the first build that can tell (corrected or agree) writes its result there, and every later one
        with the same calibration (a re-scan) uses it: measured again it would differ by up to about a degree, and the
        scene would jump between re-scans for nothing. A later one only looks whether a camera has moved since, and
        warns: what to do about it is the user's choice (a new calibration). What only the arm camera's pictures told
        (pair_by_arm, marked by_arm) is for the builds without them: one that has them measures and asks anew."""
        fixed = sorted({cf.cam.id for cf in self.frames if cf.fixed and len(cf.depth_t) and len(cf.color_t)})
        if len(fixed) != 2 or self.rig.meta.get("robot") == ROBOT_TWIN:     # the twin's poses are exact
            return
        r = None
        if self.pair_dir:
            self.pair_path = os.path.join(self.pair_dir, f"{calib_io.sha256_file(self.calib_path)}-v{pr.VERSION}.json")
            r = read_pair(self.pair_path, fixed)
            if r and r.get("by_arm") and self.arm_pictures is not None:
                r = None
                optional("pair", lambda: os.remove(self.pair_path), lambda: None, self.warn)    # this scan's re-scans go by this one
        known = r is not None
        if not known:
            try:
                r = self.measure_pair(fixed)
            except Exception as ex:
                if gpu_error(ex) == "cuda":     # a broken context: nothing after this would work either
                    raise
                r = dict(status="refused", why=f"the measurement failed ({type(ex).__name__}: {ex})")
                self.warn("pair", r["why"])
            r = dict(applied=r["status"] == "corrected", method="matches in the still scene (pair.py), half each",
                     cameras=fixed, **{k: v for k, v in r.items() if k not in ("accept", "points", "T_correction")},
                     moves={c: M.round(8).tolist() for c, M in zip(fixed, pr.split(r["T_correction"], 0.5, r["pivot"]))}
                     if r["status"] == "corrected" else {})
            r = json.loads(json.dumps(r, default=_json_default))
            if r["status"] in ("corrected", "agree"):
                self.keep_pair(r)
        r["reused"] = known
        self.registration = {"pair": r}
        self.scores["pair"] = dict(status=r["status"], why=r["why"], reused=known)
        self.log(f"  pair {' and '.join(fixed)}: {r['status']}{', half each' if r['applied'] else ', poses kept'} "
                 f"({r['why']})" + ("; as the first build with this calibration found it" if known else ""))
        if not r["applied"]:
            self.calib_notes.append(f"{PAIR_KEPT}: {r['status']}, "
                                    f"{r['why']}")
        self.apply_registration(self.registration)
        if known:
            r["moved_since"] = self.pair_moved(fixed)
        elif r["applied"]:                  # a re-scan has the same poses: the first build checked them
            r["arm_outline_px"] = self.pair_outline(fixed)

    def keep_pair(self, r):
        """Leave the pair's result r in pair_dir for the re-scans."""
        if self.pair_path:
            try:
                os.makedirs(self.pair_dir, exist_ok=True)
                with open(f"{self.pair_path}.{os.getpid()}.tmp", "w") as f:
                    json.dump(r, f, indent=1)
                os.replace(f.name, self.pair_path)
            except OSError as ex:
                self.warn("pair", f"the result was not kept for the re-scans ({type(ex).__name__}: {ex})")

    def pair_moved(self, fixed):
        """How far the pair is now from the pose an earlier build found (already applied): dict(rotation_deg, shift_mm)
        or dict(unknown=why). Only looks and warns."""
        try:
            r = self.measure_pair(fixed, frames=PAIR_MIN_FRAMES, rounds=pr.CHECK_ROUNDS)
        except Exception as ex:
            if gpu_error(ex) == "cuda":
                raise
            r = dict(status="refused", why=f"{type(ex).__name__}: {ex}")
        deg, mm = r.get("rotation_deg"), r.get("shift_mm")
        # a refusal still tells of a move when most of the matches agree on it and it is more than a part of them makes; a few
        # matches, which only the tables' own tilt turns into an answer, never do
        if deg is None or r["inliers"] < pr.MIN_MATCHES or (r["status"] == "refused" and not (
                r["inlier_share"] >= pr.MIN_INLIER_SHARE
                and (deg > r["leave_out_deg"] or mm > r["leave_out_mm"]))):
            self.log(f"  pair: can't tell whether a camera moved since the first build ({r['why']})")
            return dict(unknown=r["why"])
        self.log(f"  pair: {deg:.2f} deg, {mm:.1f} mm from what the first build found")
        if deg > PAIR_MOVED_DEG or mm > PAIR_MOVED_MM:
            self.warn("pair", f"a fixed camera seems to have moved since the first scan with this calibration ({deg:.1f} "
                              f"deg, {mm:.0f} mm): calibrate again; this scan uses the first one's poses")
        return dict(rotation_deg=deg, shift_mm=mm)

    def pair_outline(self, fixed, moved=None):
        """{camera id: evaluate's arm outline (px, median over a few frames of each recording) at the corrected poses, None
        without an arm in the picture}; warns above PAIR_OUTLINE_PX. The arm is what each camera was calibrated on,
        and no part of the pair's measurement. moved {camera id: T (base -> base)}: only looks, as if they were moved so."""
        from .evaluate import arm_edge, robot_render
        out = {}
        try:
            for c in fixed:
                recs = []
                for cf in (cf for cf in self.frames if cf.cam.id == c and len(cf.color_t)):
                    idx = plate_index(len(cf.color_t))
                    idx = idx[np.unique(np.linspace(0, len(idx) - 1, PAIR_OUTLINE_FRAMES + 2).round().astype(int))[1:-1]]
                    k = cf.cam.color
                    px = [arm_edge(robot_render(self.rr, cf.qc[i], cf.cam.T_color_base() @ inv((moved or {}).get(c, np.eye(4))), k.K, k.w, k.h)[1], im)
                          for i, im in zip(idx, cf.color(idx))]
                    px = [p for p in px if p is not None]
                    recs += [float(np.median(px))] if px else []
                out[c] = round(float(np.median(recs)), 2) if recs else None
        except Exception as ex:
            if gpu_error(ex) == "cuda":
                raise
            self.log(f"  pair: arm outline not measured ({type(ex).__name__}: {ex})")
            return None
        if moved is not None:
            return out
        self.log(f"  pair: arm outline {out} px")
        if any(p is not None and p > PAIR_OUTLINE_PX for p in out.values()):
            self.warn("pair", f"{PAIR_OFF} ({out} px, limit {PAIR_OUTLINE_PX})")
        return out

    def measure_pair(self, fixed, frames=PAIR_FRAMES, **kw):
        """pair.measure() on both cameras' medians over the longest time the arm stood still in one recording, the robot
        not masked: where it stands it is good evidence. A re-scan comes here too (to look whether a camera moved, or to
        measure when no result is kept), and its still may hold only the colour frames its plate reads: so only those
        are taken (plate_index), and the result is the same whether the others were streamed or not."""
        best = None
        for rec in dict.fromkeys(cf.rec for cf in self.frames):
            cfs = [next((cf for cf in self.frames if cf.rec == rec and cf.cam.id == c and len(cf.depth_t)
                         and len(cf.color_t)), None) for c in fixed]
            if None in cfs:
                continue
            t = np.concatenate([x for cf in cfs for x in (cf.color_t + cf.t_color_used, cf.depth_t + cf.cam.t_depth)])
            t0, t1 = pr.longest_still(t, np.concatenate([q for cf in cfs for q in (cf.qc, cf.qd)]),
                                      np.radians(PAIR_STILL_DEG))
            pick = [[np.flatnonzero((x >= t0) & (x <= t1))
                     for x in (cf.color_t + cf.t_color_used, cf.depth_t + cf.cam.t_depth)] for cf in cfs]
            pick = [[ic[np.isin(ic, plate_index(len(cf.color_t)))], idp] for cf, (ic, idp) in zip(cfs, pick)]
            if min(len(i) for p in pick for i in p) >= PAIR_MIN_FRAMES and (best is None or t1 - t0 > best[0]):
                best = t1 - t0, cfs, pick
        if best is None:
            return dict(status="refused", why=f"the arm never stood still for {PAIR_MIN_FRAMES} frames of both cameras")
        spread = lambda i: i[np.unique(np.linspace(0, len(i) - 1, min(len(i), frames)).round().astype(int))]
        still = []
        for cf, (ic, idp) in zip(best[1], best[2]):
            img = torch.as_tensor(np.stack(cf.color(spread(ic))), device=DEV)
            img = torch.stack([img[..., k].float().median(0).values for k in range(3)], -1)
            still.append((cf, img.byte().cpu().numpy(), cf.raw_depth(spread(idp))))

        def views(fx):
            for cf, img, raw in still:
                cam = cf.cam
                d, _ = dp.process(raw, cf.rect, cam.depth_scale, cam.depth_offset_m, cf.soft_filter_on, fx=fx)
                d = torch.nanmedian(torch.where(d > 0, d, torch.full_like(d, float("nan"))), 0).values
                yield dict(img=img, K=cam.color.K, depth=torch.nan_to_num(d, nan=0.0).cpu().numpy(),
                           K_depth=cf.rect.K, T_base_color=cam.T_base_color, valid=cf.crect.inside,
                           T_color_depth=cam.T_color_base() @ inv(cam.T_depth_base()))
        r = pr.measure(*views(NARROW_FX), seed=self.seed, **kw)
        fx = float(best[1][0].rect.K[0, 0])
        if fx < WIDE_FX and r["way"] > 0:       # the wide mode's own filter keeps more small tops to match on: only for a more direct answer
            r = min(r, pr.measure(*views(fx), seed=self.seed, better=r["way"], **kw), key=lambda q: q["way"])
        r.pop("way")
        rec = os.path.basename(best[1][0].rec)
        return dict(r, recording=rec, still_s=round(float(best[0]), 1))

    # ------------------------------------------------------------------------------------------------------ register
    def static_cloud(self, cid, frames=REG_FRAMES, rng_m=REG_RANGE_M):
        """One fixed camera's robot-free median depth over its recordings, as base-frame points coloured from its plate:
        (P (N, 3), C (N, 3) in [0, 1])."""
        cfs = [cf for cf in self.frames if cf.fixed and cf.cam.id == cid and len(cf.depth_t)]
        Ds = []
        for cf in cfs:
            n = len(cf.depth_t)
            idx = np.unique(np.linspace(0, n - 1, min(n, frames)).round().astype(int))
            d, _, _, _ = self._process(cf, idx)
            Ds.append(torch.where(d > 0, d, torch.full_like(d, float("nan"))))
        if not Ds:
            return None, None
        cf = cfs[0]
        med = torch.nan_to_num(torch.nanmedian(torch.cat(Ds), 0).values, nan=0.0).cpu().numpy()
        K = cf.rect.K
        self.still_depth[cid] = PinView(f"{cid} depth", cid, K, cf.cam.T_depth_base(), cf.rect.w, cf.rect.h), med
        v, u = np.nonzero((med > 0) & (med < rng_m))
        z = med[v, u]
        Xc = np.stack([(u - K[0, 2]) / K[0, 0] * z, (v - K[1, 2]) / K[1, 1] * z, z], 1)
        Tb = inv(cf.cam.T_depth_base())
        P = Xc @ Tb[:3, :3].T + Tb[:3, 3]
        p = self.plate[cid]
        Tc = p["T"]
        Y = P @ Tc[:3, :3].T + Tc[:3, 3]
        Kc = p["K"]
        uc = np.round(Kc[0, 0] * Y[:, 0] / Y[:, 2] + Kc[0, 2]).astype(int)
        vc = np.round(Kc[1, 1] * Y[:, 1] / Y[:, 2] + Kc[1, 2]).astype(int)
        ok = (Y[:, 2] > 0.1) & (uc >= 0) & (vc >= 0) & (uc < p["w"]) & (vc < p["h"])
        ok[ok] &= p["valid"][vc[ok], uc[ok]]
        lo = np.array([BOX_X[0] - 0.3, BOX_Y[0] - 0.3, FUSE_Z[0]])
        hi = np.array([BOX_X[1] + 0.3, BOX_Y[1] + 0.3, FUSE_Z[1]])
        ok &= np.all((P >= lo) & (P <= hi), 1)
        return P[ok], p["img"][vc[ok], uc[ok]].astype(float) / 255.0

    def register(self):
        """Refine every fixed camera's depth pose but the reference's against the reference's static scene (register.py).
        Only the depth stream moves: moving the 12-15 left Femto's whole pose by its 0.87 deg table tilt doubled its arm
        outline error (3.8 -> 7.0 px), so the colour pose (the arm fit's) is right and the tilt is the depth's.
        After a corrected pair (pair()) neither pose is its own arm fit's any more, so neither depth is the better one,
        and the two share what is left of the tilt, half each. A correction too large for that is the whole cameras', where
        their pictures did not tell (pair_by_clouds).
        self.registration: {camera id: dict(reference, T_correction (base -> base), applied, why, before/after)}, beside
        pair()'s entry."""
        self.registration = {k: v for k, v in self.registration.items() if k == "pair"}
        self.tables = []            # the cameras' own tables where two stand too far apart to be brought together (objects())
        self.still_depth = {}       # static_cloud()'s: fixed camera id -> (PinView, median depth) where it stood then
        self.stood = self.depth_poses()     # where pair() left the depth streams (pair_again)
        ref = rg.reference(self.rig.cameras)
        fixed = sorted({cf.cam.id for cf in self.frames if cf.fixed and len(cf.depth_t)})
        if ref is None or ref not in fixed or len(fixed) < 2:
            return
        if len(fixed) == 2 and self.registration.get("pair", {}).get("status") == "refused":
            self.pair_by_arm(ref, next(c for c in fixed if c != ref))
        share = bool(self.registration.get("pair", {}).get("applied"))
        Pr, Cr = self.static_cloud(ref)
        for cid in fixed:
            if cid == ref:
                continue
            P, C = self.static_cloud(cid)
            if P is None or len(P) < 1000 or len(Pr) < 1000:
                continue
            seed_all(self.seed)
            T, info = rg.refine(P, C, Pr, Cr)
            before = rg.residual(P, Pr)
            after = rg.residual(P @ T[:3, :3].T + T[:3, 3], Pr)
            ok, why = rg.decide(T, info, before=before, after=after)
            ang, sh = rg.describe(T)
            own = info.get("plane") or dict(tilt_deg=0, height_mm=0)
            whole = not ok and self.registration.get("pair", {}).get("status") == "refused" \
                and rg.decide(T, info, pr.MAX_ROT_DEG, pr.MAX_SHIFT_M, before=before, after=after)[0]
            if whole:
                self.pair_by_clouds(ref, cid, T, np.median(Pr, 0))
                why = f"the whole cameras moved by it (pair): {why}"
            elif not ok and (own["tilt_deg"] > rg.MAX_ROT_DEG or abs(own["height_mm"]) > 1000 * rg.MAX_SHIFT_M):
                self.tables += [rg.support_plane(X)[:2] for X in (P, Pr)]
            self.registration[cid] = dict(reference=ref, stream="depth",
                                          method="support plane, then coloured ICP if stable (register.py)",
                                          T_correction=T.round(8).tolist(), applied=bool(ok), why=why,
                                          rotation_deg=round(ang, 3), shift_mm=round(sh * 1000, 2), **info,
                                          median_gap_mm=[None if before[0] is None else round(before[0] * 1000, 2),
                                                         None if after[0] is None else round(after[0] * 1000, 2)],
                                          overlap_2cm=[round(before[1], 3), round(after[1], 3)])
            self.log(f"  register {cid} on {ref}: {'applied' if ok else 'NOT applied'} ({why}); plane "
                     f"{info.get('plane')}, icp {info.get('icp')}, median gap {self.registration[cid]['median_gap_mm']} mm, "
                     f"overlap within 2 cm {self.registration[cid]['overlap_2cm']}")
            if ok and share:
                r = self.registration[cid]
                Mr, Mc = pr.split(T, 0.5, self.registration["pair"]["pivot"])
                r.update(T_correction=Mc.round(8).tolist(), share=0.5)
                self.registration[ref] = dict(reference=cid, stream="depth", method=r["method"], share=0.5,
                                              T_correction=Mr.round(8).tolist(), applied=True,
                                              why=f"the other half of {cid}'s", rotation_deg=r["rotation_deg"],
                                              shift_mm=r["shift_mm"])
            if ok:
                self.apply_registration({c: self.registration[c] for c in (cid, ref) if c in self.registration})

    def pair_contradicted(self):
        """Whether pair() answered, and the arm camera's depth was then left out because the two fixed cameras contradict each
        other as seen from the arm. A scan without that depth finds a contradiction only in arm_fix(), and nothing is asked."""
        r = self.scores.get("arm_depth", {})
        return r.get("state") == "left out" and r.get("fixed_apart_mm", 0) > 1000 * armplace.APART_M \
            and self.arm_pictures is not None and self.registration.get("pair", {}).get("status", "refused") != "refused"

    def pair_again(self):
        """Ask the arm camera's pictures after all (pair_by_arm), with the depth streams where pair() left them and not where
        register() put them. True: the cameras stand elsewhere now, and what was made since pair() has to be made
        again. False: nothing has changed."""
        now, cams = self.depth_poses(), self.rig.cameras
        for c, T in self.stood.items():
            cams[c].T_base_depth_ = T
        ref = rg.reference(cams)
        self.pair_by_arm(ref, next(c for c in self.registration["pair"]["cameras"] if c != ref), self.scores["arm_depth"]["fixed_apart_mm"])
        if self.registration["pair"].get("by_arm"):
            self.calib_notes = [n for n in self.calib_notes if not n.startswith(ARM_UNUSED)]
            return True
        for c, T in now.items():
            cams[c].T_base_depth_ = T
        return False

    def depth_poses(self):
        return {c: k.T_base_depth_ for c, k in self.rig.cameras.items() if k.fixed}

    def pair_by_arm(self, ref, cid, far=None):
        """Where the two fixed cameras' own pictures told nothing (pair() refused): the arm camera's slow pictures share points with
        both, and how far the two are apart is asked for in one solve with where each of those was taken (armplace.line_up,
        free); then the depth clouds, good at a table's tilt and height, lay those on each other. Applied like pair_by_clouds
        when it asks for more than twice its own error, and kept for the re-scans, which have no such pictures; otherwise, and whenever it can't tell, all stays as it was.
        far: where they did tell something, how far apart (mm) the two then put the same things as seen from the arm
        (pair_contradicted()); by the answer it must be no contradiction any more, and less than half as much."""
        def ask():
            if self.arm_pictures is None:
                return "no pictures of the arm camera"
            P = {c: self.static_cloud(c)[0] for c in (ref, cid)}
            if any(x is None or len(x) < 1000 for x in P.values()):
                return "too little depth"
            n, d = rg.support_plane(np.concatenate(list(P.values())))[:2]
            line = armplace.line_up((n, d), self.arm_pictures, self.arm_plates((n, d), self.still_depth), free=True)
            if line["why"]:
                return line["why"]
            pivot = np.median(P[ref], 0)
            T = inv(line["moves"][ref]) @ line["moves"][cid]
            T1, T2 = pr.split(T, 0.5, pivot)
            seed_all(self.seed)
            L, _ = rg.plane_align(*(x @ M[:3, :3].T + M[:3, 3] for x, M in ((P[cid], T2), (P[ref], T1))))
            if L is not None:
                T = inv(T1) @ L @ T2
            ang, _ = rg.describe(T)
            at = float(np.linalg.norm(T[:3, :3] @ pivot + T[:3, 3] - pivot))
            asks = f"the arm camera's pictures ask for {ang:.2f} deg, {at * 1000:.1f} mm"
            moves = dict(zip((ref, cid), pr.split(T, 0.5, pivot)))
            W = self.pair_way(ref, cid, moves)[1]
            if rg.describe(W)[0] > pr.MAX_ROT_DEG or np.linalg.norm(W[:3, :3] @ pivot + W[:3, 3] - pivot) > pr.MAX_SHIFT_M:
                return f"{asks}, more than a calibration is ever off"
            if ang < 2 * ARM_PAIR_DEG and at < 2 * ARM_PAIR_M:
                return f"{asks}, no more than twice their own error"
            was, now = (self.pair_outline([ref, cid], M) or {} for M in ({}, moves))
            if any(px and px > max(PAIR_OUTLINE_PX, was.get(c) or 0) for c, px in now.items()):     # a witness of its own
                return f"{asks}, but the arm's outline gets worse by it ({was} -> {now} px)"
            if far is not None:
                new, why = self.pair_apart(rg.support_plane(np.concatenate([P[c] @ M[:3, :3].T + M[:3, 3] for c, M in moves.items()]))[:2], moves)
                if new is None or new > min(1000 * armplace.APART_M, far / 2):
                    return f"{asks}, but the two still contradict each other then ({far:.0f} mm -> {why or f'{new:.0f} mm'})"
                asks = f"seen from the arm, the two put the same things {far:.0f} mm apart, and {new:.0f} mm once moved: {asks}"
            self.pair_whole(ref, cid, T, pivot, "the arm camera's pictures and the depth clouds' support plane, half each", asks)
            self.registration["pair"]["by_arm"] = True
            self.keep_pair(self.registration["pair"])
        why = optional("pair by the arm camera", ask, lambda: None, self.warn)
        if why:
            self.log(f"  pair {ref} and {cid}: the arm camera's pictures change nothing ({why})")

    def pair_apart(self, plane, moved):
        """(how far apart the two fixed cameras would put the same things as seen from the arm, mm, or None; why it can't be told)
        if they were moved so (pair_outline)."""
        line = armplace.line_up(plane, self.arm_pictures, self.arm_plates(plane, self.still_depth, moved))
        s = line["scores"]
        if min((s.get("tied_to") or {None: 0}).values()) < armplace.LEAST:      # one alone agrees with itself
            return None, line["why"] or f"a fixed camera shares too few points with the arm camera's pictures: {s.get('tied_to')}"
        return s["fixed_apart_mm"], None

    def pair_way(self, ref, cid, moves):
        """({camera id: its whole way from the calibration's place when it is now moved by moves}, the correction of cid they make)."""
        had = self.registration["pair"]["moves"]
        way = {c: M @ np.asarray(had.get(c, np.eye(4)), float) for c, M in moves.items()}
        return way, inv(way[ref]) @ way[cid]

    def pair_by_clouds(self, ref, cid, T, pivot):
        """The last way to how far the two fixed cameras are apart, where their pictures told nothing (pair() refused): the
        correction T (base -> base, of cid) their depth clouds ask for, when it brings them closer and is more than a depth
        stream is ever off its own colour (register.MAX_ROT_DEG). The two sit in one housing, tied by the factory's numbers, so
        then the whole camera stands wrong, colour and all: both move whole, half each, and the scan's record says so like
        for a measured pair. Weaker than matches (flat clouds hold turn and slide loosely), so only where those gave no
        answer, and never kept for the re-scans."""
        ang, sh = rg.describe(T)
        self.pair_whole(ref, cid, T, pivot, "support plane and coloured ICP of the depth clouds, half each",
                        f"the depth clouds ask for {ang:.2f} deg, {sh * 1000:.1f} mm, too much for the depth alone")

    def pair_whole(self, ref, cid, T, pivot, method, asks):
        """Both cameras moved whole by T (of cid), half each, from where they stand after pair(). The record holds the whole
        way from the calibration's places: what pair() had moved them by is in it, and is not applied a second time."""
        r, had = self.registration["pair"], self.registration["pair"]["moves"]
        way, W = self.pair_way(ref, cid, dict(zip((ref, cid), pr.split(T, 0.5, pivot))))
        way = {c: M.round(8) for c, M in way.items()}
        (ang, sh), why, again = rg.describe(W), f"{asks}; elsewhere {r['why']}", "again" if had else "after all"
        if r["status"] != "refused":        # what was said of the places before is no longer so
            self.calib_notes = [n for n in self.calib_notes if not n.startswith(PAIR_KEPT)]
            self.warnings = [w for w in self.warnings if not w.startswith(f"[pair] {PAIR_OFF}")]
        rest = {c: (M @ np.linalg.inv(np.asarray(had.get(c, np.eye(4)), float))).tolist() for c, M in way.items()}
        self.apply_registration({"pair": dict(applied=True, moves=rest)})
        r.update(applied=True, status="corrected", method=method, why=why, moves={c: M.tolist() for c, M in way.items()},
                 pivot=np.asarray(pivot, float).tolist(), rotation_deg=round(ang, 3), shift_mm=round(sh * 1000, 2))
        self.scores["pair"].update(status=r["status"], why=why)
        self.calib_notes.append(f"both fixed cameras were moved, half each: {why}")
        self.log(f"  pair {ref} and {cid}: corrected {again}, half each ({why})")
        r["arm_outline_px"] = self.pair_outline(r["cameras"])

    def apply_registration(self, reg):
        """Move fixed cameras' poses by recorded corrections (the build's own, or a scan manifest's: evaluate), and
        their plates with them (calib_io.apply_registration)."""
        for cid in calib_io.apply_registration(self.rig.cameras, reg):
            if getattr(self, "plate", None) and cid in self.plate:
                self.plate[cid]["T"] = self.rig.cameras[cid].T_color_base()

    # ------------------------------------------------------------------------------------------------------ fuse
    def _processed(self, cf, idx, selfmask=None):
        """(frames, _process of them) for BATCH frames of idx at a time; the next batch's pictures are read meanwhile."""
        parts = [idx[s:s + BATCH] for s in range(0, len(idx), BATCH)]
        with ThreadPoolExecutor(1) as ex:
            raw = [ex.submit(cf.raw_depth, parts[0])] if parts else []
            for k, ii in enumerate(parts):
                if k + 1 < len(parts):
                    raw.append(ex.submit(cf.raw_depth, parts[k + 1]))
                yield ii, self._process(cf, ii, selfmask, raw.pop(0).result())

    def _process(self, cf, idx, selfmask=None, raw=None):
        """Depth (B, h, w) metres with the robot dropped, weights, T_depth_base (B, 4, 4). raw: cf.raw_depth(idx)."""
        cam = cf.cam
        raw = cf.raw_depth(idx) if raw is None else raw
        d, w = dp.process(raw, cf.rect, cam.depth_scale, cam.depth_offset_m, cf.soft_filter_on)
        Td = cf.T_depth_base(self.robot, idx)
        rr = self.rr if cf.fixed else self.rr_w
        rob = rr.depth(cf.qd[idx], Td, cf.rect.K, cf.rect.w, cf.rect.h)
        spd = rm.tip_speed(self.robot, cf.joints, cf.depth_t[idx] + cam.t_depth)
        d, _ = rm.drop(d, rob, rm.grow_px(cf.rect.K, rob, spd))
        if selfmask is not None:
            d = torch.where(selfmask[None], torch.zeros_like(d), d)
        w = torch.where(d > 0, w, torch.zeros_like(w))
        return d, w, Td, torch.isfinite(rob)

    def fuse(self):
        lo = np.array([BOX_X[0], BOX_Y[0], FUSE_Z[0]])
        hi = np.array([BOX_X[1], BOX_Y[1], FUSE_Z[1]])
        self.tsdf = TSDF(lo, hi, VOXEL)
        self.median_depth = {}   # fixed camera id -> (PinView, depth (h, w) numpy)
        self.held_depth = {}     # fixed camera id -> (PinView, depth (h, w) numpy) from frames the median did not take
        self.fuse_stats = {}
        later = [id(cf) for cf in self.arm_later]
        for cf in self.frames:
            n = len(cf.depth_t)
            if n == 0 or id(cf) in later:
                continue
            cam = cf.cam
            st = dict(frames=n)
            sub, hsub = depth_split(n, cf.fixed)
            # pass 1 on a subsample: the wrist's self-mask, and the median (deviation gate, fixed cameras' plates)
            done = {}                # fixed camera: frame -> its (depth, weight), for pass 2
            ds = []
            for ii, (d, w, _, _) in self._processed(cf, sub):
                ds.append(d)
                if cf.fixed:
                    done.update(zip(ii.tolist(), zip(d, w)))
            D = torch.cat(ds)
            selfmask = None
            if not cf.fixed:
                valid = (D > 0).float().mean(0)
                selfmask = rm.self_mask_from_depth(valid)
                st["self_mask_share"] = round(float(selfmask.float().mean()), 4)
                D = torch.where(selfmask[None], torch.zeros_like(D), D)
            Dn = torch.where(D > 0, D, torch.full_like(D, float("nan")))
            med = torch.nanmedian(Dn, 0).values
            med = torch.nan_to_num(med, nan=0.0)
            if cf.fixed:
                # held-out depth for the part choice (depthcheck): the median of frames between the ones above
                if len(hsub):
                    hs = []
                    for ii, (d, w, _, _) in self._processed(cf, hsub):
                        hs.append(d)
                        done.update(zip(ii.tolist(), zip(d, w)))
                    Hn = torch.cat(hs)
                    Hn = torch.where(Hn > 0, Hn, torch.full_like(Hn, float("nan")))
                    hp = self.held_depth.setdefault(cam.id, [PinView(f"{cam.id} held-out depth", cam.id, cf.rect.K,
                                                                     cam.T_depth_base(), cf.rect.w, cf.rect.h), []])
                    hp[1].append(Hn)
                    st["held_out_depth_frames"] = int(len(hsub))
                    del hs, Hn
                prev = self.median_depth.get(cam.id)
                if prev is None:
                    T = cam.T_depth_base()
                    self.median_depth[cam.id] = [PinView(f"{cam.id} depth", cam.id, cf.rect.K, T, cf.rect.w, cf.rect.h),
                                                 [Dn]]
                else:
                    prev[1].append(Dn)
            # interference: the other fixed cameras' exposures in this recording
            others = [o for o in self.frames if o is not cf and o.rec == cf.rec and o.fixed and len(o.depth_t)
                      and o.interferes and cf.interferes]
            keep = np.ones(n, bool)
            rule = "single"
            if cf.fixed and others:
                tb = np.sort(np.concatenate([o.depth_t for o in others]))
                keep, rule = dp.interference_gate(cf.depth_t, tb)
            thr = None
            if rule == "deviation":
                ok = torch.isfinite(Dn) & (med > 0)[None]
                dev = (Dn - med).abs() > torch.clamp(0.02 * med, min=0.015)
                frac = ((dev & ok).sum((1, 2)).float() / ok.sum((1, 2)).clamp(min=1).float()).cpu().numpy()
                m = np.median(frac)
                thr = m + 3 * 1.4826 * (np.median(np.abs(frac - m)) + 1e-4)
            del D, Dn, ds
            st["interference_rule"] = rule
            used = 0
            idx_all = np.flatnonzero(keep)
            new = self._processed(cf, idx_all[~np.isin(idx_all, list(done))], selfmask)
            for s in range(0, len(idx_all), BATCH):
                idx = idx_all[s:s + BATCH]
                if cf.fixed:
                    while not all(i in done for i in idx.tolist()):
                        ii, (d, w, _, _) = next(new)
                        done.update(zip(ii.tolist(), zip(d, w)))
                    d, w = (torch.stack(x) for x in zip(*(done.pop(i) for i in idx.tolist())))
                else:
                    _, (d, w, Td, _) = next(new)
                if thr is not None:
                    ok = (d > 0) & (med > 0)[None]
                    dev = (d - med).abs() > torch.clamp(0.02 * med, min=0.015)
                    frac = ((dev & ok).sum((1, 2)).float() / ok.sum((1, 2)).clamp(min=1).float()).cpu().numpy()
                    good = frac <= thr
                else:
                    good = np.ones(len(idx), bool)
                if cf.fixed:
                    g = torch.as_tensor(good, device=DEV)
                    self.tsdf.integrate_still(d[g], w[g], cf.rect.K, cam.T_depth_base())
                    used += int(good.sum())
                    continue
                for b in np.flatnonzero(good):
                    self.tsdf.integrate(d[b], w[b], cf.rect.K, Td[b])
                    used += 1
            st["fused"] = used
            st["dropped_interference"] = int(n - used)
            self.fuse_stats[cf.name] = st
            self.log(f"  {cf.name}: fused {used} of {n} depth frames (interference rule {rule})")
        self.tsdf.forget_view()
        self.median_steady = {}  # fixed camera id -> (h, w): share of the frames with depth there that agree with the median
        self.median_spread = {}  # fixed camera id -> (h, w): one sigma of them there, NaN where few have depth (kept for the re-scans)
        for cid, (view, lst) in self.median_depth.items():
            Dn = torch.cat(lst)
            med_t = torch.nan_to_num(torch.nanmedian(Dn, 0).values, nan=0.0)
            ok = torch.isfinite(Dn)
            agree = ok & ((Dn - med_t[None]).abs() <= torch.clamp(STEADY_REL * med_t, min=STEADY_M)[None])
            self.median_steady[cid] = (agree.sum(0).float() / ok.sum(0).clamp(min=1).float()).cpu().numpy()
            self.median_depth[cid] = (view, med_t.cpu().numpy())
            if self.pair_dir:
                self.median_spread[cid] = kp.spread(Dn, ok)
            del Dn, ok, agree
        for cid, (view, lst) in self.held_depth.items():
            med = torch.nan_to_num(torch.nanmedian(torch.cat(lst), 0).values, nan=0.0).cpu().numpy()
            self.held_depth[cid] = (view, np.where(flying_free(med), med, 0).astype(np.float32))

    # ------------------------------------------------------------------------------------------------------ arm depth
    def arm_frames(self):
        """The arm camera's recordings with depth that has to be lined up first: none without a fixed camera (nothing to
        line up with), none of the twin's (its poses are exact); those are fused as read."""
        arm = [cf for cf in self.frames if not cf.fixed and len(cf.depth_t)]
        none = not arm or self.rig.meta.get("robot") == ROBOT_TWIN or not any(cf.fixed and len(cf.depth_t) for cf in self.frames)
        return [] if none else arm

    def add_arm_depth(self):
        """join_arm_depth(), which the scan can do without: when it fails, the fixed cameras' surface is as it was before."""
        was = self.tsdf.tsdf.clone(), self.tsdf.w.clone()

        def undo():
            self.tsdf.tsdf, self.tsdf.w = was
            self.arm_line = self.arm_kept = None
            self.scores["arm_depth"] = dict(state="left out", why="the step failed")
            self.calib_notes.append(f"{ARM_UNUSED}: the step failed")
            self.fuse_stats.update({cf.name: dict(frames=len(cf.depth_t), arm_depth="left out") for cf in self.arm_later})
        optional("arm depth", self.join_arm_depth, undo, self.warn)

    def join_arm_depth(self):
        """Line the arm camera's depth up with what the fixed cameras fused, and join it (armplace.py, armdepth.py)."""
        cfs = self.arm_later
        per = [max(1, ad.MAX_FRAMES * len(cf.depth_t) // sum(len(c.depth_t) for c in cfs)) for cf in cfs]
        D, Q, t, rec = [], [], [], []
        for r, (cf, m) in enumerate(zip(cfs, per)):
            n, ds, seen = len(cf.depth_t), [], 0
            idx = np.unique(np.linspace(0, n - 1, min(n, m)).round().astype(int))
            for _, (d, _, _, _) in self._processed(cf, idx):
                seen = seen + (d > 0).float().sum(0)
                ds.append(ad.pool(d, 2))
            own = rm.self_mask_from_depth(seen / len(idx))
            own = torch.nn.functional.max_pool2d(own[None, None].float(), 2)[0, 0] > 0
            D.append(torch.cat(ds).masked_fill(own[None], 0.0))
            Q.append(cf.qd[idx])
            t.append(cf.depth_t[idx] + cf.cam.t_depth)
            rec += [r] * len(idx)
        D, Q, t, rec, cam = torch.cat(D), np.concatenate(Q), np.concatenate(t), np.array(rec), cfs[0].cam
        place = lambda q: np.stack([inv(cam.T_depth_base(self.robot.link_transforms(x)[cam.link])) for x in q])
        V, _, N = self.tsdf.mesh(self.weight_min)
        views, K = list(self.median_depth.values()), ad.pool_K(cfs[0].rect.K, 2)
        ref = ad.Reference(V, N, views, VOXEL, (BOX_X, BOX_Y), self.seed)
        s = self.scores["arm_depth"] = dict(state="left out")
        line = dict(why="the fixed cameras see no table")
        if ref.ok:
            fr = ad.Frames(ad.pool(D, 2), ad.pool_K(K, 2), Q, t, rec, place, ref.n.cpu().numpy())
            plates = self.arm_plates((ref.n.cpu().numpy(), float(ref.d)))
            line = armplace.line_up((ref.n.cpu().numpy(), float(ref.d)), self.arm_pictures, plates,
                                    fr,
                                    lambda *a: ad.equations(fr, ref, *a))
            s.update(line["scores"])
        if line["why"] is None:
            T = line["place"](Q, t, rec, place)
            good, checked, info = ad.judge(fr, ref, T, line)
            line["why"] = info.pop("why", None)
            s.update(info)
        if line["why"] is None:
            s["state"] = "joined"
            s.update(ad.join(self.tsdf, *ad.fuse(self.tsdf, ref, D[checked], K, T[checked], line["lens"]), views, ad.tied(line)))
            self.arm_line = (line, cfs, t, rec, checked)
            self.arm_kept = ad.keep(D[good], K, T[good], line["lens"])
            if self.debug:
                np.savez(os.path.join(self.debug, "arm_depth.npz"), t=t, rec=rec, raw=fr.place(Q), T_base_cam=T, good=good,
                         checked=checked, lens=line["lens"])
        else:
            s["why"] = line["why"]
            self.calib_notes.append(f"{ARM_UNUSED}: {s['why']}")
        for cf in cfs:
            self.fuse_stats[cf.name] = dict(frames=len(cf.depth_t), arm_depth=s["state"])
        self.log(f"  arm depth: {s['state']}" + (f" ({s['why']})" if "why" in s else "") + "; " +
                 ", ".join(f"{k} {v}" for k, v in s.items() if k not in ("state", "why", "places")))
        for p in s.get("places", ()):
            self.log(f"  arm depth: at {p['at']} it sees the surface {p['mm']:+.1f} mm deeper than the fixed cameras, {p['cm2']} cm2")

    def keys_from_depth(self):
        """The colour keyframes moved to where the lined-up depth (or keys_from_pictures) says the arm was at their time, with
        its verdict (depth_ok) for when armfix cannot judge: whether the depth frame then was used."""
        if self.arm_line is None:
            return
        line, cfs, t, rec, checked = self.arm_line
        names = [cf.rec for cf in cfs]
        for k in self.keys:
            if k["cf"].rec not in names or not np.isfinite(k["q"]).all():
                continue
            r, tk, cam = names.index(k["cf"].rec), float(k["cf"].color_t[k["i"]] + k["cf"].t_color_used), k["cam"]
            j = np.flatnonzero(rec == r)
            j = j[np.argmin(np.abs(t[j] - tk))]
            T = line["place"](k["q"][None], [tk], [r],
                              lambda q: np.stack([inv(cam.T_color_base(self.robot.link_transforms(x)[cam.link])) for x in q]))[0]
            k["move"], k["T"], k["when"] = T @ k["T"], inv(T), (tk, r)
            k["depth_ok"] = bool(checked[j] and abs(t[j] - tk) < ad.NEAR_S)
            k["valid"] = self._key_valid(k)

    def arm_begin(self):
        """The thread that reads the arm camera's slow pictures works from the start, beside the fixed cameras' depth: those of
        the recordings whose depth is to be lined up, in a scan without any those of all."""
        arm = self.arm_later or [cf for cf in self.frames if not cf.fixed and len(cf.color_t)]
        if arm and len(arm) < len(self.frames) and self.rig.meta.get("robot") != ROBOT_TWIN:
            self.arm_pictures = optional("arm camera", lambda: armplace.Pictures(arm, self.robot, SLOW_MPS).begin(), lambda: None,
                                         self.warn)

    def keys_from_pictures(self, plates):
        """Without the arm camera's depth, or where that was refused: its slow pictures all along the sweep, tied to each other
        and to every fixed camera's picture, tell where it stood at each moment (armplace.py), and the keyframes go there; armfix
        knows only one constant error of the joints. False where they can't: the keyframes are then as they were."""
        cfs = [cf for cf in self.frames if not cf.fixed and len(cf.color_t)]
        keys = [k for k in self.keys if np.isfinite(k["q"]).all()] if cfs else []
        if not keys:
            return False
        if self.arm_pictures is None or any(all(c is not cf for c in self.arm_pictures.cfs) for cf in cfs):     # one without depth
            self.arm_pictures = armplace.Pictures(cfs, self.robot, SLOW_MPS).begin()
        pics = self.arm_pictures
        line = armplace.line_up(self.plane, pics, plates)
        why, s = line["why"], line["scores"]
        if why is None and min(s["tied_to"].values()) < armplace.LEAST:     # one alone agrees with itself also where it stands wrong
            why = f"a fixed camera shares too few of its pictures' points: {s['tied_to']}"
        self.log("  arm camera: its pictures all along the sweep " + (f"tell no more ({why})" if why else "tell where it stood") + "; " +
                 ", ".join(f"{k} {v}" for k, v in s.items()))
        if why:
            return False
        t = np.array([float(k["cf"].color_t[k["i"]] + k["cf"].t_color_used) for k in keys])
        rec = np.array([[c is k["cf"] for c in pics.cfs].index(True) for k in keys])
        W = line["place"](np.stack([k["q"] for k in keys]), t, rec, pics.place)
        self.arm_line = (line, pics.cfs, t, rec, line["line"].sure(W, t, rec))
        self.keys_from_depth()
        return True

    # ------------------------------------------------------------------------------------------------------ plates
    def table_outline(self, parts=()):
        """Where the table ends (tableoutline.Outline), from the sides the fixed cameras see; None without their depth. parts: those
        in the box: where nobody saw the table's end, it goes on under what stands there."""
        sp, eyes = self.support, {}
        for cid, (view, med) in self.median_depth.items():
            p = self.plate.get(cid)
            eyes[cid] = dict(depth=dict(K=view.K, T=view.T, depth=med), colour=p and {k: p[k] for k in ("K", "T", "img", "valid")})
        if not eyes:
            return None
        sides, rest = tablesides.find(sp.n, sp.d, eyes)
        self.table = tableoutline.Table(sp, [tablesides.Eye(c, sp.n, sp.d, e["depth"], e["colour"]) for c, e in eyes.items()], sides,
                                        rest, (BOX_X, BOX_Y))
        out = optional("the table under what stands at its cut", lambda: self.table.under(
            {p["name"]: p["V"] for p in parts if p["meta"].get("stands_on") == "support"}), lambda: self.table.now, self.warn)
        out = self.table.now if out is None else out
        for s in sides:
            self.log(f"  table side, {np.linalg.norm(s.b - s.a):.2f} m, facing {np.round(s.out[:2], 2).tolist()}, "
                     f"sd {1000 * s.sd:.1f} mm, from {' and '.join(sorted(s.by))}")
        return out

    def plates(self):
        """Each fixed camera's colour median over frames from every recording, robot masked (NaN) per frame."""
        self.plate = {}
        by_cam = {}
        for cf in self.frames:
            if cf.fixed and len(cf.color_t):
                by_cam.setdefault(cf.cam.id, []).append(cf)
        for cid, cfs in by_cam.items():
            self.plate[cid] = self.plate_of(cfs)
            p = self.plate[cid]
            self.log(f"  plate {cid}: {p['frames']} frames, {p['valid'].mean() * 100:.1f} % robot-free")
            if self.debug:
                cv2.imwrite(os.path.join(self.debug, f"plate_{cid}.jpg"), p["img"][..., ::-1])

    def plate_of(self, cfs, total=PLATE_FRAMES, first_n=None):
        """Robot-free median colour of one fixed camera over up to `total` frames spread across cfs (its CamFrames), or
        across each one's first `first_n` frames (evaluate: a recording whose objects moved later on).
        dict(img, valid, K, T, w, h, frames, used={cf.name: frame indices})."""
        cam = cfs[0].cam
        K, w, h = cam.color.K, cam.color.w, cam.color.h
        per = max(1, total // len(cfs))
        acc, near, bare, used = [], [], [], {}
        for cf in cfs:
            n = len(cf.color_t) if first_n is None else min(first_n, len(cf.color_t))
            idx = np.unique(np.linspace(0, n - 1, min(n, per)).round().astype(int))
            used[cf.name] = idx
            for s in range(0, len(idx), 8):
                ii = idx[s:s + 8]
                ims = cf.color(ii)
                T = cf.T_color_base(self.robot, ii)
                rob = self.rr.depth(cf.qc[ii], T, K, w, h)
                base, arm = (torch.isfinite(rr.depth(cf.qc[ii], T, K, w, h)) for rr in (self.rr_base, self.rr_arm))
                spd = rm.tip_speed(self.robot, cf.joints, cf.color_t[ii] + cf.t_color_used)
                r = rm.grow_px(K, rob, spd)
                base = rm.dilate(base, rm.BASE_PX)
                for b, im in enumerate(ims):
                    x = torch.as_tensor(im, device=DEV).half()
                    robot = rm.dilate(arm[b:b + 1], r[b] + 4)[0] | base[b]
                    near.append(x.masked_fill(robot[..., None], float("nan")))
                    bare.append(x.masked_fill((rm.dilate(arm[b:b + 1], rm.EDGE_PX)[0] | base[b])[..., None], float("nan")))
                    x[rm.dilate(torch.isfinite(rob[b:b + 1]), r[b] + 4)[0]] = float("nan")
                    acc.append(x)
        X = torch.stack(acc)
        cnt = torch.isfinite(X[..., 0]).sum(0)
        med = torch.nanmedian(X.float(), 0).values
        valid = (cnt >= 3).cpu().numpy() & cfs[0].crect.inside
        img = torch.nan_to_num(med, nan=0.0).clamp(0, 255).round().byte().cpu().numpy()
        del X
        # the chassis stands still, but the margin round it is the arm's (its joints, its speed), and hides what lies
        # beside it: a second picture with that filled in, for the search for things on a platform alone (find_standing)
        def filled(img, valid, frames, still=None):
            hole = torch.as_tensor(~valid & cfs[0].crect.inside, device=DEV)
            full, seen, at = img.copy(), valid.copy(), hole.cpu().numpy()
            X = torch.stack([x[hole] for x in frames]).float()
            good = torch.isfinite(X[..., 0]).sum(0) >= 3
            if still:
                Y, n = X.sort(0)[0], torch.isfinite(X).sum(0, keepdim=True)     # NaN sorts last
                at_ = lambda k: Y.gather(0, k.floor().long()).lerp(Y.gather(0, k.ceil().long()), k.frac())[0]
                lo, hi = (at_((n - 1).clamp(min=0) * q) for q in (0.05, 0.95))
                good &= (hi - lo).amax(-1) < still
            full[at] = torch.nan_to_num(torch.nanmedian(X, 0).values, nan=0.0).round().byte().cpu().numpy()
            seen[at] = good.cpu().numpy()
            return full, seen

        full, seen = filled(img, valid, near)
        # and one for the wires alone (they hang beside the arm, too): what keeps its colour while the arm moves is not the arm
        bare = dict(zip(("img", "valid"), filled(full, seen, bare, rm.STILL)))
        return dict(img=img, valid=valid, near=dict(img=full, valid=seen), bare=bare, K=K, T=cam.T_color_base(), w=w, h=h,
                    frames=len(acc), used=used)

    # ------------------------------------------------------------------------------------------------------ keyframes
    def keyframes(self):
        """Wrist colour frames taken while the tip moved slower than SLOW_MPS, spread by farthest-point sampling over
        (camera centre, viewing direction). Their poses are the joint readings' until arm_fix() has checked them."""
        self.keys = []
        cands = []
        for cf in self.frames:
            if cf.fixed or not len(cf.color_t):
                continue
            spd = rm.tip_speed(self.robot, cf.joints, cf.color_t + cf.t_color_used)
            ok = np.flatnonzero(spd < SLOW_MPS)
            if len(ok) == 0:
                continue
            T = cf.T_color_base(self.robot, ok)
            Tb = np.stack([inv(t) for t in T])
            for j, i in enumerate(ok):
                cands.append((cf, i, Tb[j][:3, 3], Tb[j][:3, 2]))
        if not cands:
            return
        X = np.array([np.r_[c[2], 0.1 * c[3]] for c in cands])
        pick = [int(np.argmin(np.linalg.norm(X - X.mean(0), axis=1)))]
        dmin = np.linalg.norm(X - X[pick[0]], axis=1)
        while len(pick) < min(MAX_KEYFRAMES, len(cands)):
            k = int(np.argmax(dmin))
            if dmin[k] < 0.01:
                break
            pick.append(k)
            dmin = np.minimum(dmin, np.linalg.norm(X - X[k], axis=1))
        pick.sort(key=lambda k: (cands[k][0].name, cands[k][1]))
        # colour self-mask: the edges (and colours) that stay put while the camera moves (the gripper)
        cf0 = cands[pick[0]][0]
        cam = cf0.cam
        K, w, h = cam.color.K, cam.color.w, cam.color.h
        groups = {}
        for k in pick:
            groups.setdefault(id(cands[k][0]), (cands[k][0], []))[1].append(cands[k][1])
        imgs = {}
        for cf, ii in groups.values():
            ii = sorted(ii)
            for i, im in zip(ii, cf.color(ii)):
                imgs[(cf.name, i)] = im
        still = rm.self_mask_from_colour(list(imgs.values()))
        for j, k in enumerate(pick):
            cf, i = cands[k][0], cands[k][1]
            t = np.array([cf.color_t[i] + cf.t_color_used])
            key = dict(name=f"wrist k{j:02d} {os.path.basename(cf.rec)} f{i}", img=imgs[(cf.name, i)], K=K,
                       T=cf.T_color_base(self.robot, [i])[0], w=w, h=h, cf=cf, i=int(i), cam=cf.cam, still=still,
                       q=np.array(cf.qc[i], float), pose_ok=None, pose_residual_mm=None,
                       joint_speed=float(cf.joints.speed(t)[0]) if hasattr(cf.joints, "speed") else 0.0)
            key["valid"] = self._key_valid(key)
            self.keys.append(key)
        self.scores["wrist_keyframes"] = dict(count=len(self.keys), candidates=len(cands),
                                              colour_self_mask_share=round(float(still.mean()), 4))
        self.log(f"  {len(self.keys)} wrist keyframes of {len(cands)} slow frames; colour self-mask "
                 f"{still.mean() * 100:.1f} %")

    def _key_valid(self, k):
        """(h, w) bool: a wrist keyframe's pixels without the robot, at the pose and readings it has now."""
        q, T, K, w, h = k["q"][None], k["T"][None], k["K"], k["w"], k["h"]
        rob = self.rr_w.depth(q, T, K, w, h)
        m = rm.dilate(torch.isfinite(rob), 6)[0].cpu().numpy() | k["still"]
        ch = self.rr_chassis.depth(q, T, K, w, h)
        if torch.isfinite(ch).any():
            z = float(torch.median(ch[torch.isfinite(ch)]))
            r = int(np.ceil(float(K[0, 0]) * CHASSIS_MARGIN_M / max(z, 0.05)))
            m |= rm.dilate(torch.isfinite(ch), r)[0].cpu().numpy()
        return ~m & k["cf"].crect.inside

    # ------------------------------------------------------------------------------------------------------ arm fix
    def arm_plates(self, plane, depth=None, moved=None):
        """The fixed cameras' pictures over their own (median) depth, of the table (n, d) and what stands on it (armfix.Plate).
        moved {camera id: T (base -> base)}: as if they were moved so."""
        (n, d), depth = plane, depth or self.median_depth

        def inside(P):
            h = P @ n + d
            return (P[:, 0] >= BOX_X[0]) & (P[:, 0] <= BOX_X[1]) & (P[:, 1] >= BOX_Y[0]) & (P[:, 1] <= BOX_Y[1]) & \
                (h >= BOX_H[0]) & (h <= BOX_H[1])

        def at(cid):
            p, (view, med) = self.plate[cid], depth[cid]
            if moved:
                back = inv(moved[cid])
                p, view = dict(p, T=p["T"] @ back), PinView(view.name, view.group, view.K, view.T @ back, view.w, view.h)
            return armfix.Plate(p, view, med, inside)
        return {cid: at(cid) for cid in self.plate if cid in depth}

    def arm_fix(self):
        """The wrist keyframes' poses checked against the fixed cameras, corrected together where that makes them right,
        and their pose_ok set (armfix.py); views() leaves out those that stay wrong. Not without a fixed camera (nothing
        to check with) and not for the twin (its poses are the simulator's)."""
        if not self.keys or not self.plate or not self.median_depth or self.rig.meta.get("robot") == ROBOT_TWIN:
            return
        plates, read = self.arm_plates(self.plane), [dict(k) for k in self.keys]

        def as_read():
            self.arm_line = None
            for k, was in zip(self.keys, read):
                k.clear()
                k.update(was)

        def by_pictures():
            if self.keys_from_pictures(plates):
                s = armfix.correct(self.keys, plates, self.robot, log=self.log, by="pictures")
                if s["state"] != "left out":
                    return dict(s, by_pictures=self.arm_line[0]["scores"])
                as_read()                           # they contradict each other: then as without that
        optional("arm camera", self.keys_from_depth, as_read, self.warn)
        s = optional("arm camera", by_pictures, as_read, self.warn) if self.arm_line is None else None
        s = s or armfix.correct(self.keys, plates, self.robot, log=self.log, by="depth")
        if s["state"] == "corrected":
            for k in self.keys:
                k["valid"] = self._key_valid(k)     # the chassis is elsewhere in the picture now
        if s["state"] == "left out":
            self.calib_notes.append(f"the arm camera's pictures were not used: {s['why']}")
        if s.get("one_spot"):
            self.calib_notes.append("the arm camera's correction rests on one spot of the scene: wrong if that object "
                                    "moved during the recording")
        if not any(k["pose_ok"] is not False for k in self.keys):
            self.mode = "fixed"                     # as a scan without the arm camera
        self.scores["arm_camera"] = s
        if self.debug:
            with open(os.path.join(self.debug, "arm_frames.json"), "w") as f:
                json.dump(dict(s, keyframes=[dict(name=k["name"], pose_ok=k["pose_ok"], residual_mm=k["pose_residual_mm"],
                                                  joint_speed_dps=round(float(np.degrees(k["joint_speed"])), 1),
                                                  T_cam_base=k["T"].round(6).tolist()) for k in self.keys]),
                          f, indent=1, default=_json_default)

    def views(self):
        """[(name, group, img, valid, K, T, w, h, plate)] every colour view the build segments and textures from. A wrist
        keyframe's pose_ok: True (checked against the fixed cameras), None (nothing to check it with); those found wrong
        are not among the views."""
        out = []
        for cid, p in self.plate.items():
            out.append(dict(name=f"{cid} plate", group=cid, plate=True, **p))
        for k in self.keys:
            if k["pose_ok"] is False:
                continue
            out.append(dict(name=k["name"], group="wrist", plate=False, img=k["img"], valid=k["valid"], K=k["K"],
                            T=k["T"], w=k["w"], h=k["h"], pose_ok=k["pose_ok"], when=k.get("when")))
        return out

    # ------------------------------------------------------------------------------------------------------ mesh
    def carved(self, V, F, h, frames=CARVE_FRAMES, log=True):
        """Faces above the support that lie where the arm's body was during the recordings (robotmask.swept_samples)."""
        qs = [cf.qd if len(cf.qd) else cf.qc for cf in self.frames]
        qs = np.concatenate([q for q in qs if len(q)] or [np.zeros((0, 6))])
        out = np.zeros(len(F), bool)
        if len(qs) == 0:
            return out
        qs = qs[np.linspace(0, len(qs) - 1, min(frames, len(qs))).round().astype(int)]
        if getattr(self, "_swept", None) is None:
            self._swept = rm.swept_samples(self.robot, qs, rng=np.random.default_rng(0))
        S = self._swept
        c = V[F].mean(1)
        cand = h[F].min(1) > CARVE_ABOVE_M
        if cand.any():
            d, _ = cKDTree(S).query(c[cand], distance_upper_bound=rm.CARVE_M)
            out[np.flatnonzero(cand)[np.isfinite(d)]] = True
        if log:
            self.scores.setdefault("robot", {})["carved_faces"] = int(out.sum())
            self.log(f"  carved {int(out.sum())} faces where the arm's body was ({len(qs)} readings)")
        return out

    def low_weight_points(self, w=PROPOSAL_WEIGHT_MIN):
        """Vertices of the fused surface down to weight w inside the workspace box, carved like the mesh: where the
        object proposals look for small things standing on a platform."""
        V, F, _ = self.tsdf.mesh(w)
        if len(F) == 0:
            return np.zeros((0, 3))
        n, d = self.plane
        h = V @ n + d
        inbox = (V[:, 0] >= BOX_X[0]) & (V[:, 0] <= BOX_X[1]) & (V[:, 1] >= BOX_Y[0]) & (V[:, 1] <= BOX_Y[1]) & \
                (h >= BOX_H[0]) & (h <= BOX_H[1])
        keepf = inbox[F].all(1)
        keepf &= ~self.carved(V, F, h, log=False)
        return V[np.unique(F[keepf])]

    def mesh(self):
        V, F, N = self.tsdf.mesh(self.weight_min)
        self.log(f"  TSDF mesh: {len(V)} vertices, {len(F)} faces (weight >= {self.weight_min})")
        if len(F) == 0:
            raise RuntimeError("the fused surface is empty")
        planes = sf.ransac_planes(V, N, self.rng)
        pi, area = sf.primary_support(planes, V)
        self.support = None
        if pi is None:
            self.log("  no horizontal plane within reach: no support surface, no objects")
            h = V[:, 2]
            n, d = np.array([0, 0, 1.0]), 0.0
        else:
            n, d, inl = planes[pi]
            self.log(f"  support plane: n {np.round(n, 4).tolist()}, height {-d / n[2]:.4f} m at the base axis, "
                     f"{area:.2f} m2 within reach")
            h = V @ n + d
        self.plane = (n, d)
        inbox = (V[:, 0] >= BOX_X[0]) & (V[:, 0] <= BOX_X[1]) & (V[:, 1] >= BOX_Y[0]) & (V[:, 1] <= BOX_Y[1]) & \
                (h >= BOX_H[0]) & (h <= BOX_H[1])
        keepf = inbox[F].all(1)
        keepf &= ~self.carved(V, F, h)
        Vb, Fb, used = submesh(V, F, keepf)
        Nb = N[used]
        comp = drop_small_components(Vb, Fb)
        Vb, Fb, used2 = submesh(Vb, Fb, comp)
        Nb = Nb[used2]
        self.V, self.F, self.N = Vb, Fb, Nb
        self.h = Vb @ n + d
        self.log(f"  workspace box: {len(Vb)} vertices, {len(Fb)} faces")
        if pi is not None:
            P_inl = V[inl & inbox]
            fit_rms = float(np.sqrt(np.mean((P_inl @ n + d) ** 2))) if len(P_inl) else float("nan")
            box_fn = lambda C: (C[..., 0] >= BOX_X[0]) & (C[..., 0] <= BOX_X[1]) & (C[..., 1] >= BOX_Y[0]) & \
                (C[..., 1] <= BOX_Y[1])
            self.support = sf.Support("support", n, d, P_inl, box_fn)
            self.scores["support"] = dict(normal=np.round(n, 5).tolist(), d=round(float(d), 5),
                                          area_within_reach_m2=round(float(area), 3), fit_rms_mm=round(fit_rms * 1000, 2),
                                          planes_found=len(planes))

    def robot_footprint(self, touch_m=ROBOT_TOUCH_M):
        """Where the robot's base stands on the support (base_link's vertices within touch_m of the plane, convex hull
        in the plane): footprint fn over points (..., 3), or None if the base does not stand on it. Nothing measures
        the support there; it becomes completed support, not a hole."""
        if self.support is None:
            return None
        from .urdf import LINKS
        V, _ = self.robot.posed(np.zeros(6), exclude=[l for l in LINKS if l != "base_link"])
        n, d = self.plane
        P = V[np.abs(V @ n + d) < touch_m]
        if len(P) < 3:
            return None
        sp = self.support
        q = np.stack([(P - sp.o) @ sp.u, (P - sp.o) @ sp.v], 1)
        hull = cv2.convexHull(q.astype(np.float32))[:, 0].astype(float)
        if len(hull) < 3:
            return None
        tri = Delaunay(hull)
        self.scores.setdefault("robot", {})["footprint_cm2"] = round(float(cv2.contourArea(hull.astype(np.float32))) * 1e4, 1)

        def fn(C):
            Q = np.stack([(C - sp.o) @ sp.u, (C - sp.o) @ sp.v], -1)
            return tri.find_simplex(Q.reshape(-1, 2)).reshape(Q.shape[:-1]) >= 0
        return fn

    # ------------------------------------------------------------------------------------------------------ objects
    def robot_points(self, nposes=20):
        """Robot surface samples over the recordings' poses (to keep clusters off the robot)."""
        qs = []
        for cf in self.frames:
            q = cf.qd if len(cf.qd) else cf.qc
            if len(q):
                qs.append(q[np.linspace(0, len(q) - 1, min(len(q), nposes)).round().astype(int)])
        qs = np.concatenate(qs)[:: max(1, len(qs) // nposes)]
        P = np.concatenate([self.robot.posed(q)[0] for q in qs])
        return P[self.rng.choice(len(P), min(len(P), 400_000), replace=False)]

    def _debug_topdown(self, excl, px=0.0025):
        """objects_topdown.png: the box's surface seen from above (base x up, y left), grey by height above the
        support, points kept off as robot in red, each seed's footprint outlined in green with its id."""
        n, d = self.plane
        h = self.V @ n + d
        x0, x1, y0, y1 = BOX_X[0], BOX_X[1], BOX_Y[0], BOX_Y[1]
        W, H = int((y1 - y0) / px), int((x1 - x0) / px)
        r = np.clip(((y1 - self.V[:, 1]) / px).astype(int), 0, W - 1)
        c = np.clip(((x1 - self.V[:, 0]) / px).astype(int), 0, H - 1)
        img = np.zeros((H, W, 3), np.uint8)
        g = np.clip(40 + h / 0.12 * 215, 0, 255).astype(np.uint8)
        img[c, r] = np.stack([g, g, g], 1)
        ex = excl(self.V) & (h > 0.006)
        img[c[ex], r[ex]] = (0, 0, 255)
        for s in self.seeds:
            rr = np.clip(((y1 - s.P[:, 1]) / px).astype(int), 0, W - 1)
            cc = np.clip(((x1 - s.P[:, 0]) / px).astype(int), 0, H - 1)
            cv2.rectangle(img, (int(rr.min()), int(cc.min())), (int(rr.max()), int(cc.max())), (0, 255, 0), 1)
            cv2.putText(img, str(s.id), (int(rr.min()), max(int(cc.min()) - 3, 10)), 0, 0.4, (0, 255, 0), 1)
        cv2.imwrite(os.path.join(self.debug, "objects_topdown.png"), img)

    def scene_depth(self, view):
        return raster.render(self.V, self.F, view["T"], view["K"], view["w"], view["h"])[0][0].cpu().numpy()

    def objects(self):
        self.seeds, self.masks, self.stacks, self.thin = [], {}, [], []
        ahead, self.sam_ahead = getattr(self, "sam_ahead", None), None
        if self.support is None:
            return
        tree = cKDTree(self.robot_points())
        robot = excl = lambda P: tree.query(P, distance_upper_bound=0.03)[0] < 0.03
        self.robot_excl, on_kept = excl, []
        if self.kept is not None:                   # what is known to stand there is no new thing, but there can be one on it
            on_kept = kp.on_top(self.kept, np.concatenate([self.V, self.low_weight_points()]), BOX_H[1], lambda P: robot(P) | self.kept.known(P))
            on = cKDTree(np.concatenate([s.P for s in on_kept])) if on_kept else None
            self.robot_excl = excl = lambda P: robot(P) | self.kept.known(P) | (on is not None and on.query(P, distance_upper_bound=0.015)[0] < 0.015)
            self.view_list = self.views()           # its outlines keep the table's paint clean, with or without a new thing
        walls = []
        open_ = lambda P: np.any([surr.seen_past(P, v, D) for v, D in self.median_depth.values()] or [np.zeros(len(P), bool)], axis=0)
        self.seeds = ob.clusters(self.V, self.plane, excl, BOX_H[1], log=self.log, P_extra=self.low_weight_points(),
                                 P_depth=self.raw_points(0.004), walls=walls, open_fn=open_,
                                 tables=getattr(self, "tables", ())) + on_kept
        for k, s in enumerate(self.seeds if on_kept else ()):
            s.id = k
        if self.debug:
            self._debug_topdown(excl)
            np.savez_compressed(os.path.join(self.debug, "objects_input.npz"), V=self.V.astype(np.float32),
                                n=self.plane[0], d=self.plane[1], excl=excl(self.V))
        if not self.seeds and not walls:
            return
        self.seed_depth()
        self.view_list = self.views()
        if ahead is not None:
            ahead.give(self.view_list)
        sam = Sam()
        self.sam_name = sam.name
        for v in self.view_list:
            v["scene_depth"] = self.scene_depth(v)
        with self.T("hollow"):
            self._optional("hollow things", self.join_hollow, sam, walls)
        if not self.seeds:
            return
        self._segment(sam, debug=False)
        self._optional("stacks", self.split_stacks, sam)
        with self.T("touching"):
            self._optional("things that touch", self.split_touching, sam)
        with self.T("flush"):
            self._optional("flush stacks", self.split_stacks, sam, True)
        with self.T("rests"):
            self._optional("what things stand on", self.put_down, sam)
        for s in self.seeds + [b for b, *_ in self.stacks]:
            s.views = None
        self.drop_legs()
        with self.T("low"):
            self._optional("low things", self.find_low, sam)
        self._segment(sam, debug=bool(self.debug), only=())
        with self.T("standing"):
            self._optional("standing", self.find_standing, sam)
        with self.T("thin parts"):
            self._optional("thin parts", self.grow_thin, sam)
        self.sharpen(sam)
        self._optional("the arm's outlines", self.arm_outlines, sam)
        for v in self.view_list:
            v.pop("sam_encoding", None)
        del sam
        torch.cuda.empty_cache() if DEV.type == "cuda" else None

    def _optional(self, name, step, *args):
        """device.optional for a step that changes the seeds, their masks, the stacks or its last label map (args)."""
        old = [(o, dict(vars(o))) for o in getattr(self, "seeds", ())]
        masks = {k: [(e, dict(e)) for e in es] for k, es in getattr(self, "masks", {}).items()}
        stacks, labs = list(getattr(self, "stacks", ())), [(a, a.copy()) for a in args if isinstance(a, np.ndarray)]

        def undo():
            for o, d in old:
                vars(o).clear()
                vars(o).update(d)
            for e, d in (x for es in masks.values() for x in es):
                e.clear()
                e.update(d)
            for a, b in labs:
                a[...] = b
            self.seeds, self.masks, self.stacks = [o for o, _ in old], {k: [e for e, _ in es] for k, es in masks.items()}, stacks
        return optional(name, lambda: step(*args), undo, self.warn)

    def looks(self):
        """[(camera centre, its raw median depth's points)] of the fixed cameras, flying pixels dropped."""
        out = []
        for view, med in self.median_depth.values():
            y, x = np.nonzero(flying_free(med))
            out.append((view.C, view.backproject(x + 0.0, y + 0.0, med[y, x])))
        return out

    def join_hollow(self, sam, walls):
        """The walls of a hollow thing (hollow.find) become one seed; every other seed stays, but for its number."""
        found = hollow.find(self.seeds, self.looks(), sam, self.view_list, walls, log=self.log, arm=self.arm_kept)
        for parts, r in found:
            s = hollow.join(parts, r)
            at = [o in parts for o in self.seeds] + [True]
            self.seeds.insert(at.index(True), s)
            self.seeds = [o for o in self.seeds if o not in parts]
            self.log(f"    seed {s.id} is hollow: one thing of the seeds {[o.id for o in parts]}")
        if found:
            for k, s in enumerate(self.seeds):          # the masks' step finds a seed at its id
                s.id = k
            self.seed_depth()

    def drop_legs(self):
        """A seed that is a leg of a fixed camera's own tripod (tripod.is_leg) loses its masks: no object then. Its few
        faces go the way of the measured scene's other ones (the cleanup may drop them); what shows the leg is the tripod
        fitted under its camera (surroundings). It keeps its id, and so does every other seed (their fits' random
        numbers hang on it)."""
        n, d = self.plane
        for cid, p in self.plate.items():
            # what the other cameras see of it; with flying pixels: a leg is too thin to have others
            X = [v.backproject(*np.nonzero(m > 0)[::-1], m[m > 0]) for c, (v, m) in self.median_depth.items() if c != cid]
            if not X:
                continue
            M, _ = surr.mount_of(p["T"], n)
            for s in self.seeds:
                if s.on is None and self.masks.get(s.id) and tripod.is_leg(s.P, M, n, d, np.concatenate(X)):
                    self.masks.pop(s.id)
                    self.log(f"    object {s.id} is a leg of the {cid} camera's tripod: no object")

    def find_standing(self, sam):
        """A seed with its two masks for every thing on a platform that the depth did not show (standing.py)."""
        vs = [v for v in self.view_list if v["plate"]]
        if len(vs) != 2 or len(self.median_depth) != 2:
            return
        for s in [s for s in self.seeds if s.platform and s.top_m]:
            top, on = s.top_m, {o.id for o in self.seeds if o.level > s.level}
            hidden = [np.any([e["mask"] for k in on for e in self.masks.get(k, []) if e["ok"] and e["view"] is v] or
                             [np.zeros((v["h"], v["w"]), bool)], 0) for v in vs]
            got, near = [], []
            X, _ = standing.grid(s, top, standing.STEP_M, [0.0])
            for i, v in enumerate(vs):
                view, med = self.median_depth[v["group"]]
                y, x = np.nonzero(flying_free(med))
                P = view.backproject(x + 0.0, y + 0.0, med[y, x])
                P = P[abs(s.plane[0] @ P.T + s.plane[1] - top) < standing.FLAT_M]
                near.append(dict(v, **v["near"]))
                got.append(standing.ask(sam, near[i], X, standing.shown(P, v), hidden[i]))
            mm3 = standing.VOXEL_M
            X, h = standing.grid(s, top, mm3, np.arange(mm3 / 2, standing.HIGH_M, mm3))
            found = standing.pairs(got, near, hidden, X, h)
            for body, *_ in found[standing.MOST:]:
                self.log(f"    on object {s.id} at {body.mean(0).round(3).tolist()}: one more seen by the colour alone, left out")
            for body, masks, fill, flat in found[:standing.MOST]:
                o = standing.seed(body, s, 1 + max(a.id for a in self.seeds), top)
                self.seeds.append(o)
                self.masks[o.id] = [dict(view=v, mask=m, raw=m, sam_iou=1.0, ok=True, area=float(m.sum()),
                                         box=sharp._box(np.argwhere(m)[:, ::-1], v["w"], v["h"]))
                                    for v, m in zip(vs, masks)]
                self.log(f"    object {o.id}: seen by the colour alone on object {s.id}, "
                         f"{[int(m.sum()) for m in masks]} px; "
                         f"a body on it fills them to {fill:.2f}, a flat one to {flat:.2f}; "
                         f"centre {o.centre.round(3).tolist()}")

    def seed_depth(self):
        """Each seed's points from the fixed cameras' raw median depth (flying pixels dropped): ob.assign_depth, then
        Seed.add_measured. They reach the parts of an object the fused surface's core leaves out."""
        P = self.raw_points(0.004)
        if P is None:
            return
        Q = ob.assign_depth(self.seeds, P)
        for s, q in zip(self.seeds, Q):
            s.add_measured(q)
        self.log(f"  raw depth points per object: {[len(q) for q in Q]}; core width / reach (mm): "
                 f"{[(round(s.core_width * 1000), round(s.reach * 1000)) for s in self.seeds]}")

    def raw_points(self, h_min):
        """The fixed cameras' raw median depth as points (n, 3) in the workspace box, from h_min above the support up,
        flying pixels dropped; None without a camera."""
        Ps = []
        for cid, (view, med) in (getattr(self, "median_depth", None) or {}).items():
            ok = flying_free(med)
            vv, uu = np.nonzero(ok)
            P = view.backproject(uu + 0.0, vv + 0.0, med[vv, uu])
            n, d = self.plane
            h = P @ n + d
            inb = (P[:, 0] >= BOX_X[0]) & (P[:, 0] <= BOX_X[1]) & (P[:, 1] >= BOX_Y[0]) & (P[:, 1] <= BOX_Y[1]) & \
                  (h > h_min) & (h < BOX_H[1])
            Ps.append(P[inb] if self.kept is None else P[inb][~self.kept.known(P[inb])])
        return np.concatenate(Ps) if Ps else None

    def split_touching(self, sam):
        """A seed that holds several things that touch (divide.split) becomes one seed a thing, the lowest with its number,
        each with the outlines that told them apart in the plates; every other seed stays as it is."""
        cams = [divide.points(v, *self.median_depth[v["group"]]) for v in self.view_list
                if v["plate"] and v["group"] in self.median_depth]
        plain = lambda s: rim(s) is None and getattr(s, "slab", None) is None
        asked = []
        for p in [p for p in self.seeds if p.platform and p.on is None]:
            all_ = [p]          # what stands on it, on that, ...: one of them that goes on below it was cut in two by its level
            for s in sorted(self.seeds, key=lambda s: s.level):
                all_ += [s] if any(s.on is o for o in all_) else []
            if all(map(plain, all_)) and any(divide.goes_on(s, cams, sam) for s in all_[1:]):
                s = ob.Seed(p.id, np.concatenate([o.P for o in all_]), p.cells, p.plane, p.grid)
                s.add_measured(np.concatenate([o.Q for o in all_]))
                asked.append((s, all_, len(all_), ()))
        for w in {id(s.whole): s.whole for s in self.seeds if s.whole is not None}.values():
            all_ = [s for s in self.seeds if s.whole is w]      # a level cut them out of something flat: it is one more
            if all(plain(s) and not s.platform for s in all_):
                s = ob.Seed(all_[0].id, w[1], (w[0], all_[0].cells[1]), all_[0].plane, all_[0].grid)
                s.height = max(o.height for o in all_)
                asked.append((s, all_, len(all_) + 1, all_))
        asked += [(s, [s], 1, ()) for s in self.seeds if (plain(s) or rim(s) is not None and not hollow.holds(s)) and not s.platform]
        for s, old, least, cores in asked:
            got = divide.split(s, cams, sam, log=self.log, cores=cores) if all(any(o is a for a in self.seeds) for o in old) else []
            if len(got) < least or not got:
                continue
            for k, (a, _) in enumerate(got):
                a.id = k
            # a mug or an open box that touched something is hollow only now, a box's walls may be a piece each
            hollows = hollow.find([a for a, _ in got], self.looks(), sam, self.view_list, log=self.log, arm=self.arm_kept)
            within = [a for a, _ in got if rim(s) is not None and hollow.surrounds(s.ring, a)]
            if within:          # one was found already: what its rim surrounds is that thing, however many pieces a picture makes of it
                hollows = [(within, s.ring)] + [h for h in hollows if not any(a is b for a in h[0] for b in within)]
            for parts, r in hollows:
                s = hollow.join(parts, r)
                got = [(s, shown if len(parts) == 1 else []) for a, shown in got if a is parts[0]] + \
                    [g for g in got if not any(g[0] is a for a in parts)]
                for a, _ in got:
                    a.on = s if any(a.on is o for o in parts) else a.on
            new = [a for a, _ in got]
            ids = [o.id for o in old] + list(range(len(self.seeds), len(self.seeds) + len(new)))
            for a, i in zip(new, ids):
                a.id = i
            self.seeds = sorted([o for o in self.seeds if not any(o is a for a in old)] + new, key=lambda o: o.id)
            for o in old:
                self.masks.pop(o.id, None)
            self._segment(sam, only={a.id for a in new})
            for a, shown in got:
                for v, m, q in shown:
                    m = m & np.asarray(v["valid"], bool)
                    if m.sum() < sharp.MIN_POINTS:
                        continue
                    es = self.masks.setdefault(a.id, [])
                    es[:] = [dict(view=v, mask=m, raw=m, sam_iou=q, ok=True, area=float(m.sum()), sharp=m,
                                  box=sharp._box(np.argwhere(m)[:, ::-1], v["w"], v["h"]))] + \
                        [e for e in es if e["view"] is not v]

    def put_down(self, sam):
        """A thing that stands beside what it was taken to stand on (rests.beside) gets its lower part back, and outlines that
        are not cut off at the old level any more; those that told touching things apart stay."""
        raw = self.raw_points(-rests.LOW_M)
        moved = rests.beside(self.seeds, raw, log=self.log) if raw is not None else ()
        if not moved:
            return
        told = {k: [e for e in self.masks.pop(k, []) if e.get("sharp") is not None] for k in moved}
        self._segment(sam, only=moved)
        for k, es in told.items():
            self.masks[k] = es + [e for e in self.masks.get(k, []) if not any(e["view"] is o["view"] for o in es)]

    def find_low(self, sam):
        """A seed with its masks for every low thing that the height map did not take (low.find), after all the others."""
        P = self.V[~self.robot_excl(self.V)].astype(float)
        got = low.find(P, self.plane, self.seeds, [v for v in self.view_list if v["plate"]], sam, log=self.log)
        if not got:
            return
        self.seeds += [s for s, _ in got]
        raw = self.raw_points(0.004)
        for s, q in zip(self.seeds, ob.assign_depth(self.seeds, raw) if raw is not None else ()):
            if any(s is a for a, _ in got):
                s.add_measured(q)
        self._segment(sam, only={s.id for s, _ in got})

    def grow_thin(self, sam):
        """self.thin: the thin parts that the seeds' cores leave out (thinparts.find). Changes nothing yet: join_thin does, after the fits."""
        plain = [s for s in self.seeds if not (s.platform or s.on or s.low or s.colour_only or unmeasured(s)) and rim(s) is None
                 and getattr(s, "slab", None) is None]

        def others(s, v):
            return np.any([e["mask"] for o, es in self.neighbours(s) for e in es if e["view"] is v and e["ok"]] or [np.zeros((v["h"], v["w"]), bool)], 0)

        def taken(s, X):
            return np.any([o.footprint_fn(0.0, core=True)(X) for o in self.seeds if o is not s] or [np.zeros(X.shape[:-1], bool)], 0) | self.robot_excl(X.reshape(-1, 3)).reshape(X.shape[:-1])
        self.thin = thinparts.find(plain, self.masks, self.view_list, sam, others, taken, log=self.log)
        return [s.id for s, *_ in self.thin]

    def join_thin(self, s, X, body, whole):
        """Give s the thin part at X, a solid of its own on what the fits made of the rest, or make it the round body lying,
        where that foretells the wholes better (thinparts.find)."""
        r = self.results.get(s.id, {})
        if not r.get("dep_views") and body is None:
            return
        base = (heldout.shape_mesh(r["res"], r["hyp"], n=28) if r.get("accepted") else r.get("hull") if r.get("keep") == "hull"
                else None if r.get("keep") == "scene" else self.measured_mesh(s))
        alone, new = thinparts.agree(base, whole) if base is not None else 0.0, body
        if body is None and base is not None:
            V, F = base
            c = V[F]
            if r.get("accepted") and (np.cross(c[:, 1] - c[:, 0], c[:, 2] - c[:, 0]) * (c.mean(1) - V.mean(0))).sum() < 0:
                F = F[:, [0, 2, 1]]
            (n, d), high = s.plane, (V @ s.plane[0] + s.plane[1]).max()
            if 0.85 * s.height < high < s.height:          # its height is measured best
                V = V + ((V @ n + d) * (s.height / high - 1))[:, None] * n
            part = thinparts.solid(s, X, whole, V)
            if part is not None:
                (V2, F2), a = part
                V, how = thinparts.slid((V, F), a, (V2, F2), whole)
                self.log(f"[object_{s.id}] its thick part's faces moved by {np.round(np.array(how[1:]) * 1000)} mm: {how[0]:.3f}")
                new = np.concatenate([V, V2]), np.concatenate([F, F2 + len(V)])
        fits = thinparts.agree(new, whole) if new is not None else 0.0
        self.log(f"[object_{s.id}] the wholes agree with {'it as a round body lying' if body else 'its thin part on it'} to {fits:.3f}, without to {alone:.3f}")
        if new is None or fits < (alone - thinparts.SAME if body else alone + thinparts.BETTER):
            return
        X = body[0] if body else X
        thinparts.extend(s, X)
        thinparts.onto(X, self.masks.get(s.id, []), whole)
        r.update(accepted=False, keep="hull", union=True, hull=new, heldout=[], sdf_med_m=None, why="a thin part goes on from it",
                 describe="a round body with a thin end, lying" if body else f"{r.get('describe') or 'measured surface'} and a thin part")

    def split_stacks(self, sam, flush=False):
        """A seed that is several flat things lying on each other, at different angles (stack.split) or parallel books
        (piles.find), becomes one seed a level, each with its box and masks of its own; every other seed stays as it is.
        flush: asked again after split_touching, of what is left and of every level, where SAM's outlines part things that
        lie flush on each other (divide.flush); their seeds say so (flush)."""
        P = self.raw_points(-0.02)
        if P is None:
            return
        found = []
        cams = [divide.points(v, *self.median_depth[v["group"]]) for v in self.view_list
                if v["plate"] and v["group"] in self.median_depth] if flush else []
        for s in [s for s in self.seeds if rim(s) is None]:
            top = s.top_m if s.platform else ob.platform_level(s, standing=False)
            if flush:
                top = top or s.height
                if not hasattr(s, "joints"):
                    divide.look(s, cams, sam)
                hs = divide.flush(s, top)
                if not hs:
                    continue
            near = stack.around(P, s.plane, top, s.footprint_fn(0.02)) if top else None
            if near is None:
                continue
            if flush:
                b = getattr(s, "slab", None) or (stack.block(near, top) or [None])[0]
                slabs, by = [stack.Slab(b.p, T, B) for T, B in zip([top] + hs, hs + [0.0])] if b else [], sam
                self.log(f"      object {s.id}: one thing on another at {[round(h * 1000) for h in hs]} mm")
            else:
                slabs, by = stack.split(P, s.plane, top, log=self.log, near_it=near), sam
            if not slabs and not flush:
                # SAM's masks of parallel books join them or cut one in two: not asked for their sizes
                pics = [dict(v, hidden=self._others(s, v)) for v in self.view_list if v["plate"]]
                slabs, by = piles.find(near, s.plane, top, pics, log=self.log), None
            if not slabs:
                continue
            slabs = flush and self._fit_levels(s, slabs) or self._refine_levels(by, s, slabs)
            new = stack.seeds(s, slabs, [o for o in self.seeds if o is not s])
            for a in new:
                a.flush = flush
            self.seeds[self.seeds.index(s)] = new[0]
            self.seeds += new[1:]
            found.append(new)
            self.stacks.append((s, self.masks.pop(s.id, []), {a.id for a in new}))
            self.log(f"    object {s.id} is a stack of {len(new)}: objects {[a.id for a in new]}, highest first")
        if not found:
            return
        if flush:           # the others keep what split_touching gave them
            for s, q in zip(self.seeds, ob.assign_depth(self.seeds, self.raw_points(0.004))):
                if any(s is a for new in found for a in new):
                    s.add_measured(q)
        else:
            self.seed_depth()
        for new in found:
            self._segment_stack(sam, new)

    def _others(self, s, v):
        """The pixels of view v that show another seed than s, None without any."""
        hid = [e["mask"] for o in self.seeds if o is not s for e in self.masks.get(o.id, []) if e["ok"] and e["view"] is v]
        return np.any(hid, 0) if hid else None

    def _refine_levels(self, sam, s, slabs):
        """stack.refine with SAM's masks of the levels in the fixed cameras' pictures, asked in one enlarged crop around the
        stack (sharp.segment), then boards.fit; sam None: that alone. (Asking again from the refined levels gained nothing:
        once is enough.)"""
        pics = []
        for v in self.view_list:
            if not v["plate"]:
                continue
            p = stack.Picture(v, slabs, s.plane, self._others(s, v))
            if p.empty:
                continue
            if sam is None:
                pics.append(p)
                continue
            vis = [np.zeros(np.shape(v["valid"]), bool) for _ in slabs]
            for a, m in zip(vis, p.shows(slabs)):
                a[p.cut] = m
            pr = {i: q for i in range(len(slabs)) if (q := stack.prompt(vis, i)) is not None}
            if not pr:
                continue
            p.masks = [np.zeros(p.good.shape, bool) for _ in slabs]
            q = np.array([q[0] for q in pr.values()])
            got, _ = sharp.segment(sam, v["img"], [([*q[:, :2].min(0), *q[:, 2:].max(0)], [], []), *pr.values()])
            for m, i in zip(got[1:], pr):
                m, _, own = stack.level_mask(m, vis, i)
                if own:                         # else it is the level's own outline: no evidence
                    p.masks[i] = m[p.cut] & p.good
            pics.append(p)
        slabs = stack.refine(slabs, pics, log=self.log)
        return boards.fit(slabs, pics, self.log)["slabs"] if pics else slabs

    def _fit_levels(self, s, slabs):
        """levels.fit of flush levels to SAM's sure outlines (s.views, from divide.look) and the stack's own; None: no answer."""
        seen, own = [], {id(e["view"]): e["mask"] for e in self.masks[s.id] if e["ok"]}
        for e in s.views:
            p = stack.Picture(e["v"], slabs, s.plane, self._others(s, e["v"]))
            if not p.empty and id(e["v"]) in own:
                seen.append((p, levels.outlines(slabs, p, e, own[id(e["v"])][p.cut])))
        return levels.fit(slabs, seen, self.log)

    def _segment_stack(self, sam, levels):
        """Masks of a stack's levels in every view (stack.visible, stack.level_mask) in place of the whole stack's."""
        mesh = [heldout.shape_mesh(*stack.shape(a, plane_frame(a.plane[0], a.plane[1], a.centre)), n=12) for a in levels]
        for v in self.view_list:
            rd = [raster.render(V, F, v["T"], v["K"], v["w"], v["h"])[0][0].cpu().numpy() for V, F in mesh]
            vis = stack.visible(rd, v["scene_depth"], np.asarray(v["valid"], bool))
            pr = {i: p for i in range(len(levels)) if (p := stack.prompt(vis, i)) is not None}
            if not pr:
                continue
            got, iou = sam.segment(v["img"], *([p[j] for p in pr.values()] for j in range(3)), keep=v)
            for j, i in enumerate(pr):
                m, agree, own = stack.level_mask(got[j], vis, i)
                self.masks.setdefault(levels[i].id, []).append(
                    dict(view=v, mask=m, raw=got[j] if own else m, sam_iou=float(iou[j]), ok=True, box=pr[i][0],
                         area=float(m.sum())))
                if v["plate"]:
                    self.log(f"    {v['name']} object {levels[i].id}: {int(m.sum())} px, "
                             f"{'SAM' if own else 'its box, not SAM'} (they agree {agree:.2f})")

    def fit_level(self, s, sil, dep, Tbp):
        """fit()'s result for one level of a stack: its box is fitted already (stack.split, on the raw depth)."""
        res, hyp = stack.shape(s, Tbp)
        V, F = heldout.shape_mesh(res, hyp)
        # the raw depth's points on it, not the fused surface: that one is rounded where the books step back
        med, p90 = heldout.sdf_residual(hyp, 0, Tbp, s.Q)
        r = dict(res=res, hyp=hyp, accepted=True, why="", heldout=[], keep="shape", sdf_med_m=med, sdf_p90_m=p90,
                 fixed_iou=dict(shape=heldout.fixed_ious(V, F, sil)), describe=describe(res))
        self.log(f"[object_{s.id}] a level of a stack: {r['describe']}, base {s.slab.base * 1000:.0f} mm, top "
                 f"{s.slab.top * 1000:.0f} mm above the support; raw depth {med * 1000:.1f} mm off")
        return r

    def _segment(self, sam, debug=False, only=None):
        """SAM masks of every seed in every view into self.masks; only: of the seeds with these numbers. only=(): nothing
        (the masks are already there; the debug images only)."""
        pool, jobs = parallel(), []             # the masks' cleaning on the CPU, while SAM has the next view

        def clean(v, k, m, iou, p, valid):
            box = p[0]
            cut = ob.refine(m, v["K"], v["T"], self.seeds[k].plane, self.seeds[k], v["scene_depth"], p[3])
            cut, ok, a = ob.accept_mask(cut, iou, box, valid)
            return dict(view=v, mask=cut, raw=m, sam_iou=iou, ok=bool(ok), box=box, area=a)
        for v in self.view_list if only is None or only else ():
            sd = v["scene_depth"]
            valid = np.asarray(v["valid"], bool)
            pr = ob.prompts(self.seeds, v["K"], v["T"], v["w"], v["h"], sd, valid=valid)
            ids = [k for k in pr if only is None or k in only]
            if not ids:
                continue
            masks, iou = sam.segment(v["img"], [pr[k][0] for k in ids], [pr[k][1] for k in ids],
                                     [pr[k][2] for k in ids], keep=v)
            for j, k in enumerate(ids):
                job = functools.partial(clean, v, k, masks[j], float(iou[j]), pr[k], valid)
                jobs.append((k, pool.submit(job) if pool else job))
        for k, job in jobs:
            self.masks.setdefault(k, []).append(job.result() if pool else job())
        if debug:
            for v in self.view_list:
                self._debug_masks(v, list(self.masks))

    def _debug_masks(self, v, ids):
        img = v["img"].copy()
        for k in ids:
            for e in self.masks.get(k, []):
                if e["view"] is v:
                    col = np.array([(37 * (k + 1)) % 255, (91 * (k + 2)) % 255, (151 * (k + 3)) % 255], np.uint8)
                    img[e["mask"]] = (0.5 * img[e["mask"]] + 0.5 * col).astype(np.uint8)
                    cs, _ = cv2.findContours(e["mask"].astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
                    cv2.drawContours(img, cs, -1, (255, 255, 255) if e["ok"] else (255, 0, 0), 2)
        cv2.imwrite(os.path.join(self.debug, f"masks_{v['name'].replace(' ', '_')}.jpg"), img[..., ::-1])

    def sharpen(self, sam):
        """Sharp outlines (sharp.py) of the small objects in the plates, as their mask entries' "sharp": what the fit and
        the hull use. The first pass's masks stay for everything else. The refused ones last: their check is the hull of
        the other views."""
        for ok in (True, False):
            for s in self.seeds:
                if s.platform or getattr(s, "slab", None) is not None:
                    continue
                for e in self.masks.get(s.id, []):
                    if e["view"]["plate"] and bool(e["ok"]) == ok:
                        v = dict(e["view"], **e["view"]["near"]) if unmeasured(s) else e["view"]
                        m = sharp.refine(sam, v, e, s.Q, lambda: self._hull(s, *self.fit_inputs(s)[:2]),
                                         log=self.log, name=f"object_{s.id}")
                        e["sharp"] = e.get("sharp") if m is None else m         # (split_touching's stays)
        self._optional("outlines", self.settle_outlines, sam)

    def arm_outlines(self, sam):
        """Fine outlines in the arm camera's pictures of what one fixed camera alone shows, as their entries' "fine": they are
        the second witness of its size (heldout.witnesses). SAM's first ones there leave a strip of a thing out."""
        for s in self.seeds if self.arm_line else []:
            if unmeasured(s) or getattr(s, "slab", None) is not None or rim(s) is not None:
                continue
            want = {v.name for v in heldout.arm_views(self.fit_inputs(s)[0], s.centre)}
            for e in self.masks.get(s.id, []):
                if e["view"]["name"] in want and e["ok"]:
                    e["fine"] = sharp.refine(sam, e["view"], e, log=self.log, name=f"object_{s.id}", most=ARM_BOX_PX)

    def settle_outlines(self, sam):
        """Where the plates' outlines of a small object contradict each other, the wrong one again (twoviews.py)."""
        def has(e):
            return e["view"]["plate"] and (e["ok"] or e.get("sharp") is not None)
        for s in self.seeds:
            es = [e for e in self.masks.get(s.id, []) if has(e)]
            # (what the colour alone found is a pair one body fills, from the second picture: not judged in the first)
            if s.platform or unmeasured(s) or getattr(s, "slab", None) is not None or len(es) != 2:
                continue
            # what may hide it, as in fit_inputs: never what it stands on
            hide = [e for o, l2 in self.neighbours(s) if o.level >= s.level for e in l2 if has(e)]
            twoviews.settle(sam, es, lambda v: np.any([~np.asarray(v["valid"], bool)] + [
                e["mask"] for e in hide if e["view"]["name"] == v["name"]], 0), s.plane, s.height, self.log, f"object_{s.id}")

    # ------------------------------------------------------------------------------------------------------ fit
    def _hull(self, s, sil, dep, log=None, ahead=None):
        """The hull of seed s; ahead: the future of a fit worker that makes it (hull.carve_said), unless it has not begun."""
        name = f"object_{s.id}"
        if ahead is not None and not ahead.cancel():
            try:
                mesh, said = fitpool.result(ahead)
                for line in said:
                    log(line)
                return mesh
            except Exception as ex:
                heldout._pool_failed(ex, {name: ahead}, lambda text: self.warn(name, text), name, "the hull")
        return hull.carve(s, sil, dep, self._scene_depths(sil), log=log, name=name) if sil else None

    def _scene_depths(self, sil):
        """{view name: the depth of the scene's surface in it} for the views of these outlines."""
        names = {x[0].name for x in sil}
        return {v["name"]: v["scene_depth"] for v in getattr(self, "view_list", None) or []
                if v["name"] in names and v.get("scene_depth") is not None}

    def _dep_entries(self, s, cmask_by_cam):
        """Depth entries for seed s: each fixed camera's median depth with the object's colour mask carried onto the
        depth grid (depth pixel -> base -> colour pixel). A hollow thing's have no depth where they show its inside, and a
        camera without a colour mask of it (the colour picture ends before the depth's) gives its own points on it."""
        out = []
        for cid, (view, med) in self.median_depth.items():
            cm = cmask_by_cam.get(cid)
            if cm is None and rim(s) is None:
                continue
            if not hasattr(self, "_med_filled"):
                self._med_filled = {}
            if cid not in self._med_filled:
                # holes in the median (the robot's sweep, mostly) filled from the fused surface seen from that camera
                rd = raster.render(self.V, self.F, view.T, view.K, view.w, view.h)[0][0].cpu().numpy()
                self._med_filled[cid] = np.where(med > 0, med, np.where(rd > 0, rd, 0)).astype(np.float32)
            med = self._med_filled[cid]
            if cm is None:
                om = hollow.own_mask(s, view, med)
                if om.sum() >= 30:
                    out.append((view, med, om, flying_free(med)))
                continue
            p = self.plate[cid]
            vv, uu = np.nonzero(med > 0)
            P = view.backproject(uu + 0.0, vv + 0.0, med[vv, uu])
            Pc = P @ p["T"][:3, :3].T + p["T"][:3, 3]
            z = np.maximum(Pc[:, 2], 1e-6)
            u = np.round(p["K"][0, 0] * Pc[:, 0] / z + p["K"][0, 2]).astype(int)
            v = np.round(p["K"][1, 1] * Pc[:, 1] / z + p["K"][1, 2]).astype(int)
            ok = (u >= 0) & (u < p["w"]) & (v >= 0) & (v < p["h"])
            om = np.zeros(med.shape, bool)
            om[vv[ok], uu[ok]] = cm[v[ok], u[ok]]
            if om.sum() < 30:
                continue
            out.append((view, med.astype(np.float32), om, flying_free(med)))
        return out if rim(s) is None else hollow.outside(out, s.ring)

    def arm_height(self, s):
        """armdepth.height() of seed s by the arm camera's pictures, as fit_and_test takes it; None without them, and for a
        hollow thing: its pictures show the floor inside it."""
        if self.arm_kept and rim(s) is None:
            return functools.partial(ad.height, self.arm_kept, others=[o.P for o, _ in self.neighbours(s)])

    def _solid_points(self, s, dep):
        """The measured points (base) a shape of seed s is held against: the fused core's, a hollow thing's outside."""
        if rim(s) is None:
            return s.P[s.core]
        at = [(v, d, *np.nonzero(om & clean)) for v, d, om, clean in dep]
        return np.concatenate([v.backproject(x + 0.0, y + 0.0, d[y, x]) for v, d, y, x in at] or [np.zeros((0, 3))])

    def neighbours(self, s):
        """[(seed, its masks)] of the objects beside seed s, as s's fit sees them. To what is no level of it a stack is
        the one object it was before split_stacks: the levels' masks are all ok, and with each of them an occluder the
        outline of what stands on the stack had no outside left against the books.
        What the colour alone found hides nothing measured: it may be no part, and changes nothing else then. Nor does a
        slim low thing: it can hide only the lowest centimetre or two of what stands right behind it, while its mask would
        take away the outside that a hull is carved by."""
        out = {o.id: (o, self.masks.get(o.id, [])) for o in self.seeds
               if o is not s and not getattr(o, "slim", False) and (unmeasured(s) or not unmeasured(o))}
        for whole, masks, ids in getattr(self, "stacks", []):
            if s.id not in ids:
                out = {k: v for k, v in out.items() if k not in ids}
                out[whole.id] = (whole, masks)
        return list(out.values())

    def fit_inputs(self, s):
        """(silhouettes [(PinView, mask, ignore)], depth entries, base <- plane frame) for seed s."""
        def mask(e):
            return e["sharp"] if e.get("sharp") is not None else e["mask"] if e["ok"] else None
        ents = [e for e in self.masks.get(s.id, []) if mask(e) is not None]
        sil = []
        cm_by_cam = {}
        for e in ents:
            v = e["view"]
            pv = PinView(v["name"], v["group"], v["K"], v["T"], v["w"], v["h"])
            ign = ~(v["near"] if unmeasured(s) or e.get("near") else v)["valid"]
            # the mask as SAM gave it: completing a fixed camera's mask by the object's fused points (tried for the
            # 12-15 stack of books) took in the fused surface's smear and lost on both scenes (12-03 toy 0.87 -> 0.56)
            m = mask(e)
            # other objects' masks nearer than this one are occluders; never what it stands on: the book is all round
            # a toy on it, and with the book unknown the toy's outline had no outside left to carve by
            for o, l2 in self.neighbours(s):
                if o.level < s.level:
                    continue
                for e2 in l2:
                    if e2["view"] is v and mask(e2) is not None:
                        ign = ign | (mask(e2) & ~m)
            # where the raw depth says this object is and the mask does not, the mask is not trusted either way (a sharp
            # one is: its border is finer than the depth's pixels)
            if self.kept is not None:                       # a kept thing before this one hides it too, but for what it stands on
                ign = ign | (self.kept.before(v, s) & ~m)
            seen = ign
            dq = self._depth_px(s, v) if e.get("sharp") is None else None
            if dq is not None:
                ign = ign | (dq & ~m)
            if v.get("when") and self.arm_line:         # how far off (px, one sigma) the arm's place there puts the object
                t, r = v["when"]
                pv.off_px = float(v["K"][0, 0] * np.linalg.norm(self.arm_line[0]["line"].error(s.centre[None], np.array([t]), np.array([r]))[0, :3])
                                  / np.linalg.norm(s.centre - pv.C))
                pv.unseen = seen            # without what the depth says there: an outline so moved would be cut on one side
                pv.fine = e.get("fine")
            sil.append((pv, m, ign))
            if v["plate"]:
                cm_by_cam[v["group"]] = m
        # what the colour alone shows has no depth of its own: within its masks lies that of what is behind it
        dep = [] if unmeasured(s) else self._dep_entries(s, cm_by_cam)
        return sil, dep, plane_frame(s.plane[0], s.plane[1], s.centre)

    def _depth_px(self, s, v, grow=DEPTH_PX_GROW):
        """(h, w) bool: seed s's raw depth points (Seed.Q) that view v sees (the fused surface not in front of them),
        dilated by grow px; None without points."""
        Q = getattr(s, "Q", None)
        if Q is None or len(Q) < 10:
            return None
        T, K = v["T"], v["K"]
        Pc = Q @ T[:3, :3].T + T[:3, 3]
        z = Pc[:, 2]
        uv = Pc[:, :2] / np.maximum(z[:, None], 1e-6) * np.diag(K)[:2] + K[:2, 2]
        ui, vi = np.rint(uv[:, 0]).astype(int), np.rint(uv[:, 1]).astype(int)
        ok = (z > 0.05) & (ui >= 0) & (ui < v["w"]) & (vi >= 0) & (vi < v["h"])
        sd = v.get("scene_depth")
        if sd is not None and ok.any():
            i = np.flatnonzero(ok)
            dd = sd[vi[i], ui[i]]
            ok[i[(dd > 0) & (z[i] > dd + 0.01)]] = False
        out = np.zeros((v["h"], v["w"]), np.uint8)
        out[vi[ok], ui[ok]] = 1
        out = cv2.morphologyEx(out, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
        return cv2.dilate(out, np.ones((2 * grow + 1,) * 2, np.uint8)) > 0

    def measured_mesh(self, s):
        """(V, F) of the fused surface over seed s's footprint: the part the build keeps when the shape fails."""
        if getattr(self, "_fc", None) is None or len(self._fc) != len(self.F):
            self._fc = self.V[self.F].mean(1)
        fc = self._fc
        foot = s.footprint_fn(0.01)(fc) & (fc @ s.plane[0] + s.plane[1] > 0.003)
        if foot.sum() < 10:
            return None
        V, F, _ = submesh(self.V, self.F, foot)
        return V, F

    def trimmed(self, s, foot, fc, hs):
        """Of the faces foot of the fused surface (middles fc, hs over s's plane) those that are seed s's own: none a fixed
        camera's outline of it leaves out, and round its footprint only what stands clear of what the table reads there (the
        fused surface slopes down to the table over some 10 mm)."""
        own = s.footprint_fn(0.0)(fc)
        table = s.footprint_fn(0.03)(fc) & ~s.footprint_fn(0.01)(fc) & (np.abs(hs) < RING_TABLE_M)
        level = np.percentile(hs[table], 90) if table.sum() >= 50 else 0.0
        keep = foot & (own | (hs > max(level, 0.0) + RING_CLEAR_M))
        for v, m, ign in self.fit_inputs(s)[0]:
            if v.group == "wrist":
                continue
            uv, _ = v.project(fc[foot])
            i = np.rint(uv).astype(int)
            ok = ((i >= 0) & (i < [v.w, v.h])).all(1)
            i = np.clip(i, 0, [v.w - 1, v.h - 1])
            wide = cv2.dilate((m | ign).astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
            seen = wide[i[:, 1], i[:, 0]] | ~ok
            if seen[own[foot]].mean() >= RING_OUTLINE:          # else that outline is of a part of it only
                keep[np.flatnonzero(foot)[~seen]] = False
        return keep

    def depth_judge(self, s, inside=False):
        """{name: (V, F)} -> depthcheck.scores for seed s against the fixed cameras' held-out depth. inside: also where it
        shows the inside of a hollow thing, which says nothing about its outside."""
        views = list((getattr(self, "held_depth", None) or {}).values())
        if rim(s) is not None and not inside:
            views = [(v, hollow.outside([(v, d, d > 0, d > 0)], s.ring)[0][1], *x) for v, d, *x in views]
        others = [o.P for o, _ in self.neighbours(s)]

        dbg = os.path.join(self.debug, f"depthcheck_object_{s.id}") if self.debug else None

        def fn(cands):
            return depthcheck.scores(cands, s.P, others, s.plane, views, debug=dbg) if views else {}
        return fn

    def fit(self):
        prim.prime()    # a cold build's; a warm server has done it
        self.results = {}
        late = []       # (seed, its result so far, silhouettes, depth, a fit worker's future or None): the solids first
        inputs = {s.id: self.fit_inputs(s) for s in self.seeds}
        for k in rests.levels_down(self.seeds, lambda s: bool(inputs[s.id][1]), log=self.log):
            inputs[k] = self.fit_inputs(next(s for s in self.seeds if s.id == k))
        loo = {}        # by seed: its leave-one-out fits, where the fit workers have them already
        hulls = {}      # by seed: its hull, likewise
        handles = {}    # by seed: what handle.py sees in its pictures, likewise
        last = {}       # by seed: (the pieces of its last try there, lasttry.begin)
        ahead = fitpool.get() is not None

        def dented(s):
            return not s.platform and len(inputs[s.id][0]) >= 2 and (unmeasured(s) or dent(inputs[s.id][0]) >= DENT)

        def pixels(s):
            return sum(int(m.sum()) for _, m, _ in inputs[s.id][0])

        def stands(s):
            """Whether seed s is asked for a handle."""
            return getattr(s, "slab", None) is None and not unmeasured(s) and not s.platform and s.height > handle.LEAST_TALL_M

        def one(s, tried=None):
            """Seed s's result; tried: the one it had when the solids, tried first, were refused."""
            seed_all(self.seed + 1 + s.id)    # each object's fit independent of the others' (their iterations differ)
            sil, dep, Tbp = inputs[s.id]
            name = f"object_{s.id}"
            r = dict(seed=s, sil_views=len(sil), dep_views=len(dep))
            if getattr(s, "slab", None) is not None:
                r.update(self.fit_level(s, sil, dep, Tbp), Tbp=Tbp, hull=None)
                self.results[s.id] = r
                return
            # the measured alternatives: the visual hull from every view (the choice between it and the shape is made
            # on the fixed cameras, which both have seen), and the fused surface over the footprint
            fixed = {e["view"]["name"]: e for e in (getattr(self, "masks", None) or {}).get(s.id, []) if e["view"]["plate"]}
            pics = {e["view"]["name"]: e["view"]["img"] for e in (getattr(self, "masks", None) or {}).get(s.id, [])}
            fixed = [fixed[x[0].name] for x in sil if x[0].name in fixed]
            outlines = bool(fixed) and all(e.get("sharp") is not None for e in fixed)
            try:
                hm = tried["hull"] if tried else self._hull(s, sil, dep, log=self.log, ahead=hulls.get(s.id))
            except Exception as ex:
                if gpu_error(ex):
                    raise
                hm = None
                self.warn(name, f"hull error: {type(ex).__name__}: {ex}; no hull")
            if unmeasured(s) and (tried or hm is None or len(sil) < 2):
                r.update(accepted=False, keep="scene", Tbp=Tbp, hull=None, solids=(tried or {}).get("solids"),
                         why="seen by the colour alone, and no solids fit its outlines")
                self.log(f"[{name}] {r['why']}")
                self.results[s.id] = r
                return
            alts = {"hull": hm, "measured": self.measured_mesh(s) if rim(s) is None else None}
            if len(sil) == 1:
                # one outline and no second look: its hull is a guess along the rays, never a part. The measured surface
                # is one where it fills the outline; where not (a gap between cables, a shadow), it is no object
                m = alts["measured"]
                fill = min(heldout.fixed_ious(*m, sil).values(), default=0.0) if m is not None else 0.0
                r.update(accepted=False, keep="measured" if fill >= LONE_FILL else "scene",
                         why=f"one outline only, the measured surface fills it to {fill:.2f}")
                self.log(f"[{name}] {r['why']}")
                r["Tbp"] = Tbp
                if rim(s) is not None:
                    # every camera's depth of its outside bounds a fitted solid along those rays; hollow.finish judges it
                    t = optional(name, lambda: heldout.fit_and_test(name, sil, dep, Tbp, self._solid_points(s, dep), self.mode,
                                                                    log=self.log, warn=lambda text: self.warn(name, text), cfg=upright(s)),
                                 lambda: None, self.warn)
                    r.update(dict(res=t["res"], hyp=t["hyp"], hull=hm) if t else {})
                self.results[s.id] = r
                return
            r["hull"] = hm
            if tried is None and hm is not None and dented(s):
                r.update(accepted=False, keep="hull", Tbp=Tbp)
                self.log(f"[{name}] an outline with a dent of {dent(sil):.2f}, which no single shape has: solids first")
                late.append((s, r, sil, dep, self.solids_ahead(len(late), s, r, sil, dep) if ahead else None))
                return
            depth_fn = self.depth_judge(s)

            def fallback():
                dc = heldout.by_depth(False, depth_fn(alts), dict(hull=fixed))
                if dc is not None and not outlines:
                    return dc[0]
                ious = {k: heldout.fixed_ious(*m, sil) for k, m in alts.items() if m is not None}
                kept = dc[0] if dc is not None else heldout.choose(False, {}, ious)[0]
                return "hull" if outlines and heldout.outline_hull(kept, ious) else kept
            if len(sil) < 2 or not dep:
                r.update(accepted=False, why=f"too few views to fit ({len(sil)} masks, {len(dep)} depth)")
                self.log(f"[{name}] {r['why']}")
                r["keep"] = fallback()
            elif not any((om & clean).any() for _, _, om, clean in dep):  # what Fitter.fit would have nothing of
                r["keep"] = "hull" if hm is not None else fallback()
                r.update(accepted=False, why=f"no depth points inside its masks: no shape fitted, kept {r['keep']}")
                self.log(f"[{name}] {r['why']}")
            else:
                try:
                    t = heldout.fit_and_test(name, sil, dep, Tbp, self._solid_points(s, dep), self.mode, log=self.log, alts=alts,
                                             depth_fn=depth_fn, warn=lambda text, name=name: self.warn(name, text),
                                             sharp=outlines, pics=pics, loo=loo.get(s.id),
                                             cfg=upright(s), tall=self.arm_height(s))
                    r.update(t)
                    r["describe"] = describe(t["res"])
                    self.log(f"[{name}] {r['describe']}")
                except Exception as ex:  # a fit that raised keeps a measured mesh, and says so loudly
                    if gpu_error(ex):    # ... but not when the GPU failed: out of memory (someone else's job on the
                        raise            # shared GPU) or a broken CUDA context fails the build, never a scan of hulls
                    r["keep"] = fallback()
                    r.update(accepted=False, why=f"fit error: {type(ex).__name__}: {ex}; kept {r['keep']}")
                    self.warn(name, r["why"])
            r["Tbp"] = Tbp
            if r["keep"] == "hull" and tried:
                r.update({k: tried[k] for k in ("solids", "found") if k in tried})
            elif r["keep"] == "hull" and hm is not None and not s.platform:
                self.fit_solids(s, r, sil, dep)
            self.results[s.id] = r

        def rounded(s):
            """What may take the place of s's result; where that is a raw surface still, its last try begins in the fit workers."""
            r, name = self.results[s.id], f"object_{s.id}"

            def step(what, fn):
                old = dict(r)
                return optional(f"{name} {what}", fn, lambda: (r.clear(), r.update(old)), self.warn)
            if rim(s) is not None:
                self.log(f"[{name}] " + (step("opened", lambda: hollow.finish(
                    s, r, self.looks(), self.depth_judge(s, inside=True), inputs[s.id], self.arm_kept)) or "hollow, left filled"))
            elif getattr(s, "slab", None) is None:
                step("turned", lambda: self.fit_turned(s, r, *inputs[s.id]))
            if getattr(s, "slab", None) is None and not unmeasured(s) and not s.platform:
                step("dish", lambda: self.fit_dish(s, r, *inputs[s.id]))
            if stands(s):
                step("handle", lambda: self.fit_handle(s, r, inputs[s.id], handles.get(s.id)))
            if ahead and raw_yet(s, r) and (begun := step("last try ahead", lambda: lasttry.begin(self, s, r, *inputs[s.id]))):
                last[s.id] = {key: self._ahead(s.id + k, lambda: begun[3][key]) for k, key in enumerate(begun[4])}, begun

        # what the fit workers can do before anything here is known, in the order it is wanted here: each object's hull
        # (seconds for a large object, so those come last there and here) and its leave-one-out fits, then the solids of
        # the dented objects, whose hulls are made here first for that. They run beside all fits here, and what no worker
        # has begun when it is wanted is done here
        if ahead:
            plain = sorted([s for s in self.seeds if getattr(s, "slab", None) is None and not dented(s)], key=pixels)
            for k, s in enumerate(plain):       # the largest hull to worker 1: the longest solids are worker 0's
                sil, dep, Tbp = inputs[s.id]
                name = f"object_{s.id}"
                if sil:
                    hulls[s.id] = self._ahead(len(plain) - k, lambda: (hull.carve_said, s, sil, dep, self._scene_depths(sil), name))
                loo[s.id] = heldout.leave_out_ahead(name, sil, dep, Tbp, self._solid_points(s, dep),
                                                    lambda text, name=name: self.warn(name, text), cfg=upright(s))
                if stands(s):
                    handles[s.id] = self._ahead(k, lambda: (handle.look_for, s.P, inputs[s.id], list(self.median_depth.values())))
        try:
            for s in sorted(self.seeds, key=lambda s: ahead and ((0, -pixels(s)) if dented(s) else (1, pixels(s)))):
                one(s)                          # the largest dented one's solids are the longest piece of all: first
                if s.id in self.results:
                    rounded(s)
            for x in reversed(late):
                if x[4] is None or x[4].cancel():
                    self.fit_solids(*x[:4])
        finally:                                # none outlives this call; the last tries' go on, unless this failed
            fitpool.settle([f for fs, _ in last.values() for f in fs.values() if sys.exc_info()[0]] + [f for x in late for f in x[4:] if f] + [f for d in loo.values() for f in d.values()] + [*hulls.values(), *handles.values()])
        for x in late:
            if x[4] is not None and not x[4].cancelled():
                self.fit_solids(*x)
        for s, r, *_ in late:
            if r.get("union"):
                self.results[s.id] = r
            else:
                one(s, r)
            rounded(s)
        self.results = {s.id: self.results[s.id] for s in self.seeds}
        for s in self.seeds:
            pieces, begun = last.get(s.id, ({}, None))
            optional(f"object_{s.id} last try", lambda s=s: self.fit_last(s, self.results[s.id], *inputs[s.id], pieces, begun), lambda: None, self.warn)
            [f.cancel() for f in pieces.values()]
        fitpool.settle([f for fs, _ in last.values() for f in fs.values()])
        if getattr(self, "thin", ()):
            with self.T("thin parts' solids"):
                for found in self.thin:
                    self._optional(f"object_{found[0].id}'s thin part", self.join_thin, *found)

    def fit_last(self, s, r, *inputs):
        """A closed shape in the place of a raw surface, where it foretells the cameras better (lasttry.py)."""
        if not raw_yet(s, r):
            return
        t = time.perf_counter()
        seed_all(self.seed + 1 + s.id)
        got = lasttry.shape_for(self, s, r, *inputs)
        self.log(f"[object_{s.id}] last try: {got[1] if got else 'the raw surface stays'} ({time.perf_counter() - t:.1f} s)")
        if got:
            r.update(accepted=False, keep="hull", union=True, hull=got[0], describe=got[1], heldout=[], sdf_med_m=None,
                     fixed_iou=dict(last=heldout.fixed_ious(*got[0], inputs[0])), why="it foretells the cameras better than the raw surface")

    def fit_dish(self, s, r, sil, dep, Tbp):
        """A plate, a bowl or a roll gets a lathed body with its inside (dish.py) in the place of what was kept. The
        held-out depth is not asked: what reads too far as a whole (a black roll, a white plate) looks lower than it is."""
        looks = [(c, v.C, v.backproject(x + 0.0, y + 0.0, m[y, x]), v.K[0, 0])
                 for c, (v, m) in self.median_depth.items() for y, x in [np.nonzero(flying_free(m))]]
        mesh, text = dish.fit(s.P, sil, Tbp, looks + dish.arm(getattr(self, "arm_kept", None), s.P))
        if mesh is None:
            self.log(f"[object_{s.id}] no dish: {text}")
            return
        r.update(accepted=False, keep="hull", union=True, hull=mesh, describe=text, heldout=[], sdf_med_m=None,
                 why="round, and its inside is seen", fixed_iou=dict(dish=heldout.fixed_ious(*mesh, sil)))
        self.log(f"[object_{s.id}] {text}")

    def fit_handle(self, s, r, inputs, ahead=None):
        """A standing round thing gets its handle (handle.py), on a body fitted without it. ahead: the future of a fit worker
        that looks for it."""
        name, found = f"object_{s.id}", None
        if ahead is not None and not ahead.cancel():
            try:
                found = fitpool.result(ahead)
            except Exception as ex:
                heldout._pool_failed(ex, {name: ahead}, lambda text: self.warn(name, text), name, "the handle")
        kept = heldout.shape_mesh(r["res"], r["hyp"], n=28) if r.get("accepted") else r.get("hull")
        self.log(f"[{name}] " + handle.put_on(s, r, kept, inputs, self.looks(), list(self.median_depth.values()), self.depth_judge(s, inside=True),
                                              getattr(self, "arm_kept", None), found))

    def fit_turned(self, s, r, sil, dep, Tbp):
        """A round thing gets a turned body (turned.py) in the place of what the fit kept, unless that is a fitted shape
        which the outlines and the depth bear out as much."""
        if (s.P @ np.linalg.inv(Tbp)[2, :3] + np.linalg.inv(Tbp)[2, 3] > 0.004).sum() < turned.MIN_POINTS:
            return
        if got := ball.found(s.P, sil, dep, Tbp):       # in the place of a fitted shape too: no box is as good a ball
            r.update(accepted=False, keep="hull", union=True, hull=got[0], describe=f"turned body, {got[3]}", heldout=[], sdf_med_m=None,
                     why="a ball fits its outlines and depth as a free body does", fixed_iou=dict(turned=heldout.fixed_ious(*got[0], sil)))
            self.log(f"[object_{s.id}] {r['describe']}")
            return
        kept, sure = heldout.shape_mesh(r["res"], r["hyp"], n=28) if r.get("accepted") else r.get("hull"), False
        if r.get("accepted"):           # what the fixed cameras bear out they don't overrule, one outline not what two
            near, deep = turned.shares(*kept, sil, dep)         # cameras' depth does: only the arm's outlines can, below
            sure = turned.is_round(near, deep) or len(near) < len(deep) and min(deep) >= turned.ALONE_SHARE
            if sure and len(turned.arm_outlines(sil)) < turned.ARM_LEAST:
                return
        mesh, near, deep, text = turned.fit(s.P, sil, dep, Tbp) or (None, [], [], "no outline")
        both = r.get("accepted") and mesh and [(*turned.shares(*m, sil, dep), turned.arm_shares(*m, sil)) for m in (mesh, kept)]
        weak = not r.get("accepted") or both and turned.better(*both)
        take = not sure and turned.is_round(near, deep, weak=weak) and not (    # nor where the arm's outlines are the shape's
            r.get("accepted") and heldout.arm_iou(sil, *kept) > heldout.arm_iou(sil, *mesh))
        # a shape that is nearly such a body itself has no edges to lose: there the better one of the two is taken
        take = take or both and turned.better(*both, deep=True) and turned.ends_round(*kept, Tbp)
        if got := turned.by_arm(s.P, mesh if take else kept, near, deep, sil, dep, Tbp,
                                0 if take else turned.BETTER, sure):    # of two bodies the one that more pictures made
            mesh, text = got
        elif not take:
            return
        mesh = turned.with_edge(mesh, sil, Tbp)
        r.update(accepted=False, keep="hull", union=True, hull=mesh, describe=f"turned body, {text}", heldout=[], sdf_med_m=None,
                 why="round: one turned body fits its outlines and depth", fixed_iou=dict(turned=heldout.fixed_ious(*mesh, sil)))
        self.log(f"[object_{s.id}] {r['describe']}")

    def _solids_args(self, s, r, sil, dep):
        """What solids.fit_and_screen takes for seed s, here or in a fit worker."""
        carve = functools.partial(hull.carve_without, s, sil, dep, self._scene_depths(sil))
        # an object without a box fit: the arm frames that fit would have screened out must not paint (texture_labels).
        # Held against the solids themselves, frames with a glare came back into every object's paint
        screen = functools.partial(heldout.screen_alone, f"object_{s.id}", sil, dep, r["Tbp"],
                                   self._solid_points(s, dep)) if "screened" not in r and len(sil) >= 4 else list
        return r["hull"], sil, dep, s.plane, carve, screen, self.hull_height(s, r)

    def hull_height(self, s, r):
        """The height (m) of what stands in seed s's hull by the arm's depth, where its top is level; else None."""
        if r["hull"] is None or not (tall := self.arm_height(s)):
            return None
        T = np.array(r["Tbp"], float)
        (x, y), (a, b), turn = cv2.minAreaRect(((r["hull"][0] - T[:3, 3]) @ T[:3, :2]).astype(np.float32))
        got = tall(T, a / 2, b / 2, np.radians(turn), x, y)
        return got and got[0]

    def solids_ahead(self, slot, s, r, sil, dep):
        """The future of an object's solids in a fit worker."""
        return self._ahead(slot, lambda: (solids.fit_and_screen, *self._solids_args(s, r, sil, dep)))

    @staticmethod
    def _ahead(slot, piece):
        """The future of piece() = (a function, its arguments) in a fit worker."""
        try:
            return fitpool.submit(slot, *piece())
        except Exception as ex:                 # who asks for the result says so, and does it here
            f = Future()
            f.set_exception(ex)
            return f

    def fit_solids(self, s, r, sil, dep, ahead=None):
        """An object kept as its hull: a union of a few solids in the hull's place where the pictures allow it. ahead:
        the future of a fit worker that has them (solids_ahead)."""
        name, t = f"object_{s.id}", time.perf_counter()
        got = None
        if ahead is not None:
            try:
                got = fitpool.result(ahead)
            except Exception as ex:
                heldout._pool_failed(ex, {name: ahead}, lambda text: self.warn(name, text), name, "the solids")
        try:
            mesh, r["solids"], screened, *r["found"] = got or solids.fit_and_screen(*self._solids_args(s, r, sil, dep))
        except Exception as ex:
            if gpu_error(ex) == "cuda":     # a broken context. Out of memory only costs this step: the hull is there
                raise
            self.warn(name, f"solids error: {type(ex).__name__}: {ex}; kept the hull")
            return
        self.log(f"[{name}] solids {'refused' if mesh is None else 'taken'}: {r['solids']} "
                 f"({'in a fit worker' if got else f'{time.perf_counter() - t:.1f} s'})")
        if mesh is not None:
            r.update(hull=mesh, union=True, describe=r["solids"].split(", set")[0], heldout=[], sdf_med_m=None,
                     why="no single shape fits: solids in the hull's place",
                     fixed_iou=dict(solids=heldout.fixed_ious(*mesh, sil)))
            r.setdefault("screened", screened)
            if screened:
                self.log(heldout.screened_text(name, screened))

    def warn(self, name, text):
        """An internal error the build survived (an exception, not a data reason such as too few views): a WARNING line
        with its traceback in the log, and a line in the manifest's scores.warnings and the build's summary, so a hull
        that stands in for a fit is never silent."""
        self.log(f"WARNING [{name}] {text}")
        tb = traceback.format_exc()
        if tb and not tb.startswith("NoneType: None"):
            self.log("  " + tb.rstrip().replace("\n", "\n  "))
        self.warnings.append(f"[{name}] {text}")

    # ------------------------------------------------------------------------------------------------------ parts
    def join_same(self, parts, dips):
        """A part inside another one is the same thing (twice.py): it goes, and its outlines and what stood on it are the
        other's. Changes parts and dips; the seeds stay as they are, for their faces are taken."""
        for name, of, share in twice.find(parts):
            i, k = (int(x.split("_")[1]) for x in (name, of))
            self.log(f"[{name}] {share:.2f} of it lies inside {of}: the same thing, no part of its own")
            under = next(p["meta"]["stands_on"] for p in parts if p["name"] == name)
            parts[:] = [p for p in parts if p["name"] != name]
            dips[:] = [x for x in dips if x[2] != name]
            for p in parts:
                if p["meta"]["stands_on"] == name:
                    p["meta"]["stands_on"] = of if p["name"] != of else under if under != of else "support"
            es = self.masks.setdefault(k, [])
            for e in self.masks.pop(i, []):
                o = next((o for o in es if o["view"] is e["view"]), None)
                if o is None:
                    es.append(e)
                elif e["ok"] and o["ok"]:
                    o["mask"], o["raw"] = o["mask"] | e["mask"], o["raw"] | e["raw"]
                    if o.get("sharp") is not None:
                        o["sharp"] = o["sharp"] | (e["mask"] if e.get("sharp") is None else e["sharp"])

    def parts_geometry(self):
        """[(part dict without texture)]: support, objects (shape or measured), the rest of the scene."""
        parts = []
        Vs, Fs, hs = self.V, self.F, self.h
        fc = Vs[Fs].mean(1)
        taken = np.zeros(len(Fs), bool)
        foots = []
        rf = self.robot_footprint()
        if rf is not None:
            foots.append(rf)
        dips = []   # (footprint polygon in the support's (u, v), base_dz m, object name)
        # objects standing on others first: they take their faces before the platform under them takes its footprint
        for s in sorted(self.seeds, key=lambda s: (-s.level, s.id)):
            r = self.results.get(s.id, {})
            if not r.get("dep_views") and not unmeasured(s):
                # no fixed camera segmented it (a wall face at the box's edge, a cable bundle the wrist saw): the
                # trusted cameras cannot confirm an object, so its faces stay in the measured scene
                self.log(f"[object_{s.id}] no fixed-camera mask: left in the scene")
                continue
            if r.get("keep") == "scene":
                self.log(f"[object_{s.id}] {r['why']}: left in the scene")
                continue
            hs_f = fc @ s.plane[0] + s.plane[1]
            foot = s.footprint_fn(0.01)(fc) & (hs_f > 0.003)
            if s.platform and s.top_m is not None:
                # what rises over its level where a thing beside it stands is that thing's, whichever of the two comes first here
                over = np.nonzero(foot & (hs_f > s.top_m + ob.PLATFORM_BAND))[0]
                for o in self.seeds:
                    if o is not s and o.on is s.on and len(over):
                        foot[over[o.footprint_fn(0.01)(fc[over])]] = False
            if s.level == 0:
                foots.append(s.footprint_fn(0.0))
            meta = dict(kind="object", seed_footprint_cm2=round(float(s.cells[0].sum() * s.grid ** 2 * 1e4), 1),
                        seed_height_cm=round(s.height * 100, 2), accepted=bool(r.get("accepted")),
                        stands_on="support" if s.on is None else getattr(s.on, "name", f"object_{s.on.id}"), platform=bool(s.platform),
                        why=r.get("why", ""), heldout=r.get("heldout", []),
                        sdf_med_mm=None if r.get("sdf_med_m") is None else round(r["sdf_med_m"] * 1000, 2),
                        thresholds=r.get("thresholds"), shape=r.get("describe"), masks=r.get("sil_views", 0),
                        fixed_iou=r.get("fixed_iou"), keep=r.get("keep", "shape" if r.get("accepted") else "measured"))
            if "solids" in r:                                       # tried in the hull's place: which, or why not
                meta["solids"] = r["solids"]
            rest = None
            if s.platform and s.top_m is not None and (r.get("accepted") or r.get("keep") == "hull"):
                # the shape or hull ends at the platform's level: what stands on it with no object of its own stays
                rest = on_top(Vs, Fs, foot & ~taken & (hs_f > s.top_m + ob.PLATFORM_BAND), s.plane, s.top_m)
                if rest is not None:
                    meta["on_top"] = rest[3]
                    self.log(f"[object_{s.id}] kept on its top: {rest[3]}")
            if r.get("accepted"):
                V, F = heldout.shape_mesh(r["res"], r["hyp"], n=28)
                c = V.mean(0)
                fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
                if ((V[F].mean(1) - c) * fn).sum() < 0:
                    F = F[:, [0, 2, 1]]
                d, _ = cKDTree(s.P).query(V)
                cls = np.where(d < 0.008, 0, 1).astype(np.uint8)
                Vk, Fk = V, F
                V, F, cls = join(V, F, cls, rest)
                parts.append(dict(name=f"object_{s.id}", label=f"object {s.id} ({r['res']['kinds'][r['res']['best']]}, "
                                  f"fitted)", V=V, F=F, cls=cls, texel=TEXEL["object"], basis=None, meta=meta))
                taken |= foot
                # the measured surface just outside the seed's footprint that the shape now covers (its edges, a flap)
                near, _ = cKDTree(Vk).query(fc, distance_upper_bound=SHAPE_SKIN_M)
                taken |= np.isfinite(near) & (hs_f > 0.003)
                dz = r["res"].get("base_dz_mm", 0) / 1000.0
                if dz < 0 and self.support is not None and s.level == 0:
                    q = np.stack([(Vk - self.support.o) @ self.support.u, (Vk - self.support.o) @ self.support.v], 1)
                    dips.append((cv2.convexHull(q.astype(np.float32)), dz, f"object_{s.id}"))
            elif r.get("keep") == "hull" and r.get("hull") is not None:
                Vk, Fk = r["hull"]
                V, F, cls = join(Vk, Fk, np.zeros(len(Vk), np.uint8), rest)
                parts.append(dict(name=f"object_{s.id}", V=V, F=F, cls=cls,
                                  label=f"object {s.id} ({'hollow' if rim(s) is not None and r.get('union') else 'solids' if r.get('union') else 'visual hull'})",
                                  texel=TEXEL["object"], basis=None, meta=meta))
                near, _ = cKDTree(Vk).query(fc, distance_upper_bound=SHAPE_SKIN_M)
                taken |= foot | (np.isfinite(near) & (hs_f > 0.003))
            else:
                if foot.sum() < 10 or not (foot & ~taken).any():      # or another part has all of it: no part without a face
                    continue
                own = optional(f"object_{s.id}", lambda: self.trimmed(s, foot, fc, hs_f), lambda: None, self.warn)
                own = (foot if own is None else own) & ~taken
                V, F, _ = submesh(Vs, Fs, own if own.sum() >= 10 else foot & ~taken)
                n0 = len(V)
                V, F = skirt(V, F, s.plane)
                cls = np.zeros(len(V), np.uint8)
                cls[n0:] = 1                        # the walls' feet are invented
                parts.append(dict(name=f"object_{s.id}", label=f"object {s.id} (measured mesh)", V=V, F=F,
                                  cls=cls, texel=TEXEL["object"], basis=None, meta=meta))
                taken |= foot
        self._optional("the same thing twice", self.join_same, parts, dips)
        parts.sort(key=lambda p: int(p["name"].split("_")[1]))
        kept = self.kept.parts if self.kept is not None else []     # they have their paint, and join the parts after texture()
        if kept:
            taken |= self.kept.near(fc, SHAPE_SKIN_M) & (hs > 0.003)[Fs].all(1)
            foots += [t.seed.footprint_fn(0.0) for t in self.kept.things if t.part["meta"]["stands_on"] == "support"]
        if self.support is not None:
            for cid, (view, med) in (getattr(self, "median_depth", None) or {}).items():
                vv, uu = np.nonzero(med > 0)
                if len(vv):
                    self.support.see_through(view.C, view.backproject(uu + 0.0, vv + 0.0, med[vv, uu]))
            self.support.finish(foots)
            if self.debug:
                sp = self.support                   # support_grid.png: observed grey, completed white, free red
                g = np.zeros(sp.shape + (3,), np.uint8)
                g[sp.observed] = 128
                g[sp.completed] = 255
                g[sp.free & ~sp.observed & ~sp.completed] = (0, 0, 160)
                g[sp.free & sp.observed] = (60, 60, 200)
                cv2.imwrite(os.path.join(self.debug, "support_grid.png"), np.repeat(np.repeat(g, 2, 0), 2, 1))
            V, F, cls = self.support.mesh()
            V, dip_meta = support_dips(V, self.support, dips)
            self.scores["support"]["dips"] = dip_meta
            meta = dict(kind="support")
            self.table_cells, self.table_past = (V, F), None    # the cells' own mesh decides what stands around the box
            told = optional("the table's outline", lambda: self.table_outline(parts + kept), lambda: None, self.warn)
            if told is not None:
                (V, F, cls), self.table_past = tableoutline.parts(told)
                V, _ = support_dips(V, self.support, dips)
                meta["outline"] = told.outline
            on = self.support.contains(fc, tol=0.008)
            taken |= on
            parts.insert(0, dict(name="support", label="support surface", V=V, F=F, cls=cls, texel=TEXEL["support"],
                                 basis=(self.support.u, self.support.v), meta=meta, normal=self.support.n))
            self.scores["support"]["kept_m2"] = round(float(self.support.observed.sum() * sf.CELL ** 2), 3)
            self.scores["support"]["completed_m2"] = round(float(self.support.completed.sum() * sf.CELL ** 2), 3)
            self.scores["support"]["solidity"] = round(getattr(self.support, "solidity", 1.0), 3)
            self.scores["support"]["convex_completed"] = bool(getattr(self.support, "solidity", 0.0) >= sf.CONVEX_SOLIDITY)
            self.scores["support"]["rect_fill"] = round(getattr(self.support, "rect_fill", 0.0), 3)
            self.scores["support"]["rectangular"] = bool(getattr(self.support, "rectangular", False))
            self.scores["support"]["free_m2"] = round(float(self.support.free.sum() * sf.CELL ** 2), 3)
        if self.support is not None:
            # tall structures within the arm's reach (a column): upright boxes of their own, not the backdrop's
            axis = self.robot.link_transforms(np.zeros(6))["turntable"][:3, 3]
            for k, ob_ in enumerate(obst.find(Vs, Fs, taken, self.support.n, self.support.d, axis,
                                              robot_excl=getattr(self, "robot_excl", None),
                                              depth=getattr(self, "median_depth", None), log=self.log)):
                taken |= ob_["faces"]
                parts.append(dict(name=f"obstacle_{k}", label=f"obstacle {k} (upright box)", V=ob_["V"], F=ob_["F"],
                                  cls=ob_["cls"], texel=TEXEL["scene"], basis=None, meta=ob_["meta"],
                                  measured=ob_["measured"]))
        keep = ~taken
        keep &= ~self.take_wires(fc, parts + kept)     # the wires as the depth cameras saw them: their tubes stand there now
        up = (0.0, 0.0, 1.0)
        if self.support is not None:
            band = scene_band(Vs, Fs, self.support.n, self.support.d)
            self.scores["scene_out_of_band_faces"] = int((keep & ~band).sum())
            keep &= band
            up = self.support.n
        V, F, _ = submesh(Vs, Fs, keep)
        if len(F):
            V, F, st = clean_residual(V, F)
            self.scores["scene_cleanup"] = st
            self.log(f"  measured scene: {st}")
        if len(F):
            V, F, cls, pst = planarize_residual(V, F, self.rng, max_rest_tris=RESIDUAL_TRIS, up=up)
            self.scores["scene_planes"] = pst
            self.log(f"  measured scene: {len(pst['planes'])} plane patches {[p['patch_m2'] for p in pst['planes']]} m2, "
                     f"walls dropped {[w['faces_m2'] for w in pst['walls_dropped']]} m2")
        if len(F):
            seen = seen_faces([(p["V"], p["F"]) for p in parts + kept] + [(V, F)], len(F), self.views())
            if not seen.all():
                V, F, used = submesh(V, F, seen)
                cls = cls[used]
                self.log(f"  measured scene: {int((~seen).sum())} faces no colour view sees dropped")
            self.scores["scene_unseen_faces"] = int((~seen).sum())
        if len(F):                          # what the band, the walls and the unseen drop left floating
            good, fst = piece_keep(V, F)
            if not good.all():
                V, F, used = submesh(V, F, good)
                cls = cls[used]
            self.scores["scene_fragments"] = fst
            self.log(f"  measured scene: last fragments pass {fst}")
        if len(F):
            parts.append(dict(name="scene", label="measured scene (the rest of the workspace box)", V=V, F=F,
                              cls=cls, texel=TEXEL["scene"], basis=None, meta=dict(kind="scene")))
        return parts

    # ------------------------------------------------------------------------------------------------------ the scan before
    def keep_path(self):
        return kp.path_of(self.pair_dir, calib_io.sha256_file(self.calib_path))

    def cameras_now(self, robot=False):
        """What keep.py keeps and compares of the fixed cameras. robot: with the pixels where the robot stands, and those round it that aren't well behind it."""
        out = {}
        for cid, (view, med) in self.median_depth.items():
            p = self.plate[cid]
            out[cid] = dict(K=view.K, T=view.T, depth=med, spread=self.median_spread[cid], rgb=p["img"], valid=p["valid"], K_rgb=p["K"], T_rgb=p["T"])
            if robot:
                cf = next(c for c in self.frames if c.fixed and c.cam.id == cid and len(c.depth_t))
                rob = self.rr.depth(cf.qd[len(cf.qd) // 2][None], view.T[None], view.K, view.w, view.h)
                gone = rm.drop(torch.as_tensor(med, device=rob.device)[None], rob, rm.grow_px(view.K, rob, [0.0]))[1]
                out[cid]["robot"] = (gone | torch.isfinite(rob))[0].cpu().numpy()               # as live.run: beside the arm, what lies well behind it is seen
        return out

    def keep_old(self):
        """self.kept: a re-scan's things that are those of the scan before it (keep.py), so that only the others are built."""
        if self.pair_dir and self.median_depth and self.support is not None and not (self.keys or self.arm_pictures) and set(self.plate) == set(self.median_depth):
            self.kept = optional("kept things", lambda: kp.take(self.keep_path(), self.cameras_now(True), self.plane, self.log, self.warn), lambda: None, self.warn)
        if self.kept is not None:
            self.scores["kept"] = self.kept.summary()

    def keep_new(self):
        """This scan for the next re-scan: what it compares with is always the newest, a shape's own mesh the first."""
        if self.pair_dir and self.median_depth and self.fmt != "v0" and set(self.plate) == set(self.median_depth):
            cams = self.cameras_now()
            optional("this scan for the re-scans", lambda: kp.save(self.keep_path(), self.out, cams, self.kept), lambda: None, self.warn)

    # ------------------------------------------------------------------------------------------------------ for the second pass
    def drop_state(self):
        """No file stays at the kept state's place but this scan's own: an earlier scan's goes, and that of a build that fails."""
        if self.state_path:
            try:
                os.remove(self.state_path)
            except FileNotFoundError:
                pass
            except OSError as ex:
                self.log(f"WARNING [kept state] {type(ex).__name__}: {ex}; the old one is still there")

    def keep_state(self):
        """What the second pass needs of this build. The scan is the same with it, without it and when it fails, so the log alone tells of it."""
        if not self.state_path:
            return
        if self.kept is not None and self.kept.things:      # they are no seeds of this build: it has neither masks nor pictures of them
            self.log(f"  state not kept: {len(self.kept.things)} things are taken over from the scan before, and what their shapes were made from "
                     "is not known here; a second pass needs a scan that built all its things itself")
            return
        t = time.perf_counter()

        def save():
            state.save(self.state_path, self)
            self.log(f"  state kept for a second pass: {os.path.getsize(self.state_path) / 1e6:.1f} MB in {time.perf_counter() - t:.1f} s")
        optional("kept state", save, lambda: None, lambda name, text: self.log(f"WARNING [{name}] {text}"))

    # ------------------------------------------------------------------------------------------------------ wires
    wire_step = tubes = wire_places = pair_dir = None
    wire_arm = ()
    kept = None         # keep.Kept: what of the full scan before it a re-scan keeps

    def for_wires(self, step, *args):
        """One of the next steps, if there are to be wires; whatever goes wrong in it costs the scan its wires alone."""
        if self.wire_step is not None:
            try:
                step(*args)
            except Exception as ex:
                self.warn("wires", f"{type(ex).__name__}: {ex}; the scan has none")
                self.wire_step = None

    def show_wires(self):
        """Shows the wire step (wirestep.py) the fixed cameras' pictures, filled in close to the robot (plate_of), where cables lie
        and hang; it looks for their lines beside the build."""
        if self.plate:
            self.wire_step.look([(f"{c} plate", p["bare"]["img"], p["bare"]["valid"], 1) for c, p in self.plate.items()])

    def place_wires(self):
        """Shows it the arm's keyframes, and pictures all along the sweep: a wire is seen in several of these from about the
        same side, while the keyframes stand as far apart as they can. Has them placed for it, beside the build, on the line
        along which the arm camera went (arm_line: its depth or, without that, the fixed cameras' pictures confirmed it).
        Where there is none the fixed pictures alone tell where a wire is."""
        if not self.plate or not self.keys:
            return
        pics = self.arm_pictures
        if pics is None or self.arm_line is None:
            self.log("  wires: from the fixed cameras' pictures alone, as nothing confirmed where the arm camera stood")
            return
        self.log("  wires: from the arm camera's pictures too")
        keys = [(k["name"], k["img"], ~k["still"], 2 if k["h"] < 500 else 1) for k in self.keys]
        self.wire_step.look(lambda: keys + [(f"sweep {j}", p, keys[0][2], 2) for along in [pics.ahead.result()[0]]
                                            for j, p in zip(along, vars(pics).pop("along"))])
        self.wire_places = ThreadPoolExecutor(1, thread_name_prefix="recon-places").submit(self.placed, pics, self.arm_line[0]["line"])

    def placed(self, pics, line):
        """[the arm's keyframes ("paint": they paint the scan) and the pictures along the sweep, with their places (camera
        from base)] on a line-up's line (armplace.Line)."""
        at = {(id(pics.cfs[r]), int(i)): j for j, (r, i) in enumerate(zip(pics.rec, pics.frame))}
        keys = [(k, at[id(k["cf"]), k["i"]]) for k in self.keys if (id(k["cf"]), k["i"]) in at]
        got = list(zip([dict(k, paint=True) for k, _ in keys], line.pictures(pics, [j for _, j in keys]) if keys else []))
        got += zip([dict(self.keys[0], name=f"sweep {j}", paint=False) for j in pics.ahead.result()[0]], line.own())
        return [dict({n: k[n] for n in ("name", "paint", "K", "w", "h")}, valid=~k["still"], T=inv(p["W"]))
                for k, p in got if p["points"]]

    def give_wires(self):
        """Gives the wire step the rest: it solves beside the fit."""
        if not self.plate:
            self.wire_step = None
            return
        self.wire_step.give(wirestep.state_of(self), self.wire_places)

    def take_wires(self, X=np.zeros((0, 3)), parts=()):
        """self.tubes: the wires the step found, None where it found none or failed (the scan is then as without it). All that
        is made of them is made here, so that a mistake leaves no half of it. Returns (n,) bool: the points X on a wire."""
        step, self.wire_step = self.wire_step, None
        near = np.zeros(len(X), bool)
        if step is None:
            return near
        t = time.perf_counter()
        try:
            found, log = step.take(lambda: self.placed(self.arm_pictures, self.arm_line[0]["line"]))
            waited, self.wire_arm = time.perf_counter() - t, step.arm
            found["wires"] = optional("the full scan's cables", lambda: self.kept_wires(found["wires"]), list, self.warn) or found["wires"]
            self.log("; ".join([f"  wires: {len(step.arm)} pictures of the arm placed"] + step.missing))
            for why in step.lost:
                self.warn("wires", why)
            at = {k["name"]: k["T"] for k in self.wire_arm}
            wires, poses = wirestep.checked(found, self.V, {**{k["name"]: k["T"] for k in self.keys}, **at}, lambda w: self.warn("wires", w))
            fixed = {f"{c} plate": p for c, p in self.plate.items()}
            things = [(p["name"], p["V"], p["F"]) for p in parts if p["meta"].get("kind") == "object"]
            why = optional("what is no wire", lambda: wirestep.no_wires(wires, things, fixed), dict, self.warn) or {}
            out = [dict(w, why=why[k]) for k, w in enumerate(wires) if k in why]
            wires = [w for k, w in enumerate(wires) if k not in why]
            for w in out:
                self.log(f"  wires: number {w['id']} is {w['why']}: not built")
            wires = self.wires_out_of(parts, wires)
            optional("cables for the re-scans", lambda: self.kept_wires(wires, parts), lambda: None, self.warn)
            if wires:
                tubes = wirestep.Tubes(wires, self.plane[0], {**at, **poses})
                scores, part, on = tubes.scores(), tubes.part(), tubes.near(X)
                tubes.hidden = {v["name"]: tubes.hide(v) for v in self.views()}
                self.tubes, self.wire_part, self.scores["wires"], near = tubes, part, scores, on
        except Exception as ex:
            self.warn("wires", f"{type(ex).__name__}: {ex}; the scan has none")
            return near
        self.log(f"  wires: {self.scores.get('wires', 'none')}; waited {waited:.2f} s for them; {log[-1] if log else ''}")
        self.write_wires(dict(found, wires=wires, out=out, log=log))
        return near

    def kept_wires(self, wires, parts=None):
        """A re-scan's wires with those it takes over; a full scan's, once its parts are built, stay as they are and are kept for it (wirekeep.py)."""
        full = bool(self.keys or self.arm_pictures)
        if self.pair_dir and full == (parts is not None):
            path, at = f"{self.pair_dir}/{calib_io.sha256_file(self.calib_path)}-wires-v{wirekeep.VERSION}.npz", wirestep.state_of(self)
            if full:
                solids = [("surface", self.V, self.F)] + [(p["name"], p["V"], p["F"]) for p in parts if p["meta"].get("kind") in ("object", "obstacle")]
                wirekeep.save(path, wires, wirestep.storable(wires, at["median"], self.wire_arm, solids), at["plate"], at["median"])
            elif os.path.exists(path):
                return wirekeep.take(path, wires, at["plate"], at["median"], self.log)
        return wires

    def write_wires(self, wires):
        self.wire_file = wires
        if self.debug:
            with open(os.path.join(self.debug, "wires.json"), "w") as f:
                json.dump(wires, f)

    def wires_out_of(self, parts, wires):
        """The wires kept out of the objects and obstacles among the parts (wirestep.kept_out); as they are if that fails."""
        things = [(p["name"], p["V"], p["F"]) for p in parts if p["meta"].get("kind") in ("object", "obstacle")]
        views = {f"{c} plate": p for c, p in self.plate.items()}
        kept = optional("wires inside things", lambda: wirestep.kept_out(wires, things, views, self.plane[0], self.log), lambda: None, self.warn)
        return wires if kept is None else kept

    def wires_again(self, parts):
        """The tubes once more where one is inside what was built after them. What they hide stays: they move along that picture's rays."""
        wires = self.wires_out_of(parts, self.wire_file["wires"])
        if wires != self.wire_file["wires"]:
            tubes = wirestep.Tubes(wires, self.plane[0], self.tubes.poses)
            tubes.hidden, scores, part = self.tubes.hidden, tubes.scores(), tubes.part()
            self.write_wires(dict(self.wire_file, wires=wires))
            self.tubes, self.wire_part, self.scores["wires"] = tubes, part, scores
            optional("cables for the re-scans", lambda: self.kept_wires(wires, parts), lambda: None, self.warn)       # as they stand now

    # ------------------------------------------------------------------------------------------------------ texture
    def texture_labels(self, vl, parts, inner_px=LAB_INNER_PX, band_px=LAB_BAND_PX):
        """{view name: lab (h, w) int16} for every segmented view: the inside of an object's outline (_outlines) is its
        part index; a band of band_px outside to inner_px inside every mask (accepted or not) is -2; the rest -1.
        What a fixed camera's outline leaves out inside the object's drawn outline is the object's too (_mask_holes).
        The arm camera's frames, whose poses are less sure, are held to more (_arm_labels)."""
        if not getattr(self, "view_list", None):
            return {}
        pidx = {p["name"]: i for i, p in enumerate(parts)}
        ki = np.ones((2 * inner_px + 1,) * 2, np.uint8)
        kb = np.ones((2 * band_px + 1,) * 2, np.uint8)
        # a frame one object's fit screened out against the fixed cameras is off for every object, not only for that one
        off = {d["view"] for r in getattr(self, "results", {}).values() for d in r.get("screened", ())}
        out, scan, loose = {}, None, None
        # a low thing (low.py) that became no part lies in the measured surface: its picture stays there
        flat = {s.id for s in getattr(self, "seeds", ()) if getattr(s, "low", False) and f"object_{s.id}" not in pidx}
        for v in self.view_list:
            ents = {k: e for k, es in self.masks.items() if k not in flat for e in es if e["view"]["name"] == v["name"]}
            scan = scan or tx.Outlines(parts)
            loose = self._loose(scan, pidx) if loose is None else loose
            if v["group"] == "wrist":
                out[v["name"]] = self._arm_labels(v, ents, scan.draw(v), pidx, v["name"] in off, inner_px, kb)
                self._optional("paint", self._cut_loose, v, ents, out[v["name"]], loose, pidx, kb, ())
                continue
            lab = np.full((v["h"], v["w"]), -1, np.int16)
            own, inside = self._outlines(ents, inner_px)
            inner = [(m, pidx[f"object_{k}"]) for k, m in inside.items() if f"object_{k}" in pidx]
            for k, e in ents.items():
                m = e["mask"] if e["ok"] else e["raw"]
                lab[cv2.dilate((m | own[k] if k in own else m).astype(np.uint8), kb) > 0] = -2
            sharp_k = {k for k, e in ents.items() if e.get("sharp") is not None}
            holes = self._mask_holes(v, {k: own.get(k, e["raw"]) for k, e in ents.items()}, set(own), sharp_k, scan.draw(v), pidx, ki)
            for m, pi in holes:
                lab[(cv2.dilate(m.astype(np.uint8), kb) > 0) & (lab == -1)] = -2
            for m, pi in holes + inner:
                lab[m] = pi
            self._optional("paint", self._cut_loose, v, ents, lab, loose, pidx, kb, holes)
            out[v["name"]] = lab
        return out

    def _loose(self, scan, pidx):
        """[(camera, part index, points (n, 3), pixels per metre)]: what the fixed cameras' own depth shows standing on a
        platform that is no part: patches LOOSE_M over its level (as that camera has the level) and in front of the scan as
        drawn. Not along the cover's edge, nor a patch at the foot of another object, up to LOOSE_SPILL_M from it: the
        depth climbs there with nothing there."""
        out = []
        for cid, (dv, med) in (getattr(self, "median_depth", None) or {}).items():
            plats = [s for s in getattr(self, "seeds", ()) if getattr(s, "platform", False) and s.top_m is not None
                     and f"object_{s.id}" in pidx]
            if not plats:
                continue
            part, z = scan.draw(dict(T=dv.T, K=dv.K, w=dv.w, h=dv.h))
            y, x = np.nonzero(med > 0)
            X = np.zeros(med.shape + (3,))
            X[y, x] = dv.backproject(x, y, med[y, x])
            objs = [i for n, i in pidx.items() if n.startswith("object_")]
            for s in plats:
                pi = pidx[f"object_{s.id}"]
                on = cv2.erode((part == pi).astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
                h = np.where(med > 0, X @ s.plane[0] + s.plane[1] - s.top_m, np.nan)
                level = on & (np.abs(h) < LOOSE_M)
                if not level.any():
                    continue
                h -= np.median(h[level])
                r = int(np.ceil(LOOSE_SPILL_M * dv.K[0, 0] / np.median(z[on])))
                other = np.isin(part, [i for i in objs if i != pi]).astype(np.uint8)
                near = cv2.dilate(other, np.ones((2 * r + 1,) * 2, np.uint8)) > 0
                up = on & (h > LOOSE_M) & (z - med > LOOSE_M / 2)
                nl, cc = cv2.connectedComponents(up.astype(np.uint8), connectivity=4)
                foot = np.isin(cc, np.unique(cc[cv2.dilate(other, np.ones((5, 5), np.uint8)) > 0]))
                nl, cc, st, _ = cv2.connectedComponentsWithStats((up & ~(foot & near)).astype(np.uint8), connectivity=4)
                for c in range(1, nl):
                    m = cc == c
                    if st[c, cv2.CC_STAT_AREA] >= LOOSE_MIN_PX and h[m].max() >= ON_TOP_MIN_H_M:
                        out.append((cid, pi, X[m], dv.K[0, 0] / np.median(med[m])))
        return out

    def _cut_loose(self, v, ents, lab, loose, pidx, kb, holes):
        """What is on a platform and no part does not paint it: the platform's pixels where the picture v shows such a
        thing, by the depth (_loose) or by its own mask, are -2 in lab. They stay unseen there, unless another picture has
        the cover in view, and are filled as cover. A hole of the platform's mask (holes: _mask_holes) that comes within
        LOOSE_FOOT_M of such a thing is that thing, and goes whole."""
        pv = PinView("", "", v["K"], v["T"], v["w"], v["h"])
        for cid, pi, X, per_m in loose:
            if v["group"] not in ("wrist", cid):
                continue                                        # a fixed camera's own depth says where it sees the cover
            uv, zc = pv.project(X)
            px = np.round(uv[zc > 0.05]).astype(int)
            px = px[((px >= 0) & (px < (v["w"], v["h"]))).all(1)]
            if not len(px):
                continue
            m = np.zeros(lab.shape, np.uint8)
            m[px[:, 1], px[:, 0]] = 1
            f = v["K"][0, 0] / np.median(zc[zc > 0.05])        # pixels per metre here; the points lie 1 / per_m apart
            r = int(np.ceil(f / per_m)) + (int(np.ceil(LAB_POSE_M[v.get("pose_ok") is True] * f)) if v["group"] == "wrist" else kb.shape[0] // 2)
            m = cv2.dilate(m, np.ones((2 * r + 1,) * 2, np.uint8))
            reach = cv2.dilate(m, np.ones((2 * int(np.ceil(LOOSE_FOOT_M * f)) + 1,) * 2, np.uint8)) > 0
            m = m > 0
            for hole in (h & np.asarray(v["valid"], bool) for h, i in holes if i == pi):
                cc = cv2.connectedComponents(hole.astype(np.uint8))[1]
                m |= hole & np.isin(cc, np.unique(cc[reach & hole]))
            lab[m & (lab == pi)] = -2
        under = self._under()
        for k, e in ents.items():
            if f"object_{k}" in pidx:
                continue
            m = e["mask"] if e["ok"] else e["raw"]
            for j in under.get(k, ()):
                mine = lab == pidx.get(f"object_{j}", -9)
                if m.sum() < mine.sum():                        # (a mask of the whole cover says nothing about a thing on it)
                    lab[mine & (cv2.dilate(m.astype(np.uint8), kb) > 0)] = -2

    def _under(self):
        """{object: the ids of those it stands on, down to the table}"""
        under = {}
        for s in getattr(self, "seeds", ()):
            o, under[s.id] = s.on, set()
            while o is not None and o.id not in under[s.id]:
                under[s.id].add(o.id)
                o = o.on
        return under

    def _outlines(self, ents, inner_px):
        """({object: its pixels (h, w) bool}, {object: those that paint it}) in one fixed camera's picture; ents: {object:
        its mask entry}. Its pixels are the sharp outline's where there is one, else the first mask's if accepted; those
        inner_px from the edge paint it, and those LAB_SHARP_PX from a sharp one where the first mask, inner_px from its
        own edge, has them too. Both without what stands on the object: a book's first mask can hold the face of a box on
        it (the 12-20 re-scan), and the box then got none of its label."""
        def ring(m, r, f=cv2.erode):
            return f(m.astype(np.uint8), np.ones((2 * r + 1,) * 2, np.uint8)) > 0
        own, inside, cut = {}, {}, {}
        for k, e in ents.items():
            m = e.get("sharp")
            if m is None and e["ok"]:
                own[k], inside[k], cut[k] = np.array(e["mask"], bool), ring(e["mask"], inner_px), np.asarray(e["mask"], bool)
            elif m is not None:
                own[k], inside[k], cut[k] = np.array(m, bool), ring(m, inner_px), ring(m, LAB_SHARP_PX, cv2.dilate)
                if e["ok"]:
                    inside[k] |= ring(m, LAB_SHARP_PX) & ring(e["mask"], inner_px)
        under, whole = self._under(), {j: m.copy() for j, m in own.items()}
        for k in cut:
            for j in under.get(k, set()) & set(own):
                # (as in _cut_loose: a mask of the whole cover says nothing about a thing on it)
                if cut[k].sum() < whole[j].sum() or (cut[k] & whole[j]).sum() < whole[j].sum() / 2:
                    own[j] &= ~cut[k]
                    inside[j] &= ~cut[k]
        return own, inside

    def _mask_holes(self, v, held, own, sharp_k, drawn, pidx, ki):
        """[(pixels (h, w) bool, part index)] of a fixed camera's picture that show an object though its mask (held: {object:
        its pixels}, own: the objects whose are accepted) leaves them out (a label, a page's bright edge): inside its drawn
        outline, outside every other object's mask, and the camera's own depth lies within LAB_DEPTH_M of the drawn surface. So a shape that is too large does not take the table behind
        it, nor one with something unmodelled in front of it that thing's colour. Where the camera measured no depth
        nothing says so, and the pixel is as the mask has it. A strip no wider than ki along the mask is where the shape
        reaches past the object, too near its edge for the depth to tell, and stays out as well:
        except between its mask and the mask of what it stands on (a cover's lower board). No table shows there.
        Not for one with a sharp outline (sharp_k): that has its foot to a pixel, and past it the picture blends the two."""
        part, z = drawn
        if v["group"] not in (getattr(self, "median_depth", None) or {}):
            return []
        dv, med = self.median_depth[v["group"]]
        y, x = np.nonzero(z > 0)
        px, zd = dv.project(PinView("", "", v["K"], v["T"], v["w"], v["h"]).backproject(x, y, z[y, x]))
        px = np.round(px).astype(int)
        ok = ((px >= 0) & (px < (dv.w, dv.h))).all(1)
        d = med[px[ok, 1], px[ok, 0]]
        off = np.full(part.shape, np.inf)
        off[y[ok], x[ok]] = np.where(d > 0, np.abs(d - zd[ok]), np.inf)
        fits = off < LAB_DEPTH_M
        out, under = [], self._under()
        close = lambda m: cv2.morphologyEx(m.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((2 * LAB_SEAM_PX + 1,) * 2, np.uint8)) > 0
        for k, pi in ((int(n[7:]), i) for n, i in pidx.items() if n.startswith("object_")):
            seam = np.zeros(part.shape, bool)
            for j in own & set(under.get(k, ())) if k in own - sharp_k else ():
                seam |= close(held[k] | held[j]) & ~close(held[k]) & ~close(held[j])
            # (with its own mask's border there, which paints nothing elsewhere)
            seam = (seam | (cv2.dilate(seam.astype(np.uint8), ki) > 0) & held.get(k, seam)) & (part == pi) & (off < LAB_SEAM_M)
            for j, h in held.items():
                seam &= (j == k) | ~h
            m = cv2.erode((part == pi).astype(np.uint8), ki) > 0
            for j, h in held.items():
                if j != k:
                    m &= cv2.dilate(h.astype(np.uint8), ki) == 0
                elif k in own:
                    m &= ~h
            out.append(((cv2.morphologyEx(m.astype(np.uint8), cv2.MORPH_OPEN, ki) > 0) & fits | seam, pi))
        return out

    def _arm_labels(self, v, ents, drawn, pidx, off, inner_px, kb):
        """texture_labels for one frame of the arm camera; ents: {object id: its mask entry}, drawn: (the part each pixel
        shows as the scan is drawn there, its depth), off: a fit screened the frame out.

        - An object's pixels are its mask's and its drawn outline's. Where the mask is missing, not accepted or
          elsewhere than the outline, the outline is grown by what the pose may be off (LAB_POSE_M at its distance).
        - Nothing else is painted from them, except an object by its own mask where that lies on what stands on it.
        - A mask paints its object only where it and the outline agree, and none does in a frame that is off."""
        part, z = drawn
        valid = np.asarray(v["valid"], bool)
        # (the twin's poses are exact and not checked)
        sure = not off and (v.get("pose_ok") is True or "arm_camera" not in getattr(self, "scores", {}))
        grow = lambda m, r: cv2.dilate(m.astype(np.uint8), np.ones((2 * r + 1,) * 2, np.uint8)) > 0
        shrink = lambda m, r: cv2.erode(m.astype(np.uint8), np.ones((2 * r + 1,) * 2, np.uint8)) > 0
        under = self._under()
        taken, paint = {}, {}
        for k in set(ents) | {int(n[7:]) for n in pidx if n.startswith("object_")}:
            e, pi = ents.get(k), pidx.get(f"object_{k}")
            show = part == pi if pi is not None else np.zeros_like(valid)
            r = int(np.ceil(LAB_POSE_M[sure] * v["K"][0, 0] / np.median(z[show]))) if show.any() else 0
            good = False
            if e is not None and e["ok"] and show.any() and not off:
                a, b = e["mask"] & valid, show & valid
                good = (a & b).sum() >= LAB_AGREE * max((a | b).sum(), 1)
            taken[k] = show if good else grow(show, r)
            if e is not None:
                taken[k] = taken[k] | (cv2.dilate((e["mask"] if e["ok"] else e["raw"]).astype(np.uint8), kb) > 0)
            if good:
                # a mask that is the drawn outline itself (a stack's level SAM did not find) is as far off as the pose
                paint[k] = shrink(e["mask"], r if e["raw"] is e["mask"] else inner_px) & grow(show, r)
        lab = np.full(valid.shape, -1, np.int16)
        for t in taken.values():
            lab[t] = -2
        for k, m in paint.items():
            for j, t in taken.items():
                if j != k and j not in under.get(k, ()):
                    m = m & ~t
            lab[m] = pidx[f"object_{k}"]
        return lab

    def texture(self, parts):
        atlas = tx.Atlas([dict(name=p["name"], V=p["V"], F=p["F"], texel=p["texel"], basis=p["basis"]) for p in parts],
                         max_side=4096)
        vl = self.views()
        labs = self.texture_labels(vl, parts)
        kept = self.kept.parts if self.kept is not None else []
        for v in vl if kept else ():
            lab = labs.get(v["name"])
            if lab is not None:                     # as round every other thing: its edge is not the table's paint
                lab[(lab == -1) & (cv2.dilate(np.uint8(self.kept.drawn(v)[1] >= 0), np.ones((2 * LAB_BAND_PX + 1,) * 2, np.uint8)) > 0)] = -2
        # an arm frame nothing could be checked against paints only what no other view sees
        judged = "arm_camera" in self.scores
        hide = self.tubes.hidden if self.tubes is not None else {}
        md, sup = getattr(self, "median_depth", None) or {}, self.support
        flat = {f"{c} plate": lambda X, c=c: surr.support_flat(X, {c: md[c]}, sup.n, sup.d) for c in md} if sup is not None else {}
        views = [tx.View(v["name"], v["img"], v["valid"], v["K"], v["T"], v["plate"], labs.get(v["name"]),
                         last=judged and v["group"] == "wrist" and v.get("pose_ok") is None,
                         hide=hide.get(v["name"]), flat=flat.get(v["name"])) for v in vl]
        obj_parts = [i for i, p in enumerate(parts) if p["meta"].get("kind") == "object"]
        sup_parts = [i for i, p in enumerate(parts) if p["name"] == "support"]
        obst_parts = [i for i, p in enumerate(parts) if p["meta"].get("kind") == "obstacle"]
        unions = {f"object_{i}" for i, r in self.results.items() if r.get("union")}
        fit_parts = [i for i in obj_parts if parts[i]["meta"].get("accepted") or parts[i]["name"] in unions]
        rgb, cls, info = tx.bake(atlas, views, [(p["V"], p["F"]) for p in parts + kept], object_parts=obj_parts,
                                 support_parts=sup_parts, obstacle_parts=obst_parts, fitted_parts=fit_parts, log=self.log)
        tpos, tnrm, part_map, _, cov = atlas.texels()
        part_map, cov = part_map.cpu().numpy(), cov.cpu().numpy()
        for pi, p in enumerate(parts):
            if p["meta"].get("kind") != "obstacle" or p.get("measured") is None:
                continue
            # an obstacle's colour away from its measured surface is invented, whatever a view projects onto it
            yy, xx = np.nonzero(cov & (part_map == pi))
            dd, _ = cKDTree(p["measured"]).query(tpos[yy, xx].cpu().numpy())
            far = dd > obst.OBST_MEASURED_M
            cls[yy[far], xx[far]] = 255
            # ... its measured faces keep the bake's colour (each face's best view), and the invented texels are drawn
            # flat in the median of the measured colour (not the room a view projects through its invented sides)
            unseen = far | (cls[yy, xx] > 127)
            if (~unseen).any() and unseen.any():
                rgb[yy[unseen], xx[unseen]] = np.median(rgb[yy[~unseen], xx[~unseen]].reshape(-1, 3), 0).astype(np.uint8)
            p["meta"]["invented_texel_share"] = round(float((cls[yy, xx] > 127).mean()), 3) if len(yy) else 1.0
        inpaint = fill.Inpainter(use_lama=self.room, log=self.log)
        filled, matte = {}, {}
        planes = {f"object_{s.id}": s.plane for s in self.seeds}
        for pi, p in enumerate(parts):
            if p["meta"].get("kind") == "object" and p["name"] in planes and (p["meta"].get("accepted") or p["name"] in unions):
                # a fitted shape's sides and top no view saw, filled from the seen ones around it (texture.object_fill);
                # the underside keeps the push-pull colour. Only a fitted shape: its sides are flat and its rows line up
                # (a book's page stripes); a hull's lumpy unseen side drew its rows as bright and dark streaks, like
                # chrome, and its rim took the dark bottom row as a flange on the table (12-18 demo still), so a hull or a
                # measured mesh keeps the bake's push-pull colour, as before. A union of solids has flat sides but no one strip of
                # them: each unseen texel takes the colour of the seen ones round it that face its way (texture.solids_fill)
                x0, y0, bw, bh = atlas.blocks[pi]
                mine = cov[y0:y0 + bh, x0:x0 + bw] & (part_map[y0:y0 + bh, x0:x0 + bw] == pi)
                known = mine & (cls[y0:y0 + bh, x0:x0 + bw] < 128)
                args = (rgb[y0:y0 + bh, x0:x0 + bw], known, tpos[y0:y0 + bh, x0:x0 + bw].cpu().numpy(),
                        tnrm[y0:y0 + bh, x0:x0 + bw].cpu().numpy(), mine)
                blk, k = tx.solids_fill(*args) if p["name"] in unions else tx.object_fill(
                    *args, planes[p["name"]], p["texel"] * atlas.scale, inpaint=inpaint if inpaint.path else None)
                rgb[y0:y0 + bh, x0:x0 + bw] = blk
                if k:
                    filled[p["name"]] = k
                continue
            if p["meta"].get("kind") in ("object", "obstacle"):
                continue                            # an obstacle's invented texels are drawn flat (above)
            x0, y0, bw, bh = atlas.blocks[pi]
            mine = cov[y0:y0 + bh, x0:x0 + bw] & (part_map[y0:y0 + bh, x0:x0 + bw] == pi)
            known = mine & (cls[y0:y0 + bh, x0:x0 + bw] < 128)
            if pi in sup_parts:
                # the table: matte and evenly lit, its unseen texels a flat median colour (not an invented pattern);
                # a dark blob made flat only where the depth says the table is flat there (not a heap of cable)
                flat = None
                md = getattr(self, "median_depth", None) or {}
                if self.surroundings and md and self.support is not None and mine.any():
                    flat = np.zeros_like(mine)
                    Xt = tpos[y0:y0 + bh, x0:x0 + bw].cpu().numpy()[mine]
                    flat[mine] = surr.support_flat(Xt, md, self.support.n, self.support.d)
                out, med = tx.matte_support(rgb[y0:y0 + bh, x0:x0 + bw], known, p["texel"] * atlas.scale, flat=flat,
                                            mine=mine, detail=info["support_detail"].get(pi))
                rgb[y0:y0 + bh, x0:x0 + bw] = out
                if med is not None:
                    matte[p["name"]] = [round(float(c), 3) for c in med]
                continue
            if not mine.any() or known.all() or not known.any():
                continue
            blk = torch.as_tensor(rgb[y0:y0 + bh, x0:x0 + bw], device=DEV).float() / 255.0
            # texels outside the part keep push-pull colour (the bake's); the network fills only the part's holes
            out = inpaint(blk, torch.as_tensor(known | ~mine, device=DEV))
            rgb[y0:y0 + bh, x0:x0 + bw] = (out.clamp(0, 1) * 255 + 0.5).byte().cpu().numpy()
            filled[p["name"]] = int((mine & ~known).sum())
        if filled:
            self.log(f"  filled unseen texels with {inpaint.name}: {filled}")
        if self.debug:
            np.savez_compressed(os.path.join(self.debug, "texture_views.npz"), use=info["use_map"], part=part_map,
                                cov=cov, rgb=rgb, names=np.array([v.name for v in views]),
                                parts=np.array([p["name"] for p in parts]))
        out = []
        for pi, p in enumerate(parts):
            o = atlas.out[pi]
            tex, UV = atlas.crop(pi, rgb)
            ctex, _ = atlas.crop(pi, cls)
            mine = cov & (part_map == pi)
            share = float((cls[mine] > 127).mean()) if mine.any() else 1.0
            N = (np.repeat(p["normal"][None], len(o["V"]), 0) if "normal" in p else vertex_normals(p["V"], p["F"])[o["src_vert"]])
            out.append(dict(name=p["name"], label=p["label"], V=o["V"], N=N, UV=UV, F=o["F"], cls=p["cls"][o["src_vert"]],
                            tex=np.ascontiguousarray(tex), cls_tex=np.ascontiguousarray(ctex), optional=False, unlit=True,
                            texel_completed_share=share, meta=p["meta"]))
        out += kept
        self.scores["texture"] = dict(atlas=[atlas.W, atlas.H], seen_share=round(info["seen_share"], 4),
                                      views=len(views), views_used=sum(1 for x in info["views_used"].values() if x),
                                      wrist_gains={k: [round(g, 3) for g in v] for k, v in info["gains"].items()},
                                      plate_gains={k: [round(g, 3) for g in v] for k, v in info["plate_gains"].items()},
                                      support_rejected=info["support_rejected"], filler=inpaint.name,
                                      support_matte=matte,
                                      filled_texels=filled)
        if self.room and self.support is not None and self.plate:
            pg = {cid: info["plate_gains"].get(f"{cid} plate", (1.0, 1.0, 1.0)) for cid in self.plate}
            md = getattr(self, "median_depth", {}) or {}
            rm_ = room.Room(self.support, self.plate, md, [(p["V"], p["F"]) for p in out], plate_gains=pg,
                            inpaint=inpaint, wires=self.tubes, log=self.log)
            if self.surroundings and md:
                # around the box: built after the atlas and textured outside it (the scan's parts stay byte for byte),
                # and standing in front of the backdrop, whose texture loses exactly the pixels they cover
                rm_.measure()
                su_ = surr.Surroundings(self.support, self.plate, md, out, rm_.floor_h, rm_.centre, rm_.R,
                                        plate_gains=pg, steady=getattr(self, "median_steady", None), wires=self.tubes,
                                        table=(self.table_cells, self.table_past, self.table) if "outline" in out[0]["meta"] else None,
                                        log=self.log, warn=self.warn)
                extra = su_.parts()
                self.scores["surroundings"] = su_.info
                rm_.meshes = rm_.meshes + [(p["V"], p["F"]) for p in extra]
                out += extra
                if self.tubes is not None:
                    optional("wires inside things", lambda: self.wires_again(out), lambda: None, self.warn)
            out += rm_.parts()
            self.scores["room"] = rm_.info
        if self.tubes is not None:
            out.append(self.wire_part)
        return out

    # ------------------------------------------------------------------------------------------------------ run
    def run(self):
        try:
            return self.stages()
        except BaseException:                   # Ctrl+C too: Python ends only when all that waits for a thread is done
            if self.wire_step is not None:
                self.wire_step.stop()
            if self.arm_pictures is not None:
                self.arm_pictures.stopped = True
            if getattr(self, "sam_ahead", None) is not None:
                self.sam_ahead.pool.shutdown(wait=False, cancel_futures=True)
            self.drop_state()
            raise

    def settle(self):
        with self.T("register"):
            self.register()
        if self.debug:                      # the poses the scan is built with (femto-board-check --calib judges them)
            with open(os.path.join(self.debug, "calib-used.json"), "w") as f:
                json.dump(calib_io.used_dict(self.calib_path, self.rig, self.registration), f, indent=1)

    def surface(self):
        with self.T("fuse"):
            self.fuse()
        if self.arm_later:
            with self.T("arm depth"):
                self.add_arm_depth()

    def stages(self):
        if self.wires:
            self.wire_step = wirestep.Step()    # its imports are done when the objects are
        with self.T("load"):
            self.load()
        self.arm_later = self.arm_frames()
        self.arm_begin()
        with self.T("plates"):
            self.plates()
        self.for_wires(self.show_wires)
        with self.T("pair"):
            self.pair()
        self.settle()
        self.sam_ahead = Ahead()            # its thread works in the stages up to the objects
        self.for_wires(lambda: self.wire_step.ask(self.sam_ahead, {f"{c} plate": p["bare"]["img"] for c, p in self.plate.items()}))
        self.surface()
        if self.pair_contradicted():
            with self.T("pair"):
                again = self.pair_again()
            if again:
                self.settle()
                self.surface()
        with self.T("keyframes"):
            self.keyframes()
        self.sam_ahead.encode([p["img"] for p in self.plate.values()] + [k["img"] for k in self.keys])
        with self.T("mesh"):
            self.mesh()
        if self.pair_dir:
            with self.T("kept"):
                self.keep_old()
        with self.T("arm camera"):
            self.arm_fix()
        self.for_wires(self.place_wires)
        with self.T("objects"):
            self.objects()
        with self.T("wires"):
            self.for_wires(self.give_wires)
        with self.T("fit"):
            self.fit()
        self.keep_state()
        with self.T("parts"):
            parts = self.parts_geometry()
        with self.T("texture"):
            parts = self.texture(parts)
        with self.T("names"):
            self.name_parts(parts)
        with self.T("export"):
            fmt, nbytes = export.write(self.out, parts, self.joints(), self.manifest(parts), self.scan_id,
                                       int(self.built.timestamp() * 1000), self.environment, self.fmt, self.log,
                                       captured_utc_ms=self.captured_utc_ms())
        self.keep_new()
        total = self.T.total()
        self.log(f"recon_scan_build_s {total:.1f} ({', '.join(f'{k} {v:.1f}' for k, v in self.T.s.items())}); "
                 f"{nbytes / 1e6:.2f} MB {fmt}")
        summ = dict(out=self.out, format=fmt, bytes=nbytes, recon_scan_build_s=total, stages_s=self.T.s,
                    parts=[dict(name=p["name"], tag=p["tag"], vertices=len(p["V"]), faces=len(p["F"])) for p in parts],
                    scores=self.scores, warnings=list(self.warnings))
        if self.debug:
            with open(os.path.join(self.debug, "build_summary.json"), "w") as f:
                json.dump(summ, f, indent=1, default=_json_default)
        return summ

    def captured_utc_ms(self):
        """Unix ms of the newest frame the scan used (femto_record's host_realtime_ns; a take's startedUtc for
        CameraHost frames), or None when no stream has a wall-clock anchor."""
        best = None
        for cf in self.frames:
            for t, off in ((cf.depth_t, cf.wall_off_depth), (cf.color_t, cf.wall_off_color)):
                if len(t) and off is not None:
                    v = (float(np.max(t)) + off) * 1000.0
                    best = v if best is None else max(best, v)
        return None if best is None else int(round(best))

    def joints(self):
        zeros = self.profile_zeros
        return [dict(motor_id=m, role=ROLES[i], offset_deg=float(self.rig.offsets_deg_by_motor.get(str(m), 0.0)),
                     profile_zero_deg=float(zeros[m])) for i, m in enumerate(MOTORS)]

    def check_points(self):
        """gripper_link check points (checkpoints.py) from the recordings' joint readings: the still moment while the
        fixed cameras recorded, and the readings farthest apart. [] for twin takes (their frame is the twin's)."""
        srcs, seen = [], {}
        for cf in self.frames:
            J = cf.joints
            if J is None or cf.jlog is None or not hasattr(J, "q"):
                continue
            k = seen.get(cf.jlog)
            if k is None:
                const = not cf.jlog.endswith(".jlog")
                k = seen[cf.jlog] = len(srcs)
                srcs.append(dict(t=np.asarray(J.t if not const else [0.0]), q=np.asarray(J.q if not const else [J.q0]),
                                 window=None, const=const, rec=cf.rec, path=cf.jlog))
            if cf.fixed and len(cf.depth_t) and not srcs[k]["const"]:
                t = cf.depth_t + cf.cam.t_depth
                w = srcs[k]["window"]
                srcs[k]["window"] = (float(t.min()), float(t.max())) if w is None else (min(w[0], float(t.min())),
                                                                                       max(w[1], float(t.max())))
        if not srcs:
            return []
        cps = checkpoints.check_points(self.robot, srcs)
        self.log(f"  check points: {len(cps)} (gripper_link at " +
                 ", ".join(str([round(x, 3) for x in c["xyz"]]) for c in cps) + ")")
        return cps

    def name_parts(self, parts):
        """Objects and obstacles by colour and shape ("teal box"); their old ids stay in meta["id"]."""
        n, d = (self.support.n, self.support.d) if self.support is not None else (np.array([0.0, 0.0, 1.0]), 0.0)
        ren = naming.name_parts(parts, n, d, log=self.log)
        if self.kept is not None:
            self.kept.settle(parts)
        for dip in (self.scores.get("support") or {}).get("dips", []) or []:
            if isinstance(dip, dict) and dip.get("object") in ren:
                dip["object"] = ren[dip["object"]]
        self.scores["names"] = ren

    def manifest(self, parts):
        cams = {}
        for cf in self.frames:
            c = cams.setdefault(cf.cam.id, dict(kind=cf.cam.kind, fixed=cf.fixed, serial=cf.cam.serial, recordings=[]))
            c["recordings"].append(dict(recording=cf.rec, depth_frames=len(cf.depth_t), colour_frames=len(cf.color_t),
                                        colour_source=cf.color_source, joints=cf.jlog, soft_filter_on=cf.soft_filter_on,
                                        notes=cf.notes, fusion=self.fuse_stats.get(cf.name)))
        objs = []
        for p in parts:
            if p["meta"].get("kind") == "object":
                objs.append(dict(name=p["name"], **{k: v for k, v in p["meta"].items() if k != "kind"}))
        self.scores["objects"] = objs
        self.scores["recon_scan_build_s"] = dict(self.T.s)
        if self.warnings:                   # only when there are any: a clean build's manifest is as it was
            self.scores["warnings"] = list(self.warnings)
        man = dict(robot=self.rig.meta.get("robot") or "jetrover", build=dict(
            tool="teleop_recon.build", commit=git_commit(), host=socket.gethostname(), device=str(DEV),
            rasteriser=raster.backend(), sam=getattr(self, "sam_name", None), mode=self.mode,
            built_utc=self.built.isoformat(), captured_utc_ms=self.captured_utc_ms()),
            recordings=self.recordings, cameras=cams,
            calibration=dict(path=os.path.abspath(self.calib_path), sha256=calib_io.sha256_file(self.calib_path),
                             allowed_failed=bool(self.allow_failed), skipped_cameras=self.rig.skipped,
                             checks=self.rig.checks(), failed_checks=failed_checks(self.rig.checks()),
                             build_notes=self.calib_notes, **self.rig.meta),
            workspace_box=dict(x=BOX_X, y=BOX_Y, height_above_support=BOX_H, voxel_m=VOXEL, weight_min=self.weight_min),
            registration=getattr(self, "registration", {}), seed=self.seed, scores=self.scores,
            check_points=self.check_points())
        return json.loads(json.dumps(man, default=_json_default))


def plate_index(n):
    """The colour frames of a recording of n that a re-scan's plate reads (plate_of with that one recording), which are all
    that femtoctl streams for it (femtoctl.plate_frames)."""
    return np.unique(np.linspace(0, n - 1, min(n, PLATE_FRAMES)).round().astype(int))


def read_pair(path, fixed):
    """An earlier build's Build.pair() result for these two cameras, or None."""
    try:
        with open(path) as f:
            r = json.load(f)
        ok = r["cameras"] == fixed and r["status"] and r["why"] and set(r["moves"]) == set(fixed if r["applied"] else ())
        return r if ok else None
    except (OSError, ValueError, KeyError, TypeError):
        return None


def failed_checks(checks):
    """The calibration's checks that did not pass, one line each: camera, check, value, threshold, unit."""
    out = []
    for cid, cc in sorted((checks or {}).items()):
        for name, c in sorted((cc or {}).items()):
            if isinstance(c, dict) and c.get("pass") is False:
                out.append(dict(camera=cid, check=name, value=c.get("value"), threshold=c.get("threshold"),
                                compare=c.get("compare"), unit=c.get("unit")))
    return out


def _json_default(o):
    if isinstance(o, (np.integer,)):
        return int(o)
    if isinstance(o, (np.floating,)):
        return float(o)
    if isinstance(o, np.ndarray):
        return o.tolist()
    return str(o)
