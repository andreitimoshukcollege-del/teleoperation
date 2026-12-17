"""The build's inputs: recordings, joint states and the calibrated rig, turned into frames with poses.

A camera's frames come from a femto_record recording (recording/<camera id>/, or front/ or wrist/ for the camera on
the arm), or, for the wrist camera's colour when the recording has none, from the take's CameraHost frames
(camera.jlog with camera/front.rgb.frames). A camera may have colour and no depth (the wrist camera on 2026-12-15).
A "recording" may also be an Isaac twin take (isaac.jlog; twin.py), read with its own frame and joint records.

Joint states come from the take's robothost.jlog, or, for a recording made with the arm still and no take, from the
recording's joints.txt. Frames outside the joint log's span are dropped: the robot cannot be masked out of them.

Fixed cameras (Femto Bolts) keep one pose; the wrist camera's pose is FK(q(t + offset)) composed with its mount.
"""
import os
import json
from dataclasses import dataclass, field
import numpy as np
import cv2

from .recording import (read_index, Joints, ConstJoints, find_jlog, recording_summary, read_color, read_depth,
                        load_many, read_camerahost, Stream)
from .depth import DepthRect
from .twin import is_twin_take, load_twin_frames


def cam_dir(rec, cam):
    names = [cam.id] + (["front", "wrist"] if not cam.fixed else [])
    for name in names:
        d = os.path.join(rec, name)
        if os.path.exists(os.path.join(d, "index_depth.csv")) or os.path.exists(os.path.join(d, "index_color.csv")):
            return d
    return None


def soft_filter_on(rec, cdir):
    """Whether the device's depth soft filter ran at capture: femto_record's summary.json soft_filter ('off' = off;
    'keep'/'on' = the device default, on), or the camera's calibration.json properties.depth_soft_filter."""
    s = recording_summary(rec)
    if str(s.get("soft_filter", "keep")).lower() == "off":
        return False
    p = os.path.join(cdir, "calibration.json") if cdir else ""
    if p and os.path.exists(p):
        props = json.load(open(p)).get("properties", {})
        if props.get("depth_soft_filter") is False:
            return False
    return True


class ColorRect:
    """Undistortion of a colour stream to the pinhole K of the calibration (cv2.initUndistortRectifyMap(K, coeffs,
    None, K, size), CALIBRATION.md). A frame of another size from the same sensor mode is resized first."""

    def __init__(self, intr):
        self.K, self.w, self.h = intr.K, intr.w, intr.h
        self.map = None
        if np.abs(intr.dist).max() > 0:
            self.map = cv2.initUndistortRectifyMap(intr.K, intr.dist, None, intr.K, (intr.w, intr.h), cv2.CV_32FC1)
        # pixels the undistortion fills from inside the sensor image (the rest is the black border)
        self.inside = np.ones((self.h, self.w), bool) if self.map is None else \
            ((self.map[0] >= 0) & (self.map[0] <= self.w - 2) & (self.map[1] >= 0) & (self.map[1] <= self.h - 2))

    def __call__(self, img):
        if img.shape[1] != self.w or img.shape[0] != self.h:
            img = cv2.resize(img, (self.w, self.h), interpolation=cv2.INTER_LINEAR)
        if self.map is None:
            return img
        return cv2.remap(img, self.map[0], self.map[1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)


@dataclass
class CamFrames:
    rec: str
    cam: object                 # calib_io.CamCal
    dir: str
    depth_t: np.ndarray         # sensor times (monotonic s)
    depth_paths: list
    color_t: np.ndarray
    color_paths: list
    qd: np.ndarray              # joint readings at the depth frames (t + depth offset)
    qc: np.ndarray
    soft_filter_on: bool
    rect: DepthRect = None
    crect: ColorRect = None
    joints: object = None
    jlog: str = None
    color_source: str = "recording"
    notes: list = field(default_factory=list)
    wall_off_depth: float = None    # seconds from depth_t / color_t to Unix time (None: unknown)
    wall_off_color: float = None
    interferes: bool = True         # its depth illuminator can disturb the other fixed cameras' (not the twin's)

    @property
    def fixed(self):
        return self.cam.fixed

    @property
    def name(self):
        return f"{os.path.basename(self.rec)}/{self.cam.id}"

    def T_depth_base(self, robot, idx):
        idx = np.atleast_1d(idx)
        if self.fixed:
            return np.repeat(self.cam.T_depth_base()[None], len(idx), 0)
        return np.stack([self.cam.T_depth_base(robot.link_transforms(q)[self.cam.link]) for q in self.qd[idx]])

    def T_color_base(self, robot, idx):
        idx = np.atleast_1d(idx)
        if self.fixed:
            return np.repeat(self.cam.T_color_base()[None], len(idx), 0)
        return np.stack([self.cam.T_color_base(robot.link_transforms(q)[self.cam.link]) for q in self.qc[idx]])

    def raw_depth(self, idx, threads=16):
        return np.stack(load_many([self.depth_paths[i] for i in idx], read_depth, threads))

    def color(self, idx, threads=16):
        ims = load_many([self.color_paths[i] for i in idx], read_color, threads)
        return [self.crect(im) for im in ims]


def joint_source(rec, jlog=None, takes_root=None):
    """(joints, path): the take's robothost.jlog, or the recording's joints.txt (arm still)."""
    jl = jlog or find_jlog(rec, takes_root)
    if jl is not None:
        return Joints(jl), jl
    p = os.path.join(rec, "joints.txt")
    if os.path.exists(p):
        return ConstJoints(p), p
    raise FileNotFoundError(f"no robothost.jlog and no joints.txt for {rec} (pass --joints)")


def load_frames(recordings, rig, jlogs=None, takes_root=None, cameras=None, log=print):
    """[CamFrames] for every (recording, calibrated camera) present. jlogs: one robothost.jlog per recording (else
    found in the folder or among takes_root's takes, else joints.txt). cameras: only these camera ids."""
    out = []
    for k, rec in enumerate(recordings):
        if is_twin_take(rec):
            out += load_twin_frames(rec, rig, cameras, log)
            continue
        J, jl = joint_source(rec, jlogs[k] if jlogs else None, takes_root)
        take = os.path.dirname(jl) if jl.endswith("robothost.jlog") else None
        for cam in rig.cameras.values():
            if cameras and cam.id not in cameras:
                continue
            d = cam_dir(rec, cam)
            notes = []
            sd = sc = None
            src = "recording"
            if d is not None:
                if os.path.exists(os.path.join(d, "index_depth.csv")) and cam.depth is not None:
                    sd = read_index(d, "depth", cam.clock_depth)
                if os.path.exists(os.path.join(d, "index_color.csv")):
                    sc = read_index(d, "color", cam.clock_color)
            if sc is None and not cam.fixed and take is not None:
                ch = read_camerahost(take)
                if ch is not None:
                    sc, size = ch
                    src = "camerahost"
                    d = d or os.path.join(take, "camera")
                    if cam.clock_color != "capture":
                        notes.append(f"colour from CameraHost (V4L2 capture clock); the calibration's colour offset is "
                                     f"for clock {cam.clock_color}, so offset 0 is used")
            if sc is None and sd is None:
                log(f"  {os.path.basename(rec)}: no frames for camera {cam.id}")
                continue
            t_col = cam.t_color if src == "recording" or cam.clock_color == "capture" else 0.0
            if sd is None:
                sd = Stream([], [])
            if sc is None:
                sc = Stream([], [])
            nd0, nc0 = len(sd), len(sc)
            okd, okc = J.covered(sd.t + cam.t_depth), J.covered(sc.t + t_col)
            sd, sc = sd.subset(np.flatnonzero(okd)), sc.subset(np.flatnonzero(okc))
            if len(sd) < nd0 or len(sc) < nc0:
                notes.append(f"{nd0 - len(sd)} depth and {nc0 - len(sc)} colour frames outside the joint log dropped")
            cf = CamFrames(rec=rec, cam=cam, dir=d, depth_t=sd.t, depth_paths=sd.paths, color_t=sc.t,
                           color_paths=sc.paths, qd=J(sd.t + cam.t_depth) if len(sd) else np.zeros((0, 6)),
                           qc=J(sc.t + t_col) if len(sc) else np.zeros((0, 6)),
                           soft_filter_on=soft_filter_on(rec, d if src == "recording" else None), joints=J, jlog=jl,
                           color_source=src, notes=notes, wall_off_depth=sd.wall_off, wall_off_color=sc.wall_off)
            cf.t_color_used = t_col
            if len(sd):
                cf.rect = DepthRect(cam.depth, cam.kind)
            cf.crect = ColorRect(cam.color)
            out.append(cf)
            log(f"  {cf.name}: {len(sd)} depth, {len(sc)} colour frames ({src}), joints {os.path.basename(jl)}"
                + "".join(f"; {n}" for n in notes))
    return out
