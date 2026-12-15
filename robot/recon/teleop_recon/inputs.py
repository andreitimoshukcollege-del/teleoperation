"""The build's inputs: recordings, joint states and the calibrated rig, turned into frames with poses.

A camera's frames are found in recording/<camera id>/ (or the calibration's recording_dir, or front/ for the wrist).
Fixed cameras (Femto Bolts) keep one pose; the wrist camera's pose is FK(q(t + offset)) composed with its mount.
"""
import os
import json
from dataclasses import dataclass, field
import numpy as np
import cv2

from .recording import read_index, Joints, find_jlog, recording_summary, read_color, read_depth, load_many
from .depth import DepthRect


def cam_dir(rec, cam):
    for name in (cam.id, cam.recording_dir, "front" if not cam.fixed else None, "wrist" if not cam.fixed else None):
        if name and os.path.exists(os.path.join(rec, name, "index_depth.csv")):
            return os.path.join(rec, name)
    return None


def soft_filter_on(rec, cdir):
    """Whether the device's depth soft filter ran at capture: femto_record's summary.json soft_filter ('off' = off;
    'keep'/'on' = the device default, on), or the camera's calibration.json properties.depth_soft_filter."""
    s = recording_summary(rec)
    if str(s.get("soft_filter", "keep")).lower() == "off":
        return False
    p = os.path.join(cdir, "calibration.json")
    if os.path.exists(p):
        props = json.load(open(p)).get("properties", {})
        if props.get("depth_soft_filter") is False:
            return False
    return True


class ColorRect:
    """Undistortion of a colour stream to a pinhole whose pixel grid is the distortion model's K (K_raw); points
    project into it with the calibrated K."""

    def __init__(self, intr):
        self.K, self.w, self.h = intr.K, intr.w, intr.h
        self.map = None
        if np.abs(intr.dist).max() > 0:
            self.map = cv2.initUndistortRectifyMap(intr.K_raw, intr.dist, None, intr.K_raw, (intr.w, intr.h),
                                                   cv2.CV_32FC1)

    def __call__(self, img):
        if img.shape[1] != self.w or img.shape[0] != self.h:
            img = cv2.resize(img, (self.w, self.h), interpolation=cv2.INTER_AREA)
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
    T_link: dict = field(default_factory=dict)

    @property
    def fixed(self):
        return self.cam.fixed

    def T_depth_base(self, robot, idx):
        if self.fixed:
            return np.repeat(self.cam.T_depth_base()[None], len(np.atleast_1d(idx)), 0)
        return np.stack([self.cam.T_depth_base(robot.link_transforms(q)[self.cam.link]) for q in self.qd[idx]])

    def T_color_base(self, robot, idx):
        if self.fixed:
            return np.repeat(self.cam.T_color_base()[None], len(np.atleast_1d(idx)), 0)
        return np.stack([self.cam.T_color_base(robot.link_transforms(q)[self.cam.link]) for q in self.qc[idx]])

    def raw_depth(self, idx, threads=16):
        return np.stack(load_many([self.depth_paths[i] for i in idx], read_depth, threads))

    def color(self, idx, threads=16):
        ims = load_many([self.color_paths[i] for i in idx], read_color, threads)
        return [self.crect(im) for im in ims]


def load_frames(recordings, rig, jlogs=None, takes_root=None, log=print):
    """[CamFrames] for every (recording, calibrated camera) present. jlogs: one robothost.jlog per recording (else
    found in the folder or among takes_root's takes)."""
    out = []
    for k, rec in enumerate(recordings):
        jl = jlogs[k] if jlogs else find_jlog(rec, takes_root)
        if jl is None:
            raise FileNotFoundError(f"no robothost.jlog for {rec} (pass --joints)")
        J = Joints(jl)
        for cam in rig.cameras.values():
            d = cam_dir(rec, cam)
            if d is None:
                log(f"  {os.path.basename(rec)}: no frames for camera {cam.id}")
                continue
            clock = "global" if cam.fixed else "system"
            sd, sc = read_index(d, "depth", clock), read_index(d, "color", clock)
            okd, okc = J.covered(sd.t + cam.t_depth), J.covered(sc.t + cam.t_color)
            sd, sc = sd.subset(np.flatnonzero(okd)), sc.subset(np.flatnonzero(okc))
            cf = CamFrames(rec=rec, cam=cam, dir=d, depth_t=sd.t, depth_paths=sd.paths, color_t=sc.t,
                           color_paths=sc.paths, qd=J(sd.t + cam.t_depth), qc=J(sc.t + cam.t_color),
                           soft_filter_on=soft_filter_on(rec, d))
            cf.joints, cf.jlog = J, jl
            cf.rect = DepthRect(cam.depth, cam.kind)
            cf.crect = ColorRect(cam.color)
            out.append(cf)
            log(f"  {os.path.basename(rec)}/{os.path.basename(d)} ({cam.id}): {len(sd)} depth, {len(sc)} colour frames, "
                f"soft filter {'on' if cf.soft_filter_on else 'off'}")
    return out
