"""Read a teleop-recon-calib file into the build's camera rig.

The schema is S0-calib's (robot/recon/CALIBRATION.md). Until that document lands this reader follows the sketch the
ADR 0040 amendment 3 work started from; every field it reads is listed here, so the reading is one place to change:

    format "teleop-recon-calib", version 1, robot, urdf_sha256
    joint_offsets_deg   {"1": .., "2": .., "3": .., "4": .., "5": .., "10": ..}  added to raw readings (motor ids)
    cameras.<id>:
      kind              "femto" (fixed) | "wrist" (rides on wrist_link)
      width, height, K [fx, fy, cx, cy], distortion [k1, k2, p1, p2, k3, k4, k5, k6]   the colour camera
      K_raw             optional: the K the distortion belongs to, when the calibrated K differs from the one the image
                        is undistorted with (12-03: the factory K); default K
      pose              fixed: {"frame": "base_link", "T_base_cam": 4x4}; wrist: {"link": "wrist_link", "T_link_cam": 4x4}
                        (OpenCV camera; either may also be given as "T" with "frame"/"link")
      T_color_depth     4x4, depth camera -> colour camera
      depth             optional {width, height, K, distortion, scale, offset_m}: depth intrinsics and the depth bias
                        d -> scale * d + offset_m; intrinsics default to the recording's factory calibration.json
      time_offset_s     joint-lookup time = colour frame time + this
      depth_time_offset_s   the same for depth (default time_offset_s)
      checks            free-form (reported, not used)
      recording_dir     optional: the camera's folder in a recording when it is not the camera id (12-03 wrist: front)
    source, fit         free-form (reported, not used)
"""
import json
from dataclasses import dataclass, field
import numpy as np

from .geom import K_matrix, inv
from .urdf import MOTORS


@dataclass
class Intr:
    K: np.ndarray
    dist: np.ndarray
    w: int
    h: int
    K_raw: np.ndarray = None

    def __post_init__(self):
        self.K = K_matrix(self.K)
        self.dist = np.asarray(self.dist if self.dist is not None else np.zeros(8), float).ravel()
        self.K_raw = self.K.copy() if self.K_raw is None else K_matrix(self.K_raw)


@dataclass
class CamCal:
    id: str
    kind: str
    color: Intr
    T_color_depth: np.ndarray
    T_base_color: np.ndarray = None   # fixed cameras
    link: str = None                  # moving cameras
    T_link_color: np.ndarray = None
    depth: Intr = None
    depth_scale: float = 1.0
    depth_offset_m: float = 0.0
    t_color: float = 0.0
    t_depth: float = 0.0
    checks: dict = field(default_factory=dict)
    recording_dir: str = None         # the camera's folder in a recording, when it is not named by its id

    @property
    def fixed(self):
        return self.T_base_color is not None

    def T_color_base(self, T_base_link=None):
        return inv(self.T_base_color) if self.fixed else inv(T_base_link @ self.T_link_color)

    def T_depth_base(self, T_base_link=None):
        return inv(self.T_color_depth) @ self.T_color_base(T_base_link)

    @property
    def T_link_depth(self):
        return None if self.fixed else self.T_link_color @ self.T_color_depth


@dataclass
class Rig:
    cameras: dict
    offsets_rad: np.ndarray          # (6,) slot order yaw, prox, dist, wrist, roll, gripper
    offsets_deg_by_motor: dict
    meta: dict

    def wrist(self):
        w = [c for c in self.cameras.values() if not c.fixed]
        return w[0] if w else None


def _T(x):
    return np.asarray(x, float).reshape(4, 4)


def _intr(d, fallback=None):
    if d is None:
        return fallback
    return Intr(K=d["K"], dist=d.get("distortion"), w=int(d["width"]), h=int(d["height"]), K_raw=d.get("K_raw"))


def rig_from_dict(C, factory=None):
    """C: the parsed calibration. factory: {cam_id: factory calibration.json dict} from the recording, used for depth
    intrinsics the calibration leaves out."""
    if C.get("format") != "teleop-recon-calib":
        raise ValueError(f"not a teleop-recon-calib file (format {C.get('format')!r})")
    if int(C.get("version", 0)) != 1:
        raise ValueError(f"teleop-recon-calib version {C.get('version')} not supported (1)")
    offs = {str(k): float(v) for k, v in C.get("joint_offsets_deg", {}).items()}
    unknown = set(offs) - {str(m) for m in MOTORS}
    if unknown:
        raise ValueError(f"joint_offsets_deg: unknown motor ids {sorted(unknown)}")
    off_rad = np.radians([offs.get(str(m), 0.0) for m in MOTORS])
    cams = {}
    for cid, c in C["cameras"].items():
        pose = c["pose"]
        kind = c.get("kind", "femto")
        dep = c.get("depth") or {}
        dintr = _intr(dep) if "K" in dep else None
        if dintr is None and factory and cid in factory:
            dintr = factory_intr(factory[cid], "depth")
        cc = CamCal(id=cid, kind=kind, color=_intr(c), T_color_depth=_T(c.get("T_color_depth", np.eye(4))), depth=dintr,
                    depth_scale=float(dep.get("scale", 1.0)), depth_offset_m=float(dep.get("offset_m", 0.0)),
                    t_color=float(c.get("time_offset_s", 0.0)),
                    t_depth=float(c.get("depth_time_offset_s", c.get("time_offset_s", 0.0))), checks=c.get("checks", {}),
                     recording_dir=c.get("recording_dir"))
        if "link" in pose:
            cc.link = pose["link"]
            cc.T_link_color = _T(pose.get("T_link_cam", pose.get("T")))
        else:
            if pose.get("frame", "base_link") != "base_link":
                raise ValueError(f"camera {cid}: pose frame {pose.get('frame')!r}, expected base_link")
            cc.T_base_color = _T(pose.get("T_base_cam", pose.get("T")))
        cams[cid] = cc
    if sum(not c.fixed for c in cams.values()) > 1:
        raise ValueError("more than one moving camera")
    return Rig(cameras=cams, offsets_rad=off_rad, offsets_deg_by_motor=offs,
               meta={k: C.get(k) for k in ("robot", "urdf_sha256", "source", "fit")})


def load_rig(path, factory=None):
    with open(path) as f:
        return rig_from_dict(json.load(f), factory)


def factory_intr(calib_json, stream):
    """Intr of one stream of a femto_record calibration.json (Orbbec factory calibration)."""
    s = calib_json["streams"][stream]
    i, d = s["intrinsic"], s["distortion"]
    dist = [d.get(k, 0.0) for k in ("k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6")]
    return Intr(K=[i["fx"], i["fy"], i["cx"], i["cy"]], dist=dist, w=int(s["width"]), h=int(s["height"]))


def factory_T_color_depth(calib_json):
    e = calib_json["extrinsics"]["depth_to_color"]
    T = np.eye(4)
    T[:3, :3] = np.array(e["rot"], float).reshape(3, 3)
    T[:3, 3] = np.array(e["trans_mm"], float) / 1000.0
    return T
