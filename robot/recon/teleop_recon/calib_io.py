"""Read a teleop-recon-calib file (robot/recon/CALIBRATION.md, S0-calib's schema, version 1) into the build's rig.

The build reads the file as the specification describes it and does not import S0-calib's code, so the calibration
stays an input that can be swapped. What it reads, per camera: each stream's size, K, opencv8 distortion, pose (fixed
in base, or on a link), time (clock and offset) and depth bias, plus T_color_depth. A file with `pass` false is refused
unless the caller allows it (the manifest then says so), and so is a file fitted with another URDF.

Clocks: global_ts_us (Femto), system_ts_us (DaBai SDK), host_mono_ns, and capture_mono_ns (CameraHost's V4L2 start of
exposure: the wrist colour when CameraHost recorded it into a take rather than femto_record into a recording).
"""
import json
import hashlib
from dataclasses import dataclass, field
import numpy as np

from .geom import K_matrix, inv
from .urdf import MOTORS, REPO_URDF

# camerahost_sensed_ns is CALIBRATION.md v1's name for CameraHost's V4L2 capture time (camera.jlog VF field 4);
# capture_mono_ns is the earlier draft's name for the same clock.
CLOCKS = {"global_ts_us": "global", "system_ts_us": "system", "host_mono_ns": "host", "capture_mono_ns": "capture",
          "camerahost_sensed_ns": "capture"}


class CalibError(ValueError):
    pass


@dataclass
class Intr:
    K: np.ndarray
    dist: np.ndarray
    w: int
    h: int

    def __post_init__(self):
        self.K = K_matrix(self.K)
        self.dist = np.asarray(self.dist if self.dist is not None else np.zeros(8), float).ravel()

    def scaled(self, w, h):
        """The same camera at another image size (a scaled stream of the same sensor mode)."""
        sx, sy = w / self.w, h / self.h
        K = self.K.copy()
        K[0, 0] *= sx
        K[0, 2] = (K[0, 2] + 0.5) * sx - 0.5
        K[1, 1] *= sy
        K[1, 2] = (K[1, 2] + 0.5) * sy - 0.5
        return Intr(K=K, dist=self.dist, w=int(w), h=int(h))


@dataclass
class CamCal:
    id: str
    kind: str
    color: Intr
    T_color_depth: np.ndarray
    T_base_color: np.ndarray = None   # fixed cameras
    T_base_depth_: np.ndarray = None
    link: str = None                  # moving cameras
    T_link_color: np.ndarray = None
    T_link_depth_: np.ndarray = None
    depth: Intr = None
    depth_scale: float = 1.0
    depth_offset_m: float = 0.0
    t_color: float = 0.0
    t_depth: float = 0.0
    clock_color: str = "global"
    clock_depth: str = "global"
    serial: str = ""
    checks: dict = field(default_factory=dict)
    fit: dict = field(default_factory=dict)
    corrected_by: str = ""            # registration_key of the corrections already in these poses (used_dict's file)

    @property
    def fixed(self):
        return self.T_base_color is not None

    def T_color_base(self, T_base_link=None):
        return inv(self.T_base_color) if self.fixed else inv(T_base_link @ self.T_link_color)

    def T_depth_base(self, T_base_link=None):
        if self.fixed:
            if self.T_base_depth_ is not None:
                return inv(self.T_base_depth_)
            return inv(self.T_color_depth) @ inv(self.T_base_color)
        return inv(T_base_link @ self.T_link_depth)

    @property
    def T_link_depth(self):
        if self.fixed:
            return None
        return self.T_link_depth_ if self.T_link_depth_ is not None else self.T_link_color @ self.T_color_depth


@dataclass
class Rig:
    cameras: dict
    offsets_rad: np.ndarray          # (6,) slot order yaw, prox, dist, wrist, roll, gripper
    offsets_deg_by_motor: dict
    meta: dict
    skipped: list = field(default_factory=list)

    def wrist(self):
        w = [c for c in self.cameras.values() if not c.fixed]
        return w[0] if w else None

    def checks(self):
        return {cid: c.checks for cid, c in self.cameras.items()}


def _T(x, where):
    T = np.asarray(x, float)
    if T.shape != (4, 4) or not np.isfinite(T).all():
        raise CalibError(f"{where}: not a finite 4x4 matrix")
    R = T[:3, :3]
    if np.abs(R @ R.T - np.eye(3)).max() > 1e-4 or np.abs(T[3] - [0, 0, 0, 1]).max() > 1e-9:
        raise CalibError(f"{where}: not a rigid transform")
    return T


def _intr(s, where):
    d = s.get("distortion") or {}
    if d and d.get("model", "opencv8") != "opencv8":
        raise CalibError(f"{where}: distortion model {d.get('model')!r} (opencv8 only)")
    return Intr(K=s["K"], dist=d.get("coeffs"), w=int(s["width"]), h=int(s["height"]))


def _time(s, where):
    t = s.get("time") or {}
    clock = t.get("clock", "global_ts_us")
    if clock not in CLOCKS:
        raise CalibError(f"{where}: time clock {clock!r} unknown ({sorted(CLOCKS)})")
    return CLOCKS[clock], float(t.get("offset_s", 0.0))


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def rig_from_dict(C, urdf=REPO_URDF, allow_failed=False):
    if C.get("format") != "teleop-recon-calib":
        raise CalibError(f"not a teleop-recon-calib file (format {C.get('format')!r})")
    if int(C.get("version", 0)) != 1:
        raise CalibError(f"teleop-recon-calib version {C.get('version')} not supported (1)")
    if C.get("urdf_sha256") and urdf and C["urdf_sha256"] != sha256_file(urdf):
        raise CalibError(f"the calibration was fitted with another URDF (sha256 {C['urdf_sha256'][:12]}..., "
                         f"{urdf} is {sha256_file(urdf)[:12]}...)")
    if C.get("pass") is not True and not allow_failed:
        raise CalibError("the calibration's checks did not pass (pass is not true): no scan is built from it "
                         "(--allow-failed-calib overrides, and the manifest records it)")
    offs = {str(k): float(v) for k, v in C.get("joint_offsets_deg", {}).items()}
    unknown = set(offs) - {str(m) for m in MOTORS}
    if unknown:
        raise CalibError(f"joint_offsets_deg: unknown motor ids {sorted(unknown)}")
    off_rad = np.radians([offs.get(str(m), 0.0) for m in MOTORS])
    cams, skipped = {}, []
    for cid, c in C["cameras"].items():
        st = c.get("streams") or {}
        if "color" not in st:
            raise CalibError(f"camera {cid}: no colour stream")
        sc, sd = st["color"], st.get("depth")
        pose = sc.get("pose")
        if pose is None:
            skipped.append(cid)  # a robot calibration file: no pose for this camera, so it cannot take part
            continue
        clk_c, off_c = _time(sc, f"{cid}.color")
        cc = CamCal(id=cid, kind=c.get("kind", "femto"), color=_intr(sc, f"{cid}.color"),
                    T_color_depth=_T(c.get("T_color_depth", np.eye(4)), f"{cid}.T_color_depth"),
                    t_color=off_c, clock_color=clk_c, serial=str(c.get("serial", "")), checks=c.get("checks") or {},
                    fit=c.get("fit") or {}, corrected_by=str(c.get("corrected_by") or ""))
        if pose.get("frame") == "link":
            cc.link = pose["link"]
            cc.T_link_color = _T(pose["T_link_cam"], f"{cid}.color.pose")
        elif pose.get("frame") == "base":
            cc.T_base_color = _T(pose["T_base_cam"], f"{cid}.color.pose")
        else:
            raise CalibError(f"camera {cid}: pose frame {pose.get('frame')!r} (base or link)")
        if sd is not None:
            cc.depth = _intr(sd, f"{cid}.depth")
            b = sd.get("depth_bias") or {}
            cc.depth_scale, cc.depth_offset_m = float(b.get("s", 1.0)), float(b.get("a_m", 0.0))
            cc.clock_depth, cc.t_depth = _time(sd, f"{cid}.depth")
            dp = sd.get("pose")
            if dp is not None:
                if cc.fixed and dp.get("frame") == "base":
                    cc.T_base_depth_ = _T(dp["T_base_cam"], f"{cid}.depth.pose")
                elif not cc.fixed and dp.get("frame") == "link" and dp.get("link") == cc.link:
                    cc.T_link_depth_ = _T(dp["T_link_cam"], f"{cid}.depth.pose")
                else:
                    raise CalibError(f"camera {cid}: the depth pose's frame differs from the colour pose's")
        cams[cid] = cc
    if sum(not c.fixed for c in cams.values()) > 1:
        raise CalibError("more than one moving camera")
    meta = {k: C.get(k) for k in ("created_utc", "robot", "urdf_sha256", "source", "fit", "pass", "notes")}
    return Rig(cameras=cams, offsets_rad=off_rad, offsets_deg_by_motor=offs, meta=meta, skipped=skipped)


def load_rig(path, urdf=REPO_URDF, allow_failed=False):
    with open(path) as f:
        return rig_from_dict(json.load(f), urdf, allow_failed)


def registration_key(reg):
    """A digest of the corrections a scan's "registration" applies (its applied moves, nothing else)."""
    reg = dict(reg or {})
    pair = reg.pop("pair", None) or {}
    used = [pair.get("moves") if pair.get("applied") else None,
            {k: [r.get("stream", "depth"), r["T_correction"]] for k, r in reg.items() if r.get("applied")}]
    return hashlib.sha256(json.dumps(used, sort_keys=True).encode()).hexdigest()


def apply_registration(cameras, reg):
    """Move the fixed cameras (a rig's cameras, changed in place) by a scan's recorded corrections (its manifest's
    "registration"): first the pair's, a whole pose per camera, then each camera's own, of its depth stream alone or of
    the whole pose. A scan from before Build.pair() has no "pair" entry. Returns the ids whose colour pose moved.
    A camera from the scan's own calib-used.json has these very corrections in its pose already and stays."""
    key, reg = registration_key(reg), dict(reg or {})
    pair = reg.pop("pair", None) or {}
    moves = [(cid, dict(applied=pair.get("applied"), stream="pose", T_correction=M))
             for cid, M in (pair.get("moves") or {}).items()]
    moved = []
    for cid, r in moves + list(reg.items()):
        if not r.get("applied") or cid not in cameras or cameras[cid].corrected_by == key:
            continue
        C = np.asarray(r["T_correction"], float)
        cam = cameras[cid]
        if r.get("stream", "depth") == "depth":
            # the depth stream only: the colour pose is the one the arm fit's outline check validated
            cam.T_base_depth_ = C @ inv(cam.T_depth_base())
        else:
            cam.T_base_color = C @ cam.T_base_color
            if cam.T_base_depth_ is not None:
                cam.T_base_depth_ = C @ cam.T_base_depth_
            moved.append(cid)
    return moved


def _rigid(T):
    """T with the nearest exact rotation: a file's rounding adds up over the corrections' products, and the board check
    refuses a rotation more than 1e-4 off."""
    U, _, Vt = np.linalg.svd(T[:3, :3])
    T = np.array(T, float)
    T[:3, :3] = U @ Vt
    return T


def used_dict(path, rig, reg=None):
    """The calibration file at path with the fixed cameras' poses as they stand in rig, the build's corrections reg
    (its "registration") in them and named there, so that nothing applies them a second time."""
    with open(path) as f:
        C = json.load(f)
    for cid, cam in rig.cameras.items():
        if cam.fixed:
            st = C["cameras"][cid]["streams"]
            st["color"]["pose"]["T_base_cam"] = _rigid(cam.T_base_color).tolist()
            C["cameras"][cid]["corrected_by"] = registration_key(reg)
            if "depth" in st:
                st["depth"]["pose"] = {"frame": "base", "T_base_cam": _rigid(inv(cam.T_depth_base())).tolist()}
    return C


def stream_dict(intr, pose, clock, offset_s, depth_bias=None):
    """One stream in the file's form (for the tests and the twin adapter)."""
    s = {"width": intr.w, "height": intr.h, "K": [intr.K[0, 0], intr.K[1, 1], intr.K[0, 2], intr.K[1, 2]],
         "distortion": {"model": "opencv8", "coeffs": [float(x) for x in intr.dist]}, "pose": pose,
         "time": {"clock": clock, "offset_s": float(offset_s)}}
    if depth_bias is not None:
        s["depth_bias"] = {"s": float(depth_bias[0]), "a_m": float(depth_bias[1])}
    return s
