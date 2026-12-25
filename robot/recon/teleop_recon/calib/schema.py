"""The calibration JSON (format "teleop-recon-calib", version 1): build, validate, read and write.

robot/recon/CALIBRATION.md is the specification; this module is its one writer and reader. Plain Python (json, math):
no numpy needed to read or validate a file.
"""
import datetime
import hashlib
import json
import math
import os

FORMAT = "teleop-recon-calib"
VERSION = 1

KINDS = ("femto", "wrist")
STREAMS = ("color", "depth")
CLOCKS = ("global_ts_us", "system_ts_us", "host_mono_ns", "camerahost_sensed_ns")
SOURCES = ("femto-record", "camerahost")  # where a stream's frames come from (CALIBRATION.md, Stream)
FIT_METHODS = ("carried", "checked", "refit-warm", "refit-cold", "default")
DISTORTION_MODELS = ("opencv8",)  # k1 k2 p1 p2 k3 k4 k5 k6, OpenCV's rational model (cv2.projectPoints order)
MOTOR_IDS = ("1", "2", "3", "4", "5", "10")


class CalibError(ValueError):
    """A calibration file that does not follow CALIBRATION.md."""


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def utc_now():
    return datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def _mat(x):
    """A 4x4 nested list of floats from anything with tolist() or a nested sequence."""
    if hasattr(x, "tolist"):
        x = x.tolist()
    return [[float(v) for v in row] for row in x]


def _num(x):
    return None if x is None else float(x)


# ---------------------------------------------------------------------------------------------------- builders
def stream(width, height, K, distortion, pose, time_clock, time_offset_s, depth_bias=None, source=None,
           time_spread_s=None, time_method=None):
    """One camera stream. K = [fx, fy, cx, cy]; distortion = 8 opencv8 coefficients; pose = pose_base(...) or
    pose_link(...) or None (unknown); time: joint lookup time = frame time on `time_clock` (mapped to the monotonic clock)
    + time_offset_s. depth_bias (depth only): {"s", "a_m"} with metres' = s * metres + a_m."""
    out = {"width": int(width), "height": int(height), "K": [float(v) for v in K],
           "distortion": {"model": "opencv8", "coeffs": [float(v) for v in distortion]},
           "pose": pose, "time": {"clock": time_clock, "offset_s": float(time_offset_s)}}
    if time_spread_s is not None:
        out["time"]["spread_s"] = float(time_spread_s)
    if time_method:
        out["time"]["method"] = str(time_method)
    if source is not None:
        out["source"] = str(source)
    if depth_bias is not None:
        out["depth_bias"] = {"s": float(depth_bias["s"]), "a_m": float(depth_bias["a_m"])}
    return out


def pose_base(T_base_cam):
    return {"frame": "base", "T_base_cam": _mat(T_base_cam)}


def pose_link(link, T_link_cam):
    return {"frame": "link", "link": str(link), "T_link_cam": _mat(T_link_cam)}


def check(value, threshold, passed, unit, detail=None, compare="<="):
    """One check's result. value/threshold may be None when the check could not run (then passed is False)."""
    out = {"value": _num(value), "threshold": _num(threshold), "compare": compare, "unit": unit, "pass": bool(passed)}
    if detail:
        out["detail"] = detail
    return out


def camera(kind, serial, streams, T_color_depth, checks=None, fit=None):
    return {"kind": kind, "serial": serial, "streams": streams, "T_color_depth": _mat(T_color_depth),
            "checks": checks or {}, "fit": fit or {"method": "default"}}


def calibration(robot, urdf_sha256, joint_offsets_deg, cameras, source=None, fit=None, notes=None):
    doc = {"format": FORMAT, "version": VERSION, "created_utc": utc_now(), "robot": robot, "urdf_sha256": urdf_sha256,
           "joint_offsets_deg": {str(k): float(v) for k, v in joint_offsets_deg.items()},
           "cameras": cameras, "source": source or {}, "fit": fit or {}}
    if notes:
        doc["notes"] = notes
    doc["pass"] = overall_pass(doc)
    return doc


def femtos_apart(doc):
    """Whether `calibrate` found the two Femtos' tables apart (femto_pair.py). False does not mean that they agree."""
    return (doc.get("femto_pair") or {}).get("result") == "apart"


def overall_pass(doc):
    """True when every check of every camera passed (a file with no checks at all passes: a default) and the two Femtos
    were not found apart."""
    return not femtos_apart(doc) and all(c.get("pass", False) for cam in doc.get("cameras", {}).values() for c in cam.get("checks", {}).values())


# ---------------------------------------------------------------------------------------------------- validation
def _need(cond, msg):
    if not cond:
        raise CalibError(msg)


def _check_mat(m, where):
    _need(isinstance(m, list) and len(m) == 4 and all(isinstance(r, list) and len(r) == 4 for r in m),
          f"{where}: not a 4x4 matrix")
    _need(all(isinstance(v, (int, float)) and math.isfinite(v) for r in m for v in r), f"{where}: non-finite entry")
    _need(m[3] == [0, 0, 0, 1] or all(abs(a - b) < 1e-9 for a, b in zip(m[3], (0, 0, 0, 1))), f"{where}: last row not 0 0 0 1")
    R = [r[:3] for r in m[:3]]
    for i in range(3):
        for j in range(3):
            d = sum(R[k][i] * R[k][j] for k in range(3))
            _need(abs(d - (1.0 if i == j else 0.0)) < 1e-4, f"{where}: rotation not orthonormal")
    det = (R[0][0] * (R[1][1] * R[2][2] - R[1][2] * R[2][1]) - R[0][1] * (R[1][0] * R[2][2] - R[1][2] * R[2][0])
           + R[0][2] * (R[1][0] * R[2][1] - R[1][1] * R[2][0]))
    _need(det > 0, f"{where}: rotation is a reflection")


def validate(doc):
    """Raise CalibError unless doc follows CALIBRATION.md (version 1). Returns doc."""
    _need(isinstance(doc, dict), "not a JSON object")
    _need(doc.get("format") == FORMAT, f"format is {doc.get('format')!r}, not {FORMAT!r}")
    _need(doc.get("version") == VERSION, f"version {doc.get('version')!r} is not {VERSION}")
    for k in ("robot", "urdf_sha256", "joint_offsets_deg", "cameras", "pass"):
        _need(k in doc, f"missing {k!r}")
    jo = doc["joint_offsets_deg"]
    _need(isinstance(jo, dict) and all(isinstance(v, (int, float)) for v in jo.values()), "joint_offsets_deg: {id: deg}")
    _need(set(jo) <= set(MOTOR_IDS), f"joint_offsets_deg: unknown motor ids {sorted(set(jo) - set(MOTOR_IDS))}")
    _need(isinstance(doc["cameras"], dict), "cameras: an object keyed by camera id")
    for cid, cam in doc["cameras"].items():
        w = f"cameras.{cid}"
        _need(cam.get("kind") in KINDS, f"{w}.kind must be one of {KINDS}")
        _need(isinstance(cam.get("streams"), dict) and set(cam["streams"]) <= set(STREAMS) and "color" in cam["streams"],
              f"{w}.streams: color (and depth)")
        _check_mat(cam.get("T_color_depth"), f"{w}.T_color_depth")
        for sname, st in cam["streams"].items():
            ws = f"{w}.streams.{sname}"
            for k in ("width", "height", "K", "distortion", "pose", "time"):
                _need(k in st, f"{ws}: missing {k!r}")
            _need(len(st["K"]) == 4 and all(v > 0 for v in st["K"][:2]), f"{ws}.K: [fx, fy, cx, cy]")
            _need(st["distortion"].get("model") in DISTORTION_MODELS and len(st["distortion"].get("coeffs", [])) == 8,
                  f"{ws}.distortion: opencv8 with 8 coeffs")
            _need(st["time"].get("clock") in CLOCKS and isinstance(st["time"].get("offset_s"), (int, float)),
                  f"{ws}.time: clock in {CLOCKS} and offset_s")
            _need(st.get("source", "femto-record") in SOURCES, f"{ws}.source must be one of {SOURCES}")
            p = st["pose"]
            if p is not None:
                if p.get("frame") == "base":
                    _need(cam["kind"] == "femto", f"{ws}.pose: a base-frame pose belongs to a fixed (femto) camera")
                    _check_mat(p.get("T_base_cam"), f"{ws}.pose.T_base_cam")
                elif p.get("frame") == "link":
                    _need(isinstance(p.get("link"), str), f"{ws}.pose.link")
                    _check_mat(p.get("T_link_cam"), f"{ws}.pose.T_link_cam")
                else:
                    raise CalibError(f"{ws}.pose.frame must be base or link")
            if sname == "depth":
                b = st.get("depth_bias")
                _need(isinstance(b, dict) and "s" in b and "a_m" in b, f"{ws}.depth_bias: {{s, a_m}}")
        for name, c in cam.get("checks", {}).items():
            _need(isinstance(c.get("pass"), bool), f"{w}.checks.{name}.pass must be true or false")
        _need(cam.get("fit", {}).get("method") in FIT_METHODS, f"{w}.fit.method must be one of {FIT_METHODS}")
    _need(doc["pass"] == overall_pass(doc), "pass disagrees with the checks")
    return doc


# ---------------------------------------------------------------------------------------------------- I/O
def write(doc, path):
    """Validate, then write atomically (tmp + rename)."""
    doc["pass"] = overall_pass(doc)
    validate(doc)
    tmp = f"{path}.tmp"
    d = os.path.dirname(os.path.abspath(path))
    os.makedirs(d, exist_ok=True)
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(doc, f, indent=1)
        f.write("\n")
    os.replace(tmp, path)
    return path


def read(path):
    with open(path, encoding="utf-8") as f:
        return validate(json.load(f))


def offsets_rad_by_slot(doc):
    """Joint offsets in radians in the URDF joint order (yaw, proximal, distal, wrist, roll, gripper) from motor ids."""
    jo = doc["joint_offsets_deg"]
    return [math.radians(float(jo.get(m, 0.0))) for m in MOTOR_IDS]
