"""The Isaac renderer (docs/adr/0032 decisions 2 and 3): the scene's cameras, rendered beside the physics bridge, as live
feeds on ADR 0014's camera wire.

Run on the GPU machine with Isaac's Python, after the bridge (``just isaac-host`` does both):

    ~/isaacsim/venv/bin/python -m teleop_isaac.renderer --scene ../../core/Scenes/fr3-duo-bench.json --tap /tmp/teleop-isaac-tap.sock

A second, headless Kit process. It opens the bridge's converted robot USD with the importer's ``Physics`` variant set to
``none``, so it is visual only and nothing steps, and builds the scene file's surfaces and objects as visuals. The bridge
sends it a copy of every state and world message (``--tap``); each frame it poses the robot from the newest state (each
moving link's rest pose times its joint's motion, ``kinematics.local_motion``) and the objects from the newest world
message, renders, and hands each camera's colour image to an encoder thread, which sends it as JPEG to whoever
subscribed to that camera's port.

**Frame association.** An image read after posing frame k shows frame k - lag (the spike measured lag 2, stable in every
sample). At start-up the renderer measures the lag with a test cube moved to a new place every frame, and stamps each
frame's ``captureTicks`` with the sensed time of the state it shows: CLOCK_MONOTONIC nanoseconds, RobotHost's clock.
"""

from __future__ import annotations

import argparse
import fcntl
import gc
import hashlib
import json
import math
import re
import os
import signal
import socket
import sys
import threading
import time
import traceback
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from typing import Dict, List, Mapping, Optional, Sequence, Tuple

from . import appearance as appearance_module
from . import backdrops as backdrops_module
from . import depth_model as depth_model_module
from . import clutter as clutter_module
from . import environments as environments_module
from . import materials as materials_module
from . import camfeed, camwire, kinematics, wire
from . import profile as profile_module
from . import scene as scene_module
from . import views as views_module

APERTURE_MM = 20.955  # horizontal aperture; the focal length follows from the field of view
# A mount link's frame looks along +x with z up; a USD camera looks along its -z with +y up.
MOUNT_TO_CAMERA = ((0.0, 0.0, -1.0), (-1.0, 0.0, 0.0), (0.0, 1.0, 0.0))  # columns: the camera's x, y, z in the mount frame
LAG_CUBE = 0.06
SIGHT_STILL_M, SIGHT_MOUNTED_M = 0.5, 2.0  # how far a still camera (its jitter) and a camera on the arm may move from start-up
MASK_CHECK_FRAMES = 6  # recorded frames a mask check counts over (MaskCheck)


# --- what needs no Isaac (tests/test_renderer.py) ---------------------------------------------------------------------

class MotorMap:
    """From a state's per-motor values to the URDF's joint values: an arm joint's radians as they are, a hand's 0..1
    opening as each finger's travel (both fingers, the second mimicking the first)."""

    def __init__(self, p: profile_module.Profile):
        self.joints: Dict[int, Tuple[str, ...]] = {}
        self.scale: Dict[int, float] = {}
        for arm in p.arms:
            for j in arm.joints:
                self.joints[j.motor_id] = (j.name,)
                self.scale[j.motor_id] = 1.0
            if arm.gripper is not None:
                g = arm.gripper
                second = g.name[:-1] + "2" if g.name.endswith("1") else None
                self.joints[g.motor_id] = tuple(n for n in (g.name, second) if n)
                self.scale[g.motor_id] = g.finger_travel

    def values(self, motors: Sequence[Tuple[int, float]]) -> Dict[str, float]:
        out: Dict[str, float] = {}
        for m, v in motors:
            for name in self.joints.get(m, ()):
                out[name] = v * self.scale[m]
        return out


class SimMotorMap:
    """:class:`MotorMap` for a robot described by a sim sidecar (the JetRover's, ``servo.SimModel``): a joint's radians as
    they are; the gripper's 0..1 closing as each finger's travel (``SimModel.finger_value``: open past the CAD's pose at 0)."""

    def __init__(self, model):
        self.model = model
        self.joints: Dict[int, Tuple[str, ...]] = {}
        for mid, m in model.motors.items():
            self.joints[mid] = m.fingers if m.is_gripper else (m.joint,)

    def values(self, motors: Sequence[Tuple[int, float]]) -> Dict[str, float]:
        out: Dict[str, float] = {}
        for m, v in motors:
            gripper = m in self.model.motors and self.model.motors[m].is_gripper
            for name in self.joints.get(m, ()):
                out[name] = self.model.finger_value(m, v) if gripper else v
        return out


def estimate_lag(samples: Sequence[int]) -> Tuple[Optional[int], float]:
    """(the most common lag, the share of samples that agree), or (None, 0) without samples."""
    if not samples:
        return None, 0.0
    mode = max(set(samples), key=list(samples).count)
    return mode, list(samples).count(mode) / len(samples)


def intrinsics(width: int, height: int, hfov_deg: float) -> Dict[str, float]:
    """A pinhole with square pixels, its principal point at the centre and pixel centres at +0.5."""
    fx = width / (2 * math.tan(math.radians(hfov_deg) / 2))
    return {"fx": fx, "fy": fx, "cx": width / 2.0, "cy": height / 2.0}


def look_at(position: Sequence[float], target: Sequence[float], up=(0.0, 0.0, 1.0)) -> Tuple[float, float, float, float]:
    """The orientation (w, x, y, z) of a USD camera at ``position`` looking at ``target``."""
    f = [t - p for t, p in zip(target, position)]
    n = math.sqrt(sum(c * c for c in f))
    z = [-c / n for c in f]
    x = [up[1] * z[2] - up[2] * z[1], up[2] * z[0] - up[0] * z[2], up[0] * z[1] - up[1] * z[0]]
    n = math.sqrt(sum(c * c for c in x))
    x = [c / n for c in x]
    y = [z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]]
    return matrix_to_quat(((x[0], y[0], z[0]), (x[1], y[1], z[1]), (x[2], y[2], z[2])))


def matrix_to_quat(m) -> Tuple[float, float, float, float]:
    t = m[0][0] + m[1][1] + m[2][2]
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        q = (0.25 * s, (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s)
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2
        q = ((m[2][1] - m[1][2]) / s, 0.25 * s, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s)
    elif m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2
        q = ((m[0][2] - m[2][0]) / s, (m[0][1] + m[1][0]) / s, 0.25 * s, (m[1][2] + m[2][1]) / s)
    else:
        s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2
        q = ((m[1][0] - m[0][1]) / s, (m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, 0.25 * s)
    n = math.sqrt(sum(c * c for c in q))
    return tuple(c / n for c in q)


def mount_camera_orientation() -> Tuple[float, float, float, float]:
    return matrix_to_quat(MOUNT_TO_CAMERA)


def mounted_camera_local(c: Mapping) -> Tuple[Tuple[float, float, float], Tuple[float, float, float, float]]:
    """A camera on a link (``mount``): its position and USD orientation (w, x, y, z) in that link's frame. With
    ``mountLookAt`` (and ``mountPosition``, ``mountUp``, all in the link's frame) it looks from its position at that point,
    as a wrist camera does (docs/adr/0032 amendment 3); without, it sits at the link's origin looking along the link's +x
    with +z up, as the URDF's ``head_camera_mounting_point`` means."""
    if "mountLookAt" in c:
        position = tuple(float(v) for v in c.get("mountPosition", (0.0, 0.0, 0.0)))
        return position, look_at(position, c["mountLookAt"], tuple(c.get("mountUp", (0.0, 0.0, 1.0))))
    return (0.0, 0.0, 0.0), mount_camera_orientation()


def q_conj(q: Sequence[float]) -> Tuple[float, float, float, float]:
    return (q[0], -q[1], -q[2], -q[3])


def compose(parent: Tuple[Sequence[float], Sequence[float]], local: Tuple[Sequence[float], Sequence[float]]):
    """``local`` (a pose in ``parent``'s frame) in the frame ``parent`` is given in."""
    d = kinematics.q_rotate(parent[1], local[0])
    return tuple(a + b for a, b in zip(parent[0], d)), kinematics.q_mul(parent[1], local[1])


def relative_pose(parent: Tuple[Sequence[float], Sequence[float]], child: Tuple[Sequence[float], Sequence[float]]):
    """``child``'s pose (position, w-x-y-z quaternion) in ``parent``'s frame, both given in the same frame."""
    pi = q_conj(parent[1])
    d = [c - p for c, p in zip(child[0], parent[0])]
    return kinematics.q_rotate(pi, d), kinematics.q_mul(pi, child[1])


def screen_corners(center: Sequence[float], size: Sequence[float], normal: Sequence[float]):
    """A vertical backdrop screen's four corners: centred at ``center``, ``size`` = (width, height), facing the horizontal
    ``normal`` (x, y). Corner order goes with texture coordinates (0,0), (1,0), (1,1), (0,1), so the image reads left to
    right, unmirrored, from the side the normal faces."""
    (cx, cy, cz), (w, h) = center, size
    n = math.hypot(normal[0], normal[1])
    ax, ay = -normal[1] / n, normal[0] / n  # left to right, seen from the side the normal faces
    b, t = cz - h / 2, cz + h / 2
    return [(cx - ax * w / 2, cy - ay * w / 2, b), (cx + ax * w / 2, cy + ay * w / 2, b),
            (cx + ax * w / 2, cy + ay * w / 2, t), (cx - ax * w / 2, cy - ay * w / 2, t)]


def backdrop_quads(scene) -> List[Tuple[str, str, List[Tuple[float, float, float]]]]:
    """The scene file's backdrop surfaces (docs/adr/0032 decision 4, amendment 3): (id, mask class, corners) for every mat
    lying on a surface (``mats``: on a surface's top, raised by ``lift``, within ``region`` [x0, x1, y0, y1] when given) and
    every screen (``screens``). Each gets its own random image at every backdrop change. A mat on the work table is the
    ``mat`` mask class, one on another surface that surface's class; a screen is ``screen``."""
    spec = scene.extra.get("backdrops") or {}
    out, ids = [], set()
    surfaces = {x.id: x for x in scene.surfaces}
    for m in spec.get("mats") or []:
        s = surfaces.get(m.get("on", ""))
        if s is None:
            raise ValueError(f"backdrop mat {m.get('id')!r} lies on {m.get('on')!r}, which is not a surface of the scene")
        x0, x1 = s.center[0] - s.size[0] / 2, s.center[0] + s.size[0] / 2
        y0, y1 = s.center[1] - s.size[1] / 2, s.center[1] + s.size[1] / 2
        if "region" in m:
            r = m["region"]
            x0, x1, y0, y1 = max(x0, r[0]), min(x1, r[1]), max(y0, r[2]), min(y1, r[3])
        top = s.top + float(m.get("lift", 0.0005))
        out.append((m["id"], "mat" if s.id == "table" else s.id, [(x0, y0, top), (x1, y0, top), (x1, y1, top), (x0, y1, top)]))
    for sc in spec.get("screens") or []:
        out.append((sc["id"], "screen", screen_corners(sc["center"], sc["size"], sc.get("normal", (-1.0, 0.0)))))
    for qid, _, _ in out:
        if qid in ids:
            raise ValueError(f"two backdrop surfaces are called {qid!r}")
        ids.add(qid)
    return out


def environment_spec(scene) -> Optional[Dict]:
    """The scene file's room around the table (docs/adr/0037 decision 2), checked, or None when it has none: an HDRI on the
    dome light ``dome``, its brightness set so the room's mean radiance is ``meanRadiance`` whatever the photo's exposure,
    turned about the vertical by a seeded draw from ``yawDeg``, after ``rotateXYZDeg``. ``hideSurfaces`` are surfaces the
    cameras do not see (the room's own floor shows instead), though they still collide in the bridge."""
    spec = scene.extra.get("environment")
    if spec is None:
        return None
    if spec.get("kind") != "hdri":
        raise ValueError(f"environment kind {spec.get('kind')!r}: only 'hdri'")
    domes = [light["id"] for light in scene.extra.get("lights") or [] if light.get("kind") == "dome"]
    dome = spec.get("dome", "dome")
    if dome not in domes:
        raise ValueError(f"environment dome {dome!r} is not a dome light of the scene ({domes})")
    radiance = float(spec.get("meanRadiance", 0))
    if not radiance > 0:
        raise ValueError("environment meanRadiance must be positive")
    yaw = [float(v) for v in spec.get("yawDeg", [0.0, 360.0])]
    if len(yaw) != 2 or yaw[0] > yaw[1]:
        raise ValueError("environment yawDeg is [low, high]")
    rot = [float(v) for v in spec.get("rotateXYZDeg", [0.0, 0.0, 0.0])]
    if len(rot) != 3:
        raise ValueError("environment rotateXYZDeg has three angles")
    surfaces = {x.id for x in scene.surfaces}
    hide = list(spec.get("hideSurfaces") or [])
    for sid in hide:
        if sid not in surfaces:
            raise ValueError(f"environment hides {sid!r}, which is not a surface of the scene")
    if spec.get("change", "per-session") != "per-session":
        raise ValueError("environment change: only 'per-session'")
    target = spec.get("targetBrightness")
    if target is not None and not 0 < float(target) < 255:
        raise ValueError("environment targetBrightness is between 0 and 255")
    return {"dome": dome, "manifest": str(spec.get("manifest", "")), "meanRadiance": radiance, "yawDeg": yaw,
            "rotateXYZDeg": rot, "hideSurfaces": hide, "targetBrightness": None if target is None else float(target)}


METER_STEPS = 3          # at most this many exposure corrections after a room change
METER_TOLERANCE = 6.0    # close enough to the target brightness (0-255)
METER_RANGE = (0.25, 4.0)  # the metered intensity stays within this factor of the luminance-normalised one
METER_GAMMA = 2.2        # an image's brightness goes roughly with radiance to the 1/2.2: the correction undoes that


CAMERA_GAIN_RANGE = (0.25, 4.0)  # a camera's own exposure gain, in linear light
APPEARANCE_WAIT_S = 30.0  # a session's preamble waits at most this long for a change under way (an appearance section only)
KEEP_LOOK_FILE = ".keep-look"  # beside the control file: the next session keeps this one's look (counterfactual replays)
KEEP_LOOK_MAX = 16  # at most this many sessions in a row keep a look: a file left behind cannot freeze a whole batch


def keep_look(control_path: str, kept_in_a_row: int, max_kept: int = KEEP_LOOK_MAX) -> bool:
    """Whether the change after a closed session is skipped, so the next session keeps its room, materials, clutter and look
    (docs/adr/0038 "A, appearance": a counterfactual replay should differ from its source take only by its edit). It is,
    while :data:`KEEP_LOOK_FILE` exists beside RobotHost's control file, for at most ``max_kept`` sessions in a row. The
    replay's records then repeat its source's change number, so a reader can tell the group shares one look."""
    if not control_path:
        return False
    return os.path.exists(os.path.join(os.path.dirname(os.path.abspath(control_path)), KEEP_LOOK_FILE)) and kept_in_a_row < max_kept


def control_names_a_session(control_path: str) -> bool:
    """Whether RobotHost's control file names a session (it writes the file when it opens one and removes it when it closes
    it): one is open or opening, though the renderer's writer may not have seen it yet. Unreadable counts as yes."""
    if not control_path:
        return False
    try:
        with open(control_path, "r") as f:
            return bool(f.read().strip())
    except FileNotFoundError:
        return False
    except OSError:
        return True


class LookGroup:
    """Which closed session brings the next change, so that a replay group (a source take and its replays) shares one change
    and every group gets its own (docs/adr/0038 V, "A new view for every source take").

    - :meth:`closed`, after each session's trailer: ``"keep"`` while :func:`keep_look` holds (a replay is to follow), else
      ``"change"`` (``"forced"`` once :data:`KEEP_LOOK_MAX` sessions in a row kept one look).
    - :meth:`released`, polled by the render loop between sessions: True, once, when a session closed under ``"keep"`` and
      the keep file has gone since, with no session open or opening. That is a group whose replays ended before the last one
      recorded (a replay refused, or failed before it started): the keep file goes when the replays end, but no session
      closes after that, so before this the next source take opened with the group's look and views (the views pilot of
      2026-11-25: 1-3 viewpoints a twin over a whole set). When the last replay does record, the file goes while it records,
      and its own close brings the change, as before.

    Thread-safe: the writer thread opens and closes sessions, the render loop asks :meth:`released`. ``then`` runs under the
    lock, so a session that opens meanwhile finds the change pending (and its preamble waits for it)."""

    def __init__(self, control_path: str, max_kept: int = KEEP_LOOK_MAX):
        self.control_path = control_path
        self.max_kept = max_kept
        self.kept_in_a_row = 0  # sessions in a row that kept the look before them
        self.open = False  # a session is open in the writer: from its preamble to its close
        self._lock = threading.Lock()

    def opened(self) -> None:
        with self._lock:
            self.open = True

    def closed(self, then=None) -> str:
        with self._lock:
            self.open = False
            if keep_look(self.control_path, self.kept_in_a_row, self.max_kept):
                self.kept_in_a_row += 1
                return "keep"
            forced = self.kept_in_a_row >= self.max_kept
            self.kept_in_a_row = 0
            if then is not None:
                then()
            return "forced" if forced else "change"

    def released(self, then=None) -> bool:
        if not self.kept_in_a_row or not self._lock.acquire(blocking=False):  # cheap every frame; never waits on the writer
            return False
        try:
            keep_file = keep_look(self.control_path, 0, 1)  # the file is there (whatever the count)
            if self.open or not self.kept_in_a_row or keep_file or control_names_a_session(self.control_path):
                return False
            self.kept_in_a_row = 0
            if then is not None:
                then()
            return True
        finally:
            self._lock.release()


def camera_gain(brightness: float, target: float) -> float:
    """A camera's own exposure gain (linear light) that brings its mean brightness from ``brightness`` toward ``target``,
    within :data:`CAMERA_GAIN_RANGE`: its auto-exposure, locked for the session."""
    g = (target / max(brightness, 1.0)) ** METER_GAMMA
    return min(CAMERA_GAIN_RANGE[1], max(CAMERA_GAIN_RANGE[0], g))


def exposure_lut(gain: float):
    """The 256-entry table that applies ``gain`` to an 8-bit sRGB image in linear light (clipping at white), or None for a
    gain of 1."""
    import numpy as np

    if abs(gain - 1.0) < 1e-6:
        return None
    x = np.arange(256, dtype=np.float64) / 255.0
    lin = np.where(x <= 0.04045, x / 12.92, ((x + 0.055) / 1.055) ** 2.4) * gain
    lin = np.clip(lin, 0.0, 1.0)
    out = np.where(lin <= 0.0031308, lin * 12.92, 1.055 * lin ** (1 / 2.4) - 0.055)
    return np.clip(np.round(out * 255.0), 0, 255).astype(np.uint8)


def metered_intensity(intensity: float, base: float, brightness: float, target: float) -> float:
    """The dome intensity that should bring the metering camera's mean brightness from ``brightness`` to ``target``, as a
    camera's auto-exposure would, kept within :data:`METER_RANGE` of ``base`` (the luminance-normalised intensity)."""
    factor = (target / max(brightness, 1.0)) ** METER_GAMMA
    lo, hi = base * METER_RANGE[0], base * METER_RANGE[1]
    return min(hi, max(lo, intensity * factor))


LOOK_ID = re.compile(r"^[a-z0-9][a-z0-9-]{0,39}$")  # it goes into LK records: no ':', ';' or '|'
LOOK_FIELDS = ("texture", "desaturation", "tint", "roughness", "roughnessTexture", "weight")


def _unit(v, what: str) -> float:
    if not (isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) and 0 <= v <= 1):
        raise ValueError(f"{what} is a number from 0 to 1")
    return float(v)


def _look(lid, d) -> Dict:
    if not isinstance(lid, str) or not LOOK_ID.match(lid):
        raise ValueError(f"materials looks: {lid!r}: lowercase letters, digits and '-'")
    if lid in materials_module.TEXTURES:
        raise ValueError(f"materials looks: {lid!r} is a texture's id; a look needs a name of its own")
    if not isinstance(d, dict):
        raise ValueError(f"materials looks: {lid!r} is not an object")
    unknown = sorted(set(d) - set(LOOK_FIELDS))
    if unknown:
        raise ValueError(f"materials looks: {lid!r} has no field {', '.join(unknown)}")
    tid = d.get("texture")
    if tid not in materials_module.TEXTURES:
        raise ValueError(f"materials looks: {lid!r} wears {tid!r}, which is not one of the textures")
    weight = d.get("weight", 1.0)
    if not (isinstance(weight, (int, float)) and not isinstance(weight, bool) and math.isfinite(weight) and weight > 0):
        raise ValueError(f"materials looks: {lid!r} weight must be a positive number")
    tint = d.get("tint", [1.0, 1.0, 1.0])
    if not (isinstance(tint, list) and len(tint) == 3):
        raise ValueError(f"materials looks: {lid!r} tint is [r, g, b], each 0 to 1")
    rough = d.get("roughness")
    rough = None if rough is None else _unit(rough, f"materials looks: {lid!r} roughness")
    return {"texture": tid, "desaturation": _unit(d.get("desaturation", 0.0), f"materials looks: {lid!r} desaturation"),
            "tint": [_unit(v, f"materials looks: {lid!r} tint") for v in tint], "roughness": rough,
            # How much of the texture's own roughness shows: all of it unless the look sets a roughness, then none unless
            # it says how much (OmniPBR's reflectionroughness_texture_influence).
            "roughnessTexture": _unit(d.get("roughnessTexture", 1.0 if rough is None else 0.0),
                                      f"materials looks: {lid!r} roughnessTexture"),
            "weight": float(weight)}


def materials_spec(scene) -> Optional[Dict]:
    """The scene file's materials (docs/adr/0037 amendment 5 and "Surfaces and flat clutter"), checked, or None:
    - which texture classes each simple shape may wear (``box``, ``cylinder``);
    - ``looks``: each a ``texture`` with its ``desaturation``, ``tint``, an optional ``roughness`` (OmniPBR's constant, with
      ``roughnessTexture`` the share of the texture's own) and a ``weight`` in the draw;
    - what each surface wears (``surfaces``): a list of looks, drawn per change by their weights, or one texture id (the
      first form, still read: it wears the section's ``surfaceDesaturation`` and ``surfaceTint``, as a look named after it);
    - ``objects``: looks for simple shapes by name, as for a surface, instead of their class's textures;
    - ``tileScale``, a texture's repeats per its real size (the renderer's projection, measured on the twin).
    ``surfaces`` and ``objects`` come back as lists of look ids, and ``looks`` holds every look they name."""
    spec = scene.extra.get("materials")
    if spec is None:
        return None
    classes = {"box": list(spec.get("box") or []), "cylinder": list(spec.get("cylinder") or [])}
    for shape, cs in classes.items():
        if not all(c in ("wood", "metal") for c in cs):
            raise ValueError(f"materials {shape}: classes are wood and metal, not {cs}")
    tile = float(spec.get("tileScale", 1.0))
    if not tile > 0:
        raise ValueError("materials tileScale must be positive")
    desat = float(spec.get("surfaceDesaturation", 0.0))
    if not 0 <= desat <= 1:
        raise ValueError("materials surfaceDesaturation is 0 to 1")
    tint = [float(v) for v in spec.get("surfaceTint", [1.0, 1.0, 1.0])]
    if len(tint) != 3 or not all(0 <= v <= 1 for v in tint):
        raise ValueError("materials surfaceTint is [r, g, b], each 0 to 1")
    declared = spec.get("looks") or {}
    if not isinstance(declared, dict):
        raise ValueError("materials looks: an object of looks by name")
    looks = {lid: _look(lid, d) for lid, d in declared.items()}

    def choice(where: str, value) -> List[str]:
        if isinstance(value, str):
            if value not in materials_module.TEXTURES:
                raise ValueError(f"materials {where}: {value!r} is not one of the textures")
            looks.setdefault(value, {"texture": value, "desaturation": desat, "tint": tint, "roughness": None,
                                     "roughnessTexture": 1.0, "weight": 1.0})
            return [value]
        if not isinstance(value, list) or not value:
            raise ValueError(f"materials {where}: an empty list; it names a texture or at least one look")
        for lid in value:
            if not isinstance(lid, str) or lid not in declared:
                raise ValueError(f"materials {where}: {lid!r} is not one of the looks")
        if len(set(value)) != len(value):
            raise ValueError(f"materials {where}: a look named twice")
        return list(value)

    known = {x.id for x in scene.surfaces}
    surfaces = {}
    for sid, value in dict(spec.get("surfaces") or {}).items():
        if sid not in known:
            raise ValueError(f"materials surfaces: {sid!r} is not a surface of the scene")
        surfaces[sid] = choice(f"surfaces {sid}", value)
    shapes = {o.name: o.shape for o in scene.objects}
    objects = {}
    for name, value in dict(spec.get("objects") or {}).items():
        if name not in shapes:
            raise ValueError(f"materials objects: {name!r} is not an object of the scene")
        if shapes[name] not in ("box", "cylinder", "sphere"):
            raise ValueError(f"materials objects: {name!r} is a {shapes[name]}, which keeps its own look")
        if name in known:
            raise ValueError(f"materials objects: {name!r} is also a surface's id")
        objects[name] = choice(f"objects {name}", value)
    return {"manifest": str(spec.get("manifest", "")), "classes": classes, "surfaces": surfaces, "objects": objects,
            "looks": looks, "tileScale": tile, "surfaceDesaturation": desat, "surfaceTint": tint}


# Each OmniPBR map input, the stem of the manifest file that feeds it, and whether it is data (not colour).
MAP_INPUTS = (("diffuse_texture", "diffuse", False), ("reflectionroughness_texture", "roughness", True),
              ("normalmap_texture", "normal", True))


def texture_maps(tex: Mapping) -> List[Tuple[str, str, bool]]:
    """What texture ``tex`` (its manifest entry) feeds each OmniPBR map input: (input, file name or "" when it has none,
    raw). A file is found by its stem among the entry's ``files``, so ``diffuse.jpg`` (Poly Haven's) and ``diffuse.png``
    (one made here) both serve."""
    names = sorted(tex.get("files") or {})
    out = []
    for inp, stem, raw in MAP_INPUTS:
        hit = [n for n in names if os.path.splitext(n)[0] == stem]
        out.append((inp, hit[0] if hit else "", raw))
    return out


def tiling(texture_size_m: float, tile_scale: float = 1.0) -> float:
    """OmniPBR's ``texture_scale`` for texture coordinates in metres: repeats a metre, so a texture whose tile is
    ``texture_size_m`` across shows at its real size (``tile_scale`` 1), whatever the size of what wears it.

    ``texture_scale`` multiplies the coordinates (MDL's ``base::transform_coordinate``), and every textured scene shape's
    coordinates are metres: a box's and a surface's from :func:`box_mesh`, a cylinder's and a sphere's from OmniPBR's projection
    in object space, which is metres for a shape built at its size. Until 2026-11-23 a box was a unit cube projected in object
    space, and a cylinder's tiling was multiplied by its size: docs/adr/0038 "A, appearance"."""
    return float(tile_scale) / float(texture_size_m)


# Each face of a box, by the axis it faces and its sign: (axis a, then two in-plane axes b and c with b x c = a).
_BOX_AXES = ((0, 1, 2), (1, 2, 0), (2, 0, 1))


def box_mesh(size: Sequence[float]):
    """A unit cube (each corner at +-0.5) as a mesh, to replace a box the scene builds as a unit cube scaled by its prim, and
    its texture coordinates in metres at the box's real ``size`` (x, y, z): (points, face vertex counts, indices, normals, st).

    Why: OmniPBR's projection in object space uses the shape's own coordinates, and a unit cube's run +-0.5 whatever the
    box's size, so every face showed as many tiles along a 1.8 cm side as along a 30 cm one (the table's 1 cm cutting-mat
    grid measured 1.6 cm along its 1.6 m and about 0.5 cm along its 0.47 m, docs/adr/0038 "A, appearance").

    Each face has its own four points (so its own normal and coordinates), counter-clockwise seen from outside. Its u runs
    along its longer side and its v along the other, turned rather than mirrored, so a texture reads the right way round on
    every face and a plank's grain runs along its length."""
    points, normals, st = [], [], []
    for a, b, c in _BOX_AXES:
        for s in (1.0, -1.0):
            corners = ((-1, -1), (1, -1), (1, 1), (-1, 1)) if s > 0 else ((-1, -1), (-1, 1), (1, 1), (1, -1))
            longer_b = size[b] >= size[c]
            for cb, cc in corners:
                p = [0.0, 0.0, 0.0]
                p[a], p[b], p[c] = 0.5 * s, 0.5 * cb, 0.5 * cc
                points.append(tuple(p))
                n = [0.0, 0.0, 0.0]
                n[a] = s
                normals.append(tuple(n))
                rb, rc = p[b] * size[b], p[c] * size[c]  # metres from the face's centre along b and c
                # (u, v) with u x v along the outward normal: on a +a face (b, c) or (c, -b); on a -a face (b, -c) or (c, b).
                if longer_b:
                    st.append((rb, rc) if s > 0 else (rb, -rc))
                else:
                    st.append((rc, -rb) if s > 0 else (rc, rb))
    return points, [4] * 6, list(range(24)), normals, st


def metric_box(stage, path: str, size: Sequence[float]):
    """The unit cube at ``path`` (a box or a surface: a UsdGeom.Cube of size 1 scaled by its prim) turned, in place, into the
    same unit cube as a mesh with texture coordinates in metres at its real ``size`` (:func:`box_mesh`), authored where the
    stage's edit target is (the renderer's session layer). The prim keeps its path, transform (its scale included), mask
    label, visibility and material binding, so its geometry, depth and masks are what they were. Returns its st primvar."""
    from pxr import Gf, Sdf, UsdGeom

    prim = stage.GetPrimAtPath(path)
    prim.SetTypeName("Mesh")
    m = UsdGeom.Mesh(prim)
    points, counts, indices, normals, st = box_mesh(size)
    m.CreatePointsAttr([Gf.Vec3f(*v) for v in points])
    m.CreateFaceVertexCountsAttr(counts)
    m.CreateFaceVertexIndicesAttr(indices)
    m.CreateNormalsAttr([Gf.Vec3f(*v) for v in normals])
    m.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    m.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    m.CreateExtentAttr([Gf.Vec3f(-0.5, -0.5, -0.5), Gf.Vec3f(0.5, 0.5, 0.5)])
    pv = UsdGeom.PrimvarsAPI(m).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
    pv.Set([Gf.Vec2f(*v) for v in st])
    return pv


def settled(trace: Sequence[float], at_least: int, still: int = 3, tolerance: float = 0.25) -> bool:
    """Whether a room change has shown: at least ``at_least`` frames rendered, and the camera's mean brightness (0-255) has
    moved less than ``tolerance`` over each of the last ``still`` frames."""
    if len(trace) < max(at_least, still + 1):
        return False
    tail = trace[-(still + 1):]
    return all(abs(b - a) < tolerance for a, b in zip(tail, tail[1:]))


# The masks' stable ids (docs/adr/0032 decision 5): the same in every session, recorded in each as ``ID`` records. A
# scene object ``n`` is ``OBJECT_BASE + n``. 0 is anything unlabelled, and the background. ``clutter`` is every piece of
# the flat clutter the renderer alone draws on the table (docs/adr/0037, "Surfaces and flat clutter").
MASK_IDS = {"left_arm": 1, "left_hand": 2, "right_arm": 3, "right_hand": 4, "head": 5, "mount": 6, "arm": 7, "hand": 8,
            "table": 10, "bench": 11, "floor": 12, "mat": 13, "screen": 14, "clutter": 15}

# The JetRover's links (docs/adr/0034, robot/jetrover/urdf/jetrover.urdf): one arm, so its parts have no side.
JETROVER_ARM_LINKS = ("turntable", "proximal_link", "distal_link", "wrist_link")
JETROVER_HAND_LINKS = ("gripper_link", "left_finger", "right_finger")
OBJECT_BASE = 100


def mask_class(prim_name: str) -> Optional[str]:
    """The mask class of a robot prim: a link's ``<link>_visual`` by its side and part, the head's own meshes; None for the
    rest (the labels go on prims that never nest, or they come out joined)."""
    if prim_name.startswith("franka_head"):
        return "head"
    # The JetRover's boxes (robot/jetrover/urdf/jetrover.urdf): Isaac's importer names each after its collision body,
    # "turntable.0" as "tn__turntable0_<tag>", so the link's part is the name's letters.
    jet = re.match(r"tn__([A-Za-z]+)\d+_", prim_name)
    if jet:
        return {"turntable": "arm", "proximal": "arm", "distal": "arm", "wrist": "arm", "gripper": "hand", "Body": "mount"}.get(jet.group(1))
    if not prim_name.endswith("_visual"):
        return None
    link = prim_name[:-len("_visual")]
    # The JetRover's CAD meshes (docs/adr/0034 amendment 6): one visual per link and colour, "<link>_<k>_visual".
    jet_link = re.sub(r"_\d+$", "", link)
    if jet_link in JETROVER_ARM_LINKS or jet_link in JETROVER_HAND_LINKS:
        link = jet_link
    if link in JETROVER_ARM_LINKS:
        return "arm"
    if link in JETROVER_HAND_LINKS:
        return "hand"
    side = "left" if link.startswith("left_") else "right" if link.startswith("right_") else None
    if side is None:
        return "head" if link.startswith("head") else "mount"
    part = "hand" if ("hand" in link or "finger" in link) else "arm"
    return f"{side}_{part}"


def mask_table(object_ids: Sequence[int]) -> Dict[str, int]:
    table = dict(MASK_IDS)
    for i in object_ids:
        table[f"object_{i}"] = OBJECT_BASE + i
    return table


def mask_label_id(labels, table: Mapping[str, int]) -> int:
    """The stable id of one ``idToLabels`` entry (``{"class": "object_37"}`` or the bare label), 0 when the table names none.

    Isaac joins the labels of a prim and of its ancestors with commas ("object_37,object_37", "object_37, mug"), so a label
    that is not a key is read part by part: the one stable id its parts name, else the one object id among them (a prim of
    an object that also carries a label of its own), else 0 (docs/adr/0038 "A, masks")."""
    label = labels.get("class") if isinstance(labels, dict) else labels
    if isinstance(label, (list, tuple, set)):
        label = ",".join(str(x) for x in label)
    if not isinstance(label, str) or not label:
        return 0
    if label in table:
        return table[label]
    ids = {table[part.strip()] for part in label.split(",") if part.strip() in table}
    if len(ids) == 1:
        return ids.pop()
    objects = [i for i in ids if i >= OBJECT_BASE]
    return objects[0] if len(objects) == 1 else 0


MASK_LUT_MAX = 1 << 16  # annotator ids up to this go through one table lookup; larger ones (never seen) label by label


def stable_mask(seg, id_to_labels: Mapping, table: Mapping[str, int]):
    """A frame's segmentation (the annotator's ids, which change between frames) as stable ids, uint16.

    One table lookup over the frame (docs/adr/0038 "A, appearance", item 28): the annotator's ids are small integers, so a
    table indexed by them maps every pixel at once, about 0.2 ms a 640x360 camera. Comparing the frame with each label in
    turn cost 2.3-3.7 ms a camera (8-32 labels, measured on the GPU machine's CPU), on the render thread, for every camera
    that records masks. An id the table does not name is 0, as before."""
    import numpy as np

    lut_keys, lut_vals = [], []
    for k, v in (id_to_labels or {}).items():
        stable = mask_label_id(v, table)
        if stable:
            lut_keys.append(int(k))
            lut_vals.append(stable)
    if not lut_keys:
        return np.zeros(seg.shape, np.uint16)
    top = max(lut_keys)
    if 0 <= min(lut_keys) and top < MASK_LUT_MAX:
        lut = np.zeros(top + 2, np.uint16)  # its last entry, 0, takes every id above the largest named one (and below 0)
        lut[lut_keys] = lut_vals
        seg = np.asarray(seg)
        return np.take(lut, np.clip(seg, -1, top + 1) if seg.dtype.kind == "i" else np.minimum(seg, top + 1))  # 2x lut[...]
    out = np.zeros(seg.shape, np.uint16)
    for k, v in zip(lut_keys, lut_vals):
        out[seg == k] = v
    return out


BACKGROUND_LABELS = ("BACKGROUND",)  # Isaac's id 0: nothing drawn there (the dome); its 1 is UNLABELLED: drawn, no label


def unlabelled_px(seg, id_to_labels: Mapping, table: Mapping[str, int]) -> int:
    """How many pixels of a frame's segmentation were drawn with no stable id: Isaac's UNLABELLED, or a label the table does
    not name. A drawn object whose label Isaac lost lands here (docs/adr/0038 "A, masks"); so does any robot part with no
    mask class. One table lookup, as :func:`stable_mask`."""
    import numpy as np

    seg = np.asarray(seg)
    named = set()
    for k, v in (id_to_labels or {}).items():
        label = v.get("class") if isinstance(v, dict) else v
        if mask_label_id(v, table) or label in BACKGROUND_LABELS:
            named.add(int(k))
    if seg.size == 0:
        return 0
    top = int(seg.max())
    if top >= MASK_LUT_MAX or (seg.dtype.kind == "i" and int(seg.min()) < 0):
        return int(seg.size - np.isin(seg, list(named)).sum())
    lut = np.ones(top + 1, bool)
    lut[[k for k in named if 0 <= k <= top]] = False
    return int(np.count_nonzero(lut[seg]))


def object_label_paths(stage, root_path: str) -> List[str]:
    """The prims of one scene object that carry its mask label: every shape it draws (each ``UsdGeom.Gprim`` below
    ``root_path``: a box, cylinder or sphere, a box turned into a mesh, each mesh of a scanned asset), or an instanced
    asset's instance where its shapes cannot be edited; the object's prim itself when it draws nothing yet.

    Why the shapes and not the object's Xform, which they inherit it from (docs/adr/0038 "A, masks"): on the twins
    (2026-11-23/24) a label inherited from an ancestor was lost whenever the shapes went back into the renderer's scene (the
    object's visibility toggled, unparked), for whole takes. A shape's own label is resolved with the shape."""
    from pxr import Usd, UsdGeom

    root = stage.GetPrimAtPath(root_path)
    out: List[str] = []
    for prim in Usd.PrimRange(root, Usd.TraverseInstanceProxies()):
        if not prim.IsA(UsdGeom.Gprim):
            continue
        if prim.IsInstanceProxy():
            up = prim.GetParent()
            while up and not up.IsInstance():
                up = up.GetParent()
            prim = up if up else root
        path = str(prim.GetPath())
        if path not in out:
            out.append(path)
    return out or [root_path]


def label_object(stage, root_path: str, name: str) -> List[str]:
    """``name`` as the mask label (``class``) of each of :func:`object_label_paths`, and of no other prim of the object, so
    labels never nest (they would come out joined). Returns the labelled paths."""
    from pxr import Usd, UsdSemantics

    paths = object_label_paths(stage, root_path)
    for prim in Usd.PrimRange(stage.GetPrimAtPath(root_path)):
        if str(prim.GetPath()) not in paths and prim.HasAPI(UsdSemantics.LabelsAPI, "class"):
            clear_labels(stage, [str(prim.GetPath())])
    set_labels(stage, paths, [name])
    return paths


def set_labels(stage, paths: Sequence[str], labels: Sequence[str]) -> None:
    from pxr import UsdSemantics

    for path in paths:
        UsdSemantics.LabelsAPI.Apply(stage.GetPrimAtPath(path), "class").CreateLabelsAttr().Set(list(labels))


def clear_labels(stage, paths: Sequence[str]) -> None:
    """No mask label on ``paths``: the property and the API both gone, as Replicator's own clear does. Set again a couple of
    frames later (:func:`set_labels`), Isaac resolves the label afresh: the renderer's relabel."""
    from pxr import UsdSemantics

    for path in paths:
        prim = stage.GetPrimAtPath(path)
        prim.RemoveProperty("semantics:labels:class")
        prim.RemoveAPI(UsdSemantics.LabelsAPI, "class")


def labels_lost(stage, paths: Sequence[str], name: str) -> List[str]:
    """The paths of ``paths`` whose mask label is no longer exactly ``name`` on the stage."""
    from pxr import UsdSemantics

    lost = []
    for path in paths:
        prim = stage.GetPrimAtPath(path)
        attr = UsdSemantics.LabelsAPI(prim, "class").GetLabelsAttr() if prim and prim.HasAPI(UsdSemantics.LabelsAPI, "class") else None
        value = attr.Get() if attr else None
        if value is None or list(value) != [name]:
            lost.append(path)
    return lost


def out_of_sight(p: Sequence[float], sight: Sequence[Tuple[Sequence[float], float]]) -> bool:
    """Whether point ``p`` is farther from every camera than it can see: ``sight`` is (camera position, its far plane plus
    how far it may move). A parked object out of sight on the shelf is left drawn there: hiding it, and drawing it again
    when it is unparked, is what lost its mask label (docs/adr/0038 "A, masks")."""
    return all(math.dist(p, c) > reach for c, reach in sight)


def project_centre(p: Sequence[float], pose: Sequence[float], spec: Mapping) -> Optional[Tuple[float, float]]:
    """Pixel (u, v) of world point ``p`` in a camera at ``pose`` (x, y, z, qw, qx, qy, qz; a USD camera looking along its
    -z, +y up) with ``spec``'s intrinsics, or None when it is behind the camera, outside its near and far planes or outside
    the image."""
    q = pose[3:7]
    d = [p[k] - pose[k] for k in range(3)]
    xc, yc, zc = kinematics.q_rotate(q_conj(q), d)
    depth = -zc
    if depth <= max(spec.get("near", 0.0), 1e-6) or depth > spec.get("far", float("inf")):
        return None
    u = spec["cx"] + spec["fx"] * xc / depth
    v = spec["cy"] - spec["fy"] * yc / depth
    if not (0.0 <= u < spec["width"] and 0.0 <= v < spec["height"]):
        return None
    return u, v


def objects_in_view(poses: Mapping[int, Sequence[float]], cameras: Sequence[Tuple[Mapping, Sequence[float], object]],
                    radii: Optional[Mapping[int, float]] = None) -> Dict[int, List[str]]:
    """Each object whose centre a still camera sees (:func:`project_centre`) and nothing nearer hides: object id -> those
    cameras' ids. ``poses`` are the objects on the table (not parked); ``cameras`` (spec, pose, depth) the room cameras, with
    their last depth image in millimetres (:func:`depth_mm`) or None. Where the depth at the centre's pixel is nearer than
    the object's near side (its centre less ``radii[id]``, metres, less 2 cm), something stands in front of it there."""
    out: Dict[int, List[str]] = {}
    for oid, pose in sorted(poses.items()):
        seen = []
        for spec, cam_pose, depth in cameras:
            uv = project_centre(pose[:3], cam_pose, spec)
            if uv is None:
                continue
            if depth is not None:
                q = pose[:3]
                d = [q[k] - cam_pose[k] for k in range(3)]
                centre_mm = -kinematics.q_rotate(q_conj(cam_pose[3:7]), d)[2] * 1000.0
                hit = int(depth[min(int(uv[1]), len(depth) - 1)][min(int(uv[0]), len(depth[0]) - 1)])
                if 0 < hit < centre_mm - 1000.0 * (radii or {}).get(oid, 0.0) - 20.0:
                    continue
            seen.append(spec["id"])
        if seen:
            out[oid] = seen
    return out


class MaskCheck:
    """The renderer's check that every drawn object carries its mask id (docs/adr/0038 "A, masks"): over ``frames`` recorded
    frames after a take starts (or an object is unparked, resized or relabelled), the pixels of each object's stable id in
    every camera that records masks, and the drawn pixels with none. :meth:`result` then names the objects a still camera
    sees the centre of that no mask holds."""

    def __init__(self, frames: int = 6):
        self.frames = frames
        self.left = self.skip = 0
        self.why = ""
        self.counts: Dict[int, int] = {}
        self.unlabelled: Dict[str, int] = {}
        self.depth: Dict[str, object] = {}
        self.added = 0

    @property
    def active(self) -> bool:
        return self.left > 0

    def begin(self, why: str, skip: int = 0, fresh: bool = False) -> None:
        """A new window, after ``skip`` recorded frames (the render lag: a frame shows the poses of ``lag`` frames before).
        A window already running starts over and keeps its reason first (``take+unpark``), unless ``fresh``."""
        if self.active and not fresh:
            if why not in self.why.split("+"):
                self.why = f"{self.why}+{why}"
            skip = max(skip, self.skip)
        else:
            self.why = why
        self.left, self.skip = self.frames, skip
        self.counts, self.unlabelled, self.depth, self.added = {}, {}, {}, 0

    def add(self, camera: str, stable, unlabelled: int, depth=None) -> None:
        """One camera's frame: its stable mask, its unlabelled pixels (:func:`unlabelled_px`) and its depth in mm, if any."""
        import numpy as np

        if not self.active or self.skip > 0:
            return
        counts = np.bincount(np.asarray(stable).ravel())
        for i in np.nonzero(counts[OBJECT_BASE:])[0] if len(counts) > OBJECT_BASE else ():
            self.counts[int(i)] = self.counts.get(int(i), 0) + int(counts[OBJECT_BASE + i])
        self.unlabelled[camera] = self.unlabelled.get(camera, 0) + int(unlabelled)
        if depth is not None:
            self.depth[camera] = depth
        self.added += 1

    def frame_done(self) -> bool:
        """One recorded frame over; True when that was the window's last."""
        if not self.active:
            return False
        if self.skip > 0:
            self.skip -= 1
            return False
        self.left -= 1
        return self.left == 0

    def result(self, in_view: Mapping[int, Sequence[str]]) -> Tuple[List[int], Dict[str, int]]:
        """(the objects in view with no pixel of their id in any mask, each camera's unlabelled pixels a frame)."""
        frames = max(1, self.frames)
        missing = sorted(oid for oid in in_view if self.counts.get(oid, 0) == 0)
        return missing, {c: int(round(n / frames)) for c, n in self.unlabelled.items()}


def apply_lut(rgb, lut):
    """``lut`` (256 entries, uint8) on every channel of an 8-bit image: OpenCV's table lookup when it is there (0.13 ms a
    640x360 frame, against 0.45 ms for numpy's indexing, which gives the same bytes)."""
    try:
        import cv2
    except ImportError:
        return lut[rgb]
    return cv2.LUT(rgb, lut)


def depth_mm(depth):
    """Distance to the image plane in metres as uint16 millimetres; nothing hit (inf, nan) and beyond 65.535 m are 0."""
    import numpy as np

    # 0.18 ms a 640x360 frame, against 0.86 ms for the first way (round, isfinite, where): the same bytes (a test). NaN and
    # both infinities fail one of the two comparisons, so they need no isfinite.
    mm = np.asarray(depth, np.float64) * 1000.0
    np.rint(mm, out=mm)
    mm[~((mm > 0) & (mm <= 65535))] = 0
    return mm.astype(np.uint16)


class Stamps:
    """The sensed time of the state posed at each frame, so an image read at frame k is stamped with frame k - lag's."""

    def __init__(self, keep: int = 16):
        self._posed: deque = deque(maxlen=keep)

    def posed(self, sensed: int) -> None:
        self._posed.append(sensed)

    def shown(self, lag: int) -> int:
        if lag < 0 or lag >= len(self._posed):
            return camwire.UNSET
        return self._posed[-1 - lag]


# --- the renderer ----------------------------------------------------------------------------------------------------

def parse_args(argv=None) -> argparse.Namespace:
    here = os.path.dirname(os.path.abspath(__file__))
    repo = os.path.abspath(os.path.join(here, "..", "..", ".."))
    a = argparse.ArgumentParser(description="the scene's cameras as live feeds (docs/adr/0032)")
    a.add_argument("--scene", required=True)
    a.add_argument("--profile", default=os.path.join(repo, "core", "RobotProfiles", "fr3-duo.json"))
    a.add_argument("--urdf", default=os.path.join(repo, "robot", "franka", "fr3_duo", "urdf", "fr3_duo.urdf"))
    a.add_argument("--sim", default="", help="a sim sidecar (robot/jetrover/urdf/jetrover.sim.json, docs/adr/0034): its URDF and "
                                               "motors instead of --profile and --urdf")
    a.add_argument("--work", default=os.path.expanduser("~/isaacsim/work"), help="where the bridge keeps the URDF's USD")
    a.add_argument("--tap", default="/tmp/teleop-isaac-tap.sock", help="the Unix datagram socket the bridge copies its messages to")
    a.add_argument("--lag", type=int, default=-1, help="the render lag in frames; -1: measure it at start-up")
    a.add_argument("--seconds", type=float, default=0.0, help="stop after this long (0: until stopped)")
    a.add_argument("--bind", default="0.0.0.0", help="the address the feeds listen on")
    a.add_argument("--feed-port-offset", type=int, default=0, help="added to each camera's feedPort: a second twin on the same "
                                                                    "machine (docs/adr/0037 amendment 7) serves its feeds 100 ports up")
    a.add_argument("--record-control", default="", help="RobotHost's session control file; while it names a session, frames "
                                                          "are recorded into it (docs/adr/0032 decision 6). Empty: never")
    a.add_argument("--record-every", type=int, default=1, help="record every this many rendered frames")
    a.add_argument("--backdrops", default="", help="the backdrop images' folder (with manifest.json); default: the scene file's")
    a.add_argument("--backdrop-seed", type=int, default=-1, help="the seed of the backdrop and room draws; -1: from the clock (it is recorded)")
    a.add_argument("--environments", default="", help="the HDRI rooms' folder (with manifest.json, docs/adr/0037); default: the scene file's")
    a.add_argument("--environment-settle-max", type=int, default=90,
                   help="after a room change, render at most this many frames, unrecorded, waiting for the new room to show")
    a.add_argument("--min-free-gb", type=float, default=20.0, help="stop recording below this much free disk")
    # How the frames are rendered (docs/adr/0036 amendment 2; measured 2026-11-15 on the 5090, three 640x360 cameras recording
    # rgb, depth and masks). Isaac's default, DLSS Performance, renders each camera at half its width and height and rebuilds
    # it from earlier frames: soft when still, smeared when the camera moves (a new pose takes ~20 frames to settle), and the
    # wrist camera always moves. DLAA (4) renders at the camera's own resolution and settles in one frame: moving wrist frames
    # 38 dB from their pose's still image and 1.4-1.7x the still detail, 30 fps with one render a pose. Isaac 6.2's Real-Time
    # 2.0 takes only 3 or 4 (anything else turns back into 3: the "0, off" asked for since 2026-11-14 was DLSS all along), and
    # opening a stage puts its settings back: run() sets them once the stage has loaded and stops if Isaac did not keep one.
    # Two path-traced samples a pixel cost nothing at 30 fps; four cost 2 fps.
    a.add_argument("--rtx-renderer", default="RealTimePathTracing", help="Isaac's renderer (RealTimePathTracing or PathTracing)")
    a.add_argument("--anti-aliasing", type=int, default=4, choices=(3, 4),
                   help="Real-Time 2.0's anti-aliasing: 4 DLAA (the camera's own resolution), 3 DLSS (upscaled from earlier frames; Isaac's default)")
    a.add_argument("--dlss-mode", type=int, default=0, choices=(0, 1, 2),
                   help="with --anti-aliasing 3: 0 performance (Isaac's default), 1 balanced, 2 quality")
    a.add_argument("--samples-per-pixel", type=int, default=2, help="Real-Time 2.0's path-traced samples a pixel, each render")
    a.add_argument("--subframes", type=int, default=1, help="render each pose this many times before reading it (Replicator's rt_subframes)")
    a.add_argument("--motion-blur", action="store_true", help="leave Isaac's motion blur setting as it is (off otherwise)")
    # Frame pacing (docs/adr/0038 "A, appearance", item 28): 240 recent takes recorded a median frame every 36 ms, not 33.3, and
    # 1.4% of their frame intervals were stalls of 96-116 ms with no frame lost or repeated. A full collection by Python's
    # garbage collector over Kit's whole heap is one cause that fits; freezing the heap as it is once the scene is built takes
    # every object that exists then out of later collections. Each 5 s report says how often the collector ran and its longest.
    a.add_argument("--gc-freeze", action=argparse.BooleanOptionalAction, default=True,
                   help="freeze Python's heap once the scene is built, so later garbage collections never walk it (default on)")
    # View cameras at random viewpoints, for scene reconstruction (docs/adr/0038 "V, views"): opt-in. Without --views (and
    # without a views section in the scene file) the renderer records exactly as before.
    a.add_argument("--views", default="", help="a views spec (robot/isaac/views/recon.json): extra cameras placed at seeded random "
                                                "viewpoints at every change; default: the scene file's views section, if any")
    a.add_argument("--views-count", type=int, default=-1, help="how many view cameras (-1: the spec's; 0: none)")
    # A Femto Bolt-like depth stream beside the exact depth (docs/adr/0039): opt-in. Without --depth-model the renderer records
    # exactly as before.
    a.add_argument("--depth-model", default="", help="a depth model file (robot/isaac/depth_models/femto-nfov.json): records "
                                                      "<camera>.depth_femto beside the exact depth for the cameras it names")
    # Two twins on one GPU (docs/adr/0037 amendment 7, twin-fps): opt-in levers for the frame rate. Without them the renderer
    # runs exactly as before. See docs/gpu-machine.md "Two JetRover twins" for what each one is for and how to measure it.
    a.add_argument("--fps", type=int, default=0, help="render and record at this rate (0: the scene's cameras'; the IV record "
                                                       "carries it)")
    a.add_argument("--phase", type=float, default=-1.0,
                   help="start each frame at this fraction of a frame past the machine's monotonic clock's frame grid, so two "
                        "renderers on one GPU take turns (twin 0 0, twin 1 0.5) instead of rendering at once; -1: off (as before)")
    a.add_argument("--idle-every", type=int, default=1,
                   help="while no session records and no feed is watched, render only every this many frames (1: every one, as "
                        "before), leaving the GPU to the other twin")
    a.add_argument("--kit-threads", type=int, default=0,
                   help="Kit's worker threads (carb.tasking, TBB, USD's): SimulationApp's limit_cpu_threads; 0: Isaac's default, "
                        "min(the machine's CPUs, 16), whatever the cores the process is pinned to")
    a.add_argument("--viewport-updates", action=argparse.BooleanOptionalAction, default=True,
                   help="leave Kit's default viewport rendering (1280x720, every frame, never read); --no-viewport-updates stops it")
    a.add_argument("--rtx-setting", action="append", default=[], metavar="KEY=VALUE",
                   help="another /rtx/ carb setting, set and checked with the render settings once the stage has loaded "
                        "(repeatable; for frame-rate experiments: not recorded in the session)")
    a.add_argument("--kit-arg", action="append", default=[], metavar="--/KEY=VALUE",
                   help="a carb setting on Kit's command line at start-up, written --kit-arg=--/key=value (repeatable; for "
                        "frame-rate experiments)")
    a.add_argument("--gpu-lock", default="", help="a lock file the renderers on the machine share: each holds it while it renders, "
                                                    "so two renderers render one after the other instead of sharing the GPU at once")
    a.add_argument("--timing-log", default="", help="append each frame's times to this file (monotonic ns; see FRAME_TIMING_FIELDS); "
                                                     "a folder (ending in /) gets renderer.timing, or renderer-N.timing for twin N")
    args = a.parse_args(argv)
    if not -1 <= args.views_count <= 8:
        a.error("--views-count must be in [-1, 8]")
    if args.subframes < 1:
        a.error("--subframes must be at least 1")
    if args.samples_per_pixel < 1:
        a.error("--samples-per-pixel must be at least 1")
    if not 0 <= args.feed_port_offset <= 10000:
        a.error("--feed-port-offset must be in [0, 10000]")
    if not 0 <= args.fps <= 120:
        a.error("--fps must be in [0, 120]")
    if not (args.phase == -1.0 or 0.0 <= args.phase < 1.0):
        a.error("--phase must be -1 (off) or in [0, 1)")
    if not 1 <= args.idle_every <= 30:
        a.error("--idle-every must be in [1, 30]")
    if not 0 <= args.kit_threads <= 64:
        a.error("--kit-threads must be in [0, 64]")
    try:
        args.rtx_extra = dict(carb_setting(x, "/rtx") for x in args.rtx_setting)
    except ValueError as e:
        a.error(f"--rtx-setting: {e}")
    for x in args.kit_arg:
        if not re.fullmatch(r"--/[A-Za-z0-9_./-]+=[A-Za-z0-9_.,:/-]*", x):
            a.error(f"--kit-arg {x!r} is not --/key=value")
    return args


def carb_setting(text: str, prefix: str) -> Tuple[str, object]:
    """``KEY=VALUE`` as a carb setting: true/false a bool, a number an int or float, anything else a string."""
    key, sep, raw = text.partition("=")
    if not sep or not re.fullmatch(re.escape(prefix) + r"/[A-Za-z0-9_][A-Za-z0-9_./-]*", key):
        raise ValueError(f"{text!r} is not {prefix}/key=value")
    if raw in ("true", "false"):
        return key, raw == "true"
    for kind in (int, float):
        try:
            return key, kind(raw)
        except ValueError:
            pass
    return key, raw


def app_config(args) -> Dict[str, object]:
    """SimulationApp's launch config: Isaac's defaults, unless --kit-threads, --no-viewport-updates or --kit-arg say otherwise."""
    out: Dict[str, object] = {"headless": True, "renderer": args.rtx_renderer, "anti_aliasing": args.anti_aliasing}
    if args.kit_threads > 0:
        out["limit_cpu_threads"] = args.kit_threads
    if not args.viewport_updates:
        out["disable_viewport_updates"] = True
    if args.kit_arg:
        out["extra_args"] = list(args.kit_arg)
    return out


def phased_start(now: float, frame_s: float, phase: float) -> float:
    """The first time at or after ``now`` that is ``phase`` of a frame past the clock's frame grid (multiples of ``frame_s``).
    Two renderers on the one monotonic clock with phases 0 and 0.5 start their frames half a frame apart."""
    k = math.ceil(now / frame_s - phase - 1e-9)
    return (k + phase) * frame_s


def frame_rate_levers(args) -> str:
    """The opt-in frame-rate options in force, for the log ('' when none: the renderer runs as before)."""
    parts = []
    if args.fps:
        parts.append(f"fps {args.fps}")
    if args.phase >= 0:
        parts.append(f"phase {args.phase:g}")
    if args.idle_every > 1:
        parts.append(f"idle every {args.idle_every}")
    if args.kit_threads:
        parts.append(f"kit threads {args.kit_threads}")
    if not args.viewport_updates:
        parts.append("viewport updates off")
    parts += [f"{k}={v}" for k, v in getattr(args, "rtx_extra", {}).items()]
    parts += list(args.kit_arg)
    if args.gpu_lock:
        parts.append(f"GPU lock {args.gpu_lock}")
    if args.timing_log:
        parts.append(f"timing log {args.timing_log}")
    return ", ".join(parts)


def timing_log_path(args) -> str:
    """--timing-log's file: as given, or in the folder it names (ending in /), one per twin (the feeds' port offset / 100), so
    every twin can be given the same option."""
    if not args.timing_log.endswith("/"):
        return args.timing_log
    twin = args.feed_port_offset // 100
    return os.path.join(args.timing_log, "renderer" + (f"-{twin}" if twin else "") + ".timing")


FRAME_TIMING_FIELDS = ("frame", "start", "posed", "rendered", "end", "render_cpu", "recording")


def rgb_of(a):
    """An annotator's colour image (RGBA or RGB, uint8) as a contiguous RGB array. OpenCV drops the alpha in about 0.01 ms a
    640x360 frame, against 0.6 ms for numpy's copy of the slice; the same bytes."""
    import numpy as np

    if a.ndim == 3 and a.shape[-1] == 4 and a.dtype == np.uint8:
        try:
            import cv2

            return cv2.cvtColor(np.ascontiguousarray(a), cv2.COLOR_RGBA2RGB)
        except ImportError:
            pass
    return np.ascontiguousarray(a[..., :3])


def render_settings(args) -> Dict[str, object]:
    """The carb settings the frames are rendered with (see parse_args). run() sets them once the stage has loaded: opening a
    stage puts Isaac's back."""
    out: Dict[str, object] = {"/rtx/rendermode": args.rtx_renderer}
    if args.rtx_renderer == "RealTimePathTracing":
        out.update({"/rtx/post/aa/op": args.anti_aliasing, "/rtx/post/dlss/execMode": args.dlss_mode,
                    "/rtx/rtpt/spp": args.samples_per_pixel})
    if not args.motion_blur:
        out["/rtx/post/motionblur/enabled"] = False
    out.update(getattr(args, "rtx_extra", {}))
    return out


class GcWatch:
    """How long Python's garbage collector holds the render loop (item 28). Registered in ``gc.callbacks``, it times every
    collection; :meth:`report` gives the window's counts per generation and the longest, then starts a new window."""

    def __init__(self, clock=time.perf_counter):
        self._clock = clock
        self._started: Optional[float] = None
        self.counts = [0, 0, 0]
        self.longest_ms, self.longest_generation, self.total_ms = 0.0, -1, 0.0

    def __call__(self, phase: str, info: Mapping) -> None:
        if phase == "start":
            self._started = self._clock()
        elif phase == "stop" and self._started is not None:
            ms = (self._clock() - self._started) * 1e3
            self._started = None
            g = int(info.get("generation", 0))
            self.counts[min(max(g, 0), 2)] += 1
            self.total_ms += ms
            if ms > self.longest_ms:
                self.longest_ms, self.longest_generation = ms, g

    def report(self) -> str:
        out = (f"gc {self.counts[0]}/{self.counts[1]}/{self.counts[2]} (gen 0/1/2), {self.total_ms:.1f} ms, longest "
               f"{self.longest_ms:.1f} ms (gen {self.longest_generation})")
        self.counts = [0, 0, 0]
        self.longest_ms, self.longest_generation, self.total_ms = 0.0, -1, 0.0
        return out


class LoopTimes:
    """Where the render loop's time goes (item 28): each named stretch of every frame, in ms; :meth:`report` gives each one's
    median and longest over the window, then starts a new one."""

    def __init__(self):
        self.samples: Dict[str, List[float]] = {}

    def add(self, name: str, ms: float) -> None:
        self.samples.setdefault(name, []).append(ms)

    def report(self) -> str:
        parts = []
        for name, xs in self.samples.items():
            s = sorted(xs)
            parts.append(f"{name} {s[len(s) // 2]:.1f}/{s[-1]:.1f}")
        self.samples = {}
        return "ms median/longest: " + ", ".join(parts) if parts else "ms: none"


def main(argv=None) -> int:
    args = parse_args(argv)
    sys.argv = sys.argv[:1]
    if args.sim:
        from . import servo

        sim_model = servo.SimModel.load(args.sim)
        args.urdf = os.path.join(os.path.dirname(os.path.abspath(args.sim)), sim_model.urdf)
        p = None
    else:
        sim_model = None
        p = profile_module.load(args.profile)
    scene = scene_module.load(args.scene)
    cameras = scene.extra.get("cameras") or []
    if not cameras:
        raise SystemExit(f"error: {args.scene} has no cameras")
    fps = args.fps or max(c.get("fps", 30) for c in cameras)
    joints = kinematics.read_urdf(args.urdf)
    motors = SimMotorMap(sim_model) if sim_model is not None else MotorMap(p)

    if os.path.exists(args.tap):
        os.unlink(args.tap)
    tap = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    tap.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
    tap.bind(args.tap)
    tap.setblocking(False)

    from isaacsim import SimulationApp

    app = SimulationApp(app_config(args))
    try:
        return run(app, args, p, scene, cameras, fps, joints, motors, tap)
    except BaseException:
        traceback.print_exc()
        sys.stdout.flush()
        sys.stderr.flush()
        raise
    finally:
        tap.close()
        if os.path.exists(args.tap):
            os.unlink(args.tap)
        app.close()


def run(app, args, p, scene, cameras, fps, joints, motors, tap) -> int:
    import io

    import numpy as np
    import isaacsim.core.experimental.utils.app as app_utils
    import isaacsim.core.experimental.utils.stage as stage_utils
    from importlib.metadata import version
    from isaacsim.core.experimental.prims import XformPrim
    from isaacsim.core.rendering_manager import RenderingManager
    from isaacsim.sensors.experimental.rtx import CameraSensor, RtxCamera
    from PIL import Image
    from pxr import Gf, Usd, UsdGeom, UsdLux, UsdSemantics

    def render_frame() -> None:
        """One frame: the pose rendered ``--subframes`` times, so the renderer's history settles on it before it is read."""
        for _ in range(args.subframes):
            RenderingManager.render()

    print(f"[render] renderer {args.rtx_renderer}, anti-aliasing {args.anti_aliasing}, {args.samples_per_pixel} sample(s) a pixel, "
          f"{args.subframes} subframe(s) a frame, motion blur {'as Isaac has it' if args.motion_blur else 'off'}", flush=True)
    levers = frame_rate_levers(args)
    if levers:
        print(f"[render] frame-rate options: {levers}", flush=True)

    if args.sim:
        from .jetrover_bridge import convert_urdf
    else:
        from .bridge import convert_urdf  # each bridge's own folder prefix, so the renderer opens the USD its bridge does
    from .world import IsaacWorld, prim_name

    usd = convert_urdf(args.urdf, args.work)
    stage_utils.open_stage(usd)
    while stage_utils.is_stage_loading():
        app.update()
    # Opening the stage put Isaac's render settings back (DLSS Performance, whatever SimulationApp was given; measured
    # 2026-11-15): ours now, before the world, the cameras and the lag measurement, and checked again before streaming.
    import carb

    carb_settings = carb.settings.get_settings()
    wanted_render = render_settings(args)
    for key, value in wanted_render.items():
        carb_settings.set(key, value)

    def check_render_settings(when: str) -> None:
        kept = {key: carb_settings.get(key) for key in wanted_render}
        if kept != wanted_render:
            raise SystemExit(f"error: Isaac did not keep the render settings {when}: asked {wanted_render}, has {kept}")

    check_render_settings("after the stage loaded")
    stage = stage_utils.get_current_stage()
    robot = stage.GetDefaultPrim()
    robot.GetVariantSets().GetVariantSet("Physics").SetVariantSelection("none")
    for _ in range(3):
        app.update()
    stage.SetEditTarget(stage.GetSessionLayer())  # what this process authors never touches the bridge's USD

    world = IsaacWorld(scene, str(robot.GetPath()))
    world.build(stage, physics=False)
    object_ops, object_shown = {}, {}
    for o, path in zip(scene.objects, world.object_paths):
        ops = UsdGeom.Xformable(stage.GetPrimAtPath(path)).GetOrderedXformOps()
        object_ops[o.id] = (ops[0], ops[1])
        object_shown[o.id] = [UsdGeom.Imageable(stage.GetPrimAtPath(path)), True]
    domes = {}
    scene_lights = []  # every light the scene file lists (an appearance section's colour temperature goes on each)
    for light in scene.extra.get("lights") or []:
        if light.get("kind") == "dome":
            domes[light["id"]] = UsdLux.DomeLight.Define(stage, f"/World/Lights/{light['id']}")
            domes[light["id"]].CreateIntensityAttr(float(light.get("intensity", 800)))
            scene_lights.append(domes[light["id"]])
        elif light.get("kind") == "distant":
            d = UsdLux.DistantLight.Define(stage, f"/World/Lights/{light['id']}")
            d.CreateIntensityAttr(float(light.get("intensity", 2500)))
            UsdGeom.Xformable(d).AddRotateXYZOp().Set(Gf.Vec3f(*light.get("rotateXYZDeg", [0, 0, 0])))
            scene_lights.append(d)

    # --- each take's look (docs/adr/0038 decision 5): only for a scene file with an appearance section ----------------
    look = appearance_module.spec(scene)
    key_light = key_orient = None
    colour_targets: Dict[int, List] = {}  # scanned object id -> its materials the section varies (appearance.prepare_colour)
    if look is not None:
        if look.lighting is not None and look.lighting.key is not None:
            key_light = UsdLux.DistantLight.Define(stage, "/World/Lights/AppearanceKey")  # its light set at every change
            key_light.CreateIntensityAttr(0.0)
            key_light.CreateAngleAttr(0.53)
            key_orient = UsdGeom.Xformable(key_light).AddOrientOp()
        if look.objects is not None:
            contexts = appearance_module.render_contexts(carb_settings.get("/persistent/app/hydra/material/renderContexts"))
            for o, path in zip(scene.objects, world.object_paths):
                if o.shape == "mesh":
                    colour_targets[o.id] = appearance_module.prepare_colour(stage, f"{path}/Shape", contexts)
            kinds: Dict[str, int] = {}
            for targets in colour_targets.values():
                for t in targets:
                    kinds[t.method] = kinds.get(t.method, 0) + 1
            bare = sorted(o.name for o in scene.objects if o.id in colour_targets and not colour_targets[o.id])
            print(f"[render] appearance: {len(colour_targets)} scanned objects, their materials {kinds} under render contexts "
                  f"{list(contexts)}; none to vary on {bare or 'none'}", flush=True)
        print(f"[render] appearance: objects {look.objects}, lighting {look.lighting}, cameras room {look.room}, mounted "
              f"{look.mounted}", flush=True)

    # --- the backdrop: a mat on the table top and a screen beyond the table (docs/adr/0032 decision 4) -------------
    from pxr import Sdf, UsdShade

    def textured_quad(path, corners):
        mesh = UsdGeom.Mesh.Define(stage, path)
        mesh.CreatePointsAttr([Gf.Vec3f(*c) for c in corners])
        mesh.CreateFaceVertexCountsAttr([4])
        mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
        mesh.CreateDoubleSidedAttr(True)
        st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying)
        st.Set([Gf.Vec2f(0, 0), Gf.Vec2f(1, 0), Gf.Vec2f(1, 1), Gf.Vec2f(0, 1)])
        mat = UsdShade.Material.Define(stage, path + "Material")
        surf = UsdShade.Shader.Define(stage, path + "Material/Surface")
        surf.CreateIdAttr("UsdPreviewSurface")
        surf.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.9)
        tex = UsdShade.Shader.Define(stage, path + "Material/Texture")
        tex.CreateIdAttr("UsdUVTexture")
        file_in = tex.CreateInput("file", Sdf.ValueTypeNames.Asset)
        reader = UsdShade.Shader.Define(stage, path + "Material/St")
        reader.CreateIdAttr("UsdPrimvarReader_float2")
        reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
        tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), "result")
        surf.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(tex.ConnectableAPI(), "rgb")
        mat.CreateSurfaceOutput().ConnectToSource(surf.ConnectableAPI(), "surface")
        UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)
        return mesh, file_in

    spec = scene.extra.get("backdrops") or {}
    root_dir = args.backdrops or os.path.dirname(os.path.expanduser(spec.get("manifest", ""))) or backdrops_module.DEFAULT_ROOT
    images = []
    if os.path.exists(os.path.join(root_dir, "manifest.json")):
        images = backdrops_module.load_manifest(root_dir)["images"]
    backdrop_seed = args.backdrop_seed if args.backdrop_seed >= 0 else time.time_ns() % (2 ** 31)
    quads = backdrop_quads(scene)  # (id, mask class, corners): the mats and the screens, each its own image
    quad_meshes, quad_files = {}, {}
    for qid, _, corners in quads:
        quad_meshes[qid], quad_files[qid] = textured_quad(f"/World/Backdrop/{prim_name('q', qid)}", corners)

    # --- the room: an HDRI on the dome light, background and light from one photo (docs/adr/0037 decision 2) --------
    env = environment_spec(scene)
    hdris, env_root, env_dome, env_rotate = [], "", None, None
    if env is not None:
        env_root = args.environments or os.path.dirname(os.path.expanduser(env["manifest"])) or environments_module.DEFAULT_ROOT
        if os.path.exists(os.path.join(env_root, "manifest.json")):
            hdris = environments_module.load_manifest(env_root)["hdris"]
        env_dome = domes[env["dome"]]
        env_dome.CreateTextureFormatAttr(UsdLux.Tokens.latlong)
        env_rotate = UsdGeom.Xformable(env_dome).AddRotateXYZOp()
        env_rotate.Set(Gf.Vec3f(*env["rotateXYZDeg"]))
        for sid in env["hideSurfaces"]:
            UsdGeom.Imageable(stage.GetPrimAtPath(world.surface_paths[sid])).MakeInvisible()
        if not hdris:
            print(f"[render] warning: no HDRI rooms in {env_root} (just isaac-environments-fetch): a plain dome light", flush=True)

    # --- real materials on the simple shapes and the surfaces (docs/adr/0037 amendment 5, "Surfaces and flat clutter") ---
    mats = materials_spec(scene)
    textures, tex_root, tex_by_id, mat_shaders = [], "", {}, {}  # mat_shaders: object id -> its OmniPBR shader (class textures)
    look_shaders, look_choices = {}, {}  # surface id or object name -> its OmniPBR shader; -> the fetched looks it draws from

    def omnipbr(path: str, project: bool = True):
        mtl = UsdShade.Material.Define(stage, path)
        sh = UsdShade.Shader.Define(stage, path + "/Shader")
        sh.CreateImplementationSourceAttr(UsdShade.Tokens.sourceAsset)
        sh.SetSourceAsset("OmniPBR.mdl", "mdl")
        sh.SetSourceAssetSubIdentifier("OmniPBR", "mdl")
        # A cylinder or sphere has no texture coordinates: projected, in object space (metres: it is built at its size), so the
        # texture stays on as it moves. A box or surface wears its own, in metres (box_mesh), as clutter does.
        sh.CreateInput("project_uvw", Sdf.ValueTypeNames.Bool).Set(project)
        sh.CreateInput("world_or_object", Sdf.ValueTypeNames.Bool).Set(False)
        sh.CreateInput("reflectionroughness_texture_influence", Sdf.ValueTypeNames.Float).Set(1.0)
        mtl.CreateSurfaceOutput("mdl").ConnectToSource(sh.ConnectableAPI(), "out")
        mtl.CreateVolumeOutput("mdl").ConnectToSource(sh.ConnectableAPI(), "out")
        mtl.CreateDisplacementOutput("mdl").ConnectToSource(sh.ConnectableAPI(), "out")
        return mtl, sh

    def wear(sh, tex: Dict, k: float) -> None:
        """Texture ``tex`` on shader ``sh``, each map its manifest entry has (``texture_maps``), tiled ``k`` times a unit of
        the shape's texture coordinates (``tiling``: they are metres on every textured shape)."""
        d = os.path.join(tex_root, tex["id"])
        for inp, name, raw in texture_maps(tex):
            a = sh.CreateInput(inp, Sdf.ValueTypeNames.Asset)
            a.Set(Sdf.AssetPath(os.path.join(d, name) if name else ""))
            if raw:
                a.GetAttr().SetColorSpace("raw")
        sh.CreateInput("texture_scale", Sdf.ValueTypeNames.Float2).Set(Gf.Vec2f(k, k))

    def wear_look(sh, look: Dict) -> None:
        """Look ``look`` on shader ``sh``: its texture at its real size, desaturated and tinted, and its roughness. Every input
        is set, so nothing of the look before stays."""
        tex = tex_by_id[look["texture"]]
        wear(sh, tex, tiling(tex["sizeM"], mats["tileScale"]))
        sh.CreateInput("albedo_desaturation", Sdf.ValueTypeNames.Float).Set(look["desaturation"])
        sh.CreateInput("diffuse_tint", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*look["tint"]))
        sh.CreateInput("reflection_roughness_constant", Sdf.ValueTypeNames.Float).Set(
            0.5 if look["roughness"] is None else look["roughness"])
        sh.CreateInput("reflectionroughness_texture_influence", Sdf.ValueTypeNames.Float).Set(look["roughnessTexture"])

    surface_ids = {s.id for s in scene.surfaces}
    box_st: Dict[int, object] = {}  # object id -> the st primvar of its box, turned into a mesh (box_mesh): redone on a resize


    if mats is not None:
        tex_root = os.path.dirname(os.path.expanduser(mats["manifest"])) or materials_module.DEFAULT_ROOT
        if os.path.exists(os.path.join(tex_root, "manifest.json")):
            textures = materials_module.load_manifest(tex_root)["textures"]
        tex_by_id = {t["id"]: t for t in textures}
        if not textures:
            print(f"[render] warning: no textures in {tex_root} (just isaac-materials-fetch): the shapes keep their colours", flush=True)
        else:
            unfetched = sorted({lk["texture"] for lk in mats["looks"].values() if lk["texture"] not in tex_by_id})
            if unfetched:
                print(f"[render] warning: textures not fetched (just isaac-materials-fetch): {', '.join(unfetched)}; the looks that "
                      f"wear them are left out of the draw", flush=True)

            def fetched(ids: Sequence[str]) -> List[str]:
                return [lid for lid in ids if mats["looks"][lid]["texture"] in tex_by_id]

            def textured(index: int, o, path: str):
                """Object ``o``'s OmniPBR material, bound to its shape: a box first becomes a mesh with coordinates in metres
                (metric_box, at its size now); a cylinder or sphere is projected."""
                if o.shape == "box":
                    box_st[o.id] = metric_box(stage, f"{path}/Shape", [v * world.model.scales[index] for v in o.size])
                mtl, sh = omnipbr(f"/World/Looks/{prim_name('m', str(o.id))}", project=o.shape != "box")
                UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(f"{path}/Shape")).Bind(mtl, UsdShade.Tokens.strongerThanDescendants)
                return sh

            for index, (o, path) in enumerate(zip(scene.objects, world.object_paths)):
                if o.name in mats["objects"]:
                    if fetched(mats["objects"][o.name]):
                        look_shaders[o.name], look_choices[o.name] = textured(index, o, path), fetched(mats["objects"][o.name])
                elif o.shape in mats["classes"] and mats["classes"][o.shape]:
                    mat_shaders[o.id] = textured(index, o, path)
            for sid, ids in mats["surfaces"].items():
                if sid in world.surface_paths and fetched(ids):
                    s = next(x for x in scene.surfaces if x.id == sid)
                    metric_box(stage, world.surface_paths[sid], s.size)  # the table and the bench are unit cubes scaled too
                    mtl, sh = omnipbr(f"/World/Looks/{prim_name('s', sid)}", project=False)
                    UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(world.surface_paths[sid])).Bind(mtl, UsdShade.Tokens.strongerThanDescendants)
                    look_shaders[sid], look_choices[sid] = sh, fetched(ids)
            if box_st or any(sid in look_shaders for sid in surface_ids):
                print(f"[render] textures at their real size: {len(box_st)} boxes and "
                      f"{sum(1 for sid in surface_ids if sid in look_shaders)} surfaces as meshes with coordinates in metres", flush=True)

    # --- flat clutter on the table, the renderer's alone (docs/adr/0037, "Surfaces and flat clutter") ------------------
    clutter_all = clutter_module.spec(scene)
    clut = clutter_module.usable(clutter_all, tex_by_id)  # without the kinds whose texture is not fetched
    if clutter_all is not None:
        left_out = sorted({k.kind for k in clutter_all.kinds} - {k.kind for k in (clut.kinds if clut else ())})
        if left_out:
            print(f"[render] warning: clutter kinds left out, their texture not fetched (just isaac-materials-fetch): {', '.join(left_out)}",
                  flush=True)
    clutter_now: List = []  # the pieces on the table this change

    # --- mask labels, on prims that never nest (docs/adr/0032 decision 5) ------------------------------------------
    table = mask_table([o.id for o in scene.objects])

    def label(prim, name):
        UsdSemantics.LabelsAPI.Apply(prim, "class").CreateLabelsAttr().Set([name])

    # The JetRover's collision boxes, should the importer draw them: the CAD's meshes are its look now (docs/adr/0034
    # amendment 6). Its collisions are named after their bodies ("turntable.0" as "tn__turntable0_<tag>").
    hidden = 0
    if args.sim:
        for prim in Usd.PrimRange(robot):
            if re.match(r"tn__[A-Za-z]+\d+_", prim.GetName()) and prim.IsA(UsdGeom.Imageable) and not prim.IsInstanceProxy():
                UsdGeom.Imageable(prim).MakeInvisible()
                hidden += 1
        print(f"[render] JetRover: {hidden} collision prims hidden, its CAD meshes drawn", flush=True)

    labelled = 0
    for prim in Usd.PrimRange(robot):
        cls = mask_class(prim.GetName())
        if cls is not None and not prim.IsInstanceProxy():
            label(prim, cls)
            labelled += 1
    for sid, path in world.surface_paths.items():
        if sid in MASK_IDS:
            label(stage.GetPrimAtPath(path), sid)
    # Each object's shapes carry its label themselves, not its Xform (object_label_paths): after the textured boxes became
    # meshes (metric_box, above), so the label is on the prim that draws.
    object_labels: Dict[int, List[str]] = {}  # object id -> the prims that carry its mask label
    for o, path in zip(scene.objects, world.object_paths):
        object_labels[o.id] = label_object(stage, path, f"object_{o.id}")
    print(f"[render] mask labels: {sum(len(v) for v in object_labels.values())} shapes of {len(object_labels)} objects labelled "
          f"themselves", flush=True)
    for qid, cls, _ in quads:
        label(quad_meshes[qid].GetPrim(), cls)

    # The lag cube, labelled so the lag camera's segmentation finds it; hidden once the lag is measured.
    cube = UsdGeom.Cube.Define(stage, "/World/LagCube")
    cube.CreateSizeAttr(1.0)
    cube_xf = UsdGeom.Xformable(cube)
    cube_t = cube_xf.AddTranslateOp()
    cube_xf.AddScaleOp().Set(Gf.Vec3f(LAG_CUBE, LAG_CUBE, LAG_CUBE))
    cube.CreateDisplayColorAttr([Gf.Vec3f(0.9, 0.2, 0.1)])
    UsdSemantics.LabelsAPI.Apply(cube.GetPrim(), "class").CreateLabelsAttr().Set(["lag_cube"])

    links = {x.GetName(): x for x in Usd.PrimRange(robot) if x.GetTypeName() == "Xform"}
    moving = [j for j in joints.values() if j.type in ("revolute", "prismatic", "continuous") and j.child in links]
    view = XformPrim([str(links[j.child].GetPath()) for j in moving])
    rest_t, rest_q = (np.asarray(x.numpy() if hasattr(x, "numpy") else x, float) for x in view.get_local_poses())

    # The render lag is measured with the first camera that stands still (the wrist cameras move with the arms).
    lag_i = next((i for i, c in enumerate(cameras) if "mount" not in c or c["mount"] in ("head_camera_mounting_point",)), None)
    if lag_i is None:
        raise SystemExit("error: the scene has no camera that stands still, to measure the render lag with")
    sensors, feeds, specs, riding = [], [], [], []  # riding: [camera, mount link, its pose in that link's frame]
    nominal = []  # each camera's pose in the scene file: in the base frame (fixed in the room) or its mount link's frame
    riding_of: Dict[int, int] = {}  # camera index -> its entry in riding
    for i, c in enumerate(cameras):
        w, h, hfov = int(c["width"]), int(c["height"]), float(c["hfovDeg"])
        focal = APERTURE_MM / (2 * math.tan(math.radians(hfov) / 2))
        attrs = {"focalLength": focal, "horizontalAperture": APERTURE_MM, "verticalAperture": APERTURE_MM * h / w,
                 "clippingRange": Gf.Vec2f(float(c.get("near", 0.05)), float(c.get("far", 10.0)))}
        if "mount" in c:
            if c["mount"] not in links:
                raise SystemExit(f"error: camera {c['id']}'s mount {c['mount']!r} is not a link of the robot")
            # Not a child of its link: Isaac applies a camera's transform one frame sooner than the posed links (measured
            # 2026-11-03: a wrist camera parented to its hand showed the hand's pose of the next frame's state, in every
            # moving frame). So the renderer poses it itself, each frame from the state the links had one frame earlier,
            # and image and camera show the same state (docs/adr/0032 amendment 3).
            local_t, local_q = mounted_camera_local(c)
            world_p, world_q = compose(kinematics.link_pose(joints, {}, c["mount"]), (local_t, local_q))
            cam = RtxCamera(f"/World/Cameras/{prim_name('Cam', c['id'])}", positions=[list(world_p)],
                            orientations=[list(world_q)], attributes=attrs)
            riding_of[i] = len(riding)
            riding.append([cam, c["mount"], (local_t, local_q)])
            nominal.append((tuple(local_t), tuple(local_q)))
        else:
            cam = RtxCamera(f"/World/Cameras/{prim_name('Cam', c['id'])}", positions=[list(c["position"])],
                            orientations=[list(look_at(c["position"], c["lookAt"]))], attributes=attrs)
            nominal.append((tuple(float(v) for v in c["position"]), look_at(c["position"], c["lookAt"])))
        records = list(c.get("record") or [])
        annotators = ["rgb"]
        if i == lag_i or "mask" in records:
            annotators.append("semantic_segmentation")
        if "depth" in records:
            annotators.append("distance_to_image_plane")
        sensors.append((cam, CameraSensor(cam, resolution=(h, w), annotators=annotators)))
        feeds.append(camfeed.CameraFeed(c["id"], int(c["feedPort"]) + args.feed_port_offset, bind=args.bind))
        specs.append({"id": c["id"], "width": w, "height": h, "quality": int(c.get("feedQuality", 80)), "record": records,
                      "recordQuality": int(c.get("recordQuality", 92)), "near": float(c.get("near", 0.05)),
                      "far": float(c.get("far", 10.0)), "mount": c.get("mount", ""), **intrinsics(w, h, hfov)})
    # --- view cameras at random viewpoints (docs/adr/0038 "V, views"): only with --views or a views section --------------
    view_spec = views_module.load(args.views, scene, args.views_count)
    view_geo = views_module.geometry(view_spec, scene) if view_spec is not None else None
    view_sensors = []  # (camera, sensor, its USD path), one per view camera, view0 first; no live feed
    if view_spec is not None:
        for k in range(view_spec.count):
            slot = view_spec.slot(k)
            hfov = sum(slot.hfov) / 2  # each change sets its own (apply_views)
            attrs = {"focalLength": APERTURE_MM / (2 * math.tan(math.radians(hfov) / 2)), "horizontalAperture": APERTURE_MM,
                     "verticalAperture": APERTURE_MM * slot.height / slot.width,
                     "clippingRange": Gf.Vec2f(view_spec.near, view_spec.far)}
            path = f"/World/Cameras/View{k}"
            start = views_module.place(view_spec.target_lo, 0.0, 45.0, view_spec.distance[1])
            cam = RtxCamera(path, positions=[list(start)], orientations=[list(look_at(start, view_spec.target_lo))],
                            attributes=attrs)
            annotators = ["rgb"]
            if "mask" in view_spec.record:
                annotators.append("semantic_segmentation")
            if "depth" in view_spec.record:
                annotators.append("distance_to_image_plane")
            view_sensors.append((cam, CameraSensor(cam, resolution=(slot.height, slot.width), annotators=annotators), path))
        print(f"[render] views: {view_spec.count} view camera(s) from {args.views or 'the scene file'} (sha256 "
              f"{view_spec.sha256[:12]}), sizes {[(view_spec.slot(k).width, view_spec.slot(k).height) for k in range(view_spec.count)]}, "
              f"recording {list(view_spec.record)}, moving share {view_spec.moving.share if view_spec.moving else 0}", flush=True)
    # --- a Femto Bolt-like depth sensor beside chosen cameras (docs/adr/0039): only with --depth-model -------------------------
    femto = depth_model_module.load(args.depth_model, cameras)
    femto_rigs: Dict[int, tuple] = {}  # camera index -> (rig, (RtxCamera, CameraSensor) of its depth sensor, or None for "same" and "warp")
    if femto is not None:
        fgeo = depth_model_module.geometry(femto.mode)
        flocal = depth_model_module.sensor_local(femto)
        for i, c in enumerate(cameras):
            rig = femto.rig(c["id"])
            if rig is None or rig.geometry != "sensor":  # same and warp: from the camera's own depth, no extra render
                if rig is not None:
                    femto_rigs[i] = (rig, None)
                continue
            fp, fq = depth_model_module.compose(nominal[i], flocal)
            fattrs = {"focalLength": APERTURE_MM * fgeo.render_f / fgeo.render_width, "horizontalAperture": APERTURE_MM,
                      "verticalAperture": APERTURE_MM * fgeo.render_height / fgeo.render_width, "clippingRange": Gf.Vec2f(0.05, 10.0)}
            fcam = RtxCamera(f"/World/Cameras/{prim_name('Femto', c['id'])}", positions=[list(fp)], orientations=[list(fq)],
                             attributes=fattrs)
            femto_rigs[i] = (rig, (fcam, CameraSensor(fcam, resolution=(fgeo.render_height, fgeo.render_width),
                                                      annotators=["rgb", "distance_to_image_plane"])))
        print(f"[render] depth model {femto.name} ({args.depth_model}, sha256 {femto.sha256[:12]}): "
              + "; ".join(f"{r.camera} {r.geometry} {list(r.streams)}" for r, _ in femto_rigs.values())
              + (f"; renders {fgeo.render_width}x{fgeo.render_height} at f {fgeo.render_f:.1f} px for {femto.mode.width}x{femto.mode.height}"
                 if any(sn is not None for _, sn in femto_rigs.values()) else "; no extra render")
              + (", and every view camera's depth (same)" if femto.views else ""), flush=True)
    app_utils.play(commit=True)  # sensors deliver only while the timeline plays; with Physics at "none" nothing steps

    def read(sensor, name):
        data, info = sensor.get_data(name)
        if data is None:
            return None, info
        a = data.numpy() if hasattr(data, "numpy") else np.asarray(data)
        return (a[..., 0] if a.ndim == 3 and a.shape[-1] == 1 else a), info

    for k in range(600):
        RenderingManager.render()
        if read(sensors[lag_i][1], "rgb")[0] is not None and k > 5:
            break

    # --- the render lag --------------------------------------------------------------------------------------------
    head_cam, head_sensor = sensors[lag_i]
    hp, hq = (np.asarray(x.numpy() if hasattr(x, "numpy") else x, float).reshape(-1) for x in head_cam.get_world_poses())
    hrot = np.array([[1 - 2 * (hq[2] ** 2 + hq[3] ** 2), 2 * (hq[1] * hq[2] - hq[0] * hq[3]), 2 * (hq[1] * hq[3] + hq[0] * hq[2])],
                     [2 * (hq[1] * hq[2] + hq[0] * hq[3]), 1 - 2 * (hq[1] ** 2 + hq[3] ** 2), 2 * (hq[2] * hq[3] - hq[0] * hq[1])],
                     [2 * (hq[1] * hq[3] - hq[0] * hq[2]), 2 * (hq[2] * hq[3] + hq[0] * hq[1]), 1 - 2 * (hq[1] ** 2 + hq[2] ** 2)]])
    s0 = specs[lag_i]

    def project(x):
        xc = hrot.T @ (np.asarray(x, float) - hp[:3])
        if xc[2] >= -1e-6:
            return None
        return s0["cx"] + s0["fx"] * xc[0] / -xc[2], s0["cy"] - s0["fy"] * xc[1] / -xc[2]

    lag, agree, samples = args.lag, 1.0, []
    if args.lag < 0:
        # On the table, in that camera's view, with the scene's objects moved a kilometre down so none hides it. Moved, not
        # hidden: hiding them and drawing them again lost their mask labels (docs/adr/0038 "A, masks").
        objects_away = UsdGeom.Xformable(stage.GetPrimAtPath(f"{IsaacWorld.ROOT}/Objects")).AddTranslateOp(
            UsdGeom.XformOp.PrecisionDouble, "lagAway")
        objects_away.Set(Gf.Vec3d(0.0, 0.0, -1000.0))
        history = []
        top = scene.table.top
        for k in range(90):
            pos = (0.35 + 0.4 * ((k * 7) % 11) / 10, -0.3 + 0.6 * ((k * 3) % 7) / 6, top + LAG_CUBE / 2 + 0.001)
            cube_t.Set(Gf.Vec3d(*pos))
            history.append(pos)
            render_frame()  # as the frames are rendered: the lag is in frames of subframes
            seg, info = read(head_sensor, "semantic_segmentation")
            ids = {v.get("class"): int(i) for i, v in ((info or {}).get("idToLabels") or {}).items()}
            if seg is None or "lag_cube" not in ids:
                continue
            vv, uu = np.nonzero(seg == ids["lag_cube"])
            if len(uu) < 30:
                continue
            centre = (uu.mean() + 0.5, vv.mean() + 0.5)
            best = None
            for j in range(min(4, k + 1)):
                pr = project(history[k - j])
                if pr is not None:
                    e = math.hypot(pr[0] - centre[0], pr[1] - centre[1])
                    if best is None or e < best[0]:
                        best = (e, j)
            if best is not None and best[0] < 8:
                samples.append(best[1])
        objects_away.Set(Gf.Vec3d(0.0, 0.0, 0.0))
        lag, agree = estimate_lag(samples)
        if lag is None:
            print("[render] warning: the render lag could not be measured (the cube was never seen); using 2", flush=True)
            lag = 2
    UsdGeom.Imageable(cube).MakeInvisible()
    cube_t.Set(Gf.Vec3d(0.0, 0.0, -5.0))
    print(f"[render] Isaac Sim {version('isaacsim')}; render lag {lag} frame(s) ({agree:.1%} of {len(samples)} samples); "
          f"{len(moving)} moving links", flush=True)

    # --- the cameras' poses, for the recording ----------------------------------------------------------------------
    # A camera that stands still: its pose in the robot's base frame. A camera on a link: its pose in that link's URDF
    # frame, as Isaac rendered it (the robot is still at its rest pose, every joint 0), so a reader poses it at every
    # frame from the frame's state by forward kinematics (docs/adr/0032 amendment 3).
    camera_poses = []
    sight = []  # (each camera's place in the room, how far it sees plus how far it may move): out_of_sight
    for (cam, _), c in zip(sensors, specs):
        cp, cq = (np.asarray(x.numpy() if hasattr(x, "numpy") else x, float).reshape(-1) for x in cam.get_world_poses())
        at = (tuple(float(v) for v in cp[:3]), tuple(float(v) for v in cq[:4]))
        sight.append((at[0], c["far"] + (SIGHT_MOUNTED_M if c["mount"] else SIGHT_STILL_M)))
        if c["mount"]:
            local_p, local_q = relative_pose(kinematics.link_pose(joints, {}, c["mount"]), at)
            camera_poses.append((*local_p, *local_q))
        else:
            camera_poses.append((*at[0], *at[1]))
    if view_spec is not None:
        sight.append(views_module.sight(view_spec))  # every place a view camera can be drawn, and how far it sees
    # What CM records: each camera's pose in force this change. Without an appearance section, the poses above; with one,
    # those moved by the change's jitter (apply_jitter).
    camera_used = list(camera_poses)
    jitters = [appearance_module.NO_JITTER] * len(specs)

    # --- backdrops: one seeded pair at start-up and after every recorded session (docs/adr/0032 decision 4) ------------
    backdrop = {"change": -1, "images": {}, "settle_until": -1}  # images: quad id -> manifest entry
    used_this_session = []
    room = {"hdri": None, "yaw": 0.0, "intensity": 0.0, "base": 0.0, "settle": 0, "trace": [], "brightness": 0.0, "gains": {}}
    worn = {}  # object id -> texture it wears this change (docs/adr/0037 amendment 5)
    looks_worn = {}  # surface id or object name -> the look it wears this change ("Surfaces and flat clutter")

    # --- each take's look (docs/adr/0038 decision 5): drawn at every change, only with an appearance section ------------
    lighting_now = {"draw": None}  # this change's appearance.Lighting
    colours_now = {}  # scanned object id -> (how its materials were changed, its appearance.ObjectColour as applied)
    appearance_ready = threading.Event()  # set once a change's look is all in force: a session's preamble waits for it
    key_reference = appearance_module.key_reference(scene)

    def apply_colours() -> None:
        colours_now.clear()
        for oid, targets in colour_targets.items():
            if targets:
                drawn = appearance_module.object_colour(look.objects, backdrop_seed, backdrop["change"], oid)
                colours_now[oid] = appearance_module.apply_colour(targets, drawn)

    def apply_jitter() -> None:
        """Every camera moved by this change's jitter. A room camera is moved where Isaac renders it; a mounted camera's
        pose in its link's frame, which the loop composes with the link every frame, is moved. CM records the start-up
        pose (as Isaac rendered it) moved by the same jitter."""
        for i, c in enumerate(specs):
            mounted = bool(c["mount"])
            j = appearance_module.camera_jitter(look.jitter_for(mounted), backdrop_seed, backdrop["change"], c["id"])
            jitters[i] = j
            p, q = appearance_module.jittered((camera_poses[i][:3], camera_poses[i][3:]), j)
            camera_used[i] = (*p, *q)
            if mounted:
                local = appearance_module.jittered(nominal[i], j)
                riding[riding_of[i]][2] = local
                # Now as well, so the camera meters its exposure where it will record from (the arm at rest between takes).
                wp, wq = compose(kinematics.link_pose(joints, state_values, c["mount"]), local)
                sensors[i][0].set_world_poses(positions=[list(wp)], orientations=[list(wq)])
                continue
            cam = sensors[i][0]
            np_, nq = appearance_module.jittered(nominal[i], j)
            cam.set_world_poses(positions=[list(np_)], orientations=[list(nq)])
            if femto_rigs.get(i, (None, None))[1] is not None:  # its depth sensor moves with it (docs/adr/0039)
                fp, fq = depth_model_module.compose((np_, nq), depth_model_module.sensor_local(femto))
                femto_rigs[i][1][0].set_world_poses(positions=[list(fp)], orientations=[list(fq)])
            cp, cq = (np.asarray(x.numpy() if hasattr(x, "numpy") else x, float).reshape(-1) for x in cam.get_world_poses())
            # Isaac keeps a pose in float32: it reads back within about 1e-4 mm and 1e-5 degrees. (Measured as twice the arc cosine
            # of a dot product, the same pose read back 0.02 degrees off on the twin; appearance.turn_deg measures it properly.)
            off_mm = 1000.0 * math.dist(cp[:3], p)
            off_deg = appearance_module.turn_deg(cq[:4], q)
            if off_mm > 0.01 or off_deg > 0.001:
                print(f"[render] warning: camera {c['id']} reads back {off_mm:.3f} mm and {off_deg:.4f} deg from the pose CM records "
                      f"(the start-up pose moved by the jitter)", flush=True)

    views_now: List = []  # this change's views_module.View, one per view camera
    view_change = {"frame": 0, "gains": {}, "luts": [None] * len(view_sensors)}

    def apply_views(frame_now: int) -> None:
        """This change's view cameras (docs/adr/0038 "V, views"): drawn from the seed and the change, each camera's field of view
        set and its pose (a moving one's loop at its start; the loop then moves it every frame)."""
        drawn = views_module.draw(view_spec, view_geo, backdrop_seed, backdrop["change"])
        views_now[:] = drawn
        view_change["frame"] = frame_now
        view_change["gains"] = {}
        view_change["luts"] = [None] * len(view_sensors)
        for v, (cam, _, path) in zip(drawn, view_sensors):
            UsdGeom.Camera(stage.GetPrimAtPath(path)).GetFocalLengthAttr().Set(
                float(APERTURE_MM / (2 * math.tan(math.radians(v.hfov) / 2))))
            vp, vq = views_module.pose_at_frame(v, 0, fps)
            cam.set_world_poses(positions=[list(vp)], orientations=[list(vq)])
        fell = [v.id for v in drawn if v.attempts == views_module.FALLBACK]
        print(f"[render] views (change {backdrop['change']}): " + "; ".join(
            f"{v.id} {v.mode} az {v.azimuth:.0f} el {v.elevation:.0f} d {v.distance:.2f} m hfov {v.hfov:.0f} ({v.attempts} draws)"
            for v in drawn) + (f"; warning: no draw passed every rule for {fell}" if fell else ""), flush=True)
        for v in drawn:
            if v.broken:  # a fixed view the spec placed: warned, recorded in VW, never moved
                print(f"[render] warning: fixed view {v.id} at {v.position} breaks the view rules {list(v.broken)}; kept where the "
                      f"spec puts it", flush=True)

    def view_records() -> List[tuple]:
        """VS and every camera's VW for this change (trainer/contract/SESSION_FORMAT.md); none without views."""
        if view_spec is None or not views_now:
            return []
        out = [("VS", *views_module.vs_fields(view_spec, backdrop_seed, backdrop["change"]))]
        for v in views_now:
            out.append(("VW", *views_module.vw_fields(view_spec, v, backdrop["change"], view_change["gains"].get(v.id, 1.0))))
        return out

    def femto_records() -> List[tuple]:
        """FM, one per modelled stream (docs/adr/0039, trainer/contract/SESSION_FORMAT.md); none without --depth-model. The
        depth sensor of a camera (geometry sensor) stands at the model's extrinsic from the pose CM records, in CM's frame."""
        if femto is None:
            return []
        out, dm = [], depth_model_module
        seed, change = backdrop_seed, backdrop["change"]
        for i, (rig, sensor) in sorted(femto_rigs.items()):
            c, pose = specs[i], camera_used[i]
            frame_kind = "mount" if c["mount"] else "base"
            cm_intr = {k: c[k] for k in ("width", "height", "fx", "fy", "cx", "cy")}
            if rig.geometry == "same":
                out.append(("FM", *dm.fm_fields(femto, rig, dm.STREAM, cm_intr, pose, frame_kind, seed, change, (c["height"], c["width"]))))
                continue
            fp, fq = dm.compose((pose[:3], pose[3:]), dm.sensor_local(femto))
            shape = (femto.mode.height, femto.mode.width)
            for st in rig.streams:
                if st == dm.STREAM:
                    out.append(("FM", *dm.fm_fields(femto, rig, st, dm.raw_intrinsics(femto.mode), (*fp, *fq), frame_kind, seed, change, shape)))
                else:
                    out.append(("FM", *dm.fm_fields(femto, rig, st, cm_intr, pose, frame_kind, seed, change, shape)))
        if femto.views and view_spec is not None and "depth" in view_spec.record:
            for v in views_now:
                p, q = v.centre_pose()
                rig = dm.Rig(v.id, "same", (dm.STREAM,), False)
                out.append(("FM", *dm.fm_fields(femto, rig, dm.STREAM, {"width": v.width, "height": v.height, **v.intrinsics},
                                                (*p, *q), "base", seed, change, (v.height, v.width))))
        return out

    def femto_jobs(i: int, frame_no: int, dep, rgb) -> Dict[str, tuple]:
        """Camera i's modelled streams this frame (docs/adr/0039), as jobs the encode threads finish (depth_model.finish).
        Copies of the arrays read: Isaac may reuse its buffers before a job runs."""
        dm = depth_model_module
        rig, sensor = femto_rigs[i]
        c = specs[i]
        if rig.geometry == "same":  # the camera's own exact depth and colour
            if dep is None:
                return {}
            fr = dm.same_frame(femto, rig.mask, c["id"], c, backdrop_seed, backdrop["change"], frame_no)
            return {f"{c['id']}.{dm.STREAM}": ("femto", dm.Job(femto, fr, np.array(dep, np.float32), rgb), 0)}
        if rig.geometry == "warp":  # the camera's own exact depth and colour, moved into the depth sensor's raw grid off this thread
            if dep is None:
                return {}
            fr = dm.sensor_frame(femto, c["id"], backdrop_seed, backdrop["change"], frame_no)
            fdep = np.array(dep, np.float32)
            return {f"{c['id']}.{st}": ("femto", dm.Job(femto, fr, fdep, rgb, warp_from=c, aligned_to=c if st == dm.ALIGNED else None), 0)
                    for st in rig.streams}
        fdep, _ = read(sensor[1], "distance_to_image_plane")
        if fdep is None:
            session_record("FD", time.monotonic_ns(), frame_no, f"{c['id']}.{dm.STREAM}-no-image")
            return {}
        frgb = read(sensor[1], "rgb")[0] if femto.reflectance["source"] == "luminance" else None
        fdep = np.array(fdep, np.float32)
        frgb = None if frgb is None else np.array(frgb[..., :3], np.uint8)
        fr = dm.sensor_frame(femto, c["id"], backdrop_seed, backdrop["change"], frame_no)
        return {f"{c['id']}.{st}": ("femto", dm.Job(femto, fr, fdep, frgb, raw=True, aligned_to=c if st == dm.ALIGNED else None), 0)
                for st in rig.streams}

    def femto_view_job(v, frame_no: int, dep, rgb) -> Dict[str, tuple]:
        """A view camera's modelled depth (geometry same, no illumination mask; docs/adr/0039), with --depth-model's views."""
        if femto is None or not femto.views or not depth_model_module.due(femto, frame_no):
            return {}
        dm = depth_model_module
        fr = dm.same_frame(femto, False, v.id, {"width": v.width, "height": v.height, **v.intrinsics}, backdrop_seed,
                           backdrop["change"], frame_no)
        return {f"{v.id}.{dm.STREAM}": ("femto", dm.Job(femto, fr, np.array(dep, np.float32), rgb), 0)}

    def apply_lighting() -> None:
        """This change's light: every scene light's colour temperature, and the key light's direction, strength, size and
        colour. The metering that follows (settle_room) aims at the drawn exposure."""
        lt = appearance_module.lighting(look.lighting, backdrop_seed, backdrop["change"], key_reference)
        lighting_now["draw"] = lt
        if lt.kelvin is not None:
            for light in scene_lights:
                light.CreateEnableColorTemperatureAttr().Set(True)
                light.CreateColorTemperatureAttr().Set(float(lt.kelvin))
        if key_light is not None and lt.key is not None:
            key_light.GetIntensityAttr().Set(float(lt.key.intensity))
            key_light.GetAngleAttr().Set(float(lt.key.angle_deg))
            key_orient.Set(Gf.Quatf(*lt.key.orientation()))
            key_light.CreateEnableColorTemperatureAttr().Set(lt.key.kelvin is not None)
            if lt.key.kelvin is not None:
                key_light.CreateColorTemperatureAttr().Set(float(lt.key.kelvin))

    def appearance_records() -> List[tuple]:
        """LT, CJ and OA for this change (trainer/contract/SESSION_FORMAT.md), for the parts the section has."""
        out: List[tuple] = []
        if look is None:
            return out
        if look.lighting is not None and lighting_now["draw"] is not None:
            out.append(("LT", backdrop["change"], *appearance_module.lt_fields(lighting_now["draw"])))
        if look.room is not None or look.mounted is not None:
            out.append(("CJ", backdrop["change"], appearance_module.cj_items([(c["id"], j) for c, j in zip(specs, jitters)])))
        if look.objects is not None:
            out.append(("OA", backdrop["change"], appearance_module.oa_items(colours_now)))
        return out

    def metering_target() -> Optional[float]:
        """The brightness the metering aims for: the change's drawn exposure, else the environment's targetBrightness."""
        lt = lighting_now["draw"]
        if lt is not None and lt.exposure is not None:
            return lt.exposure
        return env["targetBrightness"] if env is not None else None

    def change_materials() -> None:
        worn.clear()
        for index, o in enumerate(scene.objects):
            sh = mat_shaders.get(o.id)
            if sh is None:
                continue
            tex = materials_module.pick(textures, mats["classes"][o.shape], backdrop_seed, backdrop["change"], o.id)
            if tex is not None:
                wear(sh, tex, tiling(tex["sizeM"], mats["tileScale"]))
                worn[o.id] = tex
        drawn = {}
        for name, ids in look_choices.items():  # each surface and looked object its own draw, by the looks' weights
            draw = materials_module.surface_look if name in surface_ids else materials_module.object_look
            drawn[name] = draw(mats["looks"], ids, backdrop_seed, backdrop["change"], name)
            wear_look(look_shaders[name], mats["looks"][drawn[name]])
        looks_worn.clear()  # the writer thread's preamble reads it: refilled only once the new looks are on
        looks_worn.update(drawn)

    def lk_items():
        return [[name, lid] for name, lid in sorted(looks_worn.items())]

    clutter_root = "/World/Clutter"

    def rebuild_clutter() -> None:
        """This change's flat clutter (clutter.draw), built afresh under /World/Clutter: a mesh per piece, a sheet wearing its
        texture by its own texture coordinates and tinted, a cable or bag a plain plastic, each labelled ``clutter``.
        ``clutter_now`` (which the writer thread's preamble reads) takes the new pieces in one go, once they are built."""
        if stage.GetPrimAtPath(clutter_root):
            stage.RemovePrim(clutter_root)
        if clut is None:
            clutter_now[:] = []
            return
        built = []
        UsdGeom.Xform.Define(stage, clutter_root)
        for n, piece in enumerate(clutter_module.draw(clut, backdrop_seed, backdrop["change"])):
            geo = clutter_module.mesh(piece, scene.table.top)
            m = UsdGeom.Mesh.Define(stage, f"{clutter_root}/{prim_name('c', f'{n:02d}_{piece.kind}')}")
            m.CreatePointsAttr([Gf.Vec3f(*v) for v in geo.points])
            m.CreateFaceVertexCountsAttr(geo.counts)
            m.CreateFaceVertexIndicesAttr(geo.indices)
            m.CreateNormalsAttr([Gf.Vec3f(*v) for v in geo.normals])
            m.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
            m.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
            m.CreateDoubleSidedAttr(True)
            mtl, sh = omnipbr(f"{clutter_root}/Looks/{prim_name('m', str(n))}", project=False)
            if piece.texture:
                st = UsdGeom.PrimvarsAPI(m).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
                st.Set([Gf.Vec2f(*v) for v in geo.st])
                wear(sh, tex_by_id[piece.texture], tiling(tex_by_id[piece.texture]["sizeM"]))  # its coordinates are metres
                sh.CreateInput("diffuse_tint", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*piece.colour))
            else:
                sh.CreateInput("diffuse_color_constant", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*piece.colour))
                sh.CreateInput("reflection_roughness_constant", Sdf.ValueTypeNames.Float).Set(0.5 if piece.roughness is None else piece.roughness)
                sh.CreateInput("reflectionroughness_texture_influence", Sdf.ValueTypeNames.Float).Set(0.0)
            UsdShade.MaterialBindingAPI.Apply(m.GetPrim()).Bind(mtl)
            label(m.GetPrim(), "clutter")
            built.append(piece)
        clutter_now[:] = built
    camera_luts = [None] * len(specs)  # each camera's own exposure, locked per room (docs/adr/0037 decision 2)
    rooms_this_session = []

    def change_room() -> bool:
        """The next room on the dome (docs/adr/0037 decision 2); True if the dome changed and must settle."""
        if env is None or not hdris:
            return False
        hdri, yaw = environments_module.pick(hdris, backdrop_seed, backdrop["change"], env["yawDeg"])
        intensity = environments_module.dome_intensity(env["meanRadiance"], hdri)
        env_dome.GetTextureFileAttr().Set(os.path.join(env_root, hdri["file"]))
        env_dome.GetIntensityAttr().Set(intensity)
        rx, ry, rz = env["rotateXYZDeg"]
        env_rotate.Set(Gf.Vec3f(rx, ry, rz + yaw))
        room.update(hdri=hdri, yaw=yaw, intensity=round(intensity, 3), base=intensity, settle=0, trace=[], brightness=0.0)
        rooms_this_session.append(hdri)
        return True

    def en_fields():
        h = room["hdri"] or {}
        return (time.monotonic_ns(), backdrop["change"], backdrop_seed, h.get("id", ""), h.get("sha256", ""), room["yaw"],
                room["intensity"], room["settle"], room["brightness"],
                [[c["id"], room["gains"].get(c["id"], 1.0)] for c in specs])

    def change_backdrop(frame_now: int) -> None:
        """The next change: backdrop, room, materials, clutter and, with an appearance section, the take's look. A session's
        preamble waits until it is all in force (appearance_ready), so its records describe the frames it holds."""
        try:
            _change_backdrop(frame_now)
        finally:
            if not want_backdrop_change:  # another session closed meanwhile: its change comes next, and the wait goes on
                appearance_ready.set()

    def _change_backdrop(frame_now: int) -> None:
        backdrop["change"] += 1
        if look is not None and look.objects is not None:
            apply_colours()  # first: the materials it changes have the rest of the change to take
        change_materials()
        session_record("MT", backdrop["change"], [[oid, t["id"]] for oid, t in sorted(worn.items())])
        if looks_worn:
            session_record("LK", backdrop["change"], lk_items())
        rebuild_clutter()  # before the room settles: the cameras meter the table as it will be recorded
        if clutter_all is not None:
            session_record("CL", backdrop["change"], clutter_module.cl_items(clutter_now))
        if look is not None:
            if look.room is not None or look.mounted is not None:
                apply_jitter()  # before the room settles: each camera meters its own exposure where it now is
            if look.lighting is not None:
                apply_lighting()  # before the room settles: the metering corrects the dome with this light on
            for record in appearance_records():
                session_record(*record)
        if view_spec is not None:
            apply_views(frame_now)  # before the room settles: each view meters its own exposure where it now is
        if change_room():
            settle_room()
            session_record("EN", *en_fields())
        for record in view_records():  # after the metering, which gives each view its gain
            session_record(*record)
        if not quads:
            backdrop["images"] = {}
            backdrop["settle_until"] = frame_now + lag + 1
            return
        if len(images) < len(quads):
            backdrop["images"] = {}  # too few images fetched: plain surfaces, and no screens
            for mesh in quad_meshes.values():
                UsdGeom.Imageable(mesh).MakeInvisible()
            return
        picked = backdrops_module.pick(images, backdrop_seed, backdrop["change"], len(quads))
        backdrop["images"] = {qid: img for (qid, _, _), img in zip(quads, picked)}
        for qid, img in backdrop["images"].items():
            quad_files[qid].Set(os.path.join(root_dir, img["file"]))
        backdrop["settle_until"] = frame_now + lag + 1  # a new texture shows within the render lag (the spike: 2 frames)
        session_record("BK", *bk_fields())
        used_this_session.extend(backdrop["images"].values())

    def bk_fields():
        return (time.monotonic_ns(), backdrop["change"], backdrop_seed,
                [[qid, img["sha256"], img["imageId"]] for qid, img in backdrop["images"].items()])

    # --- recording --------------------------------------------------------------------------------------------------
    session = None
    want_backdrop_change = []
    world_snapshot = {"sensed": 0, "revision": -1, "objects": []}
    # Each object's size factor (docs/adr/0034 amendment 6), from the bridge's SIZES: applied to the renderer's copy and recorded.
    world_sizes = {"revision": -1, "sizes": [[o.id, 1.0] for o in scene.objects]}
    streams = [f"{c['id']}.{st}" for c in specs for st in c["record"]]
    if view_spec is not None:
        streams += [f"view{k}.{st}" for k in range(view_spec.count) for st in view_spec.record]
    # docs/adr/0039 (none without --depth-model); a view camera gets one only if it records depth
    streams += depth_model_module.streams(femto, [f"view{k}" for k in range(view_spec.count)]
                                          if view_spec is not None and "depth" in view_spec.record else [])
    scene_sha = hashlib.sha256(open(args.scene, "rb").read()).hexdigest()

    def session_record(tag, *fields):
        if session is not None:
            session.record(tag, *fields)

    def preamble():
        looks.opened()  # first: no change is released between sessions while this one is open (LookGroup)
        # With an appearance section, a session that opens while a change is pending or under way (the one before closed in
        # the same poll of the control file) waits for it: its CM, LT, CJ and OA must be the change its frames show.
        if (look is not None or view_spec is not None) and not appearance_ready.wait(APPEARANCE_WAIT_S):
            print(f"[render] warning: a session opened while a change had not finished after {APPEARANCE_WAIT_S:.0f} s; its "
                  f"preamble describes the change as it stands", flush=True)
        used_this_session.clear()
        used_this_session.extend(backdrop["images"].values())
        rooms_this_session.clear()
        if room["hdri"] is not None:
            rooms_this_session.append(room["hdri"])
        out = [("IV", version("isaacsim"), fps, args.record_every, lag, round(agree, 4), len(samples)),
               ("RX", args.rtx_renderer, args.anti_aliasing, args.subframes, 1 if args.motion_blur else 0, args.samples_per_pixel),
               ("SC", scene.name, scene_sha)]
        for c, pose in zip(specs, camera_used):
            out.append(("CM", c["id"], c["width"], c["height"], round(c["fx"], 6), round(c["fy"], 6), c["cx"], c["cy"], c["near"],
                        c["far"], *[round(v, 7) for v in pose], c["mount"], [[st] for st in c["record"]],
                        "mount" if c["mount"] else "base"))
        out.append(("ID", [[v, k] for k, v in sorted(table.items(), key=lambda kv: kv[1])]))
        out.append(("BK", *bk_fields()))
        if env is not None:
            out.append(("EN", *en_fields()))
        if worn:
            out.append(("MT", backdrop["change"], [[oid, t["id"]] for oid, t in sorted(worn.items())]))
        if looks_worn:
            out.append(("LK", backdrop["change"], lk_items()))
        if clutter_all is not None:
            out.append(("CL", backdrop["change"], clutter_module.cl_items(clutter_now)))
        out.extend(appearance_records())  # none without an appearance section
        out.extend(view_records())  # none without views
        out.extend(femto_records())  # none without --depth-model
        if world_snapshot["objects"]:
            out.append(("OL", world_snapshot["sensed"], world_snapshot["revision"], world_snapshot["objects"]))
        out.append(("SZ", max(0, world_sizes["revision"]), world_sizes["sizes"]))
        return out

    def final_files(directory):
        seen, items = set(), []
        for e in used_this_session:
            if e["sha256"] not in seen:
                seen.add(e["sha256"])
                items.append({k: e[k] for k in ("sha256", "imageId", "license", "author", "authorProfileUrl", "title",
                                                 "landingUrl", "source", "url", "width", "height")})
        doc = {"format": "teleop-backdrops-used", "version": 1, "license": backdrops_module.CC_BY_2, "images": items}
        out = {"backdrops.json": (json.dumps(doc, indent=1, sort_keys=True) + "\n").encode("utf-8")}
        if env is not None:
            seen, rooms = set(), []
            for e in rooms_this_session:
                if e["sha256"] not in seen:
                    seen.add(e["sha256"])
                    rooms.append({k: e[k] for k in ("id", "sha256", "name", "authors", "license", "source", "url", "landingUrl",
                                                     "width", "height", "meanLuminance")})
            # Every texture the shapes, the surfaces' looks and the clutter wore; one made here says so in its source.
            used = {t["id"]: t for t in worn.values()}
            used.update({mats["looks"][lid]["texture"]: tex_by_id[mats["looks"][lid]["texture"]] for lid in looks_worn.values()})
            used.update({c.texture: tex_by_id[c.texture] for c in clutter_now if c.texture})
            credits = [{"id": t["id"], "class": t.get("class", ""), "name": t.get("name", ""), "authors": t.get("authors", []),
                        "license": t.get("license", ""), "landingUrl": t.get("landingUrl", ""), "sizeM": t.get("sizeM"),
                        "source": t.get("source", "Poly Haven (polyhaven.com)")} for t in sorted(used.values(), key=lambda t: t["id"])]
            doc = {"format": "teleop-environments-used", "version": 1, "license": environments_module.CC0,
                   "meanRadiance": env["meanRadiance"], "hdris": rooms, "textures": credits}
            out["environment.json"] = (json.dumps(doc, indent=1, sort_keys=True) + "\n").encode("utf-8")
        if view_spec is not None:
            out["views.json"] = views_module.views_json(view_spec, os.path.basename(args.views) if args.views else "scene file")
        if femto is not None:
            out["depth_model.json"] = depth_model_module.model_json(femto, os.path.basename(args.depth_model))
        return out

    looks = LookGroup(args.record_control)  # which closed session brings the next change (a replay group shares one)

    def change_due(why) -> None:
        """The next change asked for (under looks' lock): with an appearance section or views, a session that opens before it
        is done waits in its preamble."""
        if look is not None or view_spec is not None:
            appearance_ready.clear()
        want_backdrop_change.append(why)

    def on_closed(directory) -> None:
        """After a session's trailer (the writer thread): the next change is due, unless the next session is to keep this
        one's look (keep_look, a replay to follow; LookGroup.released brings the change if none does)."""
        outcome = looks.closed(then=lambda: change_due(directory))
        if outcome == "keep":
            print(f"[render] the next session keeps this one's look (change {backdrop['change']}): {KEEP_LOOK_FILE} is there", flush=True)
        elif outcome == "forced":
            print(f"[render] warning: {KEEP_LOOK_FILE} is still there after {KEEP_LOOK_MAX} sessions kept one look; changing anyway",
                  flush=True)

    if args.record_control:
        if agree < 0.995 or not samples and args.lag < 0:
            print(f"[render] warning: not recording: the render lag agreed in {agree:.1%} of {len(samples)} samples (needs 99.5%)", flush=True)
        else:
            from .isaac_session import IsaacSession
            session = IsaacSession(args.record_control, streams, preamble=preamble, final_files=final_files,
                                   on_closed=on_closed, min_free_bytes=int(args.min_free_gb * 1024 ** 3),
                                   poll_seconds=0.1)  # frames after RobotHost closes a session have no QS: keep that tail short
            print(f"[render] recording {', '.join(streams)} every {args.record_every} frame(s) into the sessions {args.record_control} names", flush=True)
    recorder = ThreadPoolExecutor(max_workers=1, thread_name_prefix="record")
    record_pending = [0]
    record_lock = threading.Lock()
    record_skipped = [0]

    # With view cameras, a frame's streams are encoded on a pool of threads (Pillow and OpenCV let go of the GIL while they
    # encode): one thread spends about 18 ms a frame on the scene's three cameras, and a 1280x720 view adds about 24 ms.
    encode_pool = ThreadPoolExecutor(max_workers=4, thread_name_prefix="encode") if view_spec is not None else None
    if encode_pool is None and femto is not None:  # the depth model (docs/adr/0039) runs there too: ~21 ms a camera's frame
        encode_pool = ThreadPoolExecutor(max_workers=4, thread_name_prefix="encode")

    def encode_one(item):
        import cv2

        name, (kind, a, quality) = item
        if kind == "femto":  # docs/adr/0039: the modelled depth, made here off the render thread, then a 16-bit PNG
            a = depth_model_module.finish(a)
        if kind == "rgb":
            buf = io.BytesIO()
            Image.fromarray(a).save(buf, "JPEG", quality=quality)
            return name, buf.getvalue()
        ok, enc = cv2.imencode(".png", a)
        return name, enc.tobytes() if ok else None

    def encode_and_record(frame_no, sensed, flags, arrays):
        try:
            encoded = encode_pool.map(encode_one, list(arrays.items())) if encode_pool is not None else map(encode_one, arrays.items())
            blobs = {name: blob for name, blob in encoded if blob is not None}
            if session is not None:
                session.frame(frame_no, sensed, flags, blobs)
        finally:
            with record_lock:
                record_pending[0] -= 1

    # --- streaming -------------------------------------------------------------------------------------------------
    stop = []
    signal.signal(signal.SIGTERM, lambda *_: stop.append(True))
    signal.signal(signal.SIGINT, lambda *_: stop.append(True))
    encoders = [ThreadPoolExecutor(max_workers=1, thread_name_prefix=f"jpeg-{s['id']}") for s in specs]
    pending = [0] * len(specs)
    skipped = [0] * len(specs)
    pending_lock = threading.Lock()

    def encode_and_send(i: int, rgb, capture: int) -> None:
        try:
            buf = io.BytesIO()
            Image.fromarray(rgb).save(buf, "JPEG", quality=specs[i]["quality"])
            feeds[i].offer(buf.getvalue(), capture, specs[i]["width"], specs[i]["height"])
        finally:
            with pending_lock:
                pending[i] -= 1

    stamps = Stamps()
    frame_values: deque = deque(maxlen=16)  # the joint values posed at each frame, for the VQ records
    state_sensed, state_values = camwire.UNSET, {}

    def settle_room() -> None:
        """Render the pose again, unrecorded, until the new room shows: the dome's texture loads in the background, so the
        frames right after a change can still show the old room or none (measured on the 5090, docs/adr/0037). Every
        render is stamped as posed, so the lag's frame association holds. Between sessions, so nothing recorded waits."""
        trace = room["trace"]

        def until_settled():
            start = len(trace)
            for _ in range(max(0, args.environment_settle_max)):
                stamps.posed(state_sensed)
                frame_values.append(state_values)
                render_frame()
                rgb, _ = read(sensors[lag_i][1], "rgb")
                if rgb is not None:
                    trace.append(round(float(np.asarray(rgb[::8, ::8, :3], np.float32).mean()), 2))
                if settled(trace[start:], at_least=lag + 3):
                    return True
            return False

        ok = until_settled()
        steps = []
        target = metering_target()  # the environment's targetBrightness, or the change's drawn exposure (appearance)
        # The camera's auto-exposure (docs/adr/0037 decision 2): meter the still camera's image, set the dome toward the
        # target, settle again; a few steps at most, and within METER_RANGE of the luminance-normalised intensity.
        while ok and target is not None and trace and abs(trace[-1] - target) > METER_TOLERANCE and len(steps) < METER_STEPS:
            new = metered_intensity(room["intensity"], room["base"], trace[-1], target)
            if abs(new - room["intensity"]) < 1e-3 * room["intensity"]:
                break  # at the edge of the range
            steps.append(round(new))
            room["intensity"] = round(new, 3)
            env_dome.GetIntensityAttr().Set(new)
            ok = until_settled()
        room["settle"] = len(trace)
        room["brightness"] = trace[-1] if trace else 0.0
        # Every other camera meters its own image, as its own auto-exposure would, and keeps that gain for the session (the
        # arm is at rest between takes, so a wrist camera meters its rest view). The still camera the dome was set by keeps 1.
        room["gains"] = {}
        for i, (_, sensor) in enumerate(sensors):
            camera_luts[i] = None
            if i == lag_i or target is None:
                continue
            rgb, _ = read(sensor, "rgb")
            if rgb is None:
                continue
            g = round(camera_gain(float(np.asarray(rgb[::8, ::8, :3], np.float32).mean()), target), 3)
            room["gains"][specs[i]["id"]] = g
            camera_luts[i] = exposure_lut(g)
        for k, (_, sensor, _) in enumerate(view_sensors):  # each view camera meters its own, as the others (VW's gain)
            if target is None:
                break
            rgb, _ = read(sensor, "rgb")
            if rgb is None:
                continue
            g = round(camera_gain(float(np.asarray(rgb[::8, ::8, :3], np.float32).mean()), target), 3)
            view_change["gains"][f"view{k}"] = g
            view_change["luts"][k] = exposure_lut(g)
        h = room["hdri"] or {}
        print(f"[render] room {h.get('id')} (yaw {room['yaw']:.0f} deg, dome {room['base']:.0f} -> {room['intensity']:.0f} in "
              f"{len(steps)} metering step(s)): {'settled' if ok else 'NOT settled'} after {len(trace)} frames at brightness "
              f"{room['brightness']}; camera gains {room['gains']}", flush=True)

    change_backdrop(0)
    posed_values = {}  # the joint values the links were posed with at the previous frame
    states_in = worlds_in = 0
    frame_s = 1.0 / fps
    start = time.perf_counter()
    stop_at = start + args.seconds if args.seconds > 0 else None
    # perf_counter is CLOCK_MONOTONIC on Linux, as time.monotonic is: --phase puts the frames on that clock's grid, which every
    # process on the machine shares.
    mono_offset = time.perf_counter() - time.monotonic()

    def anchor(now: float) -> float:
        return now if args.phase < 0 else phased_start(now - mono_offset, frame_s, args.phase) + mono_offset

    start = anchor(start)
    if args.timing_log.endswith("/"):
        os.makedirs(args.timing_log, exist_ok=True)
    timing_log = open(timing_log_path(args), "a", buffering=1 << 16) if args.timing_log else None
    gpu_lock = open(args.gpu_lock, "a") if args.gpu_lock else None  # flock: let go by the kernel if the process dies
    if timing_log is not None:
        timing_log.write("# " + " ".join(FRAME_TIMING_FIELDS) + f" (fps {fps}, phase {args.phase:g}, idle every {args.idle_every})\n")
    report_at = start + 5.0
    frames = window_frames = recorded = 0
    for c, f in zip(specs, feeds):
        print(f"[render] camera {c['id']}: {c['width']}x{c['height']}, fx {c['fx']:.1f}, feed on UDP :{f.port}, records {c['record']}", flush=True)
    print(f"[render] backdrops: {len(images) if quads else 0} images from {root_dir}, seed {backdrop_seed}; {labelled} robot prims labelled for masks", flush=True)
    if env is not None:
        print(f"[render] rooms: {len(hdris)} HDRIs from {env_root}, mean radiance {env['meanRadiance']}, yaw {env['yawDeg']}, "
              f"hidden {env['hideSurfaces']}", flush=True)
    check_render_settings("at the start of the stream")
    # Frame pacing (item 28): how long the garbage collector holds the loop, and where each frame's time goes, every 5 s.
    gc_watch, loop = GcWatch(), LoopTimes()
    gc.callbacks.append(gc_watch)
    if args.gc_freeze:
        gc.collect()
        gc.freeze()
        print(f"[render] Python heap frozen: {gc.get_freeze_count()} objects left out of later garbage collections", flush=True)
    last_pose: Dict[int, tuple] = {}  # object id -> the pose last set on its prim: an unchanged one is not set again
    object_parked: Dict[int, bool] = {}  # object id -> whether the bridge says it is parked (on the shelf)

    # --- the mask check (docs/adr/0038 "A, masks"): every drawn object carries its own mask id --------------------------
    checks = MaskCheck(MASK_CHECK_FRAMES)
    relabel_due: Dict[int, int] = {}  # object id -> the frame its label is set again, cleared until then
    relabelled_in_take: set = set()  # objects relabelled since the take started: once each, then only reported
    check_take = {"directory": None}
    room_cameras = [i for i, c in enumerate(specs) if not c["mount"]]
    masks_recorded = any("mask" in c["record"] for c in specs)
    radii = {o.id: max(o.size) / 2 for o in scene.objects}  # at the file's size: a resized one is scaled (world_sizes)

    def relabel(oid: int, why: str) -> None:
        """Object ``oid``'s mask label cleared now and set again two frames later, so Isaac resolves it afresh."""
        clear_labels(stage, object_labels[oid])
        relabel_due[oid] = frames + 2
        relabelled_in_take.add(oid)
        print(f"[render] mask labels: object {oid} relabelled ({why})", flush=True)

    def take_started(directory: str) -> None:
        """A take's start: every object's labels as authored (put back where one was lost), then a check window."""
        relabelled_in_take.clear()
        lost = {o.id: labels_lost(stage, object_labels[o.id], f"object_{o.id}") for o in scene.objects}
        for oid, paths in lost.items():
            if paths:
                print(f"[render] warning: mask labels: object {oid} lost its label on {', '.join(paths)} in the stage; set again",
                      flush=True)
                set_labels(stage, paths, [f"object_{oid}"])
        checks.begin("take", fresh=True)

    def mask_checked() -> None:
        """A check window's end: the objects a still camera sees the centre of that no mask holds are reported (log and ML),
        and relabelled once a take."""
        placed = {oid: pose for oid, pose in last_pose.items() if object_parked.get(oid) is False}
        scale = dict((oid, f) for oid, f in world_sizes["sizes"])
        in_view = objects_in_view(placed, [(specs[i], camera_used[i], checks.depth.get(specs[i]["id"])) for i in room_cameras],
                                  {oid: r * scale.get(oid, 1.0) for oid, r in radii.items()})
        missing, unlabelled = checks.result(in_view)
        retry = [oid for oid in missing if oid not in relabelled_in_take and oid not in relabel_due]
        name = os.path.basename(str(check_take["directory"] or ""))
        px = ", ".join(f"{c} {n}" for c, n in unlabelled.items())
        if missing:
            print(f"[render] warning: mask check ({checks.why}, {name}): objects {', '.join(map(str, missing))} in view of a room "
                  f"camera but in no mask over {checks.frames} frames; "
                  f"{'relabelled ' + ', '.join(map(str, retry)) if retry else 'still, after a relabel this take (or something hides it)'}; "
                  f"unlabelled px a frame: {px}", flush=True)
        else:
            print(f"[render] mask check ({checks.why}, {name}): {len(placed)} objects on the table, {len(in_view)} in view, every one "
                  f"in the masks; unlabelled px a frame: {px}", flush=True)
        session_record("ML", time.monotonic_ns(), frames, checks.why, [[oid] for oid in sorted(in_view)], [[oid] for oid in missing],
                       [[oid] for oid in retry], [[c, n] for c, n in unlabelled.items()])
        for oid in retry:
            relabel(oid, "in view, in no mask")
        if retry:
            checks.begin("recheck", skip=lag + 4, fresh=True)  # cleared, set again two frames on, then shown lag frames later
    print(f"[render] streaming at {fps} fps", flush=True)
    while not stop and (stop_at is None or time.perf_counter() < stop_at):
        t_frame = time.perf_counter()
        while True:
            try:
                d = tap.recv(wire.MAX_BYTES)
            except (BlockingIOError, InterruptedError):
                break
            k = wire.kind_of(d)
            if k == wire.STATE:
                st = wire.decode_state(d)
                if st is not None and st[0] > state_sensed:
                    state_sensed, state_values = st[0], motors.values([(m, q) for m, q, _, _ in st[3]])
                    states_in += 1
            elif k == wire.WORLD:
                w = wire.decode_world(d)
                if w is not None:
                    worlds_in += 1
                    for o in w[5]:
                        if o.id in object_ops:
                            pose = tuple(o.pose)
                            moved = last_pose.get(o.id) != pose
                            if moved:  # a parked or sleeping body sends the same pose 100 times a second
                                t_op, q_op = object_ops[o.id]
                                t_op.Set(Gf.Vec3d(*pose[:3]))
                                q_op.Set(Gf.Quatd(*pose[3:]))
                                last_pose[o.id] = pose
                            parked, was = bool(o.flags & wire.FLAG_PARKED), object_parked.get(o.id)
                            if was and not parked:
                                checks.begin("unpark", skip=lag + 1)  # on the table now: is it in the masks?
                            if moved or was != parked:
                                object_parked[o.id] = parked
                                # A parked object (docs/adr/0037 decision 3) is out of sight on the shelf: left drawn there
                                # when no camera can see that far (out_of_sight), hidden only when one might. Drawn again, an
                                # object hidden is relabelled (docs/adr/0038 "A, masks").
                                shown = not parked or out_of_sight(pose[:3], sight)
                                if object_shown[o.id][1] != shown:
                                    (object_shown[o.id][0].MakeVisible if shown else object_shown[o.id][0].MakeInvisible)()
                                    object_shown[o.id][1] = shown
                                    if shown:
                                        relabel(o.id, "shown again")
                    if w[2] != world_snapshot["revision"] and w[3] == w[4] - 1:
                        world_snapshot.update(sensed=w[0], revision=w[2],
                                              objects=[[o.id, *[round(v, 6) for v in o.pose]] for o in w[5]])
                        session_record("OL", w[0], w[2], world_snapshot["objects"])
            elif k == wire.SIZES:
                z = wire.decode_sizes(d)
                if z is not None and z[0] != world_sizes["revision"]:
                    sizes = {i: f for i, f in z[1]}
                    for index, o in enumerate(scene.objects):
                        f = sizes.get(o.id)
                        if f is not None and abs(f - world.model.scales[index]) > 1e-6:
                            world.set_scale(index, f)
                            if not object_parked.get(o.id, True):
                                checks.begin("resize", skip=lag + 1)
                            # A box's texture coordinates are metres at its size: redone at the new one, so its texture keeps
                            # its real size. A cylinder's or sphere's projection is in metres already and follows its size.
                            if o.id in box_st:
                                box_st[o.id].Set([Gf.Vec2f(*v) for v in box_mesh([s * f for s in o.size])[4]])
                    world_sizes.update(revision=z[0], sizes=[[o.id, round(world.model.scales[i], 4)] for i, o in enumerate(scene.objects)])
                    session_record("SZ", z[0], world_sizes["sizes"])
        for f in feeds:
            f.poll()
        t_now = time.perf_counter()
        loop.add("tap", (t_now - t_frame) * 1e3)
        if looks.kept_in_a_row and looks.released(then=lambda: change_due("released")):
            # A replay group ended with its keep file gone and no session closing after it (its replays stopped early): the
            # next source take gets a change of its own, its look and views included (docs/adr/0038 V).
            print(f"[render] {KEEP_LOOK_FILE} is gone with no session open: the replay group's look (change {backdrop['change']}) "
                  f"ends here; changing before the next take", flush=True)
        if want_backdrop_change:
            want_backdrop_change.clear()
            change_backdrop(frames)
            t_changed = time.perf_counter()
            loop.add("change", (t_changed - t_now) * 1e3)
            t_now = t_changed

        for cam, mount, local in riding:  # the state the links had one frame ago: see where the cameras are made
            cp, cq = compose(kinematics.link_pose(joints, posed_values, mount), local)
            cam.set_world_poses(positions=[list(cp)], orientations=[list(cq)])
        posed_values = state_values
        for v, (cam, _, _) in zip(views_now, view_sensors):  # a moving view's loop, on frames since the change
            if v.motion is not None:
                vp, vq = views_module.pose_at_frame(v, frames - view_change["frame"], fps)
                cam.set_world_poses(positions=[list(vp)], orientations=[list(vq)])
        for oid in [k for k, due in relabel_due.items() if due <= frames]:
            set_labels(stage, object_labels[oid], [f"object_{oid}"])
            del relabel_due[oid]
        ts, qs = rest_t.copy(), rest_q.copy()
        for i, j in enumerate(moving):
            t_i, q_i = kinematics.local_motion(j, tuple(rest_t[i]), tuple(rest_q[i]), state_values.get(j.name, 0.0))
            ts[i], qs[i] = t_i, q_i
        view.set_local_poses(ts, qs)
        stamps.posed(state_sensed)
        frame_values.append(state_values)
        t_posed = time.perf_counter()
        loop.add("pose", (t_posed - t_now) * 1e3)
        if gpu_lock is not None:
            fcntl.flock(gpu_lock, fcntl.LOCK_EX)
            t_locked = time.perf_counter()
            loop.add("lock", (t_locked - t_posed) * 1e3)
            t_posed = t_locked
        cpu_posed = time.thread_time_ns() if timing_log is not None else 0
        try:
            render_frame()
        finally:
            if gpu_lock is not None:
                fcntl.flock(gpu_lock, fcntl.LOCK_UN)
        t_rendered = time.perf_counter()
        loop.add("render", (t_rendered - t_posed) * 1e3)
        capture = stamps.shown(lag)
        recording = session is not None and session.active and frames % max(1, args.record_every) == 0 and capture != camwire.UNSET
        if recording and session.directory != check_take["directory"]:
            check_take["directory"] = session.directory
            take_started(session.directory)
        checking = recording and checks.active
        if recording:
            with record_lock:
                if record_pending[0] >= 3:
                    recording = False
                    record_skipped[0] += 1
                    session_record("FD", time.monotonic_ns(), frames, "encoder-behind")
        arrays = {}
        for i, (_, sensor) in enumerate(sensors):
            c = specs[i]
            send = feeds[i].wanted()
            keep = recording and bool(c["record"])
            if not send and not keep:
                continue
            rgb, _ = read(sensor, "rgb")
            if rgb is None:
                if keep:
                    session_record("FD", time.monotonic_ns(), frames, f"{c['id']}-no-image")
                continue
            rgb = rgb_of(rgb)
            if camera_luts[i] is not None:
                rgb = apply_lut(rgb, camera_luts[i])
            if send:
                with pending_lock:
                    behind = pending[i] >= 2
                if behind:
                    skipped[i] += 1  # the encoder is behind: drop this frame rather than queue it
                else:
                    with pending_lock:
                        pending[i] += 1
                    encoders[i].submit(encode_and_send, i, rgb, capture)
            if keep:
                if "rgb" in c["record"]:
                    arrays[f"{c['id']}.rgb"] = ("rgb", rgb, c["recordQuality"])
                depth_now, dep = None, None
                if "depth" in c["record"]:
                    dep, _ = read(sensor, "distance_to_image_plane")
                    if dep is not None:
                        depth_now = depth_mm(dep)
                        arrays[f"{c['id']}.depth"] = ("png", depth_now, 0)
                if i in femto_rigs and depth_model_module.due(femto, frames):
                    arrays.update(femto_jobs(i, frames, dep, rgb))
                if "mask" in c["record"]:
                    seg, info = read(sensor, "semantic_segmentation")
                    if seg is not None:
                        id_to_labels = (info or {}).get("idToLabels") or {}
                        stable = stable_mask(seg, id_to_labels, table)
                        arrays[f"{c['id']}.mask"] = ("png", stable, 0)
                        if checking:
                            checks.add(c["id"], stable, unlabelled_px(seg, id_to_labels, table), None if c["mount"] else depth_now)
        if recording and view_sensors:
            for k, (v, (_, sensor, _)) in enumerate(zip(views_now, view_sensors)):
                rgb, _ = read(sensor, "rgb")
                if rgb is None:
                    session_record("FD", time.monotonic_ns(), frames, f"{v.id}-no-image")
                    continue
                rgb = rgb_of(rgb)
                if view_change["luts"][k] is not None:
                    rgb = apply_lut(rgb, view_change["luts"][k])
                if "rgb" in view_spec.record:
                    arrays[f"{v.id}.rgb"] = ("rgb", rgb, view_spec.record_quality)
                if "depth" in view_spec.record:
                    dep, _ = read(sensor, "distance_to_image_plane")
                    if dep is not None:
                        arrays[f"{v.id}.depth"] = ("png", depth_mm(dep), 0)
                        arrays.update(femto_view_job(v, frames, dep, rgb))  # docs/adr/0039; nothing without --depth-model
                if "mask" in view_spec.record:
                    seg, info = read(sensor, "semantic_segmentation")
                    if seg is not None:
                        arrays[f"{v.id}.mask"] = ("png", stable_mask(seg, (info or {}).get("idToLabels") or {}, table), 0)
        if checking and masks_recorded and checks.frame_done():
            mask_checked()
        if recording and arrays:
            # The joint values the frame shows (the state posed lag frames ago): a session with no QS records (the JetRover's,
            # docs/adr/0034 J5) still knows what each frame shows.
            if lag < len(frame_values):
                session_record("VQ", frames, capture, [[name, round(v, 6)] for name, v in sorted(frame_values[-1 - lag].items())])
            moving_views = [v for v in views_now if v.motion is not None]
            if moving_views:
                # The image read now shows the camera pose set lag - 1 frames ago: Isaac applies a camera's transform one frame
                # sooner than the posed links (docs/adr/0032 amendment 3), as the wrist camera's posing relies on.
                shown = max(0, frames - lag + 1 - view_change["frame"])
                session_record("VP", frames, capture, views_module.vp_items(
                    [(v.id, views_module.pose_at_frame(v, shown, fps)) for v in moving_views]))
            flags = "B" if frames <= backdrop["settle_until"] else ""
            with record_lock:
                record_pending[0] += 1
            recorder.submit(encode_and_record, frames, capture, flags, arrays)
            recorded += 1
        frames += 1
        window_frames += 1

        now = time.perf_counter()
        loop.add("read", (now - t_rendered) * 1e3)  # the images read, converted and handed to the encoders
        loop.add("frame", (now - t_frame) * 1e3)
        if timing_log is not None:
            ns = lambda t: int((t - mono_offset) * 1e9)  # noqa: E731
            timing_log.write(f"{frames - 1} {ns(t_frame)} {ns(t_posed)} {ns(t_rendered)} {ns(now)} "
                             f"{time.thread_time_ns() - cpu_posed} {int(bool(recording and arrays))}\n")
        if now >= report_at:
            age = (time.monotonic_ns() - state_sensed) / 1e6 if state_sensed != camwire.UNSET else float("nan")
            sent = ", ".join(f"{f.name} {f.frames_sent} sent ({f.bytes_sent / 1e6:.1f} MB)" for f in feeds)
            rate = window_frames / (now - report_at + 5.0)
            rec = f"; recording {session.directory} ({session.frames_written} written, {session.frames_dropped} dropped)" \
                if session is not None and session.active else ""
            print(f"[render] {rate:.1f} fps; states {states_in}, world {worlds_in}; newest state {age:.0f} ms old; {sent}; "
                  f"skipped {skipped}{rec}; {loop.report()}; {gc_watch.report()}", flush=True)
            session_record("RH", time.monotonic_ns(), round(rate, 2), round(age, 1), skipped[0], skipped[-1], record_skipped[0], list(skipped))
            report_at, window_frames = now + 5.0, 0
        if args.idle_every > 1 and not (session is not None and session.active) and not any(f.wanted() for f in feeds):
            start += (args.idle_every - 1) * frame_s  # nothing records or watches: skip frames, on the same grid
        wait = start + frames * frame_s - time.perf_counter()
        if wait > 0:
            time.sleep(wait)
        elif wait < -0.5:
            start = anchor(time.perf_counter()) - frames * frame_s  # far behind: don't try to catch up

    if timing_log is not None:
        timing_log.close()
    if gpu_lock is not None:
        gpu_lock.close()
    for e in encoders:
        e.shutdown(wait=True)
    recorder.shutdown(wait=True)
    if encode_pool is not None:
        encode_pool.shutdown(wait=True)
    if session is not None:
        session.close()
        for d, n, dropped in session.closed_sessions:
            print(f"[render] recorded {n} frames ({dropped} dropped) into {d}", flush=True)
    summary = "; ".join(f"{f.name}: {f.frames_sent} frames sent, {f.frames_paced} paced, {f.frames_failed} failed" for f in feeds)
    print(f"[render] stopped after {frames} frames; {summary}", flush=True)
    for f in feeds:
        f.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
