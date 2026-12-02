"""A Femto Bolt-like depth sensor for the twin's cameras (docs/adr/0039): Isaac's exact depth turned into the depth an
Orbbec Femto Bolt would record, as a new stream beside the exact one. Opt-in (``renderer.py --depth-model FILE``); without
it the renderer never imports this module's work and records exactly what it did before.

The Femto Bolt is Microsoft's Azure Kinect depth module with the same depth engine (Orbbec's documentation), so its modes,
ranges and errors are the Azure Kinect's. The model file (``robot/isaac/depth_models/*.json``) holds the mode and every
fitted number; ADR 0039 says where each comes from. In order, for each pixel of the depth sensor's image:

1. **The depth engine's smoothing.** The exact depth (mm) is box-filtered over a small window of the surface it belongs
   to (a centred 5-tap ``[0.5, 1, 1, 1, 0.5]`` kernel for ``blurPx`` 4, normalised over pixels with a hit). On a plane
   this changes nothing; across a small depth step it gives the ramp of intermediate ("flying") depths the real engine
   leaves. Where a window spans more than about ``mixMm`` the smoothing is blended out: the engine keeps big steps sharp
   and invalidates them instead.
2. **Invalidation (0),** each cause an independent draw:
   - outside the active illumination (a polygon in the pinhole's normalised coordinates: the NFOV hexagon);
   - out of the hard range ``[minM, maxM]``, or no hit at all (the room is an HDRI at infinity);
   - at a depth step: a pixel whose window spans more than ``jumpMinMm`` is invalid with probability
     ``g(range) * (bg if it lies on the far side else fg)``, ``g`` a logistic in the window's depth range;
   - low signal: the returned signal ``a = reflectance * cos(incidence) / Z^2`` (Z in m) through a logistic in ``ln a``;
   - grazing incidence: a logistic in the incidence angle;
   - a small rate of isolated dropouts.
3. **Systematic error, per take:** an offset, a scale and a smooth field over the image.
4. **Random error:** a per-frame field with ``sigma^2 = sigma0^2 + sigma1^2 Z^2 / (reflectance cos(incidence))`` and a
   static per-take field of ``staticMm``, both white noise box-filtered over ``kernelPx`` (the depth engine's spatial
   correlation), each normalised to unit variance before scaling.
5. **Quantisation** to whole millimetres; uint16, 0 = invalid.

Everything random comes from ``numpy.random.SeedSequence`` keyed by the take's seed (``BK``'s), its change, the camera and
the frame number, so a take's modelled depth is a pure function of its exact depth. Pure numpy; no Isaac.
"""

from __future__ import annotations

import functools
import hashlib
import json
import math
import os
from dataclasses import dataclass
from typing import Dict, List, Mapping, Optional, Sequence, Tuple

FORMAT = "teleop-depth-model"
VERSION = 1
STREAM = "depth_femto"  # the depth sensor's own image
ALIGNED = "depth_femto_aligned"  # the same, warped into the colour camera's image (the SDK's depth-to-colour transform)
GEOMETRIES = ("sensor", "same", "warp")
RAW_GEOMETRIES = ("sensor", "warp")  # the depth sensor's own pose and raw grid
_TAG_FRAME, _TAG_TAKE = 1, 2  # SeedSequence keys: a frame's draws and a take's draws never share a key


@dataclass(frozen=True)
class Mode:
    """The depth sensor's raw image as the device delivers it: OpenCV's camera model (pixel centres at integer
    coordinates, Orbbec's and the Azure Kinect SDK's convention) with the rational distortion k1..k6, p1, p2."""
    name: str
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    distortion: Tuple[float, ...]  # k1 k2 k3 k4 k5 k6 p1 p2
    render_scale: float  # the centred pinhole Isaac renders has focal length render_scale * fx
    min_m: float
    max_m: float


@dataclass(frozen=True)
class Rig:
    camera: str  # the scene camera (CM id) or view camera (view<k>) the depth sensor belongs to
    geometry: str  # "sensor": rendered from the depth sensor's own pose and mode; "warp": the camera's own exact depth moved
    # into the depth sensor's pose and raw grid on the CPU (no extra render); "same": the camera's own exact depth
    streams: Tuple[str, ...]
    mask: bool  # apply the illumination polygon (always for "sensor")


@dataclass(frozen=True)
class Spec:
    name: str
    sha256: str
    mode: Mode
    rigs: Tuple[Rig, ...]
    views: bool  # every view camera gets a "same" rig (docs/adr/0038 "V, views")
    rotation: Tuple[Tuple[float, ...], ...]  # depth -> colour, OpenCV frames (x right, y down, z forward)
    translation: Tuple[float, float, float]  # m
    polygon: Tuple[Tuple[float, float], ...]
    noise: Mapping
    systematic: Mapping
    reflectance: Mapping
    signal: Mapping
    grazing: Mapping
    dropout: float
    patch_px: int  # the correlation length of the signal, grazing and dropout draws (1: each pixel on its own)
    edges: Mapping
    quant_mm: float
    record_every: int  # record the modelled streams at frames whose number this divides (2: 15 fps of 30)
    doc: Mapping

    def rig(self, camera: str) -> Optional[Rig]:
        return next((r for r in self.rigs if r.camera == camera), None)


def _num(d: Mapping, key: str, lo: float, hi: float, where: str) -> float:
    if key not in d:
        raise ValueError(f"{where}: {key} is missing")
    v = d[key]
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or not lo <= v <= hi:
        raise ValueError(f"{where}: {key} must be a number in [{lo}, {hi}], not {v!r}")
    return float(v)


def canonical_sha256(doc: Mapping) -> str:
    return hashlib.sha256(json.dumps(doc, sort_keys=True, separators=(",", ":")).encode("utf-8")).hexdigest()


def parse(doc: Mapping, scene_cameras: Optional[Sequence[Mapping]] = None) -> Spec:
    """A model file's document, checked. ``scene_cameras`` (the scene file's ``cameras``) checks the rigs' cameras."""
    if doc.get("format") != FORMAT or doc.get("version") != VERSION:
        raise ValueError(f"not a {FORMAT} version {VERSION} document")
    m = doc.get("mode") or {}
    dist = m.get("distortion") or {}
    names = ("k1", "k2", "k3", "k4", "k5", "k6", "p1", "p2")
    if any(k not in names for k in dist):
        raise ValueError(f"mode: distortion takes only {names}")
    mode = Mode(str(m.get("name", "")), int(_num(m, "width", 16, 4096, "mode")), int(_num(m, "height", 16, 4096, "mode")),
                _num(m, "fx", 1, 1e5, "mode"), _num(m, "fy", 1, 1e5, "mode"), _num(m, "cx", 0, 4096, "mode"),
                _num(m, "cy", 0, 4096, "mode"), tuple(_num(dist, k, -100, 100, "mode.distortion") if k in dist else 0.0 for k in names),
                _num(m, "renderScale", 0.25, 2.0, "mode"), _num(m, "minM", 0.0, 100.0, "mode"), _num(m, "maxM", 0.01, 65.0, "mode"))
    if mode.min_m >= mode.max_m:
        raise ValueError("mode: minM must be below maxM")
    if not (0 < mode.cx < mode.width and 0 < mode.cy < mode.height):
        raise ValueError("mode: the principal point must be inside the image")
    ext = doc.get("depthToColour") or {}
    rot = ext.get("rotation")
    if not (isinstance(rot, list) and len(rot) == 3 and all(isinstance(r, list) and len(r) == 3 for r in rot)):
        raise ValueError("depthToColour: rotation must be a 3x3 list")
    rotation = tuple(tuple(float(x) for x in r) for r in rot)
    for i in range(3):
        for j in range(3):
            dot = sum(rotation[k][i] * rotation[k][j] for k in range(3))
            if abs(dot - (1.0 if i == j else 0.0)) > 1e-3:
                raise ValueError("depthToColour: rotation is not orthonormal")
    t = ext.get("translationM")
    if not (isinstance(t, list) and len(t) == 3 and all(isinstance(x, (int, float)) and abs(x) < 0.5 for x in t)):
        raise ValueError("depthToColour: translationM must be 3 numbers under 0.5 m")
    poly = (doc.get("illumination") or {}).get("polygonTan")
    if not (isinstance(poly, list) and len(poly) >= 3 and all(isinstance(p, list) and len(p) == 2 for p in poly)):
        raise ValueError("illumination: polygonTan must list at least 3 [x, y] points")
    n, s, r, g, e = (doc.get(k) or {} for k in ("noise", "systematic", "reflectance", "signal", "edges"))
    gz = doc.get("grazing") or {}
    for key, lo, hi in (("sigma0Mm", 0, 50), ("sigma1MmPerM", 0, 50), ("staticMm", 0, 50), ("kernelPx", 1, 9)):
        _num(n, key, lo, hi, "noise")
    for key, lo, hi in (("offsetSdMm", 0, 50), ("scaleSd", 0, 0.05), ("fieldSdMm", 0, 50)):
        _num(s, key, lo, hi, "systematic")
    if r.get("source") not in ("luminance", "constant"):
        raise ValueError("reflectance: source must be luminance or constant")
    for key in ("lo", "hi", "white", "constant"):
        _num(r, key, 0.001, 1.0, "reflectance")
    _num(g, "a50", 1e-9, 100, "signal")
    _num(g, "width", 0.01, 10, "signal")
    if g.get("saturation") is not None:
        _num(g, "saturation", 1e-6, 1e9, "signal")
    _num(gz, "deg50", 0, 90, "grazing")
    _num(gz, "widthDeg", 0.1, 45, "grazing")
    for key, lo, hi in (("blurPx", 1, 9), ("windowPx", 3, 15), ("jumpMinMm", 1, 10000), ("bg", 0, 1), ("fg", 0, 1),
                        ("mixMm", 1, 1e6), ("mixWidthMm", 1, 1e5)):
        _num(e, key, lo, hi, "edges")
    if int(e["windowPx"]) % 2 != 1:
        raise ValueError("edges: windowPx must be odd")
    if "s50Mm" in e:  # the step rule of 2026-11-26 (ADR 0039 amendment 1): a logistic in ln(step), fading with distance
        for key, lo, hi in (("s50Mm", 1, 100000), ("sWidth", 0.01, 10), ("reachPx", 0.5, 7), ("reachWidthPx", 0.05, 5)):
            _num(e, key, lo, hi, "edges")
    else:  # the first rule: a logistic in the window's depth range, the same anywhere in the window
        for key, lo, hi in (("r50Mm", 0, 100000), ("rWidthMm", 1, 100000)):
            _num(e, key, lo, hi, "edges")
    names = {c["id"]: c for c in (scene_cameras or [])}
    if not _monotonic(mode):
        raise ValueError("mode: the distortion folds over inside the image (not invertible)")
    rigs = []
    for c in doc.get("cameras") or []:
        geometry = c.get("geometry", "sensor")
        if geometry not in GEOMETRIES:
            raise ValueError(f"cameras: geometry must be one of {GEOMETRIES}, not {geometry!r}")
        streams = tuple(c.get("streams") or [STREAM])
        if not streams or any(st not in (STREAM, ALIGNED) for st in streams) or len(set(streams)) != len(streams):
            raise ValueError(f"cameras: streams must be {STREAM} and optionally {ALIGNED}")
        if ALIGNED in streams and geometry not in RAW_GEOMETRIES:
            raise ValueError(f"cameras: {ALIGNED} needs geometry sensor or warp (with same the depth is already the camera's)")
        cid = str(c.get("camera", ""))
        if scene_cameras is not None:
            if cid not in names:
                raise ValueError(f"cameras: {cid!r} is not a camera of the scene file")
            if geometry in RAW_GEOMETRIES and names[cid].get("mount"):
                raise ValueError(f"cameras: {cid!r} rides on {names[cid]['mount']}; geometry {geometry} is for a camera fixed in the room")
            if geometry in ("same", "warp") and "depth" not in (names[cid].get("record") or []):
                raise ValueError(f"cameras: {cid!r} records no depth for geometry {geometry} to use")
        rigs.append(Rig(cid, geometry, streams, True if geometry in RAW_GEOMETRIES else bool(c.get("mask", False))))
    if len({r.camera for r in rigs}) != len(rigs):
        raise ValueError("cameras: a camera is listed twice")
    if not rigs and not doc.get("views"):
        raise ValueError("cameras: none, and views is off: the model would record nothing")
    return Spec(str(doc.get("name", "")), canonical_sha256(doc), mode, tuple(rigs), bool(doc.get("views", False)), rotation,
                tuple(float(x) for x in t), tuple((float(p[0]), float(p[1])) for p in poly), n, s, r, g, gz,
                _num(doc, "dropout", 0, 0.5, "model"), int(_num(doc, "patchPx", 1, 32, "model")) if "patchPx" in doc else 1, e,
                _num(doc, "quantMm", 0.01, 100, "model"),
                int(_num(doc, "recordEvery", 1, 30, "model")) if "recordEvery" in doc else 1, doc)


def load(path: str, scene_cameras: Optional[Sequence[Mapping]] = None) -> Optional[Spec]:
    """The model file at ``path``, or None for "" (the model off: the renderer records exactly as before)."""
    if not path:
        return None
    with open(path, encoding="utf-8") as f:
        return parse(json.load(f), scene_cameras)


def model_json(spec: Spec, source: str) -> bytes:
    """``isaac/depth_model.json``: the model in force, as read, its file name and the sha256 ``FM`` names."""
    doc = {"format": "teleop-depth-model-used", "version": 1, "source": source, "sha256": spec.sha256, "spec": spec.doc}
    return (json.dumps(doc, indent=1, sort_keys=True) + "\n").encode("utf-8")


# --- poses ---------------------------------------------------------------------------------------------------------------

def _q_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw)


def _q_rot(q, v):
    w, x, y, z = q
    p = _q_mul(_q_mul(q, (0.0, v[0], v[1], v[2])), (w, -x, -y, -z))
    return p[1], p[2], p[3]


def _q_from_matrix(m) -> Tuple[float, float, float, float]:
    tr = m[0][0] + m[1][1] + m[2][2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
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
    q = tuple(c / n for c in q)
    return q if q[0] >= 0 else tuple(-c for c in q)


def sensor_local(spec: Spec) -> Tuple[Tuple[float, float, float], Tuple[float, float, float, float]]:
    """The depth sensor's pose in its colour camera's USD frame (looking along -z, +y up), as the renderer's poses are.

    The model file's extrinsic is the SDK's depth-to-colour one: a point x_d in the depth sensor's OpenCV frame (x right,
    y down, z forward) is R x_d + t in the colour camera's. So the depth sensor stands at t in the colour camera's frame,
    its axes R's columns. A USD camera frame is the OpenCV one with y and z flipped (F = diag(1, -1, -1)): position F t,
    rotation F R F."""
    t, r = spec.translation, spec.rotation
    f = (1.0, -1.0, -1.0)
    pos = (f[0] * t[0], f[1] * t[1], f[2] * t[2])
    m = [[f[i] * r[i][j] * f[j] for j in range(3)] for i in range(3)]
    return pos, _q_from_matrix(m)


def compose(parent, local):
    """``parent`` then ``local``: (position, quaternion w x y z) pairs, as renderer.compose."""
    pp, pq = parent
    lp, lq = local
    r = _q_rot(pq, lp)
    return (pp[0] + r[0], pp[1] + r[1], pp[2] + r[2]), _q_mul(pq, lq)


def distort(mode: Mode, x, y):
    """OpenCV's rational model: normalised undistorted (x, y) to normalised distorted."""
    k1, k2, k3, k4, k5, k6, p1, p2 = mode.distortion
    r2 = x * x + y * y
    if not (k3 or k4 or k5 or k6 or p1 or p2):  # the usual two radial terms: fewer passes over an image
        radial = 1 + r2 * (k1 + r2 * k2)
        return x * radial, y * radial
    radial = (1 + r2 * (k1 + r2 * (k2 + r2 * k3))) / (1 + r2 * (k4 + r2 * (k5 + r2 * k6)))
    return (x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x), y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y)


def undistort(mode: Mode, xd, yd, iterations: int = 30):
    """The inverse of :func:`distort` by fixed-point iteration, as cv2.undistortPoints does."""
    k1, k2, k3, k4, k5, k6, p1, p2 = mode.distortion
    x, y = xd, yd
    for _ in range(iterations):
        r2 = x * x + y * y
        icdist = (1 + r2 * (k4 + r2 * (k5 + r2 * k6))) / (1 + r2 * (k1 + r2 * (k2 + r2 * k3)))
        dx = 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
        dy = p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
        x, y = (xd - dx) * icdist, (yd - dy) * icdist
    return x, y


def _monotonic(mode: Mode) -> bool:
    """The raw image's corners and edge midpoints undistort and distort back to themselves (the model is invertible
    over the image)."""
    for u in (0.0, mode.width / 2, mode.width - 1.0):
        for v in (0.0, mode.height / 2, mode.height - 1.0):
            xd, yd = (u - mode.cx) / mode.fx, (v - mode.cy) / mode.fy
            x, y = undistort(mode, xd, yd)
            bx, by = distort(mode, x, y)
            if not (math.isfinite(x) and math.isfinite(y)) or abs(bx - xd) > 1e-6 or abs(by - yd) > 1e-6:
                return False
    return True


@dataclass(frozen=True)
class Geometry:
    """How the raw image is made from Isaac's centred pinhole render: each raw pixel's ray (undistorted normalised x, y,
    z = 1) and the render pixel nearest it (``inside`` False where the ray falls outside the render)."""
    render_width: int
    render_height: int
    render_f: float
    x: object
    y: object
    row: object
    col: object
    inside: object
    flat: object  # row * render_width + col, for np.take


@functools.lru_cache(maxsize=8)
def geometry(mode: Mode) -> Geometry:
    """The raw grid's rays and the centred pinhole that covers them: focal length ``render_scale * fx``, sized to the
    largest undistorted extent of the raw image's border in each axis (Isaac renders a principal point at the image's
    centre). Pixel centres: integers in the raw image (OpenCV), +0.5 in Isaac's render."""
    import numpy as np

    v, u = np.mgrid[0:mode.height, 0:mode.width].astype(np.float64)
    x, y = undistort(mode, (u - mode.cx) / mode.fx, (v - mode.cy) / mode.fy)
    f = mode.render_scale * mode.fx
    border = np.zeros((mode.height, mode.width), bool)
    border[0, :] = border[-1, :] = border[:, 0] = border[:, -1] = True
    hw = int(math.ceil(float(np.abs(x[border]).max()) * f + 0.5))
    hh = int(math.ceil(float(np.abs(y[border]).max()) * f + 0.5))
    col = np.floor(hw + f * x).astype(np.int64)
    row = np.floor(hh + f * y).astype(np.int64)
    inside = (col >= 0) & (col < 2 * hw) & (row >= 0) & (row < 2 * hh)
    col, row = np.clip(col, 0, 2 * hw - 1), np.clip(row, 0, 2 * hh - 1)
    flat = (row * (2 * hw) + col).astype(np.intp)
    for a in (x, y, row, col, inside, flat):
        a.setflags(write=False)
    return Geometry(2 * hw, 2 * hh, f, x.astype(np.float32), y.astype(np.float32), row, col, inside, flat)


def to_raw(mode: Mode, render):
    """A render (H_r x W_r [x C]) resampled onto the raw grid, nearest pixel (no depth is ever blended); depth outside
    the render is inf."""
    import numpy as np

    g = geometry(mode)
    a = np.asarray(render)
    if a.shape[:2] != (g.render_height, g.render_width):
        raise ValueError(f"the render is {a.shape[:2]}, the mode's geometry wants {(g.render_height, g.render_width)}")
    if a.ndim == 2:
        out = np.take(a.reshape(-1), g.flat)
    else:
        out = np.take(a.reshape(-1, a.shape[2]), g.flat, axis=0)
    if out.ndim == 2 and np.issubdtype(out.dtype, np.floating):
        out = np.where(g.inside, out, np.inf).astype(np.float32)
    return out


def pinhole_rays(intr: Mapping, shape: Tuple[int, int]):
    """A pinhole camera's rays as CM gives it (pixel centres at +0.5)."""
    import numpy as np

    h, w = shape
    x = ((np.arange(w, dtype=np.float32) + 0.5 - np.float32(intr["cx"])) / np.float32(intr["fx"]))[None, :]
    y = ((np.arange(h, dtype=np.float32) + 0.5 - np.float32(intr["cy"])) / np.float32(intr["fy"]))[:, None]
    return np.ascontiguousarray(np.broadcast_to(x, (h, w))), np.ascontiguousarray(np.broadcast_to(y, (h, w)))


def raw_intrinsics(mode: Mode) -> Dict[str, object]:
    return {"width": mode.width, "height": mode.height, "fx": mode.fx, "fy": mode.fy, "cx": mode.cx, "cy": mode.cy,
            "distortion": mode.distortion, "pixelCentre": 0.0}


# --- the model -----------------------------------------------------------------------------------------------------------

def camera_key(camera: str) -> int:
    return int(hashlib.sha256(camera.encode("utf-8")).hexdigest()[:8], 16)


def frame_rng(seed: int, change: int, camera: str, frame: int):
    import numpy as np

    return np.random.Generator(np.random.PCG64(np.random.SeedSequence([_TAG_FRAME, int(seed) & (2 ** 63 - 1), max(0, int(change)),
                                                                        camera_key(camera), max(0, int(frame))])))


def take_rng(seed: int, change: int, camera: str):
    import numpy as np

    return np.random.Generator(np.random.PCG64(np.random.SeedSequence([_TAG_TAKE, int(seed) & (2 ** 63 - 1), max(0, int(change)),
                                                                        camera_key(camera)])))


def correlated_noise(rng, shape: Tuple[int, int], k: int):
    """Unit-variance noise box-filtered over k x k pixels: the depth engine's spatial correlation (ADR 0039: HILO's raw
    depth has rho 0.73, 0.46, 0.22, 0.05 at lags 1-4 px, a 4-px box's 0.75, 0.5, 0.25, 0). For k >= 3 the white noise is
    uniform (a fifth of the cost of normal draws): the sum of k^2 of them is normal to within a kurtosis of -1.2/k^2."""
    import cv2
    import numpy as np

    h, w = shape
    if k >= 3:
        white = rng.random((h + k - 1, w + k - 1), dtype=np.float32)
        white -= np.float32(0.5)
        white *= np.float32(math.sqrt(12.0))
    else:
        white = rng.standard_normal((h + k - 1, w + k - 1), dtype=np.float32)
    summed = cv2.boxFilter(white, -1, (k, k), anchor=(0, 0), normalize=False, borderType=cv2.BORDER_CONSTANT)
    return summed[:h, :w] * np.float32(1.0 / k)


@functools.lru_cache(maxsize=8)
def _patch_std(h: int, w: int, p: int):
    """The standard deviation, per pixel, of cv2.resize's bilinear upsampling by p of unit normal noise."""
    import numpy as np

    def axis(n):
        sx = np.maximum((np.arange(n) + 0.5) / p - 0.5, 0.0)
        a = sx - np.floor(sx)
        return (1 - a) ** 2 + a * a

    std = np.sqrt(axis(h)[:, None] * axis(w)[None, :]).astype(np.float32)
    std.setflags(write=False)
    return std


def patch_field(rng, shape: Tuple[int, int], p: int):
    """Unit normal noise correlated over about p pixels (normal noise on a p-times coarser grid, upsampled bilinearly and
    renormalised): the draws of the signal, grazing and dropout rules, so a real engine's invalid patches come out as
    patches. p = 1: every pixel on its own."""
    import cv2
    import numpy as np

    h, w = shape
    if p <= 1:
        return rng.standard_normal((h, w), dtype=np.float32)
    gh, gw = h // p + 2, w // p + 2
    low = rng.standard_normal((gh, gw), dtype=np.float32)
    up = cv2.resize(low, (gw * p, gh * p), interpolation=cv2.INTER_LINEAR)[:h, :w]
    return up / _patch_std(h, w, p)


_PPF_A = (-3.969683028665376e+01, 2.209460984245205e+02, -2.759285104469687e+02, 1.383577518672690e+02, -3.066479806614716e+01, 2.506628277459239e+00)
_PPF_B = (-5.447609879822406e+01, 1.615858368580409e+02, -1.556989798598866e+02, 6.680131188771972e+01, -1.328068155288572e+01)
_PPF_C = (-7.784894002430293e-03, -3.223964580411365e-01, -2.400758277161838e+00, -2.549732539343734e+00, 4.374664141464968e+00, 2.938163982698783e+00)
_PPF_D = (7.784695709041462e-03, 3.224671290700398e-01, 2.445134137142996e+00, 3.754408661907416e+00)


def norm_ppf(p):
    """The standard normal's quantile function (Acklam's rational approximation, relative error under 1.2e-9)."""
    import numpy as np

    p = np.clip(np.asarray(p, np.float64), 1e-15, 1 - 1e-15)
    out = np.empty_like(p)

    def tail(q):
        c, d = _PPF_C, _PPF_D
        return (((((c[0] * q + c[1]) * q + c[2]) * q + c[3]) * q + c[4]) * q + c[5]) / ((((d[0] * q + d[1]) * q + d[2]) * q + d[3]) * q + 1)

    lo, hi = p < 0.02425, p > 1 - 0.02425
    mid = ~(lo | hi)
    out[lo] = tail(np.sqrt(-2 * np.log(p[lo])))
    out[hi] = -tail(np.sqrt(-2 * np.log(1 - p[hi])))
    q = p[mid] - 0.5
    r = q * q
    a, b = _PPF_A, _PPF_B
    out[mid] = (((((a[0] * r + a[1]) * r + a[2]) * r + a[3]) * r + a[4]) * r + a[5]) * q / (((((b[0] * r + b[1]) * r + b[2]) * r + b[3]) * r + b[4]) * r + 1)
    return out


@functools.lru_cache(maxsize=16)
def _take_fields(seed: int, change: int, camera: str, h: int, w: int, kernel: int, static_mm: float, field_mm: float,
                 offset_sd: float, scale_sd: float):
    """The take's systematic error and static noise for one camera: (offset mm, scale, smooth field + static field in mm).
    A pure function of its key, cached since every frame of a take reuses it."""
    import numpy as np

    rng = take_rng(seed, change, camera)
    offset = float(rng.normal() * offset_sd)
    scale = float(rng.normal() * scale_sd)
    yy, xx = np.meshgrid(np.linspace(0.0, 1.0, h, dtype=np.float32), np.linspace(0.0, 1.0, w, dtype=np.float32), indexing="ij")
    field = np.zeros((h, w), np.float32)
    waves = 4
    for _ in range(waves):  # a few slow waves (0.3-1 cycles over the image), together sd field_mm
        f = rng.uniform(0.3, 1.0)
        a = rng.uniform(0.0, 2 * math.pi)
        phase = rng.uniform(0.0, 2 * math.pi)
        field += np.float32(field_mm * math.sqrt(2.0 / waves)) * np.cos(2 * math.pi * f * (math.cos(a) * xx + math.sin(a) * yy) + phase)
    field += np.float32(static_mm) * correlated_noise(rng, (h, w), kernel)
    field.setflags(write=False)
    return offset, scale, field


def take_systematic(spec: Spec, seed: int, change: int, camera: str, shape: Tuple[int, int]) -> Tuple[float, float]:
    """This take's offset (mm) and scale for one camera, as FM records them."""
    s, n = spec.systematic, spec.noise
    off, sc, _ = _take_fields(int(seed), int(change), camera, int(shape[0]), int(shape[1]), int(n["kernelPx"]),
                              float(n["staticMm"]), float(s["fieldSdMm"]), float(s["offsetSdMm"]), float(s["scaleSd"]))
    return off, sc


def _window_max(a, r: int):
    """The maximum over a (2r + 1)^2 window (outside the image: ignored)."""
    import cv2
    import numpy as np

    return cv2.dilate(a, np.ones((2 * r + 1, 2 * r + 1), np.uint8), borderType=cv2.BORDER_REPLICATE)


def _blur5(z, hit, k: int):
    """The depth engine's smoothing: z averaged over the hits of a centred window, ``[0.5, 1, ..., 1, 0.5]`` of width k
    (k + 1 taps; k = 1 is no smoothing)."""
    import cv2
    import numpy as np

    if k <= 1:
        return z
    r = (k + 1) // 2 if k % 2 == 0 else k // 2
    taps = np.ones(2 * r + 1, np.float32)
    if k % 2 == 0:
        taps[0] = taps[-1] = 0.5
    zs = np.where(hit, z, np.float32(0.0)).astype(np.float32)
    hs = hit.astype(np.float32)
    acc_z = cv2.sepFilter2D(zs, -1, taps, taps, borderType=cv2.BORDER_CONSTANT)
    acc_h = cv2.sepFilter2D(hs, -1, taps, taps, borderType=cv2.BORDER_CONSTANT)
    return np.where(acc_h > 0.5, acc_z / np.maximum(acc_h, np.float32(1e-6)), z).astype(np.float32)


def illumination_mask(polygon: Sequence[Tuple[float, float]], x, y):
    """Pixels whose ray (x, y) lies inside the polygon (even-odd rule)."""
    import numpy as np

    inside = np.zeros(np.shape(x), bool)
    n = len(polygon)
    for i in range(n):
        (x1, y1), (x2, y2) = polygon[i], polygon[(i + 1) % n]
        if y1 == y2:
            continue
        cross = ((y1 > y) != (y2 > y)) & (x < (x2 - x1) * (y - y1) / (y2 - y1) + x1)
        inside ^= cross
    return inside


_MASKS: Dict[tuple, object] = {}


def _mask_for(polygon, key: tuple, x, y):
    m = _MASKS.get((polygon, key))
    if m is None:
        m = illumination_mask(polygon, x, y)
        m.setflags(write=False)
        if len(_MASKS) > 16:
            _MASKS.clear()
        _MASKS[(polygon, key)] = m
    return m


_RAYS: Dict[tuple, tuple] = {}


def _ray_terms(x, y, key):
    """Per ray grid, what the incidence needs besides the depth: with r = (x, y, 1) and r_u, r_v its derivatives along the
    image axes (per pixel, third component 0), A = r x r_v, B = r x r_u, J = (r_u x r_v)_z and |r|."""
    import numpy as np

    t = _RAYS.get(key) if key is not None else None
    if t is None:
        x64, y64 = np.asarray(x, np.float64), np.asarray(y, np.float64)
        rux, ruy = np.gradient(x64, axis=1), np.gradient(y64, axis=1)
        rvx, rvy = np.gradient(x64, axis=0), np.gradient(y64, axis=0)
        t = tuple(np.ascontiguousarray(a, np.float32) for a in (-rvy, rvx, x64 * rvy - y64 * rvx, -ruy, rux, x64 * ruy - y64 * rux,
                                                                rux * rvy - ruy * rvx, np.sqrt(x64 * x64 + y64 * y64 + 1.0)))
        if key is not None:
            if len(_RAYS) > 16:
                _RAYS.clear()
            _RAYS[key] = t
    return t


def incidence_cos(z, x, y, key=None):
    """|cos| of the angle between each pixel's ray (x, y, 1) and the surface normal, from the depth image's own points.
    Along each axis the depth's slope is the one-sided difference to whichever neighbour is nearer in depth (smaller
    difference), so a pixel at a depth step takes its own surface's slope, not the step's. nan depth gives 1. ``key``
    names the ray grid, to cache its terms.

    With P = z r, the tangents are t_u = z_u r + z r_u and t_v = z_v r + z r_v, so n = t_u x t_v = z m with
    m = z_u A - z_v B + z J e_z, and n . r = z^2 J: cos = |z J| / (|m| |r|)."""
    import numpy as np

    z = np.asarray(z, np.float32)
    a0, a1, a2, b0, b1, b2, jac, rn = _ray_terms(x, y, key)
    zp = np.pad(z, 1, mode="edge")
    with np.errstate(invalid="ignore"):
        def slope(fwd, back):
            af, ab = np.abs(fwd), np.abs(back)
            return np.where((ab < af) | np.isnan(af), back, fwd)

        du = slope(zp[1:-1, 2:] - z, z - zp[1:-1, :-2])
        dv = slope(zp[2:, 1:-1] - z, z - zp[:-2, 1:-1])
        zj = z * jac
        m0 = du * a0 - dv * b0
        m1 = du * a1 - dv * b1
        m2 = du * a2 - dv * b2 + zj
        cs = np.abs(zj) / (np.sqrt(m0 * m0 + m1 * m1 + m2 * m2) * rn)
    return np.where(np.isfinite(cs), np.minimum(cs, np.float32(1.0)), np.float32(1.0)).astype(np.float32)


def reflectance(spec: Spec, rgb, shape: Tuple[int, int]):
    """Each pixel's reflectance at 850 nm, from the visible image's luminance when the model says so (a proxy: the NIR
    reflectance of a material is not its colour), else the constant. The luminance is the image's grey (BT.601 weights
    of the encoded values) linearised through the sRGB curve, one table lookup."""
    import cv2
    import numpy as np

    r = spec.reflectance
    if r["source"] != "luminance" or rgb is None:
        return np.full(shape, np.float32(r["constant"]), np.float32)
    grey = cv2.cvtColor(np.ascontiguousarray(np.asarray(rgb)[..., :3]), cv2.COLOR_RGB2GRAY)
    return np.take(_rho_lut(float(r["lo"]), float(r["hi"]), float(r["white"])), grey)


@functools.lru_cache(maxsize=8)
def _rho_lut(lo: float, hi: float, white: float):
    import numpy as np

    lut = (np.float32(lo) + np.float32(hi - lo) * np.clip(_srgb_lut() / np.float32(white), 0.0, 1.0)).astype(np.float32)
    lut.setflags(write=False)
    return lut


@functools.lru_cache(maxsize=1)
def _srgb_lut():
    import numpy as np

    c = np.arange(256, dtype=np.float64) / 255.0
    lut = np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4).astype(np.float32)
    lut.setflags(write=False)
    return lut


def _logistic(x):
    import numpy as np

    return (1.0 / (1.0 + np.exp(-np.clip(x, -60, 60)))).astype(np.float32)


@dataclass(frozen=True)
class Frame:
    """What the model needs of one frame besides the exact depth: whose it is and how to draw its noise."""
    camera: str
    seed: int
    change: int
    frame: int
    x: object  # each pixel's ray, undistorted normalised (x, y, 1): geometry(mode) or pinhole_rays(CM)
    y: object
    key: tuple  # names the ray grid, for the cached illumination mask
    mask: bool = True  # apply the illumination polygon


def _sparse_logistic(x):
    import numpy as np

    return 1.0 / (1.0 + np.exp(-np.clip(x, -60, 60)))


def apply(spec: Spec, depth_m, fr: Frame, rgb=None, causes: Optional[Dict[str, object]] = None, cosi=None, rho=None):
    """The Femto-like depth (uint16 mm, 0 invalid) of an exact depth image (float metres to the image plane; inf, nan or
    <= 0 where nothing was hit). ``rgb``: the same view's colour (uint8), for the reflectance (or ``rho``, the reflectance
    itself). ``cosi``: the incidence's
    cosine per pixel when the caller has it from a finer grid (else from this depth). ``causes``, when given, gets each
    invalidation cause's boolean image (for tests and the twin check's report). The input is not modified."""
    import cv2
    import numpy as np

    z_in = np.asarray(depth_m, dtype=np.float32)
    h, w = z_in.shape
    mode, e, n = spec.mode, spec.edges, spec.noise
    with np.errstate(invalid="ignore"):
        hit = np.isfinite(z_in) & (z_in > 0)
    z = np.where(hit, z_in * np.float32(1000.0), np.float32(0.0)).astype(np.float32)  # mm
    rng = frame_rng(fr.seed, fr.change, fr.camera, fr.frame)
    kernel = int(n["kernelPx"])
    noise_t = correlated_noise(rng, (h, w), kernel)
    field = patch_field(rng, (h, w), spec.patch_px)

    # 1. the depth steps (on the exact depth), and the engine's smoothing
    big = np.float32(1e7)
    jump = np.float32(e["jumpMinMm"])
    reach = int(e["windowPx"]) // 2
    k3 = np.ones((3, 3), np.uint8)
    blur_px = int(e["blurPx"])
    rb = 1 if blur_px <= 1 else (blur_px + 1) // 2  # the smoothing's own radius
    v2 = "s50Mm" in e
    zfar = np.where(hit, z, big)  # nothing hit: infinitely far
    zneg = np.where(hit, z, -big)
    nohit8 = (~hit).astype(np.uint8)
    zmin, dist, zmin_rb = zfar, None, None
    if v2:
        dist = np.zeros((h, w), np.uint8)  # the Chebyshev distance to the nearest pixel nearer by more than jumpMinMm
    for r in range(1, max(reach, rb) + 1):
        zmin = cv2.erode(zmin, k3, borderType=cv2.BORDER_REPLICATE)
        if v2 and r <= reach:
            dist[(dist == 0) & hit & (z - zmin > jump)] = r
        if r == rb:
            zmin_rb = zmin
        if r == reach:
            zmin_reach = zmin
    zmax_rb = _window_max(zneg, rb)
    nohit_rb = _window_max(nohit8, rb).astype(bool)
    span_rb = np.where(nohit_rb, big, zmax_rb - zmin_rb)
    if v2:
        # far side: invalid with probability bg g(step) f(distance), g a logistic in ln(step), f fading over reachPx;
        # near side (a farther pixel or nothing next to it): fg g(step)
        zmax1 = _window_max(zneg, 1)
        nohit1 = _window_max(nohit8, 1).astype(bool)
        far_c = dist > 0
        near_c = hit & ~far_c & (nohit1 | (zmax1 - z > jump))
        straddle = far_c | near_c
        idx = np.flatnonzero(straddle)
        st = np.where(far_c, z - zmin_reach, np.where(nohit1, big, zmax1 - z)).ravel()[idx].astype(np.float64)
        g = _sparse_logistic((np.log(np.maximum(st, 1.0)) - math.log(float(e["s50Mm"]))) / float(e["sWidth"]))
        rr, rw = float(e["reachPx"]), float(e["reachWidthPx"])
        d = dist.ravel()[idx].astype(np.float64)
        fade = _sparse_logistic((rr - d) / rw) / _sparse_logistic((rr - 1.0) / rw)
        p_e = np.where(far_c.ravel()[idx], float(e["bg"]) * g * np.minimum(fade, 1.0), float(e["fg"]) * g)
    else:
        # the first rule: anywhere in the window, g a logistic in the window's depth range
        zmax_w = _window_max(zneg, reach)
        nohit_w = _window_max(nohit8, reach).astype(bool)
        span = np.where(nohit_w, big, zmax_w - zmin_reach)
        straddle = hit & (span > jump)
        far = hit & ~nohit_w & (z > 0.5 * (zmax_w + zmin_reach))
        idx = np.flatnonzero(straddle)
        g = _sparse_logistic((span.ravel()[idx].astype(np.float64) - float(e["r50Mm"])) / float(e["rWidthMm"]))
        p_e = g * np.where(far.ravel()[idx], float(e["bg"]), float(e["fg"]))
    zb = _blur5(z, hit, blur_px)
    if zb is z:
        zb = z.copy()
    # The smoothing mixes a step's two sides only while the step is small (HILO: 3.4 flying px per 40-100 mm step, 0.7 per
    # step over 300 mm, which the engine invalidates instead): blended out above mixMm.
    # (below mixMm - 8 widths the blend is within 3e-4 of the smoothed depth: 0.03 mm at a 100 mm step)
    mixed = np.flatnonzero(hit & (span_rb > np.float32(float(e["mixMm"]) - 8.0 * float(e["mixWidthMm"]))))
    if len(mixed):
        zf, bf = z.ravel()[mixed], zb.ravel()[mixed]
        mix = _sparse_logistic((float(e["mixMm"]) - span_rb.ravel()[mixed].astype(np.float64)) / float(e["mixWidthMm"]))
        zb = zb.copy() if not zb.flags.writeable else zb
        zb.ravel()[mixed] = (zf + mix * (bf - zf)).astype(np.float32)

    # 2. signal and incidence: drawn from the patch field, so they fail in patches as a real engine does
    if cosi is None:
        cosi = incidence_cos(np.where(hit, z, np.float32(np.nan)), fr.x, fr.y, fr.key)
    cosi = np.asarray(cosi, np.float32)
    rho = reflectance(spec, rgb, (h, w)) if rho is None else np.asarray(rho, np.float32)
    zm = np.maximum(z, np.float32(1.0)) * np.float32(1e-3)
    rc = rho * np.maximum(cosi, np.float32(1e-4))
    a = rc / (zm * zm)
    sig, gz = spec.signal, spec.grazing
    a50, sw, d50, dw = float(sig["a50"]), float(sig["width"]), float(gz["deg50"]), float(gz["widthDeg"])
    drop = float(spec.dropout)
    if drop > 0:
        cand = hit
    else:  # every other pixel's probability is under 1e-6
        cand = hit & ((a < np.float32(a50 * math.exp(14 * sw))) | (cosi < np.float32(math.cos(math.radians(max(0.0, d50 - 14 * dw))))))
    ci = np.flatnonzero(cand)
    p_s = _sparse_logistic(-(np.log(a.ravel()[ci].astype(np.float64)) - math.log(a50)) / sw)
    p_g = _sparse_logistic((np.degrees(np.arccos(np.clip(cosi.ravel()[ci].astype(np.float64), 0.0, 1.0))) - d50) / dw)
    p_any = 1.0 - (1.0 - p_s) * (1.0 - p_g) * (1.0 - drop)
    lost = field.ravel()[ci] < norm_ppf(p_any)
    patch_inv = np.zeros(h * w, bool)
    patch_inv[ci[lost]] = True
    patch_inv = patch_inv.reshape(h, w)
    sat_inv = (a > np.float32(sig["saturation"])) & hit if sig.get("saturation") is not None else None

    # the steps' draws, last: as many as there are pixels at a step
    edge_inv = np.zeros(h * w, bool)
    edge_inv[idx[rng.random(len(idx)) < p_e]] = True
    edge_inv = edge_inv.reshape(h, w)

    illum = _mask_for(spec.polygon, fr.key, fr.x, fr.y) if fr.mask else np.ones((h, w), bool)
    out_range = hit & ((z < np.float32(mode.min_m * 1000.0)) | (z > np.float32(mode.max_m * 1000.0)))
    invalid = ~hit | ~illum | out_range | edge_inv | patch_inv
    if sat_inv is not None:
        invalid |= sat_inv

    # 3-4. systematic and random error
    s = spec.systematic
    offset, scale, fields = _take_fields(int(fr.seed), int(fr.change), fr.camera, h, w, kernel, float(n["staticMm"]),
                                         float(s["fieldSdMm"]), float(s["offsetSdMm"]), float(s["scaleSd"]))
    sigma = np.sqrt(np.float32(n["sigma0Mm"]) ** 2 + np.float32(n["sigma1MmPerM"]) ** 2 * zm * zm / np.maximum(rc, np.float32(1e-3)))
    d_mm = zb * np.float32(1.0 + scale) + np.float32(offset) + fields + sigma * noise_t

    # 5. quantisation
    q = np.float32(spec.quant_mm)
    mm = np.round(d_mm / q) * q
    out = np.where(invalid | (mm < 1) | (mm > 65535), 0, mm).astype(np.uint16)
    if causes is not None:
        who = np.zeros((3, h * w), bool)  # each patch loss put down to its likeliest rule
        if len(ci):
            k = np.argmax(np.stack([p_s, p_g, np.full_like(p_s, drop)]), 0)
            for j in range(3):
                who[j, ci[lost & (k == j)]] = True
        sig_inv = who[0].reshape(h, w) | (sat_inv if sat_inv is not None else False)
        causes.update({"nohit": ~hit, "illumination": hit & ~illum, "range": out_range, "edge": hit & edge_inv,
                       "signal": hit & sig_inv, "grazing": hit & who[1].reshape(h, w), "dropout": hit & who[2].reshape(h, w),
                       "straddle": straddle})
    return out


def align_to_colour(depth_mm, x_rays, y_rays, colour_intr: Mapping, rotation, translation):
    """The SDK's depth-to-colour transform (k4a_transformation_depth_image_to_color_camera, Orbbec's D2C): every valid
    depth pixel back-projected along its ray, moved into the colour camera's frame (R x + t) and splatted onto its four nearest colour
    pixels, the nearest depth winning; uint16 mm of Z in the colour camera's frame, 0 where nothing landed."""
    import numpy as np

    d = np.asarray(depth_mm)
    v, u_ = np.nonzero(d > 0)
    z = d[v, u_].astype(np.float64) / 1000.0
    x = np.asarray(x_rays)[v, u_] * z
    y = np.asarray(y_rays)[v, u_] * z
    rot = np.asarray(rotation, float)
    p = rot @ np.stack([x, y, z]) + np.asarray(translation, float)[:, None]
    ok = p[2] > 1e-6
    p = p[:, ok]
    uc = colour_intr["cx"] + colour_intr["fx"] * p[0] / p[2] - 0.5  # continuous pixel index (centres at integers)
    vc = colour_intr["cy"] + colour_intr["fy"] * p[1] / p[2] - 0.5
    wc, hc = int(colour_intr["width"]), int(colour_intr["height"])
    zc = np.round(p[2] * 1000.0)
    best = np.full(hc * wc, np.inf)
    u0, v0 = np.floor(uc).astype(np.int64), np.floor(vc).astype(np.int64)
    for du in (0, 1):
        for dv in (0, 1):
            uu, vv = u0 + du, v0 + dv
            sel = (uu >= 0) & (uu < wc) & (vv >= 0) & (vv < hc)
            np.minimum.at(best, vv[sel] * wc + uu[sel], zc[sel])
    out = np.where(np.isfinite(best) & (best <= 65535), best, 0).astype(np.uint16)
    return out.reshape(hc, wc)


# --- the depth sensor's view from the colour camera's own depth (geometry warp) -------------------------------------------

@dataclass(frozen=True)
class Warp:
    """What moving a pinhole camera's depth into the depth sensor's raw grid needs, per (mode, extrinsic, camera)."""
    x: object  # the colour camera's rays (pinhole, centres at +0.5)
    y: object
    covered: object  # raw pixels whose ray (at infinity) falls inside the colour camera's image
    shift: int  # bits of a z-buffer key that hold the source pixel


_WARPS: Dict[tuple, Warp] = {}
_HALF = 0.62  # a source pixel covers raw pixel centres within this many pixels of where it lands (its spacing is <= 1.17 px)


def warp_grid(spec: Spec, intr: Mapping) -> Warp:
    import numpy as np

    shape = (int(intr["height"]), int(intr["width"]))
    key = (spec.mode, spec.rotation, spec.translation, float(intr["fx"]), float(intr["fy"]), float(intr["cx"]), float(intr["cy"]), shape)
    wg = _WARPS.get(key)
    if wg is None:
        x, y = pinhole_rays(intr, shape)
        g = geometry(spec.mode)
        r = np.asarray(spec.rotation, np.float64)
        dx, dy, dz = (r[i, 0] * g.x + r[i, 1] * g.y + r[i, 2] for i in range(3))  # a raw ray's direction in the colour camera
        with np.errstate(invalid="ignore", divide="ignore"):
            uc = intr["cx"] + intr["fx"] * dx / dz - 0.5
            vc = intr["cy"] + intr["fy"] * dy / dz - 0.5
        covered = (dz > 0) & (uc >= -0.5) & (uc <= shape[1] - 0.5) & (vc >= -0.5) & (vc <= shape[0] - 0.5)
        covered.setflags(write=False)
        wg = Warp(x, y, covered, max(18, int(shape[0] * shape[1]).bit_length()))
        if len(_WARPS) > 8:
            _WARPS.clear()
        _WARPS[key] = wg
    return wg


def warp_to_raw(spec: Spec, depth_m, intr: Mapping):
    """A pinhole camera's exact depth (float m, ``intr`` its CM intrinsics) moved into the depth sensor's raw grid: each
    pixel back-projected, carried into the depth sensor's frame (x_d = R^T (x_c - t)), projected through the lens and
    splatted onto the raw pixel centres within 0.62 px, the nearest winning (a z-buffer). Holes (the few raw pixels only the
    depth sensor sees, behind the 32 mm baseline) take their farther neighbour. Returns (depth float32 m: inf where
    nothing was hit, nan outside the colour camera's view; the source pixel's flat index per raw pixel, -1 for none)."""
    import cv2
    import numpy as np

    wg = warp_grid(spec, intr)
    mode = spec.mode
    z = np.asarray(depth_m, np.float32)
    with np.errstate(invalid="ignore"):
        hit = np.isfinite(z) & (z > 0)
    zz = np.where(hit, z, np.float32(1000.0)).ravel()  # nothing hit: a point far out, behind every surface
    r = np.asarray(spec.rotation, np.float32)
    t = np.asarray(spec.translation, np.float32)
    px, py, pz = wg.x.ravel() * zz - t[0], wg.y.ravel() * zz - t[1], zz - t[2]
    xd = r[0, 0] * px + r[1, 0] * py + r[2, 0] * pz
    yd = r[0, 1] * px + r[1, 1] * py + r[2, 1] * pz
    zd = r[0, 2] * px + r[1, 2] * py + r[2, 2] * pz
    with np.errstate(invalid="ignore", divide="ignore"):
        xu, yu = distort(mode, xd / zd, yd / zd)
        u = np.float32(mode.fx) * xu + np.float32(mode.cx)
        v = np.float32(mode.fy) * yu + np.float32(mode.cy)
    w_, h_ = mode.width, mode.height
    with np.errstate(invalid="ignore"):
        ok = (zd > 1e-3) & (u >= -_HALF) & (u <= w_ - 1 + _HALF) & (v >= -_HALF) & (v <= h_ - 1 + _HALF)
    src = np.flatnonzero(ok)
    u, v, zq = u[src], v[src], np.round(np.clip(zd[src], 0.0, 1999.0) * 1e5).astype(np.int64)
    key = (zq << wg.shift) | src
    buf = np.full(h_ * w_, np.iinfo(np.int64).max, np.int64)
    # the nearest pixel centre at or right of (below) the footprint's start: always within it
    u0 = np.maximum(np.ceil(u - _HALF), 0).astype(np.int64)
    v0 = np.maximum(np.ceil(v - _HALF), 0).astype(np.int64)
    base = v0 * w_ + u0
    np.minimum.at(buf, base, key)
    eu = np.flatnonzero((u0 + 1 <= u + _HALF) & (u0 + 1 < w_))  # a second column, a second row, or both
    ev = np.flatnonzero((v0 + 1 <= v + _HALF) & (v0 + 1 < h_))
    np.minimum.at(buf, base[eu] + 1, key[eu])
    np.minimum.at(buf, base[ev] + w_, key[ev])
    euv = np.intersect1d(eu, ev, assume_unique=True)
    np.minimum.at(buf, base[euv] + w_ + 1, key[euv])
    none = np.iinfo(np.int64).max
    hole = np.flatnonzero((buf == none) & wg.covered.ravel())
    for _ in range(2):  # holes take their farthest neighbour (the background a 32 mm baseline uncovers)
        if not len(hole):
            break
        hr, hc = hole // w_, hole % w_
        best = np.full(len(hole), -1, np.int64)
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                if dr or dc:
                    nb = buf[np.clip(hr + dr, 0, h_ - 1) * w_ + np.clip(hc + dc, 0, w_ - 1)]
                    best = np.maximum(best, np.where(nb == none, -1, nb))
        filled = best >= 0
        buf[hole[filled]] = best[filled]
        hole = hole[~filled]
    good = buf != none
    srcmap = np.full(h_ * w_, -1, np.int64)
    srcmap[good] = buf[good] & ((1 << wg.shift) - 1)
    zraw = np.full(h_ * w_, np.nan, np.float32)
    zraw[good] = np.where(hit.ravel()[srcmap[good]], (buf[good] >> wg.shift).astype(np.float32) * np.float32(1e-5), np.float32(np.inf))
    return zraw.reshape(h_, w_), srcmap.reshape(h_, w_)


def gather(img, srcmap, fill=0):
    """A colour camera's image (H x W [x C]) at each raw pixel's source pixel (:func:`warp_to_raw`); ``fill`` for none."""
    import numpy as np

    a = np.asarray(img)
    flat = a.reshape((-1,) + a.shape[2:])
    ext = np.concatenate([flat, np.full((1,) + flat.shape[1:], fill, flat.dtype)])  # the last row: no source
    idx = np.where(srcmap < 0, len(flat), srcmap)
    return np.take(ext, idx, axis=0)


# --- the renderer's side -----------------------------------------------------------------------------------------------

@dataclass
class Job:
    """One modelled stream of one frame, built on the render thread from arrays already read, finished on an encode
    thread (:func:`finish`)."""
    spec: Spec
    frame: Frame
    depth_m: object  # the exact depth (float m): the depth sensor's render (raw=False) or the camera's own image
    rgb: object = None
    raw: bool = False  # depth_m and rgb are Isaac's centred pinhole render, to be resampled onto the raw grid first
    aligned_to: Optional[Mapping] = None  # the colour camera's intrinsics (CM), for the aligned stream
    warp_from: Optional[Mapping] = None  # geometry warp: depth_m and rgb are this camera's (CM intrinsics), to be warped


@functools.lru_cache(maxsize=4)
def _render_rays(mode: Mode):
    import numpy as np

    g = geometry(mode)
    x = ((np.arange(g.render_width, dtype=np.float32) + 0.5 - g.render_width / 2) / np.float32(g.render_f))[None, :]
    y = ((np.arange(g.render_height, dtype=np.float32) + 0.5 - g.render_height / 2) / np.float32(g.render_f))[:, None]
    return (np.ascontiguousarray(np.broadcast_to(x, (g.render_height, g.render_width))),
            np.ascontiguousarray(np.broadcast_to(y, (g.render_height, g.render_width))))


def _cos_on(depth_m, x, y, key):
    import numpy as np

    z = np.asarray(depth_m, np.float32)
    with np.errstate(invalid="ignore"):
        zmm = np.where(np.isfinite(z) & (z > 0), z * np.float32(1000.0), np.float32(np.nan))
    return incidence_cos(zmm, x, y, key)


def finish(job: Job):
    """The job's uint16 image: the modelled depth, or with ``aligned_to`` that depth in the colour camera's image. The
    incidence is taken on the finer grid the depth comes from (the render, or the colour camera's), where a resampled
    grid's repeated pixels would read as flat."""
    depth, rgb, cosi = job.depth_m, job.rgb, None
    if job.raw:
        rx, ry = _render_rays(job.spec.mode)
        cosi = to_raw(job.spec.mode, _cos_on(depth, rx, ry, ("render", job.spec.mode)))
        depth = to_raw(job.spec.mode, depth)
        rgb = None if rgb is None else to_raw(job.spec.mode, rgb)
    elif job.warp_from is not None:
        intr = job.warp_from
        wg = warp_grid(job.spec, intr)
        cos_c = _cos_on(depth, wg.x, wg.y, ("pinhole", float(intr["fx"]), float(intr["fy"]), float(intr["cx"]), float(intr["cy"]),
                                             wg.x.shape))
        rho_c = reflectance(job.spec, rgb, cos_c.shape)
        depth, src = warp_to_raw(job.spec, depth, intr)
        cosi = gather(cos_c, src, 1.0)
        return _aligned(job, apply(job.spec, depth, job.frame, None, cosi=cosi, rho=gather(rho_c, src, 1.0)))
    return _aligned(job, apply(job.spec, depth, job.frame, rgb, cosi=cosi))


def _aligned(job: Job, out):
    if job.aligned_to is not None:
        out = align_to_colour(out, job.frame.x, job.frame.y, job.aligned_to, job.spec.rotation, job.spec.translation)
    return out


def sensor_frame(spec: Spec, camera: str, seed: int, change: int, frame: int) -> Frame:
    """A depth sensor's frame on the raw grid."""
    g = geometry(spec.mode)
    return Frame(camera, seed, change, frame, g.x, g.y, ("raw", spec.mode), True)


def same_frame(spec: Spec, rig_mask: bool, camera: str, intr: Mapping, seed: int, change: int, frame: int) -> Frame:
    """A camera's own pinhole (geometry same): its CM intrinsics, pixel centres at +0.5."""
    shape = (int(intr["height"]), int(intr["width"]))
    key = ("pinhole", float(intr["fx"]), float(intr["fy"]), float(intr["cx"]), float(intr["cy"]), shape)
    x, y = _PINHOLE.get(key) or _PINHOLE.setdefault(key, pinhole_rays(intr, shape))
    return Frame(camera, seed, change, frame, x, y, key, rig_mask)


_PINHOLE: Dict[tuple, tuple] = {}


def due(spec: Optional[Spec], frame: int) -> bool:
    """Whether the modelled streams are recorded at this frame (``recordEvery``)."""
    return spec is not None and int(frame) % spec.record_every == 0


def streams(spec: Optional[Spec], view_ids: Sequence[str] = ()) -> List[str]:
    """The sidecar streams the model adds, ``camera.stream``: none when off."""
    if spec is None:
        return []
    out = [f"{r.camera}.{st}" for r in spec.rigs for st in r.streams]
    if spec.views:
        out += [f"{v}.{STREAM}" for v in view_ids if spec.rig(v) is None]
    return out


def fm_fields(spec: Spec, rig: Rig, stream: str, intr: Mapping, pose: Sequence[float], pose_frame: str, seed: int, change: int,
              shape: Tuple[int, int]) -> tuple:
    """One ``FM`` record's fields (trainer/contract/SESSION_FORMAT.md): the stream's camera model (with its distortion and
    pixel-centre convention) and pose, the model's sha256 and this take's systematic draws for the camera. ``shape`` is
    the modelled image's (the raw grid's for geometry sensor, whose draws the aligned stream shares)."""
    off, sc = take_systematic(spec, seed, change, rig.camera, shape)
    dist = intr.get("distortion") or ()
    return (rig.camera, stream, rig.geometry if stream == STREAM else "aligned", int(intr["width"]), int(intr["height"]),
            round(float(intr["fx"]), 6), round(float(intr["fy"]), 6), round(float(intr["cx"]), 6), round(float(intr["cy"]), 6),
            float(intr.get("pixelCentre", 0.5)), ":".join(repr(float(d)) for d in dist), spec.mode.min_m, spec.mode.max_m,
            *[round(float(v), 7) for v in pose], pose_frame, spec.sha256, round(off, 4), round(sc, 7))


def default_dir() -> str:
    return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "depth_models")


# --- our own Femto Bolts' calibration -------------------------------------------------------------------------------------

ORBBEC_MODELS = {0: "none", 3: "brown-conrady", 4: "brown-conrady-k6"}  # OBCameraDistortionModel values the rational model covers


def from_calibration(doc: Mapping, cal: Mapping) -> Dict:
    """A model document with the depth camera model, distortion and depth-to-colour extrinsic of ``cal``, a
    ``just femto-record`` calibration.json (robot/femto/femto_record.cpp: Orbbec SDK v2's intrinsics, distortion and
    ``depth_to_color`` extrinsic in mm). The illumination polygon and every fitted number stay as they are."""
    depth = (cal.get("streams") or {}).get("depth")
    if not depth:
        raise ValueError("calibration.json has no depth stream")
    k, dist = depth["intrinsic"], depth.get("distortion") or {}
    model = int(dist.get("model", 0))
    if model not in ORBBEC_MODELS:
        raise ValueError(f"distortion model {model} is not one the rational model covers ({ORBBEC_MODELS})")
    ext = (cal.get("extrinsics") or {}).get("depth_to_color")
    if not ext:
        raise ValueError("calibration.json has no depth_to_color extrinsic")
    out = json.loads(json.dumps(doc))
    m = out["mode"]
    m.update({"width": int(depth["width"]), "height": int(depth["height"]), "fx": float(k["fx"]), "fy": float(k["fy"]),
              "cx": float(k["cx"]), "cy": float(k["cy"]),
              "distortion": {n: float(dist.get(n, 0.0)) for n in ("k1", "k2", "k3", "k4", "k5", "k6", "p1", "p2")}})
    rot = [float(v) for v in ext["rot"]]
    out["depthToColour"] = {"rotation": [rot[0:3], rot[3:6], rot[6:9]], "translationM": [float(v) / 1000.0 for v in ext["trans"]],
                            "source": f"femto-record calibration.json, serial {cal.get('serial', '?')} ({cal.get('label', '?')})"}
    parse(out)  # still a valid model
    return out


def main(argv=None) -> int:
    import argparse

    a = argparse.ArgumentParser(description="the twin's Femto Bolt depth model (docs/adr/0039)")
    a.add_argument("--from-calibration", required=True, help="a just femto-record calibration.json")
    a.add_argument("--model", default=os.path.join(default_dir(), "femto-nfov.json"), help="the model file to start from")
    args = a.parse_args(argv)
    with open(args.model, encoding="utf-8") as f:
        doc = json.load(f)
    with open(args.from_calibration, encoding="utf-8") as f:
        cal = json.load(f)
    print(json.dumps(from_calibration(doc, cal), indent=1))
    return 0


if __name__ == "__main__":
    import sys

    sys.exit(main())
