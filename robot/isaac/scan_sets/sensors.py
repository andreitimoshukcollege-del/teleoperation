"""From the exact picture (``rays.Layers``) to what each sensor gives. Pure functions of (layers, camera, random numbers).

Rough, first versions, to be replaced one by one: the Femto's depth is ADR 0039's model at the camera's own raw grid; the
arm camera's depth is a copy of the wrist camera's error model written for the live twin's tests (branch wrist-depth,
robot/recon/teleop_recon/live/twin_errors.py, measured on sweeps of 2026-12-03); the colour is a simple shaded picture.
"""
from __future__ import annotations

import dataclasses
import functools
import os
import zlib

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL = os.path.join(HERE, "..", "depth_models", "femto-nfov.json")
WIDE_RANGE = (0.25, 2.88)               # the wide binned mode's range, metres (Orbbec's data sheet)
WIDE_HALF_DEG = 60.0


def _read(z, camera):
    """What an errorless sensor reads (mm) for true depths: the camera's own scale and offset, which the scan is told."""
    s, a = getattr(camera, "bias", (1.0, 0.0))
    return np.where(z > 0, (z - a) / s * 1000.0, 0.0)


def perfect_depth(layers, camera):
    """The exact depth in whole millimetres, uint16."""
    return np.clip(np.rint(_read(layers.z.astype(float), camera)), 0, 65535).astype(np.uint16)


@functools.lru_cache(maxsize=4)
def _femto(name, size, K, dist):
    import sys

    root = os.path.dirname(HERE)
    if root not in sys.path:
        sys.path.append(root)
    from teleop_isaac import depth_model as dm

    spec, wide = dm.load(MODEL), size == (512, 512)
    k1, k2, p1, p2, k3, k4, k5, k6 = dist
    lo, hi = WIDE_RANGE if wide else (spec.mode.min_m, spec.mode.max_m)
    mode = dataclasses.replace(spec.mode, name=name, width=size[0], height=size[1], fx=K[0], fy=K[1], cx=K[2], cy=K[3],
                               distortion=(k1, k2, k3, k4, k5, k6, p1, p2), min_m=lo, max_m=hi)
    return dm, dataclasses.replace(spec, mode=mode), wide


def femto_depth(layers, camera, seed, frame, rays):
    """uint16 (h, w) mm, 0 = no reading. seed: the recording's, what stays the same over it is drawn from it."""
    K = camera.K
    dm, spec, wide = _femto(camera.name, tuple(camera.size), (K[0, 0], K[1, 1], K[0, 2], K[1, 2]), tuple(camera.dist))
    x, y = np.nan_to_num(rays[..., 0]).astype(np.float32), np.nan_to_num(rays[..., 1]).astype(np.float32)
    fr = dm.Frame(camera.name, int(seed), 0, int(frame), x, y, ("scan-sets", camera.name, camera.size), not wide)
    z = layers.z
    if wide:
        z = np.where(np.hypot(x, y) < np.tan(np.radians(WIDE_HALF_DEG)), z, 0)
    mm = dm.apply(spec, z, fr, cosi=layers.cos, rho=layers.ir)
    return np.clip(np.rint(_read(mm * 1e-3, camera)), 0, 65535).astype(np.uint16)


# --- the arm's camera, structured light (from twin_errors.py; the numbers' sources are there) ------------------------------

BASELINE_M, MIN_M, MAX_M = 0.0415, 0.200, 3.0       # the projector stands to the right
EDGE_PX, EDGE_SD_PX, EDGE_STEP = 10.0, 5.0, 0.12    # lost at the far side of a step, px at f 614; the step in 1/m
SPEC_P0, SPEC_DEG, SPEC_PATCH_PX = 0.195, 12.9, 20.0  # the projector's straight reflection
GRAZE_DEG, GRAZE_WIDTH_DEG, FLAT_P = 75.0, 4.0, 0.001
NOISE2_MM, NOISE_PX, WARP2_MM = 3.4, 5, 5.0         # x z^2
SCALE_SD, OFFSET_SD_MM, QUANT_INV = 0.002, 1.0, 0.005


def _smooth_unit(rng, h, w, px):
    """Unit normal noise correlated over about px pixels: a coarse grid, enlarged."""
    import cv2

    p = max(1.0, float(px))
    if p == 1.0:
        return rng.standard_normal((h, w), dtype=np.float32)
    g = rng.standard_normal((int(h / p) + 3, int(w / p) + 3), dtype=np.float32)
    oy, ox = rng.random(2)
    M = np.array([[1 / p, 0, ox], [0, 1 / p, oy]], np.float32)
    return 1.5 * cv2.warpAffine(g, M, (w, h), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, borderMode=cv2.BORDER_REPLICATE)


@functools.lru_cache(maxsize=4)
def _arm_take(seed, h, w):
    rng = np.random.default_rng([seed, h, w])
    s, o = rng.standard_normal(2)
    yy, xx = np.mgrid[0:h, 0:w].astype(np.float32) / w
    f = np.zeros((h, w), np.float32)
    for _ in range(4):
        k, a, p = rng.uniform(0.7, 2.0), rng.uniform(0, 2 * np.pi), rng.uniform(0, 2 * np.pi)
        f += np.cos(2 * np.pi * k * (np.cos(a) * xx + np.sin(a) * yy) + p, dtype=np.float32) * np.float32(0.5 ** 0.5)
    return float(s), float(o), f


def _shadow(q, fb):
    """Where something nearer blocks the projector: a z-buffer of the inverse depth q in the projector's own columns."""
    import cv2

    h, w = q.shape
    pad = 2 + int(fb / 0.05)
    c = np.maximum(np.arange(w, dtype=np.float32)[None] - np.float32(fb) * q + pad, 0).astype(np.int32)
    c += (np.arange(h, dtype=np.int32) * (w + pad + 2))[:, None]
    buf = np.zeros(h * (w + pad + 2), np.float32)
    np.maximum.at(buf, c.ravel(), q.ravel())
    np.maximum.at(buf, c.ravel() + 1, q.ravel())
    buf = cv2.morphologyEx(buf.reshape(h, -1), cv2.MORPH_CLOSE, np.ones((1, 5), np.uint8)).ravel()
    return buf[c] > q * np.float32(1.03) + np.float32(0.05)


def arm_depth(layers, camera, seed, rng):
    """uint16 (h, w) mm, 0 = no reading. The gripper is too near to be read, but throws its shadow."""
    import cv2

    from statistics import NormalDist

    h, w = layers.z.shape
    f = float(camera.K[0, 0])
    px, hit = f / 614.0, layers.z > 0
    z = np.where(hit, layers.z, 1e3).astype(np.float32)
    q = (1 / z)[::2, ::2]                       # lost in blocks of 2 x 2, as by the device
    lost, ph = _shadow(q, f * BASELINE_M / 2), px / 2
    width = EDGE_PX * ph + EDGE_SD_PX * ph * _smooth_unit(rng, *q.shape, 6 * ph)
    near = q
    for r in range(1, max(1, int(np.ceil((EDGE_PX + 2 * EDGE_SD_PX) * ph))) + 1):
        near = cv2.dilate(near, np.ones((3, 3), np.uint8))
        step = near - q
        lost |= (step > EDGE_STEP) & (width > r - 0.5) & (step > 0.024 * r * near)
    deg = np.degrees(np.arccos(np.clip(layers.cos[::2, ::2], 0, 1)))
    p = SPEC_P0 * np.exp(-(deg / SPEC_DEG) ** 2) + FLAT_P
    p = np.maximum(p, 1 / (1 + np.exp(np.clip((GRAZE_DEG - deg) / GRAZE_WIDTH_DEG, -30, 30))))
    patch = 0.9 * _smooth_unit(rng, *q.shape, SPEC_PATCH_PX * ph) + 0.436 * rng.standard_normal(q.shape, np.float32)
    lost |= patch < np.interp(p, *_quantiles(NormalDist))
    lost = lost.repeat(2, 0).repeat(2, 1)[:h, :w] | ~hit | (z < MIN_M) | (z > MAX_M)
    s, o, warp = _arm_take(int(seed), h, w)
    n = cv2.boxFilter(rng.standard_normal((h, w), np.float32), cv2.CV_32F, (NOISE_PX, NOISE_PX)) * NOISE_PX
    mm = z * 1e3 * (1 + s * SCALE_SD) + o * OFFSET_SD_MM + z * z * (WARP2_MM * warp + NOISE2_MM * n)
    mm = 1000 / np.maximum(QUANT_INV * np.rint(1000 / np.maximum(mm, 1) / QUANT_INV), 1e-3)
    return np.where(lost, 0, np.clip(np.rint(_read(mm * 1e-3, camera)), 0, 65535)).astype(np.uint16)


@functools.lru_cache(maxsize=1)
def _quantiles(dist):
    p = np.linspace(0, 1, 2049)
    return p, np.array([-9.0] + [dist().inv_cdf(x) for x in p[1:-1]] + [9.0])


# --- colour --------------------------------------------------------------------------------------------------------------

_LINEAR = np.where(np.arange(256) / 255 <= 0.04045, np.arange(256) / 255 / 12.92, ((np.arange(256) / 255 + 0.055) / 1.055) ** 2.4).astype(np.float32)
_x = np.linspace(0, 1, 4096)
_SRGB = (255 * np.where(_x <= 0.0031308, 12.92 * _x, 1.055 * _x ** (1 / 2.4) - 0.055)).astype(np.float32)
# the lens and the sensor's own smoothing, sd in pixels, and the noise (sd of 255 before the JPEG, itself smooth over a pixel):
# set so that edges and flat places come out as in the real pictures of 2026-12-20 (edges 10-90 %: Femto 2.3-2.8 px, arm 0.9-1.1)
BLUR_PX = {"arm": 0.38, "femto": 0.95}
NOISE = {"arm": 1.1, "femto": 1.9}
SKY = 0.45                                          # where no surface is: a bright room


def colour(layers, camera, rng, light=None, exact=False):
    """uint8 (h, w, 3) RGB: the surface's own colour under soft light from above and one lamp with its shadow.
    exact: without the lens's blur and the noise."""
    import cv2

    light = light or {}
    share, level = float(light.get("lamp_share", 0.35)), float(light.get("level", 1.0))
    soft = 0.62 + 0.38 * layers.normal[..., 2]
    e = level * 1.15 * ((1 - share) * soft + (share * 1.6 * layers.lamp if layers.lamp is not None else share))
    lin = _LINEAR[layers.rgb] * e[..., None].astype(np.float32)
    lin[layers.z == 0] = SKY
    kind = "arm" if camera.name.startswith("arm") else "femto"
    if not exact:
        lin = cv2.GaussianBlur(np.minimum(lin, 1.5), (0, 0), BLUR_PX[kind])
    im = _SRGB[np.clip(lin * 4095, 0, 4095).astype(np.int32)]
    if not exact:
        grey, tint = rng.standard_normal(im.shape[:2], np.float32), rng.standard_normal(im.shape, np.float32)
        n = cv2.GaussianBlur(0.85 * grey[..., None] + 0.53 * tint, (0, 0), 0.6)
        im = im + NOISE[kind] / 0.49 * n        # 0.49: what that blur leaves of the sd
    return np.clip(im + 0.5, 0, 255).astype(np.uint8)


def frame_rng(seed, name, frame):
    return np.random.default_rng([int(seed), zlib.crc32(name.encode()), int(frame)])
