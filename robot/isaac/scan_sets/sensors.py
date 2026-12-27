"""From the exact picture (``rays.Layers``) to what each sensor gives. Pure functions of (layers, camera, random numbers).

The Femto's depth and infrared are ``femto``'s, the arm camera's depth ``arm_dcw``'s, both fitted to our recordings. The colour
is a simple shaded picture.
"""
from __future__ import annotations

import zlib

import numpy as np

from . import arm_dcw, femto


def _read(z, camera):
    """What an errorless sensor reads (mm) for true depths: the camera's own scale and offset, which the scan is told."""
    s, a = getattr(camera, "bias", (1.0, 0.0))
    return np.where(z > 0, (z - a) / s * 1000.0, 0.0)


def perfect_depth(layers, camera):
    """The exact depth in whole millimetres, uint16."""
    return np.clip(np.rint(_read(layers.z.astype(float), camera)), 0, 65535).astype(np.uint16)


def femto_depth(layers, camera, seed, frame, rays, own=None):
    """uint16 (h, w) mm, 0 = no reading. seed: the recording's, what stays the same over it is drawn from it; own: what the
    scene leaves open about its materials (``femto.things``)."""
    st = femto.still_of(layers, camera, seed, rays, own)
    return np.clip(np.rint(_read(femto.frame(st, camera, seed, frame) * 1e-3, camera)), 0, 65535).astype(np.uint16)


def femto_ir(layers, camera, seed, frame, rays, own=None):
    """uint16 (h, w), the infrared picture that comes with the same frame."""
    return femto.infrared(femto.still_of(layers, camera, seed, rays, own), camera, seed, frame)


def arm_depth(layers, camera, T_base_cam, seed, frame, own=None):
    """uint16 (h, w) mm, 0 = no reading: ``arm_dcw``'s, fitted to our recordings. T_base_cam: where the camera truly is."""
    return arm_dcw.depth(layers, camera, T_base_cam, seed, frame, own)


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
