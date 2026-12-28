"""From the exact picture (``rays.Layers``) to what each sensor gives. Pure functions of (layers, camera, random numbers).

The Femto's depth and infrared are ``femto``'s, the arm camera's depth ``arm_dcw``'s, the colour ``colour``'s, all fitted to our
recordings.
"""
from __future__ import annotations

import zlib

import cv2
import numpy as np

from . import arm_dcw, colour as colour_model, evening, femto, light as light_model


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

_LINEAR = colour_model.unsrgb(np.arange(256)).astype(np.float32)
_SRGB = colour_model.srgb(np.linspace(0, 1, 4096)).astype(np.float32)
SKY = 0.45                                          # where no surface is: a bright room


def linear(layers, light=None, exact=False, toward=None, gloss=None, fine=None):
    """(h, w, 3) float32, 1 = white paper in ordinary light: the surface's own colour under soft light from above and one lamp
    with its shadow. exact: what is far away does not follow the light's level. toward (h, w, 3): unit directions to the camera, needed for a
    light with a sheen; gloss (h, w): ``light.sheen``'s.
    fine: (which pixels have an edge, their (n, 4) layers, toward, gloss), ``World.fine``: these get the mean light of their four looks."""
    light = light or {}
    share, level = float(light.get("lamp_share", 0.35)), float(light.get("level", 1.0))
    soft = 0.62 + 0.38 * layers.normal[..., 2]
    e = level * 1.15 * ((1 - share) * soft + (share * 1.6 * layers.lamp if layers.lamp is not None else share))
    lin = _LINEAR[layers.rgb] * e[..., None].astype(np.float32)
    if layers.bright is not None:
        lin *= layers.bright[..., None]
    if light.get("sheen"):
        if toward is None:
            raise ValueError("a light with a sheen needs the directions to the camera")
        lin += light_model.sheen(layers.normal, toward, light["sheen"], gloss)[..., None]
    lin[layers.z == 0] = SKY * (1.0 if exact else level)
    if fine is not None:
        lin[fine[0]] = linear(fine[1], light, exact, *fine[2:]).mean(1)
    return lin


def colour(layers, camera, rng, light=None, exact=False, before=(), seed=0, name="", t=None, moves=None, toward=None, gloss=None, fine=None):
    """uint8 (h, w, 3) RGB: ``colour``'s, fitted to our recordings. before: the random numbers of the pictures before this one,
    newest first; seed, name, t: the recording and the seconds since it began; moves: how the arm's camera moved (all as in
    ``colour.picture``). toward, gloss, fine: as in ``linear``. exact: the light alone, through sRGB's curve."""
    lin = linear(layers, light, exact, toward, gloss, fine)
    if exact:
        return np.clip(_SRGB[np.clip(lin * 4095, 0, 4095).astype(np.int32)] + 0.5, 0, 255).astype(np.uint8)
    if camera.name == "arm_color" and (px := float((light or {}).get("arm_soft_px", evening.value("arm_soft", "arm") * lin.shape[1] / 640))):       # a day on which its lens was out of focus
        lin = cv2.GaussianBlur(lin, (0, 0), px)
    which = "arm" if camera.name.startswith("arm") else "right" if camera.name.startswith("right") else "left"
    out = colour_model.picture(which, lin, [rng, *before], seed, name, t, moves, float((light or {}).get("exposure_stops", 0.0)),
                                white=(light or {}).get("white"), dim=(light or {}).get("dim"))
    grain = float((light or {}).get("arm_grain", evening.value("arm_grain", "arm"))) if camera.name == "arm_color" else 0.0
    return colour_model.grainy(out, rng, grain) if grain else out


def frame_rng(seed, name, frame):
    return np.random.default_rng([int(seed), zlib.crc32(name.encode()), int(frame)])
