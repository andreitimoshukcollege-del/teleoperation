"""What a colour camera of ours makes of the light that falls into it. One file of numbers per camera, each with where it comes
from: ``colour-femto-left.json``, ``colour-femto-right.json``, ``colour-arm.json``.

In the order light takes: exposure and white balance, the arm's motion while the shutter is open, the lens (softness, nearness,
stray light, dark rim), the contrast curve, colour's own softness, sharpening, noise. The JPEG is the writer's. Exposure is a
rule: the mean of the whole picture goes to the camera's own aim. What it takes to get there says how dim the room is, and
between two evenings we measured, 18 December (``dim`` 0) and 20 December (``dim`` 1), a dimmer room has more noise, a darker
aim, a longer shutter.

Noise is given as it shows after the curve, not before it: to first order the same thing, and what was measured.
"""
from __future__ import annotations

import functools
import json
import os
import zlib

import cv2
import numpy as np

from . import evening

TILE = 1024
FINE = 16384                        # steps of the curve's table over the light 0..1
WIDE_PX = 2.5                       # over so many pixels an evening's "noise_wide" is alike
SETTLING_S = 3.2                    # from here on the exposure only creeps to its aim: an evening's "settle" stretches that part
FILES = {"left": "colour-femto-left.json", "right": "colour-femto-right.json", "arm": "colour-arm.json"}


@functools.lru_cache(maxsize=None)
def _numbers(which):
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), FILES[which]), encoding="utf-8") as f:
        return {k: v["value"] for k, v in json.load(f).items() if k != "what"}


@evening.cached(None)
def numbers(which):
    """The camera's numbers as this evening has them (``evening``)."""
    return evening.change(_numbers(which), "colour", which)


def srgb(light):
    x = np.asarray(light, float)
    return 255 * np.where(x <= 0.0031308, 12.92 * x, 1.055 * np.maximum(x, 1e-9) ** (1 / 2.4) - 0.055)


def unsrgb(v):
    x = np.asarray(v, float) / 255
    return np.where(x <= 0.04045, x / 12.92, ((x + 0.055) / 1.055) ** 2.4)


def contrast(slopes, middle):
    """(level 0..255, its light): the curve whose slope over sRGB's is given at some levels ([[level, slope], ...], in log light
    out over log light in). The middle grey, level 118, needs the light sRGB says; the top is reached at some light of its own."""
    v = np.linspace(1.0, 255.0, 1017)
    s = middle * np.interp(v, *np.array(slopes, float).T)
    y = np.log(unsrgb(v))
    x = np.concatenate([[0], np.cumsum(np.diff(y) * 2 / (s[1:] + s[:-1]))])
    x += np.log(unsrgb(118.0)) - np.interp(118.0, v, x)
    return np.concatenate([[0], v]), np.concatenate([[0], np.exp(x)])


@evening.cached(None)
def table(which):
    """(levels for the light i / FINE * top, top)."""
    n = numbers(which)
    v, x = contrast(n["curve"], n["curve_middle"])
    top = float(x[-1])
    return np.interp(np.linspace(0, top, FINE), x, v).astype(np.float32), top


def _tile(name, kind, px):
    """(TILE, TILE), repeating, sd 1, smooth over px = (across, down)."""
    r = np.random.default_rng([zlib.crc32(name.encode()), kind])
    fy, fx = np.fft.fftfreq(TILE)[:, None], np.fft.rfftfreq(TILE)[None]
    a = np.exp(-2 * np.pi ** 2 * ((fx * px[0]) ** 2 + (fy * px[1]) ** 2))
    a[0, 0] = 0
    x = np.fft.irfft2(np.fft.rfft2(r.standard_normal((TILE, TILE), np.float32)) * a, (TILE, TILE)).astype(np.float32)
    return x / x.std()


@evening.cached(3)
def _tiles(which, h, w):
    """Grey noise (h', w', 1) and coloured noise (h', w', 3), large enough to cut (h, w) out anywhere."""
    n = numbers(which)
    grey = _tile(which, 0, n["noise_px"])
    if wide := evening.value("noise_wide", which):           # a share of it hangs together further
        grey = np.float32((1 - wide) ** 0.5) * grey + np.float32(wide ** 0.5) * _tile(which, 3, (WIDE_PX, WIDE_PX))
    cb, cr = (_tile(which, k, n["noise_colour_px"]) * s for k, s in ((1, n["noise_blue"]), (2, n["noise_red"])))
    colour = np.stack([1.402 * cr, -0.344 * cb - 0.714 * cr, 1.772 * cb], -1)
    grow = lambda x: np.pad(x, ((0, h), (0, w)) + ((0, 0),) * (x.ndim - 2), "wrap")
    return grow(grey)[..., None], grow(colour)


def _noise(which, r, h, w, grey, colour):
    G, C = _tiles(which, h, w)
    out = None
    for T, s in ((G, grey), (C, colour)):
        (i, j), k = r.integers(TILE, size=2), int(r.integers(8))
        x = T[i:i + h, j:j + w]
        x = x[::-1] if k & 1 else x
        x = x[:, ::-1] if k & 2 else x
        x = x * np.float32(-s if k & 4 else s)
        out = x if out is None else out + x
    return out


# The arm camera's grain of 3 December, when its automatic had turned the gain up: sd by brightness; pixels 1, 2 and 4 apart alike by .77, .50 and .26
GRAIN_1203 = ([35, 65, 95, 125, 255], [4.2, 3.7, 2.84, 2.14, 1.6])


def grainy(v, rng, share):
    """The picture v (uint8) with that grain, share times as strong."""
    a, b = (_noise_px(rng, v.shape[:2], px) for px in (0.9, 3.0))
    e = share * (0.6 ** 0.5 * a + 0.4 ** 0.5 * b)[..., None]
    return np.clip(v + e * np.interp(np.arange(256), *GRAIN_1203).astype(np.float32)[v[..., 1:2]] + 0.5, 0, 255).astype(np.uint8)


def _noise_px(rng, shape, px):
    x = cv2.GaussianBlur(rng.standard_normal(shape, np.float32), (0, 0), px)
    return x / x.std()


@functools.lru_cache(maxsize=4)
def _radius2(h, w):
    y, x = np.mgrid[:h, :w].astype(np.float32)
    return ((x - w / 2) ** 2 + (y - h / 2) ** 2) / (w * w / 4 + h * h / 4)


def hunt(n, t, dim, start, settle=1.0):
    """How many times too much light the exposure lets in t seconds after the recording began, while it still looks for its aim.
    settle: how many times as long its last, slow part takes."""
    if t is None:
        return 1.0
    at, stops = np.array(n["hunt"], float).T
    t = t + start
    e = np.interp(t if t < SETTLING_S else SETTLING_S + (t - SETTLING_S) / settle, at, stops)
    return float(2.0 ** (e * (n["hunt_dim"] ** min(max(dim, 0), 1.5) if e > 0 else 1.0)))


def exposure(which, light, stops=0.0, dim=None):
    """(gain, dim) for this picture of the light, any size: the whole picture's mean goes to the camera's aim.
    stops: shift it on purpose. dim: told, for a copy of an evening we know: the grain, the shutter and the settling are that
    evening's, the brightness stays what this light asks for. None: all of it from the light."""
    n, (lut, top) = numbers(which), table(which)
    x = np.maximum(light[::8, ::8].reshape(-1, 3) @ np.float32([0.299, 0.587, 0.114]), 0)
    level = lambda g: float(lut[np.minimum(x * (g * (FINE - 1) / top), FINE - 1).astype(np.int32)].mean())

    def reach(aim):
        lo, hi = -9.0, 9.0
        for _ in range(16):
            m = (lo + hi) / 2
            lo, hi = (m, hi) if level(2 ** m) < aim else (lo, m)
        return lo
    a0, a1 = n["aim"]
    own = float(np.clip((reach(a0) - n["gain_bright"]) / n["stops_to_dim"], -1.0, 2.0))
    g = reach(a0 + (a1 - a0) * max(own, 0.0))
    return 2.0 ** min(g + stops, n["gain_most"]), own if dim is None else dim


def shutter(which, dim):
    """Seconds the shutter is open."""
    a, b = numbers(which)["shutter_ms"]
    return 1e-3 * min(a * (b / a) ** dim, 33.0)


def smear(lin, z, rays, K, T0, T1, share):
    """The picture (h, w, 3) smeared along the way each pixel's surface point took through it: the camera went from pose T0
    to T1, and the shutter was open for ``share`` of that time. What moves by itself is taken as standing."""
    h, w = z.shape
    M = np.linalg.inv(T1) @ T0
    d = np.where(z > 0, z, 5.0).astype(np.float32)
    P = np.nan_to_num(rays).astype(np.float32) * d[..., None]
    q = P.reshape(-1, 3) @ M[:3, :3].T.astype(np.float32) + M[:3, 3].astype(np.float32)
    q = q.reshape(h, w, 3)
    f = np.maximum(q[..., 2], 0.02)
    dx = np.float32(K[0, 0] * share) * (q[..., 0] / f - P[..., 0] / d)
    dy = np.float32(K[1, 1] * share) * (q[..., 1] / f - P[..., 1] / d)
    far = float(np.quantile(np.hypot(dx[::8, ::8], dy[::8, ::8]), 0.98))
    if far < 0.15:
        return lin
    n = int(np.clip(np.ceil(1.2 * far) + 1, 3, 12))
    y, x = np.mgrid[:h, :w].astype(np.float32)
    out = np.zeros_like(lin)
    for s in (np.arange(n) + 0.5) / n - 0.5:
        out += cv2.remap(lin, x + np.float32(s) * dx, y + np.float32(s) * dy, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    return out / n


def picture(which, lin, rngs, seed=0, name="", t=None, moves=None, stops=0.0, gain=None, white=None, dim=None):
    """uint8 (h, w, 3) RGB of the linear light ``lin`` (h, w, 3) float32, 1 = white paper in ordinary light.

    which: "left" "right" "arm". rngs: this picture's random numbers and those of the pictures before it, newest first: they
    share some noise. seed, name: the recording, for when its exposure began to settle. t: seconds since it began; None: long
    ago. moves: (depth, rays, K, camera's pose a little before, a little after, seconds between them). gain: instead of the
    automatic exposure, as (gain, dim). white: (red, blue) over the camera's usual white balance; None: drawn for the recording.
    dim: see ``exposure``."""
    n, (lut, top) = numbers(which), table(which)
    h, w = lin.shape[:2]
    r2 = _radius2(h, w)
    g, dim = gain or exposure(which, lin, stops, dim)
    if t is not None and "hunt" in n:
        start = np.random.default_rng([int(seed), zlib.crc32(name.encode()), 77]).uniform(0, n["hunt_start_s"])
        g *= hunt(n, t, dim, start, evening.value("settle", which, 1.0))
    if moves is not None:
        z, rays, K, T0, T1, dt = moves
        lin = smear(lin, z, rays, K, T0, T1, shutter(which, dim) / dt)
    # white balance: half of what the picture's own mean asks for, and the camera's lean
    m = np.maximum(lin[::8, ::8].reshape(-1, 3).mean(0), 1e-4)
    lean = np.array(n["lean"][0]) + (np.array(n["lean"][1]) - n["lean"][0]) * min(max(dim, 0), 1.5)
    if white is None:                                        # one recording is a little warmer or bluer than the next
        white = np.exp(np.random.default_rng([int(seed), zlib.crc32(name.encode()), 78]).normal(0, n.get("lean_spread", (0.0, 0.0))))
    c = (m[1] / m) ** n["balance"] * [lean[0] * white[0], 1.0, lean[1] * white[1]]
    c = (c / (c @ [0.299, 0.587, 0.114]) * g).astype(np.float32)
    middle, corner = n["blur_px"]
    lit = np.minimum(lin, np.float32(4.0 * top / g))         # what is far too bright spreads no further than this
    soft = [cv2.GaussianBlur(lit, (0, 0), a, sigmaY=b) for a, b in ([middle] if middle == corner else [middle, corner])]
    if moves is not None and "focus" in n:                   # too near for its focus: blur grows with 1 / distance
        far, near, px = n["focus"]
        k = np.where(moves[0] > 0, 1 / np.maximum(moves[0], near), 1 / far) - 1 / far
        k = (np.maximum(k, 0) / (1 / near - 1 / far)) ** 2
        near = cv2.GaussianBlur(lit, (0, 0), px)
        soft = [soft[0] + (near - soft[0]) * cv2.blur(k.astype(np.float32), (5, 5))[..., None]]
    if len(soft) == 2:                                       # the middle's and the corners', mixed by the distance
        k = r2[..., None]
        soft = [soft[0] + (soft[1] - soft[0]) * k]
    a, b = n["rim"]
    x = soft[0] * c + np.float32(n["veil"] * g) * (c / g) * lin[::8, ::8].reshape(-1, 3).mean(0)      # stray light in the lens
    if a or b:
        x = x * (1 - a * r2 - b * r2 * r2)[..., None]
    v = lut[np.clip(x * np.float32((FINE - 1) / top), 0, FINE - 1).astype(np.int32)]
    y = cv2.transform(v, np.float32([[0.299, 0.587, 0.114]]))
    tint = cv2.resize(v - y[..., None], (w // 2, h // 2), interpolation=cv2.INTER_AREA)       # colour is softer than brightness
    a, b = n["colour_blur_px"]
    tint = cv2.resize(cv2.GaussianBlur(tint, (0, 0), a / 2, sigmaY=b / 2), (w, h), interpolation=cv2.INTER_LINEAR)
    much, px = n["sharpen"]                                  # over the grey picture, as cameras do it
    if much:
        y = y + np.float32(much) * (y - cv2.GaussianBlur(y, (0, 0), px))
    v = tint + y[..., None]
    grey, colour = (a * (b / a) ** dim for a, b in (n["noise"], n["noise_colour"]))
    shares = [1.0, *n["noise_before"]][:len(rngs)]
    shares = np.array(shares) / np.linalg.norm(shares)
    e = sum(_noise(which, r, h, w, grey * s, colour * s) for r, s in zip(rngs, shares))
    e *= np.interp(np.arange(256), *np.array(n["noise_level"], float).T).astype(np.float32)[np.clip(v[..., 1:2], 0, 255).astype(np.uint8)]
    return np.clip(v + e + 0.5, 0, 255).astype(np.uint8)
