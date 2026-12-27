"""How the depth camera on the arm reads what stands before it (Orbbec DaBai DCW, structured light: a projector between two
infrared cameras). The numbers and where each comes from: ``arm-dcw.json``.

The depth is the left camera's picture. The projector and the second camera are to its right, so a near thing throws two
shadows on what is behind it, both to its left. Readings come from a window of pixels: near things lose their rim, a thin
thing lying on a surface is not seen at all, one standing well off it leaves a hole. A smooth surface leaves two holes where it
mirrors the projector into either camera and scattered small ones around them.

What stays while the arm stands and what changes with every picture are kept apart, because the scan takes several pictures
from one place: a steady fault does not average out. The steady part is drawn on the surface, in the table's millimetres,
partly in coordinates that move half as fast as the camera, a little in the picture's own pixels: another place shows the same
surface point about half alike. The device's own places and lenses are no business of this file.
"""
from __future__ import annotations

import functools
import json
import os
import zlib
from statistics import NormalDist

import cv2
import numpy as np

GLOSS = ("matt", "satin", "glossy", "mirror")
TILE = 2048                        # the drawn surfaces repeat after this many cells
CELL_MM = 0.5


@functools.lru_cache(maxsize=1)
def numbers():
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "arm-dcw.json"), encoding="utf-8") as f:
        return {k: v["value"] for k, v in json.load(f).items() if k != "what"}


def _rng(*key):
    return np.random.default_rng([zlib.crc32(k.encode()) if isinstance(k, str) else int(k) for k in key])


@functools.lru_cache(maxsize=16)
def _drawn(seed, name, length, kind):
    """(TILE, TILE) of unit variance that repeats: "rough" falls off with exp(-distance / length), "soft" is smoothed with sd
    ``length``. In cells."""
    r = _rng(seed, "arm dcw", name)
    k = np.fft.rfftfreq(TILE) * 2 * np.pi
    k2 = (np.fft.fftfreq(TILE) * 2 * np.pi)[:, None] ** 2 + k[None] ** 2
    a = (1 + k2 * length ** 2) ** -0.75 if kind == "rough" else np.exp(-k2 * length ** 2 / 2)
    a[0, 0] = 0
    x = np.fft.irfft2(np.fft.rfft2(r.standard_normal((TILE, TILE), np.float32)) * a, (TILE, TILE)).astype(np.float32)
    return x / x.std()


def _at(tile, x, y):
    """The drawn surface at (x, y) cells, repeating."""
    return cv2.remap(tile, (x % (TILE - 1)).astype(np.float32), (y % (TILE - 1)).astype(np.float32), cv2.INTER_LINEAR)


def _cut(tile, r, h, w):
    """A piece of a drawn surface at a random place, turned at random: a new picture each time."""
    k = r.integers(8)
    t = tile if k < 4 else tile.T
    i, j = r.integers(TILE, size=2)
    x = np.take(np.take(t, np.arange(i, i + h) % TILE, 0), np.arange(j, j + w) % TILE, 1)
    x = x[::-1] if k & 1 else x
    return x if k & 2 else -x


def things(world):
    """{"gloss": (bodies, parts)}: each material's gloss as a number, from the scene's materials."""
    n = max((len(b.parts) for b in world.bodies), default=1) + 1
    g = np.zeros((len(world.bodies) + 1, n), np.int8)
    for i, b in enumerate(world.bodies):
        for j, p in enumerate(b.parts):
            g[i, j] = GLOSS.index(p.material.gloss)
    return {"gloss": g}


def hidden(q, shift):
    """Where something nearer stands between the surface and a point to the camera's right: a z-buffer of the inverse depth q
    in that point's own columns. shift: pixels that point sees a thing at 1 m moved."""
    h, w = q.shape
    pad = 2 + int(shift / 0.05)
    c = np.maximum(np.arange(w, dtype=np.float32)[None] - np.float32(shift) * q + pad, 0).astype(np.int32)
    c += (np.arange(h, dtype=np.int32) * (w + pad + 2))[:, None]
    buf = np.zeros(h * (w + pad + 2), np.float32)
    o = np.argsort(q.ravel(), kind="stable")            # the nearest is written last
    c1, q1 = c.ravel()[o], q.ravel()[o]
    buf[c1 + 1] = q1
    np.maximum.at(buf, c1, q1)
    buf = cv2.morphologyEx(buf.reshape(h, -1), cv2.MORPH_CLOSE, np.ones((1, 5), np.uint8)).ravel()
    return buf[c] > q * np.float32(1.03) + np.float32(0.05)


@functools.lru_cache(maxsize=2)
def _rays(size, K, dist):
    from .rig import Camera

    return np.nan_to_num(Camera("", size, np.array(K).reshape(3, 3), np.array(dist), "", np.eye(4)).rays()).astype(np.float32)


@functools.lru_cache(maxsize=1)
def _quantiles():
    p = np.linspace(0, 1, 2049)
    return p, np.array([-9.0] + [NormalDist().inv_cdf(x) for x in p[1:-1]] + [9.0])


def off_mirror(P, N, base, projector):
    """Degrees between the surface (points and normals in the camera's frame) and the one that would mirror the projector into
    the nearer of the two cameras."""
    unit = lambda a: a / np.maximum(np.linalg.norm(a, axis=-1, keepdims=True), 1e-9)
    to = lambda x: unit(np.array([x, 0, 0], np.float32) - P)
    lamp = to(base * projector)
    c = np.maximum(*((unit(lamp + to(x)) * N).sum(-1) for x in (0.0, base)))
    return np.degrees(np.arccos(np.clip(c, -1, 1)))


def still_of(layers, camera, T_base_cam, seed, own):
    """What stays the same while the camera stands: (mm it reads without flicker, how surely a pixel is lost whatever the picture,
    how easily a pixel is lost and against what, both of half the size)."""
    n = numbers()
    h, w = layers.z.shape
    f = float(camera.K[0, 0])
    px = f / 614.0                                      # tests use smaller pictures
    T = np.asarray(T_base_cam, float)
    rays = _rays(tuple(camera.size), tuple(np.asarray(camera.K).ravel()), tuple(np.asarray(camera.dist)))
    hit = layers.z > 0
    q = np.where(hit, 1 / np.maximum(layers.z, 1e-3), 1e-3).astype(np.float32)
    # the window: what is thinner is not seen; it reads as what is behind, or not at all where that is too far away
    half = q[::2, ::2]
    k = max(3, int(round(n["window_px"] * px / 2)) | 1)
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
    seen = cv2.morphologyEx(cv2.morphologyEx(half, cv2.MORPH_OPEN, k), cv2.MORPH_CLOSE, k)
    lost = np.abs(seen - half) * f * n["base_m"] > n["thin_disparity_px"]
    # shadows
    shade = hidden(half, f / 2 * n["base_m"]) | hidden(half, f / 2 * n["base_m"] * n["projector"])
    g = int(round(n["shadow_grows_px"] * px / 2))
    if g and shade.any():
        shade = cv2.dilate(shade.astype(np.uint8), np.ones((3, 2 * g + 1), np.uint8)) > 0
    lost |= shade
    # places on the surface, mm; depth is mixed in, so that upright surfaces are not striped
    small = rays[::2, ::2]
    P = small * (1 / np.maximum(half, 1e-2))[..., None]
    B = (P @ T[:3, :3].T.astype(np.float32) + T[:3, 3].astype(np.float32)) * (1000 / CELL_MM)
    X, Y = B[..., 0] + 0.37 * B[..., 2], B[..., 1] + 0.61 * B[..., 2]
    C = T[:3, 3] * 1000 / CELL_MM / 2
    U, V = X - C[0] - 0.37 * C[2], Y - C[1] - 0.61 * C[2]
    # the rim, uneven
    width = (n["rim_px"] + n["rim_sd_px"] * _at(_drawn(seed, "rim", 6 / CELL_MM, "soft"), U, V)) * px / 2
    near = half
    for r in range(1, max(1, int(np.ceil((n["rim_px"] + 2 * n["rim_sd_px"]) * px / 2))) + 1):
        near = cv2.dilate(near, np.ones((3, 3), np.uint8))
        step = near - half
        lost |= (step * f * n["base_m"] > 2) & (width > r - 0.5) & (step > 0.024 * r * near)
    lost |= (seen > 1 / n["near_m"]) | (seen < 1 / n["far_m"])
    # mirrored light
    N = layers.normal[::2, ::2] @ T[:3, :3].astype(np.float32)
    a = off_mirror(P, N, n["base_m"], n["projector"]) * (0.31 * np.minimum(half, 10)) ** np.float32(n["miss_near_power"])
    gloss = own["gloss"][layers.body[::2, ::2], layers.part[::2, ::2]] if own is not None else np.zeros(a.shape, np.int8)
    p = np.zeros(a.shape, np.float32)
    for i, name in enumerate(GLOSS):
        m = gloss == i
        if m.any():
            p[m] = np.interp(a[m], n["miss_deg"], n["miss"][name])
    deg = np.degrees(np.arccos(np.clip(layers.cos[::2, ::2], 0, 1)))
    p = np.maximum(p, 1 / (1 + np.exp(np.clip((n["graze_deg"][0] - deg) / n["graze_deg"][1], -30, 30))))
    easy = np.interp(p, *_quantiles()).astype(np.float32)
    patch = np.sqrt(1 - n["miss_flicker"]) * _at(_drawn(seed, "holes", n["miss_size_mm"] / CELL_MM, "soft"), U, V)
    # millimetres
    up = lambda x: cv2.resize(x, (w, h), interpolation=cv2.INTER_LINEAR)
    s = n["wave_length_mm"] / CELL_MM
    A, M, F = (np.float32(x ** 0.5) for x in n["wave_shares"])
    wave = A * _at(_drawn(seed, "surface", s, "rough"), X, Y) + M * _at(_drawn(seed, "between", s, "rough"), U, V)
    s2 = n["wave_long_length_mm"] / CELL_MM
    a2 = np.float32(n["wave_long_surface"])
    slow = np.sqrt(a2) * _at(_drawn(seed, "slow surface", s2, "soft"), X, Y) + np.sqrt(1 - a2) * _at(_drawn(seed, "slow", s2, "soft"), U, V)
    mm = 1000 / np.maximum(seen, 1e-3)
    flat = np.abs(seen - half) * f * n["base_m"] < 0.02         # nothing to smooth: the exact depth
    z = np.where(up(flat.astype(np.float32)) > 0.99, layers.z * 1000, up(mm)).astype(np.float32)
    wave = up(wave) + F * _drawn(seed, "pixels", s, "rough")[:h, :w]
    r = np.hypot(rays[..., 0], rays[..., 1])
    far = _rng(seed, "arm dcw far").uniform(*n["far_mm"])
    z = z + np.float32(far) + np.interp(r, *np.transpose(n["bend"])).astype(np.float32) + np.float32(n["wave_mm"]) * (z / 300) ** np.float32(n["wave_power"]) * wave + np.float32(n["wave_long_mm"]) * up(slow)
    return z, lost, ~hit, easy, patch


_last = {}


def depth(layers, camera, T_base_cam, seed, frame, own=None):
    """uint16 (h, w) mm, 0 = no reading, one picture. T_base_cam: where the camera truly is; own: ``things``; frame: the
    picture's number, for what flickers."""
    key = (int(seed), id(layers.z), np.asarray(T_base_cam).tobytes())
    if _last.get("key") != key:
        _last.update(key=key, z=layers.z, still=still_of(layers, camera, T_base_cam, int(seed), own))      # z kept: its id stays taken
    n, (z, lost, none, easy, patch) = numbers(), _last["still"]
    h, w = z.shape
    r = _rng(seed, frame, "arm dcw picture")
    gone = lost | (patch + np.float32(n["miss_flicker"] ** 0.5) * _cut(_drawn(0, "flicker", 3.0, "soft"), r, *patch.shape) < easy)
    gone = gone.repeat(2, 0).repeat(2, 1)[:h, :w] | none        # lost in blocks of 2 x 2, as by the device
    mm = z + z * z * np.float32(1e-6 * n["noise_mm_at_1m"]) * _cut(_drawn(0, "noise", n["noise_px"] * camera.K[0, 0] / 614.0, "rough"), r, h, w)
    s = np.float32(n["step_inv_m"])
    mm = 1000 / np.maximum(s * np.rint(1000 / np.maximum(mm, 1) / s), 1e-3)
    k, a = camera.bias
    return np.where(gone, 0, np.clip(np.rint((mm - 1000 * a) / k), 0, 65535)).astype(np.uint16)
