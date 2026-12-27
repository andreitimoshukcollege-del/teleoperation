"""How a Femto Bolt reads what stands before it, in both its depth modes: fitted to our own recordings (``femto.json``).

A pixel gathers the lamp's light from a small patch around its ray. Each surface in the patch sends a wave whose phase is
its distance; the sensor turns the sum back into one distance. So an edge between two surfaces reads as neither over some
pixels, the brighter one spreads over the darker, and where the sum makes no sense there is no reading. On top of it stand
errors that do not change from frame to frame (the picture bends by a millimetre or two, plastic reads too far), because
the scan takes the median of a hundred frames; then the noise, by the light that came back.
"""
from __future__ import annotations

import functools
import json
import os
import zlib

import cv2
import numpy as np

FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "femto.json")
TURN = np.float32(2 * np.pi)
PRINTED = ("cover", "pages", "print", "label")     # the materials of shapes.py that are paper or card


@functools.lru_cache(maxsize=1)
def _numbers():
    with open(FILE, encoding="utf-8") as f:
        return json.load(f)


def numbers(size):
    """The mode's numbers, by the picture's size."""
    n = _numbers()
    return {k: v["value"] for k, v in (n["both"] | n["wide" if tuple(size) == (512, 512) else "narrow"]).items()}


def _rng(*key):
    return np.random.default_rng(zlib.crc32("/".join(map(str, key)).encode()))


def soft(rng, h, w, px):
    """Unit normal noise that changes over about px pixels."""
    if px <= 1:
        return rng.standard_normal((h, w), np.float32)
    g = rng.standard_normal((int(h / px) + 5, int(w / px) + 5), np.float32)
    g = cv2.GaussianBlur(g, (0, 0), 0.7) * 2.48
    ox, oy = rng.random(2) + 1
    M = np.array([[1 / px, 0, ox], [0, 1 / px, oy]], np.float32)
    return cv2.warpAffine(g, M, (w, h), flags=cv2.INTER_CUBIC | cv2.WARP_INVERSE_MAP, borderMode=cv2.BORDER_REFLECT)


def things(world, seed):
    """What the scene description leaves open, drawn for every body and part by its name and its material's: how much brighter or
    darker than its colour says it is at 850 nm, and how many mm too far each Femto reads it. {"gain": (bodies, parts), "far": (bodies, parts, left and right)}."""
    n = _numbers()["both"]
    parts = max((len(b.parts) for b in world.bodies), default=1)
    gain, far = np.ones((len(world.bodies) + 1, parts + 1), np.float32), np.zeros((len(world.bodies) + 1, parts + 1, 2), np.float32)
    for i, b in enumerate(world.bodies):
        for j, p in enumerate(b.parts):
            r = _rng(seed, "material", b.name, p.material.name)
            g, f = r.standard_normal(), r.uniform(*n["far_paper_mm" if p.material.name in PRINTED else "far_other_mm"]["value"])
            if p.material.ir is None:
                mean, sd = n["brighter_" + (b.kind if b.kind in ("object", "robot") else "room")]["value"]
                gain[i, j] = np.exp(mean + sd * g)
            if b.kind == "object":
                far[i, j] = b.info.get("far_mm", f)         # a real thing's is measured, one number or [left, right]
    return {"gain": gain, "far": far}


def light(layers, camera, rays, own=None):
    """The light each pixel would get back from the one point it looks at, in counts of the infrared pictures."""
    n = numbers(camera.size)
    x, y = np.nan_to_num(rays[..., 0]).astype(np.float32), np.nan_to_num(rays[..., 1]).astype(np.float32)
    r2 = 1 + x * x + y * y
    t = np.degrees(np.arctan(np.sqrt(r2 - 1)))
    if tuple(camera.size) == (512, 512):
        out = t                                             # a round beam
    else:                                                   # a six-sided one, corners left and right, tilted upwards
        v = y - np.float32(n["beam_up"])
        a = np.abs(np.arctan2(v, x)) % (np.pi / 3) - np.pi / 6
        out = np.degrees(np.arctan(np.hypot(x, v) * np.cos(a)))
    beam = np.interp(t, n["beam_deg"], n["beam"]) / (1 + np.exp(np.clip((out - n["beam_end_deg"]) / n["beam_edge_deg"], -30, 30)))
    gain = 1 if own is None else own["gain"][layers.body, layers.part]
    z = np.maximum(layers.z, 0.05)
    a = n["lamp"] * layers.ir * gain * np.maximum(layers.cos, 0.02) ** n["cos_power"] * beam / (r2 * z * z)
    return np.where((layers.z > 0) & np.isfinite(rays[..., 0]), np.minimum(a, 20000), 0).astype(np.float32)


@functools.lru_cache(maxsize=8)
def _bend(name, size, seed):
    """The bend of the whole picture (mm), and how much each pixel's own limit of light differs: the same all recording."""
    n, (w, h) = numbers(size), size
    r = _rng(seed, "femto", name)
    b = sum(np.float32(mm) * soft(r, h, w, px) for px, mm in n["bend"])
    return b, np.exp(np.float32(n["least_scatter"]) * soft(r, h, w, 2))


def _blur(a, n):
    return (1 - n["tail"]) * cv2.GaussianBlur(a, (0, 0), n["blur_px"]) + n["tail"] * cv2.GaussianBlur(a, (0, 0), n["tail_px"])


def torn(z, steps):
    """The far pixel at every step between ``steps`` mm (the surfaces' own slope taken off). Higher steps lose theirs by the two waves."""
    out = np.zeros(z.shape, bool)
    for a, m in ((z, out), (z.T, out.T)):
        d = np.diff(a, axis=1)
        high = np.abs(d[:, 1:-1]) - np.maximum(np.abs(d[:, :-2]), np.abs(d[:, 2:]))
        jump = (high > steps[0]) & (high < steps[1])
        jump &= (a[:, 1:-2] > 0) & (a[:, 2:-1] > 0)
        m[:, 1:-2] |= jump & (d[:, 1:-1] < 0)
        m[:, 2:-1] |= jump & (d[:, 1:-1] > 0)
    return out


def corner(layers, camera, n):
    """Beside the foot of a thing the surface it stands on reads too near (mm), less with the distance from the foot."""
    if layers.normal is None:
        return 0
    b, z, up = layers.body, layers.z, layers.normal[..., 2] > 0.8
    foot = np.zeros(b.shape, np.uint8)
    for a, c in (((slice(1, None), slice(None)), (slice(None, -1), slice(None))), ((slice(None), slice(1, None)), (slice(None), slice(None, -1)))):
        m = (b[a] != b[c]) & (np.abs(z[a] - z[c]) < 0.01) & (up[a] != up[c]) & (z[a] > 0) & (z[c] > 0)
        foot[a] |= m
        foot[c] |= m
    if not foot.any():
        return 0
    d = cv2.distanceTransform(1 - foot, cv2.DIST_L2, 5) * z * 1000 / np.float32(camera.K[0, 0])
    return np.where(up, -n["corner_mm"] * np.exp(-d / n["corner_reach_mm"]), 0).astype(np.float32)


def _far(a, reaches):
    """Light that strays inside the camera, on a small picture: every pixel's share (%) of all that lies within the reach (px)."""
    h, w = a.shape
    out = 0
    for px, share in reaches:
        k = max(1, int(px / 6))
        b = cv2.resize(a, (round(w / k), round(h / k)), interpolation=cv2.INTER_AREA)
        b = cv2.GaussianBlur(b, (0, 0), px / k, borderType=cv2.BORDER_CONSTANT)
        out = out + np.float32(share / 100) * cv2.resize(b, (w, h), interpolation=cv2.INTER_LINEAR)
    return out


def still(layers, camera, seed, rays, own=None):
    """(what a pixel reads on average, mm, 0 = never; its noise, mm; how likely it reads nothing; the infrared picture)."""
    n = numbers(camera.size)
    w, h = camera.size
    bend, own_least = _bend(camera.name, tuple(camera.size), int(seed))
    a = light(layers, camera, rays, own)
    z = 1000 * layers.z.astype(np.float32)
    if own is not None:
        z = z + own["far"][layers.body, layers.part, int(camera.name.startswith("right"))]
    s = _blur(a, n)
    ok = np.maximum(s, 1e-3)
    ray = np.sqrt(1 + np.nan_to_num(rays[..., 0]) ** 2 + np.nan_to_num(rays[..., 1]) ** 2).astype(np.float32)
    z = z * ray                                             # the way of the light, not the depth
    mean = _blur(a * z, n) / ok
    got = []
    for turn in n["wave_mm"]:                               # around the mean, so that a big step still ends on one side
        p = TURN * (z % turn) / turn
        c, d = a * np.cos(p), a * np.sin(p)
        own_c, own_d = _blur(c, n), _blur(d, n)
        q = np.arctan2(own_d, own_c) / TURN - mean / turn
        got.append((mean + turn * (q - np.rint(q)), np.hypot(own_c, own_d)))
        if len(got) == 1 and "stray" in n:                  # light astray shifts the distance; whether a pixel reads is up to its own
            c, d = own_c + _far(c, n["stray"]), own_d + _far(d, n["stray"])
            shift = turn / TURN * np.arctan2(d * own_c - c * own_d, c * own_c + d * own_d) / ray
    (z1, a1), (z2, _) = got
    z1, z2 = z1 / ray, z2 / ray
    clear = a1 / ok
    lost = (np.abs(z1 - z2) > n["agree_mm"]) | (clear < n["clear"]) | (s < 1)
    if "torn_mm" in n:
        lost |= torn(z, n["torn_mm"])
    p = 1 / (1 + np.exp(np.clip((np.log(ok * own_least) - np.log(n["least"])) / n["least_width"], -30, 30)))
    p = np.where(lost | (z1 < 1000 * n["range_m"][0]) | (z1 > 1000 * n["range_m"][1]), 1, p)
    sd = np.sqrt(n["noise_floor"] ** 2 + n["noise"] ** 2 / np.maximum(a1, 1)) * np.maximum(1, z1 / 1500)
    return np.where(p < 0.999, z1 + bend + corner(layers, camera, n) + (shift if "stray" in n else 0), 0), sd, p, s


def still_of(layers, camera, seed, rays, own=None, last={}):
    """``still``, kept as long as the same layers are asked for: with the arm at rest every frame shares them."""
    if last.get("of") is not layers or last["key"] != (camera.name, seed, camera.size):
        last.update(of=layers, key=(camera.name, seed, camera.size), st=still(layers, camera, seed, rays, own))
    return last["st"]


def frame(st, camera, seed, k):
    """One frame of it: mm, 0 = no reading."""
    n = numbers(camera.size)
    z, sd, p, _ = st
    h, w = z.shape
    r = _rng(seed, "frame", camera.name, k)
    odd = r.random() < n["odd_frames"]
    e = r.standard_normal((h, w), np.float32)
    x = cv2.GaussianBlur(e, (0, 0), n["noise_px"])
    x *= 2 * np.sqrt(np.pi) * n["noise_px"]                  # back to a spread of one
    x = np.sqrt(1 - n["noise_own"]) * x + np.sqrt(n["noise_own"]) * r.standard_normal((h, w), np.float32)
    lost = r.random((h, w), np.float32) < p + (n["odd_missing"] if odd else 0)
    return np.where(lost | (z <= 0), 0, z + sd * x * (n["odd_spread"] if odd else 1)).astype(np.float32)


def infrared(st, camera, seed, k):
    """The infrared picture of the same moment, uint16."""
    s = st[3]
    e = _rng(seed, "ir", camera.name, k).standard_normal(s.shape, np.float32)
    return np.clip(np.rint(s + e * np.sqrt(4 + 0.5 * s)), 0, 65535).astype(np.uint16)
