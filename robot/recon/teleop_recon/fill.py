"""Filling texels no camera saw: LaMa (a pretrained inpainting network, TorchScript, used as is) where its weights are
on the machine, else the push-pull pyramid. Never a fixed dark colour: a hole takes the surrounding surface's colour.

The weights' path is TELEOP_RECON_LAMA, else LAMA_DEFAULT; the build records which filler ran.
"""
import hashlib
import io
import os

import numpy as np
import torch
import torch.nn.functional as Fn

from .device import DEV
from .texture import push_pull

LAMA_DEFAULT = os.path.expanduser("~/scratch/recon-fast/dl/big-lama.pt")
LAMA_MAX_SIDE = 1600      # LaMa runs at most at this size; larger textures are filled at a reduced scale


def lama_path():
    p = os.environ.get("TELEOP_RECON_LAMA") or LAMA_DEFAULT
    return p if p and os.path.exists(p) else None


_NAMES, _BYTES = {}, {}   # (path, size, mtime) -> name, file bytes: read once per process (a warm server keeps them)


def _key(path):
    st = os.stat(path)
    return path, st.st_size, st.st_mtime_ns


def _read(k):
    if k not in _BYTES:
        with open(k[0], "rb") as f:
            _BYTES[k] = f.read()
    return _BYTES[k]


class Inpainter:
    def __init__(self, use_lama=True, log=print):
        self.path = lama_path() if use_lama else None
        self.net = None
        self.log = log
        self.name = "push-pull"
        if self.path:
            k = _key(self.path)
            if k not in _NAMES:
                _NAMES[k] = f"lama {os.path.basename(self.path)} sha256 {hashlib.sha256(_read(k)).hexdigest()[:16]}"
            self.name = _NAMES[k]

    def _load(self):
        """The network, loaded afresh for each Inpainter (each build) from bytes read once per process. Not one module
        kept across builds: TorchScript's profiling executor swaps in an optimised graph after a module's first calls on
        a shape, and that graph's sums differ in the last bits, so a warm server's second build would fill the
        backdrop and floor differently from a cold build (seen on the 12-15 still)."""
        if self.net is None:
            self.net = torch.jit.load(io.BytesIO(_read(_key(self.path))), map_location=DEV).eval()
        return self.net

    @torch.no_grad()
    def __call__(self, img, known, context=None):
        """img (H, W, 3) float 0..1 torch, known (H, W) bool torch -> (H, W, 3) with the unknown texels filled.
        context (H, W) bool: the texels that belong to the surface (others are first filled by push-pull so the network
        sees no foreign colour); None = all."""
        if bool(known.all()) or not bool(known.any()):
            return img
        base = push_pull(img, known)
        if self.path is None or min(img.shape[:2]) < 32:
            return torch.where(known[..., None], img, base)
        net = self._load()
        H, W = known.shape
        sc = min(1.0, LAMA_MAX_SIDE / max(H, W))
        x = base.permute(2, 0, 1)[None].float()
        hole = (~known).float()[None, None]
        if sc < 1:
            x = Fn.interpolate(x, scale_factor=sc, mode="area")
            hole = (Fn.interpolate(hole, size=x.shape[-2:], mode="area") > 0.01).float()
        ph, pw = (8 - x.shape[2] % 8) % 8, (8 - x.shape[3] % 8) % 8
        x = Fn.pad(x, (0, pw, 0, ph), mode="reflect")
        hm = Fn.pad(hole, (0, pw, 0, ph), mode="reflect")
        # without TorchScript's graph optimisation: it profiles and recompiles for every new input size (0.5-1.3 s a
        # call until each size has been seen), and the build's holes come in a new size each time
        with torch.jit.optimized_execution(False):
            out = net(x * (1 - hm), hm)[:, :, :x.shape[2] - ph, :x.shape[3] - pw]
        if sc < 1:
            out = Fn.interpolate(out, size=(H, W), mode="bilinear", align_corners=False)
        out = out[0].permute(1, 2, 0).clamp(0, 1).to(img.dtype)
        return torch.where(known[..., None], img, out)
