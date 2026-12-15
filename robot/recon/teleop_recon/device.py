"""Where the build runs: CUDA when torch sees a GPU, else the CPU (the tests, and a machine without one).

TELEOP_RECON_DEVICE=cpu forces the CPU. torch.compile and fused Adam are used on CUDA only: on the CPU they need a
compiler toolchain and buy little at test sizes.
"""
import os
import torch

_want = os.environ.get("TELEOP_RECON_DEVICE", "").strip().lower()
if _want == "cpu" or not torch.cuda.is_available():
    DEV = torch.device("cpu")
else:
    DEV = torch.device(_want or "cuda")
CUDA = DEV.type == "cuda"


def sync():
    if CUDA:
        torch.cuda.synchronize()


def compile_fn(fn):
    if not CUDA or os.environ.get("TELEOP_RECON_NO_COMPILE"):
        return fn
    torch._dynamo.config.recompile_limit = 64
    torch._dynamo.config.cache_size_limit = 64
    return torch.compile(fn, dynamic=True)


def adam(groups, **kw):
    if CUDA:
        kw.setdefault("fused", True)
    return torch.optim.Adam(groups, **kw)


def t32(a):
    import numpy as np
    return torch.as_tensor(np.asarray(a, np.float32), device=DEV)
