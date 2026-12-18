"""Where the build runs: CUDA when torch sees a GPU, else the CPU (the tests, and a machine without one).

TELEOP_RECON_DEVICE=cpu forces the CPU. torch.compile and fused Adam are used on CUDA only: on the CPU they need a
compiler toolchain and buy little at test sizes.
"""
import os
import random
import threading

# cuBLAS needs this before CUDA starts to give the same sums on every run (torch.use_deterministic_algorithms).
os.environ.setdefault("CUBLAS_WORKSPACE_CONFIG", ":4096:8")

import torch

_want = os.environ.get("TELEOP_RECON_DEVICE", "").strip().lower()
if _want == "cpu" or not torch.cuda.is_available():
    DEV = torch.device("cpu")
else:
    DEV = torch.device(_want or "cuda")
CUDA = DEV.type == "cuda"


def seed_all(seed=0):
    """One seed for every random source the build touches (Python, numpy's legacy global, torch on CPU and CUDA,
    Open3D), and deterministic kernels where torch has them, so two builds of the same inputs give the same scan.
    Kernels without a deterministic version (CUDA index_add_ on floats) only warn: their sums differ in the last
    bits, which the fits' thresholds do not see."""
    import numpy as np
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)
    if torch.cuda.is_available():
        torch.cuda.manual_seed_all(seed)
    torch.backends.cudnn.benchmark = False
    torch.backends.cudnn.deterministic = True
    torch.use_deterministic_algorithms(True, warn_only=True)
    try:
        import open3d as o3d
        o3d.utility.random.seed(seed)
    except (ImportError, AttributeError):
        pass


def sync():
    if CUDA:
        torch.cuda.synchronize()


def compile_fn(fn):
    if not CUDA or os.environ.get("TELEOP_RECON_NO_COMPILE"):
        return fn
    torch._dynamo.config.recompile_limit = 64
    torch._dynamo.config.cache_size_limit = 64
    return torch.compile(fn, dynamic=True)


_POOL = []
_POOL_LOCK = threading.Lock()


def parallel():
    """A shared pool of worker threads for independent pieces of a build (the two cameras' tripods), or None when
    TELEOP_RECON_SERIAL is set. A piece runs the same kernels on the same inputs on one CUDA stream whichever
    thread launches it, so its results are bit for bit the serial ones; the build is launch-bound (the GPU idles most of
    a fit), and torch launches kernels without the GIL, so the threads overlap. Torch's grad mode is per thread: a piece
    sets what it needs itself. Nothing that calls a compile_fn function may run here: torch.compile from two threads at
    once raises ("Detected that you are using FX to symbolically trace a dynamo-optimized function"), and an object fit
    that raises falls back to its hull."""
    if os.environ.get("TELEOP_RECON_SERIAL"):
        return None
    with _POOL_LOCK:
        if not _POOL:
            from concurrent.futures import ThreadPoolExecutor
            _POOL.append(ThreadPoolExecutor(max_workers=4, thread_name_prefix="recon-par"))
        return _POOL[0]


def adam(groups, **kw):
    if CUDA:
        kw.setdefault("fused", True)
    return torch.optim.Adam(groups, **kw)


def t32(a):
    import numpy as np
    return torch.as_tensor(np.asarray(a, np.float32), device=DEV)
