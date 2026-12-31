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
    if not compiles():
        return fn
    torch._dynamo.config.recompile_limit = 64
    torch._dynamo.config.cache_size_limit = 64
    return torch.compile(fn, dynamic=True)


_CUDA_ERROR_TEXT = ("CUDA error", "cuda error", "Cuda error: ", "CUDA driver error", "CUBLAS_STATUS", "CUDNN_STATUS",
                    "cuDNN error", "cuFFT error", "cusolver error", "illegal memory access", "device-side assert",
                    "an illegal instruction", "unspecified launch failure")
# nvdiffrast's own: "Cuda error: <number>[<the call>];", 2 is cudaErrorMemoryAllocation. The last is what is left of torch's
# "out of memory" while the driver's files are newer than the driver that runs: writing it, torch asks NVML, and that fails.
_CUDA_OOM_TEXT = ("CUDA out of memory", "CUDA error: out of memory", "CUDA driver error: out of memory", "Cuda error: 2[",
                  "CUFFT_ALLOC_FAILED", "nvmlInit_v2_() INTERNAL ASSERT FAILED")


def gpu_error(ex):
    """"oom" when ex is the GPU running out of memory, "cuda" when it is a CUDA runtime error (an illegal address, a
    device-side assert, a launch failure: the process's CUDA context may be unusable from then on), else None. A fit
    must not turn either into a hull: on the shared GPU an out-of-memory comes from someone else's job, and a CUDA error
    is a broken context, not a property of the object."""
    oom = getattr(torch, "OutOfMemoryError", None) or getattr(torch.cuda, "OutOfMemoryError", None)
    if oom is not None and isinstance(ex, oom):
        return "oom"
    text = str(ex)
    if isinstance(ex, RuntimeError) and any(t in text for t in _CUDA_OOM_TEXT):     # AcceleratorError is one too
        return "oom"
    acc = getattr(torch, "AcceleratorError", None)
    if acc is not None and isinstance(ex, acc):
        return "cuda"
    if isinstance(ex, RuntimeError):
        if any(t in text for t in _CUDA_ERROR_TEXT):
            return "cuda"
    return None


def optional(name, step, undo, warn):
    """step(), one the scan can do without: when it raises, undo() puts back what it changed and warn says so. A broken
    CUDA context goes on up: nothing after it would work either."""
    try:
        return step()
    except Exception as ex:
        if gpu_error(ex) == "cuda":
            raise
        undo()
        warn(name, f"{type(ex).__name__}: {ex}; the scan goes on as before this step")


def cuda_healthy():
    """False when this process's CUDA context no longer works (a sticky error from an earlier kernel), True otherwise
    (also without CUDA)."""
    if not CUDA:
        return True
    try:
        torch.cuda.synchronize()
        torch.zeros(1, device=DEV).add_(1).item()
        return True
    except Exception:
        return False


_FAMILY = [None]
_MADE = [None]              # graphs() when prime() had made them all, None before


def compiles():
    return CUDA and not os.environ.get("TELEOP_RECON_NO_COMPILE")


def graphs():
    """How many graphs torch.compile has made in this process."""
    return torch._dynamo.utils.counters["stats"]["unique_graphs"]


def prime(calls):
    """Make every compiled kernel before a scan needs one: calls() calls the compiled functions in every way the fits do,
    with made-up numbers (prim.prime). Once in a process: some 4 s (25 s while torch's cache on disk is empty, the first
    time on a machine); inside a new server's first fits it took 10 to 22 s.
    torch.compile(dynamic=True) keeps the kernels it built for the first shapes it saw, and Inductor's size hints choose
    their block sizes and reduction splits, so the order of the sums in the backward pass. Made here they are the same in
    every process, whatever it has built: a piece of a fit gives the same bytes wherever it runs."""
    if compiles() and _MADE[0] is None:
        calls()
        _MADE[0] = graphs()


def kernel_family(key):
    """Say which camera setup the next compiled calls belong to (the build calls it once it knows its cameras). On a
    change, the kernels are dropped if a scene's own shapes made one of them (graphs() has grown since prime(), or
    prime() never ran); the next fit makes them all again. Without that a warm process that had built the 12-03 recording
    (wrist and fixed cameras) fitted the 12-15 still (fixed cameras) with 12-03's kernels: its teal box differed from the
    cold build in the last float digits (dims 0.1 mm, IoU 5e-4)."""
    if _FAMILY[0] is not None and key != _FAMILY[0] and compiles() and graphs() != _MADE[0]:
        torch._dynamo.reset()
        _MADE[0] = None
    _FAMILY[0] = key


def family():
    return _FAMILY[0]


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
