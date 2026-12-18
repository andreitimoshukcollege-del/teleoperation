"""Worker processes for the object fits, inside a warm server (python -m teleop_recon warm serve --fit-workers N).

The build is launch-bound: the GPU idles most of a fit while Python launches its kernels. A fixed-camera object's
leave-one-out fits (heldout.fit_and_test: the fit without each camera, scored on that camera) are independent of the
main fit and of each other, so worker processes run them while the build process runs the main fit. Processes, not
threads: torch.compile from two threads at once raises, and each process has its own dynamo. A worker compiles on its
first fit and keeps the kernels for later builds.

A piece runs the same code on the same inputs (pickled exactly; tensors keep their values) with the same deterministic
settings, so its result is the serial one bit for bit (checked on the 12-15 still, warm, after other builds). A cold
CLI build has no pool and runs the pieces one after another, as before.

Workers are the server's children: they exit when it shuts the pool down (idle exit, stop, a signal), and a watchdog
in each exits it when its parent is gone (a SIGKILLed server leaves no worker behind). A worker that dies breaks the
pool: the build runs the pieces itself, with a warning in the build's warnings, and the next build gets a new pool.
"""
import multiprocessing as mp
import os
import pickle
import threading
import time
from concurrent.futures import ProcessPoolExecutor

ENV_WORKERS = "RECON_FIT_WORKERS"      # warm serve's default for --fit-workers
DEFAULT_WORKERS = 2

_LOCK = threading.Lock()
_STATE = {"ex": None, "n": 0, "held": {}, "peak": {}, "log": None}


# ------------------------------------------------------------------------------------------------------ worker side
def _watch_parent(ppid):
    while True:
        time.sleep(1.0)
        if os.getppid() != ppid:
            os._exit(0)


def _init(ppid, threads):
    threading.Thread(target=_watch_parent, args=(ppid,), daemon=True).start()
    import torch
    from .device import seed_all, CUDA
    torch.set_num_threads(threads)          # the server's CPU thread count: CPU sums split the same way
    seed_all(0)                             # the build's deterministic kernel settings (the pieces draw no numbers)
    if CUDA:
        torch.zeros(1, device="cuda").sum().item()


def _reserved_mib():
    import sys
    torch = sys.modules.get("torch")
    try:
        return int(torch.cuda.memory_reserved() // 2 ** 20) if torch is not None and torch.cuda.is_available() else 0
    except Exception:
        return 0


def _peak_mib():
    import sys
    torch = sys.modules.get("torch")
    try:
        return int(torch.cuda.max_memory_reserved() // 2 ** 20) if torch is not None and torch.cuda.is_available() else 0
    except Exception:
        return 0


def _call(blob):
    fn, args = pickle.loads(blob)
    out = fn(*args)
    peak = _peak_mib()
    import sys
    torch = sys.modules.get("torch")
    if torch is not None and torch.cuda.is_available():
        torch.cuda.empty_cache()            # between pieces a worker holds only its CUDA context, like the server
    return out, os.getpid(), (_reserved_mib(), peak)


def _hello():
    time.sleep(0.1)                         # holds this worker so the next hello reaches another one
    return None, os.getpid(), (_reserved_mib(), _peak_mib())


# ------------------------------------------------------------------------------------------------------ server side
def start(n, log=print):
    """Start n worker processes (spawned, each with torch and CUDA up) and wait for them. n <= 0: no pool."""
    shutdown()
    if n <= 0:
        return
    import torch
    t = time.monotonic()
    ex = ProcessPoolExecutor(max_workers=n, mp_context=mp.get_context("spawn"), initializer=_init,
                             initargs=(os.getpid(), torch.get_num_threads()))
    with _LOCK:
        _STATE.update(ex=ex, n=n, held={}, peak={}, log=log)
    # every worker answers once before the first build (has torch and CUDA up); the executor's own process table
    # names them (a worker that is up first may take several hellos)
    seen = set()
    while True:
        for f in [ex.submit(_hello) for _ in range(n)]:
            _, pid, mib = f.result()
            _note(pid, mib)
            seen.add(pid)
        procs = set(getattr(ex, "_processes", None) or seen)
        if len(procs) >= n and procs <= seen:
            break
        if time.monotonic() - t > 300:
            raise TimeoutError(f"{len(seen)} of {n} fit workers answered in 300 s")
    log(f"recon-warm: {n} fit workers up in {time.monotonic() - t:.1f} s (pids {sorted(_STATE['held'])})")


def get():
    """The pool's executor, or None (a cold build; no pool configured)."""
    with _LOCK:
        return _STATE["ex"]


def size():
    with _LOCK:
        return _STATE["n"] if _STATE["ex"] is not None else 0


def _note(pid, mib):
    held, peak = mib
    with _LOCK:
        _STATE["held"][pid] = held
        _STATE["peak"][pid] = max(peak, _STATE["peak"].get(pid, 0))


def submit(fn, *args):
    """A future for fn(*args) in a worker. The arguments are pickled here, now, so a caller may change them afterwards."""
    ex = get()
    blob = pickle.dumps((fn, args), protocol=pickle.HIGHEST_PROTOCOL)
    return ex.submit(_call, blob)


def result(fut):
    out, pid, mib = fut.result()
    _note(pid, mib)
    return out


def broken():
    """After a worker died: drop this pool (its other workers are shut down) and start a new one of the same size."""
    with _LOCK:
        n, log = _STATE["n"], _STATE["log"] or print
    try:
        start(n, log)
    except Exception as ex:                 # no pool, then: later builds run the pieces themselves
        log(f"recon-warm: could not restart the fit workers ({type(ex).__name__}: {ex}): fits run in the build")
        shutdown()


def held_mib():
    """MiB the workers' torch holds between builds (their reservations after their last piece, near 0: each empties
    its cache; what their CUDA contexts take is already gone from nvidia-smi's free memory)."""
    with _LOCK:
        return sum(_STATE["held"].values()) if _STATE["ex"] is not None else 0


def peak_mib():
    """{worker pid: the most MiB its torch has reserved during a piece}."""
    with _LOCK:
        return dict(_STATE["peak"]) if _STATE["ex"] is not None else {}


def pids():
    with _LOCK:
        return sorted(_STATE["held"]) if _STATE["ex"] is not None else []


def shutdown():
    with _LOCK:
        ex = _STATE["ex"]
        _STATE.update(ex=None, n=0, held={}, peak={})
    if ex is not None:
        ex.shutdown(wait=True, cancel_futures=True)
