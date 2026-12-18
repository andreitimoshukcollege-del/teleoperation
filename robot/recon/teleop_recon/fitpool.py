"""Worker processes for the object fits, inside a warm server (python -m teleop_recon warm serve --fit-workers N).

The build is launch-bound: the GPU idles most of a fit while Python launches its kernels. A fixed-camera object's
leave-one-out fits (heldout.fit_and_test: the fit without each camera, scored on that camera) are independent of the
main fit and of each other, so worker processes run them while the build process runs the main fit. Processes, not
threads: torch.compile from two threads at once raises, and each process has its own dynamo. A worker compiles on its
first fit and keeps the kernels for later builds of the same camera setup.

A piece runs the same code on the same inputs (pickled exactly) with the same deterministic settings. What can differ
is torch.compile's kernels: they depend on the first shapes a process compiled them for (Inductor's size hints set the
order of the backward's sums; device.kernel_family). So each worker drops its kernels when the camera setup changes,
as the server does, and each piece goes to a fixed worker (its slot), so what a worker compiled before a piece follows
from the order of the builds, never from which worker was free. With both, every pool build matched the serial cold
build byte for byte (the 12-15 still at 30, 70 and 100 % and 12-03, mixed in one server, two orders). Without them it
did not: a worker that had compiled on 12-15 pieces, or one that compiled each piece afresh, fitted 12-03's purple
block without the wrist camera with a held-out IoU 5e-4 off and the shift 1 px off. The identity is measured, not
guaranteed. A cold CLI build has no pool and runs the pieces one after another, as before.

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
    fn, args, fam = pickle.loads(blob)
    from .device import kernel_family
    kernel_family(fam)                      # the build's camera setup: another setup's kernels are dropped, as there
    out = fn(*args)
    peak = _peak_mib()
    import sys
    torch = sys.modules.get("torch")
    if torch is not None and torch.cuda.is_available():
        torch.cuda.empty_cache()            # between pieces a worker holds only its CUDA context, like the server
    return out, os.getpid(), (_reserved_mib(), peak)


def _hello():
    return None, os.getpid(), (_reserved_mib(), _peak_mib())


# ------------------------------------------------------------------------------------------------------ server side
def start(n, log=print):
    """Start n worker processes (spawned, each with torch and CUDA up) and wait for them. n <= 0: no pool.
    Each worker is its own one-process executor, so a piece goes to the worker its slot names (submit): what a worker
    compiled before a piece follows from the order of the builds and their pieces, never from which worker was free."""
    shutdown()
    if n <= 0:
        return
    import torch
    t = time.monotonic()
    exs = [ProcessPoolExecutor(max_workers=1, mp_context=mp.get_context("spawn"), initializer=_init,
                               initargs=(os.getpid(), torch.get_num_threads())) for _ in range(n)]
    with _LOCK:
        _STATE.update(ex=exs, n=n, held={}, peak={}, log=log)
    for f in [ex.submit(_hello) for ex in exs]:    # every worker answers once, with torch and CUDA up
        _, pid, mib = f.result(timeout=300)
        _note(pid, mib)
    log(f"recon-warm: {n} fit workers up in {time.monotonic() - t:.1f} s (pids {sorted(_STATE['held'])})")


def get():
    """The workers' executors (one each), or None (a cold build; no pool configured)."""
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


def submit(slot, fn, *args):
    """A future for fn(*args) in worker slot % n. The arguments are pickled here, now, so a caller may change them
    afterwards."""
    from .device import family
    exs = get()
    blob = pickle.dumps((fn, args, family()), protocol=pickle.HIGHEST_PROTOCOL)
    return exs[slot % len(exs)].submit(_call, blob)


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
    for e in ex or ():
        e.shutdown(wait=True, cancel_futures=True)
