"""Worker processes for the object fits, inside a warm server (python -m teleop_recon warm serve --fit-workers N).

The build is launch-bound: the GPU idles most of a fit while Python launches its kernels. A fixed-camera object's
leave-one-out fits (heldout.fit_and_test: the fit without each camera, scored on that camera) are independent of the
main fit and of each other, so worker processes run them while the build process runs the main fit. Processes, not
threads: torch.compile from two threads at once raises, and each process has its own dynamo. A worker makes its kernels
when it starts, beside the server's own (prim.prime: some 4 s, before the first build).

A piece runs the same code on the same inputs (pickled exactly) with the same deterministic settings. What can differ
is torch.compile's kernels: they depend on the first shapes a process compiled them for (Inductor's size hints set the
order of the backward's sums; device.kernel_family). prim.prime makes them all with the same made-up shapes in every
process, so a piece gives the same bytes in the build, in either worker and in a cold build. Before, a worker that had
compiled on 12-15 pieces fitted 12-03's purple block without the wrist camera with a held-out IoU 5e-4 off and the shift
1 px off. Should a scene ever ask for a kernel that prime() doesn't know, it is made from that scene's shapes, as before:
each worker then drops them all when the camera setup changes, as the server does. The identity is measured, not
guaranteed. A cold CLI build has no pool and runs the pieces one after another.

Each piece waits for one worker (its slot), and the build takes back what that has not begun when it wants it
(Future.cancel) or has nothing else to do (settle). Without that, one worker let 12-20's re-scan wait 1.8 s for two hulls
of 0.3 s, behind other objects' fits.

Workers are the server's children: they exit when it shuts the pool down (idle exit, stop, a signal), and a watchdog
in each exits it when its parent is gone (a SIGKILLed server leaves no worker behind). They ignore SIGINT and SIGHUP,
which a terminal sends to the whole process group (Ctrl+C, the ssh dropping): the server stops on them and ends its
workers after the build it is running, which then finishes with them. A worker that dies, or a piece that has not
answered within PIECE_TIMEOUT_S (a hung worker), breaks the pool: the build runs the pieces itself, with a warning in
the build's warnings ("fit worker error: ..."), and the pool is killed and started again. Such a build's scan is the
serial one but for that warning, so its manifest is not byte-identical to a cold build's.
"""
import multiprocessing as mp
import os
import pickle
import signal
import threading
import time
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor, wait

ENV_WORKERS = "RECON_FIT_WORKERS"      # warm serve's default for --fit-workers
DEFAULT_WORKERS = 2
PIECE_TIMEOUT_S = 600.0                 # a piece takes 2-20 s warm, ~10 s more when it compiles: longer is a hung worker
SHUTDOWN_GRACE_S = 30.0                 # an idle worker exits at once when asked; one that does not is killed

_LOCK = threading.Lock()
_STATE = {"ex": None, "n": 0, "held": {}, "peak": {}, "log": None}


# ------------------------------------------------------------------------------------------------------ worker side
def _watch_parent(ppid):
    while True:
        time.sleep(1.0)
        if os.getppid() != ppid:
            os._exit(0)


def _init(ppid, threads):
    for sig in (signal.SIGINT, signal.SIGHUP):  # the process group's Ctrl+C or hang-up is the server's to act on
        signal.signal(sig, signal.SIG_IGN)
    threading.Thread(target=_watch_parent, args=(ppid,), daemon=True).start()
    import torch
    from .device import seed_all, CUDA
    torch.set_num_threads(threads)          # the server's CPU thread count: CPU sums split the same way
    seed_all(0)                             # the build's deterministic kernel settings (the pieces draw no numbers)
    if CUDA:
        torch.zeros(1, device="cuda").sum().item()
    _prime(print)


def _prime(log):
    """Make the fits' kernels. No reason not to start when it fails (the card is full): a fit then makes them."""
    from . import prim
    try:
        prim.prime()
    except Exception as ex:
        log(f"recon-warm: WARNING the fits' kernels are not made yet ({type(ex).__name__}: {ex})")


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
    from . import prim
    from .device import kernel_family
    kernel_family(fam)                      # the build's camera setup: kernels of another setup's shapes are dropped, as there
    prim.prime()                            # ... and all made again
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
class _Worker:
    """One worker process, and a thread that hands it its pieces one after another: an executor of processes takes two at
    once, and what that has taken can't be taken back."""

    def __init__(self, threads):
        self.ex = ProcessPoolExecutor(max_workers=1, mp_context=mp.get_context("spawn"), initializer=_init,
                                      initargs=(os.getpid(), threads))
        self.hand = ThreadPoolExecutor(1, thread_name_prefix="recon-fit")

    def submit(self, fn, *args):
        return self.hand.submit(lambda: self.ex.submit(fn, *args).result())


def start(n, log=print, beside=_prime):
    """Start n worker processes (spawned, each with torch and CUDA up) and wait for them. n <= 0: no pool.
    This process does beside(log) meanwhile: at least its own kernels."""
    shutdown()
    if n <= 0:
        return
    import torch
    t = time.monotonic()
    ws = [_Worker(torch.get_num_threads()) for _ in range(n)]
    with _LOCK:
        _STATE.update(ex=ws, n=n, held={}, peak={}, log=log)
    up = [w.submit(_hello) for w in ws]         # every worker answers once, with torch, CUDA and its kernels up
    beside(log)
    for f in up:
        _, pid, mib = f.result(timeout=300)
        _note(pid, mib)
    log(f"recon-warm: {n} fit workers up in {time.monotonic() - t:.1f} s (pids {sorted(_STATE['held'])})")


def get():
    """The workers, or None (a cold build; no pool configured)."""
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
    """A future for fn(*args) in worker slot % n, after the pieces that has already. Its cancel() takes it back unless the
    worker has begun it. The arguments are pickled here, now, so a caller may change them afterwards."""
    from .device import family
    ws = get()
    blob = pickle.dumps((fn, args, family()), protocol=pickle.HIGHEST_PROTOCOL)
    fut = ws[slot % len(ws)].submit(_call, blob)
    fut.pool = ws                           # a piece that failed with a pool already replaced doesn't end the new one
    return fut


def result(fut, timeout=None):
    """fn(*args) of a submitted piece; concurrent.futures.TimeoutError after timeout (default PIECE_TIMEOUT_S) s."""
    out, pid, mib = fut.result(timeout=PIECE_TIMEOUT_S if timeout is None else timeout)
    _note(pid, mib)
    return out


def settle(futures):
    """Take back those of these pieces that no worker has begun, and wait until the others are over, PIECE_TIMEOUT_S at
    most (for a cancelled one wait() alone would sit that time out)."""
    wait([f for f in futures if not f.cancel()], timeout=PIECE_TIMEOUT_S)


def broken():
    """After a worker died or hung: kill this pool's workers and start a new pool of the same size."""
    with _LOCK:
        n, log = _STATE["n"], _STATE["log"] or print
    shutdown(kill=True)
    try:
        start(n, log)
    except Exception as ex:                 # no pool, then: later builds run the pieces themselves
        log(f"recon-warm: could not restart the fit workers ({type(ex).__name__}: {ex}): fits run in the build")
        shutdown(kill=True)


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


def _procs(w):
    return list((getattr(w.ex, "_processes", None) or {}).values())   # ProcessPoolExecutor's own (Python < 3.14)


def shutdown(kill=False):
    """End the workers: asked to exit, and killed if they have not within SHUTDOWN_GRACE_S (kill: at once). Never
    waits on a hung worker."""
    with _LOCK:
        ws = list(_STATE["ex"] or ())
        _STATE.update(ex=None, n=0, held={}, peak={})
    for w in ws:                            # what none has begun is cancelled
        w.hand.shutdown(wait=False, cancel_futures=True)
    procs = [p for w in ws for p in _procs(w)]
    if kill:
        for p in procs:
            p.kill()
    for w in ws:
        w.ex.shutdown(wait=False)
    end = time.monotonic() + (0 if kill else SHUTDOWN_GRACE_S)
    for p in procs:
        p.join(max(0.0, end - time.monotonic()))
        if p.is_alive():
            p.kill()
            p.join(5.0)
    for w in ws:
        w.ex.shutdown(wait=True)
