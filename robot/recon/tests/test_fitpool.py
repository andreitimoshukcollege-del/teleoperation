"""The warm server's fit workers (teleop_recon/fitpool.py): the leave-one-out fits in worker processes give the serial
results bit for bit, a worker that dies costs a warning and a serial run (never a silent hull), and no worker outlives
its server (shutdown, idle exit, SIGHUP, a SIGKILLed server). CPU only: the workers are spawned processes like on the
GPU, the fits run uncompiled (device.compile_fn compiles only with CUDA)."""
import multiprocessing
import os
import re
import signal
import subprocess
import sys
import tempfile
import time
from concurrent.futures import Future

import numpy as np
import pytest
import torch

from synth import Scene, TABLE_Z
from teleop_recon import fitpool, heldout

from test_fit_heldout import CFG, _views, _entries

RECON = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REAL_WITHOUT = heldout.without


def _scene():
    s = Scene()
    sil, dep = _entries(_views(s, extra=[(0.43, 0.0, 0.45)]), "box")
    Tbp = np.eye(4)
    Tbp[2, 3] = TABLE_Z
    V, _ = s.objects["box"]
    return sil, dep, Tbp, V[V[:, 2] > TABLE_Z + 0.04]


def _fit(scene, warn=None):
    sil, dep, Tbp, P = scene
    return heldout.fit_and_test("box", sil, dep, Tbp, P, "fixed", cfg=CFG, log=lambda *a: None, warn=warn)


def _same(a, b):
    assert a["heldout"] == b["heldout"]
    assert a["why"] == b["why"] and a["accepted"] == b["accepted"]
    assert np.array_equal(np.asarray(a["res"]["dims"]), np.asarray(b["res"]["dims"]))


def _crash_in_worker(*args):
    if multiprocessing.parent_process() is not None:      # in a worker (it imports this module afresh)
        os._exit(3)                     # a worker that dies mid-piece (a segfault, the OOM killer)
    return REAL_WITHOUT(*args)


def _hang_in_worker(*args):
    if multiprocessing.parent_process() is not None:
        time.sleep(120)                 # a worker that hangs mid-piece (a stuck driver call, a deadlock)
    return REAL_WITHOUT(*args)


def _gone(pid, timeout=20.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        try:
            with open(f"/proc/{pid}/stat") as f:
                if f.read().rsplit(")", 1)[1].split()[0] == "Z":
                    return True         # exited; its new parent has not reaped it yet
        except FileNotFoundError:
            return True
        time.sleep(0.2)
    return False


@pytest.fixture
def scene():
    return _scene()


@pytest.fixture
def pool():
    # three processes fit at once on the CPU: a few threads each (the workers take the parent's count), not all cores
    # each, which oversubscribes the machine badly
    n = torch.get_num_threads()
    torch.set_num_threads(max(1, min(4, (os.cpu_count() or 2) // 3)))
    fitpool.start(2, log=lambda m: None)
    yield
    fitpool.shutdown()
    torch.set_num_threads(n)


def test_the_pool_gives_the_serial_result_bit_for_bit(scene, pool):
    pooled = _fit(scene)
    assert len(fitpool.pids()) == 2
    fitpool.shutdown()
    serial = _fit(scene)
    assert len(serial["heldout"]) == 4            # one leave-one-out per camera
    _same(pooled, serial)


def test_the_size_is_measured_while_the_workers_still_fit(scene, pool, monkeypatch):
    done, size, settle = [], heldout.true_size, fitpool.settle
    monkeypatch.setattr(heldout, "true_size", lambda *a, **k: done.append("size") or size(*a, **k))
    monkeypatch.setattr(fitpool, "settle", lambda *a: done.append("settle") or settle(*a))
    _fit(scene)
    assert done == ["size", "settle"]


def test_a_piece_goes_to_the_worker_its_slot_names(pool):
    """What a worker compiled before a piece (torch.compile's kernels depend on it on the GPU) follows from the order
    of the pieces, never from which worker happened to be free."""
    got = [fitpool.result(fitpool.submit(k, os.getpid)) for k in range(4)]
    assert got[0] != got[1] and got == [got[0], got[1]] * 2 and sorted(set(got)) == fitpool.pids()


def test_a_worker_that_dies_costs_a_warning_and_a_serial_run_never_a_silent_hull(scene, pool, monkeypatch):
    before = fitpool.pids()
    monkeypatch.setattr(heldout, "without", _crash_in_worker)
    said = []
    out = _fit(scene, warn=said.append)
    assert len(said) == 1 and said[0].startswith("fit worker error: BrokenProcessPool"), said
    assert "the leave-one-out fits ran in the build" in said[0]
    monkeypatch.setattr(heldout, "without", REAL_WITHOUT)
    fitpool.shutdown()
    _same(out, _fit(scene))                       # the serial run's result: the object kept its fitted shape
    assert all(_gone(p) for p in before)


def test_a_new_pool_replaces_a_broken_one(scene, pool, monkeypatch):
    before = fitpool.pids()
    monkeypatch.setattr(heldout, "without", _crash_in_worker)
    _fit(scene, warn=lambda t: None)
    after = fitpool.pids()
    assert fitpool.size() == 2 and len(after) == 2 and not set(after) & set(before)


def _say(path, what, seconds=0.0):
    time.sleep(seconds)
    with open(path, "a") as f:
        f.write(what)
    return what


def _begun(fut):
    while not fut.running():
        time.sleep(0.01)
    return fut


def test_what_a_worker_has_not_begun_is_taken_back(pool, tmp_path):
    """Pieces keep their order, one that waits can be cancelled, and settle() waits for none that has not begun."""
    said = tmp_path / "said"
    a, b, c, d = [fitpool.submit(0, _say, str(said), x, 0.5 * (x == "a")) for x in "abcd"]
    assert c.cancel() and not _begun(a).cancel()
    assert fitpool.result(d) == "d" and said.read_text() == "abd"
    a, b = [fitpool.submit(1, _say, str(said), x, 0.5) for x in "ab"]
    fitpool.settle([_begun(a), b])
    assert a.done() and not a.cancelled() and b.cancelled() and said.read_text() == "abda"
    assert fitpool.result(fitpool.submit(1, _say, str(said), "e")) == "e" and said.read_text() == "abdae"


def test_a_piece_cancelled_with_its_pool_is_not_waited_for(monkeypatch):
    """Other objects' pieces wait behind one that hangs. They are cancelled with its worker, and wait() takes a
    cancelled future for one still to come: it would sit out the whole timeout for each object."""
    monkeypatch.setattr(fitpool, "PIECE_TIMEOUT_S", 5.0)
    behind = Future()
    assert behind.cancel()
    t = time.monotonic()
    fitpool.settle([behind])
    assert time.monotonic() - t < 2


def test_a_worker_that_hangs_costs_a_warning_a_serial_run_and_a_new_pool(scene, pool, monkeypatch):
    before = fitpool.pids()
    monkeypatch.setattr(heldout, "without", _hang_in_worker)
    monkeypatch.setattr(fitpool, "PIECE_TIMEOUT_S", 2.0)
    said = []
    t = time.monotonic()
    out = _fit(scene, warn=said.append)
    took = time.monotonic() - t
    assert len(said) == 1 and said[0].startswith("fit worker error: TimeoutError: no answer within 2 s"), said
    after = fitpool.pids()
    assert len(after) == 2 and not set(after) & set(before) and all(_gone(p) for p in before)
    assert took < 100                   # never waited out the hung pieces (120 s)
    monkeypatch.setattr(heldout, "without", REAL_WITHOUT)
    fitpool.shutdown()
    _same(out, _fit(scene))


def test_workers_ignore_ctrl_c_and_a_hang_up(pool):
    """The terminal's Ctrl+C or a dropped ssh reaches the whole process group: the server decides (it stops and ends
    its workers); a worker must neither die of it (BrokenProcessPool) nor hand a KeyboardInterrupt back to a build."""
    ps = fitpool.pids()
    for p in ps:
        os.kill(p, signal.SIGINT)
        os.kill(p, signal.SIGHUP)
    time.sleep(0.5)
    got = [fitpool.result(fitpool.submit(k, os.getpid)) for k in range(4)]
    assert sorted(set(got)) == ps == fitpool.pids()


def test_shutdown_ends_the_workers(pool):
    ps = fitpool.pids()
    assert len(ps) == 2
    begun, waits = [fitpool.submit(0, time.sleep, 0.5) for _ in range(2)]
    _begun(begun)
    fitpool.shutdown()
    assert all(_gone(p) for p in ps) and fitpool.get() is None and fitpool.held_mib() == 0
    assert fitpool.result(begun) is None and waits.cancelled()


def _serve(sock, *extra):
    env = dict(os.environ, TELEOP_RECON_DEVICE="cpu", PYTHONUNBUFFERED="1")
    p = subprocess.Popen([sys.executable, "-m", "teleop_recon", "warm", "serve", "--sock", sock, "--fit-workers", "2",
                          *extra], cwd=RECON, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    lines = []
    for line in p.stdout:
        lines.append(line)
        m = re.search(r"fit workers up in .* \(pids \[([0-9, ]+)\]\)", line)
        if m:
            return p, [int(x) for x in m.group(1).split(",")], lines
        if "serving on" in line:
            break
    p.kill()
    p.wait()
    pytest.fail("no fit workers: " + "".join(lines))


@pytest.mark.parametrize("how", ["idle", "sighup", "sigkill"])
def test_no_worker_outlives_its_server(how):
    d = tempfile.mkdtemp(prefix="fitpool-")
    sock = os.path.join(d, "s")
    p = None
    try:
        p, ps, _ = _serve(sock, "--idle-exit-s", "1" if how == "idle" else "600")
        assert len(ps) == 2 and all(not _gone(x, 0) for x in ps)
        if how == "sighup":
            p.send_signal(signal.SIGHUP)
        elif how == "sigkill":
            p.kill()                    # no finally runs: each worker's watchdog sees its parent gone
        p.communicate(timeout=60)
        if how != "sigkill":
            assert p.returncode == 0
        assert all(_gone(x) for x in ps), ps
    finally:
        if p is not None and p.poll() is None:     # a failed check leaves no server (or workers) behind
            p.kill()
            p.wait()
        for f in (sock, sock + ".lock"):
            if os.path.exists(f):
                os.unlink(f)
        os.rmdir(d)
