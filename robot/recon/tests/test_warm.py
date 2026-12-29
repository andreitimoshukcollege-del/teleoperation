"""The warm build's server and client (teleop_recon/warm.py) on a stub build: no GPU, no models. That a warm build's
files equal a cold build's is a property of the build (it seeds everything per build and keeps no state); it was checked
on the 12-15 still on the GPU machine (docs/recon-scan-delivery.md), which these CPU tests cannot do."""
import io
import os
import socket
import tempfile
import threading
import time

import pytest

from teleop_recon import warm


@pytest.fixture
def sock():
    d = tempfile.mkdtemp(prefix="rw", dir="/tmp")     # a Unix socket path must stay under ~100 bytes
    p = os.path.join(d, "warm.sock")
    yield p
    for f in (p, p + ".lock"):
        if os.path.exists(f):
            os.unlink(f)
    os.rmdir(d)


class Calls:
    def __init__(self, code=0):
        self.code, self.seen = code, []

    def __call__(self, argv):
        self.seen.append((list(argv), os.getcwd()))
        print("built", *argv)
        return self.code


def start(path, runner, gpu_wait=lambda log: True, fp=None, idle_exit_s=60.0):
    srv = warm.Server(path, idle_exit_s, runner=runner, gpu_wait=gpu_wait, fp=fp or warm.fingerprint(),
                      log=lambda m: None)
    assert srv.bind()
    t = threading.Thread(target=srv.serve_forever, daemon=True)
    t.start()
    return srv, t


def finish(srv, t):
    srv.stopping.set()
    t.join(10)
    srv.close()
    assert not t.is_alive()


def client(argv, path, cold=None):
    out, err = io.StringIO(), io.StringIO()
    cold = cold or Calls(code=9)
    code = warm.build(argv, path, out, err, cold=cold)
    return code, out.getvalue(), cold


def test_a_build_runs_on_the_server_in_the_clients_folder_and_streams_its_output(sock, tmp_path, monkeypatch):
    runner = Calls(code=0)
    srv, t = start(sock, runner)
    try:
        monkeypatch.chdir(tmp_path)
        code, out, cold = client(["--out", "x.tscan"], sock)
        code2, out2, _ = client(["--out", "y.tscan"], sock)
    finally:
        finish(srv, t)
    assert code == 0 and code2 == 0 and cold.seen == []
    assert out.splitlines()[0].startswith("recon-warm: warm build #1 on ")
    assert out2.splitlines()[0].startswith("recon-warm: warm build #2 on ")
    assert "built --out x.tscan" in out
    assert runner.seen == [(["--out", "x.tscan"], str(tmp_path)), (["--out", "y.tscan"], str(tmp_path))]
    assert os.getcwd() == str(tmp_path) and not os.path.exists(sock)


def test_the_build_exit_code_and_a_crash_reach_the_client(sock):
    def crash(argv):
        raise RuntimeError("boom")
    srv, t = start(sock, Calls(code=2))
    try:
        assert client([], sock)[0] == 2
    finally:
        finish(srv, t)
    srv, t = start(sock, crash)
    try:
        code, out, _ = client([], sock)
    finally:
        finish(srv, t)
    assert code == 1


def test_no_server_builds_cold_in_process(sock):
    code, out, cold = client(["--out", "a"], sock)
    assert code == 9 and cold.seen and cold.seen[0][0] == ["--out", "a"]
    assert out.startswith("recon-warm: cold build in-process (no server at ")


def test_a_server_running_other_code_is_not_used(sock):
    runner = Calls()
    srv, t = start(sock, runner, fp="0" * 64)
    try:
        code, out, cold = client([], sock)
    finally:
        finish(srv, t)
    assert code == 9 and runner.seen == [] and cold.seen
    assert out.startswith("recon-warm: cold build in-process (the server runs other code: 00000000")


def test_a_changed_TELEOP_RECON_variable_changes_the_fingerprint(monkeypatch):
    monkeypatch.delenv("TELEOP_RECON_NO_COMPILE", raising=False)
    a = warm.fingerprint()
    monkeypatch.setenv("TELEOP_RECON_NO_COMPILE", "1")
    assert warm.fingerprint() != a


def test_RECON_WARM_off_builds_cold_even_with_a_server(sock, monkeypatch):
    runner = Calls()
    srv, t = start(sock, runner)
    try:
        monkeypatch.setenv("RECON_WARM", "off")
        code, out, cold = client([], sock)
    finally:
        finish(srv, t)
    assert code == 9 and runner.seen == [] and out.startswith("recon-warm: cold build in-process (RECON_WARM=off)")


def test_a_busy_gpu_answers_75_and_runs_no_build(sock):
    runner = Calls()
    srv, t = start(sock, runner, gpu_wait=lambda log: (log("no room"), False)[1])
    try:
        code, out, cold = client([], sock)
    finally:
        finish(srv, t)
    assert code == warm.EXIT_GPU_BUSY == 75 and runner.seen == [] and cold.seen == [] and "no room" in out


def test_wait_gpu_counts_the_servers_own_memory_and_gives_up_after_its_wait():
    slept = []
    assert warm.wait_gpu(print, need=10000, wait_s=0, free_fn=lambda: 9000, held_fn=lambda: 1500)
    assert not warm.wait_gpu(lambda m: None, need=10000, wait_s=30, free_fn=lambda: 9000, held_fn=lambda: 0,
                             sleep=slept.append)
    assert slept == [10, 10, 10]
    assert warm.wait_gpu(print, need=10 ** 9, wait_s=0, free_fn=lambda: None, held_fn=lambda: 0)   # no GPU


def test_a_second_server_on_the_same_socket_exits_3_and_a_stale_socket_is_replaced(sock):
    srv, t = start(sock, Calls())
    try:
        assert warm.serve(sock, 60.0, log=lambda m: None) == warm.EXIT_ALREADY_SERVING
        assert warm.status(sock)["builds"] == 0
    finally:
        finish(srv, t)
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)      # a socket file nobody listens on
    s.bind(sock)
    s.close()
    assert os.path.exists(sock) and warm.status(sock, timeout=1) is None
    srv, t = start(sock, Calls())
    try:
        assert warm.status(sock) is not None
    finally:
        finish(srv, t)


def test_the_server_exits_when_idle_and_on_stop(sock):
    srv, t = start(sock, Calls(), idle_exit_s=0.3)
    t.join(10)
    assert not t.is_alive()
    srv.close()
    srv, t = start(sock, Calls())
    assert warm.stop(sock)["ok"]
    t.join(10)
    assert not t.is_alive()
    srv.close()
    assert warm.status(sock, timeout=1) is None


def test_builds_queue_one_at_a_time(sock):
    active, most = [0], [0]
    lock = threading.Lock()

    def slow(argv):
        with lock:
            active[0] += 1
            most[0] = max(most[0], active[0])
        time.sleep(0.2)
        with lock:
            active[0] -= 1
        return 0
    srv, t = start(sock, slow)
    try:
        codes = []
        th = [threading.Thread(target=lambda: codes.append(client([], sock)[0])) for _ in range(3)]
        [x.start() for x in th]
        [x.join(20) for x in th]
    finally:
        finish(srv, t)
    assert codes == [0, 0, 0] and most[0] == 1 and srv.builds == 3


def test_each_build_loads_its_own_inpainting_network(tmp_path, monkeypatch):
    """A warm server reads LaMa's file once but loads a fresh module per build: TorchScript's profiling executor swaps
    in an optimised graph after a module's first calls, and its last bits differ, so a module kept across builds made
    the second build's backdrop and floor differ from a cold build's."""
    import torch
    from teleop_recon import fill

    class Net(torch.nn.Module):
        def forward(self, x, m):
            return x * (1 - m) + 0.5 * m
    p = tmp_path / "net.pt"
    torch.jit.script(Net()).save(str(p))
    monkeypatch.setenv("TELEOP_RECON_LAMA", str(p))
    reads = []
    real = fill._read
    monkeypatch.setattr(fill, "_read", lambda k: reads.append(k) or real(k))
    a, b = fill.Inpainter(log=lambda *x: None), fill.Inpainter(log=lambda *x: None)
    assert a.name == b.name and a.name.startswith("lama net.pt sha256 ")
    assert a._load() is not b._load() and a._load() is a._load()
    assert len(fill._BYTES) >= 1 and all(k[0] == str(p) for k in reads)
    img, known = torch.rand(40, 40, 3), torch.ones(40, 40, dtype=torch.bool)
    known[10:20, 10:20] = False
    assert torch.equal(a(img, known), b(img, known))


def test_compiled_kernels_are_dropped_when_the_camera_setup_changes_and_kept_within_one(monkeypatch):
    """torch.compile's kernels depend on the first shapes they saw (the order of the backward's sums): a warm process
    drops them when a build's camera setup differs from the last one's (device.kernel_family)."""
    import torch
    from teleop_recon import device
    resets = []
    monkeypatch.setattr(device, "CUDA", True)
    monkeypatch.delenv("TELEOP_RECON_NO_COMPILE", raising=False)
    monkeypatch.setattr(torch._dynamo, "reset", lambda: resets.append(1))
    monkeypatch.setattr(device, "_FAMILY", [None])
    monkeypatch.setattr(device, "_MADE", [None])
    a, b = ("fixed", ("left", "right"), ()), ("wrist+fixed", ("left", "right"), ("wrist",))
    device.kernel_family(a)                 # the process's first build: nothing compiled yet
    device.kernel_family(a)
    assert resets == [] and device.family() == a
    device.kernel_family(b)
    assert len(resets) == 1 and device.family() == b
    device.kernel_family(b)
    device.kernel_family(a)
    assert len(resets) == 2
    monkeypatch.setenv("TELEOP_RECON_NO_COMPILE", "1")     # nothing is compiled: nothing to drop
    device.kernel_family(b)
    assert len(resets) == 2


def test_kernels_made_before_the_first_scan_stay_until_a_scan_makes_one_of_its_own(monkeypatch):
    import torch
    from teleop_recon import device
    resets, primed, n = [], [], [7]
    monkeypatch.setattr(device, "CUDA", True)
    monkeypatch.delenv("TELEOP_RECON_NO_COMPILE", raising=False)
    monkeypatch.setattr(torch._dynamo, "reset", lambda: resets.append(1))
    monkeypatch.setattr(device, "graphs", lambda: n[0])
    monkeypatch.setattr(device, "_FAMILY", [None])
    monkeypatch.setattr(device, "_MADE", [None])

    def calls():
        primed.append(1)
        n[0] += 24
    for key in ("fixed", "wrist", "fixed"):             # a re-scan, a full scan, a re-scan: made once, kept
        device.kernel_family(key)
        device.prime(calls)
    assert primed == [1] and resets == []
    n[0] += 1                                           # a fit made one from its own scene's shapes
    device.kernel_family("fixed")
    assert resets == []                                 # it serves this camera setup still
    device.kernel_family("wrist")
    device.prime(calls)
    assert primed == [1, 1] and resets == [1]           # and is gone with the next one
    monkeypatch.setenv("TELEOP_RECON_NO_COMPILE", "1")
    monkeypatch.setattr(device, "_MADE", [None])
    device.prime(calls)
    assert primed == [1, 1]                             # nothing is compiled, so nothing to make


# ------------------------------------------------------------------------------------------- round 3 review findings
def test_the_networks_are_loaded_before_the_first_scan_and_a_missing_one_costs_a_warning(monkeypatch):
    from teleop_recon import fill, fitpool, sam, surroundings
    seen, said = [], []

    def missing():
        raise OSError("no weights here")
    monkeypatch.setattr(fitpool, "_prime", lambda log: seen.append("kernels"))
    monkeypatch.setattr(sam, "Sam", missing)
    monkeypatch.setattr(surroundings, "PeopleMasker", lambda: seen.append("people"))
    monkeypatch.setattr(fill, "Inpainter", lambda: seen.append("fill"))
    warm._ready(said.append)
    assert seen == ["kernels", "people", "fill"] and len(said) == 1 and "no weights here" in said[0]


def test_a_closed_server_terminal_does_not_fail_builds(sock, monkeypatch):
    """The session server's ssh dropped and its stdout is a pipe nobody reads: its own log lines must not raise
    (BrokenPipeError) before the build runs or before its exit code is sent."""
    r, w = os.pipe()
    os.close(r)
    dead = os.fdopen(w, "w")
    monkeypatch.setattr(warm.sys, "__stdout__", dead)
    runner = Calls(code=0)
    srv = warm.Server(sock, 60.0, runner=runner, gpu_wait=lambda log: True, fp=warm.fingerprint())   # default _log
    assert srv.bind()
    t = threading.Thread(target=srv.serve_forever, daemon=True)
    t.start()
    try:
        code, out, cold = client(["--out", "x"], sock)
        code2, _, _ = client(["--out", "y"], sock)
    finally:
        finish(srv, t)
        try:
            dead.close()
        except OSError:
            pass
    assert (code, code2) == (0, 0) and len(runner.seen) == 2 and cold.seen == []


def test_a_second_server_cannot_take_the_socket_of_one_still_loading(sock):
    """A server holds a lock from bind() on, so a second one exits 3 even before the first answers status (it is
    loading torch, its workers, its warm-up), and the first one's close() never unlinks another server's socket."""
    a = warm.Server(sock, 60.0, runner=Calls(), gpu_wait=lambda log: True, fp="same", log=lambda m: None)
    assert a.bind()                                     # bound, not serving: status does not answer
    b = warm.Server(sock, 60.0, runner=Calls(), gpu_wait=lambda log: True, fp="same", log=lambda m: None)
    try:
        assert warm.status(sock, timeout=1) is None
        assert not b.bind()
        assert warm.serve(sock, 60.0, log=lambda m: None) == warm.EXIT_ALREADY_SERVING
        assert os.path.exists(sock)
    finally:
        a.close()
    assert not os.path.exists(sock)
    assert b.bind()                                     # the lock went with the first server
    b.close()


def test_close_unlinks_only_its_own_socket(sock):
    a = warm.Server(sock, 60.0, runner=Calls(), gpu_wait=lambda log: True, fp="same", log=lambda m: None)
    assert a.bind()
    os.unlink(sock)                                     # someone replaced the file (by hand, an older server)
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    s.bind(sock)
    try:
        a.close()
        assert os.path.exists(sock)
    finally:
        s.close()


def _fake_server(sock, script):
    """A socket that accepts one build and plays `script` (a list of messages, then closes) to the client."""
    ls = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    ls.bind(sock)
    ls.listen(1)

    def run():
        conn, _ = ls.accept()
        next(warm._lines(conn))
        for m in script:
            warm._send(conn, m)
        conn.close()
        ls.close()
    t = threading.Thread(target=run, daemon=True)
    t.start()
    return t


def test_an_error_after_the_build_was_accepted_is_printed(sock):
    t = _fake_server(sock, [dict(accepted=True, pid=os.getpid()), dict(error="ValueError: something broke"),
                            dict(exit=1)])
    out, err = io.StringIO(), io.StringIO()
    code = warm.build([], sock, out, err, cold=Calls(code=9))
    t.join(5)
    assert code == 1 and "recon-warm: server error: ValueError: something broke" in err.getvalue()


def test_a_server_that_died_during_the_build_gives_a_cold_build(sock):
    import subprocess
    p = subprocess.Popen(["true"])
    p.wait()                                            # a pid that has exited: a SIGKILLed server
    t = _fake_server(sock, [dict(accepted=True, pid=p.pid), dict(out="recon-warm: warm build #1\n")])
    code, out, cold = client(["--out", "x"], sock)
    t.join(5)
    assert code == 9 and cold.seen and "cold build in-process (the server went away during the build" in out
    assert f"the server (pid {p.pid}) is gone" in out


def test_a_server_that_still_runs_is_never_built_over(sock):
    """The connection broke but the server process lives (its build may still be writing --out): exit 1, no cold
    build beside it."""
    t = _fake_server(sock, [dict(accepted=True, pid=os.getpid())])
    out, err = io.StringIO(), io.StringIO()
    cold = Calls(code=9)
    code = warm.build([], sock, out, err, cold=cold)
    t.join(5)
    assert code == 1 and cold.seen == [] and "still runs, so no cold build" in err.getvalue()


@pytest.mark.parametrize("error", ["CUDA error: an illegal memory access was encountered",
                                   "Cuda error: 2[cudaMalloc(&m_gpuPtr, bytes);]"])
def test_a_build_the_card_failed_ends_the_server_and_is_repeated_once_by_the_client(sock, monkeypatch, error):
    """The real client and the build's real command line (build_cli), with a Build that the card fails every time."""
    from teleop_recon import build, build_cli
    order = []

    class Failing:
        def __init__(self, *a, **k):
            pass

        def run(self):
            order.append("build")
            raise RuntimeError(error)
    monkeypatch.setattr(build, "Build", Failing)
    monkeypatch.setattr(warm, "_gone", lambda pid, wait_s: order.append(("gone", pid)) or True)
    monkeypatch.setattr(warm, "wait_gpu", lambda log: order.append("room") or True)
    monkeypatch.setattr(os, "execv", lambda *a: pytest.fail("a third build"))
    srv, t = start(sock, warm._served)
    args = ["--recording", "r", "--calib", "c", "--out", "o"]
    try:
        if "cudaMalloc" in error:
            assert client(args, sock)[0] == build_cli.EXIT_GPU_BUSY
        else:
            with pytest.raises(RuntimeError, match="illegal"):
                client(args, sock)
        t.join(10)
        assert not t.is_alive() and srv.cuda_broken == "RuntimeError: " + error
        assert order == ["build", ("gone", os.getpid()), "room", "build"]
    finally:
        finish(srv, t)


def test_an_ordinary_build_error_keeps_the_server(sock):
    from teleop_recon import device  # noqa: F401

    def broken(argv):
        raise ValueError("bad recording")
    srv, t = start(sock, broken)
    try:
        code, _, cold = client([], sock)
        assert code == 1 and cold.seen == []            # and not repeated
        assert t.is_alive() and srv.cuda_broken is None and warm.status(sock) is not None
    finally:
        finish(srv, t)


def test_the_fingerprint_covers_the_servers_model_caches_and_gpu(monkeypatch):
    for k in warm.FINGERPRINT_ENV:
        monkeypatch.delenv(k, raising=False)
    base = warm.fingerprint()
    seen = {base}
    for k in ("TORCH_HOME", "HF_HOME", "CUDA_VISIBLE_DEVICES", "PYTORCH_CUDA_ALLOC_CONF"):
        monkeypatch.setenv(k, "")
        seen.add(warm.fingerprint())                    # set but empty is not unset
        monkeypatch.setenv(k, "/elsewhere")
        seen.add(warm.fingerprint())
        monkeypatch.delenv(k)
        assert warm.fingerprint() == base
    assert len(seen) == 9


def test_the_build_records_the_clients_commit_not_the_servers(sock, monkeypatch):
    from teleop_recon import build
    seen = []
    srv, t = start(sock, lambda argv: seen.append(build.git_commit()) or 0)
    monkeypatch.setattr(warm, "git_commit", lambda: "c0ffee")
    try:
        assert client([], sock)[0] == 0
    finally:
        finish(srv, t)
    assert seen == ["c0ffee"] and build.COMMIT_OVERRIDE[0] is None


def test_gpu_free_asks_nvidia_smi_for_the_builds_device(monkeypatch):
    asked = []

    class R:
        stdout = "12345\n"
    class NoCuda:                                       # a torch whose CUDA is not up in this process
        class cuda:
            is_available = staticmethod(lambda: False)
            is_initialized = staticmethod(lambda: False)
    monkeypatch.setattr(warm.subprocess, "run", lambda cmd, **k: asked.append(cmd) or R())
    monkeypatch.setitem(warm.sys.modules, "torch", NoCuda)
    monkeypatch.setenv("CUDA_VISIBLE_DEVICES", "1,0")
    assert warm.gpu_free_mib() == 12345 and asked[-1][:3] == ["nvidia-smi", "-i", "1"]
    monkeypatch.delenv("CUDA_VISIBLE_DEVICES")
    assert warm.gpu_free_mib() == 12345 and asked[-1][:3] == ["nvidia-smi", "-i", "0"]
    monkeypatch.setenv("CUDA_VISIBLE_DEVICES", "")
    assert warm.gpu_free_mib() is None                  # no GPU visible to the build
