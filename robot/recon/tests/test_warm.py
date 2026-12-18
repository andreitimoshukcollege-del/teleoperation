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
    if os.path.exists(p):
        os.unlink(p)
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
