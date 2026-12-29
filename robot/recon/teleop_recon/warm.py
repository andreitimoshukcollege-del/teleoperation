"""A warm scan build (ADR 0040 amendment 5 item 8): one foreground server keeps torch, CUDA, the pretrained models
(SAM 2.1, LaMa, the people masker) and torch.compile's kernels loaded, and runs builds sent to it over a Unix socket.
A warm build's files are a cold build's, byte for byte but for the build time: the build seeds everything per build
and keeps no state between builds but torch.compile's kernels, which it makes before it serves, from made-up shapes
(prim.prime; every full scan has a server of its own, and its first fits took 10 to 22 s longer). The networks are
loaded by then too. It is ready 7 s after its start (28 s the first time on a machine). Checked on the GPU machine on
the 12-15 still and on 12-03, built after each other in one server, with and without fit workers (--fit-workers;
fitpool). One exception, said in the scan: a fit worker that dies or hangs during a build (fitpool) costs a line in
the manifest's scores.warnings ("[object_N] fit worker error: ..."), the build runs that object's pieces itself, and
the scan is the cold one's but for that line.

python -m teleop_recon warm serve [--sock PATH] [--idle-exit-s S] [-- <build args for one warm-up build>]
python -m teleop_recon warm build <the args of python -m teleop_recon build>
python -m teleop_recon warm status|stop [--sock PATH]

The server never forks or daemonises: it runs in the foreground, on an attached ssh, until it is idle for --idle-exit-s,
asked to stop, or signalled (SIGHUP when the ssh drops). `warm build` builds cold, in its own process, when no server
answers or the server runs other code (a fingerprint of teleop_recon/, the URDF, the robot profile and the
TELEOP_RECON_* variables). Its first line says which: "recon-warm: warm build ..." or "recon-warm: cold build ...".

Failures: a server holds an flock on <socket>.lock from bind() to exit (the file stays; a second server exits 3, and a
server only ever unlinks its own socket); a build that the graphics card failed (a CUDA error, out of memory) is
answered and then the server exits, its CUDA context being suspect and its memory wanted, and the client, a process
that has not used the card, builds once more itself (build_cli.repeat); a client whose server died mid-build (SIGKILL,
crash) builds cold, but never while the server's process still runs (its build may still be writing --out): then it
exits 1. The build records the client's git commit, not the server's.

RECON_WARM_SOCK names the socket (default ~/.cache/teleop-recon/warm.sock); RECON_WARM=off always builds cold. Before
each build the server waits, as recon-run.sh's gpu_wait_memory does, for RECON_GPU_MIN_FREE_MIB (10000) free, counting
what it holds itself, for up to RECON_GPU_WAIT_S (300) s, and answers EXIT_GPU_BUSY when it cannot get it.
"""
import argparse
import contextlib
import errno
import fcntl
import hashlib
import io
import json
import os
import signal
import socket
import subprocess
import sys
import threading
import time
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_SOCK = "~/.cache/teleop-recon/warm.sock"
IDLE_EXIT_S = 1800.0
EXIT_GPU_BUSY = 75          # no build ran: the GPU had no room (as gpu_wait_memory's failure)
EXIT_ALREADY_SERVING = 3
SERVER_EXIT_S = 60.0        # a server that the graphics card failed ends its fit workers and is gone within this
HELLO_TIMEOUT_S = 10.0      # a server that accepted answers a request's hello within this (builds queue after it)


def sock_path(path=None):
    return os.path.abspath(os.path.expanduser(path or os.environ.get("RECON_WARM_SOCK") or DEFAULT_SOCK))


# Settings outside TELEOP_RECON_* that a server applies to every build it runs: where the pretrained weights come from
# (the people masker through torch.hub's TORCH_HOME, SAM through the Hugging Face cache), which GPU, the CUDA allocator,
# and cuBLAS's workspace (deterministic sums). A client whose values differ builds cold, as with other code.
FINGERPRINT_ENV = ("TORCH_HOME", "HF_HOME", "HF_HUB_CACHE", "HUGGINGFACE_HUB_CACHE", "XDG_CACHE_HOME",
                   "CUDA_VISIBLE_DEVICES", "CUDA_DEVICE_ORDER", "PYTORCH_CUDA_ALLOC_CONF", "PYTORCH_ALLOC_CONF",
                   "CUBLAS_WORKSPACE_CONFIG")


def fingerprint():
    """sha256 over the code a build runs: teleop_recon/ (sources and data, not caches), the URDF, the robot profile and
    the gripper model the build reads from the repo, the TELEOP_RECON_* variables (device, checkpoints, compile) and
    FINGERPRINT_ENV (unset and empty told apart)."""
    from .urdf import REPO_URDF
    REPO_PROFILE = os.path.normpath(os.path.join(HERE, "..", "..", "..", "core", "RobotProfiles", "jetrover.json"))
    h = hashlib.sha256()
    files = []
    for root, dirs, names in os.walk(HERE):
        dirs[:] = sorted(d for d in dirs if d != "__pycache__")
        files += [os.path.join(root, n) for n in sorted(names) if not n.endswith((".pyc", ".pyo"))]
    for p in sorted(files) + [REPO_URDF, REPO_PROFILE]:
        h.update(os.path.relpath(p, HERE).encode() + b"\0")
        try:
            with open(p, "rb") as f:
                h.update(f.read())
        except OSError:
            h.update(b"<missing>")
    for k in sorted(k for k in os.environ if k.startswith("TELEOP_RECON_")):
        h.update(f"{k}={os.environ[k]}\0".encode())
    for k in FINGERPRINT_ENV:
        h.update((f"{k}={os.environ[k]}\0" if k in os.environ else f"{k} unset\0").encode())
    return h.hexdigest()


def git_commit():
    """This checkout's commit, as build.git_commit() records it in the manifest (a client sends its own: the server's
    code folder may be another commit of the same code)."""
    try:
        return subprocess.run(["git", "-C", HERE, "rev-parse", "HEAD"], capture_output=True, text=True,
                              timeout=5).stdout.strip() or None
    except Exception:
        return None


def _log(msg):
    """The server's own log: its terminal, never a client's build output (sys.stdout is the client's during a build)."""
    try:
        print(msg, file=sys.__stdout__, flush=True)
    except (OSError, ValueError, AttributeError):   # the terminal is gone (a closed pipe: its ssh dropped): the build
        pass                                        # still runs and still answers its client


def _send(conn, obj):
    conn.sendall((json.dumps(obj) + "\n").encode())


def _lines(conn):
    buf = b""
    while True:
        chunk = conn.recv(65536)
        if not chunk:
            if buf.strip():
                yield json.loads(buf)
            return
        buf += chunk
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            if line.strip():
                yield json.loads(line)


class _Stream(io.TextIOBase):
    """A text stream whose writes go to the client as {"out"|"err": text}; a dead client only drops its output."""

    def __init__(self, conn, key, lock):
        self.conn, self.key, self.lock, self.dead = conn, key, lock, False

    def writable(self):
        return True

    def write(self, s):
        if s and not self.dead:
            try:
                with self.lock:
                    _send(self.conn, {self.key: s})
            except OSError:
                self.dead = True
        return len(s)

    def flush(self):
        pass


def gpu_free_mib():
    """Free MiB on the GPU the build uses, or None without one: the driver's figure (what nvidia-smi shows) for the
    server's own device when its CUDA is up, else nvidia-smi for the first of CUDA_VISIBLE_DEVICES (index or UUID), or
    GPU 0. nvidia-smi ignores CUDA_VISIBLE_DEVICES: without -i its first line is GPU 0 whatever the build uses."""
    torch = sys.modules.get("torch")
    try:
        if torch is not None and torch.cuda.is_available() and torch.cuda.is_initialized():
            return int(torch.cuda.mem_get_info()[0] // 2 ** 20)
    except Exception:
        pass
    vis = os.environ.get("CUDA_VISIBLE_DEVICES")
    dev = vis.split(",")[0].strip() if vis is not None else "0"
    if not dev or dev.startswith("-"):
        return None                             # no GPU visible to the build
    try:
        out = subprocess.run(["nvidia-smi", "-i", dev, "--query-gpu=memory.free", "--format=csv,noheader,nounits"],
                             capture_output=True, text=True, timeout=10).stdout
        return int(out.split()[0])
    except (OSError, ValueError, IndexError, subprocess.SubprocessError):
        return None


def held_mib():
    """MiB the server's torch and its fit workers' hold on the GPU (their reservations; the build can use them)."""
    from . import fitpool
    torch = sys.modules.get("torch")        # never imported for it: a server that has not loaded torch holds nothing
    try:
        own = int(torch.cuda.memory_reserved() // 2 ** 20) if torch is not None and torch.cuda.is_available() else 0
    except Exception:
        own = 0
    return own + fitpool.held_mib()


def wait_gpu(log, need=None, wait_s=None, free_fn=gpu_free_mib, held_fn=held_mib, sleep=time.sleep):
    """True once free + held >= need MiB (no GPU: True at once), False after wait_s s without it."""
    need = int(os.environ.get("RECON_GPU_MIN_FREE_MIB", 10000) if need is None else need)
    wait_s = float(os.environ.get("RECON_GPU_WAIT_S", 300) if wait_s is None else wait_s)
    waited = 0.0
    while True:
        free = free_fn()
        if free is None:
            return True
        have = free + held_fn()
        if have >= need:
            return True
        if waited >= wait_s:
            log(f"recon-warm: the GPU has {have} MiB for the build (with the server's own), needs {need}: no build ran")
            return False
        if waited == 0:
            log(f"recon-warm: GPU: {have} MiB for the build, waiting for {need} (shared machine)")
        sleep(10)
        waited += 10


def run_build(argv, failed=None):
    """One build in this process: its exit code (failed: build_cli.main's)."""
    from . import build_cli
    try:
        return build_cli.main(["build"] + list(argv), failed)
    except SystemExit as e:          # argparse
        return e.code if isinstance(e.code, int) else 1


def _served(argv):
    """run_build for a client: an error of the graphics card is raised, for Server._run."""
    def failed(ex):
        raise ex
    return run_build(argv, failed)


def _cold(argv):
    from . import build_cli
    return build_cli.build(argv)


class Server:
    def __init__(self, path, idle_exit_s=IDLE_EXIT_S, runner=_served, gpu_wait=wait_gpu, fp=None, log=_log):
        self.path, self.idle_exit_s, self.runner, self.gpu_wait = path, idle_exit_s, runner, gpu_wait
        self.fp = fp or fingerprint()
        self.log = log
        self.t0 = time.monotonic()
        self.last = time.monotonic()
        self.builds = 0
        self.busy = 0
        self.lock = threading.Lock()        # one build at a time
        self.state = threading.Lock()
        self.stopping = threading.Event()
        self.sock = None
        self.ino = None                     # the socket file this server made (close() unlinks only that one)
        self.lockf = None                   # flock on <sock>.lock for the server's lifetime: one server per socket
        self.cuda_broken = None             # the card failed a build: answer it, then exit

    # ---------------------------------------------------------------- socket
    def bind(self):
        """Take the socket: False when another server has it. A server holds an exclusive flock on <sock>.lock from
        here to close(), so a second server sees the first even while the first is still loading (before it answers
        status): without it, the second unlinked a loading server's socket and bound its own, and the first one's
        close() later unlinked the second's."""
        os.makedirs(os.path.dirname(self.path), exist_ok=True)
        f = open(self.path + ".lock", "a+")
        try:
            fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as ex:
            f.close()
            if ex.errno in (errno.EWOULDBLOCK, errno.EAGAIN, errno.EACCES):
                return False
            raise
        if os.path.exists(self.path) and status(self.path, timeout=2.0) is not None:
            f.close()               # a server without the lock (older code) answers on it
            return False
        try:
            if os.path.exists(self.path):
                os.unlink(self.path)    # stale: we hold the lock, so no server of ours owns it
            s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            s.bind(self.path)
            os.chmod(self.path, 0o600)
            s.listen(8)
            s.settimeout(1.0)
        except BaseException:
            f.close()
            raise
        self.sock, self.ino, self.lockf = s, os.stat(self.path).st_ino, f
        return True

    def close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            finally:
                self.sock = None
                try:
                    if os.stat(self.path).st_ino == self.ino:     # ours, not one another server made since
                        os.unlink(self.path)
                except OSError:
                    pass
        if self.lockf is not None:
            self.lockf.close()      # releases the flock (the lock file stays: removing it would race a new server)
            self.lockf = None

    def info(self):
        return dict(pid=os.getpid(), sock=self.path, builds=self.builds, busy=self.busy,
                    up_s=round(time.monotonic() - self.t0, 1), fingerprint=self.fp, gpu_held_mib=held_mib(),
                    fit_workers=_fitpool().pids(), fit_worker_peak_mib=_fitpool().peak_mib())

    def serve_forever(self):
        while not self.stopping.is_set():
            try:
                conn, _ = self.sock.accept()
            except socket.timeout:
                with self.state:
                    idle = self.busy == 0 and time.monotonic() - self.last > self.idle_exit_s
                if idle:
                    self.log(f"recon-warm: idle {self.idle_exit_s:.0f} s: exiting")
                    break
                continue
            except OSError:
                break
            threading.Thread(target=self.handle, args=(conn,), daemon=True).start()
        self.stopping.set()
        # builds already accepted (running or queued) finish before the server goes: their clients wait for them
        while True:
            with self.state:
                if self.busy == 0:
                    break
            time.sleep(0.2)

    # ---------------------------------------------------------------- requests
    def handle(self, conn):
        try:
            conn.settimeout(HELLO_TIMEOUT_S)
            req = next(_lines(conn), None)
            conn.settimeout(None)
            if not req:
                return
            op = req.get("op")
            if op == "status":
                _send(conn, dict(ok=True, **self.info()))
            elif op == "stop":
                _send(conn, dict(ok=True, **self.info()))
                self.log("recon-warm: asked to stop")
                self.stopping.set()
            elif op == "build":
                self.build(conn, req)
            else:
                _send(conn, dict(error=f"unknown op {op!r}"))
        except Exception as ex:
            try:
                _send(conn, dict(error=f"{type(ex).__name__}: {ex}"))
            except OSError:
                pass
        finally:
            conn.close()

    def build(self, conn, req):
        if req.get("fingerprint") != self.fp:
            _send(conn, dict(refused=f"the server runs other code: {self.fp[:8]}, this checkout "
                                     f"{str(req.get('fingerprint'))[:8]}"))
            return
        if self.stopping.is_set():
            _send(conn, dict(refused="the server is stopping"))
            return
        with self.state:
            self.busy += 1
        try:
            _send(conn, dict(accepted=True, queued=self.lock.locked(), pid=os.getpid()))
        except OSError:
            with self.state:
                self.busy -= 1
            return
        self.lock.acquire()             # builds run one at a time, in arrival order of the lock
        n = 0
        out_lock = threading.Lock()
        out, err = _Stream(conn, "out", out_lock), _Stream(conn, "err", out_lock)
        code = 1
        try:
            with self.state:
                self.builds += 1
                n = self.builds
            out.write(f"recon-warm: warm build #{n} on {self.path} (server pid {os.getpid()}, up "
                      f"{time.monotonic() - self.t0:.0f} s, code {self.fp[:8]})\n")
            self.log(f"recon-warm: build #{n}: {' '.join(req.get('argv', []))}")
            if not self.gpu_wait(lambda m: out.write(m + "\n")):
                code = EXIT_GPU_BUSY
            else:
                code = self._run(req, out, err)
        finally:
            torch = sys.modules.get("torch")
            try:
                if torch is not None and torch.cuda.is_available():
                    torch.cuda.empty_cache()     # hold only the models between builds (gpu_wait_memory counts the rest)
            except Exception:
                pass
            self.lock.release()
            with self.state:
                self.busy -= 1
                self.last = time.monotonic()
            self.log(f"recon-warm: build #{n} exit {code}")
            try:
                with out_lock:
                    _send(conn, dict(exit=code, **(dict(card=self.cuda_broken) if code and self.cuda_broken else {})))
            except OSError:
                pass
            if self.cuda_broken:
                self.log(f"recon-warm: the graphics card failed in build #{n} ({self.cuda_broken}): exiting, which gives "
                         f"its memory back; later builds go cold or to a new server")
                self.stopping.set()

    def _run(self, req, out, err):
        cwd = os.getcwd()
        commit = _set_commit(req["commit"]) if "commit" in req else None
        try:
            os.chdir(req.get("cwd") or cwd)
            with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
                try:
                    return self.runner(list(req.get("argv", [])))
                except Exception as ex:
                    traceback.print_exc()
                    kind = _gpu_error(ex)
                    if kind:
                        from .build_cli import error_line
                        self.cuda_broken = error_line(ex)
                    return EXIT_GPU_BUSY if kind == "oom" else 1
                finally:
                    if not self.cuda_broken and not _cuda_healthy():   # a sticky error a build survived
                        self.cuda_broken = "the context fails a test kernel after the build"
        finally:
            os.chdir(cwd)
            if commit is not None:
                commit()


def _gpu_error(ex):
    d = sys.modules.get(__package__ + ".device")     # loaded by any build that used torch; none, none used it
    return d.gpu_error(ex) if d is not None else None


def _cuda_healthy():
    d = sys.modules.get(__package__ + ".device")
    return d.cuda_healthy() if d is not None else True


def _set_commit(commit):
    """The client's commit for the build's manifest (build.git_commit), not the server's code folder's; a function
    that restores the server's."""
    b = sys.modules.get(__package__ + ".build")
    if b is None:
        return None
    old = b.COMMIT_OVERRIDE[0]
    b.COMMIT_OVERRIDE[0] = ("client", commit)

    def restore():
        b.COMMIT_OVERRIDE[0] = old
    return restore


# -------------------------------------------------------------------------------------------------------- client
def _request(path, req, timeout=HELLO_TIMEOUT_S):
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    s.settimeout(timeout)
    s.connect(path)
    _send(s, req)
    return s


def status(path=None, timeout=HELLO_TIMEOUT_S):
    """The server's info dict, or None when none answers."""
    try:
        s = _request(sock_path(path), {"op": "status"}, timeout)
    except OSError:
        return None
    try:
        r = next(_lines(s), None)
        return r if r and r.get("ok") else None
    except (OSError, ValueError):
        return None
    finally:
        s.close()


def stop(path=None):
    try:
        s = _request(sock_path(path), {"op": "stop"})
    except OSError:
        return None
    try:
        return next(_lines(s), None)
    finally:
        s.close()


def build(argv, path=None, stdout=None, stderr=None, cold=_cold):
    """Send a build to the server; build cold in this process when none takes it, or once more when the graphics card
    failed the server's. The build's exit code."""
    stdout, stderr = stdout or sys.stdout, stderr or sys.stderr
    path = sock_path(path)
    why = None
    if os.environ.get("RECON_WARM", "").strip().lower() in ("off", "0", "false", "no"):
        why = "RECON_WARM=off"
    s = None
    if why is None:
        try:
            s = _request(path, {"op": "build", "argv": list(argv), "cwd": os.getcwd(), "fingerprint": fingerprint(),
                                "client_pid": os.getpid(), "commit": git_commit()})
        except OSError as ex:
            why = f"no server at {path}" + ("" if isinstance(ex, (FileNotFoundError, ConnectionRefusedError))
                                            else f" ({type(ex).__name__}: {ex})")
    if s is not None:
        accepted = None
        try:
            lines = _lines(s)
            first = next(lines, None)       # within HELLO_TIMEOUT_S: the server accepted (or refused) the build
            if first is None:
                why = "the server closed the connection"
            elif "refused" in first or "error" in first:
                why = first.get("refused") or first.get("error")
            else:
                accepted = first
                s.settimeout(None)          # the build itself may queue and take minutes
                for msg in lines:
                    if "out" in msg:
                        stdout.write(msg["out"])
                        stdout.flush()
                    elif "err" in msg:
                        stderr.write(msg["err"])
                        stderr.flush()
                    elif msg.get("card"):
                        s.close()
                        if not _gone(accepted.get("pid"), SERVER_EXIT_S):
                            stdout.write(f"recon-warm: the server still runs {SERVER_EXIT_S:.0f} s after its build failed\n")
                        from . import build_cli
                        return build_cli.repeat(list(argv), msg["card"])
                    elif "exit" in msg:
                        return int(msg["exit"])
                    elif "error" in msg:
                        stderr.write(f"recon-warm: server error: {msg['error']}\n")
                        stderr.flush()
                why = "the server went away during the build"
        except (OSError, ValueError) as ex:
            why = (f"the server went away during the build ({type(ex).__name__}: {ex})" if accepted is not None
                   else f"the server did not answer ({type(ex).__name__}: {ex})")
        finally:
            s.close()
        if accepted is not None:
            # The server took the build and then the connection ended without an exit code. Build cold only when the
            # server process is gone (SIGKILLed, crashed): if it still runs, its build may still be writing --out, and
            # a second writer there is worse than a failed build.
            pid = accepted.get("pid")
            if not isinstance(pid, int) or not _gone(pid):
                stderr.write(f"recon-warm: {why}" + (f"; its process (pid {pid}) still runs, so no cold build over "
                                                     f"its output\n" if isinstance(pid, int) else "\n"))
                return 1
            why = f"{why}: the server (pid {pid}) is gone"
    stdout.write(f"recon-warm: cold build in-process ({why})\n")
    stdout.flush()
    return cold(list(argv))


def _gone(pid, wait_s=3.0):
    """True once process pid has exited (or is a zombie its parent has not reaped), within wait_s."""
    end = time.monotonic() + wait_s
    while True:
        try:
            os.kill(pid, 0)
            with open(f"/proc/{pid}/stat") as f:
                if f.read().rsplit(")", 1)[1].split()[0] == "Z":
                    return True
        except ProcessLookupError:
            return True
        except (FileNotFoundError, IndexError):
            return True
        except OSError:                 # PermissionError: someone else's process has the pid; it runs
            pass
        if time.monotonic() >= end:
            return False
        time.sleep(0.1)


# -------------------------------------------------------------------------------------------------------- serve
def _fitpool():
    from . import fitpool
    return fitpool


def fit_workers_default():
    """RECON_FIT_WORKERS, default 2. Not a TELEOP_RECON_ variable and not in the fingerprint: it is the server's
    setting, read when it starts, not the client's (see fitpool for what the pool can change)."""
    from . import fitpool
    try:
        return int(os.environ.get(fitpool.ENV_WORKERS, fitpool.DEFAULT_WORKERS))
    except ValueError:
        return fitpool.DEFAULT_WORKERS


def _ready(log):
    """What a first build would else make and load in its own time: the fits' kernels, and the pretrained networks that a
    process keeps. Never a reason not to serve: a build does what is missing here."""
    from . import fill, sam, surroundings
    _fitpool()._prime(log)
    for net in (sam.Sam, surroundings.PeopleMasker, fill.Inpainter):
        try:
            net()
        except Exception as ex:
            log(f"recon-warm: WARNING {net.__name__} is not loaded yet ({type(ex).__name__}: {ex})")


def serve(path=None, idle_exit_s=IDLE_EXIT_S, warmup=None, log=_log, fit_workers=None):
    path = sock_path(path)
    srv = Server(path, idle_exit_s, log=log)
    if not srv.bind():
        log(f"recon-warm: a server already answers on {path}")
        return EXIT_ALREADY_SERVING

    def _stop(signum, frame):
        srv.stopping.set()
    for sig in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
        signal.signal(sig, _stop)
    try:
        log(f"recon-warm: loading (pid {os.getpid()}, code {srv.fp[:8]})")
        t = time.monotonic()
        import torch  # noqa: F401  (the imports and CUDA context the builds then share)
        from . import build as _b  # noqa: F401
        from .device import sync, CUDA
        if CUDA:
            torch.zeros(1, device="cuda").sum().item()
        sync()
        log(f"recon-warm: loaded in {time.monotonic() - t:.1f} s")
        n = fit_workers_default() if fit_workers is None else fit_workers
        if n > 0 and not srv.stopping.is_set():
            try:
                _fitpool().start(n, log, _ready)
            except Exception as ex:     # the builds then run every fit themselves, as a cold build does
                log(f"recon-warm: WARNING fit workers did not start ({type(ex).__name__}: {ex}): fits run in the build")
                _fitpool().shutdown()
        _ready(log)                     # done beside the workers, when there are any
        log(f"recon-warm: ready in {time.monotonic() - t:.1f} s")
        if warmup:
            t = time.monotonic()
            code = run_build(list(warmup))
            if CUDA:
                torch.cuda.empty_cache()
            log(f"recon-warm: warm-up build exit {code} in {time.monotonic() - t:.1f} s")
        srv.last = time.monotonic()
        log(f"recon-warm: serving on {path} (idle exit {idle_exit_s:.0f} s)")
        srv.serve_forever()
    finally:
        srv.close()
        _fitpool().shutdown()           # the workers go with the server, whatever stopped it
    log("recon-warm: stopped")
    return 0


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv and argv[0] == "build":
        return build(argv[1:])
    warmup = None
    if "--" in argv:
        i = argv.index("--")
        argv, warmup = argv[:i], argv[i + 1:]
    ap = argparse.ArgumentParser(prog="teleop_recon warm", description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    sv = sub.add_parser("serve", help="serve warm builds in the foreground (never daemonised)")
    sv.add_argument("--sock", help=f"the socket (RECON_WARM_SOCK, default {DEFAULT_SOCK})")
    sv.add_argument("--idle-exit-s", type=float, default=IDLE_EXIT_S, help="exit after this long without a build")
    sv.add_argument("--fit-workers", type=int, default=None,
                    help="worker processes for the leave-one-out fits (RECON_FIT_WORKERS, default 2; 0: none)")
    sub.add_parser("build", help="a build (the args of `python -m teleop_recon build`), warm when a server answers")
    for name in ("status", "stop"):
        p = sub.add_parser(name)
        p.add_argument("--sock")
    a = ap.parse_args(argv)
    if a.cmd == "serve":
        return serve(a.sock, a.idle_exit_s, warmup, fit_workers=a.fit_workers)
    if a.cmd == "status":
        r = status(a.sock)
        print(json.dumps(r) if r else f"recon-warm: no server at {sock_path(a.sock)}")
        return 0 if r else 1
    if a.cmd == "stop":
        r = stop(a.sock)
        print(json.dumps(r) if r else f"recon-warm: no server at {sock_path(a.sock)}")
        return 0 if r else 1
    return 2


if __name__ == "__main__":
    sys.exit(main())
