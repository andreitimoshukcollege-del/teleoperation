"""The shape network at work: a folder of pictures goes to its command, whole bodies come back. And the wait for the graphics card,
which the pass shares with others.

    card = Card(300, log)
    run(command("~/recon-net"), pictures, folder, card, log)
    bodies, missing, facts = read(folder, made)

The network runs in its own environment as another program (shape_net/), so nothing it writes is taken on trust.
"""
import json
import os
import shlex
import shutil
import subprocess
import time
from pathlib import Path

import numpy as np

from .helpers import each

RUNNER = Path(__file__).resolve().parents[2] / "shape_net" / "run_sam3d.py"
SEEDS = {"": 42, "_s7": 7}      # how the runner's files end, and the seeds it is asked for
TRIANGLES = 60000               # a body comes with a million; more than this says nothing new
FEWEST = 50                     # a mesh with no more triangles is no body
NEEDS_GB = 22.0                 # the network's peak is 21 GB
NO_ROOM = 75                    # the runner's answer when the card is full
LEAVE_S = 3                     # a network that was asked to end and hasn't by then is killed
PAUSE_S, SAY_S = 10, 60         # between two looks at the card, and between two lines about it
# What the scan's environment sets for itself; the network's own must not find it.
OURS = "PYTHONPATH", "PYTHONHOME", "LD_LIBRARY_PATH", "PYTORCH_CUDA_ALLOC_CONF", "CUBLAS_WORKSPACE_CONFIG", "TORCH_EXTENSIONS_DIR", "HF_HOME"


class CardBusy(Exception):
    """The card stayed full for as long as the pass may wait."""


class NetworkError(Exception):
    """The network isn't there, or made nothing."""


def free_gb():
    """GB free on the card, None without one. Asked of CUDA itself: the driver's own library can fail while CUDA works."""
    import torch

    from ..device import CUDA, gpu_error
    if not CUDA:
        return None
    try:
        return torch.cuda.mem_get_info()[0] / 1e9
    except RuntimeError as e:           # a full card can't even be asked
        if gpu_error(e) == "oom":
            return 0.0
        raise


class Card:
    """Waits for room on the card; all the waits of a pass together take no longer than seconds. spent: how long it was so far."""

    def __init__(self, seconds, log=print, free=free_gb, sleep=time.sleep):
        self.seconds, self.log, self.free, self.sleep = seconds, log, free, sleep
        self.spent, self._said = 0.0, None

    def room(self, need, who):
        """Returns when need GB are free."""
        while True:
            free = self.free()
            if free is None or free >= need:
                self._said = None
                return
            self.pause(f"{who} needs {need:.0f} GB of the graphics card, {free:.1f} GB are free")

    def pause(self, why):
        if self.spent >= self.seconds:
            raise CardBusy(f"the graphics card stayed busy for {self.spent:.0f} s: {why}")
        if self._said is None or self.spent - self._said >= SAY_S:
            self.log(f"waiting ({self.spent:.0f} of {self.seconds:.0f} s): {why}")
            self._said = self.spent
        s = min(PAUSE_S, self.seconds - self.spent)
        self.sleep(s)
        self.spent += s


def command(net):
    """(the command up to its folders, what comes after them) for a network's folder (shape_net/install.sh), or a whole command."""
    if not net:
        raise NetworkError("no network was named: --net, or RECON_SHAPE_NET")
    folder = os.path.abspath(os.path.expanduser(net))
    if os.path.isdir(folder):
        first, last = [f"{folder}/env/bin/python", "-W", "ignore", str(RUNNER)], ["--home", folder]
    else:
        first, last = shlex.split(net), []
    if not first or shutil.which(first[0]) is None:
        raise NetworkError(f"there is no network at '{net}'")
    return first, last


def _call(argv, log):
    """The exit code of argv; what it says goes to log. It doesn't outlive this call, nor this process when that is
    killed (setpriv, where the system has it): it holds most of the card."""
    if shutil.which("setpriv"):
        argv = ["setpriv", "--pdeathsig", "KILL", *argv]
    env = {k: v for k, v in os.environ.items() if k not in OURS}
    env.update(PYTHONNOUSERSITE="1", PYTHONUNBUFFERED="1", OMP_NUM_THREADS="8")
    p = subprocess.Popen(argv, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace", env=env)
    try:
        for line in p.stdout:
            log("  network: " + line.rstrip())
        return p.wait()
    finally:
        if p.poll() is None:
            p.terminate()
            try:
                p.wait(LEAVE_S)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()
        p.stdout.close()


def run(net, pictures, out, card, log=print):
    """The network (command()'s) on all the pictures. Where it finds the card full it is called again: it goes on where it stopped."""
    first, last = net
    argv = [*first, str(pictures), str(out), "--seeds", ",".join(map(str, SEEDS.values())), *last]
    while True:
        card.room(NEEDS_GB, "the network")
        start = time.monotonic()
        code = _call(argv, log)
        if code != NO_ROOM:
            break
        card.spent += time.monotonic() - start
        card.pause("the network found no room on the graphics card")
    if code:
        log(f"the network ended with exit code {code}: the pass goes on with the bodies that are there")


def sound(V, F):
    """Whether (V, F) is a mesh to work with."""
    return len(F) > FEWEST and np.isfinite(V).all() and F.min() >= 0 and F.max() < len(V)


def _body(path):
    """((V, F) of at most TRIANGLES triangles, what the runner says of it), None when it isn't there or no sound mesh."""
    import open3d as o3d
    try:
        facts = json.loads(path.with_suffix(".json").read_text())       # written last: without it the mesh may be half a file
    except (OSError, ValueError):
        return None
    if not isinstance(facts, dict) or not path.is_file():
        return None
    m = o3d.io.read_triangle_mesh(str(path))
    if not sound(np.asarray(m.vertices), np.asarray(m.triangles)):
        return None
    if len(m.triangles) > TRIANGLES:
        m = m.simplify_quadric_decimation(TRIANGLES)
    V, F = np.asarray(m.vertices).copy(), np.asarray(m.triangles).copy()
    return ((V, F), facts) if sound(V, F) else None


def read(folder, made):
    """The bodies of the pictures made {part name: [file stems]} (cut.pictures).

    bodies   {part name: {body's name, as "1" or "2_s7": (V, F)}}
    missing  the files that aren't there or hold no mesh
    facts    what the runner says of each body that is there
    """
    want = [(part, stem.rpartition("__")[2] + end, stem + end) for part, stems in made.items() for stem in stems for end in SEEDS]
    # Not in threads: open3d lets nothing else run, a stop neither, while it makes a body smaller.
    got = each(_body, [Path(folder) / f"{w[2]}.ply" for w in want], 4)
    bodies = {}
    for (part, name, _), x in zip(want, got):
        if x:
            bodies.setdefault(part, {})[name] = x[0]
    return bodies, [w[2] for w, x in zip(want, got) if not x], [x[1] for x in got if x]


def name_of(net, facts):
    """The network's own name, as its runner gives it; else the runner's file."""
    names = [f["network"] for f in facts if isinstance(f.get("network"), str) and f["network"]]
    return names[0] if names else Path(next((a for a in reversed(net[0]) if a.endswith(".py")), net[0][0])).name


def peak_gb(facts):
    """The most the network held of the card, None where its runner doesn't say."""
    return max((float(f["peak_gpu_gb"]) for f in facts if isinstance(f.get("peak_gpu_gb"), (int, float))), default=None)
