"""The build's wires (ADR 0040): cables no depth camera sees, found in the colour pictures (wirelines.py), solved into round
tubes (wires.py), and put into the scan.

Lines and curves take seconds of plain CPU work while the build waits for the fit, so they run in a process of their own beside
it (a thread would take turns with the fit's Python). Whatever goes wrong there costs the scan its wires, never the scan."""
import json
import multiprocessing
import os
import pickle
import subprocess
import sys
import tempfile
import threading
import time
from concurrent.futures import ProcessPoolExecutor
from importlib import import_module

import cv2
import numpy as np
from scipy.spatial import cKDTree

from .fitpool import _watch_parent

WAIT_S = 20.0                   # after the fit; the step takes about 10 s and began before it
SIDES = 10
RING_M = 0.006                  # between a tube's rings: a bend of 10 mm radius is then off by less than 0.5 mm ...
MAX_RINGS = 1500                # ... unless all wires together would have more rings (30,000 triangles)
SHADES = 8                      # texture rows of one wire, from its top to its underside
GROW_PX = 1.0                   # a wire's picture is this much wider on either side ...
GROW_M = {True: 0.002, False: 0.004}    # ... and this: the fixed cameras' pose error, the arm's
NEAR_M = 0.004                  # a surface this near a tube is the wire itself as the depth cameras saw it
OUTSIDE_M = 0.3                 # a wire ends at most this far outside the fixed cameras' surface
POSE_M, POSE_DEG = 0.15, 10.0   # and moves a frame's pose at most this far from the build's


# ------------------------------------------------------------------------------------------------- the process beside the build
class Step:
    """Starts with the build, so that its imports are done when the pictures are. State and answer go through an unnamed file
    in shared memory, which is gone with the last process that has it open."""

    def __init__(self, wires="teleop_recon.wires", lines="teleop_recon.wirelines"):
        self.file = tempfile.TemporaryFile(dir="/dev/shm" if os.path.isdir("/dev/shm") else None)
        here, fd = os.path.dirname(os.path.dirname(os.path.abspath(__file__))), self.file.fileno()
        env = dict(os.environ, PYTHONPATH=os.pathsep.join([here] + [p for p in sys.path if p]),
                   OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1")
        # a session of its own: the terminal's Ctrl+C is the build's to act on; what the process prints goes to stderr
        self.process = subprocess.Popen([sys.executable, "-m", "teleop_recon.wirestep", str(fd), wires, lines], pass_fds=(fd,),
                                        env=env, stdin=subprocess.PIPE, stdout=2, start_new_session=True)

    def give(self, state):
        """The build's state (state_of), copied: the build may change it afterwards."""
        pickle.dump(state, self.file, protocol=5)
        self.file.flush()
        self.process.stdin.write(b"go\n")
        self.process.stdin.flush()

    def take(self, wait=WAIT_S):
        """(wires.solve's answer, its log lines); raises when the process failed, died or hangs. It is gone afterwards."""
        try:
            code = self.process.wait(wait)
        except subprocess.TimeoutExpired:
            raise RuntimeError(f"no answer within {wait:.0f} s") from None
        finally:
            self.__del__()
        if code:
            raise RuntimeError(f"their process ended with code {code}")
        self.file.seek(0)
        return json.load(self.file)

    def __del__(self):
        """A build that fails before take() leaves no process behind on a warm server."""
        self.process.kill()
        self.process.wait()


def state_of(b):
    """What the step needs of a build after "objects". Of the arm's frames those the build uses, or all where it uses none;
    of the objects' masks each picture's union, under the one id 0."""
    pick = lambda p, *more: {k: p[k] for k in ("img", "valid", "K", "T", "w", "h") + more}
    keys = [k for k in b.keys if k["pose_ok"] is not False] or b.keys
    masks = {}
    for e in (e for es in b.masks.values() for e in es):
        n = e["view"]["name"]
        masks[n] = np.asarray(e["mask"], bool) | masks.get(n, False)
    return dict(plate={c: pick(p) for c, p in b.plate.items()}, plane=b.plane, V=b.V, F=b.F,
                keys=[pick(k, "name", "still", "pose_ok", "pose_residual_mm") for k in keys],
                median={c: (v.K, v.T, d) for c, (v, d) in b.median_depth.items()},
                masks={n: {0: dict(mask=m, raw=m, ok=True)} for n, m in masks.items()})


_job = {}                       # what the process's own forked workers see


def _lines(i):
    name, img, ok, zoom = _job["views"][i]
    return name, _job["find"](img, ok, zoom)


def _watch(parent):
    """Ends this process when its parent is gone, killed or not."""
    threading.Thread(target=_watch_parent, args=(parent,), daemon=True).start()


def main(fd, wires, lines):
    _watch(os.getppid())
    os.nice(5)
    cv2.setNumThreads(1)
    wires, lines, log = import_module(wires), import_module(lines), []
    if not sys.stdin.readline():
        return                                  # the build ended before it had anything to give
    with os.fdopen(int(fd), "r+b") as f:
        start = time.monotonic()
        f.seek(0)
        state = pickle.load(f)
        _job.update(views=lines.views(state), find=lines.find)
        with ProcessPoolExecutor(4, multiprocessing.get_context("fork"), _watch, (os.getpid(),)) as pool:
            found = dict(pool.map(_lines, range(len(_job["views"]))))
        log.append(f"the lines of {len(found)} pictures after {time.monotonic() - start:.1f} s")
        answer = wires.solve(state, found, lambda *a: log.append(" ".join(map(str, a))))
        log.append(f"the curves after {time.monotonic() - start:.1f} s")
        f.seek(0)
        f.truncate()
        f.write(json.dumps([answer, log]).encode())


# --------------------------------------------------------------------------------------------------------- into the scan
def checked(found, V, T, warn):
    """(wires, poses) of the answer without those that cannot be. V: the fixed cameras' surface, T {frame: the build's pose}."""
    wires, poses, lo, hi = [], {}, V.min(0) - OUTSIDE_M, V.max(0) + OUTSIDE_M
    if found.get("failed"):
        warn(found["failed"])
    for i, w in enumerate(found["wires"]):      # a comparison with NaN is false
        P = np.array(w["P"], float)
        if (np.ptp(P, 0).max() > 0 and ((P > lo) & (P < hi)).all() and 0.0005 <= w["r"] <= 0.015
                and np.isfinite(w["colour"]).all() and np.isin(w["cls"], (0, 1, 2)).all()):
            wires.append(w)
        else:
            warn(f"wire {i} is left out: a number that is none, no length, or outside the scene")
    for name, X in (found.get("poses") or {}).items():
        D = np.array(X, float) @ np.linalg.inv(T[name])
        if np.linalg.norm(D[:3, 3]) <= POSE_M and np.trace(D[:3, :3]) >= 1 + 2 * np.cos(np.radians(POSE_DEG)):
            poses[name] = np.array(X, float)
        else:
            warn(f"the wires' pose of {name} is left out: too far from the build's")
    return wires, poses


def _along(P, step):
    """(points about `step` apart along the line P, both ends among them; where they are in P's own numbering; the length)"""
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
    at = np.interp(np.linspace(0, s[-1], int(np.ceil(s[-1] / step)) + 1), s, np.arange(len(s)))
    return np.stack([np.interp(at, np.arange(len(s)), p) for p in P.T], 1), at, s[-1]


class Tubes:
    """The wires of one scan as a part of it, and what they cover. poses {arm frame: its camera from base}: where the wires
    themselves placed a frame better than the build did."""

    def __init__(self, wires, up, poses={}):
        self.up, self.poses, self.wires = np.asarray(up, float), poses, []
        P = [np.array(w["P"], float) for w in wires]
        step = max(RING_M, sum(_along(p, 1)[2] for p in P) / max(MAX_RINGS - 2 * len(P), 1))
        for w, p in zip(wires, P):
            C, at, length = _along(p, step)
            self.wires.append(dict(C=C, r=w["r"], length=length, cls=np.array(w["cls"], np.uint8)[at.round().astype(int)],
                                   colour=np.broadcast_to(w["colour"], p.shape)[at.round().astype(int)]))
        dense = [_along(p, 0.001)[0] for p in P]
        self._tree, self._r = cKDTree(np.concatenate(dense)), np.repeat([w["r"] for w in wires], [len(d) for d in dense])

    def near(self, X, m=NEAR_M):
        """(n,) bool: the points X on a wire, or nearer than m to its surface."""
        d, i = self._tree.query(X)
        return d < self._r[i] + m

    def hide(self, v):
        """(h, w): the depth beyond which each pixel of the view paints nothing, inf where no wire is. A wire is drawn a little
        wider than it is, or the table would carry a flat picture of its rim beside the tube."""
        T, K, z = self.poses.get(v.get("name"), v["T"]), v["K"], np.full((v["h"], v["w"]), np.inf, np.float32)
        grow = GROW_M[v.get("name") in self.poses or bool(v.get("plate", True))]
        for w in self.wires:
            X = w["C"] @ T[:3, :3].T + T[:3, 3]
            uv = np.round(8 * (X @ K.T)[:, :2] / np.maximum(X[:, 2:], 0.02)).astype(int).tolist()
            for a in np.nonzero(np.minimum(X[1:, 2], X[:-1, 2]) > 0.02)[0]:
                wide = 2 * ((w["r"] + grow) * K[0, 0] / X[a, 2] + GROW_PX)
                cv2.line(z, uv[a], uv[a + 1], float(X[a, 2]), int(np.ceil(wide)), cv2.LINE_8, 3)
        return z.astype(np.float16)             # half a millimetre at 1 m, and half the memory for 50 views

    def part(self):
        """The finished part (export.write's), all wires in one, with a texture of its own so that no other part's changes: per
        wire SHADES rows from its top to its underside, a texel per ring. The scan is drawn unlit, so the rows carry the shade
        that makes it round. Tag and share say it is never one of the headset's ghosts (mostly completed parts)."""
        from .wires import tube
        W, H, Vs, Ns, UVs, Fs, cs, off = max(len(w["C"]) for w in self.wires), SHADES * len(self.wires), [], [], [], [], [], 0
        tex, ctex = np.zeros((H, W, 3), np.uint8), np.zeros((H, W), np.uint8)
        shade = np.linspace(1.08, 0.54, SHADES)[:, None, None]      # 1 where the cameras look at it, from above
        for row, w in zip(range(0, H, SHADES), self.wires):
            V, F = tube(w["C"], w["r"], SIDES)
            n = len(w["C"])
            ring, k = np.r_[np.repeat(np.arange(n), SIDES), 0, n - 1], np.minimum(np.arange(W), n - 1)
            N = V - w["C"][ring]
            N[-2:] = w["C"][0] - w["C"][1], w["C"][-1] - w["C"][-2]
            N /= np.linalg.norm(N, axis=1, keepdims=True)
            tex[row:row + SHADES] = np.clip(w["colour"][k] * shade, 0, 255)
            ctex[row:row + SHADES] = 255 * (w["cls"][k] > 0)
            down = row + 0.5 + (1 - N @ self.up) / 2 * (SHADES - 1)     # texel centres: no wire's rows mix with the next one's
            for x, y in zip((Vs, Ns, UVs, Fs, cs), (V, N, np.c_[(ring + 0.5) / W, 1 - down / H], F + off, w["cls"][ring])):
                x.append(y)
            off += len(V)
        meta = dict(kind="wire", source="lines in the colour pictures, solved into curves (wires.py)", wires=[
            dict(id=i, length_m=round(w["length"], 3), diameter_mm=round(2000 * w["r"], 1)) for i, w in enumerate(self.wires)])
        V, N, UV, F, c = map(np.concatenate, (Vs, Ns, UVs, Fs, cs))
        return dict(name="wires", label=f"wires ({len(self.wires)})", V=V, N=N, UV=UV, F=F, cls=c, tex=tex, cls_tex=ctex,
                    optional=False, unlit=True, tag="mixed", texel_completed_share=float("nan"), meta=meta)

    def scores(self):
        """The manifest's: how many, and their length in metres by class."""
        by = sum(np.bincount(w["cls"], minlength=3) * w["length"] / len(w["cls"]) for w in self.wires)
        return dict(number=len(self.wires), length_m=dict(zip(("measured", "completed", "assumed"), by.round(3).tolist())))


if __name__ == "__main__":
    main(*sys.argv[1:])
