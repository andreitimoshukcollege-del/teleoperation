"""The build's wires (ADR 0040): cables no depth camera sees, found in the colour pictures (wirelines.py), solved into round
tubes (wires.py), and put into the scan.

Lines and curves take seconds of plain CPU work while the build waits for the fit, so they run in a process of their own
beside it (a thread would take turns with the fit's Python). Step starts it with the build, so its imports are done when the
pictures are; give() hands it the state through unnamed shared memory (gone with the last process that has it open); take()
collects the curves when the parts are made. The process reads each picture on a core of its own, at most WORKERS of them, at a
lower priority than the build. What it computes depends on its input alone; WAIT_S only ends a process that hangs. One that
fails, dies or hangs leaves the build without wires, never without a scan. It ends with its build: Step's end kills it, and its own watchdog
does when the build is killed.

In the scan all wires are one part, "wires" (kind "wire"), with a small texture of its own beside the atlas, so no other part's
vertices, texture layout or exposure change with them. In every picture the pixels a tube covers paint nothing behind it
(Tubes.hide), or the table would carry a flat picture of each wire next to its tube."""
import json
import mmap
import os
import pickle
import signal
import subprocess
import sys
import tempfile
import threading
import time

import cv2
import numpy as np
from scipy.spatial import cKDTree

WORKERS = 4
WAIT_S = 60.0                   # after the fit; the step takes about 10 s and began before it: longer is a hung process
SIDES = 10
THIN_M = 0.0002                 # rings are left out of a tube where its middle stays this near without them ...
RING_M = 0.02                   # ... but never farther apart than this
MAX_TRIS = 30000                # of all wires together: above it more rings are left out
TEXEL_M = 0.004                 # the texture along a wire
SMOOTH_M = 0.01                 # its colour is smoothed over this along the wire
SHADES = 8                      # texture rows of one wire, from its underside to its top
MAX_SIDE = 4096
GROW_PX, GROW_M = 1.0, {True: 0.002, False: 0.004}   # a wire's picture is this much wider: the fixed cameras' pose error, the arm's
SHADOW_M = 0.010                # a wire's shadow is painted out this far from its picture ...
SHADOW_LEVELS = 9               # ... where the picture is darker than the table around by this many levels of 255
STRIP_M = 0.03                  # "around": a dark thing wider than this is no wire's shadow
NEAR_M = 0.004                  # a surface this near a tube is the wire itself as the depth cameras saw it


# ------------------------------------------------------------------------------------------------- the process beside the build
class Step:
    def __init__(self, wires="teleop_recon.wires", lines="teleop_recon.wirelines"):
        """Starts the process; it imports the two modules and waits."""
        shm = "/dev/shm"
        self.file = tempfile.TemporaryFile(dir=shm if os.path.isdir(shm) else None)
        here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        env = dict(os.environ, PYTHONPATH=os.pathsep.join([here] + [p for p in sys.path if p]),
                   **{k: "1" for k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS")})
        fd = self.file.fileno()
        self.process = subprocess.Popen([sys.executable, "-m", "teleop_recon.wirestep", str(fd), str(os.getpid()), wires, lines],
                                        stdin=subprocess.PIPE, stdout=subprocess.PIPE, pass_fds=(fd,), env=env)

    def give(self, state):
        """The build's state (state_of); its arrays are copied here, so the build may change them afterwards."""
        bufs = []
        blobs = [pickle.dumps(state, protocol=5, buffer_callback=bufs.append)] + [b.raw() for b in bufs]
        for b in blobs:
            self.file.write(b)
        self.file.flush()
        try:
            self.process.stdin.write(json.dumps([len(b) for b in blobs]).encode() + b"\n")
            self.process.stdin.flush()
        except BrokenPipeError:
            pass                                # it died: take() says so

    def __del__(self):
        """A build that ends without take() (it failed) leaves no process behind on a warm server."""
        p = getattr(self, "process", None)
        if p is not None and p.poll() is None:
            p.kill()
            p.wait()

    def take(self, wait=WAIT_S):
        """(wires.solve's answer, its log lines). Raises when the process failed, died or hangs; it is gone afterwards."""
        try:
            out, _ = self.process.communicate(timeout=wait)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.communicate()
            raise RuntimeError(f"no answer within {wait:.0f} s") from None
        finally:
            self.file.close()
        if self.process.returncode or not out:
            raise RuntimeError(f"its process ended with code {self.process.returncode}")
        out = json.loads(out)
        if "error" in out:
            raise RuntimeError(out["error"])
        return out["answer"], out["log"]


def state_of(b):
    """What the step needs of a build after "objects". Of the arm's frames those the build uses, or all where it uses none;
    of the objects' masks each picture's union, under the one id 0."""
    pick = lambda p, *more: {k: p[k] for k in ("img", "valid", "K", "T", "w", "h") + more}
    keys = [k for k in b.keys if k["pose_ok"] is not False] or b.keys
    masks = {}
    for es in b.masks.values():
        for e in es:
            n, m = e["view"]["name"], np.asarray(e["mask"], bool)
            masks[n] = masks[n] | m if n in masks else m
    return dict(plate={c: pick(p) for c, p in b.plate.items()},
                keys=[pick(k, "name", "still", "pose_ok", "pose_residual_mm") for k in keys],
                median={c: (v.K, v.T, d) for c, (v, d) in b.median_depth.items()}, plane=b.plane, V=b.V, F=b.F, masks={n: {0: dict(mask=m, raw=m, ok=True)} for n, m in masks.items()})


_job = {}                       # in the process: what its own forked workers see


def _lines(i):
    name, img, ok, zoom = _job["views"][i]
    return name, _job["find"](img, ok, zoom)


def _run(state, wires, lines):
    from concurrent.futures import ProcessPoolExecutor
    import multiprocessing as mp
    from .fitpool import _watch_parent
    log, t = [], [time.perf_counter()]
    say = lambda *a: log.append(" ".join(map(str, a)))
    _job.update(views=lines.views(state), find=lines.find)
    with ProcessPoolExecutor(min(WORKERS, os.cpu_count() or 1), mp_context=mp.get_context("fork"),
                             initializer=lambda p: threading.Thread(target=_watch_parent, args=(p,), daemon=True).start(),
                             initargs=(os.getpid(),)) as pool:
        found = dict(pool.map(_lines, range(len(_job["views"]))))
    t.append(time.perf_counter())
    answer = wires.solve(state, found, say)
    t.append(time.perf_counter())
    say(f"{sum(map(len, found.values()))} lines in {len(found)} pictures in {t[1] - t[0]:.1f} s, solved in {t[2] - t[1]:.1f} s")
    return answer, log


def main(argv):
    from importlib import import_module
    from .fitpool import _watch_parent
    fd, ppid = int(argv[0]), int(argv[1])
    out = os.fdopen(os.dup(1), "wb")
    os.dup2(2, 1)                               # what the wire code prints must not get into the answer
    for sig in (signal.SIGINT, signal.SIGHUP):  # the terminal's are the build's to act on (fitpool.py)
        signal.signal(sig, signal.SIG_IGN)
    threading.Thread(target=_watch_parent, args=(ppid,), daemon=True).start()
    os.nice(5)
    cv2.setNumThreads(1)
    why, wires, lines = None, None, None
    try:
        wires, lines = import_module(argv[2]), import_module(argv[3])
    except Exception as ex:
        why = f"{type(ex).__name__}: {ex}"
    head = sys.stdin.buffer.readline()
    if not head:
        return 0                                # the build ended before it had anything to give
    try:
        if why:
            raise RuntimeError(why)
        sizes = json.loads(head)
        m = memoryview(mmap.mmap(fd, sum(sizes), flags=mmap.MAP_PRIVATE, prot=mmap.PROT_READ | mmap.PROT_WRITE))
        at = np.cumsum([0] + sizes)
        blobs = [m[a:b] for a, b in zip(at[:-1], at[1:])]
        answer, log = _run(pickle.loads(blobs[0], buffers=blobs[1:]), wires, lines)
        text = json.dumps(dict(answer=answer, log=log))
    except Exception as ex:
        text = json.dumps(dict(error=why or f"{type(ex).__name__}: {ex}"))
    out.write(text.encode())
    out.close()
    return 0


# --------------------------------------------------------------------------------------------------------- into the scan
def _thin(P, tol):
    """The points of a line that keep it within tol, RING_M apart at most (Douglas and Peucker)."""
    keep, todo = {0, len(P) - 1}, [(0, len(P) - 1)]
    while todo:
        a, b = todo.pop()
        if b - a < 2:
            continue
        d, l = P[b] - P[a], np.linalg.norm(P[b] - P[a])
        q = P[a + 1:b] - P[a]
        t = np.clip(q @ d / max(l * l, 1e-12), 0, 1)
        off = np.linalg.norm(q - t[:, None] * d, axis=1)
        if off.max() > tol or l > max(RING_M, 100 * tol):
            k = a + 1 + int(off.argmax() if off.max() > tol else (b - a) // 2 - 1)
            keep.add(k)
            todo += [(a, k), (k, b)]
    return np.array(sorted(keep))


class Tubes:
    """The wires of one scan (wires.solve's list; every wire with two points or more) as a part, and what they cover.
    poses {arm frame: its camera from base}: where the wires themselves placed a frame better than the build did."""

    def __init__(self, wires, up, tube=None, poses=None):
        if tube is None:
            from .wires import tube
        self.up, self.tube, self.wires = np.asarray(up, float), tube, []
        self.poses = {k: np.asarray(T, float).reshape(4, 4) for k, T in (poses or {}).items()}
        for w in wires:
            P = np.asarray(w["P"], float).reshape(-1, 3)
            k = np.r_[True, np.linalg.norm(np.diff(P, axis=0), axis=1) > 1e-6]
            col = np.asarray(w["colour"], float)
            w = dict(w, P=P[k], r=float(w["r"]), cls=np.broadcast_to(np.asarray(w["cls"], np.uint8), len(P))[k],
                     colour=np.broadcast_to(col, (len(P), 3))[k])
            if not (np.isfinite(w["P"]).all() and 0 < w["r"] < 0.05 and len(w["P"]) > 1):
                raise ValueError(f"wire {w.get('id')}: {len(w['P'])} points, radius {w['r']}")
            w["s"] = np.r_[0, np.cumsum(np.linalg.norm(np.diff(w["P"], axis=0), axis=1))]
            self.wires.append(w)
        tol = THIN_M
        while True:
            self.rings = [_thin(w["P"], tol) for w in self.wires]
            if 2 * SIDES * sum(map(len, self.rings)) <= MAX_TRIS or tol > 0.01:
                break
            tol *= 1.5
        self._tree = cKDTree(np.concatenate([self._dense(w) for w in self.wires]))
        self._r = np.concatenate([np.full(len(self._dense(w)), w["r"]) for w in self.wires])

    @staticmethod
    def _dense(w, step=0.001):
        s = np.arange(0, w["s"][-1] + step, step)
        return np.stack([np.interp(s, w["s"], w["P"][:, k]) for k in range(3)], 1)

    def near(self, X, more=NEAR_M):
        """(n,) bool: the points X within a wire's radius and `more` of its middle line."""
        d, i = self._tree.query(X, distance_upper_bound=float(self._r.max()) + more)
        return np.isfinite(d) & (d < self._r[np.minimum(i, len(self._r) - 1)] + more)

    def _draw(self, v, grow_m, grow_px):
        """The wires' depth (h, w) in a view, 0 where none is, each drawn wider by grow_m and grow_px on either side."""
        z = np.zeros((v["h"], v["w"]), np.float32)
        K, T, seg = np.asarray(v["K"]), np.asarray(v["T"]), []
        for w, k in zip(self.wires, self.rings):
            X = w["P"][k] @ T[:3, :3].T + T[:3, 3]
            uv = np.clip((X @ K.T)[:, :2] / np.maximum(X[:, 2:], 1e-3), -8000, 8000)
            for a in range(len(k) - 1):
                if min(X[a, 2], X[a + 1, 2]) > 0.02:
                    zm = float(X[a, 2] + X[a + 1, 2]) / 2
                    seg.append((zm, uv[a], uv[a + 1], 2 * ((w["r"] + grow_m) * K[0, 0] / zm + grow_px)))
        for zm, a, b, wide in sorted(seg, key=lambda s: -s[0]):
            p, q = (tuple(int(c) for c in np.round(x * 8)) for x in (a, b))
            cv2.line(z, p, q, zm, max(1, int(np.ceil(wide))), cv2.LINE_8, 3)
        return z

    @staticmethod
    def _shadow(img, z, f):
        """(h, w) uint8: the rest of the wires' shadow beside their picture z (_draw): dark strips along it, at most SHADOW_M
        from it. A line that only runs into the wire (print, the edge of a page) is no such strip."""
        out = np.zeros(z.shape, np.uint8)
        px = f / float(np.median(z[z > 0]))                     # pixels per metre at the wires
        reach, k = SHADOW_M * px, 2 * int(np.ceil(STRIP_M * px / 2)) + 1
        ys, xs = np.nonzero(z)
        box = tuple(slice(max(int(a.min()) - 2 * k, 0), int(a.max()) + 2 * k + 1) for a in (ys, xs))
        g = cv2.GaussianBlur(cv2.cvtColor(np.ascontiguousarray(img[box]), cv2.COLOR_RGB2GRAY), (0, 0), 1.0)
        around = np.minimum(cv2.medianBlur(g, 2 * k - 1), cv2.morphologyEx(g, cv2.MORPH_CLOSE, np.ones((k, k), np.uint8)))
        far = cv2.distanceTransform((z[box] == 0).astype(np.uint8), cv2.DIST_L2, 5)
        dark = (around.astype(np.int16) - g >= SHADOW_LEVELS) & (far > 0) & (far <= reach)
        n, lab = cv2.connectedComponents(dark.astype(np.uint8), connectivity=8)
        beside = np.bincount(lab[dark & (far < 2)], minlength=n)            # how long it runs along the wire
        wide = np.zeros(n)
        np.maximum.at(wide, lab[dark], far[dark])                           # how far it reaches from it
        out[box] = (dark & (beside >= np.maximum(2 * wide, 3))[lab])
        return out

    def hide(self, v, lab=None, drawn=None):
        """(h, w) uint8 for texture.View: 1 where a wire, drawn a little wider than it is, covers the table or anything else
        that is no object; 2 where it stands in front of an object (lab >= 0; drawn(): the parts as the view shows them,
        texture.Outlines.draw)."""
        better = self.poses.get(v.get("name"))
        if better is not None:
            v = dict(v, T=better)
        z = self._draw(v, GROW_M[better is not None or bool(v.get("plate", True))], GROW_PX)
        out = (z > 0).astype(np.uint8)
        if v.get("img") is not None and out.any():
            out |= self._shadow(np.asarray(v["img"]), z, float(np.asarray(v["K"])[0, 0]))
        if lab is not None and ((lab >= 0) & (out > 0)).any():
            z = self._draw(v, 0.0, 0.0)
            on = (z > 0) & (lab >= 0)
            if on.any():
                out[on & (z < drawn()[1])] = 2
        return out

    def part(self):
        """The finished part (export.write's): one strip of texture per wire, along it in u, from its underside to its top in
        v. The scan is drawn unlit, so the strip carries the shade that makes it round: light from all of the sky, and half of
        it back from the table."""
        W = min(MAX_SIDE, max(int(np.ceil(w["s"][-1] / TEXEL_M)) + 1 for w in self.wires))
        H = SHADES * len(self.wires)
        tex, ctex = np.zeros((H, W, 3), np.uint8), np.zeros((H, W), np.uint8)
        c = np.linspace(-1, 1, SHADES)
        shade = (0.75 + 0.25 * c) / (0.75 + 0.25 * 0.7)         # 1 where the cameras look at it, from above
        Vs, Ns, UVs, Fs, cs, off = [], [], [], [], [], 0
        for i, (w, k) in enumerate(zip(self.wires, self.rings)):
            V, F = self.tube(w["P"][k], w["r"], SIDES)
            n = len(k)
            C = V[:n * SIDES].reshape(n, SIDES, 3).mean(1)
            N = np.r_[V[:n * SIDES] - np.repeat(C, SIDES, 0), [C[0] - C[1]], [C[-1] - C[-2]]]
            N /= np.linalg.norm(N, axis=1, keepdims=True)
            ring = np.r_[np.repeat(np.arange(n), SIDES), 0, n - 1]
            at = np.linspace(0, w["s"][-1], W)
            sig = max(SMOOTH_M / (w["s"][-1] / (W - 1)), 1e-3)
            col = np.stack([np.interp(at, w["s"], w["colour"][:, a]) for a in range(3)], 1).astype(np.float32)
            col = cv2.GaussianBlur(col[None], (0, 0), sigmaX=sig, sigmaY=1e-3, borderType=cv2.BORDER_REPLICATE)[0]
            row = SHADES * i
            tex[row:row + SHADES] = np.clip(col[None] * shade[::-1, None, None] + 0.5, 0, 255)
            ctex[row:row + SHADES] = np.where(w["cls"][np.abs(at[:, None] - w["s"][None]).argmin(1)] > 0, 255, 0)
            level = (N @ self.up + 1) / 2 * (SHADES - 1)        # texel centres: no strip mixes with the next one
            u = (w["s"][k][ring] / w["s"][-1] * (W - 1) + 0.5) / W
            UVs.append(np.stack([u, 1 - (row + SHADES - 1 - level + 0.5) / H], 1))
            Vs.append(V)
            Ns.append(N)
            Fs.append(F + off)
            cs.append(w["cls"][k][ring])
            off += len(V)
        meta = dict(kind="wire", source="lines in the colour pictures, solved into curves (wires.py)", wires=[
            dict(id=w.get("id", i), length_m=round(float(w["s"][-1]), 3), diameter_mm=round(2000 * w["r"], 1))
            for i, w in enumerate(self.wires)])
        return dict(name="wires", label=f"wires ({len(self.wires)})", V=np.concatenate(Vs), N=np.concatenate(Ns),
                    UV=np.clip(np.concatenate(UVs), 0, 1), F=np.concatenate(Fs), cls=np.concatenate(cs), tex=tex, cls_tex=ctex,
                    optional=False, unlit=True, texel_completed_share=float((ctex > 0).mean()), meta=meta)

    def scores(self):
        """The manifest's: how many, and their length in metres by class."""
        by = np.zeros(3)
        for w in self.wires:
            np.add.at(by, np.maximum(w["cls"][1:], w["cls"][:-1]), np.diff(w["s"]))
        return dict(number=len(self.wires), length_m={k: round(float(x), 3) for k, x in zip(("measured", "completed", "assumed"), by)})


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
