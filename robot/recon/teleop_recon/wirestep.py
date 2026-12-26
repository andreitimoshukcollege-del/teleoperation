"""The build's wires (ADR 0040): cables no depth camera sees, found in the colour pictures (wirelines.py), solved into round
tubes (wires.py), and put into the scan.

Lines and curves take seconds of plain CPU work while the build waits for the fit, so they run in a process of their own
beside it (a thread would take turns with the fit's Python). Step starts it with the build, so its imports are done when the
pictures are; give() hands it the state through unnamed shared memory (gone with the last process that has it open); take()
collects the curves when the parts are made. The process reads each picture on a core of its own, at most WORKERS of them, at a
lower priority than the build. What it computes depends on its input alone. After the fit a scan waits WAIT_S for it at most and
then goes on without wires, with a warning that says so; that ends a process that hangs, or an extreme scene. One that fails or
dies leaves the build without wires too, never without a scan. It ends with its build: Step's end kills it, and its own
watchdog does when the build is killed.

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
WAIT_S = 20.0                   # after the fit; the step takes about 10 s and began before it
SIDES = 10
THIN_M = 0.0002                 # rings are left out of a tube where its middle stays this near without them ...
RING_M = 0.02                   # ... but never farther apart than this
MAX_TRIS = 30000                # of all wires together: above it more rings are left out
TEXEL_M = 0.004                 # the texture along a wire
SMOOTH_M = 0.01                 # its colour is smoothed over this along the wire
SHADES = 8                      # texture rows of one wire, from its underside to its top
MAX_SIDE = 4096
GROW_PX = 1.0                   # a wire's picture is this much wider ...
GROW_M = {True: 0.002, False: 0.004}    # ... and this: the fixed cameras' pose error, the arm's
SHADOW_M = 0.010                # a wire's shadow is painted out this far from its picture ...
SHADOW_LEVELS = 9               # ... where the picture is darker than the table around by this many levels of 255
STRIP_M = 0.03                  # "around": a dark thing wider than this is no wire's shadow ...
STRIP_PX = 60                   # ... looked at in a picture in which this is at most so many pixels
RADIUS_M = 0.0005, 0.015        # what the wire code answers is a wire with a radius between these, ...
OUTSIDE_M, UNDER_M = 0.3, 0.02  # ... at most this far outside the fixed cameras' surface, this far under the table
POSE_M, POSE_DEG = 0.15, 10.0   # and a frame's pose at most this far from the build's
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
        args = [sys.executable, "-m", "teleop_recon.wirestep", str(fd), str(os.getpid()), wires, lines]
        self.process = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE, pass_fds=(fd,), env=env)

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
    return dict(plate={c: pick(p) for c, p in b.plate.items()}, plane=b.plane, V=b.V, F=b.F,
                keys=[pick(k, "name", "still", "pose_ok", "pose_residual_mm") for k in keys],
                median={c: (v.K, v.T, d) for c, (v, d) in b.median_depth.items()},
                masks={n: {0: dict(mask=m, raw=m, ok=True)} for n, m in masks.items()})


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

    def __init__(self, wires, up, tube=None, poses=None, scene=None, warn=print):
        """scene: dict(V: the fixed cameras' surface, plane: the table's, T {arm frame: the build's pose of it}), to check
        what the wire code says against (None: as it comes). A wire or a pose that cannot be is left out: warn(why)."""
        if tube is None:
            from .wires import tube
        self.up, self.tube, self.wires, self.poses, self.hidden = np.asarray(up, float), tube, [], {}, {}
        out = []
        for i, w in enumerate(wires):
            try:
                self.wires.append(self._checked(w, scene))
            except Exception as ex:
                out.append(f"wire {i} is left out: {type(ex).__name__}: {ex}")
        for name, T in dict(poses or {}).items():
            try:
                T = np.array(T, float).reshape(4, 4)
                R, own = T[:3, :3], T if scene is None else np.asarray(scene["T"][name], float)
                m = np.linalg.norm(R.T @ T[:3, 3] - own[:3, :3].T @ own[:3, 3])
                deg = np.degrees(np.arccos(np.clip((np.trace(R @ own[:3, :3].T) - 1) / 2, -1, 1)))
                if not (np.isfinite(T).all() and np.abs(R @ R.T - np.eye(3)).max() < 1e-3 and m <= POSE_M and deg <= POSE_DEG):
                    raise ValueError(f"no pose, or {1000 * m:.0f} mm and {deg:.0f} degrees from the build's")
                self.poses[name] = T
            except Exception as ex:
                out.append(f"the wires' pose of {name} is left out: {type(ex).__name__}: {ex}")
        for why in out:
            warn(why)
        if not self.wires:
            return
        tol = THIN_M
        while True:
            self.rings = [_thin(w["P"], tol) for w in self.wires]
            if 2 * SIDES * sum(map(len, self.rings)) <= MAX_TRIS or tol > 0.01:
                break
            tol *= 1.5
        self._tree = cKDTree(np.concatenate([self._dense(w) for w in self.wires]))
        self._r = np.concatenate([np.full(len(self._dense(w)), w["r"]) for w in self.wires])

    def _checked(self, w, scene):
        """One wire of the wire code's as Tubes keeps it; raises where it can be none."""
        P, r, cls, col = (np.asarray(w[k], float) for k in ("P", "r", "cls", "colour"))
        if P.ndim != 2 or P.shape[1] != 3 or cls.shape != P.shape[:1] or col.shape not in ((3,), P.shape):
            raise ValueError(f"shapes {P.shape}, {cls.shape}, {col.shape}")
        if not (np.isfinite(P).all() and np.isfinite(col).all() and np.isin(cls, (0, 1, 2)).all()):
            raise ValueError("a point, colour or class that is none")
        k = np.r_[True, np.linalg.norm(np.diff(P, axis=0), axis=1) > 1e-6]
        if k.sum() < 2 or not RADIUS_M[0] <= r <= RADIUS_M[1]:
            raise ValueError(f"{k.sum()} points, radius {r}")
        if scene is not None:
            (n, d), V = scene["plane"], np.asarray(scene["V"])
            if (P < V.min(0) - OUTSIDE_M).any() or (P > V.max(0) + OUTSIDE_M).any() or (P @ n + d).min() < -UNDER_M:
                raise ValueError("outside the scene or under the table")
        ids, name = [x["id"] for x in self.wires], w.get("id")
        if not isinstance(name, (int, str)) or name in ids:
            name = next(i for i in range(len(ids) + 1) if i not in ids)
        P = P[k]
        return dict(id=name, P=P, r=float(r), cls=cls[k].astype(np.uint8), colour=np.broadcast_to(col, (len(k), 3))[k],
                    s=np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))])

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
            uv = np.round(uv * 8).astype(int).tolist()
            for a in range(len(k) - 1):
                if min(X[a, 2], X[a + 1, 2]) > 0.02:
                    zm = float(X[a, 2] + X[a + 1, 2]) / 2
                    seg.append((zm, uv[a], uv[a + 1], 2 * ((w["r"] + grow_m) * K[0, 0] / zm + grow_px)))
        for zm, a, b, wide in sorted(seg, key=lambda s: -s[0]):
            cv2.line(z, a, b, zm, max(1, int(np.ceil(wide))), cv2.LINE_8, 3)
        return z

    @staticmethod
    def _shadow(img, z, f):
        """The wires' picture z (_draw) with the rest of their shadow beside it, as deep as the wire there: dark strips along
        it, at most SHADOW_M from it. A line that only runs into the wire (print, the edge of a page) is no such strip."""
        ys, xs = (np.nonzero(z.any(1 - a))[0] for a in (0, 1))
        px = f / float(np.median(z[ys[0]:ys[-1] + 1][z[ys[0]:ys[-1] + 1] > 0]))         # pixels per metre at the wires
        s = max(1, int(np.ceil(STRIP_M * px / STRIP_PX)))       # near a camera a smaller picture shows it as well
        px, k = px / s, 2 * int(np.ceil(STRIP_M * px / s / 2)) + 1
        box = tuple(slice(max(int(a.min()) - 2 * k * s, 0), int(a.max()) + 2 * k * s + 1) for a in (ys, xs))
        whole, z = z, z[box]                                    # what is written into z is in whole
        h, w = z.shape
        size = (-(-w // s), -(-h // s))
        g = cv2.cvtColor(np.ascontiguousarray(img[box]), cv2.COLOR_RGB2GRAY)
        g = cv2.GaussianBlur(cv2.resize(g, size, interpolation=cv2.INTER_AREA) if s > 1 else g, (0, 0), 1.0)
        around = np.minimum(cv2.medianBlur(g, 2 * k - 1), cv2.morphologyEx(g, cv2.MORPH_CLOSE, np.ones((k, k), np.uint8)))
        small = cv2.resize(z, size, interpolation=cv2.INTER_NEAREST) if s > 1 else z
        far = cv2.distanceTransform((small == 0).astype(np.uint8), cv2.DIST_L2, 5)
        deep = cv2.dilate(small, np.ones((2 * int(np.ceil(SHADOW_M * px)) + 1,) * 2, np.uint8))
        dark = (around.astype(np.int16) - g >= SHADOW_LEVELS) & (far > 0) & (far <= SHADOW_M * px)
        n, lab = cv2.connectedComponents(dark.astype(np.uint8), connectivity=8)
        beside = np.bincount(lab[dark & (far < 2)], minlength=n)            # how long it runs along the wire
        wide = np.zeros(n)
        np.maximum.at(wide, lab[dark], far[dark])                           # how far it reaches from it
        deep[~(dark & (beside >= np.maximum(2 * wide, 3))[lab])] = 0
        np.maximum(z, cv2.resize(deep, (w, h), interpolation=cv2.INTER_NEAREST) if s > 1 else deep, out=z)
        return whole

    def hide(self, v):
        """(2, h, w) for texture.View: at each pixel the depth beyond which a surface gets no paint from it, inf where no wire
        is. First for what is no object: the wire drawn a little wider than it is, with its shadow, and from a little before
        the wire on, for the table it lies on. Then for the objects: the wire as it is."""
        better = self.poses.get(v.get("name"))
        if better is not None:
            v = dict(v, T=better)
        grow = GROW_M[better is not None or bool(v.get("plate", True))]
        z, out = self._draw(v, grow, GROW_PX), np.full((2, v["h"], v["w"]), np.inf, np.float16)
        if z.any():
            if v.get("img") is not None:
                z = self._shadow(np.asarray(v["img"]), z, float(np.asarray(v["K"])[0, 0]))
            on, before = z > 0, 2 * float(self._r.max()) + grow + SHADOW_M
            out[0][on] = np.maximum(z[on] - before, 0)
            z = self._draw(v, 0.0, 0.0)
            on = z > 0
            out[1][on] = z[on]
        return out

    def part(self):
        """The finished part (export.write's): one strip of texture per wire, along it in u, from its underside to its top in
        v. The scan is drawn unlit, so the strip carries the shade that makes it round: light from all of the sky, and half of
        it back from the table. Its tag and share are fixed: a wire is drawn as it is, never as one of the headset's ghosts,
        which are for parts that are mostly completed. What is assumed say the classes and scores()."""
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
            dict(id=w["id"], length_m=round(float(w["s"][-1]), 3), diameter_mm=round(2000 * w["r"], 1)) for w in self.wires])
        return dict(name="wires", label=f"wires ({len(self.wires)})", V=np.concatenate(Vs), N=np.concatenate(Ns),
                    UV=np.clip(np.concatenate(UVs), 0, 1), F=np.concatenate(Fs), cls=np.concatenate(cs), tex=tex, cls_tex=ctex,
                    optional=False, unlit=True, tag="mixed", texel_completed_share=float("nan"), meta=meta)

    def scores(self):
        """The manifest's: how many, and their length in metres by class."""
        by = np.zeros(3)
        for w in self.wires:
            np.add.at(by, np.maximum(w["cls"][1:], w["cls"][:-1]), np.diff(w["s"]))
        by = {k: round(float(x), 3) for k, x in zip(("measured", "completed", "assumed"), by)}
        return dict(number=len(self.wires), length_m=by)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
