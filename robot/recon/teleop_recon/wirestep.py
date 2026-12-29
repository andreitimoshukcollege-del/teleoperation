"""The build's wires (ADR 0040): cables no depth camera sees, found in the colour pictures (wirelines.py), solved into round
tubes (wires.py), and put into the scan.

Lines and curves take seconds of plain CPU work while the build waits for the fit, so they run in a process of their own beside
it (a thread would take turns with the fit's Python). Whatever goes wrong there costs the scan its wires, never the scan."""
import copy
import itertools
import multiprocessing
import os
import pickle
import subprocess
import sys
import threading
import time
import traceback
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor, wait as wait_for
from importlib import import_module
from multiprocessing.connection import Connection

import cv2
import numpy as np
import torch
from scipy.ndimage import gaussian_filter1d, median_filter
from scipy.spatial import cKDTree

from . import raster
from .device import gpu_error
from .fitpool import _watch_parent
from .geom import project
from .wiredepth import at, coloured, normals, runs, two_sides, unit

WAIT_S = 120.0                  # only against a process that hangs: alone no build waits, for the step takes about 10 s and began before the
                                # fit; beside other builds it took 43 s, and a late scan is better than one without its wires
TRIES, PAUSE_S = 6, 10.0        # so often, so far apart, a full graphics card is asked again once the fits are done
LOST = dict(arm=("places of the arm pictures", "nobody could tell where the arm camera stood: cables may be missing in this scan"),
            sam=("the model", "nobody could tell cables from edges: cables are missing in this scan"))
SIDES = 10
RING_M = 0.006                  # between a tube's rings: a bend of 10 mm radius is then off by less than 0.5 mm ...
MAX_RINGS = 1500                # ... unless all wires together would have more rings (30,000 triangles)
SHADES = 8                      # texture rows of one wire, from its top to its underside
GROW_PX = 1.0                   # a wire's picture is this much wider on either side ...
GROW_M = {True: 0.002, False: 0.004}    # ... and this: the fixed cameras' pose error, the arm's
NEAR_M = 0.004                  # a surface this near a tube is the wire itself as the depth cameras saw it
OUTSIDE_M = 0.8                 # a wire is cut off this far outside the fixed cameras' surface
POSE_M, POSE_DEG = 0.01, 1.5    # and moves a picture at most this far
EDGE_PX, OWN = 4.0, 0.75        # so near a thing's outline is on it; and the part of a tube on it that makes it the thing's own (made-up
                                # tables: 0.79 and more; the real days' cables: 0.5 at most)
SURE_M = 0.1                    # a sure wire at least this long shows that there are cables here (every table looked at: 0.47 m and more)
TOUCH_M = 0.003                 # so deep in a thing a cable may be that lies on it: the thing's fit is no better
ROUND = 1.6                     # half way round a round thing is 1.57 times the way through it; a cable that had to go farther ends there
GONE, DENY_PX = 5, 0.022        # points of a wire in a row (2 cm) that must be denied; so near (8 px, as a share of the focal length) is a line its line
FEW, MOST = 4, 0.25             # so many of the arm's pictures must be able to show a place, and fewer than this part of them do: no wire is there
UNLIKE = 45.0                   # two sides of a line that differ by more (of 442) are two surfaces, not one in light and shade


# ------------------------------------------------------------------------------------------------- the process beside the build
class Step:
    """Starts with the build, so that its imports are done when the pictures are. It is shown the fixed cameras' pictures and
    then the arm's as soon as the build has them, looks for their lines, and solves when it is given the rest."""

    def __init__(self, wires="teleop_recon.wires", lines="teleop_recon.wirelines"):
        here, (self.conn, other) = os.path.dirname(os.path.dirname(os.path.abspath(__file__))), multiprocessing.Pipe()
        env = dict(os.environ, PYTHONPATH=os.pathsep.join([here] + [p for p in sys.path if p]),
                   OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1")
        # a session of its own: the terminal's Ctrl+C is the build's to act on; what the process prints goes to stderr
        self.process = subprocess.Popen([sys.executable, "-m", "teleop_recon.wirestep", str(other.fileno()), wires, lines],
                                        pass_fds=(other.fileno(),), env=env, stdout=2, start_new_session=True)
        other.close()
        self.out, self.turn, self.asked = ThreadPoolExecutor(1, thread_name_prefix="recon-wires"), threading.Lock(), None
        self.given, self.arm, self.missing, self.lost, self.full, self.lines = None, [], [], [], [], None

    def _send(self, what):
        """Copied now, for the build may change it afterwards, and sent beside the build; what a function gives is also made
        there. (A process that is gone: see take.)"""
        data, conn, missing = None if callable(what) else pickle.dumps(what, protocol=5), self.conn, self.missing

        def send():                     # without self, or a build that is gone would keep the process until all is sent
            try:
                conn.send_bytes(data or pickle.dumps(what(), protocol=5))
            except Exception as ex:
                missing.append(f"without pictures: {type(ex).__name__}: {ex}")
        self.out.submit(send)

    def _next(self, wait):
        """What the process says next; raises when it failed, died or hangs."""
        with self.turn:
            end = time.monotonic() + wait
            while not self.conn.poll(0.05):
                if self.process.poll() is not None and not self.conn.poll():
                    raise RuntimeError(f"their process ended with code {self.process.returncode}")
                if time.monotonic() > end:
                    raise RuntimeError(f"no answer within {wait:.0f} s")
            try:
                return self.conn.recv()
            except (EOFError, OSError):
                raise RuntimeError(f"their process ended with code {self.process.wait(5)}") from None

    def look(self, pictures):
        """pictures: [(name, picture, where to look, zoom)] or a function that gives them; first the fixed cameras', whose lines
        it tells at once."""
        self._send(pictures)

    def ask(self, ahead, pictures):
        """Has the segmentation model asked, on its own thread (sam.Ahead), what lies under each line of these {name: picture}."""
        self.pictures, self.asked = pictures, ahead.beside(self._answers)

    def _answers(self, sam):
        self.lines = self.lines or self._next(WAIT_S)               # they come once
        return {n: sam.lines(self.pictures[n], lines) for n, lines in self.lines.items()}

    def _put(self, name, get, last=False):
        """Puts get()'s answer into the state. self.full: what found the graphics card full; take() asks again, for beside the fits
        that could take the memory of one, which ends the build. self.missing, self.lost: why something is not there (log, user)."""
        try:
            self.state[name] = get()
        except Exception as ex:
            traceback.clear_frames(ex.__traceback__)                # they hold on to memory of the card
            full = gpu_error(ex) == "oom"
            if full and not last:
                return self.full.append(name)
            self.missing.append(f"without {LOST[name][0]}: {type(ex).__name__}: {ex}")
            self.lost.append(f"{'the graphics card was full' if full else 'a step failed (see the log)'}, so {LOST[name][1]}; scan again")

    def give(self, state, places=None):
        """The build's state (state_of), as it is now. It goes on its way when the arm's pictures (places: a future) and the
        model's answers are there, and the build goes on meanwhile. self.arm: the pictures."""
        self.state = dict(copy.deepcopy(state), sam=None)

        def hand():
            for name, job, wait in ("arm", places, None), ("sam", self.asked, WAIT_S):
                if job:
                    self._put(name, lambda: job.result(wait))
            if not self.full:
                self._hand()
        self.given = self.out.submit(hand)

    def _hand(self):
        self.arm = self.state["arm"]
        self.conn.send_bytes(pickle.dumps(self.state, protocol=5))

    def take(self, places, wait=WAIT_S):
        """(wires.solve's answer, its log lines); raises when the process failed, died or hangs. It is gone afterwards. places():
        the arm's pictures (give), made once more if the graphics card was full."""
        try:
            wait_for([self.given] if self.given else [], wait)
            if self.full:
                from .sam import Sam
                again = dict(arm=places, sam=lambda: self._answers(Sam()))
                for left in reversed(range(TRIES)):
                    torch.cuda.empty_cache()
                    names, self.full = self.full, []
                    for name in names:
                        self._put(name, again[name], last=not left)
                    if not self.full:
                        break
                    time.sleep(PAUSE_S)
                self._hand()
            said = self._next(wait)
            *said, lines = self._next(wait) if isinstance(said, dict) else said     # the lines, if nobody has asked about them
            self.arm = [dict(k, lines=lines.get(k["name"], ())) for k in self.arm]
            return said
        finally:
            self.stop()

    def stop(self):
        """A build that fails before take() leaves no process behind on a warm server."""
        self.process.kill()
        self.process.wait()

    __del__ = stop


def state_of(b):
    """What the step needs of a build after "objects"; the arm's pictures come later (Build.placed)."""
    pick = lambda p: {k: p[k] for k in ("valid", "K", "T", "w", "h")}
    return dict(plate={c: dict(pick(p), **{k: p["bare"][k] for k in ("valid", "img")}) for c, p in b.plate.items()}, plane=b.plane, V=b.V, F=b.F, arm=[],
                median={c: (v.K, v.T, d) for c, (v, d) in b.median_depth.items()})


def _near(X, T):
    D = np.asarray(X, float) @ np.linalg.inv(T)
    return np.linalg.norm(D[:3, 3]) <= POSE_M and np.trace(D[:3, :3]) >= 1 + 2 * np.cos(np.radians(POSE_DEG))


def _watch(parent):
    """Ends this process when its parent is gone, killed or not."""
    threading.Thread(target=_watch_parent, args=(parent,), daemon=True).start()


def main(fd, wires, lines):
    _watch(os.getppid())
    os.nice(5)
    cv2.setNumThreads(1)
    wires, lines, log, jobs, spent = import_module(wires), import_module(lines), [], {}, 0.0
    said = lambda *a: log.append(" ".join(map(str, a)))
    with Connection(int(fd)) as build, ProcessPoolExecutor(4, multiprocessing.get_context("fork"), _watch, (os.getpid(),)) as pool:
        while True:
            try:
                state = build.recv()
            except EOFError:
                return                          # the build ended before it had given everything
            if isinstance(state, dict):
                break
            first, start = not jobs, time.monotonic()
            jobs.update({name: pool.submit(lines.find, *how) for name, *how in state})
            if first:
                build.send({name: j.result() for name, j in jobs.items()})
                said(f"the lines of the fixed pictures in {time.monotonic() - start:.1f} s")
        start = time.monotonic()
        found = {name: j.result() for name, j in jobs.items()}
        said(f"the lines of {len(found)} pictures {time.monotonic() - start:.1f} s after everything was there")
        keys = [k for k in state["arm"] if k["paint"]]
        state["arm"] = [k for k in state["arm"] if not k["paint"]] or keys
        answer = wires.solve(state, found, said)
        said(f"the curves after {time.monotonic() - start:.1f} s")
        if keys and answer["wires"]:
            own = [(k, found[k["name"]], answer["wires"]) for k in keys if k["name"] in found]
            put = zip(own, pool.map(wires.onto, *zip(*own)))
            answer["poses"] = {k["name"]: T.tolist() for (k, *_), T in put if T is not None and _near(T, k["T"])}
            said(f"{len(answer['poses'])} of {len(own)} pictures moved onto them after {time.monotonic() - start:.1f} s")
        lines = {n: np.concatenate([np.c_[l["xy"], unit(np.gradient(l["xy"], axis=0))][::4] for l in v]).astype("f4") for n, v in found.items() if v}
        build.send([answer, log, lines])


# --------------------------------------------------------------------------------------------------------- into the scan
def checked(found, V, T, warn):
    """(wires, poses) of the answer without what cannot be; a wire that leaves the scene is cut to its longest stretch inside.
    V: the fixed cameras' surface, T {picture: its place before}."""
    wires, poses, lo, hi = [], {}, V.min(0) - OUTSIDE_M, V.max(0) + OUTSIDE_M
    if found.get("failed"):
        warn(found["failed"])
    for i, w in enumerate(found["wires"]):      # a comparison with NaN is false
        P = np.array(w["P"], float)
        out = np.flatnonzero(np.r_[True, ~((P > lo) & (P < hi)).all(1), True])
        a = np.diff(out).argmax()
        a, b = out[a], out[a + 1] - 1
        if b - a < len(P) and np.isfinite(P).all():
            w = dict(w, **{k: w[k][a:b] for k in ("P", "cls", "sd", "colour") if np.ndim(w.get(k)) and len(w[k]) == len(P)})
            P = P[a:b]
        if (len(P) and np.ptp(P, 0).max() > 0 and ((P > lo) & (P < hi)).all() and 0.0005 <= w["r"] <= 0.015
                and np.isfinite(w["colour"]).all() and np.isin(w["cls"], (0, 1, 2)).all()):
            wires.append(w)
        else:
            warn(f"wire {i} is left out: a number that is none, no length, or outside the scene")
    for name, X in (found.get("poses") or {}).items():
        if _near(X, T[name]):
            poses[name] = np.array(X, float)
        else:
            warn(f"the wires' pose of {name} is left out: too far from the build's")
    return wires, poses


def no_wires(wires, things, pictures):
    """{number of a wire: why it is none}: the edges, creases and prints of the built things [(name, V, F)]. Such a one lies in
    every fixed picture it was found in ({name: view}) within one thing's outline. A cable that lies on a thing goes on past its
    outline; if not, it runs clear of it, with the same surface on both its sides. And where no wire of some length is sure, there
    is none: every table with cables looked at so far has some that are, and a line of a thing nobody built looks like a poor
    one."""
    out, seen = {}, []
    for w in wires:
        X, by = _along(np.array(w["P"], float), 0.004)[0], []
        for name, v in pictures.items():
            q, z = project(v["K"], v["T"], X)
            ok = (z > 0.05) & (q > 1).all(1) & (q[:, 0] < v["w"] - 2) & (q[:, 1] < v["h"] - 2)
            if ok.mean() > 0.3 and name in (w.get("views") or pictures):
                by.append((name, q[ok], two_sides(v["bare"], q[ok], w["r"] * v["K"][0, 0] / z[ok])))
        seen.append(by)
    for what, V, F in things if any(seen) else ():
        box = {n: (q.min(0) - EDGE_PX, q.max(0) + EDGE_PX) for n, v in pictures.items() for q in (project(v["K"], v["T"], V)[0],)}
        left = [k for k, by in enumerate(seen) if by and k not in out and
                all(((q >= box[n][0]) & (q <= box[n][1])).all(1).mean() >= OWN for n, q, _ in by)]
        far = {}                                                            # {picture: px outside its outline, negative inside}
        for name in {n for k in left for n, *_ in seen[k]}:                 # (most things have no line on them, and drawing takes time)
            v = pictures[name]
            m = (raster.render(V, F, v["T"], v["K"], v["w"], v["h"])[0][0] > 0).cpu().numpy().astype(np.uint8)
            far[name] = cv2.distanceTransform(1 - m, cv2.DIST_L2, 5) - cv2.distanceTransform(m, cv2.DIST_L2, 5)
        for k in left:
            d = [at(far[n], q) for n, q, _ in seen[k]]
            if all((x <= EDGE_PX).mean() >= OWN for x in d):
                unlike = np.concatenate([u for *_, u in seen[k]])
                if any(np.median(x) >= -EDGE_PX for x in d) or not len(unlike) or np.mean(unlike > UNLIKE) > 0.5:
                    out[k] = f"an edge or a print of {what}"
    if not any(w.get("sure", True) and _along(np.array(w["P"], float), 1)[2] >= SURE_M for k, w in enumerate(wires) if k not in out):
        out = {k: out.get(k, "a poor one, and no wire here is sure") for k in range(len(wires))}
    return out


def _shows(v, X, r, colour):
    """Per point of the line X whether the picture has the wire's colour there and not beside it (else something hides it)."""
    q, z = project(v["K"], v["T"], X)
    img, side = v["bare"]["img"].astype(float), (r * v["K"][0, 0] / np.maximum(z, 0.05) + 4)[:, None] * normals(q)
    seen = (z > 0.05) & (q > 1).all(1) & (q < [v["w"] - 2, v["h"] - 2]).all(1) & at(v["bare"]["valid"], q).astype(bool)
    like = [((at(img, q) - b) * (colour - b)).sum(1) / np.maximum(((colour - b) ** 2).sum(1), 400) for b in (at(img, q - side), at(img, q + side))]
    return median_filter(np.min(like, 0) > 0.5, 5, mode="nearest") & seen


def kept_out(wires, things, pictures, up, say=lambda *a: None):
    """The wires with what is only guessed of them kept out of the built things [(name, V, F)]. What is measured stays, and so does
    all of a wire with no guess deeper than TOUCH_M in one. Where a fixed picture ({name: view}) shows the wire, it comes towards that
    camera until it is before the thing. Where none does it goes round, not below; where that is far, or bends too tightly, it ends."""
    if not any(any(w["cls"]) for w in wires):
        return wires
    import open3d as o3d
    from .wires import KINK, RIGID, STEP, STUB, tight
    tensor = lambda X, t=np.float32: o3d.core.Tensor(np.asarray(X, t))
    out, solids, box = [], [o3d.t.geometry.RaycastingScene() for _ in things], [(np.min(V, 0), np.max(V, 0)) for _, V, _ in things]
    for solid, (_, V, F) in zip(solids, things):
        solid.add_triangles(tensor(V), tensor(F, np.uint32))
    off = lambda k, X: solids[k].compute_signed_distance(tensor(X), nsamples=3).numpy()         # m from the thing k, negative inside
    length = lambda X: np.r_[0, np.cumsum(np.linalg.norm(np.diff(X, axis=0), axis=1))]

    def deep(k, P, guess):
        near = guess & ((P > box[k][0]) & (P < box[k][1])).all(1)
        near[near] = off(k, P[near]) < -TOUCH_M if near.any() else False
        return near

    def aside(k, P, a, u, r, far):              # P[a] moved along u until r clear of the thing; its neighbours come along, its ends stay
        by, s, all_s = np.arange(0, far := min(far, np.linalg.norm(np.ptp(box[k], axis=0))), 0.0005), length(P)[a], np.r_[-np.inf, length(P), np.inf]
        hit = off(k, P[a, None] + by[:, None] * np.broadcast_to(u, (len(a), 3))[:, None]) < r
        to, end = np.where(hit.any(1), far - by[hit[:, ::-1].argmax(1)], 0), np.minimum(s - all_s[a[0]], all_s[a[-1] + 2] - s)
        slope = max(1, (to / end).max())                                    # at 45 degrees, or steeper from an end that is near
        to = (to - slope * np.maximum(np.abs(s[:, None] - s) - 0.012, 0)).max(1)            # flat for 3 points, so that rounding it off ...
        return P[a] + np.minimum(gaussian_filter1d(to, 2, mode="nearest"), slope * end)[:, None] * u       # ... takes 0.5 mm at most

    for w in wires:
        P, guess, r = np.array(w["P"], float), np.array(w["cls"]) > 0, w["r"]
        inside = [k for k in range(len(things)) if deep(k, P, guess).any()]
        if not inside:
            out.append(w)
            continue
        shown = {n: guess & _shows(pictures[n], P, r, np.array(w["colour"])) for n in w.get("views") or pictures}
        shown[None] = guess & ~np.any(list(shown.values()), 0)              # hidden in all of them
        for k, (n, m), g in itertools.product(inside, shown.items(), runs(guess)):
            for a in (g[i] for i in runs(m[g], 3, int(STUB / STEP) if n else 1)):           # a short gap goes with what is seen beside it
                if deep(k, P[a], guess[a]).any():
                    far, across = ROUND * length(P[a])[-1], np.linalg.svd(P[a] - P[a].mean(0), full_matrices=False)[2][1:]
                    ways = [u for t in np.arange(12) * np.pi / 6 for u in ([np.cos(t), np.sin(t)] @ across,) if u @ up > -0.1]
                    if n:
                        far, ways = np.inf, [unit(np.linalg.inv(pictures[n]["T"])[:3, 3] - P[a])]
                    way = min((aside(k, P, a, u, r, far / 2) for u in ways), key=lambda X: length(X)[-1])
                    P[a] = way if length(way)[-1] < far else P[a]
        moved = (P != w["P"]).any(1)
        cut = np.any([deep(k, P, guess) for k in range(len(things))], 0) | tight(P, 2 * RIGID * r, KINK) & moved
        out += [dict(w, P=P[a].tolist(), **{n: w[n][a[0]:a[-1] + 1] for n in ("cls", "sd", "colour") if np.ndim(w.get(n)) and len(w[n]) == len(P)})
                for a in runs(~cut) if length(P[a])[-1] > STUB or w.get("kept") and not cut.any()]       # an own one has given way to it
        say(f"  wires: number {w.get('id')} kept out of {', '.join(things[k][0] for k in inside)}: {moved.sum()} of its {len(P)} points moved, {cut.sum()} cut")
    return out


def storable(wires, depth, arm, solids):
    """Per wire (n,) bool: what a later scan may take over, so that mistakes don't go on in it. Not what a depth camera ({name: (K, T, depth)})
    looks through, unless measured and of no clear hue (black gives no readings), nor what the arm's pictures (Step.arm, their lines (n, 4): where
    and which way) deny that no solid [(name, V, F)] hides it from. What nothing can judge stays."""
    import open3d as o3d
    if not wires:
        return []
    P, t, r, says = (np.concatenate(x) for x in zip(*[(w["P"], unit(np.gradient(np.array(w["P"], float), axis=0)), [w["r"]] * len(w["P"]),
                     (np.array(w["cls"]) > 0) | (coloured(np.median(np.atleast_2d(w["colour"]), 0)) > 0.12)) for w in wires]))
    around, no, can, line = np.stack(np.mgrid[-3:4, -3:4], -1).reshape(-1, 2), [], np.zeros(len(P), int), np.zeros(len(P), int)
    for K, T, D in depth.values():
        q, z = project(K, T, P)
        d = at(np.pad(D, 1), (q[:, None] + around + 1).reshape(-1, 2)).reshape(len(P), -1)      # 0, no reading, outside the picture
        e = np.where((d > 0) & (z > 0.1)[:, None], d - (z - r)[:, None], np.nan)
        no.append(says & ((e[:, np.abs(around).max(1) < 2] > 0.03).sum(1) > 3) & ~(np.abs(e) < 0.015).any(1))
    scene = o3d.t.geometry.RaycastingScene()
    for _, V, F in solids:
        scene.add_triangles(o3d.core.Tensor(np.asarray(V, np.float32)), o3d.core.Tensor(np.asarray(F, np.uint32)))
    for k in [k for k in arm if len(k.get("lines", ()))][::2]:             # its neighbour shows nearly the same
        (q, z), f, C = project(k["K"], k["T"], P), k["K"][0][0], np.linalg.inv(k["T"])[:3, 3]
        way = (project(k["K"], k["T"], P + 0.001 * t)[0] - q) * z[:, None] / (0.001 * f)        # short where the wire runs at the camera
        ok = (z > 0.05) & (z < 0.9) & (np.abs(q / [k["w"], k["h"]] - 0.5) < 0.49).all(1) & (np.hypot(*way.T) > 0.35) & (at(k["valid"], q) > 0)
        ok[ok] = ~scene.test_occlusions(o3d.core.Tensor(np.c_[0 * P[ok] + C, 0.97 * (P[ok] - C)].astype(np.float32)), tfar=1.0).numpy()
        i = cKDTree(k["lines"][:, :2]).query(q[ok], 8, distance_upper_bound=DENY_PX * f)[1]
        same = np.abs((np.r_[k["lines"], np.zeros((1, 4))][i, 2:] * unit(way[ok])[:, None]).sum(-1)) > 0.85
        can[ok], line[ok] = can[ok] + 1, line[ok] + same.any(1)
    parts = [np.split(m, np.cumsum([len(w["P"]) for w in wires])[:-1]) for m in no + [(can >= FEW) & (line < MOST * can)]]
    return [~np.isin(np.arange(len(w[0])), np.concatenate([a for m in w for a in runs(m, GONE)] + [[]])) for w in zip(*parts)]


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
            self.wires.append(dict(C=C, r=w["r"], length=length, kept=w.get("kept", False), cls=np.array(w["cls"], np.uint8)[at.round().astype(int)],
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
            dict(id=i, length_m=round(w["length"], 3), diameter_mm=round(2000 * w["r"], 1), **dict(taken_over=True) if w["kept"] else {}) for i, w in enumerate(self.wires)])
        V, N, UV, F, c = map(np.concatenate, (Vs, Ns, UVs, Fs, cs))
        return dict(name="wires", label=f"wires ({len(self.wires)})", V=V, N=N, UV=UV, F=F, cls=c, tex=tex, cls_tex=ctex,
                    optional=False, unlit=True, tag="mixed", texel_completed_share=float("nan"), meta=meta)

    def scores(self):
        """The manifest's: how many, and their length in metres by class."""
        by = sum(np.bincount(w["cls"], minlength=3) * w["length"] / len(w["cls"]) for w in self.wires)
        return dict(number=len(self.wires), length_m=dict(zip(("measured", "completed", "assumed"), by.round(3).tolist())),
                    **dict(taken_over_m=float(round(m, 2))) if (m := sum(w["length"] for w in self.wires if w["kept"])) else {})


if __name__ == "__main__":
    main(*sys.argv[1:])
