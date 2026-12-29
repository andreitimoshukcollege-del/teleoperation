"""The same table after somebody moved things on it: what changes is drawn from a seed, and written down beside the recording.

    scan_set.py move practice-65 practice-66 --count 2 --seed 2912      # writes scenes/moved-65a.json, -65b, -66a, -66b

A description of it is small: {"scene": "moved-65a", "set": "moved", "of": "practice-65", "seed": 2912, "changes": [CHANGE, ...]}, CHANGE:
{"name", "what", "at", "yaw_deg", ("on", "turned_deg", "raise_m")}: the thing's whole new place; {"name", "what": "taken away"}; {"name", "what":
"new", "thing": THING}. ``scene.load`` makes the full description of it. Room, light, cameras and what the scan is told of them stay the
base's, to the last digit; the noise of the pictures and the Femtos' clocks are new. Only the still is recorded.
"""
from __future__ import annotations

import json
import math
import os
from collections import Counter

import numpy as np

from . import compose, mixed, scene, truth
from .rays import World
from .rig import camera_poses, rng

WHAT = ("slid", "moved", "turned", "end for end", "tipped", "put on", "taken away", "new")      # tipped: "laid down" or "stood up"
SLID_MM, SLID_DEG, MOVED_MM, TURNED_DEG = (10, 60), 5.0, (60, 400), (20, 170)
SEEN = 0.15                                                 # a Femto sees at least so much of a thing at its new place
GAP_M, CLOSE_M = 0.010, 0.002                               # to the next thing, at a new place and after a small move
FOOT_MM, HIGH = 28.0, 4.0                                   # a tipped thing's narrowest foot, and its height in such feet
EDGED = ("box", "book", "bracket", "open_box")              # may rest on another face; all others would roll or have none
MARKED = ("print", "label", "shapes")                       # stripes run round a round thing: turned, it looks the same
ROUND = ("can", "cup", "bowl", "bottle", "ball", "ring", "plate", "vase")


def as_text(doc):
    one = lambda x: json.dumps(x, ensure_ascii=False)
    rows = ",\n".join("  " + one(c) for c in doc["changes"])
    return "{\n" + ",\n".join(f" {one(k)}: " + (f"[\n{rows}\n ]" if k == "changes" else one(v)) for k, v in doc.items()) + "\n}\n"


def _middle(b):
    """The middle of the box round a thing, in the base frame: a point of its own, so it goes where the thing goes."""
    V = np.vstack([p.V for p in b.parts])
    return b.T[:3, :3] @ ((V.min(0) + V.max(0)) / 2) + b.T[:3, 3]


def _shares(bodies, robot, rig, q, seed, names, rays={}):
    """{name: {"left", "right"}}: the share of its surface (its foot left out) that each Femto sees with the arm at joints q."""
    world, link_T, out = World([*bodies, *robot]), scene.link_poses(q), {}
    points = {b.name: truth.surface_points(b, seed) for b in bodies if b.name in names}
    for side in ("left", "right"):
        cam = rig[f"{side}_depth"]
        T = camera_poses(cam, q)[0]
        if side not in rays or rays[side][0] is not cam:
            rays[side] = cam, cam.rays()                    # half a second, and the same for every try
        for n, (P, N, foot) in points.items():
            out.setdefault(n, {})[side] = round(float(truth.sees(world, cam, [(T, link_T)], P[~foot], N[~foot], rays[side][1]).mean()), 4)
    return out


class _Draw:
    """One recording's changes, drawn one after the other on the description ``d`` as it then is."""

    def __init__(self, base, name, seed, rig, robot, q):
        self.d, self.r = scene.load(json.loads(json.dumps(base))), rng(seed, f"moves {name}")
        self.rig, self.robot, self.q, self.done, self.changes, self.last = rig, robot, q, set(), [], None
        self.kinds = {t["name"].rsplit("-", 1)[0] for t in base["objects"]}

    def _things(self):
        """{name: thing} of what may still change: not changed yet, and nothing stands on it."""
        under = {t.get("on") for t in self.d["objects"]}
        free = [t for t in self.d["objects"] if t["name"] not in self.done and t["name"] not in under]
        return [free[i] for i in self.r.permutation(len(free))]

    def _with(self, t):
        rest = [x for x in self.d["objects"] if x["name"] != t["name"]]
        return {**self.d, "objects": scene.carriers_first([*rest, t])}

    def _room(self, t):
        """(for every cell the metres to what the thing must not touch, its own points and its middle as they lie at "at" [0, 0] and no turn)."""
        if self.last and self.last[0] is self.d and self.last[1] == t:
            return self.last[2]
        d = self._with(t)
        bodies = {b.name: b for b in scene.build(d, pictures=False)}
        on, chain = {x["name"]: x.get("on", "table") for x in d["objects"]}, [t["name"]]
        while chain[-1] in on:
            chain.append(on[chain[-1]])
        table, taken = bodies["table"], np.zeros((mixed.CELLS, mixed.CELLS), bool)
        lines = []
        for b in bodies.values():
            if b.info.get("kind") == "cable":
                lines.append((b.info["line_m"][:, :2], b.info["thick_mm"] / 2e3 + 0.003))
            elif b.name not in chain and (b.kind == "object" or b.info.get("rests_on") == "table"):
                taken |= mixed._cells(b.points()[:, :2])
        edge = np.asarray(table.info["outline_m"]) @ table.T[:2, :2].T + table.T[:2, 3]
        room = np.minimum(mixed._far(taken), np.minimum(mixed._far(~mixed._cells(edge)) - 0.008, mixed._far(mixed._cells(mixed.ROBOT)) - 0.03))
        for P, r in lines:
            m = np.zeros_like(taken)
            i, j = np.clip(np.round((P - mixed.CORNER) / mixed.CELL).astype(int), 0, mixed.CELLS - 1).T
            m[i, j] = True
            room = np.minimum(room, mixed._far(m) - r)
        b = bodies[t["name"]]
        back = lambda P: (P - b.T[:3, 3]) @ scene.turned(t.get("yaw_deg", 0.0))
        self.last = self.d, t, (room, back(b.points()), back(_middle(b))[:2])
        return self.last[2]

    def _good(self, t):
        """It stands, the parked arm keeps away from it, and a Femto sees it."""
        bodies = scene.build(self._with(t), pictures=False)
        if compose.check(bodies):
            return False
        if truth.arm_gaps([b for b in bodies if b.name == t["name"]], self.robot, self.q[None])[t["name"]][0] < truth.MIN_GAP_M:
            return False
        return max(_shares(bodies, self.robot, self.rig, self.q, self.d["seed"], {t["name"]})[t["name"]].values()) >= SEEN

    def _try(self, t, place, gap, tries=80, looks=4):
        """The thing at the first of ``place()``'s (where its middle is, yaw) that is free and good, or None."""
        room, P, mid = self._room(t)
        for _ in range(tries):
            at, yaw = place()
            at = at - scene.turned(yaw)[:2, :2] @ mid
            m = mixed._cells(P[:, :2] @ scene.turned(yaw)[:2, :2].T + at)
            if not m.any() or room[m].min() < gap:
                continue
            new = {**t, "at": [round(float(x), 5) for x in at], "yaw_deg": round((float(yaw) + 180) % 360 - 180, 2)}
            if self._good(new):
                return new
            if not (looks := looks - 1):
                return None
        return None

    def _anywhere(self):
        return self.r.uniform(*mixed.REACH), float(round(self.r.uniform(-180, 180)))

    def change(self, what):
        """Do one change of this kind to any thing that allows it; False if none does."""
        r = self.r
        if what == "new":
            kinds = {**mixed.KINDS, **mixed.THIN}
            for k in [str(k) for k in r.permutation(sorted(set(kinds) - self.kinds))][:6]:
                t = mixed._thing(r, f"{k}-1", kinds[k])
                if k in mixed.LIES:
                    t["turned_deg"] = mixed.lying(kinds[k][0], t["size_mm"])
                if new := self._try(t, self._anywhere, GAP_M):
                    return self._keep(new, {"name": new["name"], "what": what, "thing": new})
            return False
        for t in self._things():
            if what == "taken away":
                rest = {**self.d, "objects": [x for x in self.d["objects"] if x is not t]}
                if not compose.check(scene.build(rest, pictures=False)):
                    self.d = rest
                    self.done.add(t["name"])
                    self.changes.append({"name": t["name"], "what": what})
                    return True
            elif new := self._moved(t, what):
                name = what
                if what == "tipped":
                    name = "stood up" if self._high(new) > self._high(t) else "laid down"
                return self._keep(new, {"name": t["name"], "what": name, **{k: new[k] for k in scene.PLACE if k in new}})
        return False

    def _high(self, t):
        return float(np.ptp(self._room(t)[1][:, 2]))

    def _moved(self, t, what):
        r, recipe = self.r, t["asset"].split("/")[1]
        yaw, size = t.get("yaw_deg", 0.0), t["size_mm"]
        at = np.array(t["at"], float) + scene.turned(yaw)[:2, :2] @ self._room(t)[2]          # its middle
        way = lambda lo, hi: (lambda a, s: 1e-3 * s * np.array([math.cos(a), math.sin(a)]))(r.uniform(0, 2 * math.pi), r.uniform(lo, hi))
        flat = {k: v for k, v in t.items() if k not in ("on", "raise_m")}
        if what == "slid":
            return self._try(t, lambda: (at + way(*SLID_MM), yaw + r.uniform(-SLID_DEG, SLID_DEG)), CLOSE_M)
        if what == "moved":
            def far():
                p, a = self._anywhere()
                return (p, a) if MOVED_MM[0] <= 1e3 * math.dist(p, at) <= MOVED_MM[1] else (np.array([9.0, 9.0]), a)       # off the map: no cell
            return self._try(flat, far, GAP_M, 300)
        if what in ("turned", "end for end"):
            plain = t.get("look", {}).get("kind") not in MARKED
            if plain and "turned_deg" not in t and (recipe in ROUND or (recipe in ("box", "open_box") and what == "end for end")):
                return None                                 # nobody could see that it was turned
            by = (lambda: 180.0) if what == "end for end" else lambda: r.uniform(*TURNED_DEG) * r.choice([-1, 1])
            return self._try(t, lambda: (at, yaw + by()), CLOSE_M, 1 if what == "end for end" else 40)
        if what == "tipped":
            if recipe not in EDGED or "turned_deg" in t:
                return None
            for k in r.permutation(2):                      # about x its width stands up, about y its length
                foot, high = (size[0], size[2]) if k == 0 else (size[2], size[1]), size[1 - k]
                if min(foot) < FOOT_MM or high > HIGH * min(foot) or abs(high - size[2]) < 10:
                    continue
                if new := self._try({**t, "turned_deg": [90.0, 0.0] if k == 0 else [0.0, 90.0]}, lambda: (at + way(0, 20), yaw + r.uniform(-20, 20)), CLOSE_M):
                    return new
            return None
        under = {x.get("on") for x in self.d["objects"]}
        if "turned_deg" in t or recipe in ("ball", "mallet", "pouch"):
            return None
        for i in r.permutation(len(self.d["objects"])):     # put on
            c = self.d["objects"][i]
            kind = c["name"].rsplit("-", 1)[0]
            if c is t or c["name"] in under or "turned_deg" in c or kind not in (*mixed.FLAT, "tin", "bar", "sponge") or min(c["size_mm"][:2]) < 0.75 * max(size[:2]):
                continue
            if new := self._try({**flat, "on": c["name"]}, lambda: (np.array(c["at"], float) + r.uniform(-0.008, 0.008, 2), r.uniform(-180, 180)), CLOSE_M, 30):
                return new
        return None

    def _keep(self, t, change):
        self.d = self._with(t)
        self.done.add(t["name"])
        self.changes.append(change)
        return True


def draw(bases, count, seed, setup):
    """Descriptions of ``count`` recordings of each base, every kind of change about equally often. setup(base): (true rig, robot, true joints
    of the still)."""
    used = Counter()
    for base in bases:
        rig, robot, q = setup(base)
        for i in range(count):
            name = f"moved-{base['scene'].rsplit('-', 1)[1]}{chr(97 + i)}"
            D = _Draw(base, name, seed, rig, robot, q)
            many = int(D.r.integers(2, 1 + max(2, min(4, len(base["objects"]) // 2))))
            for what in sorted((str(w) for w in D.r.permutation(WHAT)), key=lambda w: used[w]):
                if len(D.changes) < many and D.change(what):
                    used[what] += 1
            if len(D.changes) < 2:
                raise ValueError(f"{name}: fewer than two changes are possible")
            yield {"scene": name, "set": "moved", "of": base["scene"], "seed": seed, "changes": D.changes}


def before(base, robot, rig, q):
    """({name: T_base_body}, {name: what each Femto saw of it in the still}) of the base table."""
    bodies = scene.build(base, pictures=False)
    T = {b.name: b for b in bodies if b.kind == "object"}
    return T, _shares(bodies, robot, rig, q, base["seed"], T)


def write(folder, again, now, was, seen_before, seen_now):
    """truth/moves.json. now, was: {name: Body}; p_now = R p + t for a thing's points in the true base frame. seen: in the still alone."""
    rows = []
    for n in [*was, *(n for n in now if n not in was)]:
        what = again["what"].get(n, "still")
        T = None if n not in now else now[n].T if n not in was else np.eye(4) if what == "still" else now[n].T @ np.linalg.inv(was[n].T)
        mm = deg = None
        if n in now and n in was:
            mm, deg = round(1e3 * float(np.linalg.norm(_middle(now[n]) - _middle(was[n]))), 2), round(math.degrees(math.acos(np.clip((np.trace(T[:3, :3]) - 1) / 2, -1, 1))), 2)
        rows.append({"name": n, "what": what, "T": None if T is None else T.tolist(), "distance_mm": mm, "turn_deg": deg,
                     "seen_before": seen_before.get(n), "seen_now": {k: seen_now[n][k] for k in ("left", "right")} if n in now else None})
    with open(os.path.join(folder, "moves.json"), "w", encoding="utf-8") as f:
        json.dump({"of": again["of"], "things": rows}, f, indent=1)
