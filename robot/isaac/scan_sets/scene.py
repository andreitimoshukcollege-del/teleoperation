"""A scene description (json) to bodies at their places: the table, the room, the objects, the robot.

Every name is checked: a field nobody knows is refused, so a typing mistake cannot become a scene. Lengths of things that
stand on the table are in mm, places in metres in the robot's base frame, angles in degrees. To add a kind of thing, add a
recipe to ``shapes.MADE`` (an asset "made/<recipe>") or a reader to ``ASSETS`` ("<library>/<name>").

    {"scene": "pilot-01", "set": "pilot", "seed": 101, "tags": [], "sweep": "real-20261220", "femto_mode": "nfov_unbinned",
     "cameras": {"places": "1220", "move_mm": 0, "turn_deg": 0}, "errors": "1220", "evening": "drawn",
     "table": {"size_m": [x, y, thick], "at": [x, y], "yaw_deg": 0, "top_z": -0.197, "look": LOOK, "round": false},
     "room": {"floor_below_m": 0.962, "floor": LOOK, "things": [THING, ...]},
     "light": {"lamp": [x, y, z], "lamp_share": 0.35, "level": 1.0},
     "objects": [THING, ...]}

THING: {"name", "asset", "size_mm": [x, y, z], "at": [x, y], "yaw_deg", "look": LOOK, "on": "table" | "floor" | an object,
"turned_deg": [about x, about y] (before it is put down on its lowest point), "raise_m", "class", "kind" (of a static
thing)}. A cable is a THING with "asset": "made/cable", "size_mm": [thickness] and, in place of "at", "path_m": [[x, y, z], ...]:
points of its middle line in the base frame, joined by a smooth line. LOOK: {"kind": "print|label|shapes|wood|laminate|tiles|speckle|pages|checks|stripes|newsprint|plain", "colour": [r, g, b],
"gloss", "ir", "transparent", "metallic", "round_mm", "thick_mm", "cap"}.
"evening": see ``evening``; without it the cameras are as fitted. The errors' sizes are drawn with it only where "errors" is "evening".
A thing of a real table (``paint.py``) is {"name", "asset": "real/<table>/<thing>"}, no more: size, place and paint are in its file; the
table itself may be one ("table": {"asset": ...}). "light": {"sheen": [[azimuth, elevation, width, strength], ...]}: see ``light``; {"white": [red, blue]}: the
colour cameras' white balance is this over their usual one ([1, 1] for a copy), not drawn for the recording; {"dim": 1}: how dim the evening was
(0: 18 December, 1: 20 December), which sets the cameras' noise, shutter and lean, for a copy; without it each camera's own gain says it.
{"arm_soft_px": sigma, "arm_grain": 1}: the arm camera out of focus, and with the grain of 3 December (``colour.GRAIN_1203``), for that day's copy.
A description with "of" is another table's after things were moved: see ``moves``.
"""
from __future__ import annotations

import copy
import json
import math
import os
from dataclasses import dataclass, field

import numpy as np

from . import shapes
from .rig import recon_path, rng
from .shapes import Material, Part

TABLE_Z = -0.197
TOP = {"scene", "set", "seed", "tags", "sweep", "femto_mode", "cameras", "errors", "evening", "table", "room", "light", "robot", "objects", "again"}
PLACE = ("at", "yaw_deg", "turned_deg", "on", "raise_m")         # what of a thing says where it lies
FIELDS = {
    "cameras": {"places", "move_mm", "turn_deg"},
    "table": {"size_m", "at", "yaw_deg", "top_z", "look", "round", "asset"},
    "room": {"floor_below_m", "floor", "things"},
    "light": {"lamp", "lamp_share", "level", "exposure_stops", "sheen", "white", "dim", "arm_soft_px", "arm_grain"},
    "robot": {"asset"},
    "thing": {"name", "asset", "size_mm", "at", "yaw_deg", "look", "on", "turned_deg", "raise_m", "class", "kind", "path_m"},
    "look": {"kind", "colour", "gloss", "ir", "transparent", "metallic", "round_mm", "thick_mm", "cap"},
}
STATIC_KINDS = ("wall", "floor", "column", "shelf", "table", "cable", "other")


@dataclass
class Body:
    name: str
    kind: str                           # "object", "static" or "robot"
    parts: list
    T: object                           # (4, 4) T_base_body; None for a robot link
    link: object = None                 # the robot link's name
    info: dict = field(default_factory=dict)

    def points(self):
        """All vertices in the base frame (in the link's own for the robot)."""
        V = np.vstack([p.V for p in self.parts])
        return V if self.T is None else V @ self.T[:3, :3].T + self.T[:3, 3]


def _known(d, what, where, need=()):
    extra, short = set(d) - (TOP if what == "scene" else FIELDS[what]), set(need) - set(d)
    if extra or short:
        raise ValueError(f"{where}: " + ", ".join([f"unknown field {x!r}" for x in sorted(extra)] + [f"{x!r} is missing" for x in sorted(short)]))


def as_text(d):
    """A description as its file: one line a field, one line a thing."""
    one = lambda x: json.dumps(x, ensure_ascii=False)
    lines = lambda ts: "[\n" + ",\n".join("  " + one(t) for t in ts) + "\n ]"
    room = '{' + ", ".join(f"{one(k)}: {lines(v) if k == 'things' else one(v)}" for k, v in d["room"].items()) + "}"
    return "{\n" + ",\n".join(f" {one(k)}: " + (room if k == "room" else lines(v) if k == "objects" else one(v)) for k, v in d.items()) + "\n}\n"


def carriers_first(things):
    """The same things, each after what it stands on, otherwise in their order."""
    out, names = [], {t["name"] for t in things}
    while len(out) < len(things):
        done = {t["name"] for t in out}
        more = [t for t in things if t["name"] not in done and (t.get("on") not in names or t["on"] in done)]
        if not more:
            raise ValueError("things that stand on each other in a ring")
        out += more[:1]
    return out


def moved(doc, folder=None):
    """The full description of a table after the changes of doc (``moves``); its base lies in the same folder or in scenes/. "again" holds the base
    and {name: what happened to it}."""
    if set(doc) != {"scene", "set", "of", "seed", "changes"}:
        raise ValueError(f"{doc.get('scene')}: a moved table has scene, set, of, seed and changes, no more")
    folders = [folder] * bool(folder) + [os.path.join(os.path.dirname(os.path.abspath(__file__)), "scenes")]
    paths = [os.path.join(f, doc["of"] + ".json") for f in folders]
    base = load(next((p for p in paths if os.path.exists(p)), paths[-1]))
    d = copy.deepcopy(base)
    things = {t["name"]: t for t in d["objects"]}
    for c in doc["changes"]:
        n, what = c["name"], c["what"]
        if (what == "new") == (n in things):
            raise ValueError(f"{doc['scene']}: {n} is {'there already' if what == 'new' else 'not there'}")
        if what == "new":
            things[n] = dict(c["thing"])
        elif what == "taken away":
            del things[n]
        else:
            things[n] = {**{k: v for k, v in things[n].items() if k not in PLACE}, **{k: v for k, v in c.items() if k != "what"}}
    d.update(scene=doc["scene"], set=doc["set"], objects=carriers_first(list(things.values())),
             again={"of": f"{base['set']}/{base['scene']}", "base": base, "what": {c["name"]: c["what"] for c in doc["changes"]}})
    return d


def load(path_or_dict):
    """A checked scene description."""
    d = path_or_dict
    if not isinstance(d, dict):
        with open(d, encoding="utf-8") as f:
            d = json.load(f)
    if "of" in d:
        d = moved(d, os.path.dirname(path_or_dict) if isinstance(path_or_dict, (str, os.PathLike)) else None)
    _known(d, "scene", "scene", ("scene", "set", "seed", "table", "room", "objects"))
    for k in ("cameras", "table", "room", "light", "robot"):
        _known(d.get(k, {}), k, k)
    looks = [("table", d["table"].get("look", {})), ("floor", d["room"].get("floor", {}))]
    names = {"table", "floor"}
    for where, things in (("objects", d["objects"]), ("room", d["room"].get("things", []))):
        for t in things:
            line, real = t.get("asset") == "made/cable", t.get("asset", "").startswith("real/")
            _known(t, "thing", f"{where} {t.get('name', '?')}", ("name", "asset") if real else ("name", "asset", "size_mm", "path_m" if line else "at"))
            if real and set(t) - {"name", "asset", "kind", "class"}:
                raise ValueError(f"{t['name']}: a real thing has its size, place and look from its file")
            if line and (where != "room" or t.get("kind") != "cable" or {"at", "yaw_deg", "on", "turned_deg", "raise_m"} & set(t)):
                raise ValueError(f"{t['name']}: a cable is a thing of the room, of kind 'cable', and lies where its path_m says")
            if not line and "path_m" in t:
                raise ValueError(f"{t['name']}: only a cable (made/cable) has a path_m")
            if t["name"] in names:
                raise ValueError(f"two things are called {t['name']!r}")
            if where == "room" and t.get("kind", "other") not in STATIC_KINDS:
                raise ValueError(f"{t['name']}: no kind {t['kind']!r} ({', '.join(STATIC_KINDS)})")
            names.add(t["name"])
            looks.append((t["name"], t.get("look", {})))
    for where, look in looks:
        _known(look, "look", f"look of {where}")
        if look.get("gloss", "satin") not in shapes.GLOSS:
            raise ValueError(f"look of {where}: no gloss {look['gloss']!r} ({', '.join(shapes.GLOSS)})")
    return d


def _made(name, size_mm, look, r):
    if name not in shapes.MADE:
        raise ValueError(f"no recipe {name!r} ({', '.join(sorted(shapes.MADE))})")
    return shapes.MADE[name]([float(x) for x in size_mm], look, r)


ASSETS = {"made": _made}                # library -> fn(name, size_mm, look, rng) -> [Part], foot at z = 0


def _real_file(asset, name):
    folder = os.environ.get("SCAN_REAL") or os.path.join(os.environ.get("SETS", ""), "assets", "real")
    path = os.path.join(folder, *asset.split("/")[1:]) + ".npz"
    if not os.path.exists(path):
        raise ValueError(f"{name}: no {path} (scan_sets/paint.py makes it)")
    return path


def real(asset, name, kind=None, **info):
    """A measured and painted thing of a real table (``paint.save``) as a Body at its own place, from $SCAN_REAL, else
    $SETS/assets/real: pictures of a room, so never in the repository."""
    with np.load(_real_file(asset, name)) as f:
        told, parts = json.loads(str(f["info"])), []
        while f"V{len(parts)}" in f:
            i = len(parts)
            ir, pic = float(f[f"ir{i}"]), f[f"picture{i}"]
            parts.append(Part(f[f"V{i}"], f[f"F{i}"], f[f"UV{i}"].astype(float), Material(f"{name}-{i}", tuple(pic.reshape(-1, 3).mean(0) / 255), pic, gloss="satin",
                                                                                     roughness=0.45, ir=None if np.isnan(ir) else ir,
                                                                                     bright=float(f[f"bright{i}"]) if f"bright{i}" in f else 1.0)))
        return Body(name, kind or ("object" if told["body"] == "object" else "static"), parts, f["T"],
                    info={"class": name, "asset": asset, "far_mm": f["far"].tolist(), **{k: v for k, v in told.items() if k != "body"}, **info})


def turned(yaw_deg, about=(0.0, 0.0)):
    x, y, z = (math.radians(a) for a in (*about, yaw_deg))
    Rx = np.array([[1, 0, 0], [0, math.cos(x), -math.sin(x)], [0, math.sin(x), math.cos(x)]])
    Ry = np.array([[math.cos(y), 0, math.sin(y)], [0, 1, 0], [-math.sin(y), 0, math.cos(y)]])
    Rz = np.array([[math.cos(z), -math.sin(z), 0], [math.sin(z), math.cos(z), 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def build(description, seed=None, pictures=True):
    """The table, the room and the objects. The table comes first; T of the table has its top at z = 0. Without pictures
    it is ten times as quick: for questions about shape alone."""
    shapes.PICTURES = pictures
    try:
        return _build(load(description), seed)
    finally:
        shapes.PICTURES = True


def _build(d, seed):
    seed = d["seed"] if seed is None else seed
    t = d["table"]
    top = float(t.get("top_z", TABLE_Z))
    L, W, H = t.get("size_m", [1.55, 1.0, 0.03])
    plate = shapes.round_slab if t.get("round") else shapes.slab
    parts = plate((L * 1e3, W * 1e3, H * 1e3), t.get("look", {"kind": "wood", "colour": [0.55, 0.4, 0.26]}), rng(seed, "look table"))
    for p in parts:
        p.V = p.V - [0, 0, H]
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = turned(t.get("yaw_deg", 0.0)), [*t.get("at", [-0.04, -0.03]), top]
    corners = np.array([[-L, -W], [L, -W], [L, W], [-L, W]]) / 2
    if t.get("round"):
        a = np.arange(48) * math.pi / 24
        corners = np.stack([np.cos(a), np.sin(a)], 1) * L / 2
    out = [real(t["asset"], "table", "static") if "asset" in t else
           Body("table", "static", parts, T, info={"kind": "table", "outline_m": corners.tolist(), "look": t.get("look", {}).get("kind", "wood")})]
    floor = top - float(d["room"].get("floor_below_m", 0.962))
    parts = shapes.slab((7000, 7000, 50), d["room"].get("floor", {"kind": "tiles", "colour": [0.6, 0.6, 0.58]}), rng(seed, "look floor"))
    T = np.eye(4)
    T[2, 3] = floor - 0.05
    out.append(Body("floor", "static", parts, T, info={"kind": "floor"}))
    high = {"table": top, "floor": floor}
    for kind, things, on0 in (("static", d["room"].get("things", []), "floor"), ("object", d["objects"], "table")):
        for t in things:
            lib, _, name = t["asset"].partition("/")
            if lib == "real":
                out.append(real(t["asset"], t["name"], kind, **{k: t[k] for k in ("class", "kind") if k in t}))
                high[t["name"]] = float(out[-1].points()[:, 2].max())
                continue
            if lib not in ASSETS:
                raise ValueError(f"{t['name']}: no library {lib!r} ({', '.join(ASSETS)})")
            if t["asset"] == "made/cable":
                parts = shapes.cable(t["size_mm"], t.get("look", {}), rng(seed, f"look {t['name']}"), t["path_m"])
                out.append(Body(t["name"], kind, parts, np.eye(4), info={"class": t.get("class", name), "asset": t["asset"], "kind": "cable",
                                                                         "line_m": shapes.along(t["path_m"]), "thick_mm": float(t["size_mm"][0])}))
                continue
            on = t.get("on", on0)
            if on not in high:
                raise ValueError(f"{t['name']} stands on {on!r}, which comes later or is nowhere")
            parts = ASSETS[lib](name, t["size_mm"], t.get("look", {}), rng(seed, f"look {t['name']}"))
            T = np.eye(4)
            T[:3, :3] = turned(t.get("yaw_deg", 0.0), t.get("turned_deg", (0.0, 0.0)))
            b = Body(t["name"], kind, parts, T)
            T[:3, 3] = [*t["at"], high[on] + float(t.get("raise_m", 0.0)) - b.points()[:, 2].min()]
            high[b.name] = float(b.points()[:, 2].max())
            b.info = {"class": t.get("class", name), "asset": t["asset"], "rests_on": on, "size_mm": [float(x) for x in t["size_mm"]],
                      "kind": t.get("kind", "other")}
            out.append(b)
    return out


# --- the robot, exactly as the scan knows it -----------------------------------------------------------------------------

_fk = None


def robot_bodies(rig, asset=None):
    """One body a link: the scan's own robot model with its fitted gripper and the arm camera's box. asset: its faces' measured
    colours ("real/<day>/robot", ``paint.robot``), else the model's."""
    recon_path()
    from teleop_recon.urdf import REPO_URDF, Robot

    c, d = rig["arm_color"], rig["arm_depth"]
    r = Robot(REPO_URDF, X_depth=d.T_parent_cam, T_link_color=c.T_parent_cam, color_K=c.K, color_size=c.size)
    out = []
    for link, meshes in r.meshes.items():
        parts = [Part(np.asarray(V, float), np.asarray(F), None, Material(f"{link}-{i}", tuple(np.asarray(r.colours[link][i], float)), gloss="satin",
                                                                      roughness=0.45)) for i, (V, F) in enumerate(meshes) if len(F)]
        if parts:
            out.append(Body(f"robot-{link}", "robot", parts, None, link))
    if asset:
        with np.load(_real_file(asset, "robot")) as f:
            for p in (p for b in out for p in b.parts):
                name = p.material.name
                if name not in f or len(f[name]) != len(p.F):
                    raise ValueError(f"{asset} is of another robot model: {name}")
                p.UV, p.material.texture = palette(f[name])
    return out


def palette(colours):
    """(UV, picture) for a mesh whose faces have one colour each: a texel a face, looked at in its middle."""
    n = len(colours)
    w = max(int(np.ceil(np.sqrt(n))), 1)
    picture = np.zeros((-(-n // w), w, 3), np.uint8)
    j, i = np.divmod(np.arange(n), w)
    picture[j, i] = colours
    return np.repeat(np.stack([(i + 0.5) / w, 1 - (j + 0.5) / len(picture)], 1)[:, None], 3, 1), picture


def link_poses(q):
    """{link: T_base_link} at TRUE joints."""
    global _fk
    if _fk is None:
        recon_path()
        from teleop_recon.urdf import Robot

        _fk = Robot()
    return _fk.link_transforms(q)
