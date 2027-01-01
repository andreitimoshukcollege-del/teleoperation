"""The live scan's report: one JSON object per line and per pair of Femto pictures (``live.jsonl``), what the simulation on the
headset reads. A line says of every known thing whether it is there, moved, gone, hidden, or that it can't be told; ``check`` is
the format: a line it refuses is never written, and never read.

    pose     p_now = R p_scan + t, base_link, metres; the identity for "there" (only where the scan file has it), None where the state
             doesn't say a place
    errors   one sigma, of the thing's middle (mm) and of its turn (deg)
    other_poses   where nobody can see which end is which: the other poses that fit as well as pose; the errors are those of the right one of all
    new_id, built   of a new thing that got its finished part while the live scan ran: it stands after the scan's own things from then on
    could_be      of a new thing: the known things that are missing and could be this one
    state    of a new thing: "unsure" while it is looked for; not there otherwise. Its points are then those of where it stood
    pose     of a new thing that was moved since it was listed: from where it stood before to where its points are now, with other_poses,
             errors and free_axis as above; not there before
    colours  of a new thing: [red, green, blue] of each of its points, 0 to 255, as the camera's picture has them; not there without a picture
    moving   its place or its pixels still change from one pair to the next
    times    ns on the robot's monotonic clock, the joint states'; picture_age_ms: how old each camera's picture was when the report left, None: no picture
    picture_time_local   picture_time on the monotonic clock of the machine the live scan runs on; the same in a replay
    joints   [[motor id, value], ...] at that moment, as the arm was taken out with: rad, the gripper 0 to 1 (the joint observer port's)
    person   something that is neither the robot nor a thing is over the table
"""
from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass
from typing import List, Optional

import numpy as np

FORMAT, VERSION = "teleop-live-scan", 1
THERE, MOVED, GONE, HIDDEN, UNSURE = STATES = ("there", "moved", "gone", "hidden", "unsure")
MAX_POINTS = 500
THIN_M = 1e-4               # a hull is thicker


class ReportError(ValueError):
    """A line that isn't what the format says."""


@dataclass
class Thing:
    """What a report says of one known thing. place: a ``view.Place`` for "moved"."""
    part: str
    state: str
    seen: float = 0.0
    place: Optional[object] = None
    error_mm: float = 0.0                   # of "there": how far it could be off without the pictures telling
    error_deg: float = 0.0
    moving: bool = False
    new_id: Optional[int] = None
    built: Optional[tuple] = None

    def as_dict(self):
        out = dict(part=self.part, state=self.state, pose=None, other_poses=[], error_mm=None, error_deg=None, free_axis=None,
                   seen=_r(self.seen, 3), moving=bool(self.moving), new_id=self.new_id, built=_file(self.built))
        if self.state == THERE:
            out.update(pose=np.eye(4).tolist(), error_mm=_r(self.error_mm, 2), error_deg=_r(self.error_deg, 2))
        elif self.state == MOVED:
            p = self.place
            out.update(pose=_r(p.T, 7), other_poses=[_r(T, 7) for T in p.others], error_mm=_r(p.error_mm, 2), error_deg=_r(p.error_deg, 2))
            if p.free_axis is not None:
                out["free_axis"] = dict(point=_r(p.free_axis[0], 5), direction=_r(p.free_axis[1], 7))
        return out


def _r(x, n):
    return np.round(np.asarray(x, float), n).tolist()


def _file(built):
    return None if built is None else dict(file=built[0], sha256=built[1])


def scan_sha256(path):
    with open(path, "rb") as f:
        return hashlib.sha256(f.read()).hexdigest()


def new_thing(new_id, points, hull=None, built=None, could_be=(), colours=None, move=None):
    """points (n, 3): thinned to MAX_POINTS, and their colours (n, 3), red first, with them. hull: (vertices, faces), closed and convex; None: of the points themselves.
    built: (file name, sha256). could_be: names of missing things. move: T, others, error_mm, error_deg and
    free_axis (point, direction) or None, of one that was moved: points and hull are where it is now."""
    P = np.asarray(points, float)
    of = np.linspace(0, len(P) - 1, min(len(P), MAX_POINTS)).round().astype(int)
    P = P[of]
    V, F = hull if hull is not None else convex(P)
    colours = {} if colours is None else dict(colours=np.asarray(colours, int)[of].tolist())
    return dict(new_id=int(new_id), points=_r(P, 5), **colours, hull=dict(vertices=_r(V, 5), faces=np.asarray(F, int).tolist()),
                built=_file(built), could_be=list(could_be), **({} if move is None else dict(
                    pose=_r(move["T"], 7), other_poses=[_r(T, 7) for T in move["others"]], error_mm=_r(move["error_mm"], 2), error_deg=_r(move["error_deg"], 2),
                    free_axis=None if move["free_axis"] is None else dict(point=_r(move["free_axis"][0], 5), direction=_r(move["free_axis"][1], 7)))))


PLACED = ("pose", "other_poses", "error_mm", "error_deg", "free_axis")


def unsure(x):
    """A new thing's entry while it is looked for: its shape as it was, and no place."""
    return dict({k: v for k, v in x.items() if k not in PLACED}, state=UNSURE, could_be=[])


def convex(P):
    """(vertices, faces turned outward) of the convex hull of points (n, 3)."""
    from scipy.spatial import ConvexHull
    P = np.round(np.asarray(P, float), 5)               # as the line has them
    h = ConvexHull(P)
    F = h.simplices.copy()
    n = np.cross(P[F[:, 1]] - P[F[:, 0]], P[F[:, 2]] - P[F[:, 0]])
    F[np.einsum("ij,ij->i", n, h.equations[:, :3]) < 0] = F[np.einsum("ij,ij->i", n, h.equations[:, :3]) < 0][:, ::-1]
    used, F = np.unique(F, return_inverse=True)
    return P[used], F.reshape(-1, 3)


def line(sha256, n, pictures, report_time, things: List[Thing], new=(), joints=(), person=False, picture_time_local=None):
    """One report. pictures: {camera: ns, or None without a picture}; at least one has one."""
    ts = [t for t in pictures.values() if t is not None]
    return dict(format=FORMAT, version=VERSION, scan_sha256=sha256, n=int(n), picture_time=int(max(ts)),
                picture_time_local=int(max(ts) if picture_time_local is None else picture_time_local),
                joints=[[int(m), _r(v, 5)] for m, v in joints], person=bool(person),
                picture_age_ms={c: None if t is None else round((int(report_time) - int(t)) / 1e6, 1) for c, t in pictures.items()},
                report_time=int(report_time), things=[t.as_dict() for t in things], new=list(new))


def check(d, parts=None, before=None):
    """d, or ReportError. parts: the names of the scan's things in the file's order; before: the line before this one. A line without
    other_poses, new_id, could_be or colours is one from before there were any; a new thing without state and pose is where it was listed."""
    def need(ok, what):
        if not ok:
            raise ReportError(f"report {d.get('n')}: {what}")

    def numbers(x, shape, what):
        try:
            a = np.asarray(x, float)
        except (TypeError, ValueError):
            a = np.zeros(0)
        need(a.shape == shape and np.isfinite(a).all(), f"{what} is not {shape} finite numbers")
        return a

    def placed(t, p, moved):
        M = numbers(t["pose"], (4, 4), f"{p}: pose")
        for A in [M] + [numbers(x, (4, 4), f"{p}: other_poses") for x in t.get("other_poses", ())]:
            need(np.abs(A[:3, :3] @ A[:3, :3].T - np.eye(3)).max() < 1e-4 and np.linalg.det(A[:3, :3]) > 0
                 and (A[3] == [0, 0, 0, 1]).all(), f"{p}: pose is not a rigid move")
            need(A is M or moved and np.abs(A - M).max() > 1e-6, f"{p}: other_poses of a thing that is there, or its pose twice")
        need(min(numbers([t["error_mm"], t["error_deg"]], (2,), f"{p}: errors")) >= 0, f"{p}: a negative error")
        if t["free_axis"] is not None:
            numbers(t["free_axis"]["point"], (3,), f"{p}: free_axis")
            need(abs(np.linalg.norm(numbers(t["free_axis"]["direction"], (3,), f"{p}: free_axis")) - 1) < 1e-4, f"{p}: free_axis")

    need(d.get("format") == FORMAT and d.get("version") == VERSION, "not a version 1 live scan report")
    need({"scan_sha256", "n", "picture_time", "picture_time_local", "joints", "person", "picture_age_ms", "report_time", "things", "new"}
         <= set(d), "a field is missing")
    need(all(isinstance(d[k], int) for k in ("picture_time", "picture_time_local", "report_time")), "times are whole ns")
    need(d["person"] in (True, False), "person")
    numbers(d["joints"] or np.zeros((0, 2)), (len(d["joints"]), 2), "joints")
    need(len({m for m, _ in d["joints"]}) == len(d["joints"]) and all(isinstance(m, int) for m, _ in d["joints"]), "joints: a motor twice, or no id")
    ages = [a for a in d["picture_age_ms"].values() if a is not None]
    need(ages and min(ages) >= 0 and abs(min(ages) - (d["report_time"] - d["picture_time"]) / 1e6) < 0.1, "ages and times differ")
    if before is not None:
        need(d["n"] == before["n"] + 1, "n doesn't count on")
        need(d["picture_time"] >= before["picture_time"], "an older picture than the report before")
        need(d["scan_sha256"] == before["scan_sha256"], "another scan than the report before")
        need([t["part"] for t in before["things"]] == [t.get("part") for t in d["things"]][:len(before["things"])], "a thing of the report before is missing")
    names = [t.get("part") for t in d["things"]]
    own = len(names) if parts is None else len(parts)
    need(parts is None or names[:own] == list(parts), "not every thing of the scan in the file's order")
    need(len(set(names)) == len(names), "a name twice")
    need(all(t.get("new_id") is not None for t in d["things"][own:]), "a thing that is neither the scan's nor a new one")
    for t in d["things"]:
        p, s = t["part"], t.get("state")
        need(t.get("new_id") is None or {"file", "sha256"} <= set(t["built"] or ()), f"{p}: a new thing without its file")
        need(s in STATES, f"{p}: state {s!r}")
        need(t.get("moving") in (True, False), f"{p}: moving")
        need(0 <= numbers(t["seen"], (), f"{p}: seen") <= 1, f"{p}: seen outside 0 to 1")
        if s not in (THERE, MOVED):
            need(t["pose"] is None and t["error_mm"] is None and t["error_deg"] is None and t["free_axis"] is None and not t.get("other_poses"),
                 f"{p}: {s} with a place")
            continue
        placed(t, p, s == MOVED)
        need(s == MOVED or (np.asarray(t["pose"], float) == np.eye(4)).all(), f"{p}: there, but not where the scan has it")
    ids = [x["new_id"] for x in d["new"]] + [t["new_id"] for t in d["things"] if t.get("new_id") is not None]
    need(len(set(ids)) == len(ids), "a new_id twice")
    known = {t["part"]: t["state"] for t in d["things"]}
    for x in d["new"]:
        w = f"new {x['new_id']}"
        need(all(known.get(n, THERE) not in (THERE, MOVED) for n in x.get("could_be", ())), f"{w}: could_be a thing that isn't missing")
        need(x.get("state", UNSURE) == UNSURE, f"{w}: state {x.get('state')!r}")
        need("state" not in x or not x.get("could_be") and not any(k in x for k in PLACED), f"{w}: unsure with a place, or with a name")
        need("pose" in x or not any(k in x for k in PLACED), f"{w}: errors without a pose")
        if "pose" in x:
            need(set(PLACED) <= set(x), f"{w}: a pose without its errors")
            placed(x, w, True)
        need(0 < len(x["points"]) <= MAX_POINTS, f"{w}: {len(x['points'])} points")
        numbers(x["points"], (len(x["points"]), 3), f"{w}: points")
        if "colours" in x:
            C = numbers(x["colours"], (len(x["points"]), 3), f"{w}: colours")
            need((C == C.round()).all() and C.min() >= 0 and C.max() <= 255, f"{w}: colours are whole numbers from 0 to 255")
        V = numbers(x["hull"]["vertices"], (len(x["hull"]["vertices"]), 3), f"{w}: hull")
        F = np.asarray(x["hull"]["faces"], int)
        E = np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]])
        need({tuple(e) for e in E.tolist()} == {(b, a) for a, b in E.tolist()} and len(np.unique(E, axis=0)) == len(E), f"{w}: hull not closed")
        n = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
        size, side = np.linalg.norm(n, axis=1), np.linalg.norm(V[E[:, 0]] - V[E[:, 1]], axis=1).reshape(3, -1).max(0)
        flat = size > 2e-4 * side                           # a sliver has no normal to speak of
        n, F = n[flat] / size[flat][:, None], F[flat]
        off = V @ n.T - np.einsum("ij,ij->i", n, V[F[:, 0]])
        need(off.max() < 2e-3, f"{w}: hull not convex, or inside out")
        need(np.ptp(off, axis=0).min() > THIN_M, f"{w}: hull flat, nothing to collide with")
        need(x["built"] is None or {"file", "sha256"} <= set(x["built"]), f"{w}: built")
    need(all(math.isfinite(a) for a in ages), "ages")
    return d


class Writer:
    """Lines to a file as they come; each is checked first."""

    def __init__(self, path, sha256, parts):
        self.f, self.sha256, self.parts, self.last = open(path, "w", encoding="utf-8"), sha256, list(parts), None

    def __call__(self, pictures, report_time, things, new=(), joints=(), person=False, picture_time_local=None):
        d = line(self.sha256, 0 if self.last is None else self.last["n"] + 1, pictures, report_time, things, new, joints, person, picture_time_local)
        self.last = check(d, self.parts, self.last)
        self.f.write(json.dumps(d, allow_nan=False, separators=(",", ":")) + "\n")
        self.f.flush()
        return d

    def close(self):
        self.f.close()


def read(path, parts=None):
    """The checked lines of a file."""
    out = []
    with open(path, encoding="utf-8") as f:
        for s in f:
            out.append(check(json.loads(s), parts, out[-1] if out else None))
    return out
