"""A scan of the real table (``.tscan``, docs/recon-scan-format.md) as the JetRover twin's world (docs/adr/0041): what
``--scan`` puts in Isaac's stage beside the arm, in place of a scene file's world (``world.py``).

The scan's file says everything: its manifest's ``physics`` blocks carry the table's slab, the floor's height, each part's
convex pieces, mass, centre of mass and friction. Nothing is computed here; a file without blocks is refused, with the command
that adds them. Cables and other parts without a block are drawn on the headset and are not here.

- **Frame.** The stage is ``base_link``, the scan's own frame. Gravity points along the table plane's normal, downwards, for the
  arm too: in the real room it is the arm's base that leans, not the table.
- **Ids.** A thing's id is its part's place in the file's table, from 0, plus 1. The table and the floor are object 0; a
  contact with a fixed part (the column) carries that part's own id.
- **Poses.** A thing's pose is that of its own frame: its origin the middle of the part's bounding box, its axes base_link's. A
  body may start up to 2 mm from where the scan has it (``start``, so nothing starts inside its neighbour); that constant is taken
  out of every reported pose and put into every placement, so an untouched thing is reported exactly where it was scanned.
- **Homes.** A thing's home is where the real one was last known to be: its place in the scan, and from then on each place that a
  correction put it at (not where a hand or the arm brought it, and not where it only went along with the thing under it).
- **RESET** (PLACE of object 0 with the cause RESET) puts every thing at its home in one physics step, at rest, and forgets the
  contacts. What a correction took away stays away; what it added stays. With the cause RESET one thing goes to its home alone,
  whatever pose the message has. Refused with ARM_TOUCHING while a finger touches a thing, and with OVERLAPS_ARM where the arm stands in a thing's
  place. The arm stays where it is.
- **PLACE of one thing** puts it at rest at exactly the pose asked for (it then falls onto what is under it). Refused where it would
  stand in the arm, another thing, a fixed part, the table or the floor.
- **PLACE from the headset** (a thing moved by hand): x, y and the turn are as asked, the height is worked out here
  (:meth:`ScanModel.set_down`): the lowest from the table upwards where the thing is free, so onto what stands there. Physics has it
  from then on. Refused only by the arm, a pose that is not valid, and where there is no floor.
- **CORRECT** (up to 16 things the live scan found elsewhere, from the bottom up; while the arm drives): all in one physics step, at
  rest, or none of them (:meth:`ScanModel.check_batch`). Each is moved by at most 8 mm along the table's normal until it touches what
  is under it. Refused, with the thing that stopped it: one the arm touches or that moves, a place in the arm, in another thing or
  over nothing, and one it would tip over at. A thing taken away is switched off, never deleted, and reported with FLAG_PARKED; the
  same batch or a later one brings it back. What stood on a corrected thing and is not in the batch falls.

:class:`ScanModel` is the rules, tested without Isaac; :class:`ScanWorld` makes the prims and offers the bridge and
``world_server.WorldServer`` what ``world.IsaacWorld`` offers. A thing the scan never had (ADD_THING, ids 200 to 254)
is added while the simulation runs: PhysX then puts every body back to its authored pose, so all of them are read before and
written back after.
"""

from __future__ import annotations

import hashlib
import math
import os
import struct
import sys
import time
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from typing import Callable, Dict, Iterator, List, Mapping, Optional, Sequence, Set, Tuple

import numpy as np

from . import kinematics, wire
from .world import IsaacWorld, WorldModel, is_valid, prim_name

BLOCKS_VERSION = 1
ADD_BLOCKS = "python -m teleop_recon physics <scan.tscan> -o <new.tscan>"  # run in robot/recon
MAX_TILT_DEG = 5.0
MAX_START_M = 0.002
MAX_PIECES = 32
MAX_THINGS = 32
MAX_THING_PLACE = 199  # ids from 200 on are not a thing's of the scan
ADDED_IDS = range(200, 255)  # the things the scan never had, each id used once
MAX_ALL_THINGS = 64  # the scan's and the added ones together
PAD_FRICTION = (0.6, 0.5)  # static and dynamic, of the gripper's fingers in a scan; the engine's own default is 0.5
GRAVITY = 9.81
FINGERS = ("left_finger", "right_finger")
# Two things this deep in each other overlap: what rests on something reaches a little into it, and the pieces are only as good as the scan.
OVERLAP_M = 0.002
ARM_MARGIN_M = 0.001  # as contacts.TOUCH_SEPARATION_M: nearer than this is a touch
FLOOR_HALF_M = 3.0
SEAT_M = 0.008  # how far along the table's normal a correction may be moved so that it stands: right reports were up to 7.6 mm off in height
CARRIED_M = 0.004  # points of an underside this near above something are carried by it: a reported pose leans by a degree or two
TIP_M = 0.002  # so far outside what carries it may a centre of mass be
# How fast PhysX may push a thing out of another it overlaps. Unlimited, a ring as wide inside as the can it stands round (0.1 mm deep on
# all sides, which nothing can part) was pushed into a spin without end; what overlaps by OVERLAP_M is out in 20 ms at this speed.
PUSH_APART_M_S = 0.1
PREPARE_NS = 2_000_000  # what is made ready for an added thing takes this long of one turn of the 1 kHz loop, or one piece's time
MOVING = (0.02, 0.2)  # m/s and rad/s: faster than this a thing moves
NO_POSE = (0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)


class ScanRefused(ValueError):
    """The scan cannot be a world; the text says why and what to do."""


# --- convex pieces ----------------------------------------------------------------------------------------------------------------


@dataclass
class Piece:
    """A convex body: a box (``box``: centre, axes as rows, half sizes) or the hull of ``points``."""

    points: np.ndarray
    box: Optional[Tuple[np.ndarray, np.ndarray, np.ndarray]] = None
    _faces: Optional[Tuple[np.ndarray, np.ndarray]] = field(default=None, repr=False)

    @staticmethod
    def of_box(center, axes, half) -> "Piece":
        c, a, h = (np.asarray(v, float) for v in (center, axes, half))
        signs = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)], float)
        return Piece(c + (signs * h) @ a, (c, a, h), (a, a))

    def faces(self) -> Tuple[np.ndarray, np.ndarray]:
        """The directions of its faces' normals and of its edges."""
        if self._faces is None:
            from scipy.spatial import ConvexHull

            hull = ConvexHull(self.points)
            s = hull.simplices
            e = self.points[np.concatenate([s[:, [0, 1]], s[:, [1, 2]], s[:, [2, 0]]])]
            e = e[:, 1] - e[:, 0]
            e = e / np.linalg.norm(e, axis=1, keepdims=True)
            e *= np.where(e[:, [2]] + 1e-3 * e[:, [1]] + 1e-6 * e[:, [0]] < 0, -1, 1)
            self._faces = np.unique(hull.equations[:, :3].round(5), axis=0), np.unique(e.round(4), axis=0)
        return self._faces

    def moved(self, R: np.ndarray, t: np.ndarray) -> "Piece":
        normals, edges = self.faces()
        box = None if self.box is None else (R @ self.box[0] + t, self.box[1] @ R.T, self.box[2])
        return Piece(self.points @ R.T + t, box, (normals @ R.T, edges @ R.T))


def _spans(a: Piece, b: Piece) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """The directions that can part two convex pieces, and how far each piece reaches along them (its points on the directions)."""
    (na, ea), (nb, eb) = a.faces(), b.faces()
    d = [na, nb]
    if len(ea) * len(eb) <= 4000:
        c = np.cross(ea[:, None], eb[None]).reshape(-1, 3)
        d.append(c[np.linalg.norm(c, axis=1) > 1e-3])
    d = np.concatenate(d)
    d = d / np.linalg.norm(d, axis=1, keepdims=True)
    return d, a.points @ d.T, b.points @ d.T


def gap(a: Piece, b: Piece) -> float:
    """How far two convex pieces are apart (m), at least; negative: how deep one is in the other, at most (the least shift
    along a face's normal or an edge pair's that parts them)."""
    _, pa, pb = _spans(a, b)
    return float(np.maximum(pb.min(0) - pa.max(0), pa.min(0) - pb.max(0)).max())


def blocked(a: Piece, b: Piece, depths: Sequence[float], along: Sequence[float] = (0.0, 0.0, 1.0)) -> List[Optional[Tuple[float, float]]]:
    """For each of ``depths``: between which two shifts of ``a`` along ``along`` :func:`gap` finds it deeper than that in ``b``; None: at no
    shift."""
    d, pa, pb = _spans(a, b)
    c, low, high = d @ np.asarray(along, float), pb.min(0) - pa.max(0), pb.max(0) - pa.min(0)
    out: List[Optional[Tuple[float, float]]] = []
    for depth in depths:
        # Deeper than that at shift s when low + depth < s * c < high - depth in every direction.
        lo, hi = low + depth, high - depth
        level = np.abs(c) < 1e-9
        if np.any(lo >= hi) or np.any(level & ((lo >= 0) | (hi <= 0))) or level.all():
            out.append(None)
            continue
        ends = np.sort(np.stack([lo[~level] / c[~level], hi[~level] / c[~level]]), axis=0)
        first, last = float(ends[0].max()), float(ends[1].min())
        out.append((first, last) if first < last else None)
    return out


def blocked_over(a: Piece, b: Piece, depth: float, along: np.ndarray) -> Optional[List[Tuple[float, float]]]:
    """:func:`blocked` for ``depth`` and 0 where ``a`` is over the middle of a box ``b`` and it can be read off the box's top: a fifth of the
    time, and most pieces are over a table or a book. None where it cannot. The lower ends are not exact."""
    if b.box is None:
        return None
    c, axes, half = b.box
    lean = axes @ along
    k = int(np.argmax(np.abs(lean)))
    if abs(lean[k]) < 0.9:
        return None
    q = (a.points - c) @ axes.T
    side = [j for j in range(3) if j != k]
    if half[k] < 2 * depth or np.any(np.abs(q[:, side]).max(0) > half[side] - 4 * depth):
        return None  # out over its edge a shorter way out leads sideways
    up = q[:, k] * np.sign(lean[k])
    lean_k = float(abs(lean[k]))
    first, last = float(-half[k] - up.max()) / lean_k, float(half[k] - up.min()) / lean_k
    return [(first, last - depth / lean_k), (first, last)]


def nearer(a: Sequence[Piece], b: Sequence[Piece], margin: float) -> bool:
    """Whether any piece of ``a`` is nearer than ``margin`` to any of ``b`` (negative: deeper than that in it)."""
    if not a or not b:
        return False
    reach = max(margin, 0.0)
    lo_b, hi_b = np.array([q.points.min(0) for q in b]) - reach, np.array([q.points.max(0) for q in b]) + reach
    for p in a:
        for k in np.nonzero(np.all((p.points.min(0) <= hi_b) & (p.points.max(0) >= lo_b), axis=1))[0]:
            if gap(p, b[k]) < margin:
                return True
    return False


def _part_of(points: np.ndarray, along: np.ndarray, level: float, below: bool) -> np.ndarray:
    """Points whose hull is the part of the convex body of ``points`` below (or above) ``level`` along ``along``."""
    h = (points @ along - level) * (1 if below else -1)
    inside, outside = np.nonzero(h <= 0)[0], np.nonzero(h > 0)[0]
    if not len(inside) or not len(outside):
        return points[inside]
    i, o = np.repeat(inside, len(outside)), np.tile(outside, len(inside))
    t = (h[i] / (h[i] - h[o]))[:, None]
    return np.concatenate([points[inside], points[i] + t * (points[o] - points[i])])


def _outline(points: np.ndarray) -> np.ndarray:
    """The convex outline of 2D points, counter-clockwise; empty when they have no area."""
    if len(points) > 24:
        from scipy.spatial import ConvexHull, QhullError

        try:
            return points[ConvexHull(points).vertices]
        except QhullError:
            return np.empty((0, 2))  # a line
    p = points[np.lexsort((points[:, 1], points[:, 0]))]

    def half(ps) -> list:
        out: list = []
        for x, y in ps:
            while len(out) > 1 and (out[-1][0] - out[-2][0]) * (y - out[-2][1]) - (out[-1][1] - out[-2][1]) * (x - out[-2][0]) <= 1e-12:
                out.pop()
            out.append((x, y))
        return out[:-1]

    q = p.tolist()
    ring = half(q) + half(q[::-1])
    return np.array(ring) if len(ring) > 2 else np.empty((0, 2))


def _common(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """The corners of what two convex outlines have in common."""
    def cutting(ring, by):
        """The edges (start, direction) of ``by`` that some of ``ring`` is outside of: the others cut nothing."""
        e = np.concatenate([by[1:], by[:1]]) - by
        side = e[:, :1] * (ring[None, :, 1] - by[:, 1:]) - e[:, 1:] * (ring[None, :, 0] - by[:, :1])
        k = side.min(1) < 0
        return list(zip(by[k], e[k]))

    ab, ba = cutting(a, b), cutting(b, a)
    ring, edges = (a, ab) if len(ab) <= len(ba) else (b, ba)
    for p, e in edges:
        side = e[0] * (ring[:, 1] - p[1]) - e[1] * (ring[:, 0] - p[0])
        if np.all(side >= 0):
            continue
        if np.all(side < 0):
            return np.empty((0, 2))
        after, ahead = np.roll(side, -1), np.roll(ring, -1, axis=0)
        cut = side * after < 0
        t = np.where(cut, side / np.where(cut, side - after, 1.0), 0.0)[:, None]
        both = np.stack([ring, ring + t * (ahead - ring)], axis=1).reshape(-1, 2)  # each corner, then where its edge is cut
        ring = both[np.stack([side >= 0, cut], axis=1).ravel()]
    return ring


def carried(a: Piece, b: Piece, along: np.ndarray, axes: np.ndarray) -> np.ndarray:
    """Where ``b`` carries ``a``: corners, on the two ``axes`` across ``along``, of the part of ``a``'s underside no more than CARRIED_M
    above ``b``'s top. Both tops and undersides are taken as level, so a steep one counts a little too far."""
    under = _part_of(a.points, along, float((b.points @ along).max()) + CARRIED_M, True)
    if len(under) and b.box is not None:
        lean = b.box[1] @ along
        k = int(np.argmax(np.abs(lean)))
        side = [j for j in range(3) if j != k]
        # Level and over its middle: all of the underside is over the box's top, without working out what the two have in common.
        if abs(lean[k]) > 0.9999 and np.all(np.abs((under - b.box[0]) @ b.box[1][side].T).max(0) < b.box[2][side] - CARRIED_M):
            return under @ axes.T
    top = _part_of(b.points, along, float((a.points @ along).min()) - CARRIED_M, False)
    if not len(under) or not len(top):
        return np.empty((0, 2))
    u, t = _outline(under @ axes.T), _outline(top @ axes.T)
    return _common(u, t) if len(u) and len(t) else np.empty((0, 2))


def outside(point: np.ndarray, points: np.ndarray) -> float:
    """How far a 2D point is outside the outline of ``points`` (m); 0 inside, infinite without an outline."""
    ring = _outline(points) if len(points) > 2 else np.empty((0, 2))
    if not len(ring):
        return math.inf
    e = np.roll(ring, -1, axis=0) - ring
    r = point - ring
    if np.all(e[:, 0] * r[:, 1] - e[:, 1] * r[:, 0] >= 0):
        return 0.0
    t = np.clip((r * e).sum(1) / (e * e).sum(1), 0, 1)
    return float(np.linalg.norm(r - t[:, None] * e, axis=1).min())


def rotation(q: Sequence[float]) -> np.ndarray:
    w, x, y, z = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def quaternion(R: np.ndarray) -> Tuple[float, float, float, float]:
    """w, x, y, z of a rotation matrix."""
    K = np.array([[R[0, 0] - R[1, 1] - R[2, 2], 0, 0, 0], [R[0, 1] + R[1, 0], R[1, 1] - R[0, 0] - R[2, 2], 0, 0],
                  [R[0, 2] + R[2, 0], R[1, 2] + R[2, 1], R[2, 2] - R[0, 0] - R[1, 1], 0],
                  [R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1], np.trace(R)]]) / 3
    v = np.linalg.eigh(K)[1][:, -1]
    v = v if v[3] >= 0 else -v
    return float(v[3]), float(v[0]), float(v[1]), float(v[2])


# --- the file ---------------------------------------------------------------------------------------------------------------------


@dataclass
class ScanPart:
    """A solid part: a thing (``movable``) or a fixed one. ``pieces`` in its own frame, ``middle`` that frame's origin."""

    id: int
    name: str
    movable: bool
    middle: Tuple[float, float, float]
    pieces: List[Piece]
    friction: Tuple[float, float]
    start: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    mass: float = 0.0
    com: Tuple[float, float, float] = (0.0, 0.0, 0.0)


@dataclass
class TableScan:
    """What the world needs of a scan file."""

    name: str
    sha256: bytes
    normal: np.ndarray
    d: float
    floor_height: float
    friction: Tuple[float, float, float]  # static, dynamic, restitution
    slab: List[Piece]
    things: List[ScanPart]
    fixed: List[ScanPart]
    joints: Dict[int, float]  # motor id -> rad where the arm stood (its kinematics' angle; the gripper 0 open to 1 closed)

    @property
    def ids(self) -> List[int]:
        return [t.id for t in self.things]

    def floor(self) -> Piece:
        """A slab whose top is the floor."""
        n = self.normal
        x = np.cross([0.0, 1.0, 0.0], n)
        x /= np.linalg.norm(x)
        return Piece.of_box(n * (-self.d - self.floor_height - 0.1), [x, np.cross(n, x), n], [FLOOR_HALF_M, FLOOR_HALF_M, 0.1])


def _scan_file():
    """The scan's reader, ``robot/recon/teleop_recon/scan_file.py`` (standard library only) of this same checkout."""
    recon = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "recon"))
    if recon not in sys.path:
        sys.path.append(recon)
    from teleop_recon import scan_file

    return scan_file


def _numbers(value, n: int, what: str) -> np.ndarray:
    try:
        v = np.asarray(value, float)
    except (TypeError, ValueError):
        v = np.empty(0)
    if v.shape != (n,) or not np.all(np.isfinite(v)):
        raise ScanRefused(f"{what} is not {n} numbers; write the blocks again: {ADD_BLOCKS}")
    return v


def _piece(p: Mapping, what: str) -> Piece:
    again = f"write the blocks again: {ADD_BLOCKS}"
    if "box" in p:
        b = p["box"]
        c, h = _numbers(b.get("center"), 3, f"{what}: the box's centre"), _numbers(b.get("half"), 3, f"{what}: the box's half size")
        axes = b.get("axes")
        if not isinstance(axes, (list, tuple)) or len(axes) != 3:
            raise ScanRefused(f"{what}: the box has no three axes; {again}")
        a = np.array([_numbers(r, 3, f"{what}: a box axis") for r in axes])
        if h.min() <= 1e-5:
            raise ScanRefused(f"{what} has no volume; {again}")
        if np.abs(a @ a.T - np.eye(3)).max() > 1e-3 or np.linalg.det(a) < 0:
            raise ScanRefused(f"{what}: the box's axes are not a right-handed frame; {again}")
        return Piece.of_box(c, a, h)
    hull = p.get("hull")
    if not isinstance(hull, list) or not 4 <= len(hull) <= 64:
        raise ScanRefused(f"{what} is neither a box nor a hull of 4 to 64 points; {again}")
    q = np.array([_numbers(r, 3, f"{what}: a point") for r in hull])
    if np.linalg.svd(q - q.mean(0), compute_uv=False)[-1] / math.sqrt(len(q)) < 1e-5:
        raise ScanRefused(f"{what} has no volume; {again}")
    return Piece(q)


def _pieces(value, what: str) -> List[Piece]:
    if not isinstance(value, list) or not value:
        raise ScanRefused(f"{what} has no collision pieces; write the blocks again: {ADD_BLOCKS}")
    if len(value) > MAX_PIECES:
        raise ScanRefused(f"{what} has {len(value)} collision pieces, more than {MAX_PIECES}; write the blocks again: {ADD_BLOCKS}")
    return [_piece(p, f"{what}, piece {k}") for k, p in enumerate(value)]


def _part(object_id: int, name: str, part, block: Mapping, friction: Tuple[float, ...], what: str) -> ScanPart:
    """A solid part as its ``physics`` block has it; ``friction``: where the block has none of its own."""
    fr = block.get("friction")
    fr = tuple(_numbers([fr.get("static"), fr.get("dynamic")], 2, f"{what}: the friction")) if fr else friction[:2]
    p = ScanPart(object_id, name, bool(block.get("movable")), tuple((a + b) / 2 for a, b in zip(part.bbox_min, part.bbox_max)),
                 _pieces(block.get("pieces"), what), fr)
    if p.movable:
        mass = block.get("mass_kg")
        if not isinstance(mass, (int, float)) or not math.isfinite(mass) or mass <= 0:
            raise ScanRefused(f"{what} has no mass; write the blocks again: {ADD_BLOCKS}")
        p.mass = float(mass)
        p.com = tuple(_numbers(block.get("com"), 3, f"{what}: the centre of mass"))
        p.start = tuple(_numbers(block.get("start", [0, 0, 0]), 3, f"{what}: the start offset"))
        if math.dist(p.start, (0, 0, 0)) > MAX_START_M + 1e-5:  # the file's numbers are rounded to 0.01 mm
            raise ScanRefused(f"{what} starts {math.dist(p.start, (0, 0, 0)) * 1000:.1f} mm from where it was scanned, more than "
                              f"{MAX_START_M * 1000:g} mm; write the blocks again: {ADD_BLOCKS}")
    return p


def load_added(path: str, sha256: bytes, object_id: int, scan: TableScan) -> ScanPart:
    """A thing the scan never had, from a file of its own: one movable part with its block. Its friction, where the block says nothing,
    is the file's, or the scan's."""
    with open(path, "rb") as f:
        data = f.read()
    if hashlib.sha256(data).digest() != sha256:
        raise ScanRefused(f"{path} is not the file that was announced: its sha256 differs")
    file = _scan_file().read_scan(data)
    whole = file.manifest.get("physics")
    if not isinstance(whole, dict) or whole.get("version") != BLOCKS_VERSION:
        raise ScanRefused(f"{path} has no physics blocks of version {BLOCKS_VERSION}")
    if file.frame != "base_link" or len(file.parts) != 1:
        raise ScanRefused(f"{path} is in the frame {file.frame!r} with {len(file.parts)} parts, not one part in base_link")
    part = file.parts[0]
    block = ((file.manifest.get("part_meta") or {}).get(part.name) or {}).get("physics")
    if not isinstance(block, dict) or not block.get("movable"):
        raise ScanRefused(f"{path}: {part.name} has no block of a movable thing")
    f = whole.get("friction") or {}
    friction = tuple(_numbers([f.get("static"), f.get("dynamic")], 2, "the friction")) if f else scan.friction[:2]
    return _part(object_id, part.name, part, block, friction, f"{path}: {part.name}")


def load(path: str) -> TableScan:
    """Reads and checks a scan as a world. Raises :class:`ScanRefused` (or the reader's ``ScanFormatError``)."""
    with open(path, "rb") as f:
        data = f.read()
    scan = _scan_file().read_scan(data)
    m = scan.manifest
    whole = m.get("physics")
    if not isinstance(whole, dict):
        raise ScanRefused(f"{path} has no physics blocks, so nothing in it is solid; add them with: {ADD_BLOCKS}")
    if whole.get("version") != BLOCKS_VERSION:
        raise ScanRefused(f"{path}: physics blocks version {whole.get('version')!r}, this bridge reads {BLOCKS_VERSION}; "
                          f"use the bridge and the tool of one commit, or write the blocks again: {ADD_BLOCKS}")
    if scan.frame != "base_link":
        raise ScanRefused(f"{path} is in the frame {scan.frame!r}, not base_link; build the scan again")
    table = whole.get("table") or {}
    n = _numbers(table.get("normal"), 3, "the table's normal")
    length = float(np.linalg.norm(n))
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, n[2] / length)))) if length > 0 else 180.0
    if abs(length - 1.0) > 1e-3 or tilt > MAX_TILT_DEG:
        raise ScanRefused(f"{path}: the table's plane is wrong: its normal is {tilt:.1f} degrees off base_link's z (at most "
                          f"{MAX_TILT_DEG:g}); build the scan again")
    f = whole.get("friction") or {}
    friction = tuple(_numbers([f.get("static"), f.get("dynamic"), f.get("restitution", 0.0)], 3, "the friction"))
    places = {p.name: k for k, p in enumerate(scan.parts)}
    things, fixed = [], []
    for name, meta in (m.get("part_meta") or {}).items():
        block = meta.get("physics") if isinstance(meta, dict) else None
        if block is None:
            continue
        if name not in places:
            raise ScanRefused(f"{path}: physics block of {name!r}, which is no part of the file; write the blocks again: {ADD_BLOCKS}")
        k, movable = places[name], bool(block.get("movable"))
        part = scan.parts[k]
        what = f"{path}: {name}"
        if movable and k >= MAX_THING_PLACE:
            raise ScanRefused(f"{what} is part {k} of the file; a movable thing must be among the first {MAX_THING_PLACE}: build the scan "
                              f"again with its things first")
        if k + 1 > 255:
            raise ScanRefused(f"{what} is part {k} of the file; a solid part must be among the first 255: build the scan again")
        p = _part(k + 1, name, part, block, friction, what)
        (things if movable else fixed).append(p)
    if len(things) > MAX_THINGS:
        raise ScanRefused(f"{path} has {len(things)} movable things, more than {MAX_THINGS}; build the scan with fewer")
    height = (whole.get("floor") or {}).get("height", 0.75)
    joints = {}
    points = m.get("check_points") or []
    if points:
        offsets = {j.motor_id: math.radians(j.offset_deg) for j in scan.joints}
        # docs/recon-scan-format.md: the kinematics' angle is the reading plus the calibration's offset.
        joints = {int(i): float(v) + offsets.get(int(i), 0.0) for i, v in (points[0].get("joints_rad") or {}).items()}
    return TableScan(name=scan.scan_id or os.path.splitext(os.path.basename(path))[0], sha256=hashlib.sha256(data).digest(), normal=n / length,
                     d=float(_numbers([table.get("d")], 1, "the table's d")[0]), floor_height=float(_numbers([height], 1, "the floor's height")[0]),
                     friction=friction, slab=_pieces(table.get("pieces"), f"{path}: the table"),
                     things=sorted(things, key=lambda t: t.id), fixed=sorted(fixed, key=lambda t: t.id), joints=joints)


def start_pulses(scan: TableScan, model, home: Mapping[int, float]) -> Dict[int, float]:
    """The servo pulses the arm starts at: where it stood when the picture was taken; ``home`` for a motor the scan does not have."""
    out = dict(home)
    for mid, value in scan.joints.items():
        m = model.motors.get(mid)
        if m is None or not math.isfinite(value):
            continue
        if m.is_gripper:  # RobotHost's own fraction: 0 open, 1 closed
            out[mid] = m.open_pulse + min(max(value, 0.0), 1.0) * (m.closed_pulse - m.open_pulse)
        else:
            out[mid] = model.pulse(mid, value)
    return out


# --- the arm's shape ----------------------------------------------------------------------------------------------------------------


class ArmShape:
    """The arm's collision boxes, from its URDF, wherever its joints are."""

    def __init__(self, urdf: str):
        self.joints = kinematics.read_urdf(urdf)
        self.links: List[Tuple[str, List[Piece]]] = []
        for link in ET.parse(urdf).getroot().findall("link"):
            boxes = []
            for c in link.findall("collision"):
                box, o = c.find("geometry/box"), c.find("origin")
                if box is None:
                    raise ValueError(f"{urdf}: the collision shape of {link.get('name')} is not a box")
                xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
                rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
                boxes.append(Piece.of_box(xyz, rotation(kinematics.q_rpy(*rpy)).T, [float(v) / 2 for v in box.get("size").split()]))
            if boxes:
                self.links.append((link.get("name"), boxes))

    def at(self, values: Mapping[str, float]) -> Dict[str, List[Piece]]:
        """Each link's boxes in base_link, for joint ``values`` (URDF joint name -> rad or m)."""
        out = {}
        for name, boxes in self.links:
            p, q = kinematics.link_pose(self.joints, values, name)
            R = rotation(q)
            out[name] = [b.moved(R, np.asarray(p)) for b in boxes]
        return out


# --- the rules ------------------------------------------------------------------------------------------------------------------------


class ScanModel:
    """Where every thing is, in its own frame, and what a placement may do."""

    def __init__(self, scan: TableScan):
        self.scan = scan
        self.home: List[Tuple[float, ...]] = [(*t.middle, 1.0, 0.0, 0.0, 0.0) for t in scan.things]
        self.poses = list(self.home)
        self.revision = self.snapshot = self.sizes_revision = 0
        self.still = [q.moved(np.eye(3), np.asarray(p.middle)) for p in scan.fixed for q in p.pieces] if scan.fixed else []
        self.ground = [*scan.slab, scan.floor()]
        self._shapes: Dict[int, Tuple[Tuple[float, ...], List[Piece]]] = {}
        self.away: Set[int] = set()  # the indices of the things taken away
        self.added: Dict[int, int] = {}  # the indices of the things the scan never had -> the revision of their shape
        x = np.cross([0.0, 1.0, 0.0], scan.normal)
        x /= np.linalg.norm(x)
        self.across = np.array([x, np.cross(scan.normal, x)])

    world_messages = WorldModel.world_messages

    def objects(self) -> List[wire.ObjectPose]:
        return [wire.ObjectPose(t.id, wire.FLAG_PARKED if i in self.away else 0, p) for i, (t, p) in enumerate(zip(self.scan.things, self.poses))]

    def others(self, but: Sequence[int]) -> List[Piece]:
        """The pieces of everything on the table where it is now, without the things ``but``, and of everything that never moves."""
        return [q for k, p in enumerate(self.poses) if k not in but and k not in self.away for q in self.shape(k, p)] + self.still + self.ground

    def sizes_message(self, sequence: int) -> bytes:
        return wire.encode_sizes(sequence, self.sizes_revision, [(t.id, 1.0) for t in self.scan.things])

    def body_pose(self, index: int, pose: Sequence[float]) -> Tuple[float, ...]:
        """Where thing ``index``'s body stands when the thing is at ``pose``: ``start`` put in."""
        s = self.scan.things[index].start
        return (pose[0] + s[0], pose[1] + s[1], pose[2] + s[2], *pose[3:7])

    def pose_of(self, index: int, body: Sequence[float]) -> Tuple[float, ...]:
        """The thing's pose for its body's: ``start`` taken out."""
        s = self.scan.things[index].start
        return (body[0] - s[0], body[1] - s[1], body[2] - s[2], *body[3:7])

    def shape(self, index: int, pose: Sequence[float]) -> List[Piece]:
        """Thing ``index``'s pieces in base_link with the thing at ``pose``."""
        pose = tuple(pose)
        if self._shapes.get(index, (None,))[0] != pose:  # what lies still is asked for again and again
            b = self.body_pose(index, pose)
            R = rotation(b[3:])
            self._shapes[index] = pose, [p.moved(R, np.asarray(b[:3])) for p in self.scan.things[index].pieces]
        return self._shapes[index][1]

    def set_down(self, index: int, pose: Sequence[float]) -> Tuple[float, ...]:
        """``pose`` at the lowest height, from the table's level upwards, where thing ``index`` is no more than OVERLAP_M in anything
        but the arm. What it then stands on, it touches: the 2 mm are for what it grazes at its sides."""
        mine = self.shape(index, pose)
        n = self.scan.normal
        s = -(min(float((p.points @ n).min()) for p in mine) + self.scan.d) / float(n[2])
        others = self.others([index])
        lo, hi = (np.array([f(q.points) for q in others]) for f in (lambda v: v.min(0), lambda v: v.max(0)))
        pairs = []  # (from which shift, to which their boxes meet, the thing's piece, the other's)
        for p in mine:
            a, b = p.points.min(0), p.points.max(0)
            pairs += [(lo[k, 2] - b[2], hi[k, 2] - a[2], p, others[k]) for k in np.nonzero(np.all((a[:2] <= hi[:, :2]) & (b[:2] >= lo[:, :2]), axis=1))[0]]
        pairs.sort(key=lambda pair: -pair[1])  # the highest first: what decides is found early, and the rest never looked at
        spans: Dict[int, List[Optional[Tuple[float, float]]]] = {}

        def above(s: float) -> Optional[float]:
            """The next shift worth trying when the thing is in something at ``s``; None when it is free there."""
            for k, (first, last, p, other) in enumerate(pairs):
                if first < s < last:
                    if k not in spans:
                        spans[k] = blocked(p, other, (OVERLAP_M, 0.0))
                    deep = spans[k][0]
                    if deep is not None and deep[0] < s < deep[1]:
                        return deep[1]
            return None

        while (higher := above(s)) is not None:
            s = higher
        up = max((v[1][1] for v in spans.values() if v[0] is not None and s < v[1][1] <= s + 1.5 * OVERLAP_M), default=s)
        if above(up) is None:
            s = up
        return (pose[0], pose[1], pose[2] + s, *pose[3:7])

    def seat(self, mine: Sequence[Piece], others: Sequence[Piece]) -> Tuple[int, float, np.ndarray]:
        """(outcome, shift, corners): how far along the table's normal a thing of pieces ``mine`` is moved so that it touches what is under it
        and is no more than OVERLAP_M in anything, at most SEAT_M, and where it is carried then."""
        n = self.scan.normal
        lo, hi = np.array([q.points.min(0) for q in others]), np.array([q.points.max(0) for q in others])
        reach = (SEAT_M + CARRIED_M) * np.abs(n) + 1e-4  # it is only moved along the normal
        pairs = []  # (the thing's piece, the other's, the shifts at which it is too deep in it, those at which it is in it at all)
        for p in mine:
            for k in np.nonzero(np.all((p.points.min(0) - reach <= hi) & (p.points.max(0) + reach >= lo), axis=1))[0]:
                deep, any_ = blocked_over(p, others[k], OVERLAP_M, n) or blocked(p, others[k], (OVERLAP_M, 0.0), n)
                if deep is not None:  # else it only grazes it, at whatever height
                    pairs.append((p, others[k], deep, any_))
        s = -SEAT_M
        while (higher := max((deep[1] for _, _, deep, _ in pairs if deep[0] < s < deep[1]), default=None)) is not None:
            s = higher
        if s > SEAT_M:
            return wire.OVERLAPS_OBJECT, 0.0, np.empty((0, 2))
        rests = [a[1] for _, _, _, a in pairs if s - 1e-6 <= a[1] <= s + 1.5 * OVERLAP_M]
        if not rests:
            return wire.NOTHING_UNDER, 0.0, np.empty((0, 2))
        up = min(max(rests), SEAT_M)
        if not any(deep[0] < up < deep[1] for _, _, deep, _ in pairs):
            s = max(s, up)
        corners = [carried(p.moved(np.eye(3), s * n), q, n, self.across) for p, q, _, a in pairs if s - CARRIED_M <= a[1] <= s + 1.5 * OVERLAP_M]
        corners = [c for c in corners if len(c)]
        return (wire.APPLIED, s, np.concatenate(corners)) if corners else (wire.NOTHING_UNDER, 0.0, np.empty((0, 2)))

    def check_batch(self, entries: Sequence[Tuple[int, int, Sequence[float]]], arm: Callable[[], Dict[str, List[Piece]]],
                    touching: Set[Tuple[str, int]], moving: Set[int]) -> Tuple[int, int, List[Tuple[int, int, Tuple[float, ...]]]]:
        """(outcome, the object id that stopped it or 0, [(cause, the thing's index, the pose it gets), ...]) for a batch of (cause, object id,
        pose), from the bottom up. Changes nothing. Each thing is checked against those before it at their new places and against the
        things outside the batch where they are; one that comes later is checked against it in its turn. ``moving``: the indices of the
        things that move now; ``arm`` and ``touching`` as in :meth:`check`."""
        ids = self.scan.ids
        out: List[Tuple[int, int, Tuple[float, ...]]] = []
        seen: Set[int] = set()
        for cause, object_id, pose in entries:
            if object_id not in ids:
                return (wire.NOT_MOVABLE if any(p.id == object_id for p in self.scan.fixed) else wire.UNKNOWN_OBJECT), object_id, []
            i = ids.index(object_id)
            if i in seen or (cause != wire.CAUSE_TAKE_AWAY and not is_valid(pose)):
                return wire.INVALID_POSE, object_id, []
            seen.add(i)
            if cause in (wire.CAUSE_CORRECTION, wire.CAUSE_KEPT_ALONG) and i in self.away:
                return wire.NOT_MOVABLE, object_id, []  # it is brought back first
            if i not in self.away:
                if any(o == object_id for _, o in touching):
                    return wire.ARM_TOUCHING, object_id, []
                if i in moving:
                    return wire.BUSY, object_id, []
            if cause != wire.CAUSE_TAKE_AWAY and max(abs(pose[0]), abs(pose[1])) > FLOOR_HALF_M - 0.5:
                return wire.OUTSIDE_REGION, object_id, []
            out.append((cause, i, tuple(map(float, pose))))
        if all(cause == wire.CAUSE_TAKE_AWAY for cause, _, _ in out):
            return wire.APPLIED, 0, [(c, i, self.poses[i]) for c, i, _ in out]
        there = self.others(seen)
        links = [p for pieces in arm().values() for p in pieces]
        for k, (cause, i, pose) in enumerate(out):
            object_id = ids[i]
            if cause == wire.CAUSE_TAKE_AWAY:
                out[k] = cause, i, self.poses[i]
                continue
            mine = self.shape(i, pose)
            outcome, s, corners = self.seat(mine, there)
            if outcome != wire.APPLIED:
                return outcome, object_id, []
            shift = s * self.scan.normal
            pose = (*(float(v) for v in np.add(pose[:3], shift)), *pose[3:])
            b = self.body_pose(i, pose)
            com = np.asarray(b[:3]) + rotation(b[3:]) @ np.asarray(self.scan.things[i].com)
            if outside(self.across @ com, corners) > TIP_M:
                return wire.WOULD_FALL, object_id, []
            mine = [p.moved(np.eye(3), shift) for p in mine]
            if nearer(mine, links, ARM_MARGIN_M):
                return wire.OVERLAPS_ARM, object_id, []
            out[k] = cause, i, pose
            there = there + mine
        return wire.APPLIED, 0, out

    def check_added(self, part: ScanPart, revision: int, pose: Sequence[float], arm: Callable[[], Dict[str, List[Piece]]],
                    touching: Set[Tuple[str, int]], moving: Set[int]) -> Tuple[int, int, Tuple[float, ...]]:
        """(outcome, the id that stopped it or 0, the pose it gets) for a thing the scan never had, or for the next shape of one; checked as a
        correction is. When it may stand it is in the model from here on, with its new shape; refused, nothing has changed."""
        things = self.scan.things
        if part.id not in ADDED_IDS:
            return wire.UNKNOWN_OBJECT, part.id, tuple(pose)
        i = next((k for k, t in enumerate(things) if t.id == part.id), len(things))
        new = i == len(things)
        if (new and i >= MAX_ALL_THINGS) or (not new and revision <= self.added[i]):
            return wire.NOT_MOVABLE, part.id, tuple(pose) if new else self.poses[i]
        before = None if new else things[i]
        if new:
            things.append(part)
            self.home.append(tuple(pose))
            self.poses.append(tuple(pose))
            self.away.add(i)
        else:
            things[i] = part
        self._shapes.pop(i, None)
        cause = wire.CAUSE_BRING_BACK if i in self.away else wire.CAUSE_CORRECTION
        outcome, stopped, found = self.check_batch([(cause, part.id, pose)], arm, touching, moving)
        if outcome == wire.APPLIED:
            self.added[i] = revision
            at = found[0][2]
            if new:
                self.home[i] = at
            else:  # the home is for the next shape's middle from now on, wherever a person has the thing meanwhile
                shift = rotation(self.poses[i][3:]).T @ (np.asarray(at[:3]) - self.poses[i][:3])
                self.home[i] = (*map(float, self.home[i][:3] + rotation(self.home[i][3:]) @ shift), *self.home[i][3:])
            return outcome, 0, at
        self._shapes.pop(i, None)
        if new:
            del things[i], self.home[i], self.poses[i]
            self.away.discard(i)
            return outcome, stopped, tuple(pose)
        things[i] = before
        return outcome, stopped, self.poses[i]

    def check(self, cause: int, object_id: int, pose: Sequence[float], arm: Callable[[], Dict[str, List[Piece]]],
              touching: Set[Tuple[str, int]], base: Sequence[str] = ()) -> Tuple[int, int, Tuple[float, ...]]:
        """(outcome, the thing's index or -1, the pose it gets). ``arm``: each link's boxes now; ``touching``: the (link name, id) pairs that touch
        now; ``base``: the links no joint moves."""
        if object_id == 0 and cause == wire.CAUSE_RESET:
            if any(link in FINGERS and i in self.scan.ids for link, i in touching):
                return wire.ARM_TOUCHING, -1, NO_POSE
            moving = [p for link, pieces in arm().items() if link not in base for p in pieces]
            if any(nearer(moving, self.shape(i, p), ARM_MARGIN_M) for i, p in enumerate(self.home) if i not in self.away):
                return wire.OVERLAPS_ARM, -1, NO_POSE
            return wire.APPLIED, -1, NO_POSE
        pose = tuple(pose)
        if object_id not in self.scan.ids:
            return (wire.NOT_MOVABLE if any(p.id == object_id for p in self.scan.fixed) else wire.UNKNOWN_OBJECT), -1, pose
        i = self.scan.ids.index(object_id)
        if cause == wire.CAUSE_PARK:
            return wire.NOT_MOVABLE, i, pose  # a scan's things are all on the table: there is no shelf
        if i in self.away:
            return wire.NOT_MOVABLE, i, pose  # only a correction brings it back
        if cause == wire.CAUSE_RESET:
            pose = self.home[i]
        if not is_valid(pose):
            return wire.INVALID_POSE, i, pose
        if cause == wire.CAUSE_HEADSET and any(o == object_id for _, o in touching):
            return wire.ARM_TOUCHING, i, pose
        if max(abs(pose[0]), abs(pose[1])) > FLOOR_HALF_M - 0.5:
            return wire.OUTSIDE_REGION, i, pose  # no floor there
        if cause == wire.CAUSE_HEADSET:
            pose = self.set_down(i, pose)
            mine = self.shape(i, pose)
        else:
            mine = self.shape(i, pose)
            if nearer(mine, self.others([i]), -OVERLAP_M):
                return wire.OVERLAPS_OBJECT, i, pose
        if nearer(mine, [p for pieces in arm().values() for p in pieces], ARM_MARGIN_M):
            return wire.OVERLAPS_ARM, i, pose
        return wire.APPLIED, i, pose

    def start_touches(self, arm: Mapping[str, List[Piece]], base: Sequence[str]) -> List[str]:
        """``link on part`` for every link that stands in or against something at the start."""
        parts = [(t.name, self.shape(i, p), False) for i, (t, p) in enumerate(zip(self.scan.things, self.home))]
        parts += [(p.name, [q.moved(np.eye(3), np.asarray(p.middle)) for q in p.pieces], True) for p in self.scan.fixed]
        parts.append(("the table", self.scan.slab, True))
        return [f"{link} on {name}" for name, shape, fixed in parts for link, pieces in arm.items()
                if not (fixed and link in base) and nearer(pieces, shape, 0.0)]


def robot_events(headers, data, kinds, path_of: Callable[[int], str], robot: str, paths: Dict[int, Tuple[str, bool]]) -> list:
    """PhysX's contact report as contacts.ContactEvent, for the pairs with exactly one body under ``robot``; the others are dropped
    before their contact points are read. ``paths`` remembers the paths between calls."""
    from .contacts import ContactEvent

    def known(k: int) -> Tuple[str, bool]:
        if k not in paths:
            p = path_of(k)
            paths[k] = p, p.startswith(robot)
        return paths[k]

    out = []
    for h in headers:
        (a, a_robot), (b, b_robot) = known(h.actor0), known(h.actor1)
        kind = kinds.get(h.type)
        if a_robot == b_robot or kind is None:
            continue
        impulse, separation = 0.0, math.inf
        for d in data[h.contact_data_offset:h.contact_data_offset + h.num_contact_data]:
            i = d.impulse
            impulse += math.sqrt(i[0] ** 2 + i[1] ** 2 + i[2] ** 2)
            separation = min(separation, float(d.separation))
        out.append(ContactEvent(a, b, known(h.collider0)[0], known(h.collider1)[0], kind, impulse, separation))
    return out


def wrong_friction(name: str, found: np.ndarray, wanted: Sequence[float]) -> None:
    """Raises when a shape of ``found`` (static, dynamic, restitution) is not what the file asks for."""
    for row in found:
        if np.abs(row - np.asarray(wanted, float)).max() > 1e-3:
            raise RuntimeError(f"{name} has friction {[round(float(v), 3) for v in row]} in the engine and {[round(float(v), 3) for v in wanted]} in the scan")


# --- in Isaac -----------------------------------------------------------------------------------------------------------------------


class ScanWorld:
    """The scan in Isaac's stage. :meth:`build` before the simulation plays, :meth:`set_gravity` after its set-up and before play,
    :meth:`attach` after."""

    ROOT = "/World/Scan"

    def __init__(self, scan: TableScan, robot_path: str, urdf: str):
        self.scan = scan
        self.model = ScanModel(scan)
        self.robot_path = robot_path.rstrip("/")
        self.arm = ArmShape(urdf)
        self.joint_values: Callable[[], Mapping[str, float]] = dict  # the bridge's, once it has the articulation
        self.base: List[str] = []
        self.links: List[str] = []
        self.surface_paths: Dict[str, str] = {}
        self.fixed_paths: Dict[str, int] = {}
        self.body_paths: List[str] = []
        self.offset_colliders = 0
        self.pad_colliders = 0
        self.contact_tracker = None
        self._physx_sim = None
        self._bodies = None
        self._stage = None
        self._made = None  # what _prepare made for the thing that is being added: (stage, the body's path, its pieces' names)
        self._pieces_of: Dict[str, List[str]] = {}  # an added body's path -> its pieces' names
        self._materials: Dict[Tuple[float, float], str] = {}  # (static, dynamic) -> its path
        self.contact_headers = 0  # pairs of shapes in the newest contact report, whoever's
        self._paths: Dict[int, Tuple[str, bool]] = {}  # PhysX's number of a prim: its path, and whether it is the robot's

    # The robot's fixed bodies and PhysX's contact report are the same whatever the world is.
    fixed_bodies = IsaacWorld.fixed_bodies
    contact_step = IsaacWorld.contact_step

    def _material(self, stage, friction: Tuple[float, float]):
        """The material of ``friction`` in ``stage``, made there when it is missing: the same path in every stage."""
        from pxr import UsdPhysics, UsdShade

        path = self._materials.setdefault(tuple(friction), f"{self.ROOT}/Materials/m{len(self._materials)}")
        if stage.GetPrimAtPath(path):
            return UsdShade.Material(stage.GetPrimAtPath(path))
        mat = UsdShade.Material.Define(stage, path)
        api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
        api.CreateStaticFrictionAttr(friction[0])
        api.CreateDynamicFrictionAttr(friction[1])
        api.CreateRestitutionAttr(float(self.scan.friction[2]))
        return mat

    def _offsets(self, prim) -> None:
        from pxr import PhysxSchema

        from .contacts import CONTACT_OFFSET_M, REST_OFFSET_M

        api = PhysxSchema.PhysxCollisionAPI.Apply(prim)
        api.CreateContactOffsetAttr().Set(CONTACT_OFFSET_M)
        api.CreateRestOffsetAttr().Set(REST_OFFSET_M)
        self.offset_colliders += 1

    def _collider(self, stage, path: str, piece: Piece, friction: Tuple[float, float], at: Sequence[float] = (0.0, 0.0, 0.0)) -> str:
        from pxr import Gf, UsdGeom, UsdPhysics, UsdShade

        from .clearance_geometry import hull_piece

        if piece.box is not None:
            c, axes, half = piece.box
            g = UsdGeom.Cube.Define(stage, path)
            g.CreateSizeAttr(1.0)
            x = UsdGeom.Xformable(g)
            x.AddTranslateOp().Set(Gf.Vec3d(*(float(v) for v in c + np.asarray(at))))
            x.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(*quaternion(axes.T)))
            x.AddScaleOp().Set(Gf.Vec3f(*(float(2 * h) for h in half)))
        else:
            h = hull_piece(piece.points)
            g = UsdGeom.Mesh.Define(stage, path)
            g.CreatePointsAttr([Gf.Vec3f(*v) for v in h["vertices"]])
            g.CreateFaceVertexCountsAttr([3] * len(h["faces"]))
            g.CreateFaceVertexIndicesAttr([i for face in h["faces"] for i in face])
            g.CreateSubdivisionSchemeAttr("none")
            UsdGeom.Xformable(g).AddTranslateOp().Set(Gf.Vec3d(*(float(v) for v in at)))
            UsdPhysics.MeshCollisionAPI.Apply(g.GetPrim()).CreateApproximationAttr(UsdPhysics.Tokens.convexHull)
        prim = g.GetPrim()
        UsdPhysics.CollisionAPI.Apply(prim)
        self._offsets(prim)
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(self._material(stage, friction), UsdShade.Tokens.strongerThanDescendants, "physics")
        return path

    def _body(self, stage, path: str, index: int, pose: Sequence[float]) -> None:
        """Thing ``index`` as one rigid body at ``path``, standing at ``pose``."""
        t = self.scan.things[index]
        self._bare_body(stage, path, t, self.model.body_pose(index, pose))
        for k, piece in enumerate(t.pieces):
            self._collider(stage, f"{path}/p{k}", piece, t.friction)

    def _bare_body(self, stage, path: str, t: ScanPart, b: Sequence[float]) -> None:
        """A thing's rigid body without its pieces, standing at ``b``."""
        from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics

        x = UsdGeom.Xform.Define(stage, path)
        x.AddTranslateOp().Set(Gf.Vec3d(*map(float, b[:3])))
        x.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(*map(float, b[3:])))
        prim = x.GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(prim)
        PhysxSchema.PhysxRigidBodyAPI.Apply(prim).CreateMaxDepenetrationVelocityAttr(PUSH_APART_M_S)
        mass = UsdPhysics.MassAPI.Apply(prim)
        mass.CreateMassAttr(t.mass)
        mass.CreateCenterOfMassAttr(Gf.Vec3f(*map(float, t.com)))

    def build(self, stage, contact_report: bool = True) -> None:
        """The slab, the floor and the fixed parts as static colliders, each thing as one rigid body; no visuals, on the session layer."""
        from pxr import PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

        self._stage = stage
        base = self.fixed_bodies(stage)
        self.base = [b.rsplit("/", 1)[-1] for b in base]

        def ignore_base(path: str) -> None:
            # A contact with a body no joint moves only fights the base's pin.
            UsdPhysics.FilteredPairsAPI.Apply(stage.GetPrimAtPath(path)).CreateFilteredPairsRel().SetTargets([Sdf.Path(b) for b in base])

        with Usd.EditContext(stage, stage.GetSessionLayer()):
            UsdGeom.Xform.Define(stage, self.ROOT)
            for group in ("Fixed", "Things"):
                UsdGeom.Xform.Define(stage, f"{self.ROOT}/{group}")
            UsdGeom.Scope.Define(stage, f"{self.ROOT}/Materials")
            default = tuple(self.scan.friction[:2])
            for k, piece in enumerate(self.scan.slab):
                self.surface_paths["table" if k == 0 else f"table{k}"] = self._collider(stage, f"{self.ROOT}/Fixed/table{k}", piece, default)
            self.surface_paths["floor"] = self._collider(stage, f"{self.ROOT}/Fixed/floor", self.scan.floor(), default)
            for p in self.scan.fixed:
                for k, piece in enumerate(p.pieces):
                    self.fixed_paths[self._collider(stage, f"{self.ROOT}/Fixed/{prim_name(f'o{p.id}', p.name)}_{k}", piece, p.friction, p.middle)] = p.id
            for path in (*self.surface_paths.values(), *self.fixed_paths):
                ignore_base(path)
            wanted = []
            for i, t in enumerate(self.scan.things):
                path = f"{self.ROOT}/Things/{prim_name(f'o{t.id}', t.name)}"
                wanted.append(path)
                self._body(stage, path, i, self.model.home[i])
            for prim in Usd.PrimRange(stage.GetPrimAtPath(self.robot_path)):
                # The robot's colliders and links as IsaacWorld.build sets them: what counts as a touch is measured from the offsets.
                if prim.HasAPI(UsdPhysics.CollisionAPI):
                    self._offsets(prim)
                    if "finger" in str(prim.GetPath())[len(self.robot_path):]:
                        UsdShade.MaterialBindingAPI.Apply(prim).Bind(self._material(stage, PAD_FRICTION), UsdShade.Tokens.strongerThanDescendants, "physics")
                        self.pad_colliders += 1
                # Only the links ask for PhysX's report: a pair is in it when either body asks. With the things asking too, all their
                # pieces' contacts with the table came along whenever they were awake, and reading 95 of them took 0.4 ms of a 1 ms step.
                if contact_report and prim.HasAPI(UsdPhysics.RigidBodyAPI):
                    PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr().Set(0.0)
        # The bodies are those the stage has, in the things' order.
        found = {str(p.GetPath()) for p in Usd.PrimRange(stage.GetPrimAtPath(self.ROOT)) if p.HasAPI(UsdPhysics.RigidBodyAPI)}
        if found != set(wanted):
            raise RuntimeError(f"the stage's bodies are not the scan's things: {sorted(found ^ set(wanted))}")
        self.body_paths = wanted
        for p in (q for t in self.scan.things for q in t.pieces):
            p.faces()  # computed now, not in the middle of a placement

    def set_gravity(self, stage) -> None:
        """Gravity straight down in the room: along the table's normal, for everything in the stage."""
        from pxr import Gf, UsdPhysics

        scenes = [p for p in stage.Traverse() if p.IsA(UsdPhysics.Scene)]
        if not scenes:
            raise RuntimeError("the stage has no physics scene to give the table's gravity")
        for p in scenes:
            s = UsdPhysics.Scene(p)
            s.CreateGravityDirectionAttr().Set(Gf.Vec3f(*(float(-v) for v in self.scan.normal)))
            s.CreateGravityMagnitudeAttr().Set(GRAVITY)

    def attach(self) -> None:
        import omni.physx
        from isaacsim.core.experimental.prims import RigidPrim

        self._bodies = RigidPrim(self.body_paths) if self.body_paths else None
        self._physx_sim = omni.physx.get_physx_simulation_interface()

    def check_friction(self, articulation) -> str:
        """Reads the friction back from the engine once, after its first step: a value that never reached it (one set after the start
        does not) would only show as things that slide wrongly. Returns what the start line says; raises on a difference."""

        def shapes(prims, views: Sequence[str]) -> np.ndarray:
            for name in views:
                view = getattr(prims, name, None)
                if view is not None and hasattr(view, "get_material_properties"):
                    m = view.get_material_properties()
                    m = np.asarray(m.numpy() if hasattr(m, "numpy") else m)
                    return m.reshape(m.shape[0], -1, 3)
            raise RuntimeError("the engine's friction cannot be read back in this version of Isaac")

        count = 0
        if self._bodies is not None:
            for t, m in zip(self.scan.things, shapes(self._bodies, ("_physics_rigid_body_view", "_physics_view", "_rigid_body_view"))):
                wrong_friction(t.name, m[:len(t.pieces)], (*t.friction, self.scan.friction[2]))
                count += len(t.pieces)
        m = shapes(articulation, ("_physics_articulation_view", "_physics_view", "_articulation_view"))[0]
        pads = int(np.sum(np.all(np.abs(m[:, :2] - PAD_FRICTION) < 1e-3, axis=1)))
        if not self.pad_colliders or pads != self.pad_colliders:
            raise RuntimeError(f"{pads} of the gripper's {self.pad_colliders} finger colliders have friction {PAD_FRICTION} in the engine")
        return f"friction read back from the engine: {count} pieces of {len(self.scan.things)} things as in the file, {pads} finger colliders at {PAD_FRICTION[0]:g}/{PAD_FRICTION[1]:g}"

    def enable_contacts(self, links: Sequence[str], dt: float) -> None:
        """Tracks the arm's contacts: with each thing and each fixed part under its own id, with the slab and the floor as object 0."""
        from .contacts import ContactTracker

        self.links = list(links)
        bodies = {path: t.id for path, t in zip(self.body_paths, self.scan.things)}
        self.contact_tracker = ContactTracker(self.robot_path, links, {**bodies, **self.fixed_paths}, dt, surfaces=self.surface_paths.values())

    def contact_events(self) -> list:
        """As IsaacWorld's, but only the robot's pairs, the only ones :meth:`build` has PhysX report."""
        from omni.physx.bindings._physx import ContactEventType
        from pxr import PhysicsSchemaTools

        from .contacts import FOUND, LOST, PERSIST

        if self._physx_sim is None:
            return []
        headers, data = self._physx_sim.get_contact_report()
        kinds = {ContactEventType.CONTACT_FOUND: FOUND, ContactEventType.CONTACT_PERSIST: PERSIST, ContactEventType.CONTACT_LOST: LOST}
        self.contact_headers = len(headers)
        return robot_events(headers, data, kinds, lambda k: str(PhysicsSchemaTools.intToSdfPath(k)), self.robot_path + "/", self._paths)

    def start_touches(self) -> List[str]:
        return self.model.start_touches(self.arm.at(self.joint_values()), self.base)

    def _put(self, indices: Sequence[int], poses: Sequence[Sequence[float]]) -> None:
        """Things ``indices`` at ``poses``, at rest, before the next step."""
        b = np.array([self.model.body_pose(i, p) for i, p in zip(indices, poses)])
        self._bodies.set_world_poses(positions=b[:, :3], orientations=b[:, 3:], indices=list(indices))
        self._bodies.set_velocities(np.zeros((len(b), 3)), np.zeros((len(b), 3)), indices=list(indices))

    def _switch(self, indices: Sequence[int], on: bool) -> None:
        """Things ``indices`` in the simulation or out of it: PhysX leaves everything else as it is (ADR 0041 section 11)."""
        if len(indices):
            self._bodies.set_enabled_rigid_bodies([on] * len(indices), indices=list(indices))
        self.model.away = self.model.away - set(indices) if on else self.model.away | set(indices)

    def _touching(self) -> Set[Tuple[str, int]]:
        links = self.links
        return {(links[k] if k < len(links) else "", o) for k, o in self.contact_tracker.touching()} if self.contact_tracker else set()

    def _moving(self) -> Set[int]:
        if self._bodies is None:
            return set()
        v, w = (np.asarray(x.numpy() if hasattr(x, "numpy") else x).reshape(-1, 3) for x in self._bodies.get_velocities())
        fast = (np.linalg.norm(v, axis=1) > MOVING[0]) | (np.linalg.norm(w, axis=1) > MOVING[1])
        return {int(i) for i in np.nonzero(fast)[0]} - self.model.away

    def correct(self, entries: Sequence[Tuple[int, int, Sequence[float]]]) -> Tuple[int, int, List[Tuple[int, Tuple[float, ...]]]]:
        """All of ``entries`` (cause, object id, pose) before the next step, or none: (outcome, the object id that stopped it or 0, [(object id,
        its pose now), ...] for the scan's things among them)."""
        began = time.monotonic_ns()
        m = self.model
        if self._bodies is None:
            outcome, stopped, found = (wire.UNKNOWN_OBJECT, entries[0][1], []) if entries else (wire.INVALID_POSE, 0, [])
        else:
            self.read()
            outcome, stopped, found = m.check_batch(entries, lambda: self.arm.at(self.joint_values()), self._touching(), self._moving())
        checked = time.monotonic_ns()
        if outcome == wire.APPLIED:
            self._switch([i for c, i, _ in found if c == wire.CAUSE_TAKE_AWAY], False)
            self._switch([i for c, i, _ in found if c != wire.CAUSE_TAKE_AWAY and i in m.away], True)
            put = [(i, p) for c, i, p in found if c != wire.CAUSE_TAKE_AWAY]
            if put:
                self._put(*zip(*put))
            for c, i, p in found:
                m.poses[i] = p
                if c in (wire.CAUSE_CORRECTION, wire.CAUSE_BRING_BACK):
                    m.home[i] = p
                if self.contact_tracker is not None:
                    self.contact_tracker.forget(self.scan.ids[i])
            m.revision += 1
        # The 1 kHz loop waits for this: said, as for a hand's placement.
        print(f"[scan] correction of {len(entries)} things: outcome {outcome}{f' at thing {stopped}' if stopped else ''}, worked out in "
              f"{(checked - began) / 1e6:.1f} ms, carried out in {(time.monotonic_ns() - checked) / 1e6:.1f} ms", flush=True)
        ids = dict.fromkeys(o for _, o, _ in entries if o in self.scan.ids)
        return outcome, stopped, [(o, m.poses[self.scan.ids.index(o)]) for o in ids]

    def add_thing(self, object_id: int, revision: int, pose: Sequence[float], sha256: bytes, path: str) -> Tuple[int, int, List[Tuple[int, Tuple[float, ...]]]]:
        """:meth:`adding` in one go."""
        work = self.adding(object_id, revision, pose, sha256, path)
        while True:
            try:
                next(work)
            except StopIteration as done:
                return done.value

    def adding(self, object_id: int, revision: int, pose: Sequence[float], sha256: bytes, path: str) -> Iterator[None]:
        """A thing the scan never had, solid from the next step on, or the next shape of one (ADR 0041 section 11); returns :meth:`correct`'s
        answer. One that moves or that the arm touches keeps its shape (BUSY, ARM_TOUCHING): ask again. Between two ``next`` the caller may
        make steps, and nothing else may be asked of the world: reading the file and building the body don't depend on where things are, so
        they are done a little in each turn (PREPARE_NS); the check and the change come last, in one turn."""
        began = turn = time.monotonic_ns()
        prepared = longest = 0
        m = self.model
        part, i = None, self.scan.ids.index(object_id) if object_id in self.scan.ids else -1
        try:
            part = load_added(path, sha256, object_id, self.scan)
            for _ in self._prepare(part, i, revision):
                now = time.monotonic_ns()
                if now - turn >= PREPARE_NS:
                    prepared, longest = prepared + now - turn, max(longest, now - turn)
                    yield
                    turn = time.monotonic_ns()
        except (OSError, ValueError, KeyError, TypeError, AttributeError, struct.error) as e:
            print(f"[scan] thing {object_id} cannot be used: {e}", flush=True)
            part = None
        now = time.monotonic_ns()
        prepared, longest = prepared + now - turn, max(longest, now - turn)
        yield
        turn = time.monotonic_ns()
        if part is None:
            outcome, stopped, at = wire.BAD_PART, object_id, None
        else:
            self.read()
            outcome, stopped, at = m.check_added(part, revision, pose, lambda: self.arm.at(self.joint_values()), self._touching(), self._moving())
        checked = time.monotonic_ns()
        if outcome == wire.APPLIED:
            if i < 0:
                i = len(self.scan.things) - 1
                self._add_body(i, at)
                m.away.discard(i)
            else:
                self._exchange(i)
                self._switch([i] if i in m.away else [], True)
                self._put([i], [at])
            m.poses[i] = at
            if self.contact_tracker is not None:
                self.contact_tracker.objects[self.body_paths[i]] = object_id
                self.contact_tracker.forget(object_id)
            m.revision += 1
        self._made = None
        # The 1 kHz loop waits for each turn of this: ``pause_ms`` of docs/metrics.md is the longest.
        end = time.monotonic_ns()
        print(f"[scan] thing {object_id} revision {revision} ({len(part.pieces) if part else 0} pieces): outcome {outcome}, checked in "
              f"{(checked - turn) / 1e6:.1f} ms, carried out in {(end - checked) / 1e6:.1f} ms; made ready before in {prepared / 1e6:.1f} ms, "
              f"at most {longest / 1e6:.1f} ms of it at once; answered after {(end - began) / 1e6:.1f} ms", flush=True)
        return outcome, stopped, [(object_id, m.poses[i])] if i >= 0 else []

    def _prepare(self, part: ScanPart, index: int, revision: int) -> Iterator[None]:
        """The body of a new thing (``index`` < 0), or the pieces of the next shape of thing ``index``, on a stage of its own, piece by piece."""
        from pxr import UsdGeom

        side = self._side_stage()
        new = index < 0
        path = f"{self.ROOT}/Things/{prim_name(f'o{part.id}', part.name)}" if new else self.body_paths[index]
        if new:
            self._bare_body(side, path, part, NO_POSE)
        else:
            UsdGeom.Xform.Define(side, path)
        names = [f"p{k}" if new else f"r{revision}_{k}" for k in range(len(part.pieces))]
        for name, piece in zip(names, part.pieces):
            yield
            piece.faces()
            self._collider(side, f"{path}/{name}", piece, part.friction)
        self._made = side, path, names

    def _side_stage(self):
        """An empty stage with the paths things stand under: a body is written there and copied over in one go, so that PhysX never sees
        half of one."""
        from pxr import Usd, UsdGeom

        side = Usd.Stage.CreateInMemory()
        UsdGeom.SetStageMetersPerUnit(side, 1.0)
        UsdGeom.SetStageUpAxis(side, UsdGeom.Tokens.z)
        for path in ("/World", self.ROOT, f"{self.ROOT}/Things"):
            UsdGeom.Xform.Define(side, path)
        UsdGeom.Scope.Define(side, f"{self.ROOT}/Materials")
        return side

    def _copy(self, side, path: str) -> None:
        from pxr import Sdf

        if not Sdf.CopySpec(side.GetRootLayer(), path, self._stage.GetSessionLayer(), path):
            raise RuntimeError(f"{path} could not be copied into the running stage")

    def _copy_materials(self, side) -> None:
        for path in self._materials.values():
            if side.GetPrimAtPath(path) and not self._stage.GetPrimAtPath(path):
                self._copy(side, path)

    def _add_body(self, index: int, pose: Sequence[float]) -> None:
        """One body more in the running simulation. PhysX reads it in by putting every other body back to the pose the stage has for it, at
        rest (the arm it leaves alone): so all of them are read before and written back after, before a step is made."""
        from isaacsim.core.experimental.prims import RigidPrim
        from pxr import Gf

        side, path, names = self._made
        prim, b = side.GetPrimAtPath(path), self.model.body_pose(index, pose)
        prim.GetAttribute("xformOp:translate").Set(Gf.Vec3d(*map(float, b[:3])))
        prim.GetAttribute("xformOp:orient").Set(Gf.Quatd(*map(float, b[3:])))
        self._copy_materials(side)
        held = None
        if self._bodies is not None:
            held = [np.array(x.numpy() if hasattr(x, "numpy") else x) for x in (*self._bodies.get_world_poses(), *self._bodies.get_velocities())]
        self._copy(side, path)
        self._physx_sim.flush_changes()
        if held is not None:
            self._bodies.set_world_poses(positions=held[0], orientations=held[1])
            self._bodies.set_velocities(held[2], held[3])
        self.body_paths.append(path)
        self._bodies = RigidPrim(self.body_paths)  # the order of the model's things; the one before stays valid
        self._pieces_of[path] = names

    def _exchange(self, index: int) -> None:
        """The pieces under a body for those of its next shape; the body itself stays, and so does everything else."""
        from pxr import Gf, Usd, UsdPhysics

        t, (side, path, names) = self.scan.things[index], self._made
        self._copy_materials(side)
        with Usd.EditContext(self._stage, self._stage.GetSessionLayer()):
            for name in self._pieces_of[path]:
                self._stage.RemovePrim(f"{path}/{name}")
            for name in names:
                self._copy(side, f"{path}/{name}")
            mass = UsdPhysics.MassAPI(self._stage.GetPrimAtPath(path))
            mass.GetMassAttr().Set(t.mass)
            mass.GetCenterOfMassAttr().Set(Gf.Vec3f(*map(float, t.com)))
        self._physx_sim.flush_changes()
        self._pieces_of[path] = names

    def place(self, cause: int, object_id: int, pose: Sequence[float]) -> Tuple[int, Tuple[float, ...]]:
        """Applies or refuses one placement, or RESET (object 0): (outcome, the thing's pose now; no pose for object 0)."""
        self.read()
        touching = self._touching()
        began = time.monotonic_ns()
        outcome, i, pose = self.model.check(cause, object_id, pose, lambda: self.arm.at(self.joint_values()), touching, self.base)
        if cause == wire.CAUSE_HEADSET and i >= 0:  # the 1 kHz loop waits for this: said, so that a stretch behind real time has its cause
            print(f"[scan] '{self.scan.things[i].name}' put down by hand at z {pose[2]:.4f}: outcome {outcome}, worked out in "
                  f"{(time.monotonic_ns() - began) / 1e6:.1f} ms", flush=True)
        if outcome == wire.APPLIED:
            if i < 0:
                # The real table as it is best known: what a correction took away stays away, what it added stays.
                there = [k for k in range(len(self.scan.things)) if k not in self.model.away]
                if there:
                    self._put(there, [self.model.home[k] for k in there])
                self.model.poses = [self.model.poses[k] if k in self.model.away else p for k, p in enumerate(self.model.home)]
                if self.contact_tracker is not None:
                    self.contact_tracker.clear()
            else:
                self._put([i], [pose])
                self.model.poses[i] = tuple(pose)
                if self.contact_tracker is not None:  # teleported: PhysX may never report its old contacts lost
                    self.contact_tracker.forget(object_id)
            self.model.revision += 1
        if object_id == 0:
            return outcome, NO_POSE
        return outcome, self.model.poses[i] if i >= 0 else tuple(pose)

    def resize(self, object_id: int, scale: float) -> Tuple[int, Tuple[float, ...]]:
        """A scanned thing has its real size."""
        i = self.scan.ids.index(object_id) if object_id in self.scan.ids else -1
        known = i >= 0 or any(p.id == object_id for p in self.scan.fixed)
        return (wire.NOT_MOVABLE if known else wire.UNKNOWN_OBJECT), self.model.poses[i] if i >= 0 else NO_POSE

    def read(self) -> List[wire.ObjectPose]:
        """Every thing's pose as PhysX has it now, in the thing's own frame."""
        if self._bodies is None:
            return []
        positions, orientations = self._bodies.get_world_poses()
        p = np.asarray(positions.numpy() if hasattr(positions, "numpy") else positions).reshape(-1, 3)
        q = np.asarray(orientations.numpy() if hasattr(orientations, "numpy") else orientations).reshape(-1, 4)
        self.model.poses = [self.model.poses[i] if i in self.model.away else self.model.pose_of(i, (*map(float, p[i]), *map(float, q[i])))
                            for i in range(len(self.scan.things))]
        return self.model.objects()
