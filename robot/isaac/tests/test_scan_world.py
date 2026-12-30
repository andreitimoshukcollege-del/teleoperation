"""A scan as the twin's world (teleop_isaac/scan_world.py), without Isaac: a hand-made scan of a box on a box beside a fixed box."""

import copy
import hashlib
import math
import os

import numpy as np
import pytest

from conftest import REPO
from teleop_isaac import jetrover_bridge, scan_world, servo, wire
from teleop_isaac.scan_world import Piece, ScanRefused, gap
from teleop_isaac.world_server import WorldServer

URDF = os.path.join(REPO, "robot", "jetrover", "urdf", "jetrover.urdf")
EYE = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
HALF = (0.03, 0.02, 0.025)
MIDDLES = {"low": (0.25, 0.0, -0.175), "high": (0.25, 0.0, -0.125), "post": (0.25, -0.3, -0.175)}  # the table's top is at z -0.2
IDS = {"low": 2, "high": 4, "post": 3}  # parts in the file: table, low, post, high
START = (0.0, 0.0, 0.001)


def box(half=HALF, center=(0, 0, 0)):
    return {"box": {"center": list(center), "axes": EYE, "half": list(half)}}


def manifest():
    def thing(**more):
        return {"kind": "object", "physics": {"movable": True, "pieces": [box()], "mass_kg": 0.1, "com": [0, 0, 0], "start": [0, 0, 0], **more}}

    return {
        "physics": {"version": 1, "table": {"normal": [0, 0, 1], "d": 0.2, "pieces": [box((1, 1, 0.02), (0, 0, -0.22))]},
                    "floor": {"height": 0.8}, "friction": {"static": 0.6, "dynamic": 0.5, "restitution": 0.0}},
        "part_meta": {"low": thing(), "high": thing(start=list(START), friction={"static": 0.9, "dynamic": 0.8}),
                      "post": {"kind": "obstacle", "physics": {"movable": False, "pieces": [box()]}}, "table": {"kind": "support"}},
        "check_points": [{"joints_rad": {"1": 0.1, "2": 1.5, "3": -1.4, "4": -1.9, "5": 0.05, "10": 0.25}}],
    }


def write(path, m, before=0):
    """The scan with manifest ``m``; ``before``: this many flat parts ahead of the others."""
    sf = scan_world._scan_file()

    def part(name, middle, half):
        p = [c + s * h for signs in ((-1, -1, -1), (1, 1, 1), (1, -1, 1)) for c, s, h in zip(middle, signs, half)]
        return sf.Part(name, name, "measured", p, [0, 0, 1] * 3, [0, 0] * 3, [0, 1, 2])

    parts = [part(f"flat{k}", (0, 0, 0), HALF) for k in range(before)]
    parts += [part("table", (0, 0, -0.2), (1, 1, 0.001))] + [part(n, MIDDLES[n], HALF) for n in ("low", "post", "high")]
    sf.save(str(path), sf.Scan("made-up", 2_000_000_000_000, 2_000_000_000_000, [sf.Joint(2, "proximal", 3.0)], parts, manifest=m))
    return str(path)


@pytest.fixture
def path(tmp_path):
    return write(tmp_path / "a.tscan", manifest())


def test_what_is_read(path):
    s = scan_world.load(path)
    assert s.sha256 == hashlib.sha256(open(path, "rb").read()).digest()
    assert [(t.id, t.name) for t in s.things] == [(2, "low"), (4, "high")] and [(t.id, t.name) for t in s.fixed] == [(3, "post")]
    assert s.ids == [2, 4]
    assert np.allclose(s.things[1].middle, MIDDLES["high"], atol=1e-6)
    assert s.things[1].start == START and s.things[0].friction == (0.6, 0.5) and s.things[1].friction == (0.9, 0.8)
    top = s.floor().points @ s.normal + s.d
    assert top.max() == pytest.approx(-0.8)


def test_the_arm_starts_where_the_picture_was_taken(path):
    s = scan_world.load(path)
    model = servo.SimModel.load(servo.DEFAULT_SIM)
    pulses = scan_world.start_pulses(s, model, servo.home_pulses(model, jetrover_bridge.HOME))
    assert model.value(1, pulses[1]) == pytest.approx(0.1, abs=1e-6)
    assert model.value(2, pulses[2]) == pytest.approx(1.5 + math.radians(3.0), abs=1e-6)  # the reading plus the scan's offset
    assert model.gripper_fraction(10, pulses[10]) == pytest.approx(0.25)
    s.joints = {}
    assert scan_world.start_pulses(s, model, {1: 500.0}) == {1: 500.0}


def edit(change):
    m = copy.deepcopy(manifest())
    change(m)
    return m


def block(m, name):
    return m["part_meta"][name]["physics"]


@pytest.mark.parametrize("change, text", [
    (lambda m: m.pop("physics"), "no physics blocks"),
    (lambda m: m["physics"].update(version=2), "version 2"),
    (lambda m: m["physics"]["table"].update(normal=[0.1, 0, math.sqrt(0.99)]), "plane is wrong"),
    (lambda m: m["physics"]["table"].update(normal=[0, 0, -1]), "plane is wrong"),
    (lambda m: block(m, "low").update(pieces=[]), "low has no collision pieces"),
    (lambda m: block(m, "low").pop("mass_kg"), "low has no mass"),
    (lambda m: block(m, "low").update(mass_kg=0), "low has no mass"),
    (lambda m: block(m, "low").update(pieces=[box()] * 33), "more than 32"),
    (lambda m: block(m, "post").update(pieces=[{"hull": [[0, 0, 0], [1, 0, 0], [0, 1, 0]]}]), "hull of 4 to 64"),
    (lambda m: block(m, "post").update(pieces=[{"hull": [[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0]]}]), "no volume"),
    (lambda m: block(m, "low").update(pieces=[box((0.1, 0.1, 0))]), "no volume"),
    (lambda m: block(m, "low")["pieces"][0]["box"].update(axes=[[1, 0, 0], [0, 1, 0], [0, 0, -1]]), "right-handed"),
    (lambda m: block(m, "low").update(start=[0, 0, 0.003]), "3.0 mm from where"),
    (lambda m: m["part_meta"].update(gone=m["part_meta"]["low"]), "no part of the file"),
])
def test_refused_with_what_to_do(tmp_path, change, text):
    with pytest.raises(ScanRefused, match=text) as e:
        scan_world.load(write(tmp_path / "a.tscan", edit(change)))
    assert "teleop_recon physics" in str(e.value) or "build the scan again" in str(e.value)


def test_a_thing_too_late_in_the_file_is_refused(tmp_path):
    with pytest.raises(ScanRefused, match="among the first 199"):
        scan_world.load(write(tmp_path / "a.tscan", manifest(), before=198))
    assert scan_world.load(write(tmp_path / "b.tscan", edit(lambda m: m["part_meta"].pop("high")), before=197)).ids == [199]


def test_more_than_32_things_are_refused(tmp_path):
    def many(m):
        m["part_meta"].update({f"flat{k}": m["part_meta"]["low"] for k in range(31)})

    with pytest.raises(ScanRefused, match="33 movable"):
        scan_world.load(write(tmp_path / "a.tscan", edit(many), before=31))


def test_scan_and_scene_are_never_both():
    with pytest.raises(SystemExit):
        jetrover_bridge.parse_args(["--scan", "a", "--scene", "b"])
    args = jetrover_bridge.parse_args([])
    assert (args.scan, args.feedback) == ("", "servo")


def test_start_is_put_in_and_taken_out(path):
    m = scan_world.ScanModel(scan_world.load(path))
    assert m.home[1] == (*m.scan.things[1].middle, 1.0, 0.0, 0.0, 0.0)
    pose = (0.4, 0.1, -0.1, math.sqrt(0.5), 0.0, math.sqrt(0.5), 0.0)  # however it is turned, the constant is base_link's
    body = m.body_pose(1, pose)
    assert body == (0.4, 0.1, -0.1 + 0.001, *pose[3:])
    assert m.pose_of(1, body) == pytest.approx(pose, abs=1e-12)


def test_how_far_pieces_are_apart():
    a = Piece.of_box((0, 0, 0), EYE, (1, 1, 1))
    assert gap(a, Piece.of_box((2.5, 0, 0), EYE, (1, 1, 1))) == pytest.approx(0.5)
    assert gap(a, Piece.of_box((1.9, 0.3, 0), EYE, (1, 1, 1))) == pytest.approx(-0.1)
    s = math.sqrt(0.5)
    assert gap(a, Piece.of_box((2.5, 0, 0), [[s, s, 0], [-s, s, 0], [0, 0, 1]], (1, 1, 1))) == pytest.approx(1.5 - math.sqrt(2))
    pytest.importorskip("scipy")
    assert gap(a, Piece(np.array([[1.2, 0, 0], [3, 1, 0], [3, -1, 0], [3, 0, 1.0]]))) == pytest.approx(0.2, abs=1e-4)


@pytest.mark.parametrize("q", [(1, 0, 0, 0), (0, 1, 0, 0), (0.5, 0.5, -0.5, 0.5), (0.8, 0, 0.6, 0)])
def test_quaternions_and_rotations_agree(q):
    got = np.array(scan_world.quaternion(scan_world.rotation(q)))
    assert min(np.abs(got - q).max(), np.abs(got + q).max()) < 1e-9


def far():
    return {"left_finger": [Piece.of_box((0, 0, 0.5), EYE, (0.01, 0.01, 0.01))]}


def at(x, y, z):
    return lambda: {"base_link": [Piece.of_box(MIDDLES["low"], EYE, HALF)], "wrist_link": [Piece.of_box((x, y, z), EYE, (0.01, 0.01, 0.01))]}


def test_reset_is_refused_by_a_finger_or_an_arm_in_the_way(path):
    m = scan_world.ScanModel(scan_world.load(path))

    def reset(arm, touching=()):
        return m.check(wire.CAUSE_RESET, 0, scan_world.NO_POSE, arm, set(touching), ["base_link"])[0]

    m.poses[0] = (0.6, 0.3, -0.175, 1.0, 0.0, 0.0, 0.0)
    assert reset(far) == wire.APPLIED
    assert reset(far, [("left_finger", 2)]) == wire.ARM_TOUCHING
    assert reset(far, [("right_finger", 0), ("left_finger", 3), ("wrist_link", 2)]) == wire.APPLIED  # the table, the post, no finger
    assert reset(at(*MIDDLES["low"])) == wire.OVERLAPS_ARM  # where it comes back, though it is away now
    assert reset(at(0.6, 0.3, -0.175)) == wire.APPLIED  # where it is now is no matter; and the pinned base is no matter


def test_placing_one_thing(path):
    m = scan_world.ScanModel(scan_world.load(path))

    def place(object_id, x, y, z, arm=far, touching=(), cause=wire.CAUSE_LAYOUT, q=(1.0, 0.0, 0.0, 0.0)):
        return m.check(cause, object_id, (x, y, z, *q), arm, set(touching))[0]

    assert place(4, 0.4, 0.1, -0.1755) == wire.APPLIED  # on the table: a hair into it is resting on it
    assert place(4, *MIDDLES["high"]) == wire.APPLIED  # on the other box
    assert place(4, 0.4, 0.1, -0.19) == wire.OVERLAPS_OBJECT  # in the table
    assert place(4, 0.26, 0.0, -0.15) == wire.OVERLAPS_OBJECT  # in the other box
    assert place(4, *MIDDLES["post"]) == wire.OVERLAPS_OBJECT
    assert place(4, 0.4, 0.1, -0.17, arm=at(0.4, 0.1, -0.17)) == wire.OVERLAPS_ARM
    assert place(4, 0.4, 0.1, -0.17, touching=[("wrist_link", 4)], cause=wire.CAUSE_HEADSET) == wire.ARM_TOUCHING
    assert place(4, 0.4, 0.1, -0.17, q=(2.0, 0.0, 0.0, 0.0)) == wire.INVALID_POSE
    assert place(4, 9.0, 0.1, -0.17) == wire.OUTSIDE_REGION
    assert place(3, 0.4, 0.1, -0.17) == wire.NOT_MOVABLE
    assert place(9, 0.4, 0.1, -0.17) == place(0, 0.4, 0.1, -0.17) == wire.UNKNOWN_OBJECT
    assert place(4, 0.4, 0.1, -0.17, cause=wire.CAUSE_PARK) == wire.NOT_MOVABLE


def test_a_thing_from_the_hand_stands_on_what_is_there(path):
    m = scan_world.ScanModel(scan_world.load(path))

    def put(object_id, x, y, z=0.1, arm=far, turn=0.0, touching=()):
        q = (math.cos(turn / 2), 0.0, 0.0, math.sin(turn / 2))
        outcome, i, pose = m.check(wire.CAUSE_HEADSET, object_id, (x, y, z, *q), arm, set(touching))
        assert pose[:2] == (x, y) and pose[3:] == pytest.approx(q)
        if outcome == wire.APPLIED:
            m.poses[i] = pose
        return outcome, pose[2]

    s = START[2]  # 'high' is held 1 mm above its pose
    assert put(4, 0.4, 0.1) == (wire.APPLIED, pytest.approx(-0.175 - s, abs=1e-6))  # the free table, whatever z the hand had
    assert put(4, 0.4, 0.1, z=-0.5)[1] == pytest.approx(-0.175 - s, abs=1e-6)
    assert put(4, 0.26, 0.01, turn=0.5)[1] == pytest.approx(-0.125 - s, abs=1e-6)  # on the other box, though it is not over its middle
    assert put(4, 0.5, -0.1)[1] == pytest.approx(-0.175 - s, abs=1e-6)
    assert put(2, 0.51, -0.1)[1] == pytest.approx(-0.125, abs=1e-6)  # onto the one that stood on it: the second of two moves sees the first
    assert put(4, 0.5, 0.1)[1] == pytest.approx(-0.175 - s, abs=1e-6)
    assert put(2, 0.5 + 2 * HALF[0] - 0.001, 0.1)[1] == pytest.approx(-0.175, abs=1e-6)  # 1 mm into its neighbour's side: beside it, not on it
    assert put(2, 0.5 + 2 * HALF[0] - 0.003, 0.1)[1] == pytest.approx(-0.125, abs=1e-6)  # 3 mm: on it
    assert put(4, *MIDDLES["post"][:2])[1] == pytest.approx(-0.125 - s, abs=1e-6)  # a fixed part carries too
    before = list(m.poses)
    assert put(4, 0.4, 0.1, arm=at(0.4, 0.1, -0.17))[0] == wire.OVERLAPS_ARM
    assert put(4, 0.4, 0.1, touching=[("wrist_link", 4)])[0] == wire.ARM_TOUCHING
    assert put(4, 9.0, 0.1)[0] == wire.OUTSIDE_REGION
    assert put(3, 0.4, 0.1)[0] == wire.NOT_MOVABLE  # a fixed part stays
    assert m.poses == before


def test_a_thing_goes_into_an_opening_only_where_the_pieces_leave_one(tmp_path):
    m = manifest()
    wall = 0.005  # an open bin: four walls and a bottom; 'high' (60 x 40 x 50 mm) fits into it
    m["part_meta"]["low"]["physics"]["pieces"] = [box((0.06, 0.05, wall / 2), (0, 0, -0.0225)), box((wall / 2, 0.05, 0.025), (0.0575, 0, 0)),
                                                  box((wall / 2, 0.05, 0.025), (-0.0575, 0, 0)), box((0.06, wall / 2, 0.025), (0, 0.0475, 0)),
                                                  box((0.06, wall / 2, 0.025), (0, -0.0475, 0))]
    model = scan_world.ScanModel(scan_world.load(write(tmp_path / "bin.tscan", m)))
    x, y, _ = MIDDLES["low"]
    up = (1.0, 0.0, 0.0, 0.0)
    assert model.set_down(1, (x, y, 0.0, *up))[2] == pytest.approx(-0.2 + wall + HALF[2] - START[2], abs=1e-6)  # on its bottom
    assert model.set_down(1, (x + 0.04, y, 0.0, *up))[2] == pytest.approx(-0.15 + HALF[2] - START[2], abs=1e-6)  # on its rim
    m["part_meta"]["low"]["physics"]["pieces"] = [box((0.06, 0.05, 0.025))]  # the same bin as one hull: closed, so on top of it
    model = scan_world.ScanModel(scan_world.load(write(tmp_path / "hull.tscan", m)))
    assert model.set_down(1, (x, y, 0.0, *up))[2] == pytest.approx(-0.15 + HALF[2] - START[2], abs=1e-6)


@pytest.mark.parametrize("seed", range(6))
def test_the_shifts_that_are_blocked_are_those_gap_finds(seed):
    rng = np.random.default_rng(seed)
    a, b = (Piece(rng.uniform(-0.05, 0.05, (12, 3)) + rng.uniform(-0.02, 0.02, 3)) for _ in range(2))
    for depth, span in zip((0.002, 0.0), scan_world.blocked(a, b, (0.002, 0.0))):
        for s in np.linspace(-0.15, 0.15, 61):
            deep = gap(a.moved(np.eye(3), np.array([0, 0, s])), b) < -depth
            assert deep == (span is not None and span[0] < s < span[1])


@pytest.mark.parametrize("seed", range(6))
def test_what_is_read_off_a_boxs_top_is_what_blocked_finds(seed):
    rng = np.random.default_rng(seed)
    a = Piece(rng.uniform(-0.03, 0.03, (12, 3)) + (0, 0, 0.05))
    lean = rng.uniform(-0.03, 0.03, 3)
    b = Piece.of_box((0, 0, 0), EYE, (0.1, 0.1, 0.02)).moved(scan_world.rotation((1.0, *lean)), np.array([0.01, 0.0, 0.0]))
    n = np.array([0.03, -0.02, 1.0]) / np.linalg.norm([0.03, -0.02, 1.0])
    quick, whole = scan_world.blocked_over(a, b, 0.002, n), scan_world.blocked(a, b, (0.002, 0.0), n)
    assert [q[1] for q in quick] == pytest.approx([w[1] for w in whole], abs=1e-6)
    assert scan_world.blocked_over(a.moved(np.eye(3), np.array([0.11, 0, 0])), b, 0.002, n) is None  # at its edge


class Bodies:
    """PhysX's bodies, without PhysX."""

    def __init__(self, n):
        self.p, self.q, self.v, self.calls = np.zeros((n, 3)), np.tile([1.0, 0, 0, 0], (n, 1)), np.ones((n, 6)), []

    def get_world_poses(self):
        return self.p, self.q

    def set_world_poses(self, positions, orientations, indices):
        self.calls.append(list(indices))
        self.p[list(indices)], self.q[list(indices)] = positions, orientations

    def set_velocities(self, linear, angular, indices):
        self.v[list(indices)] = np.hstack([linear, angular])

    def get_velocities(self):
        return self.v[:, :3], self.v[:, 3:]

    def set_enabled_rigid_bodies(self, enabled, indices):
        self.switched = getattr(self, "switched", []) + list(zip(indices, enabled))


def test_reset_over_the_wire_puts_everything_back_in_one_go(path):
    scan = scan_world.load(path)
    w = scan_world.ScanWorld(scan, "/robot", URDF)
    w.links = ["wrist_link", "left_finger"]
    w._bodies = Bodies(2)
    w._bodies.p += 5.0
    sent, seq = [], iter(range(1, 100))
    s = WorldServer(w, scan.sha256, scan.ids, lambda m, c: sent.append(m), lambda: next(seq), lambda m: None, 1000, 20, "test", clock_ns=lambda: 77)
    assert wire.decode_world_info(s.world_info()) == (scan.sha256, (2, 4))
    s.handle(wire.PLACE, wire.encode_place(1, 0, 19, wire.CAUSE_RESET, 0, scan_world.NO_POSE), "host")
    assert wire.decode_placed(sent[-1]) == (19, 0, wire.APPLIED, 1, scan_world.NO_POSE)
    assert w._bodies.calls == [[0, 1]] and not w._bodies.v.any() and not hasattr(w._bodies, "switched")
    assert np.allclose(w._bodies.p[1], np.add(MIDDLES["high"], START), atol=1e-6)
    s.publish(20, "host", False)
    sensed, _, revision, part, parts, objects = wire.decode_world(sent[-1])
    assert (sensed, revision, part, parts) == (77, 1, 0, 1)
    assert [o.id for o in objects] == [2, 4]
    for o, name in zip(objects, ("low", "high")):
        assert o.flags == 0 and o.pose == pytest.approx((*MIDDLES[name], 1, 0, 0, 0), abs=1e-6)
    assert wire.decode_sizes(sent[-2])[1] == [(2, 1.0), (4, 1.0)]
    assert w.resize(2, 1.25)[0] == w.resize(3, 1.25)[0] == wire.NOT_MOVABLE and w.resize(9, 1.25)[0] == wire.UNKNOWN_OBJECT


UP = (1.0, 0.0, 0.0, 0.0)
FIX, AWAY, BACK, ALONG = wire.CAUSE_CORRECTION, wire.CAUSE_TAKE_AWAY, wire.CAUSE_BRING_BACK, wire.CAUSE_KEPT_ALONG
LOW, HIGH = -0.175, -0.125 - START[2]  # where 'low' stands on the table, and 'high' on 'low'


def batch(m, *entries, arm=far, touching=(), moving=()):
    """The batch checked and, when it is accepted, carried out: (outcome, the thing that stopped it)."""
    before = list(m.poses), set(m.away)
    outcome, thing, found = m.check_batch([(c, i, (*p, *UP) if len(p) == 3 else p) for c, i, p in entries], arm, set(touching), set(moving))
    assert (list(m.poses), m.away) == before
    assert (outcome == wire.APPLIED) == (thing == 0) == bool(found)
    for c, i, p in found:
        m.poses[i] = p
        m.away = m.away | {i} if c == AWAY else m.away - {i}
    return outcome, thing


@pytest.fixture
def model(path):
    m = scan_world.ScanModel(scan_world.load(path))
    m.poses = [(0.25, 0.0, LOW, *UP), (0.25, 0.0, HIGH, *UP)]
    return m


def test_a_correction_slides_a_thing_and_sets_it_onto_what_is_there(model):
    for off in (0.0, 0.0079, -0.0079):  # the table is found from up to 8 mm above or below
        assert batch(model, (FIX, 4, (0.4, 0.06, LOW - START[2] + off))) == (wire.APPLIED, 0)
        assert model.poses[1][:3] == pytest.approx((0.4, 0.06, LOW - START[2]), abs=1e-6)
    assert batch(model, (FIX, 4, (0.26, 0.01, HIGH + 0.002))) == (wire.APPLIED, 0)  # back onto the other one
    assert model.poses[1][2] == pytest.approx(HIGH, abs=1e-6)
    assert batch(model, (FIX, 4, (*MIDDLES["post"][:2], HIGH))) == (wire.APPLIED, 0)  # a fixed part carries too


def test_a_reported_pose_may_lean_by_a_degree(model):
    a = math.radians(1.5) / 2  # its far edge is 1.6 mm up
    assert batch(model, (FIX, 4, (0.4, 0.1, LOW, math.cos(a), 0.0, math.sin(a), 0.0))) == (wire.APPLIED, 0)
    a = math.radians(12) / 2  # 12 mm up: it stands on an edge
    assert batch(model, (FIX, 4, (0.4, 0.1, LOW + 0.005, math.cos(a), 0.0, math.sin(a), 0.0))) == (wire.WOULD_FALL, 4)


def test_a_place_where_a_thing_cannot_stand_is_refused(model):
    x = 0.25 + HALF[0]  # the edge of what carries it
    assert batch(model, (FIX, 4, (x - 0.001, 0.0, HIGH))) == (wire.APPLIED, 0)
    assert batch(model, (FIX, 4, (x + 0.001, 0.0, HIGH))) == (wire.APPLIED, 0)  # within what a scan is good for
    assert batch(model, (FIX, 4, (x + 0.004, 0.0, HIGH))) == (wire.WOULD_FALL, 4)
    assert batch(model, (FIX, 4, (0.4, 0.1, LOW + 0.03))) == (wire.NOTHING_UNDER, 4)
    assert batch(model, (FIX, 4, (0.4, 0.1, LOW + 0.011))) == (wire.NOTHING_UNDER, 4)
    assert batch(model, (FIX, 4, (0.4, 0.1, LOW - 0.02))) == (wire.OVERLAPS_OBJECT, 4)  # in the table
    assert batch(model, (FIX, 4, (0.25 + 2 * HALF[0] - 0.01, 0.0, LOW))) == (wire.OVERLAPS_OBJECT, 4)  # 10 mm into its neighbour
    assert batch(model, (FIX, 4, (0.25 + 2 * HALF[0] - 0.001, 0.0, LOW))) == (wire.APPLIED, 0)  # 1 mm: beside it
    assert batch(model, (FIX, 4, MIDDLES["post"])) == (wire.OVERLAPS_OBJECT, 4)
    assert batch(model, (FIX, 4, (0.4, 0.1, LOW)), arm=at(0.4, 0.1, LOW)) == (wire.OVERLAPS_ARM, 4)
    assert batch(model, (FIX, 4, (0.4, 0.1, LOW)), touching=[("wrist_link", 4)]) == (wire.ARM_TOUCHING, 4)
    assert batch(model, (FIX, 4, (0.4, 0.1, LOW)), touching=[("wrist_link", 2)], moving=[0]) == (wire.APPLIED, 0)  # another one
    assert batch(model, (FIX, 4, (0.4, 0.1, LOW)), moving=[1]) == (wire.BUSY, 4)
    assert batch(model, (FIX, 4, (0.4, 0.1, LOW, 2.0, 0.0, 0.0, 0.0))) == (wire.INVALID_POSE, 4)
    assert batch(model, (FIX, 4, (0.4, 0.1, LOW)), (FIX, 4, (0.5, 0.1, LOW))) == (wire.INVALID_POSE, 4)
    assert batch(model, (FIX, 4, (9.0, 0.1, LOW))) == (wire.OUTSIDE_REGION, 4)
    assert batch(model, (FIX, 3, (0.4, 0.1, LOW))) == (wire.NOT_MOVABLE, 3)
    assert batch(model, (FIX, 9, (0.4, 0.1, LOW))) == (wire.UNKNOWN_OBJECT, 9)


def test_things_of_one_batch_are_checked_at_their_new_places(model):
    model.poses[1] = (0.4, 0.1, LOW - START[2], *UP)
    assert batch(model, (FIX, 2, (0.4, 0.1, LOW))) == (wire.OVERLAPS_OBJECT, 2)
    assert batch(model, (FIX, 2, (0.4, 0.1, LOW)), (FIX, 4, (0.25, 0.0, LOW))) == (wire.APPLIED, 0)  # they swap
    assert batch(model, (FIX, 4, (0.5, -0.1, LOW)), (FIX, 2, (0.51, -0.1, LOW))) == (wire.OVERLAPS_OBJECT, 2)  # both to one place
    assert batch(model, (FIX, 2, (0.5, -0.1, LOW)), (FIX, 4, (0.5, -0.1, HIGH))) == (wire.APPLIED, 0)  # one on the other
    assert batch(model, (FIX, 4, (0.3, 0.1, HIGH)), (FIX, 2, (0.3, 0.1, LOW))) == (wire.NOTHING_UNDER, 4)  # not from the bottom up


def test_a_stack_of_three_moves_as_one_batch(tmp_path):
    m = manifest()
    m["part_meta"]["flat0"] = copy.deepcopy(m["part_meta"]["low"])
    model = scan_world.ScanModel(scan_world.load(write(tmp_path / "a.tscan", m, before=1)))
    top, low, high = 1, 3, 5
    stack = [(FIX, low, (0.4, 0.1, LOW + 0.001)), (FIX, high, (0.402, 0.1, HIGH + 0.001)), (FIX, top, (0.404, 0.1, LOW + 0.102))]
    model.poses = [(0.25, 0.0, LOW + 0.1, *UP), (0.25, 0.0, LOW, *UP), (0.25, 0.0, HIGH, *UP)]
    assert batch(model, *stack) == (wire.APPLIED, 0)
    assert [p[2] for p in model.poses] == pytest.approx([LOW + 0.1, LOW, HIGH], abs=1e-6)
    assert batch(model, (FIX, low, (0.3, 0.1, LOW)), (FIX, high, (0.3, 0.1, HIGH)), (FIX, top, (0.34, 0.1, LOW + 0.1))) == (wire.WOULD_FALL, top)


def test_a_thing_taken_away_is_in_nobodys_way(model):
    assert batch(model, (AWAY, 4, scan_world.NO_POSE), touching=[("left_finger", 4)]) == (wire.ARM_TOUCHING, 4)
    assert batch(model, (AWAY, 2, scan_world.NO_POSE), (FIX, 4, (0.25, 0.0, LOW))) == (wire.APPLIED, 0)  # its place is taken at once
    assert [o.flags for o in model.objects()] == [wire.FLAG_PARKED, 0]
    assert batch(model, (BACK, 2, (0.25, 0.0, LOW))) == (wire.OVERLAPS_OBJECT, 2)
    assert batch(model, (FIX, 2, (0.4, 0.1, LOW))) == (wire.NOT_MOVABLE, 2)
    assert model.check(wire.CAUSE_HEADSET, 2, (0.4, 0.1, 0.0, *UP), far, set())[0] == wire.NOT_MOVABLE
    assert model.set_down(1, (0.25, 0.0, 0.0, *UP))[2] == pytest.approx(LOW - START[2], abs=1e-6)
    assert batch(model, (BACK, 2, (0.4, 0.1, LOW + 0.001))) == (wire.APPLIED, 0)
    assert [o.flags for o in model.objects()] == [0, 0]


def test_corrections_over_the_wire(path):
    scan = scan_world.load(path)
    w = scan_world.ScanWorld(scan, "/robot", URDF)
    w.arm.at = lambda values: far()
    b = w._bodies = Bodies(2)
    b.v[:] = 0
    w._put([0, 1], w.model.home)
    b.calls.clear()
    sent, seq = [], iter(range(1, 100))
    s = WorldServer(w, scan.sha256, scan.ids, lambda m, c: sent.append(m), lambda: next(seq), lambda m: None, 1000, 20, "test", clock_ns=lambda: 77)

    def ask(request, *entries):
        assert s.handle(wire.CORRECT, wire.encode_correct(1, 0, request, [(c, i, (*p, *UP)) for c, i, p in entries]), "host")
        return wire.decode_corrected(sent[-1])

    request, outcome, thing, revision, stands = ask(7, (FIX, 2, (0.4, 0.1, LOW + 0.001)), (FIX, 4, (0.4, 0.1, HIGH)))
    assert (request, outcome, thing, revision) == (7, wire.APPLIED, 0, 1) and b.calls == [[0, 1]] and not hasattr(b, "switched")
    assert [i for i, _ in stands] == [2, 4] and stands[0][1][:3] == pytest.approx((0.4, 0.1, LOW), abs=1e-6)
    held = b.p.copy()
    request, outcome, thing, revision, stands = ask(8, (FIX, 2, (0.5, 0.1, LOW)), (FIX, 4, (0.5, 0.1, 0.0)), (FIX, 9, (0.6, 0.1, LOW)))
    assert (outcome, thing, revision, len(stands)) == (wire.UNKNOWN_OBJECT, 9, 1, 2)
    assert ask(8, (FIX, 2, (0.5, 0.1, LOW)), (FIX, 4, (0.5, 0.1, 0.0)))[1:4] == (wire.NOTHING_UNDER, 4, 1)
    b.v[1, 0] = 0.1
    assert ask(9, (FIX, 4, (0.5, 0.1, LOW)))[1:3] == (wire.BUSY, 4)
    b.v[:] = 0
    assert np.array_equal(b.p, held) and b.calls == [[0, 1]]
    assert ask(10, (AWAY, 4, (0, 0, 0)))[1:4] == (wire.APPLIED, 0, 2) and b.switched == [(1, False)]
    b.p[1] = 77.0  # whatever PhysX says of a body that is switched off
    s.publish(20, "host", False)
    objects = wire.decode_world(sent[-1])[5]
    assert [o.flags for o in objects] == [0, wire.FLAG_PARKED] and objects[1].pose[0] == pytest.approx(0.4, abs=1e-6)
    s.handle(wire.PLACE, wire.encode_place(1, 0, 11, wire.CAUSE_RESET, 0, scan_world.NO_POSE), "host")
    assert b.switched == [(1, False)] and w.model.away == {1} and b.calls[-1] == [0]  # taken away it stays, and the other goes home
    assert b.p[0, :2] == pytest.approx((0.4, 0.1), abs=1e-6)
    assert ask(11, (BACK, 4, (0.5, 0.1, LOW)))[1] == wire.APPLIED and b.switched[-1] == (1, True)
    n = len(sent)
    s.world = None  # a bridge without a scan does not answer
    assert s.handle(wire.CORRECT, wire.encode_correct(1, 0, 12, [(FIX, 2, (*MIDDLES["low"], *UP))]), "host") and len(sent) == n


def test_the_arms_boxes_follow_its_joints():
    arm = scan_world.ArmShape(URDF)
    assert {"left_finger", "right_finger", "gripper_link"} <= {n for n, _ in arm.links}
    a, b = arm.at({}), arm.at({"base_yaw": math.pi / 2})
    p, q = a["wrist_link"][0].points, b["wrist_link"][0].points
    lift = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
    pivot = np.array(arm.joints["base_yaw"].xyz)
    assert np.allclose((p - pivot) @ lift.T + pivot, q, atol=1e-9)


def test_what_the_arm_touches_at_the_start(path):
    m = scan_world.ScanModel(scan_world.load(path))
    assert m.start_touches(far(), ["base_link"]) == []
    assert m.start_touches(at(*MIDDLES["post"])(), ["base_link"]) == ["base_link on low", "wrist_link on post"]


def test_a_friction_the_engine_has_differently_stops_the_start():
    wanted = (0.6, 0.5, 0.0)
    scan_world.wrong_friction("a_box", np.array([wanted, wanted], np.float32), wanted)
    with pytest.raises(RuntimeError, match="a_box has friction"):
        scan_world.wrong_friction("a_box", np.array([wanted, (0.5, 0.5, 0.0)], np.float32), wanted)


def test_only_the_robots_contacts_are_read_and_nothing_else_costs_anything():
    from types import SimpleNamespace as N

    from teleop_isaac.contacts import LOST, PERSIST

    names = {1: "/World/jetrover/left_finger", 2: "/World/Scan/Things/o1", 3: "/World/Scan/Fixed/table0", 4: "/World/jetrover/left_finger/pad", 5: "/World/Scan/Things/o1/p0"}
    asked = []

    def path_of(k):
        asked.append(k)
        return names[k]

    class Points(list):
        def __getitem__(self, s):
            assert s.start < 2, "the points of a thing on the table were read"
            return super().__getitem__(s)

    points = Points([N(impulse=(3.0, 4.0, 0.0), separation=0.002), N(impulse=(0.0, 0.0, 1.0), separation=-0.001), None])
    pair = dict(type="on", contact_data_offset=0, num_contact_data=2)
    report = [N(actor0=2, actor1=3, collider0=5, collider1=3, type="on", contact_data_offset=2, num_contact_data=1),
              N(actor0=2, actor1=1, collider0=5, collider1=4, **pair), N(actor0=1, actor1=2, collider0=4, collider1=5, type="off", contact_data_offset=0, num_contact_data=0)]
    paths = {}
    for _ in range(2):
        a, b = scan_world.robot_events(report, points, {"on": PERSIST, "off": LOST}, path_of, "/World/jetrover/", paths)
        assert (a.body0, a.body1, a.shape0, a.shape1, a.kind, a.impulse, a.separation) == (names[2], names[1], names[5], names[4], PERSIST, 6.0, -0.001)
        assert b.kind == LOST and b.separation == math.inf
    assert sorted(asked) == [1, 2, 3, 4, 5]


# --- a thing the scan never had


def added_file(tmp_path, name="new.tscan", half=(0.025, 0.025, 0.025), middle=(0.4, 0.1, LOW), **change):
    """A one-part file as RobotHost writes it, and its sha256."""
    sf = scan_world._scan_file()
    p = [c + s * h for signs in ((-1, -1, -1), (1, 1, 1), (1, -1, 1)) for c, s, h in zip(middle, signs, half)]
    m = {"physics": {"version": 1, "friction": {"static": 0.6, "dynamic": 0.5, "restitution": 0.0}},
         "part_meta": {"new": {"kind": "object", "physics": {"movable": True, "pieces": [box(half)], "mass_kg": 0.05, "com": [0, 0, 0]}}}}
    m.update(change)
    f = tmp_path / name
    sf.save(str(f), sf.Scan("new", 2_000_000_000_000, 2_000_000_000_000, [sf.Joint(2, "proximal", 3.0)],
                            [sf.Part("new", "new", "measured", p, [0, 0, 1] * 3, [0, 0] * 3, [0, 1, 2])], manifest=m))
    return str(f), hashlib.sha256(f.read_bytes()).digest()


def added_world(path):
    """A world whose stage is made up: bodies come and go in ``Bodies`` alone."""
    scan = scan_world.load(path)
    w = scan_world.ScanWorld(scan, "/robot", URDF)
    w.arm.at = lambda values: far()
    w._bodies = Bodies(2)
    w._bodies.v[:] = 0
    w._put([0, 1], w.model.home)
    w.body_paths = ["/low", "/high"]
    w.exchanged = []

    def add(index, pose):
        assert index == len(w.body_paths)
        b = w._bodies
        b.p, b.q, b.v = np.vstack([b.p, pose[:3]]), np.vstack([b.q, pose[3:]]), np.vstack([b.v, np.zeros(6)])
        w.body_paths.append(f"/new{index}")

    w._add_body, w._exchange, w._prepare = add, lambda index, pose: (w.exchanged.append(index), w._put([index], [pose])), lambda part, revision: iter(part.pieces)
    return w


def test_a_thing_is_added_corrected_taken_away_and_stays_after_reset(path, tmp_path):
    w = added_world(path)
    file, sha = added_file(tmp_path)
    before = w._bodies.p.copy()
    outcome, stopped, stands = w.add_thing(200, 1, (0.4, 0.1, LOW + 0.001, *UP), sha, file)
    assert (outcome, stopped) == (wire.APPLIED, 0) and np.array_equal(w._bodies.p[:2], before)
    assert stands[0][0] == 200 and w.scan.ids == [2, 4, 200] and w.model.added == {2: 1}
    assert [(o.id, o.flags) for o in w.read()] == [(2, 0), (4, 0), (200, 0)]
    assert w.correct([(FIX, 200, (0.5, 0.1, LOW, *UP))])[0] == wire.APPLIED and w._bodies.p[2][0] == pytest.approx(0.5)
    assert w.correct([(AWAY, 200, (0, 0, 0, *UP))])[0] == wire.APPLIED and w.model.away == {2}
    assert w.correct([(BACK, 200, (0.5, 0.1, LOW, *UP))])[0] == wire.APPLIED and not w.model.away
    w._bodies.calls.clear()
    assert w.place(wire.CAUSE_RESET, 0, scan_world.NO_POSE)[0] == wire.APPLIED
    assert not w.model.away and w._bodies.calls == [[0, 1, 2]] and w._bodies.p[2][0] == pytest.approx(0.5)
    assert w.correct([(AWAY, 200, (0, 0, 0, *UP))])[0] == wire.APPLIED
    assert w.place(wire.CAUSE_RESET, 0, scan_world.NO_POSE)[0] == wire.APPLIED and w.model.away == {2} and w._bodies.calls[-1] == [0, 1]


def test_reset_goes_to_the_homes(path):
    w = added_world(path)
    b = w._bodies

    def after_reset():
        b.v[:] = 0.3
        assert w.place(wire.CAUSE_RESET, 0, scan_world.NO_POSE)[0] == wire.APPLIED and not b.v.any()
        return [p.pose[:3] for p in w.read()]

    # Both corrected: that is where they go back to, whatever a hand or the arm did since.
    assert w.correct([(FIX, 2, (0.4, 0.1, LOW + 0.001, *UP)), (FIX, 4, (0.4, 0.1, HIGH, *UP))])[0] == wire.APPLIED
    stands = [p.pose[:3] for p in w.read()]
    assert w.place(wire.CAUSE_HEADSET, 4, (0.6, 0.1, 0.0, *UP))[0] == wire.APPLIED
    b.p[0] += (0.05, 0.03, 0.0)
    assert np.allclose(after_reset(), stands, atol=1e-6)
    # One refused changes no home, and one that only went along keeps its own.
    assert w.correct([(FIX, 2, (0.5, 0.1, 0.2, *UP))])[0] == wire.NOTHING_UNDER
    assert np.allclose(after_reset(), stands, atol=1e-6)
    assert w.correct([(FIX, 2, (0.5, 0.1, LOW, *UP)), (ALONG, 4, (0.5, 0.1, HIGH, *UP))])[0] == wire.APPLIED
    assert w.read()[1].pose[0] == pytest.approx(0.5, abs=1e-6)
    assert w.model.home[0][0] == pytest.approx(0.5) and w.model.home[1][0] == pytest.approx(0.4)
    # One thing alone goes to its home too, not to the pose in the message.
    assert w.correct([(FIX, 4, (0.6, 0.1, LOW, *UP))])[0] == wire.APPLIED
    assert w.place(wire.CAUSE_HEADSET, 4, (0.4, 0.2, 0.0, *UP))[0] == wire.APPLIED
    outcome, pose = w.place(wire.CAUSE_RESET, 4, (*MIDDLES["high"], *UP))
    assert outcome == wire.APPLIED and pose[:2] == pytest.approx((0.6, 0.1), abs=1e-6)
    # The arm in a home stops it; where a thing taken away stood, it does not.
    w.arm.at = lambda values: at(0.6, 0.1, LOW)()
    assert w.place(wire.CAUSE_RESET, 0, scan_world.NO_POSE)[0] == wire.OVERLAPS_ARM
    w.arm.at = lambda values: far()
    assert w.correct([(AWAY, 4, (0, 0, 0, *UP))])[0] == wire.APPLIED
    w.arm.at = lambda values: at(0.6, 0.1, LOW)()
    assert w.place(wire.CAUSE_RESET, 0, scan_world.NO_POSE)[0] == wire.APPLIED


def test_what_is_made_ready_is_spread_over_turns_and_the_change_is_the_last(path, tmp_path, monkeypatch):
    monkeypatch.setattr(scan_world, "PREPARE_NS", 0)
    w = added_world(path)
    w._prepare = lambda part, revision: iter(range(5))
    file, sha = added_file(tmp_path)
    work, turns = w.adding(200, 1, (0.4, 0.1, LOW, *UP), sha, file), 0
    while True:
        assert w.scan.ids == [2, 4] and w.model.revision == 0 and len(w._bodies.p) == 2
        try:
            next(work)
        except StopIteration as done:
            assert done.value[0] == wire.APPLIED
            break
        turns += 1
    assert turns == 6 and w.scan.ids == [2, 4, 200] and w.model.revision == 1


def test_the_next_shape_of_an_added_thing(path, tmp_path):
    w = added_world(path)
    file, sha = added_file(tmp_path)
    assert w.add_thing(200, 1, (0.4, 0.1, LOW, *UP), sha, file)[0] == wire.APPLIED
    low = LOW - 0.025  # the table
    flat, flat_sha = added_file(tmp_path, "flat.tscan", half=(0.03, 0.03, 0.01))
    assert w.add_thing(200, 1, (0.4, 0.1, low + 0.01, *UP), flat_sha, flat)[0] == wire.NOT_MOVABLE  # no higher revision
    assert w.add_thing(200, 2, (0.4, 0.1, 0.0, *UP), flat_sha, flat)[0] == wire.NOTHING_UNDER
    assert w.scan.things[2].pieces[0].box[2][2] == pytest.approx(0.025) and w.model.added == {2: 1} and not w.exchanged
    w._bodies.v[2, 0] = 0.1
    assert w.add_thing(200, 2, (0.4, 0.1, low + 0.01, *UP), flat_sha, flat)[0] == wire.BUSY
    w._bodies.v[:] = 0
    assert w.add_thing(200, 2, (0.4, 0.1, low + 0.01, *UP), flat_sha, flat)[0] == wire.APPLIED
    assert w.exchanged == [2] and w.model.added == {2: 2} and w.scan.things[2].pieces[0].box[2][2] == pytest.approx(0.01)


def test_the_next_shape_of_a_thing_that_a_hand_moved_keeps_its_home(path, tmp_path):
    w = added_world(path)
    file, sha = added_file(tmp_path)
    assert w.add_thing(200, 1, (0.4, 0.1, LOW, *UP), sha, file)[0] == wire.APPLIED
    flat, flat_sha = added_file(tmp_path, "flat.tscan", half=(0.03, 0.03, 0.01))
    quarter = (math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5))
    assert w.place(wire.CAUSE_HEADSET, 200, (0.55, 0.2, LOW, *quarter))[0] == wire.APPLIED
    # RobotHost asks for the next shape where the thing stands, moved by what is between the middles: 5 mm along its own x, 15 mm down.
    assert w.add_thing(200, 2, (0.55, 0.205, LOW - 0.015, *quarter), flat_sha, flat)[0] == wire.APPLIED
    assert w.place(wire.CAUSE_RESET, 0, scan_world.NO_POSE)[0] == wire.APPLIED
    assert np.allclose(w.read()[2].pose, (0.405, 0.1, LOW - 0.015, *UP), atol=2e-4)


class Engine:
    """PhysX as far as a change of the running stage goes: bodies by path, and views that all become invalid when a shape is deleted."""

    def __init__(self):
        self.bodies, self.shapes, self.valid, self.flushed = {}, set(), True, 0  # path -> [position, turn, velocity, on]

    def flush_changes(self):
        self.flushed += 1

    def copy(self, side, path):
        self.shapes |= {p for p in side.shapes if p.startswith(path)}
        if path in side.bodies:
            assert path not in self.bodies, "the body is in the stage already"
            for b in self.bodies.values():
                b[0], b[2] = np.zeros(3), np.zeros(6)  # as PhysX does: back to where the stage has them
            self.bodies[path] = [*side.bodies[path], np.zeros(6), True]

    def RemovePrim(self, path):  # noqa: N802
        self.valid = self.valid and path not in self.shapes
        self.shapes.discard(path)

    def GetSessionLayer(self):  # noqa: N802
        return None

    def GetPrimAtPath(self, path):  # noqa: N802
        return path

    def seen(self):
        """What the next step would see: the bodies that are on."""
        return {p for p, b in self.bodies.items() if b[3]}

    def view(self, paths):
        engine, paths = self, list(paths)

        def of(indices):
            assert engine.valid, "Simulation view object is invalidated"
            return [engine.bodies[paths[i]] for i in (range(len(paths)) if indices is None else indices)]

        class View:
            def get_world_poses(self):
                return np.array([b[0] for b in of(None)]), np.array([b[1] for b in of(None)])

            def get_velocities(self):
                v = np.array([b[2] for b in of(None)])
                return v[:, :3], v[:, 3:]

            def set_world_poses(self, positions, orientations, indices=None):
                for b, p, q in zip(of(indices), positions, orientations):
                    b[0], b[1] = np.array(p), np.array(q)

            def set_velocities(self, linear, angular, indices=None):
                for b, v, w in zip(of(indices), linear, angular):
                    b[2] = np.hstack([v, w])

            def set_enabled_rigid_bodies(self, enabled, indices):
                for b, on in zip(of(indices), enabled):
                    b[3] = on

        return View()


class SideStage:
    """The stage a body is written on before it is copied."""

    def __init__(self):
        self.bodies, self.shapes = {}, set()

    def GetPrimAtPath(self, path):  # noqa: N802
        from types import SimpleNamespace as N

        return N(GetAttribute=lambda name: N(Set=lambda v: self.bodies[path].__setitem__(0 if name.endswith("translate") else 1, np.array(v))))


@pytest.fixture
def running(path, monkeypatch):
    """A world whose bodies are an Engine's: ScanWorld's own adding and exchanging, with only USD's writing made up."""
    import sys
    from unittest import mock

    pxr, prims, engine = mock.MagicMock(), mock.MagicMock(), Engine()
    pxr.Gf.Vec3d = pxr.Gf.Quatd = lambda *v: v
    prims.RigidPrim = engine.view
    monkeypatch.setitem(sys.modules, "pxr", pxr)
    for name in ("isaacsim", "isaacsim.core", "isaacsim.core.experimental"):
        monkeypatch.setitem(sys.modules, name, mock.MagicMock())
    monkeypatch.setitem(sys.modules, "isaacsim.core.experimental.prims", prims)
    w = scan_world.ScanWorld(scan_world.load(path), "/robot", URDF)
    w.arm.at = lambda values: far()
    w._stage = w._physx_sim = w.engine = engine
    w._side_stage = SideStage
    w._bare_body = lambda side, path, part, pose: side.bodies.__setitem__(path, [np.zeros(3), np.array(UP)])
    w._collider = lambda side, path, piece, friction: side.shapes.add(path)
    w._copy, w._copy_materials = engine.copy, lambda side: None
    w.body_paths = ["/low", "/high"]
    for i, p in enumerate(w.body_paths):
        b = w.model.body_pose(i, w.model.home[i])
        engine.bodies[p] = [np.array(b[:3]), np.array(b[3:]), np.zeros(6), True]
    w._bodies = engine.view(w.body_paths)
    w.enable_contacts(["left_finger"], 0.001)
    return w


@pytest.mark.parametrize("away", [False, True])
def test_the_next_shape_is_a_new_body_and_no_view_is_lost(running, tmp_path, away):
    w, e = running, running.engine
    arm = e.view(["/low"])  # another view of the same simulation, as the arm's is
    file, sha = added_file(tmp_path)
    flat, flat_sha = added_file(tmp_path, "flat.tscan", half=(0.03, 0.03, 0.01))
    stands = (0.4, 0.1, LOW - 0.015, *UP)
    assert w.add_thing(200, 1, (0.4, 0.1, LOW, *UP), sha, file)[0] == wire.APPLIED
    rough = w.body_paths[2]
    if away:
        assert w.correct([(AWAY, 200, (0, 0, 0, *UP))])[0] == wire.APPLIED
    others = [e.bodies[p][0].copy() for p in w.body_paths[:2]]
    for revision in (2, 3):
        assert w.add_thing(200, revision, stands, flat_sha, flat)[0] == wire.APPLIED
        arm.get_velocities()  # raises when the views are invalid
        assert e.seen() == {"/low", "/high"} | (set() if away else {w.body_paths[2]})
    now = w.body_paths[2]
    assert w.scan.ids == [2, 4, 200] and len(w.body_paths) == 3 and now != rough and rough in e.bodies
    assert w.contact_tracker.objects[now] == 200 and rough not in w.contact_tracker.objects
    assert all(np.array_equal(e.bodies[p][0], x) for p, x in zip(w.body_paths, others))
    assert [o.flags for o in w.read()] == [0, 0, wire.FLAG_PARKED if away else 0] and w.read()[2].pose == pytest.approx(stands, abs=1e-4)
    # From here on the thing is the new body: brought back or corrected, moved by RESET, taken away.
    assert w.correct([(BACK if away else FIX, 200, (0.5, *stands[1:]))])[0] == wire.APPLIED
    assert e.seen() == {"/low", "/high", now} and e.bodies[now][0][0] == pytest.approx(0.5)
    e.bodies[now][0] += (0.05, 0.0, 0.0)
    assert w.place(wire.CAUSE_RESET, 0, scan_world.NO_POSE)[0] == wire.APPLIED and e.bodies[now][0][0] == pytest.approx(0.5)
    assert w.correct([(AWAY, 200, (0, 0, 0, *UP))])[0] == wire.APPLIED and e.seen() == {"/low", "/high"}


def test_what_is_not_added(path, tmp_path):
    w = added_world(path)
    file, sha = added_file(tmp_path)
    at = (0.4, 0.1, LOW, *UP)
    assert w.add_thing(200, 1, at, bytes(32), file)[:2] == (wire.BAD_PART, 200)
    assert w.add_thing(200, 1, at, sha, str(tmp_path / "none.tscan"))[:2] == (wire.BAD_PART, 200)
    bare, bare_sha = added_file(tmp_path, "bare.tscan", physics=None)
    assert w.add_thing(200, 1, at, bare_sha, bare)[0] == wire.BAD_PART
    text = tmp_path / "text.tscan"
    text.write_bytes(b"no scan")
    assert w.add_thing(200, 1, at, hashlib.sha256(b"no scan").digest(), str(text))[0] == wire.BAD_PART
    assert w.add_thing(5, 1, at, sha, file)[0] == wire.UNKNOWN_OBJECT  # an id of the scan's
    assert w.add_thing(200, 1, (0.4, 0.1, 0.1, *UP), sha, file)[:2] == (wire.NOTHING_UNDER, 200)
    w.arm.at = lambda values: {"tip": [scan_world.Piece.of_box((0.4, 0.1, LOW), np.eye(3), (0.01, 0.01, 0.01))]}
    assert w.add_thing(200, 1, at, sha, file)[0] == wire.OVERLAPS_ARM
    assert w.scan.ids == [2, 4] and len(w.model.poses) == 2 and not w.model.away and w._bodies.p.shape == (2, 3)


def test_an_added_thing_over_the_wire(path, tmp_path):
    w = added_world(path)
    file, sha = added_file(tmp_path)
    sent, seq = [], iter(range(1, 100))
    s = WorldServer(w, w.scan.sha256, w.scan.ids, lambda m, c: sent.append(m), lambda: next(seq), lambda m: None, 1000, 20, "test", clock_ns=lambda: 77)
    assert s.handle(wire.ADD_THING, wire.encode_add_thing(1, 0, 9, 200, 1, (0.4, 0.1, LOW, *UP), sha, file), "host") and not sent
    s.go_on()
    s.go_on()
    request, outcome, thing, revision, stands = wire.decode_corrected(sent[-1])
    assert (request, outcome, thing, revision, [i for i, _ in stands]) == (9, wire.APPLIED, 0, 1, [200])
    s.publish(20, "host", False)
    assert [o.id for o in wire.decode_world(sent[-1])[5]] == [2, 4, 200]
    assert list(wire.decode_world_info(s.world_info())[1]) == [2, 4]  # the scan's own
