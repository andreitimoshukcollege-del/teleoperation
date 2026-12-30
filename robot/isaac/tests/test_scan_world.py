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
    assert w._bodies.calls == [[0, 1]] and not w._bodies.v.any()
    assert np.allclose(w._bodies.p[1], np.add(MIDDLES["high"], START), atol=1e-6)
    s.publish(20, "host", False)
    sensed, _, revision, part, parts, objects = wire.decode_world(sent[-1])
    assert (sensed, revision, part, parts) == (77, 1, 0, 1)
    assert [o.id for o in objects] == [2, 4]
    for o, name in zip(objects, ("low", "high")):
        assert o.flags == 0 and o.pose == pytest.approx((*MIDDLES[name], 1, 0, 0, 0), abs=1e-6)
    assert wire.decode_sizes(sent[-2])[1] == [(2, 1.0), (4, 1.0)]
    assert w.resize(2, 1.25)[0] == w.resize(3, 1.25)[0] == wire.NOT_MOVABLE and w.resize(9, 1.25)[0] == wire.UNKNOWN_OBJECT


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
