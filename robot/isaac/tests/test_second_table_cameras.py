"""The second table's cameras (second_table_cameras.py): femtod's messages byte for byte, its rules, and a made-up physics drawn through the whole program."""
import json
import os
import signal
import socket
import struct
import subprocess
import sys
import threading
import time

import pytest

np = pytest.importorskip("numpy")
HERE = os.path.dirname(os.path.abspath(__file__))
ISAAC = os.path.dirname(HERE)
sys.path.insert(0, ISAAC)

import second_table_cameras as st  # noqa: E402
from teleop_isaac import wire  # noqa: E402

GOLDEN = json.load(open(os.path.join(ISAAC, "..", "femto", "golden", "femtod-depth-v1.json"), encoding="utf-8"))
MS = 1_000_000


def test_the_packing_is_femtods_byte_for_byte():
    for p in GOLDEN["pictures"]:
        assert st.pack_rvl(np.array(p["values"], np.uint16)).hex() == p["hex"]


def test_a_large_picture_comes_back_as_it_was():
    sys.path.insert(0, os.path.join(ISAAC, "..", "recon"))
    source = pytest.importorskip("teleop_recon.live.source")
    r = np.random.default_rng(1)
    d = np.where(r.random((512, 512)) < 0.3, 0, r.integers(1, 65536, (512, 512))).astype(np.uint16)
    d[:100], d[-3:] = 0, 0
    back = source.unpack_rvl(st.pack_rvl(d), d.size)
    assert np.array_equal(np.asarray(back).ravel(), d.ravel())


def test_the_header_is_the_golden_one():
    for v in GOLDEN["vectors"]:
        jpeg = b"j" * v["colorLen"]
        p = st.Picture(v["depthNs"], b"r" * v["depthLen"], v["receivedNs"], jpeg, (v["depthW"], v["depthH"]), (v["colorW"], v["colorH"]))
        p.seq = v["seq"]
        if jpeg:
            p.color_ns = v["colorNs"]
        assert p.message(v["askedNs"], v["sentNs"])[:80].hex() == v["hex"]


# ------------------------------------------------------------------------------------------------------------- the rules
@pytest.fixture
def camera(tmp_path_factory):
    folder = tmp_path_factory.mktemp("c")
    c = st.Camera(str(folder / "d.sock"), "left", 200 * MS, stuck_s=0.5)
    yield c
    c.close()


def give(c, ms, jpeg=b""):
    return c.give(st.Picture(ms * MS, st.pack_rvl(np.full((8, 4), ms, np.uint16)), ms * MS + 1, jpeg, (8, 4)))


class Client:
    def __init__(self, c, wait=2.0):
        self.s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.s.settimeout(wait)
        self.s.connect(c.path)

    def ask(self, near_ms=0):
        self.s.sendall(struct.pack("<Q", near_ms * MS))
        return self

    def read(self, n):
        b = b""
        while len(b) < n:
            more = self.s.recv(n - len(b))
            if not more:
                raise EOFError
            b += more
        return b

    def answer(self):
        h = st.HEADER.unpack(self.read(80))
        self.read(h[14] + h[15])
        return h[9] // MS

    def nothing(self, seconds=0.3):
        self.s.settimeout(seconds)
        try:
            return not self.s.recv(1) and False
        except socket.timeout:
            return True
        finally:
            self.s.settimeout(2.0)


def test_the_newest_picture_and_each_one_once(camera):
    give(camera, 1000), give(camera, 1200)
    c = Client(camera)
    assert c.ask().answer() == 1200
    c.ask()
    assert c.nothing()
    give(camera, 1400)
    assert c.answer() == 1400
    assert Client(camera).ask().answer() == 1400          # another connection starts anew


def test_a_named_moment_waits_for_its_picture(camera):
    give(camera, 1000), give(camera, 1200)
    c = Client(camera).ask(1400)
    assert c.nothing()
    give(camera, 1390)
    assert c.answer() == 1390
    d = Client(camera)
    assert d.ask(1190).answer() == 1200
    assert d.ask(1190).answer() == 1390                   # only newer ones than the last on this connection


def test_the_newest_request_replaces_a_waiting_one(camera):
    c = Client(camera).ask(9000)
    time.sleep(0.1)
    c.ask(1000)
    give(camera, 1000)
    assert c.answer() == 1000
    give(camera, 1200)
    assert c.nothing()                                    # the first request is gone


def test_a_picture_never_goes_back_in_time(camera):
    assert give(camera, 1000) and not give(camera, 1000) and not give(camera, 900)


def test_the_fifth_client_is_closed_and_a_place_comes_free(camera):
    give(camera, 1000)
    four = [Client(camera) for _ in range(4)]
    assert all(c.ask().answer() == 1000 for c in four)
    with pytest.raises((EOFError, OSError)):
        Client(camera).ask().answer()
    four[0].s.close()
    time.sleep(0.2)
    assert Client(camera).ask().answer() == 1000


def test_one_that_takes_nothing_is_put_out_and_holds_nobody_up(camera):
    stuck = Client(camera)
    stuck.s.sendall(struct.pack("<Q", 0))
    camera.give(st.Picture(1000 * MS, b"r" * 4_000_000, 1, b"", (8, 4)))
    began = time.monotonic()
    good = Client(camera, 5).ask()
    assert good.answer() == 1000 and time.monotonic() - began < 0.4
    time.sleep(1.2)
    assert camera.clients == 1


def test_status_and_nothing_else(camera, tmp_path_factory):
    give(camera, 1000, b"jpeg"), give(camera, 1250)
    control = st.Control(str(tmp_path_factory.mktemp("k") / "control.sock"), [camera], 5)
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    s.connect(control.path)
    f = s.makefile("rwb")
    f.write(b"status\nrecord 5\n"), f.flush()
    a, b = json.loads(f.readline()), json.loads(f.readline())
    s.close(), control.close()
    assert a["ok"] and a["cameras"][0]["depth"]["fps_measured"] == 4.0 and a["cameras"][0]["color"]["frames"] == 1 and a["cameras"][0]["state"] == "streaming"
    assert b["ok"] is False and b["error"] == "bad_request"
    assert not os.path.exists(control.path)


# ---------------------------------------------------------------------------------------------------- physics into pictures
def test_a_moment_is_the_newest_whole_world_with_the_joints_of_then():
    t = st.Tap()
    arm = lambda ns, q: t.take(wire.encode_state(1, ns, ns, 1, [(m, q, 0.0, 0.0) for m in st.MOTORS]))
    thing = lambda i, x: wire.ObjectPose(i, 0, (x, 0, 0, 1, 0, 0, 0))
    assert t.now() is None
    arm(100, 0.0), arm(200, 1.0)
    t.take(wire.encode_world(1, 150, 1, 1, 0, 2, [thing(1, 0.1)]))
    assert t.now() is None                                # half a world
    t.take(wire.encode_world(2, 150, 1, 1, 1, 2, [thing(2, 0.2)]))
    ns, q, poses = t.now()
    assert ns == 150 and q == pytest.approx([0.5] * 6) and poses[2][0] == pytest.approx(0.2) and set(poses) == {1, 2}
    t.take(wire.encode_world(3, 170, 2, 1, 0, 2, [thing(1, 0.3)]))
    assert t.now()[0] == 150                              # the next one is not whole yet


def test_a_thing_is_drawn_as_far_as_it_went():
    table = dict(parts=dict(a=dict(id=3, body="cup", T_ref=[0.3, 0.1, 0.0]), b="absent"))
    c = np.sqrt(0.5)
    turned = {3: (0.4, 0.1, 0.0, c, 0, 0, c)}             # 10 cm on, a quarter turn about its own middle
    T = st.Things(table).moved(turned)["cup"]
    assert T @ [0.3, 0.1, 0, 1] == pytest.approx([0.4, 0.1, 0, 1]) and T @ [0.35, 0.1, 0, 1] == pytest.approx([0.4, 0.15, 0, 1])
    assert np.allclose(st.Things(table).moved({})["cup"], np.eye(4))
    assert st.Things(table, beside=True).moved(turned)["cup"][0, 3] - T[0, 3] == pytest.approx(0.03)


def test_pictures_go_out_in_the_order_of_their_moments():
    o = st.Order()
    for k in (1, 2, 3):
        o.begin(k)
    assert o.end(2, "b") == [] and o.end(1, "a") == ["a", "b"] and o.end(3, None) == []


# ------------------------------------------------------------------------------------------------ the whole, with real pictures
SCENE = os.path.join(ISAAC, "scan_sets", "scenes", "practice-75.json")


@pytest.fixture(scope="module")
def drawn():
    pytest.importorskip("cv2"), pytest.importorskip("open3d"), pytest.importorskip("scipy")
    from second_table_pictures import Pictures

    try:
        p = Pictures(SCENE)
    except (OSError, KeyError) as e:
        pytest.skip(f"the recordings (DATA) or the scanned models are not on this machine: {e}")
    return [b.name for b in p.bodies if b.kind == "object"]


def test_the_quick_world_gives_the_pictures_of_the_recordings(drawn):
    from second_table_pictures import Moment, Pictures

    movable = drawn[:4]
    a, b = Pictures(SCENE, movable), Pictures(SCENE, movable, quick=False)
    q = np.asarray(a.streams["still", "left_depth"].q[0], float) + [0.3, 0.1, -0.1, 0, 0, 0]
    T = np.eye(4)
    T[:3, 3] = 0.05, -0.03, 0.02
    at = Moment(q, {n: T for n in movable})
    for s in st.SIDES:
        x, y = a.depth(s, at, 3).astype(int), b.depth(s, at, 3).astype(int)
        assert (x != y).sum() <= 20 and (x > 0).mean() > 0.3
        assert (np.abs(a.colour(s, at, 3).astype(int) - b.colour(s, at, 3)).max(-1) > 3).sum() <= 40


def test_what_rests_is_kept_and_only_drawn_where_it_was(drawn):
    """The physics trembles by micrometres. The quick pictures are the whole ones of the poses they kept, each within SAME_M of the true one."""
    from second_table_pictures import SAME_M, THING, Moment, Pictures

    movable, rng = drawn[:4], np.random.default_rng(5)
    a, b = Pictures(SCENE, movable, quick=False), Pictures(SCENE, movable)
    q0, rested = np.asarray(a.streams["still", "left_depth"].q[0], float), []
    for k in range(8):                          # the arm moves until 4; the first thing is pushed in 2 and 3, and lies from then on
        T = {n: np.eye(4) for n in movable}
        T[movable[0]][:2, 3] = np.array([0.05, -0.03]) * min(max(k - 1, 0), 2) / 2
        for M in T.values():
            M[:3, 3] += rng.normal(0, 2e-6, 3)
        at = Moment(q0 + np.r_[0.04 * min(k, 4), np.zeros(5)] + rng.normal(0, 1e-6, 6), T)
        for kind, much in ("depth", 20), ("color", 40):
            name, draw = f"left_{kind}", (lambda p: p.depth("left", at, k) if kind == "depth" else p.colour("left", at, k))
            y = draw(b).astype(int)
            shown = {**b._layers[name][0], **b.world.resting[name]}
            for n in movable:
                assert b.world.same(THING + n, shown[THING + n], T[n])
            a._links = (at.key(), shown)        # the whole picture of just these poses
            d = np.abs(draw(a).astype(int) - y).reshape(*y.shape[:2], -1).max(-1)
            assert (d > (0 if kind == "depth" else 3)).sum() <= much, (k, kind)
        rested.append((len(b.world.resting["left_color"]), b._layers["left_color"][0]))
    assert [n for n, _ in rested] == [0, 4, 3, 3, 4, 4, 4, 4] and rested[5][1] is rested[7][1] and SAME_M <= 1e-4


def test_the_program_draws_a_moving_thing_and_leaves_nothing(drawn, tmp_path_factory):
    sys.path.insert(0, os.path.join(ISAAC, "..", "recon"))
    source = pytest.importorskip("teleop_recon.live.source")
    d = tmp_path_factory.mktemp("w")
    json.dump(dict(parts={n: dict(id=i + 1, body=n, T_ref=[0, 0, 0]) for i, n in enumerate(drawn[:3])}), open(d / "table.json", "w"))
    p = subprocess.Popen([sys.executable, os.path.join(ISAAC, "second_table_cameras.py"), "--description", SCENE, "--table", str(d / "table.json"), "--tap", str(d / "tap"),
                          "--out", str(d / "cams"), "--ready", str(d / "ready"), "--workers", "4", "--colour-every", "3", "--picture-delay-ms", "100"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    stop, far = threading.Event(), [0.0]
    try:
        end = time.monotonic() + 120
        while not os.path.exists(d / "ready"):
            assert p.poll() is None and time.monotonic() < end, p.communicate()[0]
            time.sleep(0.1)

        def physics():
            s = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
            while not stop.wait(0.02):
                ns = time.monotonic_ns()
                try:
                    s.sendto(wire.encode_state(1, ns - MS, ns, 1, [(m, 0.0, 0.0, 0.0) for m in st.MOTORS]), str(d / "tap"))
                    s.sendto(wire.encode_world(1, ns, 1, 1, 0, 1, [wire.ObjectPose(i + 1, 0, (0, 0, far[0] * (i == 0), 1, 0, 0, 0)) for i in range(3)]), str(d / "tap"))
                except OSError:
                    pass
        threading.Thread(target=physics, daemon=True).start()
        c = Client(type("At", (), dict(path=str(d / "cams" / "depth-left.sock"))), 60)

        def picture():
            c.ask()
            h = st.HEADER.unpack(c.read(80))
            depth = np.asarray(source.unpack_rvl(c.read(h[14]), h[5] * h[6])).reshape(h[6], h[5]).astype(int)
            return h, depth, c.read(h[15])
        a = picture()
        b = picture()
        far[0] = 0.10
        moved_at, coloured = time.monotonic_ns(), 0
        while True:
            z = picture()
            coloured += z[2][:2] == b"\xff\xd8"
            if z[0][9] > moved_at + 50 * MS and coloured:
                break
        still, moved = (np.abs(a[1] - b[1]) > 60).sum(), (np.abs(z[1] - b[1]) > 60).sum()
        assert moved > still + 200                        # one thing hangs 10 cm higher, nothing else changed
        assert z[0][11] - z[0][9] > 0 and z[0][13] - z[0][11] >= 100 * MS - 5 * MS       # drawn after its moment, held 100 ms after that
    finally:
        stop.set()
        p.send_signal(signal.SIGTERM)
        said = p.communicate(timeout=30)[0]
    assert p.returncode == 0 and "stopped" in said, said
    assert sorted(os.listdir(d / "cams")) == [] and not os.path.exists(d / "tap")
