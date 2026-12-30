"""The finished part of a new thing (live.finish): the still made of live pictures, whose part is whose, and that it is followed afterwards."""
import hashlib
import threading
from types import SimpleNamespace as NS

import numpy as np
import pytest

import synth
from teleop_recon import recording, scan_file
from teleop_recon.live import beside, finish, report, run
from teleop_recon.live.run import Shot
from teleop_recon.live.view import Part, Place
from teleop_recon.urdf import MOTORS
from test_live_new import MUG, SIZE, Bench, ids
from test_live_state import CAN, EYES, K, shift

CAM = NS(t_depth=0.02, t_color=-0.01)
RIG = NS(rig=NS(cameras={c: CAM for c in EYES}), soft={c: True for c in EYES})


def shots(t, q=0.0, colour=True):
    return [Shot(c, t, np.full((6, 8), 900, np.uint16), np.full(len(MOTORS), q), 0.0, np.full((6, 8, 3), 80, np.uint8) if colour else None) for c in EYES]


def a_scan(**boxes):
    """{name: (box, meta)} as the build would leave them."""
    parts = []
    for name, (b, _) in boxes.items():
        V, F = synth.box(*b)
        V, F = V[F].reshape(-1, 3), np.arange(3 * len(F)).reshape(-1, 3)        # flat faces
        n = np.cross(V[1::3] - V[::3], V[2::3] - V[::3])
        N = np.repeat(n / np.linalg.norm(n, axis=1, keepdims=True), 3, 0)
        parts.append(scan_file.Part(name, name, "measured", V.ravel().tolist(), N.ravel().tolist(), [0.0] * (2 * len(V)), F.ravel().tolist()))
    return scan_file.read_scan(scan_file.write_scan(scan_file.Scan("s", 1, 1, [], parts, manifest=dict(part_meta={n: m for n, (_, m) in boxes.items()}))))


def finisher(tmp_path, scan, go=None):
    (tmp_path / "pair").mkdir()

    def build(folder, still, calib, pair, env):
        assert go is None or go.wait(20)
        return scan() if callable(scan) else scan
    return finish.Finish(RIG, "calib.json", str(tmp_path / "pair"), str(tmp_path), build=build)


def test_the_still_reads_back_as_the_pictures_were(tmp_path):
    finish.write_still(str(tmp_path), [shots(50 + 0.2 * n, 10.0 * n, n > 3) for n in range(7)], RIG)
    J = recording.Joints(str(tmp_path / "robothost.jlog"))
    for c in EYES:
        d, rgb = (recording.read_index(str(tmp_path / c), s, "global") for s in ("depth", "color"))
        assert np.allclose(d.t + CAM.t_depth, 50 + 0.2 * np.arange(7), atol=1e-6) and np.allclose(rgb.t + CAM.t_color, [50.8, 51, 51.2], atol=1e-6)
        assert (recording.read_depth(d.paths[3]) == 900).all() and J.covered(rgb.t + CAM.t_color).all()
    assert np.allclose(J(50.4)[0], 20)


def test_what_is_kept_or_stands_elsewhere_is_not_the_new_things(tmp_path):
    new, obj = (MUG, SIZE), dict(kind="object")
    s = a_scan(mug=(new, obj), known=(new, dict(obj, kept={})), far=(((0.6, 0.2, 0), SIZE), obj), table=(new, dict(kind="support")))
    f = finisher(tmp_path, s)
    V = synth.box(*new)[0]
    for n in range(8):
        f.see(shots(10 + 0.2 * n))
        assert f.ask({4: (10.0, V)}) == []                                      # too few pictures of it yet
    for n in range(8, 12):
        f.see(shots(10 + 0.2 * n))
    assert f.ask({4: (10.0, V), 5: (12.0, V + 1)}) == [4] and f.ask({5: (10.0, V)}) == []
    (name, file, sha, _), = f.answer(20)[4]
    data = (tmp_path / file).read_bytes()
    one = scan_file.read_scan(data)
    assert sha == hashlib.sha256(data).hexdigest() and [p.name for p in one.parts] == [name] == ["new4_mug"]
    assert one.manifest["part_meta"][name] == obj and f.answer() is None


def test_it_waits_for_the_pictures_the_build_needs(tmp_path):
    f, V = finisher(tmp_path, a_scan(mug=((MUG, SIZE), dict(kind="object")))), synth.box(MUG, SIZE)[0]
    for n in range(17):                                                         # a camera's colours come later than its depth
        f.see(shots(10 + 0.2 * n, colour=n >= 12))
        assert f.ask({1: (10.0, V)}) == ([1] if n == 16 else [])


def test_a_build_that_fails_leaves_the_rough_shape(tmp_path, capfd):
    f = finisher(tmp_path, lambda: 1 / 0)
    for n in range(12):
        f.see(shots(10 + 0.2 * n))
    f.ask({1: (0.0, synth.box(MUG, SIZE)[0])})
    assert f.answer(20) == {1: []} and "ZeroDivisionError" in capfd.readouterr().err


class Whole(Bench):
    """Bench, with the finished parts as run.Loop gets them; every report is checked."""

    def __init__(self, tmp_path, place, *boxes):
        super().__init__(place)
        self.go, self.line, self.own = threading.Event(), None, [p.name for p in self.states.scene.parts if p.kind == "object"]
        lp = self.loop = run.Loop.__new__(run.Loop)
        lp.states, lp.new, lp.person, lp.asked = self.states, self.finder, False, set()
        lp.finish = finisher(tmp_path, a_scan(**{f"p{i}": (b, dict(kind="object")) for i, b in enumerate(boxes)}), self.go)
        lp.eyes = NS(ref={c: (None, None, None) for c in EYES})

    def see(self, n=1):
        out = []
        for _ in range(n):
            found, = super().see()
            things, t = list(self.things.values()), int(self.t * 1e9)
            self.line = report.check(report.line("0", self.line["n"] + 1 if self.line else 0, {"left": t}, t + 1, things, found), self.own, self.line)
            self.loop._finish(shots(self.t), list(self.states.cams.values()))
            out.append(found)
        return out

    def built(self):
        self.go.set()
        self.loop.finish.thread.join(20)


def test_a_new_thing_from_its_rough_shape_to_a_thing_that_moves(tmp_path):
    where = [None]
    w = Whole(tmp_path, lambda *a, **k: where[0], (MUG, SIZE)).ready()
    w.add("mug", synth.box(MUG, SIZE))
    assert ids(w.see(16))[-1] == [1] and w.loop.finish.thread is not None       # and the reports go on while it is built
    w.built()
    assert ids(w.see(1)) == [[1]] and list(w.things) == w.own                   # it leaves one list as it comes into the other
    assert ids(w.see(6)) == [[]] * 6
    x = w.line["things"][-1]
    assert (x["part"], x["state"], x["new_id"], x["built"]["file"]) == ("new1_p0", "there", 1, "new1_p0.tscan")
    T = shift(0.0, 0.07)
    w.put("mug", T)
    where[0] = Place(T, 1.0, 0.5)
    assert ids(w.see(16))[-1] == [] and w.things["new1_p0"].state == "moved"    # and not a new one there
    w.take("mug")
    where[0] = None
    assert ids(w.see(10))[-1] == [] and w.things["new1_p0"].state == "gone" and w.line["things"][-1]["new_id"] == 1
    assert all(x.state == "there" for n, x in w.things.items() if n != "new1_p0")


def test_two_that_touch_get_ids_of_their_own(tmp_path):
    a, b = ((0.42, -0.05, synth.TABLE_Z), (0.06, 0.05, 0.08)), ((0.42, 0.0, synth.TABLE_Z), (0.06, 0.05, 0.05))
    w = Whole(tmp_path, None, a, b).ready()
    w.add("a", synth.box(*a))
    w.add("b", synth.box(*b))
    assert ids(w.see(16))[-1] == [1]
    w.built()
    assert ids(w.see(6))[-1] == []
    assert [(x["new_id"], x["state"]) for x in w.line["things"][-2:]] == [(1, "there"), (2, "there")]


@pytest.mark.parametrize("aside, lower", [(0.013, 0.014), (0.0, 0.03)])
def test_round_a_finished_part_that_is_not_quite_right_nothing_is_new(tmp_path, aside, lower):
    w = Whole(tmp_path, None, ((MUG[0], MUG[1] + aside, MUG[2]), (*SIZE[:2], SIZE[2] - lower))).ready()
    w.add("mug", synth.box(MUG, SIZE))
    w.see(16)
    w.built()
    assert ids(w.see(20))[-19:] == [[]] * 19 and w.things["new1_p0"].state == "there"


def test_a_build_that_finds_nothing_is_tried_once_more_with_more_pictures(tmp_path):
    w = Whole(tmp_path, None, ((0.1, 0.3, synth.TABLE_Z), SIZE)).ready()       # what it builds lies elsewhere
    w.add("mug", synth.box(MUG, SIZE))
    began, had = [], None
    for _ in range(110):
        w.see()
        th = w.loop.finish.thread
        if th is not None and th is not had:
            began.append(len(w.loop.finish.pairs))
            had = th
            w.built()
    assert len(began) == 2 and began[1] >= finish.AGAIN and ids([w.see()[0]]) == [[1]]


def test_what_could_be_a_missing_known_thing_gets_no_finished_part(tmp_path):
    w = Whole(tmp_path, lambda *a, **k: None, (MUG, SIZE)).ready()
    w.put(CAN, shift(0.0, 0.10))
    assert w.see(26)[-1][0]["could_be"] == [CAN] and w.loop.finish.thread is None


def names(i, views, scene, start=None):
    assert all(v.ref is not None for v in views)
    return [p.name for p in scene.parts]


def test_the_search_beside_knows_the_finished_part():
    w = Bench()
    w.see(1)
    s = w.states
    views = [c.v for c in s.cams.values()]
    b = beside.Beside(s.scene, names)
    try:
        assert b.free(60)
        b.ask(0, 1, views, s.scene, None)
        n = len(b.answer(20)[1])
        V, F = synth.box(MUG, SIZE)
        s.add(Part("new1_x", "object", V, F, np.zeros_like(V), np.eye(4)))
        for _ in range(2):
            b.ask(0, 1, views, s.scene, None)
            got = b.answer(20)[1]
            assert len(got) == n + 1 and got[-1] == "new1_x"
    finally:
        b.close()
