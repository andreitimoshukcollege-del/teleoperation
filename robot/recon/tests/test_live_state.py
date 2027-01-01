"""The states of known things (live.state) on a small made-up table: two cameras, noisy depth, things taken, moved and covered."""
import json

import numpy as np
import pytest

import synth
from teleop_recon.geom import look_at
from teleop_recon.live import report, run, state
from teleop_recon.live.view import Part, Place, Scene, View

W, H = 200, 150
K = np.array([[230.0, 0, 99.5], [0, 230.0, 74.5], [0, 0, 1]])
C = (0.35, 0.0, synth.TABLE_Z)
EYES = {"left": look_at((0.1, 0.5, 0.45), C), "right": look_at((0.65, -0.5, 0.45), C)}
BOX, CARD, CAN = "box", "card", "can"


def part(name, VF, kind="object"):
    V, F = VF
    A = V[F].reshape(-1, 3)                                      # flat shading: a normal for each corner of each triangle
    n = np.cross(A[1::3] - A[::3], A[2::3] - A[::3])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    return Part(name, kind, A, np.arange(len(A)).reshape(-1, 3), np.repeat(n, 3, 0), np.eye(4))


def table():
    z = synth.TABLE_Z
    return Scene([part("table", synth.plane(), "support"), part(BOX, synth.box((0.30, 0.08, z), (0.10, 0.07, 0.06))),
                  part(CARD, synth.box((0.45, 0.08, z), (0.11, 0.09, 0.006))), part(CAN, synth.cylinder((0.38, -0.12, z), 0.035, 0.035, 0.09))])


def shift(x, y):
    T = np.eye(4)
    T[:2, 3] = x, y
    return T


class World:
    """What really stands there (truth), and the cameras' pictures of it, five a second, or one every ``every`` seconds."""

    every = 0.2

    def __init__(self, place=None, blind=()):
        self.truth, self.blind, self.t, self.rng = table(), blind, 100.0, np.random.default_rng(1)
        self.robot = {c: np.zeros((H, W), bool) for c in EYES}
        self.rgb = {c: self.paint(c, 90) for c in EYES}
        self.first = {c: self.clean(c) for c in EYES}
        self.rgb_ref = dict(self.rgb)
        self.states = state.States(table(), place)
        self.off, self.eyes, self.added = 0.0, list(EYES), ()

    def clean(self, c):
        d, part_, _ = self.truth.render(EYES[c], K, W, H)
        for name in self.blind:                                 # depth doesn't see it
            d = np.where(part_ == self.truth.index(name), 0, d)
        return d

    def paint(self, c, grey):
        """The table's colours: a pattern on it, another on the card, brighter by grey."""
        _, p, _ = self.truth.render(EYES[c], K, W, H)
        r = np.random.default_rng(5)
        return np.where((p == self.truth.index(CARD))[..., None], r.integers(0, 120, (H, W, 3)) + grey, r.integers(60, 200, (H, W, 3))).astype(np.uint8)

    def step(self, cover=(), miss=(), n=1, starts=None):
        """cover, miss: functions of (camera, depth) giving the pixels where something is held in front, or that have no reading."""
        for _ in range(n):
            views = []
            for c, T in ((c, EYES[c]) for c in self.eyes):
                d = self.clean(c)
                d = np.where(d > 0, d + self.off + self.rng.normal(0, 0.001, d.shape), 0)
                for f in cover:
                    d = np.where(f(c, d), 0.35, d)
                for f in miss:
                    d = np.where(f(c, d), 0, d)
                d = np.where(self.robot[c], 5, np.where(self.rng.random(d.shape) < 0.03, 0, d))
                views.append(View(c, self.t, K, T, d.astype(np.float32), self.robot[c], self.first[c],
                                  np.full_like(self.first[c], 0.001), self.rgb[c], self.rgb_ref[c], K, T))
            self.t += self.every
            self.things = {x.part: x for x in self.tell(views, starts)}
        return {n: x.state for n, x in self.things.items()}

    def tell(self, views, starts):
        return self.states.step(views, starts, self.added)

    def over(self, name, grow=4):
        """The pixels round where a thing stood at first."""
        import cv2
        s = table()
        m = {c: cv2.dilate((s.render(T, K, W, H)[1] == s.index(name)).astype(np.uint8), np.ones((2 * grow + 1,) * 2, np.uint8)) > 0
             for c, T in EYES.items()}
        return lambda c, d: m[c]

    def take(self, name):
        self.truth.away.add(name)

    def put(self, name, T):
        self.truth.away.discard(name)
        self.truth.parts[self.truth.index(name)].T = T


ALL_THERE = {BOX: "there", CARD: "there", CAN: "there"}


def oracle(w, error_mm=1.0):
    """A place() that knows; None while the thing is away. asked: what it was asked for, and with which start."""
    w.asked = []

    def place(i, views, scene, start=None):
        w.asked.append((scene.parts[i].name, start))
        p = w.truth.parts[i]
        return None if p.name in w.truth.away else Place(p.T.copy(), error_mm, 0.5, explained=1.0)
    w.states.place = place
    return w


def test_nothing_moved_stays_there_while_the_arm_passes():
    w = World()
    assert w.step() == ALL_THERE
    for x in range(0, W, 12):
        for c in EYES:
            w.robot[c][:] = False
            w.robot[c][:, x:x + 45] = True
        assert set(w.step().values()) <= {"there", "hidden", "unsure"}
        assert w.step()[BOX] in ("there", "hidden")
    for c in EYES:
        w.robot[c][:] = False
    assert w.step() == ALL_THERE and not any(x.moving for x in w.things.values())


def test_a_thing_taken_away_is_gone_with_the_second_picture():
    w = World()
    w.step()
    w.take(BOX)
    assert w.step() == ALL_THERE                                # one picture alone isn't believed
    assert w.step() == dict(ALL_THERE, **{BOX: "gone"})
    assert w.step(n=5) == dict(ALL_THERE, **{BOX: "gone"})
    w.put(BOX, np.eye(4))
    assert w.step(n=2) == ALL_THERE


def housed(scene, eyes):
    """The scan with the cameras' own bodies in it: each eye is inside its own."""
    scene.parts += [part(f"rig_{c}", synth.box(np.linalg.inv(T)[:3, 3] - [0, 0, 0.04], (0.1, 0.1, 0.08)), "rig") for c, T in eyes.items()]
    return scene


def test_a_camera_never_sees_its_own_body():
    w = World()
    w.states = state.States(housed(table(), EYES), None)
    assert w.step() == ALL_THERE
    w.take(BOX)
    assert w.step(n=2) == dict(ALL_THERE, **{BOX: "gone"})


def test_missing_readings_are_no_evidence():
    w = World()
    w.step()
    w.take(BOX)
    s = w.step(miss=[w.over(BOX)], n=6)
    assert s[BOX] == "unsure" and s[CAN] == "there"


def test_what_is_in_front_hides():
    w = World()
    w.step()
    assert w.step(cover=[w.over(BOX)], n=6) == dict(ALL_THERE, **{BOX: "hidden"})
    for c in EYES:
        w.robot[c] = w.over(CAN)(c, None)
    assert w.step() == dict(ALL_THERE, **{CAN: "hidden"})


def test_a_thing_moved_and_moved_back():
    w = oracle(World())
    w.step()
    w.put(BOX, shift(-0.10, -0.15))
    assert w.step(n=2) == dict(ALL_THERE, **{BOX: "unsure"})      # one look
    assert np.allclose(w.states.found[0].T, shift(-0.10, -0.15)) and w.things[BOX].place is None and w.things[BOX].moving
    assert w.step(n=2) == dict(ALL_THERE, **{BOX: "moved"}) and len(w.asked) == 2       # another, 0.4 s later
    assert w.step(n=5) == dict(ALL_THERE, **{BOX: "moved"}) and not w.things[BOX].moving and len(w.asked) == 2
    w.put(BOX, shift(-0.10, 0.05))
    assert w.step(n=4)[BOX] == "moved" and np.allclose(w.things[BOX].place.T, shift(-0.10, 0.05))
    w.put(BOX, np.eye(4))
    assert w.step(n=3) == ALL_THERE
    assert np.allclose(w.states.scene.parts[1].T, np.eye(4))


def looks(w, *answers):
    """A place() that answers so, one after the other, and then always the last."""
    w.asked = []

    def place(i, views, scene, start=None):
        w.asked.append((scene.parts[i].name, i in {scene.index(n) for n in scene.away}))
        return answers[min(len(w.asked), len(answers)) - 1]
    w.states.place = place
    return w


def test_a_place_found_by_one_look_only_is_never_told():
    at = Place(shift(-0.10, -0.15), 1.0, 0.5)
    w = looks(World(), at, None)
    w.step()
    w.put(BOX, at.T)
    said = [w.step()[BOX] for _ in range(20)]
    assert "moved" not in said and said[2] == "unsure" and said[-1] == "gone"
    assert w.states.unexplained["left"].sum() > 100             # what stands there is still something not known


def test_two_looks_that_find_two_places_are_asked_a_third_time():
    at, other = Place(shift(-0.10, -0.15), 1.0, 0.5), Place(shift(-0.10, -0.10), 1.0, 0.5)
    w = looks(World(), other, at)
    w.step()
    w.put(BOX, at.T)
    said = [w.step()[BOX] for _ in range(20)]
    assert said[-1] == "moved" and np.allclose(w.things[BOX].place.T, at.T) and len(w.asked) == 3


def test_one_look_in_vain_after_a_find_is_not_the_end_of_it():
    at = Place(shift(-0.10, -0.15), 1.0, 0.5)
    w = looks(World(), at, None, at)
    w.step()
    w.put(BOX, at.T)
    said = [w.step()[BOX] for _ in range(8)]
    assert said[-1] == "moved" and "gone" not in said and len(w.asked) == 3


def test_a_place_a_little_off_is_put_right_by_two_later_looks():
    at, off = Place(shift(-0.10, -0.15), 7.0, 0.5), Place(shift(-0.087, -0.15), 7.0, 0.5)
    w = looks(World(), off, off, at)
    w.step()
    w.put(BOX, at.T)
    assert w.step(n=30)[BOX] == "moved" and np.allclose(w.things[BOX].place.T, at.T)


def test_a_turn_no_larger_than_its_own_error_is_no_move():
    """Something was put beside the box; the search then finds the box turned a little about its own middle."""
    a = np.radians(12)
    T = np.eye(4)
    T[:2, :2] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]
    T[:2, 3] = (np.eye(2) - T[:2, :2]) @ (0.30, 0.08)
    for deg, says in ((10.0, "there"), (1.0, "moved")):
        w = looks(World(), Place(T, 2.0, deg))
        w.step()
        w.put(CAN, shift(-0.02, 0.15))
        said = [w.step()[BOX] for _ in range(20)]
        assert len([x for x in w.asked if x[0] == BOX]) >= 2 and ("moved" in said) == (says == "moved")


def test_ends_that_either_look_leaves_open_are_kept():
    at = shift(-0.10, -0.15)
    half = at @ np.diag([-1.0, -1, 1, 1])
    half[:2, 3] += 2 * (np.array([0.30, 0.08]))                 # turned round its own middle
    w = looks(World(), Place(half, 1.0, 0.5, others=(at,)), Place(at, 0.9, 0.5))
    w.step()
    w.put(BOX, at)
    assert w.step(n=4)[BOX] == "moved" and np.allclose(w.things[BOX].place.T, at)
    assert len(w.things[BOX].place.others) == 1 and np.allclose(w.things[BOX].place.others[0], half)


def test_the_simulation_guesses_and_never_decides():
    w, T = oracle(World()), shift(-0.10, -0.15)
    assert w.step(n=8, starts={BOX: T, CAN: T}) == ALL_THERE and not w.asked
    w.put(BOX, T)
    assert w.step(n=4, starts={BOX: T, CAN: T})[BOX] == "moved" and w.asked[0][0] == BOX and w.asked[0][1] is T


def test_the_simulations_newest_line_not_later_than_the_pictures_counts(tmp_path):
    f = tmp_path / "starts.jsonl"
    line = lambda t, x: '{"time": %d, "poses": {"box": %s}}\n' % (t * 10 ** 9, shift(x, 0).tolist())
    f.write_text(line(1, 0.1) + line(3, 0.3))
    s = run.Starts(f)
    assert not s.at(0.5) and s.at(2.9)["box"][0, 3] == 0.1 and s.at(3.0)["box"][0, 3] == 0.3
    with f.open("a") as grows:                                  # the simulation goes on writing
        grows.write(line(4, 0.4) + line(5, 0.5)[:30])
        grows.flush()
        assert s.at(6)["box"][0, 3] == 0.4                      # half a line is none yet
        grows.write(line(5, 0.5)[30:])
        grows.flush()
        assert s.at(6)["box"][0, 3] == 0.5


def test_a_thing_that_slid_a_little():
    w = oracle(World())
    w.step()
    w.put(BOX, shift(0.02, -0.015))
    assert w.step(n=3)[BOX] != "moved"                          # found once
    assert w.step(n=2)[BOX] == "moved" and np.allclose(w.things[BOX].place.T, shift(0.02, -0.015))


def test_a_step_towards_the_camera_shows_only_beside_the_thing():
    w = World()
    w.eyes = ["left"]
    w.step()
    w.put(BOX, shift(-0.008, 0.012))
    assert w.step(n=4)[BOX] == "there"                          # its old place isn't seen empty
    assert oracle(w).step(n=3)[BOX] == "moved"


def test_a_step_found_elsewhere_each_time_is_none():
    w = World()
    at = iter(range(1, 99))
    w.states.place = lambda *a, **k: Place(shift(0.02 * next(at), 0), 1.0, 0.5)
    w.eyes = ["left"]
    w.step()
    w.put(BOX, shift(-0.008, 0.012))
    assert all(w.step()[BOX] in ("there", "unsure") for _ in range(20)) and next(at) > 3


def test_what_stands_out_beside_the_robot_is_the_robot():
    w = oracle(World())
    w.eyes = ["left"]
    w.step()
    w.put(BOX, shift(-0.008, 0.012))
    d0, d1 = w.first["left"], w.clean("left")
    w.robot["left"] = (d0 - d1 > 0.004) & (np.indices((H, W)).sum(0) % 6 == 0)        # the arm ends in the middle of it
    assert w.step(n=6)[BOX] == "there" and not w.asked


def test_a_place_within_its_error_is_no_move():
    w = oracle(World(), error_mm=30)
    w.step()
    w.put(BOX, shift(0.02, -0.015))
    assert w.step(n=7)[BOX] == "unsure" and w.states.scene.parts[1].T[0, 3] == 0


def test_a_small_step_counts_when_all_of_the_thing_is_measured_there():
    for explained, says in ((1.0, "moved"), (0.8, "unsure")):
        w = World()
        w.step()
        w.states.place = lambda *a, **k: Place(shift(0.02, -0.015), 15, 0.5, explained=explained)
        w.put(BOX, shift(0.02, -0.015))
        assert w.step(n=7)[BOX] == says


@pytest.mark.parametrize("name, really, told, wrong", [(BOX, (0.012, 0), (-0.16, -0.18), ("there", "unsure")), (CARD, None, (-0.15, 0), ("gone",))])
def test_one_place_for_a_thing_and_one_thing_in_a_place(name, really, told, wrong):
    """What isn't seen empty hasn't been left, however sure the finder is of a place far off; and nothing stands inside another thing."""
    w = oracle(World())
    w.step()
    w.take(name) if really is None else w.put(name, shift(*really))
    w.truth.parts.append(part("new", synth.box((0.2, -0.12, synth.TABLE_Z), (0.05, 0.05, 0.05))))      # something to look for the thing in
    right, asked = w.states.place, []
    w.states.place = lambda i, *a, **k: asked.append(i) or Place(shift(*told), 1.0, 0.5, explained=1.0)
    assert all(w.step()[name] in ("there", "unsure", "gone") for _ in range(15)) and w.step()[name] in wrong and asked
    if really:
        w.states.place = right
        assert w.step(n=40)[name] == "moved"


def test_a_thing_that_was_placed_is_placed_better_however_near():
    w = oracle(World(), error_mm=15)
    w.step()
    w.put(BOX, shift(0.12, 0))
    assert w.step(n=5)[BOX] == "moved"
    w.put(BOX, shift(0.14, -0.015))
    assert w.step(n=12)[BOX] == "moved" and abs(w.states.scene.parts[1].T[0, 3] - 0.14) < 0.001


def test_only_a_piece_left():
    w = World()
    w.step()
    p = w.truth.parts[1]
    p.V[:, 0] = np.minimum(p.V[:, 0], 0.30)                     # the half of it
    assert w.step(n=4) == dict(ALL_THERE, **{BOX: "unsure"})


def test_nearly_all_of_it_gone_is_not_all():
    w = World()
    w.step()
    p = w.truth.parts[1]
    p.V[:, 0] = np.minimum(p.V[:, 0], 0.262)                    # an eighth of it stands
    assert w.step(n=5) == dict(ALL_THERE, **{BOX: "unsure"})


def test_a_camera_that_was_bumped_says_nothing():
    w = oracle(World())
    w.step()
    w.off = 0.008
    w.take(CAN)
    assert set(w.step(n=4).values()) == {"unsure"} and not w.asked


def test_a_flat_thing_is_told_by_all_its_pixels():
    w = World()
    assert w.step(n=5)[CARD] == "there"
    w.take(CARD)
    assert w.step(n=2)[CARD] != "gone"
    assert w.step(n=4) == dict(ALL_THERE, **{CARD: "gone"})


def test_colours_where_depth_sees_nothing_of_it():
    w = World(blind=[CARD])
    for c in EYES:                                              # depth has the table round and under it
        w.first[c] = np.where(w.first[c] > 0, w.first[c], table_only(c))
    w.clean = lambda c: w.first[c]
    assert w.step(n=2) == ALL_THERE
    w.rgb = {c: np.where(w.over(CARD, 0)(c, None)[..., None], np.uint8([10, 20, 150]), x).astype(np.uint8) for c, x in w.rgb.items()}
    assert w.step(n=5) == dict(ALL_THERE, **{CARD: "unsure"})


def table_only(c):
    return table().render(EYES[c], K, W, H, only=(0,))[0]


def test_what_nothing_explains_is_kept():
    w = oracle(World())
    w.step(n=2)
    assert sum(m.sum() for m in w.states.unexplained.values()) == 0
    w.put(BOX, shift(-0.10, -0.15))
    w.truth.parts.append(part("new", synth.box((0.52, -0.1, synth.TABLE_Z), (0.05, 0.05, 0.05))))
    w.step(n=6)
    for c, m in w.states.unexplained.items():
        new = w.truth.render(EYES[c], K, W, H)[1] == 4
        assert (m & new).sum() > 0.6 * new.sum() and (m & ~new).sum() < 0.05 * new.sum()


def test_the_report_takes_what_the_states_say(tmp_path):
    w = oracle(World())
    out = report.Writer(tmp_path / "live.jsonl", "0" * 64, [BOX, CARD, CAN])
    for k in range(5):
        if k == 1:
            w.put(BOX, shift(-0.10, -0.15))
        w.step()
        ns = int(w.t * 1e9)
        out({"left": ns, "right": None}, ns + 10 ** 7, list(w.things.values()), joints=[(1, 0.5), (10, 1.0)])
    out.close()
    L = report.read(tmp_path / "live.jsonl")
    assert [d["things"][0]["state"] for d in L] == ["there", "there", "unsure", "unsure", "moved"]
    assert all(d["joints"] == [[1, 0.5], [10, 1.0]] and d["person"] is False and d["picture_time_local"] == d["picture_time"] for d in L)
    for bad in (dict(joints=[[1, 0.5], [1, 0.6]]), dict(joints=[[1, None]]), dict(person=None), dict(picture_time_local=1.5)):
        with pytest.raises(report.ReportError):
            report.check(dict(L[0], **bad))


def test_the_report_says_which_ends_and_which_new_things_are_open():
    half, box = np.diag([-1.0, -1.0, 1.0, 1.0]), synth.box((0, 0, 0), (0.05, 0.05, 0.05))[0]
    turned, file = Place(shift(0.1, 0), 1.0, 1.0, others=(half,)), ("new-1.tscan", "0" * 64)
    things = [report.Thing(BOX, "moved", 0.5, turned), report.Thing(CARD, "gone"), report.Thing("new-1", "there", new_id=1, built=file)]
    say = lambda things, new: report.line("0", 0, {"left": 1}, 2, things, new)
    good = report.check(json.loads(json.dumps(say(things, [report.new_thing(2, box, could_be=[CARD])]))), [BOX, CARD])
    assert good["things"][0]["other_poses"] == [half.tolist()] and good["things"][0]["error_deg"] == 1.0
    assert good["things"][2]["new_id"] == 1 and good["things"][2]["built"]["file"] == "new-1.tscan" and good["new"][0]["could_be"] == [CARD]
    report.check(dict(good, n=1), [BOX, CARD], good)
    for t, new in ((things, [report.new_thing(1, box)]), (things, [report.new_thing(2, box, could_be=[BOX])]),
                   (things[:2] + [report.Thing("new-1", "there")], []), (things[:2] + [report.Thing("new-1", "there", new_id=1)], []),
                   ([report.Thing(BOX, "moved", 0.5, Place(half, 1.0, 1.0, others=(half,)))] + things[1:], [])):
        with pytest.raises(report.ReportError):
            report.check(say(t, new), [BOX, CARD])
    with pytest.raises(report.ReportError):
        report.check(dict(say(things[:2], []), n=1), [BOX, CARD], good)


def test_a_thing_pushed_straight_back_is_looked_for():
    w = oracle(World())
    w.eyes = ["left"]
    w.step()
    w.put(CAN, shift(0.02, -0.05))                              # deeper than it was, and nothing of it is measured beside its old place
    old = w.over(CAN, 0)
    assert w.step(miss=[lambda c, d: ~old(c, d)], n=1)[CAN] == "there"
    w.states.place = lambda *a, **k: None
    w.step(miss=[lambda c, d: ~old(c, d)])
    assert w.states.unexplained["left"].sum() > 0.3 * old("left", None).sum()


def finds_at_last(w, blind=1):
    """An oracle that finds nothing the first times it is asked (blind: how often)."""
    know = oracle(w).states.place
    w.states.place = lambda i, *a, **k: know(i, *a, **k) if len(w.asked) >= blind else w.asked.append((w.truth.parts[i].name, None))
    return w


def arm_at(w, *places):
    """The robot stands before these places of the box, a little wider than the box."""
    import cv2
    s = table()
    for c, T in EYES.items():
        w.robot[c] = np.zeros((H, W), bool)
        for P in places:
            d = s.render(T, K, W, H, only=(1,), poses={1: P})[0]
            w.robot[c] |= cv2.dilate((d > 0).astype(np.uint8), np.ones((15, 15), np.uint8)) > 0


def test_a_moved_thing_is_not_gone_while_the_search_misses_it():
    w, T = finds_at_last(World()), shift(-0.10, -0.15)
    w.step()
    w.put(BOX, T)
    said = [w.step()[BOX] for _ in range(12)]
    assert "gone" not in said and said[-1] == "moved" and np.allclose(w.things[BOX].place.T, T)
    assert said.index("moved") <= 6                             # looked for again as soon as it stands still, not 1 and 2 s later


def test_a_moved_thing_that_no_search_finds_is_gone_at_last():
    w = finds_at_last(World(), 10 ** 9)
    w.step()
    w.put(BOX, shift(-0.10, -0.15))
    said = [w.step()[BOX] for _ in range(60)]
    n = said.index("gone")
    assert set(said[1:n]) == {"unsure"} and 3 <= n <= 10 and set(said[n:]) == {"gone"}        # looked for once more when it stood still


def test_a_thing_taken_away_beside_a_thing_that_was_new_before_is_gone_at_once():
    w = oracle(World())
    w.step()
    w.truth.parts.append(part("new", synth.box((0.52, -0.1, synth.TABLE_Z), (0.08, 0.07, 0.06))))
    w.step(n=8)
    w.take(BOX)
    assert w.step(n=2)[BOX] == "gone" and {w.step()[BOX] for _ in range(40)} == {"gone"}


@pytest.mark.parametrize("size, still", [((0.08, 0.07, 0.06), True), ((0.08, 0.07, 0.06), False), ((0.03, 0.025, 0.03), False)])
def test_a_thing_taken_away_while_another_comes_is_gone_within_two_seconds(size, still):
    """still: it stands there from then on; else it moves on and on: one as large as the box may be the box, but not for good."""
    w = oracle(World())
    w.step()
    w.take(BOX)
    w.truth.parts.append(part("new", synth.box((0.52, -0.1, synth.TABLE_Z), size)))
    said = []
    for k in range(60):
        if not still:
            w.put("new", shift(-0.03 * (k % 4), 0.02 * (k % 3)))
        said.append(w.step()[BOX])
    n = max(k for k, x in enumerate(said) if x != "gone")       # with nothing else new it is gone with the second picture
    assert n <= (45 if not still and size[0] > 0.05 else 10), said


def test_the_simulations_place_behind_the_arm_keeps_a_thing_and_not_for_good():
    w, T = oracle(World()), shift(-0.10, -0.15)
    w.step(starts={BOX: np.eye(4)})
    w.take(BOX)
    arm_at(w, T)
    said = [w.step(starts={BOX: T})[BOX] for _ in range(60)]
    n = said.index("gone")
    assert set(said[1:n]) == {"unsure"} and 35 <= n <= 45 and set(said[n:]) == {"gone"}


def test_something_new_where_the_simulation_has_a_thing_keeps_it_for_as_long_as_it_stands_there():
    """The search never says what it is. The search for new things hears "gone" as before, and waits for nothing."""
    w, T = finds_at_last(World(), 10 ** 9), shift(-0.10, -0.15)
    w.step(starts={BOX: np.eye(4)})
    w.put(BOX, T)
    said = [w.step(starts={BOX: T})[BOX] for _ in range(75)]    # 15 s: longer than any search is waited for
    assert set(said[1:]) == {"unsure"}, said
    assert w.states.known(list(w.things.values()))[0].state == "gone" and not w.states.sought()
    w.take(BOX)
    assert w.step(n=3, starts={BOX: T})[BOX] == "gone"          # with it goes the doubt


def test_something_new_elsewhere_than_the_simulation_has_a_thing_keeps_it_no_longer_than_before():
    w = finds_at_last(World(), 10 ** 9)
    w.step(starts={BOX: np.eye(4)})
    w.put(BOX, shift(-0.10, -0.15))
    said = [w.step(starts={BOX: shift(0.10, -0.2)})[BOX] for _ in range(60)]
    assert set(said[15:]) == {"gone"}, said


def test_the_simulations_place_seen_empty_keeps_nothing():
    w = oracle(World())
    w.step(starts={BOX: np.eye(4)})
    w.step(n=9, starts={BOX: shift(-0.10, -0.15)})              # it carries the thing no longer
    w.take(BOX)
    assert w.step(n=2, starts={BOX: shift(-0.10, -0.15)})[BOX] == "gone"
    w = oracle(World())
    w.step(starts={BOX: np.eye(4)})
    w.take(BOX)
    assert w.step(n=2, starts={BOX: np.eye(4)})[BOX] == "gone"  # it still has the thing where it was


def test_a_thing_the_arm_carries_and_puts_back_is_never_gone():
    """The gripper covers all of it, on its way and for a while after: only the simulation says where it is. It writes a line a second."""
    w = oracle(World())
    line = np.eye(4)
    w.step(starts={BOX: line})
    said = []
    for k in range(75):                                         # 15 s: up, held, down again, 12 mm beside its old place
        up = np.eye(4)
        up[2, 3] = 0.08 * np.clip(min(k / 10, (50 - k) / 10), 0, 1)
        end = shift(0.012, 0.0)
        now = up if k < 50 else end
        w.put(BOX, now)
        arm_at(w, *([now, up] if k < 62 else []))
        if k % 5 == 0:
            line = now
        said.append(w.step(starts={BOX: line})[BOX])
    assert "gone" not in said and said[-1] == "moved" and "unsure" in said, said


def test_what_the_scan_says_is_missing_is_known_to_the_search_for_new_things():
    """One thing, never two: while a moved thing is looked for, it is no new one; and one that is new waits no longer than for a thing said gone."""
    w = finds_at_last(World(), 10 ** 9)
    w.step()
    w.put(BOX, shift(-0.10, -0.15))
    w.step(n=3)
    known = w.states.known(list(w.things.values()))
    assert w.things[BOX].state == "unsure" and [x.state for x in known] == ["gone", "there", "there"] and w.states.sought() == {1}
    w.step(n=12)
    assert w.things[BOX].state == "gone" and not w.states.sought()


def test_a_thing_carried_faster_than_the_simulation_tells_is_not_gone():
    """The gripper covers it. The place the simulation tells is up to a second old, and seen empty."""
    w = oracle(World())
    w.step(starts={BOX: np.eye(4)})
    said = []
    for k in range(12):
        now = shift(0.0, -0.01 * min(k, 5) - 0.05 * max(k - 5, 0))              # slowly at first
        w.put(BOX, now)
        arm_at(w, now)
        if k % 5 == 0:
            line = now
        said.append(w.step(starts={BOX: line})[BOX])
    assert "gone" not in said and "unsure" in said, said


def test_a_moved_thing_that_a_hand_still_covers_is_not_gone():
    """So little of it shows that it may be anything: for a moment that is enough."""
    w, T = oracle(World()), shift(-0.10, -0.15)
    know, w.states.place = w.states.place, lambda *a, **k: None
    w.step()
    w.put(BOX, T)
    s = table()
    at = {c: s.render(E, K, W, H, only=(1,), poses={1: T})[0] > 0 for c, E in EYES.items()}
    few = {c: m & (np.cumsum(m).reshape(m.shape) > 0.2 * m.sum()) for c, m in at.items()}
    said = [w.step(miss=[lambda c, d: few[c]])[BOX] for _ in range(7)]
    w.states.place = know
    said += [w.step()[BOX] for _ in range(6)]
    assert "gone" not in said and said[-1] == "moved", said


ADDED = (0.52, -0.10, synth.TABLE_Z)
ONTO = shift(ADDED[0] - 0.30, ADDED[1] - 0.08)                  # the box where the added thing stands


def seen(at, size, since):
    """An added thing as the search for new ones tells of it: its top and one side, a point every 2 mm."""
    x, y, z = (np.arange(-s / 2, s / 2 + 1e-9, 0.002) for s in size)
    top, side = np.stack(np.meshgrid(x, y, [size[2]]), -1).reshape(-1, 3), np.stack(np.meshgrid(x, [size[1] / 2], z + size[2] / 2), -1).reshape(-1, 3)
    return np.concatenate([top, side]) + at, at[2], since


@pytest.mark.parametrize("off", [(0, 0), (0.02, 0), (-0.014, 0.014)])
def test_a_thing_taken_away_is_not_found_in_an_added_thing_that_stood_there_before(off):
    size, said = (0.05, 0.05, 0.05), {}
    for found in (None, Place(shift(*off) @ ONTO, 1.0, 0.5)):
        w = looks(World(), found)
        w.step()
        w.truth.parts.append(part("new", synth.box(ADDED, size)))
        w.added = [seen(ADDED, size, w.t)]
        w.step(n=8)
        w.take(BOX)
        w.truth.parts.append(part("other", synth.box((0.20, -0.12, synth.TABLE_Z), (0.06, 0.06, 0.06))))      # so that it is searched at all
        said[found is None] = [w.step()[BOX] for _ in range(40)]
        assert w.asked
    assert said[False] == said[True] and said[True][-1] == "gone", said
    n = said[True].index("gone")
    assert set(said[True][n:]) == {"gone"} and "moved" not in said[True]


@pytest.mark.parametrize("at, size, late", [(ADDED, (0.10, 0.07, 0.06), True), (ADDED, (0.10, 0.07, 0.06), False),
                                            ((ADDED[0], ADDED[1] + 0.068, ADDED[2]), (0.10, 0.07, 0.06), False)])
def test_a_find_is_right_in_an_added_thing_that_came_later_on_top_of_one_and_against_one(at, size, late):
    """late: it may be the box itself, which is said to be in its place for a picture or two after it left. On top and against it the find is 2 mm wrong, into the added thing."""
    w, T = World(), ONTO.copy()
    on = not late and at is ADDED
    T[2, 3] = 0.058 if on else 0
    w = looks(w, Place(T, 1.0, 0.5))
    w.step()
    if not late:
        w.truth.parts.append(part("new", synth.box(at, size)))
        w.added = [seen(at, size, w.t)]
    w.step(n=8)
    w.put(BOX, T)
    if late:
        w.added = [seen(at, size, w.states.lost[w.states.scene.objects.index(w.states.scene.index(BOX))].stood - 0.5)]
    assert w.step(n=12)[BOX] == "moved" and np.allclose(w.things[BOX].place.T, T)


def raised(T, z):
    T = T.copy()
    T[2, 3] += z
    return T


def test_a_thing_held_still_in_the_air_is_placed_only_where_it_is_set_down():
    w, at = oracle(World()), shift(-0.10, -0.15)
    w.step()
    w.put(BOX, raised(at, 0.08))
    said = [w.step()[BOX] for _ in range(8)]
    assert len(w.asked) >= 2 and "moved" not in said and w.states.found[0] is None and w.states.tries[0][0] == 0 and w.states.sought() <= {1}
    w.put(BOX, at)
    said += [w.step()[BOX] for _ in range(5)]
    assert "gone" not in said and said[-1] == "moved" and np.allclose(w.things[BOX].place.T, at)


def test_a_thing_held_in_the_air_for_good_is_gone_after_a_while_and_holds_nothing_back():
    w = oracle(World())
    w.step()
    w.put(BOX, raised(shift(-0.10, -0.15), 0.08))
    said = [w.step()[BOX] for _ in range(50)]
    assert said[-1] == "gone" and "moved" not in said and not w.states.sought()


def test_a_second_look_that_finds_the_thing_in_the_air_says_nothing_of_another_place():
    at = shift(-0.10, -0.15)
    up = raised(shift(0.15, -0.15), 0.10)                       # something else hangs there
    w, says = World(), [Place(T, 1.0, 0.5) for T in (at, up, at)]
    w.states.place = lambda i, *a, **k: says.pop(0) if i == 1 else None
    w.step()
    w.put(BOX, at)
    w.truth.parts.append(part("held", synth.box((0.45, -0.07, synth.TABLE_Z + 0.10), (0.10, 0.07, 0.06))))
    for _ in range(10):
        s = w.step()[BOX]
        assert w.states.found[0] is None or np.allclose(w.states.found[0].T, at)
    assert s == "moved" and not says


def test_a_second_look_at_a_thing_on_its_way_down_is_not_its_place():
    at = shift(-0.10, -0.15)
    w, says = World(), [Place(raised(at, z), 21.0, 7.0) for z in (0.040, 0.015, 0, 0)]     # the looks don't know its turn
    w.states.place = lambda i, *a, **k: says.pop(0) if i == 1 and says else None
    w.step()
    w.put(BOX, at)
    assert w.step(n=25)[BOX] == "moved" and np.allclose(w.things[BOX].place.T, at)


def forced(w, at, T):
    """The box stands at ``at``, and the live scan has it at T, where no camera ever measured it."""
    w.step()
    w.put(BOX, at)
    w.states.place = lambda *a, **k: None
    w.step(n=3)
    cams = list(w.states.cams.values())
    was = [c.keep() for c in cams]
    w.states._stand(cams, 0, Place(T, 1.0, 0.5))
    for c, x in zip(cams, was):
        c.undo(0, x)
        c.want[:] = False
        c.rebase()
    return oracle(w)


def test_a_wrong_place_in_the_air_is_let_go():
    at = shift(-0.10, -0.15)
    w = forced(World(), at, raised(at, 0.08))
    assert w.step(n=8)[BOX] == "moved" and np.allclose(w.things[BOX].place.T, at)


def test_a_place_a_little_off_whose_rim_is_seen_through_stays():
    at = shift(-0.10, -0.15)
    w = forced(World(), at, shift(-0.088, -0.15))
    w.states.place = lambda *a, **k: None
    n = w.states.changes[0]
    w.step(n=10)
    assert w.states.at[0] == "moved" and w.states.changes[0] == n


def test_a_thing_in_its_place_that_depth_never_saw_is_not_gone():
    w = World()
    w.take(BOX)                                                 # the cameras have always measured what is behind it
    w.first = {c: w.clean(c) for c in EYES}
    assert all(w.step()[BOX] != "gone" for _ in range(10))


def placed_once(w, at):
    """The box went to ``at``, and one look alone has found it there."""
    w.step()
    w.put(BOX, at)
    while not w.states.placed_once():
        w.step()
    return w


def test_a_look_without_a_reading_that_stays_is_no_look():
    """The thing stands where one look found it; then no reading there is the last picture's, and the search finds nothing."""
    at = shift(-0.10, -0.15)
    w = placed_once(oracle(World()), at)
    know, w.states.place = w.states.place, lambda *a, **k: None
    m = {c: w.truth.render(T, K, W, H, only=(1,))[0] > 0 for c, T in EYES.items()}
    said, clean = [], w.clean
    for k in range(20):
        w.clean = lambda c: clean(c) + np.where(m[c], 0.01 * (-1) ** k, 0)
        said.append(w.step()[BOX])
    assert w.states.placed_once() == [0] and set(said) <= {"unsure", "hidden"}, said
    w.clean, w.states.place = clean, know
    said += [w.step()[BOX] for _ in range(10)]
    assert "gone" not in said and said[-1] == "moved", said


@pytest.mark.parametrize("thing, drawn", [(CARD, shift(-0.20, -0.20)), (BOX, shift(-0.10, -0.15))])
def test_looks_in_vain_at_a_place_that_is_measured_still_end_it(thing, drawn):
    """Also for a flat thing: what lies behind it is hardly deeper."""
    w = looks(World(), Place(drawn, 1.0, 0.5), None)
    w.step()
    w.put(thing, drawn)
    assert [w.step()[thing] for _ in range(25)][-1] == "gone"


@pytest.mark.parametrize("every", [1.5, 3.0])
def test_a_moved_thing_is_found_however_slowly_the_pictures_come(every):
    w = oracle(World())
    w.every = every
    w.step()
    w.put(BOX, shift(-0.10, -0.15))
    said = [w.step()[BOX] for _ in range(8)]
    assert "gone" not in said and said[-1] == "moved" and np.allclose(w.things[BOX].place.T, shift(-0.10, -0.15)), said
    w.put(CAN, shift(0.02, -0.015))                             # a small step: its old place isn't seen empty
    said = [w.step()[CAN] for _ in range(8)]
    assert "gone" not in said and said[-1] == "moved", said


@pytest.mark.parametrize("every", [1.5, 3.0, 5.0])
def test_a_thing_that_one_look_placed_is_not_gone_when_the_pictures_get_slow(every):
    """The search is as the real one: it finds nothing where no reading is the last picture's."""
    w, at = World(), shift(-0.10, -0.15)
    know = oracle(w).states.place
    w.states.place = lambda i, views, *a, **k: know(i, views, *a, **k) if sum((v.depth > 0).sum() for v in views) > 1000 else None
    placed_once(w, at)
    w.every = every
    said = [w.step()[BOX] for _ in range(12)]
    assert "gone" not in said and said[-1] == ("moved" if every < state.OLDEST_S else "unsure"), said


def test_a_thing_taken_away_is_gone_in_the_end_with_slow_pictures_and_unsure_with_too_slow_ones():
    for every, end in (1.5, "gone"), (3.0, "gone"), (5.0, "unsure"):
        w = oracle(World())
        w.every = every
        w.step(n=2)
        w.take(BOX)
        said = [w.step()[BOX] for _ in range(12)]
        assert said[2:] == [end] * 10 and w.things[CAN].state == "there", (every, said)
    w.every = 0.2
    assert w.step(n=2)[BOX] == "gone"


def test_what_was_gone_stays_gone_through_a_long_gap():
    w = oracle(World())
    w.step()
    w.take(BOX)
    assert w.step(n=2)[BOX] == "gone"
    w.every = 6.0
    assert {w.step()[BOX] for _ in range(4)} == {"gone"}


@pytest.mark.parametrize("every, looks_", [(0.2, 2), (2.5, 4)])
def test_a_place_that_fits_outlives_more_looks_in_vain_when_the_pictures_are_slow(every, looks_):
    """The search may find that two places fit alike, again and again. It ends all the same: else a thing in another's place stays for ever."""
    w = placed_once(oracle(World()), shift(-0.10, -0.15))
    asked = []
    w.states.place = lambda i, *a, **k: asked.append(i) and None
    w.every = every
    while w.states.placed_once():
        w.step()
    assert len(asked) == looks_ and w.step()[BOX] in ("unsure", "gone")
