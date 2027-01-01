"""New things and people (live.new) on the made-up table of test_live_state: what is put down, held, moved, and the arm's edge."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

import synth
from teleop_recon.live import new, report, run
from teleop_recon.live.view import Place, Scene
from test_live_state import BOX, CAN, EYES, H, K, W, World, part, shift

MUG = (0.42, -0.02, synth.TABLE_Z)
SIZE = (0.06, 0.05, 0.08)


class Bench(World):
    """World, with things in it that no scan knows."""

    def __init__(self, place=None):
        super().__init__(place)
        s = self.states.scene
        self.finder = new.New(Scene([part("table", synth.plane(y0=-0.2, y1=0.2), "support")] + s.parts[1:]))      # what lies beyond isn't table
        self.finder.scene = s

    def add(self, name, VF):
        self.truth.parts.append(part(name, VF, "unknown"))

    def tell(self, views, starts):
        return self.states.step(views, starts, self.finder.standing())

    def look(self):
        cams = [c for c in self.states.cams.values() if c.v.cam in self.states.unexplained]
        return self.finder.step(cams, self.states.unexplained, list(self.things.values()), self.states.t, self.states.sought(), self.states.placed_once(),
                                self.states.seen_standing)

    def see(self, n=1, **k):
        """The new things of n more reports, one list each."""
        out = []
        for _ in range(n):
            self.step(**k)
            found, self.person = self.look()
            out.append(found)
        return out

    def ready(self):
        assert not any(self.see(4)) and not self.person
        return self


class Looped(Bench):
    """Bench, with run.Loop itself handing on what the two say to each other."""

    def __init__(self, place=None):
        super().__init__(place)
        lp = self.loop = run.Loop.__new__(run.Loop)
        lp.states, lp.new, lp.person, lp.last, lp.finish, lp.eyes = self.states, self.finder, False, -np.inf, None, NS(view=lambda v: v)

    def tell(self, views, starts):
        things, self.found, _ = self.loop.step(views, starts)
        return things

    def look(self):
        return self.found, self.loop.person


def ids(reports):
    return [[x["new_id"] for x in r] for r in reports]


def inside(x, P, slack=0.003):
    V, F = np.array(x["hull"]["vertices"]), np.array(x["hull"]["faces"])
    n = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    return (P @ n.T - np.einsum("ij,ij->i", n, V[F[:, 0]])).max(1) < slack


def test_a_thing_put_down_is_new_within_a_second_and_a_half_and_its_hull_is_the_thing():
    w = Bench().ready()
    w.add("mug", synth.box(MUG, SIZE))
    r = w.see(12)
    first = next(i for i, x in enumerate(r) if x)
    assert first <= 6 and ids(r[first:]) == [[1]] * (12 - first) and not w.person
    x = r[-1][0]
    V, _ = synth.box(MUG, SIZE)
    assert len(x["points"]) <= report.MAX_POINTS and inside(x, V, 0.008).all()
    H_ = np.array(x["hull"]["vertices"])
    assert (H_.min(0) > V.min(0) - 0.008).all() and (H_.max(0) < V.max(0) + 0.008).all()
    assert abs(H_[:, 2].min() - synth.TABLE_Z) < 0.002                          # down to the table
    line = report.line("0", 0, {"left": 1}, 2, list(w.things.values()), r[-1])
    report.check(line)


def turned(deg, x, y, at=MUG):
    """A turn of a thing that stands at ``at`` about its own upright axis, then a push."""
    T, a = shift(x, y), np.radians(deg)
    T[:2, :2] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]
    T[:2, 3] += np.array(at[:2]) - T[:2, :2] @ at[:2]
    return T


def near(T, U, at=MUG):
    """How far a point of the thing at ``at`` is between two moves, m, and the turn between them, degrees."""
    p = np.r_[at, 1]
    return np.linalg.norm((np.array(T) @ p - U @ p)[:3]), np.degrees(new._angle(np.array(T), np.asarray(U)))


def placed(x, U, at=MUG, mm=5, deg=5):
    """One of the poses of a new thing's entry is the move U."""
    return any(d < mm / 1000 and a < deg for d, a in (near(T, U, at) for T in [x["pose"], *x["other_poses"]]))


def told(w, r):
    """The reports' entries, after they went through the format's check."""
    for x in r:
        report.check(report.line("0", 0, {"left": 1}, 2, list(w.things.values()), x))
    return r


def test_it_leaves_the_list_at_most_two_seconds_later_when_it_is_taken_away_and_nothing_brings_it_back():
    w = Bench().ready()
    w.add("mug", synth.box(MUG, SIZE))
    assert ids(w.see(8))[-1] == [1]
    w.take("mug")
    r = told(w, w.see(12))                                      # two reports see it gone; 5 are a second
    assert ids(r)[-1] == [] and ids(r[:3]) == [[1]] * 3
    assert all(x["state"] == "unsure" and "pose" not in x for v in r[2:] for x in v)
    w.put("mug", shift(0.0, 0.05))
    assert ids(w.see(8))[-1] == [2]                             # a number is not used again


@pytest.mark.parametrize("push", [(0, 0.0, 0.05), (28, 0.045, -0.03), (0, 0.015, 0.0), (0, -0.05, 0.10)])
def test_a_new_thing_that_is_pushed_keeps_its_number_and_is_in_every_report(push):
    w, U = Bench().ready(), turned(*push)
    w.add("mug", synth.box(MUG, SIZE))
    w.see(8)
    for f in (0.3, 0.6):                                        # on its way
        w.put("mug", turned(*(f * np.array(push))))
        assert ids(w.see()) == [[1]] or w.person                # a report with a person in it, which a large motion may be, takes nothing away
    w.put("mug", U)
    r = told(w, w.see(14))
    assert ids(r) == [[1]] * 14                                 # once, and never without it
    states = [x.get("state") for x, in r]
    assert "unsure" in states[:4] and states[-4:] == [None] * 4 and all(placed(x, U) for x, in r if "pose" in x)
    assert "pose" in r[-1][0] and abs(np.array(r[-1][0]["points"])[:, :2].mean(0) - (U @ np.r_[MUG, 1])[:2]).max() < 0.02      # its points are where it is
    w.put("mug", shift(0, -0.06) @ U)                           # and again: the move is from where it was first
    r = told(w, w.see(14))
    assert ids(r) == [[1]] * 14 and placed(r[-1][0], shift(0, -0.06) @ U)


def test_a_round_new_thing_keeps_its_number_and_seen_from_all_sides_it_says_that_its_turn_is_open():
    w, U = Bench().ready(), shift(0.0, 0.06)
    V, F = synth.cylinder(MUG, 0.03, 0.03, 0.08)
    w.add("tin", (V, F))
    assert ids(w.see(8))[-1] == [1]
    w.put("tin", U)
    x, = told(w, w.see(14))[-1]
    assert x["new_id"] == 1 and near(x["pose"], U)[0] < 0.005
    P = V[F].mean(1)
    m = new._fit(P, MUG[2], P @ U[:3, :3].T + U[:3, 3], MUG[2], np.eye(4))
    assert m.free_axis is not None and not m.others and near(m.T, U)[0] < 0.002 and near(m.T, U)[1] < 15       # turned as little as can be


def test_while_the_robot_hides_where_it_could_be_it_stays_but_not_for_good():
    w = Bench().ready()
    w.add("mug", synth.box(MUG, SIZE))
    w.see(8)
    w.take("mug")
    w.see(3)
    for c in EYES:
        w.robot[c][:] = True
    r = ids(w.see(65))
    assert r[:45] == [[1]] * 45 and r[-1] == []                 # 9 s, and gone after 12


def test_of_two_alike_the_one_that_was_moved_moves():
    w, other = Bench().ready(), (MUG[0], MUG[1] + 0.13, MUG[2])
    w.add("mug", synth.box(MUG, SIZE))
    w.see(8)
    w.add("mug2", synth.box(other, SIZE))
    assert ids(w.see(8))[-1] == [1, 2]
    w.put("mug", shift(-0.07, 0.0))
    r = told(w, w.see(14))
    assert all(sorted(x) == [1, 2] for x in ids(r))
    a, b = sorted(r[-1], key=lambda x: x["new_id"])
    assert placed(a, shift(-0.07, 0.0)) and "pose" not in b


def test_another_shape_that_is_put_down_instead_is_another_thing():
    w = Bench().ready()
    w.add("mug", synth.box(MUG, SIZE))
    w.see(8)
    w.take("mug")
    w.add("book", synth.box((MUG[0], MUG[1] + 0.06, MUG[2]), (0.09, 0.05, 0.03)))
    r = ids(w.see(14))
    assert r[-1] == [2] and all(len(x) for x in r)


def test_it_keeps_its_number_while_the_arm_is_in_front():
    w = Bench().ready()
    w.add("mug", synth.box(MUG, SIZE))
    w.see(8)
    for c in EYES:
        w.robot[c][:] = True
    assert ids(w.see(6)) == [[1]] * 6


def test_what_moves_is_no_new_thing():
    w = Bench().ready()
    w.add("mug", synth.box((0.30, -0.02, synth.TABLE_Z), SIZE))
    for i in range(12):
        w.put("mug", shift(0.012 * i, 0))
        assert not any(w.see())


def test_what_hangs_over_the_table_is_no_new_thing():
    w = Bench().ready()
    w.add("held", synth.box((MUG[0], MUG[1], synth.TABLE_Z + 0.10), SIZE))
    assert not any(w.see(12))


def test_what_reaches_in_from_outside_is_a_person_and_nothing_new():
    w = Bench().ready()
    x, y, z = MUG
    w.add("arm", synth.box((x, y - 0.17, z), (0.06, 0.36, 0.07)))
    assert not any(w.see(10)) and w.person
    w.take("arm")
    w.see(3)
    assert not w.person


def test_beside_the_robot_it_waits():
    w = Bench().ready()
    for c, T in EYES.items():                                   # the robot's mask ends just short of what stands out of it
        p = T[:3, :3] @ (np.array(MUG) + (0, 0, 0.03)) + T[:3, 3]
        u = int(K[0, 0] * p[0] / p[2] + K[0, 2])
        w.robot[c][:, u:] = True
    w.add("cable", synth.box(MUG, SIZE))
    assert not any(w.see(10))
    for c in EYES:
        w.robot[c][:] = False
    assert ids(w.see(8))[-1] == [1]


def test_a_known_thing_that_moved_is_not_new_while_it_is_missing():
    w = Bench(lambda *a, **k: None).ready()
    w.put(CAN, shift(0.0, 0.10))
    r = ids(w.see(13))
    assert not any(r)
    x, = w.see(8)[-1]                                           # nobody found it: something does stand there
    assert x["new_id"] == 1 and x["could_be"] == [CAN]
    w.states.place = lambda *a, **k: Place(shift(0.0, 0.10), 1.0, 0.5)
    r = [(w.things[CAN].state, len(x)) for _ in range(25) for x in w.see()]
    assert set(r) == {("gone", 1), ("unsure", 1), ("moved", 0)} # found: it isn't said twice, not even once (unsure: until a second look agrees)
    assert r == sorted(r, key=[("gone", 1), ("unsure", 1), ("moved", 0)].index)


class Slow:
    """A search beside the reports (``beside.Beside``) that is busy with other things until ``found`` is set: (its place or None,)."""
    dead, task, found = False, None, None

    def free(self):
        return self.task is None

    def ask(self, task, *_):
        self.task = task

    def answer(self):
        if self.task is None or self.found is None:
            return None
        task, self.task = self.task, None
        return task, self.found[0]


@pytest.mark.parametrize("step", [0.10, 0.03])                  # away from its place, and only a step, still partly over it
def test_a_known_thing_that_moved_is_not_new_while_the_search_has_not_answered(step):
    w = Bench().ready()
    w.states.beside = s = Slow()
    w.put(CAN, shift(0.0, step))
    assert not any(w.see(30))                                   # 6 s, twice as long as a missing thing is waited for else
    s.found = Place(shift(0.0, step), 1.0, 0.5),
    assert not any(w.see(10)) and w.things[CAN].state == "moved"


ON_MUG = shift(MUG[0] - 0.38, MUG[1] + 0.12)                    # the can where the mug stands


@pytest.mark.parametrize("bench", [Bench, Looped])
def test_a_missing_thing_is_never_found_in_a_new_one_that_stood_there_before(bench):
    w = bench(lambda *a, **k: Place(ON_MUG, 1.0, 0.5)).ready()
    w.add("mug", synth.box(MUG, SIZE))
    assert ids(w.see(8))[-1] == [1]
    w.take(CAN)
    w.add("other", synth.box((0.20, -0.12, synth.TABLE_Z), (0.13, 0.05, 0.03)))         # so that it is searched at all
    r = [(w.things[CAN].state, x) for _ in range(40) for x in told(w, w.see())]
    assert {s for s, _ in r[12:]} == {"gone"} and "moved" not in {s for s, _ in r}
    assert all(any(y["new_id"] == 1 and "state" not in y for y in x) for _, x in r)


def one_look_on_the_mug(bench, place):
    """The mug came after the can was last seen, so it may be the can, and one look found the can there. The next look: when ``found`` is set."""
    w = bench().ready()
    w.states.beside = s = Slow()
    w.take(CAN)
    w.see(3)
    w.add("mug", synth.box(MUG, SIZE))
    s.found = None,
    assert ids(w.see(25))[-1] == [1]
    s.found = place,
    for _ in range(50):
        assert ids(w.see()) == [[1]]
        if w.states.placed_once():
            break
    s.found = None
    assert w.states.placed_once()
    return w, s


def second_look(w, s, place):
    s.found = place,
    r = told(w, w.see(12))
    if place:
        assert w.things[CAN].state == "moved" and ids(r)[-1] == []
    else:
        assert w.things[CAN].state != "moved" and ids(r) == [[1]] * 12 and "state" not in r[-1][0]


@pytest.mark.parametrize("bench", [Bench, Looped])
@pytest.mark.parametrize("right", [False, True])
@pytest.mark.parametrize("off", [(0, 0), (0.02, 0), (-0.015, 0.015)])
def test_one_look_that_finds_a_missing_thing_in_a_new_one_does_not_take_that_off_the_list(bench, right, off):
    """Until a second look says so, 3 s later, it is listed."""
    place = Place(shift(*off) @ ON_MUG, 1.0, 0.5)
    w, s = one_look_on_the_mug(bench, place)
    r = told(w, w.see(16))
    assert w.states.placed_once() and ids(r) == [[1]] * 16 and {x.get("state") for x, in r[2:]} == {"unsure"}
    second_look(w, s, place if right else None)


@pytest.mark.parametrize("bench", [Bench, Looped])
@pytest.mark.parametrize("right", [False, True])
def test_nor_does_it_while_the_arm_hides_it_there(bench, right):
    place = Place(ON_MUG, 1.0, 0.5)
    w, s = one_look_on_the_mug(bench, place)
    w.see(2)
    for c in EYES:
        w.robot[c][:] = True
    for _ in range(5):
        x, = told(w, w.see())
        assert w.things[CAN].state == "hidden" and ids([x]) == [[1]] and not w.finder.rough()       # nor is it built as a thing of its own
    for c in EYES:
        w.robot[c][:] = False
    r = told(w, w.see(6))
    assert w.states.placed_once() and ids(r) == [[1]] * 6 and r[-1][0]["state"] == "unsure"
    second_look(w, s, place if right else None)


@pytest.mark.parametrize("bench", [Bench, Looped])
def test_what_is_seen_through_a_thing_that_one_look_placed_says_nothing_before_the_second_look(bench):
    w, s = one_look_on_the_mug(bench, Place(ON_MUG, 1.0, 0.5))
    w.see(2)
    w.states._look = (lambda look: lambda cams, k: "there" if w.states._once(k) else look(cams, k))(w.states._look)
    w.take("mug")
    r = told(w, w.see(14))
    assert w.states.placed_once() and ids(r) == [[1]] * 14 and {x.get("state") for x, in r} == {"unsure"}


@pytest.mark.parametrize("seen_by", [["left"], ["left", "right"]])
def test_a_step_of_a_known_thing_is_found_although_a_strip_of_it_was_listed_as_new(seen_by):
    w, T = Bench(lambda *a, **k: None), shift(-0.008, 0.012)
    w.eyes = seen_by
    w.ready()
    w.put(BOX, T)
    assert ids(w.see(20))[-1] == [1] and w.things[BOX].state == "there"
    w.states.place = lambda i, *a, **k: Place(T, 1.0, 0.5) if w.states.scene.parts[i].name == BOX else None
    r = w.see(20)
    assert w.things[BOX].state == "moved" and ids(r)[-1] == []


def test_what_the_search_does_not_find_is_new_and_so_it_is_when_the_search_has_ended():
    for ended in (False, True):
        w = Bench().ready()
        w.states.beside = s = Slow()
        w.put(CAN, shift(0.0, 0.10))
        assert not any(w.see(20))
        s.dead, s.found = ended, None if ended else (None,)
        x, = w.see(4)[-1]
        assert x["could_be"] == [CAN]


def test_a_new_thing_unlike_the_missing_one_is_just_new():
    w = Bench(lambda *a, **k: None).ready()
    w.take(CAN)
    w.add("board", synth.box(MUG, (0.13, 0.08, 0.03)))
    assert w.see(8)[-1][0]["could_be"] == []


def test_a_sheet_seen_from_one_side_gets_a_hull_with_some_thickness():
    y, z = (x.ravel() for x in np.mgrid[-0.03:0.03:9j, 0:0.08:9j])
    P = np.c_[np.full(81, 0.4), y, z]
    for hull, ok in ((report.convex(np.r_[P, P[:1] + (1e-5, 0, 0)]), False), (new._hull(P, 0.0), True)):
        line = report.line("0", 0, {"left": 1}, 2, [], [report.new_thing(1, P, hull)])
        if ok:
            assert 0.003 < np.ptp(hull[0][:, 0]) < 0.006 and report.check(line)
        else:
            with pytest.raises(report.ReportError, match="flat"):
                report.check(line)


@pytest.mark.parametrize("size, seen", [((0.008, 0.008, 0.05), False), ((0.05, 0.05, 0.006), False), ((0.03, 0.03, 0.03), True)])
def test_how_big_a_thing_must_be(size, seen):
    w = Bench().ready()
    w.add("bit", synth.box(MUG, size))
    assert any(w.see(10)) == seen


def test_two_parts_of_the_scan_that_left_together_may_be_one_thing():
    w = Bench(lambda *a, **k: None)
    for s in (w.truth, w.states.scene):                         # the handle and the head of one tool
        s.parts += [part("a", synth.box((0.40, -0.02, synth.TABLE_Z), (0.05, 0.05, 0.04))), part("b", synth.box((0.45, -0.02, synth.TABLE_Z), (0.05, 0.05, 0.04)))]
    w = _again(w)
    for n in "ab":
        w.put(n, shift(0.06, -0.10))
    assert not any(w.see(13))
    assert ids(w.see(8))[-1] == [1]


def _again(w):
    """The world with the things its scene has now."""
    from teleop_recon.live import state
    w.first = {c: w.clean(c) for c in EYES}
    w.rgb = {c: w.paint(c, 90) for c in EYES}
    w.rgb_ref = dict(w.rgb)
    w.states = state.States(w.states.scene, w.states.place)
    w.finder.scene = w.states.scene
    return w.ready()


def test_what_a_wrongly_placed_thing_leaves_uncovered_is_not_new():
    # found, but 15 mm short of it
    w = Bench(lambda i, v, scene, **k: Place(shift(0.0, 0.085), 1.0, 0.5) if scene.parts[i].name == CAN else None).ready()
    w.put(CAN, shift(0.0, 0.10))
    r = w.see(14)
    assert w.things[CAN].state == "moved" and not any(r)


def test_a_wire_standing_up_and_a_thin_sheet_are_no_new_things():
    w = Bench().ready()
    w.add("wire", synth.box((0.42, -0.02, synth.TABLE_Z), (0.009, 0.009, 0.12)))
    w.add("sheet", synth.box((0.42, 0.14, synth.TABLE_Z), (0.08, 0.06, 0.0085)))
    assert not any(w.see(9))


def test_it_may_hang_over_the_edge():
    w = Bench().ready()
    w.add("board", synth.box((0.42, -0.19, synth.TABLE_Z), (0.10, 0.14, 0.03)))        # 6 cm of it
    assert ids(w.see(10))[-1] == [1] and not w.person


@pytest.mark.parametrize("size, far", [((0.09, 0.06, 0.02), False), ((0.09, 0.06, 0.055), True)])
def test_a_flat_thing_is_no_thick_one_that_is_missing(size, far):
    w = Bench(lambda *a, **k: None).ready()                     # the can is 7 cm thick, however it lies
    w.take(CAN)
    w.add("bar", synth.box(MUG, size))
    r = w.see(22)
    assert (r[-1][0]["could_be"] == [CAN]) == far and any(r[6]) != far


def test_what_is_longer_than_a_missing_thing_is_from_corner_to_corner_is_not_that_thing():
    w = Bench(lambda *a, **k: None)
    for s in (w.truth, w.states.scene):
        s.parts.append(part("plate", synth.cylinder((0.42, -0.02, synth.TABLE_Z), 0.05, 0.05, 0.02)))
    w = _again(w)
    w.take("plate")
    w.add("board", synth.box((0.52, -0.10, synth.TABLE_Z), (0.11, 0.11, 0.02)))        # its sides would do
    assert w.see(8)[-1][0]["could_be"] == []


def test_a_crumb_may_be_a_piece_of_a_larger_missing_thing():
    w = Bench(lambda *a, **k: None).ready()
    w.take(CAN)
    w.add("piece", synth.box(MUG, (0.03, 0.03, 0.03)))
    r = w.see(22)
    assert not any(r[7]) and r[-1][0]["could_be"] == [CAN]      # nothing at first: the can may yet be found
    w = Bench(lambda *a, **k: None).ready()
    w.add("small", synth.box(MUG, (0.03, 0.03, 0.03)))         # nothing is missing: at once
    assert w.see(8)[-1][0]["could_be"] == []


def painted(w, c, name, colour):
    """Camera c's colour picture with that thing in one colour, or one colour left and right of its middle."""
    _, p, _ = w.truth.render(EYES[c], K, W, H)
    m = p == w.truth.index(name)
    left = m & (np.arange(W)[None] < np.median(np.nonzero(m)[1]))
    return np.where(left[..., None], np.uint8(colour[0]), np.where(m[..., None], np.uint8(colour[1]), w.rgb[c])).astype(np.uint8)


def test_a_new_thing_has_the_colour_of_every_point_as_the_camera_sees_it_red_first():
    w = Bench().ready()
    w.add("mug", synth.box(MUG, SIZE))
    red, blue = (200, 30, 20), (15, 40, 210)
    w.rgb = {c: painted(w, c, "mug", (red, blue)) for c in EYES}
    x = w.see(8)[-1][0]
    P, C = np.array(x["points"]), np.array(x["colours"])
    assert len(P) == len(C) and 100 < len(P) <= report.MAX_POINTS
    reddish = C[:, 0] > C[:, 2]
    assert 0.2 < reddish.mean() < 0.8
    right = 0
    for T in EYES.values():                             # a point is seen by one of the cameras: there its colour's side is the picture's
        _, p, _ = w.truth.render(T, K, W, H)
        mid = np.median(np.nonzero(p == w.truth.index("mug"))[1])
        u = (P @ T[:3, :3].T + T[:3, 3]) @ K.T
        right = right | ((u[:, 0] / u[:, 2] < mid) == reddish)
    assert right.mean() > 0.95
    assert (np.abs(C - red).max(1) < 2).sum() + (np.abs(C - blue).max(1) < 2).sum() > 0.9 * len(C)
    report.check(report.line("0", 0, {"left": 1}, 2, list(w.things.values()), [x]))


def test_a_new_thing_without_a_colour_picture_has_no_colours_until_there_is_one():
    w = Bench().ready()
    w.add("mug", synth.box(MUG, SIZE))
    pictures, w.rgb = {c: painted(w, c, "mug", ((200, 30, 20),) * 2) for c in EYES}, {c: None for c in EYES}
    x = w.see(8)[-1][0]
    assert "colours" not in x
    report.check(report.line("0", 0, {"left": 1}, 2, list(w.things.values()), [x]))
    w.rgb = pictures
    x = w.see(3)[-1][0]
    assert np.median(x["colours"], 0).tolist() == [200, 30, 20] and len(x["colours"]) == len(x["points"])


@pytest.mark.parametrize("robot", [False, True])
def test_a_point_that_the_colour_lens_sees_covered_has_its_neighbours_colour_not_that_of_the_thing_in_front(robot):
    """The colour lens is 3 cm beside the depth lens: over the edge of something green, the robot too, whose depth is taken out of the
    picture, the depth picture sees more of the red thing behind."""
    from teleop_recon.live.view import View
    K, T, h, w = np.array([[200.0, 0, 100], [0, 200, 60], [0, 0, 1]]), np.eye(4), 120, 200
    depth = np.where(np.arange(w) < 100, 0.3, 0.6)[None].repeat(h, 0).astype(np.float32)
    T[0, 3] = 0.03
    rgb = np.where((np.arange(w) < 100 + 200 * 0.03 / 0.3)[None, :, None], np.uint8([20, 160, 50]), np.uint8([200, 30, 20])).repeat(h, 0)
    v = View("left", 0.0, K, np.eye(4), depth, np.zeros((h, w), bool), depth, depth, rgb, rgb, K, T)
    if robot:
        v.robot_depth, v.depth = np.where(depth < 0.5, depth, np.inf), np.where(depth < 0.5, 0, depth)
    P = v.points(depth > 0.5)[0]
    covered = (P[:, 0] + 0.03) / 0.6 < 0.1
    C = new._colours(P, np.zeros(len(P), int), [v], {})
    assert 0.05 < covered.mean() < 0.5 and (C == [200, 30, 20]).all()
    P = v.points(depth < 0.5, depth)[0]
    assert (new._colours(P, np.zeros(len(P), int), [v], {}) == [20, 160, 50]).all()


@pytest.mark.parametrize("gain", [0.1, 3.0])
def test_colours_are_those_of_the_picture_in_the_light_the_scan_was_made_in(gain):
    """A camera that has just started, or a lamp: the picture is too dark or too bright for a while, before it is right and again after."""
    w = Bench().ready()
    w.add("mug", synth.box(MUG, SIZE))
    right = {c: painted(w, c, "mug", ((180, 90, 30),) * 2) for c in EYES}
    wrong = {c: np.clip(x * gain, 0, 255).astype(np.uint8) for c, x in right.items()}
    w.rgb = wrong
    x = w.see(8)[-1][0]
    assert abs(np.median(x["colours"], 0) - np.clip(np.multiply(gain, (180, 90, 30)), 0, 255)).max() < 2
    w.rgb = right
    x = w.see(3)[-1][0]
    assert np.median(x["colours"], 0).tolist() == [180, 90, 30] and len(x["colours"]) == len(x["points"])
    w.rgb = wrong
    assert all(y[0]["colours"] == x["colours"] for y in w.see(5))


@pytest.mark.parametrize("wrong", [lambda C: C[:-1], lambda C: [[256, 0, 0]] + C[1:], lambda C: [[-1, 0, 0]] + C[1:],
                                   lambda C: [[0.5, 0, 0]] + C[1:], lambda C: [c[:2] for c in C], lambda C: None])
def test_a_line_with_colours_that_are_not_its_points_is_refused(wrong):
    V, _ = synth.box(MUG, SIZE)
    x = report.new_thing(1, V, colours=np.arange(3 * len(V)).reshape(-1, 3))
    line = lambda x: report.line("0", 0, {"left": 1}, 2, [], [x])
    report.check(line(x))
    report.check(line({k: v for k, v in x.items() if k != "colours"}))              # a line from before there were any
    with pytest.raises(report.ReportError):
        report.check(line(dict(x, colours=wrong(x["colours"]))))


def test_colours_are_thinned_with_their_points():
    P = np.random.default_rng(0).random((3000, 3))
    x = report.new_thing(1, P, colours=np.round(P * 255))
    assert len(x["points"]) == len(x["colours"]) == report.MAX_POINTS
    assert np.abs(np.array(x["colours"]) - np.array(x["points"]) * 255).max() < 0.6


@pytest.mark.parametrize("wrong", [dict(state="there"), dict(state="unsure", pose=np.eye(4).tolist()), dict(error_mm=2.0), dict(pose=np.eye(4).tolist()),
                                   dict(pose=(2 * np.eye(4)).tolist(), other_poses=[], error_mm=2, error_deg=2, free_axis=None)])
def test_a_line_with_a_new_things_state_or_pose_that_the_format_does_not_have_is_refused(wrong):
    V, _ = synth.box(MUG, SIZE)
    x = report.new_thing(1, V, move=dict(T=shift(0.1, 0), others=[], error_mm=2, error_deg=2, free_axis=None))
    line = report.line("0", 0, {"left": 1}, 2, [], [x])
    report.check(line)
    report.check(dict(line, new=[report.unsure(x)]))
    with pytest.raises(report.ReportError):
        report.check(dict(line, new=[dict(report.new_thing(1, V), **wrong)]))


@pytest.mark.parametrize("bench", [Bench, Looped])
@pytest.mark.parametrize("at, size, could_be", [(MUG, SIZE, []), ((0.363, 0.08, synth.TABLE_Z), (0.024, 0.07, 0.06), [BOX])])
def test_an_unsure_thing_that_is_seen_in_its_place_holds_back_only_what_is_right_beside_it(bench, at, size, could_be):
    """What is beside it may be a strip of it, when it made a small step."""
    w = bench(lambda *a, **k: None).ready()
    w.states._look = (lambda look: lambda cams, k: "unsure" if k == 0 else look(cams, k))(w.states._look)
    w.add("new", synth.box(at, size))
    x, = w.see(25)[-1]
    assert w.things[BOX].state == "unsure" and x["could_be"] == could_be


def test_an_unsure_thing_that_is_not_seen_in_its_place_may_be_the_new_one():
    w = Bench(lambda *a, **k: None).ready()
    w.states._look = (lambda look: lambda cams, k: "unsure" if k == 0 else look(cams, k))(w.states._look)
    w.add("new", synth.box(MUG, SIZE))
    w.take(BOX)
    x, = w.see(25)[-1]
    assert w.things[BOX].state == "unsure" and x["could_be"] == [BOX]


def height(x):
    return np.ptp(np.array(x["hull"]["vertices"])[:, 2])


def crumb(w, at, size=0.016):
    """Something small over the thing at ``at``."""
    w.add("crumb", synth.box((at[0], at[1], at[2]), (size, size, size)))
    n = len(w.truth.parts) - 1
    return {c: w.truth.render(T, K, W, H)[1] == n for c, T in EYES.items()}


def test_one_stray_pixel_over_a_pushed_thing_leaves_its_number_and_its_height():
    w, U = Bench().ready(), shift(0.0, 0.05)
    w.add("mug", synth.box(MUG, SIZE))
    assert ids(w.see(8))[-1] == [1]
    w.put("mug", U)
    m = crumb(w, (MUG[0], MUG[1] + 0.05, MUG[2] + 0.28))
    y, x = (int(np.median(i)) for i in np.nonzero(m["left"]))
    m["left"][y, x] = False                                     # all of it that is measured
    r = told(w, w.see(14, miss=[lambda c, d: m[c]]))
    assert ids(r) == [[1]] * 14 and "pose" in r[-1][0] and height(r[-1][0]) < 0.10


def test_a_tall_thing_whose_middle_is_hidden_keeps_its_top():
    w = Bench().ready()
    w.add("tall", synth.box(MUG, (0.06, 0.05, 0.20)))
    band = {}
    for c, T in EYES.items():
        d, p, _ = w.truth.render(T, K, W, H)
        v, u = np.indices((H, W))
        X = (np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones((H, W))], -1) * d[..., None] - T[:3, 3]) @ T[:3, :3]
        z = X[..., 2] - synth.TABLE_Z
        band[c] = (p == len(w.truth.parts) - 1) & (z > 0.05) & (z < 0.11)
    w.robot["left"] = band["left"]                              # the arm for the one camera, no reading for the other
    x, = w.see(12, miss=[lambda c, d: band[c]])[-1]
    assert height(x) > 0.18


def test_an_outline_that_was_much_too_large_is_replaced():
    w = Bench().ready()
    w.add("mug", synth.box(MUG, SIZE))
    crumb(w, (MUG[0], MUG[1], MUG[2] + 0.17), 0.02)
    x, = w.see(8)[-1]
    assert x["new_id"] == 1 and height(x) > 0.15
    w.take("crumb")
    x, = w.see(4)[-1]
    assert x["new_id"] == 1 and height(x) < 0.10


def slow(every, turns=False):
    """A bench whose pictures come so far apart; turns: from one camera at a time."""
    w = Bench()
    w.every = every
    w.step(n=2)
    return w, lambda n: [x for k in range(n) for x in (setattr(w, "eyes", [list(EYES)[k % 2]] if turns else list(EYES)), *w.see())[1:]]


@pytest.mark.parametrize("every, turns", [(1.5, False), (3.0, False), (1.5, True)])
def test_a_new_thing_comes_once_however_slowly_the_pictures_come(every, turns):
    w, see = slow(every, turns)
    assert not any(see(4))
    w.add("mug", synth.box(MUG, SIZE))
    r = see(20)
    first = next(i for i, x in enumerate(r) if x)
    assert first <= (10 if turns else 5) and ids(r[first:]) == [[1]] * (20 - first)
    assert not any("state" in x for v in r for x in v) and abs(height(r[-1][0]) - SIZE[2]) < 0.008


@pytest.mark.parametrize("every", [1.5, 3.0])
def test_one_picture_without_it_doesnt_start_a_new_thing_again(every):
    w, see = slow(every)
    w.add("mug", synth.box(MUG, SIZE))
    hide = lambda c, d: np.ones_like(d, bool)
    see(3)
    w.see(miss=[hide])
    seen_before = [k.since for k in w.finder.tracks]
    assert seen_before and ids(see(6))[-1] == [1] and w.finder.tracks[0].since == seen_before[0]


@pytest.mark.parametrize("every", [1.5, 3.0])
def test_a_new_thing_that_is_pushed_keeps_its_number_with_slow_pictures(every):
    w, see = slow(every)
    w.add("mug", synth.box(MUG, SIZE))
    assert ids(see(8))[-1] == [1]
    w.put("mug", shift(0.0, -0.06))
    see(2)
    w.see(miss=[lambda c, d: np.ones_like(d, bool)])            # one picture shows nothing of it
    r = see(8)
    assert ids(r) == [[1]] * 8 and "state" not in r[-1][0]


@pytest.mark.parametrize("every", [0.2, 1.5, 3.0])
def test_what_holds_still_for_less_than_two_pictures_is_nothing_that_stands(every):
    """A hand or the gripper, here as large as the missing box: neither that nor anything new."""
    w, see = slow(every)
    w.add("hand", synth.box(MUG, (0.10, 0.07, 0.06)))
    w.take(BOX)
    for k in range(12):
        w.put("hand", shift(-0.03 * (k % 4), -0.02 * (k % 3)))
        assert see(1) == [[]] and w.things[BOX].state != "moved" and not w.finder.tracks
    assert not w.states.placed_once()


SCREEN, LONG = "screen", 0.014


def uncovered(every, longer, behind=None):
    """A bench whose scan had a screen in front of the box, which really is so much longer on that side than the scan has it, and maybe something
    behind it that the scan doesn't have at all. The screen is taken away after a few reports."""
    w = Bench()
    w.every = every
    z, screen = synth.TABLE_Z, synth.box((0.44, -0.05, synth.TABLE_Z), (0.18, 0.05, 0.24))
    w.truth.parts[w.truth.index(BOX)] = part(BOX, synth.box((0.30 + longer / 2, 0.07, z), (0.10 + longer, 0.16, 0.10)))
    w.add(SCREEN, screen)
    if behind:
        w.add("mug", synth.box(*behind))
    for c in EYES:
        w.first[c] = w.clean(c)
    known = {BOX: part(BOX, synth.box((0.30, 0.07, z), (0.10, 0.16, 0.10)))}
    w.states = type(w.states)(Scene([known.get(p.name, p) for p in w.states.scene.parts] + [part(SCREEN, screen)]))
    w.finder.scene = w.states.scene
    w.ready()
    w.take(SCREEN)
    return w


@pytest.mark.parametrize("every", [0.2, 1.5, 2.5])
def test_a_side_of_a_known_thing_that_the_scan_never_saw_is_no_new_thing_when_what_covered_it_leaves(every):
    w = uncovered(every, LONG)
    n = 12 if every > 1 else 40
    assert ids(w.see(n)) == [[]] * n and w.things[SCREEN].state == "gone" and w.things[BOX].state == "there"


def test_one_picture_that_reads_deeper_there_is_no_proof_that_the_place_was_empty():
    w = uncovered(0.2, LONG)
    w.see(2)
    w.off = 0.05
    w.see()
    w.off = 0.0
    assert ids(w.see(40)) == [[]] * 40 and w.things[BOX].state == "there"


@pytest.mark.parametrize("every", [0.2, 1.5])
def test_what_stood_behind_it_and_is_no_side_of_anything_is_new(every):
    w = uncovered(every, 0, ((0.42, 0.01, synth.TABLE_Z), (0.05, 0.04, 0.06)))
    assert ids(w.see(25))[-1] == [1]


@pytest.mark.parametrize("every", [0.2, 1.5])
def test_as_thin_a_thing_put_right_beside_it_once_the_place_was_seen_empty_is_new(every):
    w = uncovered(every, 0)
    assert not any(w.see(4))
    w.add("slab", synth.box((0.35 + LONG / 2 + 0.001, 0.07, synth.TABLE_Z), (LONG, 0.16, 0.10)))
    assert ids(w.see(25))[-1] == [1]
