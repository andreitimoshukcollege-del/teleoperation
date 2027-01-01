"""The second pass's doubt and choice (teleop_recon.second: case, explain, fit) on a made-up table: boxes, seen by two fixed cameras
and the arm's, no recording and no network."""
import datetime
import types

import numpy as np
import pytest

from teleop_recon import scan_file
from teleop_recon.prim import PinView
from teleop_recon.second import case as cases, explain, fit, state, whole
from test_second_state import without_the_mark

K, W, H = np.array([[320.0, 0, 160], [0, 320.0, 120], [0, 0, 1]]), 320, 240
PLANE = np.array([0, 0, 1.0]), 0.0


def box(at, size, turn=0.0, n=6):
    """(V, F) of a box standing at (x, y), each side cut into n x n x 2 triangles."""
    V, F, g = [], [], np.linspace(-.5, .5, n + 1)
    a, b = [q.ravel() for q in np.meshgrid(g, g)]
    i = np.arange((n + 1) ** 2).reshape(n + 1, n + 1)
    p, q, r, s = i[:-1, :-1].ravel(), i[:-1, 1:].ravel(), i[1:, :-1].ravel(), i[1:, 1:].ravel()
    for k in range(3):
        for side in (-.5, .5):
            P = np.zeros((len(a), 3))
            P[:, k], P[:, (k + 1) % 3], P[:, (k + 2) % 3] = side, a, b
            f = np.concatenate([np.c_[p, q, r], np.c_[q, s, r]])
            F.append((f if side > 0 else f[:, ::-1]) + sum(map(len, V)))
            V.append(P)
    V = (np.concatenate(V) + [0, 0, .5]) * size
    return fit.turn(V, turn) + [*at, 0], np.concatenate(F)


def camera(name, group, eye, to=(0.3, 0, 0.03)):
    z = np.subtract(to, eye) / np.linalg.norm(np.subtract(to, eye))
    x = np.cross(z, [0, 0, 1.0])
    x /= np.linalg.norm(x)
    T = np.eye(4)
    T[:3, :3] = [x, np.cross(z, x), z]
    T[:3, 3] = -T[:3, :3] @ eye
    return PinView(name, group, K, T, W, H)


TRUE = {0: box((0.30, 0.0), (.09, .06, .07), 20), 1: box((0.30, 0.17), (.05, .05, .05))}
SCAN = {"red_box": (0, box((0.295, 0.005), (.06, .06, .05), 20)), "blue_box": (1, TRUE[1])}      # the first came out far too small
GROUND = np.array([[-1, -1, 0], [2, -1, 0], [2, 1, 0], [-1, 1, 0.0]]), np.array([[0, 1, 2], [0, 2, 3]])


@pytest.fixture(scope="module")
def made(tmp_path_factory):
    """(again, the arm's depth frames, masks as the network's step gives them); again(frames, sure): the Case of a build with these."""
    folder = tmp_path_factory.mktemp("table")
    fixed = [camera("left plate", "left", (0.0, 0.55, 0.45)), camera("right plate", "right", (0.0, -0.55, 0.45))]
    wrist = [camera(f"wrist k{i}", "wrist", (0.3 + .3 * np.cos(a), .06 + .3 * np.sin(a), .3)) for i, a in enumerate(np.arange(6) * np.pi / 3)]

    def seen(v):
        d = np.stack([cases.seen_from(v.K, v.T, W, H, m) for m in (GROUND, TRUE[0], TRUE[1])])
        d = np.where(d > 0, d, np.inf)
        return d.min(0).astype(np.float32), d.argmin(0)
    seeds = [types.SimpleNamespace(id=i, P=V[V[:, 2] > .001], centre=V.mean(0)) for i, (V, _) in TRUE.items()]
    look = {v.name: (v, *seen(v)) for v in fixed + wrist}
    masks = {i: [(n, which == i + 1, (which > 0) & (which != i + 1)) for n, (_, _, which) in look.items()] for i in TRUE}
    views = [dict(name=v.name, group=v.group, K=v.K, T=v.T, w=W, h=H, plate=v.group != "wrist", valid=np.ones((H, W), bool),
                  img=np.zeros((H, W, 3), np.uint8)) for v in fixed + wrist]
    now = 1_790_000_000_000
    build = types.SimpleNamespace(
        scan_id="made-up", built=datetime.datetime.fromtimestamp(now / 1000, datetime.timezone.utc), seeds=seeds, plane=PLANE,
        median_depth={v.group: (v, look[v.name][1]) for v in fixed}, held_depth={}, view_list=views, results={}, stacks=[],
        V=GROUND[0], F=GROUND[1],
        fit_inputs=lambda s: ([(look[n][0], m, g) for n, m, g in masks[s.id]], [], np.eye(4)))
    parts, meta = [], {}
    for name, (i, (V, F)) in SCAN.items():
        parts.append(scan_file.Part(name, name, "measured", V.astype("<f4"), np.tile([0, 0, 1], (len(V), 1)).astype("<f4"),
                                    np.zeros((len(V), 2), "<f4"), F.astype("<u4").ravel()))
        meta[name] = dict(id=f"object_{i}", kind="object")
    scan_file.save(str(folder / "a.tscan"), scan_file.Scan("made-up", now, now, [], parts, "test", manifest=dict(part_meta=meta)))

    def again(frames, sure):
        build.arm_kept, build.arm_sure = (K, frames) if frames else None, sure
        state.save(folder / "a.state", build)
        return cases.Case(folder / "a.tscan", state.State(folder / "a.state"))
    again.folder = folder
    return again, [(v.T, look[v.name][1]) for v in wrist for _ in range(2)], masks


@pytest.fixture(scope="module")
def table(made):
    """(Case, masks)."""
    again, frames, masks = made
    return again(frames, [True] * len(frames)), masks


def bodies():
    """As the network's: two with the right shape, too large or too small, turned and beside their place; one of another shape."""
    V, F = TRUE[0]
    c = V.mean(0)
    return {"1": (fit.turn((V - c) * 1.06 + c, 12) + [.008, -.006, .004], F), "1_s7": (fit.turn((V - c) * .96 + c, -8) + [-.005, .006, .003], F),
            "2": box((0.30, 0.0), (.05, .05, .12))}


@pytest.fixture(scope="module")
def chosen(table):
    """choose() in this process, and what it said."""
    case, masks = table
    said = []
    return fit.choose(case, masks, {}, {"red_box": bodies()}, workers=1, log=said.append), said


def sizes(V):
    return np.ptp((V - V.mean(0)) @ np.array([[np.cos(a := np.radians(20)), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]]), axis=0)


def test_a_case_knows_its_parts_and_what_is_wrong(table):
    case, _ = table
    assert case.name == {0: "red_box", 1: "blue_box"} and case.lost == [] and len(case.armd) == 6 and [v.group for v, _ in case.fixed] == ["left", "right"]
    assert case.scores[1] < 0.2 < explain.DOUBTFUL < case.scores[0]
    assert case.doubted == ["red_box"]


def gain(case):
    """What the true box gains in the red one's place, as the choice sees it."""
    old = explain.bodies_of(case)
    t = fit.Table(case, case.inputs, old)
    return t.judged(t.region(fit.places(case, {}, old)[0]), *TRUE[0])


def test_an_arm_frame_with_an_unchecked_place_says_nothing(made):
    again, frames, _ = made
    aside = np.eye(4)
    aside[0, 3] = .008
    more, sure = [*frames, (frames[0][0] @ aside, frames[0][1])], [True] * len(frames)      # the last stands 8 mm beside its place
    without, unchecked, checked = again(frames, sure), again(more, [*sure, False]), again(more, [*sure, True])
    assert len(unchecked.arm["frames"]) == 7 and [len(c.armd) for c in (without, unchecked, checked)] == [6, 6, 7]
    assert unchecked.scores == without.scores and gain(unchecked) == gain(without)
    assert checked.scores[0] != without.scores[0] and checked.scores[1] > 3 * without.scores[1]         # it speaks against the right blue box
    assert gain(checked)[0] < gain(without)[0] - .03 and gain(checked)[2] > gain(without)[2] + .03       # ... and against the true red one


def test_without_a_checked_arm_frame_the_fixed_cameras_judge_alone(made):
    again, frames, _ = made
    none, no_arm = again(frames, [False] * len(frames)), again(None, None)
    assert none.arm and none.armd == [] and no_arm.arm is None
    assert none.scores == no_arm.scores and gain(none) == gain(no_arm)


def test_a_pictures_own_depth_is_never_an_unchecked_frame(made):
    again, frames, _ = made
    rest, near = frames[2:], (frames[0][0], frames[0][1] + .05)         # near: from the picture's very place, and 5 cm off
    without, unchecked, checked = [again(f, [True] * len(rest) + s) for f, s in ((rest, []), ([*rest, near], [False]), ([*rest, near], [True]))]
    view = without.views["wrist k0"]
    assert np.array_equal(whole.own_depth(unchecked, view), whole.own_depth(without, view))
    assert not np.array_equal(whole.own_depth(checked, view), whole.own_depth(without, view))


def test_a_state_that_does_not_say_what_was_checked_is_refused(made):
    again, frames, _ = made
    again(frames, [True] * len(frames))
    without_the_mark(again.folder / "a.state")
    with pytest.raises(state.StateError, match="an older version wrote it: build the scan again with its state kept$"):
        cases.Case(again.folder / "a.tscan", state.State(again.folder / "a.state"))


def test_the_right_body_takes_the_part_and_lies_on_the_thing(chosen):
    out, said = chosen
    c = out["red_box"]
    assert list(out) == ["red_box"] and c.body in ("1", "1_s7") and c.gone == [] and c.gain > 1 and c.before - c.after == pytest.approx(c.gain, abs=.3)
    assert np.abs(sizes(c.V) - (.09, .06, .07)).max() < .002
    assert np.linalg.norm((c.V.min(0) + c.V.max(0) - TRUE[0][0].min(0) - TRUE[0][0].max(0)) / 2) < .002
    assert len(said) == 2 and "takes its place" in said[1]


def test_a_right_body_alone_is_not_taken(table):
    case, masks = table
    said = []
    assert fit.choose(case, masks, {}, {"red_box": {n: b for n, b in bodies().items() if n != "1_s7"}}, workers=1, log=said.append) == {}
    assert len(said) == 2 and "body 1 gains" in said[1] and "tolerances off, more than 2" in said[1] and "depth" not in said[1]


def test_more_processes_change_nothing(table, chosen):
    case, masks = table
    a, b = chosen[0]["red_box"], fit.choose(case, masks, {}, {"red_box": bodies()}, workers=2, log=lambda s: None)["red_box"]
    assert a.body == b.body and a.gain == pytest.approx(b.gain, abs=1e-6) and np.abs(a.V - b.V).max() < 1e-6 and np.array_equal(a.F, b.F)


def test_a_body_no_better_changes_nothing(table):
    case, masks = table
    assert fit.choose(case, masks, {}, {"red_box": {"1": box((0.30, 0.0), (.02, .02, .15))}}, workers=1, log=lambda s: None) == {}
    assert fit.choose(case, masks, {}, {}, workers=1, log=lambda s: None) == {}
    V, F = TRUE[1]                              # a body for a part nobody doubts isn't looked at
    assert fit.choose(case, masks, {}, {"blue_box": {"1": (V, F)}}, workers=1, log=lambda s: None) == {}


def test_cut_outs_that_are_one_body_go_together(table):
    case, _ = table
    old = explain.bodies_of(case)
    p, = fit.places(case, {0: [1]}, old)
    assert (p.part, p.seed, p.seeds) == ("red_box", 0, [0, 1]) and len(p.P) == sum(len(s.P) for s in case.seeds) + sum(len(V) for V, _ in old.values())
    assert [q.seeds for q in fit.places(case, {}, old)] == [[0]]


def test_a_new_mask_takes_the_old_ones_place(table):
    case, masks = table
    m = masks[0][0][1]
    new = fit.with_masks(case, {0: [("left plate", m, np.ones_like(m))]})
    (v, a, g), = new[0]
    assert v.name == "left plate" and np.array_equal(a, m) and np.array_equal(g, ~m) and new[1] is case.inputs[1] and len(case.inputs[0]) == 8
    with pytest.raises(ValueError, match="left plate"):
        fit.with_masks(case, {0: [("left plate", m[:10], m[:10])]})


def test_a_leaning_body_is_set_upright():
    V, _ = box((0, 0), (.06, .04, .05))
    tilt = fit.Rotation.from_euler("x", 10, degrees=True).as_matrix()
    U = fit.upright(V @ tilt.T)
    assert np.ptp(U[:, 2]) == pytest.approx(.05, abs=1e-6)
    assert fit.upright(V) is None                                       # it stands already
    assert fit.upright(V @ fit.Rotation.from_euler("x", 40, degrees=True).as_matrix().T) is None


def test_uneven_is_the_side_that_leaves_the_common_size():
    V, _ = box((0, 0), (.06, .04, .05))
    assert fit.uneven(V, V * 1.1) == pytest.approx(np.log(1.1) * 2 / 3)
    assert fit.uneven(V, V * [1.3, 1, 1]) == pytest.approx(np.log(1.3))


# ------------------------------------------------------------------------------------------------------ what is taken
TABLE = 0.2              # play(): the height over it is z + TABLE


def sized(x, y, z, turn=0.0):
    return box((0.3, 0.1), (x, y, z), turn)[0]


def test_apart_counts_the_worst_edge_in_tolerances():
    A = sized(.06, .04, .05)
    assert fit.apart(A, A) == pytest.approx(0, abs=1e-4)
    assert fit.apart(sized(.0659, .04, .05), A) == pytest.approx(5.9 / 3, abs=.01) and 5.9 / 3 < fit.AGREE
    assert fit.apart(sized(.06, .04, .0561), A) == pytest.approx(6.1 / 3, abs=.01) and 6.1 / 3 > fit.AGREE
    assert fit.apart(sized(.062, .037, .051), A) == pytest.approx(1, abs=.01)
    assert fit.apart(A + [.1, -.2, .05], A) == pytest.approx(0, abs=1e-3)       # the place plays no role


def test_apart_looks_along_both_boxes_and_takes_the_smaller():
    A, B = sized(.06, .04, .05, 10), sized(.06, .04, .05, 40)
    far = np.ptp(fit.turn(B, -10), axis=0)[:2] - (.06, .04)                     # B's spread along A's edges; A's along B's is the same
    assert fit.apart(A, B) == pytest.approx(far.max() * 1000 / 3, abs=.02) and fit.apart(A, B) > fit.AGREE
    assert fit.apart(sized(.06, .04, .05, 100), sized(.06, .04, .05, 10)) == pytest.approx(20 / 3, abs=.02)     # the edges stay on their axes
    # a square on its corner beside a round thing, whose box lies another way: along the square's edges they are alike
    a = np.radians(np.arange(0, 360, 5))
    disc = np.concatenate([np.c_[.03 * np.cos(a), .03 * np.sin(a), np.full(len(a), z)] for z in (0, .05)])
    disc[np.argmax(disc[:, 0]), 0] += .0005
    square = sized(.06, .06, .05, 45)
    assert abs(fit.cv2.minAreaRect(disc[:, :2].astype(np.float32))[2] % 90 - 45) > 10
    assert fit.apart(disc, square) < .5 and fit.apart(square, disc) < .5


def test_a_long_edge_has_a_wider_tolerance_by_the_earlier_body():
    A, B = sized(.212, .04, .05), sized(.2, .04, .05)
    assert fit.apart(A, B) == pytest.approx(12 / 4, abs=.01) and fit.apart(B, A) == pytest.approx(12 / 4.24, abs=.01)


def depth(**pictures):
    """Evidence of one scene: {picture: its share}; names in capitals are the arm's."""
    out = {}
    for n, x in pictures.items():
        out.setdefault(("depth", "arm" if n.isupper() else "fixed"), []).append((n, x * 50, 50, 50, .001))
    return out


def test_speaking_is_the_share_of_the_depth_pictures_both_have():
    old = depth(l=.5, r=.5, A=.5, B=.5)
    assert fit.speaking(old, depth(l=.1, r=.6, A=.1, B=.4)) == .75 >= fit.SPEAK
    assert fit.speaking(old, depth(l=.1, r=.6, A=.5, B=.4)) == .5 < fit.SPEAK            # no change is no voice for it
    assert fit.speaking(old, depth(l=.1, r=.1, C=.9)) == 1 and fit.speaking({**old, **depth(D=.1)}, depth(l=.1)) == 1
    other = {("outline", "fixed"): [("l", 1, 50, 50, .001)]}
    assert fit.speaking({**old, **other}, other) == 0 and fit.speaking(old, depth(C=.1)) == 0 and fit.speaking({}, {}) == 0


@pytest.fixture
def play(monkeypatch):
    """choose() with made-up figures. play({part: {body: (V, its figures)}}): figures (gain, share), or a function of the parts
    taken by then that gives them. Returns what was taken, in its order, and what was said."""
    def go(things):
        names = list(things)
        figures = {id(V): say for own in things.values() for V, say in own.values()}

        class Table:
            def __init__(self, case, inputs, bodies):
                self.bodies, self.taken = bodies, frozenset()

            def stand(self, bodies):
                self.taken = frozenset(names[i] for i, b in bodies.items() if b is not None)
                self.bodies = bodies

            def region(self, place):
                return self.taken

            def judged(self, taken, V, F):
                say = figures[id(V)]
                gain, share = say(taken) if callable(say) else say
                return gain, 3.0, 3.0 - gain, share
        monkeypatch.setattr(fit, "Table", Table)
        monkeypatch.setattr(fit, "with_masks", lambda case, masks: {})
        monkeypatch.setattr(fit.explain, "bodies_of", lambda case: dict.fromkeys(range(len(names))))
        monkeypatch.setattr(fit, "places", lambda case, belongs, now: [fit.Place(n, i, [i], None) for i, n in enumerate(names)])
        monkeypatch.setattr(fit, "_all_fitted", lambda t, jobs, workers: [(V, F, t.judged(frozenset(), V, F)) for _, V, F in jobs])
        said = []
        F = np.zeros((60, 3), int)
        out = fit.choose(types.SimpleNamespace(views={}, name=dict(enumerate(names)), plane=((0, 0, 1), TABLE)), {}, {}, {p: {n: (V, F) for n, (V, _) in own.items()} for p, own in things.items()},
                         log=said.append)
        return [(n, c.body) for n, c in out.items()], said[len(names):]
    return go


def test_only_the_best_body_is_asked(play):
    """Two others agree with each other, and every picture speaks for them: the part still keeps its place."""
    own = {"1": (sized(.06, .04, .05), (1.0, 1.0)), "1_s7": (sized(.061, .04, .05), (.9, 1.0)), "2": (sized(.08, .04, .05), (1.1, 1.0))}
    out, said = play({"a": own})
    assert out == [] and said == ["[a] body 2 gains 1.10 but isn't taken: the nearest other body's edges are 6.33 tolerances off, more than 2"]
    own["2_s7"] = sized(.083, .04, .05), (-1.0, 0.0)                            # a second body need not be a good one
    assert play({"a": own})[0] == [("a", "2")]


def test_every_sign_is_needed(play):
    def two(gain, share):
        return {"1": (sized(.06, .04, .05), (gain, share)), "2": (sized(.06, .04, .05), (0.0, 0.0))}
    assert play({"a": two(.136, .75)})[0] == [("a", "1")]
    assert play({"a": two(.135, 1.0)}) == ([], [])                              # no better body: nothing to tell
    assert play({"a": two(1.0, .5)}) == ([], ["[a] body 1 gains 1.00 but isn't taken: only 50% of the depth pictures speak for it, less than 75%"])
    out, said = play({"a": {"1": (sized(.06, .04, .05), (1.0, .0))}})
    assert out == [] and "there is no second body; only 0% of the depth pictures" in said[0]


def test_a_body_that_reaches_into_the_table_is_not_taken(play):
    """Everything else speaks for it. 9 mm are left to it: the pictures don't tell a thing's foot to the mm."""
    def sunk(m):
        V = sized(.06, .04, .05)
        V = V - [0, 0, V[:, 2].min() + TABLE + m]                               # the table's top is at -TABLE
        return {"1": (V, (1.0, 1.0)), "2": (V.copy(), (0.0, 0.0))}
    assert play({"a": sunk(.009)})[0] == [("a", "1")]
    assert play({"a": sunk(.014)}) == ([], ["[a] body 1 gains 1.00 but isn't taken: it reaches 14 mm under the table"])


def test_the_later_body_is_measured_by_the_earlier(play):
    """211.9 mm beside 220.4: 2.005 tolerances of the one, 1.93 of the other."""
    long, short = sized(.2204, .04, .05), sized(.2119, .04, .05)
    assert fit.apart(long, short) > fit.AGREE > fit.apart(short, long)
    for best in (1.0, .5), (.5, 1.0):
        assert play({"a": {"1": (short, (best[0], 1.0)), "1_s7": (long, (best[1], 1.0))}})[0] == []
        assert len(play({"a": {"1": (long, (best[0], 1.0)), "1_s7": (short, (best[1], 1.0))}})[0]) == 1


def test_the_largest_gain_of_those_that_pass_goes_first(play):
    def two(gain, share=1.0):
        return {"1": (sized(.06, .04, .05), (gain, share)), "2": (sized(.06, .04, .05), (0.0, 0.0))}
    out, said = play({"a": two(.5), "b": two(2.0, .5), "c": two(1.0)})
    assert out == [("c", "1"), ("a", "1")]
    assert [s[:3] for s in said] == ["[c]", "[a]", "[b]"] and "isn't taken" in said[2]       # said once, not once a round


def test_a_refused_part_is_asked_again_beside_its_new_neighbour(play):
    def two(say):
        return {"1": (sized(.06, .04, .05), say), "2": (sized(.06, .04, .05), (0.0, 0.0))}
    later = {"a": two((.5, 1.0)), "b": two(lambda taken: (.9, 1.0) if "a" in taken else (2.0, .5))}
    out, said = play(later)
    assert out == [("a", "1"), ("b", "1")] and not any("isn't taken" in s for s in said)
    out, said = play({"a": two((.5, 1.0)), "b": two(lambda taken: (.1, 1.0) if "a" in taken else (.4, 1.0))})
    assert out == [("a", "1")] and len(said) == 1                               # ... and one that passed before may fail now
