"""The second pass's doubt and choice (teleop_recon.second: case, explain, fit) on a made-up table: boxes, seen by two fixed cameras
and the arm's, no recording and no network."""
import datetime
import types

import numpy as np
import pytest

from teleop_recon import scan_file
from teleop_recon.prim import PinView
from teleop_recon.second import case as cases, explain, fit, state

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
def table(tmp_path_factory):
    """(Case, masks as the network's step gives them)."""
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
        arm_kept=(K, [(v.T, look[v.name][1]) for v in wrist for _ in range(2)]), V=GROUND[0], F=GROUND[1],
        fit_inputs=lambda s: ([(look[n][0], m, g) for n, m, g in masks[s.id]], [], np.eye(4)))
    state.save(folder / "a.state", build)
    parts, meta = [], {}
    for name, (i, (V, F)) in SCAN.items():
        parts.append(scan_file.Part(name, name, "measured", V.astype("<f4"), np.tile([0, 0, 1], (len(V), 1)).astype("<f4"),
                                    np.zeros((len(V), 2), "<f4"), F.astype("<u4").ravel()))
        meta[name] = dict(id=f"object_{i}", kind="object")
    scan_file.save(str(folder / "a.tscan"), scan_file.Scan("made-up", now, now, [], parts, "test", manifest=dict(part_meta=meta)))
    return cases.Case(folder / "a.tscan", state.State(folder / "a.state")), masks


def bodies():
    """As the network's: one with the right shape, a bit too large, turned and beside its place; one of another shape."""
    V, F = TRUE[0]
    c = V.mean(0)
    return {"1": (fit.turn((V - c) * 1.06 + c, 12) + [.008, -.006, .004], F), "2": box((0.30, 0.0), (.05, .05, .12))}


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


def test_the_right_body_takes_the_part_and_lies_on_the_thing(chosen):
    out, said = chosen
    c = out["red_box"]
    assert list(out) == ["red_box"] and c.body == "1" and c.gone == [] and c.gain > 1 and c.before - c.after == pytest.approx(c.gain, abs=.3)
    assert np.abs(sizes(c.V) - (.09, .06, .07)).max() < .002
    assert np.linalg.norm((c.V.min(0) + c.V.max(0) - TRUE[0][0].min(0) - TRUE[0][0].max(0)) / 2) < .002
    assert len(said) == 2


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
