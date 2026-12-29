"""The last try for a raw surface (lasttry.py): a closed shape takes its place only where every camera it was made without
says so, and it neither buries nor leaves out what the points show."""
from types import SimpleNamespace

import numpy as np
import pytest

from teleop_recon import build, heldout, hull, lasttry, solids, turned
from test_hollow import PLANE, block, bowl, mug
from test_turned import inputs

MESH = (np.zeros((3, 3)), np.zeros((1, 3), int))
SHAPE = (np.ones((3, 3)), np.zeros((1, 3), int))


def judged(monkeypatch, iou, err, made=lambda g: SHAPE):
    """Judges.gain where the raw surface and the shape have these overlaps and depth errors {camera: (raw, shape)}."""
    J = object.__new__(lasttry.Judges)
    J.b, J.s, J.depth = SimpleNamespace(neighbours=lambda s: []), SimpleNamespace(P=np.zeros((5, 3)), plane=PLANE), {g: g for g in err}
    J.views, J.raw = {g: [0] if g in iou else [] for g in {**iou, **err}}, lambda g: MESH
    J.iou = lambda g, m: iou[g][m is not MESH]
    monkeypatch.setattr(lasttry.depthcheck, "scores", lambda c, P, near, plane, g: {
        k: dict(err_mm=e) for k, e in zip(("raw", "shape"), err[g])} if g else {})
    return J.gain(made)


GOOD, NEAR = dict(left=(.70, .80), right=(.70, .80)), dict(left=(10, 8), right=(10, 8))


def test_a_shape_that_foretells_every_camera_better_stands(monkeypatch):
    assert judged(monkeypatch, GOOD, NEAR) == pytest.approx(.10)


@pytest.mark.parametrize("iou, err", [
    (dict(left=(.70, .80)), NEAR),                                          # one camera alone cannot say
    (dict(left=(.30, .45), right=(.30, .80)), NEAR),                        # better than the raw one, still not the thing
    (dict(left=(.80, .70), right=(.60, .90)), NEAR),                        # one camera sees it much worse
    (dict(left=(.70, .705), right=(.70, .705)), NEAR),                      # no better than the raw one
    (GOOD, dict(left=(10, 9.9), right=(10, 9.9))),                          # the depth is no nearer
    (GOOD, dict(left=(10, 12), right=(10, 5))),                             # much farther in one camera
    (GOOD, {}),                                                             # no depth to say so
], ids=["one judge", "poor", "one worse", "no gain", "depth no gain", "depth one worse", "no depth"])
def test_a_shape_that_a_camera_speaks_against_does_not(monkeypatch, iou, err):
    assert judged(monkeypatch, iou, err) is None


def test_a_camera_without_which_the_shape_cannot_be_made_speaks_against_it(monkeypatch):
    assert judged(monkeypatch, dict(GOOD, wrist=(.7, .8)), NEAR, lambda g: None if g == "wrist" else SHAPE) is None


def test_a_filled_slope_and_a_missing_handle_show_in_the_points():
    J = object.__new__(lasttry.Judges)
    J.L = SimpleNamespace(C=np.zeros(3))
    (V, F), (A, B) = mug(), block(.05, .006, .07, (.088, 0))
    held = np.concatenate([V, A]), np.concatenate([F, B + len(V)])
    for thing, shape, k in ((bowl(), block(.07, .07, .06), 1), (held, mug(), 0)):
        V, F = thing
        w = np.random.default_rng(0).dirichlet([1, 1, 1], 4000)
        A = np.linalg.norm(np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]), axis=1)
        J.P = (V[F[np.random.default_rng(1).choice(len(F), 4000, p=A / A.sum())]] * w[:, :, None]).sum(1)
        assert J.points(thing).max() < 0.01 and J.points(shape)[k] > 2 * lasttry.POINTS_MORE and J.points(shape)[1 - k] < 0.01


@pytest.mark.parametrize("keep", ["hull", "measured"])
def test_the_raw_surface_made_without_a_camera_has_nothing_of_it(keep):
    P, sil, dep, _ = inputs([block(.04, .03, .05)])
    s = SimpleNamespace(P=P, core=np.ones(len(P), bool), plane=PLANE, id=1, height=.05, h=P[:, 2], platform=False)
    s.footprint_fn = lambda pad, **k: lambda X: (abs(X[:, :2]) < np.array([.04, .03]) + pad).all(1)
    b, g = SimpleNamespace(median_depth={}, neighbours=lambda s: [], _scene_depths=lambda sil: None), sil[0][0].group

    def without(sil, dep):
        if keep == "hull":
            f, *args = lasttry.pieces(b, s, dict(keep=keep), sil, dep, np.eye(4), None, [])["raw", g]
            return f(*args)
        J = object.__new__(lasttry.Judges)
        J.s, J.carved, J.made, J.depth = s, None, {}, {v.group: [(v, d)] for v, d, *_ in dep}
        return J.raw(g)
    V, F = without(sil, dep)
    other = [(v, m[::-1] | True, q) if v.group == g else (v, m, q) for v, m, q in sil]
    changed = [(v, d - .02, *q) if v.group == g else (v, d, *q) for v, d, *q in dep]
    A, B = without(other, changed)
    assert len(F) > 100 and np.array_equal(V, A) and np.array_equal(F, B)
    assert .04 < V[:, 2].max() < .08 and (abs(V[:, :2]) < .08).all()        # and it is still the thing's


def outlines(*px):
    return [(SimpleNamespace(group=g), np.ones(n, bool), None) for g, n in zip(("left", "right"), px)]


def tried(monkeypatch, box, body, points=lambda m: 0.0, sil=None, ahead=None, search=None, sent=False, **r):
    """What shape_for takes when the box and the turned body gain this much and a union of solids .3. sent: which pieces
    begin() gives the fit workers instead."""
    M = {k: (np.full((3, 3), i), np.zeros((1, 3), int)) for i, k in enumerate(("raw", "box", "body", "solids"))}
    gains = dict(box=box, body=body, solids=.3)

    class Fake(lasttry.Judges):
        L, views, most = SimpleNamespace(n=0, sil=[], C=0), dict(left=[0], right=[1]), lasttry.POINTS_MORE

        def __init__(self, *a):
            pass

        def points(self, m):
            return np.array([points(next(k for k in M if M[k] is m)), 0.0])

        def gain(self, make):
            m = make("left")
            return m and gains[next(k for k in M if M[k] is m)]
    solid = SimpleNamespace(flat=False, score=1, c=0, lowest=lambda L: 0)
    solid.but = lambda c: solid
    for at, name, f in ((lasttry, "Judges", Fake), (heldout, "fit_without", lambda *a: M["box"]), (heldout, "start_box", lambda *a: 0),
                        (heldout, "shape_mesh", lambda *a, **k: M["box"]), (turned, "fit", lambda *a: [M["body"]]),
                        (solids, "Looks", lambda *a: 0), (solids, "search", search or (lambda *a: [solid])),
                        (solids, "describe", lambda m: "solids"), (solids, "refine", lambda ms, *a, **k: ms),
                        (solids, "mesh_of", lambda *a: M["solids"])):
        monkeypatch.setattr(at, name, f)
    b = SimpleNamespace(_solid_points=lambda s, d: 0, _scene_depths=lambda sil: None, warn=print)
    r = dict(dict(keep="hull", hull=M["raw"], res=0, hyp=0), **{k: [[solid]] for k in r})
    if sent:
        return lasttry.begin(b, SimpleNamespace(id=1, P=np.zeros((5, 3)), plane=PLANE), r, outlines(9000, 9000), [], 0)[4]
    got = lasttry.shape_for(b, SimpleNamespace(id=1, P=np.zeros((5, 3)), plane=PLANE), r, sil or outlines(9000, 9000), [], 0, ahead)
    return got and got[1]


def never(*a, **k):
    raise AssertionError("made although it is there, or not needed")


def test_a_simple_shape_goes_before_solids_and_the_better_one_first(monkeypatch):
    assert tried(monkeypatch, .10, .20) == "a turned body" and tried(monkeypatch, .20, .10) == "a box"
    assert tried(monkeypatch, None, None) == "solids"


def test_what_the_points_speak_against_is_not_tried(monkeypatch):
    assert tried(monkeypatch, .20, .10, lambda m: .2 if m == "box" else 0.0) == "a turned body"
    assert tried(monkeypatch, .20, .10, lambda m: .2 if m != "raw" else 0.0) is None


def test_the_fit_workers_get_only_what_the_points_allow(monkeypatch):
    """The others' long steps would be waited for, and nobody asks for them."""
    box, raw, search = [[(k, g) for g in ("left", "right")] for k in ("box", "raw")] + [[("solids", "")]]
    out = lambda *names: lambda m: .2 if m in names else 0.0
    ask = lambda *names, **r: sorted(tried(monkeypatch, 0, 0, out(*names), sent=True, **r))
    assert ask() == box + raw and ask("box") == raw and ask("box", "body") == search
    assert ask("box", "body", found=True) == raw and ask("box", "body", "solids", found=True) == []


def test_a_thing_without_two_cameras_outlines_ends_before_anything_is_made(monkeypatch):
    """Judges could not even be made of it: no outline to hold anything against."""
    assert tried(monkeypatch, .20, .10) == "a box"
    assert tried(monkeypatch, .20, .10, sil=outlines(9000, 3)) is None
    assert tried(monkeypatch, .20, .10, sil=outlines(3, 3)) is None


def test_a_box_that_cannot_be_fitted_without_a_camera_is_none(monkeypatch):
    def no_depth(*a, **k):
        raise ValueError("no depth points inside the object's masks")
    monkeypatch.setattr(heldout, "start_box", lambda *a: 0)
    monkeypatch.setattr(heldout, "fit_without", no_depth)
    assert lasttry.box(0, (), [], [], 0, "left") is None


def test_the_solids_that_were_refused_are_not_searched_again(monkeypatch):
    assert tried(monkeypatch, None, None, search=never, found=True) == "solids"
    with pytest.raises(AssertionError):
        tried(monkeypatch, None, None, search=never)


def test_what_a_fit_worker_has_is_taken_and_a_failed_or_unbegun_piece_is_done_here(monkeypatch):
    from concurrent.futures import Future
    there, broken, waiting = Future(), Future(), Future()
    there.set_running_or_notify_cancel()
    there.set_result(([SimpleNamespace(flat=False, score=1, c=0, lowest=lambda L: 0, but=lambda c: None)], 0, (0, 0)))
    broken.set_running_or_notify_cancel()
    broken.set_exception(RuntimeError("a piece raised"))
    assert tried(monkeypatch, None, None, search=never, ahead={("solids", ""): there}) == "solids"
    assert tried(monkeypatch, None, None, ahead={("solids", ""): broken}) == "solids"
    assert tried(monkeypatch, None, None, ahead={("solids", ""): waiting}) == "solids" and waiting.cancelled()


def fitted(monkeypatch, shape_for, **kept):
    """The result of a build's fit() whose one object is kept like this, and the build's warnings."""
    b, view = object.__new__(build.Build), SimpleNamespace(group="left", name="left plate")
    s = SimpleNamespace(id=2, P=np.zeros((5, 3)), core=np.ones(5, bool), platform=True)
    b.seeds, b.seed, b.mode, b.log, b.warnings = [s], 0, "fixed", lambda *a: None, []
    b.fit_inputs = lambda s: ([(view, None, None)] * 2, [(None, None, np.ones((1, 1), bool), np.ones((1, 1), bool))], np.eye(4))
    b.measured_mesh, b.depth_judge = lambda s: MESH, lambda s: lambda alts: {}
    b.fit_turned = lambda s, r, *a: r.update(kept)
    monkeypatch.setattr(hull, "carve", lambda *a, **k: MESH)
    monkeypatch.setattr(heldout, "fixed_ious", lambda *a: {})
    monkeypatch.setattr(heldout, "fit_and_test", lambda *a, **k: dict(res={}, accepted=False, keep="hull", hull=MESH))
    monkeypatch.setattr(build, "describe", lambda res: "box")
    monkeypatch.setattr(lasttry, "shape_for", shape_for)
    b.fit()
    return b.results[2], b.warnings


@pytest.mark.parametrize("kept, raw", [(dict(keep="hull"), True), (dict(keep="measured"), True), (dict(keep="shape"), False),
                                       (dict(keep="hull", union=True), False)])
def test_only_a_raw_surface_is_replaced(monkeypatch, kept, raw):
    r, warnings = fitted(monkeypatch, lambda *a: (SHAPE, "a box"), **kept)
    assert (r["hull"] is SHAPE) == raw and r["keep"] == ("hull" if raw else kept["keep"]) and not warnings
    assert not raw or r["union"] and r["describe"] == "a box"


def test_an_error_leaves_the_raw_surface_and_one_warning(monkeypatch):
    def boom(*a):
        raise RuntimeError("no fit")
    r, warnings = fitted(monkeypatch, boom, keep="hull")
    assert r["hull"] is MESH and not r.get("union") and len(warnings) == 1 and "last try" in warnings[0]


def test_a_layer_of_a_stack_stays_and_a_hollow_thing_left_raw_is_tried(monkeypatch):
    b, r = object.__new__(build.Build), dict(keep="hull", hull=MESH)
    b.seed, b.log = 0, lambda *a: None
    monkeypatch.setattr(lasttry, "shape_for", lambda *a: (SHAPE, "a box"))
    monkeypatch.setattr(heldout, "fixed_ious", lambda *a: {})
    b.fit_last(SimpleNamespace(id=1, slab=object()), r, [], [], 0)
    assert r["hull"] is MESH
    b.fit_last(SimpleNamespace(id=1, ring=object()), r, [], [], 0)
    assert r["hull"] is SHAPE
