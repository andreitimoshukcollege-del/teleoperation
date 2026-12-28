"""The depth-consistency check (depthcheck) and the raw-depth seed inputs (objects.assign_depth, Seed.reach)."""
import numpy as np
import pytest

from synth import Scene, box, K, W, H, TABLE_Z
from teleop_recon import build, heldout
from teleop_recon import depthcheck as dc
from teleop_recon import objects as ob
from teleop_recon.prim import PinView

PLANE = (np.array([0.0, 0.0, 1.0]), -TABLE_Z)


def _depth_views(scene):
    out = []
    for k, T in enumerate(scene.cameras()):
        d, _, pid, names = scene.render(T)
        out.append((PinView(f"cam{k}", f"cam{k}", K, T, W, H), d))
    return out


def _surface(V, F, n=4000, seed=0):
    rng = np.random.default_rng(seed)
    tri = V[F]
    a = np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
    f = rng.choice(len(F), n, p=a / a.sum())
    r1, r2 = rng.random(n), rng.random(n)
    s = np.sqrt(r1)
    P = tri[f, 0] * (1 - s)[:, None] + tri[f, 1] * (s * (1 - r2))[:, None] + tri[f, 2] * (s * r2)[:, None]
    return P[P[:, 2] > TABLE_Z + 0.003]


def test_scores_rank_the_true_shape_first_and_count_missing_and_extra():
    s = Scene()
    views = _depth_views(s)
    c, size = (0.42, 0.10, TABLE_Z), (0.12, 0.08, 0.05)
    true = box(c, size, yaw=0.4, r=0.01)
    small = box(c, (0.07, 0.05, 0.03), yaw=0.4, r=0.01)      # the masks' miss: part of the object left out
    big = box(c, (0.17, 0.12, 0.07), yaw=0.4, r=0.01)        # surface that is not there
    P_self = _surface(*true)
    P_jar = _surface(*s.objects["jar"])
    sc = dc.scores({"shape": true, "hull": small, "measured": big}, P_self, [P_jar], PLANE, views)
    assert set(sc) == {"shape", "hull", "measured"} and sc["shape"]["views"] >= 2
    assert sc["shape"]["err_mm"] < 1.0
    assert sc["hull"]["err_mm"] > sc["shape"]["err_mm"] + 2 and sc["measured"]["err_mm"] > sc["shape"]["err_mm"] + 2
    assert sc["hull"]["missing"] > 0.1 and sc["hull"]["extra"] < 0.02
    assert sc["measured"]["extra"] > 0.1 and sc["measured"]["missing"] < 0.02
    assert sc["hull"]["px"] == sc["shape"]["px"]          # the same pixels for every candidate


def test_choose_keeps_the_shape_within_the_margin_and_handicaps_the_fused_surface():
    def r(e):
        return dict(err_mm=e, missing=0.0, extra=0.0, px=100, views=2)
    assert dc.choose(True, {"shape": r(2.3), "hull": r(2.0)}, margin=0.0005)[0] == "shape"
    assert dc.choose(True, {"shape": r(3.0), "hull": r(2.0)}, margin=0.0005)[0] == "hull"
    assert dc.choose(False, {"shape": r(1.0), "hull": r(2.0)})[0] == "hull"
    # the fused surface wins only when the modelled candidates are worse by more than the handicap
    assert dc.choose(True, {"shape": r(3.0), "hull": r(3.5), "measured": r(1.0)}, measured_handicap=0.003)[0] == "shape"
    assert dc.choose(True, {"shape": r(5.0), "hull": r(5.5), "measured": r(1.0)}, margin=0.0005,
                     measured_handicap=0.003)[0] == "measured"
    # the default margin prefers the fit unless it is clearly worse (the 12-03 parcel: 7.0 mm against the hull's 5.2)
    assert dc.choose(True, {"shape": r(7.0), "hull": r(5.2), "measured": r(2.7)})[0] == "shape"
    assert dc.choose(True, {"shape": r(9.0), "hull": r(5.2), "measured": r(2.7)})[0] == "hull"
    assert dc.choose(True, {}) is None


def _seed_from(P, plane):
    seeds = ob.clusters(P, plane, None, 0.5, log=lambda *a: None, stacks=False)
    assert len(seeds) == 1
    return seeds[0]


def _box_pts(x0, x1, y0, y1, z0, z1, step=0.002):
    xs, ys = np.arange(x0, x1 + 1e-9, step), np.arange(y0, y1 + 1e-9, step)
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    top = np.c_[X.ravel(), Y.ravel(), np.full(X.size, z1)]
    zs = np.arange(z0, z1, step)
    sides = []
    for z in zs:
        sides += [np.c_[xs, np.full(len(xs), y0), np.full(len(xs), z)], np.c_[xs, np.full(len(xs), y1), np.full(len(xs), z)],
                  np.c_[np.full(len(ys), x0), ys, np.full(len(ys), z)], np.c_[np.full(len(ys), x1), ys, np.full(len(ys), z)]]
    return np.concatenate([top] + sides)


def test_reach_only_for_a_narrow_core():
    plane = (np.array([0.0, 0.0, 1.0]), 0.0)
    stem = _seed_from(_box_pts(0.30, 0.31, 0.0, 0.06, 0.0, 0.05), plane)        # a T's 10 mm stem, 5 cm tall
    wide = _seed_from(_box_pts(0.30, 0.36, 0.0, 0.06, 0.0, 0.05), plane)        # a 6 cm cube
    assert stem.core_width < ob.NARROW_M <= wide.core_width
    assert abs(stem.reach - min(ob.REACH_MAX, ob.REACH_FRAC * stem.height)) < 1e-9
    assert wide.reach == ob.REACH_MIN
    # the reach feet: the core's footprint grown by reach, on the plane
    F = stem.reach_feet()
    assert np.allclose(F[:, 2], 0.0) and F[:, 0].min() < 0.30 - 0.015 and F[:, 0].max() > 0.31 + 0.015


def test_footprint_fn_dilates_past_the_cell_arrays_margin():
    plane = (np.array([0.0, 0.0, 1.0]), 0.0)
    s = _seed_from(_box_pts(0.30, 0.34, 0.0, 0.04, 0.0, 0.05), plane)
    fn = s.footprint_fn(0.03, core=True)
    pts = np.array([[0.32, 0.02 - 0.045, 0.0], [0.32, 0.02 + 0.045, 0.0], [0.32 - 0.045, 0.02, 0.0], [0.32, 0.02 - 0.07, 0.0]])
    assert fn(pts).tolist() == [True, True, True, False]


def test_assign_depth_gives_a_shared_point_to_the_higher_object():
    plane = (np.array([0.0, 0.0, 1.0]), 0.0)
    books = _box_pts(0.20, 0.40, -0.12, 0.12, 0.0, 0.08, step=0.004)
    cube = _box_pts(0.26, 0.30, -0.04, 0.0, 0.08, 0.14, step=0.004)
    seeds = ob.clusters(np.concatenate([books, cube]), plane, None, 0.5, log=lambda *a: None)
    base = next(s for s in seeds if s.platform)
    top = next(s for s in seeds if s.on is base)
    raw = np.array([[0.28, -0.02, 0.12],     # on the cube
                    [0.35, 0.08, 0.06],      # the books' side
                    [0.28, -0.02, 0.085],    # the cube's foot (above the books by 5 mm): too low for the cube ...
                    [0.60, 0.30, 0.05]])     # nowhere
    out = ob.assign_depth(seeds, raw)
    got = {s.id: o for s, o in zip(seeds, out)}
    assert len(got[top.id]) == 1 and np.allclose(got[top.id][0], raw[0])
    assert any(np.allclose(q, raw[1]) for q in got[base.id])
    assert any(np.allclose(q, raw[2]) for q in got[base.id])     # ... so the books keep it
    assert sum(len(o) for o in out) == 3


@pytest.mark.parametrize("outline", ["whole", "a part", "whole, but the step fails"])
def test_the_raw_surface_kept_as_a_part_has_no_ring_round_it(outline):
    plane, g = (np.array([0.0, 0.0, 1.0]), 0.0), np.arange(0.24, 0.42, 0.002)
    s = _seed_from(_box_pts(0.30, 0.36, 0.0, 0.06, 0.0, 0.05), plane)
    X, Y = np.meshgrid(g, g - 0.30, indexing="ij")
    out = np.maximum(np.maximum(0.30 - X, X - 0.36), np.maximum(-Y, Y - 0.06))       # how far outside the box
    Z = np.where(out <= 0, 0.05, np.clip(0.02 - 2 * out, 0.0045, None))               # slopes down to a table read 4.5 mm high
    n = len(g)
    i = (np.arange(n - 1)[:, None] * n + np.arange(n - 1)).ravel()
    V, F = np.stack([X, Y, Z], -1).reshape(-1, 3), np.concatenate([np.stack([i, i + n, i + 1], 1), np.stack([i + 1, i + n, i + n + 1], 1)])
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = np.diag([1.0, -1, -1]), (-0.33, 0.03, 0.8)
    K = np.array([[600.0, 0, 160], [0, 600, 120], [0, 0, 1]])
    v = PinView("left plate", "left", K, T, 320, 240)
    m = heldout.silhouette(*box((0.33, 0.03, 0.0), (0.06, 0.06, 0.05)), v)
    if outline == "a part":                                                           # says nothing about where the thing ends
        m[:, :160] = False
    b = build.Build.__new__(build.Build)
    b.__dict__.update(V=V, F=F, h=V[:, 2], seeds=[s], support=None, log=print, scores={}, results={s.id: dict(dep_views=1, why="")}, warnings=[],
                      robot_footprint=lambda: None, take_wires=lambda fc, parts: np.ones(len(fc), bool), fit_inputs=lambda s: ([(v, m, np.zeros_like(m))], [], None))
    if "fails" in outline:
        b.trimmed = lambda *a: 1 / 0
    (part,) = [p for p in b.parts_geometry() if p["name"] == f"object_{s.id}"]
    size = np.ptp(part["V"][:, :2], 0)
    if "fails" in outline:                                                            # the thing is there, with its ring
        assert (size > 0.07).all() and len(b.warnings) == 1
        return
    assert (np.abs(size - 0.06) < (0.009 if outline == "whole" else 0.014)).all(), size
