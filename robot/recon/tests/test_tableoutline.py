"""Where the drawn table ends (tableoutline.py): cells with ragged edges and the sides somebody found on them, on tables whose true
outline is known. No picture is needed: the sides are handed in, and an eye is only which places it saw on the plane or through it."""
import json

import cv2
import numpy as np
import pytest

from teleop_recon import physics, surfaces as sf, tableoutline as to, tablesides as ts

N, D, TOP = np.array([0.0, 0.0, 1.0]), 0.05, -0.05
BOX = ((-0.10, 0.704), (-0.504, 0.50))                         # not on the cells' own edges
CELL = sf.CELL


def rect(x0, y0, x1, y1, deg=0.0):
    c, a = np.array([(x0 + x1) / 2, (y0 + y1) / 2]), np.radians(deg)
    P = np.array([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], float) - c
    return P @ np.array([[np.cos(a), np.sin(a)], [-np.sin(a), np.cos(a)]]) + c


def within(poly, X):
    """Which points X (n, 2) lie in the polygon."""
    out = np.zeros(len(X), bool)
    for a, b in zip(poly, np.roll(poly, -1, 0)):
        k = (a[1] > X[:, 1]) != (b[1] > X[:, 1])
        out[k] ^= X[k, 0] < a[0] + (X[k, 1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1])
    return out


def base(P):
    return np.c_[np.asarray(P, float).reshape(-1, 2), np.full(len(np.asarray(P).reshape(-1, 2)), TOP)]


GRID = np.stack(np.meshgrid(np.arange(-1.2, 1.6, CELL / 2), np.arange(-1.2, 1.2, CELL / 2), indexing="ij"), -1).reshape(-1, 2) + 0.0011


def support(table, box=BOX, ragged=0.012, seed=1, through=()):
    """The cells the build has of a table: what of it lies in the box, with an edge that is off by up to ``ragged``. through: places a
    camera looked through, which are never completed."""
    rng = np.random.default_rng(seed)
    C = np.floor(GRID / 0.03).astype(int)
    off = rng.uniform(-ragged, ragged, (200, 200, 2))[C[:, 0] + 90, C[:, 1] + 90]
    ok = within(np.asarray(table, float), GRID + off)
    if box:
        ok &= (GRID[:, 0] > box[0][0]) & (GRID[:, 0] < box[0][1]) & (GRID[:, 1] > box[1][0]) & (GRID[:, 1] < box[1][1])
    sp = sf.Support("support", N, D, base(GRID[ok]))
    if len(through):
        ij = np.floor(np.stack([(base(through) - sp.o) @ e for e in (sp.u, sp.v)], 1) / CELL).astype(int) - sp.ij0
        sp.free[tuple(ij[((ij >= 0) & (ij < sp.shape)).all(1)].T)] = True
    sp.finish()
    return sp


class Eye:
    """What a camera saw: places it measured on the plane, and places it looked through."""

    def __init__(self, sp, on=np.zeros((0, 2)), through=np.zeros((0, 2))):
        X = np.concatenate([base(on), base(through)]) - sp.o
        self.X, self.up = np.stack([X @ sp.u, X @ sp.v], 1), np.r_[np.zeros(len(on)), np.full(len(through), -0.5)]


def side(table, k, lo=0.1, hi=0.9, sd=0.001):
    """The k-th side of the table, seen from the share lo to hi of it."""
    a, b = np.array(table[k], float), np.array(table[(k + 1) % len(table)], float)
    w = (b - a) / np.linalg.norm(b - a)
    p, q = a + lo * (b - a), a + hi * (b - a)
    s = ts.Side(base(p)[0], base(q)[0], np.array([w[1], -w[0], 0]), [[0.0, float(np.linalg.norm(q - p))]],
                   {"left": dict(length=1.0, off=0.0, px=0.0, colour=True), "right": dict(length=1.0, off=0.002, px=0.5, colour=False)}, sd)
    s.apart = 0.002
    return s


def make(table, sides=(), rest=None, on=None, through=None, sp=None, things=None):
    sp = sp or support(table, through=() if through is None else through)
    eyes = [Eye(sp, on if on is not None else np.zeros((0, 2)), through if through is not None else np.zeros((0, 2)))]
    return to.make(sp, eyes, sides, base(rest) if rest is not None else None, BOX, things), sp


def clean(o, sp):
    """No face twice or turned over, no crack, and as much area as the told outline has."""
    F = np.sort(o.F, 1)
    assert len(np.unique(F, axis=0)) == len(F)
    n = np.cross(o.V[o.F[:, 1]] - o.V[o.F[:, 0]], o.V[o.F[:, 2]] - o.V[o.F[:, 0]])
    assert (n @ N > 0).all() and np.allclose(o.V @ N + D, 0, atol=1e-9)
    E = np.concatenate([o.F[:, [0, 1]], o.F[:, [1, 2]], o.F[:, [2, 0]]])
    assert np.unique(np.sort(E, 1), axis=0, return_counts=True)[1].max() <= 2                  # an edge has two faces at most
    single = np.unique(np.sort(E, 1), axis=0)[np.unique(np.sort(E, 1), axis=0, return_counts=True)[1] == 1]
    length = np.linalg.norm(o.V[single[:, 0]] - o.V[single[:, 1]], axis=1).sum()               # a crack would make the rim longer
    told = sum(np.linalg.norm(np.subtract(p["to"], p["from"])) for p in o.outline)
    assert length == pytest.approx(told, rel=0.03)
    area = np.linalg.norm(n, axis=1).sum() / 2
    ring = sum(p["from"][0] * p["to"][1] - p["from"][1] * p["to"][0] for p in o.outline) / 2
    assert area == pytest.approx(ring, abs=2e-3)
    return area


def off_line(o, table, k):
    """How far the drawn rim lies off the k-th true side (mm), at the rim's places along it but its last 2 cm."""
    a, b = np.asarray(table[k], float), np.asarray(table[(k + 1) % len(table)], float)
    w = (b - a) / np.linalg.norm(b - a)
    m = np.array([w[1], -w[0]])
    X = o.V[np.unique(o.F)][:, :2]
    t = np.linspace(0.02, np.linalg.norm(b - a) - 0.02, 60)
    out = []
    for q in t:
        near = np.abs((X - a) @ w - q) < 0.012
        out.append(((X[near] - a) @ m).max() if near.any() else np.nan)
    return 1000 * np.array(out)


def kinds(o):
    return [p["kind"] for p in o.outline]


TURNED = rect(0.0, -0.40, 0.60, 0.40, 7.0)


def test_a_turned_tables_found_sides_are_its_edges_with_exact_corners():
    o, sp = make(TURNED, [side(TURNED, k) for k in range(4)])
    for k in range(4):
        assert np.nanmax(np.abs(off_line(o, TURNED, k))) < 0.05
        assert np.linalg.norm(o.V[:, :2] - TURNED[k], axis=1).min() < 1e-5                     # one exact corner
    assert clean(o, sp) == pytest.approx(0.48, abs=1e-4)
    assert kinds(o) == ["found"] * 4
    p = o.outline[0]
    assert p["by"] == {"left": "colour", "right": "depth"} and p["sd_mm"] == 1.0 and p["apart_mm"] == 2.0
    assert p["seen_m"] == pytest.approx(0.8 * np.linalg.norm(np.subtract(p["to"], p["from"])), abs=2e-3)
    json.dumps(o.outline)


def test_what_the_table_lacks_up_to_a_side_is_filled_and_marked_as_filled():
    small = rect(0.0, -0.40, 0.50, 0.40)
    o, sp = make(None, [side(rect(0.0, -0.40, 0.60, 0.40), k) for k in range(4)], sp=support(small))
    assert clean(o, sp) == pytest.approx(0.48, abs=1e-4)
    x, y = o.V[:, 0], np.abs(o.V[:, 1])
    assert o.cls[x > 0.54].min() == 1 and o.cls[(x > 0.1) & (x < 0.4) & (y < 0.35)].max() == 0


L = np.array([(0.0, -0.40), (0.60, -0.40), (0.60, 0.0), (0.30, 0.0), (0.30, 0.40), (0.0, 0.40)])


def test_an_L_keeps_its_other_arm_and_gets_its_inner_corner():
    o, sp = make(L, [side(L, k) for k in range(6)])                                           # two of them face the same way
    assert clean(o, sp) == pytest.approx(0.36, abs=1e-4)
    for k in range(6):
        assert np.linalg.norm(o.V[:, :2] - L[k], axis=1).min() < 1e-5
    P = physics.table_pieces(o.outline, N, D)
    assert len(P) == 2                                                                         # and none of them over the missing quarter
    for p in P:
        h = cv2.convexHull(np.array([q[:2] for q in p["hull"]], np.float32))
        assert cv2.pointPolygonTest(h, (0.33, 0.03), False) < 0
    side_only = make(L, [side(L, 3)], on=GRID[within(L, GRID)])[0]             # a side cuts only along its own stretch
    assert side_only.V[:, 0].max() > 0.57


def test_a_round_table_stays_round():
    t = np.linspace(0, 2 * np.pi, 180, endpoint=False)
    ring = np.c_[0.30 + 0.30 * np.cos(t), 0.30 * np.sin(t)]
    o, sp = make(ring, [], rest=ring, sp=support(ring, ragged=0.004))
    assert set(kinds(o)) == {"measured"} and all(p["by"] == {} and p["sd_mm"] is None for p in o.outline)
    r = np.linalg.norm(np.array([p["from"][:2] for p in o.outline]) - [0.30, 0.0], axis=1)
    assert np.abs(r - 0.30).max() < 0.012
    assert clean(o, sp) == pytest.approx(np.pi * 0.305 ** 2, rel=0.02)                          # a cell counts whole, so half a cell more


WIDE = rect(0.0, -0.90, 0.60, 0.40)


def test_where_nobody_saw_a_side_the_table_ends_on_one_straight_cut_at_the_box():
    strip = GRID[within(rect(0.2, -0.8, 0.3, -0.504), GRID)]                                     # a camera saw a strip of it further out
    o, sp = make(WIDE, [side(WIDE, 1), side(WIDE, 2), side(WIDE, 3)], on=strip)
    assert o.V[:, 1].min() == pytest.approx(-0.504, abs=1e-6)
    cut = [p for p in o.outline if p["kind"] == "not_seen"]
    assert len(cut) == 1 and np.allclose([cut[0]["from"][1], cut[0]["to"][1]], -0.504, atol=1e-5) and cut[0]["seen_m"] == 0
    assert np.linalg.norm(np.subtract(cut[0]["to"], cut[0]["from"])) == pytest.approx(0.60, abs=1e-4)
    clean(o, sp)
    P = physics.table_pieces(o.outline, N, D)
    assert min(q[1] for p in P for q in p["hull"]) == pytest.approx(-0.504, abs=1e-4)


def test_past_the_box_a_found_side_closes_the_table_and_the_two_meshes_fit():
    o, sp = make(WIDE, [side(WIDE, k) for k in range(4)])
    assert clean(o, sp) == pytest.approx(0.78, abs=1e-4) and kinds(o) == ["found"] * 4
    a, b = to.parts(o)
    assert a[0][:, 1].min() == pytest.approx(-0.504, abs=1e-6) and b[0][:, 1].min() == pytest.approx(-0.90, abs=1e-6)
    assert -0.504 < b[0][:, 1].max() <= -0.504 + 2 * CELL + 1e-6                                     # one cell under the other
    ends = lambda V: np.unique(np.round(V[np.abs(V[:, 1] + 0.504) < 1e-6], 6), axis=0)
    assert np.array_equal(ends(a[0]), ends(b[0]))                                              # the same corners on the cut


def test_a_side_is_not_drawn_on_where_a_camera_looked_through():
    table = np.array([(0.0, -0.40), (0.60, -0.40), (0.60, 0.30), (0.45, 0.30), (0.45, 0.40), (0.0, 0.40)])   # a corner is missing
    whole = rect(0.0, -0.40, 0.60, 0.40)
    sp = support(table)
    X = sp.cell_centres()
    sp.completed &= ~((X[..., 0] > 0.45) & (X[..., 1] > 0.30))
    slot = GRID[within(rect(0.45, 0.30, 0.50, 0.40), GRID)]                                    # and this much of it a camera looked through
    o, _ = make(None, [side(whole, 1, 0.1, 0.8), side(whole, 2, 0.3, 0.9)], through=slot, sp=sp)
    X = o.V[o.F].mean(1)
    assert not ((X[:, 0] > 0.47) & (X[:, 1] > 0.33)).any()
    clean(o, sp)
    o, _ = make(None, [side(whole, 1, 0.1, 0.8), side(whole, 2, 0.3, 0.9)], sp=sp)             # nobody did: the corner is there
    assert np.linalg.norm(o.V[:, :2] - whole[2], axis=1).min() < 1e-5


def test_a_side_too_unsure_is_not_used():
    square = rect(0.0, -0.40, 0.60, 0.40)
    wrong = rect(0.0, -0.40, 0.55, 0.40)
    assert make(square, [side(wrong, 1, sd=0.0101)])[0].V[:, 0].max() > 0.58
    o = make(square, [side(wrong, 1, sd=0.0099)])[0]
    X = o.V[np.abs(o.V[:, 1]) < 0.25]
    assert X[:, 0].max() == pytest.approx(0.55, abs=1e-6)


def test_scraps_go_and_holes_stay_only_where_a_camera_looked_through():
    square = rect(0.0, -0.40, 0.60, 0.40)
    sp = support(square)
    at = lambda x, y: tuple(np.floor(np.array([(base([[x, y]])[0] - sp.o) @ e for e in (sp.u, sp.v)]) / CELL).astype(int) - sp.ij0)
    for x, y in ((0.20, 0.0), (0.21, 0.0), (0.20, 0.01)):                                     # nobody measured here
        sp.observed[at(x, y)] = sp.completed[at(x, y)] = False
    hole = GRID[within(rect(0.35, -0.10, 0.45, 0.0), GRID)]                                    # a camera looked through here
    for q in hole:
        sp.observed[at(*q)] = sp.completed[at(*q)] = False
    sp.observed[at(0.68, 0.0)] = sp.observed[at(0.69, 0.0)] = True                             # an island
    o, _ = make(None, [side(square, k) for k in range(4)], through=hole, sp=sp)
    X = o.V[o.F].mean(1)[:, :2]
    assert X[:, 0].max() < 0.60
    assert not within(rect(0.37, -0.08, 0.43, -0.02), X).any()
    assert within(rect(0.19, -0.01, 0.22, 0.02), X).any()
    assert 0.465 < clean(o, sp) < 0.475


def test_a_thing_over_the_edge_leaves_the_tables_edge_where_it_is():
    square = rect(0.0, -0.40, 0.60, 0.40)
    sp = support(square)
    foot = rect(0.52, -0.05, 0.68, 0.10)                                                       # its foot counts as table in the cells
    C = sp.cell_centres()
    sp.completed |= within(foot, C.reshape(-1, 3)[:, :2]).reshape(sp.shape) & ~sp.observed
    cells = sp.observed.copy(), sp.completed.copy()
    o, _ = make(None, [side(square, k) for k in range(4)], sp=sp)
    assert np.nanmax(np.abs(off_line(o, square, 1))) < 0.05
    assert np.array_equal(cells[0], sp.observed) and np.array_equal(cells[1], sp.completed)    # what decides about the things


def test_without_any_side_the_border_is_smooth_and_says_so():
    sp = support(rect(0.0, -0.40, 0.90, 0.40))
    o = to.make(sp, [], [], None, BOX)
    assert set(kinds(o)) == {"not_seen"} and o.V[:, 0].max() == pytest.approx(0.704, abs=1e-6)
    clean(o, sp)
    assert to.parts(o)[1] is None


def test_the_simulations_table_without_the_note_and_with_one():
    assert not physics.table_pieces([], N, D)
    o, _ = make(TURNED, [side(TURNED, k) for k in range(4)])
    P = physics.table_pieces(o.outline, N, D)
    assert len(P) == 1
    top = np.array([p for p in P[0]["hull"] if abs(p[2] - TOP) < 1e-6])
    assert len(top) == 4 and max(np.linalg.norm(TURNED - q[:2], axis=1).min() for q in top) < 1e-4


def standing(x, y, half=0.03, lift=0.0):
    """A thing's corners, its foot on the table."""
    P = rect(x - half, y - half, x + half, y + half)
    return np.concatenate([base(P) + [0, 0, lift], base(P) + [0, 0, lift + 0.1]])


def told_of(o, why):
    return [p for p in o.outline if why in p.get("why", "")]


NEAR_SIDE_OPEN = [side(WIDE, k) for k in (1, 2, 3)]                                            # nobody saw where it ends past y = -0.504


@pytest.mark.parametrize("things, end, name", [
    ({"cup": (0.3, -0.60)}, -0.65, "cup"),                                                     # past the cut: its whole foot and the rim
    ({"cup": (0.3, -0.464)}, -0.514, "cup"),                                                   # in the box, its foot 10 mm from the cut
    ({"cup": (0.3, -0.60), "box": (0.1, -0.70)}, -0.75, "box"),                                # the farther one counts
])
def test_where_nobody_saw_the_end_the_table_goes_on_under_what_stands_there(things, end, name):
    o, sp = make(WIDE, NEAR_SIDE_OPEN, things={k: standing(*xy) for k, xy in things.items()})
    assert o.V[:, 1].min() == pytest.approx(end, abs=1e-5)
    far = [p for p in o.outline if p["kind"] == "not_seen"]                                    # one straight cut over the whole side
    assert len(far) == 1 and far[0]["why"] == f"carried on under {name}" and far[0]["seen_m"] == 0
    assert np.allclose([far[0]["from"][1], far[0]["to"][1]], end, atol=1e-5)
    assert abs(far[0]["to"][0] - far[0]["from"][0]) == pytest.approx(0.60, abs=1e-4)
    clean(o, sp)
    assert min(q[1] for p in physics.table_pieces(o.outline, N, D) for q in p["hull"]) == pytest.approx(end, abs=1e-4)
    json.dumps(o.outline)


def test_what_does_not_stand_on_the_table_at_the_cut_changes_nothing():
    was, _ = make(WIDE, NEAR_SIDE_OPEN)
    for V in (standing(0.3, 0.0), standing(0.3, -0.60, lift=0.03), standing(0.75, -0.60)):     # far inside, in the air, past a found side
        o, _ = make(WIDE, NEAR_SIDE_OPEN, things={"cup": V})
        assert o.outline == was.outline and np.array_equal(o.V, was.V) and np.array_equal(o.F, was.F)
    small = rect(0.0, -0.40, 0.60, 0.40)                                                       # its cells end in the box: no cut of ours
    was, _ = make(small, [side(small, 1)])
    assert make(small, [side(small, 1)], things={"cup": standing(0.3, -0.60)})[0].outline == was.outline


def test_a_thing_never_carries_the_table_past_a_found_side():
    o, sp = make(WIDE, [side(WIDE, k) for k in range(4)], things={"cup": standing(0.3, -0.95)})
    assert kinds(o) == ["found"] * 4 and clean(o, sp) == pytest.approx(0.78, abs=1e-4)
    o, sp = make(WIDE, NEAR_SIDE_OPEN, things={"cup": standing(0.58, -0.60)})                  # half of it past the side beside the cut
    assert o.V[:, 0].max() == pytest.approx(0.60, abs=1e-5) and o.V[:, 1].min() == pytest.approx(-0.65, abs=1e-5)
    clean(o, sp)


def test_a_thing_never_carries_the_table_over_a_place_a_camera_looked_through():
    gap = rect(0.15, -0.60, 0.25, -0.55)
    o, sp = make(WIDE, NEAR_SIDE_OPEN, through=GRID[within(gap, GRID)], things={"cup": standing(0.45, -0.65)})
    X = o.V[o.F].mean(1)[:, :2]
    assert not within(rect(0.16, -0.59, 0.24, -0.56), X).any() and not ((X[:, 0] < 0.24) & (X[:, 1] < -0.56)).any()
    assert X[within(rect(0.42, -0.68, 0.48, -0.62), X)].size
    o, _ = make(WIDE, NEAR_SIDE_OPEN, through=GRID[within(rect(0.0, -0.60, 0.60, -0.55), GRID)], things={"cup": standing(0.45, -0.65)})
    assert o.V[:, 1].min() == pytest.approx(-0.504, abs=1e-5)                                  # between the table and the thing


def test_a_found_side_that_ends_past_the_box_leaves_no_tooth_beside_it():
    """A few border points past the end of a side make no strip of their own."""
    wide = rect(0.0, -0.90, 0.80, 0.40)
    edge = np.r_[np.c_[np.full(300, 0.80), np.linspace(-0.40, 0.39, 300)], np.c_[np.full(20, 0.76), np.linspace(-0.43, -0.40, 20)]]
    seen = GRID[within(rect(0.60, -0.40, 0.80, 0.40), GRID) | within(rect(0.60, -0.43, 0.76, -0.40), GRID)]   # a little further in, past the side's end
    o, sp = make(wide, [side(wide, 1, 0.5 / 1.3, 0.95), side(wide, 2)], rest=edge, on=seen)
    past = o.V[o.V[:, 0] > 0.704 + 1e-6]
    assert past[:, 0].max() == pytest.approx(0.80, abs=1e-5) and past[:, 1].min() == pytest.approx(-0.40, abs=3e-3)
    assert "measured" not in kinds(o)
    clean(o, sp)


STRAIGHT_ON = "straight on from the found side"


def test_a_found_side_runs_straight_on_to_where_the_table_is_cut():
    """The cells lack 5 cm along the side's unseen end: that stretch lies on the side's line too, and the file says that nobody saw it."""
    short = np.array([(0.0, -0.90), (0.549, -0.90), (0.549, -0.15), (0.60, -0.15), (0.60, 0.40), (0.0, 0.40)])
    sides = [side(WIDE, 1, 0.65, 0.9), side(WIDE, 2), side(WIDE, 3)]
    for things, end in (({}, -0.504), ({"cup": standing(0.3, -0.60)}, -0.65)):
        sp = support(short, ragged=0.004)
        C = sp.cell_centres()
        sp.completed &= ~((C[..., 0] > 0.555) & (C[..., 1] < -0.15))                          # nor did the build fill them in
        o, _ = make(None, sides, sp=sp, things=things)
        assert np.linalg.norm(o.V[:, :2] - [0.60, end], axis=1).min() < 1e-5
        p = told_of(o, STRAIGHT_ON)
        assert len(p) == 1 and p[0]["kind"] == "not_seen" and p[0]["seen_m"] == 0
        assert np.allclose([p[0]["from"][0], p[0]["to"][0]], 0.60, atol=1e-5) and min(p[0]["from"][1], p[0]["to"][1]) == pytest.approx(end, abs=1e-5)
        assert clean(o, sp) == pytest.approx(0.60 * (0.40 - end), abs=1e-4)


def test_a_found_side_does_not_run_on_into_an_arm_or_over_a_hole_or_past_a_round_corner_or_where_the_cells_end():
    tee = np.array([(0.0, -0.90), (0.68, -0.90), (0.68, -0.30), (0.60, -0.30), (0.60, 0.40), (0.0, 0.40)])      # it goes on past the line there
    o, sp = make(None, [side(WIDE, 1, 0.75, 0.9), side(WIDE, 3)], sp=support(tee), on=GRID[within(tee, GRID)])
    assert not told_of(o, STRAIGHT_ON) and within(rect(0.62, -0.49, 0.66, -0.33), o.V[o.F].mean(1)[:, :2]).any()
    gap = GRID[within(rect(0.55, -0.45, 0.65, -0.35), GRID)]
    o, sp = make(WIDE, [side(WIDE, 1, 0.75, 0.9), side(WIDE, 3)], through=gap, sp=support(np.array(
        [(0.0, -0.90), (0.60, -0.90), (0.60, -0.45), (0.55, -0.45), (0.55, -0.35), (0.60, -0.35), (0.60, 0.40), (0.0, 0.40)]), ragged=0.004, through=gap))
    assert not told_of(o, STRAIGHT_ON) and not within(rect(0.57, -0.43, 0.60, -0.37), o.V[o.F].mean(1)[:, :2]).any()
    a = np.linspace(0, np.pi / 2, 40)
    bow = np.c_[0.40 + 0.20 * np.cos(a), -0.35 - 0.20 * np.sin(a)]                            # its corner is round, and that was measured
    table = np.r_[[(0.0, 0.40), (0.0, -0.55)], bow[::-1], [(0.60, 0.40)]]
    o, sp = make(table, [side(WIDE, 1, 0.75, 0.9), side(WIDE, 3)], rest=bow, on=GRID[within(table, GRID)])
    assert not told_of(o, STRAIGHT_ON) and "measured" in kinds(o)
    small = rect(0.0, -0.44, 0.60, 0.40)                                                       # no camera saw why the cells end there
    assert not told_of(make(small, [side(WIDE, 1, 0.75, 0.9)])[0], STRAIGHT_ON)
