"""The table's straight sides (tablesides.py) on drawn tables whose true outline is known: two fixed cameras' depth and colour
pictures of a slab over a floor, with what makes a table odd. The tests say what the finder should give, in mm."""
from functools import lru_cache
import cv2
import numpy as np
import pytest

from teleop_recon import tablesides
from teleop_recon.geom import look_at

FLOOR_M, THICK_M = -0.75, 0.04      # under the table's top
TABLE, FACE, FLOOR, WALL = (150, 128, 104), (104, 86, 70), (72, 74, 78), (186, 186, 180)
KD, WH_D = np.array([[200.0, 0, 199.5], [0, 200, 179.5], [0, 0, 1]]), (400, 360)      # the wide depth picture
KC, WH_C = np.array([[372.0, 0, 321], [0, 374, 182], [0, 0, 1]]), (640, 360)          # the colour picture, at half its size
FINE = 2                            # colour rays per pixel, each way
TOL_M, HARD_M = 0.002, 0.003        # how near the truth a side is all along: a plain table's, and one with something in the way
CORNER_M = 0.02                     # a side runs no further than this past its true end


def rect(x0, y0, x1, y1):
    return np.array([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], float)


PLAIN = rect(-0.45, -0.32, 0.45, 0.32)
ELL = np.array([(-0.5, -0.35), (0.5, -0.35), (0.5, 0.0), (0.0, 0.0), (0.0, 0.35), (-0.5, 0.35)])
TURN = np.linspace(0, 2 * np.pi, 120, endpoint=False)
ROUND = 0.45 * np.stack([np.cos(TURN), np.sin(TURN)], 1)


def slab(top, z1, z0, colour, face, foot=None):
    """A standing thing's faces [(corners (n, 3), colour)]: its top (counter-clockwise) at z1, its foot (the same outline if not
    given) at z0."""
    foot = top if foot is None else foot
    T, F = np.c_[top, np.full(len(top), z1)], np.c_[foot, np.full(len(foot), z0)]
    return [(T, colour)] + [(np.array([F[i], F[j], T[j], T[i]]), face) for i in range(len(top)) for j in [(i + 1) % len(top)]]


def draw(faces, K, T, wh, fine=1):
    """The nearest face along every ray -> depth (m, 0: none), colour (float). T: the faces' frame to the camera."""
    w, h = wh[0] * fine, wh[1] * fine
    x, y = ((np.arange(w) + 0.5) / fine - 0.5 - K[0, 2]) / K[0, 0], ((np.arange(h) + 0.5) / fine - 0.5 - K[1, 2]) / K[1, 1]
    Z, I = np.full((h, w), np.inf), np.zeros((h, w, 3))
    for P, colour in faces:
        P = P @ T[:3, :3].T + T[:3, 3]
        n = np.cross(P[1] - P[0], P[2] - P[0])
        off = n @ P[0]
        C = []                                                  # what of it lies in front of the camera
        for a, b in zip(P, np.roll(P, -1, 0)):
            if a[2] > 0.05:
                C.append(a)
            if (a[2] > 0.05) != (b[2] > 0.05):
                C.append(a + (b - a) * (0.05 - a[2]) / (b[2] - a[2]))
        if len(C) < 3:
            continue
        p = np.array(C)[:, :2] / np.array(C)[:, 2:]
        (c0, r0), (c1, r1) = ((np.searchsorted(x, v[0]), np.searchsorted(y, v[1])) for v in (p.min(0), p.max(0)))
        flip = np.zeros((r1 - r0, c1 - c0 + 1), np.int32)       # a ray is inside when it has crossed the outline an odd number of times
        for a, b in zip(p, np.roll(p, -1, 0)):
            r = np.arange(*np.searchsorted(y, sorted((a[1], b[1]))))
            if len(r):
                at = a[0] + (y[r] - a[1]) * (b[0] - a[0]) / (b[1] - a[1])
                np.add.at(flip, (r - r0, np.searchsorted(x, at) - c0), 1)
        r, c = np.nonzero(np.cumsum(flip, 1)[:, :-1] % 2)
        r, c = r + r0, c + c0
        z = off / (n[0] * x[c] + n[1] * y[r] + n[2])
        k = z < Z[r, c]
        Z[r[k], c[k]], I[r[k], c[k]] = z[k], colour
    return np.where(np.isfinite(Z), Z, 0), I


def depth_picture(faces, T, rng):
    """... as the depth camera gives it: 2 mm of noise, and at a jump in depth the far side's first points missing or between."""
    z, _ = draw(faces, KD, T, WH_D)
    near = cv2.erode(z, np.ones((3, 3)))
    jump = z - near > 0.05
    luck = rng.random(z.shape)
    d = z + rng.normal(0, 0.002, z.shape)
    d[jump & (luck < 0.6)] = 0
    k = jump & (luck > 0.6) & (luck < 0.8)
    d[k] = (near + (z - near) * rng.random(z.shape))[k]
    d[z == 0] = 0
    return d.astype(np.float32)


def colour_picture(faces, T, rng):
    _, I = draw(faces, KC, T, WH_C, FINE)
    I = cv2.GaussianBlur(cv2.resize(I, WH_C, interpolation=cv2.INTER_AREA), (0, 0), 0.7)
    return np.clip(I + rng.normal(0, 1.5, I.shape), 0, 255).round().astype(np.uint8)


def eye(azimuth, elevation, far, at=(0, 0)):
    """A camera's place: far (m) from a point of the table, on this side of it (degrees)."""
    a, e = np.radians([azimuth, elevation])
    at = np.array([*at, 0.0])
    return look_at(at + far * np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)]), at)


EYES = dict(left=eye(-125, 42, 1.2), right=eye(-35, 38, 1.25))
FRONT = dict(left=eye(-117, 42, 1.15, (0, 0.05)), right=eye(-64, 38, 1.2, (0, 0.05)))
LEVEL = np.eye(4)


def pose(turn=0.0, tilt=0.0, z=0.0):
    """The table's frame in the base frame: turned about the upright (degrees), tilted (degrees), at this height (m)."""
    M = np.eye(4)
    M[:3, :3] = cv2.Rodrigues(np.radians(tilt) * np.array([0.6, 0.8, 0]))[0] @ cv2.Rodrigues(np.radians([0, 0, float(turn)]))[0]
    M[:3, 3] = 0.1, -0.05, z
    return M


def pictures(faces, eyes=EYES, M=LEVEL, seed=0):
    """What find() is given: the faces (table's frame) seen by these cameras (their places are in the base frame)."""
    rng, got = np.random.default_rng(seed), {}
    floor = [(np.array([(-6, -6, FLOOR_M), (6, -6, FLOOR_M), (6, 6, FLOOR_M), (-6, 6, FLOOR_M)], float), FLOOR)]
    for c, T in eyes.items():
        S = T @ M
        got[c] = dict(depth=dict(K=KD, T=T, depth=depth_picture(faces + floor, S, rng)),
                      colour=dict(K=KC, T=T, img=colour_picture(faces + floor, S, rng), valid=np.ones(WH_C[::-1], bool)))
    return got


def moved(got, name, by, what=("depth", "colour")):
    """The same pictures with a camera's place wrong by this much (base frame, m): what it sees lands there."""
    T = got[name]["depth"]["T"].copy()
    T[:3, 3] -= T[:3, :3] @ np.asarray(by, float)
    return {**got, name: {k: dict(v, T=T) if k in what else v for k, v in got[name].items()}}


def found(got, M=LEVEL):
    """find()'s sides in the table's frame: [(ends (2, 2), outward (2,), side)], and the rest (n, 3)."""
    n = M[:3, 2]
    sides, rest = tablesides.find(n, -n @ M[:3, 3], got)
    back = lambda p: (np.asarray(p) - M[:3, 3]) @ M[:3, :3]
    out = []
    for s in sides:
        ends = back([s.a, s.b])
        assert np.abs(ends[:, 2]).max() < 1e-6 and abs(s.out @ n) < 1e-6 and abs(s.out @ (s.b - s.a)) < 1e-6
        out.append((ends[:, :2], (s.out @ M[:3, :3])[:2], s))
    return out, back(rest)


def edges(outline):
    return list(zip(outline, np.roll(outline, -1, 0)))


def off(side, edge):
    """How far a found side's ends stand off a true edge (m, outward positive), and where along it (m from its start)."""
    p, q = edge
    e = (q - p) / np.linalg.norm(q - p)
    return (side[0] - p) @ [e[1], -e[0]], np.sort((side[0] - p) @ e)


def is_of(side, edge, within=0.03):
    p, q = edge
    e, L = (q - p) / np.linalg.norm(q - p), np.linalg.norm(q - p)
    d, t = off(side, edge)
    return side[1] @ [e[1], -e[0]] > 0.98 and np.abs(d).max() < within and min(t[1], L) - max(t[0], 0) > 0.5 * (t[1] - t[0])


def tell(sides):
    return "; ".join(f"({a[0]:.3f} {a[1]:.3f}) to ({b[0]:.3f} {b[1]:.3f}) sd {s.sd * 1000:.1f} mm" for (a, b), _, s in sides) or "no side"


def check(sides, outline, tol, want=None, share=0.7):
    """Each wanted edge (all) has one side, near it all along, over this share of it and not past its ends; no other side."""
    E = edges(outline)
    wrong = []
    for i in range(len(E)) if want is None else want:
        mine = [s for s in sides if is_of(s, E[i])]
        L = np.linalg.norm(E[i][1] - E[i][0])
        if len(mine) != 1:
            wrong.append(f"edge {i}: {len(mine)} sides")
            continue
        d, t = off(mine[0], E[i])
        if np.abs(d).max() > tol:
            wrong.append(f"edge {i}: {d[0] * 1000:.1f} and {d[1] * 1000:.1f} mm off at its ends")
        if t[1] - t[0] < share * L or t[0] < -CORNER_M or t[1] > L + CORNER_M:
            wrong.append(f"edge {i}: from {t[0]:.3f} to {t[1]:.3f} of {L:.3f} m")
    more = [s for s in sides if not any(is_of(s, e) for e in E)]
    if more:
        wrong.append("no edge there: " + tell(more))
    assert not wrong, " | ".join(wrong) + " || found " + tell(sides)


@lru_cache(None)
def plain():
    return pictures(slab(PLAIN, 0, -THICK_M, TABLE, FACE))


def over_the_edge(high):
    return slab(PLAIN, 0, -THICK_M, TABLE, FACE) + slab(rect(-0.1, 0.32 - 0.1, 0.1, 0.32 + 0.06), high, 0.0005, (60, 96, 150), (44, 70, 112))


def over_the_near_edge(high):
    return slab(PLAIN, 0, -THICK_M, TABLE, FACE) + slab(rect(-0.1, -0.32 - 0.06, 0.1, -0.32 + 0.1), high, 0.0005, (60, 96, 150), (44, 70, 112))


def with_a_cloth(colour, near=False):
    y = (-0.28, -0.05) if near else (0.05, 0.28)
    return slab(PLAIN, 0, -THICK_M, TABLE, FACE) + slab(rect(-0.4, y[0], 0.4, y[1]), 0.001, 0.0005, colour, colour)


LONG = rect(-0.45, -1.4, 0.45, 0.35)                            # it runs on under the cameras and behind them
FOOT = PLAIN + 0.015 * np.sign(PLAIN)
BENCH = rect(-0.45, -0.32, 0.45, 0.35)


def at_a_wall():
    wall = np.array([(-2, 0.35, FLOOR_M), (2, 0.35, FLOOR_M), (2, 0.35, 1.2), (-2, 0.35, 1.2)])
    return slab(BENCH, 0, -THICK_M, TABLE, FACE) + [(wall, WALL)]


def test_a_plain_table_has_its_four_sides_and_no_other():
    check(found(plain())[0], PLAIN, TOL_M)


@pytest.mark.parametrize("turn, tilt, z", [(12, 0, 0), (0, 2, -0.19), (12, 2, 0.15)])
def test_a_turned_a_tilted_and_a_raised_table_have_theirs(turn, tilt, z):
    M = pose(turn, tilt, z)
    eyes = {c: T @ np.linalg.inv(pose(0, 0, z)) for c, T in EYES.items()}
    check(found(pictures(slab(PLAIN, 0, -THICK_M, TABLE, FACE), eyes, M), M)[0], PLAIN, TOL_M)


@pytest.mark.parametrize("high", [0.12, 0.02])
@pytest.mark.parametrize("scene", [over_the_edge, over_the_near_edge])
def test_a_side_goes_straight_on_behind_a_box_that_stands_out_over_it(scene, high):
    check(found(pictures(scene(high)))[0], PLAIN, HARD_M)


def test_a_side_outside_both_pictures_is_not_made_up():
    sides, _ = found(pictures(slab(LONG, 0, -THICK_M, TABLE, FACE), FRONT))
    assert not [s for s in sides if (np.abs(s[0][:, 1] + 1.4) < 0.05).any()], tell(sides)
    check(sides, LONG, HARD_M, want=[1, 2, 3], share=0.2)


def test_a_side_at_60_degrees_to_the_picture_rows_is_one_side():
    # every step along a row then has the same direction, right at the limit of what counts as facing the side's way
    eyes = dict(left=eye(-120, 42, 1.15, (0, 0.05)), right=eye(-60, 38, 1.2, (0, 0.05)))
    check(found(pictures(slab(LONG, 0, -THICK_M, TABLE, FACE), eyes))[0], LONG, HARD_M, want=[1, 2, 3], share=0.2)


def test_a_round_table_has_no_straight_side_but_a_border():
    sides, rest = found(pictures(slab(ROUND, 0, -THICK_M, TABLE, FACE)))
    assert not sides, tell(sides)
    r = np.linalg.norm(rest[:, :2], axis=1)
    assert np.percentile(np.abs(r - 0.45), 90) < 0.012
    assert len(np.unique((np.degrees(np.arctan2(rest[:, 1], rest[:, 0])) // 10).astype(int))) >= 33      # of 36: all round


@pytest.mark.parametrize("near", [False, True])
@pytest.mark.parametrize("colour", [(242, 242, 238), (22, 22, 26)], ids=["white cloth", "dark mat"])
def test_a_side_does_not_move_onto_a_cloth_or_mat_that_ends_beside_it(colour, near):
    check(found(pictures(with_a_cloth(colour, near)))[0], PLAIN, HARD_M)


def test_the_side_is_the_slabs_upper_edge_where_the_lower_one_stands_out():
    check(found(pictures(slab(PLAIN, 0, -0.03, TABLE, FACE, FOOT)))[0], PLAIN, HARD_M)


def test_a_table_at_a_wall_ends_at_the_wall_or_says_nothing_there():
    sides, _ = found(pictures(at_a_wall(), FRONT))
    E = edges(BENCH)
    for s in sides:
        if is_of(s, E[2], 0.1):
            assert np.abs(off(s, E[2])[0]).max() < HARD_M, tell([s])
    check(sides, BENCH, HARD_M, want=[0, 1, 3])


def test_the_sides_at_an_inner_corner_end_there():
    check(found(pictures(slab(ELL, 0, -THICK_M, TABLE, FACE)))[0], ELL, HARD_M)


def test_a_side_lies_between_two_cameras_that_disagree_a_little_and_says_so():
    sides, _ = found(moved(plain(), "right", (0, 0.003, 0)))
    check(sides, PLAIN, 0.004)
    for i, lo, hi in ((0, -0.003, 0), (2, 0, 0.003)):           # outward: the right camera's line is 3 mm in, or out
        s = next(s for s in sides if is_of(s, edges(PLAIN)[i]))
        d, _ = off(s, edges(PLAIN)[i])
        assert d.min() > lo - 0.0007 and d.max() < hi + 0.0007, (i, d)
        assert np.abs(d).max() < 2 * s[2].sd and s[2].sd > 0.001, (i, d, s[2].sd)


@pytest.mark.parametrize("by", [0.012, 0.03])
def test_no_side_where_two_cameras_disagree(by):
    sides, _ = found(moved(plain(), "right", (0, by, 0)))
    assert not [s for s in sides if abs(s[1][1]) > 0.7], tell(sides)


@pytest.mark.xfail(strict=True, reason="the slab's lower edge, moved with the colour, lands within 5 mm of the depth's side and is read for it")
def test_no_side_where_colour_and_depth_disagree():
    got = plain()
    for c in EYES:
        got = moved(got, c, (0, 0.015, 0), ("colour",))
    sides, _ = found(got)
    assert not [s for s in sides if abs(s[1][1]) > 0.7], tell(sides)
