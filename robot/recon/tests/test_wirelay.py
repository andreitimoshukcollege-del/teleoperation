"""wirelay: the arm camera's pictures laid on each other along the table by the lines they show, and onto the fixed cameras'."""
import cv2
import numpy as np

from teleop_recon import wirelay as L
from teleop_recon import wires as W

s = np.linspace(0, 1, 400)[:, None]
SEAM = np.hstack([-0.1 + 0.7 * s, -0.29 + 0 * s])
CABLE = np.hstack([0.1 + 0.35 * s, -0.12 - 0.1 * np.cos(9 * s) * (1 - s / 2)])
TAPE = np.vstack([np.hstack([0.45 + 0 * s, 0.05 + 0.1 * s]), np.hstack([0.45 + 0.05 * s, 0.15 + 0 * s])])
LINES = [(SEAM, 10), (CABLE, -60), (TAPE, 90)]
K = np.array([[900.0, 0, 480], [0, 900.0, 270], [0, 0, 1]])
WRONG = {"k0": (0.02, -0.01, 1.5), "k1": (-0.03, 0.01, -2), "k2": (0.0, 0.028, 0.5), "k3": (0.012, 0.02, -1),
         "k4": (-0.02, -0.02, 2), "k5": (0.03, 0.0, 0)}
MIDDLE = {"k0": (0.2, -0.2), "k1": (0.25, -0.15), "k2": (0.3, -0.2), "k3": (0.35, -0.1), "k4": (0.3, -0.05),
          "k5": (0.25, -0.25)}


def camera(at, to):
    z = np.subtract(to, at) / np.linalg.norm(np.subtract(to, at))
    x = np.cross(z, [0, 0, 1])
    R = np.stack([x / np.linalg.norm(x), np.cross(z, x / np.linalg.norm(x)), z])
    return np.vstack([np.c_[R, -R @ np.asarray(at, float)], [0, 0, 0, 1]])


SIDE = camera((-0.3, -0.1, 0.4), (0.3, -0.15, 0))
TRUE = {n: camera((x - 0.1 + 0.03 * int(n[1]), y - 0.12, 0.45), (x, y, 0)) for n, (x, y) in MIDDLE.items()}


def project(P, T):
    q = (np.c_[P, np.full(len(P), L.LOW)] @ T[:3, :3].T + T[:3, 3]) @ K.T
    return q[:, :2] / q[:, 2:]


def picture(lines=LINES):
    """The fixed camera's picture with these lines in it."""
    im = np.full((540, 960, 3), 120, np.uint8)
    for P, c in lines:
        cv2.polylines(im, [np.round(project(P, SIDE) * 16).astype(np.int32)], False, (120 + c,) * 3, 3, cv2.LINE_AA, 4)
    return {"left plate": im}


def depth(up=()):
    """Its depth of the bare table, and of these lines 5 cm over it."""
    y, x = np.mgrid[:540, :960]
    ray = np.stack([(x - 480) / 900, (y - 270) / 900, np.ones((540, 960))], -1) @ SIDE[:3, :3]
    z = -np.linalg.inv(SIDE)[2, 3] / np.minimum(ray[..., 2], -1e-3)
    over = cv2.dilate((picture(up)["left plate"][..., 0] != 120).astype(np.uint8), np.ones((9, 9)))
    return {"left plate": (K, SIDE, (z - 0.05 * over).astype(np.float32))}


def found(lines, T):
    """What the finder gives of these lines in a picture."""
    out = []
    for P, c in lines:
        xy = project(P[::3], T)
        xy = xy[((xy > 5) & (xy < [955, 535])).all(1)]
        if len(xy) > 8:
            out.append(dict(xy=xy, w=np.full(len(xy), 4.0), c=np.full(len(xy), c), rgb=np.full((len(xy), 3), 120.0 + c)))
    return out


def views(scale=1.0, but={}):
    """The solver's pictures: a fixed one, and the arm's with poses wrong by scale * WRONG; but {picture: other lines}. In each
    of the arm's is one more line, elsewhere in every one: something that stands."""
    every, lines = np.ones((540, 960)), found(but.get("left plate", LINES), SIDE)
    out = [W.View("left plate", dict(K=K, T=SIDE, valid=every), lines, {}, np.eye(4), False)]
    for i, (n, T) in enumerate(TRUE.items()):
        p = dict(K=K, T=T @ L.motion(scale * np.array(WRONG[n]), np.array(MIDDLE[n])), valid=every, still=0 * every)
        stands = np.array(MIDDLE[n]) + np.hstack([0.12 * s - 0.06, 0 * s + 0.045 * i - 0.1])
        out.append(W.View(n, p, found(but.get(n, LINES) + [(stands, -30)], T), {}, np.eye(4), True))
    return out


def off(v):
    """How far the camera of picture v is from where it was, along the table and over it, mm."""
    return 1000 * np.linalg.norm(np.linalg.inv(v.T0)[:3, 3] - np.linalg.inv(TRUE[v.name])[:3, 3])


def names(out):
    return [out[0].name] + sorted(v.name for v in out[1:])


def test_wrong_poses_are_put_right_and_the_shared_lines_given():
    out, lying = L.settle(views(), picture(), depth())
    assert names(out) == ["left plate", *WRONG] and (out[0].T0 == SIDE).all()
    assert max(map(off, out[1:])) < 4 and all(v.T is v.T0 for v in out[1:]), [*map(off, out[1:])]
    g = np.array([[x, y, 0, 1.0] for x in (0.2, 0.3) for y in (-0.2, -0.1)])
    q = np.array([(g @ (np.linalg.inv(v.T0) @ TRUE[v.name]).T)[:, :2] for v in out[1:]])
    assert np.linalg.norm(q - q.mean(0), axis=2).max() < 0.0005                 # one place of the table is one in all of them
    P = np.concatenate([c[0] for c in lying])
    assert np.abs(P[:, 2] - L.LOW).max() < 1e-6
    d = np.linalg.norm(P[:, None, :2] - np.concatenate([p for p, _ in LINES])[None], axis=2).min(1)
    assert np.percentile(d, 95) < 0.002                                                             # they are where they lie
    of = CABLE[np.linalg.norm(CABLE - np.mean(list(MIDDLE.values()), 0), axis=1) < 0.15]
    assert (np.linalg.norm(of[:, None] - P[None, :, :2], axis=2).min(1) < 0.004).mean() > 0.95      # all of the cable
    assert np.median((np.linalg.norm(P[:, None] - P[None], axis=2) + np.eye(len(P))).min(1)) > 0.003    # and each line once
    P, look, wide = max(lying, key=lambda c: len(c[0]))
    assert P.shape == (len(P), 3) and look.shape == (len(P), 4) and 0.0015 < np.median(wide) < 0.0025


def test_poses_good_enough_stay_as_they_are():
    v = views(0.1)
    before = [x.T0.copy() for x in v]
    out, lying = L.settle(v, picture(), depth())
    assert out is v and lying == [] and all((x.T0 == b).all() for x, b in zip(v, before))


def test_a_picture_that_shares_nothing_is_left_out():
    out, _ = L.settle(views(but={"k4": [(np.hstack([0.2 + 0.25 * s, 0.02 + 0.02 * np.sin(20 * s)]), -60)]}), picture(), {})
    assert names(out) == ["left plate"] + [n for n in WRONG if n != "k4"] and max(map(off, out[1:])) < 4


def test_a_picture_still_on_its_way_is_left_out(monkeypatch):
    place = L._Map.place

    def walks(table, v, reach, *how, **more):
        tops = place(table, v, reach, *how, **more)
        if "v" in v and v["v"].name == "k3" and reach < 0.01:       # in the last round
            v["calm"] = False
        return tops
    monkeypatch.setattr(L._Map, "place", walks)
    assert names(L.settle(views(), picture(), {})[0]) == ["left plate"] + [n for n in WRONG if n != "k3"]


def test_a_picture_leaves_a_few_that_lie_as_wrong_for_the_many():
    """Else the lines they share are there twice, and the fixed camera's picture fits either."""
    V = [L._flat(v) for v in views(0) for _ in range(2) if v.arm][:11]
    for v in V[:4]:
        v["m"] = np.array([0.0, 0.01, 0])
    for wide, *how in L.ROUNDS[2:]:
        table = L._Map(wide)
        for v in V[1:]:
            table.add(v)
        table.place(V[0], *how)
    assert np.abs(V[0]["m"][:2]).max() < 0.003


TWO = [(P + [0.0, 0.04], c) for P, c in LINES]


def test_without_one_clear_place_in_the_fixed_picture_none_of_the_arm_s_is_used():
    for lines in ([], LINES + TWO):
        out, lying = L.settle(views(but={"left plate": lines}), picture(lines), depth())
        assert names(out) == ["left plate"] and lying == []


def test_what_is_in_the_air_has_no_place_on_the_table():
    out, _ = L.settle(views(but={"left plate": LINES + TWO}), picture(LINES + TWO), depth(TWO))
    assert names(out) == ["left plate", *WRONG] and max(map(off, out[1:])) < 4


def test_the_best_places_are_compared_after_a_closer_look(monkeypatch):
    place = L._Map.place

    def coarse(table, v, *how, **more):
        tops = place(table, v, *how, **more)
        if "v" not in v and how[0] == L.FAR:                        # all the shared lines: the first look takes a wrong one
            v["m"] = tops[-1]
        return tops
    monkeypatch.setattr(L._Map, "place", coarse)
    assert max(map(off, L.settle(views(), picture(), depth())[0][1:])) < 4


def test_lines_close_together_are_no_agreement():
    """A cloth's pattern: wherever a picture lies, its lines fall on some of the others'."""
    cloth = [(np.hstack([0.1 + 0.35 * s, y + 0 * s]), -60) for y in np.arange(-0.3, 0.05, 0.012)]
    v = views(but={n: LINES + cloth for n in WRONG})
    assert L.settle(v, picture(), depth())[0] is not v


def test_two_of_the_arm_s_pictures_cannot_vouch_for_each_other():
    assert names(L.settle(views()[:3], picture(), depth())[0]) == ["left plate"]
