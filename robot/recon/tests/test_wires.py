"""Lines in pictures -> whole cables in space: a small table drawn as pictures, so the truth is known."""
import cv2
import numpy as np
import pytest

from teleop_recon import wiredepth, wirelines, wires

K, W, H = np.array([[600.0, 0, 320], [0, 600, 240], [0, 0, 1]]), 640, 480
BLACK, BLUE = (28, 28, 30), (40, 62, 95)


def _look(eye, at):
    z = np.subtract(at, eye) / np.linalg.norm(np.subtract(at, eye))
    x = np.cross(z, [0, 0, 1.0])
    x /= np.linalg.norm(x)
    T = np.eye(4)
    T[:3, :3] = np.stack([x, np.cross(z, x), z])
    T[:3, 3] = -T[:3, :3] @ eye
    return T


FIXED = {"left": _look([0.75, 0.55, 0.5], [0.25, 0, 0]), "right": _look([0.7, -0.6, 0.5], [0.25, 0, 0])}
s = np.linspace(0, 1, 300)
BOW = np.c_[0.08 + 0.32 * s, 0.07 * np.sin(5 * s), 0.0025 + 0.06 * np.sin(np.pi * s)]       # a cable over the table
FLAT = BOW * [1, 1, 0] + [0, 0, 0.0025]
SEAM = np.c_[-0.05 + 0.6 * s, np.full(300, 0.13), np.zeros(300)]


def _surface(n=41):
    """The table as a mesh."""
    x, y = np.meshgrid(np.linspace(-0.3, 0.8, n), np.linspace(-0.5, 0.5, n))
    i = np.arange(n * n).reshape(n, n)
    a, b, c, d = i[:-1, :-1].ravel(), i[:-1, 1:].ravel(), i[1:, 1:].ravel(), i[1:, :-1].ravel()
    return np.c_[x.ravel(), y.ravel(), 0 * x.ravel()], np.r_[np.c_[a, b, c], np.c_[a, c, d]]


def _shot(T, things, box=None):
    """A picture of the table from T, with its lines. things: (P, r, colour); box: (x0, y0, x1, y1) a grey thing in front."""
    im = np.full((H, W, 3), 170, np.uint8)
    for P, r, colour in things:
        X = P @ T[:3, :3].T + T[:3, 3]
        q = X[:, :2] / X[:, 2:] * 600 + [320, 240]
        for a, b, z in zip(q[:-1], q[1:], X[:, 2]):
            cv2.line(im, np.round(a * 16).astype(int).tolist(), np.round(b * 16).astype(int).tolist(), colour,
                     max(int(round(1200 * r / z)), 1), cv2.LINE_AA, 4)
    if box:
        im[box[1]:box[3], box[0]:box[2]] = 150
    im = np.clip(cv2.GaussianBlur(im, (0, 0), 0.7) + np.random.default_rng(1).normal(0, 1.5, im.shape), 0, 255).astype(np.uint8)
    p = dict(img=im, valid=np.ones((H, W), bool), K=K, T=T, w=W, h=H)
    return p, wirelines.find(im, p["valid"], 1)


def _table(*things, hidden={}, arm=()):
    """The state and the lines of the fixed pictures, hidden: {camera: box}, and of the arm's from the places `arm`."""
    V, F = _surface()
    state, found = dict(plate={}, median={}, keys=[], masks={}, plane=(np.array([0, 0, 1.0]), 0.0), V=V, F=F, arm=[]), {}
    x, y = np.meshgrid(np.arange(W), np.arange(H))
    for name, T in FIXED.items():
        state["plate"][name], found[name + " plate"] = _shot(T, things, hidden.get(name))
        down = (np.stack([(x - 320) / 600, (y - 240) / 600, np.ones(x.shape)], -1) @ T[:3, :3])[..., 2]
        z = np.where(down < -0.05, (T[:3, :3].T @ T[:3, 3])[2] / np.minimum(down, -0.05), 0)
        state["median"][name] = K, T, z.astype(np.float32)
    for i, eye in enumerate(arm):
        p, found[f"arm {i}"] = _shot(_look(eye, [0.25, 0, 0]), things)
        state["arm"].append(dict(p, name=f"arm {i}"))
    return state, found


def _length(w):
    return np.linalg.norm(np.diff(w["P"], axis=0), axis=1).sum()


def _off(P, truth):
    """mm from each point to the true line, and back."""
    d = np.linalg.norm(np.asarray(P)[:, None] - truth[None], axis=2) * 1000
    return d.min(1), d.min(0)


# ----------------------------------------------------------------------------------------------------------------- whole cables
def test_a_cable_over_the_table_is_one_piece_at_the_right_place():
    out = wires.solve(*_table((BOW, 0.0025, BLACK)))["wires"]
    assert len(out) == 1 and out[0]["views"] == ["left plate", "right plate"]
    off, back = _off(out[0]["P"], BOW)
    assert np.median(off) < 2 and np.percentile(off, 95) < 8 and (back < 6).mean() > 0.95
    assert abs(out[0]["r"] - 0.0025) < 0.0013 and np.mean(np.array(out[0]["cls"]) == 0) > 0.75


def test_seams_and_prints_give_no_tube():
    page = np.array([[0.15, -0.1, 0], [0.35, -0.1, 0], [0.35, 0.05, 0], [0.15, 0.05, 0], [0.15, -0.1, 0]])
    assert wires.solve(*_table((SEAM, 0.0008, (120, 120, 120)), (page, 0.0006, (110, 112, 115))))["wires"] == []


def test_a_table_without_wires_gives_none():
    assert wires.solve(*_table()) == dict(wires=[], poses={})


def test_what_one_picture_shows_lies_on_what_is_behind_it():
    state, found = _table((FLAT, 0.0025, BLACK))
    found["right plate"] = []
    state["median"] = {c: (K, T, 0 * z) for c, (K, T, z) in state["median"].items()}
    assert wires.solve(state, found)["wires"] == []                         # the other one sees the place, and no line there
    state["plate"]["right"]["valid"] = np.zeros((H, W), bool)               # now it is hidden from it
    out = wires.solve(state, found)["wires"]
    assert len(out) == 1 and set(out[0]["cls"]) == {2}
    assert np.abs(np.array(out[0]["P"])[:, 2]).max() < 0.006 and np.median(_off(out[0]["P"], FLAT)[0]) < 3


def test_a_cable_on_the_table_that_only_the_arm_shows():
    around = [(0.25 + 0.3 * np.cos(a), 0.3 * np.sin(a), 0.35) for a in np.arange(0.2, 6, 0.6)]
    state, found = _table((FLAT, 0.0025, BLACK), (SEAM, 0.0012, BLACK), arm=around)
    found["right plate"] = found["left plate"] = []
    assert wires.solve(state, found)["wires"] == []                         # the fixed pictures see the place, and no line there
    for p in state["plate"].values():
        p["valid"] = np.zeros((H, W), bool)                                 # now it is hidden from them
    out = wires.solve(state, found)["wires"]
    assert len(out) == 1 and np.median(_off(out[0]["P"], FLAT)[0]) < 1.5 and out[0]["views"] == []     # and not the straight seam


def test_a_cable_on_the_table_that_a_fixed_picture_shows_half_of_is_there_once_and_whole():
    around = [(0.25 + 0.3 * np.cos(a), 0.3 * np.sin(a), 0.35) for a in np.arange(0.2, 6, 0.6)]
    state, found = _table((FLAT, 0.0025, BLACK), arm=around)
    found["right plate"] = []
    state["plate"]["right"]["valid"] = np.zeros((H, W), bool)               # the robot stands before all of it here
    line = max(found["left plate"], key=lambda l: len(l["xy"]))             # and before the second half there
    found["left plate"] = [{k: v[:len(line["xy"]) // 2] if isinstance(v, np.ndarray) and len(v) == len(line["xy"]) else v
                            for k, v in line.items()}]
    x = int(line["xy"][len(line["xy"]) // 2][0])
    side = np.arange(W) > x if line["xy"][-1][0] > x else np.arange(W) < x
    state["plate"]["left"]["valid"] = np.tile(~side, (H, 1))
    out = wires.solve(state, found)["wires"]
    assert len(out) == 1 and _length(out[0]) > 0.9 * np.linalg.norm(np.diff(FLAT, axis=0), axis=1).sum()


def test_with_one_fixed_camera_and_the_same_every_time():
    state, found = _table((FLAT, 0.0025, BLUE))
    assert wires.solve(state, found) == wires.solve(state, found)
    for k in ("plate", "median"):
        del state[k]["right"]
    del found["right plate"]
    assert len(wires.solve(state, found)["wires"]) == 1


# ----------------------------------------------------------------------------------------------------------------------- parts
def test_an_end_goes_on_in_one_other_end_only():
    a, b, c = [(i, 0) for i in range(3)]
    assert wires.pair([(0.2, a, c), (0.1, a, b), (0.3, b, c)], 1.0) == {a: b, b: a}
    assert wires.pair([(1.1, a, b)], 1.0) == {}


def test_an_even_bow_goes_on_across_its_gap():
    A, B, a = np.array([-0.0173, 0, 0]), np.array([0.0173, 0, 0]), np.radians(62)      # a third of a circle of 20 mm is missing
    assert wires.goes_on(A, np.array([np.cos(a), np.sin(a), 0]), B, np.array([-np.cos(a), np.sin(a), 0]), 0.06, 0.02, 0.004, 0.004) is not None
    assert wires.goes_on(A, np.array([np.cos(a), np.sin(a), 0]), B, np.array([np.cos(a), np.sin(a), 0]), 0.06, 0.02, 0.004, 0.004) is None


def test_a_blue_cable_in_the_shade_is_like_a_blue_one_and_a_black_one_is_not():
    k = wires.alike(np.array([BLUE, np.multiply(BLUE, 0.55), BLACK], float) * wires.LIT)
    assert k[0, 1] and not k[0, 2] and not k[1, 2]
    k = wires.alike(np.array([BLUE, (14, 22, 34), (22, 25, 28), (26, 19, 14)], float) * [[1], [0.95], [1], [1]])
    assert k[0, 1] and not k[0, 2] and not k[1, 2] and k[2, 3]


def test_a_blue_line_does_not_go_on_in_a_black_one():
    x = np.arange(0.0, 100, 2)
    line = lambda x, c: dict(xy=np.c_[x, 0 * x + 50], w=np.full(len(x), 5.0), rgb=np.tile(np.array(c, float), (len(x), 1)))
    for c, n in ((22, 25, 28), 2), ((15, 25, 45), 1):
        assert len(wires.chains([line(x, (11, 26, 49)), line(x + 108, c)])) == n


def test_the_choice_asks_for_the_look_of_a_wire():
    w = dict(look=3.0, px=150, d=0.005, bundle=0.0, room=0.0, far=0.8)
    for sam in (True, None):
        assert wires.stays(w, sam) and not wires.stays(dict(w, look=-6.0), sam)
        assert not wires.stays(dict(w, room=0.9), sam) and not wires.stays(dict(w, far=1.5), sam)      # the room behind the scan


def test_a_short_guessed_wire_that_one_picture_shows_not_surely_needs_something_to_bear_it_out(monkeypatch):
    monkeypatch.setattr(wires, "stays", lambda w, sam, by=0.0: by == 0)     # a wire by its look, but not surely
    state, found = _table((FLAT[:200], 0.0025, BLACK))
    found["right plate"], state["plate"]["right"]["valid"] = [], np.zeros((H, W), bool)
    readings, state["median"] = state["median"], {c: (K, T, 0 * z) for c, (K, T, z) in state["median"].items()}
    assert wires.solve(state, found)["wires"] == []                         # an edge or a print is as likely
    state["median"] = readings
    (w,), views = wires.cables(state, found)[:2]
    w = dict(w, cls=np.full(len(w["X"]), 2), bundle=0.0)
    assert not wires.borne(w, None, views)                                  # it lies on what the depth camera reads
    assert wires.borne(dict(w, X=w["X"] + [0, 0, 0.05]), None, views)       # the depth camera looks past it: it hangs there
    assert wires.borne(dict(w, bundle=0.9), None, views) and wires.borne(dict(w, views={0, 1}), None, views)
    assert wires.borne(dict(w, cls=np.zeros(len(w["X"]), int)), None, views)


def test_a_cable_of_the_hue_and_width_of_a_sure_one_is_one_and_a_black_one_is_not():
    w = lambda c, d, look, px: dict(look=look, px=px, d=d, bundle=0.0, room=0.0, far=0.8, cls=np.zeros(9), rgb=np.full((9, 3), c, float))
    dark = (22, 25, 28)
    for sam in (True, None):
        W = [w(BLUE, 0.005, 5.0, 300), w(dark, 0.005, 5.0, 300)] + [w(*a, 1.0, 60) for a in ((BLUE, 0.006), (dark, 0.005), (BLUE, 0.009), ((63, 55, 42), 0.005))]
        wires._kin(W, sam)
        assert [bool(wires.stays(x, sam)) for x in W] == [True, True, True, False, False, False]


def test_a_wire_is_built_once_and_wires_that_cross_do_not_touch():
    n = len(BOW)
    w = dict(X=BOW, d=0.005, cls=np.zeros(n, int), rgb=np.zeros((n, 3)))
    assert len(wires.alone([w, dict(w, X=BOW + [0, 0, 0.0005], cls=np.ones(n, int))], [])) == 1
    across = np.c_[np.full(n, BOW[150, 0]), BOW[150, 1] + np.linspace(-0.1, 0.1, n), np.full(n, BOW[150, 2])]
    a, b = wires.alone([w, dict(w, X=across)], [])
    assert _off(a["X"], b["X"])[0].min() > 0.8 * 1000 * wires.FILL * 0.005


def test_of_two_copies_the_better_known_stays_and_what_the_other_shows_alone():
    n, views = len(BOW), [wires.fixed(_table()[0], "left", [])]
    w = dict(X=BOW[:200], d=0.005, cls=np.zeros(200, int), rgb=np.zeros((200, 3)), views=set())
    copy = dict(w, X=BOW + [0, 0, 0.004], cls=np.full(n, 2), rgb=np.zeros((n, 3)), views={0})
    a, b = wires.once([copy, w], views)
    assert a is w and abs(len(b["X"]) - (n - 200)) < 12
    assert len(wires.once([dict(copy, X=BOW + [0, 0, 0.03]), w], views)) == 2     # one beside it is no copy


def test_what_the_choice_left_out_of_a_picture_is_built_and_nothing_twice(monkeypatch):
    monkeypatch.setattr(wires, "stays", lambda w, sam, by=0.0: True)
    state, found = _table((BOW, 0.0025, BLACK))
    (w,), views, _, _, R = wires.cables(state, found)
    half = {k: v[:len(w["X"]) // 2] if k in ("X", "cls", "rgb") else v for k, v in w.items()}
    more = wires.missed([half], R, views, state["plane"], None)
    assert len(more) == 1 and np.median(_off(more[0]["X"], BOW)[0]) < 5
    assert np.any([_off(BOW, x["X"])[0] < 12 for x in (half, more[0])], 0).mean() > 0.95
    assert wires.missed([w], R, views, state["plane"], None) == []
    for r in R[0] + R[1]:                                                  # borne out by nothing but the picture's own depth
        r.update({"with": np.full(len(r["z"]), -1), "says_arm": np.full(len(r["z"]), np.nan)})
    assert not any((x["cls"] == 0).mean() > 0.2 for x in wires.missed([half], R, views, state["plane"], None))


def test_a_line_takes_its_distance_from_the_wire_beside_it_not_from_the_end_of_one_it_goes_past(monkeypatch):
    monkeypatch.setattr(wires, "stays", lambda w, sam: True)
    monkeypatch.setattr(wires, "borne", lambda w, sam, views: True)
    monkeypatch.setattr(wires, "_empty", lambda X, views: np.zeros(1, bool))
    state, found = _table((BOW, 0.0025, BLACK))
    (w,), views, _, _, R = wires.cables(state, found)
    n = len(w["X"]) // 2
    half = {k: v[:n] if k in ("X", "cls", "rgb") else v for k, v in w.items()}
    q, r = views[0].uv(w["X"])[0], max(R[0], key=lambda r: len(r["z"]))
    side = 20 * wires.unit(np.gradient(q, axis=0))[:, ::-1] * [1, -1]
    def told(k, by):
        m = len(q[k])
        line = dict(r, xy=q[k] + by * side[k], w=np.full(m, 5.0), s=np.ones(m), seen=np.ones(m), rgb=w["rgb"][k], z=np.full(m, 0.7), known=np.zeros(m, bool),
                    says_arm=np.full(m, np.nan), **{"with": np.full(m, -1)})
        return [x["bundle"] for x in wires.missed([half], [[line], []], views, state["plane"], None)]
    assert told(slice(10, n - 10), 1)[0] > 0.8 and told(slice(n + 3, None), 0)[0] < 0.1


def test_a_gap_in_a_line_between_two_parts_that_stand_is_closed_and_a_choice_not_asked(monkeypatch):
    monkeypatch.setattr(wires, "stays", lambda w, sam: True)
    state, found = _table((BOW, 0.0025, BLACK))
    (w,), views, _, _, R = wires.cables(state, found)
    n = len(w["X"]) // 4
    a, b = [{k: v[p] if k in ("X", "cls", "rgb") else v for k, v in w.items()} for p in (slice(0, n - 5), slice(n + 5, None))]
    monkeypatch.setattr(wires, "stays", lambda w, sam: False)
    more = wires.missed([a, b], R, views, state["plane"], None)
    assert len(more) == 1 and wires.along(more[0]["X"])[-1] < wires.GAP_M and np.median(_off(more[0]["X"], BOW)[0]) < 5
    assert wires.missed([a], R, views, state["plane"], None) == []


def test_a_wire_on_the_table_ends_where_a_fixed_picture_shows_none(monkeypatch):
    state, found = _table((FLAT[:200], 0.0025, BLACK))
    monkeypatch.setattr(wires, "cables", lambda s, f, log, real=wires.cables: ([],) + real(s, f)[1:4] + ([[], []],))
    monkeypatch.setattr(wires, "lying", lambda *a: [dict(X=FLAT, d=0.005, rgb=np.array(BLACK, float))])
    (w,) = wires.solve(state, found)["wires"]
    assert 0.6 < _length(w) / _length(dict(P=FLAT)) < 0.75


def _wire(P, d=0.005):
    return dict(X=P, cls=np.zeros(len(P), int), rgb=np.tile(np.array(BLUE, float), (len(P), 1)), d=d, views={0})


def test_two_ends_whose_way_is_hidden_are_one_cable_unless_it_turns_back_there_and_an_open_way_is_none():
    on = lambda turn: np.pi * turn * np.r_[np.zeros(40), np.linspace(0, 1, 16), np.ones(40)]
    for turn, box, n in (0.2, True, 1), (0.2, False, 2), (1.0, True, 2):
        U = np.cumsum(np.c_[np.cos(on(turn)), np.sin(on(turn))], 0) * 0.004
        U = np.c_[U - U[48] + [0.2, 0], np.full(len(U), 0.003)]
        p, _ = _shot(_look([0.2, 0.2, 0.7], [0.2, 0, 0]), [])
        v = wires.fixed(dict(_table()[0], plate=dict(left=p)), "left", [])
        q = v.uv(U[40:-40])[0]
        v.img, v.over = p["img"], wires._way_of([]) + (np.zeros(9),)
        if box:
            v.valid = v.valid.copy()
            v.valid[int(q[:, 1].min()) - 9:int(q[:, 1].max()) + 9, int(q[:, 0].min()) - 9:int(q[:, 0].max()) + 9] = 0
        assert len(wires.joined([_wire(U[:40]), _wire(U[-40:])], [v])) == n


def test_a_line_takes_the_distance_of_no_line_of_another_colour():
    from types import SimpleNamespace as N
    v = N(uv=lambda X: (X[:, :2] * 1000, X[:, 2]))
    X = np.stack([np.linspace(0, 0.1, 21), np.zeros(21), np.full(21, 0.4)], 1)
    line = lambda blue: dict(X=X, xy=X[:, :2] * 1000, z=X[:, 2] + 0.01, w=np.full(21, 8.0), blue=blue, read=np.ones(21, bool),
                             **{"with": np.full(21, -1), "where": np.full(21, -1)})
    for other, told in ((True, 21), (False, 0)):
        r = line(True)
        wiredepth._told([r], [line(other)], v)
        assert np.isfinite(r["told"]).sum() == told


def test_two_like_cables_that_meet_where_nothing_shows_which_goes_on_end_there():
    v = wires.fixed(_table()[0], "left", [])
    v.img, v.over, v.valid = np.full((H, W, 3), 170, np.uint8), wires._way_of([]) + (np.zeros(9),), v.valid.copy()
    v.valid[:, 280:320] = 0
    strand = lambda x, y: _wire(v.C + v.rays(np.c_[np.linspace(x, x + 90, 90), np.full(90, y)]) * 0.9)
    for apart, n in (100, 2), (8, 4):                   # far apart each goes on in its own, close together either could
        assert len(wires.joined([strand(x, 250 + y) for x in (185, 325) for y in (0, apart)], [v])) == n


def test_ends_are_not_joined_past_the_edge_of_the_picture_nor_far_apart_behind_each_other():
    v = wires.fixed(_table()[0], "left", [])
    ray = lambda px: v.C + v.rays(np.array(px, float)) * np.full(len(px), 0.9)[:, None]
    y = np.linspace(100, 300, 150)
    v.img, v.over = np.full((H, W, 3), 170, np.uint8), wires._way_of([]) + (np.zeros(9),)
    v.valid = np.zeros_like(v.valid)
    v.valid[:90] = True
    for x, n in (300, 1), (4, 2):
        P = ray(np.c_[np.full(150, x), y])
        assert len(wires.joined([_wire(P[:64]), _wire(P[-64:])], [v])) == n
    P = ray(np.c_[np.full(150, 300), y])
    assert len(wires.joined([_wire(P[:64]), _wire(v.C + (P[-64:] - v.C) * 1.4)], [v])) == 2


def test_the_assumed_part_of_a_wire_goes_where_a_fixed_picture_shows_none(monkeypatch):
    state, found = _table((BOW[:150], 0.0025, BLACK))
    w = dict(_wire(BOW), cls=np.repeat([0, 2], 150), rgb=np.tile(np.array(BLACK, float), (300, 1)))
    monkeypatch.setattr(wires, "cables", lambda s, f, log, real=wires.cables: ([w],) + real(s, f)[1:])
    monkeypatch.setattr(wires, "lying", lambda *a: [])
    monkeypatch.setattr(wires, "stays", lambda w, sam, by=0.0: True)
    got = wires.solve(state, found)["wires"]
    assert max(np.array(g["P"])[:, 0].max() for g in got) < BOW[165, 0]


def test_a_guessed_bit_that_turns_towards_a_place_shown_empty_goes_with_it_and_a_straight_one_stays():
    a = np.arange(40) * 0.004
    straight, hook = np.c_[a, 0 * a, 0 * a], wires._evenly(np.r_[np.c_[a[:20], 0 * a[:20], 0 * a[:20]], np.c_[np.full(20, a[19]), a[1:21], 0 * a[:20]]],
                                                           np.zeros(40, int), np.zeros((40, 3)))["X"]
    guess, empty = np.arange(40) >= 18, np.arange(40) >= 22
    assert wires._beside(straight, guess, empty).sum() == 18                # only what is empty
    assert wires._beside(hook[:40], guess[:len(hook)], empty[:len(hook)]).argmax() == 18


def test_what_is_not_measured_is_not_where_the_depth_camera_looks_through(monkeypatch):
    P = BOW + [0, 0, 0.06]                                                  # it reads the table behind the whole cable, in both pictures
    for colour, n in (BLUE, 2), (BLACK, 1):                                 # (a black cable gives it no readings anyway)
        state, found = _table((P, 0.0025, colour))
        w = dict(wires._evenly(P, np.repeat([0, 1, 0], 100), np.tile(np.array(colour, float), (300, 1))), d=0.005, views={0, 1})
        monkeypatch.setattr(wires, "cables", lambda s, f, log, w=w, real=wires.cables: ([w],) + real(s, f)[1:4] + ([[], []],))
        monkeypatch.setattr(wires, "lying", lambda *a: [])
        monkeypatch.setattr(wires, "stays", lambda w, sam, by=0.0: True)
        got = wires.solve(state, found)["wires"]
        monkeypatch.undo()
        assert len(got) == n and all(set(g["cls"]) == ({0} if n == 2 else {0, 1}) for g in got)


def test_a_wire_does_not_go_over_from_one_cable_to_another(monkeypatch):
    """Two cables, 60 mm behind each other and beside each other in the left picture; the right picture shows nothing between them."""
    left = -FIXED["left"][:3, :3].T @ FIXED["left"][:3, 3]
    P = BOW + [0, 0, 0.03]
    ray = (P - left) / np.linalg.norm(P - left, axis=1)[:, None]
    beside = np.cross(ray, np.gradient(P, axis=0))
    Q = P + 0.06 * ray + 0.02 * beside / np.linalg.norm(beside, axis=1)[:, None]
    state, found = _table((P[:158], 0.0025, BLACK), (Q[142:], 0.0025, BLACK))
    X = np.r_[P[:140], P[140:160] + np.linspace(0, 1, 20)[:, None] * (Q[140:160] - P[140:160]), Q[160:]]
    w = dict(wires._evenly(X, np.repeat([0, 2, 0], [140, 20, 140]), np.tile(np.array(BLACK, float), (300, 1))), d=0.005, views={0, 1})
    monkeypatch.setattr(wires, "cables", lambda s, f, log, real=wires.cables: ([w],) + real(s, f)[1:4] + ([[], []],))
    monkeypatch.setattr(wires, "lying", lambda *a: [])
    monkeypatch.setattr(wires, "stays", lambda w, sam, by=0.0: True)
    got = sorted((np.array(g["P"]) for g in wires.solve(state, found)["wires"]), key=lambda g: g[:, 0].min())
    assert len(got) == 2 and _off(got[0], P)[0].max() < 10 and _off(got[1], Q)[0].max() < 10


def test_a_short_bit_that_would_not_stay_goes_on_with_a_cable_but_does_not_stand_alone(monkeypatch):
    state, found = _table((BOW, 0.0025, BLACK))
    w, bit, alone = [dict(wires._evenly(X, np.zeros(len(X), int), np.tile(np.array(BLACK, float), (len(X), 1))), d=0.005, views={0, 1}, room=0.0)
                     for X in (BOW[:200], BOW[230:270], BOW[:40] + [0, 0.2, 0])]
    monkeypatch.setattr(wires, "cables", lambda s, f, log, real=wires.cables: ([w, bit, alone],) + real(s, f)[1:4] + ([[], []],))
    monkeypatch.setattr(wires, "lying", lambda *a: [])
    monkeypatch.setattr(wires, "missed", lambda *a: [])
    monkeypatch.setattr(wires, "stays", lambda w, sam, by=0.0: len(w["X"]) > 30)
    got = wires.solve(state, found)["wires"]
    assert len(got) == 1 and np.array(got[0]["P"])[:, 0].max() > BOW[260, 0] and _off(got[0]["P"], BOW)[0].max() < 5


def test_a_short_guess_that_turns_goes_where_a_picture_that_shows_the_rest_of_the_cable_shows_none(monkeypatch):
    a, real = np.linspace(0, np.pi, 60)[1:], wires.cables
    turn = BOW[250] + 0.03 * np.c_[np.sin(a), 1 - np.cos(a), 0 * a]
    for P, views, goes in (np.r_[BOW[:251], turn], {0, 1}, True), (np.r_[BOW[:251], turn], {0}, False), (BOW, {0, 1}, False):
        state, found = _table((P, 0.0025, BLACK))
        w = dict(wires._evenly(P, np.zeros(len(P), int), np.tile(np.array(BLACK, float), (len(P), 1))), d=0.005, views=views, room=0.0)
        w["cls"][-24:] = 2                                                  # guessed, and the left picture shows no line there
        q = wires.fixed(state, "left", []).uv(w["X"][-16:])[0]
        for l in found["left plate"]:
            on = wires.cKDTree(q).query(l["xy"])[0] > 3
            l.update({k: v[on] for k, v in l.items() if np.ndim(v) and len(v) == len(on)})
        for name, to in (("lying", lambda *a: []), ("missed", lambda *a: []), ("stays", lambda *a, **k: True), ("settle", lambda *a: None)):
            monkeypatch.setattr(wires, name, to)
        monkeypatch.setattr(wires, "cables", lambda s, f, log, w=w: ([w],) + real(s, f)[1:4] + ([[], []],))
        assert (sum(len(g["P"]) for g in wires.solve(state, found)["wires"]) < len(w["X"]) - 9) == goes


def test_a_line_that_looked_too_wide_lay_too_deep_and_comes_forward_with_its_width(monkeypatch):
    P, right = BOW + [0, 0, 0.04], -FIXED["right"][:3, :3].T @ FIXED["right"][:3, 3]
    ray = (P - right) / np.linalg.norm(P - right, axis=1)[:, None]
    state, found = _table((P, 0.0025, BLUE))
    of = lambda X, d, views: dict(wires._evenly(X, np.zeros(len(X), int), np.tile(np.array(BLUE, float), (len(X), 1))), d=d, views=views)
    W = [of(P + [0, 0.15, 0], 0.005, {0, 1}), of((P + 0.5 * wires.FILL * 0.002 * ray)[100:200], 0.007, {0})]        # 0.9 mm too deep
    monkeypatch.setattr(wires, "cables", lambda s, f, log, real=wires.cables: (W,) + real(s, f)[1:4] + ([[], []],))
    for name, to in (("lying", lambda *a: []), ("missed", lambda *a: []), ("stays", lambda *a, **k: True), ("settle", lambda *a: None)):
        monkeypatch.setattr(wires, name, to)
    long, wide = wires.solve(state, found)["wires"]
    assert wide["r"] == long["r"]
    fine = np.array([np.interp(np.linspace(0, 1, 20000), s, P[:, i]) for i in range(3)]).T
    assert _off(wide["P"], fine)[0].max() < 0.3 and _off(long["P"], fine + [0, 0.15, 0])[0].max() < 0.3


def test_a_bend_no_cable_makes_is_found_and_a_round_one_is_not():
    s, a = np.arange(0, 0.1, 0.004)[:, None], np.arange(0, np.pi, 0.1)
    V = np.r_[s[::-1] * [1, 0.2, 0], s[1:] * [1, -0.2, 0]]
    assert wires.tight(V, 0.01, wires.KINK).any()
    assert not wires.tight(0.04 * np.c_[np.cos(a), np.sin(a), 0 * a], 0.01).any()


def test_an_end_that_runs_up_to_a_bundle_goes_into_it():
    up = np.c_[np.linspace(0.17, 0.23, 40), np.linspace(-0.09, -0.02, 40), np.full(40, 0.1)]
    along = np.c_[np.linspace(0.1, 0.4, 100), np.zeros(100), np.full(100, 0.1)]
    a, b = [dict(X=X, d=0.005, cls=np.zeros(len(X), int), rgb=np.zeros((len(X), 3))) for X in (up, along)]
    grown, same = wires.into([a, b], [])
    assert np.abs(grown["X"][-1] - [0.232, 0, 0.1]).max() < 0.004 and set(grown["cls"][40:]) == {2} and same is b
    for other in (dict(b, rgb=b["rgb"] + BLUE), dict(b, d=0.009)):
        assert len(wires.into([a, other], [])[0]["X"]) == 40                # another kind of cable
    beside = dict(b, X=up + [0.01, 0.0, 0])                                  # it runs in a bundle already
    assert len(wires.into([a, b, beside], [])[0]["X"]) == 40
    view = wires.fixed(_table()[0], "left", [])                             # it sees the way, and nothing there
    assert len(wires.into([a, b], [view])[0]["X"]) == 40
    b = dict(a, X=np.array([0.246, 0.0, 0.1]) + (up - up[-1]) * -1)   # two ends that face each other meet once
    assert sum(len(w["X"]) for w in wires.into([a, b], [])) < 90


def test_the_robot_is_not_what_lies_behind_a_wire_that_passes_its_outline():
    state = _table()[0]
    X = BOW + [0, 0, 0.05]
    xy, z = wires.fixed(state, "left", []).uv(X)
    x, y = np.round(xy[150]).astype(int)
    state["median"]["left"][2][y - 40:y + 40, x - 15:x + 15] = 0.3          # the arm, half as far as the wire
    state["plate"]["left"]["valid"][y - 40:y + 40, x - 12:x + 12] = False   # and its outline, a little too narrow
    state["V"] = state["V"] + [5, 0, 0]                                     # the scan has nothing there
    known = (np.arange(300) < 90) | (np.arange(300) > 210)
    p = dict(xy=xy, z=np.where(known, z, np.nan), known=known, bundled=np.zeros(300, bool), w=np.full(300, 4.0))
    assert np.abs(wires._estimate(p, wires.fixed(state, "left", []), state["plane"]) - z).max() < 0.04


def test_a_cable_on_the_table_does_not_climb_onto_the_near_thing_its_line_ends_over():
    state = _table()[0]
    v = wires.fixed(state, "left", [])
    xy, z = v.uv(FLAT)
    x, y = np.round(xy[-4:]).astype(int).T
    v.back[y.min() - 1:y.max() + 2, x.min():x.max() + 1] = 0.4              # a post before the table, over the last points
    known = np.arange(300) < 150
    p = dict(xy=xy, z=np.where(known, z, np.nan), known=known, bundled=np.zeros(300, bool), w=np.full(300, 4.0))
    assert np.abs(wires._estimate(p, v, state["plane"]) - z).max() < 0.02
    p["known"][:] = False                                                   # nor when nothing of it is measured
    assert np.abs(wires._estimate(p, v, state["plane"]) - z).max() < 0.02


def test_no_tube_is_guessed_behind_a_panel_the_depth_camera_shows_in_far_apart_points():
    state = _table()[0]
    state["V"] = state["V"] + [5, 0, 0]                                     # the scan has nothing there
    m = state["median"]["left"][2]
    v = wires.fixed(state, "left", [])
    (x, y), = np.round(v.uv(np.array([[0.25, 0, 0.0]]))[0]).astype(int)
    sparse = np.zeros_like(m)
    sparse[::5, ::5] = m[::5, ::5]
    sparse[y - 60:y + 60:5, x - 80:x + 80:5] = 0.6                          # a panel before the table, a reading every 5 px
    state["median"]["left"] = *state["median"]["left"][:2], sparse
    v, xy = wires.fixed(state, "left", []), np.c_[np.linspace(x - 60, x + 60, 60), np.full(60, float(y))]
    p = dict(xy=xy, z=np.full(60, np.nan), known=np.zeros(60, bool), bundled=np.zeros(60, bool), w=np.full(60, 4.0))
    assert wires.at(v.behind, xy).min() > 0.7 and wires._estimate(p, v, state["plane"]).max() < 0.61
    sparse[::5, ::5] = m[::5, ::5]
    sparse[y - 15:y + 15:5, x - 15:x + 15:5] = 0.4                          # a few false readings on a glossy table are no thing
    v = wires.fixed(state, "left", [])
    assert wires.at(v.back, xy).min() > 0.7 and wires._estimate(p, v, state["plane"]).min() > 0.7


def test_a_picture_that_may_show_the_robot_beside_its_outline_does_not_call_a_place_on_the_table_empty():
    state, _ = _table()
    X, plane = FLAT[:150], state["plane"]
    assert wires._empty(X, [wires.fixed(state, "left", [])], wires.STUB, plane).all()
    state["median"]["left"][2][:] = 0                                       # no reading there
    v = wires.fixed(state, "left", [])
    assert wires._empty(X, [v], wires.STUB, plane).all()
    v.clear[:] = False                                                      # close to the robot's outline
    assert not wires._empty(X, [v], wires.STUB, plane).any() and wires._empty(X + [0, 0, 0.03], [v], wires.STUB, plane).all()


def test_cables_of_one_kind_get_one_colour_and_width():
    of = lambda n, rgb, d: dict(X=np.zeros((n, 3)), cls=np.zeros(n, int), rgb=np.tile(np.array(rgb, float), (n, 1)), d=d)
    blue, dark, thick, black, white = K = wires.kinds([of(90, (60, 90, 130), 0.005), of(30, (30, 46, 66), 0.0045),
                                                       of(20, (62, 92, 133), 0.009), of(50, (30, 32, 31), 0.003), of(50, (170, 171, 172), 0.003)])
    assert np.allclose(blue[0], np.array([60, 90, 130]) / wires.LIT) and all(np.allclose(k[0], blue[0]) for k in K[:3])
    assert (blue[1], dark[1], thick[1]) == (0.005, 0.005, 0.009) and black[0].max() < 50 and white[0].min() > 200
    for rgb, wide in (((60, 90, 130), 0.005), ((30, 32, 31), 0.007)):            # two blue strands look wide; a black cable may be
        assert wires.kinds([of(90, rgb, 0.005), of(20, rgb, 0.007)])[1][1] == wide


def test_a_blue_cable_is_not_black_for_its_assumed_part_or_its_shade():
    w = _wire(BOW)
    w["rgb"][100:], w["cls"][140:] = (21, 25, 30), 2
    (c, _), (b, _) = wires.kinds([w, dict(_wire(BOW[:290]), rgb=np.tile(np.array(BLUE, float), (290, 1)))])
    assert np.allclose(c, b)


def test_no_cable_lies_in_the_table_and_past_its_edge_none_is_lifted():
    state, _ = _table()
    v = wires.fixed(state, "left", [])
    X = FLAT + [0, 0, -0.0045]
    L = wires._laid(X, 0.0025, [v], state["plane"])
    assert L[:, 2].min() > 0.0024 and np.abs(L[:, 2] - 0.0025).max() < 0.0005 and np.linalg.norm(v.uv(L)[0] - v.uv(X)[0], axis=1).max() < 0.7
    assert np.allclose(wires._laid(BOW + [0, 0, 0.01], 0.0025, [v], state["plane"]), BOW + [0, 0, 0.01])
    deep, (x, y) = FLAT[::4] - [0, 0, 0.009], np.round(v.uv(X[150:151])[0][0]).astype(int)
    v.behind[y - 8:y + 9, x - 8:x + 9] += 0.05                              # the depth camera's table has a dent
    assert np.abs(wires._laid(deep, 0.0025, [v], state["plane"])[:, 2] - 0.0025).max() < 0.001
    v.behind = v.behind + 0.2                                               # no table there
    assert np.allclose(wires._laid(X, 0.0025, [v], state["plane"]), X)


def test_a_tube_is_closed_and_round():
    V, F = wires.tube(BOW[::10], 0.0025)
    e = np.sort(np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]), 1)
    assert (np.unique(e, axis=0, return_counts=True)[1] == 2).all()
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    volume, length = np.einsum("ij,ij->", a, np.cross(b, c)) / 6, np.linalg.norm(np.diff(BOW[::10], axis=0), axis=1).sum()
    assert volume == pytest.approx(length * np.pi * 0.0025 ** 2, rel=0.1)       # and its faces look outwards


def test_a_picture_is_moved_onto_the_wires_or_left_where_it_is():
    true = _look([0.25, 0.3, 0.4], [0.25, 0, 0])
    things = (BOW, 0.0025, BLACK), (FLAT * [1, -1, 1] + [0.05, 0.05, 0], 0.0025, BLUE)
    W = [dict(P=P, colour=np.tile(c, (len(P), 1))) for P, _, c in things]
    p, lines = _shot(true, things)
    p.update(name="arm 0", T=true.copy())
    p["T"][:3, 3] += [0.004, -0.003, 0.002]
    p["T"][:3, :3] = cv2.Rodrigues(np.radians([0.3, -0.4, 0.5]))[0] @ p["T"][:3, :3]

    def px(T):
        X = BOW @ T[:3, :3].T + T[:3, 3]
        return X[:, :2] / X[:, 2:] * 600

    assert np.median(np.abs(px(p["T"]) - px(true))) > 3
    assert np.median(np.abs(px(wires.onto(p, lines, W)) - px(true))) < 1
    assert wires.onto(p, [], W) is None                                      # nothing to go by


def test_a_part_of_assumed_distance_takes_that_of_the_measured_one_it_goes_on_in():
    state, found = _table((BOW, 0.0025, BLACK))
    (w,), views, _, _, _ = wires.cables(state, found)
    n = len(w["X"]) // 2
    a, b = [dict(w, X=w["X"][p], cls=np.full(len(w["X"][p]), c), rgb=w["rgb"][p], views={1}) for p, c in ((slice(0, n - 1), 0), (slice(n + 1, None), 2))]
    r = b["X"] - views[1].C
    b["X"] = b["X"] + 0.02 * wires.unit(r)
    both = wires.into([a, b], views)
    assert np.linalg.norm(both[1]["X"][0] - a["X"][-1]) < 0.001 and _off(both[1]["X"], BOW)[0].max() < 14   # 20 before


def test_a_line_keeps_to_the_middle_of_what_the_depth_camera_reads_on_it():
    state, found = _table((BOW + [0, 0, 0.06], 0.0025, BLUE))
    v = wires.fixed(state, "left", found["left plate"])
    v.show(found["left plate"])
    l, other = max(found["left plate"], key=lambda l: len(l["xy"])), wires.fixed(state, "right", [])
    other.show([])
    n, no = len(l["xy"]), np.zeros((len(l["xy"]), wiredepth.STEPS), np.float32)
    far = v.uv(BOW + [0, 0, 0.06])[1]
    true = far[np.argmin(np.linalg.norm(v.uv(BOW + [0, 0, 0.06])[0][None] - l["xy"][:, None], axis=2), 1)]
    many = np.repeat(np.arange(n), 60)
    own = many, true[many] + np.random.default_rng(1).normal(0, 0.003, len(many))
    r, = wiredepth.courses([dict(l, id=0, blue=True, seen=np.ones(n, bool), own=own, beside=None, arm=no, arms=no)], v, other)
    assert np.median(np.abs(r["z"] - true)) < 0.002                         # 13 mm before: 60 readings said yes to all within 13 mm


def test_a_patch_of_false_readings_is_not_the_wire_that_crosses_it_and_a_narrow_strip_is():
    state, found = _table((FLAT, 0.0025, BLUE))
    k, T, z = state["median"]["left"]
    l = max(found["left plate"], key=lambda l: len(l["xy"]))
    for wide, reads in ((60, False), (5, True)):                            # nearer by 12 cm: all about the wire, or on it alone
        m = z.copy()
        for x, y in np.round(l["xy"]).astype(int):
            m[y - wide:y + wide + 1, x - wide:x + wide + 1] = z[y, x] - 0.12
        v = wires.fixed(dict(state, median=dict(state["median"], left=(k, T, m))), "left", [])
        v.show(found["left plate"])
        assert (len(wires.own_depth(dict(l, blue=True), v)[0]) > 0) == reads


def test_two_strands_side_by_side_keep_their_own_distances():
    strands = [BOW + [0, 0, 0.06], BOW + [0, 0.012, 0.048]]
    state, found = _table(*[(P, 0.0025, BLUE) for P in strands], arm=((0.3, -0.1, 0.45), (0.2, 0.1, 0.45)))
    k, T, z = state["median"]["right"]                                      # the depth camera reads both, in the right picture only
    for X in np.concatenate(strands) @ T[:3, :3].T + T[:3, 3]:
        a, b = np.round(X[:2] / X[2] * 600 + [320, 240]).astype(int)
        z[b - 2:b + 3, a - 2:a + 3] = X[2] - 0.0025
    _, views, _, _, R = wires.cables(state, found)
    for P in strands:
        q = views[1].uv(P)[0]
        r = min(R[1], key=lambda r: np.median(np.linalg.norm(q[None] - r["xy"][:, None], axis=2).min(1)))
        assert np.percentile(_off(r["X"], P)[0], 90) < 6                    # both more than 100 before: on the table
