"""Lines in pictures -> wires in space: a small table drawn as lines only (no pictures), so the truth is known."""
import numpy as np
import pytest

from teleop_recon import wires, wirestep

K = np.array([[600.0, 0, 320], [0, 600, 240], [0, 0, 1]])


def _look(eye, at):
    z = np.subtract(at, eye) / np.linalg.norm(np.subtract(at, eye))
    x = np.cross(z, [0, 0, 1.0])
    x /= np.linalg.norm(x)
    T = np.eye(4)
    T[:3, :3] = np.stack([x, np.cross(z, x), z])
    T[:3, 3] = -T[:3, :3] @ eye
    return T


FIXED = {"left": _look([0.9, 0.7, 0.6], [0.25, 0, 0]), "right": _look([0.8, -0.8, 0.6], [0.25, 0, 0])}
ARM = {f"wrist {i}": _look([0.25 + 0.1 * np.cos(i), 0.14 * np.sin(i), 0.33], [0.24, 0.01 * (i % 3), 0]) for i in range(10)}
s = np.linspace(0, 1, 400)
# a bow in the middle
WIRE = np.c_[0.12 + 0.26 * s, 0.05 * np.sin(5 * s), 0.0025 + 0.035 * np.exp(-((s - 0.5) / 0.13) ** 2)]
SHADOW = np.c_[WIRE[:, :2] + (WIRE[:, 2:] - 0.0025) * [0.5, 0.9], np.zeros(400)]
SEAM = np.c_[-0.05 + 0.6 * s, np.full(400, 0.13), np.zeros(400)]


def _table(things=((WIRE, 0.0025, -80),), fixed=("left", "right"), arm=True):
    """The state and the lines; the arm frames' poses in it are a few mm wrong."""
    rng, lines = np.random.default_rng(3), {}

    def view(name, T):
        out = []
        for P, r, c in things:
            X = P @ T[:3, :3].T + T[:3, 3]
            uv = X[:, :2] / X[:, 2:] * 600 + [320, 240]
            keep = ((uv > 5) & (uv < [635, 475])).all(1)
            uv, z = uv[keep], X[keep, 2]
            l = np.r_[0, np.cumsum(np.linalg.norm(np.diff(uv, axis=0), axis=1))]
            t = np.arange(0, l[-1], 2.0)
            xy = np.stack([np.interp(t, l, uv[:, 0]), np.interp(t, l, uv[:, 1])], 1) + rng.normal(0, 0.2, (len(t), 2))
            out.append(dict(xy=xy.astype(np.float32), w=2 * r * 600 / np.interp(t, l, z), c=np.full(len(t), float(c)),
                            rgb=np.full((len(t), 3), 110.0 + c)))
        lines[name] = out
        return dict(K=K, T=T, valid=np.ones((480, 640), bool))
    plate = {c: view(c + " plate", FIXED[c]) for c in fixed}
    keys = []
    for name, T in ARM.items() if arm else ():
        off = np.eye(4)
        off[:3, 3] = rng.normal(0, 0.002, 3) + [0.001, -0.001, 0.001]
        keys.append(dict(view(name, T), name=name, T=T @ off, still=np.zeros((480, 640), bool), pose_ok=True))
    return dict(plate=plate, keys=keys, plane=(np.array([0, 0, 1.0]), 0.0), masks={}), lines


def _off(found, truth):
    P = np.concatenate([w["P"] for w in found])
    d = np.linalg.norm(P[:, None] - truth[None], axis=2) * 1000
    return d.min(1), d.min(0)


def test_a_standing_wire_is_found_with_its_height_and_thickness():
    W = wires.solve(*_table())["wires"]
    off, back = _off(W, WIRE)
    assert np.median(off) < 1.0 and np.percentile(off, 95) < 2.0 and (back < 3).mean() > 0.9
    assert abs(max(p[2] for w in W for p in w["P"]) - WIRE[:, 2].max()) < 0.002
    assert abs(W[0]["r"] - 0.0025) < 0.0003


def test_its_shadow_and_the_tables_seam_are_no_wires():
    W = wires.solve(*_table(((WIRE, 0.0025, -80), (SHADOW, 0.0025, -40), (SEAM, 0.0015, -40))))["wires"]
    assert len(W) and np.percentile(_off(W, WIRE)[0], 95) < 3.2        # the lying end is the unsure part


def test_two_seams_side_by_side_are_no_wires():
    """A table's edge and its rim, or both sides of a tape."""
    for beside in (0.008, 0.012):
        assert wires.solve(*_table(((SEAM, 0.0015, -40), (SEAM + [0, beside, 0], 0.0015, -40))))["wires"] == []


def test_a_seam_one_camera_shows_only_the_end_of_is_no_wire():
    state, lines = _table(((SEAM, 0.0025, -40),))
    l = lines["right plate"][0]
    x = np.linalg.inv(np.array(FIXED["right"])[:3, [0, 1, 3]]) @ np.c_[(l["xy"] - [320, 240]) / 600, np.ones(len(l["xy"]))].T
    lines["right plate"] = [{k: v[x[0] / x[2] > 0.41] for k, v in l.items()}]
    assert wires.solve(state, lines)["wires"] == []


def test_what_most_of_the_arms_pictures_do_not_show_is_no_wire():
    """A fixed camera's line and some of the arm's that meet it by chance."""
    state, lines = _table(((WIRE, 0.0025, -80), (SEAM, 0.0015, -40)), ("right",))
    for k in list(ARM)[3:]:
        lines[k] = lines[k][1:]
    assert wires.solve(state, lines)["wires"] == []


def test_a_printed_line_and_a_thin_line_are_no_wires():
    bend = np.c_[0.12 + 0.26 * s, 0.05 * np.sin(5 * s), np.full(400, 0.0025)]
    assert wires.solve(*_table(((bend, 0.0008, -80),)))["wires"] == []
    state, lines = _table(((bend, 0.0025, -80),))
    assert wires.solve(state, lines)["wires"]
    # on a table 30 grey levels light, a white page round the line
    for p in list(state["plate"].values()) + state["keys"]:
        p["img"] = np.full((480, 640, 3), 30, np.uint8)
    for l in (l for v in lines.values() for l in v):
        l["rgb"] = l["rgb"] + 100
    assert wires.solve(state, lines)["wires"] == []


def test_a_seam_holds_the_tables_height():
    """The arm's frames all 4 mm too high, and no fixed camera sees the wire: only the seams say so."""
    flat = WIRE * [1, 1, 0] + [0, 0, 0.0025]
    state, lines = _table(((flat, 0.0025, -80), (SEAM, 0.0015, -40), (SEAM * [1, -1, 1], 0.0015, -40)))
    for k in state["keys"]:
        k["T"] = k["T"] @ np.array([[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0.004], [0, 0, 0, 1.0]])
    for c in FIXED:
        lines[c + " plate"] = lines[c + " plate"][1:]
    poses = wires.solve(state, lines)["poses"]
    at = np.array([0.25, 0, 0, 1])
    assert np.median([abs(((np.linalg.inv(ARM[k]) @ np.asarray(T)) @ at)[2]) for k, T in poses.items()]) < 0.001


def test_a_seam_the_arm_laid_on_the_table_is_no_wire(monkeypatch):
    state, lines = _table(((WIRE * [1, 1, 0] + [0, 0, 0.0025], 0.0025, -80), (SEAM, 0.0015, -40)))
    for p in list(state["plate"].values()) + state["keys"]:
        p["img"] = np.full((480, 640, 3), 110, np.uint8)
    seam = (SEAM[::4], np.tile([70.0, 70, 70, -40], (100, 1)), np.full(100, 0.003))
    monkeypatch.setattr(wires.wirelay, "settle", lambda views, *a: (views, [seam]))
    W = wires.solve(state, lines)["wires"]
    assert len(W) == 1 and _off(W, WIRE * [1, 1, 0])[0].max() < 4


def test_a_straight_wire_in_the_air_for_two_cameras():
    P = WIRE * [1, 0, 1]
    off, _ = _off(wires.solve(*_table(((P, 0.0025, -80),), arm=False))["wires"], P)
    assert len(off) > 40 and np.median(off) < 1


def test_two_cameras_do_not_guess_whose_line_is_whose():
    """A cable in the air over a lying one: each line of one picture meets both of the other's somewhere."""
    lies = np.c_[0.08 + 0.34 * s, 0.03 * np.sin(4 * s), np.full(400, 0.0025)]
    hangs = np.c_[0.1 + 0.3 * s, -0.05 + 0.1 * s, 0.0025 + 0.06 * np.sin(np.pi * s)]
    W = wires.solve(*_table(((lies, 0.0025, -80), (hangs, 0.0025, -80)), arm=False))["wires"]
    measured = np.concatenate([np.array(w["cls"]) == 0 for w in W])
    assert measured.any() and _off(W, np.r_[lies, hangs])[0][measured].max() < 5


def test_a_curve_no_picture_shows_breaks_nothing():
    state, lines = _table()
    v = [wires.View("right plate", state["plate"]["right"], lines["right plate"], {}, np.eye(4), False)]
    curve = (WIRE[::12] + [0, 0.1, 0], np.tile([30.0, 30, 30, -80], (34, 1)), np.full(34, 0.005))
    assert np.isfinite(wires._judge(wires.Fit([curve], v))[0]["r"])


def test_heights_are_smooth_along_a_line():
    state, lines = _table(arm=False)
    v = [wires.View(c + " plate", p, lines[c + " plate"], {}, np.eye(4), False) for c, p in state["plate"].items()]
    Z = [P[:, 2] for P, _, _ in wires.heights(v[0], v, 0.005)]
    assert len(Z) and max(np.abs(np.diff(z, 2)).max() for z in Z) < 0.0007      # the heights looked at are 1 and 2 mm apart


def test_a_wire_only_the_arm_sees():
    state, lines = _table(((WIRE, 0.0025, -80), (SEAM, 0.0015, -40)))
    for c in FIXED:
        lines[c + " plate"] = lines[c + " plate"][1:]
    off, back = _off(wires.solve(state, lines)["wires"], WIRE)
    assert off.max() < 3 and (back < 3).mean() > 0.9


def test_no_wire_beyond_the_table():
    state, lines = _table()
    state["V"] = np.stack(np.meshgrid(np.linspace(0, 0.25, 30), np.linspace(-0.3, 0.3, 30), [0.0]), -1).reshape(-1, 3)
    x = [p[0] for w in wires.solve(state, lines)["wires"] for p in w["P"]]
    assert 0.24 < max(x) < 0.265


def test_ends_of_two_widths_or_colours_are_two_wires():
    def part(a, b, w, grey):
        return np.c_[np.linspace(a, b, 40), np.zeros(40), np.full(40, 0.002)], np.full((40, 4), grey), np.full(40, w)
    assert len(wires.join([part(0.1, 0.2, 0.004, 30.0), part(0.21, 0.3, 0.005, 40.0)])) == 1
    assert len(wires.join([part(0.1, 0.2, 0.004, 30.0), part(0.21, 0.3, 0.0075, 30.0)])) == 2
    assert len(wires.join([part(0.1, 0.2, 0.004, 30.0), part(0.21, 0.3, 0.004, 90.0)])) == 2


def test_two_pieces_whose_ends_meet_only_after_the_fit_are_one_wire(monkeypatch):
    flat = np.c_[0.12 + 0.26 * s, 0.05 * np.sin(5 * s), np.full(400, 0.0025)]
    look = np.tile([30.0, 30, 30, -80], (200, 1))
    halves = [(P + [0, y, 0], look, np.full(200, 0.005)) for P, y in ((flat[:200], 0.0035), (flat[200:], -0.0035))]
    monkeypatch.setattr(wires, "heights", lambda *a: halves)
    assert len(wires.join(halves)) == 2
    assert len(wires.solve(*_table(((flat, 0.0025, -80),)))["wires"]) == 1


def test_no_wire_turns_back_on_itself(monkeypatch):
    """A curve whose last 4 cm run back beside it, as two pieces laid one after the other make it."""
    flat = np.c_[0.12 + 0.26 * s, 0.05 * np.sin(5 * s), np.full(400, 0.0025)]
    P = np.r_[flat[::4], flat[:340:-4] + [0, 0.005, 0]]
    monkeypatch.setattr(wires, "heights", lambda *a: [(P, np.tile([30.0, 30, 30, -80], (len(P), 1)), np.full(len(P), 0.005))])
    W = wires.solve(*_table(((flat, 0.0025, -80),)))["wires"]
    assert len(W) and (_off(W, flat)[1] < 3).mean() > 0.9
    for w in W:
        way = np.array(w["P"][4:]) - w["P"][:-4]                            # over 12 mm
        assert (way[:-4] * way[4:]).sum(1).min() > 0


def test_what_is_no_wire_and_why():
    def line(l, z, n=None):
        n = n or int(l / wires.STEP) + 1
        return np.c_[np.linspace(0.2, 0.2 + l, n), np.zeros(n), np.full(n, z)]

    def why(P, r=0.0025, page=0.0, share=1.0, W=(), seam=()):
        return wires._no_wire(dict(P=P, r=r, page=np.full(len(P), page), share=share), W, seam)
    lying = line(0.2, 0.0025)
    assert why(lying) is why(line(0.2, 0.0016), r=0.0016) is None and why(line(0.2, 0.0014), r=0.0014) == "thin"
    assert why(line(0.2, 0.0025, 40)) == "stretched"                        # 5 mm from sample to sample, found 3 mm apart
    assert why(line(0.2, 0.012)) is None and why(line(0.2, 0.013)) == "afloat"
    bow = line(0.1, 0.03) - np.outer(np.abs(np.linspace(-1, 1, 34)), [0, 0, 0.025])         # its ends on the table
    assert why(bow) is None and why(line(0.07, 0.0025)) == "short"
    assert why(lying, page=1.0) == "print" and why(bow, page=1.0) is None
    assert why(lying, share=0.3) == why(bow, page=1.0, share=0.5) == "seldom" and why(lying, share=0.5) is None
    assert why(line(0.3, 0.0025), seam=[(line(0.4, 0.0),)]) == "seam"
    lies, up = SHADOW[::3] + [0, 0, 0.0025], [dict(P=WIRE, r=0.0025)]
    assert why(lies, W=up) == "shadow" and why(lies * [1, -1, 1], W=up) is None


def test_what_a_picture_keeps_of_its_lines():
    def kept(P, mask=None):
        state, lines = _table(((P, 0.0025, -80),), ("right",), False)
        l = lines["right plate"][0]
        m = np.zeros((480, 640), bool)
        if mask:
            x, y = np.round(l["xy"][:int(mask * len(l["xy"]))]).astype(int).T
            m[y, x] = True
        v = wires.View("right plate", state["plate"]["right"], [l], {"a": {"mask": m}}, np.eye(4), False)
        return len(v.xy) / len(l["xy"]), (v.wd / l["w"].mean()).mean() if len(v.xy) else 0
    n, wd = kept(WIRE)
    assert n == 1 and 0.8 < wd < 0.99                                   # the picture's own blur taken off
    assert 0.6 < kept(WIRE, 0.3)[0] < 0.71                              # beside an object: its own edge
    assert kept(WIRE, 0.75)[0] == 0                                     # mostly beside it: all of the line
    assert kept(WIRE * [0.3, 1, 1] + [-1, 0.3, 0])[0] == 0             # too far from the robot


def test_which_line_answers_for_a_place():
    state, lines = _table()
    v = wires.View("right plate", state["plate"]["right"], lines["right plate"], {}, np.eye(4), False)
    P, look = WIRE[20:-20:9], np.tile([30.0, 30, 30, -80], (40, 1))
    D, ray = wires._direction(P), wires._unit(v.C - P)
    d = lambda D=D, look=look: np.median(v.ask(P, D, look)[1])
    assert d() < 0.0004                                                 # across the line, not to its next point
    assert d(np.cross(D, ray)) == 1                                     # one that runs another way
    assert d(wires._unit(ray + 0.1 * np.cross(D, ray))) < 0.0004        # seen from its end a wire has no way
    assert d(look=look + [90, 90, 90, 0]) == d(look=look * [1, 1, 1, -1]) == 1


def test_without_the_arms_pictures():
    W = wires.solve(*_table(arm=False))["wires"]
    assert np.median(_off(W, WIRE)[0]) < 1.0


def test_with_one_fixed_camera():
    W = wires.solve(*_table(fixed=("right",)))["wires"]
    assert np.median(_off(W, WIRE)[0]) < 2.0


def test_a_single_picture_and_no_lines_give_no_wire():
    state, lines = _table(fixed=("right",), arm=False)
    assert wires.solve(state, lines) == {"wires": [], "poses": {}}
    assert wires.solve(_table()[0], {})["wires"] == []


def test_a_pattern_ends_at_once_without_wires(monkeypatch):
    cloth = [(np.c_[0.05 + 0.4 * s, y + 0.01 * np.sin(9 * s), 0 * s], 0.0025, -80) for y in np.arange(-0.3, 0.3, 0.015)]
    said = []
    assert wires.solve(*_table(cloth, arm=False), lambda *a: said.append(a[0]))["wires"] == []
    assert said == ["too many curves: a pattern, no wires"]
    monkeypatch.setattr(wires, "POINTS", 1000)
    wires.solve(*_table(cloth, arm=False), lambda *a: said.append(a[0]))
    assert said[1:] == ["too many lines: a pattern, no wires"]


def test_the_arms_frames_are_put_right():
    state, lines = _table()
    found, at = wires.solve(state, lines)["poses"], np.array([0.25, 0, 0, 1])
    off = lambda T, k: np.linalg.norm(((np.asarray(T) - ARM[k["name"]]) @ at)[:3]) * 1000
    assert len(found) > 5
    before = [off(k["T"], k) for k in state["keys"]]
    after = [off(found[k["name"]], k) for k in state["keys"] if k["name"] in found]
    assert np.median(after) < 0.6 * np.median(before)


def test_the_same_lines_give_the_same_wires():
    assert wires.solve(*_table()) == wires.solve(*_table())


def test_a_tube_is_closed_and_round():
    V, F = wires.tube(WIRE[::10], 0.0025)
    e = np.sort(np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]), 1)
    assert (np.unique(e, axis=0, return_counts=True)[1] == 2).all()
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    volume = np.einsum("ij,ij->", a, np.cross(b, c)) / 6
    length = np.linalg.norm(np.diff(WIRE[::10], axis=0), axis=1).sum()
    assert volume == pytest.approx(length * np.pi * 0.0025 ** 2, rel=0.1)       # and its faces look outwards


HANG = np.c_[0.12 + 0.2 * s, 0.05 + 0.03 * np.sin(3 * s), 0.1 + 0.12 * np.sin(np.pi * s)]


def _hanging(things, fixed=("left", "right"), seen=("right",)):
    """The same table without the arm, with the fixed cameras' depth: `things` hang, and only the cameras `seen` show them."""
    state, lines = _table(things, fixed, False)
    state.update(V=np.array([[-0.2, -0.4, 0.0], [0.7, 0.4, 0.0]]), median={})
    v, u = np.mgrid[:480, :640]
    for c in fixed:
        T, ray = FIXED[c], np.stack([(u - 320) / 600, (v - 240) / 600, np.ones(u.shape)], -1)
        down = ray @ T[:3, 2]
        z = np.where(down < -1e-3, T[:3, 3] @ T[:3, 2] / np.minimum(down, -1e-3), 0)        # the table itself
        if c not in seen:                                                   # the robot is in front of everything
            lines[c + " plate"], z = [], 0 * z
        for P, r, _ in things if c in seen else ():
            X = P @ T[:3, :3].T + T[:3, 3]
            for (a, b), d in zip(X[:, :2] / X[:, 2:] * 600 + [320, 240], X[:, 2]):
                n = r * 600 / d
                z[(u - a) ** 2 + (v - b) ** 2 < n ** 2] = d - r
        state["median"][c] = K, T, z
    return state, lines


def test_a_wire_in_the_air_for_one_camera_stands_where_its_depth_says():
    state, lines = _hanging(((HANG, 0.003, -80),))
    W = wires.solve(state, lines)["wires"]
    off, back = _off(W, HANG)
    assert np.percentile(off, 95) < 2.5 and (back < 4).mean() > 0.9 and abs(W[0]["r"] - 0.003) < 0.0007
    assert not wires.solve(dict(state, median={}), lines)["wires"]


def test_a_camera_without_depth_is_not_given_the_others():
    state, lines = _hanging(((HANG, 0.003, -80),), seen=("left", "right"))
    del state["median"]["left"]
    W = wires.solve(state, lines)["wires"]
    assert len(W) == 1 and np.percentile(_off(W, HANG)[0], 95) < 4 and "right plate" in W[0]["views"]


def test_a_wire_that_stands_on_the_table_is_there_once():
    P = np.c_[0.12 + 0.26 * s, 0.05 * np.sin(5 * s), 0.003 + 0.08 * np.sin(np.pi * s) ** 2]
    state, lines = _hanging(((P, 0.003, -80),), seen=("left", "right"))
    W = [np.array(w["P"]) for w in wires.solve(state, lines)["wires"]]
    twice = [np.linalg.norm(a[:, None] - b[None], axis=2).min(1) < 0.005 for a in W for b in W if a is not b]
    assert len(W) > 1 and max(np.count_nonzero(x) for x in twice) < 4 and (_off([dict(P=a) for a in W], P)[1] < 5).mean() > 0.85


def test_when_the_hanging_wires_fail_the_others_stay_and_the_build_is_told(monkeypatch):
    state, lines = _hanging(((WIRE, 0.0025, -80),), seen=("left", "right"))
    lying = wires._solve(state, lines)["wires"]
    monkeypatch.setattr(wires, "hanging", lambda *a: 1 / 0)
    found, told = wires.solve(state, lines), []
    assert lying and wirestep.checked(found, state["V"], {}, told.append)[0] == lying
    assert len(told) == 1 and "ZeroDivisionError" in told[0]


def test_what_hangs_and_is_thick_or_another_camera_looks_through_is_no_wire():
    assert not wires.solve(*_hanging(((HANG, 0.008, -80),)))["wires"] and not wires.solve(*_hanging(()))["wires"]
    state, lines = _hanging(((HANG, 0.003, -80),))
    state["median"]["left"] = _hanging((), seen=("left",))[0]["median"]["left"]     # the bare table
    assert not wires.solve(state, lines)["wires"]


def test_the_slanted_edge_of_a_thing_in_the_air_is_no_wire():
    T, a = FIXED["right"], np.linspace(0, 1, 400)
    q = np.c_[-0.15 + 0.3 * a, -0.0625 + 0.25 * a, 0 * a + 1] * 0.9               # level for its camera, slanted in the picture
    edge = (q - T[:3, 3]) @ T[:3, :3]
    state, lines = _hanging(((edge, 0.003, -80),))
    assert _off(wires.solve(state, lines)["wires"], edge)[0].max() < 4          # alone it is one
    v, u = np.mgrid[:480, :640]
    down = ((v - 240) / 600 + 0.0625 - 0.25 * ((u - 320) / 600 + 0.15) / 0.3) * 600
    z = state["median"]["right"][2]
    z[(down > 2) & (down < 60) & (abs(u - 320) < 100)] = 0.905                  # what it is the edge of
    assert not wires.solve(state, lines)["wires"]


def test_a_strand_beside_it_is_no_edge():
    T, a = FIXED["right"], np.linspace(-0.12, 0.12, 400)
    one, two = ((np.c_[a, 0 * a + y, 0 * a + 0.9] - T[:3, 3]) @ T[:3, :3] for y in (0.0, 0.0075))
    d = wires.Depth(*_hanging(((one, 0.003, -80), (two, 0.003, -80)))[0]["median"]["right"])
    d.narrow()
    assert d.free(one, 0.003).mean() > 0.9 and d.free(two, 0.003).mean() > 0.9


def test_two_strands_that_cross_in_the_picture_keep_their_distances():
    C = -FIXED["right"][:3, :3].T @ FIXED["right"][:3, 3]
    far = C + 1.05 * (HANG - C) + np.c_[0 * s, 0 * s, 0.12 * (s - 0.5)]      # 45 mm behind it where they cross
    W = wires.solve(*_hanging(((HANG, 0.003, -80), (far, 0.003, -80))))["wires"]
    both = [np.minimum(_off([w], HANG)[0], 99) for w in W], [np.minimum(_off([w], far)[0], 99) for w in W]
    assert W and all(min(np.percentile(a, 95), np.percentile(b, 95)) < 4 for a, b in zip(*both))
    assert all((_off(W, P)[1] < 4).mean() > 0.9 for P in (HANG, far))       # followed all along, not at one distance


def test_ends_that_could_go_on_in_two_ways_are_not_joined():
    x = np.linspace(0, 0.06, 30)
    a, b, c = (np.c_[x + o, 0 * x + y, 0 * x + 0.1] for o, y in ((0, 0), (0.07, 0.004), (0.07, -0.004)))
    say = lambda P: (P, np.zeros((len(P), 3)), np.full(len(P), 0.005))
    assert len(wires.join([say(a), say(b)], wide=0.01)) == 1 and len(wires.join([say(a), say(b), say(c)], wide=0.01)) == 3


def test_the_short_middle_of_a_hanging_wire_joins_its_ends():
    part = lambda a, b, grey: (np.c_[np.linspace(a, b, 40), np.zeros((40, 1)), np.full((40, 1), 0.1)], np.full((40, 3), grey), np.full(40, 0.005))
    ends = [part(0, 0.06, 0.0), part(0.085, 0.14, 60.0)]                    # too unlike each other: the light changes along it
    assert len(wires.join(ends, k=3, wide=0.01)) == 2
    assert len(wires.join(ends + [part(0.05, 0.078, 30.0)], k=3, wide=0.01)) == 1       # 11 mm of it are not beside the first


def test_two_ends_are_one_wire_where_a_picture_shows_it_and_the_other_does_not_deny_it():
    state, lines = _hanging(((HANG, 0.003, -80),), seen=("left", "right"))
    for c, T in FIXED.items():                                              # no depth in the middle, 60 mm of it
        X = HANG[150:250] @ T[:3, :3].T + T[:3, 3]
        for u, v in np.round(X[:, :2] / X[:, 2:] * 600 + [320, 240]).astype(int):
            state["median"][c][2][v - 9:v + 10, u - 9:u + 10] = 0
    W = wires.solve(state, lines)["wires"]
    assert len(W) == 1 and np.percentile(_off(W, HANG)[0], 95) < 5 and 5 < W[0]["cls"].count(2) < 15  # its top runs along the ray
    cut = {}
    for n, (l,) in lines.items():
        x = HANG[225] @ FIXED[n.split()[0]][:3, :3].T + FIXED[n.split()[0]][:3, 3]
        away = np.linalg.norm(l["xy"] - (x[:2] / x[2] * 600 + [320, 240]), axis=1)
        far, m = away > 2.05 * np.median(l["w"]), away.argmin()
        cut[n] = [{k: y[far & side] for k, y in l.items()} for side in (np.arange(len(far)) < m, np.arange(len(far)) > m)]
    assert len(wires.solve(state, cut)["wires"]) == 1                       # both lines break off for over 4 times their width
    l, (a, b) = lines["right plate"][0], X[[20, -20], 0] / X[[20, -20], 2] * 600 + 320
    gap = (l["xy"][:, 0] > min(a, b)) & (l["xy"][:, 0] < max(a, b))         # the right camera looks there and has no line
    lines["right plate"] = [{k: x[part] for k, x in l.items()} for part in np.split(np.flatnonzero(~gap), [np.argmax(gap)])]
    assert len(wires.solve(state, lines)["wires"]) == 2


def test_a_line_goes_to_the_middle_of_its_hue():
    img = np.full((480, 640, 3), 120, np.uint8)
    img[196:204] = 30, 40, 120                                               # a strand 8 px high, its upper half lit
    img[196:200] = 90, 115, 230
    x = np.arange(100, 400, 2.0)
    line = dict(xy=np.c_[x, 0 * x + 197.5], w=0 * x + 3, c=0 * x - 40, rgb=np.full((len(x), 3), 80.0))
    p = dict(K=K, T=FIXED["right"], valid=np.ones((480, 640), bool), img=img)
    v = wires.View("right plate", p, [line], {}, np.eye(4), False, True)
    assert v.mid.all() and abs(np.median(v.xy[:, 1]) - 199.5) < 0.6 and abs(np.median(v.wd) - 8) < 1
