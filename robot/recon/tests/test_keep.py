"""What a re-scan keeps of the scan before it (keep.py), on the live scan's made-up table: two cameras, noisy depth, no picture is recorded."""
import json
from types import SimpleNamespace as NS

import numpy as np
import pytest
import torch

from teleop_recon import build, export, keep, naming, scan_file
from teleop_recon.live.view import Place
from test_live_state import BOX, CAN, CARD, EYES, H, K, W, World, housed, shift

PLANE = np.array([0, 0, 1.0]), 0.0


@pytest.fixture(autouse=True)
def height(monkeypatch):
    import synth
    monkeypatch.setitem(globals(), "PLANE", (np.array([0, 0, 1.0]), -synth.TABLE_Z))


def pictures(w):
    """The fixed cameras' pictures of what stands there, as Build.cameras_now() gives them."""
    out = {}
    for c, T in EYES.items():
        d = w.clean(c) + w.off
        d = np.where(d > 0.1, d + w.rng.normal(0, 0.0003, d.shape), 0).astype(np.float32)
        out[c] = dict(K=K, T=T, depth=d, spread=np.full_like(d, 0.001), rgb=w.paint(c, 90), valid=np.ones((H, W), bool), K_rgb=K, T_rgb=T, robot=w.robot[c])
    return out


def written(w, path, meta=None, without=(), wide={}):
    """The scan of what stands there, as a file, and its parts; without some of it, others wider or narrower across the table than they are."""
    rng = np.random.default_rng(3)
    parts = []
    for p in (p for p in w.truth.parts if p.name not in without):
        V = p.V @ p.T[:3, :3].T + p.T[:3, 3]
        mid = (V.min(0) + V.max(0)) / 2
        V = np.where([True, True, False], mid + (V - mid) * wide.get(p.name, 1.0), V)
        parts.append(dict(name=p.name, label=f"{p.name} (fitted)", V=V, N=p.N @ p.T[:3, :3].T, UV=np.zeros((len(V), 2)), F=p.F, cls=np.zeros(len(V), np.uint8),
                          tex=rng.integers(0, 255, (8, 8, 3)).astype(np.uint8), cls_tex=np.zeros((8, 8), np.uint8), texel_completed_share=0.0,
                          meta={**dict(kind=p.kind, stands_on="support"), **(meta or {}).get(p.name, {})}))
    export.write(str(path), parts, [], dict(robot="jetrover"), "scan-one", 1797363095123, "test", log=lambda *a: None)
    return scan_file.load(str(path))


class Table:
    def __init__(self, folder, meta=None, bodies=False, **how):
        self.w, self.dir = World(), folder
        n = len(self.w.truth.parts)
        if bodies:
            housed(self.w.truth, EYES)
        self.scan = written(self.w, folder / "full.tscan", meta, **how)
        self.w.truth.parts = self.w.truth.parts[:n]             # what the cameras see is without their own bodies
        self.path, self.said = str(folder / "kept" / "x-things-v1.npz"), []
        keep.save(self.path, folder / "full.tscan", {c: {k: v for k, v in d.items() if k != "robot"} for c, d in pictures(self.w).items()})

    def take(self, place=None, now=None):
        def true(i, views, scene, start=None):
            p = self.w.truth.parts[i]
            return None if p.name in self.w.truth.away else Place(p.T @ np.linalg.inv(self.was[i]), 1.0, 0.5)
        self.was = getattr(self, "was", [np.eye(4)] * 4)
        return keep.take(self.path, now or pictures(self.w), PLANE, log=lambda *a: None, warn=lambda *a: self.said.append(a), place=place or true)


@pytest.fixture
def t(tmp_path):
    return Table(tmp_path)


def states(k):
    return {x.part["name"]: x.part["meta"]["kept"]["state"] for x in k.things}


def raw(p):
    return [bytes(x) for x in (p.positions, p.normals, p.uvs, p.indices, p.classes, p.texture_png, p.class_texture_png)] + [p.label, p.tag]


def test_what_did_not_change_is_the_same_bytes_in_the_next_file(t, tmp_path):
    k = t.take()
    assert states(k) == {BOX: "there", CARD: "there", CAN: "there"} and not k.dropped and not t.said
    export.write(str(tmp_path / "re.tscan"), k.parts, [], dict(robot="jetrover"), "scan-two", 1797363095124, "test", log=lambda *a: None)
    old, new = ({p.name: p for p in s.parts} for s in (t.scan, scan_file.load(str(tmp_path / "re.tscan"))))
    for n in (BOX, CARD, CAN):
        assert raw(old[n]) == raw(new[n])


def test_moved_keeps_its_shape_and_gone_goes(t):
    t.w.put(BOX, shift(0.06, 0.03))
    t.w.take(CAN)
    k = t.take()
    assert states(k) == {BOX: "moved", CARD: "there"} and list(k.dropped) == [CAN] and "nowhere found" in k.dropped[CAN]
    b = next(x for x in k.things if x.part["name"] == BOX)
    p = t.scan.parts[1]
    assert np.allclose(b.part["V"], np.reshape(p.positions, (-1, 3)) + [0.06, 0.03, 0], atol=1e-6) and b.part["png"][0] == p.texture_png
    assert b.part["meta"]["kept"]["moved_mm"] == pytest.approx(67.1, abs=0.1) and b.part["meta"]["kept"]["scan"] == "scan-one"


def test_a_camera_never_sees_its_own_body(tmp_path):
    t = Table(tmp_path, bodies=True)
    t.w.take(BOX)
    k = t.take()
    assert BOX in k.dropped and states(k) == {CARD: "there", CAN: "there"}


def test_beside_the_arm_a_camera_sees_what_lies_well_behind_it():
    """The arm's outline is grown, as its place isn't exact; a reading far behind it there is of what stands behind, and only the outline itself hides."""
    rob, med = torch.full((1, 60, 80), float("inf")), np.full((60, 80), 0.9, np.float32)
    rob[:, :, 30:40], med[:, 28:42], med[:20, 42:44] = 0.4, 0.41, 0
    view = NS(K=np.array([[100.0, 0, 40], [0, 100, 30], [0, 0, 1]]), T=np.eye(4), w=80, h=60)
    plate = dict(img=None, valid=None, K=None, T=None)
    b = NS(median_depth={"left": (view, med)}, median_spread={"left": None}, plate={"left": plate}, rr=NS(depth=lambda *a: rob),
           frames=[NS(fixed=True, cam=NS(id="left"), depth_t=[0.0], qd=np.zeros((1, 6)))])
    robot = build.Build.cameras_now(b, True)["left"]["robot"]
    assert robot[:, 28:42].all() and robot[:20, 42:44].all()              # the arm, its edge, and what has no reading beside it
    assert not robot[20:, 42:].any() and not robot[:, :28].any()
    med[:, 34] = 0.9
    assert build.Build.cameras_now(b, True)["left"]["robot"][:, 34].all()    # no camera sees through the arm


def test_a_place_that_does_not_hold_is_not_believed(t):
    t.w.put(BOX, shift(0.06, 0.03))
    k = t.take(lambda i, v, s, start=None: Place(shift(0.06, -0.03), 1.0, 0.5))
    assert BOX in k.dropped and "hold" in k.dropped[BOX]


def turned(about, deg):
    a, T = np.deg2rad(deg), np.eye(4)
    T[:2, :2] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]
    T[:2, 3] = about - T[:2, :2] @ about
    return T


def test_of_ends_that_look_alike_the_one_the_depth_shows_is_kept(t):
    p = t.w.truth.parts[1]
    mid = ((p.V.min(0) + p.V.max(0)) / 2)[:2]
    right = shift(0.06, 0.03) @ turned(mid, 77)
    wrong = shift(0.06, 0.03) @ turned(mid, 70)
    t.w.put(BOX, right)
    k = t.take(lambda i, v, s, start=None: Place(wrong, 1.0, 0.5, others=(right,)))
    b = next(x for x in k.things if x.part["name"] == BOX)
    assert np.allclose(b.T, right)
    k = t.take(lambda i, v, s, start=None: Place(right, 1.0, 0.5, others=(right @ turned(mid, 180), wrong)))      # as good: the order decides
    assert np.allclose(next(x for x in k.things if x.part["name"] == BOX).T, right)


def test_a_flat_thing_that_was_turned_is_not_kept_as_it_was(t):
    a = np.deg2rad(40)
    c = np.array([0.45, 0.08])
    T = np.eye(4)
    T[:2, :2] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]
    T[:2, 3] = c - T[:2, :2] @ c
    t.w.put(CARD, T)                                        # 6 mm high, and the finder finds nothing
    assert CARD in t.take(lambda *x, **y: None).dropped


def test_a_camera_that_was_bumped_keeps_nothing(t):
    t.w.off = 0.008
    assert t.take() is None and "stood" in t.said[0][1]


def test_other_cameras_keep_nothing(t):
    assert t.take(now={"left": pictures(t.w)["left"]}) is None and t.said


def test_behind_the_robot_it_stays_unless_what_it_stands_on_left(tmp_path):
    t = Table(tmp_path, {CARD: dict(stands_on=BOX)})
    for c in EYES:
        t.w.robot[c] = t.w.over(CARD)(c, None)
    assert states(t.take())[CARD] == "unseen"
    t.w.put(BOX, shift(-0.08, 0.0))
    k = t.take()
    assert CARD in k.dropped and BOX in k.dropped[CARD]


def test_a_shape_moved_twice_comes_from_where_it_was_built(t, tmp_path):
    first = np.reshape(t.scan.parts[1].positions, (-1, 3)).astype(np.float32)
    t.w.put(BOX, shift(0.06, 0.03))
    k = t.take()
    written(t.w, tmp_path / "re.tscan", {})
    keep.save(t.path, tmp_path / "re.tscan", {c: {q: v for q, v in d.items() if q != "robot"} for c, d in pictures(t.w).items()}, k)
    t.was = [p.T.copy() for p in t.w.truth.parts]
    same = t.take()
    assert states(same)[BOX] == "there"
    assert np.array_equal(next(x for x in same.things if x.part["name"] == BOX).V, first)
    t.w.put(BOX, shift(0.0, 0.07))
    b = next(x for x in t.take().things if x.part["name"] == BOX)
    assert np.array_equal(b.V, first) and np.allclose(b.T, shift(0.0, 0.07), atol=1e-6)


def test_the_next_comparison_keeps_what_the_robot_hid(t, tmp_path):
    t.w.robot["left"] = t.w.over(CAN)("left", None)
    now = pictures(t.w)
    k = t.take(now=now)
    now["left"]["depth"] = np.where(t.w.robot["left"], 0, now["left"]["depth"])
    keep.save(t.path, tmp_path / "full.tscan", {c: {q: v for q, v in d.items() if q != "robot"} for c, d in now.items()}, k)
    with np.load(t.path) as z:
        assert (z["left depth"][t.w.robot["left"]] > 0).mean() > 0.9


def test_a_new_thing_on_a_kept_one_is_found_over_its_top(t):
    k = t.take()
    box = next(x for x in k.things if x.part["name"] == BOX)
    n, d = PLANE
    g = np.stack(np.meshgrid(np.arange(0.28, 0.32, 0.002), np.arange(0.06, 0.10, 0.002)), -1).reshape(-1, 2)
    P = np.concatenate([np.c_[g, np.full(len(g), box.seed.top_m - d + h)] for h in (0.01, 0.02, 0.03, 0.04)])
    got = keep.on_top(k, P, 0.5, lambda X: np.zeros(len(X), bool))
    assert len(got) == 1 and got[0].on is box.seed and got[0].height == pytest.approx(0.04, abs=0.003)
    assert not k.near(P[P[:, 2] > P[:, 2].min() + 0.005]).any() and k.near(box.seed.P).all()


def measured(w, name, over=0.004):
    """What the cameras measure of a thing now, as points."""
    out = []
    for c, d in pictures(w).items():
        v = keep.View(c, 0.0, K, EYES[c], d["depth"], None, d["depth"], d["spread"])
        P, _ = v.points(w.truth.render(EYES[c], K, W, H)[1] == w.truth.index(name))
        out.append(P[P @ PLANE[0] + PLANE[1] > over])
    return np.concatenate(out)


def test_what_a_camera_measured_before_is_nothing_new(tmp_path):
    t = Table(tmp_path, without=[CAN])                       # the scan before missed it, or drew it wrong: it isn't new
    k = t.take()
    P = measured(t.w, CAN)
    assert not k.near(P).any() and k.known(P).mean() > 0.98
    t.w.put(CAN, shift(-0.05, -0.06))
    assert t.take().known(measured(t.w, CAN)).mean() < 0.1


def test_the_place_of_a_thing_that_changed_is_looked_at_again(t):
    t.w.put(BOX, shift(0.05, 0.0))                          # its top is measured where it was over half of its old place
    k = t.take(lambda *a, **b: None)
    assert BOX in k.dropped and k.known(measured(t.w, BOX)).mean() < 0.1


def test_what_was_measured_of_a_thing_moves_with_it(tmp_path):
    t = Table(tmp_path, wide={BOX: 0.65})                   # its shape is 12 to 18 mm too small all round
    t.w.put(BOX, shift(0.06, 0.03))
    k = t.take()
    P = measured(t.w, BOX)
    assert states(k)[BOX] == "moved" and k.near(P).mean() > 0.97


def test_a_moved_thing_stands_on_what_is_under_it_now(tmp_path):
    t = Table(tmp_path, {BOX: dict(stands_on=CAN)})         # it stood on the can, says the scan
    t.w.put(BOX, shift(-0.06, 0.03))
    T = shift(-0.21, 0.03)
    T[2, 3] = 0.06
    t.w.put(CARD, T)
    k = t.take()
    assert states(k) == {BOX: "moved", CARD: "moved", CAN: "there"}
    assert {x.part["name"]: x.part["meta"]["stands_on"] for x in k.things} == {BOX: "support", CARD: BOX, CAN: "support"}


def test_new_things_leave_the_kept_ones_their_names():
    red = dict(V=np.random.default_rng(0).uniform(0, 0.05, (30, 3)), tex=np.full((4, 4, 3), (200, 20, 20), np.uint8), cls_tex=np.zeros((4, 4), np.uint8))
    parts = [dict(red, name=f"object_{i}", label=f"object {i} (box, fitted)", meta=dict(kind="object")) for i in (0, 1)]
    parts.append(dict(name="red_block", label="red block (box, fitted)", meta=dict(kind="object", kept={}, stands_on="support")))
    ren = naming.name_parts(parts, np.array([0, 0, 1.0]), 0.0, log=lambda *a: None)
    assert [p["name"] for p in parts] == ["red_block_2", "red_block_3", "red_block"] and list(ren) == ["object_0", "object_1"]


def test_the_spread_is_one_sigma_and_says_nothing_of_a_pixel_seldom_read():
    D = torch.as_tensor(np.random.default_rng(0).normal(1.0, 0.004, (200, 2, 2)), dtype=torch.float32)
    D[50:, 0, 1] = float("nan")
    s = keep.spread(D, torch.isfinite(D))
    assert np.isnan(s[0, 1]) and s[1, 1] == pytest.approx(0.004, rel=0.2)
