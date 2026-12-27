"""Things on the table outside the workspace box (outside.py): a tape roll and a box of known size on the synthetic bench
of test_surroundings, each a part of its own at its size and place; what no shape explains stays surroundings."""
import io

import numpy as np
import pytest
from scipy.spatial import ConvexHull

import test_surroundings as ts
from synth import box, cylinder, TABLE_Z
from teleop_recon import export, naming, outside, raster, scan_file, surroundings as su, warm
from test_warm import finish, sock, start      # noqa: F401 (sock is a fixture)
from test_watch_scan_pose import detector

AT = np.array([0.35, 0.47])      # 17 cm past the workspace box's edge, on the table


def _roll(up=0.0, ri=0.036, floor=0.02, at=AT):
    """An open round thing, 84 mm wide and 50 mm high, its inside 72 mm wide and filled to 20 mm, up over the table."""
    sp = ts._bench()[0]
    ab = [(np.r_[at, TABLE_Z] - sp.o) @ sp.u, (np.r_[at, TABLE_Z] - sp.o) @ sp.v]
    V, _, _, F, *_ = outside.surface("round", np.array([*ab, 0.042, 0.042, 0.05]), sp, ri, floor)
    return V + [0, 0, up], F


def _fell_back(name, text):
    raise AssertionError(f"[{name}] {text}")


def _parts(monkeypatch, thing, score=0.95, dark=0.036, at=AT, warn=_fell_back):
    """Surroundings.parts() of the bench with thing (V, F) in the pole's place; the outline is the thing's own."""
    made = thing()
    K = ts.K * np.array([[4.0], [4.0], [1.0]])
    with monkeypatch.context() as m:
        m.setattr(ts, "K", K)
        m.setattr(ts, "W", 640)
        m.setattr(ts, "H", 480)
        m.setattr(ts, "cylinder", lambda *a, **k: made)
        sp, plates, depth, scan, _ = ts._bench()
    for cid, (_, d) in depth.items():                   # it is dark within `dark` of the axis: a hole, or paint on a lid
        v, u = np.mgrid[0:480, 0:640]
        X = (np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(d)], -1) * d[..., None])
        X = (X - plates[cid]["T"][:3, 3]) @ plates[cid]["T"][:3, :3]
        plates[cid]["img"][(np.linalg.norm(X[..., :2] - at, axis=-1) < dark) & (X[..., 2] > TABLE_Z + 0.01)] = 25

    def seg(img, b, pts):
        p = next(p for p in plates.values() if np.array_equal(p["img"], img))
        return raster.render(*made, p["T"], K, 640, 480)[0][0].cpu().numpy() > 0, score
    S = su.Surroundings(sp, plates, depth, scan, floor_h=-0.75, centre=np.array([0.3, 0.0, TABLE_Z - 0.75]), R=2.5,
                        people=su.PeopleMasker(mode="off"), segmenter=seg, log=lambda *a: None, warn=warn)
    ps = S.parts()
    near = [np.linalg.norm(p["V"][:, :2] - at, axis=1) < 0.08 for p in ps if p["meta"]["kind"] == "surroundings"]
    high = [p["V"][:, 2] > TABLE_Z + 0.015 for p in ps if p["meta"]["kind"] == "surroundings"]
    return [p for p in ps if p["meta"]["kind"] == "object"], sum(int((a & b).sum()) for a, b in zip(near, high)), S.info.get("outside")


def test_a_roll_past_the_box_is_a_hollow_part_of_its_size_and_place(monkeypatch):
    obj, left, _ = _parts(monkeypatch, _roll)
    assert len(obj) == 1 and left == 0                  # one part, and not in the surroundings as well
    p = obj[0]
    assert export.check_part(p) == 1.0 and p["name"] == "object_1" and "cylinder" in p["label"]
    V = p["V"]
    assert np.abs(np.ptp(V, 0) - [0.084, 0.084, 0.050]).max() < 0.003
    assert np.linalg.norm((V[:, :2].min(0) + V[:, :2].max(0)) / 2 - AT) < 0.003 and abs(V[:, 2].min() - TABLE_Z) < 1e-6
    assert p["meta"]["hollow"] and abs(p["meta"]["fit"]["hollow"]["inner_radius_m"] - 0.036) < 0.002
    assert 0.3 < (p["cls"] == 0).mean() < 0.8           # the side towards the camera measured, the back assumed
    seen = p["tex"][p["cls_tex"] == 0]
    assert np.abs(np.median(seen, 0) - [200, 40, 40]).max() < 12


def test_a_roll_that_moved_or_went_leaves_no_ghost(monkeypatch, sock, tmp_path):  # noqa: F811
    """Three scans in a row as re-scans are built, by one warm server, and looked at by one scene watch: the roll at one
    place, moved, gone. Each scan file has the roll where it is now, and no other."""
    there = np.array([0.20, 0.50])
    states = [(lambda: _roll(), AT), (lambda: _roll(at=there), there),
              (lambda: box((0.3, 0.0, TABLE_Z), (0.02, 0.02, 0.02)), AT)]          # gone: only inside the scan's own box

    def build(argv):
        obj, _, _ = _parts(monkeypatch, states[int(argv[0])][0], at=states[int(argv[0])][1])
        naming.name_parts(obj, np.array([0, 0, 1.0]), -TABLE_Z, log=lambda *a: None)
        V, F = box((0.3, 0.0, TABLE_Z), (0.1, 0.1, 0.08))
        inside = dict(name="block", label="block", V=V, N=np.tile([0, 0, 1.0], (len(V), 1)), UV=np.zeros((len(V), 2)), F=F,
                      cls=np.zeros(len(V), np.uint8), tex=np.full((4, 4, 3), 90, np.uint8), cls_tex=np.zeros((4, 4), np.uint8),
                      texel_completed_share=0.0, meta=dict(kind="object"))
        export.write(argv[1], [inside] + obj, [], {}, f"scan-{argv[0]}", 1, "", log=lambda *a: None)
        return 0
    srv, t = start(sock, build)
    out, places = str(tmp_path / "current.tscan"), []
    det, _ = detector()
    try:
        for k in range(3):
            assert warm.build([str(k), out], sock, io.StringIO(), io.StringIO(), cold=lambda argv: 9) == 0
            sc = scan_file.load(out)
            det.set_scan(sc)
            roll = [p for p in sc.parts if sc.manifest["part_meta"][p.name].get("outside_workspace")]
            assert [m["name"] for m in det.meta if m["object"]] == ["block"] + [p.name for p in roll]
            V = [np.asarray(p.positions).reshape(-1, 3)[:, :2] for p in roll]
            places.append([(v.min(0) + v.max(0)) / 2 for v in V])
    finally:
        finish(srv, t)
    assert [len(p) for p in places] == [1, 1, 0]
    assert np.linalg.norm(places[0][0] - AT) < 0.004 and np.linalg.norm(places[1][0] - there) < 0.004


def test_a_dark_disc_on_a_closed_top_is_no_hole(monkeypatch):
    obj, _, _ = _parts(monkeypatch, lambda: _roll(ri=None))
    assert len(obj) == 1 and not obj[0]["meta"]["hollow"] and obj[0]["meta"]["fit"]["hollow"]["lid_share"] > 0.9


def test_the_outer_edge_is_not_taken_for_a_rim(monkeypatch):
    """One colour all over and no depth to show the lid: nothing says that it is open."""
    monkeypatch.setattr(outside, "LID_MAX", 1.0)
    obj, _, _ = _parts(monkeypatch, lambda: _roll(ri=None), dark=0.0)
    assert len(obj) == 1 and not obj[0]["meta"]["hollow"]


def test_no_depth_under_the_rim_is_no_hole(monkeypatch):
    """A dark disc on a closed top the depth does not settle: open only where something lower shows."""
    monkeypatch.setattr(outside, "LID_MAX", 1.0)
    obj, _, _ = _parts(monkeypatch, lambda: _roll(ri=None))
    assert len(obj) == 1 and not obj[0]["meta"]["hollow"]


def _dome(t, r=0.06):
    return np.array([[r * np.cos(a) * np.cos(t), r * np.sin(a) * np.cos(t), r * np.sin(t)] for a in np.linspace(0, 6.28, 60)])


@pytest.mark.parametrize("P", [np.vstack([_dome(t) for t in np.linspace(0, 1.57, 16)]),
                               np.vstack([_dome(0) * [1.17, 0.67, 1] + [0, 0, z] for z in (0, 0.05)])], ids=["dome", "oval"])
def test_neither_a_dome_nor_an_oval_is_a_round_or_a_box(monkeypatch, P):
    P = P + [*AT, TABLE_Z]
    h = ConvexHull(P)
    F = h.simplices.copy()
    out = (np.cross(P[F[:, 1]] - P[F[:, 0]], P[F[:, 2]] - P[F[:, 0]]) * h.equations[:, :3]).sum(1) < 0
    F[out] = F[out][:, [0, 2, 1]]
    obj, left, tried = _parts(monkeypatch, lambda: (P, F), dark=0.0)
    assert not obj and left > 20 and "neither shape explains it" in [t["why"] for t in tried]


def test_a_failure_there_leaves_the_surroundings_as_they_were(monkeypatch):
    monkeypatch.setattr(outside, "surface", lambda *a, real=outside.surface: real(*a) if len(a) == 5 and a[3] == 0.036 else 1 / 0)
    said = []
    obj, left, _ = _parts(monkeypatch, _roll, warn=lambda *a: said.append(a))
    assert not obj and left > 20 and said == [("outside", "ZeroDivisionError: division by zero; the scan goes on as before this step")]


def test_a_box_past_the_box_is_a_box(monkeypatch):
    obj, left, _ = _parts(monkeypatch, lambda: box((*AT, TABLE_Z), (0.12, 0.07, 0.06), yaw=0.4))
    assert len(obj) == 1 and left == 0 and obj[0]["meta"]["shape"] == "box" and not obj[0]["meta"]["hollow"]
    x = np.array(obj[0]["meta"]["fit"]["fit"])
    assert np.abs(np.sort(2 * x[3:5]) - [0.07, 0.12]).max() < 0.004 and abs(x[5] - 0.06) < 0.003
    assert np.linalg.norm(obj[0]["V"][:, :2].mean(0) - AT) < 0.004


@pytest.mark.parametrize("thing, score, why", [
    (_roll, 0.5, "no clear outline"),
    (lambda: _roll(up=0.06), 0.95, "does not reach the table"),
    (lambda: cylinder((*AT, TABLE_Z), 0.03, 0.03, 0.45, n=16), 0.95, "too tall"),
    (lambda: tuple(np.vstack(q) for q in zip(*[(V, F + 10 * k) for k, (V, F) in enumerate(
        box((AT[0] + a, AT[1] + b, TABLE_Z), s) for a, b, s in ((0, 0, (0.16, 0.03, 0.05)), (-0.065, 0.06, (0.03, 0.10, 0.05))))])),
     0.95, None)])
def test_what_no_rule_or_shape_explains_stays_surroundings(monkeypatch, thing, score, why):
    """A doubtful outline, a thing in the air, a pole, an L of two boxes: no part, and the depth's mesh as before."""
    obj, left, tried = _parts(monkeypatch, thing, score)
    assert not obj and (left > 20 or why == "does not reach the table")     # a small piece in the air was never drawn
    assert why is None or why in [t["why"] for t in tried]


def test_the_table_past_the_box_has_the_scan_tables_tone():
    sp, plates, depth, scan, _ = ts._bench()
    h, w = 40, 40
    scan[0].update(tex=np.full((h, w, 3), (150, 140, 130), np.uint8), cls_tex=np.zeros((h, w), np.uint8))
    S = su.Surroundings(sp, plates, depth, scan, floor_h=-0.75, centre=np.array([0.3, 0.0, TABLE_Z - 0.75]), R=2.5,
                        people=su.PeopleMasker(mode="off"), segmenter=ts._no_sam, log=lambda *a: None)
    ext = next(p for p in S.parts() if p["name"] == "support_extension")
    assert np.abs(np.median(ext["tex"][ext["cls_tex"] == 0], 0) - [150, 140, 130]).max() <= 2     # the pictures: 110, 110, 115
