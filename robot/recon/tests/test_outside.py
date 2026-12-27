"""Things on the table outside the workspace box (outside.py): a tape roll and a box of known size on the synthetic bench
of test_surroundings, each a part of its own at its size and place; what no shape explains stays surroundings."""
import numpy as np
import pytest

import test_surroundings as ts
from synth import box, cylinder, TABLE_Z
from teleop_recon import export, outside, raster, surroundings as su

AT = np.array([0.35, 0.47])      # 17 cm past the workspace box's edge, on the table


def _roll(up=0.0, ri=0.036, floor=0.02):
    """An open round thing, 84 mm wide and 50 mm high, its inside 72 mm wide and filled to 20 mm, up over the table."""
    sp = ts._bench()[0]
    ab = [(np.r_[AT, TABLE_Z] - sp.o) @ sp.u, (np.r_[AT, TABLE_Z] - sp.o) @ sp.v]
    V, _, _, F, *_ = outside.surface("round", np.array([*ab, 0.042, 0.042, 0.05]), sp, ri, floor)
    return V + [0, 0, up], F


def _parts(monkeypatch, thing, score=0.95, dark=0.036):
    """Surroundings.parts() of the bench with thing (V, F) in the pole's place; the outline is the thing's own."""
    made = thing()
    K = ts.K * np.array([[4.0], [4.0], [1.0]])
    monkeypatch.setattr(ts, "K", K)
    monkeypatch.setattr(ts, "W", 640)
    monkeypatch.setattr(ts, "H", 480)
    monkeypatch.setattr(ts, "cylinder", lambda *a, **k: made)
    sp, plates, depth, scan, _ = ts._bench()
    for cid, (_, d) in depth.items():                   # it is dark within `dark` of the axis: a hole, or paint on a lid
        v, u = np.mgrid[0:480, 0:640]
        X = (np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(d)], -1) * d[..., None])
        X = (X - plates[cid]["T"][:3, 3]) @ plates[cid]["T"][:3, :3]
        plates[cid]["img"][(np.linalg.norm(X[..., :2] - AT, axis=-1) < dark) & (X[..., 2] > TABLE_Z + 0.01)] = 25

    def seg(img, b, pts):
        p = next(p for p in plates.values() if np.array_equal(p["img"], img))
        return raster.render(*made, p["T"], K, 640, 480)[0][0].cpu().numpy() > 0, score
    S = su.Surroundings(sp, plates, depth, scan, floor_h=-0.75, centre=np.array([0.3, 0.0, TABLE_Z - 0.75]), R=2.5,
                        people=su.PeopleMasker(mode="off"), segmenter=seg, log=lambda *a: None)
    ps = S.parts()
    near = [np.linalg.norm(p["V"][:, :2] - AT, axis=1) < 0.08 for p in ps if p["meta"]["kind"] == "surroundings"]
    high = [p["V"][:, 2] > TABLE_Z + 0.015 for p in ps if p["meta"]["kind"] == "surroundings"]
    return [p for p in ps if p["meta"]["kind"] == "object"], sum(int((a & b).sum()) for a, b in zip(near, high)), S.info["outside"]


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


def test_a_dark_disc_on_a_closed_top_is_no_hole(monkeypatch):
    obj, _, _ = _parts(monkeypatch, lambda: _roll(ri=None))
    assert len(obj) == 1 and not obj[0]["meta"]["hollow"] and obj[0]["meta"]["fit"]["hollow"]["lid_share"] > 0.9


def test_the_outer_edge_is_not_taken_for_a_rim(monkeypatch):
    """One colour all over and no depth to show the lid: nothing says that it is open."""
    monkeypatch.setattr(outside, "LID_MAX", 1.0)
    obj, _, _ = _parts(monkeypatch, lambda: _roll(ri=None), dark=0.0)
    assert len(obj) == 1 and not obj[0]["meta"]["hollow"]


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
