"""The build's step between the two fixed cameras (Build.pair): what it records, and that a scan's record gives back the
poses the scan was built with."""
import json
from types import SimpleNamespace as NS

import numpy as np
import pytest

from teleop_recon import build as bd, pair
from teleop_recon.calib_io import CamCal, Intr, used_dict
from teleop_recon.geom import inv


def T(rot, mm):
    return pair._move(np.r_[rot, mm].astype(float), np.zeros(3))


def cams():
    I = Intr(K=[700, 700, 640, 360], dist=None, w=1280, h=720)
    return {c: CamCal(id=c, kind="femto", color=I, depth=I, T_color_depth=T((6, 0, 0), (30, 0, 0)), T_base_color=X,
                      T_base_depth_=D, checks={"arm_outline_px": {"value": v}})
            for c, X, D, v in (("left", T((10, 100, 0), (-140, 200, 300)), T((16, 100, 0), (-140, 230, 300)), 3.3),
                               ("right", T((0, -100, 20), (550, -400, 300)), None, 2.8))}


FOUND = dict(accept=True, status="corrected", why="3.93 deg", T_correction=T((3, -2, 1.5), (12, -9, 15)),
             pivot=[0.3, 0.0, -0.15], rotation_deg=3.9, shift_mm=21.2, points=np.zeros((3, 3)))


@pytest.fixture
def build(tmp_path, monkeypatch):
    """A Build with two cameras and no pictures; the measurement and the depth's tilt are given."""
    calib = tmp_path / "calib.json"
    calib.write_text(json.dumps(dict(format="x", cameras={c: dict(streams=dict(
        color=dict(pose=dict(frame="base", T_base_cam=0)), depth={})) for c in cams()})))
    monkeypatch.setattr(bd.rg, "refine", lambda *a: (T((0.6, 0.3, 0), (0, 0, 4)), dict(steps=["support plane"])))
    monkeypatch.setattr(bd.rg, "decide", lambda *a, **k: (True, "0.67 deg"))
    monkeypatch.setattr(bd.rg, "residual", lambda *a: (0.004, 0.9))

    def make(found=FOUND, **kw):
        b = bd.Build([], str(calib), None, log=lambda *a: None, **kw)
        b.rig = NS(cameras=cams(), meta={})
        b.frames = [NS(cam=c, fixed=True, depth_t=[0], color_t=[0]) for c in b.rig.cameras.values()]
        b.plate = {c: dict(T=k.T_color_base()) for c, k in b.rig.cameras.items()}
        b.static_cloud = lambda cid: (np.zeros((2000, 3)), None)
        b.asked = []
        b.measure_pair = lambda fixed: b.asked.append(fixed) or dict(found)
        return b
    return make


def poses(b):
    return {(c, k): M for c, cam in b.rig.cameras.items() for k, M in (("colour", cam.T_base_color), ("depth", inv(cam.T_depth_base())))}


def same(a, b, tol=1e-12):
    return all(np.abs(a[k] - b[k]).max() < tol for k in a)


def test_the_scans_record_gives_back_the_poses_used(build):
    b = build()
    old = poses(b)
    b.pair()
    half = poses(b)
    b.register()
    reg = json.loads(json.dumps(b.registration, default=bd._json_default))
    assert set(reg) == {"pair", "left", "right"} and "points" not in reg["pair"]
    again = build()
    again.apply_registration(dict(sorted(reg.items())))         # whatever the order in the file
    assert same(poses(again), poses(b))
    assert same({c: b.plate[c]["T"] for c in b.plate}, {c: k.T_color_base() for c, k in b.rig.cameras.items()})
    # the correction is the two halves together, depth with colour; then only the depths move, and by equal parts
    C = FOUND["T_correction"]
    for k in ("colour", "depth"):
        assert np.abs(inv(half["left", k]) @ half["right", k] - inv(old["left", k]) @ C @ old["right", k]).max() < 1e-7
        assert not np.allclose(half["left", k], old["left", k]) and not np.allclose(half["right", k], old["right", k])
    new = poses(b)
    assert same({c: new[c, "colour"] for c in cams()}, {c: half[c, "colour"] for c in cams()})
    turn = [pair._angle(new[c, "depth"] @ inv(half[c, "depth"])) for c in cams()]
    assert turn == pytest.approx([0.335, 0.335], abs=0.01)
    used = used_dict(b.calib_path, b.rig)["cameras"]
    assert same(new, {(c, k): np.array(used[c]["streams"][s]["pose"]["T_base_cam"]) for c in used
                      for k, s in (("colour", "color"), ("depth", "depth"))})


@pytest.mark.parametrize("status", ("refused", "agree"))
def test_a_pair_not_corrected_is_as_before_the_step(build, status):
    b, before = build(dict(FOUND, accept=False, status=status, why="because")), build()
    old = poses(b)
    b.pair()
    assert same(poses(b), old) and b.scores["pair"]["status"] == status and b.scores["pair"]["why"] == "because"
    b.register()
    before.register()
    assert same(poses(b), poses(before)) and set(b.registration) == {"pair", "left"}
    assert b.registration["left"] == before.registration["left"]


def test_a_scan_from_before_the_step_is_read(build):
    M = T((0.5, 0, 0), (0, 0, 3))
    b = build()
    old = poses(b)
    b.apply_registration({"left": dict(applied=True, stream="depth", T_correction=M.tolist()),
                          "right": dict(applied=False, stream="depth", T_correction=M.tolist())})
    new = poses(b)
    assert np.allclose(new["left", "depth"], M @ old["left", "depth"])
    assert all(np.allclose(new[k], old[k]) for k in old if k != ("left", "depth"))


def test_a_rescan_uses_what_the_first_scan_found(build, tmp_path):
    first = build(pair_dir=str(tmp_path / "pairs"))
    first.pair()
    later = build(dict(FOUND, T_correction=T((1, 1, 1), (0, 0, 0))), pair_dir=str(tmp_path / "pairs"))
    later.pair()
    assert same(poses(later), poses(first)) and later.asked == [] and later.scores["pair"]["reused"]
    with open(first.calib_path, "a") as f:                      # another calibration: measured again
        f.write("\n")
    other = build(pair_dir=str(tmp_path / "pairs"))
    other.pair()
    assert other.asked and not other.scores["pair"]["reused"]


def test_the_longest_still_time():
    t = np.arange(30) * 0.2
    q = np.zeros((30, 6))
    q[:8, 1] = np.arange(8)                                     # moves, stands from 1.4 to 4.0 s, moves again
    q[7:, 1] = 7
    q[21:, 0] = np.arange(1, 10) * 3
    order = np.random.default_rng(0).permutation(30)
    assert pair.longest_still(t[order], q[order], 0.5) == pytest.approx((1.4, 4.0))
