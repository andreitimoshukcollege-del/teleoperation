"""evaluate --outlines: the scan's parts against fixed outlines of the real objects (the match, the views that count, a
missing object, holes, the time the outlines hold until). CPU, synthetic."""
import hashlib
import json
from types import SimpleNamespace

import numpy as np
import pytest
import torch

from teleop_recon import build, evaluate as ev

H, W = 100, 160
NONE = np.zeros((H, W), bool)
PARTS = [dict(name=n) for n in ("support", "block_a", "block_b", "block_c")]


def rect(x0, x1, y0, y1):
    m = np.zeros((H, W), bool)
    m[y0:y1, x0:x1] = True
    return m


def shot(real, scan, ignore=NONE, view="left plate"):
    pid = np.full((H, W), -1)
    for i, m in scan.items():
        pid[m] = i
    return dict(view=view, camera="left", kind="plate", real=real, pid=pid, ignore=ignore)


def test_each_object_gets_one_part_of_its_own():
    # part 1 is the best one for both books (0.57 and 0.38), part 2 covers a quarter of the lower one: the upper book keeps
    # part 1, the lower one gets part 2, and the part on neither is surplus
    real = {"upper": rect(20, 80, 20, 40), "lower": rect(20, 80, 40, 60)}
    s = shot(real, {1: rect(20, 80, 20, 55), 2: rect(20, 80, 55, 60), 3: rect(120, 140, 70, 90)})
    res, match = ev.score_outlines([s, s], PARTS, [1, 2, 3])
    assert match == {"upper": 1, "lower": 2}
    assert res["surplus_parts"] == ["block_c"]
    assert res["objects"]["upper"]["min_iou"] == round(20 / 35, 4) and res["objects"]["lower"]["min_iou"] == round(5 / 20, 4)
    assert not res["ok"]


def test_a_missing_object_scores_zero_in_every_view_that_counts():
    real = {"box": rect(20, 60, 20, 60), "toy": rect(100, 120, 20, 40)}
    s = shot(real, {1: real["box"]})
    res, _ = ev.score_outlines([s, s], PARTS, [1])
    assert res["objects"]["box"]["min_iou"] == 1.0
    toy = res["objects"]["toy"]
    assert toy["part"] is None and toy["min_iou"] == toy["median_iou"] == 0.0 and toy["views"] == 2
    assert not res["ok"]
    del real["toy"]
    assert ev.score_outlines([s], PARTS, [1])[0]["ok"]


def test_a_view_counts_by_the_real_outline_not_the_scans():
    real = {"box": rect(20, 40, 20, 60)}
    robot = rect(40, 160, 0, 100)
    wide = shot(real, {1: rect(20, 120, 20, 60)}, robot)       # the robot hides 4/5 of the scan's box, nothing of the real one
    assert ev.score_outlines([wide], PARTS, [1])[0]["objects"]["box"]["views"] == 1
    hidden = shot(real, {1: rect(0, 40, 20, 60)}, rect(28, 160, 0, 100))      # 2/5 of the real one left, 7/10 of the scan's
    b = ev.score_outlines([hidden], PARTS, [1])[0]["objects"]["box"]
    assert b["views"] == 0 and b["min_iou"] is None and b["why"]
    small = shot({"box": rect(20, 26, 20, 26)}, {1: rect(20, 26, 20, 26)})    # 36 px
    assert ev.score_outlines([small], PARTS, [1])[0]["objects"]["box"]["views"] == 0


def _file(tmp_path, **extra):
    square = [[10, 10], [49, 10], [49, 49], [10, 49]]
    d = dict(recordings=["rec-still", "rec-sweep"], cameras=dict(left=dict(size=[W, H], objects=dict(
        cover=dict(polygons=[square], holes=[[[20, 20], [29, 20], [29, 29], [20, 29]]])))), **extra)
    p = tmp_path / "o.json"
    p.write_text(json.dumps(d))
    return str(p)


def test_outline_file_holes_hash_and_recordings(tmp_path):
    p = _file(tmp_path)
    ol = ev.read_outlines(p, ["/x/rec-still/"])
    m = ol["cameras"]["left"]["cover"]
    assert m.shape == (H, W) and m.sum() == 40 * 40 - 10 * 10 and not m[25, 25] and m[10, 10] and m[49, 49]
    with open(p, "rb") as f:
        assert ol["sha256"] == hashlib.sha256(f.read()).hexdigest()
    with pytest.raises(ValueError):
        ev.read_outlines(p, ["/x/rec-still", "/x/another"])


def test_pictures_after_valid_until_are_not_used(tmp_path, monkeypatch):
    ol = ev.read_outlines(_file(tmp_path, valid_until_s={"rec-sweep": 2.0}), ["rec-sweep"])
    t = 500.0 + 0.5 * np.arange(20)
    n = ev.frames_until(t, ol["until"].get("rec-sweep"))
    assert n == 5 and ev.frames_until(t, ol["until"].get("rec-still")) == 20
    # the plate: grey 50 up to there, 200 afterwards (the objects moved)
    asked = []

    def color(ii):
        asked.extend(int(i) for i in ii)
        return [np.full((4, 6, 3), 50 if i < n else 200, np.uint8) for i in ii]

    monkeypatch.setattr(build.rm, "tip_speed", lambda robot, joints, t: np.zeros(len(t)))
    monkeypatch.setattr(build.rm, "grow_px", lambda K, rob, spd: np.zeros(len(spd), int))
    cam = SimpleNamespace(color=SimpleNamespace(K=np.eye(3), w=6, h=4), T_color_base=lambda: np.eye(4))
    cf = SimpleNamespace(cam=cam, color_t=t, name="rec-sweep/left", color=color, T_color_base=lambda robot, ii: None,
                         qc=np.zeros((20, 6)), joints=None, t_color_used=0.0,
                         crect=SimpleNamespace(inside=np.ones((4, 6), bool)))
    none = SimpleNamespace(depth=lambda q, T, K, w, h: torch.full((len(q), h, w), np.inf))
    bd = SimpleNamespace(robot=None, rr=none, rr_base=none, rr_arm=none)
    pl = build.Build.plate_of(bd, [cf], first_n=n)
    assert max(asked) < n and pl["frames"] == n and (pl["img"] == 50).all()
    assert (build.Build.plate_of(bd, [cf])["img"] == 200).all()


def test_outline_distance_leaves_out_the_robots_edge():
    a, b = rect(20, 60, 20, 60), rect(20, 63, 20, 60)          # the right edge 3 px off, the rest the same
    mean, p95 = ev.outline_distance(a, b, NONE)
    assert 0 < mean < 1.5 and p95 == pytest.approx(3.0, abs=0.01)
    # the robot in front of everything from x = 50 on: x = 49 is its edge, not the objects'
    b = rect(40, 60, 20, 60)
    A = np.array([(x, y) for x in range(20, 50) for y in range(20, 60) if x == 20 or y in (20, 59)], float)
    B = A[A[:, 0] >= 40].tolist() + [(40.0, y) for y in range(21, 59)]
    d = np.linalg.norm(A[:, None] - np.array(B)[None], axis=2)
    mean, _ = ev.outline_distance(a, b, rect(50, 160, 0, 100))
    assert mean == pytest.approx((d.min(1).mean() + d.min(0).mean()) / 2, abs=0.01)
    assert ev.outline_distance(a, NONE, NONE) is None
