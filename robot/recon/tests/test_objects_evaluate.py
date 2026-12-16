"""Object proposal (regions joined by a low bridge split into their cores) and the evaluation's pieces (textured scan
render, SAM prompts and IoU with the robot ignored, the arm outline, the held-out frame choice). CPU, synthetic."""
import cv2
import numpy as np

from synth import Scene, K, W, H, TABLE_Z
from teleop_recon import objects as ob
from teleop_recon import evaluate as ev


def _height_map(blocks, shape=(80, 80), bridge=None):
    hm = np.zeros(shape)
    for (i0, i1, j0, j1, h) in blocks:
        hm[i0:i1, j0:j1] = h
    if bridge is not None:
        i0, i1, j0, j1, h = bridge
        hm[i0:i1, j0:j1] = np.maximum(hm[i0:i1, j0:j1], h)
    return hm


def _regions(hm):
    from scipy import ndimage
    lab, nl = ndimage.label(hm > 0.01, structure=np.ones((3, 3)))
    return lab, nl


def test_split_regions_separates_two_objects_joined_by_a_low_bridge():
    # a 3.5 cm cube and a 3 cm case, 6 cm apart, joined by 1.2 cm of smeared surface
    hm = _height_map([(10, 17, 10, 17, 0.035), (10, 30, 29, 43, 0.03)], bridge=(12, 15, 17, 29, 0.012))
    lab, nl = _regions(hm)
    assert nl == 1
    out, m = ob.split_regions(lab, nl, hm, ob.GRID, log=lambda *a: None)
    assert m == 2
    assert out[13, 13] != out[20, 36] and out[13, 13] > 0 and out[20, 36] > 0
    assert out[13, 23] == 0 and out[13, 18] == out[13, 13]          # the bridge's middle, farther than SPLIT_REACH from both cores, is dropped


def test_split_regions_keeps_one_object_whole():
    # one box with a low lip (a tape roll's ring is one object; a lip below the split levels does not split it)
    hm = _height_map([(10, 30, 10, 30, 0.05)], bridge=(30, 34, 10, 30, 0.012))
    lab, nl = _regions(hm)
    out, m = ob.split_regions(lab, nl, hm, ob.GRID, log=lambda *a: None)
    assert m == 1 and (out > 0).sum() == (lab > 0).sum()


def _scan_parts(scene):
    parts = []
    for name, (V, F) in [("support", scene.table)] + [(f"object_{i}", v) for i, v in enumerate(scene.objects.values())]:
        V = np.asarray(V, np.float32)
        UV = np.c_[(V[:, 0] - V[:, 0].min()) / max(1e-6, np.ptp(V[:, 0])),
                   (V[:, 1] - V[:, 1].min()) / max(1e-6, np.ptp(V[:, 1]))].astype(np.float32)
        tex = np.zeros((8, 8, 3), np.uint8)
        tex[:] = (200, 40, 40) if name == "support" else (40, 200, 40)
        parts.append(dict(name=name, label=name, tag="measured", V=V, F=np.asarray(F, np.int64), UV=UV, tex=tex))
    return parts


def test_scene_raster_parts_and_texture():
    s = Scene()
    parts = _scan_parts(s)
    sr = ev.SceneRaster(parts)
    T = s.cameras()[0]
    d, pid, img = sr.render(T, K, W, H)
    _, _, gt_pid, names = s.render(T)
    agree = (pid == gt_pid)[gt_pid >= 0].mean()        # same part order as the synthetic scene
    assert agree > 0.98
    assert (img[pid == 0] == (200, 40, 40)).all() and (img[pid == 1] == (40, 200, 40)).all()
    assert (img[pid < 0] == ev.BG).all() and (d[pid < 0] == 0).all()


class FakeSam:
    """Returns a fixed mask per call: the real object's silhouette (shifted to test the IoU)."""

    def __init__(self, masks):
        self.masks = masks

    def segment(self, img, boxes, points, labels):
        return np.stack(self.masks[:len(boxes)]), np.ones(len(boxes))


def test_score_view_iou_ignores_the_robot():
    s = Scene()
    parts = _scan_parts(s)
    sr = ev.SceneRaster(parts)
    T = s.cameras()[0]
    _, pid, img = sr.render(T, K, W, H)
    real = pid == 1
    shifted = np.roll(real, 2, axis=1)
    ignore = np.zeros_like(real)
    ys, xs = np.nonzero(real)
    ignore[:, xs.min():xs.min() + 3] = True              # a robot strip across the object's left edge
    res, masks = ev.score_view(FakeSam([shifted]), img, pid, ignore, [1])
    v, m = real & ~ignore, shifted & ~ignore
    assert abs(res[1]["iou"] - (v & m).sum() / (v | m).sum()) < 1e-3
    assert 0.5 < res[1]["iou"] < 1.0
    # an object hidden by the robot is not scored
    res2, _ = ev.score_view(FakeSam([real]), img, pid, real.copy(), [1])
    assert res2[1]["iou"] is None


def test_prompt_box_padded_and_point_inside():
    vis = np.zeros((100, 120), bool)
    vis[30:50, 40:80] = True
    box, pts = ev.prompt_of(vis)
    assert box[0] < 40 and box[1] < 30 and box[2] > 79 and box[3] > 49
    x, y = pts[0]
    assert vis[int(y), int(x)]


def test_arm_edge_zero_on_a_matching_green_link_and_none_without_green():
    lid = np.full((200, 200), -1)
    lid[60:140, 60:140] = ev.ARM_LINKS[0]
    img = np.zeros((200, 200, 3), np.uint8)
    img[60:140, 60:140] = (40, 200, 40)
    assert ev.arm_edge(lid, img) <= 1.0
    img2 = np.roll(img, 5, axis=1)
    assert 2.0 <= ev.arm_edge(lid, img2) <= 5.0
    assert ev.arm_edge(lid, np.zeros_like(img)) is None


def test_heldout_index_avoids_plate_frames():
    used = np.arange(0, 100, 10)
    assert ev.heldout_index(100, used) in (49, 51)
    assert ev.heldout_index(100, used, want=20) in (19, 21)
    assert ev.heldout_index(3, [0, 1, 2]) is None


def test_orbit_poses_look_at_the_centre():
    c = np.array([0.5, 0.0, TABLE_Z])
    for T in ev.orbit_poses(c, 6):
        p = T[:3, :3] @ c + T[:3, 3]
        assert abs(p[0]) < 1e-9 and abs(p[1]) < 1e-9 and p[2] > 0.5
