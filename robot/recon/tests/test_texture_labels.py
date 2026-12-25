"""Build.texture_labels and texture.bake: which picture of the arm camera may paint which surface."""
import numpy as np
import pytest

from teleop_recon import texture as tx
from teleop_recon.build import Build

W, H, Z = 120, 80, 0.5
K = np.array([[200.0, 0, W / 2], [0, 200.0, H / 2], [0, 0, 1]])
QUIET = dict(border_px=1, log=lambda *a: None)


def flat(x0, y0, x1, y1, z):
    """A rectangle facing the camera at the origin, given by the pixels it covers."""
    c = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], float)
    V = np.column_stack([(c[:, 0] - W / 2) / 200 * z, (c[:, 1] - H / 2) / 200 * z, np.full(4, z)])
    return V, np.array([[0, 2, 1], [0, 3, 2]])


def rect(x0, y0, x1, y1):
    m = np.zeros((H, W), bool)
    m[y0:y1, x0:x1] = True
    return m


class Seed:
    def __init__(self, k, on=None):
        self.id, self.on = k, on


BOOK, BALL = rect(20, 10, 100, 70), rect(50, 30, 70, 50)


def scene(group="wrist", pose_ok=True, ball=BALL, ball_ok=True, book=BOOK):
    """(build, views, parts): a book on the table with a ball on it, one picture; None as a mask: it has none."""
    b = Build.__new__(Build)
    v = dict(name=f"{group} 1", group=group, plate=group != "wrist", w=W, h=H, K=K, T=np.eye(4), valid=np.ones((H, W), bool),
             pose_ok=pose_ok, img=np.zeros((H, W, 3), np.uint8))
    b.view_list, b.scores, b.results = [v], dict(arm_camera={}), {}
    s = Seed(0)
    b.seeds = [s, Seed(1, s)]
    b.masks = {k: [dict(view=v, mask=m, raw=m.copy(), ok=ok)] for k, m, ok in ((0, book, True), (1, ball, ball_ok)) if m is not None}
    parts = [dict(name=n, V=V, F=F) for n, (V, F) in (("support", flat(-20, -20, W + 20, H + 20, Z)),
                                                      ("object_0", flat(20, 10, 100, 70, Z - 0.02)),
                                                      ("object_1", flat(50, 30, 70, 50, Z - 0.06)))]
    return b, [v], parts


def label(b, vl, parts):
    return b.texture_labels(vl, parts)[vl[0]["name"]]


def test_each_mask_paints_its_own_part():
    lab = label(*scene())
    assert lab[40, 60] == 2 and lab[20, 30] == 1 and lab[4, 4] == -1
    assert lab[40, 47] == lab[40, 72] == -2                             # the ball's edge paints nothing


@pytest.mark.parametrize("ball, ok", [(None, True), (rect(50, 30, 53, 33), False)])
def test_an_object_without_a_mask_never_paints_what_is_behind_it(ball, ok):
    for pose_ok, px in ((True, 5), (False, 7), (None, 7)):              # 10 and 15 mm at 0.44 m: 4.5 and 6.8 px
        lab = label(*scene(ball=ball, ball_ok=ok, pose_ok=pose_ok))
        near = rect(50 - px, 30 - px, 70 + px, 50 + px)
        assert (lab[near] == -2).all()
        assert lab[40, 50 - px - 3] == 1


def test_a_mask_beside_the_drawn_outline_paints_nothing():
    lab = label(*scene(ball=rect(60, 30, 80, 50)))                      # the pose is off by half the ball
    assert not (lab == 2).any()
    assert (lab[30:50, 50:80] == -2).all()


def test_a_mask_reaching_past_the_outline_does_not_paint_from_there():
    lab = label(*scene(ball=rect(50, 30, 82, 50)))
    assert (lab[33:47, 53:70] == 2).all() and not (lab[:, 77:] == 2).any()


def test_a_frame_one_fit_screened_out_paints_no_object():
    b, vl, parts = scene()
    b.results = {0: dict(screened=[]), 1: dict(screened=[dict(view="wrist 1", iou=0.3)])}
    lab = label(b, vl, parts)
    assert set(np.unique(lab)) == {-2, -1}


def test_a_fixed_camera_is_held_to_its_masks_only():
    lab = label(*scene(group="left", ball=None))
    assert lab[40, 60] == 1 and lab[31, 51] == 1


def test_an_unchecked_frame_paints_only_what_no_other_view_sees():
    V, F = flat(0, 0, W, H, Z)
    at = tx.Atlas([dict(name="support", V=V, F=F[:, ::-1] if np.cross(V[2] - V[0], V[1] - V[0])[2] > 0 else F, texel=0.003, basis=None)],
                  max_side=512)
    half = np.ones((H, W), bool)
    half[:, W // 2:] = False
    paint = lambda c: np.full((H, W, 3), c, np.uint8)
    for last in (True, False):
        views = [tx.View("k0", paint((200, 0, 0)), half, K, np.eye(4), False),
                 tx.View("k1", paint((0, 0, 200)), np.ones((H, W), bool), K, np.eye(4), False, last=last)]
        info = tx.bake(at, views, [(V, F)], support_parts=(), **QUIET)[2]
        use = info["use_map"]
        assert (use == 1).any()
        assert (use == 0).any() == last                                 # the chart's best view otherwise takes it all


@pytest.mark.parametrize("tilt, plate_wins", [(0, True), (80, False)])
def test_a_fixed_camera_paints_what_it_sees_well_though_the_arm_camera_is_nearer(tilt, plate_wins):
    V, F = flat(W / 2 - 20, H / 2 - 20, W / 2 + 20, H / 2 + 20, Z)
    a = np.radians(tilt)                                                # the fixed camera, twice as far, looks at it this slanted
    R = np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])
    far = np.eye(4)
    far[:3, :3], far[:3, 3] = R, np.array([0, 0, 2 * Z]) - R @ (0, 0, Z)
    img, ok = np.zeros((H, W, 3), np.uint8), np.ones((H, W), bool)
    views = [tx.View("arm", img, ok, K, np.eye(4), False), tx.View("plate", img, ok, K, far, True)]
    at = tx.Atlas([dict(name="thing", V=V, F=F, texel=0.003, basis=None)], max_side=512)
    used = tx.bake(at, views, [(V, F)], **QUIET)[2]["views_used"]
    assert (used["plate"] > used["arm"]) == plate_wins and used["plate"] + used["arm"] > 100
