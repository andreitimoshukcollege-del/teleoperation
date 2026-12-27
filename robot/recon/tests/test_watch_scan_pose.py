"""The scene watch looks at a scan from the poses it was built with: the calibration's, moved by the corrections the scan's
manifest records (Build.pair)."""
from types import SimpleNamespace as NS

import cv2
import numpy as np

from teleop_recon.calib_io import CamCal, Intr
from teleop_recon.geom import inv
from teleop_recon.watch_detect import Detector

RAW = np.array([[0, -1, 0, 0.0], [-1, 0, 0, 0.0], [0, 0, -1, 1.0], [0, 0, 0, 1.0]])      # 1 m up, looking down


def turn(deg):
    a = np.radians(deg)
    M = np.eye(4)
    M[:2, :2] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]
    M[:3, 3] = 0.01, -0.02, 0.0
    return M


def scan(registration):
    """A 20 x 10 cm sheet on z = 0."""
    V = np.array([[-0.1, -0.05, 0], [0.1, -0.05, 0], [0.1, 0.05, 0], [-0.1, 0.05, 0]], np.float32)
    part = NS(name="sheet", label="", tag=0, positions=V, indices=np.array([[0, 1, 2], [0, 2, 3]]),
              uvs=np.zeros((4, 2), np.float32), texture_png=cv2.imencode(".png", np.full((4, 4, 3), 200, np.uint8))[1].tobytes())
    return NS(parts=[part], manifest=dict(registration=registration) if registration is not None else {})


def detector():
    cam = CamCal(id="left", kind="femto", color=Intr(K=[600, 600, 640, 360], dist=None, w=1280, h=720), T_color_depth=np.eye(4),
                 T_base_color=RAW.copy())
    return Detector(NS(cameras={"left": cam}, meta={}), None), cam


def pair(M, applied=True):
    return {"pair": dict(applied=applied, moves={"left": M.tolist()})}


def seen(det):
    return det.views["left"].work[1]


def test_a_scan_is_rendered_from_the_poses_it_was_built_with():
    det, cam = detector()
    det.set_scan(scan(None))
    plain = seen(det)
    for M in (turn(20), turn(-10)):                             # each scan's own, not on top of the one before
        det.set_scan(scan(pair(M)))
        for g in det.cams["left"].values():
            assert np.allclose(g.T, inv(M @ RAW))
        assert (seen(det) != plain).sum() > 500
    # not applied, or a depth stream's alone: the colour pose is the calibration's, as for a scan without a record
    for reg in (pair(turn(20), applied=False), {"left": dict(applied=True, stream="depth", T_correction=turn(20).tolist())}, None):
        det.set_scan(scan(reg))
        assert np.allclose(det.cams["left"]["work"].T, inv(RAW)) and (seen(det) == plain).all()
    assert np.array_equal(cam.T_base_color, RAW) and cam.T_base_depth_ is None


def test_the_robots_base_is_masked_again_after_the_poses_changed():
    det, _ = detector()
    det.robot_mask = NS(forgot=0)
    det.robot_mask.forget_poses = lambda: setattr(det.robot_mask, "forgot", det.robot_mask.forgot + 1)
    det.set_scan(scan(pair(turn(20))))
    assert det.robot_mask.forgot == 1


def test_an_object_is_an_object_by_its_kind_whatever_its_name():
    """The build names the parts by colour and shape; a scan without kinds still has object_N names."""
    from teleop_recon.watch_detect import parts_meta_of
    parts = [dict(name="teal_box", kind="object"), dict(name="grey_cylinder", kind="object"), dict(name="black_column", kind="obstacle"),
             dict(name="support", kind="support"), dict(name="object_1", kind=None), dict(name="scene")]
    assert [m["object"] for m in parts_meta_of([dict(p, label="") for p in parts])] == [True, True, False, False, True, False]
