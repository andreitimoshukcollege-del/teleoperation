"""The scene watch's robot mask: the CPU rasteriser's reduced-size render still covers everything the full-size render
masks, and adds only a thin band."""
import numpy as np

from teleop_recon.urdf import Robot
from teleop_recon.watch_detect import RobotMasker, WatchConfig


class _Geom:
    """A camera 1 m in front of the robot, looking back at it (OpenCV axes)."""
    id = "test"
    w, h = 320, 240

    def __init__(self):
        self.K = np.array([[260.0, 0, 159.5], [0, 260.0, 119.5], [0, 0, 1]])
        R = np.array([[0, 1, 0], [0, 0, -1], [-1, 0, 0]], float)   # rows: image right, down, forward in the base frame
        c = np.array([1.0, 0.0, 0.3])
        self.T = np.eye(4)
        self.T[:3, :3] = R
        self.T[:3, 3] = -R @ c


def _mask(monkeypatch, scale):
    cfg = WatchConfig(mask_scale_cpu=scale, near_base_m=0.0)
    m = RobotMasker(Robot(), cfg)
    monkeypatch.setattr(m.rm.raster, "backend", lambda: "torch")
    qs = np.zeros((3, 6))
    qs[:, 1] = [0.4, 0.5, 0.6]
    return m(_Geom(), qs)


def test_reduced_size_robot_mask_covers_the_full_size_one(monkeypatch):
    full, near_full = _mask(monkeypatch, 1.0)
    half, near_half = _mask(monkeypatch, 0.5)
    assert full.mean() > 0.02                                     # the arm is in view
    assert half[full].all() and near_half[near_full].all()       # nothing the full render masks is let through
    assert half.sum() < 1.5 * full.sum()                          # and only a band of a few pixels is added
