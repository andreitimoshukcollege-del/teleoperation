"""pair.measure on two drawn views of a printed scene, 80 degrees apart: a known pose error comes back, and a scene that
cannot say it is refused."""
import cv2
import numpy as np
import pytest

from teleop_recon import pair
from teleop_recon.calib.geom import pose_diff
from teleop_recon.geom import inv, look_at

K = np.array([[740.0, 0, 639.5], [0, 740.0, 359.5], [0, 0, 1]])
KD = np.array([[370.0, 0, 319.5], [0, 370.0, 179.5], [0, 0, 1]])
S = 1000.0                                                      # print pixels per metre
STEPS = [(-0.16, -9, 9, -9, 9), (-0.02, 0.15, 0.4, -0.12, 0.1), (-0.09, 0.42, 0.6, 0.02, 0.2), (0.04, 0.0, 0.12, -0.2, 0.0)]


@pytest.fixture(autouse=True)
def few_corners(monkeypatch):
    monkeypatch.setattr(pair, "MAX_CORNERS", 500)               # everything here is printed: enough, and quick


def view(T, steps, printed=9.0):
    """What the camera at T_base_camera T sees of level tops (z, x0, x1, y0, y1), printed within `printed` of the middle."""
    g = np.random.default_rng(3)
    tex = sum(a * cv2.GaussianBlur(g.normal(size=(1600, 1600)).astype(np.float32), (0, 0), s) * s
              for s, a in ((1.5, 40), (4, 60), (12, 60)))

    def cast(K_, w, h):
        v, u = np.mgrid[0:h, 0:w].astype(float)
        r = np.stack([(u - K_[0, 2]) / K_[0, 0], (v - K_[1, 2]) / K_[1, 1], np.ones_like(u)], -1) @ T[:3, :3].T
        z, col = np.full((h, w), np.inf), np.full((h, w), 120.0)
        for k, (top, x0, x1, y0, y1) in enumerate(steps):
            s = (top - T[2, 3]) / np.where(np.abs(r[..., 2]) < 1e-6, 1e-6, r[..., 2])
            x, y = T[0, 3] + s * r[..., 0], T[1, 3] + s * r[..., 1]
            on = (s > 0) & (s < z) & (x > x0) & (x < x1) & (y > y0) & (y < y1)
            t = cv2.remap(tex, ((x + 0.5) * S).astype(np.float32), ((y + 0.8 + 0.1 * k) * S).astype(np.float32), 1)
            t = np.where(np.hypot(x - 0.28, y) < printed, t, 0)
            z[on], col[on] = s[on], 120 + t[on]
        return np.where(z < 3, z, 0), col
    _, col = cast(K, 1280, 720)
    noise = np.random.default_rng(int(1e4 * abs(T[0, 3]))).normal(size=col.shape)
    return dict(img=np.clip(col + noise, 0, 255).astype(np.uint8), K=K, depth=cast(KD, 640, 360)[0].astype(np.float32),
                K_depth=KD, T_base_color=T, T_color_depth=np.eye(4))


def two(steps=STEPS, **kw):
    a, b = (inv(look_at(eye, (0.28, 0, -0.1))) for eye in ((-0.14, 0.3, 0.45), (0.55, -0.45, 0.45)))
    return view(a, steps, **kw), view(b, steps, **kw)


def off(cam, rot, mm):
    E = pair._move(np.r_[rot, mm].astype(float), np.array([0.28, 0, -0.1]))
    return {**cam, "T_base_color": E @ cam["T_base_color"]}


@pytest.fixture(scope="module")
def scene():
    return two()


def test_a_known_error_comes_back(scene):
    a, b = scene
    r = pair.measure(a, off(b, [2.0, -2.5, 2.0], [10, -15, 8]))
    assert r["accept"] and r["status"] == "corrected", r["why"]
    got = r["T_correction"] @ off(b, [2.0, -2.5, 2.0], [10, -15, 8])["T_base_color"]
    m, deg = pose_diff(got, b["T_base_color"])
    assert deg < 0.3 and m < 0.006
    # shared between the two, the relative pose is the same
    Ma, Mb = pair.split(r["T_correction"], 0.5, r["pivot"])
    assert np.allclose(inv(Ma) @ Mb, r["T_correction"])


def test_a_pair_that_agrees_is_left_alone(scene):
    r = pair.measure(*scene)
    assert not r["accept"] and r["status"] == "agree", r["why"]


def test_too_far_apart_is_refused(scene):
    a, b = scene
    for rot, mm in (([5.0, -4.0, 4.0], [0, 0, 0]), ([10.0, -9.0, 8.0], [40, 40, 30])):
        r = pair.measure(a, off(b, rot, mm))
        assert not r["accept"] and r["status"] == "refused", r["why"]


@pytest.mark.parametrize("kw, why", [(dict(steps=STEPS[:1]), "close together"), (dict(printed=0.0), "matches"),
                                     (dict(printed=0.05), "")])
def test_too_little_evidence_is_refused(kw, why):
    a, b = two(**kw)
    r = pair.measure(a, off(b, [1.5, -1.5, 1.5], [5, -5, 5]))
    assert not r["accept"] and r["status"] == "refused" and why in r["why"], r["why"]
