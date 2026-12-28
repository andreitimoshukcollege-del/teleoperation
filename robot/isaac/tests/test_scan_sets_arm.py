"""The arm camera's made-up depth (scan_sets/arm_dcw.py): what its geometry says must come out, on plain things over a table."""
import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")

from scan_sets import arm_dcw  # noqa: E402
from scan_sets.rig import Camera  # noqa: E402

W, H, F = 512, 384, 307.0
BASE = arm_dcw.numbers()["base_m"]


class Layers:
    pass


def _camera():
    return Camera("arm_depth", (W, H), np.array([[F, 0, W / 2], [0, F, H / 2], [0, 0, 1.0]]), np.zeros(8), "", np.eye(4))


def _look(z, at=(0.0, 0.0), gloss=0):
    """A picture straight down from ``at`` (m) on level things at depths z; and where the camera is."""
    L = Layers()
    T = np.array([[1.0, 0, 0, at[0]], [0, -1, 0, at[1]], [0, 0, -1, 0.31], [0, 0, 0, 1]])
    L.z = np.asarray(z, np.float32)
    L.normal = np.zeros((H, W, 3), np.float32)
    L.normal[..., 2] = 1
    r = _camera().rays()
    L.cos = (1 / np.linalg.norm(r, axis=-1)).astype(np.float32)
    L.body = L.part = np.zeros((H, W), np.int16)
    return L, _camera(), T, {"gloss": np.full((1, 1), gloss, np.int8)}


def _shot(z, at=(0.0, 0.0), gloss=0, seed=5, frame=0):
    L, c, T, own = _look(z, at, gloss)
    return arm_dcw.depth(L, c, T, seed, frame, own).astype(float)


def test_shadows_fall_to_the_left_and_are_as_wide_as_the_geometry_says():
    z = np.full((H, W), 0.45)
    z[40:120, 300:360] = 0.25                      # a box's top
    gone = np.mean([_shot(z, seed=s) == 0 for s in range(2)], 0) > 0.5
    want = F * BASE * (1 / 0.25 - 1 / 0.45)
    row = gone[60:100]                             # away from where the table mirrors the projector
    left, right = row[:, 200:300].sum(1).mean(), row[:, 360:440].sum(1).mean()
    assert want - 2 < left < want + 8 and right < 5
    assert gone[126:150, 300:360].mean() < 0.02 and row[:, 315:345].mean() < 0.05


def test_a_thin_thing_on_the_table_reads_as_table():
    z = np.full((H, W), 0.31)
    z[:, 330:334] = 0.305                           # a cable of 4 mm
    mm = _shot(z)
    m = mm[40:140, 330:334]
    assert (m > 0).mean() > 0.9 and abs(np.median(m[m > 0]) - np.median(mm[40:140, 345:380])) < 1.5


def test_a_smooth_surface_has_a_hole_for_each_camera_that_sees_the_projector_in_it():
    z = np.full((H, W), 0.31)
    gone = _shot(z, gloss=arm_dcw.GLOSS.index("satin")) == 0
    p = arm_dcw.numbers()["projector"]
    at = [(W / 2 + F * BASE * x / 0.31, H / 2) for x in (p / 2, (1 + p) / 2)]
    for x, y in at:
        assert gone[int(y) - 2:int(y) + 3, int(x) - 2:int(x) + 3].mean() > 0.6
    assert gone[:60].mean() < 0.05 and (_shot(z)[:60] == 0).mean() < 0.05


def test_waves_stay_while_the_camera_stands_and_half_stay_on_the_surface_when_it_moves():
    step = 80                                       # pixels
    z = np.full((H, W), 0.31)
    r = _camera().rays()
    bend = np.interp(np.hypot(r[..., 0], r[..., 1]), *np.transpose(arm_dcw.numbers()["bend"]))

    def waves(x, frames):
        f = np.stack([_shot(z, (x, 0), frame=k) for k in frames])
        f[f == 0] = np.nan
        w = np.nan_to_num(np.nanmean(f, 0) - bend - z * 1000)
        return (w - cv2.blur(w, (int(0.1 * F / 0.31),) * 2))[60:140]      # as the ruler does: against planes of 100 mm

    def alike(u, v):
        ok = np.isfinite(u) & np.isfinite(v)
        return np.corrcoef(u[ok], v[ok])[0, 1]

    with np.errstate(all="ignore"):
        a, again, b = waves(0, range(6)), waves(0, range(20, 26)), waves(step * 0.31 / F, range(6))
    assert alike(a, again) > 0.7                    # one place: the flicker averages out, the waves do not
    assert 0.3 < alike(a[:, 60 + step:440], b[:, 60:440 - step]) < 0.8 and alike(a[:, 60:440], b[:, 60:440]) < 0.3


def test_the_flicker_is_small_and_another_picture_differs():
    z = np.full((H, W), 0.31)
    f = np.stack([_shot(z, frame=k) for k in range(12)])
    f[f == 0] = np.nan
    assert 0.2 < np.nanmedian(np.nanstd(f, 0)) < 0.8 and np.array_equal(_shot(z, frame=3), _shot(z, frame=3))
