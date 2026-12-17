"""gripper_link check points: the build's still moment first, distinct sweep poses, and poses that agree with FK at
their own readings (the URDF with the calibrated offsets; the orientation also by the headset's rule)."""
import numpy as np

from teleop_recon import checkpoints as cp
from teleop_recon.urdf import Robot, REPO_URDF

OFF = np.radians([1.5, -36.95, 2.0, -3.0, 0.0, 0.0])


def _rotz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def _roty(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rotx(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def _sources():
    t = np.arange(0, 20, 0.05)
    q = np.zeros((len(t), 6))
    q[:, 0] = np.where(t < 4, 0.2, 0.2 + 0.6 * np.sin(t - 4))       # still for the first 4 s, then a sweep
    q[:, 1] = np.where(t < 4, 1.1, 1.1 + 0.4 * np.sin(0.7 * (t - 4)))
    q[:, 2] = np.where(t < 4, -1.6, -1.6 + 0.5 * np.sin(1.3 * (t - 4)))
    q[:, 3] = np.where(t < 4, 0.2, 0.2 - 0.8 * np.sin(0.5 * (t - 4)))
    q[:, 5] = 0.01
    return [dict(t=t, q=q, window=(0.0, 3.9), const=False, rec="/data/rec-still", path="/takes/20261215T000000Z-take001/robothost.jlog")]


def test_check_points_start_at_the_still_moment_and_spread_out():
    pts = cp.pick(_sources())
    assert len(pts) == 4 and pts[0][2] and not any(p[2] for p in pts[1:])
    src = _sources()[0]
    assert src["t"][pts[0][1]] < 4.0
    Q = np.array([src["q"][r, :4] for _, r, _ in pts])
    d = np.linalg.norm(Q[:, None] - Q[None], axis=-1)
    assert d[np.triu_indices(4, 1)].min() > 0.3


def test_written_check_points_match_fk_at_their_readings():
    robot = Robot(REPO_URDF, OFF)
    cps = cp.check_points(robot, _sources())
    ref = Robot(REPO_URDF, OFF)
    for c in cps:
        assert c["link"] == "gripper_link" and set(c["joints_rad"]) == {"1", "2", "3", "4", "5", "10"}
        q = np.array([c["joints_rad"][k] for k in ("1", "2", "3", "4", "5", "10")])
        T = ref.link_transforms(q)["gripper_link"]
        assert np.abs(T[:3, 3] - c["xyz"]).max() < 2e-6
        # the headset's rule: yaw about z, shoulder + elbow + wrist about -y, roll about x, offsets added
        qo = q + OFF
        R = _rotz(qo[0]) @ _roty(-(qo[1] + qo[2] + qo[3])) @ _rotx(qo[4])
        qa = cp.quat_xyzw(R)
        assert abs(abs(float(np.dot(qa, c["quat_xyzw"]))) - 1.0) < 1e-5
        assert "FR sensed t=" in c["source"]
    assert "still moment" in cps[0]["source"] and "take001" in cps[0]["source"]


def test_a_still_recording_gives_its_probe_reading():
    q0 = np.array([[0.1, 1.2, -1.5, 0.3, 0.0, 0.0]])
    srcs = [dict(t=np.array([0.0]), q=q0, window=None, const=True, rec="/data/still", path="/data/still/joints.txt")] + _sources()
    srcs[1]["window"] = None
    pts = cp.pick(srcs)
    assert pts[0] == (0, 0, True) and len(pts) == 4
    c = cp.check_points(Robot(REPO_URDF, OFF), srcs)[0]
    assert "joints.txt" in c["source"] and abs(c["joints_rad"]["2"] - 1.2) < 1e-12


def test_quat_xyzw_round_trips():
    for a in (0.0, 0.5, 2.0, 3.1):
        R = _rotz(a) @ _roty(-0.7 * a) @ _rotx(0.3)
        x, y, z, w = cp.quat_xyzw(R)
        Rq = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                       [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                       [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        assert np.abs(Rq - R).max() < 1e-9
