"""handeye_calibrate.py on synthetic data: the JetRover's forward kinematics, the robot's records, the holds, the frames
exposed inside them, and the solve recovering a known camera mount from the handeye script's own viewpoints."""
import math
import os

import numpy as np
import pytest

import handeye_calibrate as he

cv2 = pytest.importorskip("cv2")

# The handeye script's 20 viewpoints (joint-drive --script handeye --dry-run, 2026-12-02), joints in degrees:
# yaw, proximal, distal, wrist.
HANDEYE_VIEWPOINTS = [
    (-15, 94, -94, -45), (-8, 83, -100, -27), (0, 83, -100, -27), (0, 83, -100, -22), (0, 83, -100, -32), (8, 83, -100, -27),
    (15, 94, -94, -45), (15, 78, -68, -59), (8, 70, -80, -40), (0, 70, -80, -40), (0, 70, -80, -35), (0, 70, -80, -45),
    (-8, 70, -80, -40), (-15, 78, -68, -59), (-15, 57, -34, -78), (-8, 55, -54, -56), (0, 55, -54, -56), (0, 55, -54, -61),
    (8, 55, -54, -56), (15, 57, -34, -78),
]


def twin_mount():
    """The twin's wrist camera as an OpenCV camera in the wrist link: 10 cm ahead, 5 cm up, looking 20.6 deg down."""
    p = math.atan2(0.06, 0.16)
    right = np.array([0.0, -1.0, 0.0])
    up = np.array([math.sin(p), 0.0, math.cos(p)])
    fwd = np.array([math.cos(p), 0.0, -math.sin(p)])
    return he.transform(np.column_stack([right, -up, fwd]), (0.10, 0.0, 0.05))


def board_in_base():
    """The 7 x 9 board face up on the table (z -0.196), its centre at (0.38, 0), its long side across (base y)."""
    R = he.rot_axis((1, 0, 0), math.pi)
    centre = np.array([0.38, 0.0, -0.196])
    return he.transform(R, centre - R @ np.array([3.5 * 0.028, 4.5 * 0.028, 0.0]))


def test_forward_kinematics_matches_the_arms_geometry():
    d = math.pi / 180
    T = he.wrist_pose((0, 60 * d, -90 * d, 30 * d, 0))
    assert np.allclose(T[:3, 3], [0.065 + 0.13 * math.cos(-30 * d), 0, 0.035 + 0.13 * math.sin(60 * d) - 0.065], atol=1e-9)
    assert np.allclose(T[:3, 0], [1, 0, 0], atol=1e-9)  # proximal + distal + wrist = 0: the wrist level
    T = he.wrist_pose((90 * d, 60 * d, -90 * d, 30 * d, 0))
    assert np.allclose(T[:3, 3], [0, 0.177583, 0.082580], atol=1e-5)
    # The scan's viewpoint 4 (rounded joints): the dry run put its wrist at (0.199, 0, 0.095).
    assert np.allclose(he.wrist_pose((0, 54 * d, -74 * d, -9 * d, 0))[:3, 3], [0.199, 0, 0.095], atol=0.004)
    # The roll turns the gripper about the wrist's x and leaves the wrist link alone.
    a, b = he.wrist_pose((0, 1, -1, 0, 0.7)), he.wrist_pose((0, 1, -1, 0, 0.7), mount="gripper")
    assert np.allclose(a[:3, 3], b[:3, 3]) and np.allclose(a[:3, 0], b[:3, 0]) and not np.allclose(a[:3, 1], b[:3, 1])


def test_it_reads_the_takes_joint_states(tmp_path):
    log = tmp_path / "robothost.jlog"
    log.write_text("JSES|1|robothost|1000000000|CLOCK_MONOTONIC|s\n"
                   "FR|10|1|10|2000000000|0|0|1:1:0.1;2:1:1.0;3:1:-1.5;4:1:0.5;5:1:0;10:1:0.2\n"
                   "FR|11|2|11|2020000000|0|0|1:1:0.1;2:0:1.0;3:1:-1.5;4:1:0.5;5:1:0\n"  # proximal not sensed: skipped
                   "JC|12|12|3|0|A|1:0.1:1\n"
                   "FR|13|3|13|2040000000|0|0|1:1:0.2;2:1:1.1;3:1:-1.4;4:1:0.6;5:1:0.1\n"
                   "END|4|0|x\n", encoding="utf-8")
    states = he.read_joint_states(str(tmp_path))
    assert [round(t, 3) for t, _ in states] == [2.0, 2.04]
    assert np.allclose(states[1][1], [0.2, 1.1, -1.4, 0.6, 0.1])


def test_holds_are_the_still_spans_and_frames_must_be_exposed_inside_them():
    rng = np.random.default_rng(1)
    a, b = np.array([0, 1.0, -1.5, 0.5, 0]), np.array([0.3, 1.1, -1.4, 0.3, 0])
    states, t = [], 0.0
    for seg, dur in (("hold a", 2.0), ("ramp", 1.0), ("hold b", 2.0), ("ramp back", 1.0), ("short", 0.4), ("ramp", 1.0)):
        for _ in range(int(dur * 48)):
            u = (t % 1.0)
            j = {"hold a": a, "hold b": b, "short": a}.get(seg)
            if j is None:
                j = a + (b - a) * u if seg != "ramp back" else b + (a - b) * u
            states.append((t, j + rng.normal(0, 0.0004, 5)))
            t += 1 / 48
    holds = he.find_holds(states, min_hold=0.8)
    assert len(holds) == 2
    assert holds[0][0] < 0.05 and abs(holds[0][1] - 2.0) < 0.1 and np.allclose(holds[0][2], a, atol=0.002)
    assert abs(holds[1][0] - 3.0) < 0.1 and np.allclose(holds[1][2], b, atol=0.002)
    # A camera without a global timestamp: only frames whose callback is at least the latency into the hold count.
    rows = [{"file": f"color/{k:06d}.jpg", "host_mono_ns": str(int((0.2 * k) * 1e9)), "global_ts_us": "0", "host_realtime_ns": "0"} for k in range(30)]
    picked = he.frames_in_holds(he.frame_windows(rows, latency=0.5), holds)
    times = [0.2 * int(f[6:12]) for _, f in picked]
    assert all(h0 + 0.5 <= tt <= h1 for (k, f), tt in zip(picked, times) for h0, h1 in [(holds[k][0], holds[k][1])])
    assert 10 <= len(picked) <= 16


def test_holds_survive_the_servos_counts_flicker_and_settling():
    # The real arm reads in 0.24-degree counts, and within a 1.5 s hold its reading flickers between neighbouring counts
    # and creeps by two as the servo settles (the 2026-12-03 takes, where 0.003 rad found no hold at all). Neither may
    # break a hold; the move between two holds must.
    q = he.SERVO_COUNT_RAD
    rng = np.random.default_rng(3)
    a, b = np.array([0, 1.0, -1.5, 0.5, 0]), np.array([0.3, 1.1, -1.4, 0.3, 0])
    states, t = [], 0.0
    for seg, dur in (("hold a", 1.5), ("ramp", 1.0), ("hold b", 1.5)):
        n = int(dur * 48)
        for i in range(n):
            if seg == "ramp":
                j = a + (b - a) * (i / n)
            else:
                settle = 2 * q * min(1.0, i / 24)  # two counts over the hold's first 0.5 s
                j = (a if seg == "hold a" else b) + settle + rng.choice([-1, 0, 1], 5) * q
            states.append((t, np.round(j / q) * q))
            t += 1 / 48
    holds = he.find_holds(states, min_hold=0.8)
    assert len(holds) == 2
    assert np.allclose(holds[0][2], a, atol=3 * q) and np.allclose(holds[1][2], b, atol=3 * q)
    assert holds[0][1] < 1.6 and holds[1][0] > 2.4  # the move (1.5-2.5 s) is in neither
    assert he.find_holds(states, min_hold=0.8, tol=0.003) == []  # the old tolerance: under one count


def synthetic_views(X, B, joint_noise_deg=0.0, pixel_noise=0.0, seed=7, placements=(0.0,)):
    """The handeye viewpoints swept once per board placement (the board turned about the base axis by each azimuth, in
    degrees, and the sweep with it), each view with its PnP pose of the board and its placement's index."""
    board = he.load_board(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "charuco-board.json"))
    corners = board.getChessboardCorners().astype(np.float64)
    K = np.array([[674.0, 0, 640.0], [0, 674.0, 360.0], [0, 0, 1]])
    dist = np.zeros(8)
    rng = np.random.default_rng(seed)
    d = math.pi / 180
    views = []
    for k, az in enumerate(placements):
        Bk = he.transform(he.rot_axis((0, 0, 1), az * d)) @ B
        for yaw, prox, dst, wr in HANDEYE_VIEWPOINTS:
            q = np.array([yaw + az, prox, dst, wr, 0.0]) * d
            T_cam_board = he.inv(he.wrist_pose(q) @ X) @ Bk
            pts = he.project(T_cam_board, corners, K, dist)
            inside = (pts[:, 0] > 0) & (pts[:, 0] < 1280) & (pts[:, 1] > 0) & (pts[:, 1] < 720)
            assert inside.sum() >= 30, "the board should be in view of every viewpoint"
            noisy = pts[inside] + rng.normal(0, pixel_noise, (int(inside.sum()), 2))
            est = he.pose_from_points(corners[inside], noisy, K, dist)
            q_seen = q + np.r_[rng.normal(0, joint_noise_deg * d, 4), 0.0]
            views.append((he.wrist_pose(q_seen), corners[inside], noisy, est[0], k))
    return views, K, dist


def test_the_solve_recovers_a_known_mount_exactly_without_noise():
    X = twin_mount() @ he.transform(he.rot_axis((0.3, 1, 0.2), math.radians(2.0)), (0.005, -0.003, 0.004))
    B = board_in_base()
    for placements in ((0.0,), (0.0, 45.0, -45.0)):
        views, K, dist = synthetic_views(X, B, placements=placements)
        Xe, Bs, rms, keep = he.solve(views, K, dist)
        rot, mm = he.pose_error(X, Xe)
        assert rot < 0.01 and mm < 0.05, (placements, rot, mm)
        assert len(Bs) == len(placements) and he.pose_error(B, Bs[0])[1] < 0.05
        assert max(rms) < 0.01 and len(keep) == len(views)


def noisy_errors(placements, joint_noise_deg=0.3, pixel_noise=0.3, seeds=6):
    X = twin_mount() @ he.transform(he.rot_axis((0, 0.2, 1), math.radians(-3.0)), (-0.004, 0.006, 0.002))
    errs = []
    for seed in range(seeds):
        views, K, dist = synthetic_views(X, board_in_base(), joint_noise_deg, pixel_noise, seed, placements)
        errs.append(he.pose_error(X, he.solve(views, K, dist)[0]))
    return np.array(errs)


def test_servo_error_dominates_and_bounds_what_a_sweep_can_give():
    """What the sweep can give (the numbers go to the run-sheet). The servos' reading error, 0.3 deg per joint per pose
    (they read about 0.24 deg a step), dominates: 0.3 px corner noise alone costs under 0.1 deg and 1 mm, the servo error
    about 1.5 deg and 13 mm at the median over sweeps. The arm turns the camera about two axes only (the base yaw and the
    summed pitch), so three placements of the board (ahead and +-45 deg) cut the worst case, not the median. The result
    is an initialisation for registering the wrist camera's depth to the Femto Bolts' static scene, not a final pose."""
    pixels_only = noisy_errors((0.0,), joint_noise_deg=0.0)
    assert pixels_only[:, 0].max() < 0.1 and pixels_only[:, 1].max() < 1.0, pixels_only
    one, three = noisy_errors((0.0,)), noisy_errors((0.0, 45.0, -45.0))
    print(f"one placement:    median {np.median(one[:, 0]):.2f} deg {np.median(one[:, 1]):.1f} mm, worst {one[:, 0].max():.2f} deg {one[:, 1].max():.1f} mm")
    print(f"three placements: median {np.median(three[:, 0]):.2f} deg {np.median(three[:, 1]):.1f} mm, worst {three[:, 0].max():.2f} deg {three[:, 1].max():.1f} mm")
    assert three[:, 0].max() <= one[:, 0].max() and three[:, 1].max() <= one[:, 1].max()
    for errs in (one, three):
        assert np.median(errs[:, 0]) < 2.5 and np.median(errs[:, 1]) < 20.0, errs
