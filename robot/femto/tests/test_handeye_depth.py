"""handeye_depth.py on synthetic data: a table with a few boxes on it and the robot's chassis beside it, seen by a wrist
camera from the 2026-12-03 hand-eye takes' viewpoints, through joint readings in 0.24-degree counts with the shoulder
reading 7 degrees above the arm's true angle."""
import json
import math

import numpy as np
import pytest

import handeye_calibrate as he
import handeye_depth as hd

cv2 = pytest.importorskip("cv2")

# Viewpoints from the three 2026-12-03 hand-eye takes (their holds' readings, degrees: yaw, proximal, distal, wrist):
# the high, middle and low rings and the start pose.
VIEWPOINTS = [
    (-13.7, 96.2, -24.2, -81.1), (-1.4, 96.2, -24.2, -81.1), (-1.4, 96.2, -24.2, -78.0), (13.4, 96.2, -24.2, -82.6),
    (29.0, 95.5, -23.5, -80.2), (43.4, 95.5, -23.5, -80.2), (58.1, 95.5, -23.5, -82.8), (-31.4, 95.5, -23.5, -85.4),
    (-36.5, 95.5, -23.5, -80.6), (13.4, 93.8, -101.3, -5.5), (1.2, 93.8, -101.5, 0.5), (1.0, 93.8, -101.5, -7.9),
    (-14.2, 93.8, -101.5, -4.6), (46.1, 92.2, -101.5, -6.0), (-29.0, 93.1, -100.8, -0.7), (-37.0, 93.1, -100.8, -4.8),
    (-14.4, 64.3, -94.1, 9.8), (-1.4, 57.4, -93.8, 21.4), (-1.4, 57.4, -93.8, 13.4), (13.9, 61.9, -93.8, 11.5),
    (36.5, 73.4, -86.4, -5.5), (-30.7, 69.8, -91.0, -0.7), (-0.2, 59.0, -92.9, 30.5),
]
COUNT = math.radians(0.24)
TABLE_Z = -0.179
PROX_OFFSET = math.radians(-7.0)
# The depth camera as fitted on 2026-12-03, roughly: 12 cm ahead of the wrist, 2 cm right, 8.5 cm up, looking 73 degrees
# below the link with the image's top toward the wrist.
TRUE_MOUNT = hd.mount_from_terms((0.12, -0.02, 0.085), 73.0, 1.0, 178.0)
# The scene, base frame, metres: the chassis around the arm's base and three boxes on the table.
BOXES = [(np.array([-0.30, -0.13, TABLE_Z]), np.array([0.07, 0.13, -0.03])),
         (np.array([0.27, 0.07, TABLE_Z]), np.array([0.33, 0.13, TABLE_Z + 0.04])),
         (np.array([0.33, -0.16, TABLE_Z]), np.array([0.41, -0.12, TABLE_Z + 0.06])),
         (np.array([0.18, -0.05, TABLE_Z]), np.array([0.22, 0.02, TABLE_Z + 0.025]))]
# The DaBai's depth intrinsics (1024x768) at 1/8 scale.
K8 = np.array([[613.907776 / 8, 0, 497.81662 / 8], [0, 613.907776 / 8, 384.375061 / 8], [0, 0, 1.0]])
SIZE8 = (128, 96)


def readings(viewpoint):
    """The joint-state readings of a viewpoint: whole servo counts, roll 0."""
    j = np.radians(np.r_[viewpoint, 0.0])
    return np.round(j / COUNT) * COUNT


def true_pose(reading, X=TRUE_MOUNT, offset=PROX_OFFSET):
    return hd.wrist_pose(reading, (offset, 0.0)) @ X


def render(C, K=K8, size=SIZE8):
    """Depth (m, 0 where nothing) of the table and the boxes from camera pose C (base <- camera)."""
    w, h = size
    u, v = np.meshgrid(np.arange(w, dtype=float), np.arange(h, dtype=float))
    rays = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u)], -1).reshape(-1, 3)
    d = rays @ C[:3, :3].T
    o = C[:3, 3]
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (TABLE_Z - o[2]) / d[:, 2]
        t = np.where(t > 0, t, np.inf)
        for lo, hi in BOXES:
            t1, t2 = (lo - o) / d, (hi - o) / d
            tmin, tmax = np.max(np.minimum(t1, t2), axis=1), np.min(np.maximum(t1, t2), axis=1)
            hit = (tmax >= tmin) & (tmin > 0) & (tmin < t)
            t = np.where(hit, tmin, t)
    return np.where(np.isfinite(t), t, 0.0).reshape(h, w)


def test_mount_terms_round_trip_and_the_twins_mount():
    X = hd.mount_from_terms((0.12, -0.02, 0.085), 73.0, 1.0, 178.0)
    m = hd.mount_terms(X)
    assert m["position_m"] == [0.12, -0.02, 0.085]
    assert m["looks_below_link_deg"] == pytest.approx(73.0, abs=0.01)
    assert m["turned_toward_link_y_deg"] == pytest.approx(1.0, abs=0.01)
    assert m["image_top_from_link_x_deg"] == pytest.approx(178.0, abs=0.1)
    assert np.allclose(X[:3, :3].T @ X[:3, :3], np.eye(3)) and np.linalg.det(X[:3, :3]) == pytest.approx(1.0)
    # The twin's wrist camera (tests/test_handeye_calibrate.py): 20.6 degrees down, the image's top toward the link's +x.
    p = math.atan2(0.06, 0.16)
    twin = he.transform(np.column_stack([[0.0, -1.0, 0.0], [-math.sin(p), 0.0, -math.cos(p)], [math.cos(p), 0.0, -math.sin(p)]]), (0.10, 0.0, 0.05))
    t = hd.mount_terms(twin)
    assert t["looks_below_link_deg"] == pytest.approx(math.degrees(p), abs=0.01)
    assert t["image_top_from_link_x_deg"] == pytest.approx(0.0, abs=0.1)


def test_median_depth_drops_a_frame_exposed_during_the_move():
    rng = np.random.default_rng(1)
    still = 0.4 + rng.normal(0, 0.0005, (4, 48, 64))
    moved = still[0] + 0.012
    blank = np.zeros((48, 64))
    depth, n = hd.median_depth([still[0], still[1], moved, still[2], blank])
    assert n == 3
    assert abs(float(np.median(depth)) - 0.4) < 0.001
    one, n1 = hd.median_depth([still[3]])
    assert n1 == 1 and np.allclose(one, still[3].astype(np.float32))


def test_fit_plane_finds_the_table_among_outliers():
    rng = np.random.default_rng(2)
    n = np.array([0.05, -0.1, -1.0])
    n /= np.linalg.norm(n)
    d = 0.35
    pts = rng.uniform(-0.2, 0.2, (4000, 3))
    pts -= np.outer(pts @ n + d, n)
    pts += rng.normal(0, 0.0005, pts.shape)
    pts[:500] = rng.uniform(-0.2, 0.2, (500, 3)) + np.array([0, 0, 0.2])
    nf, df, frac = hd.fit_plane(pts, rng)
    assert math.degrees(math.acos(min(1.0, abs(float(nf @ n))))) < 0.2
    assert abs(df - d) < 0.001 and 0.8 < frac < 0.95


def test_the_table_solve_recovers_the_mount_and_the_shoulders_offset():
    """From each viewpoint's table plane alone (0.2-degree normals, 0.5 mm distances), with the table tilted 1.2 degrees."""
    rng = np.random.default_rng(3)
    nb = np.array([0.015, -0.015, 1.0])
    nb /= np.linalg.norm(nb)
    h = TABLE_Z * nb[2]
    obs = []
    for vp in VIEWPOINTS:
        r = readings(vp)
        C = true_pose(r)
        nc = C[:3, :3].T @ nb
        nc = (nc + rng.normal(0, math.radians(0.2), 3))
        nc /= np.linalg.norm(nc)
        obs.append((r, nc, float(nb @ C[:3, 3] - h) + rng.normal(0, 0.0005)))
    res = hd.solve_table(obs, hd.initial_mount(obs, hd.INIT_POSITION), ("prox",), 0.03, TABLE_Z)
    assert math.degrees(res["offsets"][0]) == pytest.approx(-7.0, abs=0.7)
    rot = math.degrees(np.linalg.norm(he.rotvec(res["X"][:3, :3].T @ TRUE_MOUNT[:3, :3])))
    assert rot < 1.0
    assert abs(res["X"][0, 3] - 0.12) < 0.015 and abs(res["X"][2, 3] - 0.085) < 0.01
    assert res["table_z"] == pytest.approx(TABLE_Z, abs=0.005)
    # The joints taken at their word, no mount explains the planes: the residuals say so.
    rigid = hd.solve_table(obs, hd.initial_mount(obs, hd.INIT_POSITION), (), 0.03, TABLE_Z)
    assert np.median(np.abs(rigid["residual_distance_mm"])) > 3 * np.median(np.abs(res["residual_distance_mm"]))


def test_the_registration_recovers_the_mount_across_its_axis():
    """Depth rendered from every viewpoint (0.5 mm noise); the start 1.5 degrees and 1.5 cm off across the axis."""
    rng = np.random.default_rng(4)
    holds = []
    for vp in VIEWPOINTS:
        r = readings(vp)
        depth = render(true_pose(r))
        depth = np.where(depth > 0, depth + rng.normal(0, 0.0005, depth.shape), 0.0)
        holds.append(hd.HoldCloud(r, depth, K8, step=1, sample=2, smooth=3, r=2))
    start = TRUE_MOUNT @ hd.exp_se3(np.array([math.radians(1.0), math.radians(-0.8), math.radians(1.2), 0.012, -0.009, 0.0]))
    pairs = hd.choose_pairs(holds, start, (PROX_OFFSET, 0.0), partners=10)
    assert len(pairs) > 100
    X, off, k, info = hd.register(holds, pairs, start, (PROX_OFFSET, 0.0), 1.0, free=())
    rot, tr = he.pose_error(TRUE_MOUNT, X)
    assert rot < 0.5 and tr < 4.0, (rot, tr)
    assert info["median_abs_mm"] < 1.5
    # The camera's position along its axis is where it started (held).
    assert abs(float((X[:3, 3] - start[:3, 3]) @ start[:3, 2])) < 1e-3


def test_the_colour_step_recovers_the_twist_and_the_shifts():
    """Table points seen in pairs of holds (0.5 px noise), lifted onto each hold's table plane; the start twisted 3
    degrees and shifted 2 cm across the axis."""
    rng = np.random.default_rng(5)
    T_cd = he.transform(he.rot_axis((0, 1, 0), math.radians(0.2)), (-0.0127, 0.0, -0.001))
    T_dc = he.inv(T_cd)
    Xc = TRUE_MOUNT @ T_dc
    joints = [readings(vp) for vp in VIEWPOINTS]
    Cs = [true_pose(r, Xc) for r in joints]
    pts = np.c_[rng.uniform(0.05, 0.6, 3000), rng.uniform(-0.45, 0.45, 3000), np.full(3000, TABLE_Z)]
    up = np.array([0.0, 0.0, 1.0])
    seen = []
    for C in Cs:
        pc = (pts - C[:3, 3]) @ C[:3, :3]
        uv = pc[:, :2] / pc[:, 2:3]
        ok = (pc[:, 2] > 0.05) & (np.abs(uv[:, 0]) < 0.8) & (np.abs(uv[:, 1]) < 0.45)
        uv = uv + rng.normal(0, 0.5 / 716.0, uv.shape)
        n = C[:3, :3].T @ up
        seen.append((ok, uv, n, float(-(n @ (C[:3, :3].T @ (np.array([0, 0, TABLE_Z]) - C[:3, 3]))))))
    idx_i, idx_j, P_i, P_j = [], [], [], []
    for i in range(len(Cs)):
        for j in range(i + 1, len(Cs)):
            both = np.nonzero(seen[i][0] & seen[j][0])[0][:60]
            if len(both) < 10:
                continue
            idx_i.append(np.full(len(both), i))
            idx_j.append(np.full(len(both), j))
            P_i.append(hd.lift_to_plane(seen[i][1][both], seen[i][2], seen[i][3]))
            P_j.append(hd.lift_to_plane(seen[j][1][both], seen[j][2], seen[j][3]))
    idx_i, idx_j, P_i, P_j = np.concatenate(idx_i), np.concatenate(idx_j), np.vstack(P_i), np.vstack(P_j)
    start = TRUE_MOUNT @ hd.exp_se3(np.array([0.0, 0.0, math.radians(3.0), 0.015, -0.013, 0.0]))
    X, d, keep = hd.solve_across_axis(joints, idx_i, idx_j, P_i, P_j, start, (PROX_OFFSET, 0.0), T_dc)
    rot, tr = he.pose_error(TRUE_MOUNT, X)
    assert rot < 0.2 and tr < 2.0, (rot, tr)
    assert keep.mean() > 0.95 and np.median(d) < 0.001


def test_color_from_depth_reads_femto_records_extrinsics(tmp_path):
    rot = he.rot_axis((0, 0, 1), math.radians(0.5))
    cal = {"extrinsics": {"depth_to_color": {"rot": rot.ravel().tolist(), "trans_mm": [-12.7377386, -0.0215006154, -1.00674248]}}}
    p = tmp_path / "calibration.json"
    p.write_text(json.dumps(cal), encoding="utf-8")
    T = hd.color_from_depth(str(p))
    assert np.allclose(T[:3, :3], rot) and np.allclose(T[:3, 3], [-0.0127377386, -0.0000215006154, -0.00100674248])
