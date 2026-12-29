"""The made-up scenes' cameras, times and files (scan_sets rig, timeline, errors, writer), on a small made-up recording:
what the scan's own reader gets out of the files must be what the generator meant."""

import json
import os

import numpy as np
import pytest

from scan_sets import errors as E
from scan_sets import timeline as TL
from scan_sets.rig import FEMTO_MODES, SCENE, load_rig
from scan_sets.writer import Writer

ADDRESS = "address-of-a-host"
T0, WALL = 4_440_000_000_000, 1_797_793_000_000_000_000
HEAD = "seq,sdk_index,device_ts_us,system_ts_us,global_ts_us,host_mono_ns,host_realtime_ns,bytes,file,note\n"


def index(path, t_ns, ext, femto=True):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    s = os.path.basename(path)[6:-4]
    with open(path, "w") as f:
        f.write(HEAD)
        for k, t in enumerate(t_ns):
            mono, off = t + 400_000_000 + k * 1000, WALL + 37 * k
            us = (t + off) // 1000
            f.write(f"{k},{k},{us},{us},{us if femto else 0},{mono},{mono + off},9,{s}/{k:06d}.{ext},\n")


@pytest.fixture(scope="module")
def data(tmp_path_factory):
    """A recording of 4 s with the names of the real one."""
    root = tmp_path_factory.mktemp("data")
    n = TL.SWEEPS["real-20261220"]
    for r, start in (("still", T0 - 60_000_000_000), ("sweep", T0 - 2_000_000_000)):
        for i, side in enumerate(("left", "right")):
            for j, (s, ext) in enumerate((("depth", "png"), ("color", "jpg"))):
                t = [start + 200_000_000 * k + 31_000_000 * i + 3_000_000 * j + 777 * k for k in range(6 if r == "still" else 40)]
                index(root / "rec" / n[r] / side / f"index_{s}.csv", t, ext)
    (root / "rec" / n["still"] / "joints.txt").write_text(f"joint observer: 9 frames from {ADDRESS}\n motor sensed last min max\n" + "".join(
        f"{m} yes {v} 0 0\n" for m, v in zip(TL.MOTORS, (0.0168, 1.5876, -1.4095, -2.0064, 0.0922, 0.0057))))
    take = root / "takes" / n["take"]
    take.mkdir(parents=True)
    lines = [f"JSES|1|robothost|1000000000|CLOCK_MONOTONIC|{n['take']}", f"RI|{T0 - 1000}|1:1:490", f"SS|{T0}|{ADDRESS}:5"]
    for k in range(200):
        t = T0 + 20_000_000 * k
        q = [0.3 * np.sin(k / 30 + m) for m in range(6)]
        lines.append(f"FR|{t + 2_000_000}|{k}|{t}|{t}|1|1|" + ";".join(f"{m}:1:{v:.8f}" for m, v in zip(TL.MOTORS, q)))
    (take / "robothost.jlog").write_text("\n".join(lines) + "\n")
    (take / "robot-profile.json").write_text("{}\n")
    vf = [f"VF|{T0 + 33_000_000 * k + 9}|{k}|{T0 + 33_000_000 * k}||front.rgb:{12 + 14 * k}:10" for k in range(60)]
    (take / "camera.jlog").write_text("JSES|1|camera|1000000000|CLOCK_MONOTONIC|x\nCM|front|640|360\n" + "\n".join(vf) + "\n")
    index(root / "arm" / "index_depth.csv", [T0 - 3_600_000_000_000 + 200_000_000 * k for k in range(40)], "png", femto=False)
    return str(root)


def timeline(data, e, seed=3, **kw):
    return TL.real_timeline(e, seed, root=data, arm_index=os.path.join(data, "arm", "index_depth.csv"), **kw)


@pytest.fixture(scope="module")
def scene(data, tmp_path_factory):
    e = E.draw("1220", 3)
    rig, lines, out = load_rig(), timeline(data, e), str(tmp_path_factory.mktemp("scene"))
    w = Writer(out, rig, lines, e, root=data)
    for (r, cam), s in lines.items():
        for k in reversed(range(len(s.t))):
            w.put_bytes(r, cam, k, b"%s %s %d" % (r.encode(), cam.encode(), k))
    w.close()
    return out, rig, lines, e


def test_lens_and_rays_undo_each_other():
    for mode in FEMTO_MODES:
        for name, c in load_rig(femto_mode=mode).items():
            rays = c.rays()
            w, h = c.size
            assert rays.shape == (h, w, 3)
            ok = np.isfinite(rays[..., 0])
            assert ok.mean() > 0.998, name  # the wide mode's outermost corners see nothing
            grid = np.stack(np.meshgrid(np.arange(w), np.arange(h)), -1)
            assert np.abs(c.project(rays[ok]) - grid[ok]).max() < 0.01, name


def test_every_camera_place_is_a_true_rotation():
    for places in ("floor-tripods", "1215", "1218", "1220"):
        for name, c in load_rig(places, "wfov_binned", 10.0, 2.0, 3).items():
            R = c.T_parent_cam[:3, :3]
            assert np.abs(R @ R.T - np.eye(3)).max() < 1e-9 and np.linalg.det(R) > 0, (places, name)  # the scan refuses 1e-4


def test_a_seed_draws_the_same_errors_in_the_asked_sizes():
    for seed in range(20):
        e = E.draw("1220", seed)
        assert json.dumps(e.as_dict(load_rig())) == json.dumps(E.draw("1220", seed).as_dict(load_rig()))
        M = np.linalg.inv(e.moves["right_color"]) @ e.moves["left_color"]
        angle = np.degrees(np.arccos((np.trace(M[:3, :3]) - 1) / 2))
        assert 0.8 * 4.1 <= angle <= 1.2 * 4.1 and 17.6 <= 1e3 * np.linalg.norm(M[:3, :3] @ SCENE + M[:3, 3] - SCENE) <= 26.4
        assert 0 < abs(np.degrees(e.joint_offsets)).max() <= 0.7
        rig, true = load_rig(), e.true_rig(load_rig())
        told = e.told(true)
        a, b = rig["arm_color"].T_parent_cam, true["arm_color"].T_parent_cam
        angle = np.degrees(np.arccos((np.trace(a[:3, :3].T @ b[:3, :3]) - 1) / 2))
        assert 4.4 <= angle <= 6.6 and 4 <= 1e3 * np.linalg.norm(a[:3, 3] - b[:3, 3]) <= 6
        for n, c in true.items():  # the scan's own mount is told, and the two lenses stay one body
            if n not in ("left_depth", "right_depth"):
                assert np.allclose(told[n], rig[n].T_parent_cam if c.parent != "base" else e.moves[n] @ c.T_parent_cam)
        assert np.allclose(np.linalg.inv(a) @ rig["arm_depth"].T_parent_cam, np.linalg.inv(b) @ true["arm_depth"].T_parent_cam)
    assert E.draw("1220", 1).clock_s != E.draw("1220", 2).clock_s
    none = E.draw("none", 5)
    assert not none.joint_offsets.any() and not any(none.clock_s.values()) and not none.play_at([1.0]).any()
    assert all(np.allclose(m, np.eye(4), atol=0) for m in none.moves.values())
    with pytest.raises(ValueError):
        E.draw("1220", 1, femto=3)


def test_play_hangs_behind_the_motion():
    e = E.draw("none", 0, backlash_deg=0.3)
    t = np.linspace(0, 10, 1001)
    q = np.repeat(np.where(t < 5, t, 10 - t)[:, None] * 0.1, 6, 1)
    p = np.degrees(e.play_at([4.9, 9.9], TL.Readings(t, q)))[:, :5]
    assert np.allclose(p[0], -0.3) and np.allclose(p[1], 0.3)


def test_the_real_file_of_20_december_is_told_exactly():
    from scan_sets.rig import numbers

    e, told = E.draw("real-1220"), numbers()["told"]["1220"]
    for name, T in e.told(load_rig("1220")).items():
        if not name.startswith("arm"):
            side, s = name.split("_")
            assert np.abs(T - told[side][s]).max() < 1e-12
    rig = load_rig("1220")
    true = e.true_rig(rig)
    D = np.linalg.inv(true["arm_color"].T_parent_cam) @ rig["arm_color"].T_parent_cam
    assert np.allclose(D[:3, 3] * 1e3, E.MOUNT_1220[3:]) and np.isclose(np.degrees(np.arccos((np.trace(D[:3, :3]) - 1) / 2)), np.linalg.norm(E.MOUNT_1220[:3]))
    both = [np.linalg.inv(r["arm_color"].T_parent_cam) @ r["arm_depth"].T_parent_cam for r in (rig, true)]
    assert np.allclose(*both) and not e.joint_offsets.any()      # the camera is one body, and the arm stands as it reads


def test_the_arm_camera_of_3_december_is_told_exactly_and_is_the_factorys(data, tmp_path):
    from scan_sets.rig import numbers

    e, told, plain = E.draw("1203", 3), numbers()["told"]["1203"]["arm"], load_rig()
    rig = e.true_rig(plain)
    w = Writer(str(tmp_path / "s"), rig, timeline(data, e), e, root=data)
    c = w.calib()
    d = c["cameras"]["wrist"]
    for s in ("color", "depth"):
        assert np.abs(np.array(d["streams"][s]["pose"]["T_link_cam"]) - told[s]).max() < 1e-12
    assert [d["streams"]["depth"]["depth_bias"][k] for k in ("s", "a_m")] == told["bias"] and d["T_color_depth"] == told["T_color_depth"]
    assert list(c["joint_offsets_deg"].values()) == told["joint_offsets_deg"] and np.allclose(np.degrees(e.joint_offsets), told["joint_offsets_deg"])
    true = np.linalg.inv(rig["arm_color"].T_parent_cam) @ rig["arm_depth"].T_parent_cam
    assert np.abs(true - numbers()["cameras"]["arm"]["T_color_depth"]).max() < 1e-6 and rig["arm_depth"].bias == (1.0, 0.0)
    off = np.linalg.inv(np.array(told["depth"])) @ rig["arm_depth"].T_parent_cam
    assert 0.010 < abs(off[2, 3]) < 0.0125  # along its view
    assert all(np.allclose(e.told(rig)[n], plain[n].T_parent_cam) for n in rig if n.startswith(("left_c", "right_c")))


def test_each_femtos_depth_leans_against_its_colour_and_the_scan_is_not_told():
    """The table's plane as the scan reads it when it knows both colour cameras' places exactly."""
    from scan_sets.rig import numbers

    def lean(rig, told, side):  # what stands level, as this camera's depth shows it
        return (told[f"{side}_depth"] @ np.linalg.inv(rig[f"{side}_depth"].T_parent_cam))[:3, 2]

    for places, low, high in (("1220", 0.80, 0.88), ("1215", 0.72, 0.84), ("floor-tripods", 0.05, 1.6)):
        apart = []
        for seed in range(12 if places == "floor-tripods" else 1):
            rig, e = load_rig(places, seed=seed), E.draw("none", seed)
            told = e.told(rig)
            for side in ("left", "right"):
                F = np.linalg.inv(told[f"{side}_color"]) @ told[f"{side}_depth"]
                assert np.abs(F - np.array(numbers()["cameras"][side]["T_color_depth"])).max() < 2e-4
            apart.append(np.degrees(np.arccos(np.clip(lean(rig, told, "left") @ lean(rig, told, "right"), -1, 1))))
        assert low < np.median(apart) < high and min(apart) > low / 2, (places, apart)


def test_clocks_shift_by_scene_and_pictures_far_from_the_joint_log_are_left_out(data):
    e = E.draw("none")
    a, b, plain = timeline(data, e, 1), timeline(data, e, 2), timeline(data, e, 1, shift=False)
    k = ("still", "left_depth")
    shift = a[k].t - plain[k].t
    assert 0 < shift[0] < 0.2 and np.ptp(shift) < 1e-6 and np.allclose(a["still", "left_color"].t - plain["still", "left_color"].t, shift[0])
    assert abs(b[k].t[0] - a[k].t[0]) > 1e-3 and abs((a["still", "right_depth"].t - plain["still", "right_depth"].t)[0] - shift[0]) > 1e-3
    t = plain["sweep", "left_depth"].t
    assert len(t) < 40 and T0 / 1e9 - 1 <= t[0] < T0 / 1e9 - 0.8
    assert np.array_equal(timeline(data, e, 1, thin=3)[k].t, a[k].t[::3])


def test_the_scan_reads_the_times_and_joints_that_were_meant(scene):
    pytest.importorskip("cv2")
    from scan_sets.rig import recon_path

    recon_path()
    from teleop_recon import calib_io, recording as R

    out, rig, lines, e = scene
    told = calib_io.load_rig(os.path.join(out, "calib.json"))
    names, takes = TL.SWEEPS["real-20261220"], os.path.join(out, "takes")
    jlog = R.find_jlog(os.path.join(out, "rec", names["sweep"]), takes)
    assert jlog and R.find_jlog(os.path.join(out, "rec", names["still"]), takes) is None
    J, still = R.Joints(jlog), R.ConstJoints(os.path.join(out, "rec", names["still"], "joints.txt"))
    for (r, cam), s in lines.items():
        body, kind = cam.split("_")
        c = told.cameras["wrist" if body == "arm" else body]
        clock, offset = (c.clock_depth, c.t_depth) if kind == "depth" else (c.clock_color, c.t_color)
        if r == "take":
            got, size = R.read_camerahost(os.path.dirname(jlog))
            assert size == (640, 360)
        else:
            got = R.read_index(os.path.join(out, "rec", names[r], "front" if body == "arm" else body), kind, clock)
        assert len(got) == len(s.t)
        t = got.t + offset + e.clock_s[cam]
        assert np.abs(t - s.t).max() < 2e-6, cam
        q = (still if r == "still" else J)(t)
        play = e.play_at(s.t, None if r == "still" else J)
        assert np.abs(s.q - e.joint_offsets - play - q).max() < 1e-4, cam
        k = len(s.t) - 1
        p = got.paths[k]
        data = open(p[0], "rb").read()[p[1]:p[1] + p[2]] if isinstance(p, tuple) else open(p, "rb").read()
        assert data == b"%s %s %d" % (r.encode(), cam.encode(), k)


def test_truth_beside_the_recording(scene):
    out, rig, lines, e = scene
    T = np.load(os.path.join(out, "truth", "frames.npz"))
    n = len(lines["still", "left_depth"].t) + len(lines["sweep", "left_depth"].t)
    assert T["left_depth_T_base_cam"].shape == (n, 4, 4) and T["left_depth_q"].shape == (n, 6) and len(T["left_depth_t"]) == n
    assert all(os.path.exists(os.path.join(out, str(p))) for p in T["left_depth_name"])
    assert str(T["front_color_name"][2]).endswith("take001/camera/front.rgb.frames#2")
    assert np.ptp(T["front_depth_T_base_cam"][:, 0, 3]) > 0.01  # the arm moves
    calib = json.load(open(os.path.join(out, "calib.json")))
    c = rig["left_color"]
    assert np.allclose(calib["cameras"]["left"]["streams"]["color"]["pose"]["T_base_cam"], e.told(rig)["left_color"])


def test_no_address_or_serial_number_in_any_file(scene):
    for d, _, files in os.walk(scene[0]):
        for f in files:
            assert ADDRESS.encode() not in open(os.path.join(d, f), "rb").read(), f


def test_a_missing_picture_is_an_error(data, tmp_path):
    e = E.draw("none")
    lines = {k: s for k, s in timeline(data, e).items() if k == ("still", "left_depth")}
    w = Writer(str(tmp_path), load_rig(), lines, e, root=data)
    w.put_bytes("still", "left_depth", 0, b"x")
    with pytest.raises(FileNotFoundError, match="5 of 6"):
        w.close()
    with pytest.raises(IndexError):
        w.put_bytes("still", "left_depth", 6, b"x")
    with pytest.raises(ValueError):
        w.put("still", "left_depth", 1, np.zeros((576, 640), np.uint8))


def test_depth_survives_and_the_jpegs_have_the_cameras_tables(data, tmp_path):
    Image = pytest.importorskip("PIL.Image")
    e, rig = E.draw("none"), load_rig()
    w = Writer(str(tmp_path), rig, timeline(data, e), e, root=data)
    d = np.random.default_rng(0).integers(0, 65535, (576, 640), np.uint16)
    w.put("still", "left_depth", 0, d)
    assert np.array_equal(np.array(Image.open(tmp_path / w._path("still", "left_depth", 0))).astype(np.uint16), d)
    w.put("take", "arm_color", 0, np.zeros((360, 640, 3), np.uint8))
    w.put("still", "left_color", 0, np.zeros((720, 1280, 3), np.uint8))
    arm, femto = (Image.open(tmp_path / w._path(*k, 0)) for k in (("take", "arm_color"), ("still", "left_color")))
    assert list(arm.quantization[0])[:8] == [5, 3, 3, 5, 9, 14, 18, 21] and list(femto.quantization[0])[:3] == [8, 6, 5]


def test_three_december_has_three_sweeps_each_with_its_own_joint_log(tmp_path):
    from scan_sets.rig import numbers, recon_path

    pytest.importorskip("cv2")
    recon_path()
    from teleop_recon import calib_io, recording as R

    day, root, out = TL.SWEEPS["real-20261203"], tmp_path / "data", str(tmp_path / "out")
    for i, r in enumerate(TL.recordings("real-20261203")):
        start = T0 + 600_000_000_000 * i
        for body, n in (("left", 1), ("right", 2), ("front", 3)):
            for s, ext in (("depth", "png"), ("color", "jpg")):
                index(root / "rec" / day[r] / body / f"index_{s}.csv", [start + 200_000_000 * k + n * 9_000_000 for k in range(8)], ext, femto=body != "front")
        take = root / "takes-1203" / day["takes"][r]
        take.mkdir(parents=True)
        rows = [f"FR|{start + 20_000_000 * k + 9}|{k}|{start + 20_000_000 * k}|{start + 20_000_000 * k}|1|1|" + ";".join(f"{m}:1:{i + k / 1000:.8f}" for m in TL.MOTORS) for k in range(100)]
        (take / "robothost.jlog").write_text("\n".join(["JSES|1|robothost|1000000000|CLOCK_MONOTONIC|x", f"RI|{start}|1:1:490", *rows]) + "\n")
        (take / "robot-profile.json").write_text("{}\n")
    e, rig = E.draw("real-1203", 1), load_rig("1203", "wfov_binned")
    lines = TL.real_timeline(e, 1, sweep="real-20261203", root=str(root))
    assert len(lines) == 18 and tuple(rig["arm_color"].size) == (1280, 720)
    w = Writer(out, rig, lines, e, "wfov_binned", "real-20261203", root=str(root))
    for (r, cam), s in lines.items():
        for k in range(len(s.t)):
            w.put_bytes(r, cam, k, b"x")
    w.close()
    told = calib_io.load_rig(os.path.join(out, "calib.json"))
    assert told.cameras["wrist"].color.K[0, 0] == pytest.approx(716.4552)
    wrong = np.degrees(e.joint_offsets) - numbers()["told"]["1203"]["arm"]["joint_offsets_deg"]
    assert np.allclose(wrong, E.JOINTS_1203)                    # the scan is not told this
    for i, r in enumerate(TL.recordings("real-20261203")):
        folder = os.path.join(out, "rec", day[r])
        J = R.Joints(R.find_jlog(folder, os.path.join(out, "takes")))
        for cam in ("left_depth", "right_color", "arm_color", "arm_depth"):
            body, kind = cam.split("_")
            c, s = told.cameras["wrist" if body == "arm" else body], lines[r, cam]
            clock, offset = (c.clock_depth, c.t_depth) if kind == "depth" else (c.clock_color, c.t_color)
            t = R.read_index(os.path.join(folder, "front" if body == "arm" else body), kind, clock).t + offset
            assert len(t) == len(s.t) and np.abs(t - s.t).max() < 2e-6, (r, cam)
            assert np.abs(s.q - e.joint_offsets - e.play_at(s.t, J) - J(t)).max() < 1e-4 and int(J(t)[0, 0] + 0.5) == i, (r, cam)


def test_a_still_recorded_again_has_other_clocks_and_the_same_calib(scene, data, tmp_path):
    out, rig, lines, e = scene
    again = timeline(data, e, again="moved-01a ")
    shift = {s: again["still", f"{s}_depth"].t[0] - lines["still", f"{s}_depth"].t[0] for s in ("left", "right")}
    assert all(shift.values()) and shift["left"] != shift["right"] and all(abs(v) < 0.2 for v in shift.values())
    w = Writer(str(tmp_path), rig, again, e, root=data, only=["still"])
    for (r, cam), s in again.items():
        for k in range(len(s.t) if r == "still" else 0):
            w.put_bytes(r, cam, k, b"x")
    w.close()
    assert (tmp_path / "calib.json").read_bytes() == open(os.path.join(out, "calib.json"), "rb").read()
    assert os.listdir(tmp_path / "rec") == [TL.SWEEPS["real-20261220"]["still"]] and not (tmp_path / "takes").exists()
