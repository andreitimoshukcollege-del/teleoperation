"""The state a build keeps for the second pass (teleop_recon.second.state): what goes in comes out, and a bad file is named as one."""
import datetime
import types
import zipfile

import cv2
import numpy as np
import pytest

from teleop_recon.prim import PinView
from teleop_recon.second import state

K = np.array([[100.0, 0, 40], [0, 100.0, 30], [0, 0, 1]])


def made_up(arm=True):
    """What save() reads of a build: two seeds, one fixed picture and one of the arm's."""
    rng = np.random.default_rng(0)
    seeds = [types.SimpleNamespace(id=i, P=rng.random((200, 3)), centre=np.full(3, float(i))) for i in range(2)]
    mask = rng.random((60, 80)) > 0.5
    depth = rng.random((60, 80)).astype(np.float32) + 0.5
    pin = PinView("left plate", "left", K, np.eye(4), 80, 60)
    view = dict(name="left plate", group="left", K=K, T=np.eye(4), w=80, h=60, plate=True, valid=mask, img=np.full((60, 80, 3), (200, 90, 10), np.uint8),
                scene_depth=np.where(mask, depth, np.nan), near="not kept")
    other = dict(view, name="wrist k0", group="wrist", plate=False, when=(1.0, 2.0), scene_depth=None)
    build = types.SimpleNamespace(
        seeds=seeds, plane=(np.array([0, 0, 1.0]), 0.0), median_depth={"left": (pin, depth)}, held_depth={}, view_list=[view, other],
        results={0: dict(accepted=True, describe="box", res="a large thing"), 1: dict(keep="hull", why="so")}, stacks=[("whole", ["masks"], {0, 1})],
        arm_kept=(K, [(np.eye(4) * (k + 1), depth + k) for k in range(5)]) if arm else None, arm_sure=[True] * 5 if arm else None, V=rng.random((300, 3)), F=np.arange(300).reshape(-1, 3),
        scan_id="2026-12-20-2141", built=datetime.datetime.fromtimestamp(1797363095.123, datetime.timezone.utc),
        fit_inputs=lambda s: ([(pin, mask, ~mask)], ["depth"], np.eye(4) * s.id))
    return build, mask, depth


def without_the_mark(path):
    """Makes the state at path one of an older version, which didn't say which of the arm's frames were checked."""
    s = state.State(path)
    entries = {n[2:]: s.get(n[2:]) for n in s._names if n.startswith("t/")}
    del entries["arm"]["sure"]
    w = state._Writer(path)
    with w.zip:
        for n, x in entries.items():
            w.put(n, x)


def test_what_goes_in_comes_out(tmp_path):
    build, mask, depth = made_up()
    state.save(tmp_path / "a.state", build)
    assert [p.name for p in tmp_path.iterdir()] == ["a.state"]          # nothing half written stays beside it
    s = state.State(tmp_path / "a.state")

    assert s.get("scan") == dict(scan_id="2026-12-20-2141", built_utc_ms=1797363095123)
    t = s.get("table")
    assert t["ids"] == [0, 1] and t["held_depth"] == {} and t["plane"][1] == 0.0
    assert np.array_equal(t["median_depth"]["left"][1], depth) and t["median_depth"]["left"][1].dtype == np.float32
    assert t["said"][0]["describe"] == "box" and "res" not in t["said"][0]
    v = s.get("views")
    assert list(v) == ["left plate", "wrist k0"] and v["left plate"]["plate"] and v["wrist k0"]["when"] == (1.0, 2.0)
    assert np.array_equal(v["left plate"]["valid"], mask) and v["wrist k0"]["depth_png"] is None and "near" not in v["left plate"]
    z = cv2.imdecode(np.frombuffer(v["left plate"]["depth_png"], np.uint8), -1) / state.DEPTH_UNITS
    assert np.abs(z - np.where(mask, depth, 0)).max() < 1e-4
    rgb = cv2.imdecode(np.frombuffer(v["left plate"]["jpg"], np.uint8), 1)[..., ::-1]
    assert np.abs(rgb.astype(int) - (200, 90, 10)).max() < 6
    o = s.get("others")
    assert np.array_equal(o["seeds"][1].P, build.seeds[1].P) and o["stacks"] == [("whole", [], {0, 1})]
    a = s.get("arm")
    assert [T[0, 0] for T, _ in a["frames"]] == [1, 3, 5] and np.abs(a["frames"][1][1] / state.DEPTH_UNITS - depth - 2).max() < 1e-4
    x = s.get("seed/1")
    view, m, ignore = x["sil"][0]
    assert view.name == "left plate" and np.array_equal(m, mask) and np.array_equal(ignore, ~mask) and m.dtype == bool
    assert x["dep"] == ["depth"] and x["Tbp"][0, 0] == 1


def test_an_array_is_in_the_file_once(tmp_path):
    build, _, _ = made_up()
    state.save(tmp_path / "a.state", build)
    names = zipfile.ZipFile(tmp_path / "a.state").namelist()
    assert len(names) == len(set(names))
    s = state.State(tmp_path / "a.state")
    a, b = s.get("seed/0"), s.get("seed/1")
    assert a["sil"][0][1] is b["sil"][0][1]


def test_every_second_arm_frame_of_each_kind_is_kept_with_its_mark(tmp_path):
    build, _, depth = made_up()
    build.arm_kept = K, [(np.eye(4) * (k + 1), depth + k) for k in range(9)]
    build.arm_sure = np.isin(np.arange(9), (1, 2, 4, 7, 8))             # of these 1, 4, 8 stay; of 0, 3, 5, 6 the frames 0 and 5
    state.save(tmp_path / "a.state", build)
    a = state.State(tmp_path / "a.state").get("arm")
    assert [int(T[0, 0]) - 1 for T, _ in a["frames"]] == [0, 1, 4, 5, 8] and list(a["sure"]) == [False, True, True, False, True]
    assert all(np.abs(d / state.DEPTH_UNITS - np.minimum(depth + k, 6.5535)).max() < 1e-4 for (_, d), k in zip(a["frames"], (0, 1, 4, 5, 8)))


def test_without_arm_frames_there_is_no_arm(tmp_path):
    state.save(tmp_path / "a.state", made_up(arm=False)[0])
    assert not state.State(tmp_path / "a.state").has("arm")


def test_a_bad_file_is_named_as_one(tmp_path):
    with pytest.raises(state.StateError, match="no kept build state"):
        state.State(tmp_path / "none.state")
    state.save(tmp_path / "a.state", made_up()[0])
    whole = (tmp_path / "a.state").read_bytes()
    (tmp_path / "cut.state").write_bytes(whole[:len(whole) // 2])
    with pytest.raises(state.StateError, match="broken or was not written to its end"):
        state.State(tmp_path / "cut.state")
    with pytest.raises(state.StateError, match="no entry 'seed/7'"):
        state.State(tmp_path / "a.state").get("seed/7")
    at = whole.index(b"t/views") + 60
    (tmp_path / "hurt.state").write_bytes(whole[:at] + b"\0" * 40 + whole[at + 40:])
    with pytest.raises(state.StateError, match="entry 'views'"):
        state.State(tmp_path / "hurt.state").get("views")


def test_a_save_that_fails_leaves_the_old_file(tmp_path):
    build, _, _ = made_up()
    state.save(tmp_path / "a.state", build)
    old = (tmp_path / "a.state").read_bytes()

    def fails(s):
        raise RuntimeError("no inputs")
    build.fit_inputs = fails
    with pytest.raises(RuntimeError):
        state.save(tmp_path / "a.state", build)
    assert (tmp_path / "a.state").read_bytes() == old and len(list(tmp_path.iterdir())) == 1
