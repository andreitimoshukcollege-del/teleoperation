"""The scan at the robot must never end on a step that it can do without: each of them fails once here, half done. The scan
goes on as if that step had not been there, and says so (device.optional). A broken CUDA context still goes up."""
import datetime
from types import SimpleNamespace

import numpy as np
import pytest
import torch

from teleop_recon import armfix, armplace, build, heldout, hollow
from test_armfix import bare
from test_fit_error import _build


def fails(*a, **k):
    raise ValueError("odd")


def with_arm_depth():
    b = bare([])
    b.warnings, b.fuse_stats, b.arm_later = [], {}, [SimpleNamespace(name="arm", depth_t=[0, 1], fixed=False, color_t=[0], t_color_used=0.0)]
    b.tsdf = SimpleNamespace(tsdf=torch.zeros(4), w=torch.ones(4))

    def half():
        b.tsdf.tsdf += 1
        b.tsdf.w = b.tsdf.w * 2
        b.arm_line = b.arm_kept = b.arm_sure = "half"
        b.scores["arm_depth"] = dict(state="joined")
        raise b.error
    b.join_arm_depth, b.error = half, ValueError("odd")
    return b


def test_the_arms_depth():
    b = with_arm_depth()
    b.add_arm_depth()
    assert (b.tsdf.tsdf == 0).all() and (b.tsdf.w == 1).all() and b.arm_line is None and b.arm_kept is None and b.arm_sure is None
    assert b.scores["arm_depth"]["state"] == b.fuse_stats["arm"]["arm_depth"] == "left out"
    assert len(b.warnings) == len(b.calib_notes) == 1 and "ValueError: odd" in b.warnings[0]
    b.error = RuntimeError("CUDA error: an illegal memory access was encountered")
    with pytest.raises(RuntimeError):
        b.add_arm_depth()


def test_a_whole_build_goes_on_without_the_arms_pictures_and_its_depth(monkeypatch, tmp_path):
    b = with_arm_depth()
    b.frames, b.seeds, b.masks, b.stacks, b.wires, b.T, b.seed = [SimpleNamespace(fixed=True)] + b.arm_later, [], {}, [], False, build.Timer(b.log), 0
    b.calib_path = b.registration = b.tubes = b.scan_id = b.environment = b.fmt = b.out = None
    b.built, done = datetime.datetime.now(), []
    for name in "load plates pair register fuse keyframes mesh arm_fix objects give_wires fit texture parts_geometry name_parts joints " \
                "manifest captured_utc_ms".split():
        monkeypatch.setattr(b, name, lambda *a, name=name: done.append(name) or [], raising=False)
    monkeypatch.setattr(b, "arm_frames", lambda: b.arm_later, raising=False)
    monkeypatch.setattr(armplace, "Pictures", fails)
    monkeypatch.setattr(build, "Ahead", lambda: SimpleNamespace(encode=lambda x: None))
    monkeypatch.setattr(build.calib_io, "used_dict", lambda *a: {})
    monkeypatch.setattr(build.export, "write", lambda *a, **k: ("glb", 0))
    b.run()
    assert [w.split("]")[0] for w in b.warnings] == ["[arm camera", "[arm depth"] and "manifest" in done and (b.tsdf.w == 1).all()


@pytest.mark.parametrize("step", ["keys_from_depth", "keys_from_pictures", "correct"])
def test_the_arm_cameras_places(monkeypatch, step):
    """From its depth, from its pictures, and their check: the keyframes are where the joints put them again."""
    read, asked = dict(name="wrist", pose_ok=None, T="read", valid="read"), []
    b = bare([dict(read)])
    b.warnings, b.plate, b.median_depth, b.arm_plates = [], {"left": {}}, {"left": (None, None)}, lambda plane: {}

    def moved(plates=None):
        b.keys[0].update(T="moved", valid="moved", move=1, depth_ok=True)
        b.arm_line = [dict(scores={})]
        return True

    def half(plates=None):
        moved()
        fails()
    b.arm_line = "from the depth" if step == "keys_from_depth" else None
    b.keys_from_depth = half if step == "keys_from_depth" else lambda: None
    b.keys_from_pictures = {"keys_from_depth": lambda plates: False, "keys_from_pictures": half, "correct": moved}[step]

    def correct(keys, *a, by, **k):
        asked.append((by, dict(keys[0])))
        return fails() if by == "pictures" else dict(state="right as read")
    monkeypatch.setattr(armfix, "correct", correct)
    b.arm_fix()
    assert asked[-1] == ("depth", read) and b.keys == [read] and b.arm_line is None and len(b.warnings) == 1
    assert [by for by, _ in asked] == ["pictures", "depth"][step != "correct":]


def test_a_recording_without_depth_is_asked_too_when_the_depth_was_refused(monkeypatch):
    one, other = (SimpleNamespace(rec=r, fixed=False, color_t=[0]) for r in "ab")
    b = bare([dict(cf=one, q=np.zeros(6))])
    b.frames, b.arm_pictures, asked = [one, other], SimpleNamespace(cfs=[one]), []
    monkeypatch.setattr(armplace, "Pictures", lambda cfs, *a: SimpleNamespace(begin=lambda: SimpleNamespace(cfs=cfs)))
    monkeypatch.setattr(armplace, "line_up", lambda plane, pics, plates: asked.append(pics.cfs) or dict(why="x", scores={}))
    assert not b.keys_from_pictures({}) and not b.keys_from_pictures({}) and asked == [[one, other]] * 2 and b.arm_pictures.cfs == [one, other]


def test_a_hollow_things_fit_from_one_outline_and_its_opening(monkeypatch):
    """The thing stays as the cameras measured it."""
    lines = []
    b = _build(lines)
    b.seeds[0].ring, b.median_depth, sil = "a rim", {}, b.fit_inputs(None)[0][:1]
    b.fit_inputs, b._solid_points, b.depth_judge = lambda s: (sil, [], np.eye(4)), lambda s, dep: np.zeros((1, 3)), lambda s, **k: None
    monkeypatch.setattr(build.Build, "_hull", lambda *a, **k: (np.zeros((3, 3)), np.zeros((1, 3), int)))
    monkeypatch.setattr(heldout, "fit_and_test", fails)
    monkeypatch.setattr(hollow, "finish", fails)
    b.fit()
    r = b.results[2]
    assert r["keep"] in ("measured", "scene") and not r["accepted"] and "res" not in r
    assert [w[:w.index(";")] for w in b.warnings] == ["[object_2] ValueError: odd", "[object_2 opened] ValueError: odd"]
