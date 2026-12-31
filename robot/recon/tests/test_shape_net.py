"""The second network's runner (shape_net/run_sam3d.py) without the network: its reading, its frames, and how it ends."""
import json
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "shape_net"))
import run_sam3d as run  # noqa: E402


class Mesh:
    """What the runner needs of a mesh."""
    vertices, faces = np.eye(3), np.arange(3)[None]

    def export(self, file_type):
        return b"ply"


@pytest.fixture
def folder(tmp_path, monkeypatch):
    """Two inputs, a card with room, and a network that is none: (in, out, the bodies asked for)."""
    (tmp_path / "in").mkdir()
    for name in ("cup", "tin"):
        p = np.ones((4, 5, 3), np.float32)
        p[0, 0], p[1, 1] = np.nan, 0
        np.savez(tmp_path / "in" / f"{name}.npz", image=np.full((4, 5, 3), 7, np.uint8), mask=np.eye(4, 5, dtype=bool), pointmap=p, T_base_cam=np.eye(4))
    asked = []
    monkeypatch.setattr(run, "free_gb", lambda: 30.0)
    monkeypatch.setattr(run, "load", lambda home: None)
    monkeypatch.setattr(run, "body", lambda net, rgba, points, T, seed: (asked.append(seed), (Mesh(), {"seed": seed, "runtime_s": 1.0, "peak_gpu_gb": 2.0}))[1])
    return tmp_path / "in", tmp_path / "out", asked


def test_an_input_is_read_with_its_mask_and_its_holes(folder):
    rgba, points, T = run.read(folder[0] / "cup.npz")
    assert rgba.shape == (4, 5, 4) and rgba.dtype == np.uint8 and rgba[1, 1].tolist() == [7, 7, 7, 255] and rgba[1, 2, 3] == 0
    assert np.isnan(points[0, 0]).all() and np.isnan(points[1, 1]).all() and np.isfinite(points).all(-1).sum() == 18


def test_a_body_lands_in_the_robots_frame():
    """A quarter turn about the network's own z axis, twice the size, a metre before a camera that looks along the robot's x."""
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = [[0, 0, 1], [-1, 0, 0], [0, -1, 0]], [0.1, 0.2, 0.3]
    V = np.array([[1.0, 0, 0], [0, 1, 0], [0, 0, 1]])           # y up: the network's own x, z and -y
    own = np.array([[1.0, 0, 0], [0, 0, 1], [0, -1, 0]])
    turned = np.array([[0.0, -1, 0], [0, 0, 1], [-1, 0, 0]])    # points as rows: x goes to -y, y to x
    cam = 2 * turned + [0, 0, 1]                                # x left, y up, z forward
    want = np.c_[cam[:, 2], cam[:, 0], cam[:, 1]] + T[:3, 3]    # the robot's: x forward, y left, z up
    h = np.sqrt(0.5)
    assert np.allclose(own @ [[0, -1, 0], [1, 0, 0], [0, 0, 1]], turned)
    assert np.allclose(run.place(V, [2, 2, 2], [h, 0, 0, h], [0, 0, 1], T), want)


def test_it_goes_on_where_it_stopped(folder, capsys):
    inp, out, asked = folder
    assert run.main([str(inp), str(out), "--seeds", "42,7"]) == 0
    assert sorted(p.name for p in out.iterdir()) == sorted(f"{n}{s}.{e}" for n in ("cup", "tin") for s in ("", "_s7") for e in ("ply", "json"))
    assert asked == [42, 7, 42, 7] and json.loads((out / "cup_s7.json").read_text())["seed"] == 7
    (out / "tin.json").unlink()                                 # stopped between the two files
    assert run.main([str(inp), str(out), "--seeds", "42,7"]) == 0 and asked[4:] == [42]
    assert "1 bodies to make, 3 are there" in capsys.readouterr().out


@pytest.mark.parametrize("error, code", [(ValueError("bad picture"), 1), (RuntimeError("CUDA out of memory"), run.NO_ROOM), (RuntimeError("nvmlInit_v2_ == 0"), run.NO_ROOM)])
def test_one_failed_input_costs_only_itself(folder, monkeypatch, capsys, error, code):
    pytest.importorskip("torch")
    inp, out, _ = folder
    good = run.body

    def body(net, rgba, points, T, seed):
        if not (out / "seen").exists():
            (out / "seen").touch()
            raise error
        return good(net, rgba, points, T, seed)

    monkeypatch.setattr(run, "body", body)
    assert run.main([str(inp), str(out)]) == code
    assert not (out / "cup.json").exists() and (out / "tin.json").exists() and "FAILED cup" in capsys.readouterr().out


def test_a_full_card_is_said_before_the_network_is_loaded(folder, monkeypatch, capsys):
    monkeypatch.setattr(run, "free_gb", lambda: 9.0)
    monkeypatch.setattr(run, "load", lambda home: pytest.fail("loaded"))
    assert run.main([str(folder[0]), str(folder[1])]) == run.NO_ROOM and "no room on the card: 9.0 GB free" in capsys.readouterr().out
