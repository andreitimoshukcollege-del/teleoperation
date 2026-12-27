"""Cables of a simulated scan: a round tube along a line, hanging or lying, and in the truth."""
import copy
import math

import numpy as np
import pytest

pytest.importorskip("open3d")

from scan_sets import compose, scene, shapes, truth  # noqa: E402

D = {"scene": "t-1", "set": "t", "seed": 3, "table": {}, "room": {}, "objects": [
    {"name": "box-1", "asset": "made/box", "size_mm": [80, 50, 30], "at": [0.3, 0.0]}]}


def with_cable(path, thick=5.0, **more):
    d = copy.deepcopy(D)
    d["room"] = {"things": [{"name": "cable-1", "asset": "made/cable", "size_mm": [thick], "path_m": path, "kind": "cable", **more}]}
    return d


def test_a_cable_is_a_closed_round_tube_along_its_line():
    path = compose.hang([0.2, 0.3, 0.1], [0.5, 0.35, 0.0], 0.45)
    P = shapes.along(path)
    assert np.linalg.norm(np.diff(P, axis=0), axis=1).sum() == pytest.approx(0.45, abs=1e-3)
    assert np.allclose(P[[0, -1]], [[0.2, 0.3, 0.1], [0.5, 0.35, 0.0]], atol=1e-4)
    assert P[:, 2].min() < -0.05                                            # it hangs lower than both ends
    part, = shapes.cable([5.0], {"colour": [0.1, 0.1, 0.1]}, np.random.default_rng(0), path)
    assert shapes.is_closed(shapes.joined([part])[1])
    assert shapes.volume(part.V, part.F) == pytest.approx(math.pi * 0.0025 ** 2 * 0.45, rel=0.015)
    from scipy.spatial import cKDTree

    fine = shapes.along(path, 2e-4)
    side = part.V[np.minimum(np.linalg.norm(part.V - P[0], axis=1), np.linalg.norm(part.V - P[-1], axis=1)) > 0.004]
    assert np.abs(cKDTree(fine).query(side)[0] - 0.0025).max() < 5e-5        # everywhere half its thickness from the line


def test_a_cable_lies_on_the_table_and_over_a_box():
    d = with_cable([[0.2, -0.1, 0.0], [0.4, 0.1, 0.0]])
    d["room"] = {}
    path = compose.lay(d, [[0.18, 0.0], [0.42, 0.004]], 5.0)
    z = np.array(path)[:, 2]
    assert z.min() == pytest.approx(scene.TABLE_Z + 0.0025, abs=3e-4) and z.max() == pytest.approx(scene.TABLE_Z + 0.0325, abs=3e-4)
    assert not compose.check(scene.build(with_cable(path), pictures=False))


def test_a_cable_through_a_thing_is_named():
    z = scene.TABLE_Z + 0.015
    assert any("cable-1" in s and "box-1" in s for s in compose.check(scene.build(with_cable([[0.2, 0, z], [0.4, 0, z]]), pictures=False)))


def test_what_is_no_cable_is_refused():
    line = [[0.2, 0.2, 0.0], [0.4, 0.2, 0.1]]
    scene.load(with_cable(line))
    for bad in (with_cable(line, at=[0, 0]), with_cable(line[:1])):
        with pytest.raises(ValueError):
            scene.build(bad, pictures=False)
    d = copy.deepcopy(D)
    d["objects"][0]["path_m"] = line
    with pytest.raises(ValueError, match="path_m"):
        scene.load(d)
    with pytest.raises(ValueError, match="cannot hang"):
        compose.hang([0, 0, 0], [1, 0, 0], 0.9)


def test_the_truth_has_the_middle_line_of_a_cable(tmp_path):
    from scan_sets import errors, rig

    line = [[0.2, 0.2, 0.0], [0.4, 0.2, 0.1]]
    d = with_cable(line)
    bodies = scene.build(d, pictures=False)
    P = {b.name: truth.surface_points(b, 0, 50) for b in bodies if b.kind == "object"}
    seen = {n: np.zeros(len(p[0]), np.uint8) for n, p in P.items()}
    true = rig.load_rig("1220", "nfov_unbinned")
    truth.write(str(tmp_path), d, bodies, true, errors.draw("none"), P, seen, {n: [] for n in P}, {}, {n: (np.inf, None) for n in P}, "test")
    z = np.load(tmp_path / "static" / "cable-1.npz")
    assert float(z["r"]) == 0.0025 and np.allclose(z["P"][[0, -1]], line)
