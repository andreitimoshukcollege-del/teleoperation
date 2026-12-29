"""Cables of a simulated scan: a round tube along a line, hanging or lying, and in the truth."""
import copy
import math

import numpy as np
import pytest

pytest.importorskip("open3d")
pytest.importorskip("scipy")

from scan_sets import compose, rays, rig, ropes, scene, shapes, truth  # noqa: E402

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


def test_a_cable_may_end_in_a_plug_but_not_run_through_it():
    z, x = scene.TABLE_Z + 0.015, 0.3 - 0.04 + 0.003                         # its end lies 3 mm inside the box
    assert not compose.check(scene.build(with_cable([[0.15, 0, z], [x, 0, z]]), pictures=False))
    assert compose.check(scene.build(with_cable([[0.15, 0, z], [x + 0.02, 0, z]]), pictures=False))


def test_loose_cables_fall_onto_what_is_there():
    d = copy.deepcopy(D)
    z = scene.TABLE_Z
    across = [{"name": "cable-1", "thick_mm": 5.0, "path_m": [[0.2, 0.0, z + 0.05], [0.4, 0.0, z + 0.05]], "look": {"colour": [0.1, 0.1, 0.1]}},
              {"name": "cable-2", "thick_mm": 7.0, "path_m": [[0.3, -0.1, z + 0.07], [0.3, 0.1, z + 0.07]], "look": {"colour": [0.8, 0.8, 0.8]}}]
    assert ropes.settle(d, across, steps=700) < 3e-4
    assert not compose.check(scene.build(d, pictures=False))
    a, b = (np.array(t["path_m"]) for t in d["room"]["things"])
    for P, L in ((a, 0.2), (b, 0.2)):
        assert np.linalg.norm(np.diff(P, axis=0), axis=1).sum() == pytest.approx(L, rel=0.02)
    assert a[:, 2].max() == pytest.approx(z + 0.0325, abs=1.5e-3)               # over the box
    assert b[:, 2].max() == pytest.approx(z + 0.0385, abs=2.5e-3)               # over the box and the other cable
    assert max(a[[0, -1], 2].max(), b[[0, -1], 2].max()) < z + 0.012            # their ends down on the table
    with pytest.raises(ValueError, match="held"):
        ropes.settle(d, [{**across[0], "held": "middle"}], steps=1)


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
    from scan_sets import errors

    line = [[0.2, 0.2, 0.0], [0.4, 0.2, 0.1]]
    d = with_cable(line)
    bodies = scene.build(d, pictures=False)
    P = {b.name: truth.surface_points(b, 0, 50) for b in bodies if b.kind == "object"}
    seen = {n: np.zeros(len(p[0]), np.uint8) for n, p in P.items()}
    seen["cable-1"] = np.where(np.arange(len(shapes.along(line))) < 30, 5, 2).astype(np.uint8)
    true = rig.load_rig("1220", "nfov_unbinned")
    said = truth.write(str(tmp_path), d, bodies, true, errors.draw("none"), P, seen, {n: [] for n in P}, {}, {n: (np.inf, None) for n in P}, "test")
    z = np.load(tmp_path / "static" / "cable-1.npz")
    assert float(z["r"]) == 0.0025 and np.allclose(z["P"][[0, -1]], line)
    said = next(x for x in said["static"] if x["name"] == "cable-1")
    n = len(z["P"])
    assert len(z["seen"]) == n and said["seen"]["left"] == said["seen"]["arm"] == pytest.approx(30 / n, abs=1e-4) and said["seen"]["any"] == 1
    assert said["thick_mm"] == 5.0 and said["length_mm"] == pytest.approx(1e3 * math.hypot(0.2, 0.1), abs=0.5)


def test_a_piece_of_a_cable_is_seen_where_nothing_stands_before_it():
    d = with_cable([[0.15, 0.1, scene.TABLE_Z + 0.004], [0.45, 0.1, scene.TABLE_Z + 0.004]])
    d["objects"][0]["size_mm"] = [80, 50, 120]
    bodies = scene.build(d, pictures=False)
    b = next(b for b in bodies if b.name == "cable-1")
    P, N = truth.cable_points(b)
    assert np.allclose(np.linalg.norm(P - np.repeat(b.info["line_m"], 8, axis=0), axis=1), 0.0025) and np.allclose((N * (P - np.repeat(b.info["line_m"], 8, axis=0))).sum(1), 0.0025)
    eye = np.array([0.3, -0.6, 0.0])                                        # behind the box, seen from here, lies the cable's middle
    T = np.eye(4)
    T[:3, :3] = np.stack([[1, 0, 0], [0, -0.28, -0.96], [0, 0.96, -0.28]], 1)
    T[:3, 3] = eye
    cam = rig.Camera("left_depth", (320, 240), np.array([[200.0, 0, 160], [0, 200, 120], [0, 0, 1]]), np.zeros(8), "base_link", T)
    seen = truth.sees(rays.World(bodies), cam, [(T, None)], P, N).reshape(-1, 8).any(1)
    x = b.info["line_m"][:, 0]
    assert not seen[np.abs(x - 0.3) < 0.035].any() and seen[np.abs(x - 0.3) > 0.06].all()
