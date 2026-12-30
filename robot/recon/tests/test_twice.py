"""The same thing made twice (twice.py): of two parts, one inside the other, one is left; a stack and a thing in a bin stay two."""
import numpy as np
import pytest

from synth import box
from teleop_recon import build, objects as ob, twice

UP = (np.array([0.0, 0, 1]), 0.0)


def part(name, *meshes, on="support"):
    V, F, n = [], [], 0
    for v, f in meshes:
        V.append(np.asarray(v, float)), F.append(np.asarray(f) + n)
        n += len(v)
    return dict(name=name, V=np.concatenate(V), F=np.concatenate(F), meta=dict(stands_on=on))


def open_below(mesh):
    """A raw surface: the sides and the top."""
    v, f = mesh
    return v, f[v[f][:, :, 2].max(1) > v[:, 2].min() + 1e-9]


BOARD = box((0.4, 0, 0), (0.24, 0.12, 0.03))


@pytest.mark.parametrize("small, same", [
    (box((0.4, 0.02, 0.0), (0.18, 0.03, 0.03)), True),                  # its handle once more
    (open_below(box((0.4, 0.02, 0.0), (0.18, 0.03, 0.034))), True),     # ... as a raw surface, some millimetres higher
    (box((0.4, 0.0, 0.03), (0.10, 0.08, 0.04)), False),                 # a box on it
    (box((0.4, 0.0, 0.02), (0.10, 0.08, 0.03)), False),                 # ... that sank in by a third of its height
    (box((0.4, 0.13, 0.0), (0.18, 0.12, 0.03)), False),                 # beside it, touching
])
def test_only_what_lies_inside_another_part_is_the_same_thing(small, same):
    got = twice.find([part("object_0", BOARD), part("object_1", small)])
    assert [g[:2] for g in got] == ([("object_1", "object_0")] if same else [])


def test_a_thing_in_a_bin_stays():
    walls = [box((0.4, 0, 0), (0.20, 0.20, 0.004))] + [box((0.4 + dx, dy, 0.004), s) for dx, dy, s in (
        (-0.098, 0, (0.004, 0.2, 0.1)), (0.098, 0, (0.004, 0.2, 0.1)), (0, -0.098, (0.192, 0.004, 0.1)), (0, 0.098, (0.192, 0.004, 0.1)))]
    assert twice.find([part("object_0", *walls), part("object_1", box((0.4, 0, 0.004), (0.06, 0.06, 0.05)))]) == []


def seed(k, mesh):
    lo, hi = mesh[0].min(0), mesh[0].max(0)
    P = np.stack(np.meshgrid(*[np.arange(a, b + 1e-9, 0.004) for a, b in zip(lo, hi)], indexing="ij"), -1).reshape(-1, 3)
    ij = np.floor(P[:, :2] / ob.GRID).astype(int)
    i0 = ij.min(0) - 2
    cells = np.zeros(ij.max(0) - i0 + 3, bool)
    cells[tuple((ij - i0).T)] = True
    return ob.Seed(k, P, (cells, i0), UP, ob.GRID)


def test_the_build_makes_one_part_of_it():
    handle, on_it = box((0.4, 0.02, 0.0), (0.18, 0.03, 0.03)), box((0.4, 0.02, 0.03), (0.04, 0.03, 0.03))
    meshes = [BOARD, handle, on_it]
    seeds = [seed(k, m) for k, m in enumerate(meshes)]
    seeds[2].on, seeds[2].level = seeds[1], 1
    view, m = dict(name="left plate"), np.zeros((4, 6), bool)
    a, b = m.copy(), m.copy()
    a[1, :3], b[1, 2:5] = True, True
    entry = lambda x, **k: dict(view=view, ok=True, mask=x, raw=x, **k)
    me = build.Build.__new__(build.Build)
    me.__dict__.update(V=BOARD[0], F=BOARD[1], h=BOARD[0][:, 2], seeds=seeds, support=None, log=lambda *x: None, scores={}, warnings=[],
                       masks={0: [entry(a, sharp=a)], 1: [entry(b)], 2: []}, robot_footprint=lambda: None,
                       take_wires=lambda fc, parts: np.ones(len(fc), bool), fit_inputs=lambda s: ([], [], None),
                       results={k: dict(dep_views=1, keep="hull", hull=x) for k, x in enumerate(meshes)})
    parts = {p["name"]: p for p in me.parts_geometry()}
    assert set(parts) == {"object_0", "object_2"} and not me.warnings
    assert parts["object_2"]["meta"]["stands_on"] == "object_0"
    assert set(me.masks) == {0, 2} and (me.masks[0][0]["mask"] == (a | b)).all() and (me.masks[0][0]["sharp"] == (a | b)).all()
