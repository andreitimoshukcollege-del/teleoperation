"""Things lying on each other at different angles come apart (stack); one thing with steps, or flush, does not. CPU,
synthetic: what two fixed cameras see of rendered boxes, as their raw depth."""
import math

import numpy as np
import pytest

from synth import K, W, H, TABLE_Z, box, plane
from teleop_recon import objects as ob, raster, stack
from teleop_recon.geom import look_at
from teleop_recon.prim import PinView, flying_free, plane_frame

PLANE = (np.array([0.0, 0.0, 1.0]), -TABLE_Z)
C = (0.42, 0.0)
S = 3                    # the cameras: synth's, this many times finer
KS = np.array([[K[0, 0] * S, 0, K[0, 2] * S], [0, K[1, 1] * S, K[1, 2] * S], [0, 0, 1.0]])
VIEWS = [look_at(e, (*C, TABLE_Z)) for e in ((0.0, 0.45, 0.35), (0.15, -0.5, 0.35))]
quiet = lambda *a: None


def _books(*levels):
    """levels, lowest first: (size a, size b, thickness, yaw deg, dx, dy)."""
    out, z = [], TABLE_Z
    for a, b, t, yaw, dx, dy in levels:
        out.append(box((C[0] + dx, C[1] + dy, z), (a, b, t), math.radians(yaw), 0.003))
        z += t
    return out, z - TABLE_Z


def _seen(meshes, noise=0.0008):
    """The fixed cameras' raw depth points of the meshes on the table."""
    rng = np.random.default_rng(0)
    V, F, n = [], [], 0
    for v, f in [plane(step=0.05)] + meshes:
        V.append(v)
        F.append(f + n)
        n += len(v)
    V, F, out = np.concatenate(V), np.concatenate(F), []
    for T in VIEWS:
        d = raster.render(V, F, T, KS, W * S, H * S)[0][0].cpu().numpy()
        d = np.where(d > 0, d + rng.normal(0, noise, d.shape), 0)
        y, x = np.nonzero(flying_free(d))
        out.append(PinView("c", "c", KS, T, W * S, H * S).backproject(x + 0.0, y + 0.0, d[y, x]))
    return np.concatenate(out)


def _split(meshes, top, noise=0.0008):
    return stack.split(_seen(meshes, noise), PLANE, top, log=quiet)


TURNED = ((0.150, 0.220, 0.022, -4, 0.0, 0.0), (0.146, 0.216, 0.030, -20, 0.005, 0.01), (0.148, 0.216, 0.032, 4, 0.0, 0.0))


def test_turned_books_come_apart_with_their_own_angle_size_and_heights():
    meshes, top = _books(*TURNED)
    got = _split(meshes, top)
    assert len(got) == 3
    z = 0.0
    for s, (a, b, t, yaw, dx, dy) in zip(got[::-1], TURNED):
        assert abs(math.degrees(s.p[2]) - yaw) < 1.5
        assert abs(s.base - z) < 0.003 and abs(s.top - z - t) < 0.003
        assert abs(2 * s.p[3] - a) < 0.008 and abs(2 * s.p[4] - b) < 0.025        # an end hidden under the others
        z += t


@pytest.mark.parametrize("name, meshes, top", [
    ("one thick box", *_books((0.15, 0.22, 0.08, 10, 0, 0))),
    ("books piled flush", *_books(*[(0.15, 0.22, 0.027, 10, 0, 0)] * 3)),
    ("a step parallel to it", *_books((0.17, 0.24, 0.04, 10, 0, 0), (0.12, 0.20, 0.04, 10, 0, 0))),
    ("a lid wider than its box", *_books((0.14, 0.21, 0.06, 10, 0, 0), (0.15, 0.22, 0.02, 10, 0, 0))),
    ("a turned low box beside it", _books((0.15, 0.20, 0.08, 0, 0, 0))[0] + _books((0.07, 0.07, 0.04, 30, 0.13, 0.0))[0], 0.08),
])
def test_one_thing_stays_one(name, meshes, top):
    assert _split(meshes, top) == []


def test_a_noisy_top_stays_one():
    meshes, top = _books((0.15, 0.22, 0.08, 10, 0, 0))
    assert _split(meshes, top, noise=0.004) == []


def _stack_seeds():
    """The turned books with a cube on them as clusters() gives them, and split."""
    meshes, top = _books(*TURNED)
    cube = box((*C, TABLE_Z + top), (0.05, 0.05, 0.05), 0.3)
    P = _seen(meshes + [cube])
    seeds = ob.clusters(P, PLANE, None, 0.5, log=quiet)
    base = next(s for s in seeds if s.platform)
    rest = [s for s in seeds if s is not base]
    return base, rest, stack.seeds(base, stack.split(P, PLANE, base.top_m, base.footprint_fn(0.02), log=quiet), rest)


def test_levels_become_seeds_standing_on_each_other():
    base, rest, new = _stack_seeds()
    assert [a.level for a in new] == [2, 1, 0] and [a.on for a in new] == [new[1], new[2], None]
    assert new[0].id == base.id and len({a.id for a in new + rest}) == 3 + len(rest)
    assert all(o.on is new[0] and o.level == 3 for o in rest) and len(rest) == 1
    assert [a.platform for a in new] == [True, False, False]
    for a in new:
        res, hyp = stack.shape(a, plane_frame(*a.plane, a.centre))
        from teleop_recon.heldout import shape_mesh
        V, _ = shape_mesh(res, hyp, n=12)
        h = V[:, 2] - TABLE_Z
        assert abs(h.min() - a.slab.base) < 1e-3 and abs(h.max() - a.slab.top) < 1e-3
        assert np.abs(a.slab.sdf(V[:, [0, 1]])).min() < 1e-3 and a.slab.sdf(V[:, [0, 1]]).max() < 1e-3


def test_a_level_keeps_its_own_part_of_a_mask():
    # two levels side by side in the image: SAM's mask of the first plus a rim of the second is cut to the first; a
    # mask of both is not it, and the part that shows stands in
    a, b = np.zeros((60, 80), bool), np.zeros((60, 80), bool)
    a[10:40, 10:40], b[10:40, 40:70] = True, True
    sam = np.zeros_like(a)
    sam[9:41, 9:44] = True
    m, iou, own = stack.level_mask(sam, [a, b], 0)
    assert own and iou > 0.8 and not m[15:35, 43:].any()
    small = np.zeros_like(a)
    small[12:16, 12:20] = True
    m, _, own = stack.level_mask(small, [a, b], 0)
    assert not own and np.array_equal(m, a)
    box_, pts, lbs = stack.prompt([a, b], 1)
    assert lbs == [1, 0] and b[int(pts[0][1]), int(pts[0][0])] and a[int(pts[1][1]), int(pts[1][0])]


def test_what_stands_on_a_stack_sees_it_whole():
    """Its fit's inputs stay those of before the split: the stack one neighbour with the masks it had."""
    from types import SimpleNamespace as NS
    from teleop_recon.build import Build
    whole, top, low, cup = NS(id=0), NS(id=0), NS(id=2), NS(id=1)
    b = Build.__new__(Build)
    b.seeds, b.masks = [top, cup, low], {0: ["top"], 1: ["cup"], 2: ["low"]}
    b.stacks = [(whole, ["whole"], {0, 2})]
    assert b.neighbours(cup) == [(whole, ["whole"])]
    assert sorted(m[0] for _, m in b.neighbours(top)) == ["cup", "low"]
    b.stacks = []
    assert sorted(m[0] for _, m in b.neighbours(cup)) == ["low", "top"]
