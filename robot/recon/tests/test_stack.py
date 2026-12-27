"""Things lying on each other at different angles come apart (stack); one thing with steps, or flush, does not. CPU,
synthetic: what two fixed cameras see of rendered boxes, as their raw depth."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from synth import K, W, H, TABLE_Z, box, cylinder, plane
from teleop_recon import heldout, objects as ob, raster, sharp, stack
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


BASE, UP = (0.15, 0.20, 0.04, 0, 0.0, 0.0), (0.13, 0.18, 0.03, 25, 0.0, 0.0)


@pytest.mark.parametrize("name, meshes, why", [
    # most of the book above hangs off the one below: 39 % of it lies on it
    ("carried under half", _books(BASE, (0.15, 0.20, 0.03, 25, 0.09, 0.0))[0], "beside the one above"),
    # a wide book on a small block: the table under its overhang is inside its outline
    ("seen through", _books((0.09, 0.12, 0.04, 0, 0.0, 0.0), (0.17, 0.22, 0.03, 25, 0.06, 0.0))[0], "of it seen through"),
    # a low book with a strap's width of something long beside it: the box holds too little of the cover
    ("cover outside", _books(BASE, UP)[0] + [box((C[0] + 0.135, C[1], TABLE_Z), (0.12, 0.05, 0.04), 0, 0.001)],
     "of its cover outside"),
    # a turned book on a round thing: its sides are no box's
    ("round below", [cylinder((*C, TABLE_Z), 0.09, 0.09, 0.04, n=80),
                     box((*C, TABLE_Z + 0.04), (0.12, 0.16, 0.04), math.radians(25), 0.003)], "mm off a box"),
])
def test_what_is_no_box_under_the_one_above_is_no_stack(name, meshes, why):
    lines = []
    assert stack.split(_seen(meshes), PLANE, 0.07 if name != "round below" else 0.08, log=lines.append) == []
    assert any(why in x for x in lines), lines


@pytest.mark.parametrize("side, found", [(0.015, 0), (0.025, 1)])
def test_a_cover_is_4_cm2_or_more(side, found):
    g = np.arange(0, side, 0.001)
    q = np.stack(np.meshgrid(g, g), -1).reshape(-1, 2)
    assert len(stack.covers(q, np.full(len(q), 0.03), 0.08)) == found


def _build_of_the_books():
    """The turned books, nothing on them, as the build has them in front of split_stacks."""
    from teleop_recon.build import Build
    meshes, _ = _books(*TURNED)
    P = _seen(meshes)
    b = object.__new__(Build)
    b.seeds, b.masks, b.stacks, b.log, b.debug = ob.clusters(P, PLANE, None, 0.5, log=quiet), {}, [], quiet, None
    b.raw_points, b.seed_depth, b.view_list = lambda h: P, lambda: None, []
    return b, meshes


def test_a_stack_with_nothing_on_it_is_split():
    b, _ = _build_of_the_books()
    assert len(b.seeds) == 1 and not b.seeds[0].platform
    b._segment_stack = lambda sam, levels: None
    b.split_stacks(None)
    assert len(b.seeds) == 3


def test_each_picture_is_encoded_once_for_both_mask_passes():
    from types import SimpleNamespace as NS
    import torch
    from teleop_recon.sam import Sam

    class Inputs(dict):
        def to(self, dev):
            return self

    class Proc:
        def __call__(self, input_boxes, images=None, original_sizes=None, **kw):
            self.shape = tuple(original_sizes[0]) if images is None else images.shape[:2]
            self.n = len(input_boxes[0])
            return Inputs(original_sizes=None, **({} if images is None else dict(pixel_values=1)))

        def post_process_masks(self, masks, sizes):
            return [torch.zeros((self.n, 1) + self.shape)]

    encoded = []

    def model(multimask_output, **inp):
        if "pixel_values" in inp:
            encoded.append(1)
        else:
            assert inp["image_embeddings"] == "encoding"
        return NS(pred_masks=torch.zeros(1), iou_scores=torch.ones(1, 8, 1), image_embeddings="encoding")

    sam = object.__new__(Sam)
    sam.proc, sam.model = Proc(), model
    b, meshes = _build_of_the_books()
    V, F = np.concatenate([v for v, _ in meshes]), np.concatenate(
        [f + sum(len(v) for v, _ in meshes[:i]) for i, (_, f) in enumerate(meshes)])
    b.view_list = [dict(name=f"cam{i}", img=np.zeros((H * S, W * S, 3), np.uint8), K=KS, T=T, w=W * S, h=H * S,
                        plate=False, valid=np.ones((H * S, W * S), bool),
                        scene_depth=raster.render(V, F, T, KS, W * S, H * S)[0][0].cpu().numpy())
                   for i, T in enumerate(VIEWS)]
    b._segment(sam)
    assert len(encoded) == len(VIEWS)
    b.split_stacks(sam)
    assert len(b.seeds) == 3 and len(encoded) == len(VIEWS)


def _true_levels():
    out, z = [], 0.0
    for a, b, t, yaw, dx, dy in TURNED:
        out.append(stack.Slab((C[0] + dx, C[1] + dy, math.radians(yaw), a / 2, b / 2), z + t, z))
        z += t
    return out[::-1]


def _pictures(shift=0):
    """The turned books as two fixed cameras' pictures, a colour a book, and a SAM that finds what has the clicked colour
    (moved sideways by shift px of the picture it is given); its asked: those pictures' longer sides."""
    meshes, _ = _books(*TURNED)
    views = []
    colours = np.array([(90, 90, 90), (200, 60, 60), (60, 200, 60), (60, 60, 200)], float)
    for i, T in enumerate(VIEWS):
        z = np.stack([raster.render(v, f, T, KS, W * S, H * S)[0][0].cpu().numpy() for v, f in meshes[::-1]])
        z = np.where(z > 0, z, np.inf)
        m = [np.isfinite(z.min(0)) & (z.argmin(0) == j) for j in range(3)]
        img = np.full((H * S, W * S, 3), 90, np.uint8)
        for k, c in zip(m, colours[1:]):
            img[k] = c
        views.append(dict(name=f"cam{i}", img=img, K=KS, T=T, w=W * S, h=H * S, plate=True, valid=np.ones(img.shape[:2], bool),
                          scene_depth=np.where(np.isfinite(z.min(0)), z.min(0), 0)))

    class Sam:
        asked = []

        def segment(self, img, boxes, points, labels, keep=None, whole=False):
            self.asked.append(max(img.shape[:2]))
            c = np.stack([np.linalg.norm(img - k, axis=2) for k in colours]).argmin(0)
            got = [c == c[int(p[0][1]), int(p[0][0])] if p else np.zeros(c.shape, bool) for p in points]
            return np.array([np.roll(k, shift, 1) for k in got]), np.ones(len(got))
    return views, Sam()


def test_levels_are_fitted_to_the_pictures_together(monkeypatch):
    """What the depth got wrong (5 mm, 2 deg, a width by 9 mm) is right in the levels the build goes on with."""
    b, _ = _build_of_the_books()
    b.view_list, sam = _pictures()
    b._segment_stack = lambda sam, levels: None
    true = _true_levels()
    off = [stack.Slab(t.p + e, t.top, t.base) for t, e in zip(true, np.array(
        [[0.004, -0.003, 0.02, 0, 0.002], [-0.003, 0.004, -0.02, 0.002, 0], [0.003, 0, 0.035, 0.0045, 0.001]]))]
    monkeypatch.setattr(stack, "split", lambda *a, **k: off)
    b.split_stacks(sam)
    far = lambda s, t: np.linalg.norm(s.corners() - t.corners(), axis=1).max()
    assert len(b.seeds) == 3
    for a, o, t in zip(b.seeds, off, true):
        assert far(o, t) > 0.004 and far(a.slab, t) < 0.0035
        assert abs(math.degrees(a.slab.p[2] - t.p[2])) < 0.7 and abs(a.slab.p[3] - t.p[3]) < 0.0025       # a pixel is 1.3 mm
    assert [a.slab.base for a in b.seeds[:2]] == [a.slab.top for a in b.seeds[1:]]
    assert sam.asked == [sharp.SAM_PX] * 2          # an enlarged crop of each picture, not the picture


def test_the_outline_a_level_is_fitted_with_is_the_scans_own():
    """Not a sharp box's, and no half pixel wider: either makes every fitted level too small."""
    views, _ = _pictures()
    for v in views:
        for s in _true_levels():
            p = stack.Picture(v, [s], PLANE)
            p.good[:] = True
            a = SimpleNamespace(slab=s, plane=(PLANE[0], PLANE[1] - s.base), height=s.top - s.base)
            n, d = a.plane
            V, F = heldout.shape_mesh(*stack.shape(a, plane_frame(n, d, np.array([*C, -d]))), n=20)
            real = raster.render(V, F, v["T"], v["K"], v["w"], v["h"])[0][0].cpu().numpy()[p.cut] > 0
            m = p.shows([s])[0]
            rim = np.linalg.norm(np.diff(np.r_[(q := p.hulls([s])[0]), q[:1]], axis=0), axis=1).sum()
            assert abs(int(m.sum()) - int(real.sum())) < 0.15 * rim


def test_masks_the_pictures_edges_deny_move_nothing():
    b, _ = _build_of_the_books()
    b.view_list, sam = _pictures(shift=5)
    true = _true_levels()
    log = []
    b.log = log.append
    assert b._refine_levels(sam, b.seeds[0], true) is true
    assert "left as they were" in log[-1]
    m0, m1 = (float(x) for x in next(l for l in log if "masks " in l).split("masks ")[1].split(",")[0].split(" -> "))
    assert m1 > m0 + 0.05            # by the masks alone it would have been taken
