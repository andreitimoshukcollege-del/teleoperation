"""Small thin objects (a T block, a toy with pegs): found in the raw depth, outlined sharply, carved without losing parts."""
import types

import cv2
import numpy as np

from synth import box, TABLE_Z
from test_hull import _Seed
from teleop_recon import build, heldout, hull, objects as ob, sharp
from teleop_recon.geom import look_at
from teleop_recon.prim import PinView

K = np.array([[600.0, 0, 159.5], [0, 600.0, 119.5], [0, 0, 1]])
W, H = 320, 240
AT = np.array([0.42, 0.0, TABLE_Z])
FIXED = [(0.0, 0.55, 0.25), (0.0, -0.5, 0.25)]
ARM = [(0.42 + 0.3 * np.cos(t), 0.3 * np.sin(t), 0.12) for t in np.arange(6)]


def _tee():
    parts = [box(AT, (0.045, 0.015, 0.015), yaw=0.3), box(AT + [0, 0, 0.015], (0.015, 0.015, 0.03), yaw=0.3)]
    V = np.concatenate([p[0] for p in parts])
    return V, np.concatenate([parts[0][1], parts[1][1] + len(parts[0][0])])


def _view(name, group, eye):
    return PinView(name, group, K, look_at(eye, AT + [0, 0, 0.02]), W, H)


def _sil(V, F, arm_shift_m=0.0, fixed_shift_px=0):
    """Masks of (V, F): each arm view's from a camera arm_shift_m beside its stated place; the second fixed one moved."""
    none, out = np.zeros((H, W), bool), []
    for k, e in enumerate(FIXED):
        v = _view(f"f{k}", f"f{k}", e)
        out.append((v, np.roll(heldout.silhouette(V, F, v), k * fixed_shift_px, 0), none))
    for k, e in enumerate(ARM):
        v = _view(f"w{k}", "wrist", e)
        d = arm_shift_m * np.random.default_rng(k).permutation([1.0, -1.0, 0.0])
        out.append((v, heldout.silhouette(V + d, F, v), none))
    return out


def _surface(V, F, n=6000):
    g = np.random.default_rng(0)
    return np.einsum("nk,nkd->nd", g.dirichlet((1, 1, 1), n), V[F[g.integers(0, len(F), n)]])


def _seed():
    s = _Seed(_surface(*_tee()))
    s.reach = 0.022                                           # what Seed.reach gives a stem this narrow
    return s


def _ious(m, sil):
    return [heldout.iou_shift(heldout.silhouette(*m, v), k, None, 0)[0] for v, k, _ in sil]


def test_the_hull_of_a_t_keeps_its_arms_when_the_arm_poses_are_off():
    V, F = _tee()
    m = hull.carve(_seed(), _sil(V, F, arm_shift_m=0.007), [])
    other = _view("top", "top", (0.5, 0.05, 0.4))
    assert min(_ious(m, _sil(V, F)[:2])) > 0.95
    assert _ious(m, [(other, heldout.silhouette(V, F, other), None)])[0] > 0.7


def test_masks_that_contradict_each_other_cut_no_part_away():
    V, F = _tee()
    sil = _sil(V, F, fixed_shift_px=3)                       # 3 mm at 0.6 m, in one camera
    m = hull.carve(_seed(), sil, [])
    for v, k, _ in sil[:2]:
        assert (heldout.silhouette(*m, v) & k).sum() > 0.95 * k.sum(), v.name


def test_a_thing_on_a_platform_that_only_the_raw_depth_shows_is_an_object():
    g = np.random.default_rng(0)
    book = np.column_stack([g.uniform(0.3, 0.45, 20000), g.uniform(-0.1, 0.1, 20000), np.full(20000, 0.03)])
    side = book[:4000] * [1, 1, 0] + np.column_stack([np.zeros((4000, 2)), g.uniform(0.0, 0.03, 4000)])
    cube = lambda x, n: np.column_stack([g.uniform(x, x + 0.03, n), g.uniform(0, 0.03, n), g.uniform(0.03, 0.07, n)])
    P, lost, seen = np.concatenate([book, side, cube(0.31, 3000)]), cube(0.40, 400), cube(0.31, 400)
    plane, quiet = (np.array([0.0, 0, 1]), 0.0), lambda *a: None
    up = lambda raw: [s for s in ob.clusters(P, plane, log=quiet, P_depth=raw) if s.level == 1]
    assert len(up(None)) == 1
    found = up(np.concatenate([lost, seen]))
    assert len(found) == 2                                    # the lost one, and the other not twice
    assert abs(found[1].centre[0] - 0.415) < 0.005


def _build_with(masks, seeds):
    b = build.Build.__new__(build.Build)
    b.seeds, b.masks, b.median_depth, b.log = seeds, masks, {}, lambda *a: None
    return b


def test_what_an_object_stands_on_hides_none_of_it_and_a_sharp_mask_is_used():
    v = dict(name="left plate", group="left", plate=True, K=K, T=look_at(FIXED[0], AT), w=W, h=H,
             valid=np.ones((H, W), bool), img=None)
    toy, sharp_toy, book, beside = (np.zeros((H, W), bool) for _ in range(4))
    toy[100:130, 100:130], sharp_toy[102:128, 102:128], book[60:200, 60:200], beside[100:130, 125:150] = (True,) * 4
    seed = lambda i, level: types.SimpleNamespace(id=i, level=level, plane=(np.array([0.0, 0, 1]), 0.0), centre=AT, Q=None)
    e = lambda m, **k: [dict(view=v, mask=m, ok=True, **k)]
    b = _build_with({0: e(toy, sharp=sharp_toy), 1: e(book), 2: e(beside)}, [seed(0, 1), seed(1, 0), seed(2, 1)])
    (_, m, ign), = b.fit_inputs(b.seeds[0])[0]
    assert (m == sharp_toy).all()
    assert (ign == (beside & ~sharp_toy)).all()               # the book round the toy is known not to be the toy


def test_sharp_outlines_let_the_hull_replace_a_part_that_misses_them():
    shape, good = dict(left=0.8, right=0.6), dict(left=0.95, right=0.9)
    assert heldout.outline_hull("shape", dict(shape=shape, hull=good))
    assert not heldout.outline_hull("shape", dict(shape=dict(left=0.88, right=0.86), hull=good))   # good enough: stays
    assert not heldout.outline_hull("shape", dict(shape=shape, hull=dict(left=0.95, right=0.62)))
    assert not heldout.outline_hull("hull", dict(shape=shape, hull=good))


def test_a_refused_mask_is_found_again_by_the_other_views_hull():
    V, F = _tee()
    pv = _view("right plate", "right", FIXED[1])
    v = dict(name=pv.name, group=pv.group, K=K, T=pv.T, w=W, h=H, valid=np.ones((H, W), bool),
             img=np.zeros((H, W, 3), np.uint8))
    true = heldout.silhouette(V, F, pv)

    class Sam:
        """Clicked on the T it gives the T, elsewhere the whole crop; as sure of either."""
        def segment(self, img, boxes, points, labels):
            x0, y0, x1, y1 = sharp.crop_box(self.box, W, H)
            S = np.array([img.shape[1] / (x1 - x0), img.shape[0] / (y1 - y0)])
            out = []
            for p in points:
                x, y = np.floor((np.array(p[0]) + 0.5) / S + [x0, y0]).astype(int)
                full = cv2.resize(true[y0:y1, x0:x1].astype(np.uint8), img.shape[1::-1], interpolation=0) > 0
                out.append(full if true[y, x] else np.ones(img.shape[:2], bool))
            return np.array(out), np.full(len(out), 0.9)
    e = dict(mask=np.zeros((H, W), bool), ok=False, box=[10.0, 10, 60, 60])
    sam, c = Sam(), V.mean(0)
    # the others' hull 4 mm beside it, and one far wider than the T with its middle beside it: it is only a bound
    for wide, by in ((1.0, [0.004, 0, 0]), (2.5, [0, 0.03, 0.02])):
        hull = (c + (V - c) * wide + by, F)
        sam.box = sharp._box(np.argwhere(heldout.silhouette(*hull, pv))[:, ::-1].astype(float), W, H)
        m = sharp.refine(sam, v, e, _surface(V, F, 200), lambda: hull)
        assert m is not None and (m & true).sum() / (m | true).sum() > 0.85
        assert sharp.refine(sam, v, e, _surface(*hull, 200) + [0, 0, 0.5], lambda: hull) is None     # no raw point there
    assert sharp.refine(sam, v, e, None, lambda: None) is None
