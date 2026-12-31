"""Things that touch (divide.py): one cluster of the height map becomes the things it holds; one thing that looks like two
stays one. CPU, synthetic: two fixed cameras' depth of rendered boxes, and pictures whose colours say what SAM answers."""
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
import torch
from scipy import ndimage

from synth import box
from teleop_recon import divide, hollow, objects as ob, raster
from teleop_recon.build import Build
from teleop_recon.geom import look_at
from teleop_recon.prim import PinView

UP = (np.array([0.0, 0, 1]), 0.0)
K, W, H = np.array([[420.0, 0, 199.5], [0, 420.0, 149.5], [0, 0, 1]]), 400, 300
EYES = [(-0.45, 0.45, 0.55), (0.45, -0.45, 0.55)]
quiet = lambda *a: None


class Sam:
    """Answers for a point with the part of the thing under it and, whole=True, with the thing: the picture's first two
    channels name them."""
    def __init__(self, whole=True):
        self.whole, self.asked = whole, []

    def ask(self, img, pts, keep):
        self.asked.append(len(pts))
        small, m, q = np.rint(cv2.resize(img, (256, 256), interpolation=cv2.INTER_NEAREST) / 20.0), [], []
        for x, y in np.rint(pts).astype(int):
            for c in (0, 1, 1):
                of = np.rint(img[y, x, c] / 20.0)
                m.append(small[..., c] == of)
                q.append(0.9 if of > 0 and (c == 0 or self.whole) else 0.3)
        return torch.as_tensor(np.stack(m), dtype=torch.float32) * 10 - 5, np.array(q, np.float32)


def scene(*things):
    """(the fixed cameras (divide.points), the seed that holds everything, per camera which thing each pixel shows). things:
    each a list of (mesh, does each of its faces look different)."""
    V, F = [np.array([[-1.0, -1, 0], [1, -1, 0], [1, 1, 0], [-1, 1, 0]])], [np.array([[0, 1, 2], [0, 2, 3]])]
    of, part, n = [np.zeros((2, 2), int)], 0, 4
    for t, meshes in enumerate(things):
        for (v, f), sides in meshes:
            N = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]])
            side = np.unique(np.round(N / np.linalg.norm(N, axis=1, keepdims=True), 1), axis=0, return_inverse=True)[1].ravel()
            of.append(np.stack([part + 1 + (side if sides else 0 * side), 0 * side + t + 1], 1))
            part, n = of[-1][:, 0].max(), n + len(v)
            V.append(v), F.append(f + n - len(v))
    V, F, of = np.concatenate(V), np.concatenate(F), np.concatenate(of)
    cams, shown, all_ = [], [], np.ones((H, W), bool)
    for k, e in enumerate(EYES):
        T = look_at(e, (0, 0, 0.03))
        d, tri, _ = raster.render(V, F, T, K, W, H)
        d, name = d[0].cpu().numpy(), of[np.maximum(tri[0].cpu().numpy(), 0)]
        img = np.dstack([name * 20, name[..., :1]]).astype(np.uint8)
        v = dict(name=f"cam{k}", group=f"cam{k}", K=K, T=T, w=W, h=H, img=img, valid=all_, plate=True, near=dict(img=img, valid=all_))
        cams.append(divide.points(v, PinView(v["name"], v["group"], K, T, W, H), d))
        shown.append(name[..., 1])
    P = np.concatenate([c[1] for c in cams])
    P = P[(P[:, 2] > 0.004) & (abs(P[:, :2]).max(1) < 0.3)]
    ij = np.floor(P @ np.stack(ob.plane_basis(UP[0]), 1) / ob.GRID).astype(int)
    i0 = ij.min(0) - 2
    cells = np.zeros(ij.max(0) - i0 + 3, bool)
    cells[tuple((ij - i0).T)] = True
    return cams, ob.Seed(0, P, (ndimage.binary_closing(cells, iterations=1) | cells, i0), UP, ob.GRID), shown


def right(shown, cams, got, t):
    """The outlines found of thing t against what the pictures show of it."""
    for v, m, _ in got:
        k = [c[0] is v for c in cams].index(True)
        true = shown[k] == t
        assert (m & true).sum() > 0.88 * (m | true).sum()


def test_boxes_side_by_side_come_apart():
    cams, s, shown = scene([(box((-0.05, 0, 0), (0.10, 0.12, 0.05)), True)], [(box((0.04, 0, 0), (0.08, 0.09, 0.09)), True)])
    got = divide.split(s, cams, Sam(), log=quiet)
    assert len(got) == 2
    for (a, out), t, h, x in zip(got, (1, 2), (0.05, 0.09), (-0.05, 0.04)):       # the lower one first
        assert abs(a.height - h) < 0.002 and a.on is None and a.level == 0 and not a.platform
        assert abs(a.Q[:, 0].mean() - x) < 0.015 and len(out) == 2
        right(shown, cams, out, t)
    assert not (got[0][0].cells[0] & got[1][0].cells[0]).any()


def test_a_box_on_another_one_stands_on_it():
    """Each camera sees another side of the lower box, and neither its middle."""
    cams, s, shown = scene([(box((0, 0, 0), (0.15, 0.13, 0.05), 0.2), True)], [(box((0, 0, 0.05), (0.09, 0.08, 0.06), 0.3), True)])
    (low, a), (high, b) = divide.split(s, cams, Sam(), log=quiet)
    assert high.on is low and high.level == 1 and low.platform and abs(low.top_m - 0.05) < 0.002 and low.on is None
    assert abs(high.height - 0.06) < 0.003 and abs(high.plane[1] + 0.05) < 0.002       # over the lower one's top
    assert low.footprint_fn(0.0)(np.array([[0.0, 0, 0.02]])).all()                   # it reaches under the other one
    right(shown, cams, a, 1), right(shown, cams, b, 2)


def test_what_hangs_in_the_air_belongs_to_what_holds_it():
    """The strut of a tripod's leg: an outline and a border of its own, and nothing under it but the table that is seen."""
    leg, strut = box((0, 0, 0), (0.05, 0.05, 0.15)), box((0.075, 0, 0.09), (0.10, 0.03, 0.02))
    cams, s, _ = scene([(leg, True)], [(strut, True)])
    assert divide.split(s, cams, Sam(), log=quiet) == []
    cams, s, _ = scene([(leg, False)], [(strut, False)], [(box((-0.055, 0, 0), (0.06, 0.09, 0.05)), True)])
    got = divide.split(s, cams, Sam(), log=quiet)                    # the box beside the leg is still a thing of its own
    assert len(got) == 2 and [round(a.height, 2) for a, _ in got] == [0.05, 0.15]
    assert got[1][0].footprint_fn(0.0)(np.array([[0.09, 0, 0.1]])).all()               # and the strut is the leg's


@pytest.mark.parametrize("name, thing", [
    ("a box in two colours", [(box((-0.03, 0, 0), (0.06, 0.10, 0.07)), False), (box((0.03, 0, 0), (0.06, 0.10, 0.07)), False)]),
    ("a book with a print", [(box((0, 0, 0), (0.15, 0.20, 0.03)), False), (box((0.01, 0.02, 0.03), (0.08, 0.09, 0.0002)), False)]),
])
def test_what_only_looks_like_two_stays_one(name, thing):
    """SAM names the colours and never the whole thing: no border between them is one in the depth."""
    cams, s, _ = scene(thing)
    assert divide.split(s, cams, Sam(whole=False), log=quiet) == []


def test_one_outline_over_all_of_it_is_enough():
    """A mug with its handle: the first few questions tell, and no more are asked."""
    cams, s, _ = scene([(box((0, 0, 0), (0.08, 0.08, 0.09), 0, 0.039), False), (box((0.055, 0, 0.03), (0.03, 0.012, 0.04)), False)])
    sam = Sam()
    assert divide.split(s, cams, sam, log=quiet) == [] and sam.asked == [divide.FEW] * 2


def _one(c):
    """This camera's picture shows everything on the table as one thing."""
    for img in (c[0]["img"], c[0]["near"]["img"]):
        img[img.max(2) > 0] = 20


def test_one_picture_of_one_thing_is_enough_to_cut_nothing():
    """Whatever the other one shows; it may still give a joint: the flush ones below."""
    cams, s, _ = scene([(box((0, 0, 0), (0.12, 0.12, 0.14)), True)], [(box((0.09, 0.09, 0), (0.08, 0.08, 0.06), np.pi / 4), True)])
    assert len(divide.split(s, cams, Sam(), log=quiet)) == 2
    _one(cams[1])
    assert divide.split(s, cams, Sam(), log=quiet) == []


class Hinting(Sam):
    """Unsure answers to the few questions besides: the left half of what is on the table."""
    def ask(self, img, pts, keep):
        m, q = super().ask(img, pts, keep)
        if img.shape[:2] == (H, W):
            half = m[q > 0.8].amax(0)
            half[:, 128:] = -5
            m, q = torch.cat([m, half[None], half[None]]), np.append(q, [0.7, 0.7])
        return m, q


def test_a_low_thing_behind_a_tall_one_comes_apart_though_one_camera_shows_only_the_tall_one():
    """That picture shows one thing because the other one is hidden: it says nothing about the two."""
    c = np.array([-1.0, 1]) / 2 ** 0.5                      # to the first camera
    cams, s, shown = scene([(box((*(-0.03 * c), 0), (0.10, 0.10, 0.12), np.pi / 4), True)],
                           [(box((*(0.045 * c), 0), (0.05, 0.11, 0.04), np.pi / 4), True)])
    _one(cams[1])
    got = divide.split(s, cams, Sam(), log=quiet)
    assert [round(a.height, 2) for a, _ in got] == [0.04, 0.12]
    right(shown, cams, got[0][1], 2)


def test_a_mallet_whose_head_one_camera_does_not_see_stays_one():
    """The other picture has an outline around head and handle."""
    c = np.array([-1.0, 1]) / 2 ** 0.5
    head, handle = box((*(0.05 * c), 0), (0.05, 0.10, 0.05), np.pi / 4), box((*(-0.045 * c), 0), (0.14, 0.03, 0.03), np.pi / 4)
    cams, s, _ = scene([(head, False), (handle, False)])
    _one(cams[1])
    assert divide.split(s, cams, Sam(), log=quiet) == []


@pytest.mark.parametrize("real, whole, pieces", [(0.96, 0, 2), (0.47, 0, 1), (0.96, divide.VOTES, 1)])
def test_one_picture_alone_must_tell_two_things_clearly(monkeypatch, real, whole, pieces):
    """The other picture shows only the first 100 mm. A torch behind a carton had a border of 0.96, a mallet's head one of 0.47."""
    x = np.stack(np.meshgrid(np.arange(0, 0.15, 0.005), np.arange(0, 0.05, 0.005)), -1).reshape(-1, 2)
    P = np.c_[x, 0.03 + 0 * x[:, 0]]
    def view(P, lab, one, **more):
        on = np.ones(len(P), bool)
        return dict(P=P, on=on, area=2.5e-5 * on, lab=lab, one=one, held=on if one else None, found=[(on, None, 0.9)], sure=np.tile(on, (whole, 1)), **more)
    lab = (P[:, 0] > 0.099).astype(int)
    views = [view(P, lab, False, meet={(0, 1): (200, real)}), view(P[lab == 0], None, True, meet={})]
    monkeypatch.setattr(divide, "judged", lambda e, up: e)
    a, b = divide.heard(views, np.eye(3)[:, :2]) or views[1:] * 2
    assert len(np.unique(a["lab"])) == pieces and (pieces == 1 or (np.unique(b["lab"]).tolist(), a["told"], b["told"]) == ([0], [0], [0]))


@pytest.mark.parametrize("cut_off, count", [(True, 2), (False, 3)])
def test_a_piece_its_pictures_end_cuts_off_is_part_of_what_the_other_picture_shows_there(cut_off, count):
    """A bowl beside a notebook. One picture ends in the bowl: it shows 6 cm2 of its far rim, 28 to 37 mm high. The other one
    shows the bottom inside, 11 mm high: no common surface, two heights, and they were two things."""
    x = np.stack(np.meshgrid(np.arange(-0.08, 0.3, 0.004), np.arange(-0.1, 0.1, 0.004)), -1).reshape(-1, 2)
    r = np.linalg.norm(x, axis=1)
    book, bottom, rim = x[x[:, 0] > 0.07], x[r < 0.05], x[(r > 0.05) & (r < 0.057) & (x[:, 0] > 0.02)]
    def view(piece, h, **more):
        P = np.r_[np.c_[book, 0.028 + 0 * book[:, 0]], np.c_[piece, h]]
        return dict(P=P, N=np.tile((0.0, 0.0, 1.0), (len(P), 1)), h=P[:, 2], pitch=np.full(len(P), 0.004), area=np.full(len(P), 1.6e-5),
                    lab=np.r_[np.zeros(len(book), int), np.ones(len(piece), int)], meet={(0, 1): (50, 1.0)}, **more)
    a = view(bottom, 0.011 + 0 * bottom[:, 0], top={0: 0.028, 1: 0.011})
    b = view(rim, np.linspace(0.028, 0.037, len(rim)), top={0: 0.028})
    a["edge"], b["edge"] = np.zeros(len(a["P"]), bool), cut_off & (b["lab"] == 1)
    L = divide.things([a, b], np.eye(3)[:, :2])
    assert len(np.unique(np.concatenate(L))) == count and L[0][0] == L[1][0] != L[1][-1]
    assert (L[0][-1] == L[1][-1]) == cut_off


def test_a_picture_ends_where_it_holds_nothing_more():
    """eyes() marks the points beside the end of what a camera sees, and none in the middle of it."""
    cams, s, _ = scene([(box((0, 0, 0), (0.12, 0.12, 0.05)), False)])
    assert not any(e["edge"][e["on"]].any() for e in divide.eyes(s, cams))
    v, _, px, *_ = cams[0]
    end = np.median(px[:, 0])
    v["near"]["valid"] = v["near"]["valid"].copy()
    v["near"]["valid"][:, int(end):] = 0
    e = divide.eyes(s, cams)[0]
    assert e["edge"][np.abs(e["px"][:, 0] - end) < 1].all() and not e["edge"][e["px"][:, 0] < end - 40].any()


def test_a_mallet_that_touches_a_roll_is_not_cut_with_it():
    """The few questions have an outline around head and handle and leave the roll out; asked all over, the pictures show head
    and handle too, with a real border and tops at two heights."""
    head, handle = box((0, 0, 0), (0.05, 0.09, 0.06)), box((0.09, 0, 0), (0.13, 0.03, 0.03))
    cams, s, _ = scene([(head, False)], [(handle, False)], [(box((-0.036, 0.02, 0), (0.022, 0.025, 0.03)), False)])
    for c in cams:
        c[0]["img"] = c[0]["img"].copy()
        c[0]["img"][np.isin(c[0]["img"][..., 0], (20, 40))] = 20
    got = divide.split(s, cams, Hinting(), log=quiet)
    assert [round(a.height, 2) for a, _ in got] == [0.03, 0.06] and got[1][0].cells[0].sum() * ob.GRID ** 2 > 0.007


def test_a_small_thing_before_a_large_one_is_no_part_of_it():
    """Less than a tenth of what shows, in both pictures."""
    cams, s, _ = scene([(box((0, 0, 0), (0.17, 0.17, 0.12)), False)], [(box((0.115, 0.03, 0), (0.05, 0.05, 0.025)), False)])
    for e in divide.eyes(s, cams):
        assert e["area"][e["on"] & (e["P"][:, 0] > 0.088)].sum() < (1 - divide.WHOLE) * e["area"][e["on"]].sum()
    got = divide.split(s, cams, Sam(), log=quiet)
    assert [round(a.height, 3) for a, _ in got] == [0.025, 0.12]


def test_one_thing_stays_one_when_a_hint_has_it_asked_all_over():
    """A mallet: whole pictures show one thing, the enlarged ones head and handle. A hint may ask; it takes back no answer."""
    head, handle = box((0, 0, 0), (0.05, 0.09, 0.06)), box((0.09, 0, 0), (0.13, 0.03, 0.03))
    cams, s, _ = scene([(head, False)], [(handle, False)])
    assert len(divide.split(s, cams, Sam(), log=quiet)) == 2
    for c in cams:
        c[0]["img"] = c[0]["img"].copy()
        c[0]["img"][c[0]["img"].max(2) > 0] = 20
    sam = Hinting()
    assert divide.split(s, cams, sam, log=quiet) == [] and len(sam.asked) == 4


def test_two_things_flush_on_each_other_stay_together_with_the_height_of_their_joint():
    """No top of the lower one is seen: a level for the stack. One camera that sees the side is enough, whatever the other says."""
    cams, s, _ = scene([(box((0, 0, 0), (0.12, 0.10, 0.04)), False)], [(box((0, 0, 0.04), (0.112, 0.092, 0.03)), False)])
    _one(cams[1])
    assert divide.split(s, cams, Sam(), log=quiet) == []
    h, = divide.flush(s, 0.07)
    assert abs(h - 0.04) < 0.003
    _one(cams[0])
    assert divide.split(s, cams, Sam(), log=quiet) == [] and divide.flush(s, 0.07) == []


def test_what_stands_behind_a_lower_thing_without_a_top_does_not_lie_on_it():
    """From the front the box begins where the slope before it ends, like a book on a book. But the slope stands out by all
    its depth."""
    c = np.array([-1.0, 1]) / 2 ** 0.5                      # to the first camera
    V, F = box((*(0.025 * c), 0), (0.10, 0.05, 0.04), np.pi / 4)
    V[:, 2] = np.where(V[:, 2] > 0, 0.04 - 0.76 * (V[:, :2] @ c), 0)
    cams, s, _ = scene([((V, F), False)], [(box((*(-0.03 * c), 0), (0.10, 0.06, 0.09), np.pi / 4), False)])
    assert divide.look(s, cams, Sam()) and s.joints == []


def test_a_board_or_a_print_on_a_layer_is_no_layer():
    """Two layers, and a strip of the lower one with a real border of its own: the largest pieces that hold the cluster count."""
    z = np.repeat(np.linspace(0.001, 0.079, 40), 25)
    lab = np.select([z < 0.036, z < 0.040], [0, 1], 2)
    e = dict(h=z, lab=lab, on=np.ones(len(z), bool), area=np.full(len(z), 1e-5), top={}, meet={(0, 1): (400, 0.6), (1, 2): (400, 0.6), (0, 2): (400, 0.09)})
    assert divide.joints(e) == {}                           # its border with the strip makes no joint
    e["meet"][0, 2] = 400, 0.3
    (k, (h, n)), = divide.joints(e).items()
    assert k == (0, 2) and abs(h - 0.038) < 0.002 and n == 120
    e["h"] = np.where(lab == 2, z + 0.03, z)                # what hangs over it lies on nothing
    assert divide.joints(e) == {}


@pytest.mark.parametrize("on_it", [False, True])
def test_flush_things_become_levels_of_a_stack(on_it):
    """Alone or, with something on them, as a platform: the build gives each a seed with its own box."""
    things = [[(box((0, 0, 0), (0.22, 0.16, 0.04)), False)], [(box((0, 0, 0.04), (0.212, 0.152, 0.03)), False)]]
    cams, s, _ = scene(*things, *([[(box((0, 0, 0.07), (0.05, 0.05, 0.05)), True)]] if on_it else []))
    it = object.__new__(Build)
    it.seeds, it.masks, it.stacks, it.log, it.debug = ob.clusters(s.P, UP, None, 0.5, log=quiet), {}, [], quiet, None
    it.raw_points, it.view_list = lambda h: s.P, [dict(c[0]) for c in cams]
    it.median_depth = {c[0]["group"]: c for c in cams}
    it._refine_levels, it._fit_levels = None, lambda s, slabs: slabs       # levels.fit has the first word on them
    it._segment_stack = lambda sam, levels: None
    assert [a.platform for a in it.seeds].count(True) == on_it
    with pytest.MonkeyPatch.context() as mp:
        mp.setattr(divide, "points", lambda v, *c: c)
        it.split_stacks(None)
        assert len(it.seeds) == 1 + on_it                   # their sides are one: the older ways see one box
        it.split_stacks(Sam(), True)
    up, low = [a for a in it.seeds if a.flush]
    assert up.on is low and low.on is None and len(it.seeds) == 2 + on_it
    assert abs(low.slab.top - 0.04) < 0.003 and up.slab.base == low.slab.top and abs(up.slab.top - 0.07) < 0.003
    assert all(a.on is up for a in it.seeds if not a.flush)


def test_an_outline_over_all_of_it_counts_only_if_it_is_surer_than_its_parts():
    """A bin and the carton beside it: SAM is sure of each, and less of both together."""
    n = np.arange(100)
    a, b, on, area = n < 70, n >= 70, np.ones(100, bool), np.full(100, 1e-4)
    assert divide.pieces([a, a | b, b], on, area)[0] is None and divide.pieces([a | b, a, b], on, area)[0] is None
    assert (divide.pieces([a, b, a | b], on, area)[0] == np.where(a, 1, 2)).all()
    # one over all that takes in much that isn't the cluster's (a hollow of it, the ground) is no word that it is one thing
    most, pen = n < 60, n < 8
    assert divide.pieces([on, pen], on, area, on)[0] is None
    lab = divide.pieces([on, pen], most, area, on)[0]
    assert (lab[pen] == lab[0]).all() and (lab[most & ~pen] != lab[0]).all()


def test_what_a_level_cut_out_whole_stays_whole():
    """One camera sees a roll's side and the other one its top: no surface in common, and a side has no height to compare."""
    y = np.linspace(-0.04, 0.04, 17)
    side, top = (np.stack([np.full(g[0].size, -0.05) if k else g[0].ravel(), g[1].ravel(), g[0].ravel() if k else np.full(g[0].size, 0.045)], 1)
                 for k, g in ((1, np.meshgrid(np.linspace(0.005, 0.02, 4), y)), (0, np.meshgrid(np.linspace(-0.04, 0.05, 19), y))))
    view = lambda P, n, t: dict(P=P, N=np.tile(np.array(n, float), (len(P), 1)), h=P[:, 2], pitch=np.full(len(P), 0.003), lab=np.zeros(len(P), int), meet={}, top=t)
    views, plan = [view(side, (-1, 0, 0), {}), view(top, (0, 0, 1), {0: 0.045})], np.eye(3)[:, :2]
    assert [set(x) for x in divide.things(views, plan)] == [{0}, {1}]
    for w, k in zip(views, (0, 0)):
        w["core"] = {0: k}
    assert [set(x) for x in divide.things(views, plan)] == [{0}, {0}]
    views[1]["core"] = {0: 1}
    assert [set(x) for x in divide.things(views, plan)] == [{0}, {1}]


def test_a_board_between_the_things_on_it_is_no_bridge():
    """Two things on a flat board, or beside it: the level that parts them drops the board's middle; the pictures tell."""
    board, one, two = box((0, 0, 0), (0.26, 0.15, 0.015)), box((-0.08, 0, 0.015), (0.06, 0.08, 0.04)), box((0.17, 0, 0), (0.08, 0.08, 0.06))
    for things, n in ([[board], [one], [two]], 3), ([[one], [two]], 2):
        cams, s, _ = scene(*([(m, True)] for m, in things))
        seeds = ob._clusters(s.P, UP, log=quiet)
        assert len(seeds) == 2 and [a.whole is not None for a in seeds] == [n == 3] * 2
        it = SimpleNamespace(seeds=seeds, masks={}, log=quiet, arm_kept=None, view_list=[dict(c[0]) for c in cams])
        it.median_depth = {c[0]["group"]: c for c in cams}
        it._segment, it.looks = lambda sam, only: [it.masks.setdefault(k, []) for k in only], lambda: [(c[5], c[1]) for c in cams]
        with pytest.MonkeyPatch.context() as mp:
            mp.setattr(divide, "points", lambda v, *c: c)
            Build.split_touching(it, Sam())
        assert len(it.seeds) == n and [a.id for a in it.seeds] == list(range(n))
        if n == 3:
            low, = [a for a in it.seeds if a.platform]
            assert abs(low.top_m - 0.015) < 0.002 and sorted((a.on is low, round(a.height, 2)) for a in it.seeds if a is not low) == [
                (False, 0.06), (True, 0.04)]


def test_the_build_gives_each_thing_a_number_of_its_own_and_its_outlines(monkeypatch):
    a, b, c = (SimpleNamespace(id=k, ring=None, platform=False, on=None, level=0, whole=None) for k in (0, 1, 1))
    m, v = np.zeros((40, 40), bool), dict(name="left", group="left", plate=True, w=40, h=40, valid=np.ones((40, 40), bool))
    m[10:20, 10:20], v["valid"][:, :12] = True, False
    other, first = dict(view=v, mask=m), dict(view=dict(plate=False), mask=m)
    monkeypatch.setattr(divide, "points", lambda *x: x)
    monkeypatch.setattr(hollow, "find", lambda *x, **k: [])
    monkeypatch.setattr(divide, "split", lambda s, *x, **k: [(b, [(v, m, 0.9)]), (c, [])] if s is it.seeds[1] and s is not b else [])
    it = SimpleNamespace(seeds=[a, SimpleNamespace(id=1, ring=None, platform=False, on=None, level=0, whole=None),
                                SimpleNamespace(id=2, ring=None, platform=True, on=None, level=0, whole=None)],
                         masks={0: [other], 1: ["the cluster's"], 2: []}, view_list=[v], median_depth={"left": (0, 0)}, log=quiet, arm_kept=None, looks=lambda: [])
    it._segment = lambda sam, only: [it.masks.setdefault(k, []).append(dict(first)) for k in only]
    Build.split_touching(it, None)
    assert [s.id for s in it.seeds] == [0, 1, 2, 3] and it.seeds[1] is b and it.seeds[3] is c
    assert it.masks[0] == [other] and len(it.masks[1]) == 2 and len(it.masks[3]) == 1
    e = it.masks[1][0]
    assert e["ok"] and e["view"] is v and e["mask"][:, 12:].sum() == 80 and not e["mask"][:, :12].any() and e["sharp"] is e["mask"]


@pytest.mark.parametrize("at, size, apart", [((0.03, 0, 0), (0.015, 0.10, 0.07), True), ((0.05, 0, 0), (0.05, 0.10, 0.15), True),
                                             ((0, 0, 0.05), (0.07, 0.10, 0.04), False)])
def test_what_leans_on_a_platform_is_asked_with_it(at, size, apart):
    """With the arm camera's points the top of a box is a level of the cluster, and what stands beside it, higher, was cut
    there: its upper part stood on the box, two thirds of its outline or little of it. What does stand on the box keeps its
    outline, and stays there."""
    low, high = box((-0.04 if apart else 0, 0, 0), (0.12, 0.13, 0.05)), box(at, size)
    cams, s, _ = scene([(low, True)], [(high, True)])
    up = s.P[:, 2] > 0.053
    base, top = ob.Seed(0, s.P[~up], s.cells, UP, ob.GRID), ob.Seed(1, s.P[up], s.cells, (UP[0], -0.05), ob.GRID)
    base.platform, base.top_m, top.on, top.level = True, 0.05, base, 1
    it = SimpleNamespace(seeds=[base, top], masks={}, log=quiet, arm_kept=None, view_list=[dict(c[0]) for c in cams])
    it.median_depth = {c[0]["group"]: c for c in cams}
    it._segment, it.looks = lambda sam, only: [it.masks.setdefault(k, []) for k in only], lambda: [(c[5], c[1]) for c in cams]
    with pytest.MonkeyPatch.context() as mp:
        mp.setattr(divide, "points", lambda v, *c: c)
        Build.split_touching(it, Sam())
    if not apart:
        assert it.seeds == [base, top]
        return
    assert [(a.id, a.on, a.platform) for a in it.seeds] == [(0, None, False), (1, None, False)]
    assert sorted(round(a.height, 2) for a in it.seeds) == [0.05, size[2]]
    assert divide.goes_on(top, cams, Sam())


@pytest.mark.parametrize("rise, front, things", [(0.0, True, 1), (0.012, False, 2)])
def test_a_piece_too_narrow_to_leave_its_edge_out_is_judged_all_the_same(rise, front, things):
    """0.9 m from a wide depth camera two rows of points lie on a strip, all of them at its edge. It is the top of a cube
    of 33 mm, over the front that ends 6 mm lower: they bend outward, one thing. Or it is a pen on a book: two."""
    pitch, scale, slant = 0.0054, 800.0, 0.0054 * np.sqrt(2)
    x, z = np.arange(7) * pitch, 0.04
    strip = [(a, slant * r - rise, z + rise) for r in (0.0, 0.6) for a in x]
    other = [(a, 0.0, z - slant * r) if front else (a, -slant * r, z) for r in (0.8, 1.8, 2.8, 3.8) for a in x]
    P, lab = np.array(strip + other), np.repeat([0, 1], (14, 28))
    all_ = lambda v: np.full(len(P), v)
    N = divide.normals(P, lab, np.array([0.0, -0.65, 0.69]), all_(pitch))
    px = scale * P @ np.array([[1.0, 0, 0], np.array([0, -1, -1]) / np.sqrt(2)]).T
    meet = divide.borders(P, N, px, lab, all_(scale), all_(pitch))
    view = dict(P=P, N=N, h=P[:, 2], pitch=all_(pitch), lab=lab, meet=meet, top={})
    assert len(np.unique(divide.things([view], np.eye(3)[:, :2])[0])) == things, meet


def test_an_open_box_that_touched_something_is_hollow_when_it_is_apart():
    """The rim of a mug or an open box is looked for in a cluster; one that held a second thing had none."""
    walls = [box((-0.06, 0, 0), (0.12, 0.10, 0.005))] + [box(at, size) for at, size in (
        ((-0.1175, 0, 0), (0.005, 0.10, 0.06)), ((-0.0025, 0, 0), (0.005, 0.10, 0.06)),
        ((-0.06, 0.0475, 0), (0.12, 0.005, 0.06)), ((-0.06, -0.0475, 0), (0.12, 0.005, 0.06)))]
    cams, s, shown = scene([(m, False) for m in walls], [(box((0.045, 0, 0), (0.08, 0.10, 0.06)), True)])
    it = SimpleNamespace(seeds=[s], masks={}, log=quiet, arm_kept=None, view_list=[dict(c[0]) for c in cams])
    it.median_depth = {c[0]["group"]: c for c in cams}
    it._segment, it.looks = lambda sam, only: [it.masks.setdefault(k, []) for k in only], lambda: [(c[5], c[1]) for c in cams]
    with pytest.MonkeyPatch.context() as mp:
        mp.setattr(divide, "points", lambda v, *c: c)
        mp.setattr(hollow, "whole", lambda sam, parts, *x: len(parts) < 5)       # the pictures' word on it: test_hollow.py
        Build.split_touching(it, Sam())
    assert [a.id for a in it.seeds] == [0, 1] and sorted(a.ring is not None for a in it.seeds) == [False, True]
    a, = [a for a in it.seeds if a.ring is not None]
    lo, hi = a.ring.c.min(0), a.ring.c.max(0)
    assert np.abs(np.sort(hi - lo) - (0.10, 0.12)).max() < 0.008 and a.footprint_fn(0)(np.array([[-0.06, 0, 0.0]])).all()


@pytest.mark.parametrize("wide, things", [(0.20, 2), (0.04, 2), (0.03, 1)])
def test_a_cup_in_a_heap_does_not_make_the_heap_one_hollow_thing(wide, things):
    """The rim is looked for at the highest tops alone: a tall open box beside a low one has it, and so has all they cover."""
    walls = [box((-0.06, 0, 0), (0.08, 0.08, 0.005))] + [box(at, size) for at, size in (
        ((-0.0975, 0, 0), (0.005, 0.08, 0.07)), ((-0.0225, 0, 0), (0.005, 0.08, 0.07)),
        ((-0.06, 0.0375, 0), (0.08, 0.005, 0.07)), ((-0.06, -0.0375, 0), (0.08, 0.005, 0.07)))]
    cams, s, _ = scene([(m, False) for m in walls], [(box((-0.015 + wide / 2, 0, 0), (wide, 0.14 if things > 1 else 0.03, 0.03)), True)])
    looks = [(c[5], c[1]) for c in cams]
    (parts, r), = hollow.find([s], looks, None, [], log=quiet)
    s = hollow.join(parts, r)
    assert hollow.holds(s) == (things == 1)
    it = SimpleNamespace(seeds=[s], masks={}, log=quiet, arm_kept=None, view_list=[dict(c[0]) for c in cams], looks=lambda: looks)
    it.median_depth = {c[0]["group"]: c for c in cams}
    it._segment = lambda sam, only: [it.masks.setdefault(k, []) for k in only]
    with pytest.MonkeyPatch.context() as mp:
        mp.setattr(divide, "points", lambda v, *c: c)
        mp.setattr(hollow, "whole", lambda *x: True)
        Build.split_touching(it, Sam())
    assert len(it.seeds) == things and sum(a.ring is not None for a in it.seeds) == 1
    assert things == 1 or all(hollow.holds(a) for a in it.seeds if a.ring is not None)


def test_a_pen_that_lies_on_a_book_is_on_it():
    """It is hardly higher than the book, so by its height alone it stood beside it, on ground that was the book's: a thing
    without a cell of its own."""
    book, pen = box((0, 0, 0), (0.20, 0.14, 0.012)), box((0.02, 0.01, 0.012), (0.13, 0.018, 0.012), 0.4)
    cams, s, _ = scene([(book, False)], [(pen, False)])
    got = [a for a, _ in divide.split(s, cams, Sam(), log=quiet)]
    assert [a.on for a in got] == [None, got[0]] and got[0].platform
    area = [a.cells[0].sum() * ob.GRID ** 2 for a in got]
    assert abs(area[0] - 0.028) < 0.005 and 0.0018 < area[1] < 0.004, area


def test_what_has_no_ground_of_its_own_is_part_of_its_neighbour(monkeypatch):
    """A bottle's cap, which one picture parts from the bottle: the ground under it is the bottle's, and nothing level is."""
    cams, s, _ = scene(*([(box((x, 0, 0), (0.06, 0.09, h)), False)] for x, h in ((-0.061, 0.05), (0, 0.07), (0.061, 0.09))))
    real = divide.standing

    def standing(*a):
        out = real(*a)
        if len(a[5]) == 3:
            out[0][1].cells[0][:] = False
        return out
    assert len(divide.split(s, cams, Sam(), log=quiet)) == 3
    monkeypatch.setattr(divide, "standing", standing)
    got = [a for a, _ in divide.split(s, cams, Sam(), log=quiet)]
    assert len(got) == 2 and all(a.cells[0].sum() * ob.GRID ** 2 > 0.005 for a in got) and sum(len(a.P) for a in got) == len(s.P)
