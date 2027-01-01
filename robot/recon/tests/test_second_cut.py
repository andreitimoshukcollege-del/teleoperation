"""The second pass's pictures for the shape network (teleop_recon.second: ask, whole, cut) on a made-up table: boxes whose cut-outs are
only halves, and a stand-in for the mask network that knows the things. No recording, no network, no graphics card."""
import types

import cv2
import numpy as np
import pytest
from test_second_fit import GROUND, H, K, PLANE, TRUE, W, box, camera

from teleop_recon.second import ask, cut
from teleop_recon.second import case as cases
from teleop_recon.second.whole import N, tidy, unpack

LEFT, RIGHT, BLUE = 0, 2, 1             # the cut-outs: two halves of one box, and another box


def things_in(v):
    """(depth, which thing: 0 the table, 1 and 2 the boxes) as camera v sees them."""
    d = np.stack([cases.seen_from(v.K, v.T, W, H, m) for m in (GROUND, TRUE[0], TRUE[1])])
    d = np.where(d > 0, d, np.inf)
    return d.min(0).astype(np.float32), d.argmin(0)


@pytest.fixture(scope="module")
def scene():
    """(a stand-in for a Case, {picture's name: which thing each pixel is})."""
    fixed = [camera("left plate", "left", (0.0, 0.55, 0.45)), camera("right plate", "right", (0.0, -0.55, 0.45))]
    wrist = [camera(f"wrist k{i}", "wrist", (0.3 + .3 * np.cos(a), .06 + .3 * np.sin(a), .3))
             for i, a in enumerate(np.arange(6) * np.pi / 3)]
    seen = {v.name: things_in(v) for v in fixed + wrist}
    jpg = cv2.imencode(".jpg", np.full((H, W, 3), (10, 90, 200), np.uint8))[1].tobytes()
    views = {v.name: dict(name=v.name, group=v.group, K=v.K, T=v.T, w=W, h=H, plate=v.group != "wrist",
                          valid=np.ones((H, W), bool), jpg=jpg,
                          depth_png=None) for v in fixed + wrist}
    P, Q = (box(at, size, turn, n=20)[0] for at, size, turn in (((0.30, 0.0), (.09, .06, .07), 20), ((0.30, 0.17), (.05, .05, .05), 0)))
    P, Q = P[P[:, 2] > .006], Q[Q[:, 2] > .006]
    side = P[:, 0] < .30
    seeds = [types.SimpleNamespace(id=i, P=p) for i, p in ((LEFT, P[side]), (BLUE, Q), (RIGHT, P[~side]))]
    inputs = {LEFT: [], BLUE: [], RIGHT: []}
    for v in fixed + wrist:
        which = seen[v.name][1]
        x = np.zeros((H, W), bool)                          # the box's half, as the picture shows it
        x[:, :int(np.median(np.nonzero(which == 1)[1]))] = True
        first = LEFT if (v.T[:3, :3] @ [1, 0, 0])[0] > 0 else RIGHT
        for i, m in ((first, (which == 1) & x), (LEFT + RIGHT - first, (which == 1) & ~x), (BLUE, which == 2)):
            inputs[i].append((v, m, np.zeros_like(m)))
    case = types.SimpleNamespace(
        parts=dict(red_box=box((0.28, 0.0), (.04, .06, .07), 20), blue_box=TRUE[1], grey_box=box((0.32, 0.0), (.04, .06, .07), 20)),
        seeds=seeds, inputs=inputs, views=views, plane=PLANE, fixed=[(v, seen[v.name][0]) for v in fixed],
        armd=[(v, seen[v.name][0]) for v in wrist], name={LEFT: "red_box", BLUE: "blue_box", RIGHT: "grey_box"},
        scores={LEFT: 2.0, BLUE: 0.1, RIGHT: 2.0}, doubted=["red_box", "grey_box"])
    return case, {n: which for n, (_, which) in seen.items()}


def network(things, asked):
    """segment() that knows the things: for each question a speck round the first point, the whole thing there, and all things together."""
    def segment(questions, full):
        asked.append((full, questions))
        out = {}
        for n, (jpg, asks) in questions.items():
            assert jpg[:2] == b"\xff\xd8"
            out[n] = []
            for i, kind, points, *_ in asks:
                x, y = np.array(points[0], int)
                speck = np.zeros((H, W), bool)
                speck[max(0, y - 2):y + 3, max(0, x - 2):x + 3] = True
                M = np.stack([speck, things[n] == max(1, things[n][y, x]), things[n] > 0])
                if full:
                    y0, x0 = (np.flatnonzero(M.any((0, a)))[0] for a in (2, 1))
                    M = M[:, y0:, x0:]
                    out[n].append((i, kind, M.shape, np.packbits(M), np.array([.9, .9, .9], np.float32), (y0, x0)))
                else:
                    g = [((np.arange(N) + .5) * s / N).astype(int) for s in (H, W)]
                    M = M[:, g[0]][:, :, g[1]]
                    out[n].append((i, kind, M.shape, np.packbits(M), np.array([.9, .9, .9], np.float32)))
        return out
    return segment


@pytest.fixture(scope="module")
def cutting(scene, tmp_path_factory):
    folder, asked = tmp_path_factory.mktemp("in") / "new", []
    return folder, asked, cut.pictures(scene[0], network(scene[1], asked), folder)


def test_the_whole_thing_is_found_from_half_a_cut_out(scene, cutting):
    _, masks, belongs = cutting[2]
    assert list(masks) == [LEFT, BLUE, RIGHT]
    assert belongs == {LEFT: [LEFT, RIGHT], BLUE: [BLUE], RIGHT: [LEFT, RIGHT]}
    for i, thing in ((LEFT, 1), (BLUE, 2), (RIGHT, 1)):
        assert len(masks[i]) == 8
        for n, m, ignore in masks[i]:
            true = scene[1][n] == thing
            assert m.dtype == ignore.dtype == bool and m.shape == ignore.shape == (H, W) and not (m & ignore).any()
            assert (m & true).sum() > .95 * (m | true).sum()


def test_only_doubted_parts_get_pictures(cutting):
    folder, _, (made, _, _) = cutting
    assert made == {n: [f"{n}__1", f"{n}__2"] for n in ("red_box", "grey_box")}
    assert sorted(p.name for p in folder.iterdir()) == sorted(f"{s}.npz" for L in made.values() for s in L)


def test_a_file_holds_what_the_network_wants(cutting):
    folder, _, (_, masks, _) = cutting
    V = TRUE[0][0]
    c = V.mean(0)
    for k in (1, 2):
        f = np.load(folder / f"red_box__{k}.npz")
        assert {n: (f[n].dtype, f[n].shape) for n in f.files} == dict(
            image=(np.uint8, (H, W, 3)), mask=(bool, (H, W)), pointmap=(np.float32, (H, W, 3)), T_base_cam=(np.float64, (4, 4)))
        assert np.abs(f["image"][100, 100].astype(int) - (200, 90, 10)).max() < 6           # red first
        assert any(np.array_equal(f["mask"], m) for _, m, _ in masks[LEFT])
        P = f["pointmap"][f["mask"]] * [-1, -1, 1]                                          # x left, y up -> x right, y down
        P = P[np.isfinite(P).all(1)] @ f["T_base_cam"][:3, :3].T + f["T_base_cam"][:3, 3]
        a = np.radians(20)
        Q = np.abs((P - c) @ [[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
        assert len(P) > 500 and np.mean((Q < np.array([.045, .03, .035]) + .003).all(1)) > .95


def test_it_asks_twice(cutting):
    (full1, one), (full2, two) = cutting[1]
    assert (full1, full2) == (False, True)
    kinds = {a[1] for _, asks in one.values() for a in asks}
    assert kinds == {"one", "all"} and all(len(a) == 3 for _, asks in one.values() for a in asks)
    for _, asks in two.values():
        for a in asks:
            assert len(a) == (5 if a[1] == "box" else 4) and len(a[2]) == len(a[3]) and 1 <= sum(a[3]) <= ask.POINTS


def test_a_name_that_is_no_file_name_is_refused(scene, tmp_path):
    for bad in ("../box", "a/b", "", ".box", "red box"):
        case = types.SimpleNamespace(**{**vars(scene[0]), "doubted": [bad]})
        with pytest.raises(ValueError, match="file name"):
            cut.pictures(case, lambda *_: pytest.fail("asked"), tmp_path / "x")
    assert not (tmp_path / "x").exists()


def test_the_second_picture_shows_what_the_first_does_not():
    def sight(name, q, sees, look, **k):
        plain = dict(name=name, mask=None, px=5000, cut=False, hit=None, sees=np.array(sees, bool), z=None,
                     look=np.array(look, float), q=q)
        return cut.Sight(**{**plain, **k})
    a, b, c = sight("a", .9, [1, 1, 0, 0], [1, 0, 0]), sight("b", .8, [1, 1, 0, 0], [1, 0, 0]), sight("c", .5, [0, 0, 1, 1], [0, 1, 0])
    d = sight("d", 1., [1, 1, 1, 1], [0, 1, 0], cut=True)
    assert [k.name for k in cut.two([a, b, c, d])] == ["a", "c"]
    assert [k.name for k in cut.two([d])] == ["d"] and cut.two([]) == []


def test_far_points_spread_and_near_ones_are_left_out():
    uv = np.array([[0, 0], [50, 0], [100, 0], [52, 1], [103, 2.]])
    p = ask.far(uv, 7)
    assert sorted(p[1:]) in ([0, 2], [0, 4]) and p[0] in (1, 3)


def test_tidy_takes_specks_and_pin_holes():
    m = np.zeros((60, 60), bool)
    m[10:50, 10:50] = True
    want = m.copy()
    m[30, 30], m[2, 2] = False, True
    assert np.array_equal(tidy(m), want)


def test_sam_answers_in_the_order_of_the_questions():
    torch = pytest.importorskip("torch")
    calls = []

    class Sam:                                  # masks: the grid's columns left of the first point's x
        class proc:
            @staticmethod
            def post_process_masks(masks, sizes):
                big = torch.nn.functional.interpolate
                return [big(m, size=tuple(s), mode="nearest") > 0 for m, s in zip(masks.float(), sizes)]

        def _answer(self, img, keep, whole, input_points, input_labels, input_boxes=None):
            calls.append((len(input_points[0]), input_boxes is not None, input_labels[0]))
            assert whole and img.shape == (40, 80, 3) and len({len(p) for p in input_points[0]}) == 1
            keep["n"] = keep.get("n", 0) + 1
            x = torch.tensor([p[0][0] for p in input_points[0]])[:, None, None, None] / 80 * 256
            m = (torch.arange(256)[None, None, None] < x).float().expand(-1, 3, 256, -1) - .5
            return types.SimpleNamespace(pred_masks=m[None], iou_scores=torch.full((1, len(m), 3), .7)), dict(original_sizes=[[40, 80]])

    segment, jpg = ask.segment_with_sam(Sam()), cv2.imencode(".jpg", np.zeros((40, 80, 3), np.uint8))[1].tobytes()
    asks = [(i, "one", [[float(i + 1), 5.]]) for i in range(40)] + [(40, "all", [[41., 5.], [3., 3.]])]
    out = segment({"a": (jpg, asks)}, False)["a"]
    assert [a[0] for a in out] == list(range(41)) and [c[0] for c in calls] == [ask.BATCH, 41 - ask.BATCH]
    assert calls[1][2][0] == [1, -10] and calls[1][2][-1] == [1, 1]
    assert out[9][2] == (3, N, N) and unpack(*out[9][2:4]).mean() == pytest.approx(10 / 80, abs=.005)
    asks = [(7, "box", [[20., 5.]], [1], [0., 0., 30., 30.]), (7, "points", [[60., 5.], [70., 5.]], [1, 0]),
            (8, "box", [[40., 5.]], [1], [0., 0., 50., 30.])]
    out = segment({"a": (jpg, asks)}, True)["a"]
    assert [(a[0], a[1], a[2], a[5]) for a in out] == [(7, "box", (3, 40, 20), (0, 0)), (7, "points", (3, 40, 60), (0, 0)),
                                                      (8, "box", (3, 40, 40), (0, 0))]
    assert [c[1] for c in calls[2:]] == [False, True] and unpack(*out[0][2:4]).all()
