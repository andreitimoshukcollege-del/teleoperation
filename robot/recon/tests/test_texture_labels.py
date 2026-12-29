"""Build.texture_labels and texture.bake: which picture of the arm camera may paint which surface."""
import numpy as np
import pytest

from teleop_recon import texture as tx
from teleop_recon.build import Build
from teleop_recon.prim import PinView

W, H, Z = 120, 80, 0.5
K = np.array([[200.0, 0, W / 2], [0, 200.0, H / 2], [0, 0, 1]])
QUIET = dict(border_px=1, log=lambda *a: None)


def flat(x0, y0, x1, y1, z):
    """A rectangle facing the camera at the origin, given by the pixels it covers."""
    c = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], float)
    V = np.column_stack([(c[:, 0] - W / 2) / 200 * z, (c[:, 1] - H / 2) / 200 * z, np.full(4, z)])
    return V, np.array([[0, 2, 1], [0, 3, 2]])


def rect(x0, y0, x1, y1):
    m = np.zeros((H, W), bool)
    m[y0:y1, x0:x1] = True
    return m


class Seed:
    def __init__(self, k, on=None):
        self.id, self.on = k, on


BOOK, BALL = rect(20, 10, 100, 70), rect(50, 30, 70, 50)


def scene(group="wrist", pose_ok=True, ball=BALL, ball_ok=True, book=BOOK):
    """(build, views, parts): a book on the table with a ball on it, one picture; None as a mask: it has none."""
    b = Build.__new__(Build)
    v = dict(name=f"{group} 1", group=group, plate=group != "wrist", w=W, h=H, K=K, T=np.eye(4), valid=np.ones((H, W), bool),
             pose_ok=pose_ok, img=np.zeros((H, W, 3), np.uint8))
    b.view_list, b.scores, b.results = [v], dict(arm_camera={}), {}
    s = Seed(0)
    b.seeds = [s, Seed(1, s)]
    b.masks = {k: [dict(view=v, mask=m, raw=m.copy(), ok=ok)] for k, m, ok in ((0, book, True), (1, ball, ball_ok)) if m is not None}
    parts = [dict(name=n, V=V, F=F) for n, (V, F) in (("support", flat(-20, -20, W + 20, H + 20, Z)),
                                                      ("object_0", flat(20, 10, 100, 70, Z - 0.02)),
                                                      ("object_1", flat(50, 30, 70, 50, Z - 0.06)))]
    return b, [v], parts


def label(b, vl, parts):
    b.warnings, b.log = [], lambda *a: None
    lab = b.texture_labels(vl, parts)[vl[0]["name"]]
    assert not b.warnings                                               # no step fell back
    return lab


def test_each_mask_paints_its_own_part():
    lab = label(*scene())
    assert lab[40, 60] == 2 and lab[20, 30] == 1 and lab[4, 4] == -1
    assert lab[40, 47] == lab[40, 72] == -2                             # the ball's edge paints nothing


@pytest.mark.parametrize("ball, ok", [(None, True), (rect(50, 30, 53, 33), False)])
def test_an_object_without_a_mask_never_paints_what_is_behind_it(ball, ok):
    for pose_ok, px in ((True, 5), (False, 7), (None, 7)):              # 10 and 15 mm at 0.44 m: 4.5 and 6.8 px
        lab = label(*scene(ball=ball, ball_ok=ok, pose_ok=pose_ok))
        near = rect(50 - px, 30 - px, 70 + px, 50 + px)
        assert (lab[near] == -2).all()
        assert lab[40, 50 - px - 3] == 1


@pytest.mark.parametrize("sharp", [False, True])
def test_a_mask_as_large_as_the_cover_does_not_take_its_paint(sharp):
    alone = (label(*scene(group="left", ball=None)[:2], scene()[2][:2]) == 1).sum()
    b, vl, parts = scene(group="left", ball=BOOK, ball_ok=not sharp)
    if sharp:
        b.masks[1][0]["sharp"] = BOOK
    assert (label(b, vl, parts[:2]) == 1).sum() == alone > 4000


@pytest.mark.parametrize("group", ["left", "wrist"])
def test_a_low_thing_that_became_no_part_leaves_its_picture_on_what_it_lies_on(group):
    b, vl, parts = scene(group)                                         # (the cap of the cable hole, the 12-20 re-scan)
    b.seeds[1].low = True
    assert (label(b, vl, parts[:2])[BALL] == 1).all()
    b.seeds[1].low = False
    assert (label(b, vl, parts[:2])[BALL] == -2).all()                  # a taller one's would lie on what is behind it


def test_a_tall_box_on_a_small_book_still_keeps_its_face():
    b, _, _ = scene(ball=rect(40, 0, 120, 70))                          # larger than the book, whose mask holds some of it
    own, inside = b._outlines({k: es[0] for k, es in b.masks.items() if k} | {0: dict(b.masks[0][0], mask=rect(10, 10, 60, 70))}, 1)
    assert not (own[0] & b.masks[1][0]["mask"]).any() and inside[0][40, 20]


def test_a_step_that_raises_leaves_the_labels_as_before_it(monkeypatch):
    b, vl, parts = scene(group="left")
    b.warnings, b.log = [], lambda *a: None

    def half(self, v, ents, lab, *a):
        lab[:] = -2
        raise ValueError("no such pixel")
    monkeypatch.setattr(Build, "_cut_loose", half)
    assert b.texture_labels(vl, parts)["left 1"][40, 60] == 2
    assert b.warnings == ["[paint] ValueError: no such pixel; the scan goes on as before this step"]


def test_a_mask_beside_the_drawn_outline_paints_nothing():
    lab = label(*scene(ball=rect(60, 30, 80, 50)))                      # the pose is off by half the ball
    assert not (lab == 2).any()
    assert (lab[30:50, 50:80] == -2).all()


def test_a_mask_reaching_past_the_outline_does_not_paint_from_there():
    lab = label(*scene(ball=rect(50, 30, 82, 50)))
    assert (lab[33:47, 53:70] == 2).all() and not (lab[:, 77:] == 2).any()


def test_a_frame_one_fit_screened_out_paints_no_object():
    b, vl, parts = scene()
    b.results = {0: dict(screened=[]), 1: dict(screened=[dict(view="wrist 1", iou=0.3)])}
    lab = label(b, vl, parts)
    assert set(np.unique(lab)) == {-2, -1}


def test_a_fixed_camera_is_held_to_its_masks_only():
    lab = label(*scene(group="left", ball=None))
    assert lab[40, 60] == 1 and lab[31, 51] == 1


@pytest.mark.parametrize("sharp, first", [(True, True), (True, False), (False, True)])
def test_a_books_mask_does_not_keep_the_paint_of_what_stands_on_it(sharp, first):
    # the book's mask holds the ball's right half, the ball's first mask the left one; its sharp outline is all of it
    b, vl, parts = scene(group="left", ball=rect(50, 30, 60, 50) if sharp else BALL, ball_ok=first)
    b.masks = dict(reversed(b.masks.items()))                           # the book's is written last
    if sharp:
        b.masks[1][0]["sharp"] = BALL
    lab = label(b, vl, parts)
    assert (lab[33:47, 53:67] == 2).all() and lab[20, 30] == 1
    assert not (lab == 1)[30:50, 50:70].any()


@pytest.mark.parametrize("behind, paints", [(0.0, True), (0.015, True), (0.05, False), (-0.05, False), (None, False)])
def test_a_hole_in_a_fixed_cameras_mask_paints_where_the_depth_is_the_shapes(behind, paints):
    # the ball's mask leaves out a label in its middle and its right end; there the camera's depth lies `behind` the
    # drawn ball: on it, on it as plastic reads, on the table (the shape is too large), on a thing before it, or nowhere
    ball = rect(50, 30, 61, 50) & ~rect(54, 36, 60, 44)
    b, vl, parts = scene(group="left", ball=ball, book=BOOK & ~BALL)
    depth = np.full((H, W), 0.0 if behind is None else Z - 0.06 + behind)
    depth[ball] = Z - 0.06
    b.median_depth = dict(left=(PinView("left depth", "left", K, np.eye(4), W, H), depth))
    lab = label(b, vl, parts)
    assert (lab[37:43, 55:59] == 2).all() == paints and (lab[34:46, 62:67] == 2).all() == paints
    if not paints:
        assert (lab[36:44, 54:60] == -2).all() and not (lab[:, 61:] == 2).any()
    assert (lab[32:34, 52:58] == 2).all() and lab[20, 30] == 1 and not (lab == 2)[~BALL].any()


def test_a_shape_a_little_too_large_takes_nothing_past_the_mask():
    b, vl, parts = scene(group="left", ball=rect(50, 30, 65, 50), book=BOOK & ~BALL)     # 5 px: 11 mm
    b.median_depth = dict(left=(PinView("left depth", "left", K, np.eye(4), W, H), np.full((H, W), Z - 0.04)))
    assert not (label(b, vl, parts)[:, 65:] == 2).any()


@pytest.mark.parametrize("sharp", [False, True])
def test_the_foot_between_two_masks_is_painted_and_the_table_beside_it_is_not(sharp):
    # the upper one's mask ends 6 px above its foot, where the lower one's begins; its shape is 3 px too large at the left,
    # where the table is
    lower, upper = rect(20, 50, 100, 70), rect(40, 20, 80, 44)
    b, vl, parts = scene(group="left", ball=upper, book=lower)
    parts[1] = dict(name="object_0", **dict(zip("VF", flat(20, 50, 100, 70, Z - 0.02))))
    parts[2] = dict(name="object_1", **dict(zip("VF", flat(37, 20, 80, 50, Z - 0.02))))
    depth = np.full((H, W), Z - 0.01)                                   # it does not tell the table from the shape
    b.median_depth = dict(left=(PinView("left depth", "left", K, np.eye(4), W, H), depth))
    if sharp:                                                           # its foot is where that ends: no blend of the two below
        b.masks[1][0]["sharp"] = upper
        lab = label(b, vl, parts)
        assert (lab[22:42, 44:76] == 2).all() and not (lab == 2)[44:].any()
        return
    lab = label(b, vl, parts)
    assert (lab[22:49, 44:76] == 2).all()                               # down to the foot, without a line at the mask's end
    assert not (lab == 2)[:, :40].any() and not (lab == 2)[50:].any()   # neither the table nor the lower one


def test_an_unchecked_frame_paints_only_what_no_other_view_sees():
    V, F = flat(0, 0, W, H, Z)
    at = tx.Atlas([dict(name="support", V=V, F=F[:, ::-1] if np.cross(V[2] - V[0], V[1] - V[0])[2] > 0 else F, texel=0.003, basis=None)],
                  max_side=512)
    half = np.ones((H, W), bool)
    half[:, W // 2:] = False
    paint = lambda c: np.full((H, W, 3), c, np.uint8)
    for last in (True, False):
        views = [tx.View("k0", paint((200, 0, 0)), half, K, np.eye(4), False),
                 tx.View("k1", paint((0, 0, 200)), np.ones((H, W), bool), K, np.eye(4), False, last=last)]
        info = tx.bake(at, views, [(V, F)], support_parts=(), **QUIET)[2]
        use = info["use_map"]
        assert (use == 1).any()
        assert (use == 0).any() == last                                 # the chart's best view otherwise takes it all


@pytest.mark.parametrize("tilt, plate_wins", [(0, True), (80, False)])
def test_a_fixed_camera_paints_what_it_sees_well_though_the_arm_camera_is_nearer(tilt, plate_wins):
    V, F = flat(W / 2 - 20, H / 2 - 20, W / 2 + 20, H / 2 + 20, Z)
    a = np.radians(tilt)                                                # the fixed camera, twice as far, looks at it this slanted
    R = np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])
    far = np.eye(4)
    far[:3, :3], far[:3, 3] = R, np.array([0, 0, 2 * Z]) - R @ (0, 0, Z)
    img, ok = np.zeros((H, W, 3), np.uint8), np.ones((H, W), bool)
    views = [tx.View("arm", img, ok, K, np.eye(4), False), tx.View("plate", img, ok, K, far, True)]
    at = tx.Atlas([dict(name="thing", V=V, F=F, texel=0.003, basis=None)], max_side=512)
    used = tx.bake(at, views, [(V, F)], **QUIET)[2]["views_used"]
    assert (used["plate"] > used["arm"]) == plate_wins and used["plate"] + used["arm"] > 100


def test_beside_an_object_the_arm_camera_does_not_outvote_the_fixed_camera():
    parts = [flat(0, 0, W, H, Z), flat(50, 30, 70, 50, Z - 0.02)]
    at = tx.Atlas([dict(name=n, V=V, F=F, texel=0.0025, basis=None) for n, (V, F) in zip(("support", "object_0"), parts)], max_side=512)
    paint = lambda c: np.full((H, W, 3), c, np.uint8)
    # the object's dark edge in three arm frames at the texels round it; elsewhere they see the table without the plate's glare
    arm = paint(90)
    arm[24:56, 44:76] = 40
    plate = paint(90)
    plate[:, :20] = 180
    ok = np.ones((H, W), bool)
    views = [tx.View("plate", plate, ok, K, np.eye(4), True)] + [tx.View(f"k{i}", arm, ok, K, np.eye(4), False) for i in range(3)]
    rgb = tx.bake(at, views, parts, object_parts=(1,), support_parts=(0,), **QUIET)[0]
    P, _, part, _, cov = at.texels()
    px = (P[..., 0] / Z * 200 + W / 2).numpy(force=True), (P[..., 1] / Z * 200 + H / 2).numpy(force=True)
    own = (part == 0).numpy(force=True)
    beside = own & (px[0] > 45) & (px[0] < 48) & (abs(px[1] - 40) < 8)
    glare = own & (px[0] > 3) & (px[0] < 17)
    assert beside.any() and rgb[beside].min() > 80
    assert glare.any() and rgb[glare].max() < 100


@pytest.mark.parametrize("before, colour, painted", [(0.2, 180, False), (0.01, 180, True), (0.2, 60, True)])
def test_behind_a_hanging_wire_a_bright_thing_needs_the_depth_to_say_table(before, colour, painted):
    V, F = flat(0, 0, W, H, Z)                                          # the wire hangs, or lies on the table
    at = tx.Atlas([dict(name="support", V=V, F=F, texel=0.003, basis=None)], max_side=512)
    full, hide = (lambda c: np.full((H, W, 3), c, np.uint8)), np.full((H, W), np.inf)
    hide[:, 40:80] = Z - before
    table = lambda X: X[:, 1] < 0                                       # the fixed camera's depth shows the table in the upper half
    ok, plate = np.ones((H, W), bool), full(100)
    plate[:, 40:80] = colour                                            # what stands behind the wire, beyond the scan's box
    views = [tx.View("k0", full(90), ok, K, np.eye(4), False, hide=hide), tx.View("plate", plate, ok, K, np.eye(4), True, flat=table),
             tx.View("k1", full(80), ok, K, np.eye(4), False, last=True)]
    use = tx.bake(at, views, [(V, F)], support_parts=(0,), **QUIET)[2]["use_map"]
    P, _, _, _, cov = (np.asarray(x.cpu()) for x in at.texels())
    cov &= (abs(P[..., 0]) < 0.14) & (abs(P[..., 1]) < 0.09)            # not the picture's rim
    behind = cov & (abs(P[..., 0]) < 0.045)
    assert (use[behind & (P[..., 1] < -0.01)] >= 0).all()
    assert (use[behind & (P[..., 1] > 0.01)] >= 0).mean() == painted     # else left to the table's own colour
    assert (use[cov & (abs(P[..., 0]) > 0.06)] >= 0).all()              # and beside the wire nothing changes


def test_matte_table_keeps_white_tape_and_cables_but_no_glare():
    y, x = np.mgrid[:200, :200]
    img = np.full((200, 200), 90.0)
    img += 150 * np.exp(-((x - 150) ** 2 + (y - 50) ** 2) / (2 * 4.0 ** 2))     # a lamp's mirror image, 28 mm across
    img[60:74, 40:45] = 235                                                     # tape
    img[150:152, 20:180] = 25                                                   # a cable
    img[100:102, 100:102] = 235                                                 # a speck, 6 mm
    img[196:, 60:140] = 235                                                     # the floor past the table's edge
    rgb, on = np.repeat(img[..., None], 3, 2).astype(np.uint8), np.ones((200, 200), bool)
    out = tx.matte_support(rgb, on, 0.003, mine=on)[0].astype(float).mean(-1)
    assert out[62:72, 41:44].min() > 220
    assert out[150:152, 30:170].max() < 60
    assert out[98:104, 98:104].max() < 120
    assert out[30:70, 130:170].max() < 120 and out[196:, 60:140].max() < 120
    assert tx.matte_support(rgb, on, 0.003)[0].max() < 120                     # the table's edge not known: no mark kept


def test_a_bright_sheet_on_the_table_does_not_keep_only_its_corners():
    import cv2
    img = np.full((160, 160), 90, np.uint8)
    cv2.fillPoly(img, [np.round(cv2.boxPoints(((80, 80), (70, 99), 20))).astype(int)], 235)      # A4, turned
    on = np.ones(img.shape, bool)
    assert tx.matte_support(np.repeat(img[..., None], 3, 2), on, 0.003, mine=on)[0].max() < 150


@pytest.mark.parametrize("paint, faces, over, step", [
    (0.1, 0, True, 0.0),          # a sheen, seen by both cameras: closed, and only near the border
    (0.35, 0, True, 0.35),        # too much for a sheen: they show two different things
    (0.1, 90, True, 0.1),         # a box's edge: two faces are lit differently
    (0.05, 0, False, 0.05)])      # no texel seen by both: may be two colours
def test_which_steps_between_two_painters_are_levelled(paint, faces, over, step):
    a, s = np.radians(faces), (np.arange(-60, 60) + 0.5) * 0.002
    s, y = (q.ravel() for q in np.meshgrid(s, np.arange(12) * 0.002))
    right = (s > 0).astype(int)
    P = np.stack([np.where(right, s * np.cos(a), s), y, -right * s * np.sin(a)], 1)
    N = np.where(right[:, None], (np.sin(a), 0, np.cos(a)), (0.0, 0, 1))
    look = 0.4 + paint * np.stack([0 * s, 0 * s + 1])[..., None] * np.ones(3)
    out = tx.level_seams(P, N, look[right, np.arange(len(s))], right, lambda k: (over | (right == k), look[k]))
    near, far = (out[(s > lo) & (s < hi)].mean() - out[(s < -lo) & (s > -hi)].mean() for lo, hi in ((0, 0.003), (0.1, 0.12)))
    assert abs(near - step) < 0.02 and abs(far - paint) < 0.01


def test_a_sheen_is_levelled_on_a_coarse_atlas_too():
    x, y = (q.ravel() * 0.004 for q in np.meshgrid(np.arange(-40, 40) + 0.5, np.arange(12)))
    look = np.stack([0 * x + 0.5, 0 * x + 0.6])[..., None] * np.ones(3)
    out = tx.level_seams(np.stack([x, y, 0 * x], 1), np.tile((0.0, 0, 1), (len(x), 1)), look[(x > 0).astype(int), np.arange(len(x))],
                         (x > 0).astype(int), lambda k: (x < 9, look[k]))
    assert abs(out[abs(x) < 0.004] - 0.55).max() < 0.02


@pytest.mark.parametrize("small", [False, True])         # and none round a patch of three texels
def test_an_edge_the_arm_camera_shows_beside_its_place_draws_no_rim(small):
    s, y = (q.ravel() for q in np.meshgrid((np.arange(-60, 60) + 0.5) * 0.002, np.arange(12) * 0.002))
    P, N, right = np.stack([s, y, 0 * s], 1), np.tile((0.0, 0, 1), (len(s), 1)), s > 0
    if small:
        right &= (s < 0.002) & (y < 0.005)
    look = np.stack([np.where((s > -0.01) | small, 0.4, 0.6), np.where(right, 0.4, 0.6)])[..., None] * np.ones(3)
    out = tx.level_seams(P, N, look[right.astype(int), np.arange(len(s))], right.astype(int), lambda k: (s < 9, look[k]))
    assert abs(out - look[0]).max() < 0.03


@pytest.mark.parametrize("plate", [True, False])
def test_the_table_beside_an_object_keeps_a_camera_that_sees_it(plate, monkeypatch):
    # and each object is levelled by itself
    parts = [flat(0, 0, W, H, Z), flat(40, 30, 58, 50, Z - 0.02), flat(59, 30, 77, 50, Z - 0.02)]
    at = tx.Atlas([dict(name=str(i), V=V, F=F, texel=0.0025, basis=None) for i, (V, F) in enumerate(parts)], max_side=512)
    img, ok = np.full((H, W, 3), 90, np.uint8), np.ones((H, W), bool)
    views = [tx.View(f"v{q}", img, ok, K, np.eye(4), q) for q in ((True, False) if plate else (False,))]
    spans = []
    monkeypatch.setattr(tx, "level_seams", lambda P, N, c, use, sees: spans.append(np.ptp(P[:, 0])) or c)
    cls = tx.bake(at, views, parts, object_parts=(1, 2), support_parts=(0,), **QUIET)[1]
    P, _, part, _, _ = (q.numpy(force=True) for q in at.texels())
    x, y = P[..., 0] / Z * 200 + W / 2, P[..., 1] / Z * 200 + H / 2
    beside = (part == 0) & (x > 80) & (x < 85) & (abs(y - 40) < 8)
    assert beside.any() and (cls[beside] == 0).all() and len(spans) == 2 and max(spans) < 0.045


def test_a_hole_that_another_objects_mask_covers_is_not_painted():
    b, vl, parts = scene(group="left", ball=rect(50, 30, 61, 50), book=BOOK & ~rect(50, 30, 61, 50))
    b.median_depth = dict(left=(PinView("left depth", "left", K, np.eye(4), W, H), np.full((H, W), Z - 0.06)))
    assert not (label(b, vl, parts)[34:46, 62:67] == 2).any()


def test_only_a_union_of_solids_is_filled_as_one_and_no_shape_changes(monkeypatch):
    b, vl, parts = scene(group="left")
    b.views, b.log, b.room, b.debug, b.surroundings, b.support = (lambda: vl), QUIET["log"], False, None, False, None
    for p in parts:
        p.update(texel=0.004, basis=None, label="", cls=np.zeros(4, np.uint8), meta=dict(kind=p["name"].split("_")[0]))
    parts[1]["meta"]["accepted"], b.results = True, {1: dict(union=True)}
    for s in b.seeds:
        s.plane = (np.array([0, 0, -1.0]), Z)
    called = []
    for f in ("solids_fill", "object_fill"):
        monkeypatch.setattr(tx, f, lambda rgb, *a, f=f, **k: called.append(f) or (rgb, 0))
    out = b.texture(parts)
    assert called == ["object_fill", "solids_fill"]
    for p, o in zip(parts, out):
        assert len(o["F"]) == len(p["F"]) and np.allclose(np.sort(o["V"][o["F"]], 1), np.sort(p["V"][p["F"]], 1))


def card(plate_ok, arm_ok, arm=None, tilt=0, thing=True, high=60, fitted=True):
    """How many texels of a card each camera paints: a fixed one, looking at it this slanted, and the arm's. The fixed one's
    picture is grey 180, the arm's too unless given; *_ok (H, W): what each may paint; high: the card's height, 2.5 mm each."""
    V, F = flat(20, 10, 100, 10 + high, Z)
    a, T = np.radians(tilt), np.eye(4)
    T[:3, :3] = [[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]]
    T[:3, 3] = np.array([0, 0, Z]) - T[:3, :3] @ (0, 0, Z)
    grey = np.full((H, W, 3), 180, np.uint8)
    views = [tx.View("plate", grey, plate_ok, K, T, True), tx.View("arm", grey if arm is None else arm, arm_ok, K, np.eye(4), False)]
    at = tx.Atlas([dict(name="card", V=V, F=F, texel=0.0025, basis=None)], max_side=512)
    use = tx.bake(at, views, [(V, F)], object_parts=[0] if thing else [], fitted_parts=[0] if thing and fitted else [], **QUIET)[2]["use_map"]
    return int((use == 0).sum()), int((use == 1).sum())


@pytest.mark.parametrize("tilt, thing, paints", [(70, True, True), (84, True, False), (84, False, True)])
def test_a_camera_that_sees_an_objects_side_almost_flat_does_not_paint_it(tilt, thing, paints):
    # a pixel there is a streak over the side; the table keeps what is seen so
    assert (card(rect(0, 0, W, H), rect(0, 0, 0, 0), tilt=tilt, thing=thing)[0] > 100) == paints


@pytest.mark.parametrize("patch, share", [((255, 255, 240), 0), ((225, 225, 225), 1)])
def test_the_arm_cameras_burnt_out_patch_is_not_painted(patch, share):
    # half of what the arm's camera alone sees of a side is bright: white in two channels paints nothing, light grey does
    arm = np.full((H, W, 3), 180, np.uint8)
    arm[:, 80:] = patch
    clean, n = (card(rect(0, 0, 60, H), rect(0, 0, W, H), a)[1] for a in (None, arm))
    assert clean > 500 and abs(n / clean - (0.5 + 0.5 * share)) < 0.05


@pytest.mark.parametrize("plate_sees, high, paints", [(0, 60, False), (32, 60, False), (60, 60, True), (88, 60, True), (60, 20, False), (60, 28, True)])
def test_the_arm_camera_paints_only_a_wide_side_the_fixed_cameras_see_too(plate_sees, high, paints):
    # the arm sees all of the side, the fixed camera 0, 15, 50 or 85 %; the last two sides are 5 and 7 cm wide
    assert (card(rect(0, 0, plate_sees, H), rect(0, 0, W, H), high=high)[1] > 50) == paints
    if not paints:                                                                    # the table takes what the arm sees
        assert card(rect(0, 0, plate_sees, H), rect(0, 0, W, H), high=high, thing=False)[1] > 50
        assert (card(rect(0, 0, plate_sees, H), rect(0, 0, W, H), high=high, fitted=False)[1] > 50) == (plate_sees == 60)  # a splinter of a hull


@pytest.mark.parametrize("plate_sees, arm_paints", [(24, False), (60, True)])
def test_the_arm_camera_paints_no_obstacles_side_it_sees_alone(plate_sees, arm_paints):
    # the side was measured all over; the fixed camera has 5 or 50 % of it in its picture, the arm's camera all of it
    b, vl, _ = scene()
    V, F = flat(20, 10, 100, 70, Z)
    vl[0]["img"][:] = 20
    vl.append(dict(vl[0], name="left plate", group="left", plate=True, valid=rect(0, 0, plate_sees, H), img=np.full((H, W, 3), 180, np.uint8)))
    b.masks, b.seeds, b.views, b.log, b.room, b.debug, b.surroundings, b.support = {}, [], (lambda: vl), QUIET["log"], False, None, False, None
    y, x = np.mgrid[10:71:2, 20:101:2].reshape(2, -1)
    out = b.texture([dict(name="obstacle_0", V=V, F=F, texel=0.0025, basis=None, label="", cls=np.zeros(4, np.uint8), meta=dict(kind="obstacle"),
                          measured=np.column_stack([(x - W / 2) / 200 * Z, (y - H / 2) / 200 * Z, np.full(x.size, Z)]))])[0]
    grey = (np.asarray(out["tex"]) == 180).all(2)
    assert out["meta"]["invented_texel_share"] < 0.1 if arm_paints else grey[8:-8, 8:-8].all()
    assert arm_paints == (not grey[8:-8, 8:-8].all())


def loose_scene(group="left", height=0.03, part=False, hole=False):
    """The book a platform; the left camera's depth shows something `height` high at BALL, which is a part or not."""
    b, vl, parts = scene(group=group, ball=None, book=BOOK & ~rect(50, 50, 70, 60) if hole else BOOK)
    b.seeds[0].platform, b.seeds[0].top_m, b.seeds[0].plane = True, 0.02, (np.array([0, 0, -1.0]), Z)
    med = np.full((H, W), Z, np.float32)
    med[BOOK] = Z - 0.02
    med[BALL] = Z - 0.02 - height
    b.median_depth = {"left": (PinView("left depth", "left", K, np.eye(4), W, H), med)}
    return b, vl, parts if part else parts[:2]


@pytest.mark.parametrize("group", ["left", "wrist"])
def test_what_stands_on_a_cover_and_is_no_part_does_not_paint_it(group):
    lab = label(*loose_scene(group))
    assert (lab[BALL] == -2).all() and lab[40, 28] == 1 and lab[64, 60] == 1
    assert (label(*loose_scene(group, height=0.004))[BALL] == 1).all()                # the cover's own print stays


def test_the_foot_of_a_loose_thing_that_reads_as_cover_does_not_paint_it():
    lab = label(*loose_scene(hole=True))
    assert not (lab[52:58, 53:67] == 1).any()
    assert (label(*loose_scene(hole=True, height=0.0))[53:57, 54:66] == 1).all()      # a label in the cover


@pytest.mark.parametrize("ok", [True, False])
def test_the_mask_of_an_object_without_a_part_does_not_paint_what_it_stands_on(ok):
    b, vl, parts = scene(group="left", ball_ok=ok)
    lab = label(b, vl, parts[:2])
    assert not (lab[28:52, 48:72] == 1).any() and lab[40, 30] == 1
