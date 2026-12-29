"""Object proposal (regions joined by a low bridge split into their cores) and the evaluation's pieces (textured scan
render, SAM prompts and IoU with the robot ignored, the arm outline, the held-out frame choice). CPU, synthetic."""
import cv2
import numpy as np
import pytest

from synth import Scene, K, W, H, TABLE_Z
from teleop_recon import objects as ob
from teleop_recon import evaluate as ev
from teleop_recon.geom import look_at, project


def _height_map(blocks, shape=(80, 80), bridge=None):
    hm = np.zeros(shape)
    for (i0, i1, j0, j1, h) in blocks:
        hm[i0:i1, j0:j1] = h
    if bridge is not None:
        i0, i1, j0, j1, h = bridge
        hm[i0:i1, j0:j1] = np.maximum(hm[i0:i1, j0:j1], h)
    return hm


def _regions(hm):
    from scipy import ndimage
    lab, nl = ndimage.label(hm > 0.01, structure=np.ones((3, 3)))
    return lab, nl


def test_split_regions_separates_two_objects_joined_by_a_low_bridge():
    # a 3.5 cm cube and a 3 cm case, 6 cm apart, joined by 1.2 cm of smeared surface
    hm = _height_map([(10, 17, 10, 17, 0.035), (10, 30, 29, 43, 0.03)], bridge=(12, 15, 17, 29, 0.012))
    lab, nl = _regions(hm)
    assert nl == 1
    out, m = ob.split_regions(lab, nl, hm, ob.GRID, log=lambda *a: None)
    assert m == 2
    assert out[13, 13] != out[20, 36] and out[13, 13] > 0 and out[20, 36] > 0
    assert out[13, 23] == 0 and out[13, 18] == out[13, 13]          # the bridge's middle, farther than SPLIT_REACH from both cores, is dropped


def test_split_regions_keeps_one_object_whole():
    # one box with a low lip (a tape roll's ring is one object; a lip below the split levels does not split it)
    hm = _height_map([(10, 30, 10, 30, 0.05)], bridge=(30, 34, 10, 30, 0.012))
    lab, nl = _regions(hm)
    out, m = ob.split_regions(lab, nl, hm, ob.GRID, log=lambda *a: None)
    assert m == 1 and (out > 0).sum() == (lab > 0).sum()


def _box_surface(x0, x1, y0, y1, z0, z1, step=0.004):
    """Points on a box's top and sides (no bottom), as a fused surface would hold them."""
    xs, ys, zs = np.arange(x0, x1 + 1e-9, step), np.arange(y0, y1 + 1e-9, step), np.arange(z0, z1 + 1e-9, step)
    X, Y = np.meshgrid(xs, ys)
    pts = [np.c_[X.ravel(), Y.ravel(), np.full(X.size, z1)]]
    for x in (x0, x1):
        Y, Z = np.meshgrid(ys, zs)
        pts.append(np.c_[np.full(Y.size, x), Y.ravel(), Z.ravel()])
    for y in (y0, y1):
        X, Z = np.meshgrid(xs, zs)
        pts.append(np.c_[X.ravel(), np.full(X.size, y), Z.ravel()])
    return np.concatenate(pts)


def _drop_covered(P, x0, x1, y0, y1, z):
    """The platform's top under an object standing on it is not seen."""
    return P[~((P[:, 0] > x0) & (P[:, 0] < x1) & (P[:, 1] > y0) & (P[:, 1] < y1) & (np.abs(P[:, 2] - z) < 1e-6))]


def test_clusters_split_a_platform_from_the_objects_standing_on_it():
    # a 20 x 24 cm stack of books, 8 cm tall, with a 6 cm cube and a 4 x 10 x 9 cm case on it; a lone flat-topped
    # box beside it stays one object
    plane = (np.array([0.0, 0.0, 1.0]), 0.0)
    books = _box_surface(0.20, 0.40, -0.12, 0.12, 0.0, 0.08)
    books = _drop_covered(books, 0.24, 0.30, -0.05, 0.01, 0.08)
    books = _drop_covered(books, 0.33, 0.37, -0.10, 0.00, 0.08)
    cube = _box_surface(0.24, 0.30, -0.05, 0.01, 0.08, 0.14)
    case = _box_surface(0.33, 0.37, -0.10, 0.00, 0.08, 0.17)
    lone = _box_surface(0.0, 0.10, 0.25, 0.35, 0.0, 0.07)
    seeds = ob.clusters(np.concatenate([books, cube, case, lone]), plane, None, 0.5, log=lambda *a: None)
    assert len(seeds) == 4
    base = [s for s in seeds if s.platform]
    assert len(base) == 1 and base[0].level == 0 and abs(base[0].height - 0.08) < 0.006
    assert abs(base[0].top_m - 0.08) < 0.003                         # its level, for the hull's top
    on = sorted([s for s in seeds if s.on is base[0]], key=lambda s: s.centre[0])
    assert len(on) == 2 and all(s.level == 1 for s in on)
    assert abs(on[0].height - 0.06) < 0.006 and abs(on[1].height - 0.09) < 0.006   # heights above the platform
    assert abs(on[0].plane[1] + 0.08) < 0.006
    alone = [s for s in seeds if s.on is None and not s.platform]
    assert len(alone) == 1 and abs(alone[0].height - 0.07) < 0.006
    assert sorted(s.id for s in seeds) == [0, 1, 2, 3]


def test_a_thin_book_is_an_object_and_a_cable_or_a_bump_of_the_table_as_low_is_not():
    book = _box_surface(0.20, 0.34, -0.10, 0.10, 0.0, 0.013)
    cable = _box_surface(0.0, 0.40, 0.20, 0.23, 0.0, 0.013)                  # 120 cm^2, nowhere 5 cm wide
    bump = _box_surface(0.0, 0.06, -0.20, -0.13, 0.0, 0.013)                 # 42 cm^2
    seeds = ob.clusters(np.concatenate([book, cable, bump]), (np.array([0.0, 0.0, 1.0]), 0.0), None, 0.5, log=lambda *a: None)
    assert len(seeds) == 1
    assert abs(seeds[0].height - 0.013) < 0.002 and np.abs(seeds[0].centre[:2] - [0.27, 0.0]).max() < 0.005


def _books_and_cube():
    """The stack of books with the 6 cm cube on it (from the test above): seeds, plane."""
    plane = (np.array([0.0, 0.0, 1.0]), 0.0)
    books = _drop_covered(_box_surface(0.20, 0.40, -0.12, 0.12, 0.0, 0.08), 0.24, 0.30, -0.05, 0.01, 0.08)
    cube = _box_surface(0.24, 0.30, -0.05, 0.01, 0.08, 0.14)
    return ob.clusters(np.concatenate([books, cube]), plane, None, 0.5, log=lambda *a: None), plane


# a fixed camera above and in front of the table, looking down at the books
_T_VIEW = look_at((-0.05, 0.0, 0.45), (0.30, 0.0, 0.04))


def test_prompts_unchanged_when_the_view_shows_every_pixel():
    seeds, _ = _books_and_cube()
    a = ob.prompts(seeds, K, _T_VIEW, W, H)
    b = ob.prompts(seeds, K, _T_VIEW, W, H, valid=np.ones((H, W), bool))
    assert len(a) == 2 and a.keys() == b.keys()
    for k in a:
        assert a[k][:3] == b[k][:3] and np.array_equal(a[k][3], b[k][3])


def test_prompts_keep_off_the_pixels_the_robot_covers():
    # the arm hides the left half of the books in the view: the box and the positive point come from the right half
    # (without this they land on the robot's pixels, black in a plate, and SAM segments those)
    seeds, _ = _books_and_cube()
    base = next(s for s in seeds if s.platform)
    box0 = ob.prompts(seeds, K, _T_VIEW, W, H)[base.id][0]
    cut = int(round((box0[0] + box0[2]) / 2))
    valid = np.ones((H, W), bool)
    valid[:, :cut] = False
    box, pts, lbs, q = ob.prompts(seeds, K, _T_VIEW, W, H, valid=valid)[base.id]
    x, y = pts[0]
    assert lbs[0] == 1 and valid[int(y), int(x)]
    assert valid[q[:, 1].astype(int), q[:, 0].astype(int)].all()
    assert box[0] >= cut - 4 and abs(box[2] - box0[2]) <= 2


def test_prompts_skip_an_object_the_robot_hides():
    seeds, _ = _books_and_cube()
    full = ob.prompts(seeds, K, _T_VIEW, W, H)
    cube = next(s for s in seeds if not s.platform)
    x0, y0, x1, y1 = (int(round(c)) for c in full[cube.id][0])
    valid = np.ones((H, W), bool)
    valid[max(0, y0 - 6):y1 + 7, max(0, x0 - 6):x1 + 7] = False
    out = ob.prompts(seeds, K, _T_VIEW, W, H, valid=valid)
    assert cube.id not in out and len(out) == 1


def test_accept_mask_drops_the_hidden_pixels_and_keeps_the_rule():
    box = [10.0, 10.0, 50.0, 40.0]                       # 1200 px
    m = np.zeros((60, 80), bool)
    m[10:40, 10:50] = True
    out, ok, a = ob.accept_mask(m, 0.9, box)
    assert ok and a == 1200 and np.array_equal(out, m)
    valid = np.ones_like(m)
    valid[:, :30] = False                                 # the robot over the mask's left half
    out, ok, a = ob.accept_mask(m, 0.9, box, valid)
    assert ok and a == 600 and not out[:, :30].any() and out[10:40, 30:50].all()
    assert not ob.accept_mask(m, 0.5, box)[1]             # SAM unsure of it
    assert not ob.accept_mask(np.ones_like(m), 0.9, box)[1]          # 4800 px > 1.6 x the box
    small = np.zeros_like(m)
    small[10:14, 10:50] = True                            # 160 px < 0.15 x the box
    assert not ob.accept_mask(small, 0.9, box)[1]


def _scan_parts(scene):
    parts = []
    for name, (V, F) in [("support", scene.table)] + [(f"object_{i}", v) for i, v in enumerate(scene.objects.values())]:
        V = np.asarray(V, np.float32)
        UV = np.c_[(V[:, 0] - V[:, 0].min()) / max(1e-6, np.ptp(V[:, 0])),
                   (V[:, 1] - V[:, 1].min()) / max(1e-6, np.ptp(V[:, 1]))].astype(np.float32)
        tex = np.zeros((8, 8, 3), np.uint8)
        tex[:] = (200, 40, 40) if name == "support" else (40, 200, 40)
        parts.append(dict(name=name, label=name, tag="measured", V=V, F=np.asarray(F, np.int64), UV=UV, tex=tex))
    return parts


def test_scene_raster_parts_and_texture():
    s = Scene()
    parts = _scan_parts(s)
    sr = ev.SceneRaster(parts)
    T = s.cameras()[0]
    d, pid, img = sr.render(T, K, W, H)
    _, _, gt_pid, names = s.render(T)
    agree = (pid == gt_pid)[gt_pid >= 0].mean()        # same part order as the synthetic scene
    assert agree > 0.98
    assert (img[pid == 0] == (200, 40, 40)).all() and (img[pid == 1] == (40, 200, 40)).all()
    assert (img[pid < 0] == ev.BG).all() and (d[pid < 0] == 0).all()


class FakeSam:
    """Returns a fixed mask per call: the real object's silhouette (shifted to test the IoU)."""

    def __init__(self, masks):
        self.masks = masks

    def segment(self, img, boxes, points, labels):
        return np.stack(self.masks[:len(boxes)]), np.ones(len(boxes))


def test_score_view_iou_ignores_the_robot():
    s = Scene()
    parts = _scan_parts(s)
    sr = ev.SceneRaster(parts)
    T = s.cameras()[0]
    _, pid, img = sr.render(T, K, W, H)
    real = pid == 1
    shifted = np.roll(real, 2, axis=1)
    ignore = np.zeros_like(real)
    ys, xs = np.nonzero(real)
    ignore[:, xs.min():xs.min() + 3] = True              # a robot strip across the object's left edge
    res, masks = ev.score_view(FakeSam([shifted]), img, pid, ignore, [1])
    v, m = real & ~ignore, shifted & ~ignore
    assert abs(res[1]["iou"] - (v & m).sum() / (v | m).sum()) < 1e-3
    assert 0.5 < res[1]["iou"] < 1.0
    # an object hidden by the robot is not scored
    res2, _ = ev.score_view(FakeSam([real]), img, pid, real.copy(), [1])
    assert res2[1]["iou"] is None


def test_prompt_box_padded_and_point_inside():
    vis = np.zeros((100, 120), bool)
    vis[30:50, 40:80] = True
    box, pts = ev.prompt_of(vis)
    assert box[0] < 40 and box[1] < 30 and box[2] > 79 and box[3] > 49
    x, y = pts[0]
    assert vis[int(y), int(x)]


def test_arm_edge_zero_on_a_matching_green_link_and_none_without_green():
    lid = np.full((200, 200), -1)
    lid[60:140, 60:140] = ev.ARM_LINKS[0]
    img = np.zeros((200, 200, 3), np.uint8)
    img[60:140, 60:140] = (40, 200, 40)
    assert ev.arm_edge(lid, img) <= 1.0
    img2 = np.roll(img, 5, axis=1)
    assert 2.0 <= ev.arm_edge(lid, img2) <= 5.0
    assert ev.arm_edge(lid, np.zeros_like(img)) is None


def test_heldout_index_avoids_plate_frames():
    used = np.arange(0, 100, 10)
    assert ev.heldout_index(100, used) in (49, 51)
    assert ev.heldout_index(100, used, want=20) in (19, 21)
    assert ev.heldout_index(3, [0, 1, 2]) is None


def test_orbit_poses_look_at_the_centre():
    c = np.array([0.5, 0.0, TABLE_Z])
    for T in ev.orbit_poses(c, 6):
        p = T[:3, :3] @ c + T[:3, 3]
        assert abs(p[0]) < 1e-9 and abs(p[1]) < 1e-9 and p[2] > 0.5


def test_support_dips_lower_around_a_lowered_object():
    import cv2
    from types import SimpleNamespace
    from teleop_recon.build import support_dips
    sup = SimpleNamespace(o=np.zeros(3), u=np.array([1.0, 0, 0]), v=np.array([0, 1.0, 0]), n=np.array([0, 0, 1.0]))
    g = np.linspace(-0.1, 0.1, 21)
    X, Y = np.meshgrid(g, g)
    V = np.stack([X.ravel(), Y.ravel(), np.zeros(X.size)], 1)
    hull = cv2.convexHull(np.array([[-0.02, -0.02], [0.02, -0.02], [0.02, 0.02], [-0.02, 0.02]], np.float32))
    V2, meta = support_dips(V, sup, [(hull, -0.003, "object_0")])
    z = V2[:, 2]
    assert abs(z[np.argmin(np.linalg.norm(V[:, :2], axis=1))] + 0.003) < 1e-9     # under it: the full dip
    far = np.abs(V[:, :2]).max(1) > 0.02 + 0.005 + 0.035 + 1e-6
    assert np.all(z[far] == 0)                                                   # beyond the fade: untouched
    assert np.all(z <= 0) and np.all(z >= -0.003 - 1e-12)
    assert meta[0]["object"] == "object_0" and meta[0]["dz_mm"] == -3.0


class _OneTriangleRobot:
    """A robot whose only meshes are one triangle on the proximal link and one on the gripper; the proximal link moves
    by q[1] along x."""

    def mesh_arrays(self, exclude=()):
        from teleop_recon.urdf import LINKS
        tri = np.array([[0.0, 0.0, 0.0], [0.1, 0.0, 0.0], [0.0, 0.1, 0.0]])
        Vs, Fs, Ls, n = [], [], [], 0
        for link, z in (("proximal_link", 0.0), ("gripper_link", 1.0)):
            if link in exclude:
                continue
            Vs.append(tri + [0, 0, z])
            Fs.append(np.array([[0, 1, 2]]) + n)
            Ls.append(np.full(3, LINKS.index(link)))
            n += 3
        return np.vstack(Vs), np.vstack(Fs), np.concatenate(Ls)

    def link_transforms(self, q):
        T = np.eye(4)
        T[0, 3] = q[1]
        return {"proximal_link": T}


def test_swept_samples_cover_the_carve_links_at_every_reading():
    from teleop_recon import robotmask as rm
    qs = np.array([[0, 0.0, 0, 0, 0, 0], [0, 0.5, 0, 0, 0, 0]])
    P = rm.swept_samples(_OneTriangleRobot(), qs, n=500, rng=np.random.default_rng(1))
    assert P.shape == (1000, 3)
    assert np.allclose(P[:, 2], 0.0)                       # the gripper (not a carve link) is left out
    a, b = P[:500], P[500:]
    assert a[:, 0].min() >= -1e-9 and a[:, 0].max() <= 0.1 + 1e-9
    assert np.allclose(b[:, 0] - 0.5, a[:, 0]) and np.allclose(b[:, 1], a[:, 1])   # same points, moved by the reading
    assert np.all(a[:, 0] + a[:, 1] <= 0.1 + 1e-9)          # inside the triangle


def test_a_part_outside_the_box_does_not_move_the_pictures_centre():
    from teleop_recon.evaluate import look_centre
    at = lambda x, **k: dict(dict(V=np.full((3, 3), x), kind="object", outside=False), **k)
    parts = [at(9.0, kind="support"), at(1.0), at(2.0)]
    assert np.allclose(look_centre(parts), 1.5) and np.allclose(look_centre(parts + [at(6.0, outside=True)]), 1.5)
    assert np.allclose(look_centre(parts[:1]), 9.0)


def test_structure_goes_past_the_tables_edge_and_things_end_inside_it_however_wide():
    """A table 80 cm deep: a row of things 60 cm long that touch, a book that juts out, a board that goes on past the edge. What
    stands beside it, where no camera says how far it goes on: a wide one is furniture."""
    g = np.stack(np.meshgrid(np.arange(0, 0.8, 0.004), np.arange(0, 1.0, 0.004), indexing="ij"), -1).reshape(-1, 2)

    def cloud(x0, x1, y0, y1, h=0.09):
        """The top and the four sides of a block, over a table seen where nothing hides it."""
        a, b, z = np.arange(x0, x1, 0.004), np.arange(y0, y1, 0.004), np.arange(0.002, h, 0.004)
        side = [(x, y, k) for k in z for x, y in [(x, y) for x in a for y in (y0, y1)] + [(x, y) for x in (x0, x1) for y in b]]
        hid = (g[:, 0] >= x0) & (g[:, 0] <= x1) & (g[:, 1] >= y0) & (g[:, 1] <= y1)
        return np.concatenate([np.array(side), [(x, y, h) for x in a for y in b], np.c_[g[~hid], np.zeros((~hid).sum())]])
    free = lambda P: (P[:, 0] > 0.8) & (P[:, 0] < 0.9)      # a camera sees past the table's end there, farther on nothing is seen
    found = lambda *at, seen=free: len(ob.clusters(cloud(*at), (np.array([0.0, 0, 1]), 0.0), log=lambda *a: None, open_fn=seen))
    assert found(0.3, 0.45, 0.2, 0.8) == 1          # wide
    assert found(0.6, 0.83, 0.3, 0.5) == 1          # juts out 3 cm
    assert found(0.5, 0.95, 0.3, 0.5) == 0          # goes on 15 cm
    assert found(0.3, 0.45, 0.2, 0.4, 0.5) == 0     # up to the box's top
    nothing = lambda P: np.zeros(len(P), bool)
    assert found(0.5, 0.95, 0.3, 0.5, seen=nothing) == found(0.5, 0.95, 0.3, 0.5, seen=None) == 1
    assert found(0.77, 1.3, 0.3, 0.5, seen=nothing) == 0 and found(0.77, 1.1, 0.3, 0.5, seen=nothing) == 1


def test_the_table_where_a_wrongly_placed_camera_sees_it_is_no_thing():
    """One camera's table is the plane, the other's rises out of it by 16 degrees with a cube standing on it; a book lies on the first."""
    g = np.stack(np.meshgrid(np.arange(0, 0.6, 0.004), np.arange(0, 0.6, 0.004), indexing="ij"), -1).reshape(-1, 2)
    a = np.radians(16.0)
    m = np.array([-np.sin(a), 0.0, np.cos(a)])              # its own plane: z = tan(16) * (x - 0.3)
    z = np.where(g[:, 0] > 0.3, (g[:, 0] - 0.3) * np.tan(a), 0.0) + 0.05 * (np.abs(g - 0.45).max(1) < 0.03)
    book = (g[:, 0] < 0.2) & (g[:, 1] > 0.1) & (g[:, 1] < 0.3) & (g[:, 0] > 0.05)
    P = np.c_[g, np.where(book, 0.03, z)]
    P = np.concatenate([P, np.c_[g[book], np.full(book.sum(), 0.012)]])
    up = np.array([0.0, 0, 1])
    got = lambda tables: ob.clusters(P, (up, 0.0), log=lambda *a: None, stacks=False, tables=tables)
    assert len(got(())) == 2
    s, = got([(up, 0.0), (m, 0.3 * np.sin(a))])
    assert s.centre[0] < 0.25 and abs(s.height - 0.03) < 0.004


@pytest.mark.parametrize("beside, n", [(None, 1), (1.5, 0)])
def test_a_box_at_the_far_edge_hides_the_table_behind_it_and_is_no_structure(beside, n):
    """The table is not measured behind the box, so its edge is found under the box. A camera that measures the box
    there says nothing about the table: an object. One that measures something far behind that place: structure."""
    from teleop_recon.prim import PinView
    from teleop_recon.surroundings import seen_past
    a, b = np.arange(0, 1.0, 0.004), np.arange(0, 1.0, 0.004)
    g = np.stack(np.meshgrid(a, b, indexing="ij"), -1).reshape(-1, 2)
    g = g[~((g[:, 0] > 0.7) & (g[:, 0] < 1.0))]             # the box's own place and the shadow behind it
    x, y, z = np.arange(0.56, 0.80, 0.004), np.arange(0.4, 0.62, 0.004), np.arange(0.002, 0.084, 0.004)
    top = np.stack(np.meshgrid(x, y, [0.084], indexing="ij"), -1).reshape(-1, 3)
    front = np.stack(np.meshgrid([0.56], y, z, indexing="ij"), -1).reshape(-1, 3)
    P = np.concatenate([np.c_[g, np.zeros(len(g))], top, front])
    T = np.array([[0.0, 1, 0, -0.5], [1, 0, 0, -0.75], [0, 0, -1, 1.0], [0, 0, 0, 1]])      # looks down on it
    view = PinView("d", "left", np.array([[200.0, 0, 100], [0, 200, 100], [0, 0, 1]]), T, 200, 200)
    D = np.full((200, 200), beside or 0.916, np.float32)
    got = ob.clusters(P, (np.array([0.0, 0, 1]), 0.0), log=lambda *a: None, open_fn=lambda X: seen_past(X, view, D))
    assert len(got) == n
