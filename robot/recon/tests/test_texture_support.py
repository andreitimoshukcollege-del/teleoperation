"""texture.support_detail: which detail of the views' pictures a table keeps, and what bake and matte_support make of it."""
import hashlib

import numpy as np

from teleop_recon import texture as tx

W, H, F, TEXEL = 240, 180, 300.0, 0.003
K = np.array([[F, 0, W / 2], [0, F, H / 2], [0, 0, 1]])
QUIET = dict(border_px=1, log=lambda *a: None)
TABLE = np.array([[-0.18, -0.15, 0], [0.18, -0.15, 0], [0.18, 0.15, 0], [-0.18, 0.15, 0]]), np.array([[0, 1, 2], [0, 2, 3]])
BASE = 120


def camera(x, y, z=0.7):
    """T_cam_base of a camera at (x, y, z) that looks at the middle of the table."""
    c = np.array([x, y, z], float)
    f = -c / np.linalg.norm(c)
    r = np.cross(f, [0, 1, 0])
    r /= np.linalg.norm(r)
    T = np.eye(4)
    T[:3, :3] = np.stack([r, np.cross(f, r), f])
    T[:3, 3] = -T[:3, :3] @ c
    return T


def view(name, at, paint=None, fixed=False, sees=None):
    """A picture of the grey table: paint(x, y) what is on it (a factor), sees(x, y) where the picture is valid."""
    T = camera(*at)
    v, u = np.mgrid[:H, :W]
    d = np.stack([(u + 0.5 - W / 2) / F, (v + 0.5 - H / 2) / F, np.ones((H, W))], -1) @ T[:3, :3]
    c = -T[:3, :3].T @ T[:3, 3]
    p = c + d * (-c[2] / d[..., 2])[..., None]
    g = BASE * (paint(p[..., 0], p[..., 1]) if paint else np.ones((H, W)))
    img = np.repeat(np.clip(g, 0, 255).astype(np.uint8)[..., None], 3, 2)
    return tx.View(name, img, np.ones((H, W), bool) if sees is None else sees(p[..., 0], p[..., 1]), K, T, fixed)


def painted(views):
    """(luminance / its median - 1, x, y of each of its texels, the atlas) of the table these views paint."""
    V, faces = TABLE
    at = tx.Atlas([dict(name="support", V=V, F=faces, texel=TEXEL, basis=None)])
    rgb, cls, info = tx.bake(at, views, [TABLE], support_parts=(0,), **QUIET)
    x0, y0, w, h = at.blocks[0]
    cut = np.s_[y0:y0 + h, x0:x0 + w]
    X, _, part, _, cov = (a.cpu().numpy() for a in at.texels())
    mine = (cov & (part == 0))[cut]
    out, _ = tx.matte_support(rgb[cut], mine & (cls[cut] != 255), TEXEL, mine=mine, detail=info["support_detail"][0])
    g = out.astype(float).mean(2)
    return g[mine] / np.median(g[mine]) - 1, X[cut][mine][:, 0], X[cut][mine][:, 1], at


def box(x0, x1, y0, y1, by):
    return lambda x, y: np.where((x > x0) & (x < x1) & (y > y0) & (y < y1), by, 1.0)


LEFT, RIGHT, ARM = (-0.45, 0), (0.45, 0), (0, 0.1, 0.5)
LINE = box(-0.1, 0.1, -0.004, 0.004, 0.75)


def on(x, y, x0=-0.08, x1=0.08, h=0.002):
    return (np.abs(y) < h) & (x > x0) & (x < x1)


def test_a_mark_two_views_have_stays():
    g, x, y, *_ = painted([view("a", LEFT, LINE), view("b", RIGHT, LINE)])
    assert np.median(g[on(x, y)]) < -0.15
    assert np.abs(g[np.abs(y) > 0.02]).max() < 0.03


def test_a_faint_line_stays():
    seam = box(-0.1, 0.1, -0.004, 0.004, 0.9)                           # at MATTE_FAINT nothing of it was left
    g, x, y, *_ = painted([view("a", LEFT, seam, True), view("b", RIGHT, seam, True)])
    assert np.median(g[on(x, y)]) < -0.06


def test_where_a_views_footprint_ends_there_is_no_step():
    """The arm's picture is darker by a third on its strip than the exposures explain: the blend has two steps there."""
    strip = lambda x, y: np.abs(x) < 0.03
    views = [view("a", LEFT, fixed=True), view("arm", ARM, lambda x, y: np.where(x > 0, 0.8, 1.2), sees=strip)]
    g, x, y, *_ = painted(views)
    edge = (np.abs(np.abs(x) - 0.03) < 0.008) & (np.abs(y) < 0.1)
    assert np.abs(g[edge]).max() < 0.03


def test_a_line_only_one_fixed_camera_has_stays_in_the_arms_blur():
    arm = [view(f"arm {i}", (0.02 * i, 0.1, 0.5)) for i in range(4)]
    g, x, y, *_ = painted([view("a", LEFT, LINE, True)] + arm)
    assert np.median(g[on(x, y)]) < -0.15


def test_a_lamps_reflection_one_of_two_fixed_cameras_has_goes():
    lamp = box(-0.1, 0.1, -0.006, 0.006, 1.25)
    a = view("a", LEFT, lamp, True)
    g, x, y, *_ = painted([a, view("b", RIGHT, None, True)])
    assert np.abs(g[on(x, y)]).max() < 0.03
    g, x, y, *_ = painted([a, view("b", RIGHT, lamp, True)])            # both have it: a light strip on the table
    assert np.median(g[on(x, y)]) > 0.1
    g, x, y, *_ = painted([a, view("b", RIGHT, None, True, sees=lambda x, y: y > 0.05)])  # the other does not see the place
    assert np.median(g[on(x, y)]) > 0.1


def test_a_pattern_stays():
    grain = lambda x, y: np.where((np.floor(y / 0.012) % 2) > 0, 1.12, 0.92)
    g, x, y, *_ = painted([view("a", LEFT, grain, True), view("b", RIGHT, grain, True), view("arm", ARM, grain)])
    mid = (np.abs(x) < 0.1) & (np.abs(y) < 0.1)
    assert np.corrcoef(g[mid], grain(x, y)[mid])[0, 1] > 0.8 and g[mid].std() > 0.05


def test_nothing_but_the_picture_changes():
    V, faces = TABLE
    at = tx.Atlas([dict(name="support", V=V, F=faces, texel=TEXEL, basis=None)])
    before = {k: at.out[0][k].copy() for k in ("V", "F", "UV")}
    *_, after = painted([view("a", LEFT, LINE, True), view("b", RIGHT, LINE, True)])
    for k, a in before.items():
        assert np.array_equal(a, after.out[0][k])


def test_without_detail_matte_support_is_what_it_was():
    """The room's surfaces are painted by the same function (surroundings.support_extension)."""
    rng = np.random.default_rng(3)
    rgb = np.clip(120 + rng.normal(0, 12, (90, 120, 3)) + 30 * (np.arange(120) > 60)[None, :, None], 0, 255).astype(np.uint8)
    rgb[40:43] = 60
    known = np.ones((90, 120), bool)
    known[:20, :30] = False
    out, _ = tx.matte_support(rgb, known, TEXEL, flat=known)
    assert hashlib.sha256(out.tobytes()).hexdigest()[:16] == "e145a8e2e084faea"
