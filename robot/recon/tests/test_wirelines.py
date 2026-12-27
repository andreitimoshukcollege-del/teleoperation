"""Lines in a picture (wirelines.py): what is found of drawn wires, and what is no wire's line."""
import numpy as np
import pytest
from scipy.ndimage import gaussian_filter

from teleop_recon import wirelines as wl
from teleop_recon.geom import look_at

H, W = 200, 320
Y, X = np.mgrid[:H, :W].astype(float)
TABLE = (150, 150, 144)


def bow(x, y0=90.0, by=25.0):
    return y0 + by * np.sin(x / 70)


def off(f=bow):
    """Signed distance (px) of every pixel from the curve y = f(x)."""
    slope = (f(X + 0.5) - f(X - 0.5))
    return (Y - f(X)) / np.hypot(1, slope)


def picture(strips, seed=0):
    """A table with strips [(distance field, from, to, colour)], a little blurred and noisy as a camera's picture is."""
    im = np.empty((H, W, 3))
    im[:] = TABLE
    im += (X / W * 12)[..., None]
    for d, a, b, colour in strips:
        im += (np.clip(d - a + 0.5, 0, 1) * np.clip(b - d + 0.5, 0, 1))[..., None] * (np.array(colour) - im)
    im = np.stack([gaussian_filter(im[..., k], 0.6) for k in range(3)], 2)
    return np.clip(im + np.random.default_rng(seed).normal(0, 1.5, im.shape), 0, 255).round().astype(np.uint8)


ALL = np.ones((H, W), bool)


def errors(line, f=bow):
    x, y = line["xy"].T
    return np.abs(y - f(x)) / np.hypot(1, f(x + 0.5) - f(x - 0.5))


@pytest.mark.parametrize("width, zoom", [(3, 1), (6, 1), (15, 1), (9, 2)])
def test_a_dark_wire_is_one_line_along_its_middle(width, zoom):
    im = picture([(off(), -width / 2, width / 2, (40, 38, 36))])
    lines = wl.find(im, ALL, zoom)
    assert len(lines) == 1
    line = lines[0]
    assert np.percentile(errors(line), 95) < 0.4 and np.ptp(line["xy"][:, 0]) > 0.93 * W
    assert abs(np.median(line["w"]) - width) < 0.6 and np.median(line["c"]) < -80
    assert np.abs(np.median(line["rgb"], 0) - (40, 38, 36)).max() < 30
    again = wl.find(im, ALL, zoom)[0]
    assert all(np.array_equal(line[k], again[k]) for k in line)


def test_an_edge_is_no_line():
    """A page's, nor a shadow's with a somewhat darker seam along it: a wire stands out from both its sides."""
    assert wl.find(picture([(off(), 0, 1000, (235, 235, 230))]), ALL) == []
    assert wl.find(picture([(off(), 0, 1000, (112, 112, 108)), (off(), -4, 0, (106, 106, 102))]), ALL) == []
    line = wl.find(picture([(off(), 0, 1000, (100, 100, 96)), (off(), -3, 3, (40, 40, 38))]), ALL)[0]
    assert -80 < np.median(line["c"]) < -40                       # its contrast is that to the side it differs from less


def test_a_shadow_beside_a_wire_adds_little_to_it():
    line = wl.find(picture([(off(), 2.5, 7, (112, 112, 108)), (off(), -2.5, 2.5, (35, 35, 35))]), ALL)[0]
    assert abs(np.median(line["w"]) - 5) < 1.5 and np.median(errors(line)) < 0.7


def test_a_glint_along_a_wire_leaves_it_one_line():
    lines = wl.find(picture([(off(), -6, 6, (40, 40, 40)), (off(), -1, 1, (175, 175, 175))]), ALL)
    assert len(lines) == 1 and abs(np.median(lines[0]["w"]) - 12) < 1 and np.median(lines[0]["c"]) < 0


def test_a_glossy_wire_is_one_line_as_wide_as_to_the_rim_beyond_its_glint():
    wire = [(off(), -6, 6, (75, 75, 72)), (off(), -4, -2, (150, 150, 145)), (off(), -2, 6, (38, 38, 38))]
    lines = wl.find(picture(wire), ALL)
    assert len(lines) == 1 and abs(np.median(lines[0]["w"]) - 12) < 0.7 and np.array_equal(lines[0]["w"], lines[0]["full"])
    assert abs(np.median(wl.find(picture(wire[2:]), ALL)[0]["w"]) - 8) < 0.7            # without a rim it is the dark part


def test_a_coloured_wire_lit_from_one_side_is_one_line():
    lit, shaded = (150, 195, 255), (40, 85, 150)
    lines = wl.find(picture([(off(), -5, 0, lit), (off(), 0, 5, shaded)]), ALL)
    assert len(lines) == 1
    line = lines[0]
    assert np.median(errors(line)) < 1 and abs(np.median(line["w"]) - 10) < 1.5
    rgb = np.median(line["rgb"], 0)
    assert (rgb > shaded).all() and (rgb < lit).all()


def test_a_line_goes_on_behind_a_crossing_one():
    across = X - 160 - 0.1 * Y
    lines = wl.find(picture([(off(), -2, 2, (40, 40, 40)), (across, -5, 5, (90, 90, 90))]), ALL)
    along = [k for k in lines if np.median(errors(k)) < 1]
    assert len(along) <= 2 and sum(np.ptp(k["xy"][:, 0]) for k in along) > 0.9 * W


def test_a_thin_faint_wire_is_one_line_over_a_gap():
    lines = wl.find(picture([(off(), -0.8, 0.8, (110, 110, 106)), (X - 160, -4, 4, TABLE)]), ALL)
    assert len(lines) == 1 and np.ptp(lines[0]["xy"][:, 0]) > 0.9 * W and np.median(errors(lines[0])) < 0.5


def test_two_wires_side_by_side_are_two_lines():
    lines = wl.find(picture([(off(), -7, -3, (40, 40, 40)), (off(), 3, 7, (40, 40, 40))]), ALL)
    assert len(lines) == 2 and all(np.median(k["c"]) < 0 for k in lines)            # what is bright between them is none


def strand(a, width, colour):
    """A round wire from `a` px beside the curve on: lighter along its middle than at its rims."""
    b, colour = a + width, np.array(colour)
    return [(off(), a, b, colour * 0.6), (off(), a + 0.2 * width, b - 0.2 * width, colour),
            (off(), a + 0.4 * width, b - 0.4 * width, colour * 1.25)]


def beside(lines, at):
    """The lines that run `at` px beside the curve."""
    return [k for k in lines if np.median(np.abs(off()[tuple(np.round(k["xy"]).astype(int).T[::-1])] - at)) < 1.2]


@pytest.mark.parametrize("n", [2, 5])
def test_wires_of_one_colour_that_touch_are_a_line_each(n):
    lines = wl.find(picture(sum([strand(9 * k - 4.5 * n, 9, (40, 85, 160)) for k in range(n)], [])), ALL)
    assert len(lines) <= n + 1
    for k in range(n):
        line = max(beside(lines, 9 * k - 4.5 * n + 4.5), key=lambda k: len(k["xy"]))
        assert np.ptp(line["xy"][:, 0]) > 0.9 * W and 6 < np.median(line["w"]) < 10.5


def test_a_wire_goes_on_over_a_crossing_of_two_others():
    others = [(X - 160 - s * 0.8 * (Y - bow(160.0)), -5, 5, c) for s, c in ((1, (235, 235, 230)), (-1, (40, 85, 160)))]
    lines = beside(wl.find(picture([(off(), -3, 3, (40, 40, 40))] + others), ALL), 0)
    assert len(lines) == 1 and np.ptp(lines[0]["xy"][:, 0]) > 0.9 * W and np.percentile(errors(lines[0]), 95) < 1.5
    assert lines[0]["seen"].mean() < 0.99                                   # and says where it was not seen


def test_a_thin_wire_beside_a_thick_one_keeps_its_line():
    lines = wl.find(picture([(off(), -16, 0, (60, 60, 58)), (off(), 4, 7, (40, 40, 40))]), ALL)
    assert len(lines) == 2
    for at, w in ((-8, 16), (5.5, 3)):
        line, = beside(lines, at)
        assert np.ptp(line["xy"][:, 0]) > 0.9 * W and abs(np.median(line["w"]) - w) < 0.15 * w + 0.3


def test_nothing_is_found_where_it_may_not_look():
    im, ok = picture([(off(), -2, 2, (40, 40, 40))]), ALL.copy()
    ok[:, 100:200] = False
    lines = wl.find(im, ok)
    assert len(lines) == 2 and not any(((k["xy"][:, 0] > 101) & (k["xy"][:, 0] < 198)).any() for k in lines)
    assert wl.find(im, np.zeros_like(ok)) == []
    white = picture([(off(), -2, 2, (235, 235, 230))])
    assert wl.find(white, off() < 1) == [] and wl.find(white, ALL)          # one side of it only: it may be an edge


def test_a_page_of_print_takes_no_minutes(monkeypatch):
    """Its strongest points only: what a wire shows of itself stays."""
    im = picture([(off(), -3, 3, (20, 20, 20))])
    im = np.clip(im + np.random.default_rng(1).normal(0, 25, (H, W, 1)), 0, 255).astype(np.uint8)
    monkeypatch.setattr(wl, "MOST", 400)
    assert max(len(p[0]) for p in wl._points(wl._features(im.astype(np.float32)), ALL, 1.8)) == 400
    assert max(np.ptp(k["xy"][:, 0]) for k in wl.find(im, ALL) if np.median(errors(k)) < 1) > 0.4 * W


@pytest.mark.parametrize("size", [(1, 1), (7, 300), (300, 7)])
def test_a_picture_too_small_for_a_line_has_none(size):
    im = np.random.default_rng(0).integers(0, 255, size + (3,), np.uint8)
    assert wl.find(im, np.ones(size, bool)) == wl.find(im, np.ones(size, bool), 2) == []
    assert wl.find(picture([]), np.pad(np.ones((H, 1), bool), ((0, 0), (0, W - 1)))) == []


def test_views_look_over_the_table_beside_the_objects():
    g = np.arange(0, 0.41, 0.02)
    gx, gy = (a.ravel() for a in np.meshgrid(g, g, indexing="ij"))
    n, at = len(g), np.arange(len(g) ** 2).reshape(len(g), -1)
    a, b, c, d = at[:-1, :-1].ravel(), at[1:, :-1].ravel(), at[:-1, 1:].ravel(), at[1:, 1:].ravel()
    V, F = np.stack([gx, gy, 0 * gx - 0.2], 1), np.r_[np.stack([a, b, c], 1), np.stack([b, d, c], 1)]
    assert len(V) == n * n

    def view(eye, to, **more):
        K = np.array([[400.0, 0, W / 2], [0, 400.0, H / 2], [0, 0, 1]])
        return dict(img=np.zeros((H, W, 3), np.uint8), valid=np.ones((H, W), bool), K=K, T=look_at(eye, to), h=H, w=W, **more)
    still = np.zeros((H, W), bool)
    still[:40] = True
    thing = np.zeros((H, W), bool)
    thing[80:120, 140:180] = True
    thing[94:106, 154:166] = False                               # a hole in its mask is not looked into either
    state = dict(plane=(np.array([0, 0, 1.0]), 0.2), V=V, F=F, masks={"near": {0: dict(mask=thing)}},
                 plate=dict(left=view((0.2, 0.21, 0.8), (0.2, 0.2, -0.2))),
                 keys=[dict(view((0.2, 0.21, 0.05), (0.2, 0.2, -0.2), still=still), name="near"),
                       dict(view((0.2, 0.21, 0.05), (0.2, 3.0, 1.0), still=still), name="away")])
    got = {name: (ok, zoom) for name, _, ok, zoom in wl.views(state)}
    assert list(got) == ["left plate", "near"] and got["left plate"][1] == 1 and got["near"][1] == 2
    ok = got["near"][0]
    assert ok[60, 60] and not ok[:41].any() and not ok[78:122, 138:182].any() and ok[74, 160]
    ok = got["left plate"][0]
    assert ok[H // 2, W // 2] and not ok[:, :40].any() and 0.3 < ok.mean() < 0.9
