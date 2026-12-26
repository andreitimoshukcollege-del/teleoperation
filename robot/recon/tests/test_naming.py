"""Parts named by colour and shape, unique, with their old ids and references kept."""
import numpy as np

from teleop_recon import naming


def _box(c, ext, z0=0.0):
    x, y, h = ext
    V = np.array([[c[0] + sx * x / 2, c[1] + sy * y / 2, z0 + sz * h] for sx in (-1, 1) for sy in (-1, 1) for sz in (0, 1)])
    return V


def _part(name, label, V, rgb, kind="object", **meta):
    tex = np.tile(np.asarray(rgb, np.uint8), (8, 8, 1))
    return dict(name=name, label=label, V=V, tex=tex, cls_tex=np.zeros((8, 8), np.uint8), meta=dict(kind=kind, **meta))


def test_colour_words():
    assert naming.colour_name([[90, 200, 190]] * 10) == "teal"
    assert naming.colour_name([[120, 60, 170]] * 10) == "purple"
    assert naming.colour_name([[235, 235, 230]] * 10) == "white"
    assert naming.colour_name([[208, 247, 240]] * 10) == "teal"         # the teal box of 12-03, brightly lit
    assert naming.colour_name([[205, 208, 189]] * 10) == "white"        # ... and 12-20's white block
    assert naming.colour_name([[110, 110, 112]] * 10) == "grey"
    assert naming.colour_name([[200, 160, 110]] * 10) == "tan"
    rng = np.random.default_rng(0)
    cover = np.array([[220, 40, 40], [40, 60, 220], [240, 220, 40], [40, 180, 60]])[rng.integers(0, 4, 400)]
    assert naming.colour_name(cover) == "multicoloured"
    # a stack of books: mostly pages, its covers a few hues
    books = np.vstack([np.full((840, 3), [125, 120, 110]), cover[:160]])
    assert naming.colour_name(books) == "multicoloured"
    # a teal box with a greener face is still teal
    teal = np.vstack([np.full((70, 3), [80, 200, 185]), np.full((30, 3), [90, 200, 120])])
    assert naming.colour_name(teal) == "teal"


def test_shape_words():
    assert naming.shape_word(0.234, 0.16, 0.089) == "box"
    assert naming.shape_word(0.048, 0.041, 0.029) == "block"
    assert naming.shape_word(0.20, 0.12, 0.02) == "flat box"
    assert naming.shape_word(0.08, 0.05, 0.10, fit="cyl") == "cylinder"
    assert naming.shape_word(0.31, 0.06, 0.50, kind="obstacle") == "column"
    assert naming.shape_word(0.18, 0.05, 0.04, kind="obstacle", hangs=True) == "overhang"


def test_names_unique_with_ids_and_references():
    books = _part("object_2", "object 2 (lay, fitted)", _box((0.5, 0), (0.234, 0.16, 0.089)), (200, 160, 110))
    a = _part("object_3", "object 3 (rbox, fitted)", _box((0.5, 0), (0.144, 0.10, 0.08), 0.089), (90, 200, 190),
              stands_on="object_2")
    b = _part("object_4", "object 4 (rbox, fitted)", _box((0.3, 0.2), (0.15, 0.10, 0.08)), (90, 200, 190))
    col = _part("obstacle_0", "obstacle 0 (upright box)", _box((0.0, -0.36), (0.31, 0.06, 0.5)), (230, 230, 228),
                kind="obstacle")
    sup = dict(name="support", label="support surface", V=np.zeros((3, 3)), tex=None, cls_tex=None,
               meta=dict(kind="support", dips=[dict(object="object_2", dz_mm=-3.0)]))
    parts = [sup, books, a, b, col]
    ren = naming.name_parts(parts, np.array([0, 0, 1.0]), 0.0, log=lambda *_: None)
    assert ren == {"object_2": "tan_box", "object_3": "teal_box", "object_4": "teal_box_2", "obstacle_0": "white_column"}
    assert a["label"] == "teal box (rbox, fitted)" and a["meta"]["id"] == "object_3"
    assert a["meta"]["stands_on"] == "tan_box"                       # its own height, not the books' plus its own
    assert sup["meta"]["dips"][0]["object"] == "tan_box"
    assert len({p["name"] for p in parts}) == len(parts)


def test_an_obstacle_with_a_lower_edge_of_its_own_is_an_overhang():
    p = _part("obstacle_0", "obstacle 0 (upright box)", _box((0.1, -0.4), (0.18, 0.05, 0.04), 0.46), (230, 230, 228),
              kind="obstacle")
    p["meta"]["bottom_m"] = 0.46
    assert naming.name_parts([p], np.array([0, 0, 1.0]), 0.0, log=lambda *_: None) == {"obstacle_0": "white_overhang"}
