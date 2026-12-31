"""A thing's thin part (thinparts.py): a blade and a foot plate come back, on what the fits made of the rest; a cable, a print,
a shadow and a second thing that only touch it do not become part of it."""
import numpy as np
import pytest
import torch

from synth import box
from teleop_recon import build, objects as ob, raster, thinparts, wires

warned = []
UP = (np.array([0.0, 0, 1]), 0.0)
W, H = 480, 360
TABLE, GREY, BLUE, DARK = (150, 140, 120), (90, 95, 100), (50, 70, 130), (70, 66, 56)


def rod(x0, x1, r, z, n=24):
    """A round rod along x from x0 to x1, its axis z over the table."""
    a = np.arange(n) * 2 * np.pi / n
    V = np.concatenate([np.stack([np.full(n, x), r * np.cos(a), z + r * np.sin(a)], 1) for x in (x0, x1)] + [[[x0, 0, z], [x1, 0, z]]])
    i = np.arange(n)
    j = (i + 1) % n
    return V, np.concatenate([np.stack(t, 1) for t in ((i, j, j + n), (i, j + n, i + n), (j, i, 0 * i + 2 * n), (i + n, j + n, 0 * i + 2 * n + 1))])


def arc(r, thick):
    """A short cable along the table from the BOX's side, a quarter of a circle of radius r."""
    a = np.linspace(0, np.pi / 2, 12)
    return wires.tube(np.stack([0.04 + r * np.sin(a), r - r * np.cos(a), 0 * a + thick], 1), thick)


def seed(mesh):
    """What the depth cameras see of a mesh: its points over 4 mm."""
    V, F = mesh
    a, b = np.random.default_rng(0).random((2, len(F), 3000))
    a, b = np.where(a + b > 1, 1 - a, a)[..., None], np.where(a + b > 1, 1 - b, b)[..., None]
    P = (V[F[:, 0], None] + a * (V[F[:, 1]] - V[F[:, 0]])[:, None] + b * (V[F[:, 2]] - V[F[:, 0]])[:, None]).reshape(-1, 3)
    P = P[P[:, 2] > 0.004]
    ij = np.floor(P[:, :2] / ob.GRID).astype(int)
    i0 = ij.min(0) - 2
    cells = np.zeros(ij.max(0) - i0 + 3, bool)
    cells[tuple((ij - i0).T)] = True
    return ob.Seed(0, P, (cells, i0), UP, ob.GRID)


class Sam:
    """Its three answers for a point: the piece it is on, and twice the pieces that answer[piece] names, a pixel too wide, as SAM draws."""
    def __init__(self, answer):
        self.answer, self.of = answer, {}

    def ask(self, img, pts, view):
        name, out = self.of[id(img)], []
        for x, y in np.rint(pts).astype(int):
            k = name[y, x]
            whole = thinparts._grown(np.isin(name, self.answer[k]), 1)
            out += [name == k, whole, whole]
        return torch.as_tensor(np.where(out, 5.0, -5.0), dtype=torch.float32), np.ones(len(out))


def table(thick, thin, colour, back, own=GREY, board=box((0, 0, -0.01), (1.2, 1.2, 0.01))):
    """(build, its one seed) with 8 pictures of both. back: SAM asked from the thin piece answers with the thick one too."""
    sam, views, n = Sam({1: [1, 2], 2: [1, 2] if back else [2]}), [], len(thick[0])
    V, F = np.concatenate([thick[0], thin[0], board[0]]), np.concatenate([thick[1], thin[1] + n, board[1] + n + len(thin[0])])
    of = np.repeat([1, 2, 0], [len(thick[1]), len(thin[1]), len(board[1])])
    K = np.array([[420.0, 0, W / 2], [0, 420, H / 2], [0, 0, 1]])
    for k in range(8):
        a, up = 2 * np.pi * k / 8 + 0.2, (0.7, 1.0)[k % 2]
        z = -np.array([np.cos(a) * np.cos(up), np.sin(a) * np.cos(up), np.sin(up)])
        x = np.cross(z, [0, 0, 1.0])
        x /= np.linalg.norm(x)
        T = np.eye(4)
        T[:3, :3], T[2, 3] = np.stack([x, np.cross(z, x), z]), 0.6
        tri = raster.render(V.astype(np.float32), F, T, K, W, H)[1][0].cpu().numpy()
        name = np.where(tri >= 0, of[np.maximum(tri, 0)], 0)
        img = np.array([TABLE, own, colour], np.uint8)[name]
        views.append(dict(name=f"cam{k}", K=K, T=T, w=W, h=H, img=img, valid=np.ones((H, W), bool)))
        sam.of[id(img)] = name
    s = seed(thick)
    me = build.Build.__new__(build.Build)
    me.__dict__.update(seeds=[s], view_list=views, log=lambda *x: None, warn=lambda *x: warned.append(x), stacks=[], neighbours=lambda s: [], robot_excl=lambda P: np.zeros(len(P), bool),
                       masks={0: [dict(view=v, ok=True, mask=sam.of[id(v["img"])] == 1) for v in views]},
                       results={0: dict(dep_views=1, keep="hull", hull=thick, describe="a box")})
    me.grow_thin(sam)
    for found in me.thin:
        me._optional("thin part", me.join_thin, *found)
    return me, s


def size(me):
    return np.ptp(me.results[0]["hull"][0], 0) * 1000


BOX = box((0, 0, 0), (0.08, 0.06, 0.05))


def test_a_grip_gets_its_blade():
    me, s = table(rod(-0.1, 0.0, 0.013, 0.013), rod(0.0, 0.1, 0.003, 0.013), GREY, True)
    assert np.abs(size(me) - [200, 26, 26]).max() < 4 and me.results[0]["union"]
    assert s.footprint_fn(0.0)(np.array([[0.08, 0.0, 0.0]])).all()           # the table test and the paint know it too


def test_an_upright_plate_gets_its_foot():
    me, _ = table(box((0, 0, 0), (0.005, 0.06, 0.06)), box((0.0275, 0, 0), (0.05, 0.06, 0.004)), BLUE, True, own=BLUE)
    assert np.abs(size(me) - [55, 60, 60]).max() < 5


@pytest.mark.parametrize("thin, colour, back", [
    (rod(0.04, 0.45, 0.003, 0.003), (30, 30, 30), False),               # a cable that touches the box
    (rod(0.04, 0.45, 0.003, 0.003), GREY, True),                        # ... of its colour, and SAM takes them for one
    (arc(0.15, 0.003), GREY, True),                                     # ... short and bent
    (box((0.075, 0, 0), (0.07, 0.03, 0.0001)), (200, 40, 40), True),    # a printed bar beside it
    (box((0.07, 0, 0), (0.06, 0.06, 0.0001)), DARK, True),              # its shadow
    (box((0.075, 0, 0), (0.07, 0.03, 0.0001)), GREY, True),             # ... printed in the box's own colour
    (box((0.07, 0, 0), (0.06, 0.04, 0.02)), GREY, False),               # a second thing against it
], ids=["cable", "cable of its colour", "bent cable", "print", "shadow", "print of its colour", "second thing"])
def test_what_only_touches_it_is_no_part(thin, colour, back):
    me, s = table(BOX, thin, colour, back)
    assert np.allclose(size(me), [80, 60, 50]) and "union" not in me.results[0]


def test_a_plate_on_the_floor_past_the_tables_edge_is_no_part():
    me, _ = table(BOX, box((0.09, 0, -0.3), (0.1, 0.06, 0.01)), GREY, True, board=box((-0.36, 0, -0.01), (0.8, 1.2, 0.01)))
    assert np.allclose(size(me), [80, 60, 50]) and me.thin == []


def test_a_grip_with_a_long_cable_is_no_blade():
    me, _ = table(rod(-0.1, 0.0, 0.013, 0.013), rod(0.0, 0.45, 0.003, 0.013), GREY, True)
    assert np.abs(size(me) - [100, 26, 26]).max() < 1 and me.thin == []


def test_a_bottle_that_lies_keeps_the_neck_that_depth_measured():
    me, _ = table(rod(-0.14, 0.0, 0.033, 0.033), rod(0.0, 0.06, 0.014, 0.033), GREY, True)
    assert all(body is None for _, _, body, _ in me.thin)


def test_a_step_that_fails_leaves_the_thing_as_it_was(monkeypatch):
    def fails(*_):
        raise RuntimeError("in the paint")
    monkeypatch.setattr(thinparts, "onto", fails)
    me, s = table(rod(-0.1, 0.0, 0.013, 0.013), rod(0.0, 0.1, 0.003, 0.013), GREY, True)
    assert me.thin and "in the paint" in warned.pop()[1] and np.abs(size(me) - [100, 26, 26]).max() < 1
    assert not s.footprint_fn(0.0)(np.array([[0.08, 0.0, 0.0]])).any()
