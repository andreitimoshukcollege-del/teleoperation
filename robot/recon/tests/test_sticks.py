"""Handles (sticks.py): a mug gets the one it was seen with, by the outlines of two sides, and the depth if it has it; one witness alone adds nothing."""
import numpy as np
import pytest

from teleop_recon import raster, sticks
from teleop_recon.geom import look_at
from teleop_recon.prim import PinView
from test_hollow import K, H, W, block, closed, lathe, mug, rounded  # noqa: F401

EYES = [("cam0", (-0.45, 0.35, 0.50)), ("cam1", (0.45, -0.35, 0.50)), ("wrist", (0.1, -0.3, 0.35)), ("wrist", (0.15, 0.3, 0.35))]
T = np.eye(4)
BODY = lathe([(rounded(.041, .041), 0), (rounded(.041, .041), .09)])


def grip(thick=0.010):
    """A handle along x, 33 mm out, 15 to 77 mm high, 10 mm thick: three bars."""
    def bar(x0, x1, z0, z1):
        V, F = block((x1 - x0) / 2, thick / 2, z1 - z0, ((x0 + x1) / 2, 0))
        return V + [0, 0, z0], F
    return [bar(.040, .074, .067, .077), bar(.064, .074, .015, .077), bar(.040, .074, .015, .025)]


def points(meshes, by=0.003):
    """The meshes' surfaces on a grid, as the fused surface has them."""
    P = []
    for V, F in meshes:
        a = V[F]
        g = np.array([(i, j) for i in np.linspace(0, 1, 40) for j in np.linspace(0, 1, 40) if i + j <= 1])
        P.append((a[:, None, 0] + g[:, :1] * (a[:, None, 1] - a[:, None, 0]) + g[:, 1:] * (a[:, None, 2] - a[:, None, 0])).reshape(-1, 3))
    P = np.concatenate(P)
    return P[np.unique(np.floor(P / by).astype(int), axis=0, return_index=True)[1]]


def outlines(meshes, hide=(), off=(0, 0), eyes=EYES):
    """[(PinView, mask, ignore)]: the arm's pictures lie off (px) beside where they should."""
    out = []
    for name, e in eyes:
        v = PinView(name, name, K * [[4], [4], [1]], look_at(e, (0, 0, 0.04)), W * 4, H * 4)
        m, ign = [np.any([raster.render(*x, v.T, v.K, v.w, v.h)[0][0].cpu().numpy() > 0 for x in xs] + [np.zeros((v.h, v.w), bool)], 0)
                  for xs in (meshes, hide)]
        s = np.roll(m, off, (1, 0)) if name == "wrist" else m
        out.append((v, s, ign & ~s))
    return out


def test_a_mug_gets_the_handle_it_was_seen_with():
    Q = points([BODY, *grip()])
    m, text = sticks.handle(mug(), Q, [], outlines([BODY, *grip()], off=(5, -4)), T)
    assert m is not None, text
    V = m[0][len(mug()[0]):]
    assert closed(*m)
    assert V[:, 0].max() == pytest.approx(.074, abs=.003) and np.ptp(V[:, 1]) == pytest.approx(.010, abs=.004)
    # how high it is only these few outlines say, some mm too much
    assert V[:, 2].min() == pytest.approx(.015, abs=.007) and V[:, 2].max() == pytest.approx(.077, abs=.006)
    assert V[:, 0].min() < .041                                             # it holds on to the wall


@pytest.mark.parametrize("depth, pictures", [(False, 0), (True, 0), (False, 1), (True, 1)])
def test_one_witness_is_none(depth, pictures):
    """Neither the depth alone, nor the outline of one picture, with or without it."""
    Q, with_it, without = points([BODY, *grip()][:4 if depth else 1]), outlines([BODY, *grip()]), outlines([BODY])
    assert sticks.handle(mug(), Q, [], with_it[:pictures] + without[pictures:], T)[0] is None


def test_the_outlines_of_two_sides_are_two_witnesses():
    m, text = sticks.handle(mug(), points([BODY]), [], outlines([BODY, *grip()], eyes=[
        ("cam0", (0.25, -0.4, 0.4)), ("cam1", (0.25, 0.4, 0.4)), ("cam2", (0.45, 0.1, 0.4))]), T)
    assert m is not None and closed(*m)
    assert m[0][:, 0].max() == pytest.approx(.074, abs=.005)


def test_what_touches_a_cup_is_no_handle_of_it():
    box = block(.02, .02, .07, (.061, 0))
    assert sticks.handle(mug(), points([BODY, box]), [points([box])], outlines([BODY], hide=[box]), T)[0] is None
    # ... and not when nobody knows it for a thing of its own
    assert sticks.handle(mug(), points([BODY, box]), [], outlines([BODY, box]), T)[0] is None
