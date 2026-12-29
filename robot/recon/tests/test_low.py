"""Low things (low.py): under the height map's 2 cm, found where an outline in a picture and a step of the depth along it agree.
CPU, synthetic: two fixed cameras' depth of a table with a plate, a thin book, a cable and a print on it."""
from types import SimpleNamespace

import numpy as np
import pytest

from synth import box
from test_divide import EYES, K, Sam, UP, W, H, quiet, scene
from test_hollow import lathe, rounded
from teleop_recon.build import Build
from teleop_recon import divide, low, objects as ob, wirestep


class Eyes(Sam):
    """... and in an enlarged crop, what is at the click or in the middle of the box."""
    def segment(self, im, boxes, points, labels, whole=False, keep=None):
        of = np.rint(im[..., 1] / 20.0)
        at = [p[0] if p else (np.array(b[:2]) + b[2:]) / 2 for b, p in zip(boxes, points)]
        return np.stack([of == of[int(y), int(x)] for x, y in at]), np.full(len(at), 0.9, np.float32)


def table(*things, lift=None, robot=None):
    """What low.find finds of the things (meshes) beside a thin post; lift = (x, y, radius, by): the depth reads the bare table
    too high there; robot: it hides this share of the first thing, in one picture from the right, in the other from below."""
    cams, _, shown = scene(*[[(m, False)] for m in (*things, box((0.26, 0.26, 0), (0.02, 0.02, 0.05)))])
    P = np.concatenate([c[1] for c in cams])
    P = P[abs(P[:, :2]).max(1) < 0.4]
    if lift:
        P[np.hypot(P[:, 0] - lift[0], P[:, 1] - lift[1]) < lift[2], 2] += lift[3]
    for v, X, px, z, _, _ in cams:
        v["scene_depth"] = np.zeros((H, W))
        v["scene_depth"][tuple(px.astype(int)[:, ::-1].T)] = z
    for k, (v, *_) in enumerate(cams if robot else ()):
        at = np.nonzero(shown[k] == 1)[1 - k]
        v["valid"] = np.indices((H, W))[1 - k] < np.percentile(at, 100 * (1 - robot))
        v["img"] = np.where(v["valid"][..., None], v["img"], 0).astype(np.uint8)
    return low.find(P, UP, [], [c[0] for c in cams], Eyes(), log=quiet), shown


PLATE = lathe([(rounded(.050, .050), 0), (rounded(.088, .088), .015), (rounded(.080, .080), .015), (rounded(.050, .050), .003)], (0.12, -0.08))
BOOK = box((-0.10, 0.06, 0), (0.15, 0.10, 0.010), 0.3)


def test_a_plate_and_a_thin_book_are_things():
    got, shown = table(PLATE, BOOK)
    assert len(got) == 2
    for s, out in got:
        t = 1 if s.centre[0] > 0 else 2
        at, area, high = (((0.12, -0.08), np.pi * .088 ** 2, .015), ((-0.10, 0.06), .015, .010))[t - 1]
        assert np.hypot(*(s.centre[:2] - at)) < 0.02 and abs(s.height - high) < 0.003
        assert abs(s.cells[0].sum() * ob.GRID ** 2 / area - 1) < 0.2     # whole cells, those at its edge too
        assert len(out) == 2                                    # both cameras' outlines of it
        for v, m, _ in out:
            true = shown[int(v["name"][-1])] == t
            assert (m & true).sum() > 0.85 * (m | true).sum()
    assert [s.id for s, _ in got] == [0, 1]


def bars(*of):
    """One mesh of some boxes ((x, y), (length, width)), 12 mm high."""
    V, F = zip(*[box((*at, 0), (*size, 0.012)) for at, size in of])
    return np.concatenate(V), np.concatenate([f + sum(len(v) for v in V[:k]) for k, f in enumerate(F)])


ELL = bars(((-0.02, 0), (0.018, 0.09)), ((0.014, -0.036), (0.05, 0.018)))
YOU = bars(((-0.034, 0), (0.018, 0.08)), ((0.034, 0), (0.018, 0.08)), ((0, -0.031), (0.05, 0.018)))


@pytest.mark.parametrize("letter", [ELL, YOU])
def test_a_letter_is_a_thing_with_its_own_outline(letter):
    got, shown = table(letter)
    assert len(got) == 1 and got[0][0].slim
    s = got[0][0]
    assert abs(s.height - 0.012) < 0.003
    for v, m, _ in got[0][1]:                   # no corner filled
        true = shown[int(v["name"][-1])] == 1
        assert (m & true).sum() > 0.85 * (m | true).sum()


def test_a_slim_thing_hides_nothing_of_what_stands_beside_it():
    a, b, c = (SimpleNamespace(id=k, slim=k == 1) for k in range(3))
    of = Build.neighbours(SimpleNamespace(seeds=[a, b, c], masks={}), a)
    assert [o.id for o, _ in of] == [2] and not table(PLATE)[0][0][0].slim


def test_a_plate_that_the_robot_hides_in_part_is_whole():
    got, _ = table(PLATE, robot=0.3)            # its outline ends at the robot, and there the plate goes on
    assert len(got) == 1 and len(got[0][1]) == 2
    s = got[0][0]
    assert np.hypot(*(s.cells[0].nonzero() + s.cells[1][:, None]).mean(1) * ob.GRID - (0.12, -0.08)) < 0.02
    assert abs(s.cells[0].sum() * ob.GRID ** 2 / (np.pi * .088 ** 2) - 1) < 0.2


@pytest.mark.parametrize("why, things, lift", [
    ("a print has an outline and no step", [box((0, 0, 0), (0.15, 0.10, 0.0004))], None),
    ("a fault of the depth has a step and no outline", [], (0.0, 0.0, 0.05, 0.007)),
    ("a fault across a print's edge is no step along it", [box((0, 0, 0), (0.15, 0.10, 0.0004))], (0.08, 0.0, 0.03, 0.008)),
    ("a cable is no thing of its own", [box((0, 0, 0), (0.30, 0.012, 0.010))], None),
    ("a long strip may be a cable", [box((0, 0, 0), (0.20, 0.016, 0.012))], None)])
def test_what_is_no_thing(why, things, lift):
    assert table(*things, lift=lift)[0] == [], why


def test_what_a_thing_holds_already_is_not_found_again():
    cams, s, _ = scene([(BOOK, False)])
    for v, X, px, z, _, _ in cams:
        v["scene_depth"] = np.zeros((H, W))
    P = np.concatenate([c[1] for c in cams])
    assert low.find(P[abs(P[:, :2]).max(1) < 0.4], UP, [s], [c[0] for c in cams], Eyes(), log=quiet) == []


def test_a_plate_that_touches_a_box_comes_apart_from_it():
    """Most of the plate lies as low as the table: its rim is what the two have in common, its outline is all of it."""
    cams, s, _ = scene([(PLATE, False)], [(box((0.012, -0.08, 0), (0.04, 0.12, 0.06)), True)])
    got = [a for a, _ in divide.split(s, cams, Eyes(), log=quiet)]
    assert len(got) == 2 and [round(a.height, 2) for a in got] == [.01, .06] or [round(a.height, 2) for a in got] == [.02, .06]
    at = got[0].cells[0].nonzero() + got[0].cells[1][:, None]
    assert np.hypot(*(at.mean(1) * ob.GRID - (0.12, -0.08))) < 0.02 and np.ptp(at[0]) * ob.GRID > 0.15


def test_a_low_thing_is_no_word_against_a_cable():
    """Over the cap of a table's cable hole runs a cable, and the cap's outline broke it in two while the wire step was told
    what is a thing: it is told no outline."""
    b = SimpleNamespace(plate={}, plane=UP, V=None, F=None, median_depth={}, masks={1: ["the cap's"]}, seeds=[SimpleNamespace(id=1, low=True)])
    assert "the cap's" not in str(wirestep.state_of(b))
