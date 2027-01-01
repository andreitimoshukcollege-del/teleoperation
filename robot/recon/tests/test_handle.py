"""Handles (handle.py): a mug gets its bar at the right side and size, a cup none, and the bar's hole stays open in the blocks."""
import pickle
from types import SimpleNamespace

import numpy as np
import pytest

from teleop_recon import handle, physics
from test_hollow import PLANE, lathe, rounded
from test_physics import at, scan, solid, written
from test_turned import arm_views, inputs

WAY, REACH, THICK, LOW, HIGH = 0.9, 0.032, 0.011, 0.020, 0.072


def bar(way=WAY):
    return handle.tube((way, LOW, HIGH, REACH, THICK), lambda z: 0.0385)


def mug(way=WAY):
    (V, F), (Vh, Fh) = lathe([(rounded(.0385, .0385), 0), (rounded(.0385, .0385), .09)]), bar(way)
    return np.r_[V, Vh], np.r_[F, Fh + len(V)]


def got(mesh, now, ahead=False, score=None):
    """What the step does with a thing of this mesh that is `now` after the steps before it. ahead: a fit worker looked for it."""
    P, sil, dep, Tbp = inputs([mesh])
    sil += arm_views([mesh], moved=3)
    s, r = SimpleNamespace(P=P, plane=PLANE, height=0.09), dict(describe="turned body")
    views = [(v, d) for v, d, *_ in dep]
    score = score or (lambda m: {k: dict(err_mm=abs(np.ptp(V[:, 0]) - np.ptp(mesh[0][:, 0])) * 1000) for k, (V, _) in m.items()})
    found = pickle.loads(pickle.dumps(handle.look_for(P, (sil, dep, Tbp), views))) if ahead else None
    return handle.put_on(s, r, now, (sil, dep, Tbp), [], views, score, found=found), r


@pytest.mark.parametrize("way", [WAY, WAY + 2.2])
def test_a_mug_gets_its_handle_at_the_right_side_and_size(way):
    wide = lathe([(rounded(.05, .05), 0), (rounded(.05, .05), .085)])
    said, r = got(mug(way), wide)
    assert r["describe"].startswith("turned body, with a handle"), said
    V, _ = r["hull"]
    out = V[np.linalg.norm(V[:, :2], axis=1) > 0.050]
    off = np.arctan2(*out[:, :2].mean(0)[::-1]) - way
    assert abs((off + np.pi) % (2 * np.pi) - np.pi) < np.radians(6), said
    assert abs(np.linalg.norm(V[:, :2], axis=1).max() - 0.0385 - REACH) < 0.003, said
    assert abs(np.ptp(V[:, 2]) - 0.09) < 0.003, said


def test_a_fit_worker_finds_the_same():
    wide = lathe([(rounded(.05, .05), 0), (rounded(.05, .05), .085)])
    (_, a), (_, b) = got(mug(), wide), got(mug(), wide, ahead=True)
    assert np.array_equal(a["hull"][0], b["hull"][0]) and np.array_equal(a["hull"][1], b["hull"][1])


def test_a_cup_gets_none_and_no_bar_is_tried(monkeypatch):
    monkeypatch.setattr(handle.Bar, "solve", lambda self: pytest.fail("nothing is beside the cup"))
    cup = lathe([(rounded(.0385, .0385), 0), (rounded(.0385, .0385), .09)])
    said, r = got(cup, lathe([(rounded(.05, .05), 0), (rounded(.05, .05), .085)]))
    assert r == dict(describe="turned body"), said


def test_what_its_outlines_explain_stays_whatever_the_depth_likes():
    said, r = got(mug(), mug(), score=lambda m: {k: dict(err_mm=5.0 + 2 * (k == "now")) for k in m})
    assert r == dict(describe="turned body") and "fit the thing as it is better" in said, said


@pytest.mark.parametrize("was, now, less", [(.975, .69, True), (.92, .50, True), (.95, .972, False), (.95, .94, True), (.871, .814, False)])
def test_only_a_raw_thing_may_lose_some_of_its_outlines(was, now, less):
    """Two things of the lab without a handle (a box, a toy), and three mugs."""
    assert handle.fits_less(was, now) == less


def test_the_mug_and_its_handle_stay_open_in_the_blocks():
    a, b = .0385, .0355
    (V, F), (Vh, Fh) = lathe([(rounded(a, a), 0), (rounded(a, a), .09), (rounded(b, b), .09), (rounded(b, b), .003), (rounded(.01, .01), .003)]), bar()
    mesh = np.array([at(*q) for q in np.r_[V, Vh] + [0.4, 0, 0]]), np.r_[F, Fh + len(V)]
    d = written(scan({"mug": (mesh, "hollow, with a handle, wall 3.0 mm")}))
    pieces = solid(d, "mug", unseen=False)
    hole = (a + REACH - THICK) / 2 + a / 2
    for p in ([.4, 0, .05], [.4 + .028 * np.cos(WAY), .028 * np.sin(WAY), .05], [.4 + hole * np.cos(WAY), hole * np.sin(WAY), (LOW + HIGH) / 2]):
        assert min((physics._planes(h) @ [*p, 1]).max() for h in pieces) > 0.003, p
    assert len(pieces) <= physics.MAX_PIECES - 3 and physics.read(d)["parts"]["mug"]["notes"]["fit_p95_mm"] < 1.5
