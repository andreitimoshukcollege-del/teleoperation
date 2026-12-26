"""Books piled parallel come apart by the bars of their pages in the pictures (piles); one thing with bands or labels
around it does not. CPU, synthetic: one block's depth, and drawn pictures in plain colours."""
import functools
import math

import cv2
import numpy as np
import pytest

from synth import W, H, TABLE_Z, box
from teleop_recon import piles, stack
from test_stack import C, KS, PLANE, S, VIEWS, _seen, quiet

WHITE, COVER, TABLE = (215, 212, 205), (40, 60, 110), (95, 90, 84)
BOOKS = ((0.150, 0.220, 0.022), (0.150, 0.219, 0.030), (0.150, 0.219, 0.031))          # lowest first
YAW = 8.0
FINE = 2                 # the pictures: this many times finer than the depth
KP = np.array([[KS[0, 0] * FINE, 0, KS[0, 2] * FINE], [0, KS[1, 1] * FINE, KS[1, 2] * FINE], [0, 0, 1]])


def _box(a, b, h, z=0.0):
    return box((*C, TABLE_Z + z), (a, b, h), math.radians(YAW), 0.0005)[0]


def _books(books=BOOKS, inset=0.004, board=0.003):
    """[(corners, colour)], lowest first: per book two boards, and the pages between them, inset from their edges."""
    out, z = [], 0.0
    for a, b, t in books:
        out += [(_box(a, b, board, z), COVER), (_box(a - 2 * inset, b - 2 * inset, t - 2 * board, z + board), WHITE),
                (_box(a, b, board, z + t - board), COVER)]
        z += t
    return out


def _labels():
    """One block with two white labels, a margin round each, on every side: (corners, colour, the side's direction)."""
    out, c, s = [(_box(0.15, 0.22, 0.083), COVER)], math.cos(math.radians(YAW)), math.sin(math.radians(YAW))
    sides = ((c, s), 0.095, 0.075), ((-c, -s), 0.095, 0.075), ((-s, c), 0.06, 0.11), ((s, -c), 0.06, 0.11)
    for z in (0.004, 0.045):
        for n, half, off in sides:
            n = np.array([*n, 0.0])
            m, t = np.array([*C, TABLE_Z]) + off * n, np.array([-n[1], n[0], 0.0])
            out.append((np.array([m + u * half * t + (0, 0, z + h) for u in (-1, 1) for h in (0, 0.034)]), WHITE, n))
    return out


@functools.lru_cache
def _depth(top):
    P = _seen([box((*C, TABLE_Z), (0.15, 0.22, top), math.radians(YAW), 0.003)])
    return stack.around(P, PLANE, top, lambda P: np.hypot(P[:, 0] - C[0], P[:, 1] - C[1]) < 0.17)


def _find(things, top=0.083, log=quiet):
    views = []
    for i, T in enumerate(VIEWS):
        img = np.full((H * S * FINE, W * S * FINE, 3), TABLE, np.uint8)
        for X, col, *n in things:           # the cameras look down: what lies higher is drawn over what lies lower
            if not n or n[0] @ (-T[:3, :3].T @ T[:3, 3] - X[0]) > 0:
                Y = X @ T[:3, :3].T + T[:3, 3]
                q = cv2.convexHull((Y[:, :2] / Y[:, 2:] * [KP[0, 0], KP[1, 1]] + KP[:2, 2]).astype(np.float32))
                cv2.fillConvexPoly(img, np.round(q * 16).astype(np.int32), col, cv2.LINE_AA, 4)
        views.append(dict(name=f"c{i}", K=KP, T=T, img=img, valid=np.ones(img.shape[:2], bool)))
    assert stack.split(None, PLANE, top, log=quiet, near_it=_depth(top)) == []         # the depth alone: one block
    return piles.find(_depth(top), PLANE, top, views, log=log)


def test_parallel_books_come_apart():
    got = _find(_books())
    assert len(got) == 3
    z = 0.0
    for s, (a, b, t) in zip(got[::-1], BOOKS):
        assert abs(s.base - z) < 0.002 and abs(s.top - z - t) < 0.002
        assert abs(2 * s.p[3] - a) < 0.008 and abs(2 * s.p[4] - b) < 0.008 and abs(math.degrees(s.p[2]) - YAW) < 1
        z += t


@pytest.mark.parametrize("name, things", [
    ("bands all round a box", _books(inset=0.0)),
    ("labels on a box", _labels()),
    ("one book", _books(((0.15, 0.22, 0.06),))),
])
def test_one_thing_stays_one(name, things):
    assert _find(things, 0.06 if name == "one book" else 0.083) == []


def test_it_is_the_poke_that_keeps_a_banded_box_whole(monkeypatch):
    lines = []
    monkeypatch.setattr(piles, "POKE_MIN", 0.0)
    assert len(_find(_books(inset=0.0), log=lines.append)) == 3 and any("bars of pages" in x for x in lines)
