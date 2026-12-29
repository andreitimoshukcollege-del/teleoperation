"""levels.fit: three things flush on each other, seen by two fixed cameras; their joints and sides known wrongly."""
from types import SimpleNamespace

import numpy as np
import pytest
import torch

from teleop_recon import levels, stack
from teleop_recon.geom import look_at

K, W, H = np.array([[900.0, 0, 319.5], [0, 900.0, 239.5], [0, 0, 1]]), 640, 480
PLANE = (np.array([0.0, 0, 1]), 0.0)
VIEWS = [dict(K=K, T=look_at(np.array(e), (0.0, 0.0, 0.05)), w=W, h=H, img=np.zeros((H, W, 3), np.uint8), valid=np.ones((H, W), bool),
              scene_depth=np.zeros((H, W))) for e in ((0.72, -0.52, 0.60), (0.58, 0.64, 0.62))]
TRUE = [stack.Slab((x, y, yaw, w / 2, l / 2), t, b) for x, y, yaw, w, l, t, b in (      # highest first; the middle one stands in
    (0.001, 0.0, 0.32, 0.106, 0.163, 0.106, 0.070), (0.0, 0.002, 0.30, 0.098, 0.154, 0.070, 0.038), (0.0, 0.0, 0.29, 0.112, 0.160, 0.038, 0.0))]
quiet = lambda *a: None


def start(off):
    z = [0.105, 0.070 + off, 0.038 + off, 0.0]
    return [stack.Slab((0.003, -0.003, 0.32, 0.049, 0.076), a, b) for a, b in zip(z, z[1:])]


def measures(v, answers):
    """divide.eyes' of picture v, a depth point every fourth pixel, with SAM's answers: masks of the whole picture."""
    px = np.stack(np.meshgrid(np.arange(0, W, 4), np.arange(0, H, 4)), -1).reshape(-1, 2)
    h = np.zeros(len(px))
    p = stack.Picture(v, TRUE, PLANE)
    X, c = np.linalg.inv(v["T"]), px - 0.0
    ray = np.c_[(c - K[:2, 2]) / K[0, 0], np.ones(len(px))] @ X[:3, :3].T
    for s in TRUE[::-1]:                    # where the ray enters each box
        ax = np.r_[np.c_[s.axes(), [0, 0]], [[0, 0, 1]]]
        o, r, half = ax @ (X[:3, 3] - [*s.p[:2], (s.top + s.base) / 2]), ray @ ax.T, np.r_[s.p[3:], (s.top - s.base) / 2]
        t0, t1 = (-np.sign(r) * half - o) / r, (np.sign(r) * half - o) / r
        hit = t0.max(1) < t1.min(1)
        h[hit] = X[2, 3] + (t0.max(1) * ray[:, 2])[hit]
    found = [(m[px[:, 1], px[:, 0]], torch.as_tensor(np.where(m, 9.0, -9.0)), 0.9) for m in answers]
    return dict(h=h, on=h > 0.004, area=np.full(len(px), 1e-6), found=found, box=(0, 0, W, H)), p


def seen(slabs, cut=lambda ms: ms, only=None):
    """[(picture, outlines)]: SAM is sure of every level (or none where only the other picture is asked)."""
    out = []
    for i, v in enumerate(VIEWS):
        p, ms = stack.Picture(v, TRUE, PLANE), []
        for m in p.shows(TRUE):
            ms.append(np.zeros((H, W), bool))
            ms[-1][p.cut] = m
        whole = np.any(ms, 0)
        e, _ = measures(v, cut(ms) if only in (None, i) else [])
        p = stack.Picture(v, slabs, PLANE)
        out.append((p, levels.outlines(slabs, p, e, whole[p.cut])))
    return out


def errors(slabs):
    """Per level height, width, length, middle (mm)."""
    return np.array([[s.top - s.base - t.top + t.base, *2 * (s.p[3:] - t.p[3:]), np.linalg.norm(s.p[:2] - t.p[:2])] for s, t in zip(slabs, TRUE)]) * 1000


@pytest.mark.parametrize("off", [0.0, 0.005, -0.005])
def test_layers_get_their_own_heights_and_sides_wherever_the_joints_were_taken(off):
    s = start(off)
    got = levels.fit(s, seen(s), quiet)
    assert np.abs(errors(got)).max() < 1.5 < np.abs(errors(s)).max()
    assert [a.base for a in got[:2]] == [b.top for b in got[1:]]


def test_a_books_boards_go_to_the_nearest_outline():
    """SAM's outline of a book is its pages': 4 px of board above and below belong to it all the same."""
    from scipy.ndimage import binary_erosion
    s = start(0.003)
    got = levels.fit(s, seen(s, lambda ms: [ms[0], *(binary_erosion(m, iterations=4) for m in ms[1:])]), quiet)
    assert np.abs(errors(got)).max() < 3


def test_what_no_outline_shows_moves_nothing():
    s = start(0.003)
    assert levels.fit(s, seen(s, only=9), quiet) is None                    # a whole outline alone says nothing of joints
    union = lambda ms: [ms[0] | ms[1] | ms[2]]
    assert levels.fit(s, seen(s, union), quiet) is None                     # nor does SAM's own over all
    lower = lambda ms: [ms[0], ms[1] | ms[2]]
    assert levels.fit(s, seen(s, lower), quiet) is None                     # the joint inside it could lie anywhere


def test_outlines_the_levels_cannot_show_are_not_believed():
    """The lab's books: what SAM gives for the middle one is a piece of it."""
    s, log = start(0.003), []
    o = seen(s)
    for _, ms in o:
        m = ms[1][1]
        m[:, int(np.median(np.nonzero(m)[1])):] = False
    assert levels.fit(s, o, log.append) is None and "left" in log[0]        # it was tried
