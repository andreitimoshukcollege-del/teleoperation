"""The edge filter the camera pair is matched with in the wide mode (prim.in_line): a small thing's top seen from low down stays, the
flying pixels round it go; the narrow mode's, and the measured surface's in both, is what it was."""
import cv2
import numpy as np
import torch

from teleop_recon import depth as D
from teleop_recon.prim import NARROW_FX, in_line


def _picture(f, n=80, lean=55.0, wide_m=0.05, high_m=0.04):
    """(depth, on the top, flying): a camera f px that looks lean degrees off a table's normal from 0.9 m, and a square top of
    wide_m floating high_m above it, with one flying pixel between the two all round."""
    y, x = np.indices((n, n)) - (n - 1) / 2
    a = np.radians(lean)
    ray = np.stack([x / f, y / f, np.ones((n, n))], -1)
    normal = np.array([0, np.sin(a), np.cos(a)])
    table = 0.9 * np.cos(a) / (ray @ normal)
    top = (0.9 * np.cos(a) - high_m) / (ray @ normal)
    P = ray * top[..., None] - [0, 0, top[n // 2, n // 2]]
    on = (np.abs(P[..., 0]) < wide_m / 2) & (np.abs(P @ [0, np.cos(a), -np.sin(a)]) < wide_m / 2)
    fly = (cv2.dilate(on.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0) & ~on
    d = np.where(on, top, np.where(fly, (top + table) / 2, table))
    return (d + np.random.default_rng(0).normal(0, 0.0005, d.shape)).astype(np.float32), on, fly


def _edge(d, f):
    return D.edge_drop(torch.as_tensor(d)[None], fx=f)[0].numpy()


def test_wide_mode_keeps_a_small_top_and_drops_what_flies():
    d, on, fly = _picture(200.0)       # leans 55 degrees; the picture's far rows 11 more: up to in_line's 65
    keep = _edge(d, 200.0) > 0
    assert on.sum() > 40
    assert keep[on].mean() > 0.95 and keep[fly].mean() < 0.35 and keep[~on & ~fly][100:-100].mean() > 0.97
    flat, on, _ = _picture(200.0, high_m=0.0)       # a surface that leans so has no edge at all
    assert (_edge(flat, 200.0)[2:-2, 2:-2] > 0).mean() > 0.99


def test_narrow_mode_is_untouched():
    d, _, _ = _picture(NARROW_FX, n=160)
    d[40:44, 50:60] = 0
    box = np.ones((3, 3), np.uint8)
    low = cv2.erode(np.where(d > 0, d, 1e3).astype(np.float32), box)
    spread = cv2.dilate(d, box) - np.where(low > 100, d, low)
    assert (_edge(d, NARROW_FX) == np.where(spread > np.maximum(0.02 * d, 0.02), 0, d)).all()


def test_a_hole_and_the_pictures_edge_are_no_edge():
    d = np.full((1, 20, 20), 0.8, np.float32)
    d[:, :, 9] = 0
    keep = in_line(torch.as_tensor(d), 200.0)[0].numpy()
    assert not keep[:, 9].any() and keep[:, :9].all() and keep[:, 10:].all()
    d[:] = 0
    d[0, 5, 5] = 0.8                               # a pixel alone lies on no surface
    assert not in_line(torch.as_tensor(d), 200.0).any()


def test_only_the_camera_pair_asks_for_it():
    d, _, _ = _picture(200.0)
    rect = lambda raw: torch.as_tensor(raw)[None]
    rect.K, rect.w, rect.h = np.array([[200.0, 0, 39.5], [0, 200.0, 39.5], [0, 0, 1]]), 80, 80
    measured, matched = (D.process(d, rect, **k)[0][0].numpy() for k in ({}, {"fx": 200.0}))
    assert (measured == _edge(d, NARROW_FX)).all()          # the surface things are measured on: as in the narrow mode
    assert (matched == _edge(d, 200.0)).all() and (matched != measured).any()
