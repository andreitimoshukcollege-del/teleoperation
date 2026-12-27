"""boards.fit: two drawn hardcover books lying across each other, their levels a few millimetres wrong as masks leave them."""
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from teleop_recon import boards, creases, stack
from teleop_recon.geom import look_at

K = np.array([[950.0, 0, 319.5], [0, 950.0, 239.5], [0, 0, 1]])
EYES = ((0.75, -0.50, 0.62), (0.60, 0.62, 0.66))
BOOKS = ((0.150, 0.220, 0.026, 0.05, 0.026), (0.156, 0.228, 0.026, -0.30, 0.0))        # W, L, t, yaw, base: the upper first
OFF = ((-0.004, -0.004, 0.002), (-0.003, -0.003, -0.002))      # the levels' error: W, L, t
CLOTH, PAPER, TABLE = 0.04, 0.75, 0.20


def _scene(paper=PAPER, letters=False, board=.003, inset=.003):
    """(slabs, pictures) of BOOKS: boards (m), pages inset (m) inside them on three sides; the far side -a an arched spine."""
    pics = []
    for eye in EYES:
        S, T, eye = 4, look_at(np.array(eye), (0.0, 0.0, 0.02)), np.array(eye)
        img = np.full((480 * S, 640 * S), TABLE, np.float32)

        def face(X, light):
            Y = X @ T[:3, :3].T + T[:3, 3]
            p = Y[:, :2] / Y[:, 2:] * [K[0, 0], K[1, 1]] + K[:2, 2]
            p = cv2.convexHull(((p * S + (S - 1) / 2) * 16).round().astype(np.int32))
            cv2.fillConvexPoly(img, p, light, cv2.LINE_AA, 4)

        for W, L, t, yaw, base in BOOKS[::-1]:
            M = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])
            a, b, h, arch = W / 2, L / 2, t / 2, boards.ARCH * t
            w = np.linspace(-np.pi / 2, np.pi / 2, 9)
            X = np.array([[-a + arch * (1 - np.cos(q)), y, base + h + h * np.sin(q)] for q in w for y in (-b, b)]) @ M.T
            face(X, CLOTH)
            for lo, hi, light in (((-a + arch, -b, 0), (a, b, board), CLOTH),
                                  ((-a + arch, -b + inset, board), (a - inset, b - inset, t - board), paper),
                                  ((-a + arch, -b, t - board), (a, b, t), CLOTH * 1.5)):
                box = np.array([lo, hi]) + [0, 0, base]
                e = eye @ M
                for ax in (0, 1, 2):
                    for s in (0, 1):
                        if (e[ax] - box[s, ax]) * (2 * s - 1) <= 0:
                            continue
                        o = [i for i in range(3) if i != ax]
                        X = np.zeros((4, 3))
                        X[:, ax] = box[s, ax]
                        X[:, o] = np.stack([box[[0, 1, 1, 0], o[0]], box[[0, 0, 1, 1], o[1]]], 1)
                        face(X @ M.T, light)
                        if letters and light == paper:      # a dark cover with a row of bright letters where pages would be
                            for u in np.linspace(0.1, 0.86, 12):
                                q = X[0] + (X[1] - X[0]) * np.array([[u], [u + 0.04]])
                                face(np.concatenate([q, q[::-1] + X[3] - X[0]]) @ M.T, PAPER)
        img = cv2.GaussianBlur(cv2.resize(img, (640, 480), interpolation=cv2.INTER_AREA), (0, 0), 0.7)
        pics.append(SimpleNamespace(K=K, T=T, plane=(np.array([0.0, 0, 1]), 0.0), good=np.ones(img.shape, bool),
                                    img=np.repeat((255 * img ** (1 / 2.2) + 0.5).astype(np.uint8)[..., None], 3, 2)))
    slabs = [stack.Slab(np.array([0, 0, yaw, (W + o[0]) / 2, (L + o[1]) / 2]), base + t + o[2], base)
             for (W, L, t, yaw, base), o in zip(BOOKS, OFF)]
    return slabs, pics


def _errors(slabs):
    return 1000 * np.array([[2 * s.p[3] - W, 2 * s.p[4] - L, s.top - s.base - t] for s, (W, L, t, *_) in zip(slabs, BOOKS)])


def test_two_books_get_their_size_from_their_lines():
    slabs, pics = _scene()
    f = boards.fit(slabs, pics, log=lambda *a: None)
    assert not f["why"] and len(f["band"]) >= 3
    e, known = np.abs(_errors(f["slabs"])), np.isfinite(f["sd"])
    assert e[known].max() < 1.5 and known[0].all() and known[:, 2].all(), (e, f["sd"])
    assert np.allclose(e[~known], np.abs(_errors(slabs))[~known])       # too few lines: as the masks have it


@pytest.mark.parametrize("scene", [dict(paper=CLOTH), dict(paper=CLOTH, letters=True)])
def test_boxes_without_pages_stay_as_they_were(scene):
    slabs, pics = _scene(**scene)
    f = boards.fit(slabs, pics, log=lambda *a: None)
    assert f["why"] and f["slabs"] is slabs


@pytest.mark.parametrize("scene", [dict(board=.006), dict(board=.007, inset=0.0), dict(inset=0.0), dict(inset=.008)])
def test_boxes_with_a_light_band_are_not_pulled_towards_a_hardcover(scene):
    slabs, pics = _scene(**scene)
    f = boards.fit(slabs, pics, log=lambda *a: None)
    assert "no hardcovers" in f["why"] and f["slabs"] is slabs


def test_a_thickness_far_from_the_depths_is_refused(monkeypatch):
    slabs, pics = _scene()
    monkeypatch.setattr(boards, "MAX_THICK_M", 0.001)       # the fit takes 2 mm off the upper book
    assert "a size far" in boards.fit(slabs, pics, log=lambda *a: None)["why"]


def test_a_picture_that_does_not_fit_the_other_is_refused():
    slabs, pics = _scene()
    pics[1].T = pics[1].T.copy()
    pics[1].T[:3, 3] += [0.012, 0, 0]               # a camera 12 mm from where it is said to be
    f = boards.fit(slabs, pics, log=lambda *a: None)
    assert f["why"] and f["slabs"] is slabs


def _bar(width):
    """A bright field above, a dark one below the line y = 40; width: its bright part's height (px)."""
    I = np.full((80, 120, 3), 0.05, np.float32)
    I[40 - width:40] = 0.5
    return I


def test_a_row_of_letters_is_no_outline():
    line, mid = np.array([[10.0, 39.5], [110.0, 39.5]]), np.array([60.0, 10.0])
    assert boards.printed(_bar(4), line, mid, 8) and not boards.printed(_bar(30), line, mid, 8)


def test_a_line_is_read_with_the_sign_asked_for():
    I = np.full((80, 120, 3), 0.05, np.float32)
    I[38:43] = 0.5                                  # brighter at 37.5, darker at 42.5
    ok, p = np.ones(I.shape[:2], np.uint8), np.array([[10.0, 41.5], [110.0, 41.5]])
    n = creases.normal(p)[0][1]                     # +1: down the picture
    up, down = creases.read(I, ok, p, 5.0, n)[0], creases.read(I, ok, p, 5.0, -n)[0]
    assert np.allclose(n * up, -4.0, atol=0.3) and np.allclose(n * down, 1.0, atol=0.3)
