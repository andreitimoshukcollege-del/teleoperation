"""creases.fit and its place in heldout.true_size: a drawn box in the pictures of two cameras, its faces of three
brightnesses, and outlines two pixels too wide (one on each side)."""
import cv2
import numpy as np

from teleop_recon import creases, heldout
from teleop_recon.geom import look_at
from teleop_recon.prim import Hyps, PinView, t32

W, H = 640, 480
K = np.array([[600.0, 0, 319.5], [0, 600.0, 239.5], [0, 0, 1]])
SIZE = np.array([40.0, 34.0, 30.0])                # mm
EYES = ((0.42, -0.30, 0.40), (0.38, 0.36, 0.42))
YAW = 0.3
# a face's brightness by its axis and side: the top the brightest
FACES = {(0, 1): 0.30, (0, -1): 0.24, (1, 1): 0.13, (1, -1): 0.09, (2, 1): 0.60}


def _pictures(faces=FACES, line=None, wide=1, size=SIZE, eyes=EYES, turn=0.0):
    """[(view, mask, ignore)], {name: picture} of a sharp box at the origin, standing on z = 0; the right camera stands
    turn rad further round it than its view says."""
    a, b, h = size / 2000
    c, s = np.cos(YAW), np.sin(YAW)
    sil, pics, S = [], {}, 4
    for name, eye, by in (("left", eyes[0], 0.0), ("right", eyes[1], turn)):
        said = PinView(name, name, K, look_at(np.array(eye), (0.0, 0.0, 0.02)), W, H)
        eye = (np.cos(by) * eye[0] - np.sin(by) * eye[1], np.sin(by) * eye[0] + np.cos(by) * eye[1], eye[2])
        v = PinView(name, name, K, look_at(np.array(eye), (0.0, 0.0, 0.02)), W, H)
        at = lambda X: (v.project(np.asarray(X) @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]))[0] * S + (S - 1) / 2).round().astype(np.int32)
        eye_b = np.array([c * eye[0] + s * eye[1], -s * eye[0] + c * eye[1], eye[2] - h])
        img, m = np.full((H * S, W * S), 0.20, np.float32), np.zeros((H * S, W * S), np.uint8)
        half = np.array([a, b, h])
        for (ax, side), light in faces.items():
            if eye_b[ax] * side <= half[ax]:
                continue
            o = [i for i in range(3) if i != ax]
            X = np.zeros((4, 3))
            X[:, ax], X[:, o] = side * half[ax], np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * half[o]
            cv2.fillPoly(img, [at(X + [0, 0, h])], light)
            cv2.fillPoly(m, [at(X + [0, 0, h])], 1)
            if line and ax == 2:                   # a printed line on the top, beside each of its edges
                for i in range(4):
                    P = X[[i, (i + 1) % 4]].copy()
                    P[:, :2] -= np.sign(P.sum(0))[:2] * line * (np.abs(P.sum(0))[:2] > half[:2])
                    cv2.line(img, *[tuple(int(t) for t in p) for p in at(P + [0, 0, h])], 0.05, 5)
        img = cv2.GaussianBlur(cv2.resize(img, (W, H), interpolation=cv2.INTER_AREA), (0, 0), 0.7)
        pics[name] = np.repeat((255 * img ** (1 / 2.2) + 0.5).astype(np.uint8)[..., None], 3, 2)
        m = cv2.resize(m.astype(np.float32), (W, H), interpolation=cv2.INTER_AREA) > 0.5
        m = cv2.dilate(m.astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * wide + 1,) * 2)) > 0
        sil.append((said, m, np.zeros_like(m)))
    return sil, pics


def _start(kinds=("rbox",)):
    """A fit's result of a box 6 mm too long, once per kind, the last kind the best."""
    raw = np.array([[0, 0, YAW, *np.log((SIZE + [6, 2, 0]) / [2000, 2000, 1000]), -3, -3]] * len(kinds), np.float32)
    hyp = Hyps(kinds, t32(raw))
    return dict(best=len(kinds) - 1, Tbp=np.eye(4), dims=[tuple(float(x) for x in d) for d in zip(*hyp.dims())], shape=[{}] * len(kinds),
                raw=raw.copy(), base_dz_mm=0, loss=[0.1171 - 0.0005 * k for k in range(len(kinds))]), hyp


def _size(sil, pics, lean=0.0):
    """true_size() from a box 6 mm too long, leaned by lean deg as tilt_box does -> (res["size"], the size's error in mm)."""
    res, hyp = _start()
    if lean:
        res.update(upright=res["Tbp"], Tbp=res["Tbp"].copy(), tilt_deg=[lean, 0.0])
        res["Tbp"][:3, :3] = heldout.tilt_matrix(YAW, np.radians(lean), 0.0)
    heldout.true_size(res, hyp, sil, pics=pics)
    a, b, h = res["dims"][0]
    return res["size"], np.array([2 * a, 2 * b, h]) * 1000 - SIZE


def test_a_small_box_with_too_wide_a_mask_gets_its_size_from_its_creases():
    sil, pics = _pictures()
    size, err = _size(sil, None)
    assert size["taken"] and np.abs(err).max() > 2.5, (size, err)              # the outlines alone: too large
    size, err = _size(sil, pics)
    assert size["edges"]["taken"] and np.abs(err).max() < 2, (size, err)


def test_a_rounded_body_with_a_boxs_edges_in_the_pictures_is_that_box(monkeypatch):
    monkeypatch.setattr(heldout, "SIZE_TYPE_GAIN", -1.0)                          # the outlines alone make it no box here
    for faces, kind in ((FACES, "rbox"), ({k: 0.5 for k in FACES}, "sq")):       # one without edges stays what it is
        (sil, pics), (res, hyp) = _pictures(faces=faces), _start(("rbox", "sq"))
        before = hyp.raw.clone()
        heldout.true_size(res, hyp, sil, pics=pics)
        a, b, h = res["dims"][res["best"]]
        err = np.array([2 * a, 2 * b, h]) * 1000 - SIZE
        assert hyp.kinds[res["best"]] == kind and ("size" in res) == (kind == "rbox"), res
        assert np.abs(err).max() < 2 if kind == "rbox" else bool((hyp.raw == before).all()), err


def test_a_printed_line_beside_a_crease_is_not_followed():
    size, err = _size(*_pictures(line=0.006))      # followed, no size holds and none is taken
    assert size["edges"]["taken"] and np.abs(err).max() < 2.4, (size, err)


def test_a_picture_without_creases_changes_nothing():
    sil, pics = _pictures(faces={k: 0.5 for k in FACES})
    (size, err), (_, alone) = _size(sil, pics), _size(sil, None)
    assert size["taken"] and not size["edges"]["taken"] and np.allclose(err, alone, atol=1e-6), (size, err, alone)


def _apart(px=2):
    """_pictures() px too low in the left camera and too high in the right, as cameras calibrated a little off have them:
    the outlines are moved by more than the new size brings them closer, and it is not taken."""
    sil, pics = _pictures()
    by = dict(left=px, right=-px)
    return [(v, np.roll(m, by[v.name], 0), g) for v, m, g in sil], {k: np.roll(p, by[k], 0) for k, p in pics.items()}


def test_the_creases_are_read_where_the_outlines_size_is_not_taken():
    sil, pics = _apart()
    assert not _size(sil, None)[0]["taken"]
    size, err = _size(sil, pics)
    assert size["taken"] and size["edges"]["taken"] and np.abs(err).max() < 2, (size, err)


def test_an_error_in_reading_the_edges_leaves_the_outlines_size(monkeypatch, capsys):
    sil, pics = _pictures()
    alone = _size(sil, None)[1]
    monkeypatch.setattr(creases, "fit", lambda *a: np.linalg.inv(np.zeros((2, 2))))
    size, err = _size(sil, pics)
    assert size["taken"] and "edges" not in size and np.allclose(err, alone, atol=1e-6), (size, err, alone)
    assert capsys.readouterr().out.count("Singular matrix") == 1


def test_a_leaned_box_the_outlines_did_not_stand_up_keeps_its_size():
    size, err = _size(*_apart(), lean=4.0)         # its creases, read upright, would be taken
    assert not size["taken"] and "edges" not in size and np.allclose(err, [6, 2, 0], atol=1e-3), (size, err)


def test_a_size_that_nothing_measures_is_not_called_exact():
    sil, pics = _pictures()
    raw = np.array([0, 0, YAW, *np.log(SIZE / [2000, 2000, 1000]), -3, -3])
    e = creases.fit("rbox", raw, np.eye(4), [(v, m, np.ones_like(m)) for v, m, _ in sil], list(pics.values()))
    assert not e["lines"] and e["sd"].min() > 0.1, e["sd"]      # all hidden: no edge and no outline read
    assert creases.fit("rbox", raw, np.eye(4), sil, list(pics.values()))["sd"].max() < creases.MAX_SD_M


def test_a_camera_turned_about_the_box_is_found_and_leaves_the_size_right():
    size = np.array([136.0, 28.0, 76.0])
    raw = np.array([0, 0, YAW, *np.log(size / [2000, 2000, 1000]), -3, -3])
    eyes = ((-0.39, -0.17, 0.50), (0.54, -0.18, 0.32))         # the left looks along the box, the right slantwise
    for deg in (-2, 2):
        sil, pics = _pictures(size=size, eyes=eyes, turn=np.radians(deg))
        e = creases.fit("rbox", raw, np.eye(4), sil, list(pics.values()))
        err, turn = np.exp(e["raw"][3:6]) * [2000, 2000, 1000] - size, np.degrees(e["turn"][1] - e["turn"][0])
        assert e["ok"] and np.abs(err).max() < 2, (deg, err)
        assert np.abs(turn - [0, 0, -deg]).max() < 1, (deg, turn)  # the box seems turned the other way


def test_the_edges_size_is_taken_only_within_every_guard(monkeypatch):
    """What creases.fit says is given here; the outlines alone take theirs, so "not taken" leaves exactly that size."""
    sil, pics = _pictures()
    alone, calls = _size(sil, None)[1], []

    def said(err, ok=True):
        def fit(kind, raw, Tbp, fx, pictures):
            calls.append(raw)
            raw = np.array([0, 0, YAW, *np.log((SIZE + err) / [2000, 2000, 1000]), -6, -6])
            return dict(raw=raw, z=0.0, off=np.zeros((2, 2)), turn=np.zeros((2, 3)), sd=np.full(3, 1e-3), miss=0.2, creases=(6, 6), ok=ok)
        monkeypatch.setattr(creases, "fit", fit)
        return _size(sil, pics)
    size, err = said([0.5, 0, 0])
    assert size["edges"]["taken"] and np.allclose(err, [0.5, 0, 0], atol=0.01), (size, err)
    assert np.allclose(np.exp(calls[0][3:6]) * [2000, 2000, 1000] - SIZE, alone, atol=0.01)    # it starts from the outlines' size
    for wrong, ok in (([0.5, 0, 0], False), ([-7.0, -7, -7], True)):       # too little read; the outline no longer fits
        size, err = said(wrong, ok)
        assert not size["edges"]["taken"] and np.allclose(err, alone, atol=0.01), (wrong, ok, size, err)
    monkeypatch.setattr(heldout, "SIZE_GAIN", 9.0)                         # the outlines' size not taken: the edges' still counts
    assert said([0.5, 0, 0])[0]["taken"] and not _size(sil, None)[0]["taken"]
    monkeypatch.setattr(heldout, "SIZE_CHANGE_M", 0.004)                   # the fit's box is 6 mm longer than this one
    size, err = said([0, 0, 0])
    assert not size["edges"]["taken"], (size, err)
    calls.clear()
    assert "edges" not in _size(sil, {"left": pics["left"]})[0] and not calls      # a camera without a picture


def test_what_stands_before_a_crease_and_a_shadow_at_the_foot_are_not_read():
    sil, pics = _pictures()
    raw = np.array([0, 0, YAW, *np.log(SIZE / [2000, 2000, 1000]), -6, -6])
    box = creases.Box("rbox", raw, 0.0, np.eye(4), np.zeros(3))
    whole = creases.fit("rbox", raw, np.eye(4), sil, list(pics.values()))
    v, m, ign = sil[0]
    E, img = box.edges(v), pics["left"].copy()
    foot = [e for e in E if e[0] != 2 and e[2] < 0]
    for e in foot:                                 # a shadow's edge 2 px outside the foot
        p = box.line(v, e, E[e])
        n = creases.normal(p)[0]
        n = n * np.sign((p.mean(0) - np.argwhere(m).mean(0)[::-1]) @ n)
        cv2.line(img, *[tuple(int(t) for t in np.round(q + 4 * n)) for q in p], (5, 5, 5), 4)
    e = creases.fit("rbox", raw, np.eye(4), sil, [img, pics["right"]])
    assert foot and e["ok"] and not [l for l in e["lines"] if l[1] in foot], e
    key = next(k for k, crease in E.items() if crease and k[0] != 2)
    p = box.line(v, key, True).round().astype(int)
    thing = cv2.line(np.zeros((H, W), np.uint8), tuple(map(int, p[0])), tuple(map(int, p[1])), 1, 13) > 0      # over it, end to end
    e = creases.fit("rbox", raw, np.eye(4), [(v, m & ~thing, ign | thing), sil[1]], list(pics.values()))
    assert not [l for l in e["lines"] if l[:2] == (0, key)] and e["creases"][1] < whole["creases"][1], e["creases"]


def test_a_size_its_edges_hold_loosely_or_lines_that_miss_are_said(monkeypatch):
    sil, pics = _pictures()
    raw = np.array([0, 0, YAW, *np.log(SIZE / [2000, 2000, 1000]), -6, -6])
    e = creases.fit("rbox", raw, np.eye(4), sil, list(pics.values()))
    assert e["ok"] and e["sd"].max() < creases.MAX_SD_M and e["miss"] < creases.MAX_MISS_PX, e
    for limit, was in (("MAX_SD_M", e["sd"].max()), ("MAX_MISS_PX", e["miss"])):
        with monkeypatch.context() as mp:
            mp.setattr(creases, limit, 0.9 * was)
            assert not creases.fit("rbox", raw, np.eye(4), sil, list(pics.values()))["ok"], limit


def test_a_camera_is_not_worked_out_again_for_another_cameras_move(monkeypatch):
    """Most of the time of a fit is each camera's outline of the box: the same one twice only where a round starts anew."""
    sil, pics = _pictures()
    hulls, hull = [], creases.Box.hull
    monkeypatch.setattr(creases.Box, "hull", lambda b, v: hulls.append((v.name, b.M.tobytes(), b.h.tobytes(), b.R, b.r)) or hull(b, v))
    raw = np.array([0, 0, YAW, *np.log((SIZE + [6, 2, 0]) / [2000, 2000, 1000]), -3, -3])
    assert creases.fit("rbox", raw, np.eye(4), sil, [pics["left"], pics["right"]])["ok"]
    # a camera's own two shifts leave its box as it is: 2 of the 14 steps that are its own
    assert len(hulls) < 1.3 * len(set(hulls)), (len(hulls), len(set(hulls)))


ARM_EYES = ((0.25, 0.10, 0.33), (-0.20, 0.22, 0.30), (0.02, -0.28, 0.32))
ARM_OFF = ((7, -5), (-6, 4), (5, 8))               # px: how far the arm's place moves each of its outlines


def _arm(n=3):
    """_pictures() of the left camera and of n of the arm's, each displaced by ARM_OFF, which says it may be 6 px off."""
    (sil, pics), out = _pictures(), []
    out.append(sil[0])
    pics = dict(left=pics["left"])
    for k, eye in enumerate(ARM_EYES[:n]):
        (s, *_), p = _pictures(eyes=(eye, eye))
        v = PinView(f"wrist {k}", "wrist", K, s[0].T, W, H)
        v.off_px, v.unseen = 6.0, s[2]
        pics[v.name] = np.roll(p["left"], ARM_OFF[k][::-1], (0, 1))
        v.fine = np.roll(s[1], ARM_OFF[k][::-1], (0, 1))
        out.append((v, v.fine, s[2]))
    return out, pics


def test_displaced_arm_pictures_are_the_second_witness_of_a_size():
    sil, pics = _arm()
    size, err = _size(sil, pics)
    assert size["taken"] and np.abs(err).max() < 2, (size, err)
    for v, *_ in sil[1:]:
        v.fine = None                              # SAM's first outlines there are too rough to say anything
    assert "size" not in _size_of(sil, pics)


def test_one_wrong_outline_of_the_arm_is_left_out_of_the_size():
    sil, pics = _arm()
    v = sil[3][0]
    v.fine = cv2.dilate(v.fine.astype(np.uint8), np.ones((1, 17), np.uint8)) > 0       # a neighbour's strip taken for it
    size, err = _size(sil, pics)
    assert size["taken"] and len(size["iou_gain"]) == 3 and np.abs(err).max() < 2, (size, err)


def _size_of(sil, pics):
    res, hyp = _start()
    return heldout.true_size(res, hyp, sil, pics=pics)


def test_one_arm_picture_alone_changes_no_size():
    res = _size_of(*_arm(1))
    assert "size" not in res and np.allclose(2000 * res["dims"][0][0], SIZE[0] + 6, atol=1e-3)


def test_a_line_longer_than_a_picture_can_be_is_not_read():
    I = np.full((48, 64, 3), 0.2, np.float32)
    assert creases.read(I, np.ones((48, 64), np.uint8), np.array([[-20000.0, 20], [20000, 21]]), 4.0) is None
