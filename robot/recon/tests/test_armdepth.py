"""The arm camera's depth lined up and joined (armplace.py, armdepth.py) on a made-up table with boxes: two fixed cameras
with exact poses, and a depth camera on a two-joint arm whose readings, lens and place are off by known amounts."""
import numpy as np
import pytest
import torch

import synth
from teleop_recon import armdepth as ad, armplace, depth as dp, raster
from teleop_recon.fusion import TSDF
from teleop_recon.geom import inv, look_at, rot
from teleop_recon.prim import PinView

ERR, LENS = np.radians([2.0, -3.0]), np.array([-0.005, 0.03])       # to be added to the readings; focal length, distortion
DRIFT = 0.005
KD, WD, HD = np.array([[220.0, 0, 159.5], [0, 220.0, 119.5], [0, 0, 1]]), 320, 240
KA, WA, HA = np.array([[300.0, 0, 159.5], [0, 300.0, 119.5], [0, 0, 1]]), 320, 240
BOX = ((-0.10, 0.70), (-0.50, 0.50))
BOXES = [((0.40, 0.03), (0.12, 0.09, 0.06), 0.3), ((0.38, 0.19), (0.06, 0.08, 0.05), -0.2), ((0.36, -0.26), (0.08, 0.06, 0.07), 0.1)]
TIP_CAM = inv(look_at((0.22, 0.0, 0.14), (0.42, 0.0, synth.TABLE_Z)))       # tip <- camera, the arm at zero
FIXED = ((1.0, 0.75, 0.45), (1.0, -0.75, 0.45))
BEHIND = (-0.3, 0.0, 0.45)                  # a third one that sees the sides the arm sees


def scene(boxes=BOXES):
    n, Vs, Fs = 0, [], []
    for V, F in [synth.plane()] + [synth.box((x, y, synth.TABLE_Z), s, yaw=a) for (x, y), s, a in boxes]:
        Vs.append(V), Fs.append(F + n)
        n += len(V)
    return np.vstack(Vs), np.vstack(Fs)


def seen(sc, T, K, w, h):
    return raster.render(*sc, np.asarray(T, np.float32), K, w, h)[0]


def place(q):
    out = np.zeros((len(q), 4, 4))
    for T, x in zip(out, q):
        T[3, 3], T[:3, :3] = 1, rot((0, 0, 1), x[0]) @ rot((0, 1, 0), x[1])
    return out @ TIP_CAM


class Fixed:
    def __init__(self, sc, eyes=FIXED):
        rng = np.random.default_rng(1)
        self.tsdf, self.views = TSDF((-0.1, -0.45, -0.22), (0.7, 0.45, -0.05), 0.005), []
        for i, eye in enumerate(eyes):
            T = look_at(eye, (0.40, 0.0, synth.TABLE_Z))
            d = seen(sc, T, KD, WD, HD)
            d = torch.where(d > 0, d + torch.as_tensor(rng.normal(0, 0.0005, d.shape), dtype=torch.float32), d)
            for _ in range(4):
                self.tsdf.integrate(d[0], dp.weights(d, KD)[0], KD, T)
            self.views.append((PinView(str(i), str(i), KD, T, WD, HD), d[0].numpy()))
        V, _, N = self.tsdf.mesh(3.0)
        self.ref = ad.Reference(V, N, self.views, 0.005, BOX)


def sweep(ref, sc, err=ERR, lens=LENS, drift=DRIFT, n=80):
    """The arm's recording: (Frames, depth, true poses)."""
    s = np.linspace(0, 1, n)
    q = np.zeros((n, 6))
    q[:, 0], q[:, 1] = 0.55 * np.sin(2 * np.pi * s), 0.05 * np.sin(6 * np.pi * s)
    true = place(q + np.r_[err, 0, 0, 0, 0])
    true[:, :2, 3] += drift * np.stack([np.sin(3 * np.pi * s), np.cos(2 * np.pi * s)], 1)
    big = np.array([[KA[0, 0], 0, KA[0, 2] + 16], [0, KA[1, 1], KA[1, 2] + 16], [0, 0, 1]])       # wider: the lens looks past the edge
    v, u = np.mgrid[:HA, :WA]
    x, y = (u - KA[0, 2]) / KA[0, 0], (v - KA[1, 2]) / KA[1, 1]
    k = 1 + lens[0] + lens[1] * (x ** 2 + y ** 2)
    ui, vi = np.round(x * k * KA[0, 0] + big[0, 2]).astype(int), np.round(y * k * KA[1, 1] + big[1, 2]).astype(int)
    d = torch.cat([seen(sc, inv(T), big, WA + 32, HA + 32) for T in true])[:, vi, ui]
    d = torch.where(d > 0, d + torch.as_tensor(np.random.default_rng(2).normal(0, 0.0007, d.shape), dtype=torch.float32), d)
    return ref and ad.Frames(d, KA, q, s * 24.0, np.zeros(n, int), place, ref.n.numpy()), d, true


def apart(T, true):
    """(mm at 0.35 m in front of the camera, deg) between poses."""
    p = np.r_[0, 0, 0.35, 1]
    c = (np.trace(np.swapaxes(T[:, :3, :3], 1, 2) @ true[:, :3, :3], axis1=1, axis2=2) - 1) / 2
    return 1000 * np.linalg.norm((T - true) @ p, axis=1), np.degrees(np.arccos(np.clip(c, -1, 1)))


def lined(fr, ref):
    line = armplace.line_up((ref.n.cpu().numpy(), ref.d), depth=fr, more=lambda *a: ad.equations(fr, ref, *a))
    T = line["place"](fr.q, fr.t, fr.rec, place)
    return (line, T) + ad.judge(fr, ref, T, line)


@pytest.fixture(scope="module")
def table():
    return Fixed(scene())


@pytest.fixture(scope="module")
def off():
    ref = Fixed(scene(), FIXED + (BEHIND,)).ref
    fr, d, true = sweep(ref, scene(), n=50)
    return (fr, d, true) + lined(fr, ref)


def test_known_errors_are_found_again(off):
    """Handed the depth alone, without the camera's pictures, which are what tells x, y and turn (test_armplace.py): the places
    come back right, but few are known well enough to count as checked. Those few are right."""
    fr, _, true, line, T, good, checked, s = off
    raw, now = apart(place(fr.q), true), apart(T, true)
    print("raw", np.median(raw, 1), "now", np.median(now, 1), np.quantile(now, .9, 1), {k: v for k, v in line.items() if k not in ("place", "checked")}, s)
    assert np.median(raw[0]) > 12
    assert np.median(now[0]) < 2.0 and np.quantile(now[0], 0.9) < 4.0 and np.median(now[1]) < 0.4
    print("checked", checked.mean(), [x[checked].max() for x in now])
    assert "why" not in s and good.mean() > 0.8 and now[0][checked].max() < 2000 * armplace.SURE_M


def test_nothing_to_correct_changes_nothing(table):
    """... by more than two of the arm camera's pixels (2.3 mm): one is what its pictures are made up to."""
    fr, _, true = sweep(table.ref, scene(), np.zeros(2), np.zeros(2), 0.0, 30)
    line, T, good, checked, s = lined(fr, table.ref)
    print(np.quantile(apart(T, true), [.5, .9], axis=1), s)
    assert np.quantile(apart(T, true)[0], 0.9) < 1000 * 0.35 / KA[0, 0] * 2 and good.mean() > 0.9


def test_frames_after_a_box_was_moved_are_refused(table):
    """judge() alone, at the true poses: a solver may follow a moved box that is the only one in view, drift looks the same."""
    x, y = BOXES[2][0]
    fr, _, true = sweep(table.ref, scene(BOXES[:2] + [((x, y + 0.012),) + BOXES[2][1:]]), np.zeros(2), np.zeros(2), 0.0, 40)
    good = ad.judge(fr, table.ref, true, dict(lens=np.zeros(2), checked=np.ones(40, bool)))[0]
    X = fr.world(true, np.zeros(2))[0]
    on = fr.side & ((X[:, :2] - torch.tensor([x, y])).norm(dim=1) < 0.07)
    share = (torch.bincount(fr.f[on], minlength=40) / torch.bincount(fr.f[fr.side], minlength=40).clamp(min=1)).numpy()
    print("sees mostly the moved box:", (share > 0.7).sum(), "used", good[share > 0.7].mean(), "others", good[share < 0.1].mean())
    assert (share > 0.7).sum() > 5 and good[share > 0.7].mean() < 0.2 and good[share < 0.1].mean() > 0.9


def test_a_bare_table_is_nothing_to_check_with_not_wrong():
    bare = Fixed(scene([]))
    fr, _, _ = sweep(bare.ref, scene([]), np.radians([2.0, 0.0]), np.zeros(2), 0.0, 24)
    _, _, good, checked, s = lined(fr, bare.ref)
    print(s)
    assert good.mean() > 0.9 and s["disagree"] == 0 and not checked.any() and s["upright_mm"] is None and "nothing to check" in s["why"]


def surface(tsdf, lo, hi):
    V = tsdf.mesh(3.0)[0]
    return V[((V > lo) & (V < hi)).all(1)]


def test_the_arm_adds_what_the_fixed_cameras_miss_and_a_disagreement_is_told(table):
    f = Fixed(scene())
    fr, d, true = sweep(f.ref, scene(BOXES[:2] + [(BOXES[2][0], (0.08, 0.06, 0.078), 0.1)]), np.zeros(2), np.zeros(2), 0.0, 40)
    a = BOXES[0]                                            # its side towards the robot, which no fixed camera sees
    back = np.array(a[0]) - a[1][0] / 2 * np.array([np.cos(a[2]), np.sin(a[2])])
    lo, hi = np.r_[back - 0.03, synth.TABLE_Z + 0.015], np.r_[back + 0.03, synth.TABLE_Z + 0.05]
    before = surface(f.tsdf, lo, hi)
    s = ad.join(f.tsdf, *ad.fuse(f.tsdf, f.ref, d, KA, true, np.zeros(2)), f.views)
    after = surface(f.tsdf, lo, hi)
    away = np.abs((after[:, :2] - back) @ np.array([np.cos(a[2]), np.sin(a[2])]))
    print(len(before), len(after), s)
    assert len(after) > len(before) + 100, "the side only the arm saw is not in the surface"
    assert np.median(away) < 0.002 and s["new_cm2"] > 5
    assert len(s["places"]) >= 1 and np.linalg.norm(np.array(s["places"][0]["at"][:2]) - BOXES[2][0]) < 0.03
    assert -11 < s["places"][0]["mm"] < -5                  # 8 mm nearer: the fixed cameras' surface stays there
    top = lambda f: np.median(surface(f.tsdf, np.r_[np.array(BOXES[2][0]) - 0.015, synth.TABLE_Z + 0.05], np.r_[np.array(BOXES[2][0]) + 0.015, synth.TABLE_Z + 0.1])[:, 2]) - synth.TABLE_Z
    assert abs(top(f) - 0.07) < 0.002
    f = Fixed(scene())                                      # with its place known from its own pictures the arm is right, and the same is told
    told = ad.join(f.tsdf, *ad.fuse(f.tsdf, f.ref, d, KA, true, np.zeros(2)), f.views, lead=True)
    assert abs(top(f) - 0.078) < 0.002 and told["places"] == s["places"]


def test_faces_the_fixed_cameras_see_too_far_back_refuse_the_arm_only_if_its_pictures_do_not_say_where_it_was(table):
    """Every box 7 mm smaller to the arm, all round and at its true poses: half of that is more than WHOLE_UP. Pictures tied to
    one fixed camera alone say nothing: that one may stand wrong itself."""
    fr, _, true = sweep(table.ref, scene([(at, (a - 0.007, b - 0.007, h), yaw) for at, (a, b, h), yaw in BOXES]), np.zeros(2), np.zeros(2), 0.0, 40)
    line = dict(lens=np.zeros(2), checked=np.ones(40, bool))
    alone, sure = (ad.judge(fr, table.ref, true, dict(line, scores=dict(tied_to=dict(left=40, right=n))))[2] for n in (0, 40))
    print(alone, sure)
    assert "upright faces" in alone["why"] and "why" not in sure and sure["used"] == alone["used"] > 20


def test_a_height_is_read_over_the_table_in_the_same_picture_whatever_the_poses_are():
    """Pictures up to 4 mm beside and 6 mm above their true place: the height is right all the same. None from too few
    pictures, of a box with another on it, or of one whose top is not level."""
    sc = scene()
    _, d, true = sweep(None, sc, n=24, lens=np.zeros(2))
    P = [np.array([[0.38, 0.19, synth.TABLE_Z + 0.05]])]
    (x, y), (l, w, h), yaw = BOXES[0]
    at = lambda kept, others=P, a=l / 2: ad.height(kept, np.array(np.vstack([np.c_[np.eye(3), [0, 0, synth.TABLE_Z]], [0, 0, 0, 1]])),
                                                   a, w / 2, yaw, x, y, others)
    off = true.copy()
    off[:, :3, 3] += np.random.default_rng(3).uniform(-1, 1, (len(true), 3)) * [0.004, 0.004, 0.006]
    for T in (true, off):
        got = at(ad.keep(d, KA, T, np.zeros(2)))
        print(got)
        assert abs(got[0] - h) < 0.001 and got[1] < 0.0015 and got[2] >= ad.TALL_MIN
    assert at(ad.keep(d[:3], KA, true[:3], np.zeros(2))) is None and at(ad.keep(d[:0], KA, true[:0], np.zeros(2))) is None
    kept = ad.keep(d, KA, true, np.zeros(2))
    u, v = np.meshgrid(np.linspace(-.05, .05, 60), np.linspace(-.04, .04, 60))
    c, s = np.cos(yaw), np.sin(yaw)
    lid = np.stack([x + c * u - s * v, y + s * u + c * v, np.full(u.shape, synth.TABLE_Z + h)], -1).reshape(-1, 3)
    assert at(kept, [lid]) is None
    assert at(kept, a=l) is None           # half of what it calls the top is table
    near = [(M + np.array([[0] * 4, [0] * 4, [0, 0, 0, -0.18], [0] * 4]), np.where(p > 0.35, p - 0.18, 0)) for M, p in kept[1]] * 3
    assert at((kept[0], near + kept[1]))[2] >= ad.TALL_MIN      # pictures too near to see the table around it don't keep the others out
