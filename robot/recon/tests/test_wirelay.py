"""wirelay: the arm camera's pictures laid on each other along the table by the lines they show."""
import cv2
import numpy as np

from teleop_recon import wirelay as L

s = np.linspace(0, 1, 400)[:, None]
SEAM = np.hstack([-0.1 + 0.7 * s, -0.29 + 0 * s])
CABLE = np.hstack([0.1 + 0.35 * s, -0.12 - 0.1 * np.cos(9 * s) * (1 - s / 2)])
TAPE = np.vstack([np.hstack([0.45 + 0 * s, 0.05 + 0.1 * s]), np.hstack([0.45 + 0.05 * s, 0.15 + 0 * s])])
LINES = [(SEAM, 10), (CABLE, -60), (TAPE, 90)]
K = np.array([[900.0, 0, 480], [0, 900.0, 270], [0, 0, 1]])


def camera(at, to):
    z = np.subtract(to, at) / np.linalg.norm(np.subtract(to, at))
    x = np.cross(z, [0, 0, 1])
    R = np.stack([x / np.linalg.norm(x), np.cross(z, x / np.linalg.norm(x)), z])
    return np.vstack([np.c_[R, -R @ np.asarray(at, float)], [0, 0, 0, 1]])


def project(P, T, h=L.LOW):
    q = (np.c_[P, np.full(len(P), h)] @ T[:3, :3].T + T[:3, 3]) @ K.T
    return q[:, :2] / q[:, 2:]


def picture(T, lines=LINES, h=L.LOW):
    """A fixed camera's picture with these lines in it."""
    im = np.full((540, 960, 3), 120, np.uint8)
    for P, c in lines:
        cv2.polylines(im, [np.round(project(P, T, h) * 16).astype(np.int32)], False, (120 + c,) * 3, 3, cv2.LINE_AA, 4)
    return im


def seen(name, m, middle, lines=LINES, wrong=0.0005):
    """What one arm picture round `middle` shows of the lines, laid down with a pose that is wrong by the motion m."""
    r, q, l, c = np.random.default_rng(int(name[1:])), [], [], []
    M = np.linalg.inv(L.motion(np.array(m, float), np.array(middle)))
    for k, (P, dark) in enumerate(lines):
        P = P[np.r_[True, np.diff(np.floor(np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))] / L.STEP)) > 0]]
        P = P[np.linalg.norm(P - middle, axis=1) < 0.22]
        q.append((np.c_[P, 0 * P[:, 0], P[:, 0] * 0 + 1] @ M.T)[:, :2] + r.normal(0, wrong, P.shape))
        l.append(np.full(len(P), k)); c.append(np.full(len(P), float(dark)))
    own = np.array(middle) + np.c_[np.linspace(-0.1, 0.1, 50), np.full(50, 0.04 * int(name[1:]) - 0.1)]     # this one stands
    q.append(own); l.append(np.full(50, 9)); c.append(np.full(50, -30.0))
    t = [np.gradient(x, axis=0) if len(x) > 1 else np.zeros((len(x), 2)) for x in q]
    return dict(name=name, q=np.concatenate(q), t=np.concatenate(t), l=np.concatenate(l), c=np.concatenate(c))


WRONG = {"k0": (0.02, -0.01, 1.5), "k1": (-0.03, 0.01, -2), "k2": (0.0, 0.028, 0.5), "k3": (0.012, 0.02, -1),
         "k4": (-0.02, -0.02, 2), "k5": (0.03, 0.0, 0)}
MIDDLE = {"k0": (0.2, -0.2), "k1": (0.25, -0.15), "k2": (0.3, -0.2), "k3": (0.35, -0.1), "k4": (0.3, -0.05),
          "k5": (0.25, -0.25)}
ARM = [seen(n, m, MIDDLE[n]) for n, m in WRONG.items()]
SIDE = camera((-0.3, -0.1, 0.4), (0.3, -0.15, 0))
fixed = lambda im: [dict(grey=im.astype(np.float32).mean(2), free=np.ones(im.shape[:2], bool), K=K, T=SIDE, beside=4.0)]


def off(moved):
    """How far each picture's middle still lies from where it belongs, mm."""
    at = lambda M, p: (M @ np.r_[p, 0, 1])[:2]
    shown = {n: at(np.linalg.inv(L.motion(np.array(m), np.array(MIDDLE[n]))), MIDDLE[n]) for n, m in WRONG.items()}
    return {n: 1000 * np.linalg.norm(at(M, shown[n]) - MIDDLE[n]) for n, M in moved.items()}


def test_wrong_poses_are_found_and_the_shared_lines_given():
    moved, tied, lines = L.lay(ARM, fixed(picture(SIDE)))
    assert tied and set(moved) == set(WRONG)
    assert max(off(moved).values()) < 1.0, off(moved)
    P = np.concatenate([p for _, p in lines])
    true = np.concatenate([p for p, _ in LINES])
    assert np.percentile(np.linalg.norm(P[:, None] - true[None], axis=2).min(1), 95) < 0.002       # nothing of what stands
    of = CABLE[np.linalg.norm(CABLE - np.mean(list(MIDDLE.values()), 0), axis=1) < 0.15]
    assert (np.linalg.norm(of[:, None] - P[None], axis=2).min(1) < 0.004).mean() > 0.95            # and all of the cable
    d = np.linalg.norm(P[:, None] - P[None], axis=2) + np.eye(len(P))
    assert np.median(d.min(1)) > 0.003                                                              # each line once


def test_a_fixed_picture_without_the_lines_ties_nothing():
    moved, tied, _ = L.lay(ARM, fixed(picture(SIDE, [])))
    assert not tied and len(moved) == len(WRONG)


def test_a_picture_that_shares_nothing_is_left_out():
    mirrored = dict(ARM[0], name="k8", q=ARM[0]["q"] * [1, -1] + [0, -0.45])
    alone = np.linspace((0.1, 0.09), (0.3, 0.12), 50)
    alone = dict(name="k9", q=alone, t=np.gradient(alone, axis=0), l=np.zeros(50, int), c=np.full(50, -60.0))
    assert set(L.lay(ARM + [mirrored, alone], fixed(picture(SIDE)))[0]) == set(WRONG)
    assert L.lay(ARM[:2], fixed(picture(SIDE)))[0] is None                                      # two agree on anything


def test_a_picture_still_on_its_way_is_left_out(monkeypatch):
    place = L._place

    def walks(table, v, reach, *how):
        m, r = place(table, v, reach, *how)
        return (v["m"] + [reach, 0, 0] if v["name"] == "k3" and reach < 0.01 else m), r      # in the last round
    monkeypatch.setattr(L, "_place", walks)
    assert set(L.lay(ARM, fixed(picture(SIDE)))[0]) == set(WRONG) - {"k3"}


def solver_views(scale, middle=MIDDLE):
    """The solver's pictures of the lines, the arm's poses wrong by scale * WRONG, and the true ones."""
    from teleop_recon import wires as W
    every = np.ones((540, 960))

    def lines(T):
        out = []
        for P, c in LINES:
            xy = project(P[::3], T)
            xy = xy[((xy > 5) & (xy < [955, 535])).all(1)]
            n = len(xy)
            if n > 8:
                out.append(dict(xy=xy, w=np.full(n, 4.0), c=np.full(n, float(c)), rgb=np.full((n, 3), 120.0 + c), tint=0))
        return out
    views, true = [W.View("left plate", dict(K=K, T=SIDE, valid=every), lines(SIDE), {}, np.eye(4), False)], {}
    for n, m in WRONG.items():
        T = true[n] = camera((middle[n][0] - 0.1 + 0.03 * int(n[1]), middle[n][1] - 0.12, 0.45), (*middle[n], 0))
        p = dict(K=K, T=T @ L.motion(scale * np.array(m, float), np.array(middle[n])), valid=every, still=0 * every)
        views.append(W.View(n, p, lines(T), {}, np.eye(4), True))
    return views, true


def test_wrong_poses_of_the_solver_s_pictures_are_put_right():
    views, true = solver_views(1.0)
    out, lying = L.settle(views, {"left plate": picture(SIDE)})
    assert [v.name for v in out] == ["left plate", *WRONG]
    at = lambda T: np.linalg.inv(T)[:2, 3]
    assert max(np.linalg.norm(at(v.T0) - at(true[v.name])) for v in out[1:]) < 0.004 and all(v.T is v.T0 for v in out[1:])
    P, look, wide = max(lying, key=lambda x: len(x[0]))
    assert P.shape == (len(P), 3) and look.shape == (len(P), 4) and 0.0015 < np.median(wide) < 0.0025


def test_poses_good_enough_stay_as_they_are():
    views, _ = solver_views(0.2)
    before = [v.T0.copy() for v in views]
    out, lying = L.settle(views, {"left plate": picture(SIDE)})
    assert out is views and lying == [] and all((v.T0 == b).all() for v, b in zip(views, before))


def test_wrong_poses_that_nothing_ties_leave_the_fixed_cameras_alone():
    out, lying = L.settle(solver_views(1.0)[0], {"left plate": picture(SIDE, [])})
    assert [v.name for v in out] == ["left plate"] and lying == []
