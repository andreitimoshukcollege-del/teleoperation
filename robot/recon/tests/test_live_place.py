"""Where a thing of the scan is now (``teleop_recon.live.place``), on a made table with two made cameras: noise, holes at the outlines and a
camera that measures a thing too far included."""
import functools

import numpy as np
import pytest

from teleop_recon.live import place
from teleop_recon.live.place import Finder
from teleop_recon.live.view import Part, Scene, View

K = np.array([[250.0, 0, 160], [0, 250, 120], [0, 0, 1]])
W, H = 320, 240
place.SAMPLES, place.POINTS = 1024, 1000     # simple shapes: fewer do, for the CPU
place.YAWS = 16
BOX, CAN, BLOCK = np.array([0.16, 0.10, 0.06]), (0.035, 0.12), np.array([0.07, 0.05, 0.04])


def camera(eye, at=(0.0, 0, 0.03)):
    z = np.array(at, float) - eye
    z /= np.linalg.norm(z)
    x = np.cross(z, [0, 0, 1.0])
    x /= np.linalg.norm(x)
    R = np.stack([x, np.cross(z, x), z])
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, -R @ np.array(eye, float)
    return T


CAMS = [camera((0.55, -0.75, 0.75)), camera((0.6, 0.75, 0.7))]


def soup(V, F):
    """Every triangle with its own corners, so that normals are the faces'."""
    V = np.asarray(V, float)[np.asarray(F)].reshape(-1, 3)
    n = np.cross(V[1::3] - V[::3], V[2::3] - V[::3])
    return V, np.arange(len(V)).reshape(-1, 3), np.repeat(n / np.linalg.norm(n, axis=1, keepdims=True), 3, 0)


def block(size):
    V = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]) * np.asarray(size) / 2
    return soup(V, [[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1], [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]])


def can(r, h, k=40):
    a = np.arange(k) * 2 * np.pi / k
    ring = np.stack([r * np.cos(a), r * np.sin(a), np.full(k, h / 2)], 1)
    V = np.vstack([ring * [1, 1, -1], ring, [[0, 0, -h / 2], [0, 0, h / 2]]])
    n = (np.arange(k) + 1) % k
    i = np.arange(k)
    return soup(V, np.vstack([np.stack([i, n, n + k], 1), np.stack([i, n + k, i + k], 1), np.stack([n, i, i * 0 + 2 * k], 1), np.stack([i + k, n + k, i * 0 + 2 * k + 1], 1)]))


def pose(x, y, z, yaw=0.0, roll=0.0):
    a, b = np.radians([yaw, roll])
    T = np.eye(4)
    T[:3, :3] = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]]) @ np.array([[1, 0, 0], [0, np.cos(b), -np.sin(b)], [0, np.sin(b), np.cos(b)]])
    T[:3, 3] = x, y, z
    return T


class Table:
    """things: {name: (shape, where it stood)}; a thing's print is a dark band near one end.
    scanned: {name: the scan's shape of it, where that isn't the true one}"""

    def __init__(self, print_=True, far=None, scanned=None, **things):
        self.print, self.far, self.was, self.shape = print_, far or {}, {n: T for n, (_, T) in things.items()}, {n: s for n, (s, _) in things.items()}
        tab = block((1.0, 1.2, 0.03))
        parts = [Part("table", "support", tab[0] - [0, 0, 0.015], tab[1], tab[2], np.eye(4))]
        for n, (s, T) in things.items():
            s = (scanned or {}).get(n, s)
            parts.append(Part(n, "object", s[0] @ T[:3, :3].T + T[:3, 3], s[1], s[2] @ T[:3, :3].T, np.eye(4)))
        self.scene, self.rng = Scene(parts), np.random.default_rng(3)
        self.ref = [self.picture(T, self.was) for T in CAMS]
        self.finder = Finder(self.scene)

    def picture(self, Tc, where):
        """(depth, colours) of the things where they are."""
        names = [n for n in where if n in self.shape]
        s = Scene([self.scene.parts[0]] + [Part(n, "object", *(self.shape[n][0], self.shape[n][1], self.shape[n][2]), where[n]) for n in names])
        d, idx, _ = s.render(Tc, K, W, H)
        v, u = np.mgrid[:H, :W]
        X = (np.stack([(u - K[0, 2]) / K[0, 0] * d, (v - K[1, 2]) / K[1, 1] * d, d], -1) - Tc[:3, 3]) @ Tc[:3, :3]
        rgb, d = np.full((H, W, 3), 150.0), d.copy()
        for k, n in enumerate(names, 1):
            x = (X - where[n][:3, 3]) @ where[n][:3, :3]
            m = idx == k
            rgb[m] = np.where((bool(self.print) & (x[m][:, :1] > 0.02)), [[60, 60, 160]], [[200, 180, 120]])
            d[m] += self.far.get(n, 0.0) if Tc is CAMS[0] else 0.0
        edge = np.abs(np.diff(d, axis=1, prepend=d[:, :1])) > 0.01
        d[edge] = 0
        noise = getattr(self, "noise", np.random.default_rng(7))
        self.noise = noise
        return np.where(d > 0, d + noise.normal(0, 0.0008, d.shape), 0).astype(np.float32), rgb.astype(np.uint8)

    def views(self, now, robot=None):
        out = []
        for k, T in enumerate(CAMS):
            d, rgb = self.picture(T, now)
            m = np.zeros((H, W), bool) if robot is None else robot[k]
            c = (rgb, self.ref[k][1]) if self.print is not None else (None, None)
            out.append(View(str(k), 0.0, K, T, d, m, self.ref[k][0], np.full((H, W), 0.001, np.float32), c[0], c[1], K, T))
        return out

    def look(self, name, now, start=None, away=None, robot=None):
        """((Place or None, why), true movement); away: all that left, then {index: (Place or None, why)}"""
        now = {**self.was, **now}
        self.scene.away = set(away or [name])
        self.v = self.views({n: T for n, T in now.items() if T is not None}, robot)
        if away is not None:
            return place.places([self.scene.index(n) for n in away], self.v, self.scene)
        true = None if now.get(name) is None else now[name] @ np.linalg.inv(self.was[name])
        return self.finder.place(self.scene.index(name), self.v, start), true


def end(p, true):
    """Degrees off of the best of all poses that were told."""
    return min(off(T, true, AT[:3, 3])[1] for T in (p.T, *p.others))


def off(T, true, middle):
    """(mm, degrees)"""
    a, b = (M[:3, :3] @ middle + M[:3, 3] for M in (T, true))
    return 1e3 * np.linalg.norm(a - b), np.degrees(np.arccos(np.clip((np.trace(T[:3, :3].T @ true[:3, :3]) - 1) / 2, -1, 1)))


AT = pose(0.05, -0.15, 0.03, 20)


@functools.lru_cache(None)
def one(print_=True, far=0.0):
    """The table with the box; made once, for making a scan's finder takes the longest."""
    return Table(print_, dict(box=far), box=(block(BOX), AT))


@pytest.mark.parametrize("T", [pose(0.0, 0.12, 0.03, 20), pose(0.1, 0.1, 0.03, 75), pose(0.05, -0.12, 0.03, 45)], ids=["slid", "slid and turned", "turned where it stood"])
def test_slid_and_turned(T):
    (p, why), true = one().look("box", dict(box=T))
    assert p is not None, why
    mm, deg = off(p.T, true, AT[:3, 3])
    assert mm < 2 and deg < 1.5 and p.error_mm < 6 and p.error_deg < 5 and p.free_axis is None


def test_a_camera_never_sees_its_own_body():
    """The scan has the cameras' bodies; each eye is inside its own."""
    t = Table(box=(block(BOX), AT))
    for k, T in enumerate(CAMS):
        V, F, N = block((0.1, 0.1, 0.1))
        t.scene.parts.append(Part(f"rig_{k}", "rig", V + np.linalg.inv(T)[:3, 3], F, N, np.eye(4)))
    t.finder = Finder(t.scene)
    (p, why), true = t.look("box", dict(box=pose(0.0, 0.12, 0.03, 20)))
    assert p is not None, why
    assert off(p.T, true, AT[:3, 3])[0] < 2
    assert all(0.2 < float(side.src[:, k].mean()) for side in t.finder.last["fit"].s.sides for k in (0, 1))     # both measured it in the scan


def test_a_camera_that_measures_the_thing_too_far():
    """Its old readings were as wrong as its new ones; turned half round they would pull the shape apart."""
    (p, why), true = one(far=0.012).look("box", dict(box=pose(0.0, 0.12, 0.03, 130)))
    assert p is not None, why
    mm, deg = off(p.T, true, AT[:3, 3])
    assert mm < 5 and deg < 1.5


def test_on_another_face():
    (p, why), true = one().look("box", dict(box=pose(0.0, 0.1, 0.05, 40, 90)))
    assert p is not None, why
    mm, deg = off(p.T, true, AT[:3, 3])
    assert mm < 3 and deg < 1.5


def test_a_rounded_box_rests_on_its_six_faces_and_a_can_on_its_ends():
    """What is scanned has round edges: they are faces of its hull too, and crowded out the ends, on which a thing stands highest."""
    k = np.arange(400) + 0.5
    z, a = 1 - 2 * k / 400, np.pi * (1 + 5 ** 0.5) * k
    ball = np.stack([np.cos(a) * np.sqrt(1 - z * z), np.sin(a) * np.sqrt(1 - z * z), z], 1)
    half = np.array([0.087, 0.055, 0.043]) - 0.008
    corners = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]) * half
    rests = place._rests((corners[:, None] + 0.008 * ball).reshape(-1, 3))
    assert len(rests) == 6 and sorted(np.abs(rests).argmax(1)) == [0, 0, 1, 1, 2, 2] and np.abs(rests).max(1).min() > 0.99
    assert np.sort(place._rests(can(0.03, 0.12)[0])[:, 2])[[0, -1]] == pytest.approx([-1, 1])      # after all the ways it can lie


def test_a_side_that_was_only_guessed_is_known_less_well():
    """It stands on its side now and shows its old bottom: where that is, only the scan's mesh says."""
    slid, turned = (one().look("box", dict(box=T))[0][0] for T in (pose(0.02, -0.1, 0.03, 40), pose(0.02, -0.1, 0.05, 40, 90)))
    assert turned.error_mm > 1.5 * slid.error_mm


def test_the_print_tells_the_ends(monkeypatch):
    T = pose(0.0, 0.1, 0.03, 200)
    (p, why), true = one().look("box", dict(box=T))
    assert p is not None and why == "the print decided" and off(p.T, true, AT[:3, 3])[1] < 1.5 and p.error_deg < 5 and not p.others
    monkeypatch.setattr(place, "CLEAR_PRINT", 1e9)                  # never clear: the likelier end first, and the others
    (p, why), true = one().look("box", dict(box=T))
    assert why == "the print decided" and off(p.T, true, AT[:3, 3])[1] < 1.5 and p.error_deg < 5 and p.others
    (p, why), true = one(print_=False).look("box", dict(box=T))
    assert p is not None and p.others and end(p, true) < 1.5 and p.error_deg < 5     # nothing on it: both
    (q, why), true = one(print_=False).look("box", dict(box=T), start=true)
    assert off(q.T, true, AT[:3, 3])[1] < 1.5 and q.others                                   # the start says which is told first, not that it is sure


def test_a_pose_that_only_the_last_steps_find_is_tried_from_its_other_ends_too(monkeypatch):
    t, now, true = one(print_=False), dict(box=pose(0.0, 0.1, 0.03, 200)), pose(0.0, 0.1, 0.03, 200) @ np.linalg.inv(AT)
    refine, left = place._Fit.refine, [1]

    def one_left(f, R, *a, **k):                                    # as if all other guesses had gone astray
        out = refine(f, R, *a, **k)
        if a[2] == 600 and left:
            left.pop()
            j = int(place._angle(place._t(true[:3, :3]), out[0]).argmin())
            return tuple(x[j:j + 1] for x in out)
        return out
    monkeypatch.setattr(place._Fit, "refine", one_left)
    (p, _), _ = t.look("box", now)
    assert end(p, true) < 2 and end(p, pose(0.0, 0.1, 0.03, 20) @ np.linalg.inv(AT)) < 2


def test_ends_with_their_middles_apart_are_known_less_well(monkeypatch):
    """The one that is told may be the wrong one: the error is of the right one."""
    t, now = one(print_=False), dict(box=pose(0.0, 0.1, 0.03, 200))
    (p, _), _ = t.look("box", now)
    mid = [T[:3, :3] @ AT[:3, 3] + T[:3, 3] for T in (p.T, *p.others)]
    apart = max(np.linalg.norm(a - b) for a in mid for b in mid)
    assert p.others and p.error_mm > 500 * apart
    refine = place._Fit.refine

    def off_middle(f, R, *a, **k):                                  # as if the shape were 12 mm longer on one side than it is
        R, t, *rest = refine(f, R, *a, **k)
        return (R, t + (R @ place._t([0.006, 0, 0]) if k.get("exact") else 0), *rest)
    monkeypatch.setattr(place._Fit, "refine", off_middle)
    (q, _), _ = t.look("box", now)
    assert q.error_mm > p.error_mm + 2.5


def test_a_place_it_is_not_sure_of_is_no_place(monkeypatch):
    monkeypatch.setattr(place, "SURE_MM", 1.0)                      # surer than any fit
    (p, why), _ = one().look("box", dict(box=pose(0.0, 0.12, 0.03, 20)))
    assert p is None and why == "not sure enough"


def test_gone_is_not_found():
    """And what stood behind it, seen for the first time, isn't new: the scan knows it."""
    t = Table(box=(block(BOX), AT), block=(block(BLOCK), pose(-0.08, -0.15, 0.02, 10)))
    (p, why), _ = t.look("box", dict(box=None))
    assert p is None and why == "nothing new is seen"


def test_another_thing_is_not_it():
    t = one()
    t.shape["new"] = block((0.12, 0.07, 0.05))
    (p, why), _ = t.look("box", dict(box=None, new=pose(0.0, 0.1, 0.025, 30)))
    assert p is None and why == "seen through"                      # the thing would be larger than what stands there


def test_two_places_alike_is_no_place():
    """A thing just like it and unknown to the scan stands there as well; and there are no colour pictures."""
    t = Table(None, box=(block(BOX), AT))
    t.shape["new"] = block(BOX)
    (p, why), _ = t.look("box", dict(box=pose(-0.05, 0.15, 0.03, 30), new=pose(0.15, -0.05, 0.03, 80)))
    assert p is None and "alike" in why


def test_behind_the_robot():
    """The robot's pixels say nothing: not that the thing isn't there, and not that it is."""
    t, now = one(), dict(box=pose(0.0, 0.1, 0.03, 30))
    (p, why), _ = t.look("box", now, robot=[np.ones((H, W), bool)] * 2)
    assert p is None and why == "nothing new is seen"
    half = [np.zeros((H, W), bool), np.ones((H, W), bool)]
    (p, why), true = t.look("box", now, robot=half)
    assert p is not None and off(p.T, true, AT[:3, 3])[0] < 5


def test_round_things_turn_is_not_told():
    was = pose(0.0, -0.1, CAN[1] / 2)
    t = Table(can=(can(*CAN), was))
    (p, why), true = t.look("can", dict(can=pose(0.05, 0.12, CAN[1] / 2, 140)))
    assert p is not None and p.free_axis is not None, why
    at, axis = p.free_axis
    assert abs(axis[2]) > 0.999 and np.linalg.norm(at[:2] - [0.05, 0.12]) < 0.003
    assert off(p.T, np.eye(4), was[:3, 3])[1] < 3                   # and not made up


def handle(x):
    V, F, n = (np.concatenate(a) for a in zip(can(0.04, 0.09), block((0.05, 0.015, 0.07))))
    V, F = V.copy(), np.arange(len(V)).reshape(-1, 3)
    V[-36:, 0] += x
    return V, F, n


def test_a_guessed_back_that_is_not_round_does_not_tell_the_turn():
    was, now = pose(0.0, -0.1, 0.045), pose(0.05, 0.12, 0.045, 140)
    true, (V, F, _) = can(0.04, 0.09), can(0.04, 0.09)
    V = V * np.where(V[:, :1] < -0.005, [[1.3, 1, 1]], 1)           # no camera saw this side
    t = Table(None, scanned=dict(can=soup(V, F)), can=(true, was))
    (p, why), _ = t.look("can", dict(can=now))
    assert p is not None and p.free_axis is not None, why
    assert abs(p.free_axis[1][2]) > 0.999 and np.linalg.norm(p.free_axis[0][:2] - now[:2, 3]) < 0.003


@pytest.mark.parametrize("x", [-0.06, 0.06])
def test_a_handle_tells_the_turn(x):
    """Guessed (behind) or measured."""
    t = Table(None, can=(handle(x), pose(0.0, -0.1, 0.045)))
    t.look("can", {})
    assert t.finder.shape(1, t.finder._cams(t.v)).free is None


@pytest.mark.parametrize("wrong", ["end", "old", "neighbour"])
def test_a_wrong_start_changes_nothing(wrong):
    t, T = one(), pose(0.0, 0.12, 0.03, 40)
    start = dict(end=pose(0.0, 0.12, 0.03, 220), old=AT, neighbour=pose(0.15, -0.05, 0.03, 80))[wrong] @ np.linalg.inv(AT)
    (p, why), true = t.look("box", dict(box=T), start=start)
    assert p is not None, why
    assert off(p.T, true, AT[:3, 3])[0] < 2 and off(p.T, true, AT[:3, 3])[1] < 1.5 and not p.others


def test_a_right_start_finds_what_the_search_misses(monkeypatch):
    t, T = one(), pose(0.0, 0.12, 0.03, 40)
    monkeypatch.setattr(t.finder, "_guess", lambda f, big: (place._t(np.eye(3))[None], place._t([0.3, 0.4, 0.03])[None]))     # no good guess
    (p, why), true = t.look("box", dict(box=T), start=pose(0.012, -0.008, 0, 4) @ T @ np.linalg.inv(AT))
    assert p is not None and off(p.T, true, AT[:3, 3])[0] < 2, why


def test_what_stands_on_a_moved_thing():
    """Both have moved; found one after the other, the small one on the big one."""
    t = Table(box=(block(BOX), AT), block=(block(BLOCK), pose(0.1, 0.2, 0.02, 10)))
    now = dict(box=pose(0.0, 0.05, 0.03, 60), block=pose(0.0, 0.05, 0.08, 100))
    got = t.look("block", now, away=["block", "box"])
    for n in ("block", "box"):
        p, why = got[t.scene.index(n)]
        assert p is not None, (n, why)
        mm, deg = off(p.T, now[n] @ np.linalg.inv(t.was[n]), t.was[n][:3, 3])
        assert mm < 4 and (deg < 3 or p.others), (n, mm, deg, p)


def test_what_is_found_over_another_thing_stands_on_it():
    t = Table(box=(block(BOX), pose(0, 0, 0.03)), small=(block(BLOCK), pose(0.3, 0.2, 0.02)))
    i, (x, y, z) = t.scene.index("small"), (-0.3, -0.2, 0.04)       # from beside it to its top: 0.06 - 0.02 up from the table
    for up, left in ((0.006, 0), (-0.004, -0.004), (0.02, 0.02)):  # let down; not lifted; too high to be a float
        assert abs(t.finder._let_down(i, pose(x, y, z + 0.02 + up))[2, 3] - z - 0.02 - left) < 0.0005
    assert t.finder._let_down(i, pose(0.05, 0, 0.004))[2, 3] == 0.004        # over the table the fit knows
