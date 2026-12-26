"""The wire step (wirestep.py) with stand-ins for the wire code: its process, its tubes, and what they hide in the pictures."""
import json
import os
import pickle
import select
import signal
import subprocess
import sys
import time
import types

import numpy as np
import pytest

from teleop_recon import export, scan_file, texture as tx, wirestep as ws
from teleop_recon.build import Build
from teleop_recon.prim import PinView

W, H, Z = 120, 80, 0.5
K = np.array([[200.0, 0, W / 2], [0, 200.0, H / 2], [0, 0, 1]])
UP = np.array([0.0, 0.0, -1.0])                 # the camera at the origin looks down on a table at Z
LINES = """
def views(state):
    return [(n, p["img"], p["valid"], 1) for n, p in [*state["plate"].items()] + [(k["name"], k) for k in state["keys"]]]
def find(img, ok, zoom): return [dict(sum=int(img[ok].sum()))]
"""
GOOD = """
import numpy as np
def solve(state, lines, log):
    log("asked"); print("noise on stdout")
    n = sum(v[0]["sum"] for v in lines.values()) + int(state["masks"]["left plate"][0]["mask"].sum())
    w = dict(id=n, P=[[-.1, 0, .47], [.1, 0, .47]], r=.004, cls=[0, 0], colour=[40, 40, 45], sd=[1, 1], views=sorted(lines))
    return dict(wires=[w])
"""


def tube(P, r, sides):
    """A round tube along +x or anything near it, as wires.tube gives it."""
    a = np.arange(sides) * 2 * np.pi / sides
    n, s = len(P), sides
    ring = np.stack([0 * a, np.cos(a), np.sin(a)], 1) * r
    i, j = (x.ravel() for x in np.meshgrid(np.arange(n - 1), np.arange(s), indexing="ij"))
    A, B, e = i * s + j, i * s + (j + 1) % s, np.arange(s)
    F = np.r_[np.c_[A, B, B + s], np.c_[A, B + s, A + s], np.c_[np.full(s, n * s), (e + 1) % s, e],
              np.c_[np.full(s, n * s + 1), (n - 1) * s + e, (n - 1) * s + (e + 1) % s]]
    return np.r_[(P[:, None] + ring).reshape(-1, 3), P[:1], P[-1:]], F


def tubes(z=Z - 0.004, r=0.004, **more):
    x = np.linspace(-0.1, 0.1, 60)
    w = dict(id=0, P=np.c_[x, 0 * x, 0 * x + z], r=r, cls=[0] * 40 + [2] * 20, colour=[40, 40, 45])
    return ws.Tubes([dict(w, **more)], UP, tube)


def build(tmp_path, monkeypatch, solve):
    """A build that stands before its fit, with the wire step already at work with this wire code."""
    (tmp_path / "standin_lines.py").write_text(LINES)
    (tmp_path / "standin_wires.py").write_text(solve)
    monkeypatch.syspath_prepend(str(tmp_path))
    b = standing(tmp_path)
    b.wire_step = ws.Step("standin_wires", "standin_lines")
    return b


def standing(tmp_path):
    """A build that stands before its fit."""
    b = Build.__new__(Build)
    v = dict(img=np.full((H, W, 3), 2, np.uint8), valid=np.ones((H, W), bool), K=K, T=np.eye(4), w=W, h=H)
    b.plate, b.keys = dict(left=v), [dict(v, name=n, still=None, pose_ok=p, pose_residual_mm=e)
                                     for n, p, e in (("k1", True, 1.5), ("k2", False, 9.0))]
    b.median_depth = dict(left=[PinView("left depth", "left", K, np.eye(4), W, H), np.full((H, W), Z, np.float32)])
    b.plane, b.debug = (UP, Z), str(tmp_path)
    b.V, b.F = np.array([[-0.15, -0.1, Z], [0.15, -0.1, Z], [0, 0.1, Z]]), np.array([[0, 2, 1]])
    b.masks = {i: [dict(view=dict(name="left plate"), mask=np.arange(H * W).reshape(H, W) < 10 * (i + 1))] for i in (0, 1)}
    b.scores, b.warnings, b.log = {}, [], lambda *a: None
    return b


def running(pid):
    try:
        return open(f"/proc/{pid}/stat").read().rsplit(")", 1)[1].split()[0] != "Z"
    except OSError:
        return False


def test_the_wire_code_gets_the_fixed_cameras_depth_and_how_well_each_frame_fits(tmp_path, monkeypatch):
    b = build(tmp_path, monkeypatch, GOOD)
    s = pickle.loads(pickle.dumps(ws.state_of(b)))
    k, T, depth = s["median"]["left"]
    assert (np.asarray(k) == K).all() and np.shape(T) == (4, 4) and depth.shape == (H, W) and (depth == np.float32(Z)).all()
    assert [(k["name"], k["pose_residual_mm"]) for k in s["keys"]] == [("k1", 1.5)]
    b.keys[0]["pose_residual_mm"] = None                                # nothing to check it with
    b.median_depth = {}
    s = ws.state_of(b)
    assert s["keys"][0]["pose_residual_mm"] is None and s["median"] == {}


def test_the_process_answers_with_what_the_build_gave_it(tmp_path, monkeypatch):
    b = build(tmp_path, monkeypatch, GOOD)
    b.give_wires()
    b.plate["left"]["img"][:] = 9                                       # the build goes on with its pictures
    assert select.select([b.wire_step.process.stdout], [], [], 30)[0]   # it works before anyone waits for it
    monkeypatch.setitem(sys.modules, "teleop_recon.wires", types.SimpleNamespace(tube=tube))
    b.take_wires()
    w = json.load(open(tmp_path / "wires.json"))["wires"][0]
    assert w["id"] == 2 * 2 * 3 * H * W + 20 and w["views"] == ["k1", "left"]      # two pictures: k2's pose is refused
    assert b.scores["wires"] == dict(number=1, length_m=dict(measured=0.2, completed=0.0, assumed=0.0)) and not b.warnings


class Said:
    """A wire step with its answer ready."""
    def __init__(self, wires, **more):
        self.take = lambda: (dict(more, wires=wires), [])


def wire(**more):
    x = np.linspace(-0.1, 0.1, 21)
    return dict(dict(id=0, P=np.c_[x, 0 * x, 0 * x + Z - 0.004].tolist(), r=0.004, cls=[0] * 21, colour=[40, 40, 45]), **more)


def taken(tmp_path, monkeypatch, *wires, X=np.array([[0, 0, Z - 0.004]]), **more):
    monkeypatch.setitem(sys.modules, "teleop_recon.wires", types.SimpleNamespace(tube=tube))
    b = standing(tmp_path)
    b.wire_step = Said(list(wires), **more)
    return b, b.take_wires(X)


@pytest.mark.parametrize("bad", [dict(P=[[0, 0, 0.4]], cls=[0]), dict(P=[[0, 0]] * 21), dict(P=[[0, 0, float("nan")]] * 21),
                                 dict(r=0.02), dict(r=float("nan")), dict(r=0.0001), dict(cls=[3] * 21), dict(cls=[0] * 20),
                                 dict(colour=None),
                                 dict(colour=[0, 0, float("inf")]), dict(P=wire()["P"][:-1] + [[9, 0, Z]]),
                                 dict(P=[[0.01 * i, 0, Z + 0.03] for i in range(21)]), "no wire"])
def test_a_wire_that_can_be_none_is_left_out_and_the_others_stay(tmp_path, monkeypatch, bad):
    b, near = taken(tmp_path, monkeypatch, wire(), wire(**bad) if bad != "no wire" else bad, wire())
    assert b.scores["wires"]["number"] == 2 and len(b.warnings) == 1 and near.all()
    assert len({w["id"] for w in b.wire_part["meta"]["wires"]}) == 2            # and one name is not two wires'


def test_a_pose_far_from_the_builds_is_not_taken(tmp_path, monkeypatch):
    def moved(x=0.0, deg=0.0):
        a, T = np.radians(deg), np.eye(4)
        T[:2, :2], T[0, 3] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]], x
        return T.tolist()
    for T, good in ((moved(0.1, 8), 1), (moved(0.2), 0), (moved(0, 12), 0), (moved(float("nan")), 0), ([1, 2], 0), (None, 0)):
        b, _ = taken(tmp_path, monkeypatch, wire(), poses=dict(k1=T))
        assert len(b.tubes.poses) == good and len(b.warnings) == 1 - good


@pytest.mark.parametrize("what", ["scores", "part", "near", "hide", "__init__"])
def test_a_mistake_in_the_wires_leaves_the_scan_as_without_them(tmp_path, monkeypatch, what):
    def wrong(*a, **k):
        raise IndexError("a mistake")
    monkeypatch.setattr(ws.Tubes, what, wrong)
    b, near = taken(tmp_path, monkeypatch, wire())
    assert b.tubes is None and not b.scores and not near.any() and len(b.warnings) == 1


def test_the_tube_stands_in_the_scan_in_place_of_what_the_depth_cameras_saw_of_it(tmp_path, monkeypatch):
    g = np.arange(-30, 31) * 0.004                                      # the measured scene: a sheet the wire lies on
    V = np.stack([*(q.ravel() for q in np.meshgrid(g, g)), np.full(61 * 61, Z)], 1)
    i = (np.arange(60)[:, None] * 61 + np.arange(60)).ravel()
    F = np.r_[np.c_[i, i + 61, i + 1], np.c_[i + 1, i + 61, i + 62]]
    monkeypatch.setitem(sys.modules, "teleop_recon.wires", types.SimpleNamespace(tube=tube))
    left = []
    for wires in ([], [wire()]):
        b = standing(tmp_path)
        b.V, b.F, b.h, b.seeds, b.results, b.support, b.rng = V, F, 0 * V[:, 0], [], {}, None, np.random.default_rng(0)
        b.robot_footprint, b.room, b.debug, b.surroundings, b.view_list = (lambda: None), False, None, False, None
        b.wire_step = Said(wires)
        parts = b.parts_geometry()
        left.append(b.scores["scene_cleanup"]["faces_in"])
        assert [p["name"] for p in b.texture(parts)] == ["scene"] + ["wires"] * len(wires)
    assert left == [len(F), len(F) - tubes().near(V[F].mean(1)).sum()] and left[1] < left[0] - 100


@pytest.mark.parametrize("solve", ["def solve(*a): return dict(wires=[])",
                                   "import os\ndef solve(*a): os._exit(3)",             # it dies at work,
                                   "import os\nos._exit(3)",                            # or before it was given anything,
                                   "def solve(*a): raise ValueError('no')",             # or says why,
                                   "import nothing_like_it",
                                   "def solve(*a): return dict(wires=[dict(P=[[0, 0, 0]], r=.003, cls=[0], colour=[0, 0, 0])])",
                                   "import time\ndef solve(*a): time.sleep(600)"])      # or never answers
def test_a_build_goes_on_without_wires(tmp_path, monkeypatch, solve):
    b = build(tmp_path, monkeypatch, solve)
    monkeypatch.setattr(ws.Step.take, "__defaults__", (6.0,))
    p = b.wire_step.process
    if solve.endswith("_exit(3)") and "def" not in solve:
        p.wait(20)
    t = time.monotonic()
    b.give_wires()
    b.take_wires()
    assert time.monotonic() - t < 15 and p.poll() is not None
    assert b.tubes is None and not b.scores and len(b.warnings) == (solve != "def solve(*a): return dict(wires=[])")


def test_the_process_ends_with_a_build_that_never_takes_its_answer(tmp_path, monkeypatch):
    pid = build(tmp_path, monkeypatch, GOOD).wire_step.process.pid       # the build is gone here
    with pytest.raises(ProcessLookupError):
        os.kill(pid, 0)


@pytest.mark.parametrize("assumed", [20, 60])
def test_the_tube_part_survives_the_scan_file_and_is_never_a_ghost(tmp_path, assumed):
    p = tubes(cls=[0] * (60 - assumed) + [2] * assumed).part()
    assert len(p["F"]) < 400 and p["meta"]["kind"] == "wire"            # a straight wire needs few rings
    assert np.abs(np.hypot(p["V"][:-2, 1], p["V"][:-2, 2] - (Z - 0.004)) - 0.004).max() < 1e-9
    export.write(str(tmp_path / "scan"), [p], [], {}, "t", 1765000000000, "synthetic", log=lambda *a: None)
    q = scan_file.load(str(tmp_path / "scan")).parts[0]
    assert q.name == "wires" and np.allclose(np.reshape(q.positions, (-1, 3)), p["V"], atol=1e-6)
    assert set(bytes(q.classes)) == ({0, 2} if assumed < 60 else {2})
    assert q.tag == "mixed" and np.isnan(q.texel_completed_share)       # the headset takes neither for a ghost
    rows = np.clip(((1 - p["UV"][:, 1]) * ws.SHADES).astype(int), 0, ws.SHADES - 1)
    top, under = p["N"] @ UP > 0.9, p["N"] @ UP < -0.9
    assert p["tex"][rows[top], 0].mean() > 1.5 * p["tex"][rows[under], 0].mean()       # it looks round


def test_near_is_the_wire_and_nothing_else():
    X = np.array([[0, 0.0075, Z - 0.004], [0, 0.0085, Z - 0.004], [0.107, 0, Z - 0.004], [0.109, 0, Z - 0.004]])
    assert tubes().near(X).tolist() == [True, False, True, False]


def bake(hide, z=Z, **kinds):
    """The colours a camera paints on a rectangle at depth z that fills its picture, in which a dark band is the wire's."""
    x, y = np.array([-0.24, 0.24, 0.24, -0.24]) * z, np.array([-0.16, -0.16, 0.16, 0.16]) * z
    V, F = np.stack([x, y, np.full(4, z)], 1), np.array([[0, 2, 1], [0, 3, 2]])
    at = tx.Atlas([dict(name="it", V=V, F=F, texel=0.002, basis=None)], max_side=512)
    img = np.full((H, W, 3), 200, np.uint8)
    img[37:44, 22:98] = 20
    view = tx.View("left plate", img, np.ones((H, W), bool), K, np.eye(4), True, hide=hide)
    rgb, cls = (q.numpy(force=True) if hasattr(q, "numpy") else q
                for q in tx.bake(at, [view], [(V, F)], border_px=1, log=lambda *a: None, **kinds)[:2])
    return rgb.reshape(-1, 3)[cls.ravel() == 0]


def test_a_wire_is_painted_on_nothing_behind_it_and_what_is_before_it_keeps_its_paint():
    v = dict(plate=True, w=W, h=H, K=K, T=np.eye(4))
    hide = tubes().hide(v)
    wide = 0.006 * 200 / (Z - 0.004) + 1                                # its radius, the pose's 2 mm and a pixel
    on, mine = np.abs(np.arange(H) - H / 2), np.isfinite(hide[0])
    assert mine[on < wide - 0.5, 60].all() and not mine[on > wide + 1.5, 60].any()

    off = np.eye(4)
    off[1, 3] = 0.05                                                    # the build has this frame 5 cm wrong; the wires don't
    arm = dict(v, plate=False, name="k1", T=off)
    put = ws.Tubes(tubes().wires, UP, tube, poses=dict(k1=np.eye(4).tolist()))
    assert (put.hide(arm) == hide).all() and (put.hide(dict(arm, name="k2")) == tubes().hide(arm)).all()
    assert np.isfinite(tubes().hide(dict(arm, T=np.eye(4)))).sum() > np.isfinite(hide).sum()    # unplaced, it hides more

    table, thing = dict(support_parts=(0,)), dict(object_parts=(0,))
    for kind in (table, {}):
        a, b = bake(None, **kind), bake(hide, **kind)
        assert a.min() < 0.5 * a.max() and b.min() > 0.9 * b.max() and 0.6 * len(a) < len(b)
    assert len(bake(hide)) < len(bake(hide, **thing)) < len(bake(None))         # an object loses the wire alone
    for z, kind in ((Z - 0.03, {}), (Z - 0.018, thing)):                        # a box or an object before the wire
        assert len(bake(hide, z, **kind)) == len(bake(None, z, **kind))
    assert len(bake(hide, Z - 0.03, **table)) < len(bake(None, Z - 0.03, **table))      # no table is before a wire


def test_the_wires_shadow_goes_with_it_and_print_and_page_edges_stay():
    f = 4.0
    k = np.array([[200 * f, 0, W * f / 2], [0, 200 * f, H * f / 2], [0, 0, 1]])
    v = dict(plate=True, w=int(W * f), h=int(H * f), K=k, T=np.eye(4))
    mm = lambda x: x * 0.8 / Z                                          # millimetres on the table in pixels
    hides = lambda **more: np.isfinite(tubes().hide(dict(v, **more))[0])
    band = hides()[:, 300]
    mid, edge = int(H * f / 2), int(np.nonzero(band)[0].max()) + 1
    img = np.full((v["h"], v["w"], 3), 150, np.uint8)
    img[mid - 6:mid + 7] = 30                                           # the wire
    img[edge - 3:edge + 5, 200:300] = 130                               # its shadow, 5 pixels past what the tube hides
    img[edge - 3:edge + 5, 340:343] = 60                                # a printed line that ends at the wire
    img[edge + int(mm(14)):edge + int(mm(14)) + 4, 200:300] = 130       # a like strip farther away
    img[:edge + 2, 350:] = 220                                          # a page under the wire: the table is darker than it
    more = hides(img=img) & ~hides()
    assert more[edge:edge + 4, 205:295].all() and not more[edge + 7:].any()
    assert not more[:, 320:].any() and not more[:, :190].any()
    img[:] = 150
    img[edge - 3:edge + int(mm(13)), :] = 130                           # a wide one: it goes as far as a wire's shadow may
    more = hides(img=img) & ~hides()
    assert more[edge + 2:edge + int(mm(9)), 200:300].all() and not more[edge + int(mm(11)):, 200:300].any()
    img[:] = 220                                                        # pages all around a piece of table under the wire
    img[mid - int(mm(18)):mid + int(mm(18)), 210:270] = 150
    assert (hides(img=img) == hides()).all()


def test_a_wire_close_to_a_camera_costs_no_more_than_one_far_away(monkeypatch):
    seen, blur = [], ws.cv2.medianBlur
    monkeypatch.setattr(ws.cv2, "medianBlur", lambda g, k: seen.append(k) or blur(g, k))
    k = np.array([[900.0, 0, 640], [0, 900.0, 360], [0, 0, 1]])
    tubes(z=0.05).hide(dict(plate=False, w=1280, h=720, K=k, T=np.eye(4), img=np.full((720, 1280, 3), 150, np.uint8)))
    assert len(seen) == 1 and seen[0] < 255


KILLED = """
import os, sys, time
import numpy as np
from teleop_recon import wirestep
from teleop_recon.build import Build, Timer
from tests.test_wirestep import standing
b = standing(sys.argv[1])
b.wires, b.registration, b.calib_path, b.rig = True, None, None, None
for name in ("load", "plates", "pair", "register", "fuse", "keyframes", "mesh", "arm_fix", "objects"):
    setattr(b, name, lambda: None)
start = wirestep.Step
wirestep.Step = lambda: start("standin_wires", "standin_lines")
def fit():
    print("fit", b.wire_step.process.pid, flush=True)
    time.sleep(120)
b.debug, b.fit, b.T = "", fit, Timer(print)
b.run()
"""
SLOW = """
import os, time
def here(what):
    open(os.path.join(os.path.dirname(__file__), what + str(os.getpid())), "w").close()
    time.sleep(120)
"""


@pytest.mark.parametrize("sig", [signal.SIGTERM, signal.SIGINT, signal.SIGKILL])
@pytest.mark.parametrize("at", ["find", "solve"])
def test_a_build_killed_in_its_fit_leaves_nothing_behind(tmp_path, sig, at):
    """The whole Build.run with stages of its own: the wire step is at work, in its workers or in the solve, when it ends."""
    (tmp_path / "slow.py").write_text(SLOW)
    lines = LINES.replace("return [dict(sum", "import slow; slow.here('at'); return [dict(sum") if at == "find" else LINES
    (tmp_path / "standin_lines.py").write_text(lines)
    (tmp_path / "standin_wires.py").write_text("import slow\ndef solve(*a): slow.here('at')\n")
    (tmp_path / "killed.py").write_text(KILLED)
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    shm = set(os.listdir("/dev/shm")) if os.path.isdir("/dev/shm") else set()
    env = dict(os.environ, PYTHONPATH=os.pathsep.join([here, str(tmp_path), os.environ.get("PYTHONPATH", "")]))
    p = subprocess.Popen([sys.executable, str(tmp_path / "killed.py"), str(tmp_path)], stdout=subprocess.PIPE,
                         stderr=subprocess.PIPE, text=True, start_new_session=True, env=env)
    try:
        fit = next((l for l in p.stdout if l.startswith("fit")), None)
        assert fit, p.stderr.read()[-300:]
        step = int(fit.split()[1])
        end = time.monotonic() + 40
        while not (at_work := [int(f.name[2:]) for f in tmp_path.glob("at[0-9]*")]):
            assert time.monotonic() < end and p.poll() is None
            time.sleep(0.1)
        os.killpg(p.pid, sig) if sig == signal.SIGINT else p.send_signal(sig)      # Ctrl+C goes to the whole group
        p.communicate(timeout=20)
        assert p.returncode in (-sig, 1)
        for pid in [step] + at_work:
            end = time.monotonic() + 10
            while running(pid):
                assert time.monotonic() < end, f"process {pid} lives on"
                time.sleep(0.1)
        assert not os.path.isdir("/dev/shm") or not {f for f in set(os.listdir("/dev/shm")) - shm if f.startswith("tmp")}
    finally:
        if p.poll() is None:
            os.killpg(p.pid, signal.SIGKILL)
