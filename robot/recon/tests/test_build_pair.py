"""The build's step between the two fixed cameras (Build.pair): what it records, and that a scan's record gives back the
poses the scan was built with."""
import json
from types import SimpleNamespace as NS

import numpy as np
import pytest
import torch

from teleop_recon import build as bd, evaluate, pair
from teleop_recon.calib_io import CamCal, Intr, apply_registration, registration_key, used_dict
from teleop_recon.geom import inv


def T(rot, mm):
    return pair._move(np.r_[rot, mm].astype(float), np.zeros(3))


def cams():
    I = Intr(K=[700, 700, 640, 360], dist=None, w=1280, h=720)
    return {c: CamCal(id=c, kind="femto", color=I, depth=I, T_color_depth=T((6, 0, 0), (30, 0, 0)), T_base_color=X,
                      T_base_depth_=D, checks={"arm_outline_px": {"value": v}})
            for c, X, D, v in (("left", T((10, 100, 0), (-140, 200, 300)), T((16, 100, 0), (-140, 230, 300)), 3.3),
                               ("right", T((0, -100, 20), (550, -400, 300)), None, 2.8))}


FOUND = dict(accept=True, status="corrected", why="3.93 deg", T_correction=T((3, -2, 1.5), (12, -9, 15)),
             pivot=[0.3, 0.0, -0.15], rotation_deg=3.9, shift_mm=21.2, inliers=50, points=np.zeros((3, 3)))


DECIDE, rg_limit = bd.rg.decide, bd.rg.MAX_ROT_DEG


@pytest.fixture
def build(tmp_path, monkeypatch):
    """A Build with two cameras and no pictures; the measurement and the depth's tilt are given."""
    calib = tmp_path / "calib.json"
    calib.write_text(json.dumps(dict(format="x", cameras={c: dict(streams=dict(
        color=dict(pose=dict(frame="base", T_base_cam=0)), depth={})) for c in cams()})))
    monkeypatch.setattr(bd.rg, "refine", lambda *a: (T((0.6, 0.3, 0), (0, 0, 4)), dict(steps=["support plane"])))
    monkeypatch.setattr(bd.rg, "decide", lambda *a, **k: (True, "0.67 deg"))
    monkeypatch.setattr(bd.rg, "residual", lambda *a: (0.004, 0.9))

    def make(found=FOUND, **kw):
        b = bd.Build([], str(calib), None, log=lambda *a: None, **kw)
        b.rig = NS(cameras=cams(), meta={})
        b.frames = [NS(cam=c, fixed=True, depth_t=[0], color_t=[0]) for c in b.rig.cameras.values()]
        b.plate = {c: dict(T=k.T_color_base()) for c, k in b.rig.cameras.items()}
        b.pair_outline = lambda fixed, moved=None: None
        b.static_cloud = lambda cid: (np.zeros((2000, 3)), None)
        b.asked = []
        b.measure_pair = lambda fixed, **kw: b.asked.append(kw) or dict(found)
        return b
    return make


def poses(b):
    return {(c, k): M for c, cam in b.rig.cameras.items() for k, M in (("colour", cam.T_base_color), ("depth", inv(cam.T_depth_base())))}


def same(a, b, tol=1e-12):
    return all(np.abs(a[k] - b[k]).max() < tol for k in a)


def test_the_scans_record_gives_back_the_poses_used(build):
    b = build()
    old = poses(b)
    b.pair()
    half = poses(b)
    b.register()
    reg = json.loads(json.dumps(b.registration, default=bd._json_default))
    assert set(reg) == {"pair", "left", "right"} and "points" not in reg["pair"]
    again = build()
    again.apply_registration(dict(sorted(reg.items())))         # whatever the order in the file
    assert same(poses(again), poses(b))
    assert same({c: b.plate[c]["T"] for c in b.plate}, {c: k.T_color_base() for c, k in b.rig.cameras.items()})
    # the correction is the two halves together, depth with colour; then only the depths move, and by equal parts
    C = FOUND["T_correction"]
    for k in ("colour", "depth"):
        assert np.abs(inv(half["left", k]) @ half["right", k] - inv(old["left", k]) @ C @ old["right", k]).max() < 1e-7
        assert not np.allclose(half["left", k], old["left", k]) and not np.allclose(half["right", k], old["right", k])
    new = poses(b)
    assert same({c: new[c, "colour"] for c in cams()}, {c: half[c, "colour"] for c in cams()})
    turn = [pair._angle(new[c, "depth"] @ inv(half[c, "depth"])) for c in cams()]
    assert turn == pytest.approx([0.335, 0.335], abs=0.01)
    used = used_dict(b.calib_path, b.rig)["cameras"]
    assert same(new, {(c, k): np.array(used[c]["streams"][s]["pose"]["T_base_cam"]) for c in used
                      for k, s in (("colour", "color"), ("depth", "depth"))}, 1e-7)


@pytest.mark.parametrize("status", ("refused", "agree", "uncertain"))
def test_a_pair_not_corrected_is_as_before_the_step(build, status):
    b, before = build(dict(FOUND, accept=False, status=status, why="because")), build()
    old = poses(b)
    b.pair()
    assert same(poses(b), old) and b.scores["pair"]["status"] == status and b.scores["pair"]["why"] == "because"
    assert any("because" in n for n in b.calib_notes)           # in the scan's own record
    b.register()
    before.register()
    assert same(poses(b), poses(before)) and set(b.registration) == {"pair", "left"}
    assert b.registration["left"] == before.registration["left"]


@pytest.mark.parametrize("status, deg, whole", (("refused", 4, True), ("refused", 2, False), ("refused", 7, False), ("agree", 4, False),
                                                ("uncertain", 4, False)))
def test_clouds_too_far_apart_for_the_depth_alone_move_the_whole_cameras(build, monkeypatch, status, deg, whole):
    """Only where the pictures gave no answer, and no further than an answer of theirs may go."""
    b, C = build(dict(FOUND, accept=False, status=status, why="6 matches")), T((deg, 0, 0), (0, 0, 9))
    monkeypatch.setattr(bd.rg, "refine", lambda *a: (C, dict(steps=["support plane"], plane=dict(tilt_deg=deg, height_mm=9))))
    monkeypatch.setattr(bd.rg, "decide", DECIDE)
    monkeypatch.setattr(bd.rg, "support_plane", lambda X: ("n", "d", "in"))
    gaps = [(0.004, 0.9), (0.009, 0.7)]
    monkeypatch.setattr(bd.rg, "residual", lambda *a: gaps.pop())
    b.pair()
    old = poses(b)
    b.register()
    now, r = poses(b), json.loads(json.dumps(b.registration, default=bd._json_default))
    for k in ("colour", "depth"):
        moved = inv(now["left", k]) @ now["right", k] - inv(old["left", k]) @ old["right", k]
        ref, cid = r[next(c for c in r if c != "pair")]["reference"], next(c for c in r if c != "pair")
        asked = inv(old[ref, k]) @ C @ old[cid, k]
        if whole:
            assert np.abs(inv(now[ref, k]) @ now[cid, k] - asked).max() < 1e-7, k
            assert not np.allclose(now["left", k], old["left", k]) and not np.allclose(now["right", k], old["right", k])
        elif k == "colour" or deg > rg_limit:
            assert np.abs(moved).max() < 1e-12, k
        else:                                                   # as before: a small one is the depth's alone
            assert np.abs(inv(now[ref, k]) @ now[cid, k] - asked).max() < 1e-7
    assert b.scores["pair"]["status"] == r["pair"]["status"] == ("corrected" if whole else status)
    assert bool(b.tables) == (not whole and deg > rg_limit)     # the objects are then looked for with each camera's own table
    again = build()
    again.apply_registration(r)                                 # the scan's record gives the poses back
    assert same(poses(again), now)


REFUSED = dict(FOUND, accept=False, status="refused", why="6 matches", inliers=6)


@pytest.fixture
def by_arm(build, monkeypatch):
    """by_arm(C, tilt, why): a build whose own pictures tell nothing and whose arm camera's say C is between the two, the clouds then
    another tilt; both about the scene's middle, the origin. apart: how far apart (mm) the two put the same things as seen from
    the arm, before and once moved; tied: with so many pictures of each."""
    def make(C=np.eye(4), tilt=np.eye(4), why=None, found=REFUSED, pictures=True, apart=(23, 4), tied=(90, 60), outline=None, **kw):
        b = build(found, **kw)
        b.pair_outline = lambda fixed, moved=None: outline and dict(zip(fixed, outline))
        b.arm_pictures, b.arm_plates, b.calls = object() if pictures else None, lambda plane, depth, moved=None: moved, []
        ref = bd.rg.reference(b.rig.cameras)
        cid = next(c for c in b.rig.cameras if c != ref)
        M = pair.split(C, 0.5, np.zeros(3))

        def line_up(plane, pics, plates, free=False):
            b.calls.append(free)
            if free:
                return dict(why=why, moves={ref: M[0], cid: M[1]})
            mm = apart[plates is not None]
            return dict(why=None if mm < 15 else "contradict", scores=dict(tied_to=dict(zip((ref, cid), tied)), fixed_apart_mm=mm))
        monkeypatch.setattr(bd.armplace, "line_up", line_up)
        monkeypatch.setattr(bd.rg, "support_plane", lambda X: (np.array([0, 0, 1.0]), 0.19, None))
        monkeypatch.setattr(bd.rg, "plane_align", lambda a, c: (tilt, {}))
        monkeypatch.setattr(bd.rg, "decide", lambda *a, **k: (False, "no"))
        b.kept = (b.pair(), dict(b.registration["pair"]))[1]
        return b, ref, cid
    return make


def in_stages(b, monkeypatch, apart=23, lined_up=True):
    """The build's stages from pair() to the keyframes, where it stops; apart: what "arm depth" measures with the places it first
    gets. What each stage did, in order."""
    did, first = [], []

    def arm_depth():
        did.append("arm depth")
        far = apart if not first else 4
        first.append(1)
        b.scores["arm_depth"] = dict(state="joined" if far <= 15 else "left out", fixed_apart_mm=far)
        if far > 15:
            b.calib_notes.append(f"{bd.ARM_UNUSED}: the fixed cameras contradict each other")
    register = b.register
    for name in ("load", "arm_begin", "plates", "pair"):        # (pair() has been)
        monkeypatch.setattr(b, name, lambda: None)
    monkeypatch.setattr(b, "register", lambda: (did.append("register"), register())[1])
    monkeypatch.setattr(b, "fuse", lambda: did.append("fuse"))
    monkeypatch.setattr(b, "add_arm_depth", arm_depth)
    monkeypatch.setattr(b, "arm_frames", lambda: [0] * lined_up)
    monkeypatch.setattr(b, "keyframes", lambda: 1 / 0)
    b.wires = False
    with pytest.raises(ZeroDivisionError):
        b.stages()
    b.sam_ahead.pool.shutdown()
    return did


ONCE = ["register", "fuse", "arm depth"]


@pytest.mark.parametrize("deg, mm, moved", [(3, 0, True), (0, 14, True), (1.1, 6, False), (0, 0, False), (9, 0, False), (0, 80, False)])
def test_the_arms_pictures_place_the_pair_only_where_they_ask_for_much(by_arm, deg, mm, moved):
    """Not within twice their own error (a file that is right stays), nor for more than a calibration is ever off."""
    C, tilt = T((0, 0, deg), (mm, 0, 0)), T((0.3, 0, 0), (0, 0, 1))
    b, ref, cid = by_arm(C, tilt)
    old = poses(b)
    b.register()
    now, r = poses(b), json.loads(json.dumps(b.registration, default=bd._json_default))
    assert b.calls == [True] and b.scores["pair"]["status"] == ("corrected" if moved else "refused")
    if not moved:
        assert same(now, old)
        return
    Mr, Mc = pair.split(C, 0.5, np.zeros(3))
    for k in ("colour", "depth"):
        assert np.abs(inv(now[ref, k]) @ now[cid, k] - inv(old[ref, k]) @ inv(Mr) @ tilt @ Mc @ old[cid, k]).max() < 1e-7
        assert not np.allclose(now[ref, k], old[ref, k])
    again = by_arm()[0]
    again.apply_registration(r)                                 # the scan's record gives the poses back
    assert same(poses(again), now)


@pytest.mark.parametrize("what", ["one camera without shared points", "no pictures", "fails", "agree", "corrected"])
def test_the_arms_pictures_are_no_help_or_not_asked(by_arm, monkeypatch, what):
    C, asked = T((3, 0, 0), (0, 0, 9)), what in ("one camera without shared points", "fails")
    b, *_ = by_arm(C, why=what if asked else None, pictures=what != "no pictures",
                   found=dict(FOUND, accept=what == "corrected", status=what) if what in ("agree", "corrected") else REFUSED)
    if what == "fails":
        monkeypatch.setattr(bd.armplace, "line_up", lambda *a, free: b.calls.append(free) or 1 / 0)
    old, logs = poses(b), []
    b.log = logs.append
    b.register()
    assert same(poses(b), old) and b.calls == [True] * asked
    assert any("ZeroDivision" in w for w in b.warnings) == (what == "fails")
    assert any(what in x for x in logs) == (what in ("no pictures", "one camera without shared points"))


@pytest.mark.parametrize("was, now, moved", [((1, 0.5), (5.6, 3.3), False), ((20, 3.9), (10.9, 1.2), True), ((1.4, 1.6), (1.2, 2.9), True),
                                             ((None, 1), (5.6, 1), False), ((1, 1), (None, 1), True)])
def test_the_arms_outline_speaks_against_the_arms_pictures(by_arm, was, now, moved):
    """What it asks for is not done where a camera then sees the arm's outline further off than before, and too far."""
    b, ref, cid = by_arm(T((3, 0, 0), (0, 0, 9)))
    b.pair_outline = lambda fixed, M=None: dict(zip(fixed, now if M is None or len(M) else was))
    old = poses(b)
    b.register()
    assert same(poses(b), old) != moved


@pytest.mark.parametrize("text, goes_on", [
    ("linalg.eigh: The algorithm failed to converge because the input matrix is ill-conditioned", True),
    ("cusolver error: CUSOLVER_STATUS_INTERNAL_ERROR, when calling `cusolverDnCreate(handle)`", False)])
def test_a_solver_that_fails_says_nothing_of_the_pair(by_arm, monkeypatch, text, goes_on):
    """No solution is no answer, and no reason to lose the scan. An error of the card itself goes up: the build is then
    repeated once in a new process (build_cli), which beats a scan with the cameras left wrong."""
    b, ref, cid = by_arm(T((3, 0, 0), (0, 0, 9)))

    def fail(*a, **k):
        raise RuntimeError(text)
    monkeypatch.setattr(bd.armplace, "line_up", fail)
    old = poses(b)
    if goes_on:
        b.register()
        assert b.scores["pair"]["status"] == "refused" and any(text in str(w) for w in b.warnings)
    else:
        with pytest.raises(RuntimeError, match="cusolver"):
            b.register()
    assert same(poses(b), old)


UNCERTAIN = dict(FOUND, accept=False, status="uncertain", why="only the depth asks for it")
AGREE = dict(UNCERTAIN, status="agree")
FAR_OFF, TURN = (15.2, 8.5), T((2, 0, -1), (12, 0, 5))


@pytest.fixture
def depth_tilts(monkeypatch):
    """register() moves a depth stream too: the question has to be asked from before that."""
    def on():
        monkeypatch.setattr(bd.rg, "decide", lambda *a, **k: (True, "0.67 deg"))
    return on


@pytest.mark.parametrize("found, outline", [(UNCERTAIN, None), (AGREE, None), (FOUND, FAR_OFF)])
def test_two_that_contradict_each_other_go_where_the_arms_pictures_say(by_arm, monkeypatch, tmp_path, depth_tilts, found, outline):
    """... also when pair() has moved them already. The record then holds the whole way from the calibration's places, so that
    neither the scan's reader nor a re-scan applies half of it, or any of it twice."""
    kw = dict(found=found, outline=outline, pair_dir=str(tmp_path / "pairs"))
    b, ref, cid = by_arm(TURN, debug_dir=str(tmp_path), **kw)
    old = poses(b)
    depth_tilts()
    assert in_stages(b, monkeypatch) == 2 * ONCE and b.calls == [True, False]
    now, r = poses(b), json.loads(json.dumps(b.registration, default=bd._json_default))
    assert r["pair"]["by_arm"] and b.scores["pair"]["status"] == "corrected"
    assert np.abs(inv(now[ref, "colour"]) @ now[cid, "colour"] - inv(old[ref, "colour"]) @ TURN @ old[cid, "colour"]).max() < 1e-7
    assert same({c: b.plate[c]["T"] for c in b.plate}, {c: k.T_color_base() for c, k in b.rig.cameras.items()})
    untouched = by_arm()[0]
    untouched.rig.cameras = cams()
    apply_registration(untouched.rig.cameras, r)                # both the pair's way and, once, the depth streams' after it
    assert same(poses(untouched), now, 1e-6)
    used = json.loads((tmp_path / "calib-used.json").read_text())["cameras"]
    assert same(now, {(c, k): np.array(used[c]["streams"][s]["pose"]["T_base_cam"]) for c in used
                      for k, s in (("colour", "color"), ("depth", "depth"))}, 1e-7)
    way = pair._angle(np.array(r["pair"]["moves"][ref]).T @ np.array(r["pair"]["moves"][cid]))
    assert r["pair"]["rotation_deg"] == pytest.approx(way, abs=0.01)
    notes = [n for n in b.calib_notes if "fixed cameras" in n]
    assert len(notes) == 1 and "23 mm apart, and 4 mm once moved" in notes[0]
    rescan = by_arm(pictures=False, **kw)[0]
    depth_tilts()
    rescan.register()
    assert rescan.kept["reused"] and rescan.calls == [] and same(poses(rescan), now, 1e-12)


@pytest.mark.parametrize("found, how, calls", [
    (UNCERTAIN, dict(why="too few points"), [True]),
    (UNCERTAIN, dict(apart=(23, 16)), [True, False]),           # still one
    (UNCERTAIN, dict(apart=(23, 12)), [True, False]),           # ... or not much less of one
    (UNCERTAIN, dict(tied=(90, 3)), [True, False]),             # one alone agrees with itself
    (UNCERTAIN, dict(C=T((0, 0, 1), (5, 0, 0))), [True]),       # within twice its own error
    (FOUND, dict(C=T((-3, 2, -1.5), (0, 0, 0))), [True])])      # with pair()'s own more than a calibration is ever off
def test_an_answer_that_is_not_taken_changes_nothing(by_arm, monkeypatch, depth_tilts, found, how, calls):
    after = []
    for asks in (True, False):
        b, *_ = by_arm(**{"C": TURN, "found": found, **how})
        depth_tilts()
        if not asks:
            monkeypatch.setattr(b, "pair_contradicted", lambda: False)
        assert in_stages(b, monkeypatch) == ONCE and b.calls == calls * asks and not b.warnings
        after.append((poses(b), json.dumps([b.registration, b.scores, b.calib_notes], default=bd._json_default)))
    assert same(after[0][0], after[1][0], 1e-15) and after[0][1] == after[1][1]


@pytest.mark.parametrize("found, how, stages, did", [
    (UNCERTAIN, {}, dict(apart=15), ONCE), (FOUND, dict(outline=FAR_OFF), dict(apart=11), ONCE), (AGREE, {}, dict(apart=4), ONCE),
    (UNCERTAIN, dict(pictures=False), {}, ONCE),
    (UNCERTAIN, dict(outline=FAR_OFF), dict(lined_up=False), ONCE[:2])])     # without the arm's depth it is not known here
def test_where_no_contradiction_was_found_nothing_is_asked(by_arm, monkeypatch, found, how, stages, did):
    b, *_ = by_arm(TURN, found=found, **how)
    asked = []
    for name in ("pair_again", "pair_by_arm", "arm_plates"):
        monkeypatch.setattr(b, name, lambda *a, **k: asked.append(a))
    assert in_stages(b, monkeypatch, **stages) == did and not asked and not b.calls


def test_a_refused_pair_was_asked_already(by_arm, monkeypatch):
    b, *_ = by_arm(TURN, why="too few points")
    assert in_stages(b, monkeypatch) == ONCE and b.calls == [True]


def test_the_outlines_warning_goes_when_it_is_no_longer_so(by_arm, monkeypatch):
    b, *_ = by_arm(TURN, found=FOUND, outline=FAR_OFF)
    b.warnings = [f"[pair] {bd.PAIR_OFF} (15 px)", "[pair] another", "[depth] this"]
    in_stages(b, monkeypatch)
    assert b.warnings == ["[pair] another", "[depth] this"]


def test_plates_are_drawn_as_if_moved(build, monkeypatch):
    """... with their depth, from where the camera then stands."""
    monkeypatch.setattr(bd.armfix, "Plate", lambda p, view, med, inside: (p["T"], view.T))
    b = build()
    depth = lambda: {c: (bd.PinView(c, c, np.eye(3), k.T_depth_base(), 4, 4), None) for c, k in b.rig.cameras.items()}
    M = dict(zip(b.rig.cameras, pair.split(TURN, 0.5, np.zeros(3))))
    seen, told = b.arm_plates((0, 0), depth(), M), b.arm_plates((0, 0), depth())
    b.apply_registration({"pair": dict(applied=True, moves={c: m.tolist() for c, m in M.items()})})
    now = b.arm_plates((0, 0), depth())
    assert all(np.allclose(seen[c], now[c], atol=1e-12) and not np.allclose(told[c], now[c]) for c in M)


def test_an_outline_is_looked_at_as_if_moved(build, monkeypatch):
    """... and that is what it is once the camera is moved so; looking warns of nothing."""
    monkeypatch.setattr(evaluate, "robot_render", lambda rr, q, T, K, w, h: (None, T, None))
    monkeypatch.setattr(evaluate, "arm_edge", lambda T, im: 100 * abs(T[0, 3]))
    b = build()
    del b.pair_outline
    b.rr = None
    for cf in b.frames:
        cf.color_t, cf.qc, cf.color = np.arange(20), np.zeros((20, 5)), lambda idx: [None] * len(idx)
    ids = list(b.rig.cameras)
    M = dict(zip(ids, pair.split(T((3, 0, 0), (50, 20, 9)), 0.5, np.zeros(3))))
    told, seen = b.pair_outline(ids, {}), b.pair_outline(ids, M)
    assert not b.warnings
    b.apply_registration({"pair": dict(applied=True, moves={c: m.tolist() for c, m in M.items()})})
    assert b.pair_outline(ids) == seen != told


def test_a_rescan_has_the_places_the_arms_pictures_told(by_arm, tmp_path):
    """... to the last digit; a full scan asks anew, and what is measured counts more, whichever comes first."""
    kw, C = dict(pair_dir=str(tmp_path / "pairs")), T((3.123, 0, 0), (0, 0, 9.87))

    def scan(**k):
        b = by_arm(**kw, **k)[0]
        b.register()
        return b
    full, rescan = scan(C=C), scan(pictures=False)
    assert rescan.kept["reused"] and rescan.calls == [] and full.scores["pair"]["status"] == "corrected"
    assert all((poses(rescan)[k] == M).all() for k, M in poses(full).items())
    anew = scan(C=T((-4, 0, 0), (0, 0, 0)))                     # a full scan: neither the kept answer nor its place
    assert anew.calls == [True] and not anew.kept["reused"] and not same(poses(anew), poses(full), 1e-3)
    assert same(poses(scan(pictures=False)), poses(anew), 1e-15)
    nothing = scan()                                            # ... and one that is told nothing leaves nothing
    assert same(poses(scan(C=C, pictures=False)), poses(nothing), 1e-15)
    scan(C=C)
    measured = scan(found=FOUND)                                # replaces it, for full scans too
    for pictures in (True, False):
        later = scan(C=C, pictures=pictures)
        assert later.kept["reused"] and later.calls == [] and same(poses(later), poses(measured), 1e-15)


def test_a_scan_from_before_the_step_is_read(build):
    M = T((0.5, 0, 0), (0, 0, 3))
    b = build()
    old = poses(b)
    b.apply_registration({"left": dict(applied=True, stream="depth", T_correction=M.tolist()),
                          "right": dict(applied=False, stream="depth", T_correction=M.tolist())})
    new = poses(b)
    assert np.allclose(new["left", "depth"], M @ old["left", "depth"])
    assert all(np.allclose(new[k], old[k]) for k in old if k != ("left", "depth"))


def test_a_rescan_uses_what_the_first_scan_found(build, tmp_path):
    first = build(pair_dir=str(tmp_path / "pairs"))
    first.pair()
    later = build(dict(FOUND, T_correction=T((1, 1, 1), (0, 0, 0))), pair_dir=str(tmp_path / "pairs"))
    later.pair()
    assert same(poses(later), poses(first)) and later.scores["pair"]["reused"]
    assert later.asked == [dict(frames=bd.PAIR_MIN_FRAMES, rounds=pair.CHECK_ROUNDS)]      # only a look whether a camera moved
    with open(first.calib_path, "a") as f:                      # another calibration: measured again
        f.write("\n")
    other = build(pair_dir=str(tmp_path / "pairs"))
    other.pair()
    assert other.asked and not other.scores["pair"]["reused"]


@pytest.mark.parametrize("seen, warns", [
    (dict(status="agree", rotation_deg=0.6, shift_mm=4.0), False), (dict(status="corrected", rotation_deg=2.6, shift_mm=4.0), True),
    (dict(status="uncertain", rotation_deg=0.3, shift_mm=30.0), True), (dict(status="refused", rotation_deg=None, shift_mm=None), None),
    (dict(status="refused", rotation_deg=3.0, shift_mm=5.0, inliers=50, inlier_share=0.8, leave_out_deg=2.6, leave_out_mm=2), True),
    (dict(status="refused", rotation_deg=3.0, shift_mm=5.0, inliers=9, inlier_share=0.8, leave_out_deg=2.6, leave_out_mm=2), None),
    (dict(status="corrected", rotation_deg=2.6, shift_mm=4.0, inliers=12), None)])      # by the tables' tilt: too few to tell
def test_a_rescan_notices_a_moved_camera(build, tmp_path, seen, warns):
    first = build(pair_dir=str(tmp_path / "pairs"))
    first.pair()
    later = build(dict(dict(why="w", inliers=50), **seen), pair_dir=str(tmp_path / "pairs"))
    later.pair()
    assert same(poses(later), poses(first))                     # it never switches by itself
    assert any("moved" in w for w in later.warnings) == bool(warns)
    assert ("unknown" in later.registration["pair"]["moved_since"]) == (warns is None)


@pytest.mark.parametrize("status", ("refused", "uncertain"))
def test_only_an_answer_is_kept(build, tmp_path, status):
    build(dict(FOUND, accept=False, status=status), pair_dir=str(tmp_path / "pairs")).pair()
    later = build(pair_dir=str(tmp_path / "pairs"))
    later.pair()
    assert later.scores["pair"] == dict(status="corrected", why=FOUND["why"], reused=False)


def test_another_versions_result_is_not_used(build, tmp_path, monkeypatch):
    build(pair_dir=str(tmp_path / "pairs")).pair()
    monkeypatch.setattr(pair, "VERSION", pair.VERSION + 1)
    later = build(pair_dir=str(tmp_path / "pairs"))
    later.pair()
    assert not later.scores["pair"]["reused"]


def test_a_failing_measurement_does_not_stop_the_build(build, tmp_path):
    b = build(pair_dir=str(tmp_path / "pairs"))
    old = poses(b)

    def fail(fixed):
        raise IndexError("odd frames")
    b.measure_pair = fail
    b.pair()
    assert same(poses(b), old) and b.scores["pair"]["status"] == "refused" and "odd frames" in b.scores["pair"]["why"]
    assert b.warnings and not (tmp_path / "pairs").exists()


def test_a_folder_that_cannot_be_written_does_not_stop_the_build(build, tmp_path):
    (tmp_path / "file").write_text("")
    b = build(pair_dir=str(tmp_path / "file" / "pairs"))
    b.pair()
    assert b.registration["pair"]["applied"] and any("not kept" in w for w in b.warnings)


def test_the_poses_used_are_exact_and_corrected_once(build):
    b = build()
    for cam in b.rig.cameras.values():                          # a file's rounding
        cam.T_base_color = cam.T_base_color.round(4)
    b.pair()
    b.register()
    used = used_dict(b.calib_path, b.rig, b.registration)["cameras"]
    for c in used.values():
        for s in c["streams"].values():
            R = np.array(s["pose"]["T_base_cam"])[:3, :3]
            assert np.abs(R @ R.T - np.eye(3)).max() < 1e-12
    reg = json.loads(json.dumps(b.registration, default=bd._json_default))
    old = poses(b)
    for c, cam in b.rig.cameras.items():
        cam.corrected_by = used[c]["corrected_by"]
    assert apply_registration(b.rig.cameras, reg) == [] and same(poses(b), old)     # this scan's own: in them already
    reg["left"]["applied"] = False
    assert registration_key(reg) != used["left"]["corrected_by"]                    # another scan's: applied
    assert apply_registration(b.rig.cameras, reg) == ["left", "right"]


def test_the_arms_outline_is_checked_after_a_correction(build, monkeypatch):
    monkeypatch.setattr(evaluate, "robot_render", lambda rr, q, T, K, w, h: (None, T, None))
    monkeypatch.setattr(evaluate, "arm_edge", lambda T, im: im)
    for px, warns in ((3.0, False), (5.0, True)):
        b = build()
        del b.pair_outline
        b.rr = None
        for cf in b.frames:
            cf.color_t, cf.qc, cf.color = np.arange(20), np.zeros((20, 5)), lambda idx, px=px: [px] * len(idx)
        b.pair()
        assert b.registration["pair"]["arm_outline_px"] == dict(left=px, right=px)
        assert any("outline" in w for w in b.warnings) == warns


def test_only_the_colour_frames_a_rescan_streams_are_read(build, monkeypatch):
    """A re-scan reaches measure_pair with a kept result and without one, and its still holds only the plate's colour
    frames: measured on the whole still of 70 it reads the very same ones."""
    monkeypatch.setattr(pair, "measure", lambda a, b, **kw: dict(status="refused", why="", way=3))
    monkeypatch.setattr(bd.dp, "process", lambda raw, *a, **k: (torch.ones(len(raw), 2, 2), None))
    streamed = bd.plate_index(70)
    assert len(streamed) == bd.PLATE_FRAMES
    for frames in (bd.PAIR_FRAMES, bd.PAIR_MIN_FRAMES):
        read = []
        for kept in (np.arange(70), streamed):                  # every colour frame there, only the streamed ones
            b = build()
            del b.measure_pair
            got = []
            for cf in b.frames:
                cf.rec, cf.color_t, cf.depth_t, cf.t_color_used = "still", kept * 0.1, np.arange(70) * 0.1, 0.0
                cf.qc, cf.qd = np.zeros((len(kept), 5)), np.zeros((70, 5))
                cf.color = lambda i, kept=kept: got.append(kept[i].tolist()) or [np.zeros((2, 2, 3), np.uint8)] * len(i)
                cf.raw_depth, cf.soft_filter_on = (lambda i: i), True
                cf.rect, cf.crect = NS(K=np.eye(3)), NS(inside=None)
            b.measure_pair(["left", "right"], frames=frames)
            assert len(got) == 2 and all(len(g) == frames and set(g) <= set(streamed) for g in got)
            read.append(got)
        assert read[0] == read[1]


@pytest.mark.parametrize("fx, today, wide, used", [(200.0, 2, 0, "wide"), (200.0, 2, 2, "today"), (200.0, 0, 0, "today"),
                                                   (200.0, 3, 3, "today"), (400.0, 2, 0, "today")])
def test_the_wide_modes_filter_only_for_a_more_direct_answer(build, monkeypatch, fx, today, wide, used):
    monkeypatch.setattr(bd.dp, "process", lambda raw, *a, fx: (torch.full((len(raw), 2, 2), fx), None))
    asked = []

    def measure(a, b, better=3, **kw):
        asked.append((float(a["depth"][0, 0]), better))
        return dict(status="used", why="", **(dict(way=today, by="today") if asked[-1][0] == bd.NARROW_FX else dict(way=wide, by="wide")))
    monkeypatch.setattr(pair, "measure", measure)
    b = build()
    del b.measure_pair
    for cf in b.frames:
        cf.rec, cf.color_t, cf.depth_t, cf.t_color_used = "still", np.arange(70) * 0.1, np.arange(70) * 0.1, 0.0
        cf.qc, cf.qd = np.zeros((70, 5)), np.zeros((70, 5))
        cf.color = lambda i: [np.zeros((2, 2, 3), np.uint8)] * len(i)
        cf.raw_depth, cf.soft_filter_on = (lambda i: i), True
        cf.rect, cf.crect = NS(K=np.diag([fx, fx, 1.0])), NS(inside=None)
    r = b.measure_pair(["left", "right"])
    assert r["by"] == used and "way" not in r
    assert asked == [(bd.NARROW_FX, 3)] + [(fx, today)] * (fx < bd.WIDE_FX and today > 0)      # no time for ways that can't win


def test_the_longest_still_time():
    t = np.arange(30) * 0.2
    q = np.zeros((30, 6))
    q[:8, 1] = np.arange(8)                                     # moves, stands from 1.4 to 4.0 s, moves again
    q[7:, 1] = 7
    q[21:, 0] = np.arange(1, 10) * 3
    order = np.random.default_rng(0).permutation(30)
    assert pair.longest_still(t[order], q[order], 0.5) == pytest.approx((1.4, 4.0))
