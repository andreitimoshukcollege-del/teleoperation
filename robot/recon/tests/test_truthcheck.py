"""truthcheck: faults put into made-up scans of a scene with exact truth come out as what they are, and as nothing else."""
import json

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from teleop_recon import meshcheck as mc, scan_file, truthcheck as tc
from teleop_recon.geom import apply, inv, look_at

TABLE = -0.197
PNG = scan_file.png_bytes(1, 1, 3, b"\x80\x80\x80")
K = np.array([[380.0, 0, 319.5], [0, 380.0, 287.5], [0, 0, 1]])
# both cameras stand on the robot's side: nobody sees what faces away from it (+x)
EYES = dict(left=inv(look_at(np.array([-0.35, 0.65, 0.75]), [0.3, 0, TABLE])), right=inv(look_at(np.array([-0.35, -0.65, 0.75]), [0.3, 0, TABLE])))


@pytest.fixture(autouse=True)
def fewer_samples(monkeypatch):
    monkeypatch.setattr(mc, "SAMPLES", 4000)


# ------------------------------------------------------------------------------------------------- shapes, mm, foot at z = 0
def grid(size, z=0.0, n=16):
    """A box with n x n squares a side, so that it can be dented."""
    V, F = [], []
    a = np.linspace(-0.5, 0.5, n + 1)
    for ax in range(3):
        for s in (-0.5, 0.5):
            u, v = np.meshgrid(a, a, indexing="ij")
            P = np.insert(np.stack([u.ravel(), v.ravel()], 1), ax, s, axis=1)
            i = (np.arange(n)[:, None] * (n + 1) + np.arange(n)).ravel()
            q = np.vstack([np.c_[i, i + n + 1, i + n + 2], np.c_[i, i + n + 2, i + 1]])
            F.append((q if (s > 0) == (ax != 1) else q[:, ::-1]) + sum(map(len, V)))
            V.append(P)
    return np.vstack(V) * size + [0, 0, size[2] / 2 + z], np.vstack(F)


def lathe(profile, n=64):
    """A closed outline [(radius, height)] from the axis back to the axis, turned about it, counter-clockwise in (r, z)."""
    p, w = np.asarray(profile, float), np.arange(n) * 2 * np.pi / n
    V = np.stack([p[:, None, 0] * np.cos(w), p[:, None, 0] * np.sin(w), np.repeat(p[:, None, 1], n, 1)], -1).reshape(-1, 3)
    i, j = np.meshgrid(np.arange(len(p) - 1) * n, np.arange(n), indexing="ij")
    a, b = (i + j).ravel(), (i + (j + 1) % n).ravel()
    return V, np.vstack([np.c_[a, b, b + n], np.c_[a, b + n, a + n]])


def can(r=33, h=90):
    return lathe([(0, 0), (r, 0), (r, h), (0, h)])


def join(*m):
    off = np.cumsum([0] + [len(V) for V, _ in m])
    return np.vstack([V for V, _ in m]), np.vstack([F + o for (_, F), o in zip(m, off)])


def mug(filled=False):
    inner = [(0, 95)] if filled else [(36, 95), (36, 6), (0, 6)]
    return join(lathe([(0, 0), (40, 0), (40, 95)] + inner), at(grid((22, 10, 50), 22), 49))


def at(m, x, y=0.0, yaw=0.0, z=0.0, tilt=0.0):
    R = Rotation.from_euler("xyz", [0, tilt, yaw], degrees=True).as_matrix()
    return m[0] @ R.T + [x, y, z], m[1]


SCENE = dict(book=at(grid((220, 150, 30)), 350, -250, 10), carton=at(grid((90, 60, 110)), 250, 0, 20), can=at(can(), 380, 60),
             mug=at(mug(), 230, 230, 40), cube=at(grid((45, 45, 45)), 450, 250, 15))


class Made:
    """A scene's truth and one scan of it, in the real files."""

    def __init__(self, folder, truth=SCENE, static=(), unfair=(), arm=None):
        self.dir, self.truth = folder, dict(truth)
        self.static = {"table": (grid((1200, 1400, 30), -30, 2), False), **dict(static)}
        t = folder / "truth"
        for sub, ms in (("objects", self.truth), ("static", {k: v[0] for k, v in self.static.items()})):
            (t / sub).mkdir(parents=True, exist_ok=True)
            for n, (V, F) in ms.items():
                np.savez(t / sub / f"{n}.npz", V=V / 1000 + [0, 0, TABLE], F=F)
        T = np.eye(4)
        T[2, 3] = TABLE
        d = dict(format="teleop-scan-truth", version=1, scene="made-01", set="made", table=dict(T_base=T.tolist(), outline_m=[[-.6, -.7], [.6, -.7], [.6, .7], [-.6, .7]]),
                 objects=[dict(name=n, **{"class": n.split("-")[0]}, mesh=f"objects/{n}.npz", fair=n not in unfair) for n in self.truth],
                 static=[dict(name=n, kind=n.split("-")[0], mesh=f"static/{n}.npz", within_reach=w) for n, (_, w) in self.static.items()],
                 cameras={c: dict(T_base_depth=E.tolist()) for c, E in EYES.items()})
        (t / "truth.json").write_text(json.dumps(d))
        if arm is not None:
            np.savez(t / "frames.npz", front_depth_T_base_cam=np.array(arm))

    def scan(self, objects, other=(), X=np.eye(4), tag="measured", physics=None, border=None):
        """objects: {part: mesh}; other: {part: (kind, mesh)}. X moves the scan and its cameras, in m. physics: a hull, mm. border: [(kind, from, to)] of the
        table as the scan describes it, mm."""
        parts, meta = [], {}
        for n, (kind, (V, F)) in {"support": ("support", grid((1250, 1450, 1), -1, 8)), **{n: ("object", m) for n, m in objects.items()}, **dict(other)}.items():
            V = apply(X, V / 1000 + [0, 0, TABLE])
            meta[n] = dict(kind=kind)
            if border is not None and kind == "support":
                meta[n]["outline"] = [dict(kind=k, **{e: apply(X, np.array([[*p, 0]]) / 1000 + [0, 0, TABLE])[0].tolist() for e, p in (("from", a), ("to", b))}) for k, a, b in border]
            parts.append(scan_file.Part(n, n, tag if n in dict(other) else "measured", V, np.tile([0, 0, 1.0], (len(V), 1)), np.zeros((len(V), 2)), F, texture_png=PNG))
        scan_file.save(str(self.dir / "scan.tscan"), scan_file.Scan("t", 1000, 1000, [], parts, manifest=dict(part_meta=meta, **({} if physics is None else dict(
            physics=dict(table=dict(pieces=[dict(hull=apply(X, np.asarray(physics) / 1000 + [0, 0, TABLE]).tolist())])))))))
        s = dict(width=640, height=576, K=[380, 380, 319.5, 287.5])
        cams = {c: dict(kind="femto", streams={k: dict(s, pose=dict(frame="base", T_base_cam=(X @ E).tolist())) for k in ("color", "depth")}) for c, E in EYES.items()}
        cams["wrist"] = dict(kind="dabai", streams={k: dict(s, pose=dict(frame="link", link="l", T_link_cam=np.eye(4).tolist())) for k in ("color", "depth")})
        (self.dir / "calib.json").write_text(json.dumps(dict(format="teleop-recon-calib", version=1, cameras=cams, **{"pass": True})))
        assert tc.main([str(self.dir / "scan.tscan"), "--truth", str(self.dir / "truth"), "--json", str(self.dir / "o.json")]) == 0
        return json.loads((self.dir / "o.json").read_text())


def verdicts(res):
    return {r["name"]: r["faults"] for r in res["objects"]}


def only(name, *faults, scene=SCENE):
    return {n: list(faults) if n == name else [] for n in scene}


def clean(res):
    t = res["result"]
    return not (t["false_objects"] or t["static_as_object"] or t["doubles"] or t["false_static_cm2"])


@pytest.fixture
def made(tmp_path):
    return Made(tmp_path)


def test_a_perfect_copy_is_right_and_the_report_is_short(made, capsys):
    res = made.scan(SCENE)
    assert verdicts(res) == only(None) and clean(res) and res["result"]["right"] == res["result"]["fair"] == 5
    out = capsys.readouterr().out.strip().split("\n")
    assert len(out) <= 40 and out[-1].startswith("RESULT ") and json.loads(out[-1][7:])["right"] == 5
    assert abs(res["table"]["height_mm"]) < 0.1 and res["table"]["tilt_deg"] < 0.01 and res["table"]["has"] > 0.99


def test_one_left_out_is_missing(made):
    res = made.scan({n: m for n, m in SCENE.items() if n != "can"})
    assert verdicts(res) == only("can", "missing") and clean(res)
    assert res["objects"][2]["surface_is_in"] == {}


def test_a_missing_object_names_the_part_that_has_its_surface(made):
    res = made.scan({n: m for n, m in SCENE.items() if n != "can"}, dict(rest=("surroundings", SCENE["can"])))
    assert verdicts(res) == only("can", "missing") and list(res["objects"][2]["surface_is_in"]) == ["rest"]


def test_two_neighbours_in_one_part_are_both_joined(tmp_path):
    scene = dict(a=at(grid((60, 80, 70)), 300, 0), b=at(grid((60, 80, 50)), 362, 0), c=at(can(), 300, 250))
    res = Made(tmp_path, scene).scan(dict(ab=join(scene["a"], scene["b"]), c=scene["c"]))
    assert verdicts(res) == dict(a=["joined"], b=["joined"], c=[]) and clean(res)


@pytest.mark.parametrize("longer,faults", [(5, ["size"]), (2, [])])
def test_too_long(made, longer, faults):
    res = made.scan(dict(SCENE, carton=at(grid((90 + longer, 60, 110)), 250, 0, 20)))
    assert verdicts(res) == only("carton", *faults)
    assert res["objects"][1]["edges"]["L"]["error_mm"] == pytest.approx(longer, abs=0.1)


def test_a_long_edge_may_be_two_percent_off(made):
    assert verdicts(made.scan(dict(SCENE, book=at(grid((224, 150, 30)), 350, -250, 10)))) == only(None)


def test_an_end_that_nobody_saw_is_named(made):
    res = made.scan(dict(SCENE, carton=at(grid((100, 60, 110)), 250, 0, 20)))
    e = res["objects"][1]["edges"]
    assert verdicts(res) == only("carton", "size") and (e["L"]["ends_never_seen"], e["W"]["ends_never_seen"]) == (1, 0)


@pytest.mark.parametrize("name", ["cube", "book", "mug"])
def test_fifteen_millimetres_aside_is_a_wrong_place_and_only_that(made, name):
    V, F = SCENE[name]
    assert verdicts(made.scan(dict(SCENE, **{name: (V + [9, 12, 0], F)}))) == only(name, "place")


def test_turned_by_eight_degrees(made):
    res = made.scan(dict(SCENE, carton=at(grid((90, 60, 110)), 250, 0, 28)))
    assert verdicts(res) == only("carton", "yaw") and res["objects"][1]["yaw_deg"] == pytest.approx(-8, abs=0.5)


def test_a_turn_that_leaves_the_shape_as_it_is_is_no_error(made):
    res = made.scan(dict(SCENE, can=at(can(), 380, 60, 38), cube=at(grid((45, 45, 45)), 450, 250, 105), carton=at(grid((90, 60, 110)), 250, 0, 200)))
    assert verdicts(res) == only(None)
    assert [r["direction_repeats_deg"] for r in res["objects"]] == [180, 180, 0, 360, 90]


def test_a_handle_on_the_wrong_side_is_a_wrong_yaw(made):
    V, F = at(mug(), 0, 0, 40 + 90)
    assert "yaw" in verdicts(made.scan(dict(SCENE, mug=(V + [230, 230, 0], F))))["mug"]


def test_an_object_in_two_parts_is_in_pieces(made):
    halves = {f"half{s}": at((lambda m: (m[0] + [s * 55, 0, 0], m[1]))(grid((110, 150, 30))), 350, -250, 10) for s in (-1, 1)}
    res = made.scan(dict({n: m for n, m in SCENE.items() if n != "book"}, **halves))
    assert verdicts(res) == only("book", "pieces") and clean(res)


def test_a_part_where_nothing_is_is_false(made):
    res = made.scan(dict(SCENE, ghost=at(grid((50, 50, 60)), 150, -100)))
    assert verdicts(res) == only(None) and res["result"]["false_objects"] == 1 and res["surplus_parts"][0]["part"] == "ghost"


def test_a_second_copy_is_told_apart(made):
    V, F = SCENE["carton"]
    res = made.scan(dict(SCENE, copy=(V + [14, 0, 0], F)))
    assert verdicts(res) == only(None) and (res["result"]["doubles"], res["result"]["false_objects"]) == (1, 0)


def test_static_things(tmp_path):
    column = at(grid((100, 100, 500)), 100, -400)
    m = Made(tmp_path, static={"column-1": (column, True)})
    res = m.scan(SCENE, dict(wall=("obstacle", column)))
    assert verdicts(res) == only(None) and clean(res) and res["static"]["column-1"]["has"] > 0.99
    res = m.scan(dict(SCENE, thing=column))
    assert (res["result"]["static_as_object"], res["result"]["false_objects"]) == (1, 0) and res["static"]["column-1"]["has"] < 0.1


def test_an_invented_wall_is_false_static_surface(made):
    wall = at(grid((10, 400, 300)), 620, 0)
    res = made.scan(SCENE, dict(wall=("scene", wall)))
    assert verdicts(res) == only(None) and res["result"]["false_objects"] == 0
    assert res["false_static_cm2"] == pytest.approx(2 * (40 * 30 + 40 + 30) * 25 / 30, rel=0.12)       # the lowest 5 cm are near the table
    res = made.scan(SCENE, dict(wall=("scene", wall)), tag="completed")
    assert res["false_static_cm2"] == 0 and res["invented_apart_cm2"]["wall"] > 1500
    assert made.scan(SCENE, dict(wall=("scene", at(wall, 200))))["false_static_cm2"] == 0                # outside the reach


def test_a_move_of_the_scan_with_its_cameras_is_no_error(made):
    X = np.eye(4)
    X[:3, :3] = Rotation.from_rotvec(np.radians(3) * np.array([0.1, 0.2, 0.97])).as_matrix()
    X[:3, 3] = [0.012, -0.015, 0.006]
    res = made.scan(SCENE, X=X)
    at_table = np.array([0.3, 0, TABLE])
    assert verdicts(res) == only(None) and res["common_move"]["turn_deg"] == pytest.approx(3, abs=0.05)
    assert res["common_move"]["shift_mm"] == pytest.approx(1000 * np.linalg.norm(apply(inv(X), at_table[None])[0] - at_table), abs=0.5)


def test_a_book_on_a_book(tmp_path):
    scene = dict(lower=at(grid((220, 150, 14)), 330, 0, 5), upper=at(grid((210, 145, 14)), 330, 0, 12, 14))
    m = Made(tmp_path, scene)
    assert verdicts(m.scan(scene)) == dict(lower=[], upper=[])
    assert verdicts(m.scan(dict(lower=scene["lower"]))) == dict(lower=[], upper=["missing"])
    assert verdicts(m.scan(dict(one=join(scene["lower"], scene["upper"])))) == dict(lower=["joined"], upper=["joined"])


def test_a_filled_mug_has_a_wrong_surface(made):
    assert verdicts(made.scan(dict(SCENE, mug=at(mug(True), 230, 230, 40)))) == only("mug", "surface")


def test_a_seen_side_that_is_not_there_is_a_wrong_surface(made):
    V, F = SCENE["carton"]                              # all that the part has is right, but its front is open
    r = made.scan(dict(SCENE, carton=(V, F[512:])))["objects"][1]
    assert r["faults"] == ["surface"] and r["part_surface_near"] > 0.99 and r["seen_surface_near"] < 0.9


@pytest.mark.parametrize("side,faults", [(1, []), (-1, ["surface"])])
def test_a_dent_counts_by_who_saw_the_side(tmp_path, side, faults):
    scene = dict(block=at(grid((80, 120, 100)), 300, 0))
    V, F = scene["block"]
    dent = V.copy()
    dent[(np.abs(V[:, 0] - 300 - side * 40) < 0.1) & (np.abs(V[:, 1]) < 32) & (np.abs(V[:, 2] - 50) < 32), 0] -= side * 8
    res = Made(tmp_path, scene).scan(dict(block=(dent, F)))
    assert verdicts(res) == dict(block=faults)


def test_what_only_the_arm_saw_is_a_class_of_its_own(tmp_path):
    scene = dict(block=at(grid((80, 120, 100)), 300, 0))
    V, F = scene["block"]
    dent = V.copy()
    dent[(V[:, 0] > 339.9) & (np.abs(V[:, 1]) < 32) & (np.abs(V[:, 2] - 50) < 32), 0] -= 8
    arm = [inv(look_at(np.array([0.7, 0, 0.1]), [0.34, 0, TABLE + 0.05]))]
    res = Made(tmp_path, scene, arm=arm).scan(dict(block=(dent, F)))
    r = res["objects"][0]
    assert r["faults"] == ["surface"] and r["truth_to_scan"]["only_arm"]["p95_mm"] > 6 and r["truth_to_scan"]["femto"]["p95_mm"] < 2
    # the files of the truth may say it themselves, and then they are believed
    P, N = mc.sample(V, F, 4000)
    np.savez(tmp_path / "truth" / "surface.npz", **{"block/P": P / 1000 + [0, 0, TABLE], "block/seen": np.where(N[:, 0] > 0.9, 0, 1).astype(np.uint8)})
    r = Made(tmp_path, scene, arm=arm).scan(dict(block=(dent, F)))["objects"][0]
    assert r["faults"] == [] and r["truth_to_scan"]["only_arm"] is None


def test_an_unfair_object_is_not_counted_but_must_not_be_false(tmp_path):
    m = Made(tmp_path, unfair=("can",))
    t = m.scan({n: v for n, v in SCENE.items() if n != "can"})["result"]
    assert (t["right"], t["fair"], t["wrong"], t["not_fair"]["missing"], t["not_fair"]["wrong"]) == (4, 4, {}, 1, 0)
    V, F = can(66, 180)
    t = m.scan(dict(SCENE, can=at((V, F), 380, 60)))["result"]
    assert (t["right"], t["fair"], t["wrong"]) == (4, 4, {}) and t["not_fair"]["wrong"] + t["false_objects"] == 1


def test_a_tilted_book_has_a_wrong_surface(made):
    assert "surface" in verdicts(made.scan(dict(SCENE, book=at(grid((220, 150, 30)), 350, -250, 10, tilt=4))))["book"]


def test_nothing_there(tmp_path, capsys):
    assert Made(tmp_path / "a").scan({})["result"]["wrong"] == dict(missing=5)
    res = Made(tmp_path / "b", {}).scan({})
    assert res["result"]["fair"] == 0 and clean(res)
    assert Made(tmp_path / "c", {}).scan(dict(ghost=SCENE["can"]))["result"]["false_objects"] == 1
    (tmp_path / "a" / "scan.tscan").write_bytes(b"no scan")
    assert tc.main([str(tmp_path / "a" / "scan.tscan"), "--truth", str(tmp_path / "a" / "truth")]) == 2


def test_many_objects_still_fit_forty_lines(tmp_path, capsys):
    many = {f"n{i:02d}": at(grid((40, 30, 35), n=2), -50 + 90 * (i % 8), -400 + 90 * (i // 8)) for i in range(42)}
    Made(tmp_path, many).scan({n: m for n, m in many.items() if n > "n38"})
    out = capsys.readouterr().out.strip().split("\n")
    assert len(out) <= 40 and out[-1].startswith("RESULT ") and "more lines" in "".join(out)


def test_the_picture_and_the_table_of_several(tmp_path, capsys):
    a, b = Made(tmp_path / "a"), Made(tmp_path / "b")
    a.scan({n: m for n, m in SCENE.items() if n != "can"})
    b.scan(dict(SCENE, carton=at(grid((95, 60, 110)), 250, 0, 20)))
    pic = tmp_path / "s.jpg"
    assert tc.main([str(b.dir / "scan.tscan"), "--truth", str(b.dir / "truth"), "--sheet", str(pic)]) == 0
    im = tc.cv2.imread(str(pic))
    assert im.shape[1] <= 1200 and pic.stat().st_size < 300_000
    capsys.readouterr()
    assert tc.main(["--table", str(b.dir), "--against", str(a.dir / "o.json")]) == 0
    out = capsys.readouterr().out
    assert "made-01         4/5" in out and "became right: 1" in out and "made-01 can (can): was missing" in out
    assert "became wrong: 1" in out and "grew by over 1 mm: 1" in out and "L 0.0 -> 5.0" in out
    assert tc.main(["--table", str(tmp_path / "a" / "truth")]) == 2


# --------------------------------------------------------------------------------------------------- the table's outline
TOP = (1200, 800)               # its sides at y = -400 and 400 cross the reach, those at x = -600 and 600: only the second


def plate(x0, x1, y0, y1, n=6):
    """A flat piece of table."""
    x, y = np.meshgrid(np.linspace(x0, x1, n + 1), np.linspace(y0, y1, n + 1), indexing="ij")
    i = (np.arange(n)[:, None] * (n + 1) + np.arange(n)).ravel()
    return np.stack([x.ravel(), y.ravel(), 0 * x.ravel()], 1), np.vstack([np.c_[i, i + n + 1, i + n + 2], np.c_[i, i + n + 2, i + 1]])


WHOLE = plate(-600, 600, -400, 400)


def on_table(folder, truth=(), eyes=None, monkeypatch=None):
    if eyes is not None:
        monkeypatch.setitem(EYES, "left", eyes)
        monkeypatch.setitem(EYES, "right", eyes)
    m = Made(folder, dict(truth), static=dict(table=(grid((*TOP, 30), -30, 2), False)))
    f = folder / "truth" / "truth.json"
    d = json.loads(f.read_text())
    d["table"]["outline_m"] = [[-.6, -.4], [.6, -.4], [.6, .4], [-.6, .4]]
    f.write_text(json.dumps(d))
    return m


def outline_of(made, *tables, objects=(), **more):
    parts = {f"t{i}": ("support_extension", t) for i, t in enumerate(tables[1:])}
    o = made.scan(dict(objects), dict(support=("support", tables[0]), **parts), **more)["table"]["outline"]
    return o, {s["faces"]: s for s in o["sides"]}


def ends(s):
    return s["lowest_mm"], s["highest_mm"]


def test_the_outline_of_an_exact_table_is_right(tmp_path, capsys):
    o, s = outline_of(on_table(tmp_path), WHOLE)
    assert [(k, v["counts"], v["right"]) for k, v in s.items()] == [("-y", True, True), ("+x", True, True), ("+y", True, True), ("-x", False, False)]
    assert s["-y"]["places"] == 138 and s["-x"]["places"] == 0          # x -100 to 590, y all; 5 mm apart, 10 mm from the corners
    assert all(np.abs(v["error_mm"]).max() < 0.01 for v in s.values() if v["places"])
    assert (o["past_cm2"], o["lacks_cm2"], o["pieces"], o["holes"], o["simulation"]) == (0, 0, 1, 0, None) and o["farthest_mm"] < 0.01
    out = capsys.readouterr().out.strip().split("\n")
    i = next(i for i, x in enumerate(out) if x.startswith("table: "))
    assert out[i + 1].startswith("outline: 3 of 3 sides right (-y 100 %, ") and "outline" not in out[-1]


def test_the_outline_after_the_common_move(tmp_path):
    X = np.eye(4)
    X[:3, :3] = Rotation.from_rotvec(np.radians(3) * np.array([0.1, 0.2, 0.97])).as_matrix()
    X[:3, 3] = [0.012, -0.015, 0.006]
    o, s = outline_of(on_table(tmp_path), WHOLE, X=X, physics=np.vstack([WHOLE[0], WHOLE[0] - [0, 0, 20]]))
    assert max(np.abs(v["error_mm"]).max() for v in s.values() if v["places"]) < 0.05
    assert o["farthest_mm"] < 0.05 and o["simulation"]["farthest_mm"] < 0.05


def test_a_table_moved_by_five_millimetres(tmp_path):
    o, s = outline_of(on_table(tmp_path), plate(-600, 600, -395, 405))
    assert ends(s["+y"]) == pytest.approx((5, 5), abs=0.05) and ends(s["-y"]) == pytest.approx((-5, -5), abs=0.05) and s["+x"]["right"]
    assert not s["+y"]["right"] and s["+y"]["near"] == 0 and s["+y"]["p50_mm"] == pytest.approx(5, abs=0.05)
    assert o["farthest_mm"] == pytest.approx(5, abs=0.05) and o["past_cm2"] == pytest.approx(60, abs=6) and o["lacks_cm2"] == pytest.approx(35, abs=3.5)


def test_a_table_turned_by_two_degrees(tmp_path):
    _, s = outline_of(on_table(tmp_path), at(plate(-600, 600, -400, 400), 0, 0, 2))
    x = np.array(s["+y"]["at_mm"])[:, 0]
    want = 400 / np.cos(np.radians(2)) + x * np.tan(np.radians(2)) - 400
    e = np.array(s["+y"]["error_mm"])
    far = x < 580                                                       # nearer to the corner the other side has come in, by 14 mm
    assert np.abs(e - want)[far].max() < 0.02 and s["+y"]["highest_mm"] > 20 and e[far].min() < 0
    assert e[x == 587.5] == pytest.approx(-31.6, abs=0.1) and s["+y"]["lowest_mm"] < -31


def test_teeth_of_ten_millimetres(tmp_path):
    teeth = [plate(x, x + 10, 400, 410, 1) for x in range(0, 200, 20)]
    o, s = outline_of(on_table(tmp_path), WHOLE, *teeth)
    y = s["+y"]
    assert ends(y) == pytest.approx((0, 10), abs=0.05) and not y["right"] and s["-y"]["right"]
    assert sum(e > 5 for e in y["error_mm"]) == 20 and y["near"] == pytest.approx(1 - 20 / y["seen"])
    assert o["past_cm2"] == pytest.approx(10, abs=0.5) and o["farthest_mm"] == pytest.approx(10, abs=0.05) and o["pieces"] == 1


def test_an_island_past_the_edge(tmp_path):
    o, s = outline_of(on_table(tmp_path), WHOLE, plate(100, 140, 430, 445, 1))
    assert s["+y"]["highest_mm"] == pytest.approx(45, abs=0.05) and s["+y"]["p50_mm"] == pytest.approx(0, abs=0.05)
    assert o["pieces"] == 2 and o["past_cm2"] == pytest.approx(6, abs=0.3) and o["farthest_mm"] == pytest.approx(45, abs=0.05)


@pytest.mark.parametrize("gap,pieces", [(1.4, 1), (2.6, 2)])
def test_a_crack_parts_the_table_from_two_millimetres_on(tmp_path, gap, pieces):
    assert outline_of(on_table(tmp_path), WHOLE, plate(100, 140, 400 + gap, 430, 1))[0]["pieces"] == pieces


def test_a_gap_at_the_edge_and_a_hole(tmp_path):
    # the table ends 20 mm short between x = 100 and 200, with a strip left at the very edge; and a hole of 30 x 40 mm in the middle
    rest = [plate(-600, 0, -400, 380), plate(0, 600, -400, 0), plate(0, 600, 40, 380), plate(0, 285, 0, 40), plate(315, 600, 0, 40),
            plate(-600, 100, 380, 400), plate(200, 600, 380, 400), plate(100, 200, 397, 400)]
    o, s = outline_of(on_table(tmp_path), *rest)
    e, x = np.array(s["+y"]["error_mm"]), np.array(s["+y"]["at_mm"])[:, 0]
    assert e[(x > 100) & (x < 200)] == pytest.approx(-20, abs=0.05) and np.abs(e[(x < 100) | (x > 200)]).max() < 0.05
    assert o["pieces"] == 1 and o["holes"] == 2 and o["lacks_cm2"] == pytest.approx(12 + 17, abs=0.8)


def test_no_table_at_all_is_sixty_short():
    assert [tc.place_error(r) for r in ([], [(-200, -0.8)], [(-200, -5), (-4.5, 0)], [(-200, -5), (-3, 0)], [(-200, 0), (20, 400)], [(-59, 2)])] == \
        [-60, -0.8, 0, -5, 150, 2]


def test_a_side_nobody_sees_is_not_judged(tmp_path, monkeypatch):
    wall = dict(box=at(grid((1000, 20, 500), 0, 4), 250, 360))
    m = on_table(tmp_path / "a", wall)
    o, s = outline_of(m, plate(-600, 600, -400, 420), objects=wall)
    assert s["+y"]["counts"]                                            # the left camera stands beyond the wall and sees the edge
    low = inv(look_at(np.array([0.1, -0.9, 0.6]), [0.3, 0.1, TABLE]))   # both cameras before the wall
    o, s = outline_of(on_table(tmp_path / "b", wall, low, monkeypatch), plate(-600, 600, -400, 420), objects=wall, border=[("found", (600, 420), (-600, 420)), ("found", (-600, -400), (600, -400))])
    assert not any(s["+y"]["said"].values()) and s["-y"]["said"]["found"] == s["-y"]["seen"]
    assert s["+y"]["seen"] == 0 and not s["+y"]["counts"] and s["+y"]["near"] is None and s["-y"]["counts"]
    away = inv(look_at(np.array([0.3, -0.5, 0.2]), [0.3, -0.35, TABLE]))    # and near the other edge: the far one is outside the picture
    o, s = outline_of(on_table(tmp_path / "c", {}, away, monkeypatch), plate(-600, 600, -400, 420))
    assert s["+y"]["seen"] == s["+y"]["seen_in_depth"] == 0 and s["-y"]["seen"] > 0


def test_the_simulations_table(tmp_path, capsys):
    big = plate(-612, 612, -412, 412)[0]
    o, s = outline_of(on_table(tmp_path), WHOLE, physics=np.vstack([big, plate(-650, 650, -450, 450)[0] - [0, 0, 30]]))    # wider below: only the top counts
    assert o["simulation"]["farthest_mm"] == pytest.approx(12 * 2 ** 0.5, abs=0.05) and o["simulation"]["lacks_cm2"] == 0
    assert o["simulation"]["past_cm2"] == pytest.approx((122.4 * 82.4 - 120 * 80), abs=10) and all(s[k]["right"] for k in ("-y", "+x", "+y"))
    assert "the simulation's: " in capsys.readouterr().out


def test_what_the_scan_says_of_its_own_border(tmp_path):
    a, b, c, d = (-600, -400), (600, -400), (600, 300), (-600, 300)     # it knows one side in part and stops 100 mm before another
    border = [("found", a, (200, -400)), ("measured", (200, -400), b), ("measured", b, c), ("not_seen", c, d), ("found", d, a)]
    X = np.eye(4)
    X[:3, :3], X[:3, 3] = Rotation.from_rotvec([0, 0, np.radians(20)]).as_matrix(), [0.3, -0.2, 0.01]       # the scan's frame is not the truth's
    m, table = on_table(tmp_path), plate(-600, 600, -400, 300)
    _, s = outline_of(m, table, border=border, X=X)
    y = s["-y"]
    x = np.array(y["at_mm"])[np.array(y["at_seen"], bool)][:, 0]
    assert y["said"] == dict(found=int((x < 200).sum()), measured=int((x > 200).sum()), not_seen=0, nothing=0) and min(y["said"]["found"], y["said"]["measured"]) > 20
    assert s["+y"]["said"] == dict(found=0, measured=0, not_seen=s["+y"]["seen"], nothing=0) and s["+y"]["lowest_mm"] == -60
    assert s["-x"]["said"] == dict(found=0, measured=0, not_seen=0, nothing=0)
    _, old = outline_of(m, table, X=X)
    assert all(v["said"] == dict(found=0, measured=0, not_seen=0, nothing=v["seen"]) for v in old.values())
    assert all({**v, "said": 0} == {**old[k], "said": 0} for k, v in s.items())


def test_a_result_without_an_outline_reads_as_before(made, capsys):
    res = made.scan(SCENE)
    whole = capsys.readouterr().out.strip().split("\n")
    f = made.dir / "o.json"
    assert tc.main(["--table", str(f)]) == 0
    new = capsys.readouterr().out
    del res["table"]["outline"]
    f.write_text(json.dumps(res))
    assert tc.main(["--table", str(f)]) == 0
    assert capsys.readouterr().out == new and tc.report(res).split("\n") == [x for x in whole if not x.startswith("outline: ")]


def test_a_full_report_keeps_every_line_it_had(tmp_path, capsys):
    many = {f"n{i:02d}": at(grid((40, 30, 35), n=2), -50 + 90 * (i % 8), -400 + 90 * (i // 8)) for i in range(42)}
    res = Made(tmp_path, many).scan({n: m for n, m in many.items() if n > "n38"})
    new = capsys.readouterr().out.strip().split("\n")
    del res["table"]["outline"]
    assert [x.split("; outline: ")[0] for x in new] == tc.report(res).split("\n") and "; outline: " in "".join(new)
