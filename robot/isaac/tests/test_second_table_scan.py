"""The second table's scan file (second_table_scan.py): a put-in shift is found again, the factors are the seed's, the names stay."""
import json
import math
import os
import sys

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("scipy"), pytest.importorskip("open3d")
ISAAC = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
RECON = os.path.join(ISAAC, "..", "recon")
sys.path[:0] = [ISAAC, RECON, os.path.join(RECON, "tests")]
pytest.importorskip("teleop_recon.truthcheck")

import second_table_scan as sts  # noqa: E402
import test_truthcheck as made_up  # noqa: E402
from teleop_isaac import scan_world  # noqa: E402
from teleop_recon import scan_file  # noqa: E402

BLOCK = dict(version=1, friction=dict(static=0.6, dynamic=0.5, restitution=0.0))


def put_blocks(path, stands_on=None):
    """Physics blocks for every object, as the scan build leaves them: one box each."""
    s = scan_file.load(path)
    m = json.loads(json.dumps(s.manifest))
    for p in s.parts:
        if m["part_meta"][p.name]["kind"] != "object":
            continue
        V = np.asarray(p.positions, float).reshape(-1, 3)
        half = np.ptp(V, axis=0) / 2
        m["part_meta"][p.name]["physics"] = dict(com=[0.001, 0, 0], mass_kg=0.2, movable=True, start=[0.001, 0, 0.001],
                                                 pieces=[dict(box=dict(center=[0, 0, 0], axes=np.eye(3).tolist(), half=half.tolist()))])
    m["physics"] = dict(BLOCK, floor=dict(height=-0.9), table=dict(normal=[0, 0, 1.0], d=-made_up.TABLE, pieces=[
        dict(box=dict(center=[0, 0, made_up.TABLE - 0.02], axes=np.eye(3).tolist(), half=[0.6, 0.7, 0.02]))]))
    for k in ("format", "version", "parts"):
        m.pop(k, None)
    scan_file.save(path, scan_file.Scan(s.scan_id, s.built_utc_ms, s.captured_utc_ms, s.joints, s.parts, manifest=m))


@pytest.fixture(scope="module")
def made(tmp_path_factory):
    """book 12 mm and 3 degrees beside its true place, the can missed, one part that is nothing."""
    d = tmp_path_factory.mktemp("made")
    m = made_up.Made(d)
    objects = {"part_" + n: v for n, v in made_up.SCENE.items() if n != "can"}
    objects["part_book"] = made_up.at(made_up.grid((220, 150, 30)), 362, -250, 13)
    objects["part_ghost"] = made_up.at(made_up.grid((60, 60, 60)), 100, -450)
    m.scan(objects)
    put_blocks(str(d / "scan.tscan"))
    return d


def run(d, *more):
    assert sts.main([str(d / "scan.tscan"), "--set", str(d), "--out", str(d / "table.tscan"), "--json", str(d / "table.json"), *more]) == 0
    return scan_file.load(str(d / "table.tscan")), json.load(open(d / "table.json"))


def middle_of(scan, name):
    return sts.middle(next(p for p in scan.parts if p.name == name).positions)


def test_the_shift_is_found_again_and_the_rest_is_said(made):
    scan, t = run(made, "--seed", "4")
    book = t["parts"]["part_book"]
    assert book["body"] == "book" and book["shift_mm"][0] == pytest.approx(-12, abs=1) and book["shift_mm"][1] == pytest.approx(0, abs=1)
    assert book["turn_deg"] == pytest.approx(-3, abs=0.5)
    assert middle_of(scan, "part_book")[:2] == pytest.approx([0.35, -0.25], abs=0.001)
    assert t["parts"]["part_ghost"] == "absent" and t["missed"] == ["can"]
    before = scan_file.load(str(made / "scan.tscan"))
    assert [p.name for p in scan.parts] == [p.name for p in before.parts if p.name != "part_ghost"]
    assert scan.scan_id == before.scan_id


def test_a_turn_nobody_can_see_is_not_an_error(made):
    """The can is round: however its part is turned, its true place is said without a turn."""
    folder = made / "round"
    folder.mkdir()
    m = made_up.Made(folder)
    can = made_up.SCENE["can"]
    V = np.asarray(can[0], float)
    c = np.r_[(V.min(0) + V.max(0))[:2] / 2, 0]
    from teleop_recon import truthcheck
    m.scan({"part_can": (truthcheck.apply(truthcheck.turn(53, c), V), *can[1:]), **{"part_" + n: v for n, v in made_up.SCENE.items() if n != "can"}})
    put_blocks(str(folder / "scan.tscan"))
    _, t = run(folder)
    can = t["parts"]["part_can"]
    assert can["body"] == "can" and abs(can["turn_deg"]) < 1 and max(map(abs, can["shift_mm"])) < 1


def test_the_factors_are_the_seeds(made):
    _, a = run(made, "--seed", "4")
    _, b = run(made, "--seed", "4")
    _, c = run(made, "--seed", "5")
    assert a["parts"] == b["parts"] and a["parts"] != c["parts"]
    there = [v for v in a["parts"].values() if v != "absent"]
    every = [v[k] for v in there for k in ("mass_factor", "friction_factor")] + [a["table"]["friction_factor"]]
    assert all(0.5 <= x <= 2 for x in every) and len(set(every)) == len(every)
    many = [math.log2(sts.factor(s, "mass x")) for s in range(2000)]
    assert abs(np.mean(many)) < 0.05 and np.std(many) == pytest.approx(1 / math.sqrt(3), abs=0.03)


def test_the_physics_reads_it_and_the_numbers_are_in_it(made):
    scan, t = run(made, "--seed", "4")
    w = scan_world.load(str(made / "table.tscan"))
    assert dict(zip((x.name for x in w.things), w.ids)) == {n: v["id"] for n, v in t["parts"].items() if v != "absent"}
    m = scan.manifest
    for n, v in t["parts"].items():
        if v == "absent":
            assert n not in m["part_meta"]
            continue
        p = m["part_meta"][n]["physics"]
        assert p["mass_kg"] == pytest.approx(0.2 * v["mass_factor"]) and p["friction"]["static"] == pytest.approx(0.6 * v["friction_factor"])
        assert middle_of(scan, n) == pytest.approx(v["T_ref"], abs=1e-6)
    assert m["physics"]["friction"]["dynamic"] == pytest.approx(0.5 * t["table"]["friction_factor"])


def test_the_pieces_go_with_their_part(made):
    scan, t = run(made, "--seed", "4")
    before = scan_file.load(str(made / "scan.tscan"))
    for n in ("part_book", "part_carton"):
        S = np.array(t["parts"][n]["T_true_scan"])
        old, new = (s.manifest["part_meta"][n]["physics"] for s in (before, scan))
        for k in ("com",):
            assert np.add(new[k], middle_of(scan, n)) == pytest.approx(S[:3, :3] @ (np.array(old[k]) + middle_of(before, n)) + S[:3, 3], abs=1e-6)
        a, b = old["pieces"][0]["box"], new["pieces"][0]["box"]
        assert np.array(b["axes"]) == pytest.approx(np.array(a["axes"]) @ S[:3, :3].T, abs=1e-6)
        assert np.add(b["center"], middle_of(scan, n)) == pytest.approx(S[:3, :3] @ (np.array(a["center"]) + middle_of(before, n)) + S[:3, 3], abs=1e-6)


def test_same_changes_only_the_places(made):
    scan, t = run(made, "--same")
    there = [v for v in t["parts"].values() if v != "absent"]
    assert all(v["mass_factor"] == v["friction_factor"] == 1 for v in there) and t["table"]["friction_factor"] == 1
    assert scan.manifest["physics"]["friction"] == BLOCK["friction"]
    assert middle_of(scan, "part_book")[:2] == pytest.approx([0.35, -0.25], abs=0.001)


def test_a_folder_that_is_no_table_is_refused(made, tmp_path, capsys):
    assert sts.main([str(made / "scan.tscan"), "--set", str(tmp_path), "--out", str(tmp_path / "o"), "--json", str(tmp_path / "j")]) == 2
    assert "truth.json" in capsys.readouterr().err and not os.path.exists(tmp_path / "o")
