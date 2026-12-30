"""The physics blocks of a scan (teleop_recon.physics) on made-up tables: boxes and rings, no recording."""
import copy
import math
import os

import numpy as np
import pytest

from teleop_recon import physics, scan_file

GOLDEN = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "golden", "scan-physics.tscan")
LEAN = math.radians(1.7)
NORMAL = np.array([math.sin(LEAN), 0.0, math.cos(LEAN)])
D = -0.05
E = physics._frame(NORMAL)                                              # rows: the table's axes
FACES = np.array([[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1], [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]])


def at(x, y, z):
    """From the table's own axes (z = height over the table) to base_link."""
    return np.array([x, y, z - D]) @ E


def box(x, y, z, dx, dy, dz, turn=0.0):
    """Corners and triangles; (x, y) its middle, z its underside's height."""
    c = np.array([(i, j, k) for i in (-1, 1) for j in (-1, 1) for k in (0, 1)], float) * [dx / 2, dy / 2, dz]
    a = math.radians(turn)
    c = c @ np.array([[math.cos(a), math.sin(a), 0], [-math.sin(a), math.cos(a), 0], [0, 0, 1]])
    return np.array([at(*(q + [x, y, z])) for q in c]), FACES


def ring(x, y, outer, inner, high, k=48):
    a = np.linspace(0, 2 * math.pi, k, endpoint=False)
    rows = [np.c_[r * np.cos(a) + x, r * np.sin(a) + y, np.full(k, z)] for r, z in ((outer, 0), (outer, high), (inner, high), (inner, 0))]
    f = []
    for s in range(4):
        for i in range(k):
            a0, a1, b0, b1 = s * k + i, s * k + (i + 1) % k, (s + 1) % 4 * k + i, (s + 1) % 4 * k + (i + 1) % k
            f += [[a0, a1, b1], [a0, b1, b0]]
    return np.array([at(*q) for q in np.concatenate(rows)]), np.array(f)


def join(*shapes):
    V, F, n = [], [], 0
    for v, f in shapes:
        V.append(v), F.append(f + n)
        n += len(v)
    return np.concatenate(V), np.concatenate(F)


def part(name, shape):
    V, F = shape
    n = np.tile(NORMAL, (len(V), 1))
    return scan_file.Part(name, name, "measured", V.astype("<f4"), n.astype("<f4"), np.zeros((len(V), 2), "<f4"), F.astype("<u4").ravel())


def scan(things, normal=NORMAL, obstacle=None):
    """things: {name: (shape, what the build calls its shape)}"""
    table = box(0.4, 0.0, -0.001, 0.8, 0.8, 0.001)
    parts = [part("support", table)] + [part(n, s) for n, (s, _) in things.items()]
    meta = {"support": {"kind": "support"}}
    meta.update({n: {"kind": "object", "shape": t, "stands_on": "support"} for n, (_, t) in things.items()})
    if obstacle is not None:
        parts.append(part("post", obstacle))
        meta["post"] = {"kind": "obstacle"}
    man = {"scores": {"support": {"normal": list(map(float, normal)), "d": D}}, "part_meta": meta}
    return scan_file.Scan("made-up", 1_790_000_000_000, 1_790_000_000_000, [], parts, "test", manifest=man)


def written(s):
    return scan_file.read_scan(scan_file.write_scan(physics.add(s)))


def solid(d, name, unseen=True):
    """The pieces' corners in the table's own axes, where the body starts."""
    b = physics.read(d)["parts"][name]
    p = next(x for x in d.parts if x.name == name)
    off = physics._middle(p, physics._array(p.positions, 3)) + b.get("start", np.zeros(3))
    out = []
    for q in b["pieces"]:
        if q.get("unseen") and not unseen:
            continue
        w = q.get("box")
        c = physics._box(*(np.array(w[k]) for k in ("center", "axes", "half")))["points"] if w else np.array(q["hull"])
        out.append((c + off) @ E.T + [0, 0, D])
    return out


def deepest(d, a, b):
    return max(physics._deepest(x, y)[0] for x in solid(d, a) for y in solid(d, b))


def com(d, name):
    b = physics.read(d)["parts"][name]
    p = next(x for x in d.parts if x.name == name)
    return (physics._middle(p, physics._array(p.positions, 3)) + b["start"] + b["com"]) @ E.T + [0, 0, D]


def inside_foot(d, name, height=0.0):
    """How far the centre of mass lies inside what touches the plane at this height (m)."""
    q = np.concatenate(solid(d, name))
    foot = physics._outline(q[np.abs(q[:, 2] - height) < 1e-4][:, :2])
    return physics._inside(foot, com(d, name)[:2])


def test_a_box_on_the_table_is_one_box_with_its_foot_on_the_plane():
    d = written(scan({"crate": (box(0.4, 0.1, 0.001, 0.06, 0.08, 0.05, 30), "rbox 60x80x50 rv=0mm rt=0mm")}))
    b = physics.read(d)["parts"]["crate"]
    assert len(b["pieces"]) == 1 and np.allclose(sorted(b["pieces"][0]["box"]["half"]), [0.025, 0.03, 0.04], atol=1e-4)
    assert b["movable"] and b["stands_on"] == "support" and abs(b["mass_kg"] - 0.06 * 0.08 * 0.05 * physics.DENSITY) < 2e-4
    assert abs(np.linalg.norm(b["start"]) - 0.001) < 5e-5               # let down by the millimetre it hovered
    assert abs(np.concatenate(solid(d, "crate"))[:, 2].min()) < 3e-5
    assert d.manifest["physics"]["mass_source"] == d.manifest["physics"]["friction_source"] == "assumed"


def test_two_boxes_three_millimetres_into_each_other_are_parted():
    text = "rbox rv=0mm rt=0mm"
    s = scan({"low": (box(0.4, 0.0, 0.0, 0.1, 0.1, 0.05), text), "high": (box(0.4, 0.0, 0.047, 0.05, 0.05, 0.04), text),
              "beside": (box(0.497, 0.0, 0.0, 0.1, 0.1, 0.03), text)})
    d = written(s)
    parts = physics.read(d)["parts"]
    assert parts["high"]["stands_on"] == "low" and parts["low"]["stands_on"] == "support"
    assert abs(parts["high"]["notes"]["overlap_mm"] - 3.0) < 0.05
    for a, b in (("low", "high"), ("low", "beside"), ("high", "beside")):
        assert deepest(d, a, b) < 5e-5, (a, b)
    assert all(np.linalg.norm(b["start"]) <= physics.MAX_START + 1e-5 for b in parts.values())
    assert np.allclose(np.asarray(d.parts[2].positions).reshape(-1, 3), np.asarray(s.parts[2].positions).reshape(-1, 3))   # the drawn mesh stays


def test_a_ring_stays_open_and_what_stands_in_it_is_not_cut():
    d = written(scan({"ring": (ring(0.4, 0.0, 0.06, 0.045, 0.03), "a ring"), "peg": (box(0.4, 0.0, 0.0, 0.03, 0.03, 0.06), "rbox rv=0mm rt=0mm")}))
    parts = physics.read(d)["parts"]
    assert 8 <= len(parts["ring"]["pieces"]) <= physics.MAX_PIECES
    assert parts["peg"]["notes"]["cut_mm"] == 0 and parts["ring"]["notes"]["cut_mm"] == 0
    assert deepest(d, "ring", "peg") < 5e-5
    middle = at(0.43, 0.0, 0.0)                                           # between the peg and the ring's wall
    assert not any(physics._over(((middle @ E.T) + [0, 0, D + 0.001])[None], physics._planes(p))[0] < 0 for p in solid(d, "ring"))


def leaning():
    """A narrow post with a heavy arm to one side: its middle of mass is outside its foot."""
    return join(box(0.4, 0.0, 0.0, 0.02, 0.03, 0.06), box(0.44, 0.0, 0.06, 0.1, 0.03, 0.04)), "box 20x30x60 + box 100x30x40"


def test_a_thing_that_would_tip_gets_an_unseen_foot_under_its_centre_of_mass():
    d = written(scan({"crane": leaning()}))
    b = physics.read(d)["parts"]["crane"]
    assert b["notes"]["prop"] and b["notes"]["com_inside_foot_mm"] < 0
    assert any(p.get("unseen") for p in b["pieces"])
    assert inside_foot(d, "crane") >= physics.FOOT_MARGIN - 1e-4


def test_a_thing_held_by_its_neighbour_also_stands_when_it_is_set_down_elsewhere():
    """It hangs over the edge of what it stands on: its centre of mass is over both its own foot and the face under it."""
    s = scan({"shelf": (box(0.4, 0.0, 0.0, 0.10, 0.10, 0.04), "rbox rv=0mm rt=0mm"),
              "book": (box(0.462, 0.0, 0.04, 0.12, 0.08, 0.02), "rbox rv=0mm rt=0mm")})
    d = written(s)
    b = physics.read(d)["parts"]["book"]
    assert b["stands_on"] == "shelf"
    assert inside_foot(d, "book", 0.04) >= physics.FOOT_MARGIN - 1e-4      # on the bare plane its whole foot carries
    edge = 0.45 - com(d, "book")[0]                                       # and here only what is over the shelf
    assert edge >= physics.FOOT_MARGIN - 1e-4


def test_an_obstacle_does_not_move_and_things_give_way_to_it():
    d = written(scan({"crate": (box(0.4, 0.0, 0.0, 0.06, 0.06, 0.05), "rbox rv=0mm rt=0mm")}, obstacle=box(0.44, 0.0, 0.0, 0.03, 0.2, 0.3)))
    b = physics.read(d)["parts"]
    assert b["post"]["movable"] is False and "mass_kg" not in b["post"]
    post = np.concatenate([np.array(p["hull"]) for p in b["post"]["pieces"]])
    p = next(x for x in d.parts if x.name == "post")
    post = (post + physics._middle(p, physics._array(p.positions, 3))) @ E.T + [0, 0, D]
    assert max(physics._deepest(q, post)[0] for q in solid(d, "crate")) < 5e-5


def test_a_wrong_table_plane_is_refused_and_the_build_goes_on():
    a = math.radians(7)
    s = scan({"crate": (box(0.4, 0.0, 0.0, 0.06, 0.06, 0.05), "")}, normal=[math.sin(a), 0, math.cos(a)])
    with pytest.raises(physics.PhysicsError, match="the table's plane is wrong"):
        physics.add(copy.deepcopy(s))
    said = []
    before = scan_file.write_scan(s)
    assert physics.add_or_say_why(s, said.append) is False
    assert "table's plane is wrong" in said[0] and scan_file.write_scan(s) == before


def test_a_scan_without_blocks_is_refused_with_the_command_that_adds_them():
    d = scan_file.read_scan(scan_file.write_scan(scan({})))
    with pytest.raises(physics.PhysicsError, match="python -m teleop_recon physics"):
        physics.read(d)


def slice_of(bump, high=0.0):
    """32 corners of a flat round slice, one of them ``bump`` m out of its plane; with ``high``, the same corners again that far above."""
    t = np.linspace(0, 2 * math.pi, 32, endpoint=False)
    p = np.stack([0.045 * np.cos(t), 0.045 * np.sin(t), np.zeros(32)], 1)
    p[0, 2] = bump
    return np.concatenate([p, p + [0, 0, high]]) if high else p


def test_a_slice_without_thickness_is_not_written():
    assert physics._piece({"points": slice_of(1.3e-4)}) is None  # the twin refused a whole table for one of these
    assert len(physics._piece({"points": slice_of(0.0, 0.002)})["hull"]) == 64


SHEET = box(0.4, 0.0, 0.0, 0.2, 0.14, 5e-5, 20)                           # paper: 0.05 mm
TEXTS = ("rbox rv=0mm rt=0mm", "a measured mesh", "cylinder")              # each goes another way through the fit


def blocks_of(d):
    return physics.read(d)["parts"]


def stands_in(d, name):
    """The part has a box in place of its shape: said in its notes, drawn nowhere else, at least 2 mm thick every way."""
    b = blocks_of(d)[name]
    assert "stand_in" in b["notes"], b["notes"]
    seen = [q for q in b["pieces"] if not q.get("unseen")]
    assert len(seen) == 1
    w = seen[0].get("box")
    q = physics._box(*(np.array(w[k]) for k in ("center", "axes", "half")))["points"] if w else np.array(seen[0]["hull"])
    assert np.ptp(q @ physics._DIRS.T, axis=0).min() > 0.00199
    return b


@pytest.mark.parametrize("text", TEXTS)
def test_a_sheet_of_paper_lies_on_the_table_as_a_box_two_millimetres_thick(text):
    said = []
    s = scan({"paper": (SHEET, text), "crate": (box(0.4, 0.3, 0.0, 0.06, 0.06, 0.05), TEXTS[0])})
    alone = scan({"crate": (box(0.4, 0.3, 0.0, 0.06, 0.06, 0.05), TEXTS[0])})
    assert physics.add_or_say_why(s, said.append)
    d = scan_file.read_scan(scan_file.write_scan(s))
    b = stands_in(d, "paper")
    q = np.concatenate(solid(d, "paper", unseen=False))
    assert abs(q[:, 2].min()) < 3e-5 and abs(q[:, 2].max() - 0.002) < 5e-5
    assert np.allclose(sorted(np.ptp((q[:, :2] - [0.4, 0]) @ np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]]), axis=0)[0]
                              for a in (math.radians(20), math.radians(110))), [0.14, 0.2], atol=1e-3)
    assert b["stands_on"] == "support" and inside_foot(d, "paper") > 0.05
    assert [x for x in said if "paper" in x and "box" in x] and not [x for x in said if "crate" in x]
    assert blocks_of(d)["crate"] == blocks_of(written(alone))["crate"]     # what is not concerned keeps its block


@pytest.mark.parametrize("text", TEXTS)
@pytest.mark.parametrize("sunk", [0.0, 0.003])
def test_a_box_on_a_sheet_of_paper_stands_on_it_and_is_not_pushed(text, sunk):
    d = written(scan({"paper": (SHEET, text), "crate": (box(0.4, 0.0, 5e-5 - sunk, 0.06, 0.08, 0.05), TEXTS[0]),
                      "top": (box(0.4, 0.0, 0.05005 - sunk, 0.04, 0.04, 0.03), TEXTS[0])}))
    stands_in(d, "paper")
    b = blocks_of(d)
    assert b["crate"]["stands_on"] == "paper" and b["top"]["stands_on"] == "crate"
    for x, y in (("paper", "crate"), ("crate", "top"), ("paper", "top")):
        assert deepest(d, x, y) < 5e-5, (x, y)
    for name, under in (("crate", "paper"), ("top", "crate")):              # each foot lies on what carries it, no gap to fall through
        foot, face = np.concatenate(solid(d, name))[:, 2].min(), np.concatenate(solid(d, under))[:, 2].max()
        assert abs(foot - face) < 5e-5
        assert inside_foot(d, name, foot) >= physics.FOOT_MARGIN - 1e-4
        assert np.linalg.norm(b[name]["start"]) <= 0.002


def test_two_sheets_under_a_box_lie_on_each_other():
    up = lambda k: box(0.4, 0.0, k * 5e-5, 0.2, 0.14, 5e-5, 20 * k)
    d = written(scan({"one": (up(0), TEXTS[1]), "two": (up(1), TEXTS[1]), "crate": (box(0.4, 0.0, 1e-4, 0.06, 0.08, 0.05), TEXTS[0])}))
    stands_in(d, "one"), stands_in(d, "two")
    b = blocks_of(d)
    assert b["two"]["stands_on"] == "one" and b["crate"]["stands_on"] == "two"
    assert max(deepest(d, x, y) for x, y in (("one", "two"), ("two", "crate"), ("one", "crate"))) < 5e-5


def test_a_sheet_that_only_reaches_under_a_box_gives_way_to_it():
    """The box stands on the table with one edge on the paper: it keeps its block, and the paper ends where it begins."""
    crate = (box(0.525, 0.0, 0.0, 0.08, 0.08, 0.05), TEXTS[0])
    d = written(scan({"paper": (box(0.4, 0.0, 0.0, 0.2, 0.14, 5e-5), TEXTS[1]), "crate": crate}))
    stands_in(d, "paper")
    assert deepest(d, "paper", "crate") < 5e-5
    b, alone = blocks_of(d)["crate"], blocks_of(written(scan({"crate": crate})))["crate"]
    assert {k: v for k, v in b.items() if k != "notes"} == {k: v for k, v in alone.items() if k != "notes"}
    assert np.ptp(np.concatenate(solid(d, "paper"))[:, 0]) > 0.18


@pytest.mark.parametrize("text", TEXTS)
def test_a_sliver_gets_a_box_even_inside_another_thing(text):
    crate = (box(0.4, 0.0, 0.0, 0.06, 0.08, 0.05), TEXTS[0])
    d = written(scan({"free": (box(0.4, 0.2, 0.0, 0.02, 3e-5, 4e-5), text), "inside": (box(0.42, 0.0, 0.0, 0.015, 3e-5, 4e-5, 40), text), "crate": crate}))
    stands_in(d, "free"), stands_in(d, "inside")
    assert deepest(d, "inside", "crate") < 5e-5
    b, alone = blocks_of(d)["crate"], blocks_of(written(scan({"crate": crate})))["crate"]
    assert (b["pieces"], b["start"], b["com"]) == (alone["pieces"], alone["start"], alone["com"])


@pytest.mark.parametrize("sheet", [box(0.4, 0.0, 0.0, 0.2, 0.14, 0.0), box(0.4, 0.0, 0.0, 0.2, 0.14, 4e-5)])
def test_a_flat_fixed_part_gets_a_box_that_grows_into_the_table(sheet):
    """Fixed and under a crate: 2 mm more on top would lift the crate."""
    d = written(scan({"crate": (box(0.4, 0.0, 5e-5, 0.06, 0.06, 0.05), TEXTS[0])}, obstacle=sheet))
    b = stands_in(d, "post")
    assert b["movable"] is False
    assert np.concatenate(solid(d, "post"))[:, 2].max() < 1e-4
    assert deepest(d, "post", "crate") < 7e-5


@pytest.mark.parametrize("step", ["_fit", "_seat", "_stand", "_fewer"])
def test_one_thing_whose_work_fails_does_not_cost_the_others_their_blocks(step, monkeypatch):
    things = {"crate": (box(0.4, 0.1, 0.0, 0.06, 0.08, 0.05, 30), TEXTS[0]), "odd": (box(0.4, -0.2, 0.0, 0.05, 0.05, 0.043), TEXTS[0]), "crane": leaning()}
    things["crane"] = (join(box(0.6, 0.0, 0.0, 0.02, 0.03, 0.06), box(0.64, 0.0, 0.06, 0.1, 0.03, 0.04)), things["crane"][1])
    good = blocks_of(written(scan(things)))
    real = getattr(physics, step)

    def fails(t, *a):
        q = t.vertices if step != "_fewer" else np.concatenate([p["points"] for p in t])
        if abs(np.ptp(q @ NORMAL) - 0.043) < 1e-4:
            raise ValueError("made to fail")
        return real(t, *a)
    monkeypatch.setattr(physics, step, fails)
    said = []
    s = scan(things)
    assert physics.add_or_say_why(s, said.append)
    d = scan_file.read_scan(scan_file.write_scan(s))
    b = blocks_of(d)
    assert "made to fail" in stands_in(d, "odd")["notes"]["stand_in"] and any("odd" in x and "made to fail" in x for x in said)
    assert (b["crate"], b["crane"]) == (good["crate"], good["crane"])
    assert np.allclose(sorted(np.ptp(np.concatenate(solid(d, "odd", unseen=False)), axis=0)), [0.043, 0.05, 0.05], atol=1e-3)


@pytest.mark.parametrize("change, says", [
    (lambda m, b: m["physics"].update(version=2), "version 2"),
    (lambda m, b: b.update(pieces=[]), "has no pieces"),
    (lambda m, b: b.pop("mass_kg"), "has no mass"),
    (lambda m, b: b.update(start=[0, 0, 0.0021]), "more than 2 mm"),
    (lambda m, b: b.update(pieces=[{"hull": [[0, 0, 0], [1, 0, 0], [0, 1, 0]]}]), "3 points"),
    (lambda m, b: b.update(pieces=[{"hull": [[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0]]}]), "no volume"),
    (lambda m, b: b.update(pieces=[{"hull": slice_of(4e-5).tolist()}]), "no volume"),
    (lambda m, b: m["part_meta"]["crate"].pop("physics"), "no physics block"),
])
def test_broken_blocks_are_refused(change, says):
    man = copy.deepcopy(physics.add(scan({"crate": (box(0.4, 0.0, 0.0, 0.06, 0.06, 0.05), "")})).manifest)
    change(man, man["part_meta"]["crate"]["physics"])
    with pytest.raises(physics.PhysicsError, match=says):
        physics.check(man)


def test_more_things_than_ids_are_refused():
    s = physics.add(scan({f"b{i}": (box(0.1 + 0.05 * (i % 8), 0.05 * (i // 8), 0.0, 0.03, 0.03, 0.03), "rbox rv=0mm rt=0mm") for i in range(33)}))
    with pytest.raises(physics.PhysicsError, match="33 things"):
        physics.read(scan_file.read_scan(scan_file.write_scan(s)))


def golden():
    return scan({"crate": (box(0.35, 0.05, 0.0, 0.06, 0.08, 0.05, 20), "rbox rv=0mm rt=0mm"), "crane": leaning(),
                 "ring": (ring(0.3, -0.15, 0.05, 0.04, 0.02), "a ring")}, obstacle=box(0.6, 0.3, 0.0, 0.04, 0.04, 0.3))


def test_the_same_scan_gives_the_same_bytes_and_reads_back_as_written():
    s = physics.add(golden())
    data = scan_file.write_scan(s)
    assert data == scan_file.write_scan(physics.add(golden()))
    d = scan_file.read_scan(data)
    assert d.manifest["physics"] == s.manifest["physics"]
    assert {k: v.get("physics") for k, v in d.manifest["part_meta"].items()} == {k: v.get("physics") for k, v in s.manifest["part_meta"].items()}
    again = physics.add(physics.to_scan(d))                               # a scan that has blocks gets the same ones again
    assert scan_file.write_scan(again) == data


def test_the_file_the_csharp_reader_is_tested_with():
    """robot/recon/golden/scan-physics.tscan; TELEOP_WRITE_GOLDEN=1 writes it again. Not compared byte for byte: the hulls' order is qhull's."""
    if os.environ.get("TELEOP_WRITE_GOLDEN"):
        scan_file.save(GOLDEN, physics.add(golden()))
    b = physics.read(scan_file.load(GOLDEN))
    assert sorted(b["parts"]) == ["crane", "crate", "post", "ring"]


def test_the_command_writes_a_new_file_and_never_over_one(tmp_path, capsys):
    a, b = str(tmp_path / "a.tscan"), str(tmp_path / "b.tscan")
    scan_file.save(a, golden())
    assert physics.main([a, "-o", b]) == 0
    assert len(physics.read(scan_file.load(b))["parts"]) == 4
    assert physics.main([a, "-o", b]) == 1 and "nothing written" in capsys.readouterr().err
    assert physics.main([a, "-o", a]) == 1


@pytest.mark.parametrize("bad", (math.nan, math.inf))
@pytest.mark.parametrize("kind", ("object", "obstacle"))
def test_a_corner_that_is_no_number_costs_only_that_part_its_shape(kind, bad):
    # In memory only: scan_file refuses to write or read such a corner.
    post = box(0.6, -0.2, 0.0, 0.03, 0.03, 0.2)
    crate = (box(0.4, 0.3, 0.0, 0.06, 0.06, 0.05), TEXTS[0])
    broken = box(0.4, 0.0, 0.0, 0.08, 0.05, 0.03)
    if kind == "object":
        s = scan({"crate": crate, "broken": (broken, TEXTS[1])}, obstacle=post)
    else:
        s = scan({"crate": crate}, obstacle=post)
    name = "broken" if kind == "object" else "post"
    p = next(q for q in s.parts if q.name == name)
    p.positions = p.positions.copy()
    p.positions[7, 1] = bad
    said = []
    assert physics.add_or_say_why(s, said.append), said
    parts = physics.check(s.manifest)["parts"]
    assert set(parts) == {q.name for q in s.parts} - {"support"}
    assert "not a number" in parts[name]["notes"]["stand_in"]
    assert "stand_in" not in (parts["crate"].get("notes") or {})
    assert [x for x in said if f"physics: {name} is" in x] and not [x for x in said if "crate" in x]
