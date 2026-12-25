"""meshcheck: errors put into synthetic scans on purpose come out as what they are."""
import json

import numpy as np
import open3d as o3d
import pytest
from scipy.spatial.transform import Rotation

from teleop_recon import meshcheck as mc, scan_file
from teleop_recon.geom import apply, look_at

UP = np.array([0.0, 0.0, 1.0])
K = np.array([[700.0, 0, 639.5], [0, 700.0, 359.5], [0, 0, 1]])
EYE = np.array([400.0, -900.0, 500.0])          # one camera, in front of the objects (at -y) and above


@pytest.fixture(autouse=True)
def fewer_samples(monkeypatch):
    monkeypatch.setattr(mc, "SAMPLES", 6000)


def move(t=(0, 0, 0), deg=0.0, axis=UP, at=(0, 0, 0)):
    T = np.eye(4)
    T[:3, :3] = Rotation.from_rotvec(np.radians(deg) * np.asarray(axis, float)).as_matrix()
    T[:3, 3] = np.asarray(t, float) + at - T[:3, :3] @ at
    return T


def model(name, solids, x, y, yaw=0.0, **more):
    return dict(object=name, solids=solids, scenes={"s": [dict(calib="calib-used.json", T_base_obj=move((x / 1000, y / 1000, 0), yaw).tolist())]}, **more)


def box(size, z=None, **k):
    return dict(type="box", size_mm=list(size), T=move((0, 0, size[2] / 2 if z is None else z)).tolist(), **k)


SLAB = model("slab", [box((135, 26, 75), corner_mm=17, edge_mm=5, corner_axis="y")], 300, 0, 20, dims_mm=dict(length=135, width=75, thickness=26))
CUBE = model("cube", [box((40, 40, 40))], 450, 60)
TEE = model("tee", [box((60, 20, 20)), box((20, 20, 40), 40)], 420, -80, 30)
CAN = model("can", [dict(type="cylinder", radius_mm=30, length_mm=50, edge_mm=3, T=move((0, 0, 25)).tolist())], 200, 120)


def refs(*ds):
    return [mc.Reference(d, d["scenes"]["s"][0]["T_base_obj"]) for d in ds]


def part(d, T=np.eye(4), name="p"):
    r = refs(d)[0]
    return mc.Piece(name, apply(T, r.V), r.F)


def run(rs, pieces):
    return mc.check(rs, pieces, UP, [(K, look_at(EYE, [350.0, 0, 30]), 1280, 720)])[0]


def worst(tab, *classes):
    return max(w[c]["p95_mm"] for w in tab.values() for c in classes)


def test_a_perfect_copy_has_no_error():
    rs = refs(SLAB, CUBE, TEE, CAN)
    res = run(rs, [part(d, name=d["object"]) for d in (CAN, TEE, SLAB, CUBE)])
    assert all(o["part"] == n for n, o in res["objects"].items()) and len(res["objects"]) == 4
    for o in res["objects"].values():
        assert worst(o["as_it_stands"], *mc.CLASSES) < 0.1 and worst(o["after_move"], *mc.CLASSES) < 0.1
        assert o["move"]["shift_mm"] < 0.1 and o["move"]["turn_deg"] < 0.1
        assert all(abs(v["error"]) < 0.1 for s in o["size"].values() for v in s.values())
    assert res["common_move"]["shift_mm"] < 0.1


def test_five_millimetres_short_is_reported_as_five():
    short = json.loads(json.dumps(SLAB))
    short["solids"][0]["size_mm"][0] = 130
    o = run(refs(SLAB), [part(short, move((4, 0, 0), 3, at=(300, 0, 0)))])["objects"]["slab"]
    for s in o["size"].values():
        assert s["length"]["error"] == pytest.approx(-5, abs=0.2)
        assert abs(s["width"]["error"]) < 0.2 and abs(s["thickness"]["error"]) < 0.2


@pytest.mark.parametrize("d", [SLAB, CUBE, TEE])
def test_a_right_shape_in_a_wrong_place_is_only_moved(d):
    r = refs(d)[0]
    o = run([r], [part(d, move((6, -7, 4), 10, (0.3, 0.2, 0.93), at=r.centre))])["objects"][r.name]
    assert worst(o["as_it_stands"], "seen") > 3 and worst(o["after_move"], *mc.CLASSES) < 0.2
    m = o["move"]
    assert m["shift_mm"] == pytest.approx(np.sqrt(101), abs=0.2) and m["up_mm"] == pytest.approx(-4, abs=0.2)
    assert m["turn_deg"] == pytest.approx(10, abs=0.3)


def test_a_move_of_the_whole_scene_is_no_error_of_the_objects():
    T = move((9, 5, -3), 2, (0, 0.6, 0.8))
    rs = refs(SLAB, CUBE, TEE, CAN)
    res = run(rs, [part(SLAB, T), part(CUBE, move((12, 0, 0)) @ T), part(TEE, T), part(CAN, T)])
    assert res["common_move"]["fitted"] and res["common_move"]["turn_deg"] == pytest.approx(2, abs=0.6)
    assert res["objects"]["cube"]["move"]["shift_mm"] > 8
    assert all(res["objects"][n]["move"]["shift_mm"] < 3 for n in ("slab", "tee", "can"))
    # what lies between the objects does not depend on the common move
    b = {(x["a"], x["b"]): x for x in res["between"]}
    assert abs(b["slab", "tee"]["error_mm"]) < 0.3 and abs(b["slab", "tee"]["yaw_error_deg"]) < 0.3
    assert b["slab", "cube"]["error_mm"] > 8


def test_a_dent_no_camera_sees_counts_only_as_unseen():
    r = refs(CUBE)[0]
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(r.V), o3d.utility.Vector3iVector(r.F)).subdivide_midpoint(5)
    V = np.asarray(m.vertices).copy()
    c = r.centre
    V[(V[:, 1] > c[1] + 19.9) & (np.abs(V[:, 0] - c[0]) < 12) & (np.abs(V[:, 2] - c[2]) < 12), 1] -= 6
    o = run([r], [mc.Piece("p", V, np.asarray(m.triangles))])["objects"]["cube"]
    assert o["as_it_stands"]["scan_to_reference"]["unseen"]["p95_mm"] == pytest.approx(6, abs=0.3)
    assert worst(o["as_it_stands"], "seen", "foot") < 0.1


def test_faces_between_two_solids_are_not_surface():
    r = refs(TEE)[0]
    inside = apply(r.T, np.array([[x, y, 20.0] for x in (-5, 0, 5) for y in (-5, 0, 5)]))
    assert np.abs(r.P[:, None] - inside[None]).max(2).min() > 3
    # 10 mm from each side of the joint's faces: the solids' own distance would say 0
    assert r.distance(inside[4:5])[0] == pytest.approx(10, abs=0.3)


def test_missing_and_surplus_parts_and_the_command(tmp_path, capsys):
    (tmp_path / "ref").mkdir()
    cam = dict(kind="femto", streams=dict(color=dict(width=1280, height=720, K=[700, 700, 639.5, 359.5], pose=dict(
        T_base_cam=np.linalg.inv(look_at(EYE / 1000, [0.35, 0, 0.03])).tolist()))))
    calib = tmp_path / "calib-used.json"
    calib.write_text(json.dumps(dict(cameras=dict(left=cam))))
    for d in (SLAB, CUBE):
        d = json.loads(json.dumps(d))
        d["scenes"]["s"][0]["calib"] = str(calib)
        (tmp_path / "ref" / f"{d['object']}.json").write_text(json.dumps(d))
    ps = [part(SLAB, name="box_a"), part(CAN, move((0, 200, 0)), name="box_b")]
    png = scan_file.png_bytes(1, 1, 3, b"\x80\x80\x80")
    scan = scan_file.Scan("t", 1000, 1000, [], [scan_file.Part(p.name, p.name, "measured", p.V / 1000, np.tile(UP, (len(p.V), 1)),
                          np.zeros((len(p.V), 2)), p.F, texture_png=png) for p in ps],
                          manifest=dict(part_meta={p.name: dict(kind="object") for p in ps}))
    scan_file.save(str(tmp_path / "scan.tscan"), scan)
    args = [str(tmp_path), "--reference", str(tmp_path / "ref"), "--json", str(tmp_path / "o.json"), "--sheet", str(tmp_path / "s.jpg")]
    assert mc.main(args + ["--scene", "s"]) == 0
    res = json.loads((tmp_path / "o.json").read_text())[0]
    assert res["objects"]["slab"]["part"] == "box_a" and worst(res["objects"]["slab"]["as_it_stands"], "seen") < 0.1
    assert res["without_part"] == ["cube"] and res["surplus_parts"] == ["box_b"]
    assert "real objects without a part: cube" in capsys.readouterr().out
    assert {p.name for p in tmp_path.glob("s-*.jpg")} == {"s-slab.jpg", "s-cube.jpg", "s-scan1-box_b.jpg"}
    assert mc.main(args[:3] + ["--scene", "another"]) == 2
