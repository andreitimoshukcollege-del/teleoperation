"""The same table after things were moved: the drawn changes repeat and stand, the rest stays, and moves.json says what happened."""
import json
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
pytest.importorskip("cv2")
pytest.importorskip("open3d")
import scan_set  # noqa: E402
from scan_sets import compose, moves, scene  # noqa: E402
from scan_sets.rig import load_rig  # noqa: E402

SCENES = os.path.join(os.path.dirname(scene.__file__), "scenes")
STILL = np.array([0.0168, 1.5876, -1.4095, -2.0064, 0.0922, 0.0057])
BASE = {"scene": "t-01", "set": "t", "seed": 3, "table": {}, "room": {}, "objects": [
    {"name": "carton-1", "asset": "made/box", "size_mm": [160, 110, 60], "at": [0.42, 0.1], "yaw_deg": 20, "look": {"kind": "print"}},
    {"name": "book-1", "asset": "made/book", "size_mm": [150, 100, 40], "at": [0.42, 0.1], "yaw_deg": 24, "on": "carton-1", "look": {"kind": "print"}},
    {"name": "tin-1", "asset": "made/can", "size_mm": [66, 66, 90], "at": [0.4, -0.2], "look": {"kind": "print"}},
    {"name": "board-1", "asset": "made/box", "size_mm": [230, 150, 18], "at": [0.6, -0.12], "yaw_deg": 80, "look": {"kind": "wood"}}]}


def after(changes, base=BASE):
    """The full description of BASE after these changes (a dict's base must lie in scenes/)."""
    return {"scene": "moved-01a", "set": "moved", "of": base["scene"], "seed": 7, "changes": changes}


@pytest.fixture
def folder(tmp_path):
    (tmp_path / "t-01.json").write_text(json.dumps(BASE))

    def put(changes):
        (tmp_path / "moved-01a.json").write_text(moves.as_text(after(changes)))
        return scene.load(str(tmp_path / "moved-01a.json"))
    return put


def test_a_moved_table_is_the_base_but_for_its_changes(folder):
    d = folder([{"name": "carton-1", "what": "put on", "at": [0.6, -0.12], "yaw_deg": 90, "on": "board-1"}, {"name": "tin-1", "what": "taken away"},
                {"name": "book-1", "what": "moved", "at": [0.3, 0.2], "yaw_deg": 0},
                {"name": "mug-1", "what": "new", "thing": {"name": "mug-1", "asset": "made/mug", "size_mm": [110, 80, 90], "at": [0.4, 0.0]}}])
    assert [t["name"] for t in d["objects"]] == ["book-1", "board-1", "carton-1", "mug-1"]      # what carries comes first
    assert "on" not in d["objects"][0] and d["seed"] == 3 and scene.load(d) == d
    assert d["again"]["of"] == "t/t-01" and d["again"]["what"]["tin-1"] == "taken away"
    now, was = ({b.name: b for b in scene.build(x)} for x in (d, scene.load(BASE)))
    for n in ("table", "board-1", "book-1", "carton-1"):                                          # the same shape and the same paint
        for p, q in zip(now[n].parts, was[n].parts):
            assert np.array_equal(p.V, q.V) and repr(p.material) == repr(q.material)
    for wrong in ([{"name": "x", "what": "slid", "at": [0, 0]}], [{"name": "tin-1", "what": "new", "thing": BASE["objects"][2]}]):
        with pytest.raises(ValueError):
            folder(wrong)


def test_moves_json_says_how_each_thing_moved(folder, tmp_path):
    d = folder([{"name": "book-1", "what": "taken away"}, {"name": "tin-1", "what": "slid", "at": [0.43, -0.16], "yaw_deg": 4},
                {"name": "carton-1", "what": "stood up", "at": [0.42, 0.1], "yaw_deg": 20, "turned_deg": [90, 0]},
                {"name": "mug-1", "what": "new", "thing": {"name": "mug-1", "asset": "made/mug", "size_mm": [110, 80, 90], "at": [0.3, 0.3]}}])
    now, was = ({b.name: b for b in scene.build(x, pictures=False) if b.kind == "object"} for x in (d, d["again"]["base"]))
    half = {n: {"left": 0.5, "right": 0.25, "any": 0.6} for n in now}
    moves.write(str(tmp_path), d["again"], now, was, {n: {"left": 0.4, "right": 0.0} for n in was}, half)
    out = json.loads((tmp_path / "moves.json").read_text())
    rows = {r["name"]: r for r in out["things"]}
    assert out["of"] == "t/t-01" and {n: r["what"] for n, r in rows.items()} == {
        "carton-1": "stood up", "book-1": "taken away", "tin-1": "slid", "board-1": "still", "mug-1": "new"}
    for n in ("carton-1", "tin-1", "board-1"):
        T = np.array(rows[n]["T"])
        assert np.abs(was[n].points() @ T[:3, :3].T + T[:3, 3] - now[n].points()).max() < 1e-9
    assert rows["tin-1"]["distance_mm"] == pytest.approx(50, abs=0.01) and rows["tin-1"]["turn_deg"] == pytest.approx(4)
    assert rows["carton-1"]["turn_deg"] == pytest.approx(90) and rows["board-1"]["T"] == np.eye(4).tolist() and rows["board-1"]["distance_mm"] == 0
    assert rows["book-1"]["T"] is None is rows["book-1"]["seen_now"] and rows["mug-1"]["T"] == now["mug-1"].T.tolist()
    assert rows["mug-1"]["seen_before"] is None and rows["tin-1"]["seen_now"] == {"left": 0.5, "right": 0.25}


def test_drawn_changes_repeat_stand_and_keep_their_sizes():
    rig = load_rig()
    robot = scene.robot_bodies(rig)
    a, b = (moves.draw([scene.load(BASE)], 2, 5, lambda base: (rig, robot, STILL)) for _ in range(2))
    a = list(a)
    assert a[0] == next(b) and [d["scene"] for d in a] == ["moved-01a", "moved-01b"] and a[0]["changes"] != a[1]["changes"]
    was = {t["name"]: t for t in BASE["objects"]}
    for doc in a:
        names = [c["name"] for c in doc["changes"]]
        assert len(set(names)) == len(names) == 2                   # half of four things
        if "carton-1" in names:                                     # what carried another only after that one
            assert "book-1" in names[:names.index("carton-1")]
        for c in doc["changes"]:
            if c["what"] in ("slid", "moved"):
                lo, hi = moves.SLID_MM if c["what"] == "slid" else moves.MOVED_MM
                assert lo - 0.1 <= 1e3 * np.hypot(*np.subtract(c["at"], was[c["name"]]["at"])) <= hi + 0.1


def test_a_lying_screwdriver_turns_about_its_own_middle():
    d = {**BASE, "objects": [{"name": "screwdriver-1", "asset": "made/screwdriver", "size_mm": [30, 30, 205], "at": [0.4, 0.1], "yaw_deg": 60, "turned_deg": [90, 0]}]}
    rig = load_rig()
    D = moves._Draw(d, "moved-01a", 5, rig, scene.robot_bodies(rig), STILL)
    assert D.change("turned")
    vase = {"name": "vase-1", "asset": "made/vase", "size_mm": [90, 90, 150], "at": [0.4, 0.1], "look": {"kind": "stripes"}}
    assert D._moved(vase, "turned") is None is D._moved({**vase, "asset": "made/box"}, "end for end")     # nobody could tell
    a, b = (moves._middle(scene.build(x, pictures=False)[-1]) for x in (d, D.d))
    assert np.abs(a - b).max() < 1e-4 and abs(D.d["objects"][0]["yaw_deg"] - 60) > 19


def test_the_repos_moved_tables_stand():
    kinds = set()
    for i, f in enumerate(sorted(f for f in os.listdir(SCENES) if f.startswith("moved-"))):
        d = scene.load(os.path.join(SCENES, f))
        kinds |= set(d["again"]["what"].values())
        assert 2 <= len(d["again"]["what"]) <= 4, f
        assert i % 4 or not compose.check(scene.build({**d, "room": {}}, pictures=False)), f         # a whole recording checks it too
    assert kinds >= {"slid", "moved", "turned", "end for end", "stood up", "put on", "taken away", "new"}


def test_only_a_later_recording_has_a_noise_of_its_own(monkeypatch):
    monkeypatch.setitem(scan_set.J, "again", "")
    assert scan_set._frame(("still", None), 4) == 100004            # what every old table was drawn by
    monkeypatch.setitem(scan_set.J, "again", "moved-01a ")
    assert scan_set._frame(("still", None), 4) == "moved-01a 100004"
