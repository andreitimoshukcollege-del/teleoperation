"""Nearly flush stacks, flush pairs and flat letters: shapes, the deal over twelve tables, and how a pile lies on the table."""
import json
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
cv2 = pytest.importorskip("cv2")
from scan_sets import compose, flush, mixed, scene, shapes  # noqa: E402


@pytest.mark.parametrize("form, fills", [("t", 20 * 60 + 20 * 60), ("l", 20 * 60 + 20 * 60), ("u", 2 * 20 * 80 + 20 * 20)])
def test_a_letter_is_closed_and_as_large_as_asked(form, fills):
    parts = shapes.MADE[f"letter_{form}"]((60, 80, 13), {"thick_mm": 20}, np.random.default_rng(1))
    V, F, _ = shapes.joined(parts)
    assert shapes.is_closed(F) and np.allclose(np.ptp(V, axis=0) * 1e3, (60, 80, 13)) and [p.material.name for p in parts] == ["body"]
    assert 1e9 * shapes.volume(V, F) == pytest.approx(13 * fills)


@pytest.mark.parametrize("seed", range(5))
def test_twelve_tables_are_dealt_as_asked(seed):
    old, new = mixed.hand(12, seed, evenings=True), flush.deal(mixed.hand(12, seed, evenings=True), seed)
    F = [c["flush"] for c in new]
    assert sorted(f["stack"] for f in F if f["stack"]) == ["books"] * 3 + ["boxes"] * 2 + ["mixed"] and sorted(f["pair"] for f in F if f["pair"]) == ["small boxes", "tins"]
    assert not any(f["stack"] and f["pair"] for f in F) and sum(bool(f["letters"]) for f in F) == 6 and sum(c["cables"] for c in new) == 6
    assert (sum(bool(f["letters"] and f["stack"]) for f in F), sum(bool(f["letters"] and f["pair"]) for f in F)) == (3, 1)
    assert sorted("".join(f["letters"] for f in F)) == sorted("tlu" * 4) and all(len(set(f["letters"])) == len(f["letters"]) for f in F)
    assert [c["detail"] for c in new].count("rich") == [c["detail"] for c in new].count("plain") == 4
    for a, b in zip(old, new):
        assert b["many"] == max(a["many"], flush.count(b["flush"]) + 3) and {k: b[k] for k in a if k not in ("cables", "many")} == {k: a[k] for k in a if k not in ("cables", "many")}
    with pytest.raises(ValueError):
        flush.deal(new[:6], seed)


def _outline(body, of):
    """The body's outline in the axes of ``of``, mm, and its lowest and highest point."""
    P = 1e3 * (body.points() - of.T[:3, 3]) @ of.T[:3, :3]
    return cv2.convexHull(P[:, :2].astype(np.float32))[:, 0], P[:, 2].min(), P[:, 2].max()


def _at_middle(h, k):
    """Where an outline crosses the axis k: (highest, lowest)."""
    a, b, o = h, np.roll(h, -1, 0), 1 - k
    m = (a[:, o] <= 0) != (b[:, o] <= 0)
    x = a[m, k] + a[m, o] / (a[m, o] - b[m, o]) * (b[m, k] - a[m, k])
    return np.array([x.max(), x.min()])


@pytest.mark.parametrize("seed, what, detail", [(1, ("books", "tins", "tu"), "plain"), (2, ("boxes", "small boxes", "lt"), "rich"), (3, ("mixed", None, "ul"), "between"), (4, ("books", None, ""), "rich")])
def test_a_pile_lies_nearly_flush_and_two_of_three_look_alike(seed, what, detail):
    pytest.importorskip("open3d")
    what = dict(zip(("stack", "pair", "letters"), what))
    card = {**mixed.hand(6, seed, evenings=True)[0], "crowd": seed == 3, "cables": False, "detail": detail, "flush": what, "many": flush.count(what) + 3}
    d = mixed.table("t-01", seed, card)
    assert d == mixed.table("t-01", seed, card) and len(d["objects"]) == card["many"]
    bodies = scene.build(scene.load(json.loads(scene.as_text(d))), pictures=False)
    assert not compose.check(bodies)
    B, O = {b.name: b for b in bodies}, {o["name"]: o for o in d["objects"]}
    new = d["objects"][3:]
    piles = [new[:3]] + ([new[3:5]] if what["pair"] else [])
    for pile in piles:
        assert "on" not in pile[0] and [o["on"] for o in pile[1:]] == [o["name"] for o in pile[:-1]]
        assert sum(o["size_mm"][2] for o in pile) <= 115 and not any(o.get("on") == pile[-1]["name"] for o in d["objects"])
        for a, b in zip(pile, pile[1:]):
            (low, _, top), (up, foot, _) = _outline(B[a["name"]], B[a["name"]]), _outline(B[b["name"]], B[a["name"]])
            assert abs(foot - top) < 0.01 and abs(b["yaw_deg"] - a["yaw_deg"]) <= 3.001
            for k in (0, 1):
                assert (np.abs(_at_middle(up, k) - _at_middle(low, k)) >= 0.97).all() and (np.abs(_at_middle(up, k) - _at_middle(low, k)) <= 8.03).all()
    for L, W, H in (o["size_mm"] for o in new[:3]):
        assert 2 * (L + W) * H / (L * W + 2 * (L + W) * H) >= 0.4999
    looks = [o["look"] for o in new[:3]]
    off = {(i, j): np.abs(np.subtract(looks[i]["colour"], looks[j]["colour"])).max() for i, j in ((0, 1), (0, 2), (1, 2))}
    (i, j), least = min(off.items(), key=lambda x: x[1])
    assert least <= 0.03 and {**looks[i], "colour": 0} == {**looks[j], "colour": 0} and sorted(off.values())[1] > 0.25
    letters = [O[n] for n in O if n.startswith("letter")]
    assert [o["asset"][-1] for o in letters] == list(what["letters"])
    if letters:
        thin, thick = sorted(letters, key=lambda o: o["size_mm"][2])
        assert 8 <= thin["size_mm"][2] <= 12 and 12.5 <= thick["size_mm"][2] <= 15 and sum(min(o["look"]["colour"]) >= 0.88 for o in letters) >= 1
        for o in letters:
            t, s = o["look"]["thick_mm"], min(o["size_mm"][:2])
            assert t >= 12 and 0.26 <= t / s <= 0.38 and 40 <= s and max(o["size_mm"]) <= 80 and o["look"]["kind"] == "plain"
    if detail == "plain":
        assert all(o["look"]["kind"] == "plain" for o in new)
