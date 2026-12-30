"""What scan_film.py works out without Isaac: which things the plan may use, the seconds of the film, and that a film that lacks its session or
the live scan's file fails."""

import json
import os
import sys
import types

import numpy as np
import pytest

pytest.importorskip("scipy")  # the arm's convex hulls

import scan_film as film
import test_scan_world as made_up
from test_scan_beside_check import put, read

S = 1_000_000_000


def table(tmp_path, monkeypatch, states, pushed=(2, 3, 4)):
    """A table of three things apart from each other (low 2, post 3, high 4), with the live scan's truth ``states`` at the end."""
    monkeypatch.setitem(made_up.MIDDLES, "high", (0.25, 0.3, -0.175))
    m = made_up.manifest()
    m["part_meta"]["post"] = json.loads(json.dumps(m["part_meta"]["low"]))
    folder = tmp_path / "table-x"
    os.makedirs(folder)
    made_up.write(folder / "scan.tscan", m)
    there = np.eye(4)
    there[1, 3] = 0.1  # moved 10 cm in y
    things = [{"part": n, "state": states.get(n, "there"), "pose": there.tolist()} for n in ("low", "post", "high")]
    put(str(folder / "live-truth.jsonl"), [{"things": [dict(t, state="there") for t in things]}, {"things": things}])

    def chain_plan(args, **more):
        assert args[1].endswith("scan_chain_plan.py") and args[2].endswith("scan.tscan")
        put(args[3], [{"pushes": [{"target": i} for i in pushed]}])

    monkeypatch.setattr(film.subprocess, "run", chain_plan)
    return str(folder)


def test_nothing_that_changed_on_the_real_table_is_pushed_or_put_elsewhere(tmp_path, monkeypatch):
    plan = str(tmp_path / "plan.json")
    moved = film.plan_for(table(tmp_path, monkeypatch, {"high": "moved"}), plan, "tool")
    got = json.loads(read(plan))
    assert moved == [4]
    assert [p["target"] for p in got["pushes"]] == [3, 2]                 # the farthest from the change first
    assert got["moves"]["id"] == 2                                        # not the changed one, and not the arm's if there is another


def test_a_thing_taken_away_is_not_among_the_moved_ones(tmp_path, monkeypatch):
    plan = str(tmp_path / "plan.json")
    moved = film.plan_for(table(tmp_path, monkeypatch, {"high": "taken_away"}), plan, "tool")
    got = json.loads(read(plan))
    assert moved == [] and 4 not in [p["target"] for p in got["pushes"]] and got["moves"]["id"] != 4


def test_no_plan_when_everything_in_reach_has_changed(tmp_path, monkeypatch):
    with pytest.raises(film.NothingToPush, match="no thing that stays"):
        film.plan_for(table(tmp_path, monkeypatch, {"high": "moved"}, pushed=(4,)), str(tmp_path / "plan.json"), "tool")


# ---- the seconds of the film -----------------------------------------------------------------------------------------

def recorded(out, n="table-x"):
    folder = os.path.join(out, "film")
    put(f"{out}/sessions/{n}/robothost.jlog", ["XX|0|1", f"WO|0|{105 * S}|x|", f"WO|0|{100 * S}|x|"])
    put(f"{out}/sessions/{n}/corrections.jsonl", [{"kind": "move", "outcome": "Applied", "answered_ticks": int(106.5 * S), "id": 4, "part": "high"}])
    put(f"{out}/facts/{n}.json", [{"change_local_ns": 103 * S}])
    put(f"{out}/tables/{n}/live.jsonl", [{"n": 0}])
    put(f"{folder}/events.jsonl", [{"monotonic_ns": 110 * S, "event": "later"}, {"monotonic_ns": 101 * S, "event": "early", "id": 3}])
    for ns in (int(100.5 * S), 112 * S):
        put(f"{folder}/pictures/{ns}.jpg", ["x"])
    return folder, folder + "/pictures"


def test_every_second_counts_from_the_first_line_that_says_where_the_things_stand(tmp_path):
    out = str(tmp_path)
    folder, pictures = recorded(out)
    events = film.told(out, "table-x", folder, pictures, 42, "it went wrong")
    assert [(e["second"], e["event"]) for e in events] == [(1.0, "early"), (3.0, "changed on the real table"), (6.5, "correction: move Applied"), (10.0, "later")]
    got = json.loads(read(folder + "/film.json"))
    assert got == {"table": "table-x", "zero_monotonic_ns": 100 * S, "wrong": "it went wrong", "events": events}
    assert sorted(os.listdir(pictures)) == ["0000.50.jpg", "0012.00.jpg"]
    assert sorted(os.listdir(folder + "/session")) == ["corrections.jsonl", "robothost.jlog"] and os.path.exists(folder + "/live.jsonl")
    assert not os.path.exists(out + "/sessions/table-x")


def filmed(tmp_path, monkeypatch, play):
    """main() with the plan, the build and the table's run played; returns its exit code."""
    inputs = put(str(tmp_path / "inputs.json"), [{"table-x": {}}])
    monkeypatch.setattr(sys, "argv", ["x", str(tmp_path), inputs, str(tmp_path / "out"), "--live", "python", "--tables", "table-x"])
    monkeypatch.setattr(film.subprocess, "run", lambda *a, **k: types.SimpleNamespace(returncode=0))
    monkeypatch.setattr(film, "plan_for", lambda *a: [])
    monkeypatch.setattr(film.beside, "play", play)
    return film.main()


def acted_then(leave):
    """A table's run: the session's folder is there and what is done on it is called; ``leave`` says what is left of the run."""
    def play(table, name, given, a, out, starts, during, pictures):
        os.makedirs(os.path.join(out, "sessions", name))
        os.makedirs(pictures)
        during(os.path.join(out, "sessions", name))
        os.makedirs(os.path.join(out, "tables", name))
        put(os.path.join(out, "facts", name + ".json"), [{"change_local_ns": None}])
        for path, rows in leave.items():
            put(os.path.join(out, path), rows)
    return play


WHOLE = {"sessions/table-x/robothost.jlog": [f"WO|0|{S}|x|"], "sessions/table-x/corrections.jsonl": [], "tables/table-x/live.jsonl": [{"n": 0}]}


def test_a_whole_film_passes(tmp_path, monkeypatch):
    assert filmed(tmp_path, monkeypatch, acted_then(WHOLE)) == 0


@pytest.mark.parametrize("missing", sorted(WHOLE))
def test_a_film_without_its_session_or_its_reports_fails(tmp_path, monkeypatch, missing, capsys):
    assert filmed(tmp_path, monkeypatch, acted_then({k: v for k, v in WHOLE.items() if k != missing})) == 1
    assert "no film.json" in capsys.readouterr().out


def test_a_table_that_never_began_fails_the_film(tmp_path, monkeypatch, capsys):
    assert filmed(tmp_path, monkeypatch, lambda *a: "the start failed") == 1
    assert "table-x: the start failed" in capsys.readouterr().out


@pytest.mark.parametrize("wrongs, code", [
    ([None, None], 0), ([], 1), ([None, "the start failed"], 1), ([None, film.NothingToPush("x")], 3), ([film.NothingToPush("x"), "the start failed"], 1)])
def test_a_table_with_nothing_to_push_is_no_pass_and_no_fail(wrongs, code):
    assert film.ended(wrongs)[0] == code
