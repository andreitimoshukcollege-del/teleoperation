"""What scan_beside_check.py works out without Isaac: the truth for each report, what it reads back from a session, table.txt (docs/metrics.md
section 13, "The live scan beside the simulation"), and that a run without reports or without a session fails."""

import json
import os
import subprocess
import sys
import types

import pytest

import scan_beside_check as beside

S = 1_000_000_000


def put(path, rows):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        for r in rows:
            f.write((r if isinstance(r, str) else json.dumps(r)) + "\n")
    return path


def read(path):
    with open(path, encoding="utf-8") as f:
        return f.read()


# ---- the truth that goes with what the live scan said ----------------------------------------------------------------

def test_the_truth_is_the_tables_first_line_until_the_change_and_its_last_from_then_on(tmp_path):
    table, said = str(tmp_path / "table-x"), str(tmp_path / "said")
    put(table + "/live-truth.jsonl", [{"things": "old", "new": []}, {"things": "between", "new": []}, {"things": "now", "new": ["ball"]}])
    put(table + "/story.json", [{"name": "x"}])
    put(said + "/live.jsonl", [{"n": k, "picture_time": k * S} for k in range(5)])
    beside.truth(table, said, put(str(tmp_path / "facts.json"), [{"change_picture_ns": 3 * S}]))
    got = [json.loads(x) for x in read(said + "/live-truth.jsonl").splitlines()]
    assert [(r["n"], r["things"], r["new"]) for r in got] == [(k, "old", []) for k in range(3)] + [(k, "now", ["ball"]) for k in (3, 4)]
    assert json.loads(read(said + "/story.json")) == {"name": "x", "first_after_n": 3}


def test_without_the_change_all_is_the_first_truth_and_without_reports_there_is_none(tmp_path):
    table, said = str(tmp_path / "table-x"), str(tmp_path / "said")
    put(table + "/live-truth.jsonl", [{"things": "old", "new": []}, {"things": "now", "new": []}])
    put(table + "/story.json", [{}])
    facts = put(str(tmp_path / "facts.json"), [{"change_picture_ns": None}])
    os.makedirs(said)
    beside.truth(table, said, facts)
    assert os.listdir(said) == []
    put(said + "/live.jsonl", [{"n": 0, "picture_time": 9 * S}])
    beside.truth(table, said, facts)
    assert json.loads(read(said + "/live-truth.jsonl"))["things"] == "old"
    assert json.loads(read(said + "/story.json"))["first_after_n"] == 1


# ---- what is read back from a session --------------------------------------------------------------------------------

def wo(ticks, **at):
    """RobotHost's line of where the things stand: id -> x in metres."""
    return f"WO|0|{ticks}|x|" + ";".join(f"{i[1:]}:{x}:0:0:0:0:0:1" for i, x in at.items())


def session(path, corrections=(), jlog=(), heard=None):
    put(path + "/corrections.jsonl", list(corrections))
    put(path + "/robothost.jlog", list(jlog))
    if heard is not None:
        put(path + "/live.jsonl", heard)
    return path


def test_the_farthest_an_untouched_thing_went(tmp_path):
    here = session(str(tmp_path / "s"),
                   corrections=[{"id": 2, "outcome": "Applied"}, {"id": 5, "outcome": "Refused"}],
                   jlog=[wo(1, i2=0.0, i3=0.0, i4=0.0, i5=1.0),
                         "WC|0|2|0:1:3;",                                # the arm touches 3
                         wo(3, i2=0.5, i3=0.4, i4=0.0003, i5=1.0001),
                         wo(4, i2=0.0, i3=0.0, i4=0.0001, i5=1.0002)])
    far, which = beside.places(here)
    assert which == 4 and far == pytest.approx(0.3)                      # not the corrected 2 nor the touched 3; a refusal corrects nothing


# ---- table.txt -------------------------------------------------------------------------------------------------------

def report(n, picture_s, age_ms, state="there"):
    return {"n": n, "picture_time": int(picture_s * S), "shift_ticks": 1000, "arrived_ticks": int(picture_s * S) + 1000 + int(age_ms * 1e6),
            "things": [{"part": "cup", "state": state}]}


HEAD = "thing,truth,outcome,thing_position_error_mm,thing_rotation_error_deg,change_notice_s,corrections,false_correction_count\n"


def made_up(out, name="table-x", travel=0.00005, rows="cup,moved,right,4.2,1.5,2.4,1,0\njar,still,right,,,,,\n", starts=True):
    put(f"{out}/facts/{name}.json", [{"ms": [50.0, 20.0, 90.0], "starts_asked": 4 if starts else 0, "starts_read": 3, "pairs_shown": 5,
                                      "starts_behind_ms": [10.0, 40.0, 30.0]}])
    session(f"{out}/sessions/{name}",
            corrections=[{"part": "cup", "id": 2, "outcome": "Applied"}, {"part": "cup", "id": 2, "outcome": "Refused", "kind": "move", "why": "touched",
                                                                           "stopped_by": "arm"}],
            jlog=[wo(1, i3=0.0), wo(2, i3=travel)],
            heard=[report(0, 10.0, 80), report(1, 10.25, 120, "moved"), {"bad": "not a report"}, report(2, 10.5, 300, "moved")])
    put(f"{out}/tables/{name}/live.jsonl", [{}] * 6)
    put(f"{out}/logs/{name}-bridge.log", ["[1.0s] real-time factor 0.99", "[2.0s] real-time factor 1.00, 60 frames", "bye"])
    put(f"{out}/score/{name}/metrics.csv", [HEAD + rows.rstrip("\n")])


def test_every_figure_of_the_table(tmp_path):
    out, faults = str(tmp_path), []
    made_up(out)
    text = beside.summary(out, ["table-x"], faults)
    assert "4.0 reports a second" in text                                 # 3 good reports over 0.5 s of pictures: (3 - 1) / 0.5
    assert "50 ms each (worst 90)" in text
    assert "3 of 6 heard, 1 bad" in text
    assert "age when heard 120 ms (worst 300)" in text
    assert "starts: read before 3 of 5 pairs, 30 ms older" in text
    assert "simulation: real-time factor 1.00, 60 frames" in text
    assert "untouched things moved at most 0.050 mm (id 3)" in text and faults == [] and "FAULT" not in text
    cup, = [x for x in text.splitlines() if x.strip().startswith("cup")]
    for part in ("moved", "right", "off 4.2 mm 1.5 deg", "right after 2.4 s", "corrections 1, false 0", "last word: moved", "{'move touched by arm': 1}"):
        assert part in cup
    assert "jar" not in text                                             # still, right and never corrected: not listed
    assert "with starts, 1 tables: moved: 1 right" in text
    assert read(out + "/table.txt").strip() == text.strip()


def test_an_untouched_thing_that_moved_more_than_a_tenth_of_a_millimetre_is_a_fault(tmp_path):
    out, faults = str(tmp_path), []
    made_up(out, travel=0.00011, starts=False)
    text = beside.summary(out, ["table-x"], faults)
    assert faults == ["table-x: an untouched thing moved 0.11 mm"] and "FAULT: more than 0.1 mm" in text and "starts: none" in text


# ---- a run without reports or without a session fails ----------------------------------------------------------------

def test_a_table_the_scorer_refuses_is_a_fault(tmp_path, monkeypatch):
    out = str(tmp_path)
    asked = []

    def ran(args, **more):
        if args[1] == "build":
            return types.SimpleNamespace(returncode=0)
        asked.append(args)
        bad = "table-a" in args[args.index("--reports") + 1]
        said = "table-a: left out, no session of it\nscene-correct: no table-*/ with reports\n" if bad else "PASS\n"
        return types.SimpleNamespace(returncode=64 if bad else 0, stdout=said)

    monkeypatch.setattr(beside.subprocess, "run", ran)
    wrong = beside.score(out, ["table-a", "table-b"], "at-rest")
    assert len(wrong) == 1 and wrong[0].startswith("table-a: scene-correct: scene-correct: no table-*/")
    assert len(asked) == 2 and all("--sessions" in a for a in asked)


def test_a_scorer_that_does_not_build_scores_nothing(tmp_path, monkeypatch):
    monkeypatch.setattr(beside.subprocess, "run", lambda *a, **k: types.SimpleNamespace(returncode=1))
    assert [w.split(":")[0] for w in beside.score(str(tmp_path), ["table-a", "table-b"], "at-rest")] == ["table-a", "table-b"]


def checked(tmp_path, monkeypatch, tables, play, scored=lambda out, names, corrector: []):
    """main() with the table's run and the scorer played; returns (exit code, table.txt)."""
    inputs = put(str(tmp_path / "inputs.json"), [{n: {} for n in ("table-x", "table-y")}])
    monkeypatch.setattr(sys, "argv", ["x", str(tmp_path), inputs, str(tmp_path / "out"), "--live", "python", "--tables", tables])
    monkeypatch.setattr(beside, "play", play)
    monkeypatch.setattr(beside, "score", scored)
    rc = beside.main()
    return rc, read(str(tmp_path / "out" / "table.txt"))


def test_a_table_that_did_not_run_fails_the_check_and_the_others_run(tmp_path, monkeypatch, capsys):
    ran = []

    def play(table, name, given, a, out, starts):
        ran.append(name)
        if name == "table-x":
            raise KeyError("calib")

    rc, text = checked(tmp_path, monkeypatch, "table-x,table-y", play)
    assert rc == 1 and ran == ["table-x", "table-y"] and "FAULT table-x: KeyError" in text
    assert capsys.readouterr().out.rstrip().endswith("FAIL")


def test_a_fault_of_the_scorer_alone_fails_the_check(tmp_path, monkeypatch, capsys):
    rc, text = checked(tmp_path, monkeypatch, "table-x", lambda *a: None, lambda *a: ["table-x: scene-correct: no session"])
    assert rc == 1 and "FAULT table-x: scene-correct: no session" in text and capsys.readouterr().out.rstrip().endswith("FAIL")


def test_a_run_of_no_table_does_not_pass(tmp_path, monkeypatch, capsys):
    rc, _ = checked(tmp_path, monkeypatch, "", lambda *a: None)
    assert rc == 1 and capsys.readouterr().out.rstrip().endswith("FAIL")


def test_tables_that_run_and_score_clean_pass(tmp_path, monkeypatch, capsys):
    rc, _ = checked(tmp_path, monkeypatch, "table-x", lambda *a: None)
    assert rc == 0 and capsys.readouterr().out.rstrip().endswith("PASS")


# ---- one table with a made-up host and live scan ---------------------------------------------------------------------

LIVE = """import sys, time
a = dict(zip(sys.argv[1::2], sys.argv[2::2]))
if "%(mode)s" == "dies":
    sys.exit(3)
open(a["--ready"], "w").close()
time.sleep(60)
"""


def played(tmp_path, monkeypatch, host_exit, mode):
    here, out = tmp_path / "here", tmp_path / "out"
    put(str(here / "scan_host.sh"), ['echo "$1" >> "%s"' % (tmp_path / "host.txt"), f"exit {host_exit}"])
    put(str(here / "scan_live_beside.py"), [LIVE % {"mode": mode}])
    put(str(tmp_path / "table-x" / "scan.tscan"), ["scan"])
    for p in ("logs", "facts", "sessions", "tables", "work"):
        os.makedirs(out / p)
    monkeypatch.setattr(beside, "HERE", str(here))
    a = types.SimpleNamespace(live=sys.executable, calm=0.0, seconds=0.0, port_base=1, corrector="at-rest")
    given = dict(calib="c", before="b", after="a", takes="t")
    wrong = beside.play(str(tmp_path / "table-x"), "table-x", given, a, str(out), True)
    return wrong, read(str(tmp_path / "host.txt")).split()


def test_a_host_that_does_not_start_is_said(tmp_path, monkeypatch):
    wrong, asked = played(tmp_path, monkeypatch, 1, "waits")
    assert wrong == "the start failed: logs/table-x.txt" and asked == ["start"]
    assert os.listdir(tmp_path / "out" / "sessions") == []


def test_a_live_scan_that_never_gets_ready_is_said_and_the_host_is_stopped(tmp_path, monkeypatch):
    wrong, asked = played(tmp_path, monkeypatch, 0, "dies")
    assert wrong == "the live scan was not ready: logs/table-x-live.txt" and asked == ["start", "stop"]
    assert os.listdir(tmp_path / "out" / "sessions") == []


def test_waiting_for_a_file(tmp_path):
    there = put(str(tmp_path / "f"), ["x"])
    sleeper = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(30)"])
    try:
        assert beside.wait_for(there, sleeper, 5) and not beside.wait_for(there + "x", sleeper, 0.3)
    finally:
        sleeper.kill()
        sleeper.wait()
    assert not beside.wait_for(there, sleeper, 5)                        # it has ended: nothing to wait for
