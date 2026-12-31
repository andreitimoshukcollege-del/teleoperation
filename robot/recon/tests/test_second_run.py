"""The second pass as one command (teleop_recon.second: bodies, run) on the made-up table of test_second_put, with stand-ins for both
networks: one that knows the things, and a small program that hands out bodies or fails in every way a real one may."""
import json
import os
import signal
import subprocess
import sys
import types

import numpy as np
import pytest
from test_second_cut import network
from test_second_put import GROUND, H, TRUE, W, box, table  # noqa: F401  (table is a fixture)

from teleop_recon import scan_file
from teleop_recon.second import bodies, fit, put, run
from teleop_recon.second import case as cases

# <mode> <folder of its own> <in> <out> --seeds 42,7: a body for every picture and seed, as the runner in shape_net/ does it
RUNNER = '''
import json, os, sys, time
from pathlib import Path
mode, own, inp, out = sys.argv[1], *map(Path, sys.argv[2:5])
assert sys.argv[5:] == ["--seeds", "42,7"] and "PYTHONPATH" not in os.environ
calls = own / "calls"
n = len(calls.read_text()) if calls.exists() else 0
calls.write_text("x" * (n + 1))
if mode == "full" or mode == "full once" and n == 0:
    print("no room on the card")
    sys.exit(75)
if mode == "hangs":
    (own / "pid").write_text(str(os.getpid()))
    time.sleep(60)
out.mkdir(exist_ok=True)
body, failed = (own / "body.ply").read_bytes(), 0
for f in sorted(inp.glob("*.npz")):
    for end in ("", "_s7"):
        if mode == "none" or mode == "one fails" and f.stem.endswith("__1"):
            failed = 1
            continue
        if (out / f"{f.stem}{end}.json").exists():
            continue
        (out / f"{f.stem}{end}.ply").write_bytes(body[:len(body) // 2] if mode == "half" and not end else body)
        (out / f"{f.stem}{end}.json").write_text(json.dumps({"network": "stand-in 1", "peak_gpu_gb": 3.5}))
print("made")
sys.exit(failed)
'''


def ply(V, F):
    head = f"ply\nformat ascii 1.0\nelement vertex {len(V)}\nproperty float x\nproperty float y\nproperty float z\nelement face {len(F)}\nproperty list uchar int vertex_indices\nend_header\n"
    return head + "".join("%.6f %.6f %.6f\n" % tuple(v) for v in V) + "".join("3 %d %d %d\n" % tuple(f) for f in F)


@pytest.fixture
def desk(table, tmp_path, monkeypatch):  # noqa: F811
    """A scan and its state in a folder of their own, and go(mode, options): the command's exit code, its summary and what it said."""
    path, case = table
    source = os.path.dirname(path)
    (tmp_path / "scans").mkdir()
    (tmp_path / "net").mkdir()
    scan, state = tmp_path / "scans" / "a.tscan", tmp_path / "scans" / "a.state"
    scan.write_bytes(open(path, "rb").read())
    state.write_bytes(open(os.path.join(source, "a.state"), "rb").read())
    (tmp_path / "net" / "runner.py").write_text(RUNNER)
    (tmp_path / "net" / "body.ply").write_text(ply(*TRUE[0]))
    things = {}
    for n, v in case.views.items():
        d = np.stack([cases.seen_from(v["K"], v["T"], W, H, m) for m in (GROUND, *TRUE.values())])
        things[n] = np.where(d > 0, d, np.inf).argmin(0)
    monkeypatch.setattr(run, "_segment", lambda: network(things, []))
    monkeypatch.setattr(bodies.time, "sleep", lambda s: None)
    card = bodies.Card
    monkeypatch.setattr(bodies, "Card", lambda seconds, log: card(seconds, log, free=lambda: None, sleep=lambda s: None))
    monkeypatch.setenv("PYTHONPATH", "the scan's own")

    def go(mode="good", *more, say=None):
        net = f"{sys.executable} '{tmp_path}/net/runner.py' '{mode}' '{tmp_path}/net'"
        summary = tmp_path / "summary.json"
        code = run.main(["--scan", str(scan), "--state", str(state), "--net", net, "--workers", "1", "--json", str(summary), *more])
        return code, json.loads(summary.read_text())
    return types.SimpleNamespace(go=go, scan=scan, state=state, first=scan.read_bytes(), folder=tmp_path / "scans", net=tmp_path / "net", case=case,
                                 names=lambda: sorted(p.name for p in (tmp_path / "scans").iterdir()))


@pytest.fixture
def quick(monkeypatch):
    """The fit is not looked at: the first body of every thing takes its place. Returns the bodies it was given."""
    given = {}

    def choose(case, masks, belongs, new, workers, log):
        given.update(new)
        return {n: fit.Choice(*b[min(b)], 2.0, 2.5, .5, min(b), []) for n, b in new.items()}
    monkeypatch.setattr(fit, "choose", choose)
    return given


def untouched(d):
    return d.scan.read_bytes() == d.first and d.names() == ["a.state", "a.tscan"]


def test_from_the_scan_to_the_new_scan(desk, capsys):
    code, s = desk.go()
    assert code == 0 and s["exit"] == 0 and s["written"] and s["out"] == str(desk.scan) and s["first"] == str(desk.folder / "a.first.tscan")
    assert desk.names() == ["a.first.tscan", "a.state", "a.tscan"] and (desk.folder / "a.first.tscan").read_bytes() == desk.first
    assert [x["name"] for x in s["doubted"]] == ["red_box"] and s["doubted"][0]["score"] > .685
    r, = s["replaced"]
    assert r["name"] == "red_box" and r["body"] in ("1", "1_s7", "2", "2_s7") and r["gain"] > .135 and r["stands_for"] == []
    assert s["network"] == "stand-in 1" and s["card_gb"]["network"] == 3.5
    assert list(s["seconds"]) == ["read", "doubt", "pictures", "wait", "network", "fit", "put", "write", "all"]
    new = scan_file.load(str(desk.scan))
    assert new.manifest["part_meta"]["red_box"][put.FIELD]["network"] == "stand-in 1"
    V = np.asarray(next(p for p in new.parts if p.name == "red_box").positions).reshape(-1, 3)
    assert np.abs(np.ptp(V, axis=0) - (.09, .06, .07)).max() < .003
    last = capsys.readouterr().out.splitlines()[-1]
    assert last.startswith("second pass: 1 doubted, 1 replaced, ") and last.endswith(" s")

    now = desk.scan.read_bytes()                                    # once is enough
    code, s = desk.go()
    assert code == s["exit"] == 2 and "already" in s["why"] and not s["written"] and desk.scan.read_bytes() == now
    assert (desk.folder / "a.first.tscan").read_bytes() == desk.first


def test_another_file_leaves_the_scan_alone(desk, quick):
    code, s = desk.go("good", "--out", str(desk.folder / "b.tscan"))
    assert code == 0 and s["out"] == str(desk.folder / "b.tscan") and s["first"] is None and desk.scan.read_bytes() == desk.first
    assert desk.names() == ["a.state", "a.tscan", "b.tscan"] and scan_file.load(s["out"]).manifest["part_meta"]["red_box"][put.FIELD]
    assert sorted(quick["red_box"]) == ["1", "1_s7", "2", "2_s7"]


@pytest.mark.parametrize("out", [False, True])
@pytest.mark.parametrize("why", ["nothing doubted", "nothing better"])
def test_nothing_to_do_is_no_failure(desk, monkeypatch, out, why):
    if why == "nothing doubted":
        monkeypatch.setattr(cases.Case, "scores", {0: .1, 1: .1, 2: None})
        monkeypatch.setattr(run, "_segment", lambda: pytest.fail("asked"))
    else:
        monkeypatch.setattr(fit, "choose", lambda *a, **k: {})
    code, s = desk.go("good", *(["--out", str(desk.folder / "b.tscan")] if out else []))
    assert code == 0 and s["replaced"] == [] and s["written"] == out and s["first"] is None and desk.scan.read_bytes() == desk.first
    assert desk.names() == ["a.state", "a.tscan"] + ["b.tscan"] * out
    assert not out or (desk.folder / "b.tscan").read_bytes() == desk.first
    assert (s["doubted"] == [] and s["network"] is None) if why == "nothing doubted" else s["network"] == "stand-in 1"


@pytest.mark.parametrize("mode, there", [("one fails", ["2", "2_s7"]), ("half", ["1_s7", "2_s7"])])
def test_what_is_there_is_used(desk, quick, capsys, mode, there):
    code, s = desk.go(mode)
    assert code == 0 and sorted(quick["red_box"]) == there and s["replaced"][0]["body"] == there[0]
    said = capsys.readouterr().out
    assert "2 bodies are missing or no sound mesh: red_box__" in said


def test_a_full_card_is_waited_for(desk, quick, capsys):
    code, s = desk.go("full once", "--wait", "30")
    assert code == 0 and s["seconds"]["wait"] >= 10 and (desk.net / "calls").read_text() == "xx"
    assert "waiting (" in capsys.readouterr().out


@pytest.mark.parametrize("mode, exit_code, why", [("none", 1, "no body"), ("full", 75, "stayed busy")])
def test_a_failure_leaves_everything_as_it_was(desk, mode, exit_code, why):
    for more in ([], ["--out", str(desk.folder / "b.tscan")]):
        code, s = desk.go(mode, "--wait", "20", *more)
        assert code == s["exit"] == exit_code and why in s["why"] and not s["written"] and s["out"] is None and s["replaced"] == [] and untouched(desk)


def test_a_failure_while_writing_leaves_everything_as_it_was(desk, quick, monkeypatch):
    real = os.replace

    def fails(a, b):
        if str(b) == str(desk.scan):
            raise OSError("the disk is full")
        real(a, b)
    monkeypatch.setattr(run.os, "replace", fails)
    code, s = desk.go()
    assert code == 1 and "disk is full" in s["why"] and not s["written"] and s["first"] is None and untouched(desk)


def test_a_scan_that_changed_meanwhile_is_not_written_over(desk, quick, monkeypatch):
    real = put.put

    def meanwhile(*a, **k):
        desk.scan.write_bytes(b"another build's")
        return real(*a, **k)
    monkeypatch.setattr(put, "put", meanwhile)
    code, s = desk.go()
    assert code == 1 and "has changed" in s["why"] and desk.scan.read_bytes() == b"another build's" and desk.names() == ["a.state", "a.tscan"]


def test_a_card_that_fills_up_is_a_busy_card(desk, monkeypatch):
    monkeypatch.setattr(run, "_segment", lambda: (_ for _ in ()).throw(RuntimeError("CUDA out of memory")))
    code, s = desk.go()
    assert code == 75 and "full" in s["why"] and untouched(desk)


@pytest.mark.parametrize("what", ["its name", "its time", "its table"])
def test_scan_and_state_of_two_builds(desk, what):
    scan = put.physics.to_scan(scan_file.load(str(desk.scan)))
    if what == "its name":
        scan.scan_id += " again"
    elif what == "its time":
        scan.built_utc_ms += 1
    else:
        scan.manifest["scores"]["support"]["d"] = .002
    scan_file.save(str(desk.scan), scan)
    desk.first = desk.scan.read_bytes()
    code, s = desk.go()
    assert code == s["exit"] == 2 and "don't belong together" in s["why"] and untouched(desk)


@pytest.mark.parametrize("more, why", [(["--net", "/nowhere/net"], "no network at"), (["--net", ""], "no network was named"),
                                       (["--state", "/nowhere/a.state"], "no kept build state"), (["--out", "/nowhere/b.tscan"], "no folder")])
def test_what_is_missing_is_said_first(desk, monkeypatch, more, why):
    monkeypatch.setattr(run, "_segment", lambda: pytest.fail("asked"))
    code, s = desk.go("good", *more)
    assert code == s["exit"] == 1 and why in s["why"] and untouched(desk)


def test_a_kept_folder_holds_only_this_pass(desk, quick, tmp_path):
    work = tmp_path / "work"
    (work / "bodies").mkdir(parents=True)
    (work / "bodies" / "red_box__1.ply").write_text("another table's")
    (work / "bodies" / "red_box__1.json").write_text("{}")
    assert desk.go("good", "--work", str(work))[0] == 0
    assert sorted(p.name for p in (work / "pictures").iterdir()) == ["red_box__1.npz", "red_box__2.npz"]
    assert len(list((work / "bodies").iterdir())) == 8 and len(quick["red_box"]["1"][0]) == len(TRUE[0][0])


def test_a_stopped_pass_goes_on_in_its_folder(desk, quick, tmp_path):
    work, note = tmp_path / "work", tmp_path / "work" / "made_from.json"

    def go(mode):
        assert desk.go(mode, "--work", str(work), "--out", str(tmp_path / "scans" / "b.tscan"))[0] == 0
        return {f.stem: f.stat().st_mtime_ns for f in (work / "bodies").glob("*.ply")}
    before = go("one fails")
    after = go("good")
    assert set(before) == {"red_box__2", "red_box__2_s7"} and len(after) == 4 and before.items() <= after.items()
    note.write_text(json.dumps({**json.loads(note.read_text()), "red_box__1": "another table's picture"}))
    again = go("good")
    assert {n for n in again if again[n] != after[n]} == {"red_box__1", "red_box__1_s7"}


def test_a_stop_takes_the_network_with_it(desk, monkeypatch):
    real = bodies.subprocess.Popen

    def popen(*a, **k):
        p = real(*a, **k)
        signal.setitimer(signal.ITIMER_REAL, 1)
        return p
    monkeypatch.setattr(bodies.subprocess, "Popen", popen)
    before = signal.signal(signal.SIGALRM, lambda *_: os.kill(os.getpid(), signal.SIGTERM))
    try:
        code, s = desk.go("hangs")
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0)
        signal.signal(signal.SIGALRM, before)
    assert code == 1 and s["why"] == "it was stopped" and untouched(desk) and signal.getsignal(signal.SIGTERM) is signal.SIG_DFL
    with pytest.raises(ProcessLookupError):
        os.kill(int((desk.net / "pid").read_text()), 0)


def test_the_wait_is_one_for_the_whole_pass():
    said, slept, free = [], [], iter([1.0, 1.0, 30.0, 1.0, 1.0])
    card = bodies.Card(25, said.append, free=lambda: next(free), sleep=slept.append)
    card.room(22, "the network")
    assert slept == [10, 10] and len(said) == 1 and "22 GB" in said[0]
    with pytest.raises(bodies.CardBusy, match="25 s"):
        card.room(22, "painting")
    assert slept == [10, 10, 5]


def test_a_mesh_is_checked():
    V, F = TRUE[0]
    assert bodies.sound(V, F) and not bodies.sound(V, F[:50])
    assert not bodies.sound(V, np.where(F == 3, len(V), F)) and not bodies.sound(np.where(V > .3, np.nan, V), F)


def test_a_large_body_is_made_smaller(tmp_path):
    V, F = box((.3, 0), (.09, .06, .07), n=80)
    assert len(F) > bodies.TRIANGLES
    (tmp_path / "x__1.ply").write_text(ply(V, F))
    (tmp_path / "x__1.json").write_text("{}")
    got, missing, facts = bodies.read(tmp_path, {"x": ["x__1"]})
    A, B = got["x"]["1"]
    assert len(B) <= bodies.TRIANGLES and np.abs(np.ptp(A, axis=0) - (.09, .06, .07)).max() < 1e-4 and missing == ["x__1_s7"]
    assert bodies.name_of(([sys.executable, "-W", "ignore", "/a/run_x.py"], []), facts) == "run_x.py" and bodies.peak_gb(facts) is None


def test_a_folder_is_a_network_with_the_runner_of_this_repo(tmp_path):
    python = tmp_path / "env" / "bin" / "python"
    python.parent.mkdir(parents=True)
    python.write_text("#!/bin/sh\n")
    python.chmod(0o755)
    first, last = bodies.command(str(tmp_path))
    assert first == [str(python), "-W", "ignore", str(bodies.RUNNER)] and last == ["--home", str(tmp_path)] and bodies.RUNNER.is_file()


def test_it_is_a_command_of_the_program():
    r = subprocess.run([sys.executable, "-m", "teleop_recon", "second", "--help"], capture_output=True, text=True, env={**os.environ, "PYTHONPATH": str(bodies.RUNNER.parents[1])})
    assert r.returncode == 0 and "--state" in r.stdout and "Exit 0" in r.stdout
