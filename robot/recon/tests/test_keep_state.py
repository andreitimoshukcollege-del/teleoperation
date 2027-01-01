"""`build --keep-state FILE`: the scan is the same with it, without it and when the keeping fails; a state is never another scan's.
The build here is the real one from the command down to the written file, with made-up steps in place of those that look at pictures."""
import datetime
import os
import types

import pytest

from teleop_recon import build, build_cli, scan_file, warm
from teleop_recon.second import case as cases, state
from test_atlas_export import JOINTS, _export_parts
from test_second_state import made_up
from test_warm import client, finish, sock, start  # noqa: F401 (sock is a fixture)

BUILT = datetime.datetime(2026, 12, 20, 21, 41, 0, 123000, datetime.timezone.utc)
KNOWN = "seeds plane median_depth held_depth view_list results stacks arm_kept V F fit_inputs".split()


class Made(build.Build):
    kept_things = ()

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.built, self.scan_id = BUILT, "2026-12-20-2141"
        self.frames, self.keys, self.plate = [types.SimpleNamespace(fixed=True)], [], {}

    def nothing(self, *a):
        return []
    load = arm_frames = arm_begin = plates = pair = settle = surface = keyframes = mesh = arm_fix = objects = name_parts = nothing

    def pair_contradicted(self):
        return False

    def keep_old(self):
        self.kept = types.SimpleNamespace(things=list(self.kept_things))

    def fit(self):
        known = made_up()[0]
        for k in KNOWN:
            setattr(self, k, getattr(known, k))

    def parts_geometry(self):
        return _export_parts()

    def texture(self, parts):
        return parts

    def joints(self):
        return JOINTS

    def manifest(self, parts):
        return dict(warnings=list(self.warnings))

    def captured_utc_ms(self):
        return 1


@pytest.fixture
def run(tmp_path, monkeypatch, capsys):
    """run(name, *options): (exit code, the scan's bytes or None, the log without its seconds and the summary)."""
    monkeypatch.setattr(build, "Build", Made)
    monkeypatch.setattr(build, "Ahead", lambda: types.SimpleNamespace(encode=lambda x: None,
                                                                     pool=types.SimpleNamespace(shutdown=lambda **k: None)))
    monkeypatch.chdir(tmp_path)

    def go(*options, by=build_cli.build):
        if os.path.exists("a.tscan"):
            os.remove("a.tscan")
        code = by(["--recording", "r", "--calib", "c", "--no-wires", "--out", "a.tscan", *options])
        out = capsys.readouterr().out.split("recon_scan_build_s")[0]
        return code, open("a.tscan", "rb").read() if os.path.exists("a.tscan") else None, [x for x in out.splitlines() if not x.startswith("[")]
    return go


def test_the_scan_is_the_same_with_and_without_it(run):
    code, scan, log = run()
    assert code == 0 and os.listdir() == ["a.tscan"] and not any("state" in x for x in log)
    code, with_it, log2 = run("--keep-state", "a.state")
    assert code == 0 and with_it == scan and sorted(os.listdir()) == ["a.state", "a.tscan"]
    said = [x for x in log2 if x not in log]
    assert len(said) == 1 and said[0].startswith("  state kept for a second pass: ") and [x for x in log2 if x not in said] == log
    s, written = state.State("a.state"), scan_file.load("a.tscan")
    assert s.get("scan") == dict(scan_id=written.scan_id, built_utc_ms=written.built_utc_ms)
    assert s.get("table")["ids"] == [0, 1] and s.has("seed/1")


def test_a_keeping_that_fails_costs_a_line_and_nothing_else(run, monkeypatch):
    _, scan, _ = run("--keep-state", "a.state")
    monkeypatch.setattr(state, "_view", lambda v: 1 / 0)
    code, again, log = run("--keep-state", "a.state")
    assert code == 0 and again == scan and os.listdir() == ["a.tscan"]          # the earlier scan's state is gone, and no half of a new one
    assert [x for x in log if "state" in x] == ["WARNING [kept state] ZeroDivisionError: division by zero; the scan goes on as before this step"]
    code, again, log = run("--keep-state", "no/such/folder/a.state")
    assert code == 0 and again == scan and sum("WARNING [kept state] FileNotFoundError" in x for x in log) == 1


def test_an_old_state_that_cannot_go_is_no_reason_to_fail(run):
    os.mkdir("a.state")
    code, scan, log = run("--keep-state", "a.state")
    assert code == 0 and scan and sum("WARNING [kept state]" in x for x in log) == 2


def test_the_state_of_a_scan_with_a_told_table_holds_what_the_pass_reads(run, monkeypatch):
    known, outline = made_up()[0], [{"kind": "not_seen", "from": [0, 0, 0], "to": [1, 0, 0], "why": "carried on under object_1"}]

    def parts_geometry(self):
        assert os.path.exists("a.state")                # it was kept before the table is drawn, which needs more than the fit left
        self.median_depth = self.view_list = self.seeds = None
        parts = _export_parts()
        assert len(parts) > 1
        for p, name in zip(parts, ("support", "object_1")):
            p.update(name=name, meta=dict(kind=name.split("_")[0]))
        parts[0]["meta"]["outline"] = outline
        return parts[:2]
    monkeypatch.setattr(Made, "parts_geometry", parts_geometry)
    monkeypatch.setattr(Made, "manifest", lambda self, parts: dict(part_meta={p["name"]: p["meta"] for p in parts}))
    assert run("--keep-state", "a.state")[0] == 0
    assert scan_file.load("a.tscan").manifest["part_meta"]["support"]["outline"] == outline
    c = cases.Case("a.tscan", state.State("a.state"))
    assert list(c.parts) == ["object_1"] and c.name == {1: "object_1"} and not c.lost and [s.id for s in c.seeds] == [0, 1]
    assert (c.plane[0] == known.plane[0]).all() and c.plane[1] == known.plane[1] and (c.fixed[0][1] == known.median_depth["left"][1]).all()
    assert list(c.views) == ["left plate", "wrist k0"] and len(c.armd) == 3 and (c.inputs[1][0][1] == known.fit_inputs(known.seeds[1])[0][0][1]).all()


@pytest.mark.parametrize("step", ["objects", "texture"])
def test_a_build_that_fails_leaves_no_state(run, monkeypatch, step):
    run("--keep-state", "a.state")

    def fails(*a):
        raise ValueError(step)
    monkeypatch.setattr(Made, step, fails)
    with pytest.raises(ValueError):
        run("--keep-state", "a.state")
    assert os.listdir() == []


def test_a_broken_card_goes_on_up(run, monkeypatch):
    def broken(*a):
        raise RuntimeError("CUDA error: an illegal memory access was encountered")
    monkeypatch.setattr(state, "save", broken)
    with pytest.raises(RuntimeError):
        run("--keep-state", "a.state", by=warm._served)


def test_a_re_scan_that_takes_things_over_keeps_nothing_and_says_so(run, monkeypatch):
    run("--keep-state", "a.state")
    monkeypatch.setattr(Made, "kept_things", ("a mug", "a box"))
    code, scan, log = run("--keep-state", "a.state", "--pair-dir", "pairs")
    assert code == 0 and scan and "a.state" not in os.listdir()
    assert sum("state not kept: 2 things are taken over" in x for x in log) == 1
    monkeypatch.setattr(Made, "kept_things", ())
    assert run("--keep-state", "a.state", "--pair-dir", "pairs")[0] == 0 and state.State("a.state").has("seed/0")


def test_through_the_warm_server(run, sock):
    _, scan, _ = run()
    srv, t = start(sock, warm._served)
    try:
        code, warm_scan, _ = run("--keep-state", "a.state", by=lambda argv: client(argv, sock)[0])
        os.remove("a.state")
        code2, warm_scan2, _ = run(by=lambda argv: client(argv, sock)[0])
    finally:
        finish(srv, t)
    assert code == code2 == 0 and warm_scan == warm_scan2 == scan and os.listdir() == ["a.tscan"]


def test_the_state_is_not_put_over_the_scan(run):
    run()
    with pytest.raises(SystemExit) as e:
        build_cli.build(["--recording", "r", "--calib", "c", "--out", "a.tscan", "--keep-state", "./a.tscan"])
    assert e.value.code == 2 and os.path.getsize("a.tscan")
