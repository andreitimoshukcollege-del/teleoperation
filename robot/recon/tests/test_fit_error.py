"""A fit that raises (a torch or compile error, not a data reason) still keeps a measured mesh, but never silently: a
WARNING line with the traceback in the log, the error in the object's `why`, and a line in the build's warnings (the
manifest's scores.warnings, the summary). Seen when two threads compiled at once: the teal box became its hull and the
build exited 0 with nothing to show for it."""
from types import SimpleNamespace

import numpy as np

from teleop_recon import build, heldout, hull


def _build(lines):
    b = object.__new__(build.Build)
    pv = SimpleNamespace(group="left", name="left plate")
    seed = SimpleNamespace(id=2, P=np.zeros((5, 3)), core=np.ones(5, bool))
    b.seeds, b.seed, b.mode, b.log, b.warnings = [seed], 0, "fixed", lines.append, []
    b.fit_inputs = lambda s: ([(pv, None, None), (pv, None, None)], [object()], np.eye(4))
    b.measured_mesh = lambda s: (np.zeros((3, 3)), np.zeros((1, 3), int))
    b.depth_judge = lambda s: (lambda alts: {})
    return b


def test_a_fit_that_raises_keeps_its_hull_and_says_so(monkeypatch):
    monkeypatch.setattr(hull, "carve", lambda *a, **k: (np.zeros((3, 3)), np.zeros((1, 3), int)))
    monkeypatch.setattr(build.depthcheck, "choose", lambda accepted, scores: ("hull",))

    def boom(*a, **k):
        raise RuntimeError("Detected that you are using FX to symbolically trace a dynamo-optimized function")
    monkeypatch.setattr(heldout, "fit_and_test", boom)
    lines = []
    b = _build(lines)
    b.fit()
    r = b.results[2]
    assert r["keep"] == "hull" and r["accepted"] is False
    assert r["why"] == "fit error: RuntimeError: Detected that you are using FX to symbolically trace a " \
                       "dynamo-optimized function; kept hull"
    assert b.warnings == ["[object_2] " + r["why"]]
    assert any(str(x).startswith("WARNING [object_2] fit error: RuntimeError") for x in lines)
    assert any("Traceback" in str(x) and "boom" in str(x) for x in lines)


def test_a_clean_fit_adds_no_warning(monkeypatch):
    monkeypatch.setattr(hull, "carve", lambda *a, **k: None)
    monkeypatch.setattr(heldout, "fit_and_test", lambda *a, **k: dict(res={}, accepted=True, keep="shape"))
    monkeypatch.setattr(build, "describe", lambda res: "box")
    lines = []
    b = _build(lines)
    b.fit()
    assert b.warnings == [] and b.results[2]["keep"] == "shape"
    assert not any("WARNING" in str(x) for x in lines)


def test_a_hull_that_raises_is_a_warning_too(monkeypatch):
    def boom(*a, **k):
        raise ValueError("bad carve")
    monkeypatch.setattr(hull, "carve", boom)
    monkeypatch.setattr(heldout, "fit_and_test", lambda *a, **k: dict(res={}, accepted=True, keep="shape"))
    monkeypatch.setattr(build, "describe", lambda res: "box")
    lines = []
    b = _build(lines)
    b.fit()
    assert b.warnings == ["[object_2] hull error: ValueError: bad carve; no hull"]
