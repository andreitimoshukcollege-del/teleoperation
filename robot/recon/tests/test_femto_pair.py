"""The two Femtos' tables against each other inside `calibrate` (calib/femto_pair.py)."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from teleop_recon.calib import cli, femto_pair as fp, schema
from teleop_recon.register import _axis_angle, plane_align


def _table(seed=0):
    rng = np.random.default_rng(seed)
    return np.c_[rng.uniform(0.1, 0.7, 6000), rng.uniform(-0.3, 0.3, 6000), rng.normal(0, 0.0005, 6000)]


def _moved(P, axis, deg, up=0.0):
    c = np.array([0.4, 0.0, 0.0])
    return (P - c) @ _axis_angle(axis, np.radians(deg)).T + c + [0, 0, up]


def _judge(*moves):
    return fp.judge(*(plane_align(_moved(_table(k), *m), _table(k + 10)) for k, m in enumerate(moves)))


@pytest.mark.parametrize("move", [((1, 0, 0), 2.0), ((0, 1, 0), 2.0), ((0, 0, 1), 0.0, 0.012)])
def test_a_steady_tilt_or_height_over_the_limit_is_apart(move):
    r = _judge(move, move, move)
    assert r["result"] == fp.APART and "apart" in r["why"]


@pytest.mark.parametrize("move", [((0, 0, 1), 0.0), ((0, 0, 1), 4.0), ((1, 0, 0), 0.5)])
def test_under_the_limits_nothing_is_shown(move):
    # 4 deg about the vertical is a real error that the table cannot show: the result must not read as agreement
    r = _judge(move, move, move)
    text = "\n".join(fp.lines(r))
    assert r["result"] == fp.NOT_SHOWN and "NOT SHOWN" in text and fp.BOARD_CHECK in text


@pytest.mark.parametrize("a, b", [(((1, 0, 0), 2.0), ((1, 0, 0), 2.5)), (((1, 0, 0), 2.0), ((0, 1, 0), 2.0)),
                                  (((1, 0, 0), 2.0), ((1, 0, 0), 2.0, 0.005))])
def test_halves_that_differ_show_nothing(a, b):
    # the second pair tilts by the same 2 deg in two directions
    r = _judge(a, a, b)
    assert r["result"] == fp.NOT_SHOWN and "halves differ" in r["why"]


def test_no_table_shows_nothing():
    good = plane_align(_moved(_table(), (1, 0, 0), 2.0), _table(1))
    r = fp.judge(good, good, (None, {}))
    assert r["result"] == fp.NOT_SHOWN and "no plane" in fp.lines(r)[0]


def test_halves_split_the_depth_frames():
    a, b = fp.halves([NS(depth_t=np.arange(5), depth_paths=list("abcde"), qd=np.arange(10).reshape(5, 2))])
    assert a[0].depth_paths == ["a", "b"] and b[0].depth_paths == ["c", "d", "e"] and list(b[0].depth_t) == [2, 3, 4]
    assert b[0].qd[0, 0] == 4


def _cams(ok=True):
    return {c: {"checks": {"arm_outline_px": schema.check(2.0 if ok else 9.0, 3.0, ok, "px")}} for c in ("left", "right")}


def test_apart_fails_the_file_and_not_shown_does_not():
    doc = {"cameras": _cams()}
    assert schema.overall_pass(doc)
    assert not schema.overall_pass(dict(doc, femto_pair={"result": fp.APART}))
    assert schema.overall_pass(dict(doc, femto_pair={"result": fp.NOT_SHOWN}))


def test_a_comparison_that_cannot_run_is_said_and_not_hidden(monkeypatch):
    def broken(*a, **k):
        raise RuntimeError("no depth")
    monkeypatch.setattr(fp, "clouds", broken)
    said = []
    r = cli.compare_femtos(NS(recording="r", out="o"), "t", _cams(), said.append)
    assert r["result"] == fp.NOT_SHOWN and "no depth" in r["why"] and "NOT SHOWN" in said[0]
    r = cli.compare_femtos(NS(recording="r", out="o"), "t", _cams(ok=False), said.append)
    assert "failed its own checks" in r["why"]
    assert cli.compare_femtos(NS(recording="r", out="o"), "t", {"left": _cams()["left"]}, said.append) is None


def test_the_comparison_runs_on_a_build_that_is_only_loaded(monkeypatch):
    """clouds() asks a Build that never went through its steps for the two still tables. From 2026-12-28 on static_cloud()
    wrote into something only register() made, so every calibrate said NOT SHOWN here."""
    import torch
    from teleop_recon import build as bd
    n, K = 96, np.array([[90.0, 0, 47.5], [0, 90.0, 47.5], [0, 0, 1]])
    down = np.array([[0, -1.0, 0, 0], [-1.0, 0, 0, 0.4], [0, 0, -1.0, 0.45], [0, 0, 0, 1]])     # over the table, looking at it

    def load(self):
        self.frames = [NS(cam=NS(id=c, T_depth_base=lambda: down), fixed=True, depth_t=np.arange(8.0), depth_paths=list(range(8)),
                          qd=np.zeros((8, 6)), rect=NS(K=K, w=n, h=n)) for c in ("left", "right")]

    def plates(self):
        self.plate = {c: dict(T=down, K=K, w=n, h=n, valid=np.ones((n, n), bool), img=np.full((n, n, 3), 128, np.uint8))
                      for c in ("left", "right")}

    def process(self, cf, idx):
        up = 0.0 if cf.cam.id == "left" else 0.013      # the right table stands 13 mm over the left one
        noise = np.random.default_rng(len(idx)).normal(0, 0.0005, (len(idx), n, n))
        return torch.from_numpy((0.65 - up + noise).astype(np.float32)), None, None, None

    for name, f in (("load", load), ("plates", plates), ("_process", process)):
        monkeypatch.setattr(bd.Build, name, f)
    parts = fp.clouds(["a recording"], "a calibration")
    assert len(parts) == 3 and all(len(p[c][0]) > 1000 for p in parts for c in ("left", "right"))
    r = fp.measure(parts)
    assert r["result"] == fp.APART and abs(abs(r["whole"]["height_mm"]) - 13) < 1
