"""femtod's C++ motion check (motionScore, lagPartner, stillRun: the functions the ring and a still's pre-request
selection use) against robot/femto/motion_check.py's golden (tests/data/motion_check_golden.json), through the binary's
hidden --motion-golden hook. A disagreement here is a definition question for docs/femtod-protocol.md section 5: settle
which side is wrong, do not adapt either to pass."""

import json
import os
import subprocess

import pytest

from test_femtod_lib import binary

GOLDEN = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data", "motion_check_golden.json")
PIXEL_MM = 20


def _run(g, tmp_path, pairs):
    path = tmp_path / "golden.txt"
    t_mean, t_frac = g["thresholds"]["mean_mm"], g["thresholds"]["changed_frac"]
    lines = ["%d %d %d %r %r %r %r %d" % (g["width"], g["height"], len(g["frames"]), g["fps"], g["lag_s"], t_mean, t_frac, PIXEL_MM),
             " ".join(str(int(round(t * 1e6))) for t in g["stamps_s"]),
             "%d %s" % (len(pairs), " ".join("%d %d" % ab for ab in pairs))]
    lines += [" ".join(map(str, f)) for f in g["frames"]]
    path.write_text("\n".join(lines) + "\n")
    out = subprocess.run([binary(), "--motion-golden", str(path)], stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=30)
    assert out.returncode == 0, out.stderr.decode()
    return json.loads(out.stdout)


def _same_score(a, b, what):
    assert a["n"] == b["n"], what
    for k in ("mean_mm", "changed_frac"):
        if b[k] is None:
            assert a[k] is None, (what, k, a, b)
        else:
            assert a[k] == pytest.approx(b[k], abs=1e-9), (what, k, a, b)


def test_motion_check_matches_the_python_golden(tmp_path):
    with open(GOLDEN) as f:
        g = json.load(f)
    pairs = [(p["a"], p["b"]) for p in g["pairs"]]
    got = _run(g, tmp_path, pairs)
    assert [s["partner"] for s in got["series"]] == [s["partner"] for s in g["series"]]
    for a, b in zip(got["series"], g["series"]):
        _same_score(a, b, "series frame %d" % b["i"])
    for a, b in zip(got["pairs"], g["pairs"]):
        _same_score(a, b, "pair %d-%d" % (b["a"], b["b"]))
    assert got["moves"] == g["moves"]
    assert got["still_run_start"] == g["still_run_start"]


def test_motion_golden_hook_refuses_a_short_file(tmp_path):
    path = tmp_path / "short.txt"
    path.write_text("4 4 2 5 0.4 3 0.005 20\n0 200000\n0\n1 2 3\n")
    out = subprocess.run([binary(), "--motion-golden", str(path)], stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=30)
    assert out.returncode == 2 and b"ends early" in out.stderr
