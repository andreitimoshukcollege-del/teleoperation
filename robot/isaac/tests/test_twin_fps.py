"""Two JetRover twins on one GPU machine (twin-fps): the opt-in frame-rate options of the recipe and the bridge, and
scripts/gpu/twin_fps.py's readings, without Isaac."""

import importlib.util
import os
import re
import subprocess

import pytest

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))


def twin_fps():
    spec = importlib.util.spec_from_file_location("twin_fps", os.path.join(REPO, "scripts", "gpu", "twin_fps.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


# --- isaac-jetrover-host's cores and options ------------------------------------------------------------------------------

def _cores_block() -> str:
    """The recipe's lines that choose each twin's cores and extra options, as bash."""
    text = open(os.path.join(REPO, "justfile"), encoding="utf-8").read()
    start = text.index("    case \"$TWIN\" in 0) bridge_cpus=2-5 ;; *) bridge_cpus=26-29 ;; esac\n")
    end = text.index("    [ ${#renderer_extra[@]} = 0 ]", start)
    return "\n".join(line[4:] for line in text[start:end].splitlines())


def _cores(twin: int, cpus: str = "", rargs: str = "", bargs: str = "", stagger: str = "", nproc: int = 32):
    script = ("set -euo pipefail\nnproc() { echo %d; }\nhostname() { echo gpu; }\n" % nproc + _cores_block() +
              '\necho "B=$bridge_cpus R=$renderer_cpus RX=${renderer_extra[*]:-} BX=${bridge_extra[*]:-}"\n')
    env = dict(os.environ, TWIN=str(twin), CPUS=cpus, RARGS=rargs, BARGS=bargs, STAGGER=stagger)
    r = subprocess.run(["bash", "-c", script], capture_output=True, text=True, env=env)
    if r.returncode != 0:
        raise RuntimeError(r.stderr.strip())
    return r.stdout.strip().splitlines()[-1]


def test_without_options_each_twin_gets_the_cores_it_always_had():
    assert _cores(0) == "B=2-5 R=8-23 RX= BX="
    assert _cores(1) == "B=26-29 R=8-23 RX= BX="
    assert _cores(1, "shared") == "B=26-29 R=8-23 RX= BX="


def test_the_ccd_plan_puts_each_twin_on_its_own_ccd_away_from_the_bridges_cores():
    def cpus(spec):
        out = set()
        for part in spec.split(","):
            a, _, b = part.partition("-")
            out |= set(range(int(a), int(b or a) + 1))
        return out

    plans = {}
    for twin in (0, 1):
        m = re.match(r"B=(\S+) R=(\S+)", _cores(twin, "ccd"))
        plans[twin] = (cpus(m.group(1)), cpus(m.group(2)))
    ccd = {0: set(range(0, 8)) | set(range(16, 24)), 1: set(range(8, 16)) | set(range(24, 32))}
    for twin, (bridge, renderer) in plans.items():
        assert bridge | renderer <= ccd[twin]  # one CCD each
        siblings = {c + 16 if c < 16 else c - 16 for c in bridge}
        assert not renderer & (bridge | siblings)  # never on a bridge's core, nor its second thread
    assert not (plans[0][0] | plans[0][1]) & (plans[1][0] | plans[1][1])


def test_an_explicit_plan_names_each_twins_bridge_and_renderer_cores():
    plan = "2-5:0-1,6-7 10-13:8-9,14-15"
    assert _cores(0, plan).startswith("B=2-5 R=0-1,6-7 ")
    assert _cores(1, plan).startswith("B=10-13 R=8-9,14-15 ")
    with pytest.raises(RuntimeError, match="names no"):
        _cores(1, "2-5:0-1")
    with pytest.raises(RuntimeError, match="32 CPUs"):
        _cores(0, "ccd", nproc=24)


def test_extra_options_and_the_stagger_reach_the_bridge_and_the_renderer():
    assert _cores(0, rargs="--kit-threads 8 --no-viewport-updates", bargs="--kit-threads 4") == (
        "B=2-5 R=8-23 RX=--kit-threads 8 --no-viewport-updates BX=--kit-threads 4")
    assert _cores(0, stagger="true").endswith("RX=--phase 0 BX=")
    assert _cores(1, rargs="--fps 15", stagger="true").endswith("RX=--fps 15 --phase 0.5 BX=")


def test_the_bridge_caps_kits_threads_only_when_asked():
    from teleop_isaac.jetrover_bridge import app_config, parse_args

    assert app_config(parse_args([])) == {"headless": True}
    assert app_config(parse_args(["--kit-threads", "4"])) == {"headless": True, "limit_cpu_threads": 4}
    with pytest.raises(SystemExit):
        parse_args(["--kit-threads", "-1"])


# --- scripts/gpu/twin_fps.py ----------------------------------------------------------------------------------------------

def _fake_proc(tmp_path, pid, argv, threads):
    d = tmp_path / str(pid)
    (d / "task").mkdir(parents=True)
    (d / "cmdline").write_bytes("\0".join(argv).encode() + b"\0")
    for tid, (comm, on, wait, n) in threads.items():
        t = d / "task" / str(tid)
        t.mkdir()
        (t / "comm").write_text(comm + "\n")
        (t / "schedstat").write_text(f"{on} {wait} {n}\n")


def test_the_cpu_probe_tells_twins_apart_and_reports_cpu_and_run_queue_wait(tmp_path):
    tf = twin_fps()
    rc1 = "/home/u/data/sessions/jetrover-isaac-twin1/.active"
    _fake_proc(tmp_path, 100, ["/v/python", "-m", "teleop_isaac.renderer", "--record-control", "/home/u/data/sessions/jetrover-isaac/.active"],
               {100: ("python", 0, 0, 0), 101: ("tbb.worker 3", 0, 0, 0)})
    _fake_proc(tmp_path, 200, ["/v/python", "-m", "teleop_isaac.renderer", "--record-control", rc1], {200: ("python", 0, 0, 0)})
    _fake_proc(tmp_path, 300, ["bash", "-c", "teleop_isaac.renderer"], {300: ("bash", 0, 0, 0)})
    names = tf.twin_processes(str(tmp_path))
    assert names == {"100": "teleop_isaac.renderer twin0", "200": "teleop_isaac.renderer twin1"}
    before = {p: tf.thread_stats(p, str(tmp_path)) for p in names}
    assert before["100"]["101"][0] == "tbb.worker #"
    after = {"100": {"100": ("MAIN", 5_000_000_000, 100_000_000, 10), "101": ("tbb.worker #", 2_500_000_000, 5_000_000_000, 1000)},
             "200": {"200": ("MAIN", 0, 0, 0)}}
    lines = tf.cpu_report(before, after, names, 10.0)
    assert lines[0] == "teleop_isaac.renderer twin0 (pid 100): cpu 75%, run-queue wait 51%"
    assert lines[1].split()[:6] == ["tbb.worker", "#", "x1", "cpu", "25.0%", "wait"]
    assert any(line.startswith("  MAIN") and "cpu   50.0%" in line for line in lines)


def test_overlap_reads_two_timing_logs_and_measures_renders_at_once_and_their_phase():
    tf = twin_fps()
    ms = 1_000_000
    # Twin 0 renders 10 ms of every 33 ms from 0; twin 1 the same, either at the same moments or half a frame later.
    def log(offset):
        lines = ["# frame start posed rendered end render_cpu recording"]
        for k in range(60):
            s = k * 33 * ms + offset
            lines.append(f"{k} {s} {s + ms} {s + 11 * ms} {s + 20 * ms} {3 * ms} {k % 2}")
        return tf.read_timing(lines)

    a = log(0)
    together = tf.summarise(a, log(0))
    apart = tf.summarise(a, log(16 * ms))
    assert together["render_overlap_share"] == pytest.approx(1.0)
    assert apart["render_overlap_share"] == pytest.approx(0.0)
    assert together["phase_median"] == pytest.approx(0.0)
    assert apart["phase_median"] == pytest.approx(1 - 16 / 33)
    assert together["render_ms"] == pytest.approx(10.0) and together["render_cpu_ms"] == pytest.approx(3.0)
    assert together["period_ms"] == pytest.approx(33.0) and together["fps"] == pytest.approx(1000 / 33)
    assert together["recording_share"] == pytest.approx(0.5)
    assert tf.overlap_ns([(0, 10), (20, 30)], [(5, 25)]) == [5, 5]
    assert len(tf.last_seconds(a, 1.0)) < len(a)
    assert tf.read_timing(["1 2 3", "x y z a b c d", "1 2 3 4 5 6 7"]) == [(1, 2, 3, 4, 5, 6, 7)]


def test_stalls_are_counted_and_matched_with_the_other_renderers():
    tf = twin_fps()
    ms = 1_000_000

    def log(gaps):
        t, lines = 0, []
        for k in range(40):
            t += (100 if k in gaps else 33) * ms
            lines.append(f"{k} {t} {t + ms} {t + 11 * ms} {t + 20 * ms} {3 * ms} 1")
        return tf.read_timing(lines)

    a, b = log({10, 30}), log({10})
    assert len(tf.stalls(a)) == 2 and len(tf.stalls(b)) == 1
    assert tf.shared_stalls(tf.stalls(a), tf.stalls(b)) == 1
    s = tf.summarise(a, b)
    assert (s["stalls"], s["stalls_shared"]) == (2, 1)
