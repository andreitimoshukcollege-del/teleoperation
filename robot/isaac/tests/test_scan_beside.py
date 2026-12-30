"""scan_host.sh --beside: the copy and the second table by one command, with stand-ins for all programs. No Isaac, no GPU."""
import os
import shutil
import signal
import subprocess
import sys

import pytest

from test_scan_live_run import Table, executable, runs, until

pytestmark = pytest.mark.skipif(not sys.platform.startswith("linux") or not shutil.which("ss"), reason="bash, /proc, flock and ss")

# second_table.sh's words and files, with two sleeping programs
SECOND = '''what=$1; shift; echo "$what $*" >> "$HOME/second.calls"
f=""; a=("$@"); for ((i = 0; i < $#; i++)); do [ "${a[$i]}" != --folder ] || f=${a[$((i + 1))]}; done
runs() { [ -s "${f:?}/$1.pid" ] && kill -0 "$(cat "$f/$1.pid")" 2> /dev/null; }
stop() { for n in cameras host; do ! runs $n || kill -KILL "$(cat "$f/$n.pid")"; [ ! -d "$f" ] || : > "$f/$n.pid"; done; }
case "$what" in
start) mkdir -p "$f/cams"
    echo "DATA=$DATA ENV=$RECON_GPU_ENV" > "$HOME/second.env"
    for n in cameras host; do setsid sleep 300 > /dev/null 2>&1 < /dev/null & echo $! > "$f/$n.pid"; cp "$f/$n.pid" "$HOME/second-$n.pid"; done
    [ ! -e "$HOME/no-second" ] || { stop; echo "[second-table] error: no picture" >&2; exit 1; }
    echo "[second-table] ready after 1 s" ;;
status) if runs cameras; then echo "[second-table] cameras: running (pid 1); fine"; else echo "[second-table] cameras: not running"; fi
    for n in bridge host; do if runs host; then echo "[scan-host] $n: running (pid 1)"; else echo "[scan-host] $n: not running"; fi; done ;;
stop) stop ;;
esac
'''


@pytest.fixture
def table(tmp_path):
    t = Table(tmp_path, 47350)
    executable(tmp_path / "second_table.sh", SECOND)
    t.env.update(SCAN_SECOND_TABLE=str(tmp_path / "second_table.sh"), DATA="recordings")
    t.twin = ["--live", "robot", "--beside", "twin", "--live-from", str(t.run_dir), "--set", "/sets/a", "--seed", "4"]
    t.f2 = tmp_path / "second-table"
    yield t
    t.host("stop")


def second(table, *args):
    subprocess.run(["bash", table.env["SCAN_SECOND_TABLE"], *args, "--folder", str(table.f2)], env=table.env, check=True)


def left(table):
    """Every process of the stand-ins that still runs."""
    return sorted(p.name for p in table.home.glob("*.pid") if runs(int(p.read_text())))


def test_one_command_starts_both_worlds_and_one_stops_them(table):
    code, said = table.host("start", *table.twin)
    assert code == 0, said
    last = said.splitlines()[-1]
    assert last.startswith("[scan-host] ready after") and all(str(table.port + n) in last for n in (2, 6, 102, 106)), last
    assert "NEVER" not in said and said.index("[second-table] ready") < said.index("the Isaac bridge starts")
    call = next(c for c in (table.home / "second.calls").read_text().splitlines() if c.startswith("start"))
    assert call == f"start {table.scan} --folder {table.f2} --port-base {table.port + 100} --calib {table.run_dir}/out/calib.json --set /sets/a --seed 4"
    assert (table.home / "second.env").read_text() == f"DATA={table.home}/recordings ENV={table.home}/env.sh\n"
    host, live = (table.home / "host.args").read_text(), (table.home / "live.args").read_text()
    assert all(x in host for x in ("--own-changes set-back-to-real", "--follow-robot on", "--corrector at-rest"))
    assert "scan_live_cameras.py" in live and f"--source {table.f2}/cams --joints 127.0.0.1:{table.port + 110}" in live
    assert not (table.home / "ssh.args").exists()                              # nobody asks the robot anything
    said = table.host("status")[1]
    assert "live scan: running" in said and "beside: [second-table] cameras: running" in said and "NO LONGER" not in said
    pids = table.pids()
    code, said = table.host("stop")
    assert code == 0 and said.index("the live scan stopped") < said.index("the Isaac bridge stopped") < said.index("the second table stopped"), said
    assert not any(map(runs, pids)) and not left(table)
    assert "beside" not in table.host("status")[1]


@pytest.mark.parametrize("part", ["cameras", "host", "live"])
def test_a_part_beside_ends_and_the_copy_goes_on_and_says_so(table, part):
    assert table.host("start", *table.twin)[0] == 0
    if part == "live":
        (table.home / "end-live").write_text("")
        until(lambda: (table.folder / "live.ended").exists())
    else:
        os.kill(int((table.f2 / f"{part}.pid").read_text()), signal.SIGKILL)
    said = table.host("status")[1]
    assert "[scan-host] bridge: running" in said and "[scan-host] host: running" in said
    assert ("THE LIVE SCAN HAS STOPPED" if part == "live" else "THE SECOND TABLE NO LONGER RUNS AS A WHOLE") in said, said
    pids = table.pids()
    assert table.host("stop")[0] == 0 and not any(map(runs, pids)) and not left(table)


@pytest.mark.parametrize("what,why", [("no-second", "no picture"), ("no-live", "CUDA is not here"), ("no-bridge", "no graphics")])
def test_a_failed_start_leaves_neither_world(table, what, why):
    (table.home / what).write_text("")
    code, said = table.host("start", *table.twin)
    assert code == 1 and why in said and "[scan-host] ready after" not in said
    assert not left(table) and not (table.folder / "second.on").exists()
    if what == "no-second":
        assert not (table.home / "host.args").exists() and not (table.home / "live.pid").exists()


def test_a_second_table_that_somebody_else_started_is_left_alone(table):
    second(table, "start", "x")
    code, said = table.host("start", *table.twin)
    assert code == 1 and "a second table runs already" in said
    assert left(table) == ["second-cameras.pid", "second-host.pid"]
    second(table, "stop")


def test_beside_the_robot_is_the_same_without_a_second_table(table):
    """With a stand-in for ssh: at the robot itself it has never been tried."""
    code, said = table.host("start", "--live", "robot", "--beside", "robot", "--live-source", "robot@example")
    assert code == 0, said
    assert "NEVER been run at the robot" in said and "NEVER TRIED AT THE ROBOT" in said.splitlines()[-1]
    host = (table.home / "host.args").read_text()
    assert "--own-changes set-back-to-real" in host and "--follow-robot on" in host
    assert not (table.home / "second.calls").exists()


@pytest.mark.parametrize("args,why", [
    (["--beside", "twin"], "needs --set"),
    (["--beside", "twin", "--set", "/s", "--live", "recording"], "goes with --live robot"),
    (["--beside", "twin", "--set", "/s", "--live-source", "robot@example"], "no --live-source"),
    (["--beside", "robot", "--set", "/s"], "say --beside twin"),
    (["--beside", "robot", "--own-changes", "keep-until-real-moves"], "set-back-to-real"),
    (["--beside", "both"], "twin or robot"),
    (["--beside", "twin", "--set", "/s", "--live-from", "/nowhere"], "has no rec/a-still"),
])
def test_what_does_not_fit_is_said_before_anything_starts(table, args, why):
    code, said = table.host("start", *args)
    assert code == 1 and why in said, said
    assert not (table.home / "host.args").exists() and not (table.home / "second.env").exists()
