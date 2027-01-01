"""scan_host.sh with the live scan (scan_live_run.py), with small stand-ins for the three programs: who ends with whom, and what is said. No Isaac, no GPU."""
import ast
import json
import os
import shutil
import signal
import subprocess
import sys
import time

import pytest

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.dirname(os.path.dirname(HERE))
SCRIPT = os.path.join(HERE, "scan_host.sh")
pytestmark = pytest.mark.skipif(not sys.platform.startswith("linux") or not shutil.which("ss"), reason="bash, /proc, flock and ss")

BRIDGE = '''case "$*" in *jetrover_bridge*) ;; *) cat > /dev/null; exit 0 ;; esac
[ ! -e "$HOME/no-bridge" ] || { echo "no graphics"; exit 1; }
echo "listening on it"; exec sleep 300
'''
# builds at once; as RobotHost it takes the reports' socket and counts nothing
DOTNET = f'''[ "$1" != build ] || exit 0
echo "$@" > "$HOME/host.args"
exec {sys.executable} -c '
import socket, sys
s = socket.socket(socket.AF_UNIX); s.bind(next(a[5:] for a in sys.argv if a.startswith("unix:"))); s.listen(1)
print("[joint] listening\\n[world] scan", flush=True)
while True:
    c, _ = s.accept(); print("[live] the live scan is connected", flush=True)
    while c.recv(4096): pass
' "$@"
'''
# the scan's python: loads, waits for the word, reports; it has a child, as the real one has its search
LIVE = f'''echo $$ > "$HOME/live.pid"; echo "$@" > "$HOME/live.args"
exec {sys.executable} -c '
import os, socket, subprocess, sys, time
a = sys.argv; of = lambda n: a[a.index(n) + 1]
child = subprocess.Popen(["sleep", "300"], start_new_session=True); open(os.environ["HOME"] + "/child.pid", "w").write(str(child.pid))
if os.path.exists(os.environ["HOME"] + "/no-live"): print("CUDA is not here", flush=True); sys.exit(3)
open(of("--ready"), "w").close()
while not os.path.exists(of("--go")): time.sleep(0.02)
s = socket.socket(socket.AF_UNIX); s.connect(of("--socket"))
while True:
    s.sendall(b"{{}}\\n"); open(of("--out"), "a").write("{{}}\\n")
    if os.path.exists(os.environ["HOME"] + "/end-live"): print("the live scan has ended: the left camera is gone", flush=True); print("7 reports", flush=True); sys.exit(1)
    time.sleep(0.1)
' "$@"
'''


def executable(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("#!/usr/bin/env bash\n" + text)
    path.chmod(0o755)


def runs(pid):
    try:
        return open(f"/proc/{pid}/stat").read().rpartition(")")[2].split()[0] not in "ZX"
    except OSError:
        return False


def until(true, seconds=20):
    end = time.monotonic() + seconds
    while not true():
        assert time.monotonic() < end, "waited in vain"
        time.sleep(0.05)


class Table:
    """A HOME with the stand-ins, a scan, the run that made it, and a changed table."""

    def __init__(self, tmp, port):
        self.home, self.folder, self.port, self.run_dir = tmp, tmp / "h", port, tmp / "analysis/recon-runs/20261220T000000Z-scan"
        executable(tmp / "isaacsim/venv/bin/python", BRIDGE)
        executable(tmp / "bin/dotnet", DOTNET)
        executable(tmp / "scan-env/python", LIVE)
        executable(tmp / "bin/ssh", 'echo "$@" >> "$HOME/ssh.args"\n[ ! -e "$HOME/no-robot" ] || { echo "timed out" >&2; exit 255; }\n')
        (tmp / "env.sh").write_text(f'export PATH="{tmp}/scan-env:$PATH"\n')
        for still in (self.run_dir / "rec/a-still", tmp / "changed/rec/b-still"):
            (still / "left").mkdir(parents=True)
            (still / "left/index_depth.csv").write_text("")
        (self.run_dir / "out").mkdir()
        (self.run_dir / "takes").mkdir()
        (self.run_dir / "out/calib.json").write_text("{}")
        self.scan = tmp / "s.tscan"
        sys.path.insert(0, os.path.join(REPO, "robot", "recon"))
        self.scan.write_bytes(scan_with({"recordings": ["/elsewhere/rec/a-still"], "calibration": {"sha256": "44136fa355b3678a1146ad16f7e8649e94fb4fc21fe77e8310c060f61caaff8a"}}))
        self.env = dict(os.environ, HOME=str(tmp), PATH=f"{tmp}/bin{os.pathsep}{os.environ['PATH']}", RECON_GPU_ENV=str(tmp / "env.sh"))
        self.recording = ["--live", "recording", "--live-from", str(self.run_dir), "--live-after", str(tmp / "changed")]

    def host(self, what, *args):
        first = [what, str(self.scan)] if what == "start" else [what]
        more = ["--port-base", str(self.port)] if what == "start" else []
        r = subprocess.run(["bash", SCRIPT, *first, "--folder", str(self.folder), *more, *args], env=self.env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=120)
        return r.returncode, r.stdout

    def pids(self):
        ours = [int(x.split()[1]) for x in (self.folder / "pids").read_text().splitlines()]
        return ours + [int((self.home / "child.pid").read_text())]

    def pid(self, name):
        return next(int(x.split()[1]) for x in (self.folder / "pids").read_text().splitlines() if x.split()[0] == name)


def scan_with(manifest):
    """The smallest scan file that has this manifest."""
    from teleop_recon.scan_file import Part, Scan, write_scan
    part = Part("t", "t", "measured", [0, 0, 0, 1, 0, 0, 0, 1, 0], [0, 0, 1] * 3, [0, 0] * 3, [0, 1, 2])
    return write_scan(Scan("s", 2, 1, [], [part], manifest=manifest))


@pytest.fixture
def table(tmp_path):
    t = Table(tmp_path, 47330)
    yield t
    t.host("stop")


def test_one_command_starts_all_three_and_one_stops_them(table):
    code, said = table.host("start", *table.recording)
    assert code == 0, said
    assert "ready after" in said.splitlines()[-1] and "waiting for Isaac Sim" in said and "first look" in said
    assert "--corrector at-rest" in (table.home / "host.args").read_text()
    given = (table.home / "live.args").read_text()
    assert "scan_live_beside.py" in given and f"--before {table.run_dir}/rec/a-still" in given and "changed/rec/b-still" in given
    code, said = table.host("status")
    assert "bridge: running" in said and "host: running" in said and "live scan: running; " in said and "reports, the last" in said
    pids = table.pids()
    assert len(pids) == 5 and all(map(runs, pids))
    code, said = table.host("start", *table.recording)
    assert code == 1 and "already running" in said and all(map(runs, pids))
    code, said = table.host("stop")
    assert code == 0 and said.index("RobotHost stopped") < said.index("the live scan stopped") < said.index("the Isaac bridge stopped"), said
    assert not any(map(runs, pids))
    assert "STOPPED" not in table.host("status")[1] and "STOPPED" not in (table.folder / "live.log").read_text()


def test_the_live_scan_ends_and_the_rest_goes_on_and_says_why(table):
    assert table.host("start", *table.recording)[0] == 0
    (table.home / "end-live").write_text("")
    until(lambda: (table.folder / "live.ended").exists())
    said = table.host("status")[1]
    assert "bridge: running" in said and "host: running" in said
    assert "THE LIVE SCAN HAS STOPPED by itself" in said and "The simulation goes on" in said and "the left camera is gone" in said
    until(lambda: "THE LIVE SCAN HAS STOPPED by itself" in (table.folder / "live.log").read_text())
    assert not runs(int((table.home / "child.pid").read_text()))
    assert table.host("stop")[0] == 0


@pytest.mark.parametrize("name,called", [("host", "RobotHost"), ("bridge", "the simulation")])
def test_when_one_of_the_others_ends_the_live_scan_is_ended_too(table, name, called):
    assert table.host("start", *table.recording)[0] == 0
    live, child = int((table.home / "live.pid").read_text()), int((table.home / "child.pid").read_text())
    os.kill(table.pid(name), signal.SIGKILL)
    until(lambda: not runs(live) and not runs(child))
    until(lambda: (table.folder / "live.ended").exists())
    said = table.host("status")[1]
    assert f"because {called} has ended" in said and f"{name}: not running" in said
    pids = table.pids()
    assert table.host("stop")[0] == 0 and not any(map(runs, pids))


@pytest.mark.parametrize("what,why", [("no-live", "CUDA is not here"), ("no-bridge", "no graphics")])
def test_a_failed_start_leaves_nothing(table, what, why):
    (table.home / what).write_text("")
    code, said = table.host("start", *table.recording)
    assert code == 1 and why in said and "ready after" not in said
    assert not (table.folder / "pids").exists()
    assert not any(runs(int(p.read_text())) for p in table.home.glob("*.pid"))


def test_the_robots_cameras_need_only_the_address(table):
    code, said = table.host("start", "--live", "robot", "--live-source", "robot@example")
    assert code == 0, said
    assert "NEVER been run at the robot" in said and "ready after" in said.splitlines()[-1]
    given = (table.home / "live.args").read_text()
    assert "scan_live_cameras.py" in given and "--source robot@example" in given and f"--calib {table.run_dir}/out/calib.json" in given
    assert table.host("stop")[0] == 0


@pytest.mark.parametrize("args,why", [
    (["--live", "robot", "--live-source", "robot@example"], "does not answer"),
    (["--live", "recording", "--live-from", "{run}"], "needs from="),
    (["--live", "recording", "--live-from", "{home}/changed", "--live-after", "{home}/changed"], "no rec/a-still"),
    (["--live-from", "{run}"], "say --live"),
    (["--live", "recording", "--live-reports", "unix:/x"], "not together with"),
])
def test_what_is_missing_is_said_before_anything_starts(table, args, why):
    (table.home / "no-robot").write_text("")
    code, said = table.host("start", *(a.format(run=table.run_dir, home=table.home) for a in args))
    assert code == 1 and why in said, said
    assert not (table.home / "host.args").exists() and not (table.home / "live.pid").exists()


def test_another_runs_calibration_is_refused(table):
    (table.run_dir / "out/calib.json").write_text("{ }")
    code, said = table.host("start", *table.recording)
    assert code == 1 and "not the calibration this scan was made with" in said
    code, said = table.host("start", "--live", "robot", "--live-source", "robot@example")
    assert code == 1 and "no run in" in said and "from=" in said


def test_the_recordings_reports_are_written_as_the_live_scan_writes_them():
    """scan_live_beside.py stands in for the live scan's writer: the same arguments in the same order (run.py gives them without names)."""
    names = {}
    for path in ("robot/isaac/scan_live_beside.py", "robot/recon/teleop_recon/live/report.py"):
        with open(os.path.join(REPO, path), encoding="utf-8") as f:
            writer = next(n for n in ast.walk(ast.parse(f.read())) if isinstance(n, ast.ClassDef) and n.name == "Writer")
        call = next(n for n in writer.body if isinstance(n, ast.FunctionDef) and n.name == "__call__")
        names[path] = [x.arg for x in call.args.args]
    assert len({tuple(n) for n in names.values()}) == 1, names


@pytest.mark.skipif(not shutil.which("just"), reason="just")
def test_the_recipe_sends_the_command(table):
    """What just isaac-scan-host sends, with an ssh that writes it down and a commit that counts as pushed."""
    reads = subprocess.run([shutil.which("just"), "-f", os.path.join(REPO, "justfile"), "--summary"], capture_output=True, text=True)
    if reads.returncode:
        pytest.skip("the just of this machine cannot read the repo's justfile: " + reads.stderr.strip()[:200])
    executable(table.home / "bin/ssh", 'cat > /dev/null; printf "%s\\n" "${@: -1}" >> "$HOME/sent"\n')
    just = shutil.which("just")
    executable(table.home / "bin/just", f'case "$1" in _pushed-commit) echo abc ;; _robot-host) echo 192.0.2.7 ;; *) exec {just} -f "{REPO}/justfile" "$@" ;; esac\n')

    def command(*args):
        (table.home / "sent").write_text("")
        r = subprocess.run([str(table.home / "bin/just"), "isaac-scan-host", str(table.scan), *args], env=table.env, stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=60)
        if r.returncode:
            return r.stderr
        # the last thing sent sets COMMAND and runs a script; here only what COMMAND is, and then the words it makes
        last = (table.home / "sent").read_text().split("\n", 1)[1]
        text = subprocess.run(["bash", "-c", last.split(" bash -c ")[0] + '; printf %s "$COMMAND"'], capture_output=True, text=True).stdout
        out = subprocess.run(["bash", "-c", text.replace('"$repo/robot/isaac/scan_host.sh"', "printf '%s\\n' \"${RECON_GPU_ENV:-}\"")], capture_output=True, text=True, env=dict(scan="S", HOME="/home/x", PATH=os.environ["PATH"]))
        return out.stdout.splitlines()[1:], text

    plain = command()
    assert len(plain) == 2, plain
    assert plain[1] == '"$repo/robot/isaac/scan_host.sh" start "$scan"'
    words, text = command("live=recording", "from=~/a folder", "after=gpu:b")
    assert words == ["start", "S", "--live", "recording", "--live-from", "~/a folder", "--live-after", "b"]
    assert text.startswith("RECON_GPU_ENV=")
    assert command("live=robot")[0] == ["start", "S", "--live-source", "jetson@192.0.2.7", "--live", "robot"]
    words, text = command("live=robot", "beside=twin", "set=sets/a table", "seed=3", "data=rec")
    assert words == ["start", "S", "--live", "robot", "--beside", "twin", "--set", "/home/x/sets/a table", "--seed", "3"]
    assert text.startswith("DATA=rec ")
    assert "needs set=" in command("live=robot", "beside=twin") and "goes with live=robot" in command("beside=twin") and "say beside=twin" in command("live=robot", "seed=2")
    assert "needs from= and after=" in command("live=recording") and "got 'live'" in command("live")


@pytest.mark.skipif(not shutil.which("just"), reason="just")
@pytest.mark.parametrize("args, pushed", [
    (["motion=false"], None), (["copy=192.0.2.9"], None), (["192.0.2.5", "true", "discover=false"], None), (["192.0.2.5", "true", "true", "app=sim"], None),
    (["192.0.2.5", "false"], ("192.0.2.5", False, "")), (["192.0.2.5", "true", "true", "robot", "copy=192.0.2.9"], ("192.0.2.5", True, "192.0.2.9"))])
def test_push_galaxy_config_refuses_a_named_argument(tmp_path, args, pushed):
    """`motion=false` in the address's place once left the hardware motion on. An adb that keeps what it is given; no headset, no robot."""
    just = [shutil.which("just"), "-f", os.path.join(REPO, "justfile"), "-d", REPO]
    reads = subprocess.run([*just, "--summary"], capture_output=True, text=True)
    if reads.returncode:
        pytest.skip("the just of this machine cannot read the repo's justfile: " + reads.stderr.strip()[:200])
    (tmp_path / "bin").mkdir()
    executable(tmp_path / "bin/adb", f'[ "$1" != push ] || cp "$2" "{tmp_path}/pushed.json"\n')
    executable(tmp_path / "bin/wslpath", 'printf "%s\\n" "${@: -1}"\n')
    executable(tmp_path / "bin/ssh", "exit 1\n")
    env = dict(os.environ, PATH=f"{tmp_path}/bin:{os.environ['PATH']}", ADB=str(tmp_path / "bin/adb"))
    r = subprocess.run([*just, "push-galaxy-config", *args], env=env, stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=60)
    if pushed is None:
        assert r.returncode and "arguments go by their place" in r.stderr and not (tmp_path / "pushed.json").exists(), r.stderr
    else:
        assert r.returncode == 0, r.stderr
        c = json.loads((tmp_path / "pushed.json").read_text())
        assert (c["RemoteHost"], c["ConfirmHardwareMotion"], c["CopyHost"]) == pushed
