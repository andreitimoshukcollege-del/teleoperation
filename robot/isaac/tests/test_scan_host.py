"""scan_host.sh's lock, without Isaac: a stand-in dotnet leaves a process running as the real one leaves its compiler server."""
import os
import signal
import subprocess
import sys

import pytest

SCRIPT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "scan_host.sh")


def executable(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("#!/usr/bin/env bash\n" + text)
    path.chmod(0o755)


@pytest.mark.skipif(not sys.platform.startswith("linux"), reason="bash, flock and ss")
def test_what_the_build_leaves_running_does_not_hold_the_lock(tmp_path):
    executable(tmp_path / "isaacsim" / "venv" / "bin" / "python", "cat > /dev/null\n")
    executable(tmp_path / "bin" / "dotnet", f"sleep 60 > /dev/null 2>&1 &\necho $! > '{tmp_path}/left'\nexit 1\n")
    scan = tmp_path / "s.tscan"
    scan.write_bytes(b"TSCN")
    env = dict(os.environ, HOME=str(tmp_path), PATH=f"{tmp_path / 'bin'}{os.pathsep}{os.environ['PATH']}")
    command = ["bash", SCRIPT, "start", str(scan), "--folder", str(tmp_path / "host"), "--port-base", "47310"]
    try:
        for _ in range(2):  # the second start met "another start is under way"
            run = subprocess.run(command, env=env, capture_output=True, text=True, timeout=60)
            assert "RobotHost does not build" in run.stderr, run.stdout + run.stderr
            os.kill(int((tmp_path / "left").read_text()), 0)  # still there, as the server is
    finally:
        if (tmp_path / "left").exists():
            try:
                os.kill(int((tmp_path / "left").read_text()), signal.SIGKILL)
            except ProcessLookupError:
                pass
