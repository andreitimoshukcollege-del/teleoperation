"""The scene watch's loop (watch_cli.Loop) as `watch replay` and `watch live` run it, with a scripted detector: the
countdown reaching a (dry) re-scan, its cancels, the heartbeat with and without frames, a new scan, the timeline; and
its I/O (watch_link): watch.json in a local recon folder, robothost.json's age, the offered scan's sha check, the
re-scan command's exit code."""
import io
import json
import os
import sys
import time
from dataclasses import dataclass, field
from typing import Dict, List

import numpy as np

from teleop_recon.watch_cli import Loop
from teleop_recon.watch_link import Courier, DryRescan, LocalTarget, Rescan, scan_for_offer, sha256_file
from teleop_recon.watch_policy import Policy, PolicyConfig
from teleop_recon.watch_sources import Frame, JointTick

SHA = "cd" * 32


@dataclass
class V:
    t: float = 0.0
    state: str = "unchanged"
    changed_parts: List[int] = field(default_factory=list)
    text: str = ""
    score: float = 0.0
    since: float = None
    camera_moved: str = ""
    scan_checked: bool = True
    scan_changed: bool = False
    cams: Dict[str, dict] = field(default_factory=dict)


class ScriptedDetector:
    """A detector whose verdict is a function of time; counts its frames and scans."""

    def __init__(self, script):
        self.script, self.frames, self.scans = script, 0, []

    def feed(self, cam, t, rgb, qs):
        self.frames += 1

    def verdict(self, t):
        return self.script(t)

    def set_scan(self, scan, sha=None):
        self.scans.append(sha)


def stream(seconds, fps=2.0, joints_hz=10.0, q_of=lambda t: np.zeros(6), t0=0.0):
    """Frames of two cameras at fps and joint ticks at joints_hz, in time order."""
    items = []
    for k in range(int(seconds * joints_hz)):
        t = t0 + k / joints_hz
        items.append(JointTick(t, q_of(t)))
    img = np.zeros((4, 4, 3), np.uint8)
    for k in range(int(seconds * fps)):
        t = t0 + k / fps
        for cam in ("left", "right"):
            items.append(Frame(t + 0.01, cam, img, None, "test"))
    return sorted(items, key=lambda it: it.t)


def make_loop(script, auto=True, pipeline="delivered", cfg=None, events=None):
    rh = lambda now: ({"v": 1, "auto_rescan": auto, "offer_sha256": SHA, "pipeline_state": pipeline}, 0.0)
    written = []
    rescan = DryRescan(log=lambda *a: None)
    loop = Loop(ScriptedDetector(script), Policy(cfg or PolicyConfig()), written.append, rh, rescan, SHA, events,
                log=lambda *a: None)
    return loop, written, rescan


def changed_after(t_change):
    return lambda t: V(t, "changed", [2], "box 2 moved", 0.1) if t >= t_change else V(t, "unchanged")


def test_replay_countdown_runs_the_rescan_after_persist_idle_and_countdown():
    ev = io.StringIO()
    loop, written, rescan = make_loop(changed_after(5.0), events=ev)
    for it in stream(40):
        loop.feed(it)
    # changed from 5 s; persist 10 s -> countdown from 15 s (arm idle all along); trigger at 20 s
    assert len(loop.triggers) == 1
    t, why = loop.triggers[0]
    assert 19.9 <= t <= 20.6 and why.startswith("scene changed: box 2 moved")
    assert rescan.runs == [why]
    counts = [d["auto_rescan_in_s"] for _, d in loop.writes if "auto_rescan_in_s" in d]
    assert counts[0] == 5 and counts[-1] in (0, 1) and counts == sorted(counts, reverse=True)
    kinds = [json.loads(l)["kind"] for l in ev.getvalue().splitlines()]
    assert "trigger" in kinds and "rescan_done" in kinds
    # after the (dry) run the policy pauses, then reports the change again without a second run (cooldown)
    assert any(d.get("watch_state") == "paused" for _, d in loop.writes)
    assert loop.writes[-1][1]["changed"] is True


def test_replay_arm_motion_cancels_the_countdown_and_it_starts_again_once_idle():
    move_at = 17.0      # inside the countdown (15..20 s)
    q_of = lambda t: np.full(6, 0.2 if t >= move_at else 0.0)
    loop, written, rescan = make_loop(changed_after(5.0))
    for it in stream(40, q_of=q_of):
        loop.feed(it)
    assert [w for _, w in loop.policy.cancelled] == ["the arm moved"]
    # idle again from 17 s: a new countdown at 22 s (idle 5 s), the re-scan at 27 s
    assert len(loop.triggers) == 1 and 26.9 <= loop.triggers[0][0] <= 27.6


def test_replay_auto_off_never_counts_down():
    loop, written, rescan = make_loop(changed_after(5.0), auto=False)
    for it in stream(40):
        loop.feed(it)
    assert loop.triggers == [] and not any("auto_rescan_in_s" in d for _, d in loop.writes)
    assert loop.writes[-1][1]["changed"] is True and loop.writes[-1][1]["watch_auto"] is False


def test_replay_auto_turned_off_mid_countdown_cancels_at_once():
    state = {"auto": True}
    rh = lambda now: ({"v": 1, "auto_rescan": state["auto"], "offer_sha256": SHA, "pipeline_state": "idle"}, 0.0)
    rescan = DryRescan(log=lambda *a: None)
    loop = Loop(ScriptedDetector(changed_after(5.0)), Policy(), lambda d: None, rh, rescan, SHA, None,
                log=lambda *a: None)
    for it in stream(40):
        if it.t >= 16.0:
            state["auto"] = False
        loop.feed(it)
    assert [w for _, w in loop.policy.cancelled] == ["auto re-scan turned off"]
    assert loop.triggers == []


def test_heartbeat_with_frames_and_with_joint_ticks_alone():
    loop, written, _ = make_loop(lambda t: V(t, "unchanged"))
    for it in stream(30):
        loop.feed(it)
    ts = [t for t, _ in loop.writes]
    assert max(np.diff(ts)) <= PolicyConfig.heartbeat_s + 0.6
    # the Femtos stop (a scan elsewhere, a dead sender): joint ticks alone keep watch.json fresh
    n = len(loop.writes)
    for k in range(200):
        loop.feed(JointTick(30.0 + k * 0.1, np.zeros(6)))
    ts = [t for t, _ in loop.writes[n - 1:]]
    assert len(ts) >= 4 and max(np.diff(ts)) <= PolicyConfig.heartbeat_s + 1.1


def test_pipeline_busy_pauses_and_a_new_scan_starts_over():
    loop, written, _ = make_loop(changed_after(2.0), pipeline="building")
    for it in stream(20):
        loop.feed(it)
    assert loop.triggers == [] and loop.writes[-1][1]["watch_state"] == "paused"
    assert loop.writes[-1][1]["changed"] is False and loop.writes[-1][1]["text"].startswith("paused")
    loop.set_scan(object(), "ef" * 32)
    assert loop.scan_sha == "ef" * 32 and loop.det.scans == ["ef" * 32]


def test_local_target_writes_watch_json_atomically_and_reads_robothost_age(tmp_path):
    t = LocalTarget(str(tmp_path / "recon"))
    assert t.read_robothost() == (None, None)
    t.write_watch({"v": 1, "changed": False})
    assert json.load(open(tmp_path / "recon" / "watch.json")) == {"v": 1, "changed": False}
    assert not any(n.endswith(".tmp") for n in os.listdir(tmp_path / "recon"))
    p = tmp_path / "recon" / "robothost.json"
    p.write_text(json.dumps({"v": 1, "auto_rescan": True}))
    old = time.time() - 30
    os.utime(p, (old, old))
    doc, age = t.read_robothost()
    assert doc["auto_rescan"] is True and 29 <= age <= 40


def test_courier_writes_the_newest_doc_and_reads_robothost(tmp_path):
    t = LocalTarget(str(tmp_path))
    (tmp_path / "robothost.json").write_text(json.dumps({"v": 1, "state": "idle"}))
    c = Courier(t, log=lambda *a: None, robothost_every_s=0.05)
    try:
        for k in range(5):
            c.write({"v": 1, "n": k})
        deadline = time.time() + 5
        while time.time() < deadline:
            doc, age = c.robothost_now()
            got = json.load(open(tmp_path / "watch.json")) if (tmp_path / "watch.json").exists() else {}
            if doc is not None and got.get("n") == 4:
                break
            time.sleep(0.05)
        assert got["n"] == 4 and doc["state"] == "idle" and age >= 0
    finally:
        c.close()


def test_scan_for_offer_checks_the_sha(tmp_path, monkeypatch):
    monkeypatch.setenv("RECON_SESSION_DIR", str(tmp_path / "session"))
    robot = tmp_path / "robot"
    robot.mkdir()
    (robot / "current.tscan").write_bytes(b"TSCN-not-really")
    t = LocalTarget(str(robot))
    sha = sha256_file(str(robot / "current.tscan"))
    p = scan_for_offer(t, sha, log=lambda *a: None)
    assert p is not None and sha256_file(p) == sha
    assert scan_for_offer(t, "00" * 32, log=lambda *a: None) is None
    assert scan_for_offer(t, "", log=lambda *a: None) is None
    # recon-deliver's session copy is used when it is the offered one
    (tmp_path / "session").mkdir(exist_ok=True)
    (tmp_path / "session" / "current.tscan").write_bytes(b"TSCN-not-really")
    assert scan_for_offer(t, sha, log=lambda *a: None) == str(tmp_path / "session" / "current.tscan")


def test_rescan_runs_the_command_with_why_and_reports_its_exit_code():
    r = Rescan(f"{sys.executable} -c \"import sys; sys.exit(75 if sys.argv[1] == 'why=box moved' else 1)\"",
               log=lambda *a: None)
    assert r.start("box moved") is None
    deadline = time.time() + 10
    code = None
    while code is None and time.time() < deadline:
        code = r.poll()
        time.sleep(0.02)
    assert code == 75 and r.poll() is None
    assert Rescan("/nonexistent/recon-rescan", log=lambda *a: None).start("x") == 127


def test_policy_summary_discounts_holes_in_the_replayed_input():
    """A replay of two recordings minutes apart has a hole in its input; the write gap across it is not a heartbeat
    failure (live, the loop ticks through silence), a gap while input came is."""
    from types import SimpleNamespace
    from teleop_recon.watch_eval import policy_summary
    from teleop_recon.watch_policy import PolicyConfig
    pol = SimpleNamespace(cfg=PolicyConfig(), cancelled=[])
    fed = [i * 0.5 for i in range(21)] + [300 + i * 0.5 for i in range(21)]
    loop = SimpleNamespace(writes=[(0.0, {}), (4.0, {}), (8.0, {}), (300.5, {}), (304.5, {}), (308.0, {})],
                           tick_every_s=1.0, policy=pol, triggers=[])
    s = policy_summary(loop, fed)
    assert s["max_input_hole_s"] == 290.0 and s["max_write_gap_s"] <= 4.0
    loop.writes.insert(5, (304.6, {}))
    loop.writes[2] = (9.9, {})                 # 5.9 s between writes while frames came every 0.5 s
    assert policy_summary(loop, fed)["max_write_gap_s"] == 5.9
