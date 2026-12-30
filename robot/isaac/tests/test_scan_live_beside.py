"""scan_live_beside.py around the live scan: the pictures' times, the source, what goes to RobotHost's socket, the facts. The live scan itself
(teleop_recon.live) is played by a stand-in with the same names; its pace (due) and its starts are as in the live scan's run.py."""

import bisect
import dataclasses
import json
import os
import signal
import socket
import sys
import tempfile
import threading
import time
import types

import numpy as np
import pytest

import scan_live_beside as beside

STEP_S, CALM_S = 0.02, 0.05


@dataclasses.dataclass
class Shot:
    cam: str
    t: float
    depth: object = None
    q: object = None
    speed: float = 0.0
    rgb: object = None


def recording(start, n, step=STEP_S, rgb=None):
    return [[Shot("left", start + k * step, rgb=rgb), Shot("right", start + k * step - 0.001)] for k in range(n)]


# ---- times of the pictures -------------------------------------------------------------------------------------------

def shown(before, after, calm_s, n):
    """(time, changed) of the first n pairs of series."""
    out = []
    for shift, pair, changed in beside.series(before, after, calm_s, lambda: len(out) >= n):
        out.append((round(max(s.t for s in pair) + shift, 6), changed))
    return out


def test_first_the_untouched_table_then_the_changed_one_at_the_recorded_pace():
    got = shown(recording(100.0, 10, 0.2), recording(5000.0, 3, 0.2), 0.5, 9)
    assert [t for t, _ in got] == [round(100.0 + 0.2 * k, 6) for k in range(9)]      # one after the other: no gap, none twice
    assert [c for _, c in got] == [False] * 3 + [True] * 6                           # calm 0.5 s: the pictures at 0, 0.2, 0.4


def test_a_still_shorter_than_it_is_wanted_is_shown_again():
    got = shown(recording(100.0, 3, 0.2), recording(900.0, 2, 0.2), 1.1, 9)
    assert [t for t, _ in got] == [round(100.0 + 0.2 * k, 6) for k in range(9)]
    assert [c for _, c in got] == [False] * 6 + [True] * 3


def test_at_the_end_of_the_changed_recording_it_begins_again():
    got = shown(recording(100.0, 2, 0.2), recording(900.0, 3, 0.2), 0.3, 11)
    assert [t for t, _ in got] == [round(100.0 + 0.2 * k, 6) for k in range(11)]
    assert [c for _, c in got] == [False] * 2 + [True] * 9


def test_a_recording_with_no_picture_is_an_error():
    with pytest.raises(IndexError):
        shown(recording(100.0, 2), [], 0.01, 5)


def test_the_recording_as_a_source_moves_the_times_and_nothing_else():
    depth = np.ones((2, 2))
    takes = {"b": [[Shot("left", 100.0, depth, "q", 0.3, "rgb")]], "a": [[Shot("left", 7.0)]]}
    a = types.SimpleNamespace(calm=0.05)
    got = []
    for pair, changed in beside.recorded(a, lambda eyes, rec: iter(takes[rec[0]]), None, ["b", "a"], lambda: len(got) >= 2):
        got.append((pair[0], changed))
    assert got[0][0] == takes["b"][0][0] and not got[0][1]
    assert got[1][0].t == pytest.approx(100.1) and got[1][1] and takes["a"][0][0].t == 7.0


# ---- the runner around a stand-in for the live scan ------------------------------------------------------------------

def due(pairs, longest=2.0):
    """As teleop_recon.live.run.due; the runner reads its `began`."""
    ahead, began = next(pairs, None), None
    while ahead is not None:
        shots, ahead = ahead, next(pairs, None)
        t, now = max(s.t for s in shots), time.monotonic()
        if began is None or t - now > began + longest:
            began = t - now
        if ahead is not None and max(s.t for s in ahead) - began <= now:
            continue
        time.sleep(max(0.0, t - began - now))
        yield shots


class Starts:
    def __init__(self, path):
        lines = [json.loads(x) for x in open(path, encoding="utf-8") if x.strip()]
        self.times, self.poses = [d["time"] for d in lines], [d["poses"] for d in lines]

    def at(self, t):
        k = bisect.bisect_right(self.times, int(t * 1e9))
        del self.times[: max(k - 1, 0)], self.poses[: max(k - 1, 0)]
        return self.poses[0] if k else {}


class LiveScan:
    """teleop_recon.live in the runner's eyes. reports: how many, then SIGTERM, as scan_beside_check does."""

    def __init__(self, monkeypatch, takes, reports=6, slow=None):
        self.takes, self.reports, self.slow, self.seen, self.argv = takes, reports, slow or {}, [], None
        live = self

        class Loop:
            def step(self, shots, starts=None):
                live.seen.append(shots)
                time.sleep(live.slow.get(len(live.seen), 0.0))
                if len(live.seen) >= live.reports:
                    signal.raise_signal(signal.SIGTERM)
                return shots, starts

        class Writer:
            def __init__(self, path):
                self.f, self.n = open(path, "w", encoding="utf-8"), 0

            def __call__(self, pictures, report_time, things, new=(), joints=(), person=False, picture_time_local=None):
                d = dict(n=self.n, picture_time=max(x for x in pictures.values() if x is not None), picture_time_local=picture_time_local)
                self.n += 1
                self.f.write(json.dumps(d, separators=(",", ":")) + "\n")
                self.f.flush()
                return d

        def main(argv):
            live.argv = argv
            get = lambda name: [argv[i + 1] for i, x in enumerate(argv) if x == name]
            starts = run.Starts(get("--starts")[0]) if get("--starts") else None
            loop, out, n = run.Loop(), report.Writer(get("--out")[0]), 0
            for shots in run.due(run.replay(None, get("--recording"))):
                t = max(s.t for s in shots)
                loop.step(shots, starts.at(t) if starts else None)
                out({"left": int(t * 1e9), "right": None}, 0, [], [], [], False, None)      # by place, as run.py does
                n += 1
            return 0 if n else 1

        run = types.SimpleNamespace(replay=lambda eyes, recs: iter(live.takes[recs[0]]), due=due, Loop=Loop, Starts=Starts, main=main)
        report = types.SimpleNamespace(Writer=Writer)
        run.report = report
        package, sub = types.ModuleType("teleop_recon"), types.ModuleType("teleop_recon.live")
        sub.run, sub.report, package.live = run, report, sub
        monkeypatch.setitem(sys.modules, "teleop_recon", package)
        monkeypatch.setitem(sys.modules, "teleop_recon.live", sub)


class Host:
    """RobotHost's socket for the reports; hang_up: it closes as soon as it is connected to."""

    def __init__(self, path, hang_up=False):
        self.hang_up, self.data = hang_up, b""
        self.s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.s.bind(path)
        self.s.listen(1)
        self.s.settimeout(5)
        self.gone = threading.Event()
        self.thread = threading.Thread(target=self.serve, daemon=True)
        self.thread.start()

    def serve(self):
        try:
            c, _ = self.s.accept()
        except OSError:
            return
        if not self.hang_up:
            while True:
                got = c.recv(4096)
                if not got:
                    break
                self.data += got
        c.close()
        self.gone.set()

    def lines(self):
        self.thread.join(5)
        return self.data.decode().splitlines()


@pytest.fixture
def folder():
    """Short paths, for the socket; SIGTERM's handler as it was afterwards."""
    pytest.importorskip("cv2")
    old = signal.getsignal(signal.SIGTERM)
    with tempfile.TemporaryDirectory() as d:
        yield d
    signal.signal(signal.SIGTERM, old)


def run(monkeypatch, folder, *more, go=True):
    """The runner's main; returns its exit code and the facts."""
    at = lambda n: os.path.join(folder, n)
    if go:
        open(at("go"), "w").close()
    argv = ["x", "--scan", "s", "--calib", "c", "--before", "b", "--after", "a", "--takes-root", "t", "--out", at("live.jsonl"), "--socket", at("sock"),
            "--facts", at("facts.json"), "--ready", at("ready"), "--go", at("go"), "--calm", str(CALM_S), *more]
    monkeypatch.setattr(sys, "argv", argv)
    rc = beside.main()
    with open(at("facts.json"), encoding="utf-8") as f:
        return rc, json.load(f)


TAKES = {"b": recording(1000.0, 8), "a": recording(9000.0, 4)}


def test_every_line_goes_to_the_file_and_to_robothost_with_this_machines_time(monkeypatch, folder):
    live = LiveScan(monkeypatch, TAKES)
    host = Host(os.path.join(folder, "sock"))
    began = time.monotonic()
    rc, facts = run(monkeypatch, folder)
    ended = time.monotonic()
    assert rc == 0 and facts["socket_lost"] is None and os.path.exists(os.path.join(folder, "ready"))
    sent = host.lines()
    assert sent == open(os.path.join(folder, "live.jsonl"), encoding="utf-8").read().splitlines() and len(sent) == 7      # one pair was already on its way when SIGTERM came
    reports = [json.loads(x) for x in sent]
    assert all(began * 1e9 - 1e6 <= r["picture_time_local"] <= ended * 1e9 for r in reports)
    assert all(r["picture_time"] - r["picture_time_local"] == facts["began_ns"] for r in reports)
    assert facts["pairs_shown"] == len(facts["ms"]) == len(facts["late_ms"]) == len(live.seen) == 7
    assert facts["starts_asked"] == 0 and "--real-time" in live.argv and "--starts" not in live.argv
    # the change: the first pair of the changed still, on the recording's clock and on this machine's
    changed = 1000.0 + STEP_S * 3
    assert facts["change_picture_ns"] == pytest.approx(changed * 1e9, abs=1e3)
    assert facts["change_local_ns"] == facts["change_picture_ns"] - facts["began_ns"]
    assert any(r["picture_time_local"] == pytest.approx(facts["change_local_ns"], abs=1e3) for r in reports)


def test_the_starts_it_read_are_counted(monkeypatch, folder):
    LiveScan(monkeypatch, TAKES)
    Host(os.path.join(folder, "sock"))
    starts = os.path.join(folder, "starts.jsonl")
    with open(starts, "w") as f:
        f.write(json.dumps({"time": int((1000.0 + 2.5 * STEP_S) * 1e9), "poses": {"low": [1]}}) + "\n")
    rc, facts = run(monkeypatch, folder, "--starts", starts)
    assert rc == 0 and facts["starts_asked"] == 7 and facts["starts_read"] == 4        # none before the third pair's time
    assert facts["starts_behind_ms"] == pytest.approx([10.0, 30.0, 50.0, 70.0], abs=0.2)


def test_a_late_report_shows_in_the_facts(monkeypatch, folder):
    LiveScan(monkeypatch, TAKES, reports=4, slow={2: 0.15})
    Host(os.path.join(folder, "sock"))
    rc, facts = run(monkeypatch, folder)
    assert rc == 0 and facts["ms"][1] >= 150 and facts["ms"][0] < 100
    assert max(facts["late_ms"][2:]) >= 1.0 and facts["late_ms"][0] < 100


def test_a_socket_that_is_lost_stops_it_and_fails(monkeypatch, folder):
    live = LiveScan(monkeypatch, TAKES, reports=1000)
    host = Host(os.path.join(folder, "sock"), hang_up=True)
    live.slow = {1: 0.1}                                                              # by then RobotHost has closed
    signal.signal(signal.SIGALRM, lambda *_: pytest.fail("it did not stop"))
    signal.alarm(10)
    try:
        rc, facts = run(monkeypatch, folder)
    finally:
        signal.alarm(0)
    assert host.gone.is_set() and rc == 1 and facts["socket_lost"] and len(live.seen) < 5


def test_stopped_before_the_go_nothing_is_said_and_it_fails(monkeypatch, folder):
    live = LiveScan(monkeypatch, TAKES)
    ready = []

    def stop():
        ready.append(os.path.exists(os.path.join(folder, "ready")))
        os.kill(os.getpid(), signal.SIGTERM)

    threading.Timer(0.2, stop).start()
    rc, facts = run(monkeypatch, folder, go=False)
    assert ready == [True] and rc == 1 and live.seen == [] and facts["began_ns"] is None and facts["change_local_ns"] is None
    assert open(os.path.join(folder, "live.jsonl")).read() == ""


def test_the_pictures_are_saved_in_their_colours_and_named_by_this_machines_time(monkeypatch, folder):
    import cv2

    rgb = np.zeros((360, 1280, 3), np.uint8)
    rgb[:, :640] = (255, 0, 0)        # red, as the live scan has it: RGB
    rgb[:, 640:] = (0, 0, 255)        # blue
    LiveScan(monkeypatch, {"b": recording(1000.0, 8, rgb=rgb), "a": recording(9000.0, 4, rgb=rgb)}, reports=3)
    Host(os.path.join(folder, "sock"))
    pictures = os.path.join(folder, "pictures")
    began = time.monotonic_ns()
    run(monkeypatch, folder, "--pictures", pictures)
    name, = os.listdir(pictures)                                                      # two a second: one in these 40 ms
    assert began - 1e6 <= int(name[:-4]) <= time.monotonic_ns()
    saved = cv2.imread(os.path.join(pictures, name))                                  # BGR
    assert saved.shape[:2] == (180, 640)
    assert saved[90, 100] == pytest.approx([0, 0, 255], abs=8) and saved[90, 500] == pytest.approx([255, 0, 0], abs=8)


def test_another_source_is_taken_by_its_name(monkeypatch, folder):
    live = LiveScan(monkeypatch, TAKES, reports=2)
    Host(os.path.join(folder, "sock"))

    def made_up(a, replay, eyes, recordings, stopped):
        assert recordings == ["b", "a"]
        k = 0
        while not stopped():
            yield [Shot("made-up", 50.0 + STEP_S * k)], False
            k += 1

    monkeypatch.setitem(beside.SOURCES, "made-up", made_up)
    rc, facts = run(monkeypatch, folder, "--source", "made-up")
    assert rc == 0 and [p[0].cam for p in live.seen] == ["made-up"] * 3 and facts["change_picture_ns"] is None


def test_an_unknown_source_ends_with_2_and_says_which_there_are(monkeypatch, folder, capsys):
    with pytest.raises(SystemExit) as e:
        run(monkeypatch, folder, "--source", "cameras")
    said = capsys.readouterr().err
    assert e.value.code == 2 and "cameras" in said and "recording" in said
    assert sorted(beside.SOURCES) == ["recording"]
