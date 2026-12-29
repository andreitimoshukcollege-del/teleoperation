"""The line the paced bridge prints when it falls behind real time (teleop_isaac/pace.py), with made-up clocks."""

from teleop_isaac.pace import Pace

MS = 1_000_000


class Clocks:
    """Drives a Pace as the bridge's loop does: 1 ms steps, each given its work, the share of it the thread computed, and its parts."""

    def __init__(self):
        self.now = self.cpu = self.next = 0
        self.switched = [0, 0]
        self.pace = Pace(MS, 0, thread_ns=lambda: self.cpu, process_ns=lambda: 2 * self.cpu, switches=lambda: tuple(self.switched),
                         load=lambda: (7.0, 0, 0))

    def step(self, work_ms, computed=1.0, taken=0):
        began = self.now
        self.pace.begin()
        self.now += int(work_ms * MS)
        self.cpu += int(work_ms * MS * computed)
        self.switched[1] += taken
        self.next += MS
        behind, gave = self.now - self.next, 0
        if behind > 50 * MS:
            self.next, gave = self.now, behind
        line = self.pace.end(began, self.now, int(work_ms * MS * 0.5), int(work_ms * MS * 0.25), 40, behind, gave)
        self.now = max(self.now, self.next)
        return line


def test_on_time_says_nothing():
    c = Clocks()
    assert not any(c.step(0.5) for _ in range(1000))
    assert c.pace.finish(c.now) is None


def test_a_short_stretch_says_nothing():
    c = Clocks()
    assert not any(c.step(w) for w in [0.5] * 10 + [4.0] + [0.5] * 20)


def test_a_long_step_is_told_once_it_has_caught_up():
    c = Clocks()
    lines = [x for x in (c.step(w) for w in [0.5] * 100 + [21.0] + [0.5] * 100) if x]
    assert len(lines) == 1
    assert lines[0].startswith("behind real time from 0.100 s to 0.141 s: at worst 20.0 ms, 0.0 ms given up; 41 steps at 1.00 ms a step")
    assert "on time 0.50 ms a step (physics 0.25, contacts 0.12, rest 0.12), 40 contact pairs" in lines[0]
    assert "computed 100 % of that time" in lines[0] and "load 7 on" in lines[0]


def test_waiting_is_told_from_computing():
    c = Clocks()
    line = [x for x in [c.step(0.5) for _ in range(9)] + [c.step(20.0, computed=0.0, taken=3)] + [c.step(0.5) for _ in range(60)] if x][0]
    assert "computed 49 % of that time (on time 100 %)" in line
    assert "taken away 3 times" in line


def test_what_is_given_up_is_summed_and_a_stretch_at_the_end_is_told():
    c = Clocks()
    assert not any(c.step(2.0) for _ in range(110))
    line = c.pace.finish(c.now)
    assert "at worst 51.0 ms, 102.0 ms given up; 109 steps" in line
