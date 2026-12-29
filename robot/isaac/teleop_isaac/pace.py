"""When the paced bridge falls behind real time: from when to when, how much, and what its main thread did meanwhile (docs/adr/0041).

A stretch begins with a step that ends more than one step late and ends with the first step that is on time again. Its line compares the
stretch's steps with the ones on time, split into PhysX, the contact report and the rest, and says whether the thread computed (its own CPU
time against the wall clock) or waited for a core or for PhysX's workers. No Isaac import: the tests run it with made-up clocks."""

from __future__ import annotations

import gc
import os
import resource
import time
from typing import Optional

REPORT_NS = 5_000_000  # a stretch that was never this far behind is not worth a line
PARTS = ("physics", "contacts", "rest")


def _switches():
    """How often this thread gave its core up by itself, and how often the kernel took it away."""
    u = resource.getrusage(resource.RUSAGE_THREAD)
    return u.ru_nvcsw, u.ru_nivcsw


class _Steps:
    """Sums over steps."""

    def __init__(self):
        self.n = self.cpu = self.wall = self.headers = 0
        self.parts = [0, 0, 0]

    def add(self, wall, cpu, physics, contacts, headers):
        self.n += 1
        self.wall += wall
        self.cpu += cpu
        self.headers += headers
        for k, v in enumerate((physics, contacts, wall - physics - contacts)):
            self.parts[k] += v

    def text(self) -> str:
        n = max(1, self.n)
        return (f"{self.wall / n / 1e6:.2f} ms a step (" + ", ".join(f"{name} {v / n / 1e6:.2f}" for name, v in zip(PARTS, self.parts))
                + f"), {self.headers / n:.0f} contact pairs")


class Pace:
    def __init__(self, step_ns: int, start_ns: int, *, thread_ns=time.thread_time_ns, process_ns=time.process_time_ns, switches=_switches,
                 load=os.getloadavg):
        self.step_ns, self.start_ns = step_ns, start_ns
        self.thread_ns, self.process_ns, self.switches, self.load = thread_ns, process_ns, switches, load
        self.usual, self.late = _Steps(), None
        self.gc_ns = self._gc_began = self._gc_at = 0
        self._cpu = thread_ns()
        self._process, self._switched = process_ns(), switches()

    def watch_gc(self) -> None:
        gc.callbacks.append(self._gc)

    def _gc(self, phase, info) -> None:
        if phase == "start":
            self._gc_began = time.monotonic_ns()
        else:
            self.gc_ns += time.monotonic_ns() - self._gc_began

    def begin(self) -> None:
        """At the start of a step, after the wait for it."""
        self._cpu = self.thread_ns()
        if self.late is None:
            self._process, self._gc_at, self._switched = self.process_ns(), self.gc_ns, self.switches()

    def end(self, began_ns: int, now_ns: int, physics_ns: int, contacts_ns: int, headers: int, behind_ns: int, given_up_ns: int) -> Optional[str]:
        """After a step's work: ``behind_ns`` as the loop measured it, ``given_up_ns`` what it dropped just now. The line of a stretch that
        ended with this step, or None."""
        step = now_ns - began_ns, self.thread_ns() - self._cpu, physics_ns, contacts_ns, headers
        if self.late is None:
            if behind_ns <= self.step_ns:
                self.usual.add(*step)
                return None
            self.late, self._from, self._worst, self._gave = _Steps(), began_ns, 0, 0
        self.late.add(*step)
        self._worst = max(self._worst, behind_ns)
        self._gave += given_up_ns
        if behind_ns > 0:
            return None
        text = self._line(now_ns) if self._worst >= REPORT_NS else None
        self.late = None
        return text

    def finish(self, now_ns: int) -> Optional[str]:
        """The line of a stretch that is still going on when the bridge stops."""
        return self._line(now_ns) if self.late is not None and self._worst >= REPORT_NS else None

    def _line(self, now_ns: int) -> str:
        s, wall = self.late, max(1, now_ns - self._from)
        own, taken = (b - a for a, b in zip(self._switched, self.switches()))
        return (f"behind real time from {(self._from - self.start_ns) / 1e9:.3f} s to {(now_ns - self.start_ns) / 1e9:.3f} s: at worst "
                f"{self._worst / 1e6:.1f} ms, {self._gave / 1e6:.1f} ms given up; {s.n} steps at {s.text()}, on time {self.usual.text()}; "
                f"its thread computed {100 * s.cpu / max(1, s.wall):.0f} % of that time (on time {100 * self.usual.cpu / max(1, self.usual.wall):.0f} %), "
                f"the process used {(self.process_ns() - self._process) / wall:.1f} cores; the core was taken away {taken} times, given up {own} times; "
                f"garbage collection {(self.gc_ns - self._gc_at) / 1e6:.1f} ms; load {self.load()[0]:.0f} on {os.cpu_count()} cores")
