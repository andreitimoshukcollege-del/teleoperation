#!/usr/bin/env python3
"""Where two JetRover twins' frame time goes on the one GPU machine (docs/gpu-machine.md "Frame-rate options"). Standard
library only, read-only: it never starts, stops or signals anything.

  twin_fps.py cpu [seconds]            each twin process's CPU and run-queue wait over `seconds` (default 10), per thread
                                       group, from /proc/<pid>/task/*/schedstat: how much a thread was ready to run but had
                                       no core. The main thread is MAIN.
  twin_fps.py overlap <log0> <log1>    two renderers' --timing-log files: each one's frame period, render and its main-thread
                                       CPU, and how often its render overlapped the other's (both on the GPU at once), with
                                       their phase difference. [--last-s S] reads the last S seconds only (default 120).
  twin_fps.py gpu [samples]            nvidia-smi pmon: each process's share of the GPU's SMs, sampled once a second.

Run on the GPU machine: `ssh <gpu> 'python3 -I - cpu 10' < scripts/gpu/twin_fps.py`.
"""

from __future__ import annotations

import collections
import os
import re
import statistics
import subprocess
import sys
import time
from typing import Dict, List, Optional, Sequence, Tuple

KINDS = ("teleop_isaac.renderer", "teleop_isaac.jetrover_bridge", "Teleop.RobotHost.dll", "Teleop.Eval")


# --- cpu ------------------------------------------------------------------------------------------------------------------

def twin_processes(proc: str = "/proc", uid: Optional[int] = None) -> Dict[str, str]:
    """pid -> '<kind> twin<N>' for this user's twin processes (told apart by the sessions folder their --record-control names)."""
    uid = os.getuid() if uid is None else uid
    out = {}
    for p in os.listdir(proc):
        if not p.isdigit():
            continue
        try:
            if os.stat(os.path.join(proc, p)).st_uid != uid:
                continue
            with open(os.path.join(proc, p, "cmdline"), "rb") as f:
                argv = f.read().decode(errors="replace").split("\0")
        except OSError:
            continue
        if not argv or argv[0].endswith("bash") or argv[0].endswith("sh"):
            continue
        kind = next((k for k in KINDS if any(k in a for a in argv)), None)
        if kind is None:
            continue
        control = next((a for a in argv if a.endswith("/.active")), "")
        m = re.search(r"jetrover-isaac-twin(\d+)/", control)
        out[p] = f"{kind} twin{m.group(1) if m else 0}"
    return out


def thread_stats(pid: str, proc: str = "/proc") -> Dict[str, Tuple[str, int, int, int]]:
    """tid -> (group, ns on a CPU, ns waiting on a run queue, timeslices). The group is the thread's name with its trailing
    number dropped, or MAIN for the main thread."""
    out = {}
    base = os.path.join(proc, pid, "task")
    try:
        tids = os.listdir(base)
    except OSError:
        return out
    for t in tids:
        try:
            with open(os.path.join(base, t, "comm")) as f:
                comm = f.read().strip()
            with open(os.path.join(base, t, "schedstat")) as f:
                on, wait, n = (int(x) for x in f.read().split()[:3])
        except (OSError, ValueError):
            continue
        out[t] = ("MAIN" if t == pid else re.sub(r"\d+$", "#", comm), on, wait, n)
    return out


def cpu_report(before: Dict[str, Dict], after: Dict[str, Dict], names: Dict[str, str], seconds: float) -> List[str]:
    """Each process's CPU and run-queue wait between two thread_stats snapshots, in cores' worth (100% = one core)."""
    lines = []
    for pid in sorted(after, key=lambda p: names.get(p, "")):
        groups: Dict[str, List[int]] = collections.defaultdict(lambda: [0, 0, 0, 0])
        for tid, (group, on, wait, n) in after[pid].items():
            if tid not in before.get(pid, {}):
                continue
            _, on0, wait0, n0 = before[pid][tid]
            g = groups[group]
            g[0] += on - on0
            g[1] += wait - wait0
            g[2] += n - n0
            g[3] += 1
        scale = seconds * 1e7  # ns over the window -> percent of one core
        on = sum(g[0] for g in groups.values())
        wait = sum(g[1] for g in groups.values())
        lines.append(f"{names.get(pid, pid)} (pid {pid}): cpu {on / scale:.0f}%, run-queue wait {wait / scale:.0f}%")
        for group, g in sorted(groups.items(), key=lambda x: -(x[1][0] + x[1][1]))[:8]:
            if g[0] + g[1] >= scale:  # at least 1% of a core either way
                lines.append(f"  {group:18s} x{g[3]:<3d} cpu {g[0] / scale:6.1f}%  wait {g[1] / scale:6.1f}%  "
                             f"({g[1] / max(g[2], 1) / 1e3:.0f} us a wait, {g[2] / seconds:.0f} slices/s)")
    return lines


# --- overlap --------------------------------------------------------------------------------------------------------------

Frame = Tuple[int, int, int, int, int, int, int]  # frame, start, posed, rendered, end, render_cpu, recording


def read_timing(lines: Sequence[str]) -> List[Frame]:
    """A renderer's --timing-log (renderer.FRAME_TIMING_FIELDS): one frame a line; comment lines start with #."""
    out = []
    for line in lines:
        if line.startswith("#") or not line.strip():
            continue
        parts = line.split()
        if len(parts) != 7:
            continue
        try:
            out.append(tuple(int(x) for x in parts))  # type: ignore[arg-type]
        except ValueError:
            continue
    return out


def last_seconds(frames: List[Frame], seconds: float, end: Optional[int] = None) -> List[Frame]:
    if not frames:
        return frames
    end = frames[-1][4] if end is None else end
    return [f for f in frames if f[1] >= end - seconds * 1e9 and f[4] <= end]


def overlap_ns(windows: List[Tuple[int, int]], others: List[Tuple[int, int]]) -> List[int]:
    """For each window, how long it overlapped any of the others (both sorted by start, non-overlapping within a list)."""
    out, j = [], 0
    for a0, a1 in windows:
        while j < len(others) and others[j][1] <= a0:
            j += 1
        k, total = j, 0
        while k < len(others) and others[k][0] < a1:
            total += max(0, min(a1, others[k][1]) - max(a0, others[k][0]))
            k += 1
        out.append(total)
    return out


def stalls(frames: List[Frame], factor: float = 2.5) -> List[int]:
    """The start times of frames that began more than ``factor`` median periods after the one before."""
    if len(frames) < 3:
        return []
    periods = [b[1] - a[1] for a, b in zip(frames, frames[1:])]
    limit = factor * statistics.median(periods)
    return [b[1] for a, b in zip(frames, frames[1:]) if b[1] - a[1] > limit]


def shared_stalls(mine: List[int], other: List[int], within_ns: int = 50_000_000) -> int:
    """How many of ``mine`` came within ``within_ns`` of one of ``other``: a stall both renderers had at once has a cause they
    share (the GPU, the machine), one alone a cause of its own."""
    return sum(1 for t in mine if any(abs(t - u) <= within_ns for u in other))


def summarise(frames: List[Frame], other: List[Frame]) -> Dict[str, float]:
    """One renderer's frames against the other's: medians in ms, the share of its render time the other was rendering too,
    and the median phase of its frame starts against the other's (0: together, 0.5: half a frame apart)."""
    if len(frames) < 3:
        return {}
    periods = [b[1] - a[1] for a, b in zip(frames, frames[1:])]
    renders = [(f[2], f[3]) for f in frames]
    over = overlap_ns(renders, [(f[2], f[3]) for f in other])
    render_total = sum(b - a for a, b in renders)
    phases = []
    starts = [f[1] for f in other]
    j = 0
    for f in frames:
        while j + 1 < len(starts) and starts[j + 1] <= f[1]:
            j += 1
        if j + 1 < len(starts) and starts[j] <= f[1] < starts[j + 1]:
            phases.append((f[1] - starts[j]) / (starts[j + 1] - starts[j]))
    return {
        "frames": len(frames),
        "fps": (len(frames) - 1) / ((frames[-1][1] - frames[0][1]) / 1e9),
        "period_ms": statistics.median(periods) / 1e6,
        "render_ms": statistics.median(b - a for a, b in renders) / 1e6,
        "render_cpu_ms": statistics.median(f[5] for f in frames) / 1e6,
        "frame_ms": statistics.median(f[4] - f[1] for f in frames) / 1e6,
        "recording_share": sum(f[6] for f in frames) / len(frames),
        "render_overlap_share": sum(over) / render_total if render_total else 0.0,
        "phase_median": statistics.median(phases) if phases else float("nan"),
        "stalls": len(stalls(frames)),
        "stalls_shared": shared_stalls(stalls(frames), stalls(other)),
    }


# --- main -----------------------------------------------------------------------------------------------------------------

def main(argv: Optional[List[str]] = None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if not argv or argv[0] not in ("cpu", "overlap", "gpu"):
        print(__doc__, file=sys.stderr)
        return 2
    if argv[0] == "cpu":
        seconds = float(argv[1]) if len(argv) > 1 else 10.0
        names = twin_processes()
        if not names:
            print("no twin processes of this user are running", file=sys.stderr)
            return 1
        before = {p: thread_stats(p) for p in names}
        time.sleep(seconds)
        after = {p: thread_stats(p) for p in names}
        print("\n".join(cpu_report(before, after, names, seconds)))
        return 0
    if argv[0] == "overlap":
        rest = [a for a in argv[1:] if not a.startswith("--")]
        last = 120.0
        if "--last-s" in argv:
            last = float(argv[argv.index("--last-s") + 1])
            rest = [a for a in rest if a != argv[argv.index("--last-s") + 1]]
        if len(rest) != 2:
            print(__doc__, file=sys.stderr)
            return 2
        logs = []
        for path in rest:
            with open(path) as f:
                logs.append(read_timing(f.readlines()))
        end = min(l[-1][4] for l in logs if l) if all(logs) else None
        logs = [last_seconds(l, last, end) for l in logs]
        for name, mine, other in ((rest[0], logs[0], logs[1]), (rest[1], logs[1], logs[0])):
            s = summarise(mine, other)
            if not s:
                print(f"{name}: too few frames")
                continue
            print(f"{name}: {s['frames']} frames, {s['fps']:.1f} fps, period {s['period_ms']:.1f} ms, frame {s['frame_ms']:.1f} ms, "
                  f"render {s['render_ms']:.1f} ms (main thread on a CPU {s['render_cpu_ms']:.1f} ms), recording {s['recording_share']:.0%}; "
                  f"the other renderer rendered during {s['render_overlap_share']:.0%} of its render time; phase against it "
                  f"{s['phase_median']:.2f}; {s['stalls']} stalls (over 2.5 periods), {s['stalls_shared']} of them within 50 ms of "
                  f"one of the other's")
        return 0
    samples = int(argv[1]) if len(argv) > 1 else 10
    out = subprocess.run(["nvidia-smi", "pmon", "-s", "u", "-c", str(samples)], capture_output=True, text=True).stdout
    sm: Dict[str, List[int]] = collections.defaultdict(list)
    for line in out.splitlines():
        parts = line.split()
        if line.startswith("#") or len(parts) < 5 or not parts[1].isdigit():
            continue
        sm[f"{parts[1]} {parts[-1]}"].append(int(parts[3]) if parts[3].isdigit() else 0)
    for k, v in sorted(sm.items(), key=lambda x: -sum(x[1])):
        print(f"pid {k}: SM {statistics.mean(v):.0f}% mean, {max(v)}% max over {len(v)} samples")
    return 0


if __name__ == "__main__":
    sys.exit(main())
