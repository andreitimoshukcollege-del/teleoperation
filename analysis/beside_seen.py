#!/usr/bin/env python3
"""Draw how far what the operator sees of a moved thing is from where it is, over time.

Reads the `seen-curves.csv` and `seen-manifest.json` that `Teleop.Eval beside-score --seen` wrote
(docs/metrics.md section 14) and computes nothing: each line is the median over the events that
the file already has. Writes `<run>/figures/seen-<delay>ms.png`.

    python analysis/beside_seen.py results/<run> [--delay 300]
"""

import argparse
import csv
import json
import math
import pathlib

LINES = [
    # line in the file, words for somebody who doesn't know the project, colour, width, dashes
    ("copy-uncorrected", "simulated copy, never corrected", "#d55e00", 2.2, "-"),
    ("delayed-look", "no simulation: the cameras' last known place", "#7f7f7f", 2.2, "-"),
    ("copy-corrected", "simulated copy, corrected by the cameras", "#0072b2", 2.8, "-"),
    ("perfect-late-look", "a perfect camera that is only late", "#000000", 1.0, "--"),
]
PANELS = [("push", "Pushed by the robot's arm"), ("by_hand", "Moved by somebody at the real table")]


def read(path, delay_ms):
    """{(kind, line): (seconds, median mm, most events)}; a median with no place in one of the worlds is a gap in the line."""
    found = {}
    with open(path, newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            if r["delay_ms"] == "as-recorded" or abs(float(r["delay_ms"]) - delay_ms) > 1e-6:
                continue
            t, mm, n = found.setdefault((r["kind"], r["line"]), ([], [], []))
            t.append(float(r["t_s"]))
            mm.append(math.nan if r["median_mm"] == "one-world" else float(r["median_mm"]))
            n.append(int(r["events"]))
    if not found:
        raise SystemExit(f"{path} has nothing for {delay_ms} ms")
    return {k: (t, mm, max(n)) for k, (t, mm, n) in found.items()}


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("run", type=pathlib.Path)
    a.add_argument("--delay", type=float, default=300.0, help="one way, ms; one of the file's (default 300)")
    a = a.parse_args()
    curves = read(a.run / "seen-curves.csv", a.delay)
    manifest = json.loads((a.run / "seen-manifest.json").read_text(encoding="utf-8"))

    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 2, figsize=(13, 6.0))
    for ax, (kind, title) in zip(axes, PANELS):
        for line, words, colour, width, dashes in LINES:
            if (kind, line) not in curves:
                continue
            t, mm, n = curves[(kind, line)]
            ax.plot(t, mm, color=colour, lw=width, ls=dashes, label=f"{words} ({n})")
        ax.set_title(title, loc="left", fontsize=13, fontweight="bold")
        ax.set_xlabel("seconds since the thing began to move")
        ax.set_ylim(bottom=0)
        ax.set_xlim(0, 20)
        ax.grid(axis="y", color="#e5e5e5")
        ax.spines[["top", "right"]].set_visible(False)
        ax.legend(frameon=False, fontsize=9, loc="upper right", title="median of (number of events)", title_fontsize=9)
        ax.margins(y=0.35)
        ax.set_ylim(0, ax.get_ylim()[1] * 1.35)
    axes[0].set_ylabel("distance between where it is seen\nand where it really is, mm")
    fig.suptitle(f"How wrong is what the operator sees?  Delay {a.delay:.0f} ms each way", x=0.01, ha="left", fontsize=15)
    seeds = sorted({r["note"]["seed"] for r in manifest["runs"] if r["note"]["network"] == manifest["retimedFrom"]})
    retimed = "re-timed from runs without delay, not run" if a.delay > 0 else "as run"
    fig.text(0.01, 0.01, f"Both tables are simulations. Delay: {retimed}. The two panels have different scales. Network profile {manifest['retimedFrom']}, "
             f"seeds {', '.join(map(str, seeds))}, commit {manifest['gitSha'][:10]}.", fontsize=8.5, color="#555555")
    fig.tight_layout(rect=(0, 0.035, 1, 0.97))
    out = a.run / "figures"
    out.mkdir(exist_ok=True)
    target = out / f"seen-{a.delay:.0f}ms.png"
    if target.exists():
        raise SystemExit(f"{target} is already there; results are written once")
    fig.savefig(target, dpi=130)
    print(target)


if __name__ == "__main__":
    main()
