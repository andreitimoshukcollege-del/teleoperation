#!/usr/bin/env python3
"""Draw how far what the operator sees of a moved thing is from where it is, over time.

Reads the `seen-curves.csv` and `seen-manifest.json` that `Teleop.Eval beside-score --seen` wrote
(docs/metrics.md section 14) and computes nothing: each line is the median over the events that
the file already has. Writes `<run>/figures/seen-<delay>ms.png`; with `--against on-arrival` the same
views against the table that the next command will meet, `seen-<delay>ms-on-arrival.png`.

With `--first` it draws `first-3s.png` from `seen-events.csv` instead: the median over the events
(nearest rank, as in `seen.md`) of the mean error over the first 3 s, at each delay, for both.

    python analysis/beside_seen.py results/<run> [--delay 300] [--against on-arrival]
    python analysis/beside_seen.py results/<run> --first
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
AGAINST = {"now": "where it is at that moment", "on-arrival": "where it is when a command given at that moment arrives"}
PANELS = [("push", "Pushed by the robot's arm"), ("by_hand", "Moved by somebody at the real table")]


def read(path, delay_ms, against="now"):
    """{(kind, line): (seconds, median mm, most events)}; a median with no place in one of the worlds is a gap in the line."""
    found = {}
    with open(path, newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            if r.get("against", "now") != against:  # a file from before the second measure has only the first
                continue
            if r["delay_ms"] == "as-recorded" or abs(float(r["delay_ms"]) - delay_ms) > 1e-6:
                continue
            t, mm, n = found.setdefault((r["kind"], r["line"]), ([], [], []))
            t.append(float(r["t_s"]))
            mm.append(math.nan if r["median_mm"] == "one-world" else float(r["median_mm"]))
            n.append(int(r["events"]))
    if not found:
        raise SystemExit(f"{path} has nothing for {delay_ms} ms, {against}")
    return {k: (t, mm, max(n)) for k, (t, mm, n) in found.items()}


def first_seconds(path, network, delays_ms):
    """{(against, kind, line): [median mm at each delay]}; a thing that never stood in both worlds is farther than any, and such a median a gap."""
    found = {}
    with open(path, newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            if r["network"] == network and r["delay_ms"] != "as-recorded":
                found.setdefault((r["against"], r["kind"], r["line"], float(r["delay_ms"])), []).append(float(r["first_mean_mm"] or "inf"))

    def median(values):
        v = sorted(values)[math.ceil(len(values) / 2) - 1] if values else math.inf
        return v if math.isfinite(v) else math.nan

    return {k: [median(found.get((*k, float(d)), [])) for d in delays_ms] for k in {k[:3] for k in found}}


def write(fig, target):
    target.parent.mkdir(exist_ok=True)
    if target.exists():
        raise SystemExit(f"{target} is already there; results are written once")
    fig.savefig(target, dpi=130)
    print(target)


def footnote(manifest):
    seeds = sorted({r["note"]["seed"] for r in manifest["runs"] if r["note"]["network"] == manifest["retimedFrom"]})
    return f"Network profile {manifest['retimedFrom']}, seeds {', '.join(map(str, seeds))}, commit {manifest['gitSha'][:10]}."


def draw_first(plt, run, manifest):
    delays = manifest["oneWayDelaysMs"]
    values = first_seconds(run / "seen-events.csv", manifest["retimedFrom"], delays)
    fig, axes = plt.subplots(2, 2, figsize=(13, 9.5), sharex=True, sharey="col")
    for row, (against, words) in zip(axes, (("now", "Now: is what he sees true at this moment?"), ("on-arrival", "On arrival: is it what his next command will meet?"))):
        for ax, (kind, title) in zip(row, PANELS):
            for line, label, colour, width, dashes in LINES:
                if (against, kind, line) in values:
                    ax.plot(delays, values[(against, kind, line)], color=colour, lw=width, ls=dashes, marker="o", ms=5, label=label)
            ax.set_title(f"{title}\n{words}", loc="left", fontsize=11.5)
            ax.set_xticks(delays)
            ax.set_ylim(bottom=0)
            ax.grid(axis="y", color="#e5e5e5")
            ax.spines[["top", "right"]].set_visible(False)
        row[0].set_ylabel("mean error over the first 3 s, mm\n(median of the events)")
    for ax in axes[1]:
        ax.set_xlabel("delay one way, ms")
    handles, labels = axes[0][0].get_legend_handles_labels()
    fig.legend(handles, labels, frameon=False, fontsize=10, loc="upper left", bbox_to_anchor=(0.005, 0.96), ncol=2)
    fig.suptitle("How wrong is what the operator sees in the first 3 seconds after a thing begins to move?", x=0.01, ha="left", fontsize=15)
    fig.text(0.01, 0.01, "Both tables are simulations. Delays above 0 are re-timed from runs without delay, not run. The left and right panels have different scales.\n"
             "The copy that is never corrected comes from other runs than the rest. A median can jump between groups of events: seen.md counts event by event. "
             f"{footnote(manifest)}", fontsize=8.5, color="#555555")
    fig.tight_layout(rect=(0, 0.05, 1, 0.925))
    write(fig, run / "figures" / "first-3s.png")


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("run", type=pathlib.Path)
    a.add_argument("--delay", type=float, default=300.0, help="one way, ms; one of the file's (default 300)")
    a.add_argument("--against", choices=list(AGAINST), default="now", help="the moment of the table that the view is compared with (default now)")
    a.add_argument("--first", action="store_true", help="draw the first 3 s across the delays instead")
    a = a.parse_args()
    manifest = json.loads((a.run / "seen-manifest.json").read_text(encoding="utf-8"))

    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    if a.first:
        draw_first(plt, a.run, manifest)
        return

    curves = read(a.run / "seen-curves.csv", a.delay, a.against)
    fig, axes = plt.subplots(1, 2, figsize=(13, 6.0))
    for ax, (kind, title) in zip(axes, PANELS):
        for line, words, colour, width, dashes in LINES:
            if (kind, line) not in curves:
                continue
            t, mm, n = curves[(kind, line)]
            ax.plot(t, mm, color=colour, lw=width, ls=dashes, label=f"{words} ({n})")
        ax.set_title(title, loc="left", fontsize=13, fontweight="bold")
        ax.set_xlabel("seconds since the thing began to move" if a.against == "now" else "seconds since the first movement in either of the two compared")
        ax.set_ylim(bottom=0)
        ax.set_xlim(0, 20)
        ax.grid(axis="y", color="#e5e5e5")
        ax.spines[["top", "right"]].set_visible(False)
        ax.legend(frameon=False, fontsize=9, loc="upper right", title="median of (number of events)", title_fontsize=9)
        ax.margins(y=0.35)
        ax.set_ylim(0, ax.get_ylim()[1] * 1.35)
    axes[0].set_ylabel("distance between where it is seen\nand where it really is, mm" if a.against == "now" else "distance between where it is seen\nand where the next command will meet it, mm")
    fig.suptitle(f"How wrong is what the operator sees?  Delay {a.delay:.0f} ms each way" + ("" if a.against == "now" else f"\nCompared with {AGAINST[a.against]}"), x=0.01, ha="left", fontsize=15)
    retimed = "re-timed from runs without delay, not run" if a.delay > 0 else "as run"
    fig.text(0.01, 0.01, f"Both tables are simulations. Delay: {retimed}. The two panels have different scales. "
             f"{footnote(manifest)}", fontsize=8.5, color="#555555")
    fig.tight_layout(rect=(0, 0.035, 1, 0.97))
    write(fig, a.run / "figures" / f"seen-{a.delay:.0f}ms{'' if a.against == 'now' else '-' + a.against}.png")


if __name__ == "__main__":
    main()
