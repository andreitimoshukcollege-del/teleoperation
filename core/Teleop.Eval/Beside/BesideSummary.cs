using System.Globalization;
using System.Text;
using System.Text.Json;
using Teleop.Core.Types;

namespace Teleop.Eval.Beside
{
    /// <summary>The page people read: percentiles and counts, never only a mean.</summary>
    internal static class BesideSummary
    {
        public static string Outcomes(BesideArm arm) => string.Join(", ", arm.Outcomes.Select(o => $"{o.Value} {o.Key}"));

        /// <summary>Every time the copy was no longer together with the robot after the first command, with the text the headset shows.</summary>
        public static List<string> FellOut(BesideRun run)
        {
            var all = new List<string>();
            string before = "";
            foreach ((double t, string stage, string text) in run.Stages)
            {
                if (before == "Together" && stage != "Together" && t >= run.FirstCommandSeconds) all.Add(FormattableString.Invariant($"{t - run.FirstCommandSeconds:F1} s {stage}: {text}"));
                before = stage;
            }

            return all;
        }

        private static string N(double v) => double.IsNaN(v) ? "-" : double.IsInfinity(v) ? "one world" : v.ToString("F1", CultureInfo.InvariantCulture);

        private static string Three(IEnumerable<double> values)
        {
            List<double> v = values.ToList();
            return v.Count == 0 ? "-" : $"{N(BesideScore.Percentile(v, 50))} / {N(BesideScore.Percentile(v, 90))} / {N(v.Max())}";
        }

        private static string Gap(IEnumerable<(double Mm, double Deg)> gaps)
        {
            List<(double Mm, double Deg)> v = gaps.ToList();
            return $"{Three(v.Select(g => g.Mm))} mm, {Three(v.Select(g => g.Deg))} deg";
        }

        private static readonly string[] PaceNames = { "median", "p5", "worst_10s" };

        /// <summary>Simulated over real seconds of one world while both ran and the hand drove: 0 the median, 1 the 5th percentile, 2 the worst 10 s. NaN when the run did not note it.</summary>
        public static double Pace(BesideRun run, string world, int which) =>
            run.Note.ValueKind == JsonValueKind.Object && run.Note.TryGetProperty("pace_windows", out JsonElement all) && all.TryGetProperty(world, out JsonElement w) && w.ValueKind == JsonValueKind.Object ? w.GetProperty(PaceNames[which]).GetDouble() : double.NaN;

        /// <summary>The machine's load over the last minute; NaN when the run did not note it.</summary>
        public static double Load(BesideRun run, string when) => run.Note.ValueKind == JsonValueKind.Object && run.Note.TryGetProperty(when, out JsonElement l) ? l[0].GetDouble() : double.NaN;

        private static string PaceOf(BesideRun run, string world) =>
            double.IsNaN(Pace(run, world, 0)) ? "-" : FormattableString.Invariant($"{Pace(run, world, 0):F3} / {Pace(run, world, 1):F3} / {Pace(run, world, 2):F3}");

        public static string Text(List<BesideRun> runs, List<BesideScoreCommand.Ended> broken, int starts, List<BesideRow> rows, List<BesideCorrectionRow> corrections)
        {
            var b = new StringBuilder("# The simulated copy beside the real table\n\n"
                + "One scripted hand drove both worlds. The second table, another simulation, played the robot and the real table. Definitions: docs/metrics.md section 14.\n"
                + "Gaps are median / 90th percentile / worst over the things that moved in either world. Right: within 10 mm and 10 degrees, and so to the end of the watching. What was right all along from its rest is counted by itself: it needed no live scan.\n"
                + "Two things set the worlds apart, and they are never counted together: the arm's pushes, which both worlds got, and somebody who moves a thing at the real table, of which the copy isn't told. Nobody's hand is in the pictures, and the operator's motion is paused for about two seconds while the thing is moved, because the robot's host takes such a move only then.\n"
                + "Live scan off: it looks and reports, and its reports correct nothing.\n\n");
            b.Append(CultureInfo.InvariantCulture, $"{broken.Count(e => e.StartFailed)} of {starts} starts failed.\n\n");
            Trail(b, runs);
            Table(b, "All runs", runs, rows, corrections);
            if (runs.Exists(r => r.Slow) && runs.Exists(r => !r.Slow))
            {
                Table(b, "Without the runs whose pace was under 0.99", runs.Where(r => !r.Slow).ToList(), rows.Where(r => !r.Run.Slow).ToList(), corrections.Where(c => !c.Run.Slow).ToList());
            }

            List<BesideRow> doubtful = rows.Where(r => r.Moved && r.RightOnlyBySymmetry).ToList();
            b.Append(CultureInfo.InvariantCulture, $"Right 15 s after only because the live scan can't tell the thing from itself turned otherwise: {doubtful.Count} of {rows.Count(r => r.Moved)}{(doubtful.Count == 0 ? "" : " (" + string.Join(", ", doubtful.Select(r => $"{Name(r.Run)} {What(r.Event)} {r.Thing}")) + ")")}.\n\n");
            b.Append("## Every push and every move by hand\n\n| run | what | thing | went | before | moving, median / p95 | at rest | 15 s after | right after | live scan said, after it came to rest | decided | why a gap stayed |\n|---|---|---|---|---|---|---|---|---|---|---|---|\n");
            foreach (BesideRow r in rows)
            {
                string who = r.Thing + (r.Target ? "" : r.Moved ? " (not the target)" : " (nobody moved it)");
                b.Append(CultureInfo.InvariantCulture, $"| {Name(r.Run)} | {What(r.Event)} | {who} | {N(r.TravelRealMm)} mm | {One(r.Before)} | {N(r.MovingMedianMm ?? double.NaN)} / {N(r.MovingP95Mm ?? double.NaN)} mm | {One(r.Rest)}{(r.CorrectedBeforeRest ? " (corrected before both were at rest)" : "")} | {One(r.After)} | {(r.RightSeconds is double s ? N(s) + " s" : "never")} | {r.Said} | {r.Decided} | {r.LeftAlone} |\n");
            }

            b.Append("\n## From the thing's rest to its correction\n\nSeconds after the second table's thing came to rest, median / 90th percentile / worst of those that came; live scan on.\n\n| what | network | first picture | report says moved | decided | applied |\n|---|---|---|---|---|---|\n");
            foreach (var g in rows.Where(r => r.Run.Live == "on" && r.Moved).GroupBy(r => (r.Event.Kind, r.Run.Network)).OrderByDescending(g => g.Key.Kind, StringComparer.Ordinal).ThenByDescending(g => g.Key.Network, StringComparer.Ordinal))
            {
                List<BesideRow> on = g.ToList();
                string Part(Func<BesideRow, double?> of) => $"{Three(on.Select(of).OfType<double>())} ({on.Count(r => of(r) != null)} of {on.Count})";
                b.Append(CultureInfo.InvariantCulture, $"| {g.Key.Kind} | {g.Key.Network} | {Part(r => r.PictureSeconds)} | {Part(r => r.MovedSeconds)} | {Part(r => r.DecidedSeconds)} | {Part(r => r.AppliedSeconds)} |\n");
            }

            foreach (string kind in new[] { BesideEvent.Pushed, BesideEvent.Hand })
            {
                b.Append(CultureInfo.InvariantCulture, $"\n## The largest gaps that stayed, live scan on: {kind}\n\n");
                foreach (BesideRow r in rows.Where(r => r.Run.Live == "on" && r.Moved && r.Event.Kind == kind).OrderByDescending(r => r.After.Mm).Take(3))
                {
                    b.Append(CultureInfo.InvariantCulture, $"- {Name(r.Run)}, {What(r.Event)}, {r.Thing}: {One(r.After)} (at rest {One(r.Rest)}). The live scan said {r.Said}. Decided: {r.Decided}. {(r.LeftAlone.Length == 0 ? "No gap over 3 mm or 3 degrees" : "Why: " + r.LeftAlone)}.\n");
                }
            }

            b.Append("\n## Corrections\n\n");
            List<BesideCorrectionRow> done = corrections.Where(c => c.Correction.Applied).ToList();
            b.Append(CultureInfo.InvariantCulture, $"{corrections.Count} asked, {done.Count} applied, {done.Count(c => c.Known)} of them of things that are on the second table: {done.Count(c => c.Worse)} made the gap larger by more than 3 mm or 3 degrees{Kinds(done)}, {done.Count(c => c.NobodyMoved)} were of things nobody had moved.\n");
            b.Append(CultureInfo.InvariantCulture, $"{corrections.Count(c => c.Touched)} of a thing the copy's arm had touched less than 0.3 s before, {corrections.Count(c => c.TouchedAfter)} of one it touched less than 0.3 s later.\n");
            List<double> arm = done.Select(c => c.ArmChangeDeg).Where(double.IsFinite).ToList();
            b.Append(CultureInfo.InvariantCulture, $"The copy's arm, farthest joint from its command, half a second after a correction less half a second before: {Three(arm)} degrees ({arm.Count} corrections). While the arm is on its way this holds how far it lags behind its command, so a large number alone is no sign that the correction pushed it.\n\n");
            foreach (BesideCorrectionRow c in corrections.Where(c => !c.Correction.Applied || c.Worse || c.NobodyMoved || c.Touched || !c.Known))
            {
                string what = string.Join(", ", new[] { c.Correction.Applied ? null : "refused: " + c.Correction.Why, c.Worse ? "worse" : null, c.NobodyMoved ? "nobody had moved it" : null, c.Touched ? "touched" : null, c.Known ? null : "not on the second table" }.OfType<string>());
                b.Append(CultureInfo.InvariantCulture, $"- {Name(c.Run)} at {c.Correction.Ticks / 1e9 - c.Run.FirstCommandSeconds:F1} s: {c.Correction.Part} {c.Correction.Kind}/{c.Correction.Reason}: {what}; gap {(c.Before is { } g ? One(g) : "-")}, then {(c.After is { } h ? One(h) : "-")}\n");
            }

            b.Append("\n## Runs\n\nPace: simulated seconds per real second while both worlds ran and the hand drove. Both worlds, the cameras and the live scan share one machine here; at the robot only one world runs on it, so slowness is this experiment's, not the product's.\n\n| run | pace, copy: median / 5th percentile / worst 10 s | pace, second table | load before, after | together | fell out | commands, copy | commands, second table | reports | the scan's own inventions | moved by hand |\n|---|---|---|---|---|---|---|---|---|---|---|\n");
            foreach (BesideRun r in runs)
            {
                List<string> fell = FellOut(r);
                b.Append(CultureInfo.InvariantCulture, $"| {Name(r)} | {PaceOf(r, "copy")}{(r.Slow ? " SLOW" : "")} | {PaceOf(r, "real")} | {N(Load(r, "load"))}, {N(Load(r, "load_after"))} | {100 * r.TogetherShare:F1} % | {(fell.Count == 0 ? "never" : string.Join("; ", fell))} | {Outcomes(r.CopyArm)} | {Outcomes(r.RealArm)} | {r.Reports.Count}{(r.BadReports > 0 ? $", {r.BadReports} unreadable" : "")} | {(r.Absent.Count == 0 ? "none" : string.Join(", ", r.Absent))} | {Hands(r)} |\n");
            }

            foreach (BesideScoreCommand.Ended e in broken) b.Append($"| {e.Table}/{e.Name} | - | - | - | - | {e.Why} | | | | | |\n");
            return b.ToString();
        }

        private static string What(BesideEvent v) => $"{(v.ByHand ? "by hand" : "push")} {v.Number}";

        private static string Hands(BesideRun r) =>
            string.Join("; ", r.HandMoves.Select(m => $"{r.Parts.FirstOrDefault(p => p.Id == m.Target).Name ?? m.Target.ToString(CultureInfo.InvariantCulture)}: {m.Outcome}").Concat(r.PassedOver)) is { Length: > 0 } all ? all : "nothing";

        // Worse is read by millimetres and by degrees: which it was, and whether the thing came nearer all the same.
        private static string Kinds(List<BesideCorrectionRow> of)
        {
            List<BesideCorrectionRow> worse = of.Where(c => c.Worse).ToList();
            if (worse.Count == 0) return "";
            int away = worse.Count(c => c.Correction.Kind == SceneCorrectionKind.TakeAway), nearer = worse.Count(c => c.After is { } a && c.Before is { } b && a.Mm < b.Mm - BesideScore.MovedMm);
            return string.Create(CultureInfo.InvariantCulture, $" ({away} taken away though it stood elsewhere on the second table, {nearer} put nearer but turned more, {worse.Count - away - nearer} farther off or only turned)");
        }

        private static string Name(BesideRun r) => $"{r.Table}/{r.Name}";

        private static string One((double Mm, double Deg) g) => double.IsInfinity(g.Mm) ? "in one world only" : $"{N(g.Mm)} mm {N(g.Deg)} deg";

        private static string Share(List<BesideRow> of, Func<BesideRow, double> seconds) =>
            of.Sum(r => r.WatchedSeconds) is > 0 and var all ? string.Create(CultureInfo.InvariantCulture, $"{100 * of.Sum(seconds) / all:F0} %") : "-";

        /// <summary>The percentile of the arm's trail over all windows of these runs, ms; NaN without one.</summary>
        public static double TrailMs(IEnumerable<BesideRun> runs, double percent)
        {
            List<double> all = runs.SelectMany(r => r.Trail).Select(w => w.Seconds * 1000.0).OfType<double>().ToList();
            return all.Count == 0 ? double.NaN : BesideScore.Percentile(all, percent);
        }

        private static void Trail(StringBuilder b, List<BesideRun> runs)
        {
            b.Append("## The delay that the copy hides\n\nHow long the robot's reported arm trails the copy's arm, both as the operator's end received them: the shift in time at which the one lies best on the other, in windows of 2 s in which the arm moved.\n\n| network | runs | windows (without a clear answer) | trail, median / 95th percentile / worst | only runs that kept pace, median / 95th percentile |\n|---|---|---|---|---|\n");
            foreach (IGrouping<string, BesideRun> g in runs.GroupBy(r => r.Network).OrderByDescending(g => g.Key, StringComparer.Ordinal))
            {
                List<BesideRun> kept = g.Where(r => !r.Slow).ToList();
                b.Append(CultureInfo.InvariantCulture, $"| {g.Key} | {g.Count()} | {g.Sum(r => r.Trail.Count)} ({g.Sum(r => r.Trail.Count(w => w.Seconds == null))}) | {TrailMs(g, 50):F0} / {TrailMs(g, 95):F0} / {TrailMs(g, 100):F0} ms | {TrailMs(kept, 50):F0} / {TrailMs(kept, 95):F0} ms |\n");
            }

            b.Append('\n');
        }

        private static void Table(StringBuilder b, string title, List<BesideRun> runs, List<BesideRow> rows, List<BesideCorrectionRow> corrections)
        {
            foreach (string kind in new[] { BesideEvent.Pushed, BesideEvent.Hand })
            {
                b.Append($"## {title}: {kind}\n\n| live scan | network | runs (different ones) | things moved | gap before | gap at rest | gap 15 s after | right all along / within 5 s / 5 to 10 s / later / never | not right, share of the watching | in one world only, share | made worse | corrected though nobody had moved it | touched when corrected | together |\n|---|---|---|---|---|---|---|---|---|---|---|---|---|---|\n");
                foreach (IGrouping<(string Live, string Network), BesideRun> g in runs.GroupBy(r => (r.Live, r.Network)).OrderByDescending(g => g.Key.Live, StringComparer.Ordinal).ThenByDescending(g => g.Key.Network, StringComparer.Ordinal))
                {
                    HashSet<BesideRun> own = g.ToHashSet();
                    List<BesideRow> of = rows.Where(r => own.Contains(r.Run) && r.Moved && r.Event.Kind == kind).ToList();
                    List<BesideCorrectionRow> set = corrections.Where(c => own.Contains(c.Run) && c.Event?.Kind == kind).ToList();
                    b.Append(CultureInfo.InvariantCulture, $"| {g.Key.Live} | {g.Key.Network} | {own.Count} ({own.Select(r => (r.Table, r.Seed)).Distinct().Count()}) | {of.Count} | {Gap(of.Select(r => r.Before))} | {Gap(of.Select(r => r.Rest))} | {Gap(of.Select(r => r.After))} | ")
                        .Append(CultureInfo.InvariantCulture, $"{of.Count(r => r.RightSeconds == 0)} / {of.Count(r => r.RightSeconds is > 0 and <= 5)} / {of.Count(r => r.RightSeconds is > 5 and <= 10)} / {of.Count(r => r.RightSeconds > 10)} / {of.Count(r => r.RightSeconds == null)} | {Share(of, r => r.WrongSeconds)} | {Share(of, r => r.MissingSeconds)} | ")
                        .Append(CultureInfo.InvariantCulture, $"{set.Count(c => c.Worse)} of {set.Count(c => c.Correction.Applied)}{Kinds(set)} | {set.Count(c => c.NobodyMoved && c.Correction.Applied)} | {set.Count(c => c.Touched)} | {Three(own.Select(r => 100 * r.TogetherShare))} % |\n");
                }

                b.Append('\n');
            }
        }
    }
}
