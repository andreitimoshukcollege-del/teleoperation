using System.Globalization;
using System.Text;
using Teleop.Core.Types;
using Teleop.Eval.SceneCorrect;
using Teleop.RobotHost.Live;

namespace Teleop.Eval.Beside
{
    /// <summary>
    /// How far what the operator sees of a moved thing is from where it really is at that moment, over time, for a one-way delay
    /// (docs/metrics.md section 14). Every delay but the recorded one is <b>re-timed</b>: the runs under `lan` with their times shifted, not run.
    /// </summary>
    internal static class BesideSeen
    {
        public const double Seconds = 20.0, StepSeconds = 0.05, FarMm = 10.0;

        /// <summary>What the operator looks at. Look: the newest report's place; Late: a perfect look that is only late; Copy: the copy, uncorrected; Corrected: the copy that the live scan corrects.</summary>
        public const string Look = "delayed-look", Late = "perfect-late-look", Copy = "copy-uncorrected", Corrected = "copy-corrected";

        /// <summary>One thing in one event: the error (mm, infinite when it is seen in no place or stands nowhere) every <see cref="StepSeconds"/> from its first movement.</summary>
        internal sealed class Curve
        {
            public required BesideRun Run { get; init; }
            public required BesideEvent Event { get; init; }
            public required string Thing { get; init; }
            public required string Line { get; init; }
            public required double DelayMs { get; init; }
            public required bool Retimed { get; init; }
            public required double[] Mm { get; init; }
            private IEnumerable<double> Seen => Mm.Where(double.IsFinite);
            public double MeanMm => Seen.Any() ? Seen.Average() : double.NaN;
            public double MostMm => Seen.Any() ? Seen.Max() : double.NaN;
            public double FarSeconds => Mm.Count(m => m > FarMm) * StepSeconds;
            public double MissingSeconds => Mm.Count(double.IsInfinity) * StepSeconds;
        }

        /// <summary>The curves of one run. delayTicks null: as recorded, nothing shifted.</summary>
        public static List<Curve> Of(BesideRun run, long? delayTicks)
        {
            var curves = new List<Curve>();
            List<BesideRow> rows = BesideScore.Rows(run).Where(r => r.Moved).ToList();
            foreach (BesideRow row in rows)
            {
                LiveScanPart part = run.Parts.First(p => p.Name == row.Thing);
                BesideEvent e = row.Event;
                List<long> moments = run.Moments(e.From, e.Until).ToList();
                List<BesideCorrection> set = run.Corrections.Where(c => c.Id == part.Id && c.Changes && c.Applied).OrderBy(c => c.Ticks).ToList();
                long firstFix = set.Where(c => c.Ticks > e.From).Select(c => c.Ticks).DefaultIfEmpty(long.MaxValue).First();
                long real = Starts(t => run.RealAt(part, t), moments), copy = e.ByHand ? long.MaxValue : Starts(t => run.CopyAt(part, t), moments.Where(t => t < firstFix));

                // The commands reach the table d later, and what is measured there reaches the operator another d later. A hand at the table waits for no command.
                long d = delayTicks ?? 0, table = e.ByHand ? 0 : d, back = table + d;
                long zero = Math.Min(copy, real == long.MaxValue ? real : real + table);
                if (zero == long.MaxValue) continue;
                long until = Math.Min(run.EndTicks, rows.Where(r => r.Thing == row.Thing && r.Event.From > e.From).Select(r => r.Event.From).DefaultIfEmpty(long.MaxValue).Min());
                int count = (int)Math.Min(Math.Round(Seconds / StepSeconds), Math.Floor((until - zero) / 1e9 / StepSeconds));
                if (count <= 0) continue;

                List<(long Arrived, Pose Pose)> looks = (run.Heard.GetValueOrDefault(part.Id)?.Said ?? new()).Where(s => s.Pose != null).Select(s => (s.Ticks + back, s.Pose!.Value)).OrderBy(s => s.Item1).ToList();
                Pose? Seen(string line, long t)
                {
                    if (line == Late) return run.RealAt(part, t - back);
                    if (line != Look) return run.CopyAt(part, line == Corrected ? Before(set, zero, t, back) : t);
                    int i = looks.FindLastIndex(l => l.Arrived <= t);
                    return i >= 0 ? looks[i].Pose : new Pose(part.Home, System.Numerics.Quaternion.Identity);
                }

                foreach (string line in run.Live == "on" ? new[] { Look, Late, Corrected } : new[] { Copy })
                {
                    if (line == Late && delayTicks == null) continue; // a recorded run has no other look than its live scan's
                    var mm = new double[count];
                    for (int k = 0; k < count; k++)
                    {
                        long t = zero + (long)(k * StepSeconds * 1e9);
                        Pose? seen = Seen(line, t), is_ = run.RealAt(part, t - table);
                        mm[k] = seen is Pose a && is_ is Pose b ? (a.Position - b.Position).Length() * 1000.0 : seen == null && is_ == null ? 0 : double.PositiveInfinity;
                    }

                    curves.Add(new Curve { Run = run, Event = e, Thing = part.Name, Line = line, DelayMs = delayTicks is long given ? given / 1e6 : double.NaN, Retimed = delayTicks is > 0, Mm = mm });
                }
            }

            return curves;
        }

        /// <summary>
        /// The recorded moment that shows the copy at t when each correction comes later by that much: just before the first that has not come yet,
        /// else t itself. One from before the thing moved is taken as done.
        /// </summary>
        internal static long Before(List<BesideCorrection> set, long zero, long t, long later)
        {
            foreach (BesideCorrection c in set)
            {
                if (c.Ticks > zero && c.Ticks <= t && c.Answered + later > t) return c.Ticks - 1;
            }

            return t;
        }

        private static long Starts(Func<long, Pose?> at, IEnumerable<long> moments)
        {
            Pose? began = null;
            bool first = true;
            foreach (long t in moments)
            {
                Pose? now = at(t);
                if (first) (began, first) = (now, false);
                else if (BesideScore.Away(now, began, BesideScore.RestMm, BesideScore.RestDeg)) return t;
            }

            return long.MaxValue;
        }

        private static IEnumerable<IGrouping<(string Kind, string Line, double Delay), Curve>> Groups(IEnumerable<Curve> curves) =>
            curves.GroupBy(c => (c.Event.Kind, c.Line, c.DelayMs)).OrderByDescending(g => g.Key.Kind, StringComparer.Ordinal).ThenBy(g => Array.IndexOf(new[] { Look, Late, Copy, Corrected }, g.Key.Line)).ThenBy(g => g.Key.DelayMs);

        private static string F(double v) => double.IsNaN(v) ? "" : double.IsInfinity(v) ? "one-world" : v.ToString("F2", CultureInfo.InvariantCulture);

        public static string EventLines(IEnumerable<Curve> curves)
        {
            var b = new StringBuilder("table,run,network,slow,kind,number,thing,line,delay_ms,retimed,watched_s,mean_mm,most_mm,over_10mm_s,missing_s\n");
            foreach (Curve c in curves)
            {
                b.AppendJoin(',', c.Run.Table, c.Run.Name, c.Run.Network, c.Run.Slow ? "1" : "0", c.Event.ByHand ? "by_hand" : "push", c.Event.Number.ToString(CultureInfo.InvariantCulture), c.Thing, c.Line, double.IsNaN(c.DelayMs) ? "as-recorded" : F(c.DelayMs), c.Retimed ? "1" : "0",
                    F(c.Mm.Length * StepSeconds), F(c.MeanMm), F(c.MostMm), F(c.FarSeconds), F(c.MissingSeconds)).Append('\n');
            }

            return b.ToString();
        }

        /// <summary>Median and worst over the events still watched at each moment: what the picture draws.</summary>
        public static string CurveLines(IEnumerable<Curve> curves)
        {
            var b = new StringBuilder("kind,line,delay_ms,t_s,events,median_mm,worst_mm\n");
            foreach (var g in Groups(curves))
            {
                for (int k = 0; k < (int)Math.Round(Seconds / StepSeconds); k++)
                {
                    List<double> now = g.Where(c => k < c.Mm.Length).Select(c => c.Mm[k]).ToList();
                    if (now.Count == 0) break;
                    b.AppendJoin(',', g.First().Event.ByHand ? "by_hand" : "push", g.Key.Line, double.IsNaN(g.Key.Delay) ? "as-recorded" : F(g.Key.Delay), F(k * StepSeconds), now.Count.ToString(CultureInfo.InvariantCulture), F(BesideScore.Percentile(now, 50)), F(now.Max())).Append('\n');
                }
            }

            return b.ToString();
        }

        private static void Table(StringBuilder b, IEnumerable<Curve> curves)
        {
            b.Append("| what | what the operator sees | delay one way | events (runs) | mean error, median / worst mm | largest error, median / worst mm | seconds above 10 mm, median / worst | seconds in one place only, sum |\n|---|---|---|---|---|---|---|---|\n");
            foreach (var g in Groups(curves))
            {
                string Two(Func<Curve, double> of) => g.Select(of).Where(double.IsFinite).ToList() is { Count: > 0 } v ? string.Create(CultureInfo.InvariantCulture, $"{BesideScore.Percentile(v, 50):F1} / {v.Max():F1}") : "-";
                b.Append(CultureInfo.InvariantCulture, $"| {g.Key.Kind} | {g.Key.Line} | {(double.IsNaN(g.Key.Delay) ? "150 ms, as recorded" : $"{g.Key.Delay:F0} ms{(g.First().Retimed ? ", re-timed" : "")}")} | {g.Count()} ({g.Select(c => c.Run).Distinct().Count()}) | {Two(c => c.MeanMm)} | {Two(c => c.MostMm)} | {Two(c => c.FarSeconds)} | {g.Sum(c => c.MissingSeconds):F0} |\n");
            }

            b.Append('\n');
        }

        // The groups hold other pushes: the fair comparison is of the same thing in the same event of the same plan. Repeats of one run count as one, by their mean.
        private static void Pairs(StringBuilder b, List<Curve> check, List<Curve> recorded)
        {
            static ILookup<(string, string, string, int, string), Curve> By(IEnumerable<Curve> of) => of.Where(c => double.IsFinite(c.MeanMm)).ToLookup(c => (c.Event.Kind, c.Line, c.Run.Table + c.Run.Seed, c.Event.Number, c.Thing));
            b.Append("The same event of the same plan, thing by thing: the mean error re-timed less the one recorded. Beside it, how far repeats of one run under one network are apart by themselves.\n\n| what | what the operator sees | pairs | difference, median | its size, median / worst mm | between repeats, median / worst mm |\n|---|---|---|---|---|---|\n");
            var (one, two) = (By(check), By(recorded));
            foreach (var g in one.Where(k => two.Contains(k.Key)).GroupBy(k => (Kind: k.Key.Item1, Line: k.Key.Item2)).OrderByDescending(g => g.Key.Kind, StringComparer.Ordinal).ThenByDescending(g => g.Key.Line, StringComparer.Ordinal))
            {
                List<double> off = g.Select(k => k.Average(c => c.MeanMm) - two[k.Key].Average(c => c.MeanMm)).ToList();
                List<double> own = one.Concat(two).Where(k => k.Key.Item1 == g.Key.Kind && k.Key.Item2 == g.Key.Line && k.Count() > 1).Select(k => k.Max(c => c.MeanMm) - k.Min(c => c.MeanMm)).ToList();
                b.Append(CultureInfo.InvariantCulture, $"| {g.Key.Kind} | {g.Key.Line} | {off.Count} | {BesideScore.Percentile(off, 50):F1} | {BesideScore.Percentile(off.Select(Math.Abs), 50):F1} / {off.Max(Math.Abs):F1} | {(own.Count == 0 ? "-" : $"{BesideScore.Percentile(own, 50):F1} / {own.Max():F1}")} ({own.Count}) |\n");
            }

            b.Append('\n');
        }

        public static string Text(List<Curve> retimed, List<Curve> check, List<Curve> recorded)
        {
            var b = new StringBuilder("# What the operator sees of a moved thing, and where it is\n\n"
                + "The distance between where the operator sees a thing and where it stands at that moment on the second table, for 20 s from its first movement or until something moves it again. Definitions: docs/metrics.md section 14.\n"
                + "The delays above 0 are re-timed from the runs under `lan`, not run. The delay is one way and the same each way, as in the repository's network profiles: a command reaches the table that much later, and what is measured there reaches the operator again that much later. A hand at the table waits for no command.\n\n"
                + "- `delayed-look`: the place in the newest live scan report that has arrived, held while none has a place. No simulation.\n"
                + "- `perfect-late-look`: the true place, only late. No way of measuring can do better without a prediction.\n"
                + "- `copy-uncorrected`: the simulated copy with the live scan off, from its own runs.\n"
                + "- `copy-corrected`: the simulated copy with the live scan's corrections, each later by the delay.\n\n"
                + "Mean and largest error are over the time in which the thing stood in both; the seconds in one place only count as above 10 mm.\n\n## All runs under lan\n\n");
            Table(b, retimed);
            b.Append("## Only the runs under lan that kept pace\n\n");
            Table(b, retimed.Where(c => !c.Run.Slow));
            b.Append("## Check: re-timed to 150 ms against the runs that really had 150 ms, 20 ms jitter and 0.5 % loss\n\nThe same things and pushes, in other runs.\n\n");
            Table(b, check.Where(c => c.Line != Late).Concat(recorded));
            Pairs(b, check, recorded);
            return b.ToString();
        }
    }
}
