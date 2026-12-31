using System.Globalization;
using System.Text;
using Teleop.Core.Transport;
using Teleop.Core.Types;
using Teleop.Eval.SceneCorrect;
using Teleop.RobotHost.Live;

namespace Teleop.Eval.Beside
{
    /// <summary>
    /// How far what the operator sees of a moved thing is from where it really is, over time, for a one-way delay: at that same moment
    /// (<see cref="Now"/>), and when a command given at that moment reaches the table (<see cref="OnArrival"/>; docs/metrics.md section 14). Every delay but the recorded one is <b>re-timed</b>: the runs under `lan` with their times shifted, not run.
    /// </summary>
    internal static class BesideSeen
    {
        public const double Seconds = 20.0, StepSeconds = 0.05, FarMm = 10.0, FirstSeconds = 3.0, SameMm = 3.0;

        /// <summary>What the operator looks at. Look: the newest report's place; Late: a perfect look that is only late; Copy: the copy, uncorrected; Corrected: the copy that the live scan corrects.</summary>
        public const string Look = "delayed-look", Late = "perfect-late-look", Copy = "copy-uncorrected", Corrected = "copy-corrected";

        /// <summary>
        /// Which moment of the table the same view is compared with. Now: is what he sees true at this moment? OnArrival: is it what his next
        /// command will meet, one delay later?
        /// </summary>
        public const string Now = "now", OnArrival = "on-arrival";

        /// <summary>One thing in one event: the error (mm, infinite when it is seen in no place or stands nowhere) every <see cref="StepSeconds"/> from its first movement.</summary>
        internal sealed class Curve
        {
            public required BesideRun Run { get; init; }
            public required BesideEvent Event { get; init; }
            public required string Thing { get; init; }
            public required string Line { get; init; }
            public required string Against { get; init; }
            public required double DelayMs { get; init; }
            public required bool Retimed { get; init; }
            public required double[] Mm { get; init; }
            private IEnumerable<double> Seen => Mm.Where(double.IsFinite);
            public double MeanMm => Seen.Any() ? Seen.Average() : double.NaN;
            public double MostMm => Seen.Any() ? Seen.Max() : double.NaN;
            public double FarSeconds => Mm.Count(m => m > FarMm) * StepSeconds;
            public double MissingSeconds => Mm.Count(double.IsInfinity) * StepSeconds;
            private IEnumerable<double> First => Mm.Take((int)Math.Round(FirstSeconds / StepSeconds));
            public double FirstMeanMm => First.Where(double.IsFinite).DefaultIfEmpty(double.NaN).Average();
            public double FirstMissingSeconds => First.Count(double.IsInfinity) * StepSeconds;
        }

        /// <summary>The curves of one run. delayTicks null: as recorded, nothing shifted.</summary>
        public static List<Curve> Of(BesideRun run, long? delayTicks, string against = Now)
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
                // At his moment t the table is judged as recorded at t - shift: at t itself, or when a command given at t is there. What he sees is the same in both.
                long shift = table - (against == OnArrival ? delayTicks ?? DelayOf(run.Network) : 0);
                long Began(long later) => Math.Min(copy, real == long.MaxValue ? real : real + later);
                long zero = Began(shift), firstZero = Began(table);
                if (zero == long.MaxValue) continue;
                long until = Math.Min(run.EndTicks, rows.Where(r => r.Thing == row.Thing && r.Event.From > e.From).Select(r => r.Event.From).DefaultIfEmpty(long.MaxValue).Min());
                int count = (int)Math.Min(Math.Round(Seconds / StepSeconds), Math.Floor((until - Math.Max(0, -shift) - zero) / 1e9 / StepSeconds));
                if (count <= 0) continue;

                List<(long Arrived, Pose Pose)> looks = (run.Heard.GetValueOrDefault(part.Id)?.Said ?? new()).Where(s => s.Pose != null).Select(s => (s.Ticks + back, s.Pose!.Value)).OrderBy(s => s.Item1).ToList();
                Pose? Seen(string line, long t)
                {
                    if (line == Late) return run.RealAt(part, t - back);
                    if (line != Look) return run.CopyAt(part, line == Corrected ? Before(set, firstZero, t, back) : t);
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
                        Pose? seen = Seen(line, t), is_ = run.RealAt(part, t - shift);
                        mm[k] = seen is Pose a && is_ is Pose b ? (a.Position - b.Position).Length() * 1000.0 : seen == null && is_ == null ? 0 : double.PositiveInfinity;
                    }

                    curves.Add(new Curve { Run = run, Event = e, Thing = part.Name, Line = line, Against = against, DelayMs = delayTicks is long given ? given / 1e6 : double.NaN, Retimed = delayTicks is > 0, Mm = mm });
                }
            }

            return curves;
        }

        /// <summary>One way, ns: what a run under that profile really had, without its jitter.</summary>
        private static long DelayOf(string network) => NetworkProfileCatalog.TryResolveParametric(network, BesideRun.Second, out NetworkProfile profile, out string? error)
            ? profile.BaseDelayTicks : throw new InvalidDataException(error);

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

        private static IEnumerable<IGrouping<(string Against, string Kind, string Line, double Delay), Curve>> Groups(IEnumerable<Curve> curves) =>
            curves.GroupBy(c => (c.Against, c.Event.Kind, c.Line, c.DelayMs)).OrderBy(g => g.Key.Against, StringComparer.Ordinal).ThenByDescending(g => g.Key.Kind, StringComparer.Ordinal).ThenBy(g => Array.IndexOf(new[] { Look, Late, Copy, Corrected }, g.Key.Line)).ThenBy(g => g.Key.DelayMs);

        private static string F(double v) => double.IsNaN(v) ? "" : double.IsInfinity(v) ? "one-world" : v.ToString("F2", CultureInfo.InvariantCulture);

        public static string EventLines(IEnumerable<Curve> curves)
        {
            var b = new StringBuilder("table,run,network,slow,kind,number,thing,line,delay_ms,retimed,watched_s,mean_mm,most_mm,over_10mm_s,missing_s,against,first_mean_mm,first_missing_s\n");
            foreach (Curve c in curves)
            {
                b.AppendJoin(',', c.Run.Table, c.Run.Name, c.Run.Network, c.Run.Slow ? "1" : "0", c.Event.ByHand ? "by_hand" : "push", c.Event.Number.ToString(CultureInfo.InvariantCulture), c.Thing, c.Line, double.IsNaN(c.DelayMs) ? "as-recorded" : F(c.DelayMs), c.Retimed ? "1" : "0",
                    F(c.Mm.Length * StepSeconds), F(c.MeanMm), F(c.MostMm), F(c.FarSeconds), F(c.MissingSeconds), c.Against, F(c.FirstMeanMm), F(c.FirstMissingSeconds)).Append('\n');
            }

            return b.ToString();
        }

        /// <summary>Median and worst over the events still watched at each moment: what the picture draws.</summary>
        public static string CurveLines(IEnumerable<Curve> curves)
        {
            var b = new StringBuilder("kind,line,delay_ms,t_s,events,median_mm,worst_mm,against\n");
            foreach (var g in Groups(curves))
            {
                for (int k = 0; k < (int)Math.Round(Seconds / StepSeconds); k++)
                {
                    List<double> now = g.Where(c => k < c.Mm.Length).Select(c => c.Mm[k]).ToList();
                    if (now.Count == 0) break;
                    b.AppendJoin(',', g.First().Event.ByHand ? "by_hand" : "push", g.Key.Line, double.IsNaN(g.Key.Delay) ? "as-recorded" : F(g.Key.Delay), F(k * StepSeconds), now.Count.ToString(CultureInfo.InvariantCulture), F(BesideScore.Percentile(now, 50)), F(now.Max()), g.Key.Against).Append('\n');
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

        /// <summary>The same event of the same plan with the live scan on and off, from two runs. Repeats of a run are one case: their median by nearest rank.</summary>
        internal sealed record Pair(string Against, string Kind, double DelayMs, string Table, int Seed, int Number, string Thing, int RunsWith, int RunsWithout, double WithMm, double WithoutMm, double WithFirstMm, double WithoutFirstMm);

        // A thing that never stood in both worlds has no distance: farther than any.
        private static double Median(IEnumerable<double> of) => BesideScore.Percentile(of.Select(v => double.IsNaN(v) ? double.PositiveInfinity : v).ToList(), 50);

        public static List<Pair> PairsOf(IEnumerable<Curve> curves) => curves.Where(c => c.Line is Copy or Corrected)
            .GroupBy(c => (c.Against, c.Event.Kind, c.DelayMs, c.Run.Table, c.Run.Seed, c.Event.Number, c.Thing))
            .Select(g => (g.Key, With: g.Where(c => c.Line == Corrected).ToList(), Without: g.Where(c => c.Line == Copy).ToList())).Where(p => p.With.Count > 0 && p.Without.Count > 0)
            .Select(p => new Pair(p.Key.Against, p.Key.Kind, p.Key.DelayMs, p.Key.Table, p.Key.Seed, p.Key.Number, p.Key.Thing, p.With.Count, p.Without.Count,
                Median(p.With.Select(c => c.MeanMm)), Median(p.Without.Select(c => c.MeanMm)), Median(p.With.Select(c => c.FirstMeanMm)), Median(p.Without.Select(c => c.FirstMeanMm))))
            .OrderBy(p => p.Against, StringComparer.Ordinal).ThenByDescending(p => p.Kind, StringComparer.Ordinal).ThenBy(p => p.DelayMs).ThenBy(p => p.Table, StringComparer.Ordinal).ThenBy(p => p.Seed).ThenBy(p => p.Number).ThenBy(p => p.Thing, StringComparer.Ordinal).ToList();

        public static string PairLines(IEnumerable<Pair> pairs)
        {
            var b = new StringBuilder("table,seed,kind,number,thing,delay_ms,against,runs_with,runs_without,with_mean_mm,without_mean_mm,with_first_mean_mm,without_first_mean_mm\n");
            foreach (Pair p in pairs)
            {
                b.AppendJoin(',', p.Table, p.Seed.ToString(CultureInfo.InvariantCulture), p.Kind == "push" ? "push" : "by_hand", p.Number.ToString(CultureInfo.InvariantCulture), p.Thing, F(p.DelayMs), p.Against,
                    p.RunsWith.ToString(CultureInfo.InvariantCulture), p.RunsWithout.ToString(CultureInfo.InvariantCulture), F(p.WithMm), F(p.WithoutMm), F(p.WithFirstMm), F(p.WithoutFirstMm)).Append('\n');
            }

            return b.ToString();
        }

        private static readonly (string Name, Func<Curve, double> Of, Func<Pair, (double With, double Without)> Pair)[] Spans =
        {
            ("first 3 s", c => c.FirstMeanMm, p => (p.WithFirstMm, p.WithoutFirstMm)),
            ("20 s", c => c.MeanMm, p => (p.WithMm, p.WithoutMm)),
        };

        private static readonly string[] Views = { Look, Copy, Corrected, Late };

        private static string One(double mm) => double.IsInfinity(mm) ? "one place only" : Math.Round(mm, 2).ToString("F1", CultureInfo.InvariantCulture); // as from the .csv, whose numbers have two places

        private static (double Delay, double Mm)[] Row(IEnumerable<Curve> curves, string against, string kind, string line, Func<Curve, double> of) =>
            curves.Where(c => c.Against == against && c.Event.Kind == kind && c.Line == line).GroupBy(c => c.DelayMs).OrderBy(g => g.Key).Select(g => (g.Key, Median(g.Select(of)))).ToArray();

        private static string[] Kinds(IEnumerable<Curve> curves) => curves.Select(c => c.Event.Kind).Distinct().OrderByDescending(k => k, StringComparer.Ordinal).ToArray();

        // Every sentence is made from the numbers, so that none can be left standing when they change.
        private static void Outcome(StringBuilder b, List<Curve> curves, List<Pair> pairs)
        {
            static string Range(IEnumerable<double> of) => of.Select(One).Distinct().Count() == 1 ? One(of.First()) : $"{One(of.Min())} to {One(of.Max())}";
            foreach (string kind in Kinds(curves))
            {
                foreach ((string name, Func<Curve, double> of, var pairOf) in Spans)
                {
                    b.Append($"- **{kind}, {name}.**");
                    foreach (string against in new[] { OnArrival, Now })
                    {
                        var rows = Views.ToDictionary(v => v, v => Row(curves, against, kind, v, of));
                        if (rows.Values.Any(r => r.Length == 0)) continue;
                        string Than(string other)
                        {
                            var both = rows[Corrected].Join(rows[other], a => a.Delay, o => o.Delay, (a, o) => (a.Delay, Copy: a.Mm, Other: o.Mm)).ToList();
                            string At(Func<(double Delay, double Copy, double Other), bool> holds) => both.All(holds) ? "at every delay" : both.Any(holds) ? $"at {string.Join(", ", both.Where(holds).Select(x => x.Delay.ToString("F0", CultureInfo.InvariantCulture)))} ms" : "";
                            string near = At(x => x.Copy < x.Other - SameMm), far = At(x => x.Copy > x.Other + SameMm);
                            string said = string.Join(" and ", new[] { near.Length > 0 ? $"nearer {near}" : "", far.Length > 0 ? $"farther {far}" : "" }.Where(t => t.Length > 0));
                            return said.Length > 0 ? $"{said} than `{other}`" : $"level with `{other}`";
                        }

                        string EachThan(string other)
                        {
                            var all = Same(curves, against, kind, other, of);
                            string Span(Func<(double With, double Without), bool> which) => all.Min(c => c.Count(which)) is var low && all.Max(c => c.Count(which)) is var high && low == high ? $"{low}" : $"{low} to {high}";
                            return $"nearer than `{other}` in {Span(Better)} of {all.Max(c => c.Count)} and farther in {Span(Worse)}";
                        }

                        List<List<(double With, double Without)>> cases = pairs.Where(p => p.Against == against && p.Kind == kind).GroupBy(p => p.DelayMs).Select(g => g.Select(pairOf).ToList()).ToList();
                        string Count(Func<(double With, double Without), bool> which) => cases.Min(c => c.Count(which)) is var low && cases.Max(c => c.Count(which)) is var high && low == high ? $"{low}" : $"{low} to {high}";
                        b.Append(CultureInfo.InvariantCulture, $" {(against == Now ? "Now" : "On arrival")}: {string.Join(", ", Views.Select(v => $"`{v}` {Range(rows[v].Select(r => r.Mm))} mm"))}. The corrected copy is {Than(Look)}, and {Than(Late)}. Event by event it is {EachThan(Look)}, and {EachThan(Late)}.");
                        if (cases.Count > 0) b.Append(CultureInfo.InvariantCulture, $" The correction made {Count(Better)} of {cases.Max(c => c.Count)} cases better and {Count(Worse)} worse.");
                    }

                    b.Append('\n');
                }
            }

            b.Append('\n');
        }

        /// <summary>The corrected copy and another view of the same thing in the same event of the same run, by delay. A median can jump between two groups of events; this can't.</summary>
        internal static List<List<(double Copy, double Other)>> Same(IEnumerable<Curve> curves, string against, string kind, string other, Func<Curve, double> of)
        {
            static double Far(double mm) => double.IsNaN(mm) ? double.PositiveInfinity : mm;
            return curves.Where(c => c.Against == against && c.Event.Kind == kind && (c.Line == Corrected || c.Line == other)).GroupBy(c => c.DelayMs).OrderBy(g => g.Key)
                .Select(g => g.GroupBy(c => (c.Run, c.Event, c.Thing)).Where(e => e.Count() == 2).Select(e => (Far(of(e.Single(c => c.Line == Corrected))), Far(of(e.Single(c => c.Line == other))))).ToList()).Where(l => l.Count > 0).ToList();
        }

        private static bool Better((double With, double Without) p) => p.With < p.Without - SameMm;

        private static bool Worse((double With, double Without) p) => p.With > p.Without + SameMm;

        private static string Said(string against) => against == Now ? "now" : "on arrival";

        private static void Short(StringBuilder b, List<Curve> curves)
        {
            foreach ((string name, Func<Curve, double> of, _) in Spans)
            {
                foreach (string kind in Kinds(curves))
                {
                    List<double> delays = curves.Select(c => c.DelayMs).Distinct().Order().ToList();
                    string head = string.Join(" / ", delays.Select(d => d.ToString("F0", CultureInfo.InvariantCulture)));
                    b.Append($"**{kind}, {name}:** median of the mean error, mm, at {head} ms one way\n\n| what the operator sees | now | on arrival |\n|---|---|---|\n");
                    foreach (string line in Views) b.Append($"| `{line}` | {string.Join(" | ", new[] { Now, OnArrival }.Select(a => string.Join(" / ", Row(curves, a, kind, line, of).Select(v => One(v.Mm)))))} |\n");
                    b.Append('\n');
                }
            }
        }

        private static void PairTable(StringBuilder b, List<Pair> pairs)
        {
            b.Append(CultureInfo.InvariantCulture, $"The same case (table, seed, event and thing) with the live scan on and off, from two runs under `lan`; repeats of a run are one case, by their median. Better and worse: by more than {SameMm:F0} mm.\n\n| what | over | against | delay one way | cases | with correction, median mm | without, median mm | better / worse / same |\n|---|---|---|---|---|---|---|---|\n");
            foreach (string kind in pairs.Select(p => p.Kind).Distinct())
            {
                foreach ((string name, _, var of) in Spans)
                {
                    foreach (var g in pairs.Where(p => p.Kind == kind).GroupBy(p => (p.Against, p.DelayMs)))
                    {
                        List<(double With, double Without)> v = g.Select(of).ToList();
                        int better = v.Count(Better), worse = v.Count(Worse);
                        b.Append(CultureInfo.InvariantCulture, $"| {kind} | {name} | {Said(g.Key.Against)} | {g.Key.DelayMs:F0} ms | {v.Count} | {One(Median(v.Select(p => p.With)))} | {One(Median(v.Select(p => p.Without)))} | {better} / {worse} / {v.Count - better - worse} |\n");
                    }
                }
            }

            b.Append('\n');
        }

        public static string Text(List<Curve> retimed, List<Pair> pairs, List<Curve> check, List<Curve> recorded)
        {
            var b = new StringBuilder("# What the operator sees of a moved thing, and where it is\n\n"
                + "The distance between where the operator sees a thing and where it stands on the second table, for 20 s from its first movement or until something moves it again. The same views are compared with the table at two moments:\n\n"
                + "- **now** answers: is what he sees true at this moment? For somebody who watches.\n"
                + "- **on arrival** answers: is what he sees what his next command will meet? A command given now reaches the table one delay later, so the view is compared with the table at that later moment. For somebody who steers. A move by hand is judged that way too, though nobody can know of it before it happens.\n\n"
                + "Without delay the two are the same. Definitions: docs/metrics.md section 14.\n"
                + "The delays above 0 are re-timed from the runs under `lan`, not run. The delay is one way and the same each way, as in the repository's network profiles: a command reaches the table that much later, and what is measured there reaches the operator again that much later. A hand at the table waits for no command.\n\n"
                + "- `delayed-look`: the place in the newest live scan report that has arrived, held while none has a place. No simulation.\n"
                + "- `perfect-late-look`: the true place, only late. No way of measuring can do better without a prediction.\n"
                + "- `copy-uncorrected`: the simulated copy with the live scan off, from its own runs.\n"
                + "- `copy-corrected`: the simulated copy with the live scan's corrections, each later by the delay.\n\n"
                + "Mean and largest error are over the time in which the thing stood in both; the seconds in one place only count as above 10 mm.\n\n## Outcome\n\nCalculated from the tables below: medians over the cases, from the lowest to the highest of the delays. Nearer, farther, better and worse mean by more than 3 mm. `copy-uncorrected` comes from other runs than the rest, so whether the correction helps is told by the same cases only. Where the events fall into two groups a median can jump from one to the other: the counts event by event, of views from the same run, are the safer comparison.\n\n");
            Outcome(b, retimed, pairs);
            b.Append("## The short table\n\nAll runs under `lan`. Medians by nearest rank; a thing that never stood in both worlds counts as farther than any.\n\n");
            Short(b, retimed);
            b.Append("## With and without the live scan's corrections\n\n");
            PairTable(b, pairs);
            foreach (string against in new[] { Now, OnArrival })
            {
                List<Curve> Its(IEnumerable<Curve> of) => of.Where(c => c.Against == against).ToList();
                b.Append($"## All runs under lan, {Said(against)}\n\n");
                Table(b, Its(retimed));
                b.Append($"## Only the runs under lan that kept pace, {Said(against)}\n\n");
                Table(b, Its(retimed).Where(c => !c.Run.Slow));
                b.Append($"## Check, {Said(against)}: re-timed to 150 ms against the runs that really had 150 ms, 20 ms jitter and 0.5 % loss\n\nThe same things and pushes, in other runs.\n\n");
                Table(b, Its(check).Where(c => c.Line != Late).Concat(Its(recorded)));
                Pairs(b, Its(check), Its(recorded));
            }

            return b.ToString();
        }
    }
}
