using Teleop.Core.Contracts;
using Teleop.Core.Correction;
using Teleop.Core.Types;
using Teleop.Eval.SceneCorrect;
using Teleop.RobotHost.Live;

namespace Teleop.Eval.Beside
{
    /// <summary>One push, or one move by hand at the second table, and one thing that it moved, or was meant for, or that was corrected in its time. Figures: docs/metrics.md section 14.</summary>
    internal sealed class BesideRow
    {
        public required BesideRun Run { get; init; }
        public required BesideEvent Event { get; init; }
        public required string Thing { get; init; }
        public bool Target, MovedReal, MovedCopy, CorrectedBeforeRest;
        public (double Mm, double Deg) Before, Rest, After;
        public double? MovingMedianMm, MovingP95Mm, MovingMedianDeg, MovingP95Deg;
        public double TravelRealMm;

        /// <summary>Seconds from the event's beginning to the moment both are at rest.</summary>
        public double RestSeconds, RestRealSeconds;

        /// <summary>Null: never.</summary>
        public double? RightSeconds;

        /// <summary>Seconds after the real thing's rest. Null: it did not come.</summary>
        public double? PictureSeconds, MovedSeconds, DecidedSeconds, AppliedSeconds;
        public double WatchedSeconds;

        /// <summary>Of <see cref="WatchedSeconds"/>: how long it was not right, and how long of that it stood in one world only.</summary>
        public double WrongSeconds, MissingSeconds;
        public int Corrections;
        public string Said = "", Decided = "";

        /// <summary>The least the at-rest corrector acts on for this thing: three standard deviations of the errors its reports state, 3 mm and 2 degrees at least. NaN without a report that places it.</summary>
        public double SureMm = double.NaN, SureDeg = double.NaN;

        /// <summary>At the time of <see cref="After"/> it was right only through a symmetry the live scan's reports gave it.</summary>
        public bool RightOnlyBySymmetry;

        /// <summary>Why a gap of more than 3 mm or 3 degrees stayed; empty when there was none.</summary>
        public string LeftAlone = "";

        /// <summary>Whether it counts as a moved thing.</summary>
        public bool Moved => MovedReal || MovedCopy;
    }

    internal sealed class BesideCorrectionRow
    {
        public required BesideRun Run { get; init; }
        public required BesideCorrection Correction { get; init; }

        /// <summary>The last push or move by hand before it; null before the first.</summary>
        public BesideEvent? Event;

        /// <summary>The part is on the second table. Of one that is not, or of a new thing, no gap can be told.</summary>
        public bool Known;
        public (double Mm, double Deg)? Before, After;
        public bool Worse, NobodyMoved, Touched, TouchedAfter;
        public double ArmBeforeDeg = double.NaN, ArmAfterDeg = double.NaN;
        public double ArmChangeDeg => ArmAfterDeg - ArmBeforeDeg;
    }

    /// <summary>How far one run's two worlds are apart (docs/metrics.md section 14).</summary>
    internal static class BesideScore
    {
        /// <summary>A thing is at rest from when it stays within this of where it ends.</summary>
        public const double RestMm = 1.0, RestDeg = 1.0;
        /// <summary>A thing was moved, and a correction made things worse, beyond this.</summary>
        public const double MovedMm = 3.0, MovedDeg = 3.0;
        public const long AfterTicks = 15 * BesideRun.Second;
        /// <summary>A thing that was set down may drop; so long after the answer it is looked at.</summary>
        public const long SettleTicks = BesideRun.Second / 5;
        public const long ArmTicks = BesideRun.Second / 2;

        private static double S(long ticks) => ticks / (double)BesideRun.Second;

        internal static bool Away(Pose? a, Pose? b, double mm, double deg)
        {
            if (a is not Pose p || b is not Pose q) return (a == null) != (b == null);
            return (p.Position - q.Position).Length() * 1000.0 > mm || TurnDeg(p, q) > deg;
        }

        private static double TurnDeg(in Pose a, in Pose b)
        {
            System.Numerics.Quaternion q = System.Numerics.Quaternion.Conjugate(a.Rotation) * b.Rotation;
            double sine = Math.Sqrt((double)q.X * q.X + (double)q.Y * q.Y + (double)q.Z * q.Z);
            return 2.0 * Math.Atan2(sine, Math.Abs(q.W)) * 180.0 / Math.PI;
        }

        /// <summary>When the thing came to where it stands at the end of [from, to]; from when it stood there all along.</summary>
        private static long RestTicks(Func<long, Pose?> at, IEnumerable<long> moments, long from, long to)
        {
            Pose? end = at(to);
            long rest = from;
            bool away = false;
            foreach (long t in moments)
            {
                if (t < from || t > to) continue;
                if (Away(at(t), end, RestMm, RestDeg)) away = true;
                else if (away) (rest, away) = (t, false);
            }

            return away ? to : rest;
        }

        /// <summary>Whether something other than a correction moved the copy's thing in [from, to].</summary>
        private static bool MovedInCopy(BesideRun run, LiveScanPart part, List<long> moments, long from, long to)
        {
            Pose? began = run.CopyAt(part, from);
            List<BesideCorrection> set = run.Corrections.Where(c => c.Id == part.Id && c.Changes && c.Applied).OrderBy(c => c.Ticks).ToList();
            foreach (long t in moments)
            {
                if (t < from || t > to) continue;
                BesideCorrection? last = set.LastOrDefault(c => c.Ticks <= t);
                if (last != null && last.Answered + SettleTicks > from)
                {
                    if (t < last.Answered + SettleTicks)
                    {
                        began = null;
                        continue;
                    }

                    began ??= run.CopyAt(part, t);
                }

                if (began != null && Away(run.CopyAt(part, t), began, MovedMm, MovedDeg)) return true;
            }

            return false;
        }

        public static List<BesideRow> Rows(BesideRun run)
        {
            var rows = new List<BesideRow>();
            foreach (BesideEvent happened in run.Events())
            {
                (byte target, long from, long to) = (happened.Target, happened.From, happened.Until);
                if (to <= from) throw new InvalidDataException($"{run.Name}: nothing is recorded after '{happened.Kind}' {happened.Number}");
                List<long> moments = run.Moments(from, to).ToList();
                foreach (LiveScanPart part in run.Parts)
                {
                    if (!run.Has(part.Name)) continue;
                    List<BesideCorrection> set = run.Corrections.Where(c => c.Id == part.Id && c.Changes && c.Ticks > from && c.Ticks <= to).OrderBy(c => c.Ticks).ToList();
                    List<BesideCorrection> applied = set.Where(c => c.Applied).ToList();
                    Pose? began = run.RealAt(part, from);
                    var row = new BesideRow
                    {
                        Run = run, Event = happened, Thing = part.Name, Target = part.Id == target,
                        MovedReal = moments.Exists(t => Away(run.RealAt(part, t), began, MovedMm, MovedDeg)),
                        MovedCopy = MovedInCopy(run, part, moments, from, to),
                        Corrections = applied.Count,
                    };
                    if (!row.Target && !row.Moved && set.Count == 0) continue;

                    long realRest = RestTicks(t => run.RealAt(part, t), moments, from, to);
                    long untouched = applied.Count > 0 ? applied[0].Ticks - 1 : to; // the copy before any correction
                    long copyRest = RestTicks(t => run.CopyAt(part, t), moments.Where(t => t <= untouched).Append(untouched), from, untouched);
                    if (!row.MovedReal) realRest = Math.Max(realRest, copyRest);
                    long rest = Math.Max(realRest, copyRest);
                    row.CorrectedBeforeRest = rest > untouched;
                    long restAt = Math.Min(rest, untouched);
                    row.Before = run.Gap(part, from);
                    row.Rest = run.Gap(part, restAt);
                    row.After = run.Gap(part, Math.Min(realRest + AfterTicks, to));
                    row.RightOnlyBySymmetry = run.RightOnlyBySymmetry(part, Math.Min(realRest + AfterTicks, to));
                    row.RestSeconds = S(restAt - from);
                    row.RestRealSeconds = S(realRest - from);
                    row.WatchedSeconds = S(to - realRest);
                    if (began is Pose b && run.RealAt(part, to) is Pose e) row.TravelRealMm = (e.Position - b.Position).Length() * 1000.0;
                    if (row.Moved) Moving(run, part, row, from, restAt);

                    long? right = null;
                    (long Ticks, bool Wrong, bool Missing) last = (realRest, false, false);
                    foreach (long t in moments)
                    {
                        if (t < realRest) continue;
                        (double mm, double deg) = run.Gap(part, t);
                        if (last.Wrong) row.WrongSeconds += S(t - last.Ticks);
                        if (last.Missing) row.MissingSeconds += S(t - last.Ticks);
                        last = (t, mm > SceneBench.RightMm || deg > SceneBench.RightDeg, double.IsInfinity(mm));
                        if (mm <= SceneBench.RightMm && deg <= SceneBench.RightDeg) right ??= t;
                        else right = null;
                    }

                    row.RightSeconds = right is long r ? S(r - realRest) : null;
                    Chain(run, part, row, set, realRest, to);
                    if (row.Moved && (row.After.Mm > MovedMm || row.After.Deg > MovedDeg)) row.LeftAlone = Why(run, part, row, set, realRest, to);
                    rows.Add(row);
                }
            }

            return rows;
        }

        /// <summary>The gap at the same command: the copy when it got a command, the second table when that got the same one.</summary>
        private static void Moving(BesideRun run, LiveScanPart part, BesideRow row, long from, long to)
        {
            var mm = new List<double>();
            var deg = new List<double>();
            foreach ((uint number, long copyGot) in run.CopyArm.Got)
            {
                if (copyGot < from || copyGot > to || !run.RealArm.Got.TryGetValue(number, out long realGot)) continue;
                (double m, double d) = run.Gap(part, copyGot, realGot);
                mm.Add(m);
                deg.Add(d);
            }

            if (mm.Count == 0) return;
            (row.MovingMedianMm, row.MovingP95Mm) = (Percentile(mm, 50), Percentile(mm, 95));
            (row.MovingMedianDeg, row.MovingP95Deg) = (Percentile(deg, 50), Percentile(deg, 95));
        }

        /// <summary>From the picture to the correction, as far as the files tell it.</summary>
        private static void Chain(BesideRun run, LiveScanPart part, BesideRow row, List<BesideCorrection> set, long rest, long to)
        {
            foreach ((long arrived, long picture) in run.Reports)
            {
                if (picture < rest || arrived > to) continue;
                row.PictureSeconds = S(arrived - rest);
                break;
            }

            SceneBench.Heard? heard = run.Heard.GetValueOrDefault(part.Id);
            var words = new List<(string Text, int Count)>();
            var off = new List<double>();
            foreach ((long arrived, string text, Pose? pose, long picture, _, _) in heard?.Said ?? new())
            {
                if (picture < rest || arrived > to) continue;
                if (text.StartsWith(nameof(ReportedThingState.Moved), StringComparison.Ordinal)) row.MovedSeconds ??= S(arrived - rest);
                int at = words.FindIndex(w => w.Text == text);
                if (at < 0) words.Add((text, 1));
                else words[at] = (text, words[at].Count + 1);
                if (pose is Pose p && run.RealAt(part, picture) is Pose real)
                {
                    off.Add(SceneBench.Error(p, new TruthThing(part.Name, true, real), heard).Mm!.Value);
                }
            }

            row.Said = words.Count == 0 ? "nothing" : string.Join(", ", words.Select(w => $"{w.Count}x {w.Text}"))
                + (off.Count == 0 ? "" : FormattableString.Invariant($"; its places {Percentile(off, 50):F1} mm off (median)"));
            BesideCorrection? first = set.FirstOrDefault(c => c.Ticks >= rest);
            if (first != null) row.DecidedSeconds = S(first.Ticks - rest);
            BesideCorrection? done = set.FirstOrDefault(c => c.Applied && c.Ticks >= rest);
            if (done != null) row.AppliedSeconds = S(done.Answered - rest);
            row.Decided = set.Count == 0 ? "nothing" : string.Join(", ", set.GroupBy(c => $"{c.Kind}/{c.Reason} {(c.Applied ? "applied" : "refused: " + c.Why)}", StringComparer.Ordinal).Select(g => $"{g.Count()}x {g.Key}"));
        }

        /// <summary>Why the gap stayed, as far as the files tell it. What the corrector compares is the reported place and the copy's, against the errors stated by this report and by the one that set the thing last.</summary>
        private static string Why(BesideRun run, LiveScanPart part, BesideRow row, List<BesideCorrection> set, long rest, long to)
        {
            if (run.Live != "on") return "the live scan corrected nothing in this run";
            SceneBench.Heard? heard = run.Heard.GetValueOrDefault(part.Id);
            var placed = (heard?.Said ?? new()).Where(s => s.Pose != null && s.Picture >= rest && s.Ticks <= to).ToList();
            if (placed.Count == 0) return "no report placed it after it came to rest";
            const double toDeg = 180.0 / Math.PI;
            double mm = Percentile(placed.Select(s => s.Metres * 1000.0), 50), deg = Percentile(placed.Select(s => s.Radians * toDeg), 50), setMm = 0, setDeg = 0;
            BesideCorrection? last = run.Corrections.Where(c => c.Id == part.Id && c.Changes && c.Applied && c.Ticks <= rest).MaxBy(c => c.Ticks);
            if (last != null && heard!.Said.Where(s => s.Pose != null && s.Ticks <= last.Ticks).ToList() is { Count: > 0 } before) (setMm, setDeg) = (before[^1].Metres * 1000.0, before[^1].Radians * toDeg);
            row.SureMm = Math.Max(AtRestSceneCorrector.DeadZoneSigmas * Math.Sqrt(mm * mm + setMm * setMm), AtRestSceneCorrector.DeadZoneMetres * 1000.0);
            row.SureDeg = Math.Max(AtRestSceneCorrector.DeadZoneSigmas * Math.Sqrt(deg * deg + setDeg * setDeg), AtRestSceneCorrector.DeadZoneRadians * toDeg);
            string sure = FormattableString.Invariant($"{row.SureMm:F1} mm, {row.SureDeg:F1} deg");
            if (set.Find(c => c.Applied && c.Ticks >= rest) is { } first)
            {
                (double endMm, double endDeg) = run.Gap(part, to);
                string end = FormattableString.Invariant($"{endMm:F1} mm, {endDeg:F1} deg off at the end of the watching");
                return first.Ticks > rest + AfterTicks ? FormattableString.Invariant($"corrected only {S(first.Ticks - rest):F1} s after its rest; {end}") : $"corrected, and still off; {end}";
            }

            if (set.Exists(c => !c.Applied && c.Ticks >= rest)) return "the simulation refused the correction";
            if (row.After.Mm <= row.SureMm && row.After.Deg <= row.SureDeg) return $"smaller than the live scan can say for sure ({sure})";
            var seen = placed.Select(s => (s.Pose, Copy: run.CopyAt(part, s.Picture))).Where(s => s.Copy != null)
                .Select(s => SceneBench.Error(s.Copy!.Value, new TruthThing(part.Name, true, s.Pose!.Value), heard)).ToList();
            if (seen.Count == 0) return "it stood in one world only";
            (double offMm, double offDeg) = (Percentile(seen.Select(s => s.Mm!.Value), 50), Percentile(seen.Select(s => s.Deg!.Value), 50));
            string off = FormattableString.Invariant($"{offMm:F1} mm, {offDeg:F1} deg");
            return offMm <= row.SureMm && offDeg <= row.SureDeg ? $"the reports put it {off} from the copy, less than they can say for sure ({sure})"
                : $"the reports put it {off} from the copy, more than they can say for sure ({sure}), and it was left";
        }

        public static List<BesideCorrectionRow> Corrections(BesideRun run, IReadOnlySet<byte> armJoints)
        {
            var rows = new List<BesideCorrectionRow>();
            long began = run.Moments(0, long.MaxValue).Skip(1).First();
            List<long> moments = run.Moments(began, run.EndTicks).ToList();
            List<BesideEvent> events = run.Events();
            List<BesideCorrection> changes = run.Corrections.Where(c => c.Changes).ToList();
            foreach (BesideCorrection c in changes)
            {
                var row = new BesideCorrectionRow
                {
                    Run = run, Correction = c, Event = events.LastOrDefault(v => v.From <= c.Ticks),
                    Touched = run.Touched(c.Id, c.Ticks),
                    TouchedAfter = run.TouchBegan(c.Id, c.Ticks, c.Answered + RecordedThings.TouchTicks),
                    ArmBeforeDeg = run.CopyArm.FarthestFromCommandDeg(c.Ticks - ArmTicks, c.Ticks, armJoints),
                    ArmAfterDeg = run.CopyArm.FarthestFromCommandDeg(c.Answered, c.Answered + ArmTicks, armJoints),
                };
                LiveScanPart part = run.Parts.FirstOrDefault(p => p.Id == c.Id);
                if (part.Name != null && run.Has(part.Name))
                {
                    row.Known = true;
                    Pose? stood = run.RealAt(part, began);
                    row.NobodyMoved = !moments.Exists(t => t <= c.Ticks && Away(run.RealAt(part, t), stood, MovedMm, MovedDeg)) && !MovedInCopy(run, part, moments, began, c.Ticks - 1);
                    row.Before = run.Gap(part, c.Ticks - 1);
                    if (c.Applied)
                    {
                        // At rest the places are written down only now and then: not before the first ones after the correction.
                        long after = Math.Max(c.Answered + SettleTicks, run.CopyWrites(c.Answered));
                        foreach (BesideCorrection next in changes) if (next.Id == c.Id && next.Ticks > c.Ticks) after = Math.Min(after, next.Ticks - 1);
                        row.After = run.Gap(part, after);
                        row.Worse = row.After.Value.Mm > row.Before.Value.Mm + MovedMm || row.After.Value.Deg > row.Before.Value.Deg + MovedDeg;
                    }
                }

                rows.Add(row);
            }

            return rows;
        }

        /// <summary>Nearest rank: the smallest value that so many percent of all are not above.</summary>
        public static double Percentile(IEnumerable<double> values, double percent)
        {
            double[] v = values.Order().ToArray();
            return v.Length == 0 ? double.NaN : v[Math.Clamp((int)Math.Ceiling(percent / 100.0 * v.Length) - 1, 0, v.Length - 1)];
        }
    }
}
