using System.Numerics;
using System.Text.Json;
using Teleop.Core.Contracts;
using Teleop.Core.Types;
using Teleop.RobotHost.Live;

namespace Teleop.Eval.SceneCorrect
{
    /// <summary>The true place of one thing of the scan at one report. Absent: taken away (Pose is then not used).</summary>
    public readonly record struct TruthThing(string Name, bool Present, Pose Pose);

    /// <summary>The truth at one report. NewThings: the true new things; a null Place means nothing is known of where.</summary>
    public sealed record TruthLine(long PictureTicks, TruthThing[] Things, (string Name, Vector3? Place)[] NewThings);

    /// <summary>One recorded table: the reports as lines of live.jsonl, in file order, and the truth beside them.</summary>
    public sealed class BenchTable
    {
        public required string Name { get; init; }
        public required LiveScanPart[] Parts { get; init; }
        public required string[] Lines { get; init; }
        public required TruthLine[] Truth { get; init; }

        /// <summary>Parts the truth could not match to a thing: left out of every figure.</summary>
        public required HashSet<string> Unmatched { get; init; }

        /// <summary>Reports before the change (story.json, first_after_n): what --still repeats.</summary>
        public int StillLines { get; init; }

        public static TruthLine ReadTruth(string line, LiveScanPart[] parts, HashSet<string> unmatched)
        {
            var homes = parts.ToDictionary(p => p.Name, p => p.Home, StringComparer.Ordinal);
            using JsonDocument document = JsonDocument.Parse(line);
            JsonElement root = document.RootElement;
            var things = new List<TruthThing>();
            foreach (JsonElement t in root.GetProperty("things").EnumerateArray())
            {
                string name = t.GetProperty("part").GetString()!;
                if (!homes.TryGetValue(name, out Vector3 home)) continue; // a finished new thing: it is under "new"
                if (t.TryGetProperty("what", out JsonElement what) && (what.GetString() ?? "").StartsWith("unmatched", StringComparison.Ordinal))
                {
                    unmatched.Add(name);
                }

                JsonElement m = t.GetProperty("pose");
                bool present = m.ValueKind == JsonValueKind.Array && t.GetProperty("state").GetString() != "gone";
                things.Add(new TruthThing(name, present, present ? Placed(m, home) : new Pose(home, Quaternion.Identity)));
            }

            var added = new List<(string, Vector3?)>();
            foreach (JsonElement n in root.GetProperty("new").EnumerateArray())
            {
                // The middle of the true mesh's bounds, as the middle of a simulated body is that of its own.
                Vector3? place = n.TryGetProperty("centre_m", out JsonElement c)
                    ? new Vector3((float)c[0].GetDouble(), (float)c[1].GetDouble(), (float)c[2].GetDouble()) : null;

                added.Add((n.GetProperty("name").GetString()!, place));
            }

            return new TruthLine(root.GetProperty("picture_time").GetInt64(), things.ToArray(), added.ToArray());
        }

        // T is "as scanned to now"; the thing's pose is T times its home pose, as the reader makes it.
        private static Pose Placed(JsonElement m, Vector3 home)
        {
            float At(int r, int c) => (float)m[r][c].GetDouble();
            var turn = new Matrix4x4(
                At(0, 0), At(1, 0), At(2, 0), 0f,
                At(0, 1), At(1, 1), At(2, 1), 0f,
                At(0, 2), At(1, 2), At(2, 2), 0f,
                0f, 0f, 0f, 1f);
            var position = new Vector3(
                (float)(m[0][0].GetDouble() * home.X + m[0][1].GetDouble() * home.Y + m[0][2].GetDouble() * home.Z + m[0][3].GetDouble()),
                (float)(m[1][0].GetDouble() * home.X + m[1][1].GetDouble() * home.Y + m[1][2].GetDouble() * home.Z + m[1][3].GetDouble()),
                (float)(m[2][0].GetDouble() * home.X + m[2][1].GetDouble() * home.Y + m[2][2].GetDouble() * home.Z + m[2][3].GetDouble()));
            return new Pose(position, Quaternion.Normalize(Quaternion.CreateFromRotationMatrix(turn)));
        }
    }

    /// <summary>One thing of one table under one corrector. Figures are those of docs/metrics.md, section 13.</summary>
    public sealed class ThingResult
    {
        public required string Table { get; init; }
        public required string Thing { get; init; }

        /// <summary>still, moved, taken_away, new or extra: what the hand did.</summary>
        public required string Truth { get; init; }

        /// <summary>right, wrong, old, gone, there, missing or extra.</summary>
        public string Outcome { get; set; } = "";

        public double? PositionErrorMm { get; set; }
        public double? RotationErrorDeg { get; set; }

        /// <summary>A moved thing that ends right or wrong: copy minus truth along up, signed.</summary>
        public double? HeightErrorMm { get; set; }

        /// <summary>A moved thing that ends right or wrong: the angle between the up directions of copy and truth.</summary>
        public double? TiltErrorDeg { get; set; }
        public int Corrections { get; set; }
        public int FalseCorrections { get; set; }
        public double? ChangeNoticeSeconds { get; set; }
        public string Why { get; set; } = "";
        public bool Right => Outcome is "right" or "gone";
    }

    /// <summary>ReportsNotLater: reports whose older picture is not later than the last one's, which at-rest ignores.</summary>
    public sealed record TableResult(List<ThingResult> Things, double AgreementShare, int UnmatchedCorrections, int Reports, int ReportsNotLater);

    /// <summary>
    /// Plays a table's reports to one corrector. The copy starts as the scan, time runs in steps of 20 ms, a report is heard at
    /// its report_time (never before the line above it), a decision is carried out at once with the outcome Applied.
    /// </summary>
    public static class SceneBench
    {
        public const long TicksPerSecond = 1_000_000_000;
        public const long StepTicks = TicksPerSecond / 50;
        public const long LeadTicks = 5 * TicksPerSecond;
        public const long TailTicks = 10 * TicksPerSecond;
        public const long StillTicks = 600 * TicksPerSecond;
        public const double RightMm = 10.0;
        public const double RightDeg = 10.0;

        /// <summary>Two symmetries nearer than this are one, reported twice with rounding.</summary>
        public const double SameSymmetryMm = 0.05;
        public const double SameSymmetryDeg = 0.05;
        public const int MaxThings = Teleop.RobotArm.World.WorldScene.MaxObjects;

        private sealed class Copy
        {
            public byte Id;
            public Pose Pose;
            public bool Present;
            public readonly Pose Home;

            /// <summary>A new thing's middle from the point its pose speaks of. Zero in a recorded simulation, whose poses are the middles.</summary>
            public Vector3 Offset;

            public Vector3 Middle => Pose.Position + Vector3.Transform(Offset, Pose.Rotation);

            public Copy(byte id, Pose home, bool present)
            {
                Id = id;
                Pose = Home = home;
                Present = present;
            }
        }

        internal sealed class Heard
        {
            public readonly List<Pose> Symmetries = new List<Pose>(); // turns and shifts in the thing's own frame that nobody can see
            public readonly List<Pose[]> Sets = new List<Pose[]>(); // the lists of poses they come from
            public Vector3 FreeAxis;
            public readonly List<(long Ticks, string Text, Pose? Pose, long Picture, float Metres, float Radians)> Said =
                new List<(long, string, Pose?, long, float, float)>();
            public readonly List<string> Decided = new List<string>();
            public Vector3 Offset; // of a new thing: its hull's middle from the point the reports' poses speak of, as RobotHost has it
        }

        public static TableResult Run(BenchTable table, Func<SceneCorrectorConfig, ISceneCorrector> factory, bool still, RecordedCopy? recorded = null)
        {
            var reader = new LiveReportReader(table.Parts);
            var reports = new List<LiveReport>();
            int count = still ? table.StillLines : table.Lines.Length;
            if (count <= 0) throw new InvalidDataException($"{table.Name}: no reports before the change");
            for (int i = 0; i < count; i++)
            {
                if (!reader.TryRead(table.Lines[i], out LiveReport? read, out string? error))
                {
                    throw new InvalidDataException($"{table.Name}, line {i + 1}: {error}");
                }

                reports.Add(read!);
            }

            if (still) reports = Repeated(reports);

            var names = table.Parts.ToDictionary(p => p.Id, p => p.Name);
            var copy = new SortedDictionary<byte, Copy>();
            foreach (ReportedThing t in reports[0].Things)
            {
                LiveScanPart? part = table.Parts.Where(p => p.Id == t.Id).Select(p => (LiveScanPart?)p).FirstOrDefault();
                if (part is LiveScanPart own) copy[own.Id] = new Copy(own.Id, new Pose(own.Home, Quaternion.Identity), true);
            }

            TruthLine first = table.Truth[0];
            var results = new SortedDictionary<byte, ThingResult>();
            var changed = new Dictionary<string, long>(StringComparer.Ordinal); // when the hand's change first showed
            TruthLine last = still ? first : table.Truth[^1];
            foreach (Copy c in copy.Values)
            {
                string name = names[c.Id];
                if (table.Unmatched.Contains(name)) continue;
                TruthThing end = Find(last, name, c.Home);
                string kind = !end.Present ? "taken_away" : Same(c.Home, end.Pose, Vector3.Zero, 1.0, 1.0) ? "still" : "moved";
                results[c.Id] = new ThingResult { Table = table.Name, Thing = name, Truth = kind };
                if (kind == "still") continue;
                foreach (TruthLine line in table.Truth)
                {
                    TruthThing now = Find(line, name, c.Home);
                    if (now.Present && Same(c.Home, now.Pose, Vector3.Zero, 1.0, 1.0)) continue;
                    changed[name] = line.PictureTicks;
                    break;
                }
            }

            var newTruth = last.NewThings;
            var newSince = new Dictionary<string, long>(StringComparer.Ordinal);
            foreach (TruthLine line in table.Truth)
            {
                foreach ((string name, _) in line.NewThings) newSince.TryAdd(name, line.PictureTicks);
            }

            var heard = new Dictionary<byte, Heard>();
            var rightSince = new Dictionary<byte, long>();
            ISceneCorrector corrector = factory(SceneCorrectorConfig.Default(TicksPerSecond, MaxThings));
            var copyThings = new List<CopyThing>();
            var output = new SceneCorrection[MaxThings];

            long start = reports.Min(r => r.Report.PictureTicks) - LeadTicks;
            long lastHeard = 0;
            foreach (LiveReport r in reports) lastHeard = Math.Max(lastHeard, r.Report.ArrivedTicks);
            long stop = still ? start + LeadTicks + StillTicks : lastHeard + TailTicks;

            long changeTicks = still ? start : changed.Values.Concat(newSince.Values).DefaultIfEmpty(start).Min();
            long steps = 0, agreed = 0;
            int unmatchedCorrections = 0;
            int next = 0, truthAt = 0;
            long heardAt = long.MinValue, lastNumber = long.MinValue, lastPicture = long.MinValue;
            int notLater = 0;
            for (long now = start; now <= stop; now += StepTicks)
            {
                while (!still && truthAt + 1 < table.Truth.Length && table.Truth[truthAt + 1].PictureTicks <= now) truthAt++;
                TruthLine truth = still ? first : table.Truth[truthAt];

                copyThings.Clear();
                foreach (Copy c in copy.Values) copyThings.Add(new CopyThing(c.Id, c.Pose, c.Present, false, false, true, 0));
                corrector.ObserveCopy(now, System.Runtime.InteropServices.CollectionsMarshal.AsSpan(copyThings));

                while (next < reports.Count && Math.Max(heardAt, reports[next].Report.ArrivedTicks) <= now)
                {
                    LiveReport r = reports[next++];
                    heardAt = Math.Max(heardAt, r.Report.ArrivedTicks);
                    corrector.ObserveReport(r.Report, r.Things, r.OtherPoses, r.CouldBe);
                    Note(heard, r, now);
                    if (r.Report.Number <= lastNumber || r.Report.PictureTicks <= lastPicture) notLater++;
                    else (lastNumber, lastPicture) = (r.Report.Number, r.Report.PictureTicks);
                }

                for (int round = 0; round < 16; round++)
                {
                    if (!corrector.TryDecide(now, output, out int decided) || decided == 0) break;
                    for (int i = 0; i < decided; i++)
                    {
                        SceneCorrection d = output[i];
                        bool moves = d.Kind is SceneCorrectionKind.Place or SceneCorrectionKind.TakeAway or SceneCorrectionKind.BringBack or SceneCorrectionKind.Add;
                        ThingResult? row = results.GetValueOrDefault(d.Id);
                        if (moves)
                        {
                            bool known = copy.TryGetValue(d.Id, out Copy? c);
                            if (known && row != null)
                            {
                                row.Corrections++;
                                if (StandsRight(c!, names[d.Id], truth, heard)) row.FalseCorrections++;
                            }
                            else if (known && d.Id < LiveReportReader.FirstNewNumber)
                            {
                                unmatchedCorrections++;
                            }

                            if (!known && d.Kind == SceneCorrectionKind.Add) copy[d.Id] = c = new Copy(d.Id, d.Pose, false) { Offset = Get(heard, d.Id).Offset };
                            if (c != null)
                            {
                                if (d.Kind == SceneCorrectionKind.TakeAway) c.Present = false;
                                else
                                {
                                    c.Present = true;
                                    c.Pose = d.Pose;
                                }
                            }
                        }

                        Get(heard, d.Id).Decided.Add(FormattableString.Invariant(
                            $"{d.Kind}/{d.Reason} report {d.ReportNumber} at {(now - changeTicks) / 1e9:F1} s{(row != null && moves ? Distance(copy[d.Id], names[d.Id], truth, heard) : "")}"));
                        corrector.ObserveOutcome(d, CorrectionOutcome.Applied, now);
                    }
                }

                if (recorded != null) StandAsRecorded(copy, recorded.At(now));

                bool all = true;
                foreach (KeyValuePair<byte, ThingResult> pair in results)
                {
                    if (StandsRight(copy[pair.Key], pair.Value.Thing, truth, heard)) rightSince.TryAdd(pair.Key, now);
                    else
                    {
                        rightSince.Remove(pair.Key);
                        all = false;
                    }
                }

                Dictionary<byte, string> matched = Match(copy, truth.NewThings);
                all &= matched.Count == truth.NewThings.Length && copy.Values.Count(c => c.Id >= LiveReportReader.FirstNewNumber && c.Present) == matched.Count;
                foreach (byte id in matched.Keys) rightSince.TryAdd(id, now);
                foreach (byte id in rightSince.Keys.Where(k => k >= LiveReportReader.FirstNewNumber && !matched.ContainsKey(k)).ToList()) rightSince.Remove(id);
                if (now >= changeTicks || still)
                {
                    steps++;
                    if (all) agreed++;
                }
            }

            TruthLine final = still ? first : table.Truth[^1];
            foreach (KeyValuePair<byte, ThingResult> pair in results)
            {
                Copy c = copy[pair.Key];
                ThingResult row = pair.Value;
                TruthThing t = Find(final, row.Thing, c.Home);
                bool right = StandsRight(c, row.Thing, final, heard);
                row.Outcome = row.Truth == "taken_away" ? (right ? "gone" : "there")
                    : right ? "right"
                    : row.Truth == "moved" && c.Present && Same(c.Pose, c.Home, Vector3.Zero, recorded == null ? 0.1 : 2.0, recorded == null ? 0.1 : 2.0) ? "old" : "wrong";
                if (t.Present && c.Present)
                {
                    (row.PositionErrorMm, row.RotationErrorDeg, Pose equal) = Error(c.Pose, t, heard.GetValueOrDefault(c.Id));
                    if (row.Truth == "moved" && row.Outcome is "right" or "wrong")
                    {
                        row.HeightErrorMm = (equal.Position.Z - t.Pose.Position.Z) * 1000.0;
                        row.TiltErrorDeg = Apart(equal, t.Pose, Vector3.UnitZ).Deg;
                    }
                }

                if (right && row.Truth != "still" && row.Corrections > 0 && changed.TryGetValue(row.Thing, out long since)
                    && rightSince.TryGetValue(pair.Key, out long from))
                {
                    row.ChangeNoticeSeconds = Math.Max(0, from - since) / 1e9;
                }

                long changedAt = changed.GetValueOrDefault(row.Thing, start);
                if (!right) row.Why = Why(heard.GetValueOrDefault(c.Id), c, row.Thing, t, changedAt);
                if (row.Outcome == "old") row.Why = $"{LeftBecause(heard.GetValueOrDefault(c.Id), c.Home, changedAt)}. {row.Why}";
                if (!right && recorded?.Refusals(pair.Key) is { Length: > 0 } refusals) row.Why = $"{refusals}. {row.Why}";
                if (row.HeightErrorMm is double high && row.TiltErrorDeg is double tilt)
                {
                    string off = FormattableString.Invariant($"height {high:+0.0;-0.0;0.0} mm, tilt {tilt:F1} deg");
                    row.Why = row.Why.Length == 0 ? off : $"{off}. {row.Why}";
                }
            }

            var rows = results.Values.ToList();
            Dictionary<byte, string> matches = Match(copy, final.NewThings);
            foreach ((string name, Vector3? place) in final.NewThings)
            {
                byte id = matches.FirstOrDefault(m => m.Value == name).Key;
                var row = new ThingResult { Table = table.Name, Thing = name, Truth = "new", Outcome = "missing" };
                if (id != 0)
                {
                    row.Outcome = "right";
                    row.Corrections = Get(heard, id).Decided.Count;
                    if (place is Vector3 p) row.PositionErrorMm = (copy[id].Middle - p).Length() * 1000.0;
                    if (rightSince.TryGetValue(id, out long from)) row.ChangeNoticeSeconds = Math.Max(0, from - newSince[name]) / 1e9;
                }
                else
                {
                    double nearest = double.NaN;
                    if (place is Vector3 at)
                    {
                        foreach ((byte other, Heard h) in heard)
                        {
                            if (other < LiveReportReader.FirstNewNumber) continue;
                            foreach ((_, _, Pose? pose, _, _, _) in h.Said)
                            {
                                double mm = pose is Pose p ? (p.Position + Vector3.Transform(h.Offset, p.Rotation) - at).Length() * 1000.0 : double.NaN;
                                if (!(mm >= nearest)) nearest = mm;
                            }
                        }
                    }

                    row.Why = FormattableString.Invariant($"no thing of the copy stands within 10 mm of it; nearest new thing any report listed: {nearest:F0} mm");
                    string[] refusals = recorded == null ? Array.Empty<string>() : heard.Keys.Where(k => k >= LiveReportReader.FirstNewNumber)
                        .Order().Select(k => (Id: k, Text: recorded.Refusals(k))).Where(k => k.Text.Length > 0).Select(k => $"new-{k.Id} {k.Text}").ToArray();
                    if (refusals.Length > 0) row.Why = $"{string.Join("; ", refusals)}. {row.Why}";
                }

                rows.Add(row);
            }

            foreach (Copy c in copy.Values.Where(c => c.Id >= LiveReportReader.FirstNewNumber && c.Present && !matches.ContainsKey(c.Id)))
            {
                Heard h = Get(heard, c.Id);
                rows.Add(new ThingResult
                {
                    Table = table.Name, Thing = $"new-{c.Id}", Truth = "extra", Outcome = "extra", Corrections = h.Decided.Count,
                    Why = FormattableString.Invariant($"added by the corrector, no true new thing there; decided: {string.Join("; ", h.Decided)}"),
                });
            }

            return new TableResult(rows, steps == 0 ? 0 : (double)agreed / steps, unmatchedCorrections, next, notLater);
        }

        // In a recorded simulation things stand where it says, not where the corrector put them: they fall, slide and are pushed.
        private static void StandAsRecorded(SortedDictionary<byte, Copy> copy, Dictionary<byte, Pose> stood)
        {
            foreach (Copy c in copy.Values)
            {
                c.Offset = Vector3.Zero;
                c.Present = stood.TryGetValue(c.Id, out Pose pose);
                if (c.Present) c.Pose = pose;
            }

            foreach (KeyValuePair<byte, Pose> pair in stood)
            {
                if (pair.Key >= LiveReportReader.FirstNewNumber && !copy.ContainsKey(pair.Key)) copy[pair.Key] = new Copy(pair.Key, pair.Value, true);
            }
        }

        // --still: the reports before the change, again and again, numbers and times running on, until ten minutes are full.
        private static List<LiveReport> Repeated(List<LiveReport> once)
        {
            long from = once.Min(r => r.Report.PictureTicks), to = once.Max(r => r.Report.ArrivedTicks);
            long period = to - from + TicksPerSecond / 10, numbers = once.Max(r => r.Report.Number) + 1;
            var all = new List<LiveReport>();
            for (long k = 0; from + k * period < from + StillTicks; k++)
            {
                foreach (LiveReport r in once)
                {
                    var report = new SceneReport(r.Report.Number + k * numbers, r.Report.PictureTicks + k * period, r.Report.ArrivedTicks + k * period, r.Report.Person);
                    all.Add(new LiveReport(report, r.Things, r.OtherPoses, r.CouldBe));
                }
            }

            return all;
        }

        internal static Heard Get(Dictionary<byte, Heard> heard, byte id)
        {
            if (!heard.TryGetValue(id, out Heard? h)) heard[id] = h = new Heard();
            return h;
        }

        internal static void Note(Dictionary<byte, Heard> heard, LiveReport r, long now)
        {
            foreach (LiveNewThing n in r.New)
            {
                Vector3[] hull = n.TurnedBack(n.Hull);
                Vector3 min = hull[0], max = hull[0];
                foreach (Vector3 v in hull) (min, max) = (Vector3.Min(min, v), Vector3.Max(max, v));
                Get(heard, n.Id).Offset = (min + max) * 0.5f - n.Place;
            }

            foreach (ReportedThing t in r.Things)
            {
                Heard h = Get(heard, t.Id);
                if (t.FreeAxis != Vector3.Zero) h.FreeAxis = t.FreeAxis;
                if (t.OtherCount > 0)
                {
                    var equal = new Pose[t.OtherCount + 1];
                    equal[0] = t.Pose;
                    Array.Copy(r.OtherPoses, t.OtherStart, equal, 1, t.OtherCount);
                    if (!h.Sets.Exists(k => k.AsSpan().SequenceEqual(equal)))
                    {
                        h.Sets.Add(equal);
                        AddSymmetries(h.Symmetries, equal);
                    }
                }

                bool placed = t.State is ReportedThingState.There or ReportedThingState.Moved or ReportedThingState.New;
                string flags = (t.Moving ? " moving" : "") + (t.OtherCount > 0 ? " +others" : "");
                h.Said.Add((now, t.State + flags, placed ? t.Pose : (Pose?)null, r.Report.PictureTicks, t.ErrorMetres, t.ErrorRadians));
            }
        }

        private static TruthThing Find(TruthLine line, string name, in Pose home)
        {
            foreach (TruthThing t in line.Things)
            {
                if (t.Name == name) return t;
            }

            return new TruthThing(name, true, home);
        }

        // Millimetres at the thing's middle, degrees of turn; about a free axis only the axis' own direction counts.
        internal static (double Mm, double Deg) Apart(in Pose a, in Pose b, Vector3 freeAxis)
        {
            double mm = (a.Position - b.Position).Length() * 1000.0;
            double cos;
            if (freeAxis != Vector3.Zero)
            {
                cos = Vector3.Dot(Vector3.Transform(freeAxis, a.Rotation), Vector3.Transform(freeAxis, b.Rotation));
                return (mm, Math.Acos(Math.Clamp(cos, -1.0, 1.0)) * 180.0 / Math.PI);
            }

            Quaternion q = Quaternion.Conjugate(a.Rotation) * b.Rotation;
            double sine = Math.Sqrt((double)q.X * q.X + (double)q.Y * q.Y + (double)q.Z * q.Z);
            return (mm, 2.0 * Math.Atan2(sine, Math.Abs(q.W)) * 180.0 / Math.PI);
        }

        private static bool Same(in Pose a, in Pose b, Vector3 freeAxis, double mm, double deg)
        {
            (double d, double r) = Apart(a, b, freeAxis);
            return d <= mm && r <= deg;
        }

        // Two poses p and q nobody can tell apart differ by q^-1 p, seen from the thing itself: so does every other pose of it.
        private static void AddSymmetries(List<Pose> known, Pose[] equal)
        {
            foreach (Pose q in equal)
            {
                foreach (Pose p in equal)
                {
                    Pose s = Between(q, p);
                    if (!Same(s, new Pose(Vector3.Zero, Quaternion.Identity), Vector3.Zero, SameSymmetryMm, SameSymmetryDeg)
                        && !known.Exists(k => Same(k, s, Vector3.Zero, SameSymmetryMm, SameSymmetryDeg))) known.Add(s);
                }
            }
        }

        private static Pose Between(in Pose q, in Pose p)
        {
            Quaternion back = Quaternion.Conjugate(Quaternion.Normalize(q.Rotation));
            return new Pose(Vector3.Transform(p.Position - q.Position, back), Quaternion.Normalize(back * p.Rotation));
        }

        // Each listed pose is fitted by itself, so the pairs don't give quite the same symmetries, and the smallest error over all
        // pairs is too small. The copy's pose came from the listed one nearest to it: only the pairs from there count. No listed
        // one near: the copy still stands at its old place, and every pair counts.
        private static List<Pose> SymmetriesAt(in Pose pose, Heard heard, Vector3 axis)
        {
            Pose own = pose;
            double Far(Pose q) => Badness(Apart(own, q, axis));
            double nearest = heard.Sets.Count == 0 ? double.PositiveInfinity : heard.Sets.Min(set => set.Min(Far));
            if (nearest > 1.0) return heard.Symmetries;
            Pose from = heard.Sets.SelectMany(set => set).MinBy(Far);
            var symmetries = new List<Pose>();
            foreach (Pose[] set in heard.Sets)
            {
                foreach (Pose q in set)
                {
                    // The same pose may stand in several reports' lists, and not beside the same others.
                    if (!Same(q, from, Vector3.Zero, SameSymmetryMm, SameSymmetryDeg)) continue;
                    foreach (Pose p in set) symmetries.Add(Between(q, p));
                }
            }

            return symmetries;
        }

        // The error of the copy's pose against the true one: the smallest over the poses that nobody can tell from the copy's.
        // Equal: that pose.
        internal static (double? Mm, double? Deg, Pose Equal) Error(in Pose pose, in TruthThing truth, Heard? heard)
        {
            Vector3 axis = heard?.FreeAxis ?? Vector3.Zero;
            (double Mm, double Deg) best = Apart(pose, truth.Pose, axis);
            Pose equal = pose;
            if (heard != null)
            {
                foreach (Pose s in SymmetriesAt(pose, heard, axis))
                {
                    var other = new Pose(pose.Position + Vector3.Transform(s.Position, pose.Rotation), Quaternion.Normalize(pose.Rotation * s.Rotation));
                    (double Mm, double Deg) e = Apart(other, truth.Pose, axis);
                    if (Badness(e) >= Badness(best)) continue;
                    best = e;
                    equal = other;
                }
            }

            return (best.Mm, best.Deg, equal);
        }

        private static double Badness((double Mm, double Deg) e) => Math.Max(e.Mm / RightMm, e.Deg / RightDeg);

        private static bool StandsRight(Copy c, string name, TruthLine truth, Dictionary<byte, Heard> heard)
        {
            TruthThing t = Find(truth, name, c.Home);
            if (!t.Present || !c.Present) return t.Present == c.Present;
            (double? mm, double? deg, _) = Error(c.Pose, t, heard.GetValueOrDefault(c.Id));
            return mm <= RightMm && deg <= RightDeg;
        }

        // Which new things of the copy are which true ones: the nearest first, within the 10 mm of every thing.
        private static Dictionary<byte, string> Match(SortedDictionary<byte, Copy> copy, (string Name, Vector3? Place)[] truth)
        {
            var matched = new Dictionary<byte, string>();
            if (truth.Length == 0) return matched;
            List<Copy> added = copy.Values.Where(c => c.Id >= LiveReportReader.FirstNewNumber && c.Present).ToList();
            var pairs = from c in added
                        from t in truth
                        let mm = t.Place is Vector3 p ? (c.Middle - p).Length() * 1000.0 : 0.0
                        where mm <= RightMm
                        orderby mm, c.Id, t.Name
                        select (c.Id, t.Name);
            foreach ((byte id, string name) in pairs)
            {
                if (!matched.ContainsKey(id) && !matched.ContainsValue(name)) matched[id] = name;
            }

            return matched;
        }

        private static string Distance(Copy c, string name, TruthLine truth, Dictionary<byte, Heard> heard)
        {
            TruthThing t = Find(truth, name, c.Home);
            if (!t.Present || !c.Present) return t.Present == c.Present ? " (then right)" : " (then wrong)";
            (double? mm, double? deg, _) = Error(c.Pose, t, heard.GetValueOrDefault(c.Id));
            return FormattableString.Invariant($" (then {mm:F1} mm {deg:F1} deg off)");
        }

        // Why a moved thing was left where the scan has it, from the reports alone. The dead zone is at-rest's: 3 of the
        // report's own errors, at least 3 mm and 2 degrees; two places agree within that of their two errors.
        private static string LeftBecause(Heard? heard, in Pose home, long since)
        {
            bool placed = false, outside = false;
            (Pose Pose, long Picture, float Metres, float Radians)? before = null;
            foreach ((long ticks, _, Pose? pose, long picture, float metres, float radians) in heard?.Said ?? new())
            {
                if (ticks < since) continue;
                if (pose is not Pose p)
                {
                    before = null;
                    continue;
                }

                placed = true;
                if (Inside(p, home, heard!.FreeAxis, metres, radians))
                {
                    before = null;
                    continue;
                }

                outside = true;
                if (before is { } b)
                {
                    if (b.Picture == picture) continue;
                    if (Inside(p, b.Pose, heard.FreeAxis, MathF.Sqrt(metres * metres + b.Metres * b.Metres),
                        MathF.Sqrt(radians * radians + b.Radians * b.Radians))) return "two places in a row agreed outside the dead zone";
                }

                before = (p, picture, metres, radians);
            }

            return !placed ? "no report gave a place"
                : !outside ? "the difference stayed inside the dead zone"
                : "places came, never two in a row that agreed";
        }

        private static bool Inside(in Pose a, in Pose b, Vector3 freeAxis, float errorMetres, float errorRadians) =>
            Same(a, b, freeAxis, Math.Max(3.0 * errorMetres * 1000.0, 3.0), Math.Max(3.0 * errorRadians * 180.0 / Math.PI, 2.0));

        private static string Why(Heard? heard, Copy c, string name, in TruthThing truth, long since)
        {
            if (heard == null) return "no report named it";
            // How far each reported place is from the truth, as the copy's own place is measured.
            var runs = new List<(string Text, int Count)>();
            foreach ((long ticks, string word, Pose? pose, _, _, _) in heard.Said)
            {
                if (ticks < since) continue;
                string text = word;
                if (pose is Pose p && truth.Present)
                {
                    (double mm, double deg) = Apart(p, truth.Pose, heard.FreeAxis);
                    text += FormattableString.Invariant($" {mm:F0} mm {deg:F0} deg off");
                }

                if (runs.Count > 0 && runs[^1].Text == text) runs[^1] = (text, runs[^1].Count + 1);
                else runs.Add((text, 1));
            }

            // The last states say why the end is as it is; a long list is cut at its start.
            string said = string.Join("; ", runs.Skip(Math.Max(0, runs.Count - 6)).Select(r => $"{r.Count}x {r.Text}"));
            string want = truth.Present
                ? FormattableString.Invariant($"({truth.Pose.Position.X:F3},{truth.Pose.Position.Y:F3},{truth.Pose.Position.Z:F3})")
                : "gone";
            if (truth.Present)
            {
                (double mm, double deg) = Apart(c.Home, truth.Pose, heard.FreeAxis);
                want += FormattableString.Invariant($", {mm:F0} mm {deg:F0} deg from the scan's");
            }

            string decided = heard.Decided.Count == 0 ? "nothing"
                : string.Join("; ", heard.Decided.Skip(Math.Max(0, heard.Decided.Count - 4)));
            return $"true: {want}. reports after the change said: {said}. decided ({heard.Decided.Count}): {decided}";
        }
    }
}
