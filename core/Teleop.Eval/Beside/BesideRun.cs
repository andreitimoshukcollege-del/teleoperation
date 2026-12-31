using System.Globalization;
using System.Numerics;
using System.Text.Json;
using Teleop.Core.Contracts;
using Teleop.Core.Types;
using Teleop.Eval.SceneCorrect;
using Teleop.RobotHost.Live;

namespace Teleop.Eval.Beside
{
    /// <summary>A line of the copy's corrections.jsonl. Ticks: sent; Answered: the simulation's answer. Both on the machine's clock.</summary>
    internal sealed record BesideCorrection(long Ticks, long Answered, byte Id, string Part, SceneCorrectionKind Kind, string Reason, long Report, bool Applied, string Why, Pose Pose)
    {
        /// <summary>Whether it changes where a thing stands (a mark or a let-go doesn't).</summary>
        public bool Changes => Kind is SceneCorrectionKind.Place or SceneCorrectionKind.TakeAway or SceneCorrectionKind.BringBack or SceneCorrectionKind.Add;
    }

    /// <summary>Something that sets the worlds apart: a push of the arm in both, or a hand at the second table that the copy isn't told of. Until: the next one, or the end.</summary>
    internal sealed record BesideEvent(bool ByHand, int Number, byte Target, long From, long Until)
    {
        public const string Pushed = "pushed by the arm", Hand = "moved by somebody at the real table";
        public string Kind => ByHand ? Hand : Pushed;
    }

    /// <summary>One host's commands and joints. Commands: accepted ones by number, with when the arm got them and to where.</summary>
    internal sealed class BesideArm
    {
        public Dictionary<uint, long> Got { get; } = new Dictionary<uint, long>();
        public List<(long Ticks, (byte Motor, float Angle)[] Targets)> Commands { get; } = new List<(long, (byte, float)[])>();
        public List<(long Ticks, (byte Motor, float Angle)[] Joints)> Frames { get; } = new List<(long, (byte, float)[])>();

        /// <summary>Commands by how they went: Accepted, Stale, Refused, Parked, Held, Clamped (the letters of SessionLines).</summary>
        public SortedDictionary<string, int> Outcomes { get; } = new SortedDictionary<string, int>(StringComparer.Ordinal);

        public void Add(string line)
        {
            if (line.StartsWith("JC|", StringComparison.Ordinal))
            {
                string[] f = line.Split('|');
                string outcome = f[5] switch { "A" => "accepted", "S" => "stale", "R" => "refused", "P" => "parked", "H" => "held", "C" => "clamped", var other => other };
                Outcomes[outcome] = Outcomes.GetValueOrDefault(outcome) + 1;
                if (f[5] is not ("A" or "C")) return;
                long t = long.Parse(f[2], CultureInfo.InvariantCulture);
                Got.TryAdd(uint.Parse(f[3], CultureInfo.InvariantCulture), t);
                Commands.Add((t, f[6].Split(';', StringSplitOptions.RemoveEmptyEntries).Select(j => j.Split(':'))
                    .Select(v => (byte.Parse(v[0], CultureInfo.InvariantCulture), float.Parse(v[1], CultureInfo.InvariantCulture))).ToArray()));
            }
            else if (line.StartsWith("FR|", StringComparison.Ordinal))
            {
                string[] f = line.Split('|');
                Frames.Add((long.Parse(f[4], CultureInfo.InvariantCulture), f[7].Split(';', StringSplitOptions.RemoveEmptyEntries).Select(j => j.Split(':'))
                    .Where(v => v[1] == "1").Select(v => (byte.Parse(v[0], CultureInfo.InvariantCulture), float.Parse(v[2], CultureInfo.InvariantCulture))).ToArray()));
            }
        }

        /// <summary>The largest distance of a measured joint from its last command between two moments, degrees; NaN without a frame or a command.</summary>
        public double FarthestFromCommandDeg(long from, long to, IReadOnlySet<byte> joints)
        {
            double most = double.NaN;
            int c = Commands.FindLastIndex(k => k.Ticks <= from);
            foreach ((long ticks, (byte Motor, float Angle)[] measured) in Frames)
            {
                if (ticks < from) continue;
                if (ticks > to) break;
                while (c + 1 < Commands.Count && Commands[c + 1].Ticks <= ticks) c++;
                if (c < 0) continue;
                foreach ((byte motor, float angle) in measured)
                {
                    if (!joints.Contains(motor)) continue;
                    foreach ((byte m, float target) in Commands[c].Targets)
                    {
                        if (m == motor && !(Math.Abs(angle - target) * 180.0 / Math.PI <= most)) most = Math.Abs(angle - target) * 180.0 / Math.PI;
                    }
                }
            }

            return most;
        }
    }

    /// <summary>
    /// What one run of robot/isaac/beside_measure.py left: the sessions of the copy and of the second table ("real"), which plays the robot
    /// and its table, the hand's own record, and where the second table's things truly stand in the scan's terms. All times are the ticks of
    /// the one machine's monotonic clock.
    /// </summary>
    internal sealed class BesideRun
    {
        public const long Second = SceneBench.TicksPerSecond;

        /// <summary>A moment between two records this far apart or less stands on the line between them.</summary>
        public const long BetweenTicks = Second / 5;

        private sealed record TrueThing(byte Id, Vector3 Reference, Matrix4x4 TrueFromScan);

        private readonly Dictionary<string, TrueThing> _true = new Dictionary<string, TrueThing>(StringComparer.Ordinal);
        private readonly RecordedThings _copy = new RecordedThings(), _real = new RecordedThings();

        public string Name = "", Table = "", Live = "", Network = "";
        public int Seed;
        public bool Slow;
        public int DriveExit;
        public LiveScanPart[] Parts = Array.Empty<LiveScanPart>();

        /// <summary>Parts the scan made up: nothing on the second table is them.</summary>
        public List<string> Absent { get; } = new List<string>();

        /// <summary>Parts by what the live scan heard of them.</summary>
        public Dictionary<byte, SceneBench.Heard> Heard { get; } = new Dictionary<byte, SceneBench.Heard>();
        public List<(long Arrived, long Picture)> Reports { get; } = new List<(long, long)>();
        public List<BesideCorrection> Corrections { get; } = new List<BesideCorrection>();
        public BesideArm CopyArm { get; } = new BesideArm();
        public BesideArm RealArm { get; } = new BesideArm();

        /// <summary>The thing each push is meant for, and when the push stroke began, turned back, and when the arm was back.</summary>
        public List<(byte Target, long Push, long Back, long End)> Pushes { get; } = new List<(byte, long, long, long)>();

        /// <summary>Things moved at the second table alone: when the hand began, and what that table's host said.</summary>
        public List<(byte Target, long From, bool Done, string Outcome)> HandMoves { get; } = new List<(byte, long, bool, string)>();

        /// <summary>What the plan could not have somebody move, and why.</summary>
        public List<string> PassedOver { get; } = new List<string>();

        /// <summary>The run's note as beside_measure.py wrote it.</summary>
        public JsonElement Note;
        public List<(double Seconds, string Stage, string Text)> Stages { get; } = new List<(double, string, string)>();
        public double TogetherShare = double.NaN;
        public double FirstCommandSeconds = double.NaN;
        public long EndTicks;

        /// <summary>Of each window in which the arm moved: how long the robot's reported arm trails the copy's.</summary>
        public List<BesideTrail.Window> Trail { get; private set; } = new List<BesideTrail.Window>();
        public int BadReports;

        public static BesideRun Load(string dir, LiveScanPart[] parts)
        {
            var run = new BesideRun { Name = Path.GetFileName(Path.TrimEndingDirectorySeparator(dir)), Parts = parts };
            using (JsonDocument note = JsonDocument.Parse(File.ReadAllBytes(Path.Combine(dir, "run.json"))))
            {
                JsonElement e = note.RootElement;
                run.Table = Path.GetFileNameWithoutExtension(e.GetProperty("scan").GetString()!);
                (run.Live, run.Network, run.Seed) = (e.GetProperty("live").GetString()!, e.GetProperty("network").GetString()!, e.GetProperty("seed").GetInt32());
                run.Slow = e.GetProperty("slow").GetBoolean();
                run.Note = e.Clone();
            }

            run.ReadTable(Path.Combine(dir, "table.json"));
            run.ReadReports(Path.Combine(dir, "copy", "live.jsonl"));
            string corrections = Path.Combine(dir, "copy", "corrections.jsonl");
            if (File.Exists(corrections)) run.ReadCorrections(corrections);
            Read(Path.Combine(dir, "copy", "robothost.jlog"), run._copy, run.CopyArm);
            Read(Path.Combine(dir, "real", "robothost.jlog"), run._real, run.RealArm);
            run._copy.LeaveOutWhatIsAway(run.Corrections.Where(c => c.Applied).OrderBy(c => c.Answered)
                .Select(c => (c.Answered, new SceneCorrection(c.Id, c.Kind, default, 0, c.Report, c.Pose))).ToList());
            run.EndTicks = Math.Min(run._copy.Places[^1].Ticks, run._real.Places[^1].Ticks);
            run.ReadDrive(Path.Combine(dir, "drive", "summary.json"));
            string received = Path.Combine(dir, "drive", "drive.jsonl");
            if (File.Exists(received)) run.Trail = BesideTrail.Windows(BesideTrail.Read(received));
            string plan = Path.Combine(dir, "plan.json");
            if (File.Exists(plan))
            {
                using JsonDocument d = JsonDocument.Parse(File.ReadAllBytes(plan));
                if (d.RootElement.TryGetProperty("by_hand_passed_over", out JsonElement passed)) run.PassedOver.AddRange(passed.EnumerateArray().Select(p => p.GetString()!));
            }

            return run;
        }

        private static void Read(string log, RecordedThings things, BesideArm arm)
        {
            things.Read(log, 0);
            if (things.Places.Count == 0) throw new InvalidDataException($"{log} says nowhere where the things stood");
            foreach (string line in File.ReadLines(log)) arm.Add(line);
        }

        private void ReadTable(string path)
        {
            using JsonDocument table = JsonDocument.Parse(File.ReadAllBytes(path));
            foreach (JsonProperty p in table.RootElement.GetProperty("parts").EnumerateObject())
            {
                if (p.Value.ValueKind == JsonValueKind.String)
                {
                    Absent.Add(p.Name);
                    continue;
                }

                JsonElement r = p.Value.GetProperty("T_ref"), t = p.Value.GetProperty("T_true_scan");
                float At(int row, int column) => (float)t[row][column].GetDouble();
                // Row vectors, as System.Numerics has them: the transpose of the file's.
                var m = new Matrix4x4(At(0, 0), At(1, 0), At(2, 0), 0f, At(0, 1), At(1, 1), At(2, 1), 0f, At(0, 2), At(1, 2), At(2, 2), 0f, At(0, 3), At(1, 3), At(2, 3), 1f);
                _true[p.Name] = new TrueThing(p.Value.GetProperty("id").GetByte(), new Vector3((float)r[0].GetDouble(), (float)r[1].GetDouble(), (float)r[2].GetDouble()), m);
            }
        }

        private void ReadReports(string path)
        {
            LiveReportReader? reader = null;
            foreach (string line in File.ReadLines(path))
            {
                using JsonDocument d = JsonDocument.Parse(line);
                if (d.RootElement.TryGetProperty("bad", out _))
                {
                    BadReports++;
                    continue;
                }

                reader ??= new LiveReportReader(Parts, Second, d.RootElement.GetProperty("shift_ticks").GetInt64());
                if (!reader.TryRead(line, out LiveReport? r, out string? error)) throw new InvalidDataException($"{path}: {error}");
                long arrived = d.RootElement.GetProperty("arrived_ticks").GetInt64();
                Reports.Add((arrived, r!.Report.PictureTicks));
                SceneBench.Note(Heard, r, arrived);
            }
        }

        private void ReadCorrections(string path)
        {
            foreach (string line in File.ReadLines(path))
            {
                using JsonDocument d = JsonDocument.Parse(line);
                JsonElement e = d.RootElement;
                string outcome = e.GetProperty("outcome").GetString()!;
                Corrections.Add(new BesideCorrection(e.GetProperty("ticks").GetInt64(), e.GetProperty("answered_ticks").GetInt64(), e.GetProperty("id").GetByte(), e.GetProperty("part").GetString()!,
                    Enum.Parse<SceneCorrectionKind>(e.GetProperty("kind").GetString()!), e.GetProperty("reason").GetString()!, e.GetProperty("report").GetInt64(),
                    outcome == nameof(CorrectionOutcome.Applied), e.GetProperty("why").GetString() ?? outcome, RecordedCopy.Read(e.GetProperty("got")) ?? RecordedCopy.Read(e.GetProperty("asked")) ?? default));
            }
        }

        private void ReadDrive(string path)
        {
            using JsonDocument d = JsonDocument.Parse(File.ReadAllBytes(path));
            JsonElement e = d.RootElement;
            DriveExit = e.GetProperty("exit").GetInt32();
            long T(JsonElement seconds) => (long)Math.Round(seconds.GetDecimal() * Second);
            foreach (JsonElement p in e.GetProperty("pushes").EnumerateArray())
            {
                Pushes.Add((p.GetProperty("target").GetByte(), T(p.GetProperty("push")), T(p.GetProperty("back")), T(p.GetProperty("end"))));
            }

            if (e.TryGetProperty("by_hand", out JsonElement hand))
            {
                foreach (JsonElement m in hand.EnumerateArray())
                {
                    HandMoves.Add((m.GetProperty("target").GetByte(), T(m.GetProperty("from")), m.GetProperty("done").GetBoolean(), m.GetProperty("outcome").GetString()!));
                }
            }

            if (e.GetProperty("first_command").ValueKind == JsonValueKind.Number) FirstCommandSeconds = e.GetProperty("first_command").GetDouble();
            foreach (JsonElement s in e.GetProperty("stages").EnumerateArray())
            {
                Stages.Add((s.GetProperty("t").GetDouble(), s.GetProperty("stage").GetString()!, s.GetProperty("text").GetString() ?? ""));
            }

            double all = 0, together = 0;
            foreach (JsonProperty s in e.GetProperty("seconds_in").EnumerateObject())
            {
                all += s.Value.GetDouble();
                if (s.Name == "Together") together = s.Value.GetDouble();
            }

            if (all > 0) TogetherShare = together / all;
        }

        /// <summary>Pushes and moves by hand in order of time, each numbered among its own kind.</summary>
        public List<BesideEvent> Events()
        {
            List<BesideEvent> all = Pushes.Select((p, i) => new BesideEvent(false, i + 1, p.Target, p.Push, 0))
                .Concat(HandMoves.Select((m, i) => new BesideEvent(true, i + 1, m.Target, m.From, 0))).OrderBy(v => v.From).ToList();
            return all.Select((v, i) => v with { Until = i + 1 < all.Count ? all[i + 1].From : EndTicks }).ToList();
        }

        public bool Has(string part) => _true.ContainsKey(part);

        public bool Touched(byte id, long ticks) => _copy.TouchedAt(id, ticks);

        /// <summary>Whether a touch of the copy's thing began in (from, to].</summary>
        public bool TouchBegan(byte id, long from, long to) => _copy.Touches.Exists(t => t.Ticks > from && t.Ticks <= to && t.Things.Contains(id));

        /// <summary>Moments at which either world wrote down its things, from one to another, in order.</summary>
        public IEnumerable<long> Moments(long from, long to) =>
            _copy.Places.Select(p => p.Ticks).Concat(_real.Places.Select(p => p.Ticks)).Where(t => t >= from && t <= to).Append(from).Append(to).Distinct().Order();

        /// <summary>When the copy next wrote down its things, at or after that moment; its last time when it did no more.</summary>
        public long CopyWrites(long ticks) => _copy.Places[Math.Min(_copy.IndexAt(ticks - 1) + 1, _copy.Places.Count - 1)].Ticks;

        public Pose? CopyAt(LiveScanPart part, long ticks) => At(_copy, part.Id, ticks, Corrections);

        /// <summary>Where the second table's thing is, in the scan's terms: the middle of the scan's thing, and its turn since the scan.</summary>
        public Pose? RealAt(LiveScanPart part, long ticks)
        {
            TrueThing thing = _true[part.Name];
            if (At(_real, thing.Id, ticks, null) is not Pose now) return null;
            Quaternion turned = Quaternion.CreateFromRotationMatrix(thing.TrueFromScan);
            Vector3 home = Vector3.Transform(part.Home, thing.TrueFromScan) - thing.Reference;
            return new Pose(now.Position + Vector3.Transform(home, now.Rotation), Quaternion.Normalize(now.Rotation * turned));
        }

        private static Pose? At(RecordedThings things, byte id, long ticks, List<BesideCorrection>? corrections)
        {
            int i = things.IndexAt(ticks);
            if (i < 0) return things.Places[0].Poses.TryGetValue(id, out Pose first) ? first : null;
            if (!things.Places[i].Poses.TryGetValue(id, out Pose a)) return null;
            a = new Pose(a.Position, Quaternion.Normalize(a.Rotation));
            if (i + 1 >= things.Places.Count) return a;
            (long before, long after) = (things.Places[i].Ticks, things.Places[i + 1].Ticks);
            if (ticks == before || after - before > BetweenTicks || !things.Places[i + 1].Poses.TryGetValue(id, out Pose b)) return a;
            if (corrections != null && corrections.Exists(c => c.Id == id && c.Changes && c.Applied && c.Answered >= before && c.Ticks <= after)) return a; // it jumps
            float part = (float)((double)(ticks - before) / (after - before));
            return new Pose(Vector3.Lerp(a.Position, b.Position, part), Quaternion.Slerp(a.Rotation, Quaternion.Normalize(b.Rotation), part));
        }

        /// <summary>The error of the copy's pose against the second table's as docs/metrics.md section 13 has it: symmetries and a free axis count. Infinite when it stands in one world only.
        /// Symmetries only decide whether it is right: they come from the live scan's own doubt, and a gap that is wrong with each of them is told plainly.</summary>
        public (double Mm, double Deg) Gap(LiveScanPart part, long copyTicks, long realTicks)
        {
            Pose? copy = CopyAt(part, copyTicks), real = RealAt(part, realTicks);
            if (copy is not Pose c || real is not Pose r) return copy == null && real == null ? (0, 0) : (double.PositiveInfinity, double.PositiveInfinity);
            (double? mm, double? deg, _) = SceneBench.Error(c, new TruthThing(part.Name, true, r), Heard.GetValueOrDefault(part.Id));
            return mm <= SceneBench.RightMm && deg <= SceneBench.RightDeg ? (mm!.Value, deg!.Value) : Plain(c, r, part);
        }

        private (double Mm, double Deg) Plain(in Pose copy, in Pose real, LiveScanPart part) => SceneBench.Apart(copy, real, Heard.GetValueOrDefault(part.Id)?.FreeAxis ?? Vector3.Zero);

        /// <summary>It is right at that moment, but only because the live scan can't tell it from a thing turned otherwise.</summary>
        public bool RightOnlyBySymmetry(LiveScanPart part, long ticks)
        {
            if (CopyAt(part, ticks) is not Pose c || RealAt(part, ticks) is not Pose r) return false;
            (double mm, double deg) = Gap(part, ticks);
            (double plainMm, double plainDeg) = Plain(c, r, part);
            return mm <= SceneBench.RightMm && deg <= SceneBench.RightDeg && (plainMm > SceneBench.RightMm || plainDeg > SceneBench.RightDeg);
        }

        public (double Mm, double Deg) Gap(LiveScanPart part, long ticks) => Gap(part, ticks, ticks);
    }
}
