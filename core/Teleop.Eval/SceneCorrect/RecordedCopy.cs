using System.Globalization;
using System.Text.Json;
using Teleop.Core.Contracts;
using Teleop.Core.Types;
using Teleop.RobotHost.Live;

namespace Teleop.Eval.SceneCorrect
{
    /// <summary>
    /// What a simulation really did while RobotHost played a table's reports to it: read from the recorded session
    /// (robothost.jlog, live.jsonl, corrections.jsonl). It stands in for the corrector: at the recorded moments it says the
    /// corrections that the simulation carried out, and <see cref="At"/> says where the things stood. All times are the
    /// reports' own, by the shift the host wrote down.
    /// </summary>
    public sealed class RecordedCopy : ISceneCorrector
    {
        /// <summary>A thing nobody corrected may not move by more than this.</summary>
        public const double UntouchedMm = 1.0;

        /// <summary>How long after a touch a thing still counts as touched (docs/adr/0041 section 10).</summary>
        public const long TouchTicks = 3 * SceneBench.TicksPerSecond / 10;

        private readonly List<(long Ticks, Dictionary<byte, Pose> Poses)> _places = new List<(long, Dictionary<byte, Pose>)>();
        private readonly List<(long Ticks, SceneCorrection Correction)> _done = new List<(long, SceneCorrection)>();
        private readonly List<(long Ticks, HashSet<byte> Things)> _touches = new List<(long, HashSet<byte>)>();
        private readonly Dictionary<byte, List<string>> _refused = new Dictionary<byte, List<string>>();
        private int _placeAt, _doneAt;

        public string Corrector { get; private set; } = "";
        public int Reports { get; private set; }
        public int BadLines { get; private set; }

        /// <summary>Changes of the simulation, in order: thing, kind and how it went, for comparing two runs.</summary>
        public List<string> Order { get; } = new List<string>();

        /// <summary>What must not happen: an untouched thing that moved, a touched thing that was set, reports that are missing.</summary>
        public List<string> Faults { get; } = new List<string>();

        /// <summary>Times from sending a change to the simulation to its answer, milliseconds.</summary>
        public List<double> AnswerMs { get; } = new List<double>();

        public static RecordedCopy Load(string session, BenchTable table)
        {
            var copy = new RecordedCopy();
            long? shift = null;
            foreach (string line in File.ReadLines(Path.Combine(session, "live.jsonl")))
            {
                using JsonDocument d = JsonDocument.Parse(line);
                if (d.RootElement.TryGetProperty("bad", out _))
                {
                    copy.BadLines++;
                    continue;
                }

                copy.Reports++;
                shift ??= d.RootElement.GetProperty("shift_ticks").GetInt64();
            }

            if (shift is not long s) throw new InvalidDataException($"{session}: no report was recorded");
            copy.ReadLog(Path.Combine(session, "robothost.jlog"), s);
            if (copy._places.Count == 0) throw new InvalidDataException($"{session}: robothost.jlog says nowhere where the things stood");
            string corrections = Path.Combine(session, "corrections.jsonl");
            if (File.Exists(corrections)) copy.ReadCorrections(corrections, s);
            copy.LeaveOutWhatIsAway();
            copy.Judge(table);
            return copy;
        }

        /// <summary>Where the things stood at that moment: id to pose; a thing that is not in it was not on the table.</summary>
        public Dictionary<byte, Pose> At(long now)
        {
            while (_placeAt + 1 < _places.Count && _places[_placeAt + 1].Ticks <= now) _placeAt++;
            return _places[_placeAt].Poses;
        }

        /// <summary>How often and why the simulation or the host refused a correction of this thing; empty when never.</summary>
        public string Refusals(byte id) => !_refused.TryGetValue(id, out List<string>? all) ? ""
            : "refused: " + string.Join(", ", all.GroupBy(r => r, StringComparer.Ordinal).Select(g => $"{g.Count()}x {g.Key}"));

        public void ObserveCopy(long sensedTicks, ReadOnlySpan<CopyThing> things)
        {
        }

        public void ObserveReport(in SceneReport report, ReadOnlySpan<ReportedThing> things, ReadOnlySpan<Pose> otherPoses, ReadOnlySpan<byte> couldBe)
        {
        }

        public bool TryDecide(long nowTicks, Span<SceneCorrection> output, out int count)
        {
            count = 0;
            while (_doneAt < _done.Count && _done[_doneAt].Ticks <= nowTicks && count < output.Length) output[count++] = _done[_doneAt++].Correction;
            return count > 0;
        }

        public void ObserveOutcome(in SceneCorrection correction, CorrectionOutcome outcome, long nowTicks)
        {
        }

        public void ObserveArmMoved(long nowTicks)
        {
        }

        public void ObserveShape(byte id, long nowTicks)
        {
        }

        public void Reset(long nowTicks) => _placeAt = _doneAt = 0;

        private void ReadLog(string path, long shift)
        {
            foreach (string line in File.ReadLines(path))
            {
                if (line.StartsWith("WO|", StringComparison.Ordinal))
                {
                    string[] f = line.Split('|');
                    var poses = new Dictionary<byte, Pose>();
                    foreach (string thing in f[4].Split(';', StringSplitOptions.RemoveEmptyEntries))
                    {
                        string[] v = thing.Split(':');
                        float N(int i) => float.Parse(v[i], CultureInfo.InvariantCulture);
                        poses[byte.Parse(v[0], CultureInfo.InvariantCulture)] = new Pose(
                            new System.Numerics.Vector3(N(1), N(2), N(3)), new System.Numerics.Quaternion(N(5), N(6), N(7), N(4)));
                    }

                    _places.Add((long.Parse(f[2], CultureInfo.InvariantCulture) - shift, poses));
                }
                else if (line.StartsWith("WC|", StringComparison.Ordinal))
                {
                    string[] f = line.Split('|');
                    _touches.Add((long.Parse(f[2], CultureInfo.InvariantCulture) - shift, f[3].Split(';', StringSplitOptions.RemoveEmptyEntries)
                        .Select(c => byte.Parse(c.Split(':')[2], CultureInfo.InvariantCulture)).ToHashSet()));
                }
                else if (line.StartsWith("WE|", StringComparison.Ordinal))
                {
                    string[] f = line.Split('|');
                    long t = long.Parse(f[1], CultureInfo.InvariantCulture) - shift;
                    _touches.Add((t, new HashSet<byte> { byte.Parse(f[4], CultureInfo.InvariantCulture) }));
                    _touches.Add((t + 1, new HashSet<byte>()));
                }
            }

            _places.Sort((a, b) => a.Ticks.CompareTo(b.Ticks));
            _touches.Sort((a, b) => a.Ticks.CompareTo(b.Ticks));
        }

        private void ReadCorrections(string path, long shift)
        {
            foreach (string line in File.ReadLines(path))
            {
                using JsonDocument d = JsonDocument.Parse(line);
                JsonElement e = d.RootElement;
                Corrector = e.GetProperty("corrector").GetString()!;
                byte id = e.GetProperty("id").GetByte();
                var kind = Enum.Parse<SceneCorrectionKind>(e.GetProperty("kind").GetString()!);
                string outcome = e.GetProperty("outcome").GetString()!, why = e.GetProperty("why").GetString() ?? outcome;
                long asked = e.GetProperty("ticks").GetInt64() - shift, answered = e.GetProperty("answered_ticks").GetInt64() - shift;
                bool changes = kind is SceneCorrectionKind.Place or SceneCorrectionKind.TakeAway or SceneCorrectionKind.BringBack or SceneCorrectionKind.Add;
                if (changes && kind != SceneCorrectionKind.Add) AnswerMs.Add((answered - asked) / 1e6);
                if (changes || kind == SceneCorrectionKind.Mark) Order.Add($"{e.GetProperty("part").GetString()} {kind} {why}");
                if (outcome != nameof(CorrectionOutcome.Applied))
                {
                    if (!_refused.TryGetValue(id, out List<string>? all)) _refused[id] = all = new List<string>();
                    string? by = e.GetProperty("stopped_by").GetString();
                    all.Add($"{kind} {why}{(by == null || by == e.GetProperty("part").GetString() ? "" : " by " + by)}");
                    continue;
                }

                Pose pose = Read(e.GetProperty("got")) ?? Read(e.GetProperty("asked")) ?? default;
                _done.Add((answered, new SceneCorrection(id, kind, Enum.Parse<SceneCorrectionReason>(e.GetProperty("reason").GetString()!),
                    e.GetProperty("batch").GetInt32(), e.GetProperty("report").GetInt64(), pose)));
                if (changes && TouchedAt(id, asked)) Faults.Add($"{e.GetProperty("part").GetString()} was set while it was touched ({kind}, report {e.GetProperty("report").GetInt64()})");
            }
        }

        private static Pose? Read(JsonElement e) => e.ValueKind != JsonValueKind.Array ? null
            : new Pose(new System.Numerics.Vector3(e[0].GetSingle(), e[1].GetSingle(), e[2].GetSingle()),
                new System.Numerics.Quaternion(e[4].GetSingle(), e[5].GetSingle(), e[6].GetSingle(), e[3].GetSingle()));

        // A touch lasts from its line to the next one, and TouchTicks longer.
        private bool TouchedAt(byte id, long ticks)
        {
            for (int i = 0; i < _touches.Count && _touches[i].Ticks <= ticks; i++)
            {
                if (!_touches[i].Things.Contains(id)) continue;
                if (i + 1 == _touches.Count || _touches[i + 1].Ticks > ticks - TouchTicks) return true;
            }

            return false;
        }

        // WO| lists a thing that was taken away at its parked place, and older sessions where it last stood: whether it is there, the corrections say.
        private void LeaveOutWhatIsAway()
        {
            var away = new HashSet<byte>();
            int next = 0;
            foreach ((long ticks, Dictionary<byte, Pose> poses) in _places)
            {
                for (; next < _done.Count && _done[next].Ticks <= ticks; next++)
                {
                    SceneCorrection c = _done[next].Correction;
                    if (c.Kind == SceneCorrectionKind.TakeAway) away.Add(c.Id);
                    else if (c.Kind is SceneCorrectionKind.BringBack or SceneCorrectionKind.Place or SceneCorrectionKind.Add) away.Remove(c.Id);
                }

                foreach (byte id in away) poses.Remove(id);
            }
        }

        private void Judge(BenchTable table)
        {
            if (Reports < table.Lines.Length) Faults.Add($"only {Reports} of {table.Lines.Length} reports were played while the session was recorded");
            if (BadLines > 0) Faults.Add($"{BadLines} report lines could not be read");
            var changed = _done.Where(d => d.Correction.Kind is not (SceneCorrectionKind.Mark or SceneCorrectionKind.LetGo)).Select(d => d.Correction.Id).ToHashSet();
            Dictionary<byte, Pose> first = _places[0].Poses, last = _places[^1].Poses;
            foreach (LiveScanPart part in table.Parts)
            {
                if (changed.Contains(part.Id) || !first.TryGetValue(part.Id, out Pose from)) continue;
                if (_touches.Exists(t => t.Things.Contains(part.Id))) continue; // the arm or a hand moved it
                double most = _places.Max(p => p.Poses.TryGetValue(part.Id, out Pose at) ? (at.Position - from.Position).Length() * 1000.0 : double.PositiveInfinity);
                if (most > UntouchedMm) Faults.Add(FormattableString.Invariant($"{part.Name} moved by {most:F1} mm in the simulation, and nobody corrected or touched it"));
            }
        }
    }
}
