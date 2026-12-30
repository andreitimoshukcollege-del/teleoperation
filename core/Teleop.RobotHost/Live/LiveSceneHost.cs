#nullable enable
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Numerics;
using System.Text;
using System.Text.Encodings.Web;
using System.Text.Json;
using Teleop.Core.Contracts;
using Teleop.Core.Registry;
using Teleop.Core.Types;
using Teleop.RobotArm.Wire;
using Teleop.RobotArm.World;
using Teleop.RobotHost.ArmServer;
using Teleop.RobotHost.World;

namespace Teleop.RobotHost.Live
{
    public sealed class LiveSceneOptions
    {
        public long TicksPerSecond { get; init; }

        /// <summary>The corrector's name, for the log and the records.</summary>
        public string Corrector { get; init; } = "";

        /// <summary><c>--live-scan-sha any</c>: reports of another scan of the same things are taken, by the parts' names.</summary>
        public bool AnyScan { get; init; }

        /// <summary><c>--live-start-after</c>: seconds from the world's first state to a replay's first line.</summary>
        public double StartAfterSeconds { get; init; } = 2;

        /// <summary>A line for one of <see cref="LiveSceneHost.SessionFiles"/>, or null.</summary>
        public Action<string, string>? Record { get; init; }

        /// <summary><c>--live-starts</c>: a line saying where the simulation has the things, for the live scan's search, or null.</summary>
        public Action<string>? Starts { get; init; }

        public Action<string>? Log { get; init; }
    }

    /// <summary>
    /// The live scan corrects the simulated table (docs/adr/0041 sections 9 to 11): the reports and the simulation's states go to Core's
    /// corrector, which decides; its decisions go to the simulation a batch at a time, the answers back to the corrector; what was carried
    /// out is told to the headset (0x94) and every report and every decision is recorded. This class decides nothing about where a thing
    /// is. Main loop only: <see cref="Tick"/> before <see cref="WorldHost.Tick"/>, which calls the rest.
    /// </summary>
    public sealed class LiveSceneHost : IWorldFollower, IDisposable
    {
        public const string ReportsFile = "live.jsonl";
        public const string CorrectionsFile = "corrections.jsonl";
        public static readonly IReadOnlyList<string> SessionFiles = new[] { ReportsFile, CorrectionsFile };

        /// <summary>Without an answer for so long a correction counts as failed.</summary>
        public const double AnswerSeconds = 1.0;

        /// <summary>A picture this far from this machine's clock was not stamped with it.</summary>
        public const double MaxClockGapSeconds = 60;

        /// <summary>A corrected thing this near to where the simulation said it put it stands there in that state.</summary>
        private const float ShownMetres = 0.003f;
        private const int FramesAfterChange = 3;
        private const int MaxReportedThings = 256;

        /// <summary>The scan's things and the new ones, for the corrector.</summary>
        private const int MaxThings = 64;

        private readonly WorldHost _world;
        private readonly WorldScene _scene;
        private readonly ICorrectionBackend _backend;
        private readonly ISceneCorrector _corrector;
        private readonly ILiveReports _reports;
        private readonly LiveSceneOptions _o;
        private readonly long _tps;
        private readonly LiveScanPart[] _parts;
        private readonly string? _scanSha;
        private readonly Dictionary<byte, LiveScanPart> _partOf = new Dictionary<byte, LiveScanPart>();
        private readonly CopyWatch _watch;
        private readonly HashSet<string> _said = new HashSet<string>(StringComparer.Ordinal);

        private readonly List<Open> _open = new List<Open>();
        private readonly SceneCorrection[] _decided = new SceneCorrection[MaxReportedThings];
        private readonly CorrectEntry[] _entries = new CorrectEntry[ArmServerWorld.MaxCorrections];
        private readonly ObjectPose[] _stands = new ObjectPose[ArmServerWorld.MaxCorrections];
        private readonly WorldCorrection[] _told;
        private readonly Shown[] _unshown;
        private readonly byte[] _datagram = new byte[JointDatagram.MaxBytes];
        private LineFile? _startsFile;
        private LiveReportReader _reader;
        private uint _request, _fromFrame;
        private int _writer, _repeats;
        private long _numberShift, _lastNumber = long.MinValue, _lastTold = long.MinValue, _lastStarts = long.MinValue, _lastSummary;
        private long? _shift;
        private bool _seenState, _startsDue;
        private long _saidReports, _saidDone, _saidRefused;

        private sealed class Open
        {
            public uint Request;
            public long Sent;
            public SceneCorrection[] Things = Array.Empty<SceneCorrection>();
        }

        /// <summary>A correction the simulation carried out that no state has shown yet.</summary>
        private struct Shown
        {
            public bool Waiting;
            public int States;
            public SceneCorrectionKind Kind;
            public SceneCorrectionReason Reason;
            public Vector3 Stands;
        }

        public LiveSceneHost(WorldHost world, ScanWorldFile scan, ICorrectionBackend backend, ISceneCorrector corrector, ILiveReports reports, LiveSceneOptions options)
        {
            _world = world;
            _scene = scan.Scene;
            _backend = backend;
            _corrector = corrector;
            _reports = reports;
            _o = options;
            _tps = options.TicksPerSecond;
            _parts = scan.Parts;
            _scanSha = options.AnyScan ? null : Convert.ToHexString(scan.Sha256).ToLowerInvariant();
            foreach (LiveScanPart p in _parts) _partOf[p.Id] = p;
            _watch = new CopyWatch(_scene, Shapes(scan), _tps);
            _reader = new LiveReportReader(_parts, _tps, 0, _scanSha);
            _told = new WorldCorrection[_scene.Objects.Length];
            for (int i = 0; i < _told.Length; i++) _told[i] = new WorldCorrection(_scene.Objects[i].Id, 0, 0, 0);
            _unshown = new Shown[_told.Length];
            if (reports is LiveReportFile file && _scanSha != null && file.ScanSha256 is string of && !string.Equals(of, _scanSha, StringComparison.OrdinalIgnoreCase))
            {
                throw new ScanWorldException($"{file.Description} speaks of another scan (sha256 {Cut(of)}) than the one served ({Cut(_scanSha)}): serve that one, " +
                    "or say --live-scan-sha any when it is the same scan with other blocks");
            }

            world.Follower = this;
            Say($"corrector '{options.Corrector}', reports from {reports.Description}" + (options.AnyScan ? "; of ANY scan, matched by the parts' names (--live-scan-sha any): for replays only" : ""));
        }

        public long Reports { get; private set; }
        public long BadLines { get; private set; }

        /// <summary>Things corrected, and things whose correction was refused or failed.</summary>
        public long Done { get; private set; }
        public long Refused { get; private set; }

        /// <summary>Decisions of a kind that nothing carries out yet: a new thing, a grasp to let go. A corrector asks again and again.</summary>
        public long NotBuilt { get; private set; }

        /// <summary>The table's upward normal and the shapes' places in the scan: for the corrector's config too.</summary>
        public static ThingShapes Shapes(ScanWorldFile scan)
        {
            try
            {
                return ThingShapes.Read(scan.ManifestJson, scan.Scene);
            }
            catch (FormatException e)
            {
                throw new ScanWorldException($"{scan.Path}: {e.Message}");
            }
        }

        /// <summary>What <c>--live-reports</c> and its options ask for.</summary>
        /// <exception cref="ScanWorldException">The reports cannot be followed; the text says why.</exception>
        internal static LiveSceneHost Start(in RobotHostArgs a, WorldHost world, ScanWorldFile scan, ICorrectionBackend backend, Func<long> now, long ticksPerSecond,
            Action<string, string> record, Action<string> log)
        {
            string from = a.LiveReports!;
            ISceneCorrector corrector = Registries.SceneCorrectors[a.Corrector!](new SceneCorrectorConfig(ticksPerSecond, MaxThings, a.CommandDelayMs / 1000,
                SceneCorrectorConfig.Default(ticksPerSecond, MaxThings).MarginSeconds, Shapes(scan).Up));
            try
            {
                ILiveReports reports = from.StartsWith(LiveReportSocket.Prefix, StringComparison.Ordinal)
                    ? new LiveReportSocket(from[LiveReportSocket.Prefix.Length..], now, log)
                    : new LiveReportFile(from, ticksPerSecond);
                LineFile? starts = a.LiveStartsPath != null ? new LineFile(a.LiveStartsPath, log) : null;
                return new LiveSceneHost(world, scan, backend, corrector, reports, new LiveSceneOptions
                {
                    TicksPerSecond = ticksPerSecond, Corrector = a.Corrector!, AnyScan = a.LiveAnyScan, StartAfterSeconds = a.LiveStartAfterSeconds,
                    Record = record, Starts = starts != null ? starts.Write : null, Log = log,
                }) { _startsFile = starts };
            }
            catch (Exception e) when (e is IOException || e is UnauthorizedAccessException || e is System.Net.Sockets.SocketException || e is FormatException)
            {
                throw new ScanWorldException($"--live-reports {from}: {e.Message}");
            }
        }

        public void OnContacts(long sensed, ReadOnlySpan<ArmServerContact> contacts) => _watch.OnContacts(sensed, contacts);

        /// <summary>The simulation's answers, then the new reports. Before the world's own tick.</summary>
        public void Tick(long now)
        {
            while (_backend.TryTakeCorrected(out uint request, out PlaceOutcome outcome, out byte thing, _stands, out int count))
            {
                Open? open = _open.Find(o => o.Request == request);
                if (open == null)
                {
                    SayOnce("late", $"an answer to correction {request} came after {AnswerSeconds} s: it was counted as failed, and is '{outcome}'");
                    continue;
                }

                _open.Remove(open);
                Settle(open.Things, OutcomeOf(outcome), outcome.ToString(), thing, _stands.AsSpan(0, count), open.Sent, now);
            }

            for (int i = _open.Count - 1; i >= 0; i--)
            {
                Open open = _open[i];
                if (now - open.Sent <= (long)(AnswerSeconds * _tps)) continue;
                _open.RemoveAt(i);
                SayOnce("silent", "the simulation did not answer a correction: a bridge older than this RobotHost never does");
                Settle(open.Things, CorrectionOutcome.Failed, "no answer from the simulation", 0, default, open.Sent, now);
            }

            while (_reports.TryTake(now, out LiveLine line)) Hear(line, now);

            if (now - _lastSummary >= 10 * _tps)
            {
                _lastSummary = now;
                if (Done != _saidDone || Refused != _saidRefused || (Reports > 0 && _saidReports == 0))
                {
                    Say($"{Reports} reports, {BadLines} bad lines; {Done} things corrected, {Refused} corrections refused, {NotBuilt} times something not built yet");
                }

                (_saidReports, _saidDone, _saidRefused) = (Reports, Done, Refused);
            }
        }

        public void OnState(long now, long sensedTicks, uint frame, ReadOnlySpan<ObjectPose> things, Action<byte[], int>? send)
        {
            if (!_seenState)
            {
                _seenState = true;
                _reports.Start(now + (long)(_o.StartAfterSeconds * _tps));
            }

            _corrector.ObserveCopy(sensedTicks, _watch.See(sensedTicks, things));
            // Ends: a corrector has at most one open decision per thing, and every answer given here at once needs a later report.
            for (int turn = 0; turn < 8 && _corrector.TryDecide(now, _decided, out int count); turn++)
            {
                for (int from = 0, to; from < count; from = to)
                {
                    for (to = from + 1; to < count && _decided[to].Batch == _decided[from].Batch; to++)
                    {
                    }

                    CarryOut(_decided.AsSpan(from, to - from).ToArray(), now);
                }
            }

            Show(now, frame, things, send);
            if (_o.Starts != null && _shift != null && (_startsDue || _lastStarts == long.MinValue || now - _lastStarts >= _tps))
            {
                _startsDue = false;
                _lastStarts = now;
                _o.Starts(StartsLine(sensedTicks, things));
            }
        }

        public void OnReset(long now)
        {
            _watch.Reset();
            _corrector.Reset(now);
            _startsDue = true;
            Say("the table was put back to the scan: the corrector starts afresh");
        }

        public void OnHand(int index, long now) => _watch.OnHand(index, now);

        public bool IsCorrecting(byte id)
        {
            foreach (Open open in _open)
            {
                foreach (SceneCorrection c in open.Things)
                {
                    if (c.Id == id) return true;
                }
            }

            return false;
        }

        /// <summary>RobotHost stops: what is under way is recorded as failed, so every decision has its line.</summary>
        public void Stop(long now)
        {
            foreach (Open open in _open) Settle(open.Things, CorrectionOutcome.Failed, "RobotHost is stopping", 0, default, open.Sent, now);
            _open.Clear();
            Say($"in all: {Reports} reports, {BadLines} bad lines; {Done} things corrected, {Refused} corrections refused, {NotBuilt} times something not built yet");
        }

        public void Dispose()
        {
            _reports.Dispose();
            _startsFile?.Dispose();
        }

        private void Hear(in LiveLine line, long now)
        {
            if (line.Writer != _writer)
            {
                // A live scan that started again counts its reports from 0, and its new things too.
                if (_writer != 0 && TryNumber(line.Text, "n", out long first) && first + _numberShift <= _lastNumber)
                {
                    _numberShift = _lastNumber + 1 - first;
                    _reader = new LiveReportReader(_parts, _tps, 0, _scanSha);
                    Say($"the live scan started again: its report {first} is counted as {_lastNumber + 1}");
                }

                _writer = line.Writer;
            }

            if (!_reader.TryRead(line.Text, out LiveReport? read, out string? error))
            {
                Bad(line, error!.Contains("scan_sha256", StringComparison.Ordinal) ? "sha" : "bad", error);
                return;
            }

            long? shift = line.ShiftTicks;
            if (shift == null)
            {
                if (!TryNumber(line.Text, "picture_time", out long theirs) || !TryNumber(line.Text, "picture_time_local", out long ours))
                {
                    Bad(line, "bad", "'picture_time' or 'picture_time_local' is missing");
                    return;
                }

                shift = TicksOf(ours, _tps) - TicksOf(theirs, _tps);
            }

            SceneReport r = read!.Report;
            long picture = r.PictureTicks + shift.Value;
            if (Math.Abs(line.ArrivedTicks - picture) > MaxClockGapSeconds * _tps)
            {
                Bad(line, "clock", string.Create(CultureInfo.InvariantCulture,
                    $"its picture is {(line.ArrivedTicks - picture) / (double)_tps:0} s old by this machine's monotonic clock: the live scan must run on this machine"));
                return;
            }

            _shift = shift;
            long number = r.Number + _numberShift;
            _lastNumber = Math.Max(_lastNumber, number);
            Reports++;
            _o.Record?.Invoke(ReportsFile, string.Create(CultureInfo.InvariantCulture,
                $"{{\"arrived_ticks\":{line.ArrivedTicks},\"shift_ticks\":{shift.Value},\"report\":{number},{line.Text.TrimStart()[1..]}"));
            _corrector.ObserveReport(new SceneReport(number, picture, line.ArrivedTicks, r.Person), read.Things, read.OtherPoses, read.CouldBe);
        }

        private void Bad(LiveLine line, string sort, string why)
        {
            BadLines++;
            SayOnce(sort, sort == "sha" ? $"reports refused: {why}; the scan served is {Cut(_scanSha ?? "")}" : $"a line that counts for nothing: {why} (more such lines are only counted)");
            _o.Record?.Invoke(ReportsFile, Json(w =>
            {
                w.WriteNumber("arrived_ticks", line.ArrivedTicks);
                w.WriteString("bad", why);
                w.WriteString("line", line.Text.Length > 2000 ? line.Text[..2000] : line.Text);
            }));
        }

        /// <summary>One batch, all or nothing: to the simulation, or refused here.</summary>
        private void CarryOut(SceneCorrection[] batch, long now)
        {
            int entries = 0;
            foreach (SceneCorrection c in batch)
            {
                (CorrectionOutcome Outcome, string Why)? no = Objection(c);
                if (no == null && c.Kind != SceneCorrectionKind.Mark)
                {
                    if (entries == _entries.Length) no = (CorrectionOutcome.Failed, $"more than {_entries.Length} things at once");
                    else
                    {
                        PlaceCause cause = c.Kind == SceneCorrectionKind.TakeAway ? PlaceCause.TakeAway
                            : c.Kind == SceneCorrectionKind.BringBack ? PlaceCause.BringBack : PlaceCause.Correction;
                        _entries[entries++] = new CorrectEntry(cause, PoseOf(c));
                    }
                }

                if (no == null) continue;
                Settle(batch, no.Value.Outcome, no.Value.Why, c.Id, default, now, now);
                return;
            }

            if (entries == 0)
            {
                Settle(batch, CorrectionOutcome.Applied, "only shown to the headset", 0, default, now, now); // marks change nothing in the simulation
                return;
            }

            var open = new Open { Request = ++_request, Sent = now, Things = batch };
            _open.Add(open);
            _backend.Correct(open.Request, _entries.AsSpan(0, entries), now);
        }

        private (CorrectionOutcome, string)? Objection(in SceneCorrection c)
        {
            if (c.Kind == SceneCorrectionKind.Add)
            {
                SayOnce("add", "a new thing stands on the real table; putting it into the simulation is not built yet");
                return (CorrectionOutcome.Failed, "not built yet");
            }

            if (c.Kind == SceneCorrectionKind.LetGo)
            {
                SayOnce("let-go", "the arm should let go of a thing in the simulation; that is not built yet");
                return (CorrectionOutcome.Failed, "not built yet");
            }

            if (_scene.IndexOf(c.Id) < 0) return (CorrectionOutcome.Failed, "no movable thing of this scan");
            if (_world.IsEdited(c.Id)) return (CorrectionOutcome.Busy, "the headset is moving it");
            return IsCorrecting(c.Id) ? (CorrectionOutcome.Busy, "a correction of it is under way") : null;
        }

        private void Settle(SceneCorrection[] batch, CorrectionOutcome outcome, string why, byte stoppedBy, ReadOnlySpan<ObjectPose> stands, long decided, long now)
        {
            foreach (SceneCorrection c in batch)
            {
                ObjectPose? got = null;
                foreach (ref readonly ObjectPose p in stands)
                {
                    if (p.Id == c.Id) got = p;
                }

                if (outcome == CorrectionOutcome.Applied)
                {
                    Done++;
                    _startsDue = true;
                    int index = _scene.IndexOf(c.Id);
                    if (index >= 0)
                    {
                        ObjectPose at = got ?? PoseOf(c);
                        _unshown[index] = new Shown { Waiting = true, Kind = c.Kind, Reason = c.Reason, Stands = new Vector3(at.X, at.Y, at.Z) };
                    }
                }
                else if (c.Kind == SceneCorrectionKind.Add || c.Kind == SceneCorrectionKind.LetGo) NotBuilt++;
                else Refused++;

                _corrector.ObserveOutcome(c, outcome, now);
                _o.Record?.Invoke(CorrectionsFile, CorrectionLine(c, outcome, why, stoppedBy, got, decided, now));
            }
        }

        /// <summary>Counts up what this state is the first to show, and tells the headset before the state's frame goes out.</summary>
        private void Show(long now, uint frame, ReadOnlySpan<ObjectPose> things, Action<byte[], int>? send)
        {
            foreach (ref readonly ObjectPose p in things)
            {
                int i = _scene.IndexOf(p.Id);
                if (i < 0 || !_unshown[i].Waiting) continue;
                bool shows = _unshown[i].Kind switch
                {
                    SceneCorrectionKind.TakeAway => p.Parked,
                    SceneCorrectionKind.Mark => true,
                    _ => !p.Parked && Vector3.Distance(new Vector3(p.X, p.Y, p.Z), _unshown[i].Stands) < ShownMetres,
                };
                // The answer and the state before the step can come together; the second state after the answer is after it in any case.
                if (!shows && ++_unshown[i].States < 2) continue;
                _told[i] = new WorldCorrection(p.Id, unchecked((byte)(_told[i].Counter + 1)), (byte)_unshown[i].Kind, (byte)_unshown[i].Reason);
                _unshown[i].Waiting = false;
                _fromFrame = frame;
                _repeats = 1 + FramesAfterChange;
            }

            if (send == null || (_repeats == 0 && _lastTold != long.MinValue && now - _lastTold < _tps)) return;
            if (_repeats > 0) _repeats--;
            _lastTold = now;
            if (WorldCorrectionCodec.TryEncode(_fromFrame, _told, _datagram, out int n)) send(_datagram, n);
        }

        private string CorrectionLine(SceneCorrection c, CorrectionOutcome outcome, string why, byte stoppedBy, ObjectPose? got, long decided, long now) => Json(w =>
        {
            w.WriteNumber("ticks", decided);
            w.WriteNumber("answered_ticks", now);
            w.WriteString("corrector", _o.Corrector);
            w.WriteNumber("report", c.ReportNumber);
            w.WriteNumber("id", c.Id);
            w.WriteString("part", NameOf(c.Id));
            w.WriteString("kind", c.Kind.ToString());
            w.WriteString("reason", c.Reason.ToString());
            w.WriteNumber("batch", c.Batch);
            WritePose(w, "asked", PoseOf(c));
            w.WriteString("outcome", outcome.ToString());
            w.WriteString("why", why);
            if (got is ObjectPose p) WritePose(w, "got", p);
            else w.WriteNull("got");
            if (stoppedBy != 0) w.WriteString("stopped_by", NameOf(stoppedBy));
            else w.WriteNull("stopped_by");
        });

        /// <summary>Where the simulation has every present thing, as the live scan's <c>--starts</c> reads it: "as scanned to now", in the scan's frame.</summary>
        private string StartsLine(long sensed, ReadOnlySpan<ObjectPose> things)
        {
            ObjectPose[] at = things.ToArray();
            long time = (long)Math.Round((decimal)(sensed - _shift!.Value) * 1_000_000_000m / _tps);
            return Json(w =>
            {
                w.WriteNumber("time", time);
                w.WriteStartObject("poses");
                foreach (ObjectPose p in at)
                {
                    if (p.Parked || !_partOf.TryGetValue(p.Id, out LiveScanPart part)) continue;
                    double[] r = Rotation(p);
                    w.WriteStartArray(part.Name);
                    double[] now = { p.X, p.Y, p.Z };
                    for (int row = 0; row < 3; row++)
                    {
                        double x = r[3 * row], y = r[3 * row + 1], z = r[3 * row + 2];
                        WriteRow(w, x, y, z, now[row] - (x * part.Home.X + y * part.Home.Y + z * part.Home.Z));
                    }

                    WriteRow(w, 0, 0, 0, 1);
                    w.WriteEndArray();
                }

                w.WriteEndObject();
            });
        }

        private static double[] Rotation(in ObjectPose p)
        {
            double s = 1 / Math.Sqrt((double)p.Qw * p.Qw + (double)p.Qx * p.Qx + (double)p.Qy * p.Qy + (double)p.Qz * p.Qz);
            double w = p.Qw * s, x = p.Qx * s, y = p.Qy * s, z = p.Qz * s;
            return new[]
            {
                1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
                2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
                2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y),
            };
        }

        private static void WriteRow(Utf8JsonWriter w, double a, double b, double c, double d)
        {
            w.WriteStartArray();
            foreach (double v in new[] { a, b, c, d }) w.WriteNumberValue(Math.Round(v, 9));
            w.WriteEndArray();
        }

        private static void WritePose(Utf8JsonWriter w, string name, in ObjectPose p)
        {
            w.WriteStartArray(name); // x y z, then the quaternion w x y z
            foreach (float v in new[] { p.X, p.Y, p.Z, p.Qw, p.Qx, p.Qy, p.Qz }) w.WriteNumberValue(v);
            w.WriteEndArray();
        }

        private static string Json(Action<Utf8JsonWriter> write)
        {
            using var bytes = new MemoryStream();
            using (var w = new Utf8JsonWriter(bytes, new JsonWriterOptions { Encoder = JavaScriptEncoder.UnsafeRelaxedJsonEscaping }))
            {
                w.WriteStartObject();
                write(w);
                w.WriteEndObject();
            }

            return Encoding.UTF8.GetString(bytes.GetBuffer(), 0, (int)bytes.Length);
        }

        private static ObjectPose PoseOf(in SceneCorrection c) => new ObjectPose(c.Id, 0, c.Pose.Position.X, c.Pose.Position.Y, c.Pose.Position.Z,
            c.Pose.Rotation.W, c.Pose.Rotation.X, c.Pose.Rotation.Y, c.Pose.Rotation.Z);

        private static CorrectionOutcome OutcomeOf(PlaceOutcome outcome) => outcome switch
        {
            PlaceOutcome.Applied => CorrectionOutcome.Applied,
            PlaceOutcome.OverlapsObject => CorrectionOutcome.PlaceTaken,
            PlaceOutcome.NothingUnder => CorrectionOutcome.NothingUnder,
            PlaceOutcome.WouldFall => CorrectionOutcome.WouldFall,
            PlaceOutcome.OverlapsArm => CorrectionOutcome.ArmThere,
            PlaceOutcome.ArmTouching => CorrectionOutcome.ArmThere,
            PlaceOutcome.Busy => CorrectionOutcome.Busy,
            _ => CorrectionOutcome.Failed,
        };

        private string NameOf(byte id) => _partOf.TryGetValue(id, out LiveScanPart part) ? part.Name : $"new thing {id}";
        private static string Cut(string sha) => sha.Length > 12 ? sha[..12] : sha;
        private void Say(string text) => _o.Log?.Invoke("[live] " + text);

        private void SayOnce(string what, string text)
        {
            if (_said.Add(what)) Say(text);
        }

        internal static long TicksOf(long nanoseconds, long ticksPerSecond) => (long)Math.Round((decimal)nanoseconds * ticksPerSecond / 1_000_000_000m);

        internal static bool TryNumber(string line, string key, out long value)
        {
            value = 0;
            try
            {
                using JsonDocument document = JsonDocument.Parse(line);
                return document.RootElement.ValueKind == JsonValueKind.Object && document.RootElement.TryGetProperty(key, out JsonElement v) &&
                    v.ValueKind == JsonValueKind.Number && v.TryGetInt64(out value);
            }
            catch (JsonException)
            {
                return false;
            }
        }
    }
}
