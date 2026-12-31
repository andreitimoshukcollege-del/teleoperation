#nullable enable
using System;
using System.Collections.Concurrent;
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
using Teleop.RobotHost.Recon;
using Teleop.RobotHost.World;

namespace Teleop.RobotHost.Live
{
    public sealed class LiveSceneOptions
    {
        public long TicksPerSecond { get; init; }

        /// <summary>The corrector's name, for the log and the records.</summary>
        public string Corrector { get; init; } = "";

        /// <summary><c>--own-changes</c>, for the log and the records.</summary>
        public OwnChanges OwnChanges { get; init; }

        /// <summary><c>--live-scan-sha any</c>: reports of another scan of the same things are taken, by the parts' names.</summary>
        public bool AnyScan { get; init; }

        /// <summary><c>--live-start-after</c>: seconds from the world's first state to a replay's first line.</summary>
        public double StartAfterSeconds { get; init; } = 2;

        /// <summary>The scan's things and the added ones that the simulation holds at most.</summary>
        public int MaxThings { get; init; } = ArmServerWorld.MaxThings;

        /// <summary>A line for one of <see cref="LiveSceneHost.SessionFiles"/>, or null.</summary>
        public Action<string, string>? Record { get; init; }

        /// <summary><c>--live-starts</c>: a line saying where the simulation has the things, for the live scan's search, or null.</summary>
        public Action<string>? Starts { get; init; }

        /// <summary>The running session's folder, for the added things' files; without one they go into a temporary folder.</summary>
        public Func<string?>? Folder { get; init; }

        public Action<string>? Log { get; init; }
    }

    /// <summary>
    /// The live scan corrects the simulated table (docs/adr/0041 sections 9 to 11): the reports and the simulation's states go to Core's
    /// corrector, which decides; its decisions go to the simulation a batch at a time, the answers back to the corrector; what was carried
    /// out is told to the headset (0x94) and every report and every decision is recorded. This class decides nothing about where a thing
    /// is. Main loop only: <see cref="Tick"/> before <see cref="WorldHost.Tick"/>, which calls the rest.
    /// </summary>
    public sealed partial class LiveSceneHost : IWorldFollower, IDisposable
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
        private const byte FirstRevision = 1;

        /// <summary>A finished shape refused so often for its place is not asked for again.</summary>
        private const int ShapeRefusals = 5;
        private const int MaxReportedThings = 256;

        /// <summary>The scan's things and the new ones, for the corrector.</summary>
        private const int MaxThings = ArmServerWorld.MaxThings;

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
        private readonly SortedDictionary<byte, Added> _added = new SortedDictionary<byte, Added>();
        private readonly Dictionary<byte, LiveNewThing> _news = new Dictionary<byte, LiveNewThing>();
        private readonly SortedDictionary<byte, Finishing> _finished = new SortedDictionary<byte, Finishing>();
        private readonly ConcurrentDictionary<ulong, ReconOffer> _files = new ConcurrentDictionary<ulong, ReconOffer>();
        private ExtraPart[] _list = Array.Empty<ExtraPart>();
        private string? _folder, _temporary;
        private uint _listNumber;
        private int _listRepeats;
        private long _lastList = long.MinValue, _lastOrphans = long.MinValue;
        private uint _request, _fromFrame;
        private int _writer, _repeats;
        private long _numberShift, _lastNumber = long.MinValue, _lastTold = long.MinValue, _lastStarts = long.MinValue, _lastSummary;
        private long? _shift;
        private bool _seenState, _startsDue;
        private long _saidReports, _saidDone, _saidRefused;
        /// <summary>Things that a hand moved while a correction of them was open: the headset is told nothing of that correction.</summary>
        private readonly HashSet<byte> _overtaken = new HashSet<byte>();
        private readonly float[] _armWas = new float[256];
        private long _armTold = long.MinValue;

        private sealed class Open
        {
            public uint Request;
            public long Sent;
            public SceneCorrection[] Things = Array.Empty<SceneCorrection>();

            /// <summary>The added thing whose rough shape this puts its finished one in the place of, or 0.</summary>
            public byte Shape;
        }

        /// <summary>A finished shape the live scan has named and the simulation doesn't have yet.</summary>
        private sealed class Finishing
        {
            public LiveNewThing Named = null!;
            public Added? Thing;
            public long Asked = long.MinValue;
            public byte Revision = FirstRevision;
            public int Refusals;

            /// <summary>An answer never came: the simulation may have this shape already.</summary>
            public bool Unanswered;

            /// <summary>The simulation has just got a shape that is turned otherwise than the rough one: no report since then speaks of it. Until one does it is not placed; it can be taken away.</summary>
            public bool Unreported;
        }

        /// <summary>A thing the scan never had, as this host gave it to the simulation (docs/adr/0041 section 11).</summary>
        private sealed class Added
        {
            public NewThingFile File = null!;
            public ReconOffer Offer = null!;

            /// <summary>Its body's middle from the point the reports' poses speak of.</summary>
            public Vector3 Offset;
            public byte Revision = FirstRevision;

            /// <summary>The finished file's sha256, or null for the rough hull.</summary>
            public string? Built;
            public bool InState, Present;

            /// <summary>Of a live scan that ended: nothing reports it any more, so it is taken away.</summary>
            public bool Orphan;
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
            _watch = new CopyWatch(_scene, Shapes(scan), _tps, MaxThings);
            _reader = new LiveReportReader(_parts, _tps, 0, _scanSha);
            _told = new WorldCorrection[MaxThings];
            for (int i = 0; i < _scene.Objects.Length; i++) _told[i] = new WorldCorrection(_scene.Objects[i].Id, 0, 0, 0);
            _unshown = new Shown[_told.Length];
            if (reports is LiveReportFile file && _scanSha != null && file.ScanSha256 is string of && !string.Equals(of, _scanSha, StringComparison.OrdinalIgnoreCase))
            {
                throw new ScanWorldException($"{file.Description} speaks of another scan (sha256 {Cut(of)}) than the one served ({Cut(_scanSha)}): serve that one, " +
                    "or say --live-scan-sha any when it is the same scan with other blocks");
            }

            world.Follower = this;
            Say($"corrector '{options.Corrector}', own changes: {NameOf(options.OwnChanges)}, reports from {reports.Description}" + (options.AnyScan ? "; of ANY scan, matched by the parts' names (--live-scan-sha any): for replays only" : ""));
        }

        /// <summary>Told the robot's joints of every report, or null.</summary>
        public RobotFollower? Follower { get; set; }

        public long Reports { get; private set; }
        public long BadLines { get; private set; }

        /// <summary>Things corrected, and things whose correction was refused or failed.</summary>
        public long Done { get; private set; }
        public long Refused { get; private set; }

        /// <summary>Decisions of a kind that nothing carries out yet: a grasp to let go. A corrector asks again and again.</summary>
        public long NotBuilt { get; private set; }

        /// <summary>An added thing's file by its key, for the scan server's thread. Every file of this run stays.</summary>
        public ReconOffer? FileOf(ulong key) => _files.TryGetValue(key, out ReconOffer? file) ? file : null;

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
            Action<string, string> record, Action<string> log, Func<string?>? folder = null)
        {
            string from = a.LiveReports!;
            ISceneCorrector corrector = Registries.SceneCorrectors[a.Corrector!](new SceneCorrectorConfig(ticksPerSecond, MaxThings, a.CommandDelayMs / 1000,
                SceneCorrectorConfig.Default(ticksPerSecond, MaxThings).MarginSeconds, Shapes(scan).Up, a.OwnChanges));
            try
            {
                ILiveReports reports = from.StartsWith(LiveReportSocket.Prefix, StringComparison.Ordinal)
                    ? new LiveReportSocket(from[LiveReportSocket.Prefix.Length..], now, log)
                    : new LiveReportFile(from, ticksPerSecond);
                LineFile? starts = a.LiveStartsPath != null ? new LineFile(a.LiveStartsPath, log) : null;
                return new LiveSceneHost(world, scan, backend, corrector, reports, new LiveSceneOptions
                {
                    TicksPerSecond = ticksPerSecond, Corrector = a.Corrector!, OwnChanges = a.OwnChanges, AnyScan = a.LiveAnyScan, StartAfterSeconds = a.LiveStartAfterSeconds,
                    Record = record, Starts = starts != null ? starts.Write : null, Log = log, Folder = folder,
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
                if (open.Shape != 0) SettleShape(open.Shape, outcome, outcome.ToString());
                Settle(open.Things, OutcomeOf(outcome), outcome.ToString(), thing, _stands.AsSpan(0, count), open.Sent, now);
            }

            for (int i = _open.Count - 1; i >= 0; i--)
            {
                Open open = _open[i];
                if (now - open.Sent <= (long)(AnswerSeconds * _tps)) continue;
                _open.RemoveAt(i);
                SayOnce("silent", "the simulation did not answer a correction: a bridge older than this RobotHost never does");
                if (open.Shape != 0) SettleShape(open.Shape, null, "no answer from the simulation");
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
                // The simulation runs on when RobotHost restarts: its numbers of added things are used up.
                int used = LiveReportReader.FirstNewNumber - 1;
                foreach (ref readonly ObjectPose p in things) used = Math.Max(used, p.Id);
                _reader = new LiveReportReader(_parts, _tps, 0, _scanSha, used + 1);
            }

            SeeAdded(now, things);

            ReadOnlySpan<CopyThing> copy = _watch.See(sensedTicks, things);
            SeeCopy(copy);
            _corrector.ObserveCopy(sensedTicks, copy);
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

            ExchangeShapes(now, things);
            Show(now, frame, things, send);
            StepOutlines(now);
            TellAdded(now, send);
            if (_o.Starts != null && _shift != null && (_startsDue || _lastStarts == long.MinValue || now - _lastStarts >= _tps))
            {
                _startsDue = false;
                _lastStarts = now;
                _o.Starts(StartsLine(sensedTicks, things));
            }
        }

        /// <summary>The arm, at each new measurement: a place it stood in may be free once a joint has moved by a tenth (rad, or of the gripper's way).</summary>
        public void OnArm(long now, ReadOnlySpan<JointSample> joints)
        {
            if (_armTold != long.MinValue && now - _armTold < _tps) return;
            bool moved = false;
            foreach (ref readonly JointSample j in joints) moved |= Math.Abs(j.Value - _armWas[j.MotorId]) > 0.1f;
            if (!moved) return;
            foreach (ref readonly JointSample j in joints) _armWas[j.MotorId] = j.Value;
            _armTold = now;
            _corrector.ObserveArmMoved(now);
        }

        public void OnReset(long now)
        {
            _watch.Reset();
            EndMarks();
            _corrector.Reset(now); // first: what comes back after it belongs to the time before
            foreach (Open open in _open)
            {
                Settle(open.Things, CorrectionOutcome.Failed, "the table was reset", 0, default, open.Sent, now);
                if (open.Shape != 0) SettleShape(open.Shape, null, "the table was reset");
            }

            _open.Clear();
            Array.Clear(_unshown, 0, _unshown.Length);
            _startsDue = true;
            Say("everything was put back to where the real thing was last known to be");
        }

        public void OnHand(int index, long now)
        {
            _watch.OnHand(index, now);
            _unshown[index].Waiting = false; // where the hand puts it is what the headset shows
            byte id = _scene.Objects[index].Id;
            if (_open.Exists(o => Array.Exists(o.Things, c => c.Id == id))) _overtaken.Add(id);
        }

        public bool IsCorrecting(byte id)
        {
            foreach (Open open in _open)
            {
                if (open.Shape == id) return true;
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
                    _reader = new LiveReportReader(_parts, _tps, 0, _scanSha, _reader.NextNewNumber);
                    foreach (Added thing in _added.Values) thing.Orphan = true;
                    _news.Clear();
                    _outlines.Clear();
                    _finished.Clear();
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

            foreach (LiveNewThing thing in read.New)
            {
                if (!_news.ContainsKey(thing.Id)) _corrector.ObserveShape(thing.Id, now);
                _news[thing.Id] = thing;
            }

            foreach (LiveNewThing thing in read.Finished)
            {
                if (_finished.TryGetValue(thing.Id, out Finishing? known) && known.Named.BuiltSha256 == thing.BuiltSha256) continue;
                byte revision = known?.Revision ?? FirstRevision;
                _finished[thing.Id] = new Finishing { Named = thing, Revision = revision };
                _corrector.ObserveShape(thing.Id, now);
            }

            if (_reader.Unlisted > 0) SayOnce("unlisted", "the live scan made two things of one new thing: the second, which it never listed as new, is left out");
            if (_reader.LeftOut > 0) SayOnce("numbers", $"no number is left for another new thing ({LiveReportReader.LastNewNumber} was the last): it is left out");
            InTheBodysTurn(read);
            HearOutlines(read, now);
            _shift = shift;
            long number = r.Number + _numberShift;
            _lastNumber = Math.Max(_lastNumber, number);
            Reports++;
            _o.Record?.Invoke(ReportsFile, string.Create(CultureInfo.InvariantCulture,
                $"{{\"arrived_ticks\":{line.ArrivedTicks},\"shift_ticks\":{shift.Value},\"report\":{number},\"own_changes\":\"{NameOf(_o.OwnChanges)}\",{line.Text.TrimStart()[1..]}"));
            if (read.Joints.Length > 0) Follower?.HeardRobot(picture, read.Joints);
            HeardReport(picture, line.ArrivedTicks, r.Person, read.Things);
            _newestThings = read.Things;
            _corrector.ObserveReport(new SceneReport(number, picture, line.ArrivedTicks, r.Person), read.Things, read.OtherPoses, read.CouldBe);
        }

        /// <summary>
        /// A new thing that was moved and turned before it was finished has a finished mesh turned otherwise than the rough one. Until the
        /// simulation has the finished shape, its body still has the rough one's turn: the finished thing's poses are told in that.
        /// </summary>
        private void InTheBodysTurn(LiveReport read)
        {
            for (int i = 0; i < read.Things.Length; i++)
            {
                ReportedThing t = read.Things[i];
                if (t.State != ReportedThingState.New || !_finished.TryGetValue(t.Id, out Finishing? f)) continue;
                f.Unreported = false;
                Quaternion turn = f.Named.Turn;
                if (turn == Quaternion.Identity || (_added.TryGetValue(t.Id, out Added? a) && a.Built == f.Named.BuiltSha256)) continue;
                if (Array.Exists(read.New, n => n.Id == t.Id)) continue; // still told as a rough shape
                for (int o = t.OtherStart; o < t.OtherStart + t.OtherCount; o++)
                {
                    read.OtherPoses[o] = new Pose(read.OtherPoses[o].Position, Quaternion.Normalize(read.OtherPoses[o].Rotation * turn));
                }

                read.Things[i] = new ReportedThing(t.Id, t.State, new Pose(t.Pose.Position, Quaternion.Normalize(t.Pose.Rotation * turn)), t.ErrorMetres, t.ErrorRadians,
                    Vector3.Transform(t.FreeAxis, Quaternion.Conjugate(turn)), t.Seen, t.Moving, t.OtherStart, t.OtherCount, t.CouldBeStart, t.CouldBeCount);
            }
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
            if (batch.Length == 1 && batch[0].Kind == SceneCorrectionKind.Add && !IsThere(batch[0].Id))
            {
                (CorrectionOutcome Outcome, string Why)? refused = AddThing(batch, now);
                if (refused != null) Settle(batch, refused.Value.Outcome, refused.Value.Why, 0, default, now, now);
                return;
            }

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
                            : c.Kind == SceneCorrectionKind.BringBack || (c.Kind == SceneCorrectionKind.Add && !_added[c.Id].Present) ? PlaceCause.BringBack
                            : c.Reason == SceneCorrectionReason.KeptAlong ? PlaceCause.KeptAlong
                            : PlaceCause.Correction;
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
            if (c.Kind == SceneCorrectionKind.Add && !IsThere(c.Id)) return (CorrectionOutcome.Failed, "a new thing comes alone, not in a batch");
            if (c.Kind == SceneCorrectionKind.LetGo)
            {
                SayOnce("let-go", "the arm should let go of a thing in the simulation; that is not built yet");
                return (CorrectionOutcome.Failed, "not built yet");
            }

            if (_watch.SlotOf(c.Id) < 0) return (CorrectionOutcome.Failed, "no movable thing of this scan");
            if (_world.IsEdited(c.Id)) return (CorrectionOutcome.Busy, "the headset is moving it");
            if (c.Kind != SceneCorrectionKind.TakeAway && _finished.TryGetValue(c.Id, out Finishing? f) && f.Unreported) return (CorrectionOutcome.Busy, "it has just got its finished shape");
            return IsCorrecting(c.Id) ? (CorrectionOutcome.Busy, "a correction of it is under way") : null;
        }

        private bool IsThere(byte id) => _added.TryGetValue(id, out Added? thing) && thing.InState;

        /// <summary>A new thing: its hull as a file, and the simulation asked to build it. Null: asked.</summary>
        private (CorrectionOutcome, string)? AddThing(SceneCorrection[] batch, long now)
        {
            SceneCorrection c = batch[0];
            if (_world.IsEdited(c.Id)) return (CorrectionOutcome.Busy, "the table is being reset");
            if (IsCorrecting(c.Id)) return (CorrectionOutcome.Busy, "a correction of it is under way");
            if (!_news.TryGetValue(c.Id, out LiveNewThing? seen)) return (CorrectionOutcome.Failed, "no report gave its shape");
            if (_watch.SlotOf(c.Id) < 0 && _watch.Count >= _o.MaxThings)
            {
                SayOnce("full", $"the simulation holds {_o.MaxThings} things at most: a further new thing is refused");
                return (CorrectionOutcome.Failed, $"the simulation is full ({_o.MaxThings} things)");
            }

            string path;
            Added thing;
            try
            {
                var file = NewThingFile.Rough(NameOf(c.Id), seen.TurnedBack(seen.Hull), DateTimeOffset.UtcNow.ToUnixTimeMilliseconds(), seen.TurnedBack(seen.Points), seen.Colours);
                thing = new Added { File = file, Offer = ReconOffer.Unchecked(file.Bytes, NameOf(c.Id)), Offset = file.Middle - seen.Place };
                path = WriteFile(c.Id, thing);
            }
            catch (Exception e) when (e is FormatException || e is IOException || e is UnauthorizedAccessException)
            {
                SayOnce("add", $"new thing {c.Id} got no file: {e.Message}");
                return (CorrectionOutcome.Failed, $"no file for it: {e.Message}");
            }

            _added[c.Id] = thing;
            _files[thing.Offer.Key] = thing.Offer;
            _watch.Set(c.Id, new[] { thing.File.Hull }, thing.Offset);
            int slot = _watch.SlotOf(c.Id);
            _told[slot] = new WorldCorrection(c.Id, _told[slot].Counter, _told[slot].Kind, _told[slot].Reason);
            if (!_backend.AddThing(_request + 1, FirstRevision, PoseOf(c), thing.Offer.Sha256, path, now))
            {
                return (CorrectionOutcome.Failed, "its file's path is too long for the simulation's message");
            }

            _open.Add(new Open { Request = ++_request, Sent = now, Things = batch });
            return null;
        }

        /// <summary>
        /// The finished shapes for the rough ones (docs/adr/0041 section 11). The two have different middles, so the body's pose changes: the
        /// point the reports speak of stays where the simulation has it, and the finished shape stands round it as it was scanned. It was
        /// scanned as the thing stood then, which may be turned from how the rough shape was first seen: the body's turn changes by that. The
        /// simulation refuses while the thing moves or is touched; it is asked again each second then.
        /// </summary>
        private void ExchangeShapes(long now, ReadOnlySpan<ObjectPose> things)
        {
            if (_finished.Count == 0) return;
            foreach (ref readonly ObjectPose p in things)
            {
                if (p.Parked || !_finished.TryGetValue(p.Id, out Finishing? next) || !_added.TryGetValue(p.Id, out Added? rough) || rough.Orphan) continue;
                if (rough.Built == next.Named.BuiltSha256 || next.Refusals >= ShapeRefusals || (next.Asked != long.MinValue && now - next.Asked < _tps)) continue;
                if (IsCorrecting(p.Id) || _world.IsEdited(p.Id)) continue;
                next.Asked = now;
                string path;
                try
                {
                    if (next.Thing == null)
                    {
                        NewThingFile file = NewThingFile.Finished(File.ReadAllBytes(Path.Combine(_reports.Folder ?? "", next.Named.BuiltFile!)), next.Named.BuiltSha256!);
                        next.Thing = new Added { File = file, Offer = ReconOffer.Unchecked(file.Bytes, NameOf(p.Id)), Offset = file.Middle - next.Named.Home, Built = next.Named.BuiltSha256 };
                    }

                    next.Thing.Revision = ++next.Revision;
                    path = WriteFile(p.Id, next.Thing);
                }
                catch (Exception e) when (e is FormatException || e is IOException || e is UnauthorizedAccessException || e is ArgumentException)
                {
                    next.Refusals = ShapeRefusals;
                    Say($"the finished shape of new thing {p.Id} cannot be used, the rough one stays: {e.Message}");
                    continue;
                }

                var old = new Quaternion(p.Qx, p.Qy, p.Qz, p.Qw);
                Quaternion turn = next.Named.Turn == Quaternion.Identity ? old : Quaternion.Normalize(old * Quaternion.Conjugate(next.Named.Turn));
                Vector3 at = new Vector3(p.X, p.Y, p.Z) - Vector3.Transform(rough.Offset, old) + Vector3.Transform(next.Thing.Offset, turn);
                if (!_backend.AddThing(_request + 1, next.Revision, new ObjectPose(p.Id, 0, at.X, at.Y, at.Z, turn.W, turn.X, turn.Y, turn.Z), next.Thing.Offer.Sha256, path, now))
                {
                    next.Refusals = ShapeRefusals;
                    Say($"the finished shape of new thing {p.Id} cannot be used, the rough one stays: its file's path is too long for the simulation's message");
                    continue;
                }

                _open.Add(new Open { Request = ++_request, Sent = now, Shape = p.Id });
            }
        }

        /// <summary>The simulation's answer to a finished shape; null: none came.</summary>
        private void SettleShape(byte id, PlaceOutcome? outcome, string why)
        {
            if (!_finished.TryGetValue(id, out Finishing? next) || next.Thing == null || !_added.TryGetValue(id, out Added? rough)) return;
            // It refuses a revision that it has: then the answer was lost, not the shape, and the thing must not be shifted a second time.
            if (outcome == PlaceOutcome.Applied || (outcome == PlaceOutcome.NotMovable && next.Unanswered))
            {
                (next.Thing.InState, next.Thing.Present) = (rough.InState, rough.Present);
                _added[id] = next.Thing;
                next.Unreported = next.Named.Turn != Quaternion.Identity;
                _files[next.Thing.Offer.Key] = next.Thing.Offer;
                _watch.Set(id, new[] { next.Thing.File.Hull }, next.Thing.Offset);
                _startsDue = true;
                Say($"new thing {id} has its finished shape");
                return;
            }

            next.Revision--; // the next question has the same number
            next.Unanswered |= outcome == null;
            // One that moves or is touched comes to rest again; what else is in the way may stay for good.
            if (outcome is PlaceOutcome.Busy or PlaceOutcome.ArmTouching or PlaceOutcome.OverlapsArm) return;
            if (++next.Refusals == ShapeRefusals) Say($"the simulation did not take the finished shape of new thing {id} ({why}), {ShapeRefusals} times: the rough one stays");
        }

        private string WriteFile(byte id, Added thing)
        {
            string folder = _folder ?? (_temporary ??= Directory.CreateTempSubdirectory("teleop-new-things-").FullName);
            string path = Path.GetFullPath(Path.Combine(folder, $"new-{id}-{thing.Revision}.tscan"));
            File.WriteAllBytes(path, thing.File.Bytes);
            return path;
        }

        /// <summary>What of the added things this state has; the files into a new session's folder; the ones nobody reports any more away.</summary>
        private void SeeAdded(long now, ReadOnlySpan<ObjectPose> things)
        {
            string? folder = _o.Folder?.Invoke();
            if (folder != _folder)
            {
                _folder = folder;
                try
                {
                    if (folder != null) foreach (KeyValuePair<byte, Added> a in _added) WriteFile(a.Key, a.Value);
                }
                catch (Exception e) when (e is IOException || e is UnauthorizedAccessException)
                {
                    SayOnce("folder", $"the added things' files are not in the session's folder: {e.Message}");
                }
            }

            if (_added.Count == 0) return;
            foreach (Added a in _added.Values) a.InState = a.Present = false;
            foreach (ref readonly ObjectPose p in things)
            {
                if (_added.TryGetValue(p.Id, out Added? a)) (a.InState, a.Present) = (true, !p.Parked);
            }

            if (_lastOrphans != long.MinValue && now - _lastOrphans < _tps) return;
            _lastOrphans = now;
            foreach (ref readonly ObjectPose p in things)
            {
                if (p.Parked || !_added.TryGetValue(p.Id, out Added? a) || !a.Orphan || IsCorrecting(p.Id) || _world.IsEdited(p.Id)) continue;
                _entries[0] = new CorrectEntry(PlaceCause.TakeAway, p);
                _open.Add(new Open { Request = ++_request, Sent = now }); // no decision of the corrector: nothing to settle
                _backend.Correct(_request, _entries.AsSpan(0, 1), now);
                Say($"{NameOf(p.Id)} is of the live scan before: taken away");
            }
        }

        /// <summary>The added things' shapes to the headset (0x97): on a change three times, and once a second.</summary>
        private void TellAdded(long now, Action<byte[], int>? send)
        {
            var list = new List<ExtraPart>();
            foreach (KeyValuePair<byte, Added> a in _added)
            {
                if (a.Value.InState || Listed(a.Key)) list.Add(new ExtraPart(a.Key, a.Value.Revision, a.Value.Present, (uint)a.Value.File.Bytes.Length, a.Value.Offer.Sha256));
            }

            ListOutlines(list);
            if (!list.ToArray().AsSpan().SequenceEqual(_list))
            {
                _list = list.ToArray();
                _listNumber++;
                _listRepeats = FramesAfterChange;
            }

            if (send == null || _list.Length == 0 || (_listRepeats == 0 && now - _lastList < _tps)) return;
            if (_listRepeats > 0) _listRepeats--;
            _lastList = now;
            // More than one message holds: several with one list number. Every entry stands for itself.
            for (int from = 0; from < _list.Length; from += ExtraPartsCodec.MaxParts)
            {
                ReadOnlySpan<ExtraPart> part = _list.AsSpan(from, Math.Min(ExtraPartsCodec.MaxParts, _list.Length - from));
                if (ExtraPartsCodec.TryEncode(_listNumber, part, _datagram, out int n)) send(_datagram, n);
            }
        }

        private bool Listed(byte id) => Array.Exists(_list, p => p.Id == id);

        private void Settle(SceneCorrection[] batch, CorrectionOutcome outcome, string why, byte stoppedBy, ReadOnlySpan<ObjectPose> stands, long decided, long now)
        {
            foreach (SceneCorrection c in batch)
            {
                bool overtaken = _overtaken.Remove(c.Id);
                ObjectPose? got = null;
                foreach (ref readonly ObjectPose p in stands)
                {
                    if (p.Id == c.Id) got = p;
                }

                if (outcome == CorrectionOutcome.Applied)
                {
                    Done++;
                    _startsDue = true;
                    int index = _watch.SlotOf(c.Id);
                    if (index >= 0) RealPlaceIs(index, c);
                    if (c.Kind == SceneCorrectionKind.Mark) OnMark(c);
                    else if (c.Kind != SceneCorrectionKind.LetGo) EndMark(index);
                    if (index >= 0 && !overtaken)
                    {
                        ObjectPose at = got ?? PoseOf(c);
                        _unshown[index] = new Shown { Waiting = true, Kind = c.Kind, Reason = c.Reason, Stands = new Vector3(at.X, at.Y, at.Z) };
                    }
                }
                else if (c.Kind == SceneCorrectionKind.LetGo) NotBuilt++;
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
                int i = _watch.SlotOf(p.Id);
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
            for (int from = 0; from < _watch.Count; from += WorldScene.MaxObjects)
            {
                ReadOnlySpan<WorldCorrection> part = _told.AsSpan(from, Math.Min(WorldScene.MaxObjects, _watch.Count - from));
                if (WorldCorrectionCodec.TryEncode(_fromFrame, part, _datagram, out int n)) send(_datagram, n);
            }
        }

        private string CorrectionLine(SceneCorrection c, CorrectionOutcome outcome, string why, byte stoppedBy, ObjectPose? got, long decided, long now) => Json(w =>
        {
            w.WriteNumber("ticks", decided);
            w.WriteNumber("answered_ticks", now);
            w.WriteString("corrector", _o.Corrector);
            w.WriteString("own_changes", NameOf(_o.OwnChanges));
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

        /// <summary>Where the thing's body has to stand: an added thing's middle is not the point its reports speak of.</summary>
        private ObjectPose PoseOf(in SceneCorrection c)
        {
            Vector3 at = c.Pose.Position;
            if (_added.TryGetValue(c.Id, out Added? thing)) at += Vector3.Transform(thing.Offset, c.Pose.Rotation);
            return new ObjectPose(c.Id, 0, at.X, at.Y, at.Z, c.Pose.Rotation.W, c.Pose.Rotation.X, c.Pose.Rotation.Y, c.Pose.Rotation.Z);
        }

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

        /// <summary>The words of <c>--own-changes</c>.</summary>
        internal static string NameOf(OwnChanges own) => own == OwnChanges.KeepUntilRealMoves ? "keep-until-real-moves" : "set-back-to-real";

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
