using System.Globalization;
using System.Net.Sockets;
using System.Numerics;
using System.Text.Json;
using Teleop.Core.Contracts;
using Teleop.Core.Correction;
using Teleop.Core.Reconstruction;
using Teleop.Core.Registry;
using Teleop.Core.Time;
using Teleop.Core.Types;
using Teleop.RobotArm.Operator;
using Teleop.RobotArm.Types;
using Teleop.RobotArm.Wire;
using Teleop.RobotArm.World;
using Teleop.RobotHost.ArmServer;
using Teleop.RobotHost.Live;
using Teleop.RobotHost.Tests.Relay;
using Teleop.RobotHost.World;
using Xunit;

namespace Teleop.RobotHost.Tests.Live
{
    /// <summary>The live scan's reports correct the simulated table (docs/adr/0041 section 9), against a simulation made up here.</summary>
    public sealed partial class LiveSceneHostTests : IDisposable
    {
        private const long Tps = 1_000_000;
        private const byte Crate = 2, Crane = 3;
        private const long FirstReportNs = 5_000_000_000_000;
        private static readonly string GoldenPath = Path.Combine(AppContext.BaseDirectory, "testdata", "recon", "scan-physics.tscan");
        private static readonly string Sha = Convert.ToHexString(ScanWorldFile.Load(GoldenPath, "jetrover").Sha256).ToLowerInvariant();
        private readonly string _dir = Directory.CreateTempSubdirectory("live-scene").FullName;

        public void Dispose() => Directory.Delete(_dir, recursive: true);

        // --- the reports

        private static string Row(double a, double b, double c, double d) => string.Create(CultureInfo.InvariantCulture, $"[{a},{b},{c},{d}]");
        private static string Shift(double x, double y = 0) => $"[{Row(1, 0, 0, x)},{Row(0, 1, 0, y)},{Row(0, 0, 1, 0)},{Row(0, 0, 0, 1)}]";

        private static string Thing(string part, string state, string? pose) =>
            $"{{\"part\":\"{part}\",\"state\":\"{state}\",\"pose\":{pose ?? "null"},\"error_mm\":{(pose == null ? "null" : "2.0")}," +
            $"\"error_deg\":{(pose == null ? "null" : "1.0")},\"seen\":0.5,\"moving\":false}}";

        /// <summary>Report <paramref name="n"/>, <paramref name="ms"/> after the first one, of a picture taken 100 ms before it was written.</summary>
        private static string Report(int n, double ms, string things, string? sha = null, long at = FirstReportNs, string news = "")
        {
            long time = at + (long)(ms * 1e6);
            return $"{{\"format\":\"teleop-live-scan\",\"version\":1,\"scan_sha256\":\"{sha ?? Sha}\",\"n\":{n},\"picture_time\":{time - 100_000_000}," +
                $"\"picture_time_local\":{time - 100_000_000},\"person\":false,\"picture_age_ms\":{{\"left\":100.0,\"right\":100.0}},\"report_time\":{time}," +
                $"\"things\":[{things}],\"new\":[{news}]}}";
        }

        private string Write(params string[] lines)
        {
            string path = Path.Combine(_dir, "live-in.jsonl");
            File.WriteAllLines(path, lines);
            return path;
        }

        // --- a simulation

        private sealed class Simulation : IWorldBackend, ICorrectionBackend
        {
            public readonly List<ObjectPose> Things = new();
            public readonly List<(uint Request, PlaceCause Cause, ObjectPose Pose)> Placed = new();
            public readonly List<(uint Request, CorrectEntry[] Entries)> Corrected = new();
            public PlaceOutcome Answer = PlaceOutcome.Applied;
            public byte StoppedBy;
            public bool Silent;

            /// <summary>The answers to corrections are on their way and don't arrive.</summary>
            public bool Hold;
            private readonly Dictionary<byte, ObjectPose> _homes = new();
            public byte[] Sha = Array.Empty<byte>();
            private readonly Queue<(uint, PlaceOutcome, ObjectPose)> _placed = new();
            private readonly Queue<(uint, PlaceOutcome, byte, ObjectPose[])> _corrected = new();
            private long _state;
            private bool _fresh;
            private byte _revision; // of the one added thing

            public bool HasWorld => true;
            public ReadOnlySpan<byte> SceneSha256 => Sha;
            public bool Physics => true;

            public void Step(long now)
            {
                _state = now;
                _fresh = true;
            }

            public void Set(in ObjectPose pose)
            {
                byte id = pose.Id;
                _homes.TryAdd(id, Things.Find(t => t.Id == id));
                Things[Things.FindIndex(t => t.Id == id)] = pose;
            }

            public void Place(uint request, PlaceCause cause, in ObjectPose pose, long hostTicks)
            {
                Placed.Add((request, cause, pose));
                if (pose.Id != 0) Set(pose);
                else
                {
                    for (int i = 0; i < Things.Count; i++)
                    {
                        if (!Things[i].Parked && _homes.TryGetValue(Things[i].Id, out ObjectPose home)) Things[i] = home;
                    }
                }

                _placed.Enqueue((request, PlaceOutcome.Applied, pose));
            }

            public bool TryTakeSnapshot(Span<ObjectPose> poses, out int count, out long sensedTicks, out uint revision)
            {
                (count, sensedTicks, revision) = (0, _state, 1);
                if (!_fresh) return false;
                _fresh = false;
                foreach (ObjectPose p in Things) poses[count++] = p;
                return true;
            }

            public bool TryTakePlaced(out uint request, out PlaceOutcome outcome, out ObjectPose pose)
            {
                bool any = _placed.TryDequeue(out (uint, PlaceOutcome, ObjectPose) a);
                (request, outcome, pose) = a;
                return any;
            }

            public readonly List<(uint Request, byte Revision, ObjectPose Pose, byte[] Sha, string Path)> Added = new();

            public bool AddThing(uint request, byte revision, in ObjectPose pose, ReadOnlySpan<byte> sha256, string path, long hostTicks)
            {
                Added.Add((request, revision, pose, sha256.ToArray(), path));
                Assert.Equal(sha256.ToArray(), System.Security.Cryptography.SHA256.HashData(File.ReadAllBytes(path)));
                byte id = pose.Id;
                int had = Things.FindIndex(t => t.Id == id);
                if (had >= 0 && revision <= _revision)
                {
                    _corrected.Enqueue((request, PlaceOutcome.NotMovable, id, Array.Empty<ObjectPose>())); // as the bridge: it has that shape
                    return true;
                }

                if (Answer == PlaceOutcome.Applied) _revision = revision;
                if (Answer == PlaceOutcome.Applied && had < 0) Things.Add(pose);
                else if (Answer == PlaceOutcome.Applied) Things[had] = pose; // its next shape
                if (Silent) return true;
                _corrected.Enqueue((request, Answer, 0, Answer == PlaceOutcome.Applied ? new[] { pose } : Array.Empty<ObjectPose>()));
                return true;
            }

            public void Correct(uint request, ReadOnlySpan<CorrectEntry> entries, long hostTicks)
            {
                Corrected.Add((request, entries.ToArray()));
                if (Silent) return;
                if (Answer != PlaceOutcome.Applied)
                {
                    _corrected.Enqueue((request, Answer, StoppedBy, Array.Empty<ObjectPose>()));
                    return;
                }

                var stands = new List<ObjectPose>();
                foreach (CorrectEntry e in entries)
                {
                    byte flags = e.Cause == PlaceCause.TakeAway ? ObjectPose.FlagParked : (byte)0;
                    var at = new ObjectPose(e.Pose.Id, flags, e.Pose.X, e.Pose.Y, e.Pose.Z, e.Pose.Qw, e.Pose.Qx, e.Pose.Qy, e.Pose.Qz);
                    Set(at);
                    if (e.Cause is PlaceCause.Correction or PlaceCause.BringBack) _homes[at.Id] = at;
                    stands.Add(at);
                }

                _corrected.Enqueue((request, PlaceOutcome.Applied, 0, stands.ToArray()));
            }

            public bool TryTakeCorrected(out uint request, out PlaceOutcome outcome, out byte thing, Span<ObjectPose> stands, out int count)
            {
                (uint, PlaceOutcome, byte, ObjectPose[]? Stands) a = default;
                bool any = !Hold && _corrected.TryDequeue(out a);
                (request, outcome, thing, _) = a;
                count = a.Stands?.Length ?? 0;
                a.Stands.AsSpan().CopyTo(stands);
                return any;
            }
        }

        /// <summary>Snap, but it believes only pictures taken after the thing last moved in the simulation.</summary>
        private sealed class AfterTheLastChange : ISceneCorrector
        {
            private readonly SnapSceneCorrector _snap;
            private readonly Dictionary<byte, (Pose Pose, long Since)> _seen = new();
            public readonly List<(SceneCorrection Correction, CorrectionOutcome Outcome)> Outcomes = new();
            public int Resets;

            public AfterTheLastChange() => _snap = new SnapSceneCorrector(SceneCorrectorConfig.Default(Tps, 64));

            public void ObserveCopy(long sensedTicks, ReadOnlySpan<CopyThing> things)
            {
                foreach (CopyThing t in things)
                {
                    if (!_seen.TryGetValue(t.Id, out (Pose Pose, long Since) s) || (s.Pose.Position - t.Pose.Position).Length() > 1e-4f) _seen[t.Id] = (t.Pose, sensedTicks);
                }

                _snap.ObserveCopy(sensedTicks, things);
            }

            public void ObserveReport(in SceneReport report, ReadOnlySpan<ReportedThing> things, ReadOnlySpan<Pose> otherPoses, ReadOnlySpan<byte> couldBe)
            {
                var believed = new List<ReportedThing>();
                foreach (ReportedThing t in things)
                {
                    if (_seen.TryGetValue(t.Id, out (Pose, long Since) s) && report.PictureTicks > s.Since) believed.Add(t);
                }

                _snap.ObserveReport(report, believed.ToArray(), otherPoses, couldBe);
            }

            public bool TryDecide(long nowTicks, Span<SceneCorrection> output, out int count) => _snap.TryDecide(nowTicks, output, out count);

            public void ObserveOutcome(in SceneCorrection correction, CorrectionOutcome outcome, long nowTicks)
            {
                Outcomes.Add((correction, outcome));
                _snap.ObserveOutcome(correction, outcome, nowTicks);
            }

            public void ObserveArmMoved(long nowTicks) => _snap.ObserveArmMoved(nowTicks);
            public void ObserveShape(byte id, long nowTicks) => _snap.ObserveShape(id, nowTicks);

            public void Reset(long nowTicks)
            {
                Resets++;
                _snap.Reset(nowTicks);
            }
        }

        private sealed class Rig
        {
            public readonly ScanWorldFile Scan = ScanWorldFile.Load(GoldenPath, "jetrover");
            public readonly Simulation Sim = new();
            public readonly List<(long At, byte[] Bytes)> Sent = new();
            public readonly List<string> Log = new();
            public readonly List<string> Records = new();
            public readonly List<string> Starts = new();
            public readonly Dictionary<string, List<string>> Files = LiveSceneHost.SessionFiles.ToDictionary(f => f, _ => new List<string>());
            public readonly WorldHost World;
            public readonly LiveSceneHost Live;
            public long Now;

            public Rig(ILiveReports reports, ISceneCorrector? corrector = null, bool any = false, long now = 0, int maxThings = 64, OwnChanges own = OwnChanges.SetBackToReal)
            {
                Now = now;
                Sim.Sha = Scan.Sha256;
                foreach (SceneObject o in Scan.Scene.Objects) Sim.Things.Add(ObjectPose.Of(o.Id, 0, o.Nominal));
                World = new WorldHost(Scan.Scene, Scan.Sha256, Sim, Tps, 0, Records.Add);
                Live = new LiveSceneHost(World, Scan, Sim, corrector ?? Registries.SceneCorrectors["snap"](SceneCorrectorConfig.Default(Tps, 64)), reports, new LiveSceneOptions
                {
                    TicksPerSecond = Tps, Corrector = "test", AnyScan = any, StartAfterSeconds = 0.5, MaxThings = maxThings, OwnChanges = own,
                    Record = (file, line) => Files[file].Add(line), Starts = Starts.Add, Log = Log.Add,
                });
            }

            public ObjectPose Home(byte id) => ObjectPose.Of(id, 0, Scan.Scene.Objects[Scan.Scene.IndexOf(id)].Nominal);

            public void Run(double ms, bool motionOff = false)
            {
                for (double t = 0; t < ms; t += 30)
                {
                    Now += 30 * Tps / 1000;
                    Sim.Step(Now);
                    Live.Tick(Now);
                    World.Tick(Now, true, motionOff, (b, n) => Sent.Add((Now, b.AsSpan(0, n).ToArray())));
                }
            }

            public JsonElement[] Decisions => Files[LiveSceneHost.CorrectionsFile].Select(l => JsonDocument.Parse(l).RootElement).ToArray();

            public List<(long At, uint Frame, WorldCorrection[] Things)> Told()
            {
                var told = new List<(long, uint, WorldCorrection[])>();
                foreach ((long at, byte[] bytes) in Sent)
                {
                    var things = new WorldCorrection[WorldCorrectionCodec.MaxThings];
                    if (WorldCorrectionCodec.TryDecode(bytes, out uint frame, things, out int n)) told.Add((at, frame, things[..n]));
                }

                return told;
            }
        }

        private Rig FromFile(params string[] lines) => new Rig(new LiveReportFile(Write(lines), Tps));

        /// <summary>The headset's own side of the joint port, fed with every datagram this RobotHost sends: what a person sees of the table.</summary>
        private sealed partial class Headset
        {
            public readonly ScanWorldPoses Table = new ScanWorldPoses();
            private readonly JointPortSideChannels _side;
            public WorldState World => _side.World!;
            private readonly Rig _rig;
            private int _heard;

            public Headset(Rig rig)
            {
                _rig = rig;
                _side = new JointPortSideChannels(new NoSocket(), new ManualClock(Tps), new WorldState(rig.Scan.Scene, new byte[32]));
                static ReconScanPart Part(string name, RigidTransform at)
                {
                    var middle = new Vector3((float)at.X, (float)at.Y, (float)at.Z);
                    return new ReconScanPart(name, name, ReconScanTag.Measured, false, false, 0, middle - new Vector3(0.02f), middle + new Vector3(0.02f), 0f,
                        Array.Empty<float>(), Array.Empty<float>(), Array.Empty<float>(), null, Array.Empty<int>(), null, null);
                }

                // Part k of a scan has the id k + 1, and the support comes first.
                Table.SetScan(rig.Scan.Scene.Objects.Select(o => Part(o.Name, o.Nominal)).Prepend(Part("support", default)).ToArray(), rig.Scan.Sha256);
            }

            public void Run(double ms)
            {
                for (double t = 0; t < ms; t += 30)
                {
                    _rig.Run(30);
                    for (; _heard < _rig.Sent.Count; _heard++)
                    {
                        if (_rig.Sent[_heard].Bytes[0] != Lost) _side.TryHandle(_rig.Sent[_heard].Bytes, _rig.Now, 0);
                    }

                    _side.Release(_rig.Now);
                    Table.Update(_side.World, _rig.Now, Tps, 0, _side.ResetPending);
                    ReadLabel();
                }
            }

            private sealed class NoSocket : ITransport
            {
                public int MaxPayloadBytes => JointDatagram.MaxBytes;
                public void Reset() { }
                public bool Send(ReadOnlySpan<byte> payload, long nowTicks) => true;

                public bool TryReceive(long nowTicks, Span<byte> destination, out int byteCount, out long arrivalTicks)
                {
                    (byteCount, arrivalTicks) = (0, 0);
                    return false;
                }
            }
        }

        // --- the tests

        [Fact]
        public void AMovedThing_IsOneRequestWithItsNumberAndPlace_AndIsRecorded()
        {
            Rig rig = FromFile(Report(0, 0, Thing("crate", "there", Shift(0))), Report(1, 200, Thing("crate", "moved", Shift(0.05, -0.02))),
                Report(2, 400, Thing("crate", "moved", Shift(0.05, -0.02))));
            rig.Run(400);
            Assert.Empty(rig.Files[LiveSceneHost.ReportsFile]); // the first line comes 0.5 s after the world's first state
            rig.Run(1000);

            CorrectEntry asked = Assert.Single(Assert.Single(rig.Sim.Corrected).Entries);
            ObjectPose home = rig.Home(Crate);
            Assert.Equal((PlaceCause.Correction, Crate), (asked.Cause, asked.Pose.Id));
            Assert.Equal(home.X + 0.05f, asked.Pose.X, 5);
            Assert.Equal(home.Y - 0.02f, asked.Pose.Y, 5);
            Assert.Equal(home.Z, asked.Pose.Z, 5);

            JsonElement line = Assert.Single(rig.Decisions);
            Assert.Equal(("crate", "Place", "SeenElsewhere", "Applied", 1L), (line.GetProperty("part").GetString(), line.GetProperty("kind").GetString(),
                line.GetProperty("reason").GetString(), line.GetProperty("outcome").GetString(), line.GetProperty("report").GetInt64()));
            Assert.Equal(asked.Pose.X, line.GetProperty("got")[0].GetSingle());

            Assert.Equal(3, rig.Files[LiveSceneHost.ReportsFile].Count);
            var again = new LiveReportReader(rig.Scan.Parts, Tps, 0, Sha);
            foreach (string l in rig.Files[LiveSceneHost.ReportsFile]) Assert.True(again.TryRead(l, out _, out string? error), error);
        }

        [Fact]
        public void ARefusal_GoesBackToTheCorrector_AndIntoTheFile_AndTheHeadsetIsToldNothing()
        {
            var corrector = new AfterTheLastChange();
            var rig = new Rig(new LiveReportFile(Write(Report(0, 0, Thing("crate", "moved", Shift(0.05)))), Tps), corrector);
            (rig.Sim.Answer, rig.Sim.StoppedBy) = (PlaceOutcome.OverlapsObject, Crane);
            rig.Run(1000);
            Assert.Equal(CorrectionOutcome.PlaceTaken, Assert.Single(corrector.Outcomes).Outcome);
            JsonElement line = Assert.Single(rig.Decisions);
            Assert.Equal(("PlaceTaken", "OverlapsObject", "crane", JsonValueKind.Null), (line.GetProperty("outcome").GetString(), line.GetProperty("why").GetString(),
                line.GetProperty("stopped_by").GetString(), line.GetProperty("got").ValueKind));
            Assert.All(rig.Told(), t => Assert.All(t.Things, c => Assert.Equal(0, c.Counter)));
        }

        [Fact]
        public void WithoutAnAnswer_ACorrectionFails_AndTheThingIsFreeAgain()
        {
            var corrector = new AfterTheLastChange();
            var rig = new Rig(new LiveReportFile(Write(Report(0, 0, Thing("crate", "moved", Shift(0.05)))), Tps), corrector);
            rig.Sim.Silent = true;
            rig.Run(900);
            Assert.True(rig.Live.IsCorrecting(Crate));
            rig.Run(1000);
            Assert.False(rig.Live.IsCorrecting(Crate));
            Assert.Equal(CorrectionOutcome.Failed, Assert.Single(corrector.Outcomes).Outcome);
            Assert.Contains("no answer", rig.Decisions[0].GetProperty("why").GetString());
        }

        [Fact]
        public void APictureFromBeforeTheThingLastMoved_IsOlderOnTheHostsClockToo()
        {
            var rig = new Rig(new LiveReportFile(Write(Report(0, 0, Thing("crate", "there", Shift(0))), Report(1, 1000, Thing("crate", "there", Shift(0)))), Tps), new AfterTheLastChange());
            rig.Run(480);
            ObjectPose p = rig.Home(Crate);
            rig.Sim.Set(new ObjectPose(Crate, 0, p.X + 0.1f, p.Y, p.Z, 1, 0, 0, 0)); // the first report's picture is from 0.1 s before 0.53 s
            rig.Run(600);
            Assert.Empty(rig.Sim.Corrected);
            rig.Run(600); // the second one was taken after it
            Assert.Equal(p.X, Assert.Single(rig.Sim.Corrected).Entries[0].Pose.X, 5);
        }

        [Fact]
        public void AtRest_PutsAMovedThingRight_AfterReportsThatAgree()
        {
            string[] lines = Enumerable.Range(0, 25).Select(i => Report(i, 200 * i, Thing("crate", i < 5 ? "there" : "moved", Shift(i < 5 ? 0 : 0.05)))).ToArray();
            var rig = new Rig(new LiveReportFile(Write(lines), Tps), Registries.SceneCorrectors["at-rest"](SceneCorrectorConfig.Default(Tps, 64)));
            rig.Run(6000);
            CorrectEntry asked = Assert.Single(Assert.Single(rig.Sim.Corrected).Entries);
            Assert.Equal(rig.Home(Crate).X + 0.05f, asked.Pose.X, 4);
            Assert.InRange(Assert.Single(rig.Decisions).GetProperty("report").GetInt64(), 6, 9);
        }

        [Fact]
        public void TheHeadset_IsToldBeforeTheFrame_WithTheNextThree_AndOnceASecond()
        {
            Rig rig = FromFile(Report(0, 0, Thing("crate", "moved", Shift(0.05))), Report(1, 3000, Thing("crate", "gone", null)));
            rig.Run(3300);
            List<(long At, uint Frame, WorldCorrection[] Things)> told = rig.Told();
            int first = told.FindIndex(t => t.Things.Any(c => c.Counter == 1));
            Assert.True(first > 0);
            Assert.Equal(rig.Scan.Scene.Objects.Select(o => o.Id), told[first].Things.Select(c => c.Id));
            Assert.Equal((byte)SceneCorrectionReason.SeenElsewhere, told[first].Things[0].Reason);
            Assert.Equal(new long[] { 30_000, 30_000, 30_000, 1_000_000 + 20_000 },
                Enumerable.Range(first, 4).Select(i => told[i + 1].At - told[i].At).ToArray()); // whole states: 1.02 s
            Assert.All(told.Skip(first), t => Assert.Equal(told[first].Frame, t.Frame));

            // The frame it names is the next datagram, and is the first that shows the thing there.
            int at = rig.Sent.FindIndex(s => s.At == told[first].At && s.Bytes[0] == WorldCorrectionCodec.Tag);
            Assert.Equal(WorldCodec.FrameTag, rig.Sent[at + 1].Bytes[0]);

            rig.Run(600);
            WorldCorrection last = rig.Told()[^1].Things[0];
            Assert.Equal((2, (byte)SceneCorrectionKind.TakeAway), (last.Counter, last.Kind));
            Assert.True(rig.Sim.Things[0].Parked);
        }

        [Fact]
        public void AThingTakenAway_LeavesTheHeadsetsTable_IsDrawnFaintlyForTenSeconds_AndIsNotBackAfterAReset()
        {
            Rig rig = FromFile(Report(0, 0, Thing("crate", "there", Shift(0))), Report(1, 600, Thing("crate", "gone", null)));
            var headset = new Headset(rig);
            headset.Run(900);
            Assert.False(headset.Table[1].Hidden);
            Assert.False(headset.Table.TakenUp(1, out _));

            // The simulation leaves it where it stood and only says that it is switched off, as the real one does.
            headset.Run(900);
            ObjectPose stands = rig.Sim.Things[0];
            Assert.True(stands.Parked);
            Assert.Equal(rig.Home(Crate).Z, stands.Z, 5);
            Assert.True(headset.Table[1].Hidden);
            Assert.False(headset.Table[2].Hidden);
            Assert.True(headset.Table.TakenUp(1, out ScanPartPlace faint));
            Assert.Equal((0.0, 0.0, 0.0, false), (Math.Round(faint.X, 5), Math.Round(faint.Y, 5), Math.Round(faint.Z, 5), faint.Hidden));

            // The session says the same as the headset is told.
            string[] crate = rig.Records.Last(r => r.StartsWith("WO|", StringComparison.Ordinal)).Split('|')[4].Split(';')[0].Split(':');
            Assert.Equal(("2", (float)WorldScene.ParkZ), (crate[0], float.Parse(crate[3], CultureInfo.InvariantCulture)));

            rig.World.HandleEdit(WorldEditOp.ResetLayout, 1, default, false, rig.Now);
            headset.Run(300);
            Assert.True(headset.Table[1].Hidden);
            Assert.True(headset.Table.TakenUp(1, out _));
            headset.Run(10_000);
            Assert.True(headset.Table[1].Hidden);
            Assert.False(headset.Table.TakenUp(1, out _));
            Assert.False(headset.Table[2].Hidden);
        }

        [Fact]
        public void Reset_TellsTheCorrector()
        {
            var corrector = new AfterTheLastChange();
            var rig = new Rig(new LiveReportFile(Write(Report(0, 0, Thing("crate", "moved", Shift(0.05)))), Tps), corrector);
            rig.Run(900);
            rig.World.HandleEdit(WorldEditOp.ResetLayout, 1, default, false, rig.Now);
            rig.Run(90);
            Assert.True(corrector.Resets >= 1);
            Assert.Single(rig.Sim.Placed);
        }

        /// <summary>The corrector of practice or of running beside the robot, and 6 s of reports: the crate stands 5 cm from its place from the sixth on.</summary>
        private Rig AtRest(OwnChanges own, Func<int, string>? things = null, string news = "", int reports = 60)
        {
            things ??= i => Thing("crate", i < 5 ? "there" : "moved", Shift(i < 5 ? 0 : 0.05));
            string[] lines = Enumerable.Range(0, reports).Select(i => Report(i, 200 * i, things(i), news: news)).ToArray();
            return new Rig(new LiveReportFile(Write(lines), Tps), Registries.SceneCorrectors["at-rest"](SceneCorrectorConfig.Default(Tps, 64, own)), own: own);
        }

        private static void RunUntilCorrected(Rig rig)
        {
            for (int i = 0; i < 200 && rig.Sim.Corrected.Count == 0; i++) rig.Run(30, motionOff: true);
            Assert.Single(rig.Sim.Corrected);
        }

        private static ObjectPose Beside(ObjectPose p, float x) => new ObjectPose(p.Id, 0, p.X + x, p.Y, p.Z, p.Qw, p.Qx, p.Qy, p.Qz);

        [Theory]
        [InlineData(true)] // the hand's move goes out while the correction's answer is on its way
        [InlineData(false)] // the answer is there, but no state has shown it
        public void AHandDuringACorrection_GoesAtOnce_AndStands(bool before)
        {
            Rig rig = AtRest(OwnChanges.KeepUntilRealMoves);
            rig.Sim.Hold = true;
            RunUntilCorrected(rig);
            Assert.True(rig.Live.IsCorrecting(Crate));
            rig.Sim.Hold = before;
            if (!before) rig.Live.Tick(rig.Now);
            ObjectPose there = Beside(rig.Home(Crate), 0.2f);
            rig.World.HandleEdit(WorldEditOp.Move, 1, there, true, rig.Now);
            Assert.Equal((PlaceCause.Headset, there.X), (Assert.Single(rig.Sim.Placed).Cause, rig.Sim.Things[0].X));
            rig.Run(60, motionOff: true);
            rig.Sim.Hold = false;
            rig.Run(5000, motionOff: true);
            Assert.Single(rig.Sim.Corrected);
            Assert.Equal(there.X, rig.Sim.Things[0].X);
            Assert.All(rig.Told(), t => Assert.All(t.Things, c => Assert.Equal(0, c.Counter)));
        }

        [Theory]
        [InlineData(OwnChanges.KeepUntilRealMoves, 0)]
        [InlineData(OwnChanges.SetBackToReal, 1)]
        public void WhatAHandMoved_StaysInPractice_AndIsSetBackBesideTheRobot_AndTheSessionSaysWhichHeld(OwnChanges own, int corrections)
        {
            Rig rig = AtRest(own, _ => Thing("crate", "there", Shift(0)));
            rig.Run(1500, motionOff: true);
            rig.World.HandleEdit(WorldEditOp.Move, 1, Beside(rig.Home(Crate), 0.2f), true, rig.Now);
            rig.Run(6000, motionOff: true);
            Assert.Equal(corrections, rig.Sim.Corrected.Count);
            Assert.Equal(rig.Home(Crate).X + (corrections == 0 ? 0.2f : 0f), rig.Sim.Things[0].X, 4);
            string word = own == OwnChanges.SetBackToReal ? "set-back-to-real" : "keep-until-real-moves";
            Assert.All(rig.Files[LiveSceneHost.ReportsFile].Select(l => JsonDocument.Parse(l).RootElement).Concat(rig.Decisions),
                l => Assert.Equal(word, l.GetProperty("own_changes").GetString()));
            Assert.Contains(rig.Log, l => l.Contains(word, StringComparison.Ordinal));
        }

        [Fact]
        public void Reset_PutsEverythingWhereTheRealThingWasLastKnownToBe_AndNothingIsSetAgain()
        {
            Rig rig = AtRest(OwnChanges.KeepUntilRealMoves, i => Thing("crate", i < 5 ? "there" : "moved", Shift(i < 5 ? 0 : 0.05)) + ","
                + (i < 5 ? Thing("crane", "there", Shift(0)) : Thing("crane", "gone", null)), New(4), reports: 120);
            rig.Run(8000, motionOff: true);
            int asked = rig.Sim.Corrected.Count, crane = rig.Sim.Things.FindIndex(t => t.Id == Crane);
            Assert.True(rig.Sim.Things[crane].Parked);
            ObjectPose added = rig.Sim.Things[^1];
            Assert.Equal((200, false), (added.Id, added.Parked));
            rig.World.HandleEdit(WorldEditOp.Move, 1, Beside(rig.Home(Crate), 0.2f), true, rig.Now);
            rig.Run(300, motionOff: true);
            rig.Sim.Set(Beside(added, 0.1f)); // the arm pushed it
            rig.Run(300, motionOff: true);
            rig.World.HandleEdit(WorldEditOp.ResetLayout, 2, default, false, rig.Now);
            for (int i = 0; i < 2; i++)
            {
                Assert.Equal(rig.Home(Crate).X + 0.05f, rig.Sim.Things[0].X, 4);
                Assert.True(rig.Sim.Things[crane].Parked);
                Assert.Equal((added.X, false), (rig.Sim.Things[^1].X, rig.Sim.Things[^1].Parked));
                rig.Run(6000);
            }

            Assert.Equal((asked, 1), (rig.Sim.Corrected.Count, rig.Sim.Added.Count));
        }

        [Fact]
        public void AResetDuringACorrection_LeavesNothingToLandAfterIt()
        {
            Rig rig = AtRest(OwnChanges.KeepUntilRealMoves);
            rig.Sim.Hold = true;
            RunUntilCorrected(rig);
            rig.World.HandleEdit(WorldEditOp.ResetLayout, 1, default, false, rig.Now);
            Assert.Single(rig.Sim.Placed); // at once
            rig.Run(60);
            Assert.False(rig.Live.IsCorrecting(Crate));
            Assert.Equal("the table was reset", Assert.Single(rig.Decisions).GetProperty("why").GetString());
            rig.Sim.Hold = false;
            rig.Run(6000);
            Assert.Single(rig.Sim.Corrected);
            Assert.Equal(rig.Home(Crate).X + 0.05f, rig.Sim.Things[0].X, 4); // the simulation did it before the reset, so it is the crate's home
        }

        /// <summary>Decides what it is given, once, and counts what it is told.</summary>
        private sealed class Given : ISceneCorrector
        {
            public SceneCorrection[] Next = Array.Empty<SceneCorrection>();
            public readonly List<CorrectionOutcome> Outcomes = new();
            public readonly List<byte> Shapes = new();
            public int ArmMoved;
            public ReportedThing[] Reported = Array.Empty<ReportedThing>();

            public void ObserveCopy(long sensedTicks, ReadOnlySpan<CopyThing> things) { }
            public void ObserveReport(in SceneReport report, ReadOnlySpan<ReportedThing> things, ReadOnlySpan<Pose> otherPoses, ReadOnlySpan<byte> couldBe) => Reported = things.ToArray();
            public void ObserveOutcome(in SceneCorrection correction, CorrectionOutcome outcome, long nowTicks) => Outcomes.Add(outcome);
            public void ObserveArmMoved(long nowTicks) => ArmMoved++;
            public void ObserveShape(byte id, long nowTicks) => Shapes.Add(id);
            public void Reset(long nowTicks) { }

            public bool TryDecide(long nowTicks, Span<SceneCorrection> output, out int count)
            {
                Next.CopyTo(output);
                count = Next.Length;
                Next = Array.Empty<SceneCorrection>();
                return count > 0;
            }
        }

        [Fact]
        public void WhatOnlyGoesAlong_HasItsOwnCause_AndANewThingWaitsForTheReset()
        {
            var corrector = new Given();
            var rig = new Rig(new Lines(), corrector);
            rig.Run(90);
            ObjectPose crate = rig.Home(Crate), crane = rig.Home(Crane);
            static Pose At(ObjectPose p) => new Pose(new System.Numerics.Vector3(p.X, p.Y, p.Z), System.Numerics.Quaternion.Identity);
            corrector.Next = new[]
            {
                new SceneCorrection(Crate, SceneCorrectionKind.Place, SceneCorrectionReason.SeenElsewhere, 1, 1, At(crate)),
                new SceneCorrection(Crane, SceneCorrectionKind.Place, SceneCorrectionReason.KeptAlong, 1, 1, At(crane)),
            };
            rig.Run(60);
            Assert.Equal(new[] { PlaceCause.Correction, PlaceCause.KeptAlong }, Assert.Single(rig.Sim.Corrected).Entries.Select(e => e.Cause));

            rig.World.HandleEdit(WorldEditOp.ResetLayout, 1, default, false, rig.Now);
            corrector.Next = new[] { new SceneCorrection(200, SceneCorrectionKind.Add, SceneCorrectionReason.SeenNew, 2, 2, At(crate)) };
            rig.Live.OnState(rig.Now, rig.Now, 99, rig.Sim.Things.ToArray(), null); // before the reset's answer
            Assert.Empty(rig.Sim.Added);
            Assert.Equal(CorrectionOutcome.Busy, corrector.Outcomes[^1]);
        }

        [Fact]
        public void TheCorrectorHears_WhenTheArmHasMoved_AndWhenAShapeHasCome()
        {
            var corrector = new Given();
            string there = Thing("crate", "there", Shift(0));
            var rig = new Rig(new LiveReportFile(Write(Report(0, 0, there, news: New(1)), Report(1, 200, there, news: New(1)), Report(2, 400, there, news: New(1))), Tps), corrector);
            rig.Run(1500);
            Assert.Equal(new byte[] { 200 }, corrector.Shapes);

            void Arm(double seconds, float joint) => rig.Live.OnArm((long)(seconds * Tps), new[] { new JointSample(1, joint, true), new JointSample(2, 0.5f, true) });
            Arm(1, 0f); // the first measurement
            Arm(3, 0.05f);
            Assert.Equal(1, corrector.ArmMoved);
            Arm(4, 0.2f);
            Arm(4.5, 0.6f); // at most once a second
            Assert.Equal(2, corrector.ArmMoved);
            Arm(5.1, 0.6f);
            Assert.Equal(3, corrector.ArmMoved);
        }

        [Fact]
        public void AThingAHandMoves_IsTouchedForAMoment_AndNeverHeld()
        {
            ScanWorldFile scan = ScanWorldFile.Load(GoldenPath, "jetrover");
            var watch = new CopyWatch(scan.Scene, LiveSceneHost.Shapes(scan), Tps);
            ObjectPose[] at = scan.Scene.Objects.Select(o => ObjectPose.Of(o.Id, 0, o.Nominal)).ToArray();
            watch.OnHand(0, 1_000_000);
            CopyThing soon = watch.See(1_250_000, at)[0], later = watch.See(1_310_000, at)[0];
            Assert.Equal((true, false, false, false), (soon.Touched, soon.Held, later.Touched, later.Held));
            watch.OnContacts(1_400_000, new[] { new ArmServerContact(0, 6, Crate, 1f), new ArmServerContact(0, 7, Crate, 1f) });
            Assert.True(watch.See(1_410_000, at)[0].Held);
        }

        /// <summary>A box of 6 x 4 x 5 cm on the table, <paramref name="id"/> steps of 10 cm along x.</summary>
        private static string New(int id, string more = "")
        {
            string corners = string.Join(",", Enumerable.Range(0, 8).Select(i => FormattableString.Invariant(
                $"[{0.1 * id + 0.06 * (i & 1):0.###},{0.04 * (i >> 1 & 1):0.###},{0.05 * (i >> 2):0.###}]")));
            return $"{{\"new_id\":{id},\"points\":[{corners}],\"hull\":{{\"vertices\":[{corners}]}}{more}}}";
        }

        private sealed class Lines : ILiveReports
        {
            public readonly Queue<LiveLine> Waiting = new();
            public string Description => "the test";
            public void Start(long firstTicks) { }
            public bool TryTake(long now, out LiveLine line) => Waiting.TryDequeue(out line);
            public void Dispose() { }
        }

        private static List<(long At, uint List, ExtraPart[] Parts)> Listed(Rig rig)
        {
            var listed = new List<(long, uint, ExtraPart[])>();
            foreach ((long at, byte[] bytes) in rig.Sent)
            {
                var parts = new ExtraPart[ExtraPartsCodec.MaxParts];
                if (ExtraPartsCodec.TryDecode(bytes, out uint list, parts, out int n)) listed.Add((at, list, parts[..n]));
            }

            return listed;
        }

        [Fact]
        public void ANewThing_GoesIntoTheSimulationAsASolidFile_AndTheHeadsetIsToldOfIt()
        {
            string there = Thing("crate", "there", Shift(0));
            Rig rig = FromFile(Report(0, 0, there, news: New(3)), Report(1, 200, there, news: New(3)), Report(2, 400, there, news: New(3)));
            rig.Run(2500);
            Assert.True(rig.Live.BadLines == 0, string.Join("\n", rig.Log));
            var added = Assert.Single(rig.Sim.Added);
            Assert.Equal((200, 1), (added.Pose.Id, added.Revision));
            Assert.Equal((0.33f, 0.02f, 0.025f), (MathF.Round(added.Pose.X, 4), MathF.Round(added.Pose.Y, 4), MathF.Round(added.Pose.Z, 4))); // the box's middle

            byte[] file = File.ReadAllBytes(added.Path);
            Assert.Single(ReconScanDecoder.Decode(file).Parts);
            NewThingFile again = NewThingFile.Finished(file, Convert.ToHexString(added.Sha));
            Assert.Equal(8, again.Hull.Length);
            Assert.Equal(0.06 * 0.04 * 0.05 * NewThingFile.Density, again.MassKg, 3);

            Assert.Equal(("Add", "Applied"), (rig.Decisions[0].GetProperty("kind").GetString(), rig.Decisions[0].GetProperty("outcome").GetString()));
            var listed = Listed(rig);
            Assert.InRange(listed.Count, 4, 6); // three times, then once a second
            ExtraPart part = Assert.Single(listed[0].Parts);
            Assert.Equal((200, 1, true, (uint)file.Length), (part.Id, part.Revision, part.Present, part.Bytes));
            Assert.Equal(file, rig.Live.FileOf(part.Key)!.Bytes);
            Assert.Null(rig.Live.FileOf(part.Key + 1));
            Assert.Contains(rig.Told(), t => t.Things.Any(c => c.Id == 200 && c.Counter == 1));
        }

        [Fact]
        public void EightNewThings_AreTwoMessagesWithOneListNumber()
        {
            string there = Thing("crate", "there", Shift(0)), news = string.Join(",", Enumerable.Range(1, 8).Select(i => New(i)));
            Rig rig = FromFile(Report(0, 0, there, news: news), Report(1, 200, there, news: news), Report(2, 400, there, news: news));
            rig.Run(2500);
            Assert.Equal(Enumerable.Range(200, 8), rig.Sim.Added.Select(a => (int)a.Pose.Id).OrderBy(i => i));
            var last = Listed(rig)[^2..];
            Assert.Equal((last[0].At, last[0].List), (last[1].At, last[1].List));
            Assert.Equal(new[] { 6, 2 }, last.Select(l => l.Parts.Length));
            Assert.Equal(Enumerable.Range(200, 8), last.SelectMany(l => l.Parts).Select(p => (int)p.Id));
        }

        [Fact]
        public void AnAddedThingSwitchedOff_IsListedAsAbsent_AndComesBackWithoutASecondFile()
        {
            string there = Thing("crate", "there", Shift(0));
            Rig rig = FromFile(Enumerable.Range(0, 12).Select(i => Report(i, 200 * i, there, news: New(1))).ToArray());
            rig.Run(1200);
            ObjectPose at = rig.Sim.Things[^1];
            rig.Sim.Set(new ObjectPose(at.Id, ObjectPose.FlagParked, at.X, at.Y, at.Z, at.Qw, at.Qx, at.Qy, at.Qz)); // as the simulation may have it after a restart
            rig.Live.OnReset(rig.Now);
            rig.Run(1500);
            Assert.Single(rig.Sim.Added);
            Assert.Contains(rig.Sim.Corrected, c => c.Entries.Any(e => e.Cause == PlaceCause.BringBack && e.Pose.Id == 200 && MathF.Abs(e.Pose.X - at.X) < 1e-5f));
            Assert.Equal(new[] { true, false, true }, Listed(rig).GroupBy(l => l.List).Select(g => g.First().Parts[0].Present));
        }

        [Fact]
        public void ANewThing_IsRefusedByTheSimulation_OrWhenItIsFull()
        {
            string there = Thing("crate", "there", Shift(0));
            string[] lines = { Report(0, 0, there, news: New(1)), Report(1, 200, there, news: New(1)) };
            Rig rig = FromFile(lines);
            rig.Sim.Answer = PlaceOutcome.OverlapsObject;
            rig.Run(1200);
            Assert.All(rig.Decisions, d => Assert.Equal(("Add", "PlaceTaken"), (d.GetProperty("kind").GetString(), d.GetProperty("outcome").GetString())));
            Assert.Empty(Listed(rig));

            rig = new Rig(new LiveReportFile(Write(lines), Tps), maxThings: rig.Scan.Scene.Objects.Length);
            rig.Run(1200);
            Assert.Empty(rig.Sim.Added);
            Assert.All(rig.Decisions, d => Assert.Contains("full", d.GetProperty("why").GetString()!, StringComparison.Ordinal));
            Assert.Single(rig.Log, l => l.Contains("things at most", StringComparison.Ordinal));
        }

        [Fact]
        public void WhenTheNumbersAreUsedUp_FurtherNewThingsAreLeftOut_AndThatIsSaid()
        {
            string there = Thing("crate", "there", Shift(0)), news = string.Join(",", Enumerable.Range(1, 60).Select(i => New(i)));
            Rig rig = FromFile(Report(0, 0, there, news: news), Report(1, 200, there, news: news), Report(2, 400, there, news: news));
            rig.Run(1500);
            Assert.Equal((55, 254), (rig.Sim.Added.Count, rig.Sim.Added.Max(a => (int)a.Pose.Id)));
            Assert.Equal(0, rig.Live.BadLines);
            Assert.Single(rig.Log, l => l.Contains("no number is left", StringComparison.Ordinal));
        }

        [Fact]
        public void AfterTheLiveScanStartedAgain_ItsNewThingsGetNewNumbers_AndTheOldOnesGo()
        {
            string there = Thing("crate", "there", Shift(0));
            var reports = new Lines();
            var rig = new Rig(reports);
            rig.Run(60);
            for (int i = 0; i < 6; i++)
            {
                reports.Waiting.Enqueue(new LiveLine(Report(i % 3, 200 * i, there, news: New(1)), rig.Now, -(FirstReportNs / (1_000_000_000 / Tps)), 1 + i / 3));
                rig.Run(210);
            }

            rig.Run(1500);
            Assert.Equal(new byte[] { 200, 201 }, rig.Sim.Added.Select(a => a.Pose.Id).ToArray());
            Assert.Contains(rig.Sim.Corrected, c => c.Entries.Any(e => e.Cause == PlaceCause.TakeAway && e.Pose.Id == 200));
            Assert.Equal(new[] { false, true }, Listed(rig)[^1].Parts.Select(p => p.Present));
        }

        /// <summary>A finished box beside the report file, from (0.1, 0, 0) on as <see cref="New"/>'s first; returns how a report names it.</summary>
        private string FinishedBox(float x, float y, float z, out Vector3 middle)
        {
            NewThingFile file = NewThingFile.Rough("new1_p0", Enumerable.Range(0, 8).Select(i => new Vector3(0.1f + x * (i & 1), y * (i >> 1 & 1), z * (i >> 2))).ToArray(), 1);
            File.WriteAllBytes(Path.Combine(_dir, "new1_p0.tscan"), file.Bytes);
            middle = file.Middle;
            return Built(Convert.ToHexString(System.Security.Cryptography.SHA256.HashData(file.Bytes)).ToLowerInvariant());
        }

        // As the live scan writes it: gone from "new", at the end of "things".
        private static string Built(string sha, string part = "new1_p0", int id = 1) =>
            Thing(part, "there", Shift(0))[..^1] + $",\"new_id\":{id},\"built\":{{\"file\":\"{part}.tscan\",\"sha256\":\"{sha}\"}}}}";

        private Rig Finishing(string finished, int reports = 25)
        {
            string there = Thing("crate", "there", Shift(0));
            return FromFile(Enumerable.Range(0, reports).Select(i => i < 5 ? Report(i, 200 * i, there, news: New(1)) : Report(i, 200 * i, there + "," + finished)).ToArray());
        }

        private static void Near(Vector3 want, ObjectPose got) =>
            Assert.InRange(Vector3.Distance(want, new Vector3(got.X, got.Y, got.Z)), 0f, 0.001f);

        [Theory]
        [InlineData(0.06f, 0.04f, 0.05f)] // the rough shape's own size: nothing may move at all
        [InlineData(0.07f, 0.05f, 0.09f)] // what the first pictures did not show: the foot stays, the middle is the finished shape's
        public void AFinishedShape_TakesTheRoughOnesPlace_AndNothingJumps(float x, float y, float z)
        {
            string finished = FinishedBox(x, y, z, out Vector3 middle);
            Rig rig = Finishing(finished);
            rig.Run(6000);
            Assert.True(rig.Live.BadLines == 0, string.Join("\n", rig.Log));
            Assert.Equal(new[] { (200, 1), (200, 2) }, rig.Sim.Added.Select(a => ((int)a.Pose.Id, (int)a.Revision)));
            Near(new Vector3(0.13f, 0.02f, 0.025f), rig.Sim.Added[0].Pose);
            Near(middle, rig.Sim.Added[1].Pose);
            Near(middle, rig.Sim.Things[^1]); // and the reports that follow don't move it again
            Assert.DoesNotContain(rig.Sim.Corrected, c => c.Entries.Any(e => e.Pose.Id == 200));
            Assert.Equal(new byte[] { 1, 2 }, Listed(rig).Select(l => l.Parts[0].Revision).Distinct());
            Assert.NotNull(rig.Live.FileOf(Listed(rig)[^1].Parts[0].Key));
        }

        [Fact]
        public void AFinishedShape_StandsWhereTheThingIsInTheSimulationByThen()
        {
            string finished = FinishedBox(0.06f, 0.04f, 0.09f, out Vector3 middle);
            Rig rig = Finishing(finished, 6); // the last report is the one that names it
            rig.Run(1200);
            ObjectPose at = Assert.Single(rig.Sim.Added).Pose;
            rig.Sim.Answer = PlaceOutcome.ArmTouching;
            rig.Run(1500);
            Assert.InRange(rig.Sim.Added.Count, 2, 3); // asked once a second
            rig.Sim.Answer = PlaceOutcome.Applied;
            rig.Sim.Set(new ObjectPose(200, 0, at.X + 0.05f, at.Y, at.Z, at.Qw, at.Qx, at.Qy, at.Qz)); // the arm has pushed it
            rig.Run(1500);
            Assert.Equal(2, rig.Sim.Added[^1].Revision); // refused, the revision was never used
            Near(middle + new Vector3(0.05f, 0, 0), rig.Sim.Added[^1].Pose);
            Assert.Single(rig.Log, l => l.Contains("has its finished shape", StringComparison.Ordinal));
        }

        // The box of New(1) after a quarter turn about its foot (0.13, 0.02) and 5 cm along x and y: its foot is at (0.18, 0.07).
        private static string Turned(bool pose = true)
        {
            string corners = string.Join(",", Enumerable.Range(0, 8).Select(i => FormattableString.Invariant(
                $"[{0.2 - 0.04 * (i >> 1 & 1):0.###},{0.04 + 0.06 * (i & 1):0.###},{0.05 * (i >> 2):0.###}]")));
            string move = $"[{Row(0, -1, 0, 0.2)},{Row(1, 0, 0, -0.06)},{Row(0, 0, 1, 0)},{Row(0, 0, 0, 1)}]";
            return $"{{\"new_id\":1,\"points\":[{corners}],\"hull\":{{\"vertices\":[{corners}]}}" +
                (pose ? $",\"pose\":{move},\"other_poses\":[],\"error_mm\":2.0,\"error_deg\":1.0,\"free_axis\":null}}" : "}");
        }

        private static double Degrees(ObjectPose p) => 2 * Math.Atan2(p.Qz, p.Qw) * 180 / Math.PI;

        [Fact]
        public void ANewThingThatIsPushed_StaysInTheSimulation_AndIsPlacedWithItsTurn()
        {
            string there = Thing("crate", "there", Shift(0));
            Rig rig = FromFile(Enumerable.Range(0, 40).Select(i => Report(i, 200 * i, there,
                news: i < 5 ? New(1) : i < 25 ? New(1, ",\"state\":\"unsure\"") : Turned())).ToArray());
            rig.Run(9000);
            Assert.True(rig.Live.BadLines == 0, string.Join("\n", rig.Log));
            Assert.Equal(200, Assert.Single(rig.Sim.Added).Pose.Id);
            Assert.DoesNotContain(rig.Sim.Corrected.SelectMany(c => c.Entries), e => e.Pose.Id == 200 && e.Cause == PlaceCause.TakeAway); // never taken away
            Near(new Vector3(0.18f, 0.07f, 0.025f), rig.Sim.Things[^1]);
            Assert.Equal(90, Degrees(rig.Sim.Things[^1]), 0);
        }

        [Fact]
        public void ANewThingThatIsFirstHeardOfAfterItWasTurned_GetsTheShapeThatItsPoseTurns()
        {
            string there = Thing("crate", "there", Shift(0));
            Rig rig = FromFile(Enumerable.Range(0, 5).Select(i => Report(i, 200 * i, there, news: Turned())).ToArray());
            rig.Run(2500);
            var added = Assert.Single(rig.Sim.Added);
            Near(new Vector3(0.18f, 0.07f, 0.025f), added.Pose);
            Assert.Equal(90, Degrees(added.Pose), 0);
            Vector3[] hull = NewThingFile.Finished(File.ReadAllBytes(added.Path), Convert.ToHexString(added.Sha)).Hull;
            Assert.Equal(0.06f, hull.Max(v => v.X) - hull.Min(v => v.X), 3); // long along x, as it was before the turn
        }

        [Theory]
        [InlineData(20, 60)] // it was placed there before its file came
        [InlineData(11, 60)] // its file came first, and the reports go on
        public void AFinishedShapeOfAThingThatWasTurned_StandsAsItWasScanned(int finishedAt, int reports)
        {
            NewThingFile file = NewThingFile.Rough("new1_p0", Enumerable.Range(0, 8).Select(i => new Vector3(0.16f + 0.04f * (i & 1), 0.04f + 0.06f * (i >> 1 & 1), 0.08f * (i >> 2))).ToArray(), 1);
            File.WriteAllBytes(Path.Combine(_dir, "new1_p0.tscan"), file.Bytes);
            string finished = Built(Convert.ToHexString(System.Security.Cryptography.SHA256.HashData(file.Bytes)).ToLowerInvariant()), there = Thing("crate", "there", Shift(0));
            Rig rig = FromFile(Enumerable.Range(0, reports).Select(i => i >= finishedAt ? Report(i, 200 * i, there + "," + finished)
                : Report(i, 200 * i, there, news: i < 5 ? New(1) : i < 10 ? New(1, ",\"state\":\"unsure\"") : Turned())).ToArray());
            rig.Run(14000);
            Assert.True(rig.Live.BadLines == 0, string.Join("\n", rig.Log));
            Assert.Equal(new[] { (200, 1), (200, 2) }, rig.Sim.Added.Select(a => ((int)a.Pose.Id, (int)a.Revision)));
            foreach (ObjectPose p in new[] { rig.Sim.Added[1].Pose, rig.Sim.Things[^1] })
            {
                Near(file.Middle, p);
                Assert.Equal(0, Degrees(p), 0);
            }

            Assert.Single(rig.Sim.Corrected.SelectMany(c => c.Entries), e => e.Pose.Id == 200); // the turn before, and nothing jumps after
        }

        [Fact]
        public void AThingThatIsTakenAwayRightAfterItGotItsFinishedShape_LeavesTheSimulation()
        {
            NewThingFile file = NewThingFile.Rough("new1_p0", Enumerable.Range(0, 8).Select(i => new Vector3(0.16f + 0.04f * (i & 1), 0.04f + 0.06f * (i >> 1 & 1), 0.08f * (i >> 2))).ToArray(), 1);
            File.WriteAllBytes(Path.Combine(_dir, "new1_p0.tscan"), file.Bytes);
            string finished = Built(Convert.ToHexString(System.Security.Cryptography.SHA256.HashData(file.Bytes)).ToLowerInvariant()), there = Thing("crate", "there", Shift(0));
            string Unseen(string state) => Thing("new1_p0", state, null)[..^1] + finished[finished.IndexOf(",\"new_id\"", StringComparison.Ordinal)..];
            // The arm hides it from the moment its file is named, so no report speaks of the finished shape's place; then it is gone.
            Rig rig = FromFile(Enumerable.Range(0, 70).Select(i => i >= 20 ? Report(i, 200 * i, there + "," + (i == 20 ? finished : Unseen(i < 40 ? "hidden" : "gone")))
                : Report(i, 200 * i, there, news: i < 5 ? New(1) : i < 10 ? New(1, ",\"state\":\"unsure\"") : Turned())).ToArray());
            rig.Run(16000);
            Assert.True(rig.Live.BadLines == 0, string.Join("\n", rig.Log));
            Assert.Equal(new[] { 1, 2 }, rig.Sim.Added.Select(a => (int)a.Revision)); // it did get its finished shape
            Assert.Contains(rig.Sim.Corrected.SelectMany(c => c.Entries), e => e.Pose.Id == 200 && e.Cause == PlaceCause.TakeAway);
            Assert.False(Listed(rig)[^1].Parts[0].Present);
        }

        [Fact]
        public void AFinishedShapeWhoseAnswerWasLost_IsNotShiftedTwice()
        {
            Rig rig = Finishing(FinishedBox(0.06f, 0.04f, 0.09f, out Vector3 middle), 60);
            rig.Run(1000);
            Assert.Single(rig.Sim.Added);
            rig.Sim.Silent = true;
            for (int i = 0; i < 40 && rig.Sim.Added.Count < 2; i++) rig.Run(100);
            rig.Sim.Silent = false;
            rig.Run(8000);
            Assert.True(rig.Sim.Added.Count >= 3, "it was not asked again");
            Assert.All(rig.Sim.Added.Skip(1), a => Assert.Equal(2, a.Revision));
            Near(middle, rig.Sim.Things[^1]);
            Assert.Single(rig.Log, l => l.Contains("has its finished shape", StringComparison.Ordinal));
        }

        [Fact]
        public void AResetWhileAShapeIsExchanged_AsksForItAgain_AndTheThingIsShiftedOnce()
        {
            Rig rig = Finishing(FinishedBox(0.06f, 0.04f, 0.09f, out Vector3 middle), 60);
            rig.Run(1000);
            Assert.Single(rig.Sim.Added);
            rig.Sim.Hold = true; // the simulation has done it, its answer is on the way
            for (int i = 0; i < 40 && rig.Sim.Added.Count < 2; i++) rig.Run(20);
            Assert.Equal(2, rig.Sim.Added.Count);
            rig.World.HandleEdit(WorldEditOp.ResetLayout, 1, default, false, rig.Now);
            rig.Run(60);
            rig.Sim.Hold = false;
            rig.Run(8000);
            Assert.True(rig.Sim.Added.Count >= 3, "it was not asked again");
            Assert.All(rig.Sim.Added.Skip(1), a => Assert.Equal(2, a.Revision));
            Near(middle, rig.Sim.Things[^1]);
            Assert.Single(rig.Log, l => l.Contains("has its finished shape", StringComparison.Ordinal));
            Assert.Equal((byte)2, Listed(rig)[^1].Parts[0].Revision);
        }

        [Fact]
        public void AFinishedShapeThatCannotBeUsed_LeavesTheRoughOne_AndThatIsSaidOnce()
        {
            FinishedBox(0.06f, 0.04f, 0.05f, out _);
            Rig rig = Finishing(Built(new string('a', 64)));
            rig.Run(6000);
            Assert.Single(rig.Sim.Added);
            Assert.Single(rig.Log, l => l.Contains("the rough one stays", StringComparison.Ordinal));

            rig = Finishing(FinishedBox(0.06f, 0.04f, 0.09f, out _), 60);
            rig.Run(1200);
            rig.Sim.Answer = PlaceOutcome.OverlapsObject;
            rig.Run(11000);
            Assert.Equal(1 + 5, rig.Sim.Added.Count);
            Assert.Equal((byte)1, Listed(rig)[^1].Parts[0].Revision);
        }

        [Fact]
        public void TwoFinishedThingsThatWereOneNewOne_DoNotSpoilTheReports()
        {
            string finished = FinishedBox(0.03f, 0.04f, 0.05f, out Vector3 middle) + "," + Built(new string('b', 64), "new1_p1", 2);
            Rig rig = Finishing(finished);
            rig.Run(6000);
            Assert.Equal((25L, 0L), (rig.Live.Reports, rig.Live.BadLines));
            Near(middle, rig.Sim.Added[^1].Pose);
            Assert.Single(rig.Log, l => l.Contains("is left out", StringComparison.Ordinal));
        }

        [Fact]
        public void BadLines_AreCountedAndSaidOnce()
        {
            Rig rig = FromFile(Report(0, 0, Thing("crate", "there", Shift(0))), "not json", "{\"n\":1}", Report(2, 100, Thing("crate", "moved", Shift(0.05))));
            rig.Run(1000);
            Assert.Equal((2L, 2L), (rig.Live.Reports, rig.Live.BadLines));
            Assert.Single(rig.Log, l => l.Contains("counts for nothing", StringComparison.Ordinal));
            Assert.Single(rig.Sim.Corrected);
            Assert.Equal(2, rig.Files[LiveSceneHost.ReportsFile].Count(l => l.Contains("\"bad\"", StringComparison.Ordinal)));
        }

        [Fact]
        public void ReportsOfAnotherScan_AreRefused_UnlessAnyIsAsked()
        {
            string path = Write(Report(0, 0, Thing("crate", "moved", Shift(0.05)), sha: new string('a', 64)));
            Assert.Contains("--live-scan-sha any", Assert.Throws<ScanWorldException>(() => new Rig(new LiveReportFile(path, Tps))).Message);
            var rig = new Rig(new LiveReportFile(path, Tps), any: true);
            rig.Run(900);
            Assert.Single(rig.Sim.Corrected);
            Assert.Contains(rig.Log, l => l.Contains("ANY scan", StringComparison.Ordinal));
        }

        [Fact]
        public void AReplay_DecidesTheSameTwice()
        {
            string[] lines = Enumerable.Range(0, 20).Select(i => Report(i, 210 * i, Thing("crate", i % 5 == 4 ? "gone" : "moved", i % 5 == 4 ? null : Shift(0.01 * i)) + "," +
                Thing("crane", "moved", Shift(-0.005 * i)))).ToArray();
            List<string> Decide(long now)
            {
                var rig = new Rig(new LiveReportFile(Write(lines), Tps), now: now);
                rig.Run(6000);
                return rig.Decisions.Select(d => string.Join('|', d.EnumerateObject().Where(p => !p.Name.EndsWith("ticks", StringComparison.Ordinal)).Select(p => p.Value.ToString()))).ToList();
            }

            List<string> first = Decide(0);
            Assert.True(first.Count > 20);
            Assert.Equal(first, Decide(777_123_000));
        }

        [Fact]
        public void TheStarts_AreThePartsOwnTransforms_OnThePicturesClock()
        {
            Rig rig = FromFile(Report(0, 0, Thing("crate", "moved", $"[{Row(0, -1, 0, 0.3)},{Row(1, 0, 0, 0.1)},{Row(0, 0, 1, 0)},{Row(0, 0, 0, 1)}]")),
                Report(1, 1000, Thing("crane", "gone", null)));
            rig.Run(2000);
            JsonElement last = JsonDocument.Parse(rig.Starts[^1]).RootElement;
            JsonElement t = last.GetProperty("poses").GetProperty("crate");
            double[] expected = { 0, -1, 0, 0.3, 1, 0, 0, 0.1, 0, 0, 1, 0, 0, 0, 0, 1 };
            double[] got = t.EnumerateArray().SelectMany(r => r.EnumerateArray()).Select(v => v.GetDouble()).ToArray();
            for (int i = 0; i < 16; i++) Assert.Equal(expected[i], got[i], 5);
            Assert.False(last.GetProperty("poses").TryGetProperty("crane", out _)); // taken away
            // 0.03 s: the world's first state; the first report's time came 0.5 s after it.
            long ran = JsonDocument.Parse(rig.Starts[0]).RootElement.GetProperty("time").GetInt64() - FirstReportNs;
            Assert.InRange(ran, 0, 60_000_000);
            Assert.InRange(rig.Starts.Count, 3, 5);
        }

        [LinuxOnlyFact]
        public void TheSocket_TakesAWriterThatComesBackAndCountsFromZero()
        {
            string path = Path.Combine(_dir, "s");
            Rig? rig = null;
            using var socket = new LiveReportSocket(path, () => rig!.Now, null);
            rig = new Rig(socket, now: 100 * Tps);
            rig.Run(90);

            void Send(int n, double x)
            {
                using var writer = new Socket(AddressFamily.Unix, SocketType.Stream, ProtocolType.Unspecified);
                writer.Connect(new UnixDomainSocketEndPoint(path));
                long want = rig!.Live.Reports + 1;
                writer.Send(System.Text.Encoding.UTF8.GetBytes(Report(n, 0, Thing("crate", "moved", Shift(x)), at: rig.Now * 1000) + "\n"));
                for (int i = 0; i < 400 && rig.Live.Reports < want; i++)
                {
                    Thread.Sleep(10);
                    rig.Live.Tick(rig.Now);
                }

                Assert.True(rig.Live.Reports == want, string.Join("\n", rig.Log));
                rig.Run(300);
            }

            Send(7, 0.02);
            Send(0, 0.04);
            Assert.Equal(2, rig.Sim.Corrected.Count);
            Assert.Equal(new long[] { 7, 8 }, rig.Decisions.Select(d => d.GetProperty("report").GetInt64()).ToArray());
            Assert.Equal(0, rig.Live.BadLines);
        }

        [Fact]
        public void TheOptions()
        {
            static RobotHostArgs? Args(out string? error, bool scan, params string[] extra) => RobotHostArgs.TryParse(new[]
            {
                "--local-port", "6300", "--relay-socket", "/tmp/a.sock", "--local-relay-socket", "/tmp/b.sock", "--joint-local-port", "6302",
                "--world-socket", "/tmp/w", "--recon-dir", "/tmp/r", "--recon-port", "6306", scan ? "--scan" : "--scene", "/tmp/t",
            }.Concat(extra).ToArray(), out error);

            RobotHostArgs? a = Args(out string? error, true, "--live-reports", "/tmp/l", "--corrector", "snap");
            Assert.Null(error);
            Assert.Equal(("/tmp/l", "snap", 2.0, 500.0, false), (a!.Value.LiveReports, a.Value.Corrector, a.Value.LiveStartAfterSeconds, a.Value.CommandDelayMs, a.Value.LiveAnyScan));
            Assert.Null(Args(out _, true)!.Value.LiveReports);
            Assert.Equal(OwnChanges.KeepUntilRealMoves, a.Value.OwnChanges);
            Assert.Equal(OwnChanges.SetBackToReal, Args(out _, true, "--live-reports", "/tmp/l", "--own-changes", "set-back-to-real")!.Value.OwnChanges);
            Assert.False(Args(out _, true, "--live-reports", "/tmp/l")!.Value.FollowRobot);
            Assert.True(Args(out _, true, "--live-reports", "/tmp/l", "--follow-robot", "on")!.Value.FollowRobot);
            Assert.False(Args(out _, true, "--live-reports", "/tmp/l", "--follow-robot", "off")!.Value.FollowRobot);

            foreach ((bool scan, string says, string[] extra) in new[]
            {
                (false, "--scan", new[] { "--live-reports", "/tmp/l", "--corrector", "snap" }),
                (true, "snap", new[] { "--live-reports", "/tmp/l", "--corrector", "best" }),
                (true, "need --live-reports", new[] { "--corrector", "snap" }),
                (true, "need --live-reports", new[] { "--own-changes", "set-back-to-real" }),
                (true, "need --live-reports", new[] { "--follow-robot", "on" }),
                (true, "on or off, not 'yes'", new[] { "--live-reports", "/tmp/l", "--follow-robot", "yes" }),
                (true, "set-back-to-real, not 'mine'", new[] { "--live-reports", "/tmp/l", "--own-changes", "mine" }),
                (true, "recorded file only", new[] { "--live-reports", "unix:/tmp/l", "--corrector", "snap", "--live-scan-sha", "any" }),
                (true, "'any'", new[] { "--live-reports", "/tmp/l", "--corrector", "snap", "--live-scan-sha", "abc" }),
                (true, "negative", new[] { "--live-reports", "/tmp/l", "--corrector", "snap", "--command-delay-ms", "-1" }),
            })
            {
                Assert.Null(Args(out error, scan, extra));
                Assert.Contains(says, error);
            }
        }
    }
}
