using System.Buffers.Binary;
using System.Globalization;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json.Nodes;
using Teleop.Core.Types;
using Teleop.RobotArm.Types;
using Teleop.RobotArm.Wire;
using Teleop.RobotArm.World;
using Teleop.RobotHost.ArmServer;
using Teleop.RobotHost.Recording;
using Teleop.RobotHost.World;

namespace Teleop.RobotHost.Tests.World
{
    /// <summary>A scanned table as RobotHost's world (docs/adr/0041): what the file must be, and what the host does and does not ask of the simulation.</summary>
    public sealed class ScanWorldTests : IDisposable
    {
        private const long Tps = 1_000_000;
        private static readonly string GoldenPath = Path.Combine(AppContext.BaseDirectory, "testdata", "recon", "scan-physics.tscan");
        private readonly string _dir = Directory.CreateTempSubdirectory("scan-world").FullName;

        public void Dispose() => Directory.Delete(_dir, recursive: true);

        // --- the file

        private static JsonObject Block(bool movable = true, double mass = 0.1, double startZ = 0) => new JsonObject
        {
            ["movable"] = movable,
            ["mass_kg"] = mass,
            ["start"] = new JsonArray(0.0, 0.0, startZ),
            ["pieces"] = new JsonArray(new JsonObject { ["box"] = new JsonObject() }),
        };

        /// <summary>A manifest whose parts named in <paramref name="blocks"/> are solid.</summary>
        private static JsonObject Manifest(params (string Name, JsonObject Block)[] blocks)
        {
            var metas = new JsonObject();
            foreach ((string name, JsonObject block) in blocks) metas[name] = new JsonObject { ["physics"] = block };
            return new JsonObject
            {
                ["physics"] = new JsonObject { ["version"] = 1, ["table"] = new JsonObject { ["normal"] = new JsonArray(0.0, 0.0, 1.0), ["d"] = 0.1 } },
                ["part_meta"] = metas,
            };
        }

        /// <summary>A scan of <paramref name="parts"/> parts p0, p1, ..., each one triangle with its bounding box from (0.1 i, 0, 0) to (0.1 i + 0.04, 0.02, 0.06).</summary>
        private static byte[] Scan(int parts, JsonObject manifest, string frame = "base_link")
        {
            var table = new MemoryStream();
            void Text(string s)
            {
                byte[] u = Encoding.UTF8.GetBytes(s);
                table.Write(BitConverter.GetBytes((ushort)u.Length));
                table.Write(u);
            }

            byte[] json = Encoding.UTF8.GetBytes(manifest.ToJsonString());
            const int geometry = 3 * 32 + 3 * 4;
            int tableBytes = 0;
            for (int pass = 0; pass < 2; pass++) // the first only measures the table
            {
                table.SetLength(0);
                Text("made-up");
                Text(frame);
                Text("");
                for (int i = 0; i < parts; i++)
                {
                    Text("p" + i.ToString(CultureInfo.InvariantCulture));
                    Text("a part");
                    var r = new byte[64];
                    BinaryPrimitives.WriteUInt32LittleEndian(r.AsSpan(4), 3);
                    BinaryPrimitives.WriteUInt32LittleEndian(r.AsSpan(8), 3);
                    float[] box = { 0.1f * i, 0, 0, 0.1f * i + 0.04f, 0.02f, 0.06f, 0 };
                    for (int k = 0; k < box.Length; k++) BinaryPrimitives.WriteSingleLittleEndian(r.AsSpan(12 + 4 * k), box[k]);
                    BinaryPrimitives.WriteUInt32LittleEndian(r.AsSpan(40), (uint)(48 + tableBytes));
                    BinaryPrimitives.WriteUInt32LittleEndian(r.AsSpan(44), geometry);
                    table.Write(r);
                }

                tableBytes = (int)table.Length;
            }

            var file = new byte[48 + tableBytes + geometry + json.Length];
            "TSCN"u8.CopyTo(file);
            BinaryPrimitives.WriteUInt16LittleEndian(file.AsSpan(4), 1);
            BinaryPrimitives.WriteUInt32LittleEndian(file.AsSpan(8), (uint)file.Length);
            BinaryPrimitives.WriteUInt32LittleEndian(file.AsSpan(12), (uint)parts);
            BinaryPrimitives.WriteUInt32LittleEndian(file.AsSpan(20), (uint)(48 + tableBytes + geometry));
            BinaryPrimitives.WriteUInt32LittleEndian(file.AsSpan(24), (uint)json.Length);
            BinaryPrimitives.WriteInt64LittleEndian(file.AsSpan(32), 1_700_000_000_000);
            BinaryPrimitives.WriteInt64LittleEndian(file.AsSpan(40), 1_700_000_000_000);
            table.ToArray().CopyTo(file, 48);
            for (int k = 0; k < 3; k++) BinaryPrimitives.WriteUInt32LittleEndian(file.AsSpan(48 + tableBytes + 96 + 4 * k), (uint)k);
            json.CopyTo(file, 48 + tableBytes + geometry);
            return file;
        }

        private static ScanWorldFile Parse(byte[] bytes) => ScanWorldFile.Parse("table.tscan", bytes, "jetrover");

        private static string Refusal(byte[] bytes) => Assert.Throws<ScanWorldException>(() => Parse(bytes)).Message;

        [Fact]
        public void TheGoldenScan_IsAWorldOfItsMovableThings()
        {
            ScanWorldFile file = ScanWorldFile.Load(GoldenPath, "jetrover");
            Assert.True(file.Scene.AsScanned);
            Assert.Equal(new[] { "crate", "crane", "ring" }, file.Scene.Objects.Select(o => o.Name).ToArray()); // not the post, which is fixed
            Assert.Equal(new byte[] { 2, 3, 4 }, file.Scene.Objects.Select(o => o.Id).ToArray());               // the place in the file, from 1
            Assert.Equal(0.072, file.Scene.Objects[0].Mass);
            Assert.Equal(SHA256.HashData(File.ReadAllBytes(GoldenPath)), file.Sha256);
        }

        [Fact]
        public void AThingsPose_IsItsBoxsMiddle_Unturned()
        {
            SceneObject o = Parse(Scan(3, Manifest(("p2", Block())))).Scene.Objects.Single();
            Assert.Equal(((double)(0.1f * 2) + (0.1f * 2 + 0.04f)) / 2, o.Nominal.X);
            Assert.Equal((double)0.02f / 2, o.Nominal.Y);
            Assert.Equal((double)0.06f / 2, o.Nominal.Z);
            Assert.Equal((1.0, 0.0, 0.0, 0.0), (o.Nominal.Qw, o.Nominal.Qx, o.Nominal.Qy, o.Nominal.Qz));
        }

        [Fact]
        public void AScanWithoutBlocks_IsRefused_WithTheCommandThatAddsThem()
        {
            JsonObject m = Manifest();
            m.Remove("physics");
            Assert.Contains("python -m teleop_recon physics", Refusal(Scan(1, m)));
        }

        [Fact]
        public void OtherVersionsFramesAndTables_AreRefused()
        {
            JsonObject version = Manifest(("p0", Block()));
            version["physics"]!["version"] = 2;
            Assert.Contains("version 2", Refusal(Scan(1, version)));

            JsonObject tilted = Manifest(("p0", Block()));
            double a = 5.2 * Math.PI / 180;
            tilted["physics"]!["table"]!["normal"] = new JsonArray(Math.Sin(a), 0.0, Math.Cos(a));
            Assert.Contains("the table's plane is wrong: its normal is 5.2 degrees", Refusal(Scan(1, tilted)));
            a = 4.8 * Math.PI / 180;
            tilted["physics"]!["table"]!["normal"] = new JsonArray(Math.Sin(a), 0.0, Math.Cos(a));
            Parse(Scan(1, tilted));

            JsonObject none = Manifest(("p0", Block()));
            none["physics"]!["table"] = new JsonObject();
            Assert.Contains("the table's normal", Refusal(Scan(1, none)));
            Assert.Contains("not base_link", Refusal(Scan(1, Manifest(("p0", Block())), "camera")));
            Assert.Contains("not a scan file", Refusal(new byte[60]));
        }

        [Fact]
        public void AThingThatCannotBeSimulated_IsRefused_ByName()
        {
            JsonObject noPieces = Block(), noMass = Block();
            noPieces["pieces"] = new JsonArray();
            noMass.Remove("mass_kg");
            Assert.Contains("p0 has no collision pieces", Refusal(Scan(1, Manifest(("p0", noPieces)))));
            Assert.Contains("p0 has no mass", Refusal(Scan(1, Manifest(("p0", noMass)))));
            Assert.Contains("p0 has no mass", Refusal(Scan(1, Manifest(("p0", Block(mass: 0))))));
            Assert.Contains("p0 starts 2.1 mm from where it was scanned", Refusal(Scan(1, Manifest(("p0", Block(startZ: -0.0021))))));
            Parse(Scan(1, Manifest(("p0", Block(startZ: -0.002)))));
            Assert.Contains("'p7', which is no part of the file", Refusal(Scan(1, Manifest(("p7", Block())))));
        }

        [Fact]
        public void TooManyThings_AndThingsTooFarDownTheFile_AreRefused()
        {
            (string, JsonObject)[] Things(int n) => Enumerable.Range(0, n).Select(i => ("p" + i.ToString(CultureInfo.InvariantCulture), Block())).ToArray();
            Assert.Equal(32, Parse(Scan(40, Manifest(Things(32)))).Scene.Objects.Length);
            Assert.Contains("33 movable things, more than 32", Refusal(Scan(40, Manifest(Things(33)))));
            Assert.Equal(199, Parse(Scan(256, Manifest(("p198", Block())))).Scene.Objects[0].Id);
            Assert.Contains("p199 is part 199", Refusal(Scan(256, Manifest(("p199", Block())))));
            Parse(Scan(256, Manifest(("p254", Block(movable: false)))));
            Assert.Contains("p255 is part 255", Refusal(Scan(256, Manifest(("p255", Block(movable: false))))));
        }

        [Fact]
        public void TheHeadsetAndTheSimulation_MustHaveThisVeryFile()
        {
            string path = Path.Combine(_dir, "table.tscan"), offered = Path.Combine(_dir, "current.tscan");
            File.Copy(GoldenPath, path);
            ScanWorldFile file = ScanWorldFile.Load(path, "jetrover");
            Assert.Contains("current.tscan cannot be read", Assert.Throws<ScanWorldException>(() => file.RequireOffered(_dir)).Message);
            File.WriteAllBytes(offered, Scan(1, Manifest(("p0", Block()))));
            Assert.Contains("is another file", Assert.Throws<ScanWorldException>(() => file.RequireOffered(_dir)).Message);
            File.Copy(path, offered, overwrite: true);
            file.RequireOffered(_dir);

            Assert.Contains("--scan", Assert.Throws<ScanWorldException>(() => file.RequireSimulated(false, default)).Message);
            Assert.Contains("another file", Assert.Throws<ScanWorldException>(() => file.RequireSimulated(true, new byte[32])).Message);
            file.RequireSimulated(true, file.Sha256);
            Assert.Contains("cannot be read", Assert.Throws<ScanWorldException>(() => ScanWorldFile.Load(Path.Combine(_dir, "none.tscan"), "jetrover")).Message);
        }

        // --- the arguments

        private static readonly string[] Base =
        {
            "--local-port", "6300", "--relay-socket", "/tmp/a.sock", "--local-relay-socket", "/tmp/b.sock", "--scan", "/tmp/t.tscan",
        };

        private static RobotHostArgs? Args(out string? error, params string[] extra) => RobotHostArgs.TryParse(Base.Concat(extra).ToArray(), out error);

        [Fact]
        public void Scan_NeedsTheWorldSocketTheJointPortAndTheScanPort()
        {
            RobotHostArgs? a = Args(out string? error, "--joint-local-port", "6302", "--world-socket", "/tmp/w", "--recon-dir", "/tmp/r", "--recon-port", "6306");
            Assert.Null(error);
            Assert.Equal("/tmp/t.tscan", a!.Value.ScanPath);
            Assert.Null(a.Value.ScenePath);
            Assert.Equal("/tmp/w.robothost", a.Value.LocalWorldSocketPath);

            Assert.Null(Args(out error, "--joint-local-port", "6302", "--recon-dir", "/tmp/r", "--recon-port", "6306"));
            Assert.Contains("--world-socket", error);
            Assert.Null(Args(out error, "--world-socket", "/tmp/w"));
            Assert.Contains("--joint-local-port", error);
            Assert.Null(Args(out error, "--joint-local-port", "6302", "--world-socket", "/tmp/w"));
            Assert.Contains("--recon-dir", error);
            Assert.Null(Args(out error, "--joint-local-port", "6302", "--world-socket", "/tmp/w", "--recon-dir", "/tmp/r"));
            Assert.Contains("--recon-port", error);
        }

        [Theory]
        [InlineData("--scene", "/tmp/s.json")]
        [InlineData("--scene-seed", "3")]
        public void Scan_IsInPlaceOfAScene(string flag, string value)
        {
            Assert.Null(Args(out string? error, "--joint-local-port", "6302", "--world-socket", "/tmp/w", "--recon-dir", "/tmp/r", "--recon-port", "6306", flag, value));
            Assert.Contains("not together with --scene", error);
        }

        // --- the host

        /// <summary>A simulation that writes down what it is asked, and answers when told to.</summary>
        private sealed class Simulation : IWorldBackend
        {
            public readonly List<(uint Request, PlaceCause Cause, ObjectPose Pose)> Asked = new();
            public readonly Queue<(uint, PlaceOutcome, ObjectPose)> Answers = new();
            public byte[] Sha = Array.Empty<byte>();
            public int Resizes;
            public bool HasWorld => true;
            public ReadOnlySpan<byte> SceneSha256 => Sha;
            public bool Physics => true;
            public void Place(uint request, PlaceCause cause, in ObjectPose pose, long hostTicks) => Asked.Add((request, cause, pose));
            public void Resize(uint request, byte id, float scale, long hostTicks) => Resizes++;

            public bool TryTakeSnapshot(Span<ObjectPose> poses, out int count, out long sensedTicks, out uint revision)
            {
                count = 0;
                sensedTicks = 0;
                revision = 0;
                return false;
            }

            public bool TryTakePlaced(out uint request, out PlaceOutcome outcome, out ObjectPose pose)
            {
                request = 0;
                outcome = 0;
                pose = default;
                if (Answers.Count == 0) return false;
                (request, outcome, pose) = Answers.Dequeue();
                return true;
            }
        }

        private sealed class Rig
        {
            public readonly ScanWorldFile File = ScanWorldFile.Load(GoldenPath, "jetrover");
            public readonly Simulation Sim = new();
            public readonly List<string> Records = new();
            public readonly List<byte[]> Sent = new();
            public readonly WorldHost Host;
            public long Now;

            public Rig()
            {
                Sim.Sha = File.Sha256;
                Host = new WorldHost(File.Scene, File.Sha256, Sim, Tps, 0, Records.Add);
                Tick();
            }

            public void Tick(double ms = 30, bool motionOff = true)
            {
                Now += (long)(ms * Tps / 1000);
                Host.Tick(Now, true, motionOff, (b, n) => Sent.Add(b.AsSpan(0, n).ToArray()));
            }

            public WorldStatus Status(byte[]? sha = null)
            {
                Assert.True(WorldCodec.TryDecodeStatus(Sent.Last(x => x[0] == WorldCodec.StatusTag), out WorldStatus s, sha ?? new byte[32], out _));
                return s;
            }
        }

        [Fact]
        public void TheStart_PlacesNothing_AndTheStatusNamesTheFile()
        {
            var rig = new Rig();
            for (int i = 0; i < 100; i++) rig.Tick();
            Assert.Empty(rig.Sim.Asked);
            Assert.Equal(0, rig.Sim.Resizes);
            var sha = new byte[32];
            WorldStatus s = rig.Status(sha);
            Assert.True(s.Running && s.Physics);
            Assert.Equal((1u, 0UL, (byte)3), (s.LayoutNumber, s.LayoutSeed, s.ObjectCount));
            Assert.Equal(rig.File.Sha256, sha);
            Assert.EndsWith("|1|0", Assert.Single(rig.Records, r => r.StartsWith("WL|", StringComparison.Ordinal)));
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void Reset_IsOneRequestForEverything_WithMotionOnToo(bool motionOff)
        {
            var rig = new Rig();
            rig.Host.HandleEdit(WorldEditOp.ResetLayout, 7, default, motionOff, rig.Now);
            rig.Host.HandleEdit(WorldEditOp.ResetLayout, 7, default, motionOff, rig.Now); // re-sent until echoed: asked once
            var asked = Assert.Single(rig.Sim.Asked);
            Assert.Equal((PlaceCause.Reset, (byte)0), (asked.Cause, asked.Pose.Id));
            Assert.Equal((0f, 0f, 0f, 1f, 0f, 0f, 0f), (asked.Pose.X, asked.Pose.Y, asked.Pose.Z, asked.Pose.Qw, asked.Pose.Qx, asked.Pose.Qy, asked.Pose.Qz));
            rig.Tick(motionOff: motionOff);
            Assert.Equal(0u, rig.Status().EditSequence); // not before the simulation has answered
            rig.Sim.Answers.Enqueue((asked.Request, PlaceOutcome.Applied, asked.Pose));
            rig.Tick(motionOff: motionOff);
            Assert.Equal((7u, (byte)PlaceOutcome.Applied), (rig.Status().EditSequence, rig.Status().EditOutcome));
            Assert.Contains(rig.Records, r => r.StartsWith("WE|", StringComparison.Ordinal) && r.Contains("|7|reset-layout|") && r.EndsWith("|applied", StringComparison.Ordinal));
        }

        [Theory]
        [InlineData(PlaceOutcome.ArmTouching)]
        [InlineData(PlaceOutcome.OverlapsArm)]
        public void ARefusedReset_TellsTheHeadsetWhy(PlaceOutcome outcome)
        {
            var rig = new Rig();
            rig.Host.HandleEdit(WorldEditOp.ResetLayout, 3, default, motionOff: false, rig.Now);
            rig.Sim.Answers.Enqueue((rig.Sim.Asked[0].Request, outcome, rig.Sim.Asked[0].Pose));
            rig.Tick(motionOff: false);
            Assert.Equal((3u, (byte)outcome), (rig.Status().EditSequence, rig.Status().EditOutcome));
            Assert.Single(rig.Sim.Asked); // not asked again by itself
        }

        [Fact]
        public void AnUnansweredReset_TimesOut()
        {
            var rig = new Rig();
            rig.Host.HandleEdit(WorldEditOp.ResetLayout, 3, default, motionOff: true, rig.Now);
            rig.Tick(1100);
            Assert.Equal((3u, (byte)PlaceOutcome.TimedOut), (rig.Status().EditSequence, rig.Status().EditOutcome));
        }

        [Fact]
        public void OneThing_IsResetWithMotionOn_ButMovedOnlyWithMotionOff()
        {
            var rig = new Rig();
            var away = new ObjectPose(3, 0, 0.3f, 0.1f, 0.05f, 1, 0, 0, 0);
            rig.Host.HandleEdit(WorldEditOp.Move, 1, away, motionOff: false, rig.Now);
            rig.Tick(motionOff: false);
            Assert.Empty(rig.Sim.Asked);
            Assert.Equal((1u, (byte)PlaceOutcome.Busy), (rig.Status().EditSequence, rig.Status().EditOutcome));

            rig.Host.HandleEdit(WorldEditOp.Move, 2, away, motionOff: true, rig.Now);
            Assert.Equal((PlaceCause.Headset, 0.3f), (rig.Sim.Asked[0].Cause, rig.Sim.Asked[0].Pose.X));
            rig.Host.HandleEdit(WorldEditOp.ResetObject, 3, new ObjectPose(3, 0, 0, 0, 0, 1, 0, 0, 0), motionOff: false, rig.Now);
            Assert.Equal((PlaceCause.Reset, (byte)3), (rig.Sim.Asked[1].Cause, rig.Sim.Asked[1].Pose.Id));
            RigidTransform home = rig.File.Scene.Objects[1].Nominal;
            Assert.Equal(((float)home.X, (float)home.Y, (float)home.Z, 1f), (rig.Sim.Asked[1].Pose.X, rig.Sim.Asked[1].Pose.Y, rig.Sim.Asked[1].Pose.Z, rig.Sim.Asked[1].Pose.Qw));
        }

        [Fact]
        public void WhatTheHandLetsGo_ReachesTheSimulationAsItIs_AndNotWithMotionOn()
        {
            var rig = new Rig();
            WorldScene scene = rig.File.Scene;
            var world = new WorldState(scene, rig.File.Sha256);
            foreach (SceneObject o in scene.Objects) world.Apply(ObjectPose.Of(o.Id, 0, o.Nominal), 1);
            SceneObject thing = scene.Objects[1];
            var drag = new PointerDrag(scene, thing.Nominal.X - 1, thing.Nominal.X + 1, thing.Nominal.Y - 1, thing.Nominal.Y + 1);
            void Down(bool pinched, double dx) => drag.Update(0, true, pinched, thing.Nominal.X + dx, thing.Nominal.Y, thing.Nominal.Z + 1, 0, 0, -1, world);
            Down(false, 0);
            Down(true, 0);
            Assert.Equal(thing.Id, drag.DraggedId);
            Down(true, 0.15);
            Down(false, 0.15);
            Assert.True(drag.TryTakeRequest(out ObjectPose move));

            rig.Host.HandleEdit(WorldEditOp.Move, 1, move, motionOff: false, rig.Now);
            Assert.Empty(rig.Sim.Asked);
            rig.Host.HandleEdit(WorldEditOp.Move, 2, move, motionOff: true, rig.Now);
            var asked = Assert.Single(rig.Sim.Asked);
            Assert.Equal((PlaceCause.Headset, thing.Id), (asked.Cause, asked.Pose.Id));
            Assert.Equal((move.X, move.Y, move.Z, 1f), (asked.Pose.X, asked.Pose.Y, asked.Pose.Z, asked.Pose.Qw)); // no height of its own, no table to clamp to
            Assert.Equal(thing.Nominal.X + 0.15, asked.Pose.X, 5);
            rig.Sim.Answers.Enqueue((asked.Request, PlaceOutcome.OverlapsArm, asked.Pose));
            rig.Tick();
            Assert.Equal((2u, (byte)PlaceOutcome.OverlapsArm), (rig.Status().EditSequence, rig.Status().EditOutcome));
            Assert.Single(rig.Sim.Asked);
        }

        [Theory]
        [InlineData(WorldEditOp.NewLayout)]
        [InlineData(WorldEditOp.Resize)]
        [InlineData(WorldEditOp.Park)]
        [InlineData(WorldEditOp.Unpark)]
        public void WhatAScanDoesNotHave_IsRefused(WorldEditOp op)
        {
            var rig = new Rig();
            rig.Host.HandleEdit(op, 1, new ObjectPose(3, 0, 1, 0, 0, 1, 0, 0, 0), motionOff: true, rig.Now);
            rig.Tick();
            Assert.Equal((1u, (byte)PlaceOutcome.NotMovable), (rig.Status().EditSequence, rig.Status().EditOutcome));
            Assert.Empty(rig.Sim.Asked);
            Assert.Equal(0, rig.Sim.Resizes);
        }

        [Fact]
        public void TheSessionsCopy_IsCalledWorldTscan_AndIsInTheChecksums()
        {
            var options = new AutoRecordOptions();
            Assert.Equal("scene.json", options.SceneFile);
            HostRecording.NoteScene(options, GoldenPath, ScanWorldFile.Load(GoldenPath, "jetrover").Scene, 0);
            Assert.Equal(("world.tscan", GoldenPath), (options.SceneFile, options.ScenePath));
            File.WriteAllText(Path.Combine(_dir, "session.json"), "{}");
            File.Copy(GoldenPath, Path.Combine(_dir, "world.tscan"));
            SessionFinalizer.WriteChecksums(_dir);
            string sha = Convert.ToHexString(SHA256.HashData(File.ReadAllBytes(GoldenPath))).ToLowerInvariant();
            Assert.Contains($"{sha}  world.tscan", File.ReadAllLines(Path.Combine(_dir, "files.sha256")));
        }
    }
}
