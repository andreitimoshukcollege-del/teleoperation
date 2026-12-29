using System.Numerics;
using System.Security.Cryptography;
using System.Text.Json;
using Teleop.Core.Contracts;
using Teleop.Core.Reconstruction;
using Teleop.Core.Time;
using Teleop.RobotArm.Operator;
using Teleop.RobotArm.Tests.Kinematics;
using Teleop.RobotArm.Wire;
using Teleop.RobotArm.World;

namespace Teleop.RobotArm.Tests.World
{
    /// <summary>Which part of the scan stands where while the simulation runs it (docs/adr/0041 decisions 1 and 2).</summary>
    public class ScanWorldPosesTests
    {
        private const long Tps = 1000; // a tick is a millisecond
        private static readonly byte[] Sha = Enumerable.Range(1, 32).Select(i => (byte)i).ToArray();
        private static readonly byte[] OtherSha = Enumerable.Range(2, 32).Select(i => (byte)i).ToArray();
        private static readonly float Half = (float)Math.Sqrt(0.5);

        private static ReconScanPart Part(string name, Vector3 min, Vector3 max) =>
            new ReconScanPart(name, name, ReconScanTag.Measured, false, false, 0, min, max, 0f, new float[0], new float[0], new float[0], null, new int[0], null, null);

        // The second part's box: middle (0.4, 0.15, 0).
        private static readonly ReconScanPart[] Parts =
        {
            Part("table", new Vector3(0f, -0.5f, -0.2f), new Vector3(1f, 0.5f, -0.1f)),
            Part("box", new Vector3(0.3f, 0.1f, -0.1f), new Vector3(0.5f, 0.2f, 0.1f)),
        };

        private static WorldState World() => new WorldState(SceneDocumentTests.LoadShipped(), new byte[32]);
        private static WorldStatus Running => new WorldStatus(WorldStatus.FlagRunning | WorldStatus.FlagPhysics, 1, 0, 0, 0, 0, 0);
        private static ObjectPose Turned => new ObjectPose(2, 0, 0.5f, 0.25f, 0.3f, Half, 0, 0, Half); // 90 degrees about z

        private static ScanWorldPoses Loaded(byte[] sha)
        {
            var s = new ScanWorldPoses();
            s.SetScan(Parts, sha);
            return s;
        }

        private static Vector3 At(ScanPartPlace p, Vector3 v) => Vector3.Transform(v, new Quaternion(p.Qx, p.Qy, p.Qz, p.Qw)) + new Vector3(p.X, p.Y, p.Z);

        private static void Near(Vector3 want, Vector3 got, float within = 1e-6f) => Assert.True(Vector3.Distance(want, got) <= within, $"{got}, not {want}");

        private static void AsScanned(ScanPartPlace p)
        {
            Assert.False(p.Moved || p.Hidden);
            Assert.Equal((0f, 0f, 0f, 1f, 0f, 0f, 0f), (p.X, p.Y, p.Z, p.Qw, p.Qx, p.Qy, p.Qz));
        }

        [Fact]
        public void APose_TurnsThePartAboutTheMiddleOfItsBox_AndPutsThatMiddleThere()
        {
            WorldState world = World();
            world.ApplyStatus(Running, Sha);
            ScanWorldPoses scan = Loaded(Sha);
            Assert.True(world.Apply(Turned, 1));
            Assert.Equal(ScanWorldMode.Running, scan.Update(world, 0, Tps));
            Assert.True(scan[1].Moved);
            Near(new Vector3(0.5f, 0.25f, 0.3f), At(scan[1], new Vector3(0.4f, 0.15f, 0f)));     // the middle: at the pose
            Near(new Vector3(0.45f, 0.35f, 0.4f), At(scan[1], new Vector3(0.5f, 0.2f, 0.1f)));   // (+0.1, +0.05, +0.1) from it: turned to (-0.05, +0.1, +0.1)
            Near(new Vector3(0.55f, 0.15f, 0.2f), At(scan[1], new Vector3(0.3f, 0.1f, -0.1f)));  // the opposite corner
            AsScanned(scan[0]); // no frame has named the table

            // Half a turn about x, in place: y and z flip about the middle.
            Assert.True(world.Apply(new ObjectPose(2, 0, 0.4f, 0.15f, 0f, 0, 1, 0, 0), 2));
            scan.Update(world, 1, Tps);
            Assert.True(scan[1].Moved);
            Near(new Vector3(0.5f, 0.1f, -0.1f), At(scan[1], new Vector3(0.5f, 0.2f, 0.1f)));
        }

        [Theory]
        [InlineData(0.0018, 0.0, false)]
        [InlineData(0.0022, 0.0, true)]
        [InlineData(0.0, 0.9, false)]
        [InlineData(0.0, 1.1, true)]
        [InlineData(0.0, -1.1, true)]
        public void Moved_IsMoreThanTwoMillimetres_OrOneDegree(double metres, double degrees, bool moved)
        {
            WorldState world = World();
            world.ApplyStatus(Running, Sha);
            ScanWorldPoses scan = Loaded(Sha);
            double h = degrees * Math.PI / 360;
            world.Apply(new ObjectPose(2, 0, 0.4f, (float)(0.15 + metres), 0f, (float)Math.Cos(h), 0, (float)Math.Sin(h), 0), 1);
            scan.Update(world, 0, Tps);
            Assert.Equal(moved, scan[1].Moved);
        }

        [Fact]
        public void AnotherFilesWorld_LeavesEveryPartAsScanned()
        {
            WorldState world = World();
            ScanWorldPoses scan = Loaded(Sha);
            Assert.Equal(ScanWorldMode.None, scan.Update(world, 0, Tps)); // no status yet
            Assert.Equal(ScanWorldMode.None, scan.Update(null, 0, Tps));
            world.ApplyStatus(Running, OtherSha);
            Assert.True(world.Apply(Turned, 1));
            Assert.Equal(ScanWorldMode.None, scan.Update(world, 1, Tps));
            Assert.False(scan.Active);
            AsScanned(scan[1]);
            Assert.Equal(ScanWorldMode.None, new ScanWorldPoses().Update(world, 1, Tps)); // no scan
        }

        [Fact]
        public void ANewScan_StandsAsScanned_UntilAFrameOfItsOwnWorld()
        {
            WorldState world = World();
            world.ApplyStatus(Running, Sha);
            ScanWorldPoses scan = Loaded(Sha);
            world.Apply(Turned, 1_000_000);
            scan.Update(world, 0, Tps);
            Assert.True(scan[1].Moved);

            // The headset has the new scan before RobotHost runs it: nothing is a simulation.
            scan.SetScan(Parts, OtherSha);
            AsScanned(scan[1]);
            Assert.Equal(ScanWorldMode.None, scan.Update(world, 10, Tps));
            AsScanned(scan[1]);

            // RobotHost runs it: the old world's poses are gone, and a host whose clock began again is heard.
            Assert.True(world.ApplyStatus(Running, OtherSha));
            Assert.False(world.ApplyStatus(Running, OtherSha));
            Assert.Equal(ScanWorldMode.Running, scan.Update(world, 20, Tps));
            AsScanned(scan[1]);
            Assert.True(world.Apply(Turned, 5));
            scan.Update(world, 30, Tps);
            Assert.True(scan[1].Moved);

            // And back to the bench: as scanned again.
            world.ApplyStatus(Running, new byte[32]);
            Assert.Equal(ScanWorldMode.None, scan.Update(world, 40, Tps));
            AsScanned(scan[1]);
        }

        [Fact]
        public void HalfASecondWithoutFrames_IsStopped_AndAFrameTakesItBack()
        {
            WorldState world = World();
            world.ApplyStatus(Running, Sha);
            ScanWorldPoses scan = Loaded(Sha);
            world.Apply(Turned, 1);
            Assert.Equal(ScanWorldMode.Running, scan.Update(world, 100, Tps));
            Assert.Equal(ScanWorldMode.Running, scan.Update(world, 600, Tps));
            Assert.Equal(ScanWorldMode.Stopped, scan.Update(world, 601, Tps));
            Assert.True(scan.Active);
            Near(new Vector3(0.5f, 0.25f, 0.3f), At(scan[1], new Vector3(0.4f, 0.15f, 0f))); // it keeps its last place
            world.ApplyStatus(Running, Sha); // a status is no frame
            Assert.Equal(ScanWorldMode.Stopped, scan.Update(world, 700, Tps));
            world.Apply(Turned, 2);
            Assert.Equal(ScanWorldMode.Running, scan.Update(world, 701, Tps));

            // A simulation that never sends a frame is stopped too.
            ScanWorldPoses silent = Loaded(OtherSha);
            world.ApplyStatus(Running, OtherSha);
            Assert.Equal(ScanWorldMode.Running, silent.Update(world, 1000, Tps));
            Assert.Equal(ScanWorldMode.Stopped, silent.Update(world, 1501, Tps));
        }

        [Fact]
        public void AnIdTheScanDoesNotHave_ChangesNothing_AndAThingFarBelowTheTableIsHidden()
        {
            WorldState world = World();
            world.ApplyStatus(Running, Sha);
            ScanWorldPoses scan = Loaded(Sha);
            world.Apply(new ObjectPose(200, 0, 1, 1, 1, 1, 0, 0, 0), 1); // not in the bench scene either: it must still count as heard
            world.Apply(new ObjectPose(3, 0, 1, 1, 1, 1, 0, 0, 0), 1);
            world.Apply(new ObjectPose(0, 0, 1, 1, 1, 1, 0, 0, 0), 1);
            Assert.Equal(0, world.UnknownIds);
            scan.Update(world, 0, Tps);
            AsScanned(scan[0]);
            AsScanned(scan[1]);

            world.Apply(new ObjectPose(2, 0, 0.4f, 0.15f, -0.9f, 1, 0, 0, 0), 2); // on the floor: seen
            scan.Update(world, 1, Tps);
            Assert.False(scan[1].Hidden);
            world.Apply(new ObjectPose(2, 0, 0.4f, 0.15f, -5f, 1, 0, 0, 0), 3);
            scan.Update(world, 2, Tps);
            Assert.True(scan[1].Hidden);
        }

        [Fact]
        public void OnlyWhatTheFramesName_CanBeTakenByHand_AndOnlyInItsOwnWorld()
        {
            ReconScanPart[] parts =
            {
                Part("support", new Vector3(0f, -0.5f, -0.2f), new Vector3(1f, 0.5f, -0.1f)),
                Part("box", new Vector3(0.3f, 0.1f, -0.1f), new Vector3(0.5f, 0.2f, 0.1f)),
                Part("fixed", new Vector3(0.3f, -0.3f, -0.1f), new Vector3(0.5f, -0.2f, 0.1f)),
                Part("support_extension", new Vector3(0.9f, -0.5f, -0.2f), new Vector3(1.4f, 0.4f, -0.1f)),
            };
            WorldState world = World();
            var scan = new ScanWorldPoses();
            scan.SetScan(parts, Sha);
            Assert.Null(scan.Drag);
            world.ApplyStatus(Running, Sha);
            scan.Update(world, 0, Tps);
            Assert.Null(scan.Drag); // no frame yet
            world.Apply(new ObjectPose(2, 0, 0.4f, 0.15f, 0f, 1, 0, 0, 0), 1);
            scan.Update(world, 1, Tps);
            PointerDrag drag = scan.Drag!;
            double distance;
            Assert.Equal(0, drag.Hit(0.4, 0.15, 1, 0, 0, -1, world, out distance));
            Assert.Equal(0.9 - PointerDrag.ScannedMarginMeters, distance, 5);
            Assert.Equal(-1, drag.Hit(0.4, -0.25, 1, 0, 0, -1, world, out _)); // the fixed part
            Assert.Equal(-1, drag.Hit(0.8, 0, 1, 0, 0, -1, world, out _));     // the table

            // Taken and dragged far off the side: the middle stays over the table with its extension. The held one is kept.
            drag.Update(0, true, false, 0.4, 0.15, 1, 0, 0, -1, world);
            drag.Update(0, true, true, 0.4, 0.15, 1, 0, 0, -1, world);
            drag.Update(0, true, true, 5, 0.15, 1, 0, 0, -1, world);
            Assert.Equal((2, 1.4), (drag.DraggedId, Math.Round(drag.Preview.X, 6)));
            Near(new Vector3(1.4f, 0.15f, 0f), At(scan.PlaceAt(1, drag.Preview), new Vector3(0.4f, 0.15f, 0f)));
            world.Apply(new ObjectPose(3, 0, 0.4f, -0.25f, 0f, 1, 0, 0, 0), 2);
            scan.Update(world, 2, Tps);
            Assert.Same(drag, scan.Drag);
            drag.Update(0, true, false, 5, 0.15, 1, 0, 0, -1, world);
            scan.Update(world, 3, Tps);
            Assert.Equal(1, scan.Drag!.Hit(0.4, -0.25, 1, 0, 0, -1, world, out _)); // the frames name it now

            world.ApplyStatus(Running, OtherSha);
            scan.Update(world, 4, Tps);
            Assert.Null(scan.Drag);
        }

        [Fact]
        public void Updating_AllocatesNothing()
        {
            WorldState world = World();
            world.ApplyStatus(Running, Sha);
            ScanWorldPoses scan = Loaded(Sha);
            ObjectPose pose = Turned;
            long i = 0;
            float sum = 0;
            Teleop.Core.Tests.TestSupport.AllocationAssert.Zero(() =>
            {
                world.Apply(pose, i++);
                scan.Update(world, i, Tps);
                sum += scan[1].X;
            }, iterations: 1000);
        }

        // --- the joint port ---------------------------------------------------------------------------------------------------------

        private sealed class Socket : ITransport
        {
            public readonly List<byte[]> Sent = new List<byte[]>();
            public int MaxPayloadBytes => JointDatagram.MaxBytes;

            public void Reset()
            {
            }

            public bool Send(ReadOnlySpan<byte> payload, long nowTicks)
            {
                Sent.Add(payload.ToArray());
                return true;
            }

            public bool TryReceive(long nowTicks, Span<byte> destination, out int byteCount, out long arrivalTicks)
            {
                byteCount = 0;
                arrivalTicks = 0;
                return false;
            }
        }

        private static void Send(JointPortSideChannels side, long now, double delayMs, long sensed, params ObjectPose[] things)
        {
            var b = new byte[JointDatagram.MaxBytes];
            Assert.True(WorldCodec.TryEncodeFrame(1, sensed, 0, 1, things, b, out int n));
            Assert.True(side.TryHandle(b.AsSpan(0, n), now, delayMs));
        }

        private static void SendStatus(JointPortSideChannels side, long now, byte[] sha, uint edit = 0)
        {
            var b = new byte[JointDatagram.MaxBytes];
            Assert.True(WorldCodec.TryEncodeStatus(new WorldStatus(WorldStatus.FlagRunning, 1, 0, 0, edit, 0, 0), sha, 0, b, out int n));
            Assert.True(side.TryHandle(b.AsSpan(0, n), now, 0));
        }

        [Fact]
        public void TheOldWorldsFrames_StillWaitingInThePlayout_NeverReachTheNewOne()
        {
            var clock = new ManualClock(Tps);
            var side = new JointPortSideChannels(new Socket(), clock, World());
            SendStatus(side, 0, Sha);
            Send(side, 0, 100, 1, Turned);
            SendStatus(side, 10, OtherSha);
            side.Release(200);
            Assert.False(side.World!.TryGet(2, out _, out _));
            Send(side, 210, 0, 0, Turned);
            side.Release(210);
            Assert.True(side.World.TryGet(2, out _, out _));
        }

        [Fact]
        public void AnAppThatRestarted_DoesNotTakeTheLastRunsAnswerForItsReset()
        {
            var clock = new ManualClock(Tps);
            var socket = new Socket();
            var side = new JointPortSideChannels(socket, clock, World());
            SendStatus(side, 0, Sha, edit: 1); // RobotHost settled edit 1 of the app's last run
            Assert.True(side.RequestWorldEdit(WorldEditOp.ResetLayout, default, 0));
            side.SendDue(0);
            Assert.True(side.WorldEditPending);
            Assert.True(WorldCodec.TryDecodeEdit(Assert.Single(socket.Sent), out WorldEditOp op, out uint sequence, out _, out ObjectPose pose));
            Assert.Equal((WorldEditOp.ResetLayout, 2u, (byte)0), (op, sequence, pose.Id));
            Assert.Equal(2u, side.WorldEditSequence);
            SendStatus(side, 10, Sha, edit: 2);
            side.SendDue(10);
            Assert.False(side.WorldEditPending);
        }

        // --- a whole scan, played through the joint port ---------------------------------------------------------------------------------

        /// <summary>A push along the table, a fall onto the side and a lift, of every thing of the made-up scan at once.</summary>
        [Fact]
        public void AMadeUpScan_PlayedThroughTheJointPort_PutsEveryCornerWhereThePoseDoes()
        {
            byte[] file = File.ReadAllBytes(Path.Combine(SerialChainKinematicsTests.RepoRoot(), "robot", "recon", "golden", "scan-physics.tscan"));
            ReconScan scan = ReconScanDecoder.Decode(file);
            var frames = new List<(double T, float[][] Poses)>();
            for (int f = 0; f < 300; f++)
            {
                double s = f / 299.0, push = Math.Min(1, 3 * s), fall = Math.Clamp(3 * s - 1, 0, 1), lift = Math.Clamp(3 * s - 2, 0, 1);
                Quaternion q = Quaternion.CreateFromYawPitchRoll((float)(0.7 * push), (float)(0.4 * lift), (float)(Math.PI / 2 * fall));
                frames.Add((f / 50.0, scan.Parts.Select(p =>
                {
                    Vector3 m = (p.BoundsMin + p.BoundsMax) / 2;
                    return new[] { m.X + (float)(0.12 * push), m.Y - (float)(0.05 * push), m.Z + (float)(0.2 * lift - 0.02 * fall), q.W, q.X, q.Y, q.Z };
                }).ToArray()));
            }

            int[] parts = Enumerable.Range(0, scan.Parts.Count).ToArray();
            (double worst, int moved) = Play(file, scan, parts, frames);
            Assert.Equal(parts.Length, moved);
            Assert.True(worst < 1e-4, $"a corner is {worst * 1000:0.0000} mm off");
        }

        /// <summary>
        /// A recorded run of the simulation (not in the repo: the lab's data): TELEOP_SCAN_PLAY names a JSON file {names, t, pose},
        /// TELEOP_SCAN_PLAY_FILE its .tscan. Skipped without them.
        /// </summary>
        [ScanPlayFact]
        public void ARecordedRun_PlayedThroughTheJointPort_PutsEveryCornerWhereThePoseDoes()
        {
            byte[] file = File.ReadAllBytes(Environment.GetEnvironmentVariable("TELEOP_SCAN_PLAY_FILE")!);
            ReconScan scan = ReconScanDecoder.Decode(file);
            using JsonDocument doc = JsonDocument.Parse(File.ReadAllText(Environment.GetEnvironmentVariable("TELEOP_SCAN_PLAY")!));
            string[] names = doc.RootElement.GetProperty("names").Deserialize<string[]>()!;
            double[] t = doc.RootElement.GetProperty("t").Deserialize<double[]>()!;
            float[][][] pose = doc.RootElement.GetProperty("pose").Deserialize<float[][][]>()!;
            string[] table = scan.Parts.Select(p => p.Name).ToArray();
            int[] parts = names.Select(n => Array.IndexOf(table, n)).ToArray();
            Assert.DoesNotContain(-1, parts);
            for (int i = 0; i < parts.Length; i++)
            {
                ReconScanPart p = scan.Parts[parts[i]];
                float apart = Vector3.Distance((p.BoundsMin + p.BoundsMax) / 2, new Vector3(pose[0][i][0], pose[0][i][1], pose[0][i][2]));
                Console.WriteLine($"[scan play] {names[i]} starts {apart * 1000:0.00} mm from where it was scanned");
            }

            (double worst, int moved) = Play(file, scan, parts, t.Select((s, f) => (s, pose[f])).ToList());
            Console.WriteLine($"[scan play] {t.Length} frames, {names.Length} things, {moved} moved, the worst corner {worst * 1000:0.00000} mm off");
            Assert.True(moved >= 1);
            Assert.True(worst < 1e-4, $"a corner is {worst * 1000:0.0000} mm off");
        }

        private static (double WorstMetres, int Moved) Play(byte[] file, ReconScan scan, int[] parts, List<(double T, float[][] Poses)> frames)
        {
            byte[] sha = SHA256.HashData(file);
            var clock = new ManualClock(Tps);
            var side = new JointPortSideChannels(new Socket(), clock, World());
            var poses = new ScanWorldPoses();
            poses.SetScan(scan.Parts, sha);
            SendStatus(side, 0, sha);
            double worst = 0;
            var moved = new HashSet<int>();
            foreach ((double t, float[][] at) in frames)
            {
                long now = (long)(t * Tps);
                for (int first = 0; first < parts.Length; first += WorldCodec.MaxObjectsPerFrame)
                {
                    Send(side, now, 0, now, Enumerable.Range(first, Math.Min(WorldCodec.MaxObjectsPerFrame, parts.Length - first))
                        .Select(i => new ObjectPose((byte)(parts[i] + 1), 0, at[i][0], at[i][1], at[i][2], at[i][3], at[i][4], at[i][5], at[i][6])).ToArray());
                }

                side.Release(now);
                Assert.Equal(ScanWorldMode.Running, poses.Update(side.World, now, Tps));
                for (int i = 0; i < parts.Length; i++)
                {
                    ScanPartPlace place = poses[parts[i]];
                    if (place.Moved) moved.Add(i);
                    for (int corner = 0; corner < 8; corner++) worst = Math.Max(worst, CornerError(scan.Parts[parts[i]], at[i], place, corner));
                }

                for (int i = 0; i < scan.Parts.Count; i++)
                {
                    if (!parts.Contains(i)) AsScanned(poses[i]);
                }
            }

            return (worst, moved.Count);
        }

        /// <summary>A corner of the part's box, put there by the pose (rotation matrix, double) and by the place, apart by this much.</summary>
        private static double CornerError(ReconScanPart part, float[] pose, ScanPartPlace place, int corner)
        {
            Vector3 lo = part.BoundsMin, hi = part.BoundsMax;
            var v = new Vector3((corner & 1) == 0 ? lo.X : hi.X, (corner & 2) == 0 ? lo.Y : hi.Y, (corner & 4) == 0 ? lo.Z : hi.Z);
            double[] c = { v.X - ((double)lo.X + hi.X) / 2, v.Y - ((double)lo.Y + hi.Y) / 2, v.Z - ((double)lo.Z + hi.Z) / 2 };
            double n = Math.Sqrt(pose.Skip(3).Sum(a => (double)a * a)), w = pose[3] / n, x = pose[4] / n, y = pose[5] / n, z = pose[6] / n;
            double[,] r =
            {
                { 1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y) },
                { 2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x) },
                { 2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y) },
            };
            Vector3 got = At(place, v);
            double[] g = { got.X, got.Y, got.Z };
            double sum = 0;
            for (int i = 0; i < 3; i++)
            {
                double want = r[i, 0] * c[0] + r[i, 1] * c[1] + r[i, 2] * c[2] + pose[i];
                sum += (g[i] - want) * (g[i] - want);
            }

            return Math.Sqrt(sum);
        }

        private sealed class ScanPlayFactAttribute : FactAttribute
        {
            public ScanPlayFactAttribute()
            {
                if (string.IsNullOrEmpty(Environment.GetEnvironmentVariable("TELEOP_SCAN_PLAY"))) Skip = "TELEOP_SCAN_PLAY names no recorded run";
            }
        }
    }
}
