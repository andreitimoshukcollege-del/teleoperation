using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Numerics;
using Teleop.Eval.JointDrive;
using Teleop.RobotArm.Collision;
using Teleop.RobotArm.Types;

namespace Teleop.Eval.Tests.JointDrive
{
    /// <summary>joint-drive's scan and handeye scripts (docs/adr/0040 amendment 1): the wrist camera's slow, checked sweeps over the table.</summary>
    public class ScanScriptTests
    {
        private static readonly RobotArmProfile Profile = RobotArmProfile.JetRoverMeasuredDefault;
        private static readonly ArmCollisionModel Model = Profile.Collision!;
        private static readonly DriveEnvelope Envelope = DriveEnvelope.FromModel(Model, 15f * MathF.PI / 180f);

        private static DrivePlan Build(DriveScript script, float speed = 0.4f, double seconds = 600, ScanOptions? options = null, ArmPose? start = null)
        {
            Assert.True(DrivePlan.TryBuild(script, Profile, start ?? Model.Home, speed, seconds, 1, Envelope, out DrivePlan? plan, out string? error, scanOptions: options), error);
            return plan!;
        }

        public static IEnumerable<object[]> Scripts() => new[] { new object[] { DriveScript.Scan }, new object[] { DriveScript.HandEye } };

        [Theory]
        [MemberData(nameof(Scripts))]
        public void EveryLegAndPose_PassesTheModelWithTheCamera_AboveTheObjects_InsideTheEnvelope(DriveScript script)
        {
            var o = new ScanOptions();
            DrivePlan plan = Build(script, options: o);
            ArmCollisionModel raised = ScanScript.ModelFor(Model, o, raisedFloor: true);
            ArmCollisionModel camera = ScanScript.ModelFor(Model, o, raisedFloor: false);
            Assert.Equal(Model.Bodies.Length + 1, raised.Bodies.Length);
            Assert.Equal(ScanScript.TableTopZ(Model) + o.ObjectHeightMeters + ScanScript.TableAllowanceMeters, raised.FloorZ, 5);
            foreach (DriveLeg leg in plan.Legs)
            {
                ArmCollisionModel m = leg.Phase == LegPhase.Approach ? camera : raised;
                Assert.True(ScanScript.PathValid(Profile, m, leg.Phase == LegPhase.Script ? Envelope : null, leg.From, leg.To, out string why),
                    $"{leg.Start:0.0} s {leg.Phase}: {why}");
                // And by the robot's own model, which RobotHost checks every command against.
                Assert.True(DrivePlan.PathValid(Profile, Model, null, leg.From, leg.To), $"{leg.Start:0.0} s");
            }

            // Every 48 Hz sample, not only the legs' ends, holds every part of the arm and the camera over the objects' top.
            ScanScript.Clearances(plan, Profile, Model, o, out float lowest, out float lowestCamera, out _);
            Assert.True(lowest - Model.Margin >= raised.FloorZ - 1e-4f, $"lowest {lowest:0.000} m");
            Assert.True(lowestCamera > raised.FloorZ, $"camera lowest {lowestCamera:0.000} m");
        }

        [Theory]
        [MemberData(nameof(Scripts))]
        public void NoJointEverMovesFasterThanHalfARadianASecond(DriveScript script)
        {
            DrivePlan plan = Build(script, speed: 0.5f);
            foreach (DriveLeg leg in plan.Legs.Where(l => l.Duration > 0))
            {
                double peak = leg.From.MaxJointDelta(leg.To) / leg.Duration * 1.875; // minimum jerk peaks at 15/8 of its mean
                Assert.True(peak <= ScanScript.MaxSpeedRadPerSec + 1e-3, $"{leg.Start:0.0} s {leg.Phase}: {peak:0.000} rad/s");
                Assert.True(float.IsNaN(leg.Speed) || leg.Speed <= ScanScript.MaxSpeedRadPerSec + 1e-6f, $"{leg.Start:0.0} s commands {leg.Speed} rad/s");
            }

            ScanScript.Clearances(plan, Profile, Model, new ScanOptions(), out _, out _, out double fastest);
            Assert.True(fastest <= ScanScript.MaxSpeedRadPerSec + 1e-3, $"{fastest:0.000} rad/s commanded");
            Assert.True(plan.Legs.Where(l => l.Phase == LegPhase.Script).All(l => !l.Linear && float.IsNaN(l.GripperTo)), "minimum-jerk legs, the gripper left as it is");
        }

        [Fact]
        public void AFasterSpeed_IsRefused_ByThePlannerAndTheCommand()
        {
            Assert.False(DrivePlan.TryBuild(DriveScript.Scan, Profile, Model.Home, 0.6f, 600, 1, Envelope, out _, out string? error));
            Assert.Contains("at most 0.5 rad/s", error);
            var err = new StringWriter();
            TextWriter old = Console.Error;
            Console.SetError(err);
            try
            {
                Assert.Equal(64, JointDriveCommand.Run(new[] { "joint-drive", "--script", "scan", "--speed", "1", "--dry-run" }));
                Assert.Equal(64, JointDriveCommand.Run(new[] { "joint-drive", "--script", "waypoints", "--speed", "1", "--dry-run", "--object-height-cm", "10" }));
                Assert.Equal(64, JointDriveCommand.Run(new[] { "joint-drive", "--script", "scan", "--speed", "0.4", "--plot", "x.svg", "--remote-host", "127.0.0.1", "--confirm-hardware-motion" }));
            }
            finally
            {
                Console.SetError(old);
            }

            Assert.Contains("--speed must be at most 0.5 rad/s", err.ToString());
            Assert.Contains("are for --script scan or handeye", err.ToString());
            Assert.Contains("--plot draws a dry run's path", err.ToString());
        }

        [Theory]
        [MemberData(nameof(Scripts))]
        public void ItHoldsAtEveryViewpoint_AndLooksAtTheTableWithinTheCamerasRange(DriveScript script)
        {
            var o = new ScanOptions();
            DrivePlan plan = Build(script, options: o);
            int expected = script == DriveScript.Scan ? ScanScript.ScanRings.Length * ScanScript.ScanYawsDeg.Length : ScanScript.HandEyeRings.Length * (ScanScript.HandEyeYawsDeg.Length + 2);
            Assert.True(plan.ScanViewpoints.Count >= expected - 2, $"{plan.ScanViewpoints.Count} of {expected}: {string.Join("; ", plan.ScanSkipped)}");
            Assert.Equal(expected, plan.ScanViewpoints.Count + plan.ScanSkipped.Count);
            float table = ScanScript.TableTopZ(Model);
            foreach (ScanViewpoint v in plan.ScanViewpoints)
            {
                // The arm is at the viewpoint and still for the whole hold.
                for (double t = v.Arrive + 0.01; t < v.Arrive + o.HoldSeconds - 0.01; t += 0.1)
                    Assert.True(plan.Sample(t).MaxJointDelta(v.Pose) < 1e-5f, $"viewpoint {v.Index} moves during its hold at {t:0.00} s");
                Assert.InRange(v.Range, ScanScript.MinRangeMeters, ScanScript.MaxRangeMeters);
                Assert.Equal(table, v.Hit.Z, 4);
                ScanScript.CameraPose(Profile, v.Pose, o, out Vector3 cam, out Vector3 fwd, out _, out _);
                Assert.True(Vector3.Distance(cam, v.Camera) < 1e-5f);
                Assert.InRange(MathF.Asin(-fwd.Z) * 180f / MathF.PI, -v.CameraPitchDeg - 0.5f, -v.CameraPitchDeg + 0.5f);
                Assert.InRange(ScanScript.CameraPitchDeg(Profile, v.Pose, o), v.CameraPitchDeg - 0.5f, v.CameraPitchDeg + 0.5f);
                Assert.True(Envelope.Contains(v.Pose));
                Assert.Equal(0f, v.Pose.Roll);
            }
        }

        [Fact]
        public void TheScan_CoversTheTableInFront_FromManyDirections()
        {
            DrivePlan plan = Build(DriveScript.Scan);
            List<ScanViewpoint> vs = plan.ScanViewpoints.ToList();
            // The axes meet the table from 0.3 m to 0.55 m out, across 100+ degrees of yaw, at three distinct pitches.
            Assert.InRange(vs.Min(v => new Vector2(v.Hit.X, v.Hit.Y).Length()), 0.30f, 0.38f);
            Assert.InRange(vs.Max(v => new Vector2(v.Hit.X, v.Hit.Y).Length()), 0.50f, 0.60f);
            Assert.True(vs.Max(v => v.YawDeg) - vs.Min(v => v.YawDeg) >= 100f);
            Assert.Equal(3, vs.Select(v => v.CameraPitchDeg).Distinct().Count());
        }

        [Fact]
        public void TheHandEyeSweep_KeepsTheBoardInView_AndTurnsTheCameraAboutTwoAxes()
        {
            var o = new ScanOptions();
            DrivePlan plan = Build(DriveScript.HandEye, options: o);
            Vector3[] board = ScanScript.BoardCorners(o, ScanScript.TableTopZ(Model));
            var forwards = new List<Vector3>();
            foreach (ScanViewpoint v in plan.ScanViewpoints)
            {
                ScanScript.CameraPose(Profile, v.Pose, o, out Vector3 cam, out Vector3 fwd, out Vector3 up, out Vector3 right);
                Assert.True(ScanScript.InView(cam, fwd, up, right, board, 4f), $"viewpoint {v.Index}: the board leaves the image");
                forwards.Add(fwd);
            }

            // A hand-eye solve needs rotations about non-parallel axes: here the base yaw (vertical) and the pitch (horizontal).
            float yawSpread = forwards.Max(f => MathF.Atan2(f.Y, f.X)) - forwards.Min(f => MathF.Atan2(f.Y, f.X));
            float pitchSpread = forwards.Max(f => MathF.Asin(-f.Z)) - forwards.Min(f => MathF.Asin(-f.Z));
            Assert.True(yawSpread * 180f / MathF.PI >= 25f, $"yaw spread {yawSpread * 180f / MathF.PI:0} deg");
            Assert.True(pitchSpread * 180f / MathF.PI >= 15f, $"pitch spread {pitchSpread * 180f / MathF.PI:0} deg");
        }

        [Theory]
        [MemberData(nameof(Scripts))]
        public void APlan_IsDeterministic(DriveScript script)
        {
            DrivePlan a = Build(script), b = Build(script);
            Assert.Equal(a.Legs.Count, b.Legs.Count);
            for (int i = 0; i < a.Legs.Count; i++)
            {
                Assert.Equal(a.Legs[i].Start, b.Legs[i].Start);
                Assert.Equal(a.Legs[i].Duration, b.Legs[i].Duration);
                Assert.Equal(0f, a.Legs[i].To.MaxJointDelta(b.Legs[i].To));
            }
        }

        [Fact]
        public void TallerObjects_RaiseTheScan_AndTooTallLeavesNothing()
        {
            DrivePlan low = Build(DriveScript.Scan, options: new ScanOptions { ObjectHeightMeters = 0.05f });
            DrivePlan high = Build(DriveScript.Scan, options: new ScanOptions { ObjectHeightMeters = 0.15f });
            ScanScript.Clearances(low, Profile, Model, new ScanOptions(), out float lowLowest, out _, out _);
            ScanScript.Clearances(high, Profile, Model, new ScanOptions(), out float highLowest, out _, out _);
            Assert.True(highLowest > lowLowest, $"{highLowest:0.000} vs {lowLowest:0.000}");
            Assert.False(DrivePlan.TryBuild(DriveScript.Scan, Profile, Model.Home, 0.4f, 600, 1, Envelope, out _, out string? error,
                scanOptions: new ScanOptions { ObjectHeightMeters = 0.25f }));
            Assert.Contains("viewpoints can be taken", error);
        }

        [Fact]
        public void AYawFloor_KeepsEveryViewpointLeftOfIt_AndNeverWidensPastMinus60()
        {
            // The column at the robot's right (ScanOptions.MinYawDeg): 2026-12-02 ran the scan at -40 and the third board at -30.
            var o = new ScanOptions { MinYawDeg = -40f };
            List<ScanViewpoint> scan = Build(DriveScript.Scan, options: o).ScanViewpoints.ToList();
            Assert.All(scan, v => Assert.True(v.YawDeg >= -40f, $"{v.Ring} at yaw {v.YawDeg}"));
            Assert.Equal(-40f, scan.Min(v => v.YawDeg));
            Assert.Equal(60f, scan.Max(v => v.YawDeg));
            Assert.True(scan.Count < Build(DriveScript.Scan).ScanViewpoints.Count());
            var right = new ScanOptions { MinYawDeg = -40f, Board = new Vector2(0.33f, -0.19f) };
            List<ScanViewpoint> sweep = Build(DriveScript.HandEye, options: right).ScanViewpoints.ToList();
            Assert.All(sweep, v => Assert.True(v.YawDeg >= -40f, $"{v.Ring} at yaw {v.YawDeg}"));
            Assert.Throws<ArgumentException>(() => new ScanOptions { MinYawDeg = -61f }.Validate());
        }

        [Fact]
        public void ASessionTooShort_IsRefused_WithTheTimeItNeeds()
        {
            Assert.False(DrivePlan.TryBuild(DriveScript.Scan, Profile, Model.Home, 0.4f, 20, 1, Envelope, out _, out string? error));
            Assert.Contains("give --seconds", error);
        }

        [Fact]
        public void FromTheRestPose_ItApproachesHome_WithTheCameraChecked()
        {
            // Where ROBOT OFF parks the arm (the wrist past its range, as it rests): the approach escapes it, then the scan runs.
            const float d = MathF.PI / 180f;
            var rest = new ArmPose(1.44f * d, 91.16f * d, -80.52f * d, -118.48f * d, 5.76f * d); // in the zeros of 2026-12-20
            DrivePlan plan = Build(DriveScript.Scan, start: rest);
            Assert.Equal(LegPhase.Approach, plan.Legs[0].Phase);
            Assert.True(plan.ScanViewpoints.Count > 0);
        }

        [Fact]
        public void FromTheArmSaggedOntoItsSupport_ItLiftsItClear_ThenScans()
        {
            // 2026-12-20 (run 20261220T211908Z): ROBOT OFF switched the torque off within the park's tolerance and the arm sagged
            // onto its support, the gripper on Body.14 by the model (the observer's readings during the still). The scan refused at
            // its first leg: the camera's check did not allow the contacts the approach's escape starts from, as the approach does.
            var o = new ScanOptions { MountPosition = new Vector3(0.0955f, -0.0027f, 0.0344f), MountPitchDown = 0.63f * MathF.PI / 180f };
            var sagged = new ArmPose(0.0209f, 1.5415f, -1.5142f, -2.0022f, 0.0922f);
            ArmCollisionModel camera = ScanScript.ModelFor(Model, o, raisedFloor: false);
            Assert.False(ArmCollision.IsValid(Profile, Model, sagged)); // it rests on something
            Assert.NotNull(ArmContacts.AllowPoseContacts(Profile, camera, sagged, out _)); // and on nothing else

            DrivePlan plan = Build(DriveScript.Scan, options: o, start: sagged);
            DriveLeg escape = plan.Legs[0];
            Assert.Equal(LegPhase.Approach, escape.Phase);
            Assert.Equal(0, escape.Duration); // a step, commanded at once: RobotHost refuses a commanded pose that collides
            Assert.True(ScanScript.PoseValid(Profile, camera, escape.To, out string why), why);
            for (int i = 1; i < plan.Legs.Count; i++)
            {
                DriveLeg leg = plan.Legs[i];
                Assert.True(ScanScript.PathValid(Profile, leg.Phase == LegPhase.Approach ? camera : ScanScript.ModelFor(Model, o, raisedFloor: true),
                    leg.Phase == LegPhase.Script ? Envelope : null, leg.From, leg.To, out why), $"{leg.Start:0.0} s {leg.Phase}: {why}");
            }

            Assert.True(plan.ScanViewpoints.Count > 0);
        }

        [Fact]
        public void AStartThatCollidesWithMoreThanASupport_IsStillRefused()
        {
            // The camera's contact allowance is the approach's: fixed boxes the pose already touches, nothing else. The upper arm
            // folded into the forearm is no support.
            const float d = MathF.PI / 180f;
            var folded = new ArmPose(0f, 60f * d, -175f * d, 30f * d, 0f);
            Assert.False(DrivePlan.TryBuild(DriveScript.Scan, Profile, folded, 0.4f, 600, 1, Envelope, out _, out string? error,
                scanOptions: new ScanOptions()));
            Assert.Contains("Move the arm", error);
        }

        [Fact]
        public void TheDryRun_PrintsEveryViewpoint_AndDrawsThePath()
        {
            string svg = Path.Combine(Path.GetTempPath(), $"scan-{Guid.NewGuid():N}.svg");
            var output = new StringWriter();
            TextWriter old = Console.Out;
            Console.SetOut(output);
            int code;
            try
            {
                code = JointDriveCommand.Run(new[] { "joint-drive", "--script", "scan", "--speed", "0.4", "--seconds", "600", "--dry-run", "--plot", svg });
            }
            finally
            {
                Console.SetOut(old);
            }

            try
            {
                Assert.Equal(0, code);
                string text = output.ToString();
                Assert.Contains("viewpoints, each held 1.5 s", text);
                Assert.Contains("lowest point of the arm or camera", text);
                Assert.Contains("dry run: nothing was sent", text);
                string drawing = File.ReadAllText(svg);
                Assert.StartsWith("<svg", drawing);
                Assert.Contains("<polyline", drawing);
                Assert.Contains("objects up to 15 cm", drawing);
            }
            finally
            {
                File.Delete(svg);
            }
        }
    }
}
