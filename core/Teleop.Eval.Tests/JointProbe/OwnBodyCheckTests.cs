using System;
using System.IO;
using System.Linq;
using System.Text.Json;
using Teleop.Eval.BuildProfile;
using Teleop.Eval.JointProbe;
using Teleop.RobotArm.Collision;
using Teleop.RobotArm.Kinematics;
using Teleop.RobotArm.Types;
using Teleop.RobotArm.Wire;
using Teleop.RobotArm.World;
using Xunit;

namespace Teleop.Eval.Tests.JointProbe
{
    /// <summary>docs/adr/0041: the chain check pushes with the headset app's own hand path, judged by RobotHost's own collision check.</summary>
    public class OwnBodyCheckTests
    {
        private const double Deg = Math.PI / 180;

        // Degrees: where the arm starts, a pose clear of the robot's body, and one with the forearm in it.
        private static readonly double[] Start = { 0, 90, -80, -115, 5 }, Clear = { 60, 8, -40, -43, 0 }, InTheBody = { 60, 33, -102, -6, 0 };
        private static readonly RobotArmProfile Profile = RobotArmProfileJson.Load(Path.Combine(Root, "core", "RobotProfiles", "jetrover.json"));

        private static string Root
        {
            get
            {
                DirectoryInfo? dir = new DirectoryInfo(AppContext.BaseDirectory);
                while (dir != null && !File.Exists(Path.Combine(dir.FullName, "core", "RobotProfiles", "jetrover.json"))) dir = dir.Parent;
                return dir!.FullName;
            }
        }

        private static ArmPose Pose(double[] degrees)
        {
            float[] q = degrees.Select(v => (float)(v * Deg)).ToArray();
            return new ArmPose(q[0], q[1], q[2], q[3], q[4]);
        }

        private static ArmPose[] Move(double[] from, double[] to) =>
            Enumerable.Range(0, 101).Select(k => Pose(from.Zip(to, (a, b) => a + (b - a) * k / 100).ToArray())).ToArray();

        /// <summary>A knot that asks for the wrist where the joints would have it.</summary>
        private static double[] Knot(double seconds, double[] degrees)
        {
            ArmPose q = Pose(degrees);
            System.Numerics.Vector3 at = ArmKinematics.Forward(Profile, q.BaseYaw, q.Proximal, q.Distal);
            return new double[] { seconds, at.X, at.Y, at.Z, q.Proximal + q.Distal + q.Wrist, q.Roll };
        }

        /// <summary>The hand goes along with the joints from one pose to the other, in <paramref name="seconds"/>.</summary>
        private static double[][] Along(double[] from, double[] to, double seconds) => Enumerable.Range(0, 31)
            .Select(k => Knot(seconds * k / 30, from.Zip(to, (a, b) => a + (b - a) * k / 30).ToArray())).ToArray();

        [Fact]
        public void CommandsThroughTheRobotsBody_AreRefused_AndClearOnesNot()
        {
            Assert.Null(OwnBodyCheck.Refusal(Profile, Move(Start, Clear)));
            Assert.Contains("against Body.", OwnBodyCheck.Refusal(Profile, Move(Clear, InTheBody)));
            Assert.NotNull(OwnBodyCheck.Refusal(Profile, Array.Empty<ArmPose>()));
        }

        [Fact]
        public void TheHandsSettings_AreTheApps()
        {
            using JsonDocument app = JsonDocument.Parse(File.ReadAllText(
                Path.Combine(Root, "unity", "Teleop.Bridge", "Runtime", "Resources", "jetrover_connection.json")));
            double Of(string name) => app.RootElement.GetProperty(name).GetDouble();
            Assert.Equal(Of("CommandRateHz"), OperatorHand.CommandsPerSecond);
            Assert.Equal(Of("ClutchScale"), OperatorHand.ClutchScale, 6);
            Assert.Equal(Of("ClutchMinHeightMeters"), OperatorHand.MinHeightMeters, 6);
            Assert.Equal(Of("GripperRollSign"), OperatorHand.RollSign, 6);
            Assert.Equal(Of("GripperRollLimitDegrees"), OperatorHand.RollLimitDegrees, 6);
        }

        [Fact]
        public void TheHandBringsTheArmWhereItAsks_AtTheAppsRate()
        {
            OperatorHand.Track track = OperatorHand.Run(Profile, Pose(Start), Along(Start, Clear, 3));
            Assert.Null(track.off);
            Assert.Null(track.refused);
            double[] last = track.rows[^1];
            for (int i = 0; i < 5; i++) Assert.InRange(last[i + 1] - Clear[i] * Deg, -0.01, 0.01);
            // 72 frames a second and at most 48 commands: every second frame
            Assert.All(track.rows.Zip(track.rows.Skip(1), (a, b) => b[0] - a[0]), dt => Assert.Equal(2 / OperatorHand.FramesPerSecond, dt, 6));
        }

        [Fact]
        public void AHandThatAsksForAPoseInTheRobotsBody_DoesNotGetIt_AndHearsWhy()
        {
            double[][] knots = Along(Clear, InTheBody, 2);
            OperatorHand.Track track = OperatorHand.Run(Profile, Pose(Clear), knots);
            Assert.NotNull(track.off);
            Assert.Equal("body", track.off_why);
            Assert.True(OperatorHand.Run(Profile, Pose(Clear), knots, strict: true).off_s < track.off_s);
        }

        /// <summary>The clutch keeps the wrist over its lowest height and the IK solves that exactly: the arm passed over what it should push.</summary>
        [Fact]
        public void AHandUnderTheClutchsLowestHeight_IsNotFollowed_ThoughTheIkIsExact()
        {
            double lowest = OperatorHand.MinHeightMeters;
            double[] Down(double seconds, double z) => new[] { seconds, 0.045, -0.166, z, -0.5, -1.49 }; // beside the robot, the gripper nearly level
            OperatorHand.Track track = OperatorHand.Run(Profile, Pose(new double[] { -75, 60, -80, -30, -85 }), new[] { Down(0, 0.1), Down(3, lowest + 0.01), Down(4, lowest - 0.045), Down(5, lowest - 0.045) });
            OperatorHand.Track.Span last = track.aside[^1];
            Assert.Equal("height", last.why);
            Assert.InRange(last.mm, 44, 47);
            Assert.InRange(last.from, 3.1, 3.4);
            Assert.Equal(("Exact", "height"), (track.off, track.off_why));
        }

        /// <summary>An arm that stops on the way is aside from there on, not only in the last frame: that one was all that the plan looked at.</summary>
        [Fact]
        public void EveryTimeAside_IsTold()
        {
            double[][] there = Along(Clear, InTheBody, 2), back = Along(InTheBody, Clear, 2);
            OperatorHand.Track track = OperatorHand.Run(Profile, Pose(Clear), there.Concat(back.Skip(1).Select(k => k.Select((v, i) => i == 0 ? v + 2 : v).ToArray())).ToArray());
            Assert.Contains(track.aside, a => a.why == "body" && a.from < 2 && a.to > 2 && a.mm > 10);
            Assert.Empty(OperatorHand.Run(Profile, Pose(Start), Along(Start, Clear, 3)).aside);
        }

        [Fact]
        public void TheGripperIsSentClosed_AsAFraction()
        {
            var hand = new OperatorHand(Profile, Pose(Start));
            JointTarget[] sent = hand.Command(hand.Frame(Knot(0, Start).Skip(1).ToArray()));
            Assert.Equal(6, sent.Length);
            Assert.Equal(1f, Assert.Single(sent, t => t.MotorId == Profile.Joints[Profile.TryGetJointIndex(JointRole.GripperMain)].MotorId).Angle);
        }

        private static readonly double[] Up = { 0, 0, 1 };

        private static ObjectPose At(double x, double z, double tiltDegrees = 0) =>
            new ObjectPose(1, 0, (float)x, 0, (float)z, (float)Math.Cos(tiltDegrees * Deg / 2), 0, (float)Math.Sin(tiltDegrees * Deg / 2), 0);

        [Theory]
        [InlineData(0.031, 0, 0, "pushed")]
        [InlineData(0.029, 0, 0, "slides under 30 mm")]
        [InlineData(0.050, -0.015, 90, "falls instead")] // tipped over
        [InlineData(0.050, 0, 90, "pushed")] // a ball that rolled
        [InlineData(0.050, -0.030, 5, "falls instead")] // off what it stood on
        public void APushIsJudgedByWhereTheThingEndsAndWhetherItFell(double x, double z, double tilt, string why) =>
            Assert.Equal(why, ScanProbeCommand.Judge(new[] { At(0, 0), At(x, z, tilt) }, Up).Why);

        [Fact]
        public void NothingToPush_IsNoPassAndNoFail()
        {
            Assert.Equal(0, ScanProbeCommand.Exit(new bool?[] { true, true }));
            Assert.Equal(3, ScanProbeCommand.Exit(new bool?[] { true, null }));
            Assert.Equal(1, ScanProbeCommand.Exit(new bool?[] { null, false }));
            Assert.Equal(1, ScanProbeCommand.Exit(Array.Empty<bool?>()));
        }
    }
}
