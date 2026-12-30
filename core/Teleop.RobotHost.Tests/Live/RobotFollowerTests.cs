#nullable enable
using System;
using System.Collections.Generic;
using System.Linq;
using Teleop.Core.Types;
using Teleop.RobotArm.Wire;
using Teleop.RobotHost.Live;
using Teleop.RobotHost.Plant;
using Xunit;

namespace Teleop.RobotHost.Tests.Live
{
    public class RobotFollowerTests
    {
        private const long Tps = 1_000_000_000;
        private static readonly byte[] Motors = { 1, 2, 3, 4, 5, 10 };

        /// <summary>An arm that goes to its last target at 1 rad/s, five milliseconds at a time.</summary>
        private sealed class Arm : IFollowPort
        {
            public readonly float[] At = new float[6];
            public readonly float[] Target = new float[6];
            public readonly List<(long At, JointTarget[] Targets)> Commands = new();
            public readonly List<ArmDriver> Drivers = new();
            public readonly List<string> Said = new();
            public JointCommandOutcome Answer = JointCommandOutcome.Accepted;
            public bool Stuck, Off;
            public int OtherClocks;
            public long Now;
            public readonly RobotFollower Follower;

            public Arm() => Follower = new RobotFollower(this, Motors, 10, Tps);

            public int ReadArm(Span<JointSample> joints)
            {
                if (Off) return 0;
                for (int i = 0; i < 6; i++) joints[i] = new JointSample(Motors[i], At[i], true);
                return 6;
            }

            public JointCommandOutcome Command(ReadOnlySpan<JointTarget> targets, long now)
            {
                Commands.Add((now, targets.ToArray()));
                if (Answer == JointCommandOutcome.Accepted) for (int i = 0; i < 6; i++) Target[i] = targets[i].Angle;
                return Answer;
            }

            public void OtherClock() => OtherClocks++;
            public void DriverChanged(ArmDriver driver, ReadOnlySpan<JointTarget> targets, long now) => Drivers.Add(driver);
            public void Say(string text) => Said.Add(text);
            public string WhyRefused() => "the table";

            /// <summary>With a report five times a second, half a second old, of a robot that stands at these joints; or none.</summary>
            public void Run(double seconds, float[]? robot, double headsetEvery = 0)
            {
                long end = Now + (long)(seconds * Tps), nextHeadset = Now;
                for (; Now < end; Now += Tps / 200)
                {
                    if (robot != null && Now % (Tps / 5) == 0) Hear(robot);
                    if (headsetEvery > 0 && Now >= nextHeadset)
                    {
                        nextHeadset += (long)(headsetEvery * Tps);
                        Follower.HeardHeadset(Now);
                    }

                    Follower.Tick(Now);
                    for (int i = 0; i < 6 && !Stuck; i++) At[i] += Math.Clamp(Target[i] - At[i], -0.005f, 0.005f);
                }
            }

            public void Hear(float[] robot) =>
                Follower.HeardRobot(Now - Tps / 2, Enumerable.Range(0, 6).Select(i => new JointSample(Motors[i], robot[i], true)).ToArray());
        }

        private static readonly float[] There = { 0.4f, -0.3f, 0.2f, 0.5f, -0.6f, 0.7f }, Elsewhere = { 0.4f, -0.5f, 0.2f, 0.5f, -0.6f, 0.7f };

        [Fact]
        public void WithNoHeadset_TheArmGoesToTheRobotsJoints_AndIsThenLeftAlone()
        {
            var arm = new Arm();
            arm.Run(3, There);
            for (int i = 0; i < 5; i++) Assert.InRange(arm.At[i], There[i] - RobotFollower.NearRadians, There[i] + RobotFollower.NearRadians);
            Assert.InRange(arm.At[5], 0.68f, 0.72f);
            Assert.All(arm.Commands[0].Targets, t => Assert.Equal(0f, t.Speed)); // the arm's normal speed
            int asked = arm.Commands.Count;
            Assert.InRange(asked, 5, 20); // 0.7 s of way at 20 a second
            arm.Run(3, There);
            Assert.Equal(asked, arm.Commands.Count);
            Assert.Equal(new[] { ArmDriver.Robot }, arm.Drivers);
        }

        [Fact]
        public void TheFirstHeadsetCommand_EndsItAtOnce_AndHalfASecondWithoutOneBeginsItAgain()
        {
            var arm = new Arm();
            arm.Run(0.3, There);
            Assert.NotEmpty(arm.Commands);
            int asked = arm.Commands.Count, clocks = arm.OtherClocks;
            arm.Run(2, Elsewhere, headsetEvery: 0.4);
            Assert.Equal(asked, arm.Commands.Count);
            Assert.Equal(clocks + 1, arm.OtherClocks); // the headset's stamps are of another clock, said once
            long last = arm.Now - (long)(0.4 * Tps);
            arm.Run(1, Elsewhere);
            Assert.True(arm.Commands.Count > asked);
            Assert.InRange(arm.Commands[asked].At, last + Tps / 2, last + (long)(0.56 * Tps));
            Assert.Equal(new[] { ArmDriver.Robot, ArmDriver.Headset, ArmDriver.Robot }, arm.Drivers);
        }

        [Fact]
        public void WithoutAFreshReport_NothingIsAsked()
        {
            var arm = new Arm();
            arm.Run(1, null);
            Assert.Empty(arm.Commands);
            arm.Stuck = true;
            arm.Hear(There); // its picture is half a second old
            arm.Run(1.45, null);
            int asked = arm.Commands.Count;
            Assert.True(asked > 0);
            arm.Run(0.2, null);
            Assert.InRange(arm.Commands.Count, asked, asked + 1);
            asked = arm.Commands.Count;
            arm.Run(2, null);
            Assert.Equal(asked, arm.Commands.Count);
            Assert.Equal(ArmDriver.Nobody, arm.Follower.Driver);
        }

        [Theory]
        [InlineData(JointCommandOutcome.Refused)]
        [InlineData(JointCommandOutcome.Held)]
        public void ARefusal_IsSaidOnce_AndTheNextDifferentReportIsTried(JointCommandOutcome refusal)
        {
            var arm = new Arm { Answer = refusal };
            arm.Run(2, There);
            Assert.Single(arm.Commands);
            Assert.Single(arm.Said);
            arm.Run(2, Elsewhere);
            Assert.Equal(2, arm.Commands.Count);
            Assert.Single(arm.Said);
            arm.Answer = JointCommandOutcome.Accepted;
            arm.Run(2, There);
            Assert.InRange(arm.At[1], There[1] - RobotFollower.NearRadians, There[1] + RobotFollower.NearRadians);
        }

        [Fact]
        public void AnArmThatIsHeldUp_IsLeftThere()
        {
            var arm = new Arm { Stuck = true };
            arm.Run(5, There);
            Assert.InRange(arm.Commands.Count, 25, 35);
            Assert.Single(arm.Said);
        }

        [Fact]
        public void AnArmThatTakesNoCommands_GetsNone()
        {
            var arm = new Arm { Off = true };
            arm.Run(1, There);
            Assert.Empty(arm.Commands);
            Assert.Equal(ArmDriver.Nobody, arm.Follower.Driver);
        }

        [Fact]
        public void JointsThatCannotBeUsed_CountForNothing()
        {
            var arm = new Arm();
            arm.Follower.HeardRobot(1, new[] { new JointSample(1, 0.5f, true) });
            arm.Run(0.2, null);
            arm.Hear(new[] { 0.4f, float.NaN, 0f, 0f, 0f, 0f });
            arm.Run(0.2, null);
            Assert.Empty(arm.Commands);
        }

        [Fact]
        public void ATick_AllocatesNothing()
        {
            var arm = new Arm { Stuck = true };
            var quiet = new Quiet();
            var follower = new RobotFollower(quiet, Motors, 10, Tps);
            var joints = Motors.Select(m => new JointSample(m, 0.5f, true)).ToArray();
            for (int warm = 0; warm < 2; warm++)
            {
                long before = GC.GetAllocatedBytesForCurrentThread();
                for (int i = 1; i < 1000; i++)
                {
                    long now = (warm * 1000 + i) * (Tps / 100);
                    follower.HeardRobot(now, joints);
                    if (i % 200 == 0) follower.HeardHeadset(now);
                    follower.Tick(now);
                }

                if (warm == 1) Assert.Equal(0, GC.GetAllocatedBytesForCurrentThread() - before);
            }

            Assert.True(quiet.Count > 10);
        }

        private sealed class Quiet : IFollowPort
        {
            public int Count;

            public int ReadArm(Span<JointSample> joints)
            {
                for (int i = 0; i < 6; i++) joints[i] = new JointSample(Motors[i], 0f, true);
                return 6;
            }

            public JointCommandOutcome Command(ReadOnlySpan<JointTarget> targets, long now)
            {
                Count++;
                return JointCommandOutcome.Accepted;
            }

            public void OtherClock()
            {
            }

            public void DriverChanged(ArmDriver driver, ReadOnlySpan<JointTarget> targets, long now)
            {
            }

            public void Say(string text)
            {
            }

            public string WhyRefused() => "";
        }
    }
}
