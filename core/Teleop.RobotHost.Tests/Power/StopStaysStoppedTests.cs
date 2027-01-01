using System;
using System.Collections.Generic;
using System.Linq;
using Teleop.RobotArm.Collision;
using Teleop.RobotArm.Power;
using Teleop.RobotArm.Types;
using Teleop.RobotArm.Wire;
using Teleop.RobotHost.Plant;
using Teleop.RobotHost.Power;

namespace Teleop.RobotHost.Tests.Power
{
    /// <summary>The headset's side (OperatorArmPower) and RobotHost's (ArmPowerController) joined: does a stop stay a stop?</summary>
    public class StopStaysStoppedTests
    {
        private const long Tps = 1_000_000_000;
        private const float Deg = MathF.PI / 180f;
        private static readonly double[] ClearRestDeg = { 0.0, 80.0, -100.0, -40.0, 0.0 };
        private static float[] Home()
        {
            ArmPose h = JetRoverCollisionModel.Instance.Home;
            return new[] { h.BaseYaw, h.Proximal, h.Distal, h.Wrist, h.Roll };
        }

        private static long T(double seconds) => (long)Math.Round(seconds * Tps);

        /// <summary>A simulated arm: each joint moves toward its last target at the commanded speed, and is read every step.</summary>
        private sealed class SimArm : IArmPowerPort
        {
            public readonly float[] Angles;
            public readonly long[] Sensed = Enumerable.Repeat(long.MinValue, 5).ToArray();
            public float[] Target;
            public float Speed;
            public bool Silent, Stuck;
            public readonly List<(bool On, long T)> Torque = new List<(bool, long)>();
            public readonly List<(ArmPowerState State, ArmPowerReason Reason, uint Echo, float Remaining, long T)> Statuses =
                new List<(ArmPowerState, ArmPowerReason, uint, float, long)>();
            public readonly List<(ArmPowerState From, ArmPowerState To, ArmPowerReason Reason, string Detail)> Changes =
                new List<(ArmPowerState, ArmPowerState, ArmPowerReason, string)>();
            public readonly List<JointTarget[]> Commands = new List<JointTarget[]>();
            public float FastestStepRad;
            private long _last = long.MinValue;

            public SimArm(float[] start)
            {
                Angles = (float[])start.Clone();
                Target = (float[])start.Clone();
            }

            public void Advance(long now)
            {
                float dt = _last == long.MinValue ? 0f : (now - _last) / (float)Tps;
                _last = now;
                if (!Stuck)
                {
                    for (int i = 0; i < Angles.Length; i++)
                    {
                        float step = Math.Clamp(Target[i] - Angles[i], -Speed * dt, Speed * dt);
                        Angles[i] += step;
                    }
                }

                if (!Silent) for (int i = 0; i < Sensed.Length; i++) Sensed[i] = now;
            }

            public void ReadArm(Span<float> angles, Span<long> sensedTicks)
            {
                Angles.CopyTo(angles);
                Sensed.CopyTo(sensedTicks);
            }

            public JointCommandOutcome CommandArm(ReadOnlySpan<JointTarget> targets, long now)
            {
                JointTarget[] copy = targets.ToArray();
                if (Commands.Count > 0)
                {
                    JointTarget[] previous = Commands[^1];
                    for (int i = 0; i < copy.Length; i++) FastestStepRad = MathF.Max(FastestStepRad, MathF.Abs(copy[i].Angle - previous[i].Angle));
                }

                Commands.Add(copy);
                for (int i = 0; i < copy.Length; i++) Target[i] = copy[i].Angle;
                Speed = copy[0].Speed;
                return JointCommandOutcome.Accepted;
            }

            public void SetTorque(bool on, long now) => Torque.Add((on, now));

            public void SendStatus(ArmPowerState state, ArmPowerReason reason, uint echoSequence, long echoOperatorTicks, float remainingDeg, long now) =>
                Statuses.Add((state, reason, echoSequence, remainingDeg, now));

            public void StateChanged(long now, ArmPowerState from, ArmPowerState to, ArmPowerReason reason, string detail) =>
                Changes.Add((from, to, reason, detail));
        }

        private sealed class Rig
        {
            public readonly SimArm Arm;
            public readonly ArmPowerController Power;
            public long Now;

            public Rig(float[]? start = null, double[]? restDeg = null, ArmPowerOptions? options = null, RobotArmProfile? profile = null)
            {
                Arm = new SimArm(start ?? Home());
                options ??= new ArmPowerOptions();
                if (options.RestPoseDegrees == null) options.RestPoseDegrees = restDeg ?? ClearRestDeg;
                Power = new ArmPowerController(profile ?? RobotArmProfile.JetRoverMeasuredDefault, options, Tps, Arm);
                Run(0.1);
            }

            /// <summary>The main loop, every 5 ms.</summary>
            public void Run(double seconds)
            {
                long end = Now + T(seconds);
                while (Now < end)
                {
                    Now += T(0.005);
                    Arm.Advance(Now);
                    Power.Tick(Now);
                }
            }

            public void Request(ArmPowerRequest request, uint sequence, string sender = "headset") =>
                Power.OnRequest(request, sequence, 1000 + sequence, Now, sender);
        }

        /// <summary>The headset's decisions against the rig's controller over a perfect link, a 50 Hz frame.</summary>
        private sealed class Joined
        {
            public readonly Rig Rig;
            public readonly OperatorArmPower Headset = new OperatorArmPower(Tps);
            public readonly List<(ArmPowerRequest Request, uint Sequence)> Sent = new List<(ArmPowerRequest, uint)>();
            private int _read;

            public Joined(Rig rig) => Rig = rig;

            public void Run(double seconds)
            {
                for (long end = Rig.Now + T(seconds); Rig.Now < end;)
                {
                    if (Headset.TryTakeMessage(Rig.Now, out ArmPowerRequest request, out uint sequence))
                    {
                        Sent.Add((request, sequence));
                        Rig.Request(request, sequence);
                    }

                    Rig.Run(0.02);
                    for (; _read < Rig.Arm.Statuses.Count; _read++)
                    {
                        var s = Rig.Arm.Statuses[_read];
                        Headset.OnStatus(s.State, s.Reason, s.Echo, s.Remaining, Rig.Now);
                    }
                }
            }

            public uint OffOnOff()
            {
                Run(1);
                Headset.SetMode(OperatorMotionMode.Off, Rig.Now);
                Run(1);
                Headset.SetMode(OperatorMotionMode.On, Rig.Now);
                Run(1);
                uint oldHold = Sent.Last(m => m.Request == ArmPowerRequest.Hold).Sequence;
                Headset.SetMode(OperatorMotionMode.Off, Rig.Now);
                return oldHold;
            }
        }

        [Fact]
        public void AnOldHoldArrivingLate_DoesNotStopThePark()
        {
            var j = new Joined(new Rig());
            uint oldHold = j.OffOnOff();
            j.Run(0.5);
            Assert.Equal(ArmPowerState.Parking, j.Rig.Power.State);
            j.Rig.Request(ArmPowerRequest.Hold, oldHold); // a late copy of the hold sent before this OFF
            j.Run(25);
            Assert.Equal(OperatorMotionMode.Off, j.Headset.Mode);
            Assert.Equal(ArmPowerState.Relaxed, j.Rig.Power.State);
        }

        [Fact]
        public void AnOldHoldArrivingLate_DoesNotSwitchTheTorqueOnAgain()
        {
            // At the rest pose already, so it is relaxed within a second.
            var j = new Joined(new Rig(ClearRestDeg.Select(d => (float)d * Deg).ToArray()));
            uint oldHold = j.OffOnOff();
            j.Run(1.5);
            Assert.Equal(ArmPowerState.Relaxed, j.Rig.Power.State);
            j.Rig.Request(ArmPowerRequest.Hold, oldHold);
            j.Run(5);
            Assert.False(j.Rig.Arm.Torque[^1].On);
            Assert.Equal(ArmPowerState.Relaxed, j.Rig.Power.State);
        }

        [Fact]
        public void AnOldHoldAfterAnOldOff_IsStillOld()
        {
            var rig = new Rig();
            rig.Request(ArmPowerRequest.Relax, 30);
            rig.Run(0.2);
            rig.Request(ArmPowerRequest.Relax, 10); // both overtaken on the way
            rig.Request(ArmPowerRequest.Hold, 20);
            Assert.Equal(ArmPowerState.Parking, rig.Power.State);
            Assert.NotEqual(20u, rig.Arm.Statuses[^1].Echo); // answered, but not as if it counted
        }

        [Theory]
        [InlineData(20u, 1030u, 3.0, "headset")] // later than 2 s: a headset that started again
        [InlineData(31u, 1031u, 0.02, "headset")] // newer
        [InlineData(20u, 1031u, 0.02, "headset")] // a smaller number, but sent later
        [InlineData(31u, 1020u, 0.02, "headset")]
        [InlineData(20u, 1020u, 0.02, "the PC")] // another sender's numbers say nothing
        public void AnyOtherHoldIsObeyed(uint sequence, long operatorTicks, double after, string sender)
        {
            var rig = new Rig();
            rig.Request(ArmPowerRequest.Relax, 30);
            rig.Run(after);
            Assert.NotEqual(ArmPowerState.Holding, rig.Power.State);
            rig.Power.OnRequest(ArmPowerRequest.Hold, sequence, operatorTicks, rig.Now, sender);
            Assert.Equal(ArmPowerState.Holding, rig.Power.State);
            Assert.Equal(sequence, rig.Arm.Statuses[^1].Echo);
        }

        [Fact]
        public void AnOldRelaxIsNeverIgnored()
        {
            var rig = new Rig();
            rig.Request(ArmPowerRequest.Relax, 30);
            rig.Run(0.2);
            rig.Request(ArmPowerRequest.Hold, 31);
            rig.Request(ArmPowerRequest.Relax, 10);
            Assert.Equal(ArmPowerState.Parking, rig.Power.State);
        }

        [Fact]
        public void ARefusedOff_StillSaysSoAfterTheNextHeartbeats()
        {
            var j = new Joined(new Rig());
            j.Run(1);
            j.Rig.Arm.Silent = true;
            j.Rig.Run(1);
            j.Headset.SetMode(OperatorMotionMode.Off, j.Rig.Now);
            j.Run(0.5);
            Assert.Equal(ArmPowerReason.BoardNotAnswering, j.Headset.Reason); // the refusal is shown at first
            j.Run(3);
            Assert.Equal(ArmPowerState.Holding, j.Rig.Power.State);
            Assert.False(j.Headset.RequestPending);
            Assert.Equal(ArmPowerReason.BoardNotAnswering, j.Headset.Reason);
        }
    }
}
