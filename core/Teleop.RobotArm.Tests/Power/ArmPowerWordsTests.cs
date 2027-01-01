using System;
using Teleop.RobotArm.Power;
using Teleop.RobotArm.Wire;

namespace Teleop.RobotArm.Tests.Power
{
    public class ArmPowerWordsTests
    {
        private const long Tps = 1000;

        /// <summary>A headset with its messages going out, and the robot's answers as the test gives them.</summary>
        private sealed class Rig
        {
            public readonly OperatorArmPower Power = new OperatorArmPower(Tps);
            public long Now;
            private uint _sequence;

            public Rig Run(long ms)
            {
                for (long end = Now + ms; Now < end;)
                {
                    Now += 10;
                    if (Power.TryTakeMessage(Now, out _, out uint s)) _sequence = s;
                }

                return this;
            }

            public Rig Status(ArmPowerState state, ArmPowerReason reason = ArmPowerReason.None)
            {
                Power.OnStatus(state, reason, _sequence, 12.4f, Now);
                return this;
            }

            public Rig Mode(OperatorMotionMode mode)
            {
                Power.SetMode(mode, Now);
                return this;
            }

            public void Says(ArmPowerSaying saying, string head, string line, string offReason = "")
            {
                Assert.Equal(saying, ArmPowerWords.Of(Power, Now));
                Assert.Equal(head, ArmPowerWords.Head(saying));
                Assert.Equal(line, ArmPowerWords.Line(saying, ArmPowerCodec.Describe(Power.Reason), offReason, 12));
            }
        }

        [Fact]
        public void OnAndPaused_AsBefore()
        {
            var rig = new Rig();
            rig.Run(10).Status(ArmPowerState.Holding).Mode(OperatorMotionMode.On).Says(ArmPowerSaying.On, "ROBOT ON", "press to park and relax");
            rig.Mode(OperatorMotionMode.Paused).Says(ArmPowerSaying.Paused, "PAUSED", "press to start · torque held");
            rig.Status(ArmPowerState.Relaxed).Mode(OperatorMotionMode.On).Says(ArmPowerSaying.Starting, "STARTING", "torque on…");
        }

        [Fact]
        public void ParkingAndRelaxed_AsBefore()
        {
            var rig = new Rig();
            rig.Run(10).Status(ArmPowerState.Holding).Mode(OperatorMotionMode.Off).Run(10);
            rig.Status(ArmPowerState.Parking).Says(ArmPowerSaying.Parking, "PARKING", "12° to the rest pose · press to start");
            rig.Status(ArmPowerState.Relaxed).Says(ArmPowerSaying.Relaxed, "ROBOT OFF", "relaxed · press to start");
            rig.Says(ArmPowerSaying.Relaxed, "ROBOT OFF", "headset taken off · press to start", "headset taken off");
        }

        [Fact]
        public void ARefusedOff_IsSaidUntilSomethingElseHappens()
        {
            string why = ArmPowerCodec.Describe(ArmPowerReason.PathCollides) + " · press to start";
            var rig = new Rig();
            rig.Run(10).Status(ArmPowerState.Holding).Mode(OperatorMotionMode.Off).Run(10).Status(ArmPowerState.Holding, ArmPowerReason.PathCollides);
            for (int i = 0; i < 30; i++)
            {
                rig.Says(ArmPowerSaying.NotOff, "ROBOT NOT OFF", why);
                rig.Run(1000).Status(ArmPowerState.Holding); // a heartbeat's answer
            }

            rig.Mode(OperatorMotionMode.Off); // asked again
            Assert.Equal(ArmPowerReason.None, rig.Power.Reason);
            rig.Run(10).Status(ArmPowerState.Holding, ArmPowerReason.PathCollides).Status(ArmPowerState.Holding);
            rig.Says(ArmPowerSaying.NotOff, "ROBOT NOT OFF", why);
            rig.Status(ArmPowerState.Parking).Says(ArmPowerSaying.Parking, "PARKING", "12° to the rest pose · press to start");
            rig.Status(ArmPowerState.Holding, ArmPowerReason.PathCollides).Mode(OperatorMotionMode.Paused);
            Assert.Equal(ArmPowerReason.None, rig.Power.Reason);
        }

        // After 3 s without a status nobody knows whether the arm is still on, whatever was said before.
        [Fact]
        public void ARobotSilentAfterARefusal_TheStateIsNotKnown()
        {
            var rig = new Rig();
            rig.Run(10).Status(ArmPowerState.Holding).Mode(OperatorMotionMode.Off).Run(10).Status(ArmPowerState.Holding, ArmPowerReason.PathCollides);
            rig.Run(2900);
            Assert.Equal(ArmPowerSaying.NotOff, ArmPowerWords.Of(rig.Power, rig.Now));
            rig.Run(200).Says(ArmPowerSaying.NoAnswer, "ROBOT OFF?", "no answer · press to start");
            Assert.Equal(ArmPowerReason.PathCollides, rig.Power.Reason);
            rig.Status(ArmPowerState.Holding);
            Assert.Equal(ArmPowerSaying.NotOff, ArmPowerWords.Of(rig.Power, rig.Now));
        }

        // In mode Off a press of the button always means ON.
        [Theory]
        [InlineData(ArmPowerSaying.Off)]
        [InlineData(ArmPowerSaying.Relaxed)]
        [InlineData(ArmPowerSaying.Parking)]
        [InlineData(ArmPowerSaying.NotOff)]
        [InlineData(ArmPowerSaying.Asking)]
        [InlineData(ArmPowerSaying.NoAnswer)]
        [InlineData(ArmPowerSaying.Holding)]
        public void OffTheButtonSaysThatAPressStarts(ArmPowerSaying saying) =>
            Assert.EndsWith("press to start", ArmPowerWords.Line(saying, "the way is blocked", "", 0));

        [Fact]
        public void ARequestWithoutAnAnswer_TheStateIsNotKnown()
        {
            var rig = new Rig();
            rig.Run(10).Status(ArmPowerState.Holding).Mode(OperatorMotionMode.Off);
            rig.Run(500).Says(ArmPowerSaying.Asking, "ROBOT OFF?", "waiting for the answer · press to start");
            rig.Run(600).Says(ArmPowerSaying.NoAnswer, "ROBOT OFF?", "no answer · press to start");
            rig.Run(5000).Says(ArmPowerSaying.NoAnswer, "ROBOT OFF?", "no answer · press to start");
        }

        [Fact]
        public void NoStatus_TheStateIsNotKnown()
        {
            var rig = new Rig();
            rig.Says(ArmPowerSaying.NoAnswer, "ROBOT OFF?", "no answer · press to start");
            rig.Run(5000).Says(ArmPowerSaying.NoAnswer, "ROBOT OFF?", "no answer · press to start");
            rig.Status(ArmPowerState.Relaxed).Run(2900).Says(ArmPowerSaying.Relaxed, "ROBOT OFF", "relaxed · press to start");
            rig.Run(200).Says(ArmPowerSaying.NoAnswer, "ROBOT OFF?", "no answer · press to start");
        }

        [Fact]
        public void HoldingWithNothingAsked_IsNotOff()
        {
            var rig = new Rig();
            rig.Run(10).Status(ArmPowerState.Holding).Says(ArmPowerSaying.Holding, "ARM HOLDING", "press to start");
        }

        [Fact]
        public void ARobotWithoutArmPower_AsBefore()
        {
            Assert.Equal("ROBOT OFF", ArmPowerWords.Head(ArmPowerSaying.Off));
            Assert.Equal("press to start", ArmPowerWords.Line(ArmPowerSaying.Off, "", "", 0));
        }

        // The words change nothing of when the robot is commanded: On, no hold waiting, and no parking or relaxed reported in the last 3 s.
        [Theory]
        [InlineData(ArmPowerReason.None)]
        [InlineData(ArmPowerReason.PathCollides)]
        public void WhenCommandsMayGo_DoesNotDependOnTheReason(ArmPowerReason reason)
        {
            var rig = new Rig();
            rig.Mode(OperatorMotionMode.Off).Run(10).Status(ArmPowerState.Holding, reason);
            Assert.False(rig.Power.MayCommand(rig.Now));
            rig.Mode(OperatorMotionMode.Paused);
            Assert.False(rig.Power.MayCommand(rig.Now));
            rig.Mode(OperatorMotionMode.On);
            Assert.True(rig.Power.MayCommand(rig.Now));
            rig.Run(10).Status(ArmPowerState.Holding, reason);
            Assert.True(rig.Power.MayCommand(rig.Now));
            rig.Status(ArmPowerState.Relaxed, reason);
            Assert.False(rig.Power.MayCommand(rig.Now));
            rig.Run(10).Status(ArmPowerState.Holding, reason);
            Assert.True(rig.Power.MayCommand(rig.Now));
            rig.Mode(OperatorMotionMode.Off).Run(10).Status(ArmPowerState.Relaxed).Mode(OperatorMotionMode.On);
            Assert.False(rig.Power.MayCommand(rig.Now));
        }

        [Fact]
        public void AskingWhatToSay_AllocatesNothing()
        {
            var rig = new Rig();
            rig.Run(10).Status(ArmPowerState.Holding);
            ArmPowerWords.Head(ArmPowerWords.Of(rig.Power, rig.Now));
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 1000; i++) ArmPowerWords.Head(ArmPowerWords.Of(rig.Power, rig.Now + i));
            Assert.Equal(before, GC.GetAllocatedBytesForCurrentThread());
        }
    }
}
