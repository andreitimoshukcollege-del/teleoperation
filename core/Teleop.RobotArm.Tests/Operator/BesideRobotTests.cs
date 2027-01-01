using System;
using Teleop.RobotArm.Operator;
using Teleop.RobotArm.Power;
using Teleop.RobotArm.Wire;
using Xunit;

namespace Teleop.RobotArm.Tests.Operator
{
    /// <summary>Who is commanded, what is drawn and what is said beside the robot (docs/adr/0041 section 8, gate P2).</summary>
    public class BesideRobotTests
    {
        private const long Tps = 1_000_000;
        private const double Frame = 1.0 / 72;
        private const float Degree = (float)(Math.PI / 180);

        /// <summary>Two links whose frames come every 20 ms until they are stopped, seen at 72 frames a second.</summary>
        private sealed class World
        {
            public readonly BesideRobot Beside;
            public OperatorMotionMode Mode = OperatorMotionMode.On;
            public BesideHost Robot = Host(), Copy = Host();
            public BesideTable Table = new BesideTable { ScanWorldDrawn = true };
            public bool RobotFrames = true, CopyJoints = true, CopyThings = true;
            private double _robotAt, _jointsAt, _thingsAt;
            private int _frames;

            public World(bool copy = true) => Beside = new BesideRobot(copy, Tps);

            public double Now => _frames * Frame;

            private static BesideHost Host() => new BesideHost
            {
                Synced = true, MayCommand = true, ArmPower = OperatorArmState.Holding, ArmPowerReasonText = "", ArmMeasured = true,
                BaseYaw = 0.1f, Proximal = 1.2f, Distal = -0.7f, WristPitch = -1.1f, WristRoll = 0.2f,
            };

            public void Step()
            {
                _frames++;
                double last = Math.Floor(Now / 0.02) * 0.02;
                if (RobotFrames) _robotAt = last;
                if (CopyJoints) _jointsAt = last;
                if (CopyThings) _thingsAt = last;
                Robot.SecondsSinceLastFrame = (float)(Now - _robotAt);
                Copy.SecondsSinceLastFrame = (float)(Now - _jointsAt);
                Table.SecondsSinceLastFrame = (float)(Now - _thingsAt);
                Beside.Update((long)(Now * Tps), Mode, Robot, Copy, Table);
            }

            public World Run(double seconds)
            {
                for (double end = Now + seconds; Now < end;) Step();
                return this;
            }

            /// <summary>Seconds until the stage is reached; fails after ten.</summary>
            public double Until(BesideStage stage)
            {
                double from = Now;
                while (Beside.Stage != stage)
                {
                    Step();
                    Assert.True(Now - from < 10, $"never {stage}: {Beside.Stage} {Beside.Text}");
                }

                return Now - from;
            }

            public void Is(BesideStage stage, string? text)
            {
                Assert.Equal((stage, text), (Beside.Stage, Beside.Text));
                Assert.Equal(stage == BesideStage.Together, Beside.DrawCopy);
                Assert.Equal(stage == BesideStage.Together, Beside.CommandCopy);
                if (stage != BesideStage.Together) Assert.False(Beside.DrawFaintRobot);
            }
        }

        private static World Together()
        {
            var w = new World();
            w.Until(BesideStage.Together);
            return w;
        }

        [Fact]
        public void TogetherBeginsAfterHalfASecondOfEverythingInOrder()
        {
            var w = new World();
            w.Is(BesideStage.Waiting, BesideRobot.NoConnectionText);
            Assert.InRange(w.Until(BesideStage.Together), 0.5, 0.5 + 2.5 * Frame);
            w.Is(BesideStage.Together, null);
            Assert.True(w.Beside.DrawFaintRobot);
        }

        // Gate P2: the copy is no longer drawn at most half a second after its last frame, at 72 frames a second.
        [Theory]
        [InlineData(true, false)]
        [InlineData(false, true)]
        [InlineData(true, true)]
        public void TheCopyIsGoneHalfASecondAfterItsLastFrameAndComesBack(bool joints, bool things)
        {
            World w = Together();
            w.Run(3);
            w.Is(BesideStage.Together, null);
            if (joints) w.CopyJoints = false;
            if (things) w.CopyThings = false;
            double silentFrom = w.Now; // the last frame came at or before this moment
            while (w.Beside.DrawCopy)
            {
                w.Step();
                Assert.True(w.Now - silentFrom <= 0.5, "still drawn after half a second");
            }

            Assert.True(w.Now - silentFrom > 0.25, "one late frame isn't a loss");
            w.Is(BesideStage.Lost, BesideRobot.LostText);
            w.Run(5).Is(BesideStage.Lost, BesideRobot.LostText);
            (w.CopyJoints, w.CopyThings) = (true, true);
            Assert.InRange(w.Until(BesideStage.Together), 1, 1 + 2.5 * Frame);
            w.Is(BesideStage.Together, null);
        }

        [Fact]
        public void AFrameAFewTenthsLateIsNoLoss()
        {
            World w = Together();
            (w.CopyJoints, w.CopyThings) = (false, false);
            w.Run(0.24).Is(BesideStage.Together, null);
        }

        [Fact]
        public void WhatStandsInTheWayIsSaid()
        {
            var w = new World();
            w.Copy.Synced = false;
            w.Run(2).Is(BesideStage.Waiting, BesideRobot.NoConnectionText);
            w.Copy.Synced = true;
            w.CopyJoints = false;
            w.Run(2).Is(BesideStage.Waiting, BesideRobot.NoConnectionText);
            w.CopyJoints = true;
            w.Table.ScanWorldDrawn = false;
            w.Run(2).Is(BesideStage.Waiting, BesideRobot.NoTableText);
            w.Table.ScanWorldDrawn = true;
            w.CopyThings = false;
            w.Run(2).Is(BesideStage.Waiting, BesideRobot.NoTableText);
            w.CopyThings = true;
            w.Copy.MayCommand = false;
            w.Run(2).Is(BesideStage.Waiting, BesideRobot.ArmOffText);
            w.Copy.MayCommand = true;
            w.Copy.ArmMeasured = false;
            w.Run(2).Is(BesideStage.Waiting, BesideRobot.ArmElsewhereText);
            w.Copy.ArmMeasured = true;
            Assert.InRange(w.Until(BesideStage.Together), 0.5, 0.5 + 2.5 * Frame);
        }

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        [InlineData(4)]
        public void AnArmThreeDegreesOffIsNeverOffered(int joint)
        {
            var w = new World();
            void Off(float degrees)
            {
                w.Copy = w.Robot;
                switch (joint)
                {
                    case 0: w.Copy.BaseYaw += degrees * Degree; break;
                    case 1: w.Copy.Proximal -= degrees * Degree; break;
                    case 2: w.Copy.Distal += degrees * Degree; break;
                    case 3: w.Copy.WristPitch -= degrees * Degree; break;
                    default: w.Copy.WristRoll += degrees * Degree; break;
                }
            }

            Off(3);
            for (int i = 0; i < 72 * 60; i++)
            {
                w.Step();
                Assert.False(w.Beside.DrawCopy || w.Beside.CommandCopy);
            }

            w.Is(BesideStage.Waiting, BesideRobot.ArmElsewhereText);
            Off(float.NaN);
            w.Run(2).Is(BesideStage.Waiting, BesideRobot.ArmElsewhereText);
            Off(1.5f);
            w.Until(BesideStage.Together);
        }

        [Fact]
        public void AnythingAmissInTheHoldStartsItAgain()
        {
            var w = new World();
            w.Run(0.4);
            w.Copy.Proximal += 3 * Degree;
            w.Step();
            w.Copy.Proximal -= 3 * Degree;
            Assert.InRange(w.Until(BesideStage.Together), 0.5, 0.5 + 2.5 * Frame);
        }

        [Fact]
        public void ArmsApartWhileTheHandMovesStayTogether()
        {
            World w = Together();
            w.Copy.BaseYaw += 10 * Degree;
            w.Run(3).Is(BesideStage.Together, null);
        }

        [Fact]
        public void TheCopysArmLetGoEndsItAndSaysSo()
        {
            World w = Together();
            w.Copy.MayCommand = false;
            w.Step();
            w.Is(BesideStage.Waiting, BesideRobot.ArmOffText);
            w.Copy.MayCommand = true;
            Assert.InRange(w.Until(BesideStage.Together), 1, 1 + 2.5 * Frame);
        }

        [Fact]
        public void EachOfTheRobotsReasonsWins()
        {
            void Case(Action<World> change, string text)
            {
                World w = Together();
                BesideHost before = w.Robot;
                w.Table.Person = true;
                change(w);
                w.Step();
                w.Is(BesideStage.RobotFirst, text);
                // The copy's own trouble at the same time is not what is said.
                (w.CopyJoints, w.CopyThings) = (false, false);
                w.Run(2).Is(BesideStage.RobotFirst, text);
                (w.CopyJoints, w.CopyThings, w.Table.Person, w.Mode) = (true, true, false, OperatorMotionMode.On);
                w.Step(); // the copy's frames again
                w.Robot = before;
                Assert.InRange(w.Until(BesideStage.Together), 1, 1 + 2.5 * Frame);
            }

            Case(w => { w.Robot.ArmPower = OperatorArmState.Relaxed; w.Robot.MayCommand = false; }, "ROBOT OFF");
            Case(w => { w.Robot.ArmPower = OperatorArmState.Relaxed; w.Robot.MayCommand = false; w.Robot.ArmPowerReasonText = "too hot"; }, "ROBOT OFF: TOO HOT");
            Case(w => { w.Robot.ArmPower = OperatorArmState.Parking; w.Robot.MayCommand = false; }, "ROBOT PARKING");
            Case(w => w.Robot.BoardSilent = true, "ROBOT NOT ANSWERING: ITS SERVO BOARD IS SILENT");
            Case(w => w.Robot.Synced = false, "ROBOT CONNECTING");
            Case(w => w.Robot.MayCommand = false, "ROBOT TAKES NO COMMANDS");
            Case(w => { w.Robot.MayCommand = false; w.Robot.ArmPowerReasonText = "in use"; }, "ROBOT TAKES NO COMMANDS: IN USE");
        }

        // The reason of a refused OFF is kept for as long as the mode is Off: both arms hold, so the copy stays, or comes back.
        [Fact]
        public void ARobotThatRefusedOffIsSaidWhileTogetherAndHoldsNothingUp()
        {
            World w = Together();
            (w.Mode, w.Robot.MayCommand, w.Copy.MayCommand, w.Robot.ArmPowerReasonText) = (OperatorMotionMode.Off, false, false, "far away");
            w.Run(3).Is(BesideStage.Together, "ROBOT NOT OFF: FAR AWAY");
            Assert.True(w.Beside.DrawFaintRobot);
            w.Table.Person = true;
            w.Run(0.1).Is(BesideStage.Together, "ROBOT NOT OFF: FAR AWAY. SOMEBODY IS AT THE TABLE");
            w.Table.Person = false;
            w.Run(0.1).Is(BesideStage.Together, "ROBOT NOT OFF: FAR AWAY");

            w.Robot.ArmMeasured = false;
            w.Run(0.1).Is(BesideStage.Together, BesideRobot.NotShownText);
            w.Robot.ArmMeasured = true;
            w.Copy.BaseYaw += 40 * Degree;
            w.Run(2.2).Is(BesideStage.Together, BesideRobot.RealElsewhereText);

            w.CopyJoints = false;
            w.Until(BesideStage.Lost);
            w.Is(BesideStage.Lost, BesideRobot.LostText);
            w.CopyJoints = true;
            w.Run(2).Is(BesideStage.Waiting, BesideRobot.ArmElsewhereText);
            w.Copy.BaseYaw = w.Robot.BaseYaw;
            Assert.InRange(w.Until(BesideStage.Together), 1, 1 + 2.5 * Frame);
            w.Is(BesideStage.Together, "ROBOT NOT OFF: FAR AWAY");
            w.Mode = OperatorMotionMode.Paused;
            w.Run(0.1).Is(BesideStage.Together, null);
        }

        [Fact]
        public void AKeptReasonChangesNoStage()
        {
            World with = new World(), without = new World();
            with.Robot.ArmPowerReasonText = "far away";
            var random = new Random(5);
            int together = 0;
            for (int i = 0; i < 400; i++)
            {
                int what = random.Next(12);
                double seconds = random.NextDouble() * 2;
                foreach (World w in new[] { with, without })
                {
                    w.Mode = what == 0 ? OperatorMotionMode.On : what == 1 ? OperatorMotionMode.Paused : OperatorMotionMode.Off;
                    w.Robot.ArmPower = what == 2 ? OperatorArmState.Relaxed : what == 3 ? OperatorArmState.Unknown : OperatorArmState.Holding;
                    w.Copy.ArmPower = what == 4 ? OperatorArmState.Relaxed : OperatorArmState.Holding;
                    w.CopyJoints = what != 5;
                    w.CopyThings = what != 6;
                    w.RobotFrames = what != 7;
                    w.Copy.BaseYaw = w.Robot.BaseYaw + (what == 8 ? 40 * Degree : 0);
                    w.Table.Person = what == 9;
                }

                for (double end = with.Now + seconds; with.Now < end;)
                {
                    with.Step();
                    without.Step();
                    BesideRobot a = with.Beside, b = without.Beside;
                    Assert.Equal((b.Stage, b.CommandCopy, b.DrawCopy, b.DrawFaintRobot, b.RealArmElsewhere),
                        (a.Stage, a.CommandCopy, a.DrawCopy, a.DrawFaintRobot, a.RealArmElsewhere));
                    if (b.Stage == BesideStage.Waiting || b.Stage == BesideStage.Lost) Assert.Equal(b.Text, a.Text);
                    if (b.Stage == BesideStage.Together) together++;
                }
            }

            Assert.True(together > 1000, $"together in {together} frames only");
        }

        [Fact]
        public void ASilentRobotWins()
        {
            World w = Together();
            w.RobotFrames = false;
            Assert.InRange(w.Until(BesideStage.RobotFirst), 1 - 0.02 - Frame, 1 + 2 * Frame);
            w.Is(BesideStage.RobotFirst, "ROBOT NOT ANSWERING");
            w.RobotFrames = true;
            w.Until(BesideStage.Together);
        }

        [Fact]
        public void TheRobotsReasonComesAheadOfALossAndTheLossIsNotSaidAfterwards()
        {
            World w = Together();
            w.CopyJoints = false;
            w.Until(BesideStage.Lost);
            w.Robot.ArmPower = OperatorArmState.Relaxed;
            w.Step();
            w.Is(BesideStage.RobotFirst, "ROBOT OFF");
            w.Robot.ArmPower = OperatorArmState.Holding;
            w.Step();
            w.Is(BesideStage.Waiting, BesideRobot.NoConnectionText);
        }

        [Fact]
        public void ALossWithAnotherReasonAfterwardsSaysTheOther()
        {
            World w = Together();
            w.CopyJoints = false;
            w.Until(BesideStage.Lost);
            w.CopyJoints = true;
            w.Copy.Distal += 5 * Degree;
            w.Step();
            w.Is(BesideStage.Waiting, BesideRobot.ArmElsewhereText);
        }

        [Fact]
        public void TheOperatorsOwnPauseKeepsThemTogether()
        {
            World w = Together();
            (w.Mode, w.Robot.MayCommand, w.Copy.MayCommand) = (OperatorMotionMode.Paused, false, false);
            w.Run(3).Is(BesideStage.Together, null);
        }

        [Fact]
        public void SomebodyAtTheTableIsSaidWhileTogether()
        {
            World w = Together();
            w.Table.Person = true;
            w.Step();
            w.Is(BesideStage.Together, BesideRobot.PersonText);
            w.Table.Person = false;
            w.Step();
            w.Is(BesideStage.Together, null);
        }

        [Fact]
        public void ARobotWithoutAMeasuredArmIsNotDrawnFaintly()
        {
            World w = Together();
            w.Robot.ArmMeasured = false;
            w.Step();
            Assert.True(w.Beside.DrawCopy);
            Assert.False(w.Beside.DrawFaintRobot);
        }

        [Fact]
        public void WithoutACopyNothingEverChanges()
        {
            var w = new World(copy: false);
            var random = new Random(3);
            w.Is(BesideStage.None, null);
            for (int i = 0; i < 5000; i++)
            {
                w.Mode = (OperatorMotionMode)random.Next(3);
                w.Robot.MayCommand = random.Next(2) == 0;
                w.Robot.Synced = random.Next(2) == 0;
                w.Robot.ArmPower = random.Next(2) == 0 ? OperatorArmState.Holding : OperatorArmState.Relaxed;
                w.Table.Person = random.Next(2) == 0;
                w.CopyJoints = random.Next(2) == 0;
                w.Step();
                w.Is(BesideStage.None, null);
            }
        }

        // The robot is held by a real thing, or stands still for another reason, while the copy turned away.
        [Fact]
        public void ARealArmThatStandsFarFromTheCopysIsSaid()
        {
            World w = Together();
            w.Copy.BaseYaw -= 90 * Degree;
            w.Run(1.9);
            w.Is(BesideStage.Together, null);
            Assert.False(w.Beside.RealArmElsewhere);
            w.Run(0.2);
            for (int i = 0; i < 30; i++)
            {
                w.Is(BesideStage.Together, BesideRobot.RealElsewhereText); // as before: both commanded, the copy drawn
                Assert.True(w.Beside.RealArmElsewhere);
                Assert.True(w.Beside.DrawFaintRobot);
                w.Run(1);
            }

            w.Table.Person = true;
            w.Run(0.1);
            w.Is(BesideStage.Together, BesideRobot.RealElsewherePersonText);
            w.Table.Person = false;
            w.Copy.BaseYaw = w.Robot.BaseYaw + 9 * Degree;
            w.Run(0.1);
            w.Is(BesideStage.Together, null);
            Assert.False(w.Beside.RealArmElsewhere);
        }

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        [InlineData(4)]
        public void EachJointCounts_AndOneThatMovesAgainClearsIt(int joint)
        {
            World w = Together();
            Turn(ref w.Copy, joint, 40 * Degree);
            w.Run(2.2);
            w.Is(BesideStage.Together, BesideRobot.RealElsewhereText);
            Turn(ref w.Robot, joint, 2 * Degree);
            w.Run(0.1);
            w.Is(BesideStage.Together, null);
            w.Run(2.2);
            w.Is(BesideStage.Together, BesideRobot.RealElsewhereText); // it stopped again, still far
        }

        // At 1 s and at 2 s one way: the copy is there at once, the robot is seen to set out a round trip and half a second later.
        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        public void ARobotThatIsOnlyLateIsNotElsewhere_OneThatStaysBehindIs(double oneWay)
        {
            World w = Together();
            w.Robot.RoundTripSeconds = (float)(2 * oneWay);
            float start = w.Robot.BaseYaw;
            double from = w.Now, seen = 2 * oneWay + 0.5;
            w.Copy.BaseYaw -= 90 * Degree;
            while (w.Now - from < seen + 3)
            {
                w.Robot.BaseYaw = start - Math.Min(90 * Degree, (float)Math.Max(0, w.Now - from - seen)); // 1 rad/s
                w.Step();
                w.Is(BesideStage.Together, null);
            }

            w.Copy.BaseYaw = start;
            w.Run(2 * oneWay + 1.9).Is(BesideStage.Together, null);
            w.Run(0.2).Is(BesideStage.Together, BesideRobot.RealElsewhereText);
            w.Robot.RoundTripSeconds *= 2; // what was said stays, whatever the link does now
            w.Run(0.1).Is(BesideStage.Together, BesideRobot.RealElsewhereText);
        }

        [Fact]
        public void OneVeryLateAnswerKeepsTheWarningAwayForFiveSecondsMoreAtMost()
        {
            World w = Together();
            w.Robot.RoundTripSeconds = 60;
            w.Copy.BaseYaw -= 90 * Degree;
            w.Run(6.9).Is(BesideStage.Together, null);
            w.Run(0.2).Is(BesideStage.Together, BesideRobot.RealElsewhereText);
        }

        private static void Turn(ref BesideHost host, int joint, float by)
        {
            switch (joint)
            {
                case 0: host.BaseYaw += by; break;
                case 1: host.Proximal += by; break;
                case 2: host.Distal += by; break;
                case 3: host.WristPitch += by; break;
                default: host.WristRoll += by; break;
            }
        }

        // The robot hears each command later than the copy and its reports take time: that is no arm that stands elsewhere.
        [Theory]
        [InlineData(0.5)]
        [InlineData(1)]
        [InlineData(3.8)]
        public void ALongMoveWithTheRobotSixTenthsBehindSaysNothing(double radiansPerSecond)
        {
            World w = Together();
            float start = w.Robot.BaseYaw;
            double from = w.Now, far = 120 * Math.PI / 180;
            float At(double t) => start - (float)Math.Min(far, Math.Max(0, t) * radiansPerSecond);
            while (w.Now - from < far / radiansPerSecond + 5)
            {
                w.Copy.BaseYaw = At(w.Now - from);
                w.Robot.BaseYaw = At(w.Now - from - 0.6);
                w.Step();
                w.Is(BesideStage.Together, null);
            }
        }

        [Fact]
        public void ANumberThatIsNoneIsNotNear()
        {
            World w = Together();
            w.Copy.Distal = float.NaN;
            w.Run(2.2);
            w.Is(BesideStage.Together, BesideRobot.RealElsewhereText);
            w.Copy.Distal = w.Robot.Distal;
            w.Run(0.1);
            w.Is(BesideStage.Together, null);
            w.Robot.Distal = float.NaN;
            w.Run(2.2);
            w.Is(BesideStage.Together, BesideRobot.RealElsewhereText);
        }

        [Fact]
        public void ARealArmThatIsNotMeasuredIsSaid()
        {
            World w = Together();
            w.Robot.ArmMeasured = false;
            w.Run(0.1);
            w.Is(BesideStage.Together, BesideRobot.NotShownText);
            Assert.False(w.Beside.DrawFaintRobot);
            Assert.False(w.Beside.RealArmElsewhere);
            w.Table.Person = true;
            w.Run(0.1);
            w.Is(BesideStage.Together, BesideRobot.NotShownPersonText);
            w.Table.Person = false;
            w.Robot.ArmMeasured = true;
            w.Run(0.1);
            w.Is(BesideStage.Together, null);
        }

        [Fact]
        public void AfterTogetherEndedTheTwoSecondsBeginAgain()
        {
            World w = Together();
            w.Copy.BaseYaw += 40 * Degree;
            w.Run(2.2);
            w.CopyJoints = false;
            w.Until(BesideStage.Lost);
            Assert.False(w.Beside.RealArmElsewhere);
            w.CopyJoints = true;
            w.Copy.BaseYaw = w.Robot.BaseYaw;
            w.Until(BesideStage.Together);
            w.Copy.BaseYaw += 40 * Degree;
            w.Run(1.9);
            w.Is(BesideStage.Together, null);
        }

        [Fact]
        public void AFrameAllocatesNothingInAnyStage()
        {
            void Case(Action<World> change)
            {
                World w = Together();
                change(w);
                w.Run(2);
                long before = GC.GetAllocatedBytesForCurrentThread();
                for (int i = 0; i < 1000; i++) w.Step();
                Assert.Equal(before, GC.GetAllocatedBytesForCurrentThread());
            }

            Case(_ => { });
            Case(w => w.Table.Person = true);
            Case(w => w.Copy.BaseYaw += 90 * Degree);
            Case(w => { w.Copy.BaseYaw += 90 * Degree; w.Table.Person = true; });
            Case(w => w.Robot.ArmMeasured = false);
            Case(w => w.CopyJoints = false);
            Case(w => w.Copy.MayCommand = false);
            Case(w => { w.Robot.ArmPower = OperatorArmState.Relaxed; w.Robot.ArmPowerReasonText = "too hot"; });
            Case(w => { w.Mode = OperatorMotionMode.Off; w.Robot.ArmPowerReasonText = "far away"; w.Table.Person = true; });
        }
    }
}
