using Teleop.RobotArm.Wire;
using Teleop.RobotArm.World;

namespace Teleop.RobotArm.Tests.World
{
    /// <summary>What the SIMULATION label says when a move by hand or RESET is refused, and for how long (docs/adr/0041).</summary>
    public class EditRefusalNoticeTests
    {
        private const long Tps = 1000; // a tick is a millisecond
        private const byte Applied = 0, OverlapsArm = 1, OffTable = 3, TimedOut = 9;

        /// <summary>The notice in the scan's world, with nothing asked yet.</summary>
        private static EditRefusalNotice InWorld()
        {
            var n = new EditRefusalNotice();
            Step(n, 0, 0);
            return n;
        }

        private static string Step(EditRefusalNotice n, long now, uint asked, uint answered = 0, byte outcome = 0, uint timedOut = 0,
            WorldEditOp op = WorldEditOp.Move, bool inWorld = true, bool robotOff = false)
        {
            n.Update(inWorld, op, asked, answered, outcome, robotOff, timedOut, now, Tps);
            return n.Text;
        }

        [Theory]
        [InlineData(WorldEditOp.Move, 0, "")]
        [InlineData(WorldEditOp.Move, 1, "THE ARM IS IN THE WAY")]
        [InlineData(WorldEditOp.Move, 2, "SOMETHING IS THERE")]
        [InlineData(WorldEditOp.Move, 3, "THAT'S OFF THE TABLE")]
        [InlineData(WorldEditOp.Move, 4, "NOT POSSIBLE")]
        [InlineData(WorldEditOp.Move, 5, "THIS ONE CAN'T MOVE")]
        [InlineData(WorldEditOp.Move, 6, "THE ARM TOUCHES IT")]
        [InlineData(WorldEditOp.Move, 7, "THE ROBOT IS ON")]
        [InlineData(WorldEditOp.Move, 8, "NOT POSSIBLE")]
        [InlineData(WorldEditOp.Move, 9, "NO ANSWER")]
        [InlineData(WorldEditOp.Move, 200, "NOT POSSIBLE")]
        [InlineData(WorldEditOp.ResetLayout, 0, "")]
        [InlineData(WorldEditOp.ResetLayout, 1, "NO RESET: ARM IN WAY")]
        [InlineData(WorldEditOp.ResetLayout, 2, "NO RESET")]
        [InlineData(WorldEditOp.ResetLayout, 6, "NO RESET: ARM IS ON IT")]
        [InlineData(WorldEditOp.ResetLayout, 7, "NO RESET")]
        [InlineData(WorldEditOp.ResetLayout, 9, "NO ANSWER")]
        public void EachAnswer_HasItsWords(WorldEditOp op, byte outcome, string words)
        {
            EditRefusalNotice n = InWorld();
            Assert.Equal("", Step(n, 10, 1, op: op));
            Assert.Equal(words, Step(n, 20, 1, 1, outcome, op: op));
            if (words.Length > 0) Assert.Contains(words, EditRefusalNotice.AllTexts);
        }

        [Fact]
        public void Busy_WithTheRobotOff_DoesNotSayTheRobotIsOn()
        {
            EditRefusalNotice n = InWorld();
            Step(n, 10, 1, robotOff: true);
            Assert.Equal(EditRefusalNotice.NotReady, Step(n, 20, 1, 1, 7, robotOff: true)); // the world has not started yet
            Assert.Contains(EditRefusalNotice.NotReady, EditRefusalNotice.AllTexts);
            Assert.True(EditRefusalNotice.NotReady.Length <= EditRefusalNotice.NoResetArmTouches.Length);
        }

        [Fact]
        public void ARefusal_IsShownForThreeSeconds_AndOnlyOnce()
        {
            EditRefusalNotice n = InWorld();
            Assert.Equal("", Step(n, 100, 1));
            for (long now = 500; now < 3500; now += 20) Assert.Equal(EditRefusalNotice.ArmInTheWay, Step(n, now, 1, 1, OverlapsArm));
            for (long now = 3500; now < 9000; now += 20) Assert.Equal("", Step(n, now, 1, 1, OverlapsArm)); // the status goes on naming it
        }

        [Fact]
        public void ANewEdit_ClearsIt_AndIsAnsweredForItself()
        {
            EditRefusalNotice n = InWorld();
            Assert.Equal(EditRefusalNotice.ArmInTheWay, Step(n, 100, 1, 1, OverlapsArm));
            Assert.Equal("", Step(n, 200, 2, 1, OverlapsArm)); // the status still answers the first
            Assert.Equal(EditRefusalNotice.OffTheTable, Step(n, 300, 2, 2, OffTable));
            Assert.Equal(EditRefusalNotice.OffTheTable, Step(n, 3299, 2, 2, OffTable)); // three seconds of its own
            Assert.Equal("", Step(n, 3300, 2, 2, OffTable));
        }

        [Fact]
        public void AnAnswerToAnEarlierStartOfTheApp_ShowsNothing()
        {
            EditRefusalNotice n = InWorld();
            Assert.Equal("", Step(n, 100, 0, 7, OverlapsArm)); // nothing asked yet
            Assert.Equal("", Step(n, 200, 1, 7, OverlapsArm));
        }

        [Fact]
        public void NoAnswerInTime_SaysSo_Once()
        {
            EditRefusalNotice n = InWorld();
            Assert.Equal("", Step(n, 100, 1));
            Assert.Equal(EditRefusalNotice.NoAnswer, Step(n, 2200, 1, timedOut: 1));
            Assert.Equal(EditRefusalNotice.NoAnswer, Step(n, 3000, 1, 1, TimedOut, 1)); // RobotHost says the same later
            Assert.Equal("", Step(n, 5200, 1, 1, TimedOut, 1));
            Assert.Equal("", Step(n, 5300, 2, 1, TimedOut, 1)); // the next edit is not the one that timed out
        }

        [Theory]
        [InlineData(Applied, "")]
        [InlineData(OverlapsArm, EditRefusalNotice.ArmInTheWay)]
        public void ALateAnswer_ReplacesNoAnswer(byte outcome, string words)
        {
            EditRefusalNotice n = InWorld();
            Assert.Equal(EditRefusalNotice.NoAnswer, Step(n, 2200, 1, timedOut: 1));
            Assert.Equal(words, Step(n, 2500, 1, 1, outcome, 1));
        }

        [Fact]
        public void LeavingTheScansWorld_ClearsIt_AndItDoesNotComeBack()
        {
            EditRefusalNotice n = InWorld();
            Assert.Equal(EditRefusalNotice.ArmInTheWay, Step(n, 100, 1, 1, OverlapsArm));
            Assert.Equal("", Step(n, 200, 1, 1, OverlapsArm, inWorld: false));
            Assert.Equal("", Step(n, 300, 1, 1, OverlapsArm));
            Assert.Equal("", Step(n, 400, 2, 1, OverlapsArm, inWorld: false)); // asked of the bench's world
            Assert.Equal("", Step(n, 500, 2, 2, OverlapsArm));
        }

        [Fact]
        public void TheLabel_SaysStoppedFirst_ThenTheRefusal_ThenSimulation()
        {
            const string Refused = EditRefusalNotice.ArmInTheWay;
            Assert.Equal("SIMULATION", ScanWorldPoses.LabelText(ScanWorldMode.Running, ""));
            Assert.Equal(Refused, ScanWorldPoses.LabelText(ScanWorldMode.Running, Refused));
            Assert.Equal("SIMULATION STOPPED", ScanWorldPoses.LabelText(ScanWorldMode.Stopped, Refused));
            Assert.Equal("", ScanWorldPoses.LabelText(ScanWorldMode.None, Refused));
        }

        [Fact]
        public void TheLabel_BesideTheRobot_DoesNotSayThatItIsOnlyASimulation()
        {
            const string Refused = EditRefusalNotice.ArmInTheWay;
            Assert.Equal("REAL ROBOT + SIMULATION", ScanWorldPoses.LabelText(ScanWorldMode.Running, "", besideRobot: true));
            Assert.Equal(Refused, ScanWorldPoses.LabelText(ScanWorldMode.Running, Refused, besideRobot: true));
            Assert.Equal("SIMULATION STOPPED", ScanWorldPoses.LabelText(ScanWorldMode.Stopped, Refused, besideRobot: true));
            Assert.Equal("", ScanWorldPoses.LabelText(ScanWorldMode.None, "", besideRobot: true));
        }

        [Fact]
        public void AFrame_AllocatesNothing()
        {
            EditRefusalNotice n = InWorld();
            Step(n, 1, 1, 1, OverlapsArm);
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (uint i = 2; i < 1000; i++) n.Update(true, WorldEditOp.Move, i / 10, i / 10, OverlapsArm, false, 0, i, Tps);
            Assert.Equal(0, GC.GetAllocatedBytesForCurrentThread() - before);
        }
    }
}
