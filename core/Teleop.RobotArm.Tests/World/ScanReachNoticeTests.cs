using Teleop.RobotArm.Wire;
using Teleop.RobotArm.World;

namespace Teleop.RobotArm.Tests.World
{
    /// <summary>When the marks and the count of what the arm can reach show (docs/adr/0041): <see cref="ScanReachNotice"/> over the simulated scan.</summary>
    public class ScanReachNoticeTests
    {
        private const string Line = "SIMULATION: 1/2 IN REACH";

        private static ScanReachNotice Notice()
        {
            var notice = new ScanReachNotice();
            notice.Set(new[] { new ReachOfThing(1, ReachAnswer.Reachable), new ReachOfThing(2, ReachAnswer.OutOfReach) });
            return notice;
        }

        [Fact]
        public void BeforeTheStart_TheReachableThingIsMarked_AndTheCountSaid()
        {
            var rig = new ScanCorrectionTests.Rig();
            ScanReachNotice notice = Notice();
            rig.Send(ScanCorrectionTests.At(2, 0.4f), ScanCorrectionTests.At(3, 0.8f));
            rig.Step();
            Assert.True(notice.Update(rig.Scan, false));
            Assert.True(notice.Marked(0));
            Assert.False(notice.Marked(1));
            Assert.Equal(Line, notice.Text);
            Assert.False(notice.Update(rig.Scan, false)); // nothing new to draw

            Assert.True(notice.Update(rig.Scan, true)); // the robot is on
            Assert.False(notice.Marked(0));
            Assert.Equal("", notice.Text);
        }

        [Theory]
        [InlineData(0.41f, true)] // settled
        [InlineData(0.45f, false)] // moved away
        public void AThingElsewhere_LosesItsMark_AndTheCountIsNotSaid(float x, bool stays)
        {
            var rig = new ScanCorrectionTests.Rig();
            ScanReachNotice notice = Notice();
            for (int i = 0; i < 200; i++)
            {
                rig.Send(ScanCorrectionTests.At(2, x), ScanCorrectionTests.At(3, 0.8f));
                rig.Step();
            }

            notice.Update(rig.Scan, false);
            Assert.Equal(stays, notice.Marked(0));
            Assert.Equal(stays ? Line : "", notice.Text);
        }

        [Fact]
        public void NoAnswers_OrNoSimulation_SayNothing()
        {
            var rig = new ScanCorrectionTests.Rig(Enumerable.Range(2, 32).Select(i => (byte)i).ToArray()); // another file's world
            ScanReachNotice notice = Notice();
            Assert.False(notice.Update(rig.Scan, false));
            Assert.Equal("", notice.Text);

            notice.Set(null);
            notice.Update(new ScanCorrectionTests.Rig().Scan, false);
            Assert.Equal("", notice.Text);
        }
    }
}
