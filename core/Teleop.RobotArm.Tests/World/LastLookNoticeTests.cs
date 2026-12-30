using System.Numerics;
using Teleop.Core.Types;
using Teleop.RobotArm.Wire;
using Teleop.RobotArm.World;
using Xunit;

namespace Teleop.RobotArm.Tests.World
{
    public sealed class LastLookNoticeTests
    {
        private const long Tps = 1000;

        private static LastLookNotice At(uint ageMs, LiveScanStage stage = LiveScanStage.Looking)
        {
            var notice = new LastLookNotice();
            notice.Apply(stage, false, 1, ageMs, default, 0, Tps);
            Assert.True(notice.Update(0, Tps));
            return notice;
        }

        [Theory]
        [InlineData(0, "0.0 S", LastLookColour.White)]
        [InlineData(449, "0.4 S", LastLookColour.White)]
        [InlineData(1999, "1.9 S", LastLookColour.White)]
        [InlineData(2000, "2.0 S", LastLookColour.Amber)]
        [InlineData(4999, "4.9 S", LastLookColour.Amber)]
        [InlineData(5000, "5.0 S", LastLookColour.Red)]
        [InlineData(10000, "10 S", LastLookColour.Red)]
        [InlineData(599_999, "599 S", LastLookColour.Red)]
        [InlineData(uint.MaxValue, "MORE THAN 10 MIN", LastLookColour.Red)]
        public void TheAge(uint ageMs, string age, LastLookColour colour)
        {
            LastLookNotice notice = At(ageMs);
            Assert.Equal(($"LAST LOOK AT THE REAL TABLE {age} AGO", colour), (notice.Text, notice.Colour));
        }

        [Fact]
        public void StartingAndStopped()
        {
            Assert.Equal(("LIVE SCAN STARTING", LastLookColour.White), (At(0, LiveScanStage.Starting).Text, At(0, LiveScanStage.Starting).Colour));
            Assert.Equal(("LIVE SCAN STOPPED: THE REAL TABLE MAY HAVE CHANGED", LastLookColour.Red), (At(0, LiveScanStage.Stopped).Text, At(0, LiveScanStage.Stopped).Colour));
            var none = new LastLookNotice();
            Assert.False(none.Update(5, Tps));
            Assert.Equal(("", false), (none.Text, none.Connected));
        }

        [Fact]
        public void ItCountsOnByItself_WithANewTextAtMostTwiceASecond()
        {
            LastLookNotice notice = At(300);
            int texts = 0;
            for (long now = 1; now <= 3000; now += 14) texts += notice.Update(now, Tps) ? 1 : 0;
            Assert.InRange(texts, 5, 6);
            Assert.Equal(LastLookColour.Amber, notice.Colour);
        }

        [Fact]
        public void AnOldMessageSaysNothing_AndARestartedRobotHostIsHeard()
        {
            var notice = new LastLookNotice();
            notice.Apply(LiveScanStage.Looking, true, 50, 0, default, 0, Tps);
            notice.Apply(LiveScanStage.Stopped, false, 49, 0, default, 10, Tps);
            Assert.True(notice.Person);
            notice.Apply(LiveScanStage.Stopped, false, 1, 0, default, 1500, Tps);
            Assert.False(notice.Person);
        }

        [Fact]
        public void Grey_IsWhatIsNeitherKnownNorMovedInPractice()
        {
            var notice = new LastLookNotice();
            var things = new[] { new LastLookThing(2, true, false), new LastLookThing(3, false, false), new LastLookThing(4, false, true), new LastLookThing(200, true, true) };
            notice.Apply(LiveScanStage.Looking, false, 1, 0, things, 0, Tps);
            for (int id = 0; id < 256; id++) Assert.Equal(id == 3, notice.IsGrey((byte)id));

            // Stopped: nothing turns grey, and what a person then moves is grey no more.
            notice.Apply(LiveScanStage.Stopped, false, 2, 0, new[] { new LastLookThing(2, false, false), new LastLookThing(3, false, false) }, 1, Tps);
            Assert.Equal((false, true), (notice.IsGrey(2), notice.IsGrey(3)));
            notice.Apply(LiveScanStage.Stopped, false, 3, 0, new[] { new LastLookThing(3, false, true) }, 2, Tps);
            Assert.False(notice.IsGrey(3));
        }

        [Fact]
        public void Allocates_Nothing()
        {
            var things = new[] { new LastLookThing(2, false, false) };
            LastLookNotice notice = At(0);
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (uint i = 2; i < 2000; i++)
            {
                notice.Apply(LiveScanStage.Looking, false, i, i * 10, things, i * 300, Tps);
                notice.Update(i * 300, Tps);
            }

            Assert.Equal(before, GC.GetAllocatedBytesForCurrentThread());
        }

        [Fact]
        public void Marks_KeepWhenTheyBegan_AndGoWithTheirMessageOrWithout()
        {
            static LastLookMark Mark(byte id, float x) => new LastLookMark(id, new Pose(new Vector3(x, 0, 0), Quaternion.Identity));
            var notice = new LastLookNotice();
            (byte, float, long)[] Now(long now) => notice.Marks(now, Tps).ToArray().Select(m => (m.Id, m.Real.Position.X, m.Since)).ToArray();
            Assert.Empty(Now(0));
            notice.ApplyMarks(5, new[] { Mark(2, 1) }, 100, Tps);
            notice.ApplyMarks(6, new[] { Mark(1, 7), Mark(2, 3) }, 300, Tps);
            notice.ApplyMarks(4, default, 310, Tps); // an old one
            Assert.Equal(new (byte, float, long)[] { (1, 7, 300), (2, 3, 100) }, Now(320));
            notice.ApplyMarks(7, new[] { Mark(1, 7) }, 500, Tps);
            Assert.Equal(new (byte, float, long)[] { (1, 7, 300) }, Now(500));
            notice.ApplyMarks(8, new[] { Mark(1, 7), Mark(2, 4) }, 700, Tps);
            Assert.Equal(new (byte, float, long)[] { (1, 7, 300), (2, 4, 700) }, Now(700));
            Assert.Equal(2, Now(2700).Length);
            Assert.Empty(Now(2701)); // silence
            notice.ApplyMarks(1, new[] { Mark(1, 7) }, 5000, Tps); // RobotHost started again
            Assert.Equal(new (byte, float, long)[] { (1, 7, 5000) }, Now(5000));

            // The label and the grey things are version 1's alone.
            Assert.False(notice.Connected);
            Assert.False(notice.Update(5000, Tps));
        }
    }
}
