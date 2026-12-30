using System;
using System.Collections.Generic;
using System.Linq;
using Teleop.Eval.JointProbe;
using Teleop.RobotArm.World;
using Xunit;

namespace Teleop.Eval.Tests.JointProbe
{
    /// <summary>docs/adr/0041: a person's change stays until RESET, and a RESET goes to the real table as best known.</summary>
    public class PersonFirstTests
    {
        private static ObjectPose At(int id, double x, byte flags = 0) => new ObjectPose((byte)id, flags, (float)x, 0, 0, 1, 0, 0, 0);

        private static IReadOnlyDictionary<int, ObjectPose> Frame(params ObjectPose[] things) => things.ToDictionary(p => (int)p.Id);

        private static string Line(long at, int id, string kind, string outcome, string got) =>
            $"{{\"ticks\":1,\"answered_ticks\":{at},\"id\":{id},\"part\":\"a\",\"kind\":\"{kind}\",\"outcome\":\"{outcome}\",\"got\":{got}}}";

        private static readonly List<PersonFirst.Applied> Corrections = PersonFirst.Read(new[]
        {
            Line(30, 1, "Place", "Applied", "[0.5,0,0,1,0,0,0]"), Line(10, 1, "Place", "Applied", "[0.3,0,0,1,0,0,0]"), Line(12, 1, "Place", "Busy", "[0.9,0,0,1,0,0,0]"),
            Line(14, 2, "TakeAway", "Applied", "[0.2,0,0,1,0,0,0]"), Line(15, 2, "Mark", "Applied", "null"), Line(16, 200, "Add", "Applied", "[0.7,0,0,1,0,0,0]"), "",
        });

        [Fact]
        public void HomeIsTheScan_OrTheLastAppliedCorrection()
        {
            Dictionary<int, ObjectPose> homes = PersonFirst.Homes(new[] { At(1, 0.1), At(2, 0.2), At(3, 0.4) }, Corrections, 20);
            Assert.Equal(new[] { 1, 2, 3, 200 }, homes.Keys.OrderBy(k => k));
            Assert.Equal(0.3f, homes[1].X);
            Assert.True(homes[2].Parked);
            Assert.Equal(0.4f, homes[3].X);
            Assert.Equal(0.5f, PersonFirst.Homes(new[] { At(1, 0.1) }, Corrections, 30)[1].X);
        }

        [Theory]
        [InlineData(0, 0.1019, true)]
        [InlineData(0, 0.1021, false)]
        [InlineData(7, 0.1, false)] // busy, though it stands there
        [InlineData(255, 0.1, false)]
        public void AHandsMove_IsPlacedWhereItLetGo(byte outcome, double x, bool ok) => Assert.Equal(ok, PersonFirst.Placed(outcome, At(1, 0.1), At(1, x)).Ok);

        [Fact]
        public void AThingStays_OnlyWhenEveryFrameHasItThere()
        {
            Assert.True(PersonFirst.Stayed(At(1, 0.1), new[] { At(1, 0.1), At(1, 0.1015) }).Ok);
            Assert.False(PersonFirst.Stayed(At(1, 0.1), new[] { At(1, 0.1), At(1, 0.2), At(1, 0.1) }).Ok);
            Assert.False(PersonFirst.Stayed(At(1, 0.1), new[] { At(1, 0.1, ObjectPose.FlagParked) }).Ok);
            Assert.False(PersonFirst.Stayed(At(1, 0.1), Array.Empty<ObjectPose>()).Ok);
        }

        [Fact]
        public void WhenTheArmLetsGo_AThingMaySettle_ButNotBeSetBack()
        {
            Assert.True(PersonFirst.Stayed(At(1, 0.1), new[] { At(1, 0.1), At(1, 0.104) }, PersonFirst.LetGoMm, PersonFirst.LetGoDegrees).Ok);
            Assert.False(PersonFirst.Stayed(At(1, 0.1), new[] { At(1, 0.1), At(1, 0.13) }, PersonFirst.LetGoMm, PersonFirst.LetGoDegrees).Ok);
        }

        [Fact]
        public void AReset_BringsEverythingHomeInOneFrame()
        {
            var homes = Frame(At(1, 0.3), At(2, 0.2, ObjectPose.FlagParked), At(3, 0.4));
            var before = Frame(At(1, 0.3), At(3, 0.6));
            (bool Ok, int Frame, string Found) Judge(byte outcome, params IReadOnlyDictionary<int, ObjectPose>[] after) => PersonFirst.Reset(outcome, before, after, homes, new[] { 3 });
            var good = Judge(0, before, Frame(At(1, 0.3), At(3, 0.4)));
            Assert.True(good.Ok);
            Assert.Equal(1, good.Frame);
            Assert.False(Judge(7, before, Frame(At(1, 0.3), At(3, 0.4))).Ok);
            Assert.False(Judge(0, before, before).Ok);
            Assert.False(Judge(0, before, Frame(At(1, 0.1), At(3, 0.4)), Frame(At(1, 0.3), At(3, 0.4))).Ok); // the corrected thing first at the scan's place
            Assert.False(Judge(0, before, Frame(At(1, 0.3), At(2, 0.2), At(3, 0.4))).Ok); // what was taken away stands there again
            Assert.False(Judge(0, before, Frame(At(1, 0.3006), At(3, 0.4))).Ok);
            Assert.False(PersonFirst.Reset(0, homes, new[] { homes }, homes, new[] { 3 }).Ok); // had been set back before: proves nothing
        }

        [Fact]
        public void AfterAReset_NothingIsSetAgain()
        {
            var homes = Frame(At(1, 0.3));
            Assert.True(PersonFirst.Quiet(Corrections, 16, 29, new[] { homes }, homes).Ok);
            Assert.False(PersonFirst.Quiet(Corrections, 16, 30, new[] { homes }, homes).Ok);
            Assert.False(PersonFirst.Quiet(Corrections, 16, 29, new[] { homes, Frame(At(1, 0.31)) }, homes).Ok);
            Assert.False(PersonFirst.Quiet(Corrections, 16, 29, Array.Empty<IReadOnlyDictionary<int, ObjectPose>>(), homes).Ok);
        }
    }
}
