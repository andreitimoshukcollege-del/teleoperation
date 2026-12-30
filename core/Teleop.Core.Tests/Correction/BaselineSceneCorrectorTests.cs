using System.Numerics;
using Teleop.Core.Contracts;
using Teleop.Core.Correction;
using Teleop.Core.Registry;
using Teleop.Core.Tests.TestSupport;
using Teleop.Core.Types;
using static Teleop.Core.Tests.Correction.TableRig;
using Kind = Teleop.Core.Types.SceneCorrectionKind;
using Outcome = Teleop.Core.Types.CorrectionOutcome;
using State = Teleop.Core.Types.ReportedThingState;

namespace Teleop.Core.Tests.Correction;

/// <summary><c>none</c> and <c>snap</c>, and what holds for every entry of the table.</summary>
public class BaselineSceneCorrectorTests
{
    [Fact]
    public void TheTable_HasItsThreeEntries() =>
        Assert.Equal(new[] { "at-rest", "none", "snap" }, Registries.SceneCorrectors.Keys.OrderBy(k => k, StringComparer.Ordinal));

    [Theory]
    [InlineData("none")]
    [InlineData("snap")]
    [InlineData("at-rest")]
    public void EveryEntry_RefusesSettingsThatCannotBe_AndAllocatesNothing(string key)
    {
        Func<SceneCorrectorConfig, ISceneCorrector> make = Registries.SceneCorrectors[key];
        Assert.Throws<ArgumentOutOfRangeException>(() => make(SceneCorrectorConfig.Default(0, 10)));
        Assert.Throws<ArgumentOutOfRangeException>(() => make(SceneCorrectorConfig.Default(1000, 0)));
        Assert.Throws<ArgumentOutOfRangeException>(() => make(new SceneCorrectorConfig(1000, 10, -1, 0, Vector3.UnitZ)));
        Assert.Throws<ArgumentOutOfRangeException>(() => make(new SceneCorrectorConfig(1000, 10, 0, 0, Vector3.Zero)));
        AllocationAssert.Zero(AtRestSceneCorrectorTests.HotPath(make(SceneCorrectorConfig.Default(1000, 40))), 1_000);
    }

    [Fact]
    public void None_NeverDecides()
    {
        var rig = new TableRig("none");
        var cup = rig.Add(1, At(0));
        cup.Real = At(300);
        cup.State = State.Moved;
        rig.AddNew(200, At(100));
        rig.Run(5000);
        Assert.Empty(rig.Decisions);
    }

    [Fact]
    public void Snap_BelievesEveryReportAtOnce_EvenALateOne()
    {
        var rig = new TableRig("snap");
        var cup = rig.Add(1, At(0));
        rig.Run(1000);
        Assert.Empty(rig.Decisions);
        cup.Copy = At(100); // the operator moves it, and the next late picture drags it back
        rig.Run(100);
        Near(At(0), rig.Only().Pose);
    }

    [Fact]
    public void Snap_PlacesAHeldThing_TakesAwayAtTheFirstGone_BringsBack_AndAdds()
    {
        var rig = new TableRig("snap");
        var cup = rig.Add(1, At(0));
        rig.Run(1000);
        cup.Held = true;
        cup.Copy = At(0, 0, 100);
        rig.Run(200);
        Assert.Equal(Kind.Place, rig.Only().Kind);
        cup.Held = false;
        cup.State = State.Gone;
        rig.Run(200);
        cup.State = State.There;
        rig.Run(200);
        rig.AddNew(200, At(150));
        rig.Run(1000);
        Assert.Equal(new[] { Kind.Place, Kind.TakeAway, Kind.BringBack, Kind.Add }, rig.Decisions.Select(d => d.What.Kind));
    }

    [Fact]
    public void Snap_CountsANumberOnce_AndRepeatsARefusedOneOnlyAfterALaterReport()
    {
        var snap = new SnapSceneCorrector(SceneCorrectorConfig.Default(1000, 8));
        ReportedThing[] seen = [new ReportedThing(1, State.Moved, At(50), 0.001f, 0.01f, Vector3.Zero, 1f, false, 0, 0, 0, 0)];
        var output = new SceneCorrection[4];
        snap.ObserveCopy(10, [new CopyThing(1, At(0), true, false, false, true, 0)]);
        snap.ObserveReport(new SceneReport(5, 0, 20, false), seen, default, default);
        Assert.True(snap.TryDecide(20, output, out _));
        snap.ObserveReport(new SceneReport(6, 30, 40, false), seen, default, default);
        Assert.False(snap.TryDecide(40, output, out _)); // the first one is still open
        snap.ObserveOutcome(output[0], Outcome.PlaceTaken, 50);
        Assert.True(snap.TryDecide(50, output, out _));
        snap.ObserveOutcome(output[0], Outcome.PlaceTaken, 60);
        snap.ObserveReport(new SceneReport(6, 70, 80, false), seen, default, default);
        snap.ObserveReport(new SceneReport(4, 70, 80, false), seen, default, default);
        Assert.False(snap.TryDecide(80, output, out _));
    }

    [Fact]
    public void Snap_AfterReset_IsAsNew()
    {
        var rig = new TableRig("snap");
        rig.Add(1, At(0)).Real = At(50);
        rig.Run(400);
        rig.Corrector.Reset(0);
        var again = new TableRig(rig.Corrector);
        again.Add(1, At(0)).Real = At(50);
        again.Run(400);
        Assert.NotEmpty(rig.Decisions);
        Assert.Equal(rig.Decisions.Select(d => (d.At, d.What.Id, d.What.Kind, d.What.Pose)),
            again.Decisions.Select(d => (d.At, d.What.Id, d.What.Kind, d.What.Pose)));
    }
}
