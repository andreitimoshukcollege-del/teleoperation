using System.Numerics;
using Teleop.Core.Correction;
using Teleop.Core.Tests.TestSupport;
using Teleop.Core.Types;
using static Teleop.Core.Tests.Correction.TableRig;
using Kind = Teleop.Core.Types.SceneCorrectionKind;
using Outcome = Teleop.Core.Types.CorrectionOutcome;
using Reason = Teleop.Core.Types.SceneCorrectionReason;
using State = Teleop.Core.Types.ReportedThingState;

namespace Teleop.Core.Tests.Correction;

/// <summary>
/// <c>at-rest</c> beside a person who works in the copy: their move goes first, what they change stands, a Reset goes to the last
/// known places of the real things, and nothing refused is asked again without news.
/// </summary>
public class PersonFirstTests
{
    private static TableRig Practice() => new(own: OwnChanges.KeepUntilRealMoves);

    /// <summary>The arm or a hand takes the thing to a place in the copy, 20 mm a state, and leaves it.</summary>
    private static void Carry(TableRig rig, TableRig.Thing thing, Pose to, bool held = false)
    {
        Pose from = thing.Copy;
        thing.Touched = true;
        thing.Held = held;
        thing.AtRest = false;
        int steps = Math.Max(1, (int)(Vector3.Distance(from.Position, to.Position) / 0.02f));
        for (int i = 1; i <= steps; i++)
        {
            thing.Copy = new Pose(Vector3.Lerp(from.Position, to.Position, i / (float)steps), Quaternion.Slerp(from.Rotation, to.Rotation, i / (float)steps));
            rig.Run(StateTicks);
        }

        thing.Touched = thing.Held = false;
        thing.AtRest = true;
        rig.Run(StateTicks);
    }

    private static void SeenAt(TableRig.Thing thing, Pose place)
    {
        thing.State = State.Moved;
        thing.Real = place;
    }

    // ---- What a person changes stands ----

    [Theory]
    [InlineData(State.There)]
    [InlineData(State.Moved)]
    [InlineData(State.Unsure)]
    [InlineData(State.Hidden)]
    public void WhatAPersonMoved_Stays_WhileTheRealOneStays(State says)
    {
        var rig = Practice();
        var cup = rig.Add(1, At(0));
        rig.Run(2000);
        cup.State = says;
        Carry(rig, cup, At(200));
        rig.Run(20_000);
        Assert.Empty(rig.Decisions);
    }

    [Fact]
    public void BesideTheRobot_WhatAPersonMoved_IsSetBack()
    {
        var rig = new TableRig(own: OwnChanges.SetBackToReal);
        var cup = rig.Add(1, At(0));
        rig.Run(2000);
        Carry(rig, cup, At(200));
        rig.Run(3000);
        Assert.Equal((Kind.Place, Reason.SeenElsewhere), (rig.Only().Kind, rig.Only().Reason));
        Near(At(0), cup.Copy);
    }

    [Fact]
    public void WhenTheRealOneMoves_AfterThat_TheCopyFollows()
    {
        var rig = Practice();
        var cup = rig.Add(1, At(0));
        rig.Run(2000);
        Carry(rig, cup, At(200));
        rig.Run(3000);
        SeenAt(cup, At(80));
        rig.Run(3000);
        Assert.Equal(Kind.Place, rig.Only().Kind);
        Near(At(80), cup.Copy);

        // From then on it is an ordinary thing again, and the next change of a person stands against the new place.
        Carry(rig, cup, At(-100));
        rig.Run(5000);
        Assert.Single(rig.Decisions);
    }

    [Fact]
    public void WhenTheRealOneIsPutWhereAPersonPutTheCopys_ItsHomeFollows()
    {
        var rig = Practice();
        var cup = rig.Add(1, At(0));
        rig.Run(2000);
        Carry(rig, cup, At(200));
        SeenAt(cup, At(200));
        rig.Run(3000);
        rig.Reset();
        rig.Run(3000);
        Near(At(200), cup.Copy);
        Assert.Single(rig.Decisions);
    }

    [Fact]
    public void WhenTheRealOneIsGone_WhatAPersonMoved_IsTakenAway()
    {
        var rig = Practice();
        var cup = rig.Add(1, At(0));
        rig.Run(2000);
        Carry(rig, cup, At(200));
        cup.State = State.Gone;
        rig.Run(4000);
        Assert.Equal(Kind.TakeAway, rig.Only().Kind);
    }

    [Fact]
    public void ANeighbourThatWasKnockedOn_StaysToo_AndOneFarAwayDoesNot()
    {
        var rig = Practice();
        var cup = rig.Add(1, At(0));
        var near = rig.Add(2, At(60));
        var far = rig.Add(3, At(900));
        rig.Run(2000);
        cup.Touched = true;
        for (int i = 1; i <= 5; i++)
        {
            cup.Copy = At(10 * i);
            near.Copy = At(60 + 8 * i);
            far.Copy = At(900 + 8 * i); // of itself, at the same moment
            rig.Run(StateTicks);
        }

        cup.Touched = false;
        rig.Run(5000);
        Assert.Equal(3, rig.Only().Id);
        Near(At(100), near.Copy);
        Near(At(900), far.Copy);
    }

    [Fact]
    public void WhatTheSimulationShiftsByItself_IsPutRight()
    {
        var rig = Practice();
        var cup = rig.Add(1, At(0));
        rig.Add(2, At(100));
        rig.Run(2000);
        for (int i = 1; i <= 20; i++)
        {
            cup.Copy = At(i);
            rig.Run(StateTicks);
        }

        rig.Run(3000);
        Assert.Equal((byte)1, rig.Only().Id);
        Near(At(0), cup.Copy);
    }

    [Fact]
    public void ATouchThatMovesNothing_IsNoChange()
    {
        var rig = Practice();
        var cup = rig.Add(1, At(0));
        rig.Run(2000);
        cup.Touched = true;
        rig.Run(1000);
        cup.Touched = false;
        rig.Run(2000);
        cup.Copy = At(20); // long after it, of itself
        rig.Run(3000);
        Assert.Equal(Kind.Place, rig.Only().Kind);
        Near(At(0), cup.Copy);
    }

    [Fact]
    public void WhatIsHeld_IsNotTakenOutOfTheHand_AndTheCorrectionComesAfterwards()
    {
        var rig = Practice();
        var cup = rig.Add(1, At(0));
        rig.Run(2000);
        cup.Held = cup.Touched = true;
        rig.Run(100);
        cup.Copy = At(0, 0, 100);
        SeenAt(cup, At(150));
        rig.Run(6000);
        Assert.DoesNotContain(rig.Decisions, d => d.What.Kind != Kind.Mark);
        cup.Held = cup.Touched = false;
        cup.Copy = At(300);
        rig.Run(3000);
        Assert.Equal(Kind.Place, rig.Decisions[^1].What.Kind);
        Near(At(150), cup.Copy);
    }

    [Fact]
    public void WhatAPersonPutOnAThing_GoesAlongWithIt_AndKeepsItsHome()
    {
        var rig = Practice();
        var book = rig.Add(1, At(0));
        var cup = rig.Add(2, At(300));
        rig.Run(2000);
        Carry(rig, cup, At(0, 0, 40));
        cup.StandsOn = 1;
        rig.Run(1000);
        SeenAt(book, At(50));
        rig.Run(3000);
        Assert.Equal(new[] { (1, Reason.SeenElsewhere), (2, Reason.KeptAlong) }, rig.Decisions.Select(d => ((int)d.What.Id, d.What.Reason)));
        Near(At(50, 0, 40), cup.Copy);
        rig.Reset();
        cup.StandsOn = 0;
        rig.Run(5000);
        Assert.Equal(2, rig.Decisions.Count);
        Near(At(300), cup.Copy);
    }

    // ---- A person is faster than a correction under way ----

    [Fact]
    public void AMoveDuringACorrection_Wins_WhetherItsAnswerComesBeforeOrAfter()
    {
        foreach (bool carriedOutFirst in new[] { true, false })
        {
            var rig = Practice();
            var cup = rig.Add(1, At(0));
            rig.Run(2000);
            rig.Slow = true;
            SeenAt(cup, At(80));
            while (rig.Decisions.Count == 0)
            {
                rig.Run(StateTicks);
            }

            if (carriedOutFirst)
            {
                rig.CarryOut();
            }

            Carry(rig, cup, At(-200));
            if (!carriedOutFirst)
            {
                // The simulation did it before the hand's move, but its answer comes after the states that show that.
                rig.Corrector.ObserveOutcome(rig.Only(), Outcome.Applied, rig.Now);
                cup.Home = At(80);
            }

            rig.Run(6000);
            Assert.Single(rig.Decisions);
            Near(At(-200), cup.Copy);
            rig.Slow = false;
            rig.Reset();
            rig.Run(4000);
            Assert.Single(rig.Decisions);
            Near(At(80), cup.Copy);
        }
    }

    // ---- Reset goes to the last known places ----

    [Fact]
    public void AfterReset_NothingIsSetAgain_WhateverWasCorrectedBefore()
    {
        var rig = Practice();
        rig.Settle = p => new Pose(p.Position + new Vector3(0.0015f, 0, 0), p.Rotation);
        var moved = rig.Add(1, At(0));
        var gone = rig.Add(2, At(100));
        var back = rig.Add(3, At(200));
        var lent = rig.Add(4, At(300));
        rig.Run(2000);
        SeenAt(moved, At(0, 80));
        gone.State = back.State = State.Gone;
        var ball = rig.AddNew(200, At(500));
        rig.Run(6000);
        SeenAt(back, At(200, 80));
        rig.Run(4000);
        Carry(rig, lent, At(300, 200));
        Carry(rig, moved, At(-300));
        int before = rig.Decisions.Count;
        Assert.Equal(new[] { Kind.Place, Kind.TakeAway, Kind.TakeAway, Kind.Add, Kind.BringBack }, rig.Decisions.Select(d => d.What.Kind));

        rig.Reset();
        rig.Run(10_000);
        Assert.Equal(before, rig.Decisions.Count);
        Assert.False(gone.Present);
        Near(At(0, 80), moved.Copy, 1.6f);
        Near(At(200, 80), back.Copy, 1.6f);
        Near(At(300), lent.Copy, 1.6f);
        Near(At(500), ball.Copy, 1.6f);
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void AResetDuringABatch_LeavesNothingToLandAfterIt(bool carriedOutBefore)
    {
        var rig = Practice();
        var book = rig.Add(1, At(0));
        var cup = rig.Add(2, At(0, 0, 40), standsOn: 1);
        cup.State = State.Hidden;
        rig.Run(2000);
        rig.Slow = true;
        SeenAt(book, At(60));
        while (rig.Decisions.Count == 0)
        {
            rig.Run(StateTicks);
        }

        SceneCorrection[] open = rig.Decisions.Select(d => d.What).ToArray();
        Assert.Equal(2, open.Length);
        if (carriedOutBefore)
        {
            rig.CarryOut(tell: false);
        }

        rig.Slow = false;
        rig.Reset();
        rig.Corrector.ObserveOutcome(open[0], Outcome.Applied, rig.Now);
        rig.Corrector.ObserveOutcome(open[1], Outcome.Applied, rig.Now);
        rig.Run(StateTicks);
        if (carriedOutBefore)
        {
            rig.Run(6000);
            Assert.Equal(2, rig.Decisions.Count); // it was done, and the homes with it: nothing is left to correct
        }

        Near(At(carriedOutBefore ? 60 : 0), book.Copy);
    }

    // ---- What was refused is not asked again without news ----

    [Theory]
    [InlineData(Outcome.PlaceTaken)]
    [InlineData(Outcome.NothingUnder)]
    [InlineData(Outcome.WouldFall)]
    [InlineData(Outcome.Failed)]
    public void WhatWasRefused_IsAskedOnce_UntilAReportSaysSomethingNew(Outcome refusal)
    {
        var rig = Practice();
        var cup = rig.Add(1, At(0));
        rig.Answer = _ => refusal;
        rig.Run(2000);
        SeenAt(cup, At(50));
        rig.Run(15_000);
        Assert.Single(rig.Decisions, d => d.What.Kind == Kind.Place);
        SeenAt(cup, At(51)); // within the dead zone
        rig.Run(5000);
        Assert.Single(rig.Decisions, d => d.What.Kind == Kind.Place);
        SeenAt(cup, At(60));
        rig.Run(5000);
        Assert.Equal(2, rig.Decisions.Count(d => d.What.Kind == Kind.Place));
    }

    [Fact]
    public void ANewThingWithoutItsFile_IsAskedOnce_AndAgainWhenTheFileHasCome()
    {
        var rig = Practice();
        rig.Add(1, At(0));
        rig.Answer = c => c.Kind == Kind.Add ? Outcome.Failed : Outcome.Applied;
        rig.Run(2000);
        var ball = rig.AddNew(200, At(500));
        rig.Run(60_000);
        Assert.Equal(Kind.Add, rig.Only().Kind);
        rig.Answer = _ => Outcome.Applied;
        rig.Corrector.ObserveShape(200, rig.Now);
        rig.Run(1000);
        Assert.Equal(2, rig.Decisions.Count);
        Near(At(500), ball.Copy);
    }

    [Fact]
    public void ATakingAwayThatFailed_IsAskedOnce_UntilThereIsNews()
    {
        var rig = Practice();
        var cup = rig.Add(1, At(0));
        rig.Answer = _ => Outcome.Failed;
        rig.Run(2000);
        cup.State = State.Gone;
        rig.Run(20_000);
        Assert.Equal(Kind.TakeAway, rig.Only().Kind);
        cup.State = State.Unsure;
        rig.Run(1000);
        cup.State = State.Gone;
        rig.Run(5000);
        Assert.Equal(2, rig.Decisions.Count);
    }

    [Fact]
    public void WhatIsBusy_IsAskedMoreAndMoreRarely()
    {
        var rig = Practice();
        var cup = rig.Add(1, At(0));
        rig.Answer = c => c.Kind == Kind.Mark ? Outcome.Applied : Outcome.Busy;
        rig.Run(2000);
        SeenAt(cup, At(50));
        rig.Run(60_000);
        Assert.InRange(rig.Decisions.Count(d => d.What.Kind == Kind.Place), 5, 13);
    }

    [Fact]
    public void ARefusedPlace_IsNotFreedByAThingFarFromIt()
    {
        var rig = Practice();
        var cup = rig.Add(1, At(0));
        var far = rig.Add(2, At(900));
        rig.Answer = c => c.Id == 1 && c.Kind == Kind.Place ? Outcome.PlaceTaken : Outcome.Applied;
        rig.Run(2000);
        SeenAt(cup, At(50));
        rig.Run(2000);
        SeenAt(far, At(950));
        rig.Run(5000);
        Assert.Single(rig.Decisions, d => d.What.Id == 1 && d.What.Kind == Kind.Place);
    }

    [Fact]
    public void NothingIsAllocated_InPractice() => AllocationAssert.Zero(AtRestSceneCorrectorTests.HotPath(
        new AtRestSceneCorrector(SceneCorrectorConfig.Default(1000, 40, OwnChanges.KeepUntilRealMoves))), 2_000);
}
