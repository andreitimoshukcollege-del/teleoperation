using System.Numerics;
using Teleop.Core.Correction;
using Teleop.Core.Tests.TestSupport;
using Teleop.Core.Transport;
using Teleop.Core.Types;
using static Teleop.Core.Tests.Correction.TableRig;
using Kind = Teleop.Core.Types.SceneCorrectionKind;
using Outcome = Teleop.Core.Types.CorrectionOutcome;
using Reason = Teleop.Core.Types.SceneCorrectionReason;
using State = Teleop.Core.Types.ReportedThingState;

namespace Teleop.Core.Tests.Correction;

public class AtRestSceneCorrectorTests
{
    // ---- Clause 1: a late picture ----

    [Fact]
    public void ALatePicture_DoesNotDragAThingBack()
    {
        var rig = new TableRig();
        var cup = rig.Add(1, At(0));
        rig.Run(2000);
        cup.Copy = At(100);       // the operator moved it in the copy; the robot does the same half a second later
        rig.Run(500);
        cup.Real = At(100);
        cup.State = State.Moved;
        rig.Run(5000);
        Assert.Empty(rig.Decisions);
    }

    [Fact]
    public void AThingOnlyTheCopyMoved_GoesBack_ButNotBeforeAPictureCounts()
    {
        var rig = new TableRig();
        var cup = rig.Add(1, At(0));
        rig.Run(2000);
        cup.Copy = At(100);
        rig.Run(3000);
        SceneCorrection c = rig.Only();
        Assert.Equal((Kind.Place, Reason.SeenElsewhere), (c.Kind, c.Reason));
        Near(At(0), c.Pose);
        // Changed at 2020; the pictures of 2800 and 2900 are the first two later than 2720, the second is here at 3000.
        Assert.Equal(3000, rig.Decisions[0].At);
        Assert.Equal(29, c.ReportNumber);
    }

    // ---- Free and at rest ----

    [Fact]
    public void TwoReportsThatAgree_AreNeeded()
    {
        var rig = new TableRig();
        var cup = rig.Add(1, At(0));
        rig.Run(2000);
        cup.State = State.Moved;
        for (int i = 0; i < 20; i++)
        {
            cup.Real = At(50 + 20 * (i % 2)); // never twice the same
            rig.Run(100);
        }

        Assert.DoesNotContain(rig.Decisions, d => d.What.Kind == Kind.Place);
        rig.Run(300);
        Assert.Contains(rig.Decisions, d => d.What.Kind == Kind.Place);
    }

    [Fact]
    public void AReportInBetweenWithoutAPose_BreaksTheRow()
    {
        var rig = new TableRig();
        var cup = rig.Add(1, At(0));
        rig.Run(2000);
        cup.Real = At(15);
        for (int i = 0; i < 20; i++)
        {
            cup.State = i % 2 == 0 ? State.Moved : State.Unsure;
            rig.Run(100);
        }

        Assert.Empty(rig.Decisions);
    }

    [Theory]
    [InlineData(2.5f, 0f, 0.5f, 0)]
    [InlineData(3.5f, 0f, 0.5f, 1)]
    [InlineData(0f, 1.5f, 0.5f, 0)]
    [InlineData(0f, 2.5f, 0.5f, 1)]
    [InlineData(10f, 0f, 4f, 0)] // 3 sigma are 12 mm
    [InlineData(13f, 0f, 4f, 1)]
    public void TheDeadZone(float mm, float degrees, float sigmaMm, int corrections)
    {
        var rig = new TableRig();
        var cup = rig.Add(1, At(0));
        rig.Run(2000);
        cup.State = State.Moved;
        cup.Real = At(mm, yawDeg: degrees);
        cup.ErrorMetres = sigmaMm / 1000f;
        cup.ErrorRadians = 0.005f;
        rig.Run(3000);
        Assert.Equal(corrections, rig.Decisions.Count);
    }

    [Fact]
    public void AThingThatStillMoves_IsLeftAlone()
    {
        var rig = new TableRig();
        var cup = rig.Add(1, At(0));
        rig.Run(2000);
        cup.State = State.Moved;
        cup.Real = At(15);
        cup.Moving = true;
        rig.Run(3000);
        Assert.Empty(rig.Decisions);

        cup.Moving = false;
        cup.AtRest = false; // now the copy's one rolls
        rig.Run(3000);
        Assert.Empty(rig.Decisions);
    }

    [Fact]
    public void AWrongFirstAnswer_IsReplacedByALaterOne()
    {
        var rig = new TableRig();
        var book = rig.Add(1, At(0));
        rig.Run(2000);
        book.State = State.Moved;
        book.Real = At(112, yawDeg: 69); // wrong: 12 mm off and turned
        rig.Run(1000);
        book.Real = At(100);
        rig.Run(3000);
        Assert.Equal(2, rig.Decisions.Count);
        Near(At(112, yawDeg: 69), rig.Decisions[0].What.Pose);
        Near(At(100), rig.Decisions[1].What.Pose);
        Assert.True(rig.Decisions[1].At - rig.Decisions[0].At >= 500);
    }

    [Fact]
    public void OfTwoEnds_TheOneNearestToTheCopyIsTaken()
    {
        var rig = new TableRig();
        var pen = rig.Add(1, At(0, yawDeg: 10));
        rig.Run(2000);
        pen.State = State.Moved;
        pen.Real = At(60, yawDeg: 200);
        pen.Others = [At(60, yawDeg: 20)];
        rig.Run(3000);
        Near(At(60, yawDeg: 20), rig.Only().Pose);
    }

    [Fact]
    public void WhenTheEndsSwapFromReportToReport_TheyStillAgree()
    {
        var rig = new TableRig();
        var pen = rig.Add(1, At(0));
        rig.Run(2000);
        pen.State = State.Moved;
        for (int i = 0; i < 20; i++)
        {
            pen.Real = At(60, yawDeg: 180 * (i % 2));
            pen.Others = [At(60, yawDeg: 180 - 180 * (i % 2))];
            rig.Run(100);
        }

        Near(At(60), rig.Only().Pose);
    }

    [Fact]
    public void ASmallTilt_IsLeftOut_ALargeOneIsNot()
    {
        foreach ((float tilt, bool kept) in new[] { (5f, true), (90f, false) })
        {
            var rig = new TableRig();
            var box = rig.Add(1, At(0));
            rig.Run(2000);
            box.State = State.Moved;
            Quaternion lean = Quaternion.CreateFromAxisAngle(Vector3.UnitX, tilt * MathF.PI / 180f);
            box.Real = new Pose(new Vector3(0.05f, 0, 0), Quaternion.Normalize(lean * At(0, yawDeg: 30).Rotation));
            rig.Run(3000);
            Near(kept ? At(50, yawDeg: 30) : box.Real, rig.Only().Pose);
        }
    }

    [Fact]
    public void ARoundThing_KeepsTheCopysOwnTurn()
    {
        var rig = new TableRig();
        var cup = rig.Add(1, At(0, yawDeg: 40));
        cup.FreeAxis = Vector3.UnitZ;
        rig.Run(2000);
        cup.State = State.Moved;
        cup.Real = At(0, yawDeg: 170);
        rig.Run(2000);
        Assert.Empty(rig.Decisions);
        cup.Real = At(50, yawDeg: 100);
        rig.Run(2000);
        Near(At(50, yawDeg: 40), rig.Only().Pose);
    }

    [Fact]
    public void ALyingRoundThing_TakesTheDirection_AndKeepsItsRoll()
    {
        // A can on its side: its own Z axis lies along X, rolled by 25 degrees.
        Quaternion lying = Quaternion.CreateFromAxisAngle(Vector3.UnitY, MathF.PI / 2);
        Quaternion roll = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, 25 * MathF.PI / 180f);
        Quaternion turn = At(0, yawDeg: 30).Rotation;
        var rig = new TableRig();
        var can = rig.Add(1, new Pose(Vector3.Zero, Quaternion.Normalize(lying * roll)));
        can.FreeAxis = Vector3.UnitZ;
        rig.Run(2000);
        can.State = State.Moved;
        can.Real = new Pose(new Vector3(0.05f, 0, 0), Quaternion.Normalize(turn * lying));
        rig.Run(3000);
        Near(new Pose(new Vector3(0.05f, 0, 0), Quaternion.Normalize(turn * lying * roll)), rig.Only().Pose);
    }

    [Fact]
    public void TenUntouchedMinutes_WithNoise_GiveNothing()
    {
        var rig = new TableRig();
        for (byte id = 1; id <= 5; id++)
        {
            rig.Add(id, At(100 * id, yawDeg: 20 * id));
        }

        var rng = new SeededRng(11);
        rig.See = p => Noisy(p, ref rng);
        rig.Run(600_000);
        Assert.Empty(rig.Decisions);
    }

    [Fact]
    public void ACorrectedThing_IsNotCorrectedForNoiseAgainAndAgain()
    {
        var rig = new TableRig();
        var things = Enumerable.Range(1, 5).Select(id => rig.Add((byte)id, At(100 * id))).ToList();
        rig.Run(2000);
        var rng = new SeededRng(12);
        rig.See = p => Noisy(p, ref rng);
        foreach (var t in things)
        {
            t.State = State.Moved;
            t.ErrorMetres = 0.0015f; // the noise it really has
            t.ErrorRadians = 0.015f;
            t.Real = new Pose(t.Real.Position + new Vector3(0, 0.1f, 0), t.Real.Rotation);
        }

        rig.Run(600_000);
        Assert.InRange(rig.Decisions.Count, 5, 40);
        Assert.All(things, t => Near(t.Real, t.Copy, 8, 4));
    }

    [Fact]
    public void AThingThatSettlesElsewhere_IsNotCorrectedAgain_ButIsWhenTheRealOneMoves()
    {
        var rng = new SeededRng(11);
        var turn = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, 2.5f * MathF.PI / 180f);
        var rig = new TableRig
        {
            See = p => Shaken(p, ref rng),
            Settle = p => new Pose(p.Position + new Vector3(0.0025f, 0f, 0f), turn * p.Rotation),
        };
        var cup = rig.Add(1, At(0));
        cup.ErrorMetres = 0.0005f;
        cup.ErrorRadians = 0.005f;
        rig.Run(1000);
        cup.State = State.Moved;
        cup.Real = At(100);
        rig.Run(3000);
        rig.Only();
        rig.Run(600_000);
        rig.Only();

        cup.Real = At(110);
        rig.Run(3000);
        Assert.Equal(2, rig.Decisions.Count);
        Near(At(110), rig.Decisions[1].What.Pose, 1f, 1f);
    }

    [Fact]
    public void AThingThatWasTouchedSince_IsComparedWithWhereItLies()
    {
        var rig = new TableRig { Settle = p => new Pose(p.Position + new Vector3(0.0035f, 0f, 0f), p.Rotation) };
        var cup = rig.Add(1, At(0));
        cup.ErrorMetres = 0.0001f;
        rig.Run(1000);
        cup.State = State.Moved;
        cup.Real = At(100);
        rig.Run(10_000);
        rig.Only();
        cup.Touched = true;
        rig.Run(100);
        cup.Touched = false;
        rig.Run(3000);
        Assert.Equal(2, rig.Decisions.Count);
    }

    /// <summary>Noise that stays within 0.7 mm and 0.4 degrees.</summary>
    private static Pose Shaken(Pose p, ref SeededRng rng)
    {
        float U(ref SeededRng r) => (float)(2 * r.NextDouble() - 1);
        return new Pose(p.Position + new Vector3(U(ref rng), U(ref rng), U(ref rng)) * 0.0004f,
            Quaternion.Normalize(Quaternion.CreateFromAxisAngle(Vector3.UnitZ, U(ref rng) * 0.007f) * p.Rotation));
    }

    private static Pose Noisy(Pose p, ref SeededRng rng)
    {
        float N(ref SeededRng r) => (float)(Math.Sqrt(-2 * Math.Log(1 - r.NextDouble())) * Math.Cos(2 * Math.PI * r.NextDouble()));
        var shift = new Vector3(N(ref rng), N(ref rng), N(ref rng)) * 0.0015f;
        return new Pose(p.Position + shift,
            Quaternion.Normalize(Quaternion.CreateFromAxisAngle(Vector3.UnitZ, N(ref rng) * 0.015f) * p.Rotation));
    }

    // ---- Refused ----

    [Fact]
    public void ARefusedPlace_ThenTheOtherEnd_ThenNothingUntilTheAnswerDiffers()
    {
        var rig = new TableRig { Answer = c => c.Kind == Kind.Mark ? Outcome.Applied : Outcome.PlaceTaken };
        var pen = rig.Add(1, At(0));
        rig.Run(2000);
        pen.State = State.Moved;
        pen.Real = At(15);
        pen.Others = [At(15, yawDeg: 180)];
        rig.Run(5000);
        Assert.Equal(2, rig.Decisions.Count);
        Near(At(15), rig.Decisions[0].What.Pose);
        Near(At(15, yawDeg: 180), rig.Decisions[1].What.Pose);

        pen.Real = At(30);
        pen.Others = [];
        rig.Answer = _ => Outcome.Applied;
        rig.Run(1000);
        Near(At(30), rig.Decisions[2].What.Pose);
        Assert.Equal(3, rig.Decisions.Count);
    }

    [Fact]
    public void ARefusedPlace_IsTriedAgain_WhenAnotherThingHasMovedAway()
    {
        var rig = new TableRig();
        var cup = rig.Add(1, At(0));
        var box = rig.Add(2, At(50));
        rig.Answer = c => c.Kind == Kind.Place && c.Id == 1 && box.Copy.Position.X < 0.06f ? Outcome.PlaceTaken : Outcome.Applied;
        rig.Run(2000);
        cup.State = State.Moved;
        cup.Real = At(50);
        box.State = State.Hidden;
        rig.Run(1500);
        Assert.Single(rig.Decisions);
        box.State = State.Moved;
        box.Real = At(200);
        rig.Run(2000);
        Assert.Equal(new byte[] { 1, 2, 1 }, rig.Decisions.Select(d => d.What.Id));
        Near(At(50), cup.Copy);
    }

    [Fact]
    public void TwoThingsThatChangedPlaces_AreBothRefused_AndMarked()
    {
        var rig = new TableRig();
        var cup = rig.Add(1, At(0));
        var box = rig.Add(2, At(100));
        rig.Answer = c => c.Kind == Kind.Mark ? Outcome.Applied : Outcome.PlaceTaken;
        rig.Run(2000);
        cup.State = box.State = State.Moved;
        (cup.Real, box.Real) = (box.Real, cup.Real);
        rig.Run(10_000);
        Assert.Equal(new[] { Kind.Place, Kind.Place, Kind.Mark, Kind.Mark }, rig.Decisions.Select(d => d.What.Kind));
    }

    [Fact]
    public void WhenTheArmIsThere_ItIsTriedAgain_OnceItHasMoved()
    {
        int refusals = 2;
        var rig = new TableRig { Answer = _ => refusals-- > 0 ? Outcome.ArmThere : Outcome.Applied };
        var cup = rig.Add(1, At(0));
        rig.Run(2000);
        cup.State = State.Moved;
        cup.Real = At(15);
        rig.Run(5000);
        Assert.Single(rig.Decisions); // the arm stands where it stood
        for (int moves = 2; moves <= 3; moves++)
        {
            rig.Corrector.ObserveArmMoved(rig.Now);
            rig.Run(5000);
            Assert.Equal(moves, rig.Decisions.Count);
        }

        Near(At(15), cup.Copy);
    }

    // ---- Clause 2: touched and held ----

    [Fact]
    public void ATouchedThing_IsNeverPlaced_ButMarkedOnceAfterTwoSeconds()
    {
        var rig = new TableRig();
        var cup = rig.Add(1, At(0));
        rig.Run(2000);
        cup.Touched = true;
        for (int i = 0; i < 40; i++)
        {
            cup.Copy = At(3 * i); // pushed all the time, and the real one doesn't follow
            rig.Run(100);
        }

        SceneCorrection c = rig.Only();
        Assert.Equal((Kind.Mark, Reason.DiffersForLong), (c.Kind, c.Reason));
        Near(At(0), c.Pose);
        Assert.True(rig.Decisions[0].At >= 2000 + Guard + 2000);
    }

    [Fact]
    public void AFailedGrasp_IsLetGo_AndThePlaceComesAfterwards()
    {
        var rig = new TableRig();
        var cup = rig.Add(1, At(0));
        rig.Run(2000);
        cup.Held = true;
        rig.Run(1000);
        Assert.Empty(rig.Decisions); // grasped but not lifted: nothing to tell
        cup.Copy = At(0, 0, 120);
        rig.Run(700);
        Assert.Empty(rig.Decisions);
        rig.Run(400);
        SceneCorrection c = rig.Only();
        Assert.Equal((Kind.LetGo, Reason.GraspFailed), (c.Kind, c.Reason));
        cup.Copy = At(30, 0, 0); // it fell
        rig.Run(3000);
        Assert.Equal(2, rig.Decisions.Count);
        Assert.Equal(Kind.Place, rig.Decisions[1].What.Kind);
        Near(At(0), rig.Decisions[1].What.Pose);
    }

    [Fact]
    public void AThingKnockedAwayAtTheGrasp_IsLetGoToo()
    {
        var rig = new TableRig();
        var cup = rig.Add(1, At(0));
        rig.Run(2000);
        cup.Held = true;
        rig.Run(100);
        cup.Copy = At(0, 0, 120);
        cup.State = State.Moved;
        cup.Real = At(60, 20, -2);
        rig.Run(1500);
        Assert.Equal(Kind.LetGo, rig.Only().Kind);
    }

    [Fact]
    public void AGoodGrasp_ThatFollowsLate_IsNotLetGo()
    {
        var rig = new TableRig();
        var cup = rig.Add(1, At(0));
        rig.Run(2000);
        cup.Held = true;
        rig.Run(1500);
        cup.State = State.Moved;
        var path = new Queue<Pose>();
        for (int i = 0; i < 100; i++)
        {
            float t = Math.Min(i, 60) * 4;
            cup.Copy = At(t, 0, Math.Min(t, 150));
            path.Enqueue(cup.Copy);
            if (path.Count > 5)
            {
                cup.Real = new Pose(path.Dequeue().Position + new Vector3(0, 0, -0.025f), Quaternion.Identity); // slipped in the jaws
            }

            rig.Run(100);
        }

        Assert.Empty(rig.Decisions);
    }

    // ---- Clause 3 and people ----

    [Theory]
    [InlineData(State.Hidden)]
    [InlineData(State.Unsure)]
    public void NoReport_NoDecision(State state)
    {
        var rig = new TableRig();
        var cup = rig.Add(1, At(0));
        rig.Run(2000);
        cup.State = state;
        cup.Real = At(300);
        rig.Run(10_000);
        Assert.Empty(rig.Decisions);
    }

    [Fact]
    public void APersonOverTheTable_StopsEverything()
    {
        var rig = new TableRig { Person = true };
        var cup = rig.Add(1, At(0));
        var box = rig.Add(2, At(200));
        cup.Real = At(50);
        cup.State = State.Moved;
        box.State = State.Gone;
        rig.Run(5000);
        Assert.Empty(rig.Decisions);
        rig.Person = false;
        rig.Run(200);
        Assert.Empty(rig.Decisions); // one report without the person is not yet two
        rig.Run(2000);
        Assert.Equal(new[] { Kind.Place, Kind.TakeAway }, rig.Decisions.Select(d => d.What.Kind));
    }

    // ---- Clause 4: numbers ----

    [Fact]
    public void ANumberCountsOnce_AndAnOlderReportIsIgnored()
    {
        var corrector = new AtRestSceneCorrector(SceneCorrectorConfig.Default(1000, 8));
        var copy = new[] { new CopyThing(1, At(0), true, false, false, true, 0) };
        var output = new SceneCorrection[4];
        ReportedThing[] Seen(float x) =>
            [new ReportedThing(1, State.Moved, At(x), 0.001f, 0.01f, Vector3.Zero, 1f, false, 0, 0, 0, 0)];
        corrector.ObserveCopy(10, copy);
        corrector.ObserveReport(new SceneReport(5, 2000, 2100, false), Seen(50), default, default);
        corrector.ObserveReport(new SceneReport(5, 2100, 2200, false), Seen(50), default, default);
        corrector.ObserveReport(new SceneReport(4, 2100, 2200, false), Seen(50), default, default);
        corrector.ObserveReport(new SceneReport(6, 2000, 2200, false), Seen(50), default, default); // the same pictures again
        Assert.False(corrector.TryDecide(2200, output, out _));
        corrector.ObserveReport(new SceneReport(7, 2200, 2300, false), Seen(50), default, default);
        Assert.True(corrector.TryDecide(2300, output, out int count));
        Assert.Equal(1, count);
        // Clause 5: no second one while the first is open, however many reports come.
        corrector.ObserveReport(new SceneReport(8, 2900, 3000, false), Seen(90), default, default);
        corrector.ObserveReport(new SceneReport(9, 3000, 3100, false), Seen(90), default, default);
        Assert.False(corrector.TryDecide(3100, output, out _));
        // A state of the copy that comes late is ignored too, and a gap of seconds is no harm.
        corrector.ObserveOutcome(output[0], CorrectionOutcome.Failed, 3100);
        corrector.ObserveCopy(5, [new CopyThing(1, At(400), true, true, false, false, 0)]);
        corrector.ObserveCopy(9000, copy);
        corrector.ObserveReport(new SceneReport(10, 9000, 9100, false), Seen(90), default, default);
        Assert.True(corrector.TryDecide(9100, output, out _)); // it agrees with the one before it, six seconds ago
        Near(At(90), output[0].Pose);
        Assert.Equal(10, output[0].ReportNumber);
    }

    // ---- Gone and back ----

    [Fact]
    public void Gone_IsTakenAway_AndBroughtBackWhenSeen()
    {
        var rig = new TableRig();
        var cup = rig.Add(1, At(0));
        rig.Run(2000);
        cup.State = State.Gone;
        rig.Run(1000);
        Assert.Empty(rig.Decisions);
        rig.Run(1000);
        Assert.Equal((Kind.TakeAway, Reason.SeenGone), (rig.Only().Kind, rig.Only().Reason));
        cup.Copy = At(0, 0, -5000); // parked far below
        rig.Run(1000);
        cup.State = State.Moved;
        cup.Real = At(80);
        rig.Run(3000);
        Assert.Equal(2, rig.Decisions.Count);
        Assert.Equal((Kind.BringBack, Reason.SeenAgain), (rig.Decisions[1].What.Kind, rig.Decisions[1].What.Reason));
        Near(At(80), rig.Decisions[1].What.Pose);
    }

    [Fact]
    public void GoneNowAndThen_IsNotTakenAway()
    {
        var rig = new TableRig();
        var cup = rig.Add(1, At(0));
        rig.Run(2000);
        for (int i = 0; i < 60; i++)
        {
            cup.State = i % 6 == 5 ? State.There : State.Gone;
            rig.Run(100);
        }

        Assert.Empty(rig.Decisions);
    }

    [Fact]
    public void WhatSomethingStandsOn_IsTakenAwayAfterIt()
    {
        var rig = new TableRig();
        var book = rig.Add(1, At(0));
        var cup = rig.Add(2, At(0, 0, 40), standsOn: 1);
        rig.Run(2000);
        book.State = State.Gone;
        cup.State = State.Hidden;
        rig.Run(3000);
        Assert.Empty(rig.Decisions);
        cup.State = State.Gone;
        rig.Run(3000);
        Assert.Equal(new byte[] { 2, 1 }, rig.Decisions.Select(d => d.What.Id));
    }

    // ---- Stacks ----

    [Fact]
    public void AStackOfThree_WithTheMiddleOneHidden_GoesInOneBatchFromTheBottomUp()
    {
        var rig = new TableRig();
        // The numbers are against the order on purpose.
        var bottom = rig.Add(3, At(0));
        var middle = rig.Add(1, At(10, 0, 30), standsOn: 3);
        var top = rig.Add(2, At(20, 0, 60), standsOn: 1);
        rig.Run(2000);
        bottom.State = top.State = State.Moved;
        middle.State = State.Hidden;
        bottom.Real = At(100, 0, 0, yawDeg: 90);
        top.Real = At(103, 25, 60, yawDeg: 90); // 5 mm further than if it had only gone along
        rig.Run(3000);
        Assert.Equal(new byte[] { 3, 1, 2 }, rig.Decisions.Select(d => d.What.Id));
        Assert.Single(rig.Decisions.Select(d => d.What.Batch).Distinct());
        Assert.Equal(new[] { Reason.SeenElsewhere, Reason.CarriedAlong, Reason.SeenElsewhere }, rig.Decisions.Select(d => d.What.Reason));
        Near(At(100, 10, 30, yawDeg: 90), middle.Copy);
        Near(top.Real, top.Copy);
    }

    [Fact]
    public void ABatchThatDoesNotFit_Waits_AndIsNeverSplit()
    {
        var rig = new TableRig { OutputSize = 1 };
        var book = rig.Add(1, At(0));
        rig.Add(2, At(0, 0, 40), standsOn: 1).State = State.Hidden;
        rig.Run(2000);
        book.State = State.Moved;
        book.Real = At(15);
        rig.Run(2000);
        Assert.Empty(rig.Decisions);
        rig.OutputSize = 2;
        rig.Run(20);
        Assert.Equal(2, rig.Decisions.Count);
    }

    [Fact]
    public void WhatStandsOnIt_AndIsTouched_HoldsTheWholeStack()
    {
        var rig = new TableRig();
        var book = rig.Add(1, At(0));
        var cup = rig.Add(2, At(0, 0, 40), standsOn: 1);
        cup.State = State.Hidden;
        rig.Run(2000);
        book.State = State.Moved;
        book.Real = At(15);
        cup.Touched = true;
        rig.Run(2000);
        Assert.Empty(rig.Decisions);
        cup.Touched = false;
        rig.Run(1000);
        Assert.Equal(new byte[] { 1, 2 }, rig.Decisions.Select(d => d.What.Id));
    }

    [Fact]
    public void WhenOneOfAStackIsRefused_TheSameBatchIsNotTriedAgain()
    {
        var rig = new TableRig { Answer = c => c.Id == 2 ? Outcome.PlaceTaken : Outcome.Busy };
        var book = rig.Add(1, At(0));
        rig.Add(2, At(0, 0, 40), standsOn: 1).State = State.Hidden;
        rig.Run(2000);
        book.State = State.Moved;
        book.Real = At(15);
        rig.Run(5000);
        Assert.Equal(2, rig.Decisions.Count);
    }

    // ---- New things ----

    [Fact]
    public void ANewThing_IsAdded_AfterThreeSeconds_AndIsAnOrdinaryThingFromThen()
    {
        var rig = new TableRig();
        rig.Add(1, At(0));
        rig.Run(2000);
        var ball = rig.AddNew(200, At(300));
        rig.Run(3000);
        Assert.Empty(rig.Decisions);
        rig.Run(320);
        Assert.Equal((Kind.Add, Reason.SeenNew), (rig.Only().Kind, rig.Only().Reason));
        Near(At(300), rig.Only().Pose);
        ball.Real = At(350);
        rig.Run(3000);
        Assert.Equal(Kind.Place, rig.Decisions[1].What.Kind);
        Near(At(350), ball.Copy);
    }

    [Fact]
    public void ANewThing_WaitsForWhatTheOperatorMoved_ButAtMostThreeSeconds()
    {
        var rig = new TableRig();
        var cup = rig.Add(1, At(0));
        rig.Run(2000);
        cup.Copy = At(100);
        cup.State = State.Hidden;
        rig.AddNew(200, At(95));
        rig.Run(2900);
        Assert.Empty(rig.Decisions);
        rig.Run(400);
        Assert.Equal(Kind.Add, rig.Only().Kind);
    }

    [Fact]
    public void ANewThing_ThatCouldBeAMissingOne_IsNotAdded_EvenWhenThatIsTakenAway_OnlyWhenItIsFound()
    {
        var rig = new TableRig();
        var cup = rig.Add(1, At(0));
        rig.Run(2000);
        cup.State = State.Unsure;
        rig.AddNew(200, At(150), 1);
        rig.Run(10_000);
        SceneCorrection mark = rig.Only();
        Assert.Equal((Kind.Mark, Reason.SeenNew, (byte)1), (mark.Kind, mark.Reason, mark.Id));
        Near(At(150), mark.Pose);
        cup.State = State.Gone;
        rig.Run(10_000);
        Assert.Equal(new[] { Kind.Mark, Kind.TakeAway }, rig.Decisions.Select(d => d.What.Kind));
        cup.State = State.Moved;
        cup.Real = At(400);
        rig.Run(4000);
        Assert.Equal(new[] { Kind.Mark, Kind.TakeAway, Kind.BringBack, Kind.Add }, rig.Decisions.Select(d => d.What.Kind));
    }

    [Fact]
    public void ANewThing_ThatCouldBeAMissingOne_IsAddedAfterTheLongestWait_WhenOneIsSet_AndWithdrawnWhenItWasTheMissingOne()
    {
        var rig = new TableRig(claimedNewWait: 8);
        var cup = rig.Add(1, At(0));
        rig.Run(2000);
        cup.State = State.Unsure;
        var thing = rig.AddNew(200, At(150), 1);
        thing.Moving = true;
        rig.Run(5000);
        thing.Moving = false;
        rig.Run(7500);
        Assert.DoesNotContain(rig.Decisions, d => d.What.Kind == Kind.Add);
        rig.Run(1000);
        Assert.Single(rig.Decisions, d => d.What.Kind == Kind.Add && d.What.Id == 200);
        rig.Run(10_000);
        Assert.DoesNotContain(rig.Decisions, d => d.What.Id == 1 && d.What.Kind != Kind.Mark); // the missing one stays as it is

        thing.Listed = false;
        cup.State = State.Moved;
        cup.Real = At(150);
        rig.Run(4000);
        Assert.Single(rig.Decisions, d => d.What.Kind == Kind.TakeAway && d.What.Id == 200);
        Near(At(150), Assert.Single(rig.Decisions, d => d.What.Kind == Kind.Place && d.What.Id == 1).What.Pose);
    }

    [Fact]
    public void OneReportThatTakesANewThingForAMissingOne_StartsTheWaitAgain()
    {
        var rig = new TableRig();
        rig.Add(1, At(0)).State = State.Unsure;
        rig.Run(1000);
        var thing = rig.AddNew(200, At(300), 1);
        rig.Run(1000);
        thing.CouldBe = [];
        rig.Run(2500);
        thing.CouldBe = [1];
        rig.Run(100);
        thing.CouldBe = [];
        rig.Run(2900);
        Assert.DoesNotContain(rig.Decisions, d => d.What.Kind == Kind.Add);
        rig.Run(1000);
        Assert.Single(rig.Decisions, d => d.What.Kind == Kind.Add);
    }

    [Fact]
    public void AnAddedThing_ThatTheReportsNoLongerName_IsTakenAway_AndComesBackWithThem()
    {
        var rig = new TableRig();
        var known = rig.Add(1, At(0));
        rig.Run(1000);
        var thing = rig.AddNew(200, At(300));
        rig.Run(4500);
        Assert.Equal(Kind.Add, rig.Only().Kind);

        thing.Listed = known.Listed = false; // what the scan knows is never taken away for this
        rig.Run(1000);
        rig.Only();
        rig.Run(500);
        Assert.Equal((200, Kind.TakeAway), (rig.Decisions[1].What.Id, rig.Decisions[1].What.Kind));
        rig.Run(5000);
        Assert.Equal(2, rig.Decisions.Count);

        thing.Listed = true;
        rig.Run(2000);
        Assert.Equal(Kind.BringBack, rig.Decisions[2].What.Kind);
    }

    [Theory]
    [InlineData("hidden")]
    [InlineData("person")]
    [InlineData("now and then")]
    [InlineData("touched")]
    [InlineData("under another")]
    public void AnAddedThing_IsNotTakenAway_While(string what)
    {
        var rig = new TableRig();
        var top = rig.Add(1, At(0));
        rig.Run(1000);
        var thing = rig.AddNew(200, At(300));
        rig.Run(4500);
        rig.Only();
        thing.State = State.Hidden;
        thing.Listed = what == "hidden";
        rig.Person = what == "person";
        thing.Touched = what == "touched";
        top.StandsOn = (byte)(what == "under another" ? 200 : 0);
        for (int i = 0; i < 10; i++)
        {
            rig.Run(800);
            thing.Listed |= what == "now and then";
            rig.Run(100);
            thing.Listed &= what == "hidden";
        }

        rig.Only();
    }

    [Fact]
    public void TwoNewThingsThatCouldBeTheSameMissingOne_GiveOneMark()
    {
        var rig = new TableRig();
        rig.Add(1, At(0)).State = State.Unsure;
        rig.Run(1000);
        var first = rig.AddNew(200, At(300), 1);
        rig.AddNew(201, At(0, 300), 1);
        rig.Run(60_000);
        Assert.Equal(Kind.Mark, rig.Only().Kind);
        Near(At(300), rig.Only().Pose);

        first.Listed = false; // now the second one may be it
        rig.Run(5000);
        Assert.Equal(2, rig.Decisions.Count);
        Near(At(0, 300), rig.Decisions[1].What.Pose);
    }

    [Fact]
    public void AskedUntilThereIsNothingMore_ItEnds_AfterAtMostTwoDecisionsPerThing()
    {
        for (ulong seed = 1; seed <= 40; seed++)
        {
            var rng = new SeededRng(seed);
            int Pick(int n) => (int)(rng.NextUInt64() % (ulong)n);
            Pose Place() => At(50 * Pick(8), 50 * Pick(8), 0, 90 * Pick(4));
            var corrector = new TableRig(maxThings: 12).Corrector;
            var ids = new byte[] { 1, 2, 3, 4, 5, 6, 200, 201, 202, 203 };
            var pose = ids.ToDictionary(id => id, _ => Place());
            var seen = ids.ToDictionary(id => id, _ => Place());
            var copy = ids.Where(id => id < 200).ToDictionary(id => id, id => new CopyThing(id, pose[id], true, false, false, true, 0));
            var output = new SceneCorrection[32];
            int most = 0, all = 0;
            for (long now = 100; now < 60_000; now += 100)
            {
                foreach (byte id in copy.Keys.ToArray())
                {
                    bool held = Pick(40) == 0 || (copy[id].Held && Pick(10) != 0);
                    byte below = (byte)(id > 1 && Pick(20) == 0 ? id - 1 : 0);
                    copy[id] = new CopyThing(id, copy[id].Pose, copy[id].Present, held, held, true, id < 200 && id > 1 ? below : (byte)0);
                }

                corrector.ObserveCopy(now, copy.Values.ToArray());
                var things = new List<ReportedThing>();
                var others = new List<Pose>();
                var couldBe = new List<byte>();
                foreach (byte id in ids.Where(_ => Pick(15) != 0))
                {
                    if (Pick(30) == 0)
                    {
                        seen[id] = Place();
                    }

                    State state = id >= 200 ? State.New : Pick(3) == 0 ? State.Unsure : Pick(8) == 0 ? State.Gone : State.Moved;
                    int otherCount = Pick(2), claims = id >= 200 ? Pick(3) : 0;
                    things.Add(new ReportedThing(id, state, seen[id], 0.001f, 0.01f, Vector3.Zero, 1f, false, others.Count, otherCount,
                        couldBe.Count, claims));
                    others.AddRange(Enumerable.Range(0, otherCount).Select(_ => Place()));
                    couldBe.AddRange(Enumerable.Range(0, claims).Select(_ => (byte)(1 + Pick(6))));
                }

                corrector.ObserveReport(new SceneReport(now / 100, now - 50, now, Pick(100) == 0), things.ToArray(), others.ToArray(),
                    couldBe.ToArray());
                int here = 0;
                while (corrector.TryDecide(now, output, out int count))
                {
                    for (int i = 0; i < count; i++)
                    {
                        SceneCorrection d = output[i];
                        if (d.Kind is Kind.Place or Kind.Add or Kind.BringBack or Kind.TakeAway)
                        {
                            Pose at = d.Kind == Kind.TakeAway ? copy[d.Id].Pose : d.Pose;
                            copy[d.Id] = new CopyThing(d.Id, at, d.Kind != Kind.TakeAway, false, false, true, 0);
                        }
                        else if (d.Kind == Kind.LetGo)
                        {
                            copy[d.Id] = new CopyThing(d.Id, copy[d.Id].Pose, true, false, false, true, 0);
                        }

                        corrector.ObserveOutcome(d, Outcome.Applied, now);
                    }

                    here += count;
                    Assert.True(here <= 2 * ids.Length, $"seed {seed}, {now} ms: {here} decisions at one time");
                }

                most = Math.Max(most, here);
                all += here;
            }

            Assert.True(all > 20 && most > 1, $"seed {seed}: only {all} decisions, {most} at one time");
        }
    }

    [Theory]
    [InlineData(2, true)]
    [InlineData(3, false)]
    public void ANewThing_IsAdded_OnlyWhenHalfOfTheReportsShowIt(int showsOneOf, bool added)
    {
        var rig = new TableRig();
        rig.Add(1, At(0));
        rig.Run(2000);
        var ball = rig.AddNew(200, At(300));
        for (int i = 0; i < 100; i++)
        {
            // Two in a row, or no pose is settled; then as many without as the share asks for.
            ball.Listed = i % (2 * showsOneOf) < 2;
            rig.Run(100);
        }

        Assert.Equal(added, rig.Decisions.Any(d => d.What.Kind == Kind.Add));
    }

    [Fact]
    public void ThereIsRoomForNoMoreThings_ThanTheCopyCanHave()
    {
        var rig = new TableRig(maxThings: 2);
        rig.Add(1, At(0));
        rig.Run(2000);
        rig.AddNew(200, At(150));
        rig.AddNew(201, At(250));
        rig.Run(5000);
        Assert.Equal(200, rig.Only().Id);
    }

    // ---- Clause 6 and Reset ----

    [Fact]
    public void TwoRuns_DecideAlike_AndSoDoesOneAfterReset()
    {
        var first = new TableRig();
        Busy(first);
        var second = new TableRig();
        Busy(second);
        Assert.NotEmpty(first.Decisions);
        Assert.Equal(first.Decisions, second.Decisions);

        // The same corrector again after Reset: the same decisions, only the batch numbers run on.
        var again = new TableRig();
        Busy(again);
        int batches = again.Decisions.Max(d => d.What.Batch) + 1;
        again.Corrector.Reset(0);
        var replay = new TableRig(again.Corrector);
        Busy(replay);
        Assert.Equal(first.Decisions.Select(d => (d.At, d.What.Id, d.What.Kind, d.What.Reason, d.What.Batch, d.What.Pose)),
            replay.Decisions.Select(d => (d.At, d.What.Id, d.What.Kind, d.What.Reason, d.What.Batch - batches, d.What.Pose)));
    }

    private static void Busy(TableRig rig)
    {
        for (byte id = 1; id <= 12; id++)
        {
            rig.Add(id, At(40 * id, 30 * (id % 3)), standsOn: (byte)(id % 4 == 0 ? id - 1 : 0));
        }

        var rng = new SeededRng(5);
        rig.See = p => Noisy(p, ref rng);
        var choose = new SeededRng(6);
        rig.Answer = _ => (Outcome)(choose.NextUInt64() % 9 % 7);
        for (int i = 0; i < 300; i++)
        {
            var t = rig.Things[(int)(choose.NextUInt64() % 12)];
            t.State = (State)(choose.NextUInt64() % 5);
            t.Real = At(40 * t.Id + (float)choose.NextDouble() * 60, yawDeg: (float)choose.NextDouble() * 90);
            t.Touched = choose.NextUInt64() % 10 == 0;
            t.Held = choose.NextUInt64() % 10 == 0;
            rig.Run(200);
        }
    }

    [Fact]
    public void AfterReset_TheMomentOfTheReset_IsTheLastChange()
    {
        var rig = new TableRig();
        var cup = rig.Add(1, At(0));
        cup.State = State.Moved;
        cup.Real = At(15);
        rig.Run(300);
        rig.Corrector.Reset(rig.Now);
        cup.Copy = At(0);
        long reset = rig.Now;
        rig.AddNew(200, At(200));
        rig.Run(5000);
        Assert.Equal(2, rig.Decisions.Count);
        Assert.All(rig.Decisions, d => Assert.True(d.At > reset + Guard + PictureAge));
    }

    [Fact]
    public void AnOutcomeFromBeforeAReset_IsIgnored()
    {
        var rig = new TableRig { Answer = _ => Outcome.Failed };
        var cup = rig.Add(1, At(0));
        rig.Run(2000);
        cup.State = State.Moved;
        cup.Real = At(15);
        rig.Run(300);
        SceneCorrection old = rig.Only();
        rig.Corrector.Reset(rig.Now);
        rig.Corrector.ObserveOutcome(old, Outcome.Applied, rig.Now);
        rig.Answer = _ => Outcome.Applied;
        rig.Run(3000);
        Assert.Equal(2, rig.Decisions.Count);
        Assert.True(rig.Decisions[1].What.Batch > old.Batch);
    }

    // ---- No allocation ----

    [Fact]
    public void NothingIsAllocated()
    {
        AllocationAssert.Zero(HotPath(new AtRestSceneCorrector(SceneCorrectorConfig.Default(1000, 40))), 2_000);
    }

    internal static Action HotPath(Contracts.ISceneCorrector corrector)
    {
        var copy = new CopyThing[20];
        var seen = new ReportedThing[21];
        var others = new Pose[21];
        var couldBe = new byte[] { 1 };
        var output = new SceneCorrection[32];
        long now = 0, number = 0;
        return () =>
        {
            now += 100;
            number++;
            float place = number / 20 % 2 * 0.1f;
            for (int i = 0; i < seen.Length; i++)
            {
                byte id = (byte)(i + 1);
                var pose = new Pose(new Vector3(i * 0.05f + place, 0, 0), Quaternion.Identity);
                others[i] = pose;
                if (i < copy.Length)
                {
                    copy[i] = new CopyThing(id, new Pose(new Vector3(i * 0.05f, 0, 0), Quaternion.Identity), true, false,
                        i == 3 && number % 40 > 20, true, (byte)(i % 3 == 0 ? 0 : i));
                }

                seen[i] = new ReportedThing(i == 20 ? (byte)200 : id, i == 20 ? State.New : i == 7 ? State.Gone : State.Moved, pose, 0.001f,
                    0.01f, i == 5 ? Vector3.UnitZ : Vector3.Zero, 1f, false, i, 1, 0, i == 20 ? 1 : 0);
            }

            corrector.ObserveCopy(now, copy);
            corrector.ObserveReport(new SceneReport(number, now - 50, now, false), seen, others, couldBe);
            corrector.TryDecide(now, output, out int count);
            for (int i = 0; i < count; i++)
            {
                corrector.ObserveOutcome(output[i], (Outcome)(number % 4), now);
            }

            if (number % 500 == 0)
            {
                corrector.Reset(now);
            }
        };
    }
}
