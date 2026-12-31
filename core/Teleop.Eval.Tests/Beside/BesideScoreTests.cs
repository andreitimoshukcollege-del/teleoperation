using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Numerics;
using Teleop.Eval.Beside;
using Teleop.RobotHost.Live;
using Xunit;

namespace Teleop.Eval.Tests.Beside
{
    /// <summary>
    /// A made-up run with known answers. The clock reads 1000 s when the push begins; the second table's thing slides 100 mm along x from
    /// 1 to 2 s after it, the copy's as far as a test says. The run is watched for 30 s.
    /// </summary>
    public sealed class BesideScoreTests : IDisposable
    {
        private const long Second = 1_000_000_000;
        private const long Began = 1000 * Second;
        private static readonly LiveScanPart[] Parts = { new LiveScanPart("box", 1, new Vector3(0.3f, 0f, 0.05f)), new LiveScanPart("other", 2, new Vector3(0.3f, 0.2f, 0.05f)) };
        private static readonly HashSet<byte> Joints = new HashSet<byte> { 1 };

        private readonly string _folder = Directory.CreateDirectory(Path.Combine(Path.GetTempPath(), "beside-score-" + Guid.NewGuid().ToString("N"))).FullName;

        public void Dispose() => Directory.Delete(_folder, true);

        /// <summary>A correction of the box or of the other thing: seconds after the push, and where along x it puts it.</summary>
        private sealed record Fix(double At, double X, int Id = 1, string Outcome = "Applied");

        private static long T(double seconds) => Began + (long)Math.Round(seconds * Second);

        private static double Slide(double t, double from, double to) => from + (to - from) * Math.Clamp(t - 1, 0, 1);

        private BesideRun Run(double copyEnds, Fix[]? fixes = null, double? touchAt = null, double copyTurnDeg = 0, string otherPoses = "", double realTurnDeg = 0, double lag = 0, double armOffAfter = 0, double? handAt = null, string live = "on", int errorMm = 2)
        {
            fixes ??= Array.Empty<Fix>();
            foreach (string d in new[] { "copy", "real", "drive" }) Directory.CreateDirectory(Path.Combine(_folder, d));
            File.WriteAllText(Path.Combine(_folder, "run.json"), "{\"scan\":\"made.tscan\",\"live\":\"" + live + "\",\"network\":\"lan\",\"seed\":1,\"slow\":false,\"start_exit\":0,\"pace_windows\":{\"copy\":{\"median\":0.98,\"p5\":0.9,\"worst_10s\":0.85},\"real\":null},\"load\":[12.5,1,1]}");
            const string same = "[[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]]";
            // On the second table the box has number 7, its body's zero is 10 mm beside its middle, and nothing has another place than the scan says.
            File.WriteAllText(Path.Combine(_folder, "table.json"), $"{{\"parts\":{{\"box\":{{\"id\":7,\"T_ref\":[0.31,0,0.05],\"T_true_scan\":{same}}},\"other\":{{\"id\":8,\"T_ref\":[0.3,0.2,0.05],\"T_true_scan\":{same}}},\"ghost\":\"absent\"}}}}");
            File.WriteAllText(Path.Combine(_folder, "drive", "summary.json"), FormattableString.Invariant($"{{\"exit\":0,\"pushes\":[{{\"target\":1,\"way\":999,\"push\":1000,\"back\":1002,\"end\":1003}}],{(handAt is double h ? FormattableString.Invariant($"\"by_hand\":[{{\"target\":2,\"from\":{1000 + h},\"done\":true,\"outcome\":\"applied\"}}],") : "")}\"first_command\":999,\"stages\":[{{\"t\":999,\"stage\":\"Together\",\"text\":\"\"}},{{\"t\":1005,\"stage\":\"Behind\",\"text\":\"late\"}}],\"seconds_in\":{{\"Together\":30,\"Behind\":10}}}}"));

            var copy = new List<string>();
            var real = new List<string>();
            string Turn(double deg) => FormattableString.Invariant($"{Math.Cos(deg * Math.PI / 360):R}:0:0:{Math.Sin(deg * Math.PI / 360):R}");
            for (int k = -100; k <= 1500; k++)
            {
                double t = k * 0.02;
                double x = Slide(t, 0.3, copyEnds), other = 0.3;
                foreach (Fix f in fixes) if (f.Outcome == "Applied" && t >= f.At + 0.02) (x, other) = f.Id == 1 ? (f.X, other) : (x, f.X);
                double body = Slide(t, 0.31, 0.41);
                copy.Add(FormattableString.Invariant($"WO|{T(t)}|{T(t)}|0|1:{x:R}:0:0.05:{Turn(t > 1.5 ? copyTurnDeg : 0)};2:{other:R}:0.2:0.05:1:0:0:0"));
                double bodyY = 0, turn = t > 1.5 ? realTurnDeg : 0;
                if (turn != 0) (body, bodyY) = (body - 0.01 + 0.01 * Math.Cos(turn * Math.PI / 180), 0.01 * Math.Sin(turn * Math.PI / 180)); // about its middle
                real.Add(FormattableString.Invariant($"WO|{T(t)}|{T(t)}|0|7:{body:R}:{bodyY:R}:0.05:{Turn(turn)};8:{(handAt is double hand ? 0.3 + 0.1 * Math.Clamp(t - hand, 0, 1) : 0.3):R}:0.2:0.05:1:0:0:0"));
                if (k % 5 == 0)
                {
                    copy.Add(FormattableString.Invariant($"JC|{T(t)}|{T(t)}|{k + 200}|0|{(k == 0 ? "S" : "A")}|1:0.5:1"));
                    real.Add(FormattableString.Invariant($"JC|{T(t + lag)}|{T(t + lag)}|{k + 200}|0|A|1:0.5:1"));
                }

                double off = fixes.Length > 0 && t > fixes[0].At ? armOffAfter : 0;
                copy.Add(FormattableString.Invariant($"FR|{T(t)}|1|{T(t)}|{T(t)}|0|0|1:1:{0.5 + 0.01 + off:R};10:1:3"));
            }

            if (touchAt is double at) copy.AddRange(new[] { FormattableString.Invariant($"WC|{T(at)}|{T(at)}|0:5:1:0.4"), FormattableString.Invariant($"WC|{T(at + 0.05)}|{T(at + 0.05)}|") });
            File.WriteAllLines(Path.Combine(_folder, "copy", "robothost.jlog"), copy.OrderBy(l => long.Parse(l.Split('|')[1])));
            File.WriteAllLines(Path.Combine(_folder, "real", "robothost.jlog"), real);
            File.WriteAllLines(Path.Combine(_folder, "copy", "corrections.jsonl"), fixes.Select(f => FormattableString.Invariant(
                $"{{\"ticks\":{T(f.At)},\"answered_ticks\":{T(f.At + 0.02)},\"corrector\":\"at-rest\",\"report\":1,\"id\":{f.Id},\"part\":\"{(f.Id == 1 ? "box" : "other")}\",\"kind\":\"Place\",\"reason\":\"SeenElsewhere\",\"batch\":1,\"asked\":[{f.X},0,0.05,1,0,0,0],\"outcome\":\"{f.Outcome}\",\"why\":\"{f.Outcome}\",\"got\":[{f.X},0,0.05,1,0,0,0],\"stopped_by\":null}}")));
            var reports = new List<string>();
            for (int n = 0; n < 30; n++)
            {
                double picture = n * 1.0 + 0.5, x = picture < 2 ? 0 : 0.1;
                string pose = FormattableString.Invariant($"[[1,0,0,{x}],[0,1,0,0],[0,0,1,0],[0,0,0,1]]");
                reports.Add(FormattableString.Invariant($"{{\"arrived_ticks\":{T(picture + 0.3)},\"shift_ticks\":0,\"report\":{n},\"format\":\"teleop-live-scan\",\"version\":1,\"n\":{n},\"person\":false,\"picture_age_ms\":{{\"left\":100,\"right\":null}},\"report_time\":{T(picture + 0.1)},")
                    + $"\"things\":[{{\"part\":\"box\",\"state\":\"{(picture < 4 ? "there" : "moved")}\",\"pose\":{pose}{otherPoses},\"error_mm\":{errorMm},\"error_deg\":1,\"seen\":1,\"moving\":false,\"what\":\"\"}}],\"new\":[]}}");
            }

            File.WriteAllLines(Path.Combine(_folder, "copy", "live.jsonl"), reports);
            return BesideRun.Load(_folder, Parts);
        }

        [Fact]
        public void AGapThatACorrectionHalvesIsMeasuredAtEachMoment()
        {
            BesideRun run = Run(0.42, new[] { new Fix(6, 0.41) });
            BesideRow row = Assert.Single(BesideScore.Rows(run));
            Assert.True(row.Target && row.MovedReal && row.MovedCopy && !row.CorrectedBeforeRest);
            Assert.Equal(0, row.Before.Mm, 2);
            Assert.Equal(20, row.Rest.Mm, 1);
            Assert.Equal(10, row.After.Mm, 1);
            Assert.Equal(100, row.TravelRealMm, 1);
            Assert.InRange(row.RestRealSeconds, 1.97, 2.0);
            BesideCorrectionRow c = Assert.Single(BesideScore.Corrections(run, Joints));
            Assert.Equal((20.0, 10.0, false, false, false), (Math.Round(c.Before!.Value.Mm, 1), Math.Round(c.After!.Value.Mm, 1), c.Worse, c.NobodyMoved, c.Touched));
        }

        [Fact]
        public void RightAfterIsCountedFromTheRealThingsRest_AndTheWayThereIsTold()
        {
            BesideRow row = Assert.Single(BesideScore.Rows(Run(0.43, new[] { new Fix(6, 0.405) })));
            Assert.InRange(row.RightSeconds!.Value, 4.0, 4.08);
            Assert.InRange(row.PictureSeconds!.Value, 0.78, 0.85); // of 2.5 s, arrived at 2.8
            Assert.InRange(row.MovedSeconds!.Value, 2.78, 2.85); // of 4.5 s, arrived at 4.8
            Assert.InRange(row.DecidedSeconds!.Value, 3.98, 4.05);
            Assert.InRange(row.AppliedSeconds!.Value, 4.0, 4.07);
            Assert.Contains("Moved", row.Said, StringComparison.Ordinal);
            Assert.Contains("0.0 mm off", row.Said, StringComparison.Ordinal);
        }

        [Fact]
        public void AThingRightForAWhileOnlyWasNeverRight()
        {
            BesideRow row = Assert.Single(BesideScore.Rows(Run(0.43, new[] { new Fix(6, 0.40), new Fix(20, 0.44) })));
            Assert.Null(row.RightSeconds);
            Assert.Equal(0, row.After.Mm, 1); // 15 s after its rest it was
        }

        [Fact]
        public void TheSecondsItWasNotRightAreCounted()
        {
            BesideRow row = Assert.Single(BesideScore.Rows(Run(0.43, new[] { new Fix(6, 0.405), new Fix(20, 0.44) })));
            Assert.InRange(row.WrongSeconds, 4.0 + 9.9, 4.1 + 10.1); // 2 to 6 s, and 20 to 30 s
            Assert.Equal(0, row.MissingSeconds);
        }

        [Theory]
        [InlineData(0.05)]
        [InlineData(0.32)]
        public void TheRobotsArmTrailsTheCopysByWhatItWasMadeTo(double by)
        {
            static double[] Arm(double t) => new[] { 0.6 * Math.Sin(t), t < 20 ? 0.1 * t : 2.0, 0.3 };
            List<BesideTrail.Arms> arms = Enumerable.Range(0, 300).Select(k => k * 0.11).Select(t => new BesideTrail.Arms(t, Arm(t - by), Arm(t))).ToList();
            List<BesideTrail.Window> told = BesideTrail.Windows(arms);
            Assert.True(told.Count > 10);
            Assert.All(told, w => Assert.InRange(w.Seconds!.Value, by - 0.02, by + 0.02));
            Assert.Empty(BesideTrail.Windows(arms.Select(a => a with { Robot = Arm(1), Copy = Arm(1) }).ToList())); // it stands
            Assert.All(BesideTrail.Windows(arms.Select(a => a with { Robot = Arm(a.T - 3) }).Where(a => a.T < 20).ToList()), w => Assert.True(w.Seconds is null or > 1.0)); // too late to tell
        }

        private static double Mm(BesideSeen.Curve c, double seconds) => c.Mm[(int)Math.Round(seconds / BesideSeen.StepSeconds)];

        private static BesideSeen.Curve Line(BesideRun run, string line, double delay) => BesideSeen.Of(run, (long)(delay * Second)).Single(c => c.Line == line);

        [Fact]
        public void APushIsSeenLaterByBothWays_AndSoIsItsCorrection()
        {
            // Both slide 100 mm in one second from 1 s on, the copy 30 mm farther; at 6 s it is put right. The curve's zero is at 1 s, when the copy starts.
            BesideRun run = Run(0.43, new[] { new Fix(6, 0.40) });
            BesideSeen.Curve now = Line(run, BesideSeen.Corrected, 0), late = Line(run, BesideSeen.Corrected, 0.8);
            Assert.Equal((30.0, 0.0), (Math.Round(Mm(now, 4.9), 1), Math.Round(Mm(now, 5.2), 1)));
            Assert.InRange(Mm(late, 0.7), 88, 95); // the copy is under way at 130 mm/s, the robot has not begun
            Assert.Equal(30, Mm(late, 5.2), 1); // a correction that is not shifted is caught here: it would be 0
            Assert.Equal(30, Mm(late, 6.5), 1); // and one that is late by one way only, here
            Assert.Equal(0, Mm(late, 6.7), 1);
            BesideSeen.Curve look = Line(run, BesideSeen.Late, 0.8);
            Assert.InRange(look.MostMm, 79, 81); // 0.8 s behind at 100 mm/s
            Assert.Equal(0, Mm(look, 3), 1);
        }

        [Fact]
        public void AHandAtTheTableIsSeenLaterByOneWay()
        {
            BesideRun run = Run(0.40, new[] { new Fix(15, 0.40, Id: 2) }, handAt: 10);
            BesideSeen.Curve late = BesideSeen.Of(run, (long)(0.8 * Second)).Single(c => c.Line == BesideSeen.Corrected && c.Event.ByHand);
            Assert.InRange(Mm(late, 0.5), 45, 55); // the path itself is not shifted
            Assert.Equal((100.0, 0.0), (Math.Round(Mm(late, 5.7), 1), Math.Round(Mm(late, 5.95), 1)));
        }

        private static BesideSeen.Curve Arrival(BesideRun run, string line, double delay, bool byHand = false) =>
            BesideSeen.Of(run, (long)(delay * Second), BesideSeen.OnArrival).Single(c => c.Line == line && c.Event.ByHand == byHand);

        [Fact]
        public void OnArrivalACopyThatPushesTheSameIsRight_AndThePerfectLookIsLateByBothWays()
        {
            // Both slide 100 mm in one second from 1 s on, at 100 mm/s: 0.3 s are 30 mm.
            BesideRun run = Run(0.40);
            Assert.InRange(Mm(Line(run, BesideSeen.Corrected, 0.3), 0.5), 28, 32);
            BesideSeen.Curve copy = Arrival(run, BesideSeen.Corrected, 0.3), look = Arrival(run, BesideSeen.Late, 0.3);
            Assert.InRange(copy.MostMm, 0, 0.01);
            Assert.InRange(Mm(Line(run, BesideSeen.Late, 0.3), 0.8), 28, 32);
            Assert.InRange(Mm(look, 0.8), 58, 62);
            Assert.InRange(look.FirstMeanMm, 19, 21); // 100 mm for 0.6 s, over 3 s
            Assert.Equal(0, look.FirstMissingSeconds);
            Assert.Equal(Line(run, BesideSeen.Late, 0).Mm, Arrival(run, BesideSeen.Late, 0).Mm);
        }

        [Fact]
        public void OnArrivalACorrectionComesWhenItCameBefore()
        {
            BesideSeen.Curve late = Arrival(Run(0.43, new[] { new Fix(6, 0.40) }), BesideSeen.Corrected, 0.8);
            Assert.Equal((30.0, 0.0), (Math.Round(Mm(late, 6.5), 1), Math.Round(Mm(late, 6.7), 1))); // the view is the same curve: put right 1.6 s after 6 s
        }

        [Fact]
        public void OnArrivalAHandIsJudgedBeforeItCanBeSeen()
        {
            // The hand moves the thing 100 mm in one second from 10 s on, the correction comes at 15 s. The curve begins 0.8 s before the hand.
            BesideRun run = Run(0.40, new[] { new Fix(15, 0.40, Id: 2) }, handAt: 10);
            BesideSeen.Curve late = Arrival(run, BesideSeen.Corrected, 0.8, true), look = Arrival(run, BesideSeen.Late, 0.8, true);
            Assert.InRange(Mm(late, 0.5), 45, 55);
            Assert.Equal((100.0, 0.0), (Math.Round(Mm(late, 6.5), 1), Math.Round(Mm(late, 6.75), 1)));
            Assert.Equal(100, Mm(look, 1.2), 1); // it began to be seen 1.6 s after the curve's zero
            Assert.InRange(Mm(look, 2.1), 45, 55);
        }

        [Fact]
        public void TwoViewsOfOneRunAreComparedEventByEvent()
        {
            List<BesideSeen.Curve> curves = BesideSeen.Of(Run(0.40), (long)(0.3 * Second), BesideSeen.OnArrival);
            (double copy, double look) = Assert.Single(Assert.Single(BesideSeen.Same(curves, BesideSeen.OnArrival, curves[0].Event.Kind, BesideSeen.Late, c => c.FirstMeanMm)));
            Assert.InRange(copy, 0, 0.01);
            Assert.InRange(look, 19, 21);
        }

        [Fact]
        public void RepeatsOfARunAreOneCase()
        {
            BesideRun with = Run(0.43, new[] { new Fix(6, 0.40) }), without = Run(0.43, live: "off");
            BesideSeen.Pair p = Assert.Single(BesideSeen.PairsOf(new[] { with, with, without }.SelectMany(r => BesideSeen.Of(r, 0))));
            Assert.Equal((2, 1, true, true), (p.RunsWith, p.RunsWithout, p.WithMm < p.WithoutMm - 3, p.WithFirstMm == p.WithoutFirstMm));
        }

        [Fact]
        public void TheDelayedLookHoldsTheNewestReportThatHasArrived()
        {
            BesideSeen.Curve look = Line(Run(0.40), BesideSeen.Look, 0.3); // the first picture after the slide began to end is of 2.5 s: arrived at 2.8 s, and 0.6 s later here
            Assert.Equal((100.0, 0.0), (Math.Round(Mm(look, 2.3), 1), Math.Round(Mm(look, 2.45), 1)));
        }

        [Fact]
        public void WithTheLiveScanOffOnlyTheUncorrectedCopyIsTold() =>
            Assert.Equal(BesideSeen.Copy, Assert.Single(BesideSeen.Of(Run(0.43, live: "off"), 0)).Line);

        [Fact]
        public void WithoutACorrectionItIsNeverRight() => Assert.Null(Assert.Single(BesideScore.Rows(Run(0.43))).RightSeconds);

        [Fact]
        public void ACorrectionThatMakesItWorseIsCounted_AndOneByTwoMillimetresIsNot()
        {
            Assert.True(Assert.Single(BesideScore.Corrections(Run(0.405, new[] { new Fix(6, 0.42) }), Joints)).Worse);
            Assert.False(Assert.Single(BesideScore.Corrections(Run(0.405, new[] { new Fix(6, 0.407) }), Joints)).Worse);
        }

        [Fact]
        public void ACorrectionWhileTouchingIsCounted()
        {
            Assert.True(Assert.Single(BesideScore.Corrections(Run(0.42, new[] { new Fix(6, 0.40) }, touchAt: 5.8), Joints)).Touched);
            Assert.False(Assert.Single(BesideScore.Corrections(Run(0.42, new[] { new Fix(6, 0.40) }, touchAt: 5.0), Joints)).Touched);
        }

        [Fact]
        public void ACorrectionOfAThingNobodyMovedIsCounted()
        {
            BesideRun run = Run(0.40, new[] { new Fix(6, 0.35, Id: 2) });
            BesideCorrectionRow c = Assert.Single(BesideScore.Corrections(run, Joints));
            Assert.True(c.NobodyMoved && c.Worse);
            Assert.False(BesideScore.Rows(run).Single(r => r.Thing == "other").Moved);
        }

        [Fact]
        public void ARefusedCorrectionChangesNothing()
        {
            BesideRun run = Run(0.43, new[] { new Fix(6, 0.40, Outcome: "HandsOn") });
            BesideRow row = Assert.Single(BesideScore.Rows(run));
            Assert.Null(row.RightSeconds);
            Assert.Null(row.AppliedSeconds);
            Assert.NotNull(row.DecidedSeconds);
            Assert.Contains("refused: HandsOn", row.Decided, StringComparison.Ordinal);
        }

        [Fact]
        public void ASymmetricBowlTurnedAQuarterIsRight_ABoxIsNot()
        {
            const string quarter = ",\"other_poses\":[[[0,-1,0,0.4],[1,0,0,-0.3],[0,0,1,0],[0,0,0,1]]]"; // the same bowl, turned about its middle once moved
            BesideRow box = Assert.Single(BesideScore.Rows(Run(0.40, copyTurnDeg: 90)));
            Assert.Equal(90, box.Rest.Deg, 1);
            Assert.Null(box.RightSeconds);
            BesideRow bowl = Assert.Single(BesideScore.Rows(Run(0.40, copyTurnDeg: 90, otherPoses: quarter)));
            Assert.Equal(0, bowl.Rest.Deg, 1);
            Assert.NotNull(bowl.RightSeconds);
            Assert.True(bowl.RightOnlyBySymmetry && !box.RightOnlyBySymmetry);
        }

        [Fact]
        public void AGapThatNoSymmetryMakesRightIsToldPlainly()
        {
            // The reports aren't sure about the turn, and list the thing also 45 degrees round with its middle 20 mm on.
            const string doubt = ",\"other_poses\":[[[0.70711,-0.70711,0,0.20787],[0.70711,0.70711,0,-0.21213],[0,0,1,0],[0,0,0,1]]]";
            BesideRow row = Assert.Single(BesideScore.Rows(Run(0.50, otherPoses: doubt)));
            Assert.Equal((100.0, 0.0), (Math.Round(row.Rest.Mm, 1), Math.Round(row.Rest.Deg, 1))); // nobody turned it
            Assert.False(row.RightOnlyBySymmetry);
        }

        [Fact]
        public void AGapThatWasCorrectedTooLateSaysSo()
        {
            Assert.StartsWith("corrected only 19.0 s after its rest; 0.0 mm, 0.0 deg off", Assert.Single(BesideScore.Rows(Run(0.43, new[] { new Fix(21, 0.40) }))).LeftAlone, StringComparison.Ordinal);
            Assert.StartsWith("corrected, and still off; 15.0 mm", Assert.Single(BesideScore.Rows(Run(0.43, new[] { new Fix(6, 0.415) }))).LeftAlone, StringComparison.Ordinal);
        }

        [Fact]
        public void WorseIsToldByItsKind()
        {
            static string Page(BesideRun run) => BesideSummary.Text(new List<BesideRun> { run }, new List<BesideScoreCommand.Ended>(), 1, BesideScore.Rows(run), BesideScore.Corrections(run, Joints));
            Assert.Contains("1 of 1 (0 taken away though it stood elsewhere on the second table, 0 put nearer but turned more, 1 farther off or only turned)", Page(Run(0.42, new[] { new Fix(6, 0.45) })), StringComparison.Ordinal);
            Assert.Contains("| 0 of 1 |", Page(Run(0.42, new[] { new Fix(6, 0.40) })), StringComparison.Ordinal);
        }

        [Fact]
        public void ATurnAboutTheMiddleOfTheRealThingIsNoShift()
        {
            BesideRow row = Assert.Single(BesideScore.Rows(Run(0.40, realTurnDeg: 40)));
            Assert.Equal(0, row.Rest.Mm, 1);
            Assert.Equal(40, row.Rest.Deg, 1);
        }

        [Fact]
        public void WhileMovingTheWorldsAreComparedAtTheSameCommand()
        {
            // Both slide alike, the second table 0.2 s later in time and no later in commands: only its table is not late here, so 20 mm.
            BesideRow row = Assert.Single(BesideScore.Rows(Run(0.40, lag: 0.2)));
            Assert.Equal(20, row.MovingP95Mm!.Value, 0);
            Assert.Equal(0, Assert.Single(BesideScore.Rows(Run(0.40))).MovingP95Mm!.Value, 1);
        }

        [Fact]
        public void TheArmsChangeAndTheRunsOwnFiguresAreRead()
        {
            BesideRun run = Run(0.42, new[] { new Fix(6, 0.40) }, armOffAfter: 0.02);
            BesideCorrectionRow c = Assert.Single(BesideScore.Corrections(run, Joints)); // motor 10 is no joint of the arm
            Assert.Equal(0.02 * 180 / Math.PI, c.ArmChangeDeg, 2);
            Assert.Equal(0.75, run.TogetherShare, 3);
            Assert.Equal(new[] { "ghost" }, run.Absent);
            Assert.Equal(1, run.CopyArm.Outcomes["stale"]);
            Assert.Equal("6.0 s Behind: late", Assert.Single(BesideSummary.FellOut(run)));
            Assert.Contains("| on | lan | 1 (1) | 1 | 0.0 / ", BesideSummary.Text(new List<BesideRun> { run }, new List<BesideScoreCommand.Ended>(), 1, BesideScore.Rows(run), BesideScore.Corrections(run, Joints)), StringComparison.Ordinal);
        }

        [Fact]
        public void WhatAHandMovedAtTheRealTableIsAClassOfItsOwn()
        {
            // The push leaves nothing; 10 s later a hand takes the other thing 100 mm away, and a correction follows it 4 s after that.
            BesideRun run = Run(0.40, new[] { new Fix(15, 0.40, Id: 2) }, handAt: 10);
            List<BesideRow> rows = BesideScore.Rows(run);
            Assert.Equal(new[] { ("box", false), ("other", true) }, rows.Select(r => (r.Thing, r.Event.ByHand)));
            BesideRow hand = rows[1];
            Assert.True(hand.Target && hand.MovedReal && !hand.MovedCopy);
            Assert.Equal((0.0, 100.0, 0.0), (Math.Round(hand.Before.Mm, 1), Math.Round(hand.Rest.Mm, 1), Math.Round(hand.After.Mm, 1)));
            Assert.InRange(hand.RightSeconds!.Value, 3.98, 4.08);
            List<BesideCorrectionRow> set = BesideScore.Corrections(run, Joints);
            Assert.True(Assert.Single(set).Event!.ByHand);
            string text = BesideSummary.Text(new List<BesideRun> { run }, new List<BesideScoreCommand.Ended> { new("", "x-start-failed", "made", "on", "lan", 1, true, "the worlds did not start") }, 3, rows, set);
            Assert.Contains("1 of 3 starts failed.", text, StringComparison.Ordinal);
            Assert.Contains("| on | lan | 1 (1) | 1 | 0.0 / 0.0 / 0.0 mm, 0.0 / 0.0 / 0.0 deg | 0.0 / 0.0 / 0.0 mm, 0.0 / 0.0 / 0.0 deg | 0.0 / 0.0 / 0.0 mm, 0.0 / 0.0 / 0.0 deg | 1 / 0 / 0 / 0 / 0 | 0 % | 0 % | 0 of 0 | 0 |", text, StringComparison.Ordinal);
            Assert.Contains("| 0 / 1 / 0 / 0 / 0 | 21 % | 0 % | 0 of 1 | 0 |", text, StringComparison.Ordinal);
            Assert.Contains("0.980 / 0.900 / 0.850", text, StringComparison.Ordinal);
        }

        [Fact]
        public void AGapSmallerThanTheReportsCanSayForSureIsToldAsThat()
        {
            BesideRow small = Assert.Single(BesideScore.Rows(Run(0.405))); // 5 mm; the reports state 2 mm and 1 degree
            Assert.Equal((6.0, 3.0), (Math.Round(small.SureMm, 2), Math.Round(small.SureDeg, 2)));
            Assert.StartsWith("smaller than the live scan can say for sure", small.LeftAlone, StringComparison.Ordinal);
            Assert.EndsWith("and it was left", Assert.Single(BesideScore.Rows(Run(0.405, errorMm: 1))).LeftAlone, StringComparison.Ordinal);
            Assert.Equal("the live scan corrected nothing in this run", Assert.Single(BesideScore.Rows(Run(0.405, live: "off"))).LeftAlone);
            Assert.Equal("", Assert.Single(BesideScore.Rows(Run(0.402))).LeftAlone);
        }

        [Fact]
        public void PercentilesAreNearestRank()
        {
            Assert.Equal(5, BesideScore.Percentile(Enumerable.Range(1, 10).Select(i => (double)i), 50));
            Assert.Equal(9, BesideScore.Percentile(Enumerable.Range(1, 10).Select(i => (double)i), 90));
        }
    }
}
