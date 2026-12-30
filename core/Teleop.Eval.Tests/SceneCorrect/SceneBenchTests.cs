using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using Teleop.Core.Registry;
using Teleop.Eval.SceneCorrect;
using Teleop.RobotHost.Live;
using Xunit;

namespace Teleop.Eval.Tests.SceneCorrect
{
    /// <summary>A made-up table: one thing moved and seen right, one moved and seen wrong, one taken away, one untouched.</summary>
    public class SceneBenchTests
    {
        private const long Second = 1_000_000_000;

        private static readonly LiveScanPart[] Parts =
        {
            new LiveScanPart("good", 1, new Vector3(0.3f, 0.0f, 0f)),
            new LiveScanPart("bad", 2, new Vector3(0.3f, 0.2f, 0f)),
            new LiveScanPart("taken", 3, new Vector3(0.3f, -0.2f, 0f)),
            new LiveScanPart("left", 4, new Vector3(0.5f, 0.0f, 0f)),
        };

        private static string Shift(double x) => FormattableString.Invariant($"[[1,0,0,{x}],[0,1,0,0],[0,0,1,0],[0,0,0,1]]");

        private static string Thing(string name, string state, string pose) =>
            $"{{\"part\":\"{name}\",\"state\":\"{state}\",\"pose\":{pose},\"error_mm\":2,\"error_deg\":1,\"seen\":1,\"moving\":false,\"what\":\"\"}}";

        // Ten reports of the table as scanned, then 40 after the hand's change, 5 s later.
        private static BenchTable Table()
        {
            var lines = new List<string>();
            var truth = new List<TruthLine>();
            var unmatched = new HashSet<string>();
            for (int n = 0; n < 50; n++)
            {
                bool after = n >= 10;
                long picture = 100 * Second + n * Second / 10 + (after ? 5 * Second : 0);
                string Report(string good, string bad, string taken) =>
                    string.Join(",", good, bad, taken, Thing("left", "there", Shift(0)));
                string still(string name) => Thing(name, "there", Shift(0));
                string reported = after
                    ? Report(Thing("good", "moved", Shift(0.1)), Thing("bad", "moved", Shift(0.05)), Thing("taken", "gone", "null"))
                    : Report(still("good"), still("bad"), still("taken"));
                string real = after
                    ? Report(Thing("good", "moved", Shift(0.1)), Thing("bad", "moved", Shift(0.1)), Thing("taken", "gone", "null"))
                    : Report(still("good"), still("bad"), still("taken"));
                lines.Add($"{{\"format\":\"teleop-live-scan\",\"version\":1,\"n\":{n},\"person\":false,\"picture_age_ms\":{{\"left\":50,\"right\":null}}," +
                    $"\"report_time\":{picture + Second / 20},\"things\":[{reported}],\"new\":[]}}");
                truth.Add(BenchTable.ReadTruth($"{{\"n\":{n},\"picture_time\":{picture},\"things\":[{real}],\"new\":[]}}", Parts, unmatched));
            }

            return new BenchTable { Name = "table-made-up", Parts = Parts, Lines = lines.ToArray(), Truth = truth.ToArray(), Unmatched = unmatched, StillLines = 10 };
        }

        private static TableResult Run(string corrector, bool still = false) => SceneBench.Run(Table(), Registries.SceneCorrectors[corrector], still);

        // A box 6 x 4 x 8 cm that somebody puts down after ten reports: its middle is 4 cm over its foot, which the reports speak of.
        private static BenchTable TableWithANewThing()
        {
            var lines = new List<string>();
            var truth = new List<TruthLine>();
            string things = string.Join(",", Parts.Select(p => Thing(p.Name, "there", Shift(0))));
            string corners = string.Join(",", Enumerable.Range(0, 8).Select(i => FormattableString.Invariant(
                $"[{0.60 + 0.06 * (i & 1):0.###},{0.10 + 0.04 * (i >> 1 & 1):0.###},{0.08 * (i >> 2):0.###}]")));
            for (int n = 0; n < 90; n++)
            {
                long picture = 100 * Second + n * Second / 10;
                string seen = n < 10 ? "" : $"{{\"new_id\":1,\"points\":[{corners}],\"hull\":{{\"vertices\":[{corners}],\"faces\":[]}},\"built\":null,\"could_be\":[]}}";
                string real = n < 10 ? "" : "{\"name\":\"box-1\",\"centre_m\":[0.634,0.12,0.043],\"size_mm\":[60,40,86]}";
                lines.Add($"{{\"format\":\"teleop-live-scan\",\"version\":1,\"n\":{n},\"person\":false,\"picture_age_ms\":{{\"left\":50,\"right\":null}}," +
                    $"\"report_time\":{picture + Second / 20},\"things\":[{things}],\"new\":[{seen}]}}");
                truth.Add(BenchTable.ReadTruth($"{{\"n\":{n},\"picture_time\":{picture},\"things\":[{things}],\"new\":[{real}]}}", Parts, new HashSet<string>()));
            }

            return new BenchTable { Name = "table-new", Parts = Parts, Lines = lines.ToArray(), Truth = truth.ToArray(), Unmatched = new HashSet<string>(), StillLines = 10 };
        }

        [Fact]
        public void ANewThingIsMeasuredFromMiddleToMiddle()
        {
            TableResult result = SceneBench.Run(TableWithANewThing(), Registries.SceneCorrectors["at-rest"], false);
            ThingResult box = Assert.Single(result.Things, t => t.Truth == "new");
            Assert.Equal("right", box.Outcome);
            Assert.Equal(5.0, box.PositionErrorMm!.Value, 2); // 4 mm along x, 3 mm along up; from foot to foot it would be 4
            Assert.DoesNotContain(result.Things, t => t.Truth == "extra");
        }

        [Fact]
        public void NoneCorrectsNothingAndHasNoMovedThingRight()
        {
            TableResult r = Run("none");
            Assert.Equal(new[] { "old", "old", "there", "right" }, r.Things.Select(t => t.Outcome));
            Assert.Equal(new[] { "moved", "moved", "taken_away", "still" }, r.Things.Select(t => t.Truth));
            Assert.All(r.Things, t => Assert.Equal(0, t.Corrections));
            Assert.StartsWith("two places in a row agreed", r.Things[0].Why);
            Assert.Null(r.Things[0].HeightErrorMm);
            Assert.Equal(0.0, r.AgreementShare);
        }

        [Fact]
        public void SnapIsCountedRightWrongGoneAndUntouched()
        {
            TableResult r = Run("snap");
            Assert.Equal(new[] { "right", "wrong", "gone", "right" }, r.Things.Select(t => t.Outcome));
            Assert.InRange(r.Things[0].PositionErrorMm!.Value, 0.0, 0.01);
            Assert.InRange(r.Things[1].PositionErrorMm!.Value, 49.9, 50.1);
            Assert.InRange(r.Things[0].ChangeNoticeSeconds!.Value, 0.04, 0.08);
            Assert.Null(r.Things[1].ChangeNoticeSeconds);
            Assert.Null(r.Things[2].PositionErrorMm);
            Assert.Equal(0, r.Things.Sum(t => t.FalseCorrections));
            Assert.Contains("50 mm", r.Things[1].Why);
            Assert.InRange(r.Things[0].HeightErrorMm!.Value, -0.01, 0.01);
            Assert.InRange(r.Things[0].TiltErrorDeg!.Value, 0.0, 0.1);
            Assert.Null(r.Things[2].HeightErrorMm);
            Assert.Null(r.Things[3].TiltErrorDeg);
        }

        // A box that looks alike when turned by half: the true one lies turned, the report has it 3 mm off and names both ends.
        [Theory]
        [InlineData(0.103, 0.0)]
        [InlineData(0.1, 0.003)]
        public void WhereTwoPosesLookAlike_TheErrorIsStillAgainstTheTruth(double x, double z)
        {
            var parts = new[] { new LiveScanPart("box", 1, new Vector3(0.3f, 0.2f, 0f)) };
            var unmatched = new HashSet<string>();
            // Half a turn about the box's own middle, moved along by a, in the frame of the table.
            string Turned(double a, double h) => FormattableString.Invariant($"[[-1,0,0,{0.6 + a}],[0,-1,0,0.4],[0,0,1,{h}],[0,0,0,1]]");
            string Moved(double a, double h) => FormattableString.Invariant($"[[1,0,0,{a}],[0,1,0,0],[0,0,1,{h}],[0,0,0,1]]");
            var lines = new List<string>();
            var truth = new List<TruthLine>();
            for (int n = 0; n < 40; n++)
            {
                bool after = n >= 10;
                long picture = 100 * Second + n * Second / 10;
                string seen = after
                    ? Thing("box", "moved", Moved(x, z)).Replace("\"what\"", $"\"other_poses\":[{Turned(x, z)}],\"what\"")
                    : Thing("box", "there", Shift(0));
                lines.Add($"{{\"format\":\"teleop-live-scan\",\"version\":1,\"n\":{n},\"person\":false,\"picture_age_ms\":{{\"left\":50,\"right\":null}}," +
                    $"\"report_time\":{picture + Second / 20},\"things\":[{seen}],\"new\":[]}}");
                string real = Thing("box", after ? "moved" : "there", after ? Turned(0.1, 0) : Shift(0));
                truth.Add(BenchTable.ReadTruth($"{{\"n\":{n},\"picture_time\":{picture},\"things\":[{real}],\"new\":[]}}", parts, unmatched));
            }

            var table = new BenchTable { Name = "table-alike", Parts = parts, Lines = lines.ToArray(), Truth = truth.ToArray(), Unmatched = unmatched, StillLines = 10 };
            ThingResult box = Assert.Single(SceneBench.Run(table, Registries.SceneCorrectors["snap"], still: false).Things);
            Assert.Equal("right", box.Outcome);
            Assert.InRange(box.PositionErrorMm!.Value, 2.99, 3.01);
            Assert.InRange(box.RotationErrorDeg!.Value, 0.0, 0.1);
            Assert.InRange(box.HeightErrorMm!.Value, z * 1000 - 0.01, z * 1000 + 0.01);
            Assert.InRange(box.TiltErrorDeg!.Value, 0.0, 0.1);
        }

        // Four quarter turns look alike. The report fits each apart: the one turned as the truth is 6 mm off, and so is the one the
        // copy takes. Pairs that begin at another listed pose would cancel that and say 0 mm.
        [Fact]
        public void WhereListedPosesAreNotQuiteAlike_OnlyPairsFromTheCopysOwnPoseCount()
        {
            var parts = new[] { new LiveScanPart("box", 1, new Vector3(0.3f, 0.2f, 0f)) };
            var unmatched = new HashSet<string>();
            // The box's middle at (0.4 + off, 0.2), turned by so many quarters.
            string Turned(int quarters, double off)
            {
                int c = new[] { 1, 0, -1, 0 }[quarters], n = new[] { 0, 1, 0, -1 }[quarters];
                return FormattableString.Invariant($"[[{c},{-n},0,{0.4 + off - c * 0.3 + n * 0.2}],[{n},{c},0,{0.2 - n * 0.3 - c * 0.2}],[0,0,1,0],[0,0,0,1]]");
            }

            var lines = new List<string>();
            var truth = new List<TruthLine>();
            for (int n = 0; n < 40; n++)
            {
                bool after = n >= 10;
                long picture = 100 * Second + n * Second / 10;
                string seen = after
                    ? Thing("box", "moved", Turned(0, 0.006)).Replace("\"what\"", $"\"other_poses\":[{Turned(1, 0.003)},{Turned(2, -0.003)},{Turned(3, 0.006)}],\"what\"")
                    : Thing("box", "there", Shift(0));
                lines.Add($"{{\"format\":\"teleop-live-scan\",\"version\":1,\"n\":{n},\"person\":false,\"picture_age_ms\":{{\"left\":50,\"right\":null}}," +
                    $"\"report_time\":{picture + Second / 20},\"things\":[{seen}],\"new\":[]}}");
                string real = Thing("box", after ? "moved" : "there", after ? Turned(3, 0) : Shift(0));
                truth.Add(BenchTable.ReadTruth($"{{\"n\":{n},\"picture_time\":{picture},\"things\":[{real}],\"new\":[]}}", parts, unmatched));
            }

            var table = new BenchTable { Name = "table-quarters", Parts = parts, Lines = lines.ToArray(), Truth = truth.ToArray(), Unmatched = unmatched, StillLines = 10 };
            ThingResult box = Assert.Single(SceneBench.Run(table, Registries.SceneCorrectors["snap"], still: false).Things);
            Assert.Equal("right", box.Outcome);
            Assert.InRange(box.PositionErrorMm!.Value, 5.99, 6.01);
            Assert.InRange(box.RotationErrorDeg!.Value, 0.0, 0.1);
        }

        [Fact]
        public void TheReportsBeforeTheChangeMoveNothing()
        {
            TableResult r = Run("snap", still: true);
            Assert.All(r.Things, t => Assert.Equal(("still", "right", 0), (t.Truth, t.Outcome, t.Corrections)));
            Assert.Equal(1.0, r.AgreementShare);
        }

        [Fact]
        public void TheSameRunTwiceIsTheSame()
        {
            static string Text(TableResult r) => r.AgreementShare + string.Join("|", r.Things.Select(t => $"{t.Outcome} {t.PositionErrorMm} {t.Corrections} {t.Why}"));
            Assert.Equal(Text(Run("snap")), Text(Run("snap")));
        }
    }
}
