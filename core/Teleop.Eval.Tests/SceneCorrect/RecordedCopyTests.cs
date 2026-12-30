using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Numerics;
using Teleop.Eval.SceneCorrect;
using Teleop.RobotHost.Live;
using Xunit;

namespace Teleop.Eval.Tests.SceneCorrect
{
    /// <summary>A made-up session: the simulation set one thing right, refused another and took a third away; a fourth was left alone.</summary>
    public sealed class RecordedCopyTests : IDisposable
    {
        private const long Second = 1_000_000_000;
        private const long Shift = 7000 * Second; // host ticks minus the reports' time

        private static readonly LiveScanPart[] Parts =
        {
            new LiveScanPart("good", 1, new Vector3(0.3f, 0.0f, 0f)),
            new LiveScanPart("refused", 2, new Vector3(0.3f, 0.2f, 0f)),
            new LiveScanPart("taken", 3, new Vector3(0.3f, -0.2f, 0f)),
            new LiveScanPart("left", 4, new Vector3(0.5f, 0.0f, 0f)),
        };

        private readonly string _folder = Directory.CreateDirectory(Path.Combine(Path.GetTempPath(), "recorded-copy-" + Guid.NewGuid().ToString("N"))).FullName;

        public void Dispose() => Directory.Delete(_folder, true);

        private static string At(double x) => FormattableString.Invariant($"[[1,0,0,{x}],[0,1,0,0],[0,0,1,0],[0,0,0,1]]");

        private (double X, double Y, double Z)? _newAt; // where the simulation has a new thing's body, for the test that has one

        private BenchTable Table()
        {
            var lines = new List<string>();
            var truth = new List<TruthLine>();
            string corners = string.Join(",", Enumerable.Range(0, 8).Select(i => FormattableString.Invariant(
                $"[{0.60 + 0.06 * (i & 1):0.###},{0.10 + 0.04 * (i >> 1 & 1):0.###},{0.08 * (i >> 2):0.###}]")));
            string seen = $"{{\"new_id\":1,\"points\":[{corners}],\"hull\":{{\"vertices\":[{corners}],\"faces\":[]}},\"built\":null,\"could_be\":[]}}";
            for (int n = 0; n < 50; n++)
            {
                bool after = n >= 10;
                long picture = 100 * Second + n * Second / 10;
                string Thing(string name, bool moves, bool goes) => $"{{\"part\":\"{name}\",\"state\":\"{(!after || !(moves || goes) ? "there" : goes ? "gone" : "moved")}\"," +
                    $"\"pose\":{(after && goes ? "null" : At(after && moves ? 0.1 : 0))},\"error_mm\":2,\"error_deg\":1,\"seen\":1,\"moving\":false,\"what\":\"\"}}";
                string things = string.Join(",", Thing("good", true, false), Thing("refused", true, false), Thing("taken", false, true), Thing("left", false, false));
                lines.Add($"{{\"format\":\"teleop-live-scan\",\"version\":1,\"n\":{n},\"person\":false,\"picture_age_ms\":{{\"left\":50,\"right\":null}}," +
                    $"\"report_time\":{picture + Second / 20},\"things\":[{things}],\"new\":[{(after && _newAt != null ? seen : "")}]}}");
                truth.Add(BenchTable.ReadTruth($"{{\"n\":{n},\"picture_time\":{picture},\"things\":[{things}],\"new\":[{(after && _newAt != null ? "{\"name\":\"box-1\",\"centre_m\":[0.63,0.12,0.04],\"size_mm\":[60,40,80]}" : "")}]}}", Parts, new HashSet<string>()));
            }

            return new BenchTable { Name = "table-made-up", Parts = Parts, Lines = lines.ToArray(), Truth = truth.ToArray(), Unmatched = new HashSet<string>(), StillLines = 10 };
        }

        // The hand moves at 101 s; the simulation answers at 102 s. left: how far the untouched thing slides then. contact: the arm at "good".
        private TableResult Play(out RecordedCopy recorded, double left = 0, bool contact = false, int reports = 50)
        {
            File.WriteAllLines(Path.Combine(_folder, "live.jsonl"), Enumerable.Range(0, reports).Select(n => $"{{\"arrived_ticks\":1,\"shift_ticks\":{Shift},\"report\":{n}}}"));
            var log = new List<string> { "# made up" };
            if (contact) log.Add($"WC|{101 * Second + Shift}|{101 * Second + Shift}|0:5:1:0.4");
            for (int t = 95; t < 115; t++)
            {
                string P(int id, double x, double y) => FormattableString.Invariant($"{id}:{x}:{y}:0:1:0:0:0");
                log.Add($"WO|{t * Second + Shift + 5}|{t * Second + Shift}|0|{P(1, t >= 102 ? 0.4 : 0.3, 0)};{P(2, 0.3, 0.2)};{P(3, 0.3, -0.2)};{P(4, t >= 105 ? 0.5 + left : 0.5, 0)}" +
                    (_newAt is { } at && t >= 103 ? FormattableString.Invariant($";200:{at.X}:{at.Y}:{at.Z}:1:0:0:0") : ""));
            }

            File.WriteAllLines(Path.Combine(_folder, "robothost.jlog"), log);
            string C(int id, string part, string kind, string outcome, string why, string got) =>
                $"{{\"ticks\":{102 * Second - 30_000_000 + Shift},\"answered_ticks\":{102 * Second + Shift},\"corrector\":\"at-rest\",\"report\":14,\"id\":{id},\"part\":\"{part}\",\"kind\":\"{kind}\"," +
                $"\"reason\":\"SeenElsewhere\",\"batch\":{id},\"asked\":[0.4,0,0,1,0,0,0],\"outcome\":\"{outcome}\",\"why\":\"{why}\",\"got\":{got},\"stopped_by\":null}}";
            string[] refused = _newAt == null ? Array.Empty<string>() : new[] { C(200, "new thing 200", "Add", "WouldFall", "WouldFall", "null") };
            File.WriteAllLines(Path.Combine(_folder, "corrections.jsonl"), refused.Concat(new[]
            {
                C(1, "good", "Place", "Applied", "Applied", "[0.4,0,0,1,0,0,0]"), C(2, "refused", "Place", "WouldFall", "WouldFall", "[0.3,0.2,0,1,0,0,0]"),
                C(3, "taken", "TakeAway", "Applied", "Applied", "null"),
            }));
            BenchTable table = Table();
            RecordedCopy copy = recorded = RecordedCopy.Load(_folder, table);
            return SceneBench.Run(table, _ => copy, false, copy);
        }

        [Fact]
        public void Things_AreJudgedWhereTheSimulationHadThem()
        {
            TableResult result = Play(out RecordedCopy recorded);
            Assert.Equal(new[] { "right", "old", "gone", "right" }, result.Things.Select(t => t.Outcome));
            Assert.Equal(1.0, result.Things[0].ChangeNoticeSeconds!.Value, 1);
            Assert.Contains("refused: 1x Place WouldFall", result.Things[1].Why);
            Assert.Empty(recorded.Faults);
            Assert.Equal(new[] { "good Place Applied", "refused Place WouldFall", "taken TakeAway Applied" }, recorded.Order);
        }

        [Theory]
        [InlineData(0.0, "right", "new")] // the simulation gives the middle of the body
        [InlineData(-0.04, "missing", "extra")] // the middle where the true foot is: 40 mm too low
        public void ANewThing_IsJudgedByTheMiddleOfItsBody(double low, string outcome, string truth)
        {
            _newAt = (0.63, 0.12, 0.04 + low);
            TableResult result = Play(out _);
            Assert.Equal(outcome, Assert.Single(result.Things, t => t.Thing == "box-1").Outcome);
            Assert.Equal(truth, result.Things[^1].Truth);
            if (outcome == "missing") Assert.Contains("new-200 refused: 1x Add WouldFall", result.Things[^2].Why);
        }

        [Fact]
        public void AnUntouchedThingThatMoves_IsAFault()
        {
            Play(out RecordedCopy recorded, left: 0.002);
            Assert.StartsWith("left moved by 2.0 mm", Assert.Single(recorded.Faults));
        }

        [Fact]
        public void AThingSetWhileTheArmTouchesIt_IsAFault()
        {
            Play(out RecordedCopy recorded, contact: true);
            Assert.StartsWith("good was set while it was touched", Assert.Single(recorded.Faults));
        }

        [Fact]
        public void MissingReports_AreAFault()
        {
            Play(out RecordedCopy recorded, reports: 40);
            Assert.StartsWith("only 40 of 50 reports", Assert.Single(recorded.Faults));
        }
    }
}
