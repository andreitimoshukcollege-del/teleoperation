using System.Diagnostics;
using System.Globalization;
using System.Numerics;
using System.Text.Json;
using Teleop.Core.Reconstruction;
using Teleop.RobotArm.Collision;
using Teleop.RobotArm.Types;
using Teleop.RobotArm.World;
using Xunit.Abstractions;

namespace Teleop.RobotArm.Tests.World
{
    /// <summary>Which things of a scan the arm can push at all (docs/adr/0041).</summary>
    public class ScanReachTests
    {
        private static readonly RobotArmProfile Arm = RobotArmProfile.JetRoverMeasuredDefault;
        private const float TableTop = -0.16f;
        private readonly ITestOutputHelper _out;

        public ScanReachTests(ITestOutputHelper output) => _out = output;

        /// <summary>A made-up table with upright boxes on it: x, y, and the full sizes.</summary>
        private static ReachOfThing[] Judge(params (string Name, bool Movable, float X, float Y, float Lx, float Ly, float Lz)[] boxes)
        {
            static string N(double v) => v.ToString("0.#####", CultureInfo.InvariantCulture);
            static string Box(double lx, double ly, double lz) =>
                $"[{{\"box\":{{\"center\":[0,0,0],\"axes\":[[1,0,0],[0,1,0],[0,0,1]],\"half\":[{N(lx / 2)},{N(ly / 2)},{N(lz / 2)}]}}}}]";
            var parts = new List<ReconScanPart>();
            var metas = new List<string>();
            foreach (var b in boxes)
            {
                var middle = new Vector3(b.X, b.Y, TableTop + b.Lz / 2);
                var half = new Vector3(b.Lx, b.Ly, b.Lz) / 2;
                parts.Add(new ReconScanPart(b.Name, b.Name, ReconScanTag.Measured, false, false, 0, middle - half, middle + half, 0f, new float[0], new float[0], new float[0], null, new int[0], null, null));
                metas.Add($"\"{b.Name}\":{{\"physics\":{{\"movable\":{(b.Movable ? "true" : "false")},\"com\":[0,0,0],\"pieces\":{Box(b.Lx, b.Ly, b.Lz)}}}}}");
            }

            string slab = $"[{{\"box\":{{\"center\":[0.7,0,{N(TableTop - 0.01)}],\"axes\":[[1,0,0],[0,1,0],[0,0,1]],\"half\":[0.55,0.6,0.01]}}}}]";
            string manifest = $"{{\"physics\":{{\"table\":{{\"normal\":[0,0,1],\"d\":{N(-TableTop)},\"pieces\":{slab}}}}},\"part_meta\":{{{string.Join(",", metas)}}}}}";
            return ScanReach.Of(manifest, parts, Arm, JetRoverCollisionModel.Instance.Home);
        }

        [Fact]
        public void OnlyWhatTheFingersGetBeside_CanBeReached()
        {
            ReachOfThing[] all = Judge(("near", true, 0.27f, 0.05f, 0.05f, 0.05f, 0.08f), ("far", true, 0.8f, 0f, 0.05f, 0.05f, 0.08f), ("shelf", false, 0.9f, 0.4f, 0.1f, 0.1f, 0.2f));
            Assert.Equal(new[] { 0, 1 }, all.Select(t => t.Index)); // the shelf is no thing
            Assert.Equal(ReachAnswer.Reachable, all[0].Answer);
            Assert.Equal(ReachAnswer.OutOfReach, all[1].Answer);
        }

        [Fact]
        public void AThingWalledInByOthers_HasANeighbourInTheWay()
        {
            ReachOfThing[] all = Judge(("thing", true, 0.27f, 0.05f, 0.05f, 0.05f, 0.05f),
                ("left", false, 0.27f, 0.11f, 0.17f, 0.05f, 0.3f), ("right", false, 0.27f, -0.01f, 0.17f, 0.05f, 0.3f),
                ("front", false, 0.215f, 0.05f, 0.04f, 0.05f, 0.3f), ("behind", false, 0.33f, 0.05f, 0.05f, 0.05f, 0.3f));
            Assert.Equal(ReachAnswer.Neighbour, Assert.Single(all).Answer);
        }

        [Fact]
        public void AThingAgainstTheRobot_HasTheChassisInTheWay()
        {
            ReachAnswer answer = Assert.Single(Judge(("thing", true, 0.0f, 0.16f, 0.03f, 0.03f, 0.03f))).Answer;
            Assert.True(answer is ReachAnswer.OwnChassis or ReachAnswer.Floor, answer.ToString());
        }

        [Fact]
        public void AScanWithoutPhysics_OrAnArmWithoutAModel_HasNoAnswer_AndABrokenManifestSaysSo()
        {
            Assert.Empty(ScanReach.Of("{\"part_meta\":{}}", Array.Empty<ReconScanPart>(), Arm, default));
            Assert.Empty(ScanReach.Of("{\"physics\":{}}", Array.Empty<ReconScanPart>(), Arm.WithCollision(null), default));
            Assert.Throws<FormatException>(() => ScanReach.Of("{\"physics\":{}}", Array.Empty<ReconScanPart>(), Arm, default));
            foreach (string wrong in new[] { "", "{", "{\"a\":}", "[1,]", "{\"a\":1}x", "\"\\u12", "[1 2]", "{\"a\" 1}" })
            {
                Assert.Throws<FormatException>(() => ScanReach.Of(wrong, Array.Empty<ReconScanPart>(), Arm, default));
            }
        }

        [Fact]
        public void TwoConvexPieces_AreAsFarApartAsTheyAre()
        {
            var random = new Random(7);
            Vector3 Any(float size) => new Vector3((float)random.NextDouble() - 0.5f, (float)random.NextDouble() - 0.5f, (float)random.NextDouble() - 0.5f) * size;
            for (int i = 0; i < 3000; i++)
            {
                Vector3 ha = Any(0.1f) + new Vector3(0.06f), hb = Any(0.1f) + new Vector3(0.06f), at = Any(0.6f);
                ConvexPiece a = ConvexPiece.Box(Vector3.Zero, Vector3.UnitX, Vector3.UnitY, Vector3.UnitZ, ha);
                ConvexPiece b = ConvexPiece.Box(at, Vector3.UnitX, Vector3.UnitY, Vector3.UnitZ, hb);
                float apart = Vector3.Max(Vector3.Abs(at) - ha - hb, Vector3.Zero).Length();
                foreach (float margin in new[] { 0f, 0.006f, 0.05f })
                {
                    if (Math.Abs(apart - margin) < 5e-5f && !(margin == 0 && apart == 0)) continue;
                    Assert.Equal(apart < margin || apart == 0, ConvexPiece.Nearer(a, b, margin));
                    // The same boxes turned together, one of them as a hull of points.
                    Quaternion q = Quaternion.Normalize(new Quaternion(Any(2), 1));
                    ConvexPiece Turned(ConvexPiece p) => new ConvexPiece(p.Points.Select(v => Vector3.Transform(v, q)).ToArray());
                    Assert.Equal(apart < margin || apart == 0, ConvexPiece.Nearer(Turned(a), Turned(b), margin));
                }

                if (i < 50) Assert.Equal(6, new ConvexPiece(a.Points.ToArray()).FaceNormals().Count);
            }
        }

        private sealed class ReachPlansFact : FactAttribute
        {
            public ReachPlansFact()
            {
                if (Environment.GetEnvironmentVariable("TELEOP_REACH_PLANS") is not { Length: > 0 }) Skip = "set TELEOP_REACH_PLANS";
            }
        }

        /// <summary>
        /// Against the plans of robot/isaac/scan_chain_plan.py (not in the repo: the lab's tables): TELEOP_REACH_PLANS names a text file, on
        /// each line a .tscan, a tab and its plan. Prints every thing the two differ on.
        /// </summary>
        [ReachPlansFact]
        public void ItAgreesWithThePlan_ThingByThing()
        {
            var words = new Dictionary<string, ReachAnswer>
            {
                ["out of reach"] = ReachAnswer.OutOfReach, ["own chassis in the way"] = ReachAnswer.OwnChassis, ["too near the floor"] = ReachAnswer.Floor,
                ["neighbour in the way"] = ReachAnswer.Neighbour,
            };
            int things = 0, same = 0, sameReason = 0, pushable = 0;
            foreach (string line in File.ReadAllLines(Environment.GetEnvironmentVariable("TELEOP_REACH_PLANS")!))
            {
                string[] files = line.Split('\t');
                ReconScan scan = ReconScanDecoder.Decode(File.ReadAllBytes(files[0]));
                using JsonDocument plan = JsonDocument.Parse(File.ReadAllText(files[1]));
                var clock = Stopwatch.StartNew();
                ReachOfThing[] mine = ScanReach.Of(scan, Arm);
                double seconds = clock.Elapsed.TotalSeconds;
                Assert.Equal(plan.RootElement.GetProperty("things").EnumerateArray().Select(t => t.GetProperty("id").GetInt32() - 1).OrderBy(i => i), mine.Select(t => t.Index));
                int here = 0;
                string differ = "";
                foreach (ReachOfThing thing in mine)
                {
                    ReachAnswer its = plan.RootElement.GetProperty("reasons").TryGetProperty((thing.Index + 1).ToString(CultureInfo.InvariantCulture), out JsonElement why) ? words[why.GetString()!] : ReachAnswer.Reachable;
                    things++;
                    if (its == ReachAnswer.Reachable) pushable++;
                    if (its == thing.Answer) sameReason++;
                    if ((its == ReachAnswer.Reachable) == (thing.Answer == ReachAnswer.Reachable)) (same, here) = (same + 1, here + 1);
                    if (its != thing.Answer) differ += $"; {scan.Parts[thing.Index].Name}: plan {its}, here {thing.Answer}";
                }

                _out.WriteLine($"{Path.GetFileNameWithoutExtension(files[1])}: {here} of {mine.Length} the same, {seconds:0.0} s{differ}");
            }

            _out.WriteLine($"all: {same} of {things} the same yes or no, {sameReason} with the same reason; the plan pushes {pushable}");
            Assert.True(same >= 0.9 * things, $"{same} of {things}");
        }
    }
}
