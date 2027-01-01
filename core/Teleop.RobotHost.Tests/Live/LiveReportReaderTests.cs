using System;
using System.Numerics;
using Teleop.Core.Types;
using Teleop.RobotArm.Wire;
using Teleop.RobotHost.Live;
using Xunit;

namespace Teleop.RobotHost.Tests.Live
{
    public class LiveReportReaderTests
    {
        private const string Identity = "[[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]]";

        // A quarter turn about z, then 0.5 m along x.
        private const string Turned = "[[0,-1,0,0.5],[1,0,0,0],[0,0,1,0],[0,0,0,1]]";

        private static LiveReportReader Reader(long offset = 0) => new LiveReportReader(
            new[] { new LiveScanPart("box", 1, new Vector3(0.2f, 0.1f, 0.05f)), new LiveScanPart("cup", 3, new Vector3(0.3f, -0.1f, 0.04f)) },
            offsetTicks: offset);

        private static string Thing(string name, string state, string pose = "null", string extra = "") =>
            $"{{\"part\":\"{name}\",\"state\":\"{state}\",\"pose\":{pose},\"error_mm\":{(pose == "null" ? "null" : "2.0")}," +
            $"\"error_deg\":{(pose == "null" ? "null" : "1.0")},\"seen\":0.5,\"moving\":false{extra}}}";

        private static string Line(string things, string news = "", int n = 4, string ages = "{\"left\":90.0,\"right\":40.0}") =>
            "{\"format\":\"teleop-live-scan\",\"version\":1,\"scan_sha256\":\"ab\",\"n\":" + n + ",\"person\":false,\"picture_age_ms\":" + ages +
            ",\"report_time\":1000000000,\"things\":[" + things + "],\"new\":[" + news + "]}";

        private static LiveReport Read(LiveReportReader reader, string line)
        {
            Assert.True(reader.TryRead(line, out LiveReport? report, out string? error), error);
            return report!;
        }

        private static void Close(Vector3 expected, Vector3 actual) => Assert.True((expected - actual).Length() < 1e-5f, $"{actual} is not {expected}");

        [Fact]
        public void TimesAreTheOlderPictureAndTheReportPlusTheOffset()
        {
            SceneReport r = Read(Reader(offset: 7), Line(Thing("box", "hidden"))).Report;
            Assert.Equal(4, r.Number);
            Assert.Equal(910_000_007, r.PictureTicks);
            Assert.Equal(1_000_000_007, r.ArrivedTicks);
        }

        [Theory]
        [InlineData("gone", ReportedThingState.Gone)]
        [InlineData("hidden", ReportedThingState.Hidden)]
        [InlineData("unsure", ReportedThingState.Unsure)]
        public void AThingWithoutAPlace(string word, ReportedThingState state)
        {
            ReportedThing t = Read(Reader(), Line(Thing("cup", word))).Things[0];
            Assert.Equal((byte)3, t.Id);
            Assert.Equal(state, t.State);
            Assert.Equal(0f, t.ErrorMetres);
        }

        [Fact]
        public void ThereIsTheHomePose()
        {
            ReportedThing t = Read(Reader(), Line(Thing("box", "there", Identity))).Things[0];
            Assert.Equal(ReportedThingState.There, t.State);
            Close(new Vector3(0.2f, 0.1f, 0.05f), t.Pose.Position);
            Assert.Equal(0.002f, t.ErrorMetres, 6);
        }

        [Fact]
        public void MovedTurnsTheHomePlaceAndGivesTheOtherPosesAndTheFreeAxisInTheThingsFrame()
        {
            string extra = ",\"other_poses\":[" + Identity + "],\"free_axis\":{\"point\":[0,0,0],\"direction\":[0,1,0]}";
            LiveReport r = Read(Reader(), Line(Thing("box", "moved", Turned, extra)));
            ReportedThing t = r.Things[0];
            Assert.Equal(ReportedThingState.Moved, t.State);
            Close(new Vector3(0.4f, 0.2f, 0.05f), t.Pose.Position);
            Close(Vector3.UnitY, Vector3.Transform(Vector3.UnitX, t.Pose.Rotation));
            Close(Vector3.UnitX, t.FreeAxis);
            Assert.Equal((0, 1), (t.OtherStart, t.OtherCount));
            Close(new Vector3(0.2f, 0.1f, 0.05f), r.OtherPoses[0].Position);
        }

        [Fact]
        public void NewThingsGetNumbersFrom200AndAFinishedOneKeepsIts()
        {
            LiveReportReader reader = Reader();
            string hull = "\"hull\":{\"vertices\":[[0.6,0.2,0.0],[0.7,0.3,0.1]],\"faces\":[]}";
            string first = "{\"new_id\":2,\"points\":[[0.6,0.2,0.03],[0.7,0.3,0.1]]," + hull + ",\"could_be\":[\"cup\"]}";
            LiveReport r = Read(reader, Line(Thing("cup", "gone"), first));
            ReportedThing t = r.Things[0];
            Assert.Equal((byte)200, t.Id);
            Assert.Equal(ReportedThingState.New, t.State);
            Close(new Vector3(0.65f, 0.25f, 0.0f), t.Pose.Position);
            Assert.Equal((byte)3, r.CouldBe[t.CouldBeStart]);
            Assert.Equal(1, t.CouldBeCount);

            string second = "{\"new_id\":1,\"points\":[[0,0,0]],\"hull\":{\"vertices\":[[0,0,0]],\"faces\":[]}}";
            string finished = Thing("new2_object_1", "there", Identity, ",\"new_id\":2,\"built\":{\"file\":\"new2.tscan\",\"sha256\":\"00\"}");
            r = Read(reader, Line(finished, second, n: 5));
            Assert.Equal((byte)201, r.Things[0].Id);
            Assert.Equal((byte)200, r.Things[1].Id);
            Assert.Equal(ReportedThingState.New, r.Things[1].State);
            Close(new Vector3(0.65f, 0.25f, 0.0f), r.Things[1].Pose.Position);
        }

        // A new thing of 10 x 4 x 10 cm whose middle is at (0.65, 0.22), and the same after Turned: at (0.28, 0.65), a quarter turn on.
        private const string Stood = "{\"new_id\":2,\"points\":[[0.6,0.2,0.03],[0.7,0.24,0.1]],\"hull\":{\"vertices\":[[0.6,0.2,0.0],[0.7,0.24,0.1]],\"faces\":[]},\"could_be\":[]";
        private const string Stands = "{\"new_id\":2,\"points\":[[0.3,0.6,0.03],[0.26,0.7,0.1]],\"hull\":{\"vertices\":[[0.3,0.6,0.0],[0.26,0.7,0.1]],\"faces\":[]},\"could_be\":[]";
        private const string Went = ",\"pose\":" + Turned + ",\"other_poses\":[" + Identity + "],\"error_mm\":2.0,\"error_deg\":1.0,\"free_axis\":{\"point\":[0,0,0],\"direction\":[0,1,0]}}";

        [Fact]
        public void ANewThingThatIsLookedFor_IsUnsureUnderItsNumber_AndIsNoNewShape()
        {
            LiveReportReader reader = Reader();
            Assert.Equal(ReportedThingState.New, Read(reader, Line("", Stood + "}")).Things[0].State);
            LiveReport r = Read(reader, Line("", Stood + ",\"state\":\"unsure\"}", n: 5));
            Assert.Equal(((byte)200, ReportedThingState.Unsure), (r.Things[0].Id, r.Things[0].State));
            Assert.Empty(r.New);
            Assert.False(reader.TryRead(Line("", Stood + ",\"state\":\"there\"}", n: 6), out _, out string? error));
            Assert.Contains("new thing 2", error);
        }

        [Fact]
        public void AMovedNewThing_KeepsItsNumber_AndItsPoseIsTheMoveOfWhereItStood()
        {
            LiveReportReader reader = Reader();
            Read(reader, Line("", Stood + "}"));
            Read(reader, Line("", Stood + ",\"state\":\"unsure\"}", n: 5));
            foreach (LiveReportReader any in new[] { reader, Reader() }) // one that starts only now reads the same
            {
                LiveReport r = Read(any, Line("", Stands + Went, n: 6));
                ReportedThing t = r.Things[0];
                Assert.Equal(((byte)200, ReportedThingState.New), (t.Id, t.State));
                Close(new Vector3(0.28f, 0.65f, 0f), t.Pose.Position);
                Close(Vector3.UnitY, Vector3.Transform(Vector3.UnitX, t.Pose.Rotation));
                Assert.Equal((0.002f, 1), (t.ErrorMetres, t.OtherCount));
                Close(new Vector3(0.65f, 0.22f, 0f), r.OtherPoses[t.OtherStart].Position);
                Close(Vector3.UnitX, t.FreeAxis);
                LiveNewThing n = Assert.Single(r.New);
                Close(new Vector3(0.3f, 0.6f, 0f), n.Hull[0]);
                Close(new Vector3(0.23f, 0.63f, 0f), n.TurnedBack(n.Hull)[0]); // the first shape, only moved
            }

            // Its finished file has it as it stands now.
            string finished = Thing("new2_object_1", "there", Identity, ",\"new_id\":2,\"built\":{\"file\":\"new2.tscan\",\"sha256\":\"00\"}");
            LiveReport last = Read(reader, Line(finished, n: 7));
            Close(new Vector3(0.28f, 0.65f, 0f), last.Things[0].Pose.Position);
            Assert.Equal(Quaternion.Identity, last.Things[0].Pose.Rotation);
            Close(Vector3.UnitY, Vector3.Transform(Vector3.UnitX, Assert.Single(last.Finished).Turn));
        }

        [Theory]
        [InlineData("{\"format\":\"teleop-live-scan\",\"vers")]
        [InlineData("{\"format\":\"other\",\"version\":1}")]
        [InlineData("{\"format\":\"teleop-live-scan\",\"version\":2}")]
        public void ABrokenOrForeignLineIsAnError(string line)
        {
            Assert.False(Reader().TryRead(line, out LiveReport? report, out string? error));
            Assert.Null(report);
            Assert.False(string.IsNullOrEmpty(error));
        }

        [Fact]
        public void AFinishedThingNamesItsFile_AndOneThatWasNeverNewIsLeftOutAlone()
        {
            LiveReportReader reader = Reader();
            Read(reader, Line("", "{\"new_id\":1,\"points\":[[0.6,0.2,0.03]],\"hull\":{\"vertices\":[[0.6,0.2,0.03]],\"faces\":[]}}"));
            string File(int id) => $",\"new_id\":{id},\"built\":{{\"file\":\"new{id}.tscan\",\"sha256\":\"00\"}}";
            LiveReport report = Read(reader, Line(Thing("new1_p0", "there", Identity, File(1)) + "," + Thing("new1_p1", "there", Identity, File(2)), n: 5));
            LiveNewThing finished = Assert.Single(report.Finished);
            Assert.Equal(((byte)200, "new1.tscan", "00"), (finished.Id, finished.BuiltFile, finished.BuiltSha256));
            Close(new Vector3(0.6f, 0.2f, 0.03f), finished.Home);
            Assert.Single(report.Things);
            Assert.Equal(1, reader.Unlisted);
        }

        [Fact]
        public void APartTheScanLacksIsAnErrorAndSoAreOtherFaults()
        {
            foreach (string things in new[]
            {
                Thing("mug", "there", Identity), Thing("box", "lost"), Thing("box", "moved"),
                Thing("box", "moved", "[[2,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]]"),
            })
            {
                Assert.False(Reader().TryRead(Line(things), out _, out string? error), things);
                Assert.NotNull(error);
            }

            Assert.False(Reader().TryRead(Line(Thing("box", "hidden"), ages: "{\"left\":null,\"right\":null}"), out _, out _));
        }

        [Fact]
        public void TheRobotsJointsAreRead_AndAReportWithoutThemHasNone()
        {
            string line = Line(Thing("box", "hidden"));
            Assert.Empty(Read(Reader(), line).Joints);
            Assert.Empty(Read(Reader(), line[..^1] + ",\"joints\":null}").Joints);
            JointSample[] joints = Read(Reader(), line[..^1] + ",\"joints\":[[1,0.5],[2,null],[10,0.25]]}").Joints;
            Assert.Equal(new (byte, float)[] { (1, 0.5f), (10, 0.25f) }, Array.ConvertAll(joints, j => (j.MotorId, j.Value)));
            Assert.False(Reader().TryRead(line[..^1] + ",\"joints\":[[1]]}", out _, out _));
        }
    }
}
