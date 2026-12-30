using System.Buffers.Binary;
using System.IO.Compression;
using System.Numerics;
using Teleop.Core.Contracts;
using Teleop.Core.Correction;
using Teleop.Core.Reconstruction;
using Teleop.Core.Registry;
using Teleop.Core.Types;
using Teleop.RobotArm.Wire;
using Teleop.RobotArm.World;
using Teleop.RobotHost.Live;
using Teleop.RobotHost.World;
using Xunit;

namespace Teleop.RobotHost.Tests.Live
{
    /// <summary>New things: their colours, and the outline of one that may be a known thing that is missing (docs/adr/0041 section 11).</summary>
    public sealed partial class LiveSceneHostTests
    {
        private const byte NewId = 200;
        private const string MayBeTheCrate = ",\"could_be\":[\"crate\"]";
        private static readonly string Gone = Thing("crate", "gone", null);

        // --- colours

        private static (byte R, byte G, byte B) Texel(byte[] png, float u, float v)
        {
            int at = 8, width = 0, height = 0;
            byte[] rows = Array.Empty<byte>();
            while (at < png.Length)
            {
                int length = BinaryPrimitives.ReadInt32BigEndian(png.AsSpan(at));
                string name = System.Text.Encoding.ASCII.GetString(png, at + 4, 4);
                if (name == "IHDR")
                {
                    width = BinaryPrimitives.ReadInt32BigEndian(png.AsSpan(at + 8));
                    height = BinaryPrimitives.ReadInt32BigEndian(png.AsSpan(at + 12));
                    Assert.Equal((8, 2), (png[at + 16], png[at + 17]));
                }
                else if (name == "IDAT")
                {
                    using var z = new ZLibStream(new MemoryStream(png, at + 8, length), CompressionMode.Decompress);
                    using var all = new MemoryStream();
                    z.CopyTo(all);
                    rows = all.ToArray();
                }

                at += 12 + length;
            }

            Assert.Equal(height * (3 * width + 1), rows.Length);
            int x = Math.Clamp((int)(u * width), 0, width - 1), y = Math.Clamp((int)((1 - v) * height), 0, height - 1); // v = 0 is the bottom row
            int p = y * (3 * width + 1) + 1 + 3 * x;
            return (rows[p], rows[p + 1], rows[p + 2]);
        }

        [Fact]
        public void AHullFromRedPointsAtOneEndAndBlueOnesAtTheOther_IsSolid_AndHasThoseColoursThere()
        {
            Vector3[] corners = Enumerable.Range(0, 8).Select(i => new Vector3(0.3f + 0.2f * (i & 1), 0.05f * (i >> 1 & 1), 0.04f * (i >> 2))).ToArray();
            var points = new List<Vector3>();
            var colours = new List<byte>();
            for (int i = 0; i <= 20; i++)
            {
                for (int j = 0; j < 8; j++)
                {
                    points.Add(corners[j] with { X = 0.3f + 0.01f * i });
                    colours.AddRange(i <= 10 ? new byte[] { 220, 20, 10 } : new byte[] { 10, 20, 220 });
                }
            }

            ReconScanPart part = Assert.Single(ReconScanDecoder.Decode(NewThingFile.Rough("bar", corners, 1, points, colours.ToArray()).Bytes).Parts);
            Assert.Equal((ReconScanTag.Measured, 0f, false), (part.Tag, part.TexelCompletedShare, part.Unlit)); // drawn solid, and lit as the scan's parts are
            Assert.Equal(12, part.IndexCount / 3);
            for (int t = 0; t < part.IndexCount; t += 3)
            {
                // Points all over each triangle: the colour there is the one of that end.
                foreach ((float a, float b) in new[] { (0.98f, 0.01f), (0.01f, 0.98f), (0.01f, 0.01f), (0.33f, 0.33f), (0.6f, 0.2f), (0.2f, 0.6f) })
                {
                    float[] w = { a, b, 1 - a - b };
                    float x = 0, u = 0, v = 0;
                    for (int k = 0; k < 3; k++)
                    {
                        int i = part.Indices[t + k];
                        x += w[k] * part.Positions[3 * i];
                        u += w[k] * part.Uvs[2 * i];
                        v += w[k] * part.Uvs[2 * i + 1];
                    }

                    if (Math.Abs(x - 0.405f) < 0.015f) continue; // where the two meet
                    Assert.Equal(x < 0.405f ? ((byte)220, (byte)20, (byte)10) : ((byte)10, (byte)20, (byte)220), Texel(part.TexturePng!, u, v));
                }
            }
        }

        [Fact]
        public void AHullWithoutColours_IsSolidInOneColourThatIsNotGrey_AndAnOutlineIsAllAssumed()
        {
            Vector3[] corners = Enumerable.Range(0, 8).Select(i => new Vector3(0.05f * (i & 1), 0.05f * (i >> 1 & 1), 0.05f * (i >> 2))).ToArray();
            ReconScanPart part = Assert.Single(ReconScanDecoder.Decode(NewThingFile.Rough("box", corners, 1).Bytes).Parts);
            Assert.Equal((ReconScanTag.Measured, 0f), (part.Tag, part.TexelCompletedShare));
            Assert.Equal(NewThingFile.NoColour, Texel(part.TexturePng!, part.Uvs[0], part.Uvs[1]));
            Assert.Equal(ReconScanTag.Completed, Assert.Single(ReconScanDecoder.Decode(NewThingFile.Outline("box", corners, 1).Bytes).Parts).Tag);
        }

        [Fact]
        public void TheColoursOfAReport_ReachTheSimulationsFile_AndALineWithTooFewIsRefused()
        {
            string there = Thing("crate", "there", Shift(0)), green = string.Join(",", Enumerable.Repeat("[1,200,3]", 8));
            Rig rig = FromFile(Enumerable.Range(0, 5).Select(i => Report(i, 200 * i, there, news: New(1, $",\"colours\":[{green}]"))).ToArray());
            rig.Run(1800);
            Assert.True(rig.Live.BadLines == 0, string.Join("\n", rig.Log));
            ReconScanPart part = Assert.Single(ReconScanDecoder.Decode(File.ReadAllBytes(Assert.Single(rig.Sim.Added).Path)).Parts);
            Assert.Equal(((byte)1, (byte)200, (byte)3), Texel(part.TexturePng!, part.Uvs[0], part.Uvs[1]));

            foreach (string wrong in new[] { "[[1,2,3]]", $"[{green.Replace("200", "256")}]", $"[{green.Replace("[1,200,3]", "[1,2]")}]" })
            {
                rig = FromFile(Report(0, 0, there, news: New(1, $",\"colours\":{wrong}")));
                rig.Run(900);
                Assert.Equal(1, rig.Live.BadLines);
            }
        }

        // --- outlines

        /// <summary>The app's fetching and its picture: the file of each listed part that is there or outlined, a while after it was named.</summary>
        private sealed class App
        {
            private const int FetchRuns = 5; // 150 ms
            private readonly Rig _rig;
            private readonly Dictionary<byte, (ulong Key, int Runs)> _fetch = new();
            private readonly Dictionary<byte, ulong> _has = new();
            public readonly Headset Headset;

            public App(Rig rig)
            {
                _rig = rig;
                Headset = new Headset(rig);
            }

            public ScanWorldPoses Table => Headset.Table;
            public bool Outlined => Table.MaybeNew(NewId);
            public bool Solid => !Table.MaybeNew(NewId) && !Table.ExtraPlace(NewId).Hidden;

            /// <summary>What each picture shows of the thing: '.' nothing, 'o' its outline, 'S' the thing.</summary>
            public string Film { get; private set; } = "";

            public void Run(double ms)
            {
                for (double t = 0; t < ms; t += 30)
                {
                    Headset.Run(30);
                    for (byte id = NewId; id < NewId + 12; id++)
                    {
                        if (!Headset.World.TryGetExtra(id, out ExtraPart part) || !(part.Present || part.Maybe) || (_has.TryGetValue(id, out ulong key) && key == part.Key)) continue;
                        int runs = _fetch.TryGetValue(id, out (ulong Key, int Runs) f) && f.Key == part.Key ? f.Runs + 1 : 0;
                        _fetch[id] = (part.Key, runs);
                        if (runs < FetchRuns || !Table.SetExtra(id, Assert.Single(ReconScanDecoder.Decode(_rig.Live.FileOf(part.Key)!.Bytes).Parts), part.Key)) continue;
                        _has[id] = part.Key;
                        Table.Update(Headset.World, _rig.Now, Tps);
                    }

                    Film += Outlined ? 'o' : Solid ? 'S' : '.';
                }
            }

            /// <summary>A ray straight down on the thing's middle.</summary>
            public int Hit() => Table.Drag!.Hit(0.33, 0.02, 0.5, 0, 0, -1, Headset.World, out _);
        }

        /// <summary>A report every 200 ms; the first five have the crate at its place and nothing new.</summary>
        private static string[] Told(int count, Func<int, (string Things, string News)> at, Func<int, bool>? person = null) => Enumerable.Range(0, count).Select(i =>
        {
            (string things, string news) = i < 5 ? (Thing("crate", "there", Shift(0)), "") : at(i);
            string line = Report(i, 200 * i, things, news: news);
            return person != null && person(i) ? line.Replace("\"person\":false", "\"person\":true") : line;
        }).ToArray();

        private (App App, Rig Rig) Start(string[] lines)
        {
            var rig = new Rig(new LiveReportFile(Write(lines), Tps), Registries.SceneCorrectors["at-rest"](SceneCorrectorConfig.Default(Tps, 64)));
            return (new App(rig), rig);
        }

        [Fact]
        public void AThingThatMayBeAMissingOne_IsAnOutlineInTheHeadset_ThatNoHandTakes_AndBecomesASolidOneInOnePicture()
        {
            // Report 5 comes 1.5 s after the start, 20 at 4.5 s: from there on it is surely a new one.
            (App app, Rig rig) = Start(Told(60, i => (Gone, New(3, i < 20 ? MayBeTheCrate : ""))));
            app.Run(1500 + 400);
            Assert.False(app.Outlined, "outlined before the wait was over");
            app.Run(2400);
            Assert.True(rig.Live.BadLines == 0, string.Join("\n", rig.Log));
            Assert.True(app.Outlined, "no outline: " + app.Film);
            Assert.Equal("new?", ScanWorldPoses.MaybeNewWord);

            // The outline's own file has it where the report said, and it is drawn just there.
            ScanPartPlace place = app.Table.ExtraPlace(NewId);
            Assert.Equal((false, 0.0, 0.0, 0.0, 1.0), (place.Hidden, place.X, place.Y, place.Z, place.Qw));
            Assert.True(app.Headset.World.TryGetExtra(NewId, out ExtraPart told));
            Assert.Equal((false, true), (told.Present, told.Maybe));
            ReconScanPart part = Assert.Single(ReconScanDecoder.Decode(rig.Live.FileOf(told.Key)!.Bytes).Parts);
            Assert.True(Vector3.Distance(new Vector3(0.33f, 0.02f, 0.025f), (part.BoundsMin + part.BoundsMax) / 2) < 1e-4f);
            Assert.Equal(ReconScanTag.Completed, part.Tag);

            // The simulation knows nothing of it, and no hand can take it.
            Assert.Empty(rig.Sim.Added);
            Assert.DoesNotContain(rig.Sim.Things, t => t.Id == NewId);
            Assert.True(app.Hit() < 0, "the ray takes the outline");

            app.Run(5000);
            Assert.Equal(NewId, Assert.Single(rig.Sim.Added).Pose.Id);
            Assert.True(app.Solid, app.Film);
            Assert.True(app.Hit() >= 0, "the ray does not take the solid thing");
            Assert.Matches("^\\.+o+S+$", app.Film); // never both, and never neither in between
        }

        [Theory]
        [InlineData("ended", 1000)]
        [InlineData("moved", 350)] // at once: long before a missing one would end
        [InlineData("person", 2200)]
        public void AnOutline_GoesSoonAfterItsThingDoes(string how, double within)
        {
            // The crate's place 5 cm and less from the new thing's, as when it turns out to be the crate.
            var home = ScanWorldFile.Load(GoldenPath, "jetrover").Scene.Objects.Single(o => o.Id == Crate).Nominal;
            string moved = Thing("crate", "moved", Shift(0.34 - home.X, 0.02 - home.Y));
            (App app, Rig rig) = Start(Told(60, i => i < 15 ? (Gone, New(3, MayBeTheCrate)) : how == "moved" ? (moved, i == 15 ? New(3, MayBeTheCrate) : "") : (Gone, ""), i => how == "person" && i >= 15));
            const double lastSeen = 500 + 14 * 200;
            app.Run(lastSeen + 180);
            Assert.True(app.Outlined, app.Film);
            if (how == "person")
            {
                app.Run(1500);
                Assert.True(app.Outlined, "a hand over it for 1.5 s took the outline: " + app.Film);
                within -= 1500;
            }

            app.Run(within);
            Assert.False(app.Outlined, app.Film);
            Assert.True(app.Table.ExtraPlace(NewId).Hidden);
            app.Run(3000);
            Assert.False(app.Outlined, app.Film);
            Assert.Empty(rig.Sim.Added);
        }

        [Fact]
        public void AReportThatMissesTheThing_DoesNotTakeTheOutline_AndShortOnesAreNeverShown()
        {
            (App app, _) = Start(Told(40, i => (Gone, i == 15 || i == 16 ? "" : New(3, MayBeTheCrate))));
            app.Run(8000);
            Assert.True(System.Text.RegularExpressions.Regex.IsMatch(app.Film, "^\\.+o+$"), app.Film);

            (app, _) = Start(Told(40, i => (Gone, i < 7 ? New(3, MayBeTheCrate) : "")));
            app.Run(8000);
            Assert.DoesNotContain('o', app.Film);
        }

        [Fact]
        public void AtMostEightAreOutlined()
        {
            string ten = string.Join(",", Enumerable.Range(1, 10).Select(i => New(i, MayBeTheCrate)));
            (App app, _) = Start(Told(40, _ => (Gone, ten)));
            app.Run(6000);
            Assert.Equal(Enumerable.Range(200, 8), Enumerable.Range(200, 12).Where(id => app.Table.MaybeNew((byte)id)));
        }
    }
}
