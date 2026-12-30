using System.Globalization;
using System.Net.Sockets;
using Teleop.Core.Contracts;
using Teleop.Core.Registry;
using Teleop.Core.Types;
using Teleop.RobotArm.Wire;
using Teleop.RobotArm.World;
using Teleop.RobotHost.Live;
using Teleop.RobotHost.Tests.Relay;
using Xunit;

namespace Teleop.RobotHost.Tests.Live
{
    /// <summary>How old the last look at the real table is, and what is grey: from the reports to what a person reads (docs/adr/0041 section 12).</summary>
    public sealed partial class LiveSceneHostTests
    {
        private sealed partial class Headset
        {
            /// <summary>Every datagram with this tag is lost on its way.</summary>
            public byte Lost;

            /// <summary>Every text of the label, when it appeared.</summary>
            public readonly List<(long At, string Text, LastLookColour Colour)> Label = new();

            public LastLookNotice LastLook => _side.LastLook;

            private void ReadLabel()
            {
                if (LastLook.Update(_rig.Now, Tps)) Label.Add((_rig.Now, LastLook.Text, LastLook.Colour));
            }
        }

        private static double AgeIn(string text)
        {
            Assert.StartsWith("LAST LOOK AT THE REAL TABLE ", text);
            return double.Parse(text.Split(' ')[6], CultureInfo.InvariantCulture);
        }

        private static string Things(string crate, string crane = "there") => Thing("crate", crate, crate is "there" or "moved" ? Shift(0) : null) + "," +
            Thing("crane", crane, crane is "there" or "moved" ? Shift(0) : null);

        private Rig Reports(int count, Func<int, string> things) =>
            new Rig(new LiveReportFile(Write(Enumerable.Range(0, count).Select(i => Report(i, 200 * i, things(i))).ToArray()), Tps),
                Registries.SceneCorrectors["at-rest"](SceneCorrectorConfig.Default(Tps, 64, OwnChanges.KeepUntilRealMoves)), own: OwnChanges.KeepUntilRealMoves);

        private static List<(long At, LiveScanStage Stage, bool Person, uint Number, uint AgeMs, LastLookThing[] Things)> Looks(Rig rig)
        {
            var looks = new List<(long, LiveScanStage, bool, uint, uint, LastLookThing[])>();
            foreach ((long at, byte[] bytes) in rig.Sent)
            {
                var things = new LastLookThing[LastLookCodec.MaxThings];
                if (LastLookCodec.TryDecode(bytes, out LiveScanStage stage, out bool person, out uint number, out uint age, things, out int n)) looks.Add((at, stage, person, number, age, things[..n]));
            }

            return looks;
        }

        /// <summary>
        /// The whole way: the reports' lines, the real RobotHost, its datagrams, and the headset's own classes. The age is compared with the
        /// newest report's picture when a new text appears: between two texts the label stands for up to half a second.
        /// </summary>
        [Fact]
        public void TheHeadsetReads_HowOldTheLastLookIs_AndThatTheLiveScanStopped()
        {
            Rig rig = Reports(20, _ => Things("there"));
            var headset = new Headset(rig);
            headset.Run(400);
            Assert.Equal((LastLookNotice.StartingText, LastLookColour.White), (headset.LastLook.Text, headset.LastLook.Colour));
            headset.Run(12000);

            long first = 530_000 * Tps / 1_000_000; // the first line comes 0.5 s after the first state, which is at 0.03 s
            long last = first + 19 * 200 * Tps / 1000;
            var ages = headset.Label.Where(l => l.Text.StartsWith("LAST LOOK", StringComparison.Ordinal)).ToArray();
            Assert.True(ages.Length > 15);
            foreach ((long at, string text, LastLookColour colour) in ages)
            {
                long report = first + Math.Clamp((at - first) / (Tps / 5), 0, 19) * (Tps / 5);
                double real = (at - report) / (double)Tps + 0.1; // the picture was taken 100 ms before the report was written
                Assert.InRange(AgeIn(text), real - 0.3, real + 0.3);
                Assert.Equal(AgeIn(text) < 2 ? LastLookColour.White : AgeIn(text) < 5 ? LastLookColour.Amber : LastLookColour.Red, colour);
            }

            Assert.Contains(ages, l => l.Colour == LastLookColour.Amber);
            var stopped = headset.Label[^1];
            Assert.Equal((LastLookNotice.StoppedText, LastLookColour.Red), (stopped.Text, stopped.Colour));
            Assert.InRange((stopped.At - last) / (double)Tps, 5, 6);
            for (int i = 1; i < headset.Label.Count; i++) Assert.True(headset.Label[i].At - headset.Label[i - 1].At >= Tps / 2);
        }

        [Fact]
        public void WhenRobotHostFallsSilent_TheAgeCountsOn()
        {
            Rig rig = Reports(60, _ => Things("there"));
            var headset = new Headset(rig);
            headset.Run(2000);
            Assert.Equal(LastLookColour.White, headset.LastLook.Colour);
            headset.Lost = LastLookCodec.Tag;
            headset.Run(3000);
            Assert.Equal(LastLookColour.Amber, headset.LastLook.Colour);
            headset.Run(3000);
            Assert.Equal(LastLookColour.Red, headset.LastLook.Colour);
            Assert.InRange(AgeIn(headset.LastLook.Text), 5.4, 6.6);
        }

        [Fact]
        public void AThingHiddenForLong_IsGrey_UntilOneReportSeesIt()
        {
            // Hidden or unsure from the report at 1 s to the one at 5 s; the crane is there all the time.
            Rig rig = Reports(40, i => Things(i < 5 || i >= 25 ? "there" : i % 3 == 0 ? "unsure" : "hidden"));
            var headset = new Headset(rig);
            headset.Run(530 + 2600);
            Assert.False(headset.LastLook.IsGrey(Crate)); // last seen at 0.8 s: 1.8 s
            headset.Run(400);
            Assert.True(headset.LastLook.IsGrey(Crate));
            Assert.False(headset.LastLook.IsGrey(Crane));
            headset.Run(530 + 4900 - (int)(rig.Now * 1000 / Tps));
            Assert.True(headset.LastLook.IsGrey(Crate));
            headset.Run(200);
            Assert.False(headset.LastLook.IsGrey(Crate));
        }

        [Fact]
        public void AThingSeenGone_IsKnown_AndOneNeverSeen_IsGreyAfterTheSameTime()
        {
            Rig rig = Reports(20, i => Things("gone", "hidden"));
            var headset = new Headset(rig);
            headset.Run(2300);
            Assert.False(headset.LastLook.IsGrey(Crane));
            headset.Run(700);
            Assert.True(headset.LastLook.IsGrey(Crane));
            Assert.False(headset.LastLook.IsGrey(Crate));
        }

        [Fact]
        public void WhatAPersonMoved_IsNotGrey_AndPutBackItIs()
        {
            Rig rig = Reports(80, i => Things(i < 3 ? "there" : "hidden", i < 3 ? "there" : "hidden"));
            var headset = new Headset(rig);
            headset.Run(1500);
            rig.World.HandleEdit(WorldEditOp.Move, 1, Beside(rig.Home(Crate), 0.2f), true, rig.Now);
            headset.Run(4000);
            Assert.True(headset.LastLook.IsGrey(Crane));
            Assert.False(headset.LastLook.IsGrey(Crate));
            rig.World.HandleEdit(WorldEditOp.ResetLayout, 2, default, false, rig.Now);
            headset.Run(300);
            Assert.True(headset.LastLook.IsGrey(Crate));
        }

        /// <summary>A correction moves the thing to where the real one is: that is no move of a person, so later it can be grey.</summary>
        [Fact]
        public void WhatTheLiveScanMoved_CanBeGrey()
        {
            Rig rig = Reports(60, i => i < 25 ? Thing("crate", i < 5 ? "there" : "moved", Shift(i < 5 ? 0 : 0.05)) : Thing("crate", "hidden", null));
            var headset = new Headset(rig);
            headset.Run(5000);
            Assert.Single(rig.Sim.Corrected);
            Assert.False(headset.LastLook.IsGrey(Crate));
            headset.Run(4000);
            Assert.True(headset.LastLook.IsGrey(Crate));
        }

        [Fact]
        public void WhenTheReportsStop_NothingTurnsGrey_AndWhatWasStaysSo()
        {
            // The crate hidden for 1 s when they stop, the crane for longer.
            Rig rig = Reports(20, i => Things(i < 15 ? "there" : "hidden", "hidden"));
            var headset = new Headset(rig);
            headset.Run(15000);
            Assert.Equal(LastLookNotice.StoppedText, headset.LastLook.Text);
            Assert.False(headset.LastLook.IsGrey(Crate));
            Assert.True(headset.LastLook.IsGrey(Crane));
        }

        [Fact]
        public void WithoutALiveScan_ThereIsNoMessageAndNoLabel()
        {
            Rig rig = Reports(5, _ => Things("there"));
            rig.World.Follower = null; // as RobotHost without --live-reports
            var headset = new Headset(rig);
            headset.Run(3000);
            Assert.Empty(Looks(rig));
            Assert.False(headset.LastLook.Connected);
            Assert.Empty(headset.Label);
            Assert.Equal("", headset.LastLook.Text);
        }

        [Fact]
        public void ItIsSentFiveTimesASecond_AndAtOnceOnAChange()
        {
            string[] lines = Enumerable.Range(0, 40).Select(i => Report(i, 200 * i, Things("there"))).ToArray();
            lines[10] = lines[10].Replace("\"person\":false", "\"person\":true", StringComparison.Ordinal);
            Rig rig = new Rig(new LiveReportFile(Write(lines), Tps));
            rig.Run(8000);
            var looks = Looks(rig);
            Assert.InRange(looks.Count, 36, 44);
            Assert.Equal(Enumerable.Range(1, looks.Count).Select(i => (uint)i), looks.Select(l => l.Number));
            var person = looks.First(l => l.Person);
            Assert.InRange(person.At, 2_530_000, 2_560_000); // in the tick that heard it
            Assert.All(looks, l => Assert.Equal(rig.Scan.Scene.Objects.Select(o => o.Id), l.Things.Select(t => t.Id)));
        }

        [LinuxOnlyFact]
        public void WhenTheConnectionCloses_ItSaysSoAtOnce()
        {
            string path = Path.Combine(_dir, "s");
            Rig? rig = null;
            using var socket = new LiveReportSocket(path, () => rig!.Now, null);
            rig = new Rig(socket, now: 100 * Tps);
            rig.Run(90);
            Assert.Equal(LiveScanStage.Starting, Looks(rig)[^1].Stage);
            using (var writer = new Socket(AddressFamily.Unix, SocketType.Stream, ProtocolType.Unspecified))
            {
                writer.Connect(new UnixDomainSocketEndPoint(path));
                writer.Send(System.Text.Encoding.UTF8.GetBytes(Report(0, 0, Things("there"), at: rig.Now * 1000) + "\n"));
                for (int i = 0; i < 400 && rig.Live.Reports < 1; i++)
                {
                    Thread.Sleep(10);
                    rig.Live.Tick(rig.Now);
                }

                rig.Run(30);
                Assert.Equal(LiveScanStage.Looking, Looks(rig)[^1].Stage);
            }

            for (int i = 0; i < 400 && !((ILiveReports)socket).Closed; i++) Thread.Sleep(10);
            rig.Run(30);
            Assert.Equal(LiveScanStage.Stopped, Looks(rig)[^1].Stage);
        }

        [Fact]
        public void TellingTheHeadset_AllocatesNothing()
        {
            Rig rig = Reports(10, _ => Things("hidden"));
            rig.Run(2000);
            int sent = 0;
            Action<byte[], int> send = (_, _) => sent++;
            rig.Live.OnTick(rig.Now, send);
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 1; i <= 1000; i++) rig.Live.OnTick(rig.Now + i * Tps / 5, send);
            Assert.Equal(before, GC.GetAllocatedBytesForCurrentThread());
            Assert.True(sent >= 1000);
        }
    }
}
