using System.Numerics;
using Teleop.Core.Contracts;
using Teleop.Core.Registry;
using Teleop.Core.Types;
using Teleop.RobotArm.Wire;
using Teleop.RobotArm.World;
using Teleop.RobotHost.ArmServer;
using Teleop.RobotHost.Live;
using Xunit;

namespace Teleop.RobotHost.Tests.Live
{
    /// <summary>A large difference between a real and a simulated thing, from the reports to what the app is offered.</summary>
    public sealed partial class LiveSceneHostTests
    {
        private static RealElsewhere[] MarksOf(Headset headset, Rig rig) => headset.LastLook.Marks(rig.Now, Tps).ToArray();

        private static Pose HomePose(Rig rig, byte id, float x = 0)
        {
            ObjectPose p = rig.Home(id);
            return new Pose(new Vector3(p.X + x, p.Y, p.Z), new Quaternion(p.Qx, p.Qy, p.Qz, p.Qw));
        }

        private static SceneCorrection Mark(byte id, Pose real, SceneCorrectionReason reason = SceneCorrectionReason.DiffersForLong) =>
            new SceneCorrection(id, SceneCorrectionKind.Mark, reason, 1, 1, real);

        /// <summary>The whole way with the corrector RobotHost runs: the arm moves the simulated crate, the real one stands and is then moved.</summary>
        [Fact]
        public void WhileTheArmMovesAThing_TheHeadsetIsToldWhereTheRealOneIs_UntilItIsCorrected()
        {
            var rig = new Rig(new LiveReportFile(Write(Enumerable.Range(0, 80).Select(i =>
                    Report(i, 200 * i, Thing("crate", i < 40 ? "there" : "moved", Shift(i < 40 ? 0 : 0.012)))).ToArray()), Tps),
                Registries.SceneCorrectors["at-rest"](SceneCorrectorConfig.Default(Tps, 64, OwnChanges.SetBackToReal)));
            var headset = new Headset(rig);
            headset.Run(1500);
            long began = rig.Now;
            long? first = null;
            rig.Live.OnContacts(rig.Now, new[] { new ArmServerContact(0, 6, Crate, 1f) });
            for (int i = 0; i < 170; i++) // 5 s
            {
                rig.Sim.Set(Beside(rig.Home(Crate), 0.1f + 0.004f * (i % 2)));
                headset.Run(30);
                if (first == null && MarksOf(headset, rig).Length > 0) first = rig.Now;
            }

            Assert.InRange((first!.Value - began) / (double)Tps, 2.0, 3.5); // the 2 s, and before them the pictures from before the touch
            RealElsewhere mark = Assert.Single(MarksOf(headset, rig));
            Assert.Equal(Crate, mark.Id);
            Assert.Equal(HomePose(rig, Crate).Position.X, mark.Real.Position.X, 3);
            Assert.InRange(mark.Since, first.Value - Tps / 20, first.Value);

            for (int i = 0; i < 100; i++)
            {
                rig.Sim.Set(Beside(rig.Home(Crate), 0.1f + 0.004f * (i % 2)));
                headset.Run(30);
            }

            RealElsewhere moved = Assert.Single(MarksOf(headset, rig));
            Assert.Equal(HomePose(rig, Crate, 0.012f).Position.X, moved.Real.Position.X, 3);
            Assert.Equal(mark.Since, moved.Since);

            rig.Live.OnContacts(rig.Now, Array.Empty<ArmServerContact>());
            for (int i = 0; i < 170 && rig.Sim.Corrected.Count == 0; i++) headset.Run(30); // the arm lets it go, and it is put where the real one is
            Assert.NotEmpty(rig.Sim.Corrected);
            Assert.Single(MarksOf(headset, rig));
            headset.Run(300); // at once, not only after it stood there for a while
            Assert.Empty(MarksOf(headset, rig));
        }

        [Fact]
        public void AMark_IsNotTold_WhileTheRealOneIsNotSeen_AndEndsWhereTheRealOneIs()
        {
            var corrector = new Given();
            Rig rig = new Rig(new LiveReportFile(Write(Enumerable.Range(0, 80).Select(i =>
                Report(i, 200 * i, Things(i is >= 10 and < 25 ? "hidden" : "there"))).ToArray()), Tps), corrector);
            var headset = new Headset(rig);
            headset.Run(1500);
            rig.Sim.Set(Beside(rig.Home(Crate), 0.1f));
            corrector.Next = new[] { Mark(Crate, HomePose(rig, Crate)) };
            headset.Run(300);
            Assert.Single(MarksOf(headset, rig));
            headset.Run(530 + 4800 - (int)(rig.Now * 1000 / Tps));
            Assert.Empty(MarksOf(headset, rig)); // last seen 3 s before
            headset.Run(500);
            Assert.Single(MarksOf(headset, rig));

            rig.Sim.Set(Beside(rig.Home(Crate), 0.019f));
            headset.Run(1200);
            Assert.Single(MarksOf(headset, rig));
            headset.Run(700);
            Assert.Empty(MarksOf(headset, rig));
            rig.Sim.Set(Beside(rig.Home(Crate), 0.1f));
            headset.Run(700);
            Assert.Empty(MarksOf(headset, rig)); // a new one is the corrector's to decide
        }

        [Fact]
        public void AReset_AndAThingTakenAway_EndTheirMarks()
        {
            foreach (bool reset in new[] { true, false })
            {
                var corrector = new Given();
                Rig rig = new Rig(new LiveReportFile(Write(Enumerable.Range(0, 40).Select(i => Report(i, 200 * i, Things("there"))).ToArray()), Tps), corrector);
                var headset = new Headset(rig);
                headset.Run(1500);
                rig.Sim.Set(Beside(rig.Home(Crate), 0.1f));
                corrector.Next = new[] { Mark(Crate, HomePose(rig, Crate)) };
                headset.Run(300);
                Assert.Single(MarksOf(headset, rig));
                if (reset) rig.World.HandleEdit(WorldEditOp.ResetLayout, 1, default, false, rig.Now);
                else corrector.Next = new[] { new SceneCorrection(Crate, SceneCorrectionKind.TakeAway, SceneCorrectionReason.SeenGone, 2, 2, default) };
                headset.Run(300);
                Assert.Empty(MarksOf(headset, rig));
            }
        }

        /// <summary>The place of a missing thing may be that of a new one: that one's reports say then where it is.</summary>
        [Fact]
        public void AMarkFromANewThing_GoesWithIt()
        {
            var corrector = new Given();
            Rig rig = new Rig(new LiveReportFile(Write(Enumerable.Range(0, 40).Select(i => Report(i, 200 * i, Things("gone"), news: New(1))).ToArray()), Tps), corrector);
            var headset = new Headset(rig);
            headset.Run(1500);
            Pose real = corrector.Reported.First(t => t.State == ReportedThingState.New).Pose;
            corrector.Next = new[] { Mark(Crate, real, SceneCorrectionReason.SeenNew) };
            headset.Run(3000);
            RealElsewhere mark = Assert.Single(MarksOf(headset, rig));
            Assert.Equal((Crate, real.Position.X), (mark.Id, mark.Real.Position.X));
        }

        [Fact]
        public void AtMostEight_AndTheOldMessage_IsAsWithoutThem()
        {
            byte[][] Old(bool mark)
            {
                var corrector = new Given();
                Rig rig = new Rig(new LiveReportFile(Write(Enumerable.Range(0, 10).Select(i => Report(i, 200 * i, Things("there"))).ToArray()), Tps), corrector);
                rig.Run(1500);
                if (mark) corrector.Next = rig.Scan.Scene.Objects.Take(20).Select(o => Mark(o.Id, HomePose(rig, o.Id, 0.1f))).ToArray();
                rig.Run(1500);
                var marks = new LastLookMark[LastLookMarksCodec.MaxMarks];
                int most = rig.Sent.Max(s => LastLookMarksCodec.TryDecode(s.Bytes, out _, marks, out int n) ? n : -1);
                Assert.Equal(mark ? Math.Min(8, rig.Scan.Scene.Objects.Count()) : 0, most);
                return rig.Sent.Select(s => s.Bytes).Where(b => b[0] == LastLookCodec.Tag && b[1] == LastLookCodec.Version).ToArray();
            }

            Assert.Equal(Old(false), Old(true));
        }

        /// <summary>Eight added things and those of the scan: more than one message holds. An added thing's place is told as its place in the world state is.</summary>
        [Fact]
        public void OfMoreThanEight_EightAreTold_AndAnAddedThingsPlace_IsInTheWorldStatesFrame()
        {
            var corrector = new Given();
            string news = string.Join(",", Enumerable.Range(1, 8).Select(i => New(i)));
            Rig rig = new Rig(new LiveReportFile(Write(Enumerable.Range(0, 15).Select(i => Report(i, 200 * i, Things("there"), news: news)).ToArray()), Tps), corrector);
            var headset = new Headset(rig);
            headset.Run(600);
            ReportedThing[] added = corrector.Reported.Where(t => t.State == ReportedThingState.New).ToArray();
            corrector.Next = added.Select((t, i) => new SceneCorrection(t.Id, SceneCorrectionKind.Add, SceneCorrectionReason.SeenNew, i + 1, i + 1, t.Pose)).ToArray();
            headset.Run(600);
            Assert.Equal(8, rig.Sim.Added.Count);

            corrector.Next = new[] { Mark(added[0].Id, added[0].Pose) };
            headset.Run(300);
            ObjectPose at = rig.Sim.Things.Find(t => t.Id == added[0].Id);
            RealElsewhere mark = Assert.Single(MarksOf(headset, rig));
            Assert.True(Vector3.Distance(new Vector3(at.X, at.Y, at.Z), mark.Real.Position) < 1e-4f, $"{mark.Real.Position}");

            corrector.Next = rig.Scan.Scene.Objects.Take(8).Select(o => Mark(o.Id, HomePose(rig, o.Id, 0.1f)))
                .Concat(added[1..].Select(t => Mark(t.Id, t.Pose))).ToArray();
            headset.Run(300);
            Assert.Equal(8, MarksOf(headset, rig).Length);
        }
    }
}
