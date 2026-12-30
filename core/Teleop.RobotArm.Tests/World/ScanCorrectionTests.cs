using System.Numerics;
using Teleop.Core.Contracts;
using Teleop.Core.Reconstruction;
using Teleop.Core.Time;
using Teleop.RobotArm.Operator;
using Teleop.RobotArm.Types;
using Teleop.RobotArm.Wire;
using Teleop.RobotArm.World;

namespace Teleop.RobotArm.Tests.World
{
    /// <summary>
    /// A corrected thing of the simulated scan eases to its new place and pulses, and an added one appears (docs/adr/0041 decision 2,
    /// sections 11 and 12): RobotHost's datagrams in, what is drawn out, at 100 frames a second.
    /// </summary>
    public class ScanCorrectionTests
    {
        private const long Tps = 1000; // a tick is a millisecond
        private const byte Place = 0, TakeAway = 1, BringBack = 2, Add = 3, LetGo = 4, Mark = 5;
        private static readonly byte[] Sha = Enumerable.Range(1, 32).Select(i => (byte)i).ToArray();
        private static readonly byte[] OtherSha = Enumerable.Range(2, 32).Select(i => (byte)i).ToArray();

        private static ReconScanPart Part(string name, Vector3 min, Vector3 max) =>
            new ReconScanPart(name, name, ReconScanTag.Measured, false, false, 0, min, max, 0f, new float[0], new float[0], new float[0], null, new int[0], null, null);

        private static readonly ReconScanPart[] Parts =
        {
            Part("support", new Vector3(0f, -0.5f, -0.2f), new Vector3(1f, 0.5f, -0.1f)),
            Part("box", new Vector3(0.3f, 0.1f, -0.1f), new Vector3(0.5f, 0.2f, 0.1f)), // id 2, middle (0.4, 0.15, 0)
            Part("far box", new Vector3(0.7f, 0.1f, -0.1f), new Vector3(0.9f, 0.2f, 0.1f)), // id 3, in no frame unless a test names it
        };

        private static ReconScanPart Hull(int i) => Part($"new {i}", new Vector3(0.1f * i, 0, 0), new Vector3(0.1f * i + 0.04f, 0.04f, 0.04f));

        private sealed class NoSocket : ITransport
        {
            public int MaxPayloadBytes => JointDatagram.MaxBytes;
            public void Reset() { }
            public bool Send(ReadOnlySpan<byte> payload, long nowTicks) => true;

            public bool TryReceive(long nowTicks, Span<byte> destination, out int byteCount, out long arrivalTicks)
            {
                byteCount = 0;
                arrivalTicks = 0;
                return false;
            }
        }

        /// <summary>A made-up RobotHost, the headset's side channels and the picture.</summary>
        internal sealed class Rig
        {
            public readonly JointPortSideChannels Side = new JointPortSideChannels(new NoSocket(), new ManualClock(Tps), new WorldState(SceneDocumentTests.LoadShipped(), new byte[32]));
            public readonly ScanWorldPoses Scan = new ScanWorldPoses();
            public double DelayMs;
            public long Now;
            public byte Held;
            public uint Frame = 100;
            private readonly byte[] _b = new byte[JointDatagram.MaxBytes];

            public Rig(byte[]? sha = null)
            {
                Scan.SetScan(Parts, Sha);
                Status(sha ?? Sha);
                Counts(0, (2, 0, 0));
                Send(0.4f);
                Step();
            }

            public void Status(byte[] sha, uint edit = 0)
            {
                Assert.True(WorldCodec.TryEncodeStatus(new WorldStatus(WorldStatus.FlagRunning, 1, 0, 0, edit, 0, 0), sha, 0, _b, out int n));
                Assert.True(Side.TryHandle(_b.AsSpan(0, n), Now, 0));
            }

            public void Counts(uint from, params (byte Id, byte Counter, byte Kind)[] things)
            {
                Assert.True(WorldCorrectionCodec.TryEncode(from, things.Select(t => new WorldCorrection(t.Id, t.Counter, t.Kind, 0)).ToArray(), _b, out int n));
                Assert.True(Side.TryHandle(_b.AsSpan(0, n), Now, DelayMs));
            }

            public void Send(params ObjectPose[] things)
            {
                Assert.True(WorldCodec.TryEncodeFrame(Frame, Frame * 20, 0, 1, things, _b, out int n));
                Assert.True(Side.TryHandle(_b.AsSpan(0, n), Now, DelayMs));
                Frame++;
            }

            public void Send(float x, float z = 0f) => Send(At(2, x, z));

            public void List(uint list, params ExtraPart[] parts)
            {
                Assert.True(ExtraPartsCodec.TryEncode(list, parts, _b, out int n));
                Assert.True(Side.TryHandle(_b.AsSpan(0, n), Now, DelayMs));
            }

            /// <summary>The next picture, 10 ms on; where the box's middle is drawn, along x.</summary>
            public double Step()
            {
                Now += 10;
                Side.SendDue(Now);
                Side.Release(Now);
                Scan.Update(Side.World, Now, Tps, Held, Side.ResetPending);
                return Scan[1].X + 0.4; // never turned here
            }
        }

        internal static ObjectPose At(byte id, float x, float z = 0f) => new ObjectPose(id, 0, x, 0.15f, z, 1, 0, 0, 0);
        private static ExtraPart Told(byte id, byte revision = 1, bool present = true) => new ExtraPart(id, revision, present, 1000, Sha);

        [Fact]
        public void ACorrectionOf40mm_EasesWithoutAJump_InPlaceOrInSpeed_AndPulses()
        {
            var rig = new Rig();
            Assert.False(rig.Scan.PulsesSince(1, out _));
            rig.Counts(rig.Frame, (2, 1, Place));
            rig.Send(0.44f);
            double last = 0.4, speed = 0, fastest = 0, hardest = 0;
            int arrived = -1;
            for (int i = 0; i < 60; i++)
            {
                double x = rig.Step(), v = (x - last) / 0.01;
                Assert.InRange(x, last - 1e-6, 0.44 + 1e-6); // never back, never past it
                fastest = Math.Max(fastest, v);
                hardest = Math.Max(hardest, Math.Abs(v - speed));
                (last, speed) = (x, v);
                if (arrived < 0 && Math.Abs(x - 0.44) < 1e-6) arrived = i;
            }

            // A smooth 40 mm in 0.3 s peaks at 15/8 x 0.133 = 0.25 m/s; a jump would be 4 m/s in one picture.
            Assert.InRange(fastest, 0.2, 0.27);
            Assert.InRange(hardest, 0, 0.04);
            Assert.InRange(arrived, 25, 31);
            Assert.True(rig.Scan.PulsesSince(1, out long since));
            Assert.Equal(20, since);
            for (int i = 0; i < 260; i++) rig.Step();
            Assert.False(rig.Scan.PulsesSince(1, out _));
        }

        [Fact]
        public void APushRightAfterACorrection_IsNotSmoothed_NorIsOneDuringTheEase()
        {
            var rig = new Rig();
            var quiet = new Rig();
            foreach (Rig r in new[] { rig, quiet })
            {
                r.Counts(r.Frame, (2, 1, Place));
                r.Send(0.44f);
                for (int i = 0; i < 10; i++) r.Step();
            }

            rig.Send(0.46f); // 20 mm in the middle of the ease: seen in full in the next picture
            Assert.Equal(quiet.Step() + 0.02, rig.Step(), 5);
            for (int i = 0; i < 30; i++) rig.Step();
            rig.Send(0.49f);
            Assert.Equal(0.49, rig.Step(), 6);
        }

        [Fact]
        public void ASecondCorrectionDuringTheEase_GoesOnFromWhereThePictureIs()
        {
            var rig = new Rig();
            rig.Counts(rig.Frame, (2, 1, Place));
            rig.Send(0.44f);
            double last = 0.4, speed = 0;
            for (int i = 0; i < 80; i++)
            {
                if (i == 12)
                {
                    rig.Counts(rig.Frame, (2, 2, Place));
                    rig.Send(0.42f);
                }

                double x = rig.Step(), v = (x - last) / 0.01;
                Assert.InRange(Math.Abs(v - speed), 0, 0.3); // the seam: one picture's speed
                Assert.InRange(Math.Abs(x - last), 0, 0.004);
                (last, speed) = (x, v);
            }

            Assert.Equal(0.42, last, 6);
        }

        [Fact]
        public void ALostMessage_CostsNothing_WhileTheFrameWaitsOutThePlayout()
        {
            var rig = new Rig { DelayMs = 60 };
            uint from = rig.Frame;
            rig.Send(0.44f); // the message before it is lost
            for (int i = 0; i < 2; i++) Assert.Equal(0.4, rig.Step(), 6);
            rig.Counts(from, (2, 1, Place)); // the one with the next frame isn't
            double last = 0.4;
            for (int i = 0; i < 50; i++)
            {
                double x = rig.Step();
                Assert.InRange(x - last, -1e-6, 0.003);
                last = x;
            }

            Assert.Equal(0.44, last, 6);
        }

        [Fact]
        public void AMessageThatComesAfterItsFrame_PulsesOnly_AndMakesNoSecondJump()
        {
            var rig = new Rig();
            uint from = rig.Frame;
            rig.Send(0.44f);
            Assert.Equal(0.44, rig.Step(), 6); // nothing said that it was a correction: shown at once
            rig.Counts(from, (2, 1, Place));
            for (int i = 0; i < 40; i++) Assert.Equal(0.44, rig.Step(), 6);
            Assert.True(rig.Scan.PulsesSince(1, out _));
        }

        [Fact]
        public void TwoCorrectionsWaitingInThePlayout_AreBothEased()
        {
            var rig = new Rig { DelayMs = 100 };
            rig.Counts(rig.Frame, (2, 1, Place));
            rig.Send(0.44f);
            rig.Step();
            rig.Step();
            rig.Counts(rig.Frame, (2, 2, Place));
            rig.Send(0.48f);
            double last = 0.4;
            for (int i = 0; i < 60; i++)
            {
                double x = rig.Step();
                Assert.InRange(x - last, -1e-6, 0.007);
                last = x;
            }

            Assert.Equal(0.48, last, 6);
        }

        [Theory]
        [InlineData(TakeAway, true)]
        [InlineData(BringBack, true)]
        [InlineData(LetGo, true)]
        [InlineData(Mark, false)]
        public void OnlyANewPlaceIsEased_AndAMarkDoesNotPulse(byte kind, bool pulses)
        {
            var rig = new Rig();
            rig.Counts(rig.Frame, (2, 1, kind));
            rig.Send(0.44f);
            Assert.Equal(0.44, rig.Step(), 6);
            Assert.Equal(pulses, rig.Scan.PulsesSince(1, out _));
        }

        [Fact]
        public void AThingInTheHand_IsNotEased()
        {
            var rig = new Rig { Held = 2 };
            rig.Counts(rig.Frame, (2, 1, Place));
            rig.Send(0.44f);
            Assert.Equal(0.44, rig.Step(), 6);
        }

        [Fact]
        public void AReset_IsNotEased_EvenWhenItsFramesComeAfterTheAnswer()
        {
            var rig = new Rig { DelayMs = 100 };
            Assert.True(rig.Side.RequestWorldEdit(WorldEditOp.ResetLayout, default, rig.Now));
            rig.Step();
            rig.Counts(rig.Frame, (2, 1, Place));
            rig.Send(0.44f);
            rig.Status(Sha, edit: rig.Side.WorldEditSequence);
            double x = 0;
            for (int i = 0; i < 11; i++)
            {
                x = rig.Step();
                Assert.True(Math.Abs(x - 0.4) < 1e-6 || Math.Abs(x - 0.44) < 1e-6, $"{x}: eased");
            }

            Assert.Equal(0.44, x, 6);
            Assert.False(rig.Side.ResetPending);
            Assert.False(rig.Scan.PulsesSince(1, out _));
            for (int i = 0; i < 60; i++) rig.Step();
            rig.Counts(rig.Frame, (2, 2, Place)); // the next correction is one again
            rig.Send(0.40f);
            for (int i = 0; i < 20; i++) x = rig.Step();
            Assert.InRange(x, 0.41, 0.4399);
        }

        [Fact]
        public void CountsFromBeforeTheHeadsetCame_AndARobotHostThatStartedAgain_AreNoCorrections()
        {
            var late = new WorldState(SceneDocumentTests.LoadShipped(), new byte[32]);
            late.ApplyCorrections(50, new[] { new WorldCorrection(2, 7, Place, 0) });
            Assert.Equal(0, late.Corrections(2));
            late.ApplyCorrections(0, new[] { new WorldCorrection(2, 0, Place, 0) });
            Assert.Equal(0, late.Corrections(2));
            late.ApplyCorrections(9, new[] { new WorldCorrection(2, 1, Place, 0) });
            Assert.Equal(1, late.Corrections(2));
        }

        [Fact]
        public void EightNewThings_InTwoMessages_AreAllThere_AndGoOnlyWhenAnEntrySaysSo()
        {
            var rig = new Rig();
            byte[] ids = Enumerable.Range(200, 8).Select(i => (byte)i).ToArray();
            foreach (byte id in ids) Assert.True(rig.Scan.SetExtra(id, Hull(id - 199)));
            ObjectPose[] frame = ids.Select(id => At(id, 0.1f * (id - 199))).Append(At(2, 0.4f)).ToArray();
            void Frame()
            {
                foreach (ObjectPose[] some in frame.Chunk(WorldCodec.MaxObjectsPerFrame)) rig.Send(some);
                rig.Step();
            }

            Frame();
            Assert.All(ids, id => Assert.True(rig.Scan.ExtraPlace(id).Hidden)); // no list yet
            rig.List(3, ids.Take(6).Select(id => Told(id)).ToArray());
            rig.List(3, ids.Skip(6).Select(id => Told(id)).ToArray());
            Frame();
            Assert.All(ids, id => Assert.False(rig.Scan.ExtraPlace(id).Hidden));
            Assert.Equal(0.1f - 0.12f, rig.Scan.ExtraPlace(200).X, 6); // from the middle of its own box
            Assert.Equal(1, rig.Scan.Drag!.Hit(0.1, 0.15, 1, 0, 0, -1, rig.Side.World!, out _)); // the first after the box: to be taken by hand

            rig.List(4, Told(203, present: false));
            Frame();
            Assert.All(ids, id => Assert.Equal(id == 203, rig.Scan.ExtraPlace(id).Hidden));
            rig.List(5, Told(203, 2));
            Frame();
            Assert.False(rig.Scan.ExtraPlace(203).Hidden);

            rig.Status(OtherSha); // another world: all gone
            rig.Step();
            Assert.All(ids, id => Assert.True(rig.Scan.ExtraPlace(id).Hidden));
            Assert.False(rig.Side.World!.TryGetExtra(200, out _));
        }

        private static ObjectPose Parked(byte id) => new ObjectPose(id, ObjectPose.FlagParked, 0, 0, -5, 1, 0, 0, 0);

        private static bool Faint(Rig rig) => rig.Scan.TakenUp(1, out _);

        [Theory]
        [InlineData(true)]
        [InlineData(false)] // the message comes 50 ms after the frame
        public void AThingTakenUp_StaysFaintlyAtItsOldPlace_ForTenSeconds_AndNoHandTakesIt(bool messageFirst)
        {
            var rig = new Rig();
            rig.Send(0.45f);
            rig.Step();
            uint from = rig.Frame;
            if (messageFirst) rig.Counts(from, (2, 1, TakeAway));
            rig.Send(Parked(2));
            rig.Step();
            Assert.Equal(messageFirst, Faint(rig));
            if (!messageFirst)
            {
                for (int i = 0; i < 5; i++) rig.Step();
                rig.Counts(from, (2, 1, TakeAway));
                rig.Step();
            }

            Assert.True(rig.Scan.TakenUp(1, out ScanPartPlace place));
            Assert.Equal(0.05, place.X, 5);
            Assert.False(place.Hidden);
            Assert.True(rig.Scan[1].Hidden);
            Assert.Equal(-1, rig.Scan.Drag!.Hit(0.45, 0.15, 1, 0, 0, -1, rig.Side.World!, out _));
            int shown = 0;
            for (int i = 0; i < 1200; i++)
            {
                if (i % 10 == 0) rig.Send(Parked(2));
                rig.Step();
                if (Faint(rig)) shown++;
            }

            Assert.InRange(shown, 990, 1000);
            Assert.False(Faint(rig));
            rig.Send(0.3f); // brought back long after
            rig.Step();
            Assert.False(rig.Scan[1].Hidden);
            Assert.False(Faint(rig));
        }

        [Fact]
        public void AThingFoundElsewhere_IsNoLongerFaint_AndMayBeTakenUpAgain()
        {
            var rig = new Rig();
            for (int round = 0; round < 2; round++)
            {
                rig.Counts(rig.Frame, (2, (byte)(2 * round + 1), TakeAway));
                rig.Send(Parked(2));
                rig.Step();
                Assert.True(Faint(rig));
                for (int i = 0; i < 100; i++) rig.Step();
                rig.Counts(rig.Frame, (2, (byte)(2 * round + 2), BringBack));
                rig.Send(0.6f);
                rig.Step();
                Assert.False(Faint(rig));
                Assert.Equal(0.6, rig.Step(), 5);
                for (int i = 0; i < 100; i++) rig.Step();
            }

            rig.Send(Parked(2)); // out of the simulation, but nobody took it
            rig.Step();
            Assert.False(Faint(rig));
        }

        [Fact]
        public void AReset_TakesNothingUp_AndDoesNotEndWhatIsFaint()
        {
            var rig = new Rig();
            Assert.True(rig.Side.RequestWorldEdit(WorldEditOp.ResetLayout, default, rig.Now));
            rig.Send(Parked(2));
            rig.Step();
            Assert.False(Faint(rig));

            rig = new Rig();
            rig.Counts(rig.Frame, (2, 1, TakeAway));
            rig.Send(Parked(2));
            rig.Step();
            Assert.True(rig.Side.RequestWorldEdit(WorldEditOp.ResetLayout, default, rig.Now));
            rig.Step();
            rig.Send(Parked(2));
            rig.Status(Sha, edit: rig.Side.WorldEditSequence);
            for (int i = 0; i < 100; i++) rig.Step();
            Assert.True(Faint(rig));
        }

        [Fact]
        public void WhatWasNeverSeen_AndWhatAnotherWorldOrScanHad_IsNotFaint()
        {
            var rig = new Rig();
            rig.Scan.SetScan(Parts, Sha); // a new picture: gone before it was ever drawn
            rig.Counts(rig.Frame, (2, 1, TakeAway));
            rig.Send(Parked(2));
            rig.Step();
            Assert.False(Faint(rig));

            rig = new Rig();
            rig.Counts(rig.Frame, (2, 1, TakeAway));
            rig.Send(Parked(2));
            rig.Step();
            Assert.True(Faint(rig));
            rig.Status(OtherSha);
            rig.Step();
            Assert.False(Faint(rig));

            rig = new Rig();
            rig.Counts(rig.Frame, (2, 1, TakeAway));
            rig.Send(Parked(2));
            rig.Step();
            rig.Scan.SetScan(Parts, Sha);
            Assert.False(Faint(rig));
        }

        [Fact]
        public void AnAddedThingTakenUp_IsFaintToo()
        {
            var rig = new Rig();
            Assert.True(rig.Scan.SetExtra(200, Hull(1)));
            rig.List(1, Told(200));
            rig.Send(At(200, 0.2f), At(2, 0.4f));
            rig.Step();
            Assert.False(rig.Scan.ExtraTakenUp(200, out _));
            rig.List(2, Told(200, present: false));
            rig.Step();
            Assert.True(rig.Scan.ExtraPlace(200).Hidden);
            Assert.True(rig.Scan.ExtraTakenUp(200, out ScanPartPlace place));
            Assert.Equal(0.2f - 0.12f, place.X, 5);
            for (int i = 0; i < 1001; i++) rig.Step();
            Assert.False(rig.Scan.ExtraTakenUp(200, out _));
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)] // its file never comes
        public void ANewShapesPlace_WaitsForTheShape_AtMostTenSeconds(bool comes)
        {
            var rig = new Rig();
            Assert.True(rig.Scan.SetExtra(200, Hull(1), Told(200).Key));
            rig.List(1, Told(200));
            rig.Send(At(200, 0.2f), At(2, 0.4f));
            rig.Step();
            float stood = rig.Scan.ExtraPlace(200).X;

            var finished = new ExtraPart(200, 2, true, 1000, OtherSha);
            rig.List(2, finished);
            void Frame()
            {
                rig.Send(At(200, 0.25f), At(2, 0.4f)); // the finished shape's middle is 50 mm further
                rig.Step();
            }

            for (int i = 0; i < 900; i++) // 9 s
            {
                Frame();
                Assert.Equal(stood, rig.Scan.ExtraPlace(200).X, 6);
            }

            if (comes)
            {
                Assert.True(rig.Scan.SetExtra(200, Part("finished", new Vector3(0.15f, 0, 0), new Vector3(0.19f, 0.04f, 0.04f)), finished.Key));
                Frame();
                Assert.Equal(0.25f - 0.17f, rig.Scan.ExtraPlace(200).X, 6);
                return;
            }

            for (int i = 0; i < 110; i++) Frame();
            Assert.Equal(0.25f - 0.12f, rig.Scan.ExtraPlace(200).X, 6);
        }

        [Fact]
        public void AnAddedThing_PulsesWhenItAppears_AndIsEasedWhenCorrected_ItsNewShapeKeepingThePlace()
        {
            var rig = new Rig();
            rig.Counts(rig.Frame, (2, 0, Place), (200, 1, Add));
            rig.List(1, Told(200));
            rig.Send(At(2, 0.4f), At(200, 0.6f));
            for (int i = 0; i < 20; i++) rig.Step(); // the file is still on its way
            Assert.True(rig.Scan.SetExtra(200, Hull(1)));
            rig.Step();
            Assert.Equal(0.48, rig.Scan.ExtraPlace(200).X, 6);
            Assert.True(rig.Scan.ExtraPulsesSince(200, out _));

            rig.Counts(rig.Frame, (2, 0, Place), (200, 2, Place));
            rig.Send(At(2, 0.4f), At(200, 0.64f));
            for (int i = 0; i < 15; i++) rig.Step();
            Assert.InRange(rig.Scan.ExtraPlace(200).X, 0.49, 0.51);
            Assert.True(rig.Scan.SetExtra(200, Hull(1)));
            rig.Step();
            Assert.InRange(rig.Scan.ExtraPlace(200).X, 0.49, 0.515);
            rig.Scan.SetScan(Parts, Sha);
            rig.Step();
            Assert.True(rig.Scan.ExtraPlace(200).Hidden);
            Assert.False(rig.Scan.SetExtra(2, Hull(1))); // one of the scan's own ids
        }

        [Fact]
        public void EasingAndPulsing_AllocateNothing()
        {
            var rig = new Rig();
            Assert.True(rig.Scan.SetExtra(200, Hull(1)));
            var parts = new[] { Told(200) };
            var counts = new WorldCorrection[2];
            WorldState world = rig.Side.World!;
            uint frame = rig.Frame;
            long now = rig.Now;
            byte counter = 0;
            rig.Scan.Update(world, now, Tps);
            void Turn()
            {
                now += 10;
                frame++;
                if (frame % 10 == 0)
                {
                    counter++;
                    counts[0] = new WorldCorrection(2, counter, Place, 0);
                    counts[1] = new WorldCorrection(200, counter, Place, 0);
                    world.ApplyCorrections(frame, counts);
                    world.ApplyExtraParts(parts);
                }

                float x = frame / 10 % 2 == 0 ? 0.4f : 0.44f;
                world.Apply(At(2, x), frame * 20L, frame);
                world.Apply(At(200, x), frame * 20L, frame);
                rig.Scan.Update(world, now, Tps);
            }

            Turn();
            Teleop.Core.Tests.TestSupport.AllocationAssert.Zero(Turn, iterations: 1000);
        }
    }
}
