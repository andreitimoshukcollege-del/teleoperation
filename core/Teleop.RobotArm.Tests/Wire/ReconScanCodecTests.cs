using Teleop.RobotArm.Operator;
using Teleop.RobotArm.Wire;

namespace Teleop.RobotArm.Tests.Wire
{
    /// <summary>The scene scan's control on the joint port (docs/recon-scan-delivery.md sections 2 and 3).</summary>
    public class ReconScanCodecTests
    {
        internal static ReconStatus Sample()
        {
            var s = new ReconStatus
            {
                State = ReconState.Building,
                Reason = ReconReason.None,
                Outcome = ReconOutcome.Accepted,
                Flags = ReconFlags.VideoInterrupted | ReconFlags.PipelineListening | ReconFlags.CalibrationReady,
                ElapsedSeconds = 41,
                EtaSeconds = 77,
                Sequence = 9,
                ScanPort = 6006,
                ScanBytes = 3_456_789,
                ChunkCount = ReconScanCodec.ChunkCountFor(3_456_789),
                CapturedUtcMs = 1_797_000_000_123,
                BuiltUtcMs = 1_797_000_090_456,
            };
            var sha = new byte[32];
            for (int i = 0; i < 32; i++) sha[i] = (byte)(i * 7 + 1);
            s.SetSha256(sha);
            s.SetChangedParts(new[] { 3, 0, 254 });
            s.SetScanId("20261215T231702Z-scan-sweep");
            s.SetText("Building the scene (step 3 of 4)");
            return s;
        }

        [Fact]
        public void AStatus_Is192Bytes_AndRoundTrips()
        {
            ReconStatus s = Sample();
            var b = new byte[ReconScanCodec.StatusBytes];
            Assert.True(ReconScanCodec.TryEncodeStatus(s, 123_456_789L, b, out int n));
            Assert.Equal(192, n);
            Assert.Equal((byte)0x8F, b[0]);
            Assert.Equal((byte)1, b[1]);

            var back = new ReconStatus();
            Assert.True(ReconScanCodec.TryDecodeStatus(b, back, out long sent));
            Assert.Equal(123_456_789L, sent);
            Assert.True(s.SameAs(back));
            Assert.Equal("20261215T231702Z-scan-sweep", back.ScanId);
            Assert.Equal("Building the scene (step 3 of 4)", back.Text);
            Assert.Equal(new byte[] { 3, 0, 254, 0xFF }, back.ChangedParts.ToArray());
            Assert.Equal(3001u, back.ChunkCount);
            Assert.True(back.HasOffer);
            // The chunk wire's key: the first 8 bytes of the sha256, little-endian.
            Assert.Equal(BitConverter.ToUInt64(s.Sha256.Slice(0, 8).ToArray(), 0), back.Key);
        }

        [Fact]
        public void TheOffsets_AreThoseOfTheProtocol()
        {
            ReconStatus s = Sample();
            var b = new byte[ReconScanCodec.StatusBytes];
            Assert.True(ReconScanCodec.TryEncodeStatus(s, 0x0102030405060708L, b, out _));
            Assert.Equal((byte)ReconState.Building, b[2]);
            Assert.Equal((byte)ReconOutcome.Accepted, b[4]);
            Assert.Equal((ushort)s.Flags, BitConverter.ToUInt16(b, 6));
            Assert.Equal((ushort)41, BitConverter.ToUInt16(b, 8));
            Assert.Equal((ushort)77, BitConverter.ToUInt16(b, 10));
            Assert.Equal(9u, BitConverter.ToUInt32(b, 12));
            Assert.Equal(0x0102030405060708L, BitConverter.ToInt64(b, 16));
            Assert.Equal((ushort)6006, BitConverter.ToUInt16(b, 24));
            Assert.Equal(3_456_789u, BitConverter.ToUInt32(b, 28));
            Assert.Equal((byte)1, b[36]);
            Assert.Equal(1_797_000_000_123L, BitConverter.ToInt64(b, 68));
            Assert.Equal(1_797_000_090_456L, BitConverter.ToInt64(b, 76));
            Assert.Equal((byte)3, b[84]);
            Assert.Equal((byte)27, b[88]);
            Assert.Equal((byte)'2', b[89]);
            Assert.Equal((byte)32, b[129]);
            Assert.Equal((byte)'B', b[130]);
            Assert.Equal(0, b[191]);
        }

        [Fact]
        public void TextAndId_AreClippedAndMadePrintable()
        {
            var s = new ReconStatus();
            s.SetText(new string((char)120, 80));
            Assert.Equal(62, s.TextLength);
            s.SetText("café\n");
            Assert.Equal("caf??", s.Text);
            s.SetScanId(new string('a', 41));
            Assert.Equal(40, s.ScanIdLength);
            s.SetChangedParts(new[] { -1, 255, 1, 2, 3, 4, 5 });
            Assert.Equal(new byte[] { 1, 2, 3, 4 }, s.ChangedParts.ToArray());
            s.SetChangedParts(ReadOnlySpan<int>.Empty);
            Assert.Equal(new byte[] { 0xFF, 0xFF, 0xFF, 0xFF }, s.ChangedParts.ToArray());
            Assert.Throws<ArgumentException>(() => s.SetSha256(new byte[31]));
        }

        [Fact]
        public void ABadStatus_IsRefused_AndLeavesTheTargetAsItWas()
        {
            var b = new byte[ReconScanCodec.StatusBytes];
            Assert.True(ReconScanCodec.TryEncodeStatus(Sample(), 1, b, out _));
            var target = new ReconStatus { State = ReconState.Idle };
            target.SetText("before");

            foreach ((int at, byte value) in new[] { (0, (byte)0x8E), (1, (byte)2), (2, (byte)0), (2, (byte)11), (88, (byte)41), (129, (byte)63), (130, (byte)7), (89, (byte)0x80) })
            {
                byte[] bad = (byte[])b.Clone();
                bad[at] = value;
                Assert.False(ReconScanCodec.TryDecodeStatus(bad, target, out _), $"byte {at} = {value}");
            }

            Assert.False(ReconScanCodec.TryDecodeStatus(b.AsSpan(0, 191), target, out _));
            var longer = new byte[193];
            b.CopyTo(longer, 0);
            Assert.False(ReconScanCodec.TryDecodeStatus(longer, target, out _));
            Assert.Equal(ReconState.Idle, target.State);
            Assert.Equal("before", target.Text);

            Assert.False(ReconScanCodec.TryEncodeStatus(new ReconStatus { State = 0 }, 0, b, out _));
            Assert.False(ReconScanCodec.TryEncodeStatus(Sample(), 0, new byte[191], out _));
        }

        [Fact]
        public void ARequest_RoundTrips_AndAnUnknownOpStillDecodes_SoTheHostCanRefuseIt()
        {
            var b = new byte[ReconScanCodec.RequestBytes];
            Assert.True(ReconScanCodec.TryEncodeRequest(ReconOp.AutoRescanOn, 42, 987_654_321L, b, out int n));
            Assert.Equal(16, n);
            Assert.Equal(new byte[] { 0x90, 1, 3, 0, 42, 0, 0, 0 }, b.AsSpan(0, 8).ToArray());
            Assert.True(ReconScanCodec.TryDecodeRequest(b, out ReconOp op, out uint seq, out long ticks));
            Assert.Equal((ReconOp.AutoRescanOn, 42u, 987_654_321L), (op, seq, ticks));

            Assert.False(ReconScanCodec.TryEncodeRequest(ReconOp.Rescan, 0, 0, b, out _)); // 0 is "none"
            Assert.False(ReconScanCodec.TryEncodeRequest((ReconOp)4, 1, 0, b, out _));

            byte[] unknown = (byte[])b.Clone();
            unknown[2] = 77;
            Assert.True(ReconScanCodec.TryDecodeRequest(unknown, out op, out _, out _));
            Assert.False(ReconScanCodec.IsKnownOp(op));

            byte[] bad = (byte[])b.Clone();
            bad[1] = 2;
            Assert.False(ReconScanCodec.TryDecodeRequest(bad, out _, out _, out _));
            bad = (byte[])b.Clone();
            bad[4] = 0;
            Assert.False(ReconScanCodec.TryDecodeRequest(bad, out _, out _, out _));
            Assert.False(ReconScanCodec.TryDecodeRequest(b.AsSpan(0, 15), out _, out _, out _));
        }

        [Fact]
        public void TheHeadsetsState_CountsEveryStatus_AndMovesItsRevisionOnlyOnAChange()
        {
            var state = new ReconScanState();
            var b = new byte[ReconScanCodec.StatusBytes];
            ReconStatus s = Sample();
            ReconScanCodec.TryEncodeStatus(s, 10, b, out _);
            Assert.False(state.HasStatus);
            Assert.True(state.Apply(b, 100));
            Assert.True(state.Apply(b, 200));
            Assert.Equal((2, 1), (state.Received, state.Revision));
            s.EtaSeconds = 70;
            ReconScanCodec.TryEncodeStatus(s, 20, b, out _);
            Assert.True(state.Apply(b, 300));
            Assert.Equal((3, 2, 300L, 20L), (state.Received, state.Revision, state.LastArrivalTicks, state.RobotSendTicks));
            Assert.Equal((ushort)70, state.Status.EtaSeconds);
            Assert.False(state.Apply(new byte[] { 0x8F, 1 }, 400));
            Assert.Equal(3, state.Received);
            Assert.True(state.IsFresh(300 + 3 * 10, 10));
            Assert.False(state.IsFresh(300 + 3 * 10 + 1, 10));
        }

        // A robot not heard in the middle of its sweep may still be moving: no command for 30 s more than the 3 s a status is fresh.
        [Fact]
        public void ASweepIsBelievedFor30SecondsAfterTheLastFreshStatus()
        {
            const long second = 10;
            var state = new ReconScanState();
            var b = new byte[ReconScanCodec.StatusBytes];
            void Status(bool sweeps, long at)
            {
                ReconStatus s = Sample();
                s.Flags = sweeps ? s.Flags | ReconFlags.ArmMoves : s.Flags & ~ReconFlags.ArmMoves;
                ReconScanCodec.TryEncodeStatus(s, at, b, out _);
                Assert.True(state.Apply(b, at));
            }

            Assert.False(state.ArmMaySweep(0, second)); // never heard
            Status(true, 1000);
            int ended = 0;
            bool was = true;
            for (long now = 1000; now <= 1000 + 60 * second; now++)
            {
                bool may = state.ArmMaySweep(now, second);
                Assert.Equal(now <= 1000 + 33 * second, may);
                if (was && !may) ended++;
                was = may;
            }

            Assert.Equal(1, ended);
            Status(true, 2000);
            Assert.True(state.ArmMaySweep(2000, second));
            Status(false, 2010); // heard again, and it holds still: at once
            Assert.False(state.ArmMaySweep(2010, second));
            Assert.False(state.ArmMaySweep(2000 + 20 * second, second));
        }

        [Fact]
        public void TheNewTags_AreRefusedByEveryOtherJointPortDecoder()
        {
            // An older headset or tool on the joint port ignores what it does not know (docs/recon-scan-delivery.md section 7).
            var datagrams = new List<byte[]>();
            var b = new byte[ReconScanCodec.StatusBytes];
            ReconScanCodec.TryEncodeStatus(Sample(), 1, b, out _);
            datagrams.Add(b);
            var r = new byte[ReconScanCodec.RequestBytes];
            ReconScanCodec.TryEncodeRequest(ReconOp.Rescan, 1, 1, r, out _);
            datagrams.Add(r);
            var f = new byte[ReconChunkCodec.FetchBytes];
            ReconChunkCodec.TryEncodeFetch(1, 0, 1, f, out _);
            datagrams.Add(f);
            var c = new byte[ReconChunkCodec.MaxDatagramBytes];
            ReconChunkCodec.TryEncodeChunk(1, new byte[100], 0, c, out int cn);
            datagrams.Add(c.AsSpan(0, cn).ToArray());
            var g = new byte[ReconChunkCodec.GoneBytes];
            ReconChunkCodec.TryEncodeGone(1, g, out _);
            datagrams.Add(g);
            var o = new byte[JointObserverCodec.ObserveBytes];
            JointObserverCodec.TryEncodeObserve(10, 1, 10_000_000, o, out _);
            datagrams.Add(o);
            var x = new byte[JointObserverCodec.RefuseBytes];
            JointObserverCodec.TryEncodeRefuse(ObserverRefusal.Displaced, x, out _);
            datagrams.Add(x);

            var joints = new Teleop.Core.Types.JointSample[64];
            var targets = new JointTarget[64];
            var poses = new Teleop.RobotArm.World.ObjectPose[64];
            var sha = new byte[32];
            var ids = new byte[64];
            var scales = new float[64];
            foreach (byte[] d in datagrams)
            {
                Assert.False(JointStateCodec.TryDecode(d, out _, out _, out _, out _, out _, out _, joints, out _));
                Assert.False(JointStateCodec.TryDecodeSubscribe(d, out _, out _));
                Assert.False(JointCommandCodec.TryDecode(d, out _, out _, targets, out _));
                Assert.False(ArmPowerCodec.TryDecodeRequest(d, out _, out _, out _, out _, out _));
                Assert.False(ArmPowerCodec.TryDecodeStatus(d, out _, out _, out _, out _, out _, out _));
                Assert.False(RecordCodec.TryDecodeRequest(d, out _, out _, out _, out _, out _));
                Assert.False(RecordCodec.TryDecodeStatus(d, out _, out _));
                Assert.False(RecordCodec.TryDecodeListHeader(d, out _, out _, out _, out _));
                Assert.False(WorldCodec.TryDecodeEdit(d, out _, out _, out _, out _));
                Assert.False(WorldCodec.TryDecodeFrame(d, out _, out _, out _, out _, poses, out _));
                Assert.False(WorldCodec.TryDecodeStatus(d, out _, sha, out _));
                Assert.False(WorldCodec.TryDecodeSizes(d, out _, ids, scales, out _));
                Assert.False(TrainingTaskCodec.TryDecode(d, out _, out _, out _));
                Assert.False(ScriptEventCodec.TryDecode(d, out _, out _, out _));
                Assert.False(ScriptMoveCodec.TryDecode(d, out _, out _, out _));
                Assert.False(ReplayCodec.TryDecode(d, out _, out _, out _));
                Assert.False(HeadsetConditionsCodec.TryDecode(d, out _, out _, out _));
            }
        }
    }
}
