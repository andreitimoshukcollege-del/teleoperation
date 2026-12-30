using Teleop.Core.Contracts;
using Teleop.Core.Prediction;
using Teleop.Core.Time;
using Teleop.Core.Types;
using Teleop.RobotArm.Operator;
using Teleop.RobotArm.Tests.Wire;
using Teleop.RobotArm.Types;
using Teleop.RobotArm.Wire;

namespace Teleop.RobotArm.Tests.Operator
{
    /// <summary>The scene scan's status and requests on the joint port (docs/recon-scan-delivery.md sections 2, 3 and 7).</summary>
    public class ReconSideChannelTests
    {
        private const long Tps = 10_000_000;

        private sealed class FakeSocket : ITransport
        {
            public readonly List<byte[]> Sent = new List<byte[]>();
            public readonly Queue<(byte[] Bytes, long Arrival)> Incoming = new Queue<(byte[], long)>();

            public int MaxPayloadBytes => JointDatagram.MaxBytes;

            public void Reset()
            {
            }

            public bool Send(ReadOnlySpan<byte> payload, long nowTicks)
            {
                Sent.Add(payload.ToArray());
                return true;
            }

            public bool TryReceive(long nowTicks, Span<byte> destination, out int byteCount, out long arrivalTicks)
            {
                byteCount = 0;
                arrivalTicks = 0;
                if (Incoming.Count == 0 || Incoming.Peek().Arrival > nowTicks) return false;
                (byte[] bytes, long arrival) = Incoming.Dequeue();
                bytes.CopyTo(destination);
                byteCount = bytes.Length;
                arrivalTicks = arrival;
                return true;
            }
        }

        private static byte[] Status(ReconState state, ReconOutcome outcome, uint sequence)
        {
            ReconStatus s = ReconScanCodecTests.Sample();
            s.State = state;
            s.Outcome = outcome;
            s.Sequence = sequence;
            var b = new byte[ReconScanCodec.StatusBytes];
            Assert.True(ReconScanCodec.TryEncodeStatus(s, 0, b, out _));
            return b;
        }

        private static void Pump(JointPortSideChannels side, FakeSocket socket, long now)
        {
            side.SendDue(now);
            var buffer = new byte[JointDatagram.MaxBytes];
            while (socket.TryReceive(now, buffer, out int n, out long arrival)) side.TryHandle(buffer.AsSpan(0, n), arrival, 0);
        }

        [Fact]
        public void TheStatus_AppliesWithoutAWorld()
        {
            var socket = new FakeSocket();
            var side = new JointPortSideChannels(socket, new ManualClock(Tps), null);
            Assert.True(side.TryHandle(Status(ReconState.Delivered, ReconOutcome.None, 0), 5, 0));
            Assert.True(side.Scan.HasStatus);
            Assert.Equal(ReconState.Delivered, side.Scan.Status.State);
            Assert.Equal(5, side.Scan.LastArrivalTicks);
        }

        [Fact]
        public void ARescan_WaitsForAStatus_IsResentUntilEchoed_AndAnAutoRequestTimesOutAfter2s()
        {
            var socket = new FakeSocket();
            var side = new JointPortSideChannels(socket, new ManualClock(Tps), null);
            Assert.False(side.RequestRescan(0)); // nothing heard yet
            side.TryHandle(Status(ReconState.Delivered, ReconOutcome.None, 0), 0, 0);

            Assert.True(side.RequestRescan(0));
            Assert.False(side.RequestAutoRescan(true, 0)); // one at a time
            for (long t = 0; t < Tps; t += Tps / 100) Pump(side, socket, t);
            var sent = socket.Sent.Where(b => b[0] == ReconScanCodec.RequestTag).ToList();
            Assert.InRange(sent.Count, 4, 5); // every 0.25 s
            Assert.True(ReconScanCodec.TryDecodeRequest(sent[0], out ReconOp op, out uint seq, out _));
            Assert.Equal((ReconOp.Rescan, 1u), (op, seq));
            Assert.All(sent, b => Assert.Equal(sent[0].AsSpan(0, 8).ToArray(), b.AsSpan(0, 8).ToArray()));

            socket.Incoming.Enqueue((Status(ReconState.Scanning, ReconOutcome.Accepted, seq), Tps));
            Pump(side, socket, Tps);
            Pump(side, socket, Tps + 1);
            Assert.False(side.ReconRequestPending);
            Assert.Equal(ReconOutcome.Accepted, side.Scan.Status.Outcome);
            Assert.Equal(0u, side.ReconRequestTimedOut);

            Assert.True(side.RequestAutoRescan(false, 2 * Tps));
            for (long t = 2 * Tps; t <= 4 * Tps + Tps / 10; t += Tps / 100) Pump(side, socket, t);
            Assert.False(side.ReconRequestPending);
            Assert.Equal(seq + 1, side.ReconRequestTimedOut);
            Assert.True(ReconScanCodec.TryDecodeRequest(socket.Sent.Last(b => b[0] == ReconScanCodec.RequestTag), out op, out _, out _));
            Assert.Equal(ReconOp.AutoRescanOff, op);
        }

        [Fact]
        public void StatusesArrivingAndRequestsGoing_AllocateNothing()
        {
            var socket = new FakeSocket();
            var side = new JointPortSideChannels(socket, new ManualClock(Tps), null);
            byte[] status = Status(ReconState.Building, ReconOutcome.None, 0);
            side.TryHandle(status, 0, 0);
            side.RequestRescan(0);
            long t = 0;
            Teleop.Core.Tests.TestSupport.AllocationAssert.Zero(() =>
            {
                t++;
                side.TryHandle(status, t, 0);
            }, iterations: 1000);
        }

        /// <summary>
        /// docs/recon-scan-delivery.md section 7: a headset that predates the scan wire must lose no joint frame to it. The joint link's
        /// decoder refuses the new tags by their first byte, so a 0x8F between frames is dropped whichever side-channel build reads it.
        /// </summary>
        [Fact]
        public void StatusesInterleavedWithJointFrames_LoseNoFrame()
        {
            SerialChainProfile profile = Kinematics.SerialChainKinematicsTests.LoadFr3Duo();
            var socket = new FakeSocket();
            var clock = new ManualClock(Tps);
            var sync = new ClockSyncConfig(historyCapacity: 32, smoothingAlpha: 0.2f, maxAcceptableRttTicks: Tps, outlierRttMultiple: 4.0, minSamplesBeforeTrusted: 3);
            JointPredictorConfig config = SerialChainJointLink.PredictorConfig(profile, Tps, maxHorizonMs: 300, modelSpeedRadPerSec: 2.5f);
            var link = new SerialChainJointLink(socket, clock, profile, sync, new[] { new JointPredictorPreset("hold-last", "hold-last", config) }, 0,
                OperatorClientKind.Headset, null);

            var joints = new List<JointSample>();
            foreach (ChainArm arm in profile.Arms)
            {
                foreach (ChainJoint j in arm.Joints) joints.Add(new JointSample(j.MotorId, 0.1f, true));
                if (arm.HasGripper) joints.Add(new JointSample(arm.Gripper.MotorId, 0.5f, true));
            }

            byte[] status = Status(ReconState.Building, ReconOutcome.None, 0);
            var frame = new byte[JointDatagram.MaxBytes];
            int frames = 0;
            for (int ms = 0; ms < 2000; ms += 20)
            {
                long now = ms * Tps / 1000;
                clock.SetTicks(now);
                Assert.True(JointStateCodec.TryEncode((uint)(ms / 20 + 1), now, now, 0, now, Tps, joints.ToArray(), frame, out int n));
                socket.Incoming.Enqueue((frame.AsSpan(0, n).ToArray(), now));
                frames++;
                if (ms % 100 == 0) socket.Incoming.Enqueue((status, now));
                // An unknown future tag in the same range is dropped too.
                if (ms % 200 == 0) socket.Incoming.Enqueue((new byte[] { 0x9F, 1, 0, 0 }, now));
                // So are the live scan's corrections (0x94), until the headset eases them.
                if (ms % 200 == 100) socket.Incoming.Enqueue((new byte[] { 0x94, 1, 1, 0, 5, 0, 0, 0, 3, 1, 0, 0 }, now));
                link.Tick(now);
            }

            Assert.Equal(frames, link.FramesReceived);
            Assert.Equal(20, link.Side.Scan.Received);
        }
    }
}
