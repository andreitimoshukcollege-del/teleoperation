using System.Diagnostics;
using System.Net;
using System.Net.Sockets;
using Teleop.Core.Types;
using Teleop.RobotArm.Wire;
using Teleop.RobotHost.Recon;

namespace Teleop.RobotHost.Tests.Recon
{
    /// <summary>The joint-state observer (ADR 0018 amendment, docs/recon-scan-delivery.md section 5): one slot, rate-limited, lapsing.</summary>
    public sealed class JointObserverTests
    {
        private const long Tps = 1000;
        private static readonly EndPoint A = new IPEndPoint(IPAddress.Parse("10.0.0.5"), 40000);
        private static readonly EndPoint B = new IPEndPoint(IPAddress.Parse("10.0.0.6"), 40001);

        private static byte[] Observe(int rate, long ticks, byte version = JointObserverCodec.Version)
        {
            var buf = new byte[JointObserverCodec.ObserveBytes];
            Assert.True(JointObserverCodec.TryEncodeObserve(version, rate, ticks, 1_000_000, buf, out _));
            return buf;
        }

        private static int Joints(JointSample[] into)
        {
            into[0] = new JointSample(1, 0.5f, true);
            into[1] = new JointSample(2, -0.25f, true);
            return 2;
        }

        [Fact]
        public void AKeepalive_TakesTheSlot_AndFramesComeAtItsRate_EchoingItsTicks()
        {
            var slot = new JointObserverSlot(Tps);
            Assert.Equal(ObserverKeepaliveResult.Accepted, slot.Handle(Observe(5, 777), A, 1000, out EndPoint? displaced));
            Assert.Null(displaced);
            Assert.Equal(5, slot.RateHz);
            var buf = new byte[JointDatagram.MaxBytes];
            Assert.True(slot.TryBuildFrame(1000, Joints, 990, buf, out int n));
            var joints = new JointSample[JointStateCodec.MaxJointsPerMessage];
            Assert.True(JointStateCodec.TryDecode(buf.AsSpan(0, n), out uint seq, out long send, out long sensed, out long echoOp, out long echoRecv,
                out long tps, joints, out int count));
            Assert.Equal(0u, seq);
            Assert.Equal(1000, send);
            Assert.Equal(990, sensed);
            Assert.Equal(777, echoOp);
            Assert.Equal(1000, echoRecv);
            Assert.Equal(Tps, tps);
            Assert.Equal(2, count);
            Assert.Equal(-0.25f, joints[1].Value);

            Assert.False(slot.TryBuildFrame(1199, Joints, 990, buf, out _));
            Assert.True(slot.TryBuildFrame(1200, Joints, 990, buf, out _));
        }

        [Fact]
        public void TheRate_IsClampedToTenHertz()
        {
            var slot = new JointObserverSlot(Tps);
            slot.Handle(Observe(50, 0), A, 0, out _);
            Assert.Equal(JointObserverCodec.MaxRateHz, slot.RateHz);
            var buf = new byte[JointDatagram.MaxBytes];
            int frames = 0;
            for (long t = 0; t < 1000; t++) if (slot.TryBuildFrame(t, Joints, 0, buf, out _)) frames++;
            Assert.Equal(10, frames);
        }

        [Fact]
        public void WithoutKeepalives_TheSlotLapsesAfterThreeSeconds()
        {
            var slot = new JointObserverSlot(Tps);
            slot.Handle(Observe(10, 0), A, 0, out _);
            Assert.True(slot.IsActive(3000));
            Assert.False(slot.IsActive(3001));
            Assert.False(slot.TryBuildFrame(3001, Joints, 0, new byte[JointDatagram.MaxBytes], out _));
        }

        [Fact]
        public void ANewObserver_DisplacesAnActiveOne_ButNotALapsedOne()
        {
            var slot = new JointObserverSlot(Tps);
            slot.Handle(Observe(10, 0), A, 0, out _);
            Assert.Equal(ObserverKeepaliveResult.Accepted, slot.Handle(Observe(10, 0), B, 1000, out EndPoint? displaced));
            Assert.Equal(A, displaced);
            Assert.Equal(B, slot.Observer);
            slot.Handle(Observe(10, 0), B, 1500, out displaced);
            Assert.Null(displaced);
            slot.Handle(Observe(10, 0), A, 9000, out displaced);
            Assert.Null(displaced);
        }

        [Fact]
        public void AnotherVersion_IsRefused_AndAnythingElse_IsNotAKeepalive()
        {
            var slot = new JointObserverSlot(Tps);
            Assert.Equal(ObserverKeepaliveResult.RefuseVersion, slot.Handle(Observe(10, 0, version: 2), A, 0, out _));
            Assert.Null(slot.Observer);
            Assert.Equal(ObserverKeepaliveResult.NotKeepalive, slot.Handle(new byte[] { 0x01, 0, 0 }, A, 0, out _));
        }

        [Fact]
        public void ThePort_StreamsToTheObserver_AndSendsRefusals()
        {
            using var port = new JointObserverPort(0, Stopwatch.Frequency);
            using var a = new Socket(AddressFamily.InterNetwork, SocketType.Dgram, ProtocolType.Udp) { ReceiveTimeout = 2000 };
            using var b = new Socket(AddressFamily.InterNetwork, SocketType.Dgram, ProtocolType.Udp) { ReceiveTimeout = 2000 };
            a.Bind(new IPEndPoint(IPAddress.Loopback, 0));
            b.Bind(new IPEndPoint(IPAddress.Loopback, 0));
            var to = new IPEndPoint(IPAddress.Loopback, port.Port);
            var buf = new byte[JointDatagram.MaxBytes];

            a.SendTo(Observe(10, 42), to);
            PollUntil(port, () => port.FramesSent >= 1);
            int n = a.Receive(buf);
            var joints = new JointSample[JointStateCodec.MaxJointsPerMessage];
            Assert.True(JointStateCodec.TryDecode(buf.AsSpan(0, n), out _, out _, out _, out long echo, out _, out _, joints, out int count));
            Assert.Equal(42, echo);
            Assert.Equal(2, count);
            Assert.NotNull(port.Describe(Stopwatch.GetTimestamp()));

            b.SendTo(Observe(10, 0, version: 9), to);
            PollUntil(port, () => b.Available > 0);
            n = b.Receive(buf);
            Assert.True(JointObserverCodec.TryDecodeRefuse(buf.AsSpan(0, n), out byte hostVersion, out ObserverRefusal why));
            Assert.Equal(JointObserverCodec.Version, hostVersion);
            Assert.Equal(ObserverRefusal.UnknownVersion, why);

            b.SendTo(Observe(10, 0), to);
            PollUntil(port, () => Refusal(a) == ObserverRefusal.Displaced);
        }

        private static ObserverRefusal? Refusal(Socket s)
        {
            var buf = new byte[JointDatagram.MaxBytes];
            while (s.Available > 0)
            {
                int n = s.Receive(buf);
                if (JointObserverCodec.TryDecodeRefuse(buf.AsSpan(0, n), out _, out ObserverRefusal why)) return why;
            }

            return null;
        }

        private static void PollUntil(JointObserverPort port, Func<bool> done)
        {
            var until = DateTime.UtcNow.AddSeconds(3);
            while (DateTime.UtcNow < until)
            {
                port.Poll(Stopwatch.GetTimestamp(), Joints, 0);
                if (done()) return;
                Thread.Sleep(5);
            }

            Assert.Fail("timed out");
        }
    }
}
