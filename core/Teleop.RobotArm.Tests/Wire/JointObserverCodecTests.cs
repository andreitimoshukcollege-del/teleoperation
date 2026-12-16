using Teleop.RobotArm.Wire;

namespace Teleop.RobotArm.Tests.Wire
{
    /// <summary>The joint stream's observer port (docs/adr/0018 amendment, docs/recon-scan-delivery.md section 5).</summary>
    public class JointObserverCodecTests
    {
        [Fact]
        public void AKeepalive_RoundTrips_WithItsRateClampedTo10Hz()
        {
            var b = new byte[JointObserverCodec.ObserveBytes];
            Assert.True(JointObserverCodec.TryEncodeObserve(5, 123L, 10_000_000L, b, out int n));
            Assert.Equal(20, n);
            Assert.True(JointObserverCodec.TryDecodeObserve(b, out byte version, out int rate, out long ticks, out long tps));
            Assert.Equal(((byte)1, 5, 123L, 10_000_000L), (version, rate, ticks, tps));

            Assert.True(JointObserverCodec.TryEncodeObserve(50, 1, 1, b, out _));
            Assert.True(JointObserverCodec.TryDecodeObserve(b, out _, out rate, out _, out _));
            Assert.Equal(10, rate);
            b[2] = 0;
            Assert.True(JointObserverCodec.TryDecodeObserve(b, out _, out rate, out _, out _));
            Assert.Equal(1, rate);

            Assert.False(JointObserverCodec.TryEncodeObserve(0, 1, 1, b, out _));
            Assert.False(JointObserverCodec.TryEncodeObserve(5, 1, 0, b, out _));
            Assert.False(JointObserverCodec.TryDecodeObserve(b.AsSpan(0, 19), out _, out _, out _, out _));
        }

        [Fact]
        public void AKeepaliveOfAnotherVersion_StillDecodes_SoTheHostCanRefuseIt()
        {
            var b = new byte[32];
            Assert.True(JointObserverCodec.TryEncodeObserve(2, 5, 1, 1, b, out _));
            Assert.True(JointObserverCodec.TryDecodeObserve(b, out byte version, out int rate, out _, out _));
            Assert.Equal((byte)2, version);
            Assert.Equal(0, rate); // fields are not read
            Assert.True(JointObserverCodec.TryDecodeObserve(b.AsSpan(0, 2), out version, out _, out _, out _));
            Assert.Equal((byte)2, version);
            Assert.False(JointObserverCodec.TryDecodeObserve(new byte[] { 0x95 }, out _, out _, out _, out _));
        }

        [Fact]
        public void ARefusal_RoundTrips()
        {
            var b = new byte[JointObserverCodec.RefuseBytes];
            Assert.True(JointObserverCodec.TryEncodeRefuse(ObserverRefusal.UnknownVersion, b, out int n));
            Assert.Equal(new byte[] { 0x96, 1, 1, 0 }, b);
            Assert.Equal(4, n);
            Assert.True(JointObserverCodec.TryDecodeRefuse(b, out byte hostVersion, out ObserverRefusal reason));
            Assert.Equal(((byte)1, ObserverRefusal.UnknownVersion), (hostVersion, reason));
            Assert.False(JointObserverCodec.TryDecodeRefuse(b.AsSpan(0, 3), out _, out _));
        }

        [Fact]
        public void AnObserverKeepalive_IsNotAJointSubscribe()
        {
            // An old host that got one on its joint port by mistake would not take it as a subscriber.
            var b = new byte[JointObserverCodec.ObserveBytes];
            JointObserverCodec.TryEncodeObserve(10, 1, 10_000_000, b, out _);
            Assert.False(JointStateCodec.TryDecodeSubscribe(b, out _, out _));
        }
    }
}
