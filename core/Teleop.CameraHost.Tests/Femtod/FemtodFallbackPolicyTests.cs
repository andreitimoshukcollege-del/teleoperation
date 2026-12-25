using Teleop.CameraHost.Femtod;

namespace Teleop.CameraHost.Tests.Femtod
{
    /// <summary>
    /// The V4L2 fallback handshake of docs/femtod-protocol.md §1 as <see cref="FemtodFallbackPolicy"/> decides it, on a
    /// clock the test moves: fall back only after the service has been silent past the timeout, never while it answers
    /// in any state, ask every 2 s while on V4L2, and return at the first answer.
    /// </summary>
    public sealed class FemtodFallbackPolicyTests
    {
        private const long Tps = 1000; // milliseconds
        private long _now = 1_000_000;

        private FemtodFallbackPolicy Make(bool canFallBack = true, double timeout = 10) =>
            new FemtodFallbackPolicy(() => _now, Tps, timeout, canFallBack);

        private void At(double seconds, long start) => _now = start + (long)(seconds * Tps);

        [Fact]
        public void StartsOnTheTap_AndAsksNothingWhileFramesFlow()
        {
            long t0 = _now;
            FemtodFallbackPolicy p = Make();
            Assert.Equal(FemtodSourceKind.Tap, p.Source);
            Assert.False(p.IsStatusDue());
            for (double t = 0.033; t < 60; t += 0.033)
            {
                At(t, t0);
                p.OnTapFrame();
                Assert.False(p.IsStatusDue());
            }

            Assert.Equal(FemtodSourceKind.Tap, p.Source);
        }

        [Fact]
        public void ASilentTapAsksStatusAfter2s_ThenEvery2s()
        {
            long t0 = _now;
            FemtodFallbackPolicy p = Make();
            At(1.99, t0);
            Assert.False(p.IsStatusDue());
            At(2.0, t0);
            Assert.True(p.IsStatusDue());
            Assert.Equal(FemtodTransition.None, p.OnStatus(false));
            At(3.9, t0);
            Assert.False(p.IsStatusDue());
            At(4.0, t0);
            Assert.True(p.IsStatusDue());
        }

        [Fact]
        public void FallsBackOnlyOnAFailedStatusPastTheTimeout()
        {
            long t0 = _now;
            FemtodFallbackPolicy p = Make();
            foreach (double t in new[] { 2.0, 4.0, 6.0, 8.0, 10.0 })
            {
                At(t, t0);
                Assert.True(p.IsStatusDue());
                // Exactly 10 s is not "longer than" 10 s.
                Assert.Equal(FemtodTransition.None, p.OnStatus(false));
                Assert.Equal(FemtodSourceKind.Tap, p.Source);
            }

            At(11.0, t0);
            Assert.False(p.IsStatusDue());
            At(12.0, t0);
            Assert.True(p.IsStatusDue());
            Assert.Equal(FemtodTransition.FallBackToV4l2, p.OnStatus(false));
            Assert.Equal(FemtodSourceKind.V4l2, p.Source);
        }

        [Fact]
        public void TheTimeoutCountsFromTheLastTapFrame()
        {
            long t0 = _now;
            FemtodFallbackPolicy p = Make();
            At(30, t0);
            p.OnTapFrame();
            // The service died right after that frame.
            At(39, t0);
            Assert.Equal(FemtodTransition.None, p.OnStatus(false));
            At(40.5, t0);
            Assert.Equal(FemtodTransition.FallBackToV4l2, p.OnStatus(false));
        }

        [Theory]
        [InlineData("missing")]
        [InlineData("busy")]
        [InlineData("opening")]
        [InlineData("ok:false")]
        public void AServiceThatAnswersInAnyStateIsNeverAReasonForV4l2(string state)
        {
            _ = state; // The policy sees only "answered": what the service said is the log's business.
            long t0 = _now;
            FemtodFallbackPolicy p = Make();
            for (double t = 2; t < 120; t += 2)
            {
                At(t, t0);
                Assert.True(p.IsStatusDue());
                Assert.Equal(FemtodTransition.None, p.OnStatus(true));
                Assert.Equal(FemtodSourceKind.Tap, p.Source);
            }
        }

        [Fact]
        public void OneAnswerInsideTheTimeoutRestartsIt()
        {
            long t0 = _now;
            FemtodFallbackPolicy p = Make();
            At(8, t0);
            Assert.Equal(FemtodTransition.None, p.OnStatus(true));
            At(17, t0);
            Assert.Equal(FemtodTransition.None, p.OnStatus(false));
            At(18.5, t0);
            Assert.Equal(FemtodTransition.FallBackToV4l2, p.OnStatus(false));
        }

        [Fact]
        public void OnV4l2_AsksEvery2s_EvenWhileV4l2FramesFlow_AndReturnsAtTheFirstAnswer()
        {
            long t0 = _now;
            FemtodFallbackPolicy p = Make();
            At(12, t0);
            Assert.Equal(FemtodTransition.FallBackToV4l2, p.OnStatus(false));
            At(13, t0);
            // A V4L2 frame is not the service: it changes nothing.
            p.OnTapFrame();
            Assert.False(p.IsStatusDue());
            At(14, t0);
            Assert.True(p.IsStatusDue());
            Assert.Equal(FemtodTransition.None, p.OnStatus(false));
            Assert.Equal(FemtodSourceKind.V4l2, p.Source);
            At(16, t0);
            Assert.True(p.IsStatusDue());
            Assert.Equal(FemtodTransition.ReturnToTap, p.OnStatus(true));
            Assert.Equal(FemtodSourceKind.Tap, p.Source);

            // Back on the tap, the silence counts from the answer.
            At(17.9, t0);
            Assert.False(p.IsStatusDue());
            At(18, t0);
            Assert.True(p.IsStatusDue());
            At(26, t0);
            Assert.Equal(FemtodTransition.None, p.OnStatus(false));
            At(26.1, t0);
            Assert.Equal(FemtodTransition.FallBackToV4l2, p.OnStatus(false));
        }

        [Fact]
        public void WithoutAFallbackDevice_StaysOnTheTapForever()
        {
            long t0 = _now;
            FemtodFallbackPolicy p = Make(canFallBack: false);
            for (double t = 2; t < 600; t += 2)
            {
                At(t, t0);
                Assert.Equal(FemtodTransition.None, p.OnStatus(false));
            }

            Assert.Equal(FemtodSourceKind.Tap, p.Source);
            Assert.True(p.SilentPastTimeout);
        }

        [Fact]
        public void TheTimeoutIsConfigurable()
        {
            long t0 = _now;
            FemtodFallbackPolicy p = Make(timeout: 3);
            At(2, t0);
            Assert.Equal(FemtodTransition.None, p.OnStatus(false));
            At(4, t0);
            Assert.Equal(FemtodTransition.FallBackToV4l2, p.OnStatus(false));
        }

        [Fact]
        public void ANonPositiveTimeoutIsRefused()
        {
            Assert.Throws<ArgumentOutOfRangeException>(() => Make(timeout: 0));
        }
    }
}
