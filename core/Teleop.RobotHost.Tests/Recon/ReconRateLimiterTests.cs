using Teleop.RobotHost.Recon;

namespace Teleop.RobotHost.Tests.Recon
{
    public sealed class ReconRateLimiterTests
    {
        private const long Tps = 1_000_000;

        [Fact]
        public void TheBurst_GoesAtOnce_ThenTheRateHolds()
        {
            var limiter = new ReconRateLimiter(Tps, burstBytes: 4000);
            Assert.Equal(0, limiter.TryTake(0, 2000, 1000));
            Assert.Equal(0, limiter.TryTake(0, 2000, 1000));
            long wait = limiter.TryTake(0, 1000, 1000);
            Assert.Equal(Tps, wait);
            Assert.Equal(Tps / 2, limiter.TryTake(Tps / 2, 1000, 1000));
            Assert.Equal(0, limiter.TryTake(Tps, 1000, 1000));
        }

        [Fact]
        public void IdleTime_RefillsNoMoreThanTheBurst()
        {
            var limiter = new ReconRateLimiter(Tps, burstBytes: 4000);
            Assert.Equal(0, limiter.TryTake(0, 4000, 1000));
            Assert.Equal(0, limiter.TryTake(100 * Tps, 4000, 1000));
            Assert.True(limiter.TryTake(100 * Tps, 1, 1000) > 0);
        }

        [Fact]
        public void OverAMeasuredSpan_TheRateIsWhatWasAsked()
        {
            var limiter = new ReconRateLimiter(Tps, burstBytes: 1200);
            long now = 0;
            long sent = 0;
            while (now < 10 * Tps)
            {
                long wait = limiter.TryTake(now, 1172, 250_000);
                if (wait == 0) sent += 1172;
                else now += wait;
            }

            Assert.InRange(sent, 2_480_000, 2_520_000);
        }

        [Fact]
        public void ADatagramOverTheBurst_IsStillSent_AtTheBurstsCost()
        {
            var limiter = new ReconRateLimiter(Tps, burstBytes: 1000);
            Assert.Equal(0, limiter.TryTake(0, 5000, 1000));
            Assert.Equal(Tps, limiter.TryTake(0, 5000, 1000));
        }
    }
}
