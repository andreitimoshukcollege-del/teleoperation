using System;

namespace Teleop.RobotHost.Recon
{
    /// <summary>
    /// A token bucket in bytes for the scan port (docs/recon-scan-delivery.md section 4): refills at the rate in force, holds at most
    /// <see cref="BurstBytes"/>. The rate is given at each call, so the busy rate takes effect at once. Pure: time is passed in.
    /// </summary>
    public sealed class ReconRateLimiter
    {
        private readonly long _ticksPerSecond;
        private double _tokens;
        private long _lastTicks = long.MinValue;

        public ReconRateLimiter(long ticksPerSecond, int burstBytes = 16 * 1024)
        {
            if (ticksPerSecond <= 0) throw new ArgumentOutOfRangeException(nameof(ticksPerSecond));
            if (burstBytes <= 0) throw new ArgumentOutOfRangeException(nameof(burstBytes));
            _ticksPerSecond = ticksPerSecond;
            BurstBytes = burstBytes;
            _tokens = burstBytes;
        }

        public int BurstBytes { get; }

        /// <summary>
        /// Takes <paramref name="bytes"/> when the bucket holds them and returns 0; otherwise takes nothing and returns how many ticks to
        /// wait before they will be there at <paramref name="bytesPerSecond"/>.
        /// </summary>
        public long TryTake(long nowTicks, int bytes, double bytesPerSecond)
        {
            if (!(bytesPerSecond > 0)) throw new ArgumentOutOfRangeException(nameof(bytesPerSecond));
            if (_lastTicks != long.MinValue && nowTicks > _lastTicks)
            {
                _tokens = Math.Min(BurstBytes, _tokens + (nowTicks - _lastTicks) * bytesPerSecond / _ticksPerSecond);
            }

            if (_lastTicks == long.MinValue || nowTicks > _lastTicks) _lastTicks = nowTicks;
            double need = Math.Min(bytes, BurstBytes);
            if (_tokens >= need)
            {
                _tokens -= need;
                return 0;
            }

            return Math.Max(1, (long)Math.Ceiling((need - _tokens) * _ticksPerSecond / bytesPerSecond));
        }
    }
}
