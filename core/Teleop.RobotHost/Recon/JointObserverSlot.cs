using System;
using System.Net;
using Teleop.Core.Types;
using Teleop.RobotArm.Wire;

namespace Teleop.RobotHost.Recon
{
    /// <summary>What a datagram on the observer port turned out to be.</summary>
    public enum ObserverKeepaliveResult
    {
        /// <summary>Not a 0x95 keepalive: dropped.</summary>
        NotKeepalive,

        /// <summary>A keepalive of another version: answer 0x96 UnknownVersion.</summary>
        RefuseVersion,

        /// <summary>The slot's holder renewed, or a new holder took it (then the displaced one, if any, is reported).</summary>
        Accepted,
    }

    /// <summary>
    /// The joint-state observer's one slot (docs/adr/0018 amendment 2026-12-16, docs/recon-scan-delivery.md section 5): the newest
    /// keepalive's sender holds it; it lapses 3 s after the last keepalive. Frames go out at the observer's rate (1..10 Hz), echoing its
    /// ticks like the joint port's stream. Pure (no socket): <see cref="JointObserverPort"/> does the I/O.
    /// </summary>
    public sealed class JointObserverSlot
    {
        private readonly long _ticksPerSecond;
        private readonly long _timeoutTicks;
        private readonly JointSample[] _joints = new JointSample[JointStateCodec.MaxJointsPerMessage];
        private long _lastKeepaliveTicks = long.MinValue;
        private long _echoObserverTicks, _echoRecvTicks;
        private long _intervalTicks;
        private long _lastSendTicks = long.MinValue;
        private uint _sequence;

        public JointObserverSlot(long ticksPerSecond, double timeoutSeconds = 3.0)
        {
            if (ticksPerSecond <= 0) throw new ArgumentOutOfRangeException(nameof(ticksPerSecond));
            _ticksPerSecond = ticksPerSecond;
            _timeoutTicks = (long)(timeoutSeconds * ticksPerSecond);
        }

        /// <summary>The slot's holder, or null; may have lapsed (see <see cref="IsActive"/>).</summary>
        public EndPoint? Observer { get; private set; }

        /// <summary>The holder's requested rate, clamped to 1..10 Hz.</summary>
        public int RateHz { get; private set; }

        public bool IsActive(long nowTicks) =>
            Observer != null && _lastKeepaliveTicks != long.MinValue && nowTicks - _lastKeepaliveTicks <= _timeoutTicks;

        /// <summary>
        /// Handles a datagram from <paramref name="from"/>. <paramref name="displaced"/> is the previous holder when a different, still
        /// active sender took the slot (it gets one 0x96 Displaced).
        /// </summary>
        public ObserverKeepaliveResult Handle(ReadOnlySpan<byte> datagram, EndPoint from, long arrivalTicks, out EndPoint? displaced)
        {
            displaced = null;
            if (!JointObserverCodec.TryDecodeObserve(datagram, out byte version, out int rateHz, out long observerTicks, out _))
            {
                return ObserverKeepaliveResult.NotKeepalive;
            }

            if (version != JointObserverCodec.Version) return ObserverKeepaliveResult.RefuseVersion;
            if (Observer != null && !Observer.Equals(from))
            {
                if (IsActive(arrivalTicks)) displaced = Observer;
                _lastSendTicks = long.MinValue;
            }

            Observer = from;
            RateHz = rateHz;
            _intervalTicks = _ticksPerSecond / rateHz;
            _lastKeepaliveTicks = arrivalTicks;
            _echoObserverTicks = observerTicks;
            _echoRecvTicks = arrivalTicks;
            return ObserverKeepaliveResult.Accepted;
        }

        /// <summary>A JointStateCodec v1 frame for the holder when one is due; the plant is read through <paramref name="readJoints"/> only then.</summary>
        public bool TryBuildFrame(long nowTicks, Func<JointSample[], int> readJoints, long sensedTicks, Span<byte> destination, out int bytesWritten)
        {
            bytesWritten = 0;
            if (!IsActive(nowTicks) || (_lastSendTicks != long.MinValue && nowTicks - _lastSendTicks < _intervalTicks)) return false;
            int count = readJoints(_joints);
            if (!JointStateCodec.TryEncode(_sequence, nowTicks, sensedTicks, _echoObserverTicks, _echoRecvTicks, _ticksPerSecond,
                    _joints.AsSpan(0, count), destination, out bytesWritten))
            {
                return false;
            }

            _sequence++;
            _lastSendTicks = nowTicks;
            return true;
        }
    }
}
