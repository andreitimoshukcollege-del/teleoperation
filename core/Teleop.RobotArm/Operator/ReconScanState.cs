using System;
using Teleop.RobotArm.Wire;

// C# 9: block-scoped namespace only, like the rest of Teleop.RobotArm.
namespace Teleop.RobotArm.Operator
{
    /// <summary>
    /// The scene-scan pipeline as RobotHost reports it to the headset (0x8F, docs/recon-scan-delivery.md section 2): the last status and
    /// when it came. Never null on <see cref="JointPortSideChannels.Scan"/>; empty until a status arrives (an older RobotHost sends none).
    /// </summary>
    public sealed class ReconScanState
    {
        private readonly ReconStatus _status = new ReconStatus();
        private readonly ReconStatus _scratch = new ReconStatus();

        public bool HasStatus { get; private set; }

        /// <summary>The last status; meaningful once <see cref="HasStatus"/>.</summary>
        public ReconStatus Status => _status;

        /// <summary>When the last status arrived, on the operator's clock.</summary>
        public long LastArrivalTicks { get; private set; } = long.MinValue;

        /// <summary>The last status's robot send ticks.</summary>
        public long RobotSendTicks { get; private set; }

        /// <summary>Statuses taken; a counter that moves on every one, so a reader can tell a repeat from a change by <see cref="Revision"/>.</summary>
        public int Received { get; private set; }

        /// <summary>Moves when a status differs from the one before.</summary>
        public int Revision { get; private set; }

        /// <summary>A status comes once a second.</summary>
        public const double FreshSeconds = 3.0;

        /// <summary>A status within <paramref name="maxAgeSeconds"/>.</summary>
        public bool IsFresh(long now, long ticksPerSecond, double maxAgeSeconds = FreshSeconds) =>
            HasStatus && now - LastArrivalTicks <= (long)(maxAgeSeconds * ticksPerSecond);

        /// <summary>After a status that said the arm sweeps, how much longer than a fresh one it is believed when no other comes.</summary>
        public const double HoldAfterLostSeconds = 30;

        /// <summary>
        /// The robot sweeps its own arm, or did when it was last heard and may still: no command goes to it. Ends with the first status
        /// without the sweep, or <see cref="HoldAfterLostSeconds"/> after the last one stopped being fresh.
        /// </summary>
        public bool ArmMaySweep(long now, long ticksPerSecond) =>
            (_status.Flags & ReconFlags.ArmMoves) != 0 && IsFresh(now, ticksPerSecond, FreshSeconds + HoldAfterLostSeconds);

        /// <summary>Takes a 0x8F datagram; false (and nothing changes) when it does not decode.</summary>
        public bool Apply(ReadOnlySpan<byte> datagram, long arrival)
        {
            if (!ReconScanCodec.TryDecodeStatus(datagram, _scratch, out long sent)) return false;
            if (!HasStatus || !_scratch.SameAs(_status)) Revision++;
            _status.CopyFrom(_scratch);
            HasStatus = true;
            LastArrivalTicks = arrival;
            RobotSendTicks = sent;
            Received++;
            return true;
        }
    }
}
