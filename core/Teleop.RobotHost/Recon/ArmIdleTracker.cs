using System;
using Teleop.Core.Types;

namespace Teleop.RobotHost.Recon
{
    /// <summary>One motor's row in <see cref="ArmIdleReport"/>: its newest value and its range since the arm went idle.</summary>
    public readonly record struct ArmIdleMotor(byte MotorId, bool Sensed, float Last, float Min, float Max);

    /// <summary>
    /// The arm block of robothost.json (docs/recon-scan-delivery.md section 1): since when the arm has been still, by the joints
    /// RobotHost reads back, on the host's monotonic clock in seconds (CLOCK_MONOTONIC on the Jetson: the clock of femtod's
    /// <c>*_mono_ns</c> and of Python's <c>time.monotonic()</c>). <see cref="LastSampleMonoS"/> is the newest feedback the block
    /// covers, so "still from <see cref="IdleSinceMonoS"/> to <see cref="LastSampleMonoS"/>" is what it states and nothing later.
    /// </summary>
    public sealed record ArmIdleReport(double IdleSinceMonoS, double LastSampleMonoS, double ThresholdRad, ArmIdleMotor[] Motors);

    /// <summary>
    /// "Idle for the last X s" from the joints RobotHost already reads (docs/recon-scan-delivery.md section 5, the re-scan's still):
    /// the re-scan's still checks the arm with it instead of holding the joint observer's one slot, which the watch holds. Each
    /// new feedback sample extends the current idle window; a sample that takes any watched motor's range in the window past
    /// <see cref="ThresholdRad"/> starts a new window at that sample, as the PC's old rule did over the observer's table (motors
    /// 1 to 4, 0.0175 rad = 1 degree). A change in the motor set starts a new window too. Allocation-free per sample.
    /// <para>
    /// A non-finite value is no reading: it neither moves nor seeds that motor's range, and it does not advance the motor's
    /// coverage. The block's <see cref="ArmIdleReport.LastSampleMonoS"/> is the oldest of the watched motors' newest readings
    /// (by the plant's per-joint sensed time when the caller passes it), so a watched motor whose reads stopped, or that only
    /// reports NaN, holds the block's "still until" back at its last real reading instead of looking idle on a frozen value.
    /// </para>
    /// </summary>
    public sealed class ArmIdleTracker
    {
        public const double DefaultThresholdRad = 0.0175;
        public const int MaxMotors = 32;

        private readonly long _ticksPerSecond;
        private readonly Func<byte, bool> _watched;
        private readonly byte[] _id = new byte[MaxMotors];
        private readonly bool[] _sensed = new bool[MaxMotors];
        private readonly float[] _last = new float[MaxMotors], _min = new float[MaxMotors], _max = new float[MaxMotors];
        // When each motor last gave a finite reading (its sensed time if known); long.MinValue for none since the motor set began.
        private readonly long[] _seen = new long[MaxMotors];
        private int _count;
        private long _idleSince = long.MinValue, _lastSample = long.MinValue;

        public ArmIdleTracker(long ticksPerSecond, double thresholdRad = DefaultThresholdRad, Func<byte, bool>? watched = null)
        {
            if (ticksPerSecond <= 0) throw new ArgumentOutOfRangeException(nameof(ticksPerSecond));
            _ticksPerSecond = ticksPerSecond;
            ThresholdRad = thresholdRad;
            _watched = watched ?? (id => id >= 1 && id <= 4);
        }

        public double ThresholdRad { get; }

        /// <summary>Windows started (the first sample's included): how often the arm was seen moving, for tests and logs.</summary>
        public int Restarts { get; private set; }

        /// <summary>The newest sample's time, or <see cref="long.MinValue"/> before the first.</summary>
        public long LastSampleTicks => _lastSample;

        /// <summary>One feedback sample measured at <paramref name="sampleTicks"/>; ignored unless newer than the last.</summary>
        public void Observe(long sampleTicks, ReadOnlySpan<JointSample> joints) => Observe(sampleTicks, joints, ReadOnlySpan<long>.Empty);

        /// <summary>
        /// As <see cref="Observe(long, ReadOnlySpan{JointSample})"/>, with when each joint was last sensed
        /// (<c>GenericArmPlant.ReadSensedTicks</c>, same order; <see cref="long.MinValue"/> for one never sensed). A joint whose
        /// sensed time is older than <paramref name="sampleTicks"/> is covered only up to that time: its value is a stale read.
        /// </summary>
        public void Observe(long sampleTicks, ReadOnlySpan<JointSample> joints, ReadOnlySpan<long> sensedTicks)
        {
            if (sampleTicks <= _lastSample || joints.Length == 0) return;
            int n = Math.Min(joints.Length, MaxMotors);
            bool newSet = n != _count;
            for (int i = 0; i < n && !newSet; i++)
                if (joints[i].MotorId != _id[i]) newSet = true;

            bool restart = newSet;
            for (int i = 0; i < n && !restart; i++)
            {
                float v = joints[i].Value;
                if (_watched(_id[i]) && IsFinite(v) && !float.IsNaN(_min[i]) &&
                    Math.Max(_max[i], v) - Math.Min(_min[i], v) > ThresholdRad)
                    restart = true;
            }

            if (restart)
            {
                _count = n;
                _idleSince = sampleTicks;
                Restarts++;
                for (int i = 0; i < n; i++)
                {
                    if (newSet)
                    {
                        _id[i] = joints[i].MotorId;
                        _last[i] = float.NaN;
                        _seen[i] = long.MinValue;
                    }

                    // A motor with no reading in this sample starts the window at its last real value (NaN if it never gave one).
                    float v = joints[i].Value;
                    _min[i] = _max[i] = IsFinite(v) ? v : _last[i];
                    _sensed[i] = false;
                }
            }

            for (int i = 0; i < n; i++)
            {
                float v = joints[i].Value;
                if (!IsFinite(v)) continue;
                _last[i] = v;
                if (float.IsNaN(_min[i])) _min[i] = _max[i] = v;
                if (v < _min[i]) _min[i] = v;
                if (v > _max[i]) _max[i] = v;
                _sensed[i] |= joints[i].Sensed;
                long at = sampleTicks;
                if (i < sensedTicks.Length && sensedTicks[i] != long.MinValue && sensedTicks[i] < at) at = sensedTicks[i];
                if (at > _seen[i]) _seen[i] = at;
            }

            _lastSample = sampleTicks;
        }

        /// <summary>
        /// The newest time every watched motor is covered to: the oldest of their newest finite readings
        /// (<see cref="long.MinValue"/> if one never gave one); the newest sample's time when no motor is watched.
        /// </summary>
        public long CoveredTicks
        {
            get
            {
                long covered = _lastSample;
                for (int i = 0; i < _count; i++)
                    if (_watched(_id[i]) && _seen[i] < covered) covered = _seen[i];
                return covered;
            }
        }

        /// <summary>The block for robothost.json, or null before any sample.</summary>
        public ArmIdleReport? Report()
        {
            if (_count == 0) return null;
            var motors = new ArmIdleMotor[_count];
            for (int i = 0; i < _count; i++) motors[i] = new ArmIdleMotor(_id[i], _sensed[i], _last[i], _min[i], _max[i]);
            return new ArmIdleReport(Seconds(_idleSince), Seconds(CoveredTicks), ThresholdRad, motors);
        }

        private static bool IsFinite(float v) => !float.IsNaN(v) && !float.IsInfinity(v);

        private double Seconds(long ticks) => (double)ticks / _ticksPerSecond;
    }
}
