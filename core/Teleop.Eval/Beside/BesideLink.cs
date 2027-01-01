using System;
using Teleop.Core.Contracts;
using Teleop.Core.Time;
using Teleop.Core.Types;
using Teleop.Eval.JointProbe;
using Teleop.RobotArm.Operator;
using Teleop.RobotArm.Power;
using Teleop.RobotArm.Wire;
using Teleop.RobotArm.World;

namespace Teleop.Eval.Beside
{
    /// <summary>
    /// The operator's end of one host's joint port, as the headset's joint link has it (<c>JetRoverJointStateLink</c>), without its
    /// predictors: the keepalive, the clock, the operator message, and what <see cref="BesideRobot"/> asks of a host. Commands
    /// go out on the same transport, by <see cref="CommandFan"/>.
    /// </summary>
    internal sealed class BesideLink
    {
        private const double KeepaliveSeconds = 0.5, BoardSilentSeconds = 3;
        private readonly ITransport _transport;
        private readonly ReceivedLog? _received;
        private readonly long _tps;
        private readonly ClockSync _sync;
        private readonly OperatorArmPower _power;
        private readonly int[] _motors;
        private readonly byte[] _buffer = new byte[JointDatagram.MaxBytes], _sha = new byte[WorldCodec.Sha256Bytes];
        private readonly JointSample[] _joints = new JointSample[JointStateCodec.MaxJointsPerMessage];
        private readonly ObjectPose[] _things = new ObjectPose[WorldCodec.MaxObjectsPerFrame];
        private readonly LastLookThing[] _looked = new LastLookThing[LastLookCodec.MaxThings];
        private readonly float[] _arm = new float[5];
        private readonly bool[] _sensed = new bool[5], _have = new bool[5];
        private long _keepalive = long.MinValue, _lastEcho = long.MinValue, _frameAt = long.MinValue, _worldAt = long.MinValue;
        private long _firstFrameAt = long.MinValue, _freshAt = long.MinValue, _lastSensed = long.MinValue;
        private readonly ObjectPose?[] _where = new ObjectPose?[256];
        private bool _running, _person;

        /// <param name="motors">The motors of base, shoulder, elbow, wrist and roll.</param>
        /// <param name="received">Gets every datagram as this end gets it, after an emulated network.</param>
        public BesideLink(ITransport transport, long ticksPerSecond, int[] motors, ReceivedLog? received = null)
        {
            (_transport, _tps, _motors, _received) = (transport, ticksPerSecond, motors, received);
            _sync = new ClockSync(new ClockSyncConfig(32, 0.2f, 2 * ticksPerSecond, 3.0, 3)); // the headset's
            _power = new OperatorArmPower(ticksPerSecond);
        }

        public OperatorMotionMode Mode => _power.Mode;

        /// <summary>The host's last word on moves by hand: whether it takes any now, and what became of the last one it got.</summary>
        public WorldStatus World { get; private set; }

        /// <summary>Where the host last said its thing of this number stands; null before the first word.</summary>
        public ObjectPose? Where(byte id) => _where[id];

        public void SetMode(OperatorMotionMode mode, long now)
        {
            if (mode != _power.Mode) _received?.Motion(mode == OperatorMotionMode.On, now);
            _power.SetMode(mode, now);
        }

        /// <summary>The newest reported joints of base, shoulder, elbow, wrist and roll, rad.</summary>
        public ReadOnlySpan<float> Arm => _arm;

        /// <summary>All five have come at least once.</summary>
        public bool HasArm => Array.TrueForAll(_have, x => x);

        public void Tick(long now)
        {
            if (_keepalive == long.MinValue || now - _keepalive >= KeepaliveSeconds * _tps)
            {
                if (JointStateCodec.TryEncodeSubscribe(now, _tps, _buffer, out int n)) _transport.Send(_buffer.AsSpan(0, n), now);
                _keepalive = now;
            }

            if (_power.TryTakeMessage(now, out ArmPowerRequest request, out uint sequence))
            {
                if (ArmPowerCodec.TryEncodeRequest(OperatorClientKind.Headset, _power.Mode, request, sequence, now, _buffer, out int n)) _transport.Send(_buffer.AsSpan(0, n), now);
            }

            while (_transport.TryReceive(now, _buffer, out int count, out long arrival))
            {
                _received?.Datagram(_buffer.AsSpan(0, count), arrival);
                Take(_buffer.AsSpan(0, count), arrival);
            }
        }

        private void Take(ReadOnlySpan<byte> d, long arrival)
        {
            if (d.Length == 0) return;
            if (d[0] == WorldCodec.FrameTag)
            {
                if (WorldCodec.TryDecodeFrame(d, out _, out _, out _, out _, _things, out int count))
                {
                    _worldAt = arrival;
                    for (int i = 0; i < count; i++) _where[_things[i].Id] = WorldState.FromFrame(_things[i], 0);
                }
            }
            else if (d[0] == WorldCodec.StatusTag)
            {
                if (WorldCodec.TryDecodeStatus(d, out WorldStatus status, _sha, out _)) (_running, World) = (status.Running, status);
            }
            else if (d[0] == LastLookCodec.Tag)
            {
                if (LastLookCodec.TryDecode(d, out _, out bool person, out _, out _, _looked, out _)) _person = person;
            }
            else if (ArmPowerCodec.TryDecodeStatus(d, out ArmPowerState state, out ArmPowerReason reason, out uint echo, out _, out _, out float remaining))
            {
                _power.OnStatus(state, reason, echo, remaining, arrival);
            }
            else if (JointStateCodec.TryDecode(d, out _, out long robotSend, out long sensed, out long echoOperator, out long echoRobot, out long robotTps, _joints, out int joints))
            {
                _frameAt = arrival;
                if (_firstFrameAt == long.MinValue) _firstFrameAt = arrival;
                if (echoOperator != _lastEcho)
                {
                    _lastEcho = echoOperator;
                    _sync.AddRoundTrip(echoOperator, _tps, echoRobot, robotSend, robotTps, arrival);
                }

                if (sensed != 0 && (sensed > _lastSensed || sensed < _lastSensed - 10 * robotTps)) (_lastSensed, _freshAt) = (sensed, arrival);
                for (int i = 0; i < joints; i++)
                {
                    int k = Array.IndexOf(_motors, _joints[i].MotorId);
                    if (k >= 0) (_arm[k], _sensed[k], _have[k]) = (_joints[i].Value, _joints[i].Sensed, true);
                }
            }
        }

        private float Since(long at, long now) => at == long.MinValue ? float.PositiveInfinity : (now - at) / (float)_tps;

        public BesideHost Host(long now) => new BesideHost
        {
            Synced = _sync.Diagnostics.IsSynced,
            SecondsSinceLastFrame = Since(_frameAt, now),
            MayCommand = _power.MayCommand(now),
            BoardSilent = Since(_frameAt, now) < 1 && Since(_freshAt != long.MinValue ? _freshAt : _firstFrameAt, now) > BoardSilentSeconds,
            ArmPower = _power.RobotState(now),
            ArmPowerReasonText = ArmPowerCodec.Describe(_power.Reason),
            ArmMeasured = HasArm && Array.TrueForAll(_sensed, x => x),
            BaseYaw = _arm[0], Proximal = _arm[1], Distal = _arm[2], WristPitch = _arm[3], WristRoll = _arm[4],
            RoundTripSeconds = _sync.Diagnostics.LastRttTicks / (float)_tps,
        };

        /// <summary>The app fetches the scan and draws it once its host's world runs; without a screen, a running world counts as drawn.</summary>
        public BesideTable Table(long now) => new BesideTable { ScanWorldDrawn = _running, SecondsSinceLastFrame = Since(_worldAt, now), Person = _person };
    }
}
