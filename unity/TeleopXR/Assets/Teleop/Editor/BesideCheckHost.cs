using System;
using System.Collections.Generic;
using System.Linq;
using Teleop.Core.Contracts;
using Teleop.Core.Types;
using Teleop.RobotArm.Types;
using Teleop.RobotArm.Wire;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.XR.Editor
{
    /// <summary>
    /// A RobotHost as one joint link of the app meets it, for the editor's check of the copy beside the robot: it answers a
    /// keepalive with joint frames that echo it, says its arm's power, and keeps every command it is sent. It is the link's
    /// transport itself; what it sends arrives with the link's next look.
    /// </summary>
    internal sealed class BesideCheckHost : ITransport
    {
        private readonly RobotArmProfile _profile;
        private readonly long _tps;
        private readonly List<(BesideCheckHost To, byte[] Bytes)> _orders;
        private readonly Queue<byte[]> _out = new Queue<byte[]>();
        private readonly byte[] _buffer = new byte[JointDatagram.MaxBytes];
        private readonly JointTarget[] _targets = new JointTarget[JointCommandCodec.MaxJointsPerMessage];
        private long _echo, _echoAt, _powerSaidAt = long.MinValue;
        private uint _frame, _request;
        private bool _asked;

        /// <param name="orders">The commands of every host, in the order they were sent.</param>
        public BesideCheckHost(RobotArmProfile profile, long ticksPerSecond, List<(BesideCheckHost, byte[])> orders)
        {
            (_profile, _tps, _orders) = (profile, ticksPerSecond, orders);
        }

        /// <summary>Yaw, shoulder, elbow, wrist, roll in radians and the gripper from 0 to 1, all as if read from the servos.</summary>
        public float[] Joints { get; set; } = new float[6];

        /// <summary>No joint frame comes any more; whatever else it sends goes on.</summary>
        public bool Silent { get; set; }

        public ArmPowerState Power { get; set; } = ArmPowerState.Holding;

        public int MaxPayloadBytes => JointDatagram.MaxBytes;

        public bool Send(ReadOnlySpan<byte> payload, long sendTicks)
        {
            if (JointStateCodec.TryDecodeSubscribe(payload, out long sent, out _)) (_echo, _echoAt, _asked) = (sent, sendTicks, true);
            else if (ArmPowerCodec.TryDecodeRequest(payload, out _, out _, out _, out uint request, out _)) (_request, _powerSaidAt) = (request, long.MinValue);
            else if (JointCommandCodec.TryDecode(payload, out _, out _, _targets, out _)) _orders.Add((this, payload.ToArray()));
            return true;
        }

        /// <summary>One turn of the host, after the app's frame.</summary>
        public void Step(long now)
        {
            if (_powerSaidAt == long.MinValue || now - _powerSaidAt >= _tps / 5)
            {
                _powerSaidAt = now;
                if (!ArmPowerCodec.TryEncodeStatus(Power, ArmPowerReason.None, _request, _echo, now, 0f, _buffer, out int n)) throw new InvalidOperationException("the arm's power could not be encoded");
                Put(_buffer.AsSpan(0, n));
            }

            if (!_asked || Silent) return;
            JointSample[] joints = _profile.Joints.Select(j => new JointSample(j.MotorId, ValueOf(j), true)).ToArray();
            if (!JointStateCodec.TryEncode(++_frame, now, now, _echo, _echoAt, _tps, joints, _buffer, out int bytes)) throw new InvalidOperationException("the joints could not be encoded");
            Put(_buffer.AsSpan(0, bytes));
        }

        /// <summary>Any other message of the joint port: the world's, the last look's.</summary>
        public void Put(ReadOnlySpan<byte> datagram) => _out.Enqueue(datagram.ToArray());

        public bool TryReceive(long nowTicks, Span<byte> destination, out int byteCount, out long arrivalTicks)
        {
            (byteCount, arrivalTicks) = (0, nowTicks);
            if (_out.Count == 0) return false;
            byte[] next = _out.Dequeue();
            next.CopyTo(destination);
            byteCount = next.Length;
            return true;
        }

        public void Reset() => _out.Clear();

        private float ValueOf(in JointHardwareSpec joint)
        {
            switch (joint.Role)
            {
                case JointRole.BaseYaw: return Joints[0];
                case JointRole.Proximal: return Joints[1];
                case JointRole.Distal: return Joints[2];
                case JointRole.Wrist: return joint.WristIndex == 0 ? Joints[3] : 0f;
                case JointRole.GripperRotate: return Joints[4];
                case JointRole.GripperMain: return Joints[5];
                default: return 0f;
            }
        }
    }
}
