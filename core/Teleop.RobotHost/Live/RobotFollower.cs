#nullable enable
using System;
using Teleop.Core.Types;
using Teleop.RobotArm.Wire;
using Teleop.RobotHost.Plant;

namespace Teleop.RobotHost.Live
{
    /// <summary>Who moves the simulated arm.</summary>
    public enum ArmDriver
    {
        Nobody,
        Headset,

        /// <summary>The real robot's joints, as the live scan reports them.</summary>
        Robot,
    }

    /// <summary>What <see cref="RobotFollower"/> reads and does; RobotHost's is <see cref="PlantFollowPort"/>.</summary>
    public interface IFollowPort
    {
        /// <summary>The simulated arm's joints as measured. 0: not measured yet, or it takes no commands now (parking, torque off).</summary>
        int ReadArm(Span<JointSample> joints);

        /// <summary>As a headset's command: the same gate and collision check.</summary>
        JointCommandOutcome Command(ReadOnlySpan<JointTarget> targets, long now);

        /// <summary>The next command is stamped by another clock than the last one.</summary>
        void OtherClock();

        void DriverChanged(ArmDriver driver, ReadOnlySpan<JointTarget> targets, long now);
        void Say(string text);
        string WhyRefused();
    }

    /// <summary>
    /// <c>--follow-robot on</c>: while no headset commands the simulated arm, it goes where the real robot's arm is, by the joints in the
    /// newest live report. The first headset command ends that at once. No clock and no I/O; nothing is allocated per tick.
    /// </summary>
    public sealed class RobotFollower
    {
        public const double QuietSeconds = 0.5;
        public const double FreshSeconds = 2;
        public const double CommandsPerSecond = 20;

        /// <summary>An arm that comes no nearer for so long is held up by something: it is left there until the robot moves.</summary>
        public const double StuckSeconds = 1.5;

        public const float NearRadians = 0.5f * MathF.PI / 180f;

        /// <summary>The gripper's, of its whole way (0..1).</summary>
        public const float NearGripper = 0.02f;

        /// <summary>An arm left further off than this many times "near" is worth a line in the log.</summary>
        private const float WorthSaying = 6f;

        private readonly IFollowPort _port;
        private readonly byte _gripper;
        private readonly long _tps;
        private readonly JointTarget[] _robot, _target;
        private readonly JointSample[] _arm;
        private long _picture = long.MinValue, _headset = long.MinValue, _sent = long.MinValue, _nearerAt;
        private float _nearest;
        private bool _hasTarget, _gaveUp, _said, _ours;

        /// <param name="motors">The arm's motors, the gripper's among them.</param>
        public RobotFollower(IFollowPort port, ReadOnlySpan<byte> motors, byte gripper, long ticksPerSecond)
        {
            _port = port;
            _gripper = gripper;
            _tps = ticksPerSecond;
            _robot = new JointTarget[motors.Length];
            _target = new JointTarget[motors.Length];
            _arm = new JointSample[motors.Length];
            for (int i = 0; i < motors.Length; i++) _robot[i] = new JointTarget(motors[i], 0, 0);
        }

        public ArmDriver Driver { get; private set; }

        /// <summary>One report's joints of the real robot, at its picture's time. One that lacks a joint counts for nothing.</summary>
        public void HeardRobot(long picture, ReadOnlySpan<JointSample> joints)
        {
            if (picture <= _picture) return;
            foreach (ref readonly JointTarget own in _robot.AsSpan())
            {
                if (!TryFind(joints, own.MotorId, out float value) || !float.IsFinite(value)) return;
            }

            for (int i = 0; i < _robot.Length; i++)
            {
                TryFind(joints, _robot[i].MotorId, out float value);
                // Speed 0: the arm's normal speed.
                _robot[i] = new JointTarget(_robot[i].MotorId, _robot[i].MotorId == _gripper ? Math.Clamp(value, 0f, 1f) : value, 0f);
            }

            _picture = picture;
        }

        /// <summary>Before a headset's command reaches the arm.</summary>
        public void HeardHeadset(long now)
        {
            _headset = now;
            if (_ours) _port.OtherClock();
            _ours = false;
            _hasTarget = false;
            Now(ArmDriver.Headset, now);
        }

        public void Tick(long now)
        {
            if (_headset != long.MinValue && now - _headset < QuietSeconds * _tps) return;
            if (_picture == long.MinValue || now - _picture >= FreshSeconds * _tps || _port.ReadArm(_arm) == 0)
            {
                _hasTarget = false;
                Now(ArmDriver.Nobody, now);
                return;
            }

            if (_sent != long.MinValue && now - _sent < _tps / CommandsPerSecond) return;
            if (!_hasTarget || Apart(_robot, _target) > 1f)
            {
                _robot.AsSpan().CopyTo(_target);
                (_hasTarget, _gaveUp, _nearest, _nearerAt) = (true, false, float.MaxValue, now);
            }

            Now(ArmDriver.Robot, now);
            if (_gaveUp) return;
            float off = Apart(_robot);
            if (off <= 1f)
            {
                _said = false;
                return;
            }

            if (off < _nearest - 0.5f) (_nearest, _nearerAt) = (off, now);
            else if (now - _nearerAt > StuckSeconds * _tps)
            {
                GiveUp(off > WorthSaying ? "it comes no nearer to the robot's joints" : null);
                return;
            }

            if (!_ours) _port.OtherClock();
            _ours = true;
            _sent = now;
            JointCommandOutcome outcome = _port.Command(_robot, now);
            if (outcome is JointCommandOutcome.Refused or JointCommandOutcome.Held)
            {
                GiveUp(outcome == JointCommandOutcome.Held ? "the command gate held it" : $"the collision check refused it ({_port.WhyRefused()})");
            }
        }

        private void GiveUp(string? why)
        {
            _gaveUp = true;
            if (why == null || _said) return;
            _said = true;
            _port.Say($"the simulated arm cannot follow the robot's: {why}. It stays, and tries again when the robot has moved");
        }

        private void Now(ArmDriver driver, long now)
        {
            if (driver == Driver) return;
            Driver = driver;
            _port.DriverChanged(driver, driver == ArmDriver.Robot ? _robot : default(ReadOnlySpan<JointTarget>), now);
        }

        /// <summary>The largest difference of a joint, in "near"s.</summary>
        private float Apart(JointTarget[] a, JointTarget[] b)
        {
            float most = 0;
            for (int i = 0; i < a.Length; i++) most = Math.Max(most, Math.Abs(a[i].Angle - b[i].Angle) / Near(a[i].MotorId));
            return most;
        }

        private float Apart(JointTarget[] a)
        {
            float most = 0;
            foreach (ref readonly JointTarget t in a.AsSpan())
            {
                if (TryFind(_arm, t.MotorId, out float value)) most = Math.Max(most, Math.Abs(t.Angle - value) / Near(t.MotorId));
            }

            return most;
        }

        private float Near(byte motor) => motor == _gripper ? NearGripper : NearRadians;

        private static bool TryFind(ReadOnlySpan<JointSample> joints, byte motor, out float value)
        {
            foreach (ref readonly JointSample j in joints)
            {
                if (j.MotorId != motor) continue;
                value = j.Value;
                return true;
            }

            value = 0;
            return false;
        }
    }
}
