#nullable enable
using System;
using Teleop.Core.Types;
using Teleop.RobotArm.Types;
using Teleop.RobotArm.Wire;
using Teleop.RobotHost.Plant;
using Teleop.RobotHost.Power;
using Teleop.RobotHost.Recording;

namespace Teleop.RobotHost.Live
{
    /// <summary><see cref="RobotFollower"/>'s port on the simulated arm.</summary>
    public sealed class PlantFollowPort : IFollowPort
    {
        private readonly GenericArmPlant _plant;
        private readonly ArmPowerController? _power;
        private readonly SessionRecorder? _recorder;
        private readonly Action<string> _log;

        public PlantFollowPort(GenericArmPlant plant, ArmPowerController? power, SessionRecorder? recorder, Action<string> log)
        {
            _plant = plant;
            _power = power;
            _recorder = recorder;
            _log = log;
        }

        /// <summary>The follower of an arm with this profile.</summary>
        public static RobotFollower Follow(in RobotArmProfile profile, IFollowPort port, long ticksPerSecond)
        {
            var motors = new byte[profile.JointCount];
            byte gripper = 0;
            for (int i = 0; i < motors.Length; i++)
            {
                motors[i] = profile.Joints[i].MotorId;
                if (profile.Joints[i].Role == JointRole.GripperMain) gripper = motors[i];
            }

            return new RobotFollower(port, motors, gripper, ticksPerSecond);
        }

        public int ReadArm(Span<JointSample> joints) =>
            _plant.LastFeedbackTicks == 0 || (_power != null && _power.State != ArmPowerState.Holding) ? 0 : _plant.ReadJointState(joints);

        public JointCommandOutcome Command(ReadOnlySpan<JointTarget> targets, long now) =>
            _power == null || _power.AcceptOperatorCommand(now) ? _plant.CommandJointAngles(targets, now) : JointCommandOutcome.Parked;

        public void OtherClock() => _plant.RestartJointCommandOrdering();

        public void DriverChanged(ArmDriver driver, ReadOnlySpan<JointTarget> targets, long now)
        {
            if (_recorder != null && _recorder.IsActive) _recorder.Record(SessionLines.ArmDriver(now, driver, targets));
            _log(driver switch
            {
                ArmDriver.Headset => "[follow] a headset commands the simulated arm",
                ArmDriver.Robot => "[follow] no headset commands the simulated arm: it goes where the robot's arm is",
                _ => "[follow] nobody commands the simulated arm, and no fresh report has the robot's joints: it stays",
            });
        }

        public void Say(string text) => _log("[follow] " + text);

        public string WhyRefused() => _plant.DescribeLastRefusal();
    }
}
