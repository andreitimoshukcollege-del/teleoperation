using System;
using Teleop.RobotArm.Types;
using UnityEngine;

namespace Teleop.Bridge
{
    /// <summary>
    /// Plain <see cref="Serializable"/> mirror of one <see cref="JointHardwareSpec"/> --
    /// <c>JsonUtility</c> can't deserialize <see cref="Nullable{Single}"/> directly, so an
    /// optional angle limit is represented as an explicit has-flag plus a value, rather than
    /// <c>float?</c>.
    /// </summary>
    [Serializable]
    public sealed class JointHardwareSpecData
    {
        public byte MotorId;
        public JointRole Role;
        public int WristIndex;
        public bool HasMinAngleRadians;
        public float MinAngleRadians;
        public bool HasMaxAngleRadians;
        public float MaxAngleRadians;

        /// <summary>See <see cref="Teleop.RobotArm.Types.JointHardwareSpec.ZeroOffsetRadians"/>'s own doc -- 0 (no correction) unless this joint has been calibrated against real hardware.</summary>
        public float ZeroOffsetRadians;
    }

    /// <summary>
    /// Plain <see cref="Serializable"/> mirror of <see cref="RobotArmProfile"/>
    /// (docs/adr/0011-generic-robot-arm-profiles.md) -- <c>JsonUtility</c> can't deserialize that
    /// type directly (a constructor-only readonly struct, and no support for
    /// <see cref="Nullable{Single}"/>), so this exists purely to move the same data through
    /// Unity's JSON path, the same reason <see cref="JetRoverArmConfig"/> itself is a plain
    /// mutable class rather than a reused shared type.
    ///
    /// Loaded via the existing <see cref="ConfigLoader.Load{T}"/> pattern
    /// (<c>ConfigLoader.Load("jetrover_arm_profile", "jetrover_arm_profile.json", new
    /// RobotArmProfileData())</c>) -- a new sibling config file, not a change to
    /// <see cref="JetRoverArmConfig"/> itself, which never held geometry. The field defaults
    /// below are <see cref="RobotArmProfile.JetRoverMeasuredDefault"/>'s exact numbers, so
    /// <see cref="JetRoverOperatorBridge"/>'s behavior is unchanged when no override file exists.
    /// </summary>
    [Serializable]
    public sealed class RobotArmProfileData
    {
        public string Name = "jetrover";
        public bool HasRotatingBase = true;
        public float BaseHeight = 0.035f;
        public float ProximalLinkLength = 0.13f;
        public float DistalLinkLength = 0.13f;
        public int WristJointCount = 1;
        public bool HasGripper = true;
        public bool GripperCanRotate = true;

        public JointHardwareSpecData[] Joints =
        {
            // -2.64 degrees: pointed straight ahead along the chassis on 2026-12-20, it held at pulse 489.
            new JointHardwareSpecData { MotorId = 1, Role = JointRole.BaseYaw, ZeroOffsetRadians = -0.04607669f },
            new JointHardwareSpecData
            {
                // No angle floor: the collision model keeps it off the body (docs/adr/0020).
                MotorId = 2, Role = JointRole.Proximal,
                // -49.20 degrees, the elbow +2.04 and the wrist +6.48: the arm held straight up against a level on 2026-12-20,
                // after the shoulder servo's wheel was replaced (-36.95, 0 and 0 before). Matches core/RobotProfiles/jetrover.json
                // and RobotArmProfile.JetRoverMeasuredDefault. The headset itself only sends angles; RobotHost turns them into
                // pulses with its own profile.
                ZeroOffsetRadians = -0.85870199f,
            },
            new JointHardwareSpecData { MotorId = 3, Role = JointRole.Distal, ZeroOffsetRadians = 0.03560472f },
            new JointHardwareSpecData { MotorId = 4, Role = JointRole.Wrist, WristIndex = 0, ZeroOffsetRadians = 0.11309734f },
            // Motor 10 is the gripper, motor 5 the wrist roll (Hiwonder's numbering; docs/adr/0017).
            new JointHardwareSpecData { MotorId = 10, Role = JointRole.GripperMain },
            new JointHardwareSpecData { MotorId = 5, Role = JointRole.GripperRotate },
        };

        public RobotArmProfile ToProfile()
        {
            var joints = new JointHardwareSpec[Joints.Length];
            for (int i = 0; i < Joints.Length; i++)
            {
                JointHardwareSpecData j = Joints[i];
                joints[i] = new JointHardwareSpec(
                    j.MotorId, j.Role, j.WristIndex,
                    j.HasMinAngleRadians ? j.MinAngleRadians : (float?)null,
                    j.HasMaxAngleRadians ? j.MaxAngleRadians : (float?)null,
                    j.ZeroOffsetRadians);
            }

            // The collision model comes by name, never from the file (docs/adr/0020).
            return new RobotArmProfile(
                Name, HasRotatingBase, BaseHeight, ProximalLinkLength, DistalLinkLength,
                WristJointCount, HasGripper, GripperCanRotate, joints,
                Teleop.RobotArm.Collision.ArmCollisionModels.ForProfile(Name));
        }
    }
}
