using System;
using System.Collections.Generic;
using Teleop.RobotArm.Collision;
using Teleop.RobotArm.Types;

namespace Teleop.Eval.JointProbe
{
    /// <summary>
    /// Which of a plan's pushes RobotHost will let through whole. It asks <see cref="ArmCollision.CheckMove"/>, the check RobotHost
    /// itself does on every joint command (docs/adr/0020), with the profile and collision model RobotHost loads. RobotHost judges the
    /// way from where the arm is measured, which is behind the commands, so every command is judged from each of the
    /// <see cref="BehindCommands"/> before it.
    /// </summary>
    internal static class OwnBodyCheck
    {
        /// <summary>0.2 s of commands: more than the simulated arm is behind.</summary>
        public const int BehindCommands = 10;

        /// <summary>The first of <paramref name="moves"/> (each the angles of <paramref name="motors"/>, one row for each command) that passes, or -1; and why each before it does not.</summary>
        public static int First(in RobotArmProfile profile, int[] motors, IEnumerable<IEnumerable<double[]>> moves, List<string> refused)
        {
            int k = 0;
            foreach (IEnumerable<double[]> move in moves)
            {
                string? why = Refusal(profile, motors, move);
                if (why == null) return k;
                refused.Add(why);
                k++;
            }

            return -1;
        }

        private static string? Refusal(in RobotArmProfile profile, int[] motors, IEnumerable<double[]> move)
        {
            ArmCollisionModel model = profile.Collision ?? throw new InvalidOperationException($"the profile '{profile.Name}' has no collision model");
            var poses = new List<ArmPose>();
            foreach (double[] angles in move) poses.Add(Pose(profile, motors, angles));
            if (poses.Count == 0) return "no commands";
            for (int k = 0; k < poses.Count; k++)
            {
                for (int from = k; from >= Math.Max(0, k - BehindCommands); from--)
                {
                    CollisionHit hit = ArmCollision.CheckMove(profile, model, poses[from], poses[k]);
                    if (hit.IsHit) return $"{hit.Describe(model)} at command {k + 1} of {poses.Count}";
                }
            }

            return null;
        }

        /// <summary>The pose that RobotHost reads out of a joint command. Every arm joint must be in it: RobotHost would fill in where the arm is.</summary>
        private static ArmPose Pose(in RobotArmProfile profile, int[] motors, double[] angles)
        {
            RobotArmProfile p = profile;
            float Of(JointRole role)
            {
                int m = Array.IndexOf(motors, (int)p.Joints[p.TryGetJointIndex(role)].MotorId);
                return m >= 0 ? (float)angles[m] : throw new ArgumentException($"the plan has no angle for {role}");
            }

            return new ArmPose(Of(JointRole.BaseYaw), Of(JointRole.Proximal), Of(JointRole.Distal), Of(JointRole.Wrist), Of(JointRole.GripperRotate));
        }
    }
}
