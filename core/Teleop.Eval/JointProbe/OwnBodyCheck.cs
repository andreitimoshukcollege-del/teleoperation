using System;
using System.Collections.Generic;
using Teleop.RobotArm.Collision;
using Teleop.RobotArm.Types;

namespace Teleop.Eval.JointProbe
{
    /// <summary>
    /// Whether RobotHost will let a row of commands through whole. It asks <see cref="ArmCollision.CheckMove"/>, the check RobotHost
    /// itself does on every joint command (docs/adr/0020), with the profile and collision model RobotHost loads. RobotHost judges the
    /// way from where the arm is measured, which is behind the commands, so every command is judged from each of the
    /// <see cref="BehindCommands"/> before it.
    /// </summary>
    internal static class OwnBodyCheck
    {
        /// <summary>0.2 s of commands or more: more than the simulated arm is behind.</summary>
        public const int BehindCommands = 10;

        /// <summary>Why RobotHost would not let these commands through whole, or null.</summary>
        public static string? Refusal(in RobotArmProfile profile, IReadOnlyList<ArmPose> commands)
        {
            ArmCollisionModel model = profile.Collision ?? throw new InvalidOperationException($"the profile '{profile.Name}' has no collision model");
            if (commands.Count == 0) return "no commands";
            for (int k = 0; k < commands.Count; k++)
            {
                for (int from = k; from >= Math.Max(0, k - BehindCommands); from--)
                {
                    CollisionHit hit = ArmCollision.CheckMove(profile, model, commands[from], commands[k]);
                    if (hit.IsHit) return $"{hit.Describe(model)} at command {k + 1} of {commands.Count}";
                }
            }

            return null;
        }
    }
}
