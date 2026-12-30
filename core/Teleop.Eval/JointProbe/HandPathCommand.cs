using System;
using System.IO;
using System.Linq;
using System.Text.Json;
using Teleop.Eval.BuildProfile;
using Teleop.RobotArm.Collision;
using Teleop.RobotArm.Types;

namespace Teleop.Eval.JointProbe
{
    /// <summary>
    /// <c>hand-path</c>: what the arm does for an operator's hand path (<see cref="OperatorHand"/>), without a robot. One path a line on
    /// stdin, <c>{"start": [base, shoulder, elbow, wrist, roll], "knots": [[seconds, x, y, z, pitch, roll], ...], "strict": false}</c>; one answer a line on
    /// stdout, <see cref="OperatorHand.Track"/>. <c>robot/isaac/scan_chain_plan.py</c> looks for its pushes with it.
    /// </summary>
    public static class HandPathCommand
    {
        private sealed class Asked
        {
            public double[] start { get; set; } = Array.Empty<double>();
            public bool strict { get; set; }
            public double[][] knots { get; set; } = Array.Empty<double[]>();
        }

        public static int Run(string[] args)
        {
            if (args.Length != 3 || args[1] != "--profile")
            {
                Console.Error.WriteLine("usage: hand-path --profile <jetrover.json>   (one JSON path a line on stdin)");
                return 64;
            }

            RobotArmProfile profile = RobotArmProfileJson.Load(args[2]);
            using var output = new StreamWriter(Console.OpenStandardOutput()) { AutoFlush = true };
            string? line;
            while ((line = Console.In.ReadLine()) != null)
            {
                Asked asked = JsonSerializer.Deserialize<Asked>(line) ?? new Asked();
                if (asked.start.Length != 5 || asked.knots.Length == 0 || asked.knots.Any(k => k.Length != 6))
                {
                    Console.Error.WriteLine("hand-path: a path needs a start of 5 angles and knots of 6 numbers");
                    return 65;
                }

                float[] q = asked.start.Select(v => (float)v).ToArray();
                output.WriteLine(JsonSerializer.Serialize(OperatorHand.Run(profile, new ArmPose(q[0], q[1], q[2], q[3], q[4]), asked.knots, asked.strict)));
            }

            return 0;
        }
    }
}
