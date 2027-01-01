using System;
using System.Collections.Generic;
using System.Text;
using Teleop.Eval.JointDrive;
using Teleop.RobotArm.Collision;
using Teleop.RobotArm.Types;

namespace Teleop.Eval.Tests.JointDrive
{
    /// <summary>A reader's proof, for the first-day run sheet: joint-drive lifts an arm off its support on a checked path and ends at home.</summary>
    public class LiftOffSupportProofTests
    {
        private const float Deg = MathF.PI / 180f;
        private static readonly RobotArmProfile Profile = RobotArmProfile.JetRoverMeasuredDefault;
        private static readonly ArmCollisionModel Model = Profile.Collision!;

        [Theory]
        [InlineData(1.2f, 88.3f, -86.8f, -114.7f, 5.3f)]
        [InlineData(1.44f, 91.16f, -80.52f, -118.48f, 5.76f)]
        public void StepsForAMoment_LeavesTheSupport_OnACheckedPath_AndEndsAtHome(float b, float p, float d, float w, float r)
        {
            var start = new ArmPose(b * Deg, p * Deg, d * Deg, w * Deg, r * Deg);
            var text = new StringBuilder();
            text.AppendLine($"start {DrivePlan.Describe(start)}: valid {ArmCollision.IsValid(Profile, Model, start)}");
            var envelope = DriveEnvelope.FromModel(Model, 15f * Deg);
            foreach (DriveScript script in new[] { DriveScript.Steps, DriveScript.Waypoints })
            {
                for (ulong seed = 1; seed <= 3; seed++)
                {
                    Assert.True(DrivePlan.TryBuild(script, Profile, start, 0.5f, 0.1, seed, envelope, out DrivePlan? plan, out string? error), error);
                    text.AppendLine($"{script} seed {seed}: {plan!.TotalSeconds:0.0} s");
                    foreach (DriveLeg leg in plan.Legs)
                    {
                        text.AppendLine($"  {leg.Start:0.0} {leg.Phase} {leg.Duration:0.0}+hold: {DrivePlan.Describe(leg.From)} -> {DrivePlan.Describe(leg.To)}, " +
                            $"{leg.From.MaxJointDelta(leg.To) / Deg:0} deg");
                        Assert.True(ArmCollision.IsValid(Profile, Model, leg.To));
                        if (ArmCollision.IsValid(Profile, Model, leg.From)) Assert.True(DrivePlan.PathValid(Profile, Model, null, leg.From, leg.To));
                    }

                    Assert.True(plan.Sample(plan.TotalSeconds).MaxJointDelta(Model.Home) < 0.01f);
                }
            }

            string? file = Environment.GetEnvironmentVariable("LIFT_PROOF_OUT");
            if (file != null) System.IO.File.AppendAllText(file, text.ToString());
            Console.WriteLine(text);
        }
    }
}
