using System.IO;
using Teleop.Eval.BuildProfile;
using Teleop.RobotArm.Types;

namespace Teleop.Eval.Tests.BuildProfile
{
    public class BuildProfileCommandTests
    {
        private static string TempJsonPath() =>
            Path.Combine(Path.GetTempPath(), $"teleop-eval-test-{Path.GetRandomFileName()}.json");

        private static void AssertNullableFloatClose(float? expected, float? actual)
        {
            Assert.Equal(expected.HasValue, actual.HasValue);
            if (expected.HasValue)
            {
                Assert.Equal(expected.Value, actual!.Value, 3);
            }
        }

        // Exactly reproduces RobotArmProfile.JetRoverMeasuredDefault through the interactive
        // prompt sequence, joint by joint (BaseYaw, Proximal, Distal, Wrist#0, GripperMain, GripperRotate) --
        // the regression check that the wizard can express the one real profile this codebase has
        // always run, not just structurally simpler ones.
        private static readonly string JetRoverTranscript = string.Join("\n", new[]
        {
            "jetrover",       // name
            "y",              // has rotating base
            "0.035",          // base height
            "0.13",           // proximal link length
            "0.13",           // distal link length
            "1",               // wrist joint count
            "y",              // has gripper
            "y",              // gripper rotates (motor 5, the wrist roll)
            "1",              // BaseYaw motor id
            "n",              // BaseYaw wants min
            "n",              // BaseYaw wants max
            "y",              // BaseYaw wants zero-offset
            "-0.04607669",    // BaseYaw zero-offset (-2.64 degrees: straight ahead along the chassis, 2026-12-20)
            "2",              // Proximal motor id
            "n",              // Proximal wants min (the collision model replaced the floor, docs/adr/0020)
            "n",              // Proximal wants max
            "y",              // Proximal wants zero-offset
            "-0.85870199",    // Proximal zero-offset (-49.20 degrees: the arm held straight up against a level, 2026-12-20)
            "3",              // Distal motor id
            "n",              // Distal wants min
            "n",              // Distal wants max
            "y",              // Distal wants zero-offset
            "0.03560472",     // Distal zero-offset (+2.04 degrees, the same day)
            "4",              // Wrist#0 motor id
            "n",              // Wrist#0 wants min
            "n",              // Wrist#0 wants max
            "y",              // Wrist#0 wants zero-offset
            "0.11309734",     // Wrist#0 zero-offset (+6.48 degrees, the same day)
            "10",             // GripperMain motor id (no limit/offset prompts for gripper roles)
            "5",              // GripperRotate motor id (the wrist roll)
            "y",              // confirm write
        }) + "\n";

        [Fact]
        public void CannedTranscript_ReproducesJetRoverMeasuredDefault()
        {
            string outputPath = TempJsonPath();
            try
            {
                var args = BuildProfileArgs.TryParse(new[] { "--output", outputPath });
                using var input = new StringReader(JetRoverTranscript);
                using var output = new StringWriter();

                int exitCode = BuildProfileCommand.Run(args, input, output);

                Assert.Equal(0, exitCode);
                Assert.True(File.Exists(outputPath));

                RobotArmProfile written = RobotArmProfileJson.Load(outputPath);
                RobotArmProfile expected = RobotArmProfile.JetRoverMeasuredDefault;

                Assert.Equal(expected.Name, written.Name);
                Assert.Equal(expected.HasRotatingBase, written.HasRotatingBase);
                Assert.Equal(expected.BaseHeight, written.BaseHeight, 4);
                Assert.Equal(expected.ProximalLinkLength, written.ProximalLinkLength, 4);
                Assert.Equal(expected.DistalLinkLength, written.DistalLinkLength, 4);
                Assert.Equal(expected.WristJointCount, written.WristJointCount);
                Assert.Equal(expected.HasGripper, written.HasGripper);
                Assert.Equal(expected.GripperCanRotate, written.GripperCanRotate);
                Assert.Equal(expected.JointCount, written.JointCount);
                Assert.Null(written.Validate());

                for (int i = 0; i < expected.Joints.Length; i++)
                {
                    Assert.Equal(expected.Joints[i].MotorId, written.Joints[i].MotorId);
                    Assert.Equal(expected.Joints[i].Role, written.Joints[i].Role);
                    Assert.Equal(expected.Joints[i].WristIndex, written.Joints[i].WristIndex);
                    AssertNullableFloatClose(expected.Joints[i].MinAngleRadians, written.Joints[i].MinAngleRadians);
                    AssertNullableFloatClose(expected.Joints[i].MaxAngleRadians, written.Joints[i].MaxAngleRadians);
                    Assert.Equal(expected.Joints[i].ZeroOffsetRadians, written.Joints[i].ZeroOffsetRadians, 3);
                }
            }
            finally
            {
                if (File.Exists(outputPath))
                {
                    File.Delete(outputPath);
                }
            }
        }

        [Fact]
        public void DecliningTheFinalConfirmation_WritesNoFile()
        {
            string outputPath = TempJsonPath();
            string transcriptDeclined = JetRoverTranscript.Substring(0, JetRoverTranscript.LastIndexOf("y\n")) + "n\n";

            var args = BuildProfileArgs.TryParse(new[] { "--output", outputPath });
            using var input = new StringReader(transcriptDeclined);
            using var output = new StringWriter();

            int exitCode = BuildProfileCommand.Run(args, input, output);

            Assert.NotEqual(0, exitCode);
            Assert.False(File.Exists(outputPath));
        }

        [Fact]
        public void ExistingFileWithoutForce_RefusesToOverwrite()
        {
            string outputPath = TempJsonPath();
            File.WriteAllText(outputPath, "{}");
            try
            {
                var args = BuildProfileArgs.TryParse(new[] { "--output", outputPath });
                using var input = new StringReader(JetRoverTranscript);
                using var output = new StringWriter();

                int exitCode = BuildProfileCommand.Run(args, input, output);

                Assert.NotEqual(0, exitCode);
                Assert.Equal("{}", File.ReadAllText(outputPath)); // untouched
            }
            finally
            {
                File.Delete(outputPath);
            }
        }
    }
}
