using Teleop.Core.Types;
using Teleop.RobotHost.Recon;
using Xunit;

namespace Teleop.RobotHost.Tests.Recon
{
    public sealed class ArmIdleTrackerTests
    {
        private const long Tps = 1_000_000_000; // ns, as Stopwatch on Linux

        private static JointSample[] Arm(float a, float b = 0.5f, float gripper = 0.2f) => new[]
        {
            new JointSample(1, a, true), new JointSample(2, b, true), new JointSample(3, -0.3f, true),
            new JointSample(4, 1.0f, true), new JointSample(5, 0.1f, true), new JointSample(10, gripper, false),
        };

        [Fact]
        public void BeforeAnySample_ThereIsNoReport()
        {
            Assert.Null(new ArmIdleTracker(Tps).Report());
        }

        [Fact]
        public void AStillArm_StaysIdleSinceItsFirstSample_AndTheRowsSpanTheWindow()
        {
            var t = new ArmIdleTracker(Tps);
            t.Observe(10 * Tps, Arm(0.100f));
            t.Observe(11 * Tps, Arm(0.105f));
            t.Observe(12 * Tps, Arm(0.098f));
            ArmIdleReport r = t.Report()!;
            Assert.Equal(10.0, r.IdleSinceMonoS);
            Assert.Equal(12.0, r.LastSampleMonoS);
            Assert.Equal(6, r.Motors.Length);
            Assert.Equal(1, r.Motors[0].MotorId);
            Assert.Equal(0.098f, r.Motors[0].Last);
            Assert.Equal(0.098f, r.Motors[0].Min);
            Assert.Equal(0.105f, r.Motors[0].Max);
            Assert.True(r.Motors[0].Sensed);
            Assert.False(r.Motors[5].Sensed);
            Assert.Equal(1, t.Restarts);
        }

        [Fact]
        public void AWatchedMotorMovingPastTheThreshold_StartsANewWindowAtThatSample()
        {
            var t = new ArmIdleTracker(Tps);
            t.Observe(10 * Tps, Arm(0.10f));
            t.Observe(11 * Tps, Arm(0.11f));
            t.Observe(12 * Tps, Arm(0.13f)); // 0.03 rad from the window's minimum
            ArmIdleReport r = t.Report()!;
            Assert.Equal(12.0, r.IdleSinceMonoS);
            Assert.Equal(0.13f, r.Motors[0].Min);
            Assert.Equal(0.13f, r.Motors[0].Max);
            Assert.Equal(2, t.Restarts);
        }

        [Fact]
        public void ASlowDrift_IsJudgedOverTheWholeWindow_NotSampleToSample()
        {
            var t = new ArmIdleTracker(Tps);
            for (int i = 0; i < 30; i++) t.Observe((10 + i) * Tps, Arm(0.001f * i));
            // 0.001 rad a sample: the window restarts once its range passes 0.0175 rad, at sample 18.
            Assert.Equal(28.0, t.Report()!.IdleSinceMonoS);
        }

        [Fact]
        public void UnwatchedMotors_DoNotEndTheWindow_ButTheirRangesAreReported()
        {
            var t = new ArmIdleTracker(Tps);
            t.Observe(10 * Tps, Arm(0.1f, gripper: 0.0f));
            t.Observe(11 * Tps, Arm(0.1f, gripper: 0.9f));
            ArmIdleReport r = t.Report()!;
            Assert.Equal(10.0, r.IdleSinceMonoS);
            Assert.Equal(0.9f, r.Motors[5].Max);
        }

        [Fact]
        public void OlderOrRepeatedSamples_AreIgnored()
        {
            var t = new ArmIdleTracker(Tps);
            t.Observe(10 * Tps, Arm(0.1f));
            t.Observe(10 * Tps, Arm(0.5f));
            t.Observe(9 * Tps, Arm(0.5f));
            ArmIdleReport r = t.Report()!;
            Assert.Equal(10.0, r.LastSampleMonoS);
            Assert.Equal(0.1f, r.Motors[0].Max);
        }

        [Fact]
        public void AChangedMotorSet_StartsANewWindow()
        {
            var t = new ArmIdleTracker(Tps);
            t.Observe(10 * Tps, Arm(0.1f));
            t.Observe(11 * Tps, new[] { new JointSample(1, 0.1f, true) });
            Assert.Equal(11.0, t.Report()!.IdleSinceMonoS);
            Assert.Single(t.Report()!.Motors);
        }

        [Fact]
        public void Observe_DoesNotAllocate()
        {
            var t = new ArmIdleTracker(Tps);
            JointSample[] a = Arm(0.1f), b = Arm(0.5f);
            t.Observe(1, a);
            long before = System.GC.GetAllocatedBytesForCurrentThread();
            for (int i = 2; i < 1000; i++) t.Observe(i, (i & 64) == 0 ? a : b);
            Assert.Equal(before, System.GC.GetAllocatedBytesForCurrentThread());
        }

        [Fact]
        public void TheHeartbeat_CarriesTheArmBlock()
        {
            string dir = System.IO.Path.Combine(System.IO.Path.GetTempPath(), "arm-idle-" + System.Guid.NewGuid().ToString("N"));
            try
            {
                var t = new ArmIdleTracker(Tps);
                t.Observe(10 * Tps + 250_000_000, Arm(0.1f));
                t.Observe(12 * Tps, Arm(0.1f));
                using (var folder = new ReconFolder(dir, () => 1000))
                {
                    folder.Publish(new ReconHeartbeat(false, null, "none", null, false, null, "", "idle", "none", t.Report()));
                    folder.PollOnce();
                }

                System.Text.Json.JsonElement arm = System.Text.Json.JsonDocument
                    .Parse(System.IO.File.ReadAllText(System.IO.Path.Combine(dir, ReconFolder.HeartbeatFile))).RootElement.GetProperty("arm");
                Assert.Equal(10.25, arm.GetProperty("idle_since_mono_s").GetDouble());
                Assert.Equal(12.0, arm.GetProperty("last_sample_mono_s").GetDouble());
                Assert.Equal(ArmIdleTracker.DefaultThresholdRad, arm.GetProperty("threshold_rad").GetDouble());
                System.Text.Json.JsonElement m = arm.GetProperty("motors")[0];
                Assert.Equal(1, m.GetProperty("motor").GetInt32());
                Assert.True(m.GetProperty("sensed").GetBoolean());
                Assert.Equal(0.1, m.GetProperty("last").GetDouble(), 5);
                Assert.Equal(6, arm.GetProperty("motors").GetArrayLength());
            }
            finally
            {
                foreach (string f in System.IO.Directory.GetFiles(dir)) System.IO.File.Delete(f);
                System.IO.Directory.Delete(dir);
            }
        }

        [Fact]
        public void WithoutFeedback_TheArmBlockIsNull()
        {
            string dir = System.IO.Path.Combine(System.IO.Path.GetTempPath(), "arm-idle-" + System.Guid.NewGuid().ToString("N"));
            try
            {
                using (var folder = new ReconFolder(dir, () => 1000))
                {
                    folder.Publish(new ReconHeartbeat(false, null, "none", null, false, null, "", "idle", "none"));
                    folder.PollOnce();
                }

                Assert.Contains("\"arm\":null", System.IO.File.ReadAllText(System.IO.Path.Combine(dir, ReconFolder.HeartbeatFile)));
            }
            finally
            {
                foreach (string f in System.IO.Directory.GetFiles(dir)) System.IO.File.Delete(f);
                System.IO.Directory.Delete(dir);
            }
        }
    }
}
