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
        public void ANaNSample_IsNoReading_AndDoesNotBlindTheMotor()
        {
            // Review 2026-12-17 #7: a NaN used to seed the range with NaN, after which no move on that motor was ever seen.
            var t = new ArmIdleTracker(Tps);
            t.Observe(10 * Tps, Arm(0.1f));
            t.Observe(11 * Tps, Arm(float.NaN));
            t.Observe(12 * Tps, Arm(0.1f));
            Assert.Equal(1, t.Restarts);
            Assert.Equal(0.1f, t.Report()!.Motors[0].Last);
            t.Observe(13 * Tps, Arm(1.6f));
            Assert.Equal(2, t.Restarts);
            Assert.Equal(13.0, t.Report()!.IdleSinceMonoS);
        }

        [Fact]
        public void AMotorThatStartsWithNaN_IsSeededByItsFirstRealReading()
        {
            var t = new ArmIdleTracker(Tps);
            t.Observe(10 * Tps, Arm(float.NaN));
            t.Observe(11 * Tps, Arm(0.1f));
            t.Observe(12 * Tps, Arm(0.1f));
            Assert.Equal(1, t.Restarts);
            Assert.Equal(10.0, t.Report()!.IdleSinceMonoS);
            t.Observe(13 * Tps, Arm(0.5f));
            Assert.Equal(2, t.Restarts);
        }

        [Fact]
        public void NaNReadings_DoNotAdvanceTheBlocksCoverage()
        {
            var t = new ArmIdleTracker(Tps);
            t.Observe(10 * Tps, Arm(0.1f));
            t.Observe(11 * Tps, Arm(float.NaN));
            t.Observe(12 * Tps, Arm(float.PositiveInfinity));
            Assert.Equal(12 * Tps, t.LastSampleTicks);
            Assert.Equal(10.0, t.Report()!.LastSampleMonoS);
        }

        [Fact]
        public void AWatchedMotorWhoseReadsStopped_HoldsTheBlocksLastSampleBack()
        {
            // Review 2026-12-17 #8: any motor reporting advanced last_sample, so a silent motor 2 looked idle on its frozen value.
            var t = new ArmIdleTracker(Tps);
            long never = long.MinValue;
            t.Observe(10 * Tps, Arm(0.1f), new[] { 10 * Tps, 10 * Tps, 10 * Tps, 10 * Tps, 10 * Tps, never });
            t.Observe(11 * Tps, Arm(0.1f), new[] { 11 * Tps, 10 * Tps, 11 * Tps, 11 * Tps, 11 * Tps, never });
            t.Observe(12 * Tps, Arm(0.1f), new[] { 12 * Tps, 10 * Tps, 12 * Tps, 12 * Tps, 12 * Tps, never });
            Assert.Equal(12 * Tps, t.LastSampleTicks);
            Assert.Equal(10.0, t.Report()!.LastSampleMonoS);
            // Motor 2 reads again: covered to the newest sample.
            t.Observe(13 * Tps, Arm(0.1f), new[] { 13 * Tps, 13 * Tps, 13 * Tps, 13 * Tps, 13 * Tps, never });
            Assert.Equal(13.0, t.Report()!.LastSampleMonoS);
        }

        [Fact]
        public void AnUnwatchedSilentMotor_DoesNotHoldTheBlockBack()
        {
            var t = new ArmIdleTracker(Tps);
            t.Observe(10 * Tps, Arm(0.1f), new[] { 10 * Tps, 10 * Tps, 10 * Tps, 10 * Tps, 5 * Tps, long.MinValue });
            Assert.Equal(10.0, t.Report()!.LastSampleMonoS);
        }

        [Fact]
        public void ANeverFiniteMotor_IsWrittenAsNull()
        {
            string dir = System.IO.Path.Combine(System.IO.Path.GetTempPath(), "arm-idle-" + System.Guid.NewGuid().ToString("N"));
            try
            {
                var t = new ArmIdleTracker(Tps);
                t.Observe(10 * Tps, Arm(float.NaN));
                using (var folder = new ReconFolder(dir, () => 1000))
                {
                    folder.Publish(new ReconHeartbeat(false, null, "none", null, false, null, "", "idle", "none", t.Report()));
                    folder.PollOnce();
                }

                System.Text.Json.JsonElement arm = System.Text.Json.JsonDocument
                    .Parse(System.IO.File.ReadAllText(System.IO.Path.Combine(dir, ReconFolder.HeartbeatFile))).RootElement.GetProperty("arm");
                System.Text.Json.JsonElement m = arm.GetProperty("motors")[0];
                Assert.Equal(System.Text.Json.JsonValueKind.Null, m.GetProperty("last").ValueKind);
                Assert.Equal(System.Text.Json.JsonValueKind.Null, m.GetProperty("min").ValueKind);
                Assert.Equal(0.5, arm.GetProperty("motors")[1].GetProperty("last").GetDouble(), 5);
                // No real reading on motor 1: the block covers nothing, so a reader sees it as stale.
                Assert.True(arm.GetProperty("last_sample_mono_s").GetDouble() < 0);
            }
            finally
            {
                foreach (string f in System.IO.Directory.GetFiles(dir)) System.IO.File.Delete(f);
                System.IO.Directory.Delete(dir);
            }
        }

        [Fact]
        public void Observe_DoesNotAllocate()
        {
            var t = new ArmIdleTracker(Tps);
            JointSample[] a = Arm(0.1f), b = Arm(0.5f);
            long[] ticks = { 1, 1, 1, 1, 1, long.MinValue };
            t.Observe(1, a);
            long before = System.GC.GetAllocatedBytesForCurrentThread();
            for (int i = 2; i < 1000; i++) t.Observe(i, (i & 64) == 0 ? a : b);
            for (int i = 1000; i < 2000; i++) { ticks[0] = i; t.Observe(i, (i & 64) == 0 ? a : b, ticks); }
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
