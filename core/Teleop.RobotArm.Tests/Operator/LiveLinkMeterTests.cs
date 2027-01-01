using System;
using System.Collections.Generic;
using Teleop.RobotArm.Operator;
using Xunit;

namespace Teleop.RobotArm.Tests.Operator
{
    /// <summary>The live link health the headset shows (docs/metrics.md §3, "Live link health").</summary>
    public sealed class LiveLinkMeterTests
    {
        private const long Tps = 1_000_000, RobotTps = 1_000_000_000;

        /// <summary>Frames every 20 ms for <paramref name="n"/> frames, each <paramref name="owdMs"/> on the way, the robot's clock 7 s ahead.</summary>
        private static void Feed(LiveLinkMeter m, int n, double owdMs, Func<int, bool>? lost = null, Func<int, double>? extraMs = null)
        {
            for (int i = 0; i < n; i++)
            {
                if (lost != null && lost(i)) continue;
                long sendOp = i * 20 * Tps / 1000;
                long arrival = sendOp + (long)((owdMs + (extraMs?.Invoke(i) ?? 0)) * Tps / 1000);
                m.OnFrame((uint)(1000 + i), (sendOp + 7 * Tps) * (RobotTps / Tps), RobotTps, arrival, sendOp);
            }
        }

        [Fact]
        public void ASteadyLink_HasItsDelay_NoJitter_NoLoss()
        {
            var m = new LiveLinkMeter(Tps);
            Feed(m, 200, 35);
            m.Trim(200 * 20 * Tps / 1000);
            Assert.Equal(35, m.LagMs, 3);
            Assert.Equal(0, m.JitterMs, 6);
            Assert.Equal(0, m.LossFraction, 6);
        }

        [Fact]
        public void LostFrames_AreCountedBySequence_OverTheLastFiveSeconds()
        {
            var m = new LiveLinkMeter(Tps);
            Feed(m, 500, 10, lost: i => i % 10 == 3); // 10 s, one frame in ten lost
            m.Trim(500 * 20 * Tps / 1000);
            Assert.InRange(m.Frames, 220, 230); // the last 5 s only
            Assert.Equal(0.1, m.LossFraction, 2);
        }

        [Fact]
        public void Jitter_IsRfc3550s_AndALateOrDuplicateFrameIsNotCountedTwice()
        {
            var m = new LiveLinkMeter(Tps);
            Feed(m, 400, 10, extraMs: i => i % 2 == 0 ? 0 : 4); // alternating 0 / 4 ms extra: |D| = 4 ms every frame
            Assert.Equal(4, m.JitterMs, 1);
            int before = m.Frames;
            m.OnFrame(1000 + 398, 0, RobotTps, 1, long.MinValue); // a repeat of an old sequence
            Assert.Equal(before, m.Frames);
        }

        [Fact]
        public void ARestartedRobot_RestartsTheWindow_AndLagWaitsForSync()
        {
            var m = new LiveLinkMeter(Tps);
            Feed(m, 50, 10);
            m.OnFrame(5, 0, RobotTps, 2 * Tps, long.MinValue); // the sequence starts again: unsynced
            Assert.Equal(1, m.Frames);
            Assert.True(double.IsNaN(m.LagMs));
        }

        /// <summary>
        /// Frames every 20 ms, handed over in the order they arrive: <paramref name="delayMs"/> after their send. Returns the
        /// last arrival.
        /// </summary>
        private static long FeedByArrival(LiveLinkMeter m, int n, Func<int, double> delayMs, Func<int, bool>? lost = null,
            uint firstSequence = 1000, int copies = 1)
        {
            var frames = new List<(long Arrival, int I)>();
            for (int i = 0; i < n; i++)
            {
                if (lost == null || !lost(i)) frames.Add((i * 20 * Tps / 1000 + (long)(delayMs(i) * Tps / 1000), i));
            }

            frames.Sort();
            foreach ((long arrival, int i) in frames)
            {
                long sendOp = i * 20 * Tps / 1000;
                for (int c = 0; c < copies; c++)
                {
                    m.OnFrame(unchecked(firstSequence + (uint)i), (sendOp + 7 * Tps) * (RobotTps / Tps), RobotTps, arrival, sendOp);
                }
            }

            return frames[^1].Arrival;
        }

        /// <summary>A delay that lets a frame be overtaken by up to five others.</summary>
        private static Func<int, double> Shuffled(int seed)
        {
            var random = new Random(seed);
            return _ => 10 + random.NextDouble() * 100;
        }

        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        public void ShuffledFrames_WithNoneMissing_AreNoLoss(int seed)
        {
            var m = new LiveLinkMeter(Tps);
            m.Trim(FeedByArrival(m, 500, Shuffled(seed)));
            Assert.Equal(0, m.LossFraction);
        }

        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        public void ShuffledFrames_WithEveryFiftiethMissing_AreTwoPercentLoss(int seed)
        {
            var m = new LiveLinkMeter(Tps);
            m.Trim(FeedByArrival(m, 500, Shuffled(seed), lost: i => i % 50 == 25));
            Assert.InRange(m.LossFraction, 0.015, 0.025);
        }

        [Fact]
        public void Duplicates_ChangeNothing()
        {
            var once = new LiveLinkMeter(Tps);
            var thrice = new LiveLinkMeter(Tps);
            once.Trim(FeedByArrival(once, 500, Shuffled(4), lost: i => i % 50 == 25));
            thrice.Trim(FeedByArrival(thrice, 500, Shuffled(4), lost: i => i % 50 == 25, copies: 3));
            Assert.InRange(thrice.LossFraction, 0.015, 0.025);
            Assert.Equal(once.LossFraction, thrice.LossFraction);
            Assert.Equal(once.Frames, thrice.Frames);
            Assert.Equal(once.JitterMs, thrice.JitterMs);
            Assert.Equal(once.LagMs, thrice.LagMs);
        }

        [Fact]
        public void TheSequencesWrap_IsNeitherLossNorARestart()
        {
            var whole = new LiveLinkMeter(Tps);
            whole.Trim(FeedByArrival(whole, 500, Shuffled(5), firstSequence: uint.MaxValue - 399)); // wraps inside the window
            Assert.Equal(0, whole.LossFraction);
            var holed = new LiveLinkMeter(Tps);
            holed.Trim(FeedByArrival(holed, 500, Shuffled(5), lost: i => i % 50 == 25, firstSequence: uint.MaxValue - 399));
            Assert.InRange(holed.LossFraction, 0.015, 0.025);
        }

        [Fact]
        public void ARestart_ForgetsWhichNumbersHadArrived()
        {
            var m = new LiveLinkMeter(Tps);
            FeedByArrival(m, 3000, _ => 10); // every number of the next run has been seen in this one
            m.Trim(FeedByArrival(m, 500, Shuffled(6), lost: i => i % 50 == 25));
            Assert.InRange(m.LossFraction, 0.015, 0.025);
        }

        [Fact]
        public void AMissingNumber_IsLostOnlyOnceItHasHadTimeToArrive_AndNotIfItStillComes()
        {
            var m = new LiveLinkMeter(Tps);
            Feed(m, 200, 10, lost: i => i == 190); // the last frame arrives 180 ms after the missing one was due
            Assert.Equal(0, m.LossFraction);
            long later = (199 * 20 + 10 + 510) * Tps / 1000;
            m.Trim(later);
            Assert.InRange(m.LossFraction, 1 / 201.0, 1 / 199.0);
            m.OnFrame(1190, 0, RobotTps, later, long.MinValue);
            Assert.Equal(0, m.LossFraction);
        }

        [Fact]
        public void LateFrames_EnterNeitherLagNorJitter()
        {
            var m = new LiveLinkMeter(Tps);
            Feed(m, 200, 10, lost: i => i % 10 == 5, extraMs: i => i % 4);
            double lag = m.LagMs, jitter = m.JitterMs;
            for (int i = 5; i < 200; i += 10) m.OnFrame((uint)(1000 + i), 0, RobotTps, 200 * 20 * Tps / 1000, 0);
            Assert.Equal(0, m.LossFraction);
            Assert.Equal(lag, m.LagMs);
            Assert.Equal(jitter, m.JitterMs);
        }

        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        public void AFarJitteryLink_LosingTwoPercentInBursts_ReadsAboutTwoPercent(int seed)
        {
            var m = new LiveLinkMeter(Tps);
            var random = new Random(seed);
            // 300 ms of lag with a normal spread of 60 ms; three frames in a row lost of every 150.
            double Delay(int i) => Math.Max(0, 300 + 60 * Math.Sqrt(-2 * Math.Log(1 - random.NextDouble())) * Math.Cos(2 * Math.PI * random.NextDouble()));
            m.Trim(FeedByArrival(m, 1000, Delay, lost: i => i % 150 >= 70 && i % 150 < 73));
            Assert.InRange(m.LossFraction, 0.01, 0.04);
        }

        [Fact]
        public void Frames_AllocateNothing()
        {
            var m = new LiveLinkMeter(Tps);
            Feed(m, 300, 10);
            int i = 300;
            Teleop.Core.Tests.TestSupport.AllocationAssert.Zero(() =>
            {
                m.OnFrame((uint)(1000 + i), i * 20_000_000L, RobotTps, i * 20_000L + 10_000, i * 20_000L);
                m.OnFrame((uint)(1000 + i - 3), 0, RobotTps, i * 20_000L + 10_000, i * 20_000L); // a late or repeated one
                m.Trim(i * 20_000L);
                _ = m.LagMs + m.LossFraction + m.JitterMs;
                i++;
            }, iterations: 1000);
        }
    }
}
