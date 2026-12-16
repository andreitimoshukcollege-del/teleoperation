using Teleop.RobotArm.Wire;
using Teleop.RobotHost.Recon;

namespace Teleop.RobotHost.Tests.Recon
{
    /// <summary>docs/recon-scan-delivery.md section 2's precedence, and the files' freshness rules from section 1.</summary>
    public sealed class ReconStatusComposerTests
    {
        private const long Now = 1_800_000_000_000;
        private static readonly ReconOffer Offer = ReconOffer.Unchecked(new byte[3000], "scene-a");

        private static PipelineDocument Pipeline(ReconState state, long ageMs = 0, ReconReason reason = ReconReason.None, string text = "",
            int? elapsed = null, int? eta = null, bool listening = false, bool calib = false, bool armMoves = false, bool video = false,
            bool auto = false, bool warning = false) => new PipelineDocument
        {
            State = state, Reason = reason, Text = text, ElapsedSeconds = elapsed, EtaSeconds = eta, Listening = listening,
            CalibrationReady = calib, ArmMoves = armMoves, VideoInterrupted = video, Auto = auto, Warning = warning, MtimeUtcMs = Now - ageMs,
        };

        private static WatchDocument Watch(bool changed = false, bool newPlace = false, string? sha = null, long ageMs = 0, double? countdown = null,
            string text = "", int[]? parts = null) => new WatchDocument
        {
            Changed = changed, NewPlace = newPlace, ScanSha256 = sha ?? Offer.Sha256Hex, AutoRescanInSeconds = countdown, Text = text,
            ChangedParts = parts ?? System.Array.Empty<int>(), MtimeUtcMs = Now - ageMs,
        };

        private static (ReconStatus Status, string Shown, string Pipeline) Compose(ReconFolderSnapshot s, bool auto = false)
        {
            var status = new ReconStatus();
            (string shown, string pipeline) = ReconStatusComposer.Compose(s, Now, auto, 7, ReconOutcome.Accepted, 6006, status);
            return (status, shown, pipeline);
        }

        [Fact]
        public void NoFiles_NoScan_IsScanNeeded_AndWithAScan_Idle()
        {
            var (none, shown, pipeline) = Compose(new ReconFolderSnapshot());
            Assert.Equal(ReconState.ScanNeeded, none.State);
            Assert.Equal("scan_needed", shown);
            Assert.Equal("none", pipeline);
            Assert.False(none.HasOffer);
            Assert.Equal(6006, none.ScanPort);
            Assert.Equal(7u, none.Sequence);
            Assert.Equal(ReconOutcome.Accepted, none.Outcome);

            var (idle, _, _) = Compose(new ReconFolderSnapshot { Offer = Offer });
            Assert.Equal(ReconState.Idle, idle.State);
            Assert.Equal(3000u, idle.ScanBytes);
            Assert.Equal(3u, idle.ChunkCount);
            Assert.Equal("scene-a", idle.ScanId);
            Assert.Equal(Offer.Key, idle.Key);
        }

        [Fact]
        public void AnActivePipeline_WinsOverWatch_WithItsAgedElapsedAndEta()
        {
            var s = new ReconFolderSnapshot
            {
                Offer = Offer,
                Pipeline = Pipeline(ReconState.Building, ageMs: 4000, text: "build: 3/7 parts", elapsed: 41, eta: 180, armMoves: true, video: true),
                Watch = Watch(changed: true),
            };
            var (st, shown, pipeline) = Compose(s);
            Assert.Equal(ReconState.Building, st.State);
            Assert.Equal("building", shown);
            Assert.Equal("building", pipeline);
            Assert.Equal(45, st.ElapsedSeconds);
            Assert.Equal(176, st.EtaSeconds);
            Assert.Equal("build: 3/7 parts", st.Text);
            Assert.True(st.Flags.HasFlag(ReconFlags.ArmMoves));
            Assert.True(st.Flags.HasFlag(ReconFlags.VideoInterrupted));
        }

        [Fact]
        public void ArmMovesAndVideo_CountOnlyWhileARunIsUnderWay()
        {
            var (st, _, _) = Compose(new ReconFolderSnapshot { Pipeline = Pipeline(ReconState.Delivered, armMoves: true, video: true, auto: true, warning: true) });
            Assert.False(st.Flags.HasFlag(ReconFlags.ArmMoves));
            Assert.False(st.Flags.HasFlag(ReconFlags.VideoInterrupted));
            Assert.True(st.Flags.HasFlag(ReconFlags.AutoTriggered));
            Assert.True(st.Flags.HasFlag(ReconFlags.Warning));
        }

        [Fact]
        public void Failed_IsShownTenMinutes_ThenIsStale()
        {
            var fresh = new ReconFolderSnapshot { Offer = Offer, Pipeline = Pipeline(ReconState.Failed, ageMs: 9 * 60_000, reason: ReconReason.BuildFailed) };
            var (st, _, pipeline) = Compose(fresh);
            Assert.Equal(ReconState.Failed, st.State);
            Assert.Equal(ReconReason.BuildFailed, st.Reason);
            Assert.Equal("failed", pipeline);

            var old = new ReconFolderSnapshot { Offer = Offer, Pipeline = Pipeline(ReconState.Failed, ageMs: 11 * 60_000, reason: ReconReason.BuildFailed, warning: true) };
            var (st2, shown2, pipeline2) = Compose(old);
            Assert.Equal(ReconState.Idle, st2.State);
            Assert.Equal("idle", shown2);
            Assert.Equal("stale", pipeline2);
            Assert.False(st2.Flags.HasFlag(ReconFlags.Warning));
        }

        [Fact]
        public void WatchChanged_OnTheOfferedScan_IsSceneChanged_WithItsParts()
        {
            var s = new ReconFolderSnapshot { Offer = Offer, Pipeline = Pipeline(ReconState.Delivered), Watch = Watch(changed: true, text: "box moved", parts: new[] { 2, 5 }) };
            var (st, shown, _) = Compose(s);
            Assert.Equal(ReconState.SceneChanged, st.State);
            Assert.Equal("scene_changed", shown);
            Assert.Equal(ReconReason.None, st.Reason);
            Assert.Equal("box moved", st.Text);
            Assert.Equal(new byte[] { 2, 5, ReconStatus.NoPart, ReconStatus.NoPart }, st.ChangedParts.ToArray());
            Assert.True(st.Flags.HasFlag(ReconFlags.Watching));
        }

        [Fact]
        public void WatchChanged_OnAnotherScan_CountsForNothing()
        {
            var s = new ReconFolderSnapshot { Offer = Offer, Pipeline = Pipeline(ReconState.Delivered), Watch = Watch(changed: true, sha: new string('0', 64), parts: new[] { 1 }) };
            var (st, _, _) = Compose(s);
            Assert.Equal(ReconState.Delivered, st.State);
            Assert.Equal(ReconStatus.NoPart, st.ChangedParts[0]);
        }

        [Fact]
        public void Watching_NeedsAFreshFile_OnTheOfferedScan()
        {
            // Fresh and on the offer: Watching without SceneChanged, "watched, no change, for the scan on offer" (D4).
            var match = Compose(new ReconFolderSnapshot { Offer = Offer, Pipeline = Pipeline(ReconState.Delivered), Watch = Watch(ageMs: 9_000) }).Status;
            Assert.True(match.Flags.HasFlag(ReconFlags.Watching));
            Assert.Equal(ReconState.Delivered, match.State);

            // Stale (10 s or older): Watch may have stopped.
            var stale = Compose(new ReconFolderSnapshot { Offer = Offer, Pipeline = Pipeline(ReconState.Delivered), Watch = Watch(ageMs: 10_000) }).Status;
            Assert.False(stale.Flags.HasFlag(ReconFlags.Watching));

            // Fresh but about another scan, or about none yet (no scan_sha256 until Watch has compared, D4).
            var other = Compose(new ReconFolderSnapshot { Offer = Offer, Pipeline = Pipeline(ReconState.Delivered), Watch = Watch(sha: new string('0', 64)) }).Status;
            Assert.False(other.Flags.HasFlag(ReconFlags.Watching));
            var none = Compose(new ReconFolderSnapshot { Offer = Offer, Pipeline = Pipeline(ReconState.Delivered), Watch = Watch(sha: "") }).Status;
            Assert.False(none.Flags.HasFlag(ReconFlags.Watching));

            // Nothing offered: nothing to judge.
            var noOffer = Compose(new ReconFolderSnapshot { Pipeline = Pipeline(ReconState.Idle), Watch = Watch() }).Status;
            Assert.False(noOffer.Flags.HasFlag(ReconFlags.Watching));
        }

        [Fact]
        public void TheCountdown_ShowsOnlyWithAutoRescanOn_AgedByMtime()
        {
            var s = new ReconFolderSnapshot { Offer = Offer, Watch = Watch(changed: true, ageMs: 2000, countdown: 5) };
            var (on, _, _) = Compose(s, auto: true);
            Assert.Equal(ReconReason.AutoRescanSoon, on.Reason);
            Assert.Equal(3, on.EtaSeconds);
            Assert.True(on.Flags.HasFlag(ReconFlags.AutoRescan));

            var (off, _, _) = Compose(s, auto: false);
            Assert.Equal(ReconState.SceneChanged, off.State);
            Assert.Equal(ReconReason.None, off.Reason);
            Assert.Equal(ReconStatus.Unknown, off.EtaSeconds);

            var run = new ReconFolderSnapshot { Offer = Offer, Watch = Watch(changed: true, ageMs: 6000, countdown: 5) };
            Assert.Equal(ReconReason.None, Compose(run, auto: true).Status.Reason);
        }

        [Fact]
        public void NewPlace_IsScanNeeded_AndAnOldWatchFile_DecidesNothing()
        {
            var s = new ReconFolderSnapshot { Offer = Offer, Pipeline = Pipeline(ReconState.Delivered), Watch = Watch(newPlace: true, text: "left Femto moved: recalibrate", ageMs: 9000) };
            var (st, _, _) = Compose(s);
            Assert.Equal(ReconState.ScanNeeded, st.State);
            Assert.Equal("left Femto moved: recalibrate", st.Text);
            Assert.True(st.Flags.HasFlag(ReconFlags.Watching));

            var old = new ReconFolderSnapshot { Offer = Offer, Pipeline = Pipeline(ReconState.Delivered), Watch = Watch(newPlace: true, ageMs: 61_000) };
            var (st2, _, _) = Compose(old);
            Assert.Equal(ReconState.Delivered, st2.State);
            Assert.False(st2.Flags.HasFlag(ReconFlags.Watching));
        }

        [Fact]
        public void Listening_IsBelievedFor45Seconds_CalibrationReadyWhileTheFileSaysSo()
        {
            var (fresh, _, _) = Compose(new ReconFolderSnapshot { Pipeline = Pipeline(ReconState.Idle, ageMs: 44_000, listening: true, calib: true) });
            Assert.True(fresh.Flags.HasFlag(ReconFlags.PipelineListening));
            Assert.True(fresh.Flags.HasFlag(ReconFlags.CalibrationReady));
            var (old, _, _) = Compose(new ReconFolderSnapshot { Pipeline = Pipeline(ReconState.Idle, ageMs: 46_000, listening: true, calib: true) });
            Assert.False(old.Flags.HasFlag(ReconFlags.PipelineListening));
            Assert.True(old.Flags.HasFlag(ReconFlags.CalibrationReady));
        }

        [Fact]
        public void ARefusedScan_IsFailedScanInvalid_KeepsTheOldOffer_UnlessARunIsUnderWay()
        {
            var s = new ReconFolderSnapshot { Offer = Offer, InvalidScan = "not a scan file (magic)", InvalidScanMtimeUtcMs = Now - 1000 };
            var (st, _, _) = Compose(s);
            Assert.Equal(ReconState.Failed, st.State);
            Assert.Equal(ReconReason.ScanInvalid, st.Reason);
            Assert.True(st.HasOffer);
            Assert.StartsWith("scan refused: not a scan", st.Text);

            var running = new ReconFolderSnapshot { Offer = Offer, Pipeline = Pipeline(ReconState.Delivering), InvalidScan = "x", InvalidScanMtimeUtcMs = Now };
            Assert.Equal(ReconState.Delivering, Compose(running).Status.State);
        }

        [Fact]
        public void FromEarlierRun_AndAnInvalidPipelineFile_AreReported()
        {
            ReconOffer early = ReconOffer.TryMake(System.IO.File.ReadAllBytes(ReconFolderTests.GoldenPath), fromEarlierRun: true, out _)!;
            var (st, _, pipeline) = Compose(new ReconFolderSnapshot { Offer = early, PipelineInvalid = true });
            Assert.True(st.Flags.HasFlag(ReconFlags.OfferFromEarlierRun));
            Assert.Equal("invalid", pipeline);
            Assert.Equal(1797355234567, st.CapturedUtcMs);
            Assert.Equal(1797363095123, st.BuiltUtcMs);
        }
    }
}
