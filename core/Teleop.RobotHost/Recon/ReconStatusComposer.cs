using System;
using Teleop.RobotArm.Wire;

namespace Teleop.RobotHost.Recon
{
    /// <summary>
    /// The status the headset is shown (docs/recon-scan-delivery.md section 2's precedence), from what the folder thread read, RobotHost's
    /// auto re-scan setting and the last request's outcome. Pure: every age is the Jetson's UTC now less a file's mtime, both one clock.
    /// </summary>
    public static class ReconStatusComposer
    {
        /// <summary>A Failed pipeline state is shown this long after its write, then the next rules apply.</summary>
        public const long FailedShownMs = 10 * 60 * 1000;

        /// <summary>pipeline.json's <c>listening</c> is believed while the file is younger than this (recon-serve rewrites it every 15 s).</summary>
        public const long ListeningFreshMs = 45_000;

        /// <summary>
        /// The Watching flag: watch.json younger than this (Watch rewrites it at least every 5 s, D3) and judging the offered scan (its
        /// <c>scan_sha256</c> is the offer's), so Watching without SceneChanged reads "watched, no change, for the scan on offer" (D4).
        /// </summary>
        public const long WatchingFreshMs = 10_000;

        /// <summary>
        /// watch.json's verdict decides the state (rules 2 and 3) while the file is younger than this. Older, Watch has stopped, and a
        /// "scene changed" it can no longer clear would stay up for good.
        /// </summary>
        public const long WatchVerdictFreshMs = 60_000;

        /// <summary>Fills <paramref name="into"/> and returns the shown state's and the pipeline's names for robothost.json.</summary>
        public static (string Shown, string Pipeline) Compose(ReconFolderSnapshot snapshot, long nowUtcMs, bool autoRescan, uint lastSequence,
            ReconOutcome lastOutcome, ushort scanPort, ReconStatus into)
        {
            if (snapshot == null) throw new ArgumentNullException(nameof(snapshot));
            if (into == null) throw new ArgumentNullException(nameof(into));

            PipelineDocument? pipeline = snapshot.Pipeline;
            long pipelineAge = pipeline != null ? Math.Max(0, nowUtcMs - pipeline.MtimeUtcMs) : 0;
            bool stale = pipeline != null && pipeline.State == ReconState.Failed && pipelineAge > FailedShownMs;
            if (stale) pipeline = null;
            bool active = pipeline != null && IsActive(pipeline.State);
            string pipelineName = snapshot.Pipeline == null
                ? (snapshot.PipelineInvalid ? "invalid" : "none")
                : stale ? "stale" : Name(snapshot.Pipeline.State);

            WatchDocument? watch = snapshot.Watch;
            long watchAge = watch != null ? Math.Max(0, nowUtcMs - watch.MtimeUtcMs) : long.MaxValue;
            ReconOffer? offer = snapshot.Offer;
            bool watchOnOffer = watch != null && offer != null && watch.ScanSha256.Length > 0 &&
                string.Equals(watch.ScanSha256, offer.Sha256Hex, StringComparison.Ordinal);
            bool verdict = watch != null && watchAge < WatchVerdictFreshMs;

            ReconFlags flags = 0;
            if (pipeline != null)
            {
                if (active && pipeline.VideoInterrupted) flags |= ReconFlags.VideoInterrupted;
                if (active && pipeline.ArmMoves) flags |= ReconFlags.ArmMoves;
                if (pipeline.Auto) flags |= ReconFlags.AutoTriggered;
                if (pipeline.Warning) flags |= ReconFlags.Warning;
            }

            if (snapshot.Pipeline != null)
            {
                if (snapshot.Pipeline.Listening && pipelineAge < ListeningFreshMs) flags |= ReconFlags.PipelineListening;
                if (snapshot.Pipeline.CalibrationReady) flags |= ReconFlags.CalibrationReady;
            }

            if (autoRescan) flags |= ReconFlags.AutoRescan;
            if (offer != null && offer.FromEarlierRun) flags |= ReconFlags.OfferFromEarlierRun;
            if (watchOnOffer && watchAge < WatchingFreshMs) flags |= ReconFlags.Watching;

            into.Flags = flags;
            into.Sequence = lastSequence;
            into.Outcome = lastOutcome;
            into.ElapsedSeconds = ReconStatus.Unknown;
            into.EtaSeconds = ReconStatus.Unknown;
            string text = "";

            bool invalidScan = snapshot.InvalidScan != null && Math.Max(0, nowUtcMs - snapshot.InvalidScanMtimeUtcMs) <= FailedShownMs;
            if (pipeline != null && (active || pipeline.State == ReconState.Failed))
            {
                ShowPipeline(pipeline, pipelineAge, into, out text);
            }
            else if (invalidScan)
            {
                into.State = ReconState.Failed;
                into.Reason = ReconReason.ScanInvalid;
                text = "scan refused: " + snapshot.InvalidScan;
            }
            else if (verdict && watch!.Changed && watchOnOffer)
            {
                into.State = ReconState.SceneChanged;
                into.Reason = ReconReason.None;
                text = watch.Text;
                if (autoRescan && watch.AutoRescanInSeconds.HasValue)
                {
                    double left = watch.AutoRescanInSeconds.Value - watchAge / 1000.0;
                    if (left > 0)
                    {
                        into.Reason = ReconReason.AutoRescanSoon;
                        into.EtaSeconds = Seconds(Math.Ceiling(left));
                    }
                }
            }
            else if (verdict && watch!.NewPlace)
            {
                into.State = ReconState.ScanNeeded;
                into.Reason = ReconReason.None;
                text = watch.Text;
            }
            else if (pipeline != null)
            {
                ShowPipeline(pipeline, pipelineAge, into, out text);
            }
            else
            {
                into.State = offer == null ? ReconState.ScanNeeded : ReconState.Idle;
                into.Reason = ReconReason.None;
            }

            into.SetText(text);
            into.ScanPort = scanPort;
            if (offer != null)
            {
                into.SetSha256(offer.Sha256);
                into.ScanBytes = (uint)offer.Bytes.Length;
                into.ChunkCount = (uint)offer.ChunkCount;
                into.CapturedUtcMs = offer.CapturedUtcMs;
                into.BuiltUtcMs = offer.BuiltUtcMs;
                into.SetScanId(offer.ScanId);
            }
            else
            {
                into.ClearOffer();
            }

            // Changed parts whatever the state, while the verdict is about the offered scan.
            into.SetChangedParts(verdict && watchOnOffer && watch!.Changed ? watch.ChangedParts : ReadOnlySpan<int>.Empty);
            return (Name(into.State), pipelineName);
        }

        /// <summary>Scanning..Delivering: a run is under way.</summary>
        public static bool IsActive(ReconState s) => s >= ReconState.Scanning && s <= ReconState.Delivering;

        /// <summary>The lower-case name robothost.json and pipeline.json use.</summary>
        public static string Name(ReconState s) => s switch
        {
            ReconState.Idle => "idle",
            ReconState.ScanNeeded => "scan_needed",
            ReconState.Scanning => "scanning",
            ReconState.Copying => "copying",
            ReconState.Calibrating => "calibrating",
            ReconState.Building => "building",
            ReconState.Delivering => "delivering",
            ReconState.Delivered => "delivered",
            ReconState.Failed => "failed",
            ReconState.SceneChanged => "scene_changed",
            _ => "unknown",
        };

        private static void ShowPipeline(PipelineDocument p, long ageMs, ReconStatus into, out string text)
        {
            into.State = p.State;
            into.Reason = p.Reason;
            text = p.Text;
            double age = ageMs / 1000.0;
            if (p.ElapsedSeconds.HasValue) into.ElapsedSeconds = Seconds(Math.Max(0, p.ElapsedSeconds.Value) + age);
            if (p.EtaSeconds.HasValue) into.EtaSeconds = Seconds(Math.Max(0, p.EtaSeconds.Value - age));
        }

        private static ushort Seconds(double s) => (ushort)Math.Min(ReconStatus.Unknown - 1, Math.Max(0, Math.Round(s)));
    }
}
