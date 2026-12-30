using System;
using System.Collections.Generic;
using System.Globalization;
using System.Security.Cryptography;
using System.Text.Json;
using Teleop.Core.Reconstruction;
using Teleop.RobotArm.Wire;

namespace Teleop.RobotHost.Recon
{
    /// <summary>
    /// <c>pipeline.json</c> as RobotHost last read it (docs/recon-scan-delivery.md section 1): the PC pipeline's state. Unknown keys are
    /// ignored and missing keys take their defaults. <see cref="MtimeUtcMs"/> is the file's write time on the Jetson's clock, which ages
    /// <see cref="ElapsedSeconds"/> and <see cref="EtaSeconds"/> without cross-clock arithmetic.
    /// </summary>
    public sealed class PipelineDocument
    {
        public ReconState State { get; init; } = ReconState.Idle;
        public ReconReason Reason { get; init; }
        public string Text { get; init; } = "";
        public int? ElapsedSeconds { get; init; }
        public int? EtaSeconds { get; init; }
        public bool VideoInterrupted { get; init; }
        public bool ArmMoves { get; init; }
        public bool Auto { get; init; }
        public bool Warning { get; init; }
        public bool Listening { get; init; }
        public bool CalibrationReady { get; init; }
        public long MtimeUtcMs { get; init; }

        /// <summary>The pipeline states <c>pipeline.json</c> may carry, by name. SceneChanged is RobotHost's own and never read.</summary>
        public static readonly IReadOnlyDictionary<string, ReconState> StateNames = new Dictionary<string, ReconState>(StringComparer.Ordinal)
        {
            ["idle"] = ReconState.Idle,
            ["scan_needed"] = ReconState.ScanNeeded,
            ["scanning"] = ReconState.Scanning,
            ["copying"] = ReconState.Copying,
            ["calibrating"] = ReconState.Calibrating,
            ["building"] = ReconState.Building,
            ["delivering"] = ReconState.Delivering,
            ["delivered"] = ReconState.Delivered,
            ["failed"] = ReconState.Failed,
        };

        /// <summary>Parses the file's text; null with <paramref name="why"/> when it is not a v1 pipeline document.</summary>
        public static PipelineDocument? TryParse(string json, long mtimeUtcMs, out string? why)
        {
            why = null;
            try
            {
                using JsonDocument doc = JsonDocument.Parse(json);
                JsonElement root = doc.RootElement;
                if (root.ValueKind != JsonValueKind.Object) return Fail("not an object", out why);
                if (Int(root, "v") != 1) return Fail("not v 1", out why);
                string? stateName = Str(root, "state");
                if (stateName == null || !StateNames.TryGetValue(stateName, out ReconState state)) return Fail($"unknown state '{stateName}'", out why);
                int reason = Int(root, "reason_code") ?? 0;
                return new PipelineDocument
                {
                    State = state,
                    Reason = reason >= 0 && reason <= 255 ? (ReconReason)reason : ReconReason.Other,
                    Text = Str(root, "text") ?? "",
                    ElapsedSeconds = Int(root, "elapsed_s"),
                    EtaSeconds = Int(root, "eta_s"),
                    VideoInterrupted = Bool(root, "video_interrupted"),
                    ArmMoves = Bool(root, "arm_moves"),
                    Auto = Bool(root, "auto"),
                    Warning = Bool(root, "warning"),
                    Listening = Bool(root, "listening"),
                    CalibrationReady = Bool(root, "calibration_ready"),
                    MtimeUtcMs = mtimeUtcMs,
                };
            }
            catch (JsonException e)
            {
                return Fail(e.Message, out why);
            }
        }

        internal static PipelineDocument? Fail(string message, out string? why)
        {
            why = message;
            return null;
        }

        internal static string? Str(JsonElement o, string key) =>
            o.TryGetProperty(key, out JsonElement e) && e.ValueKind == JsonValueKind.String ? e.GetString() : null;

        internal static bool Bool(JsonElement o, string key) => o.TryGetProperty(key, out JsonElement e) && e.ValueKind == JsonValueKind.True;

        internal static int? Int(JsonElement o, string key)
        {
            if (!o.TryGetProperty(key, out JsonElement e) || e.ValueKind != JsonValueKind.Number) return null;
            if (e.TryGetInt32(out int i)) return i;
            return e.TryGetDouble(out double d) && d >= int.MinValue && d <= int.MaxValue ? (int)Math.Round(d) : null;
        }

        internal static double? Double(JsonElement o, string key) =>
            o.TryGetProperty(key, out JsonElement e) && e.ValueKind == JsonValueKind.Number && e.TryGetDouble(out double d) ? d : null;
    }

    /// <summary><c>watch.json</c> as RobotHost last read it (docs/recon-scan-delivery.md section 1): the Watch agent's verdict on the offered scan.</summary>
    public sealed class WatchDocument
    {
        public bool Changed { get; init; }
        public bool NewPlace { get; init; }

        /// <summary>The scan the verdict is about, lower-case hex; empty when Watch has not checked one yet.</summary>
        public string ScanSha256 { get; init; } = "";
        public string Text { get; init; } = "";
        public int[] ChangedParts { get; init; } = Array.Empty<int>();

        /// <summary>Present only while Watch counts down to an auto re-scan.</summary>
        public double? AutoRescanInSeconds { get; init; }
        public long MtimeUtcMs { get; init; }

        public static WatchDocument? TryParse(string json, long mtimeUtcMs, out string? why)
        {
            why = null;
            try
            {
                using JsonDocument doc = JsonDocument.Parse(json);
                JsonElement root = doc.RootElement;
                if (root.ValueKind != JsonValueKind.Object)
                {
                    why = "not an object";
                    return null;
                }

                if (PipelineDocument.Int(root, "v") != 1)
                {
                    why = "not v 1";
                    return null;
                }

                var parts = new List<int>();
                if (root.TryGetProperty("changed_parts", out JsonElement p) && p.ValueKind == JsonValueKind.Array)
                {
                    foreach (JsonElement e in p.EnumerateArray())
                    {
                        if (e.ValueKind == JsonValueKind.Number && e.TryGetInt32(out int i) && i >= 0 && i < ReconStatus.NoPart) parts.Add(i);
                    }
                }

                return new WatchDocument
                {
                    Changed = PipelineDocument.Bool(root, "changed"),
                    NewPlace = PipelineDocument.Bool(root, "new_place"),
                    ScanSha256 = (PipelineDocument.Str(root, "scan_sha256") ?? "").ToLowerInvariant(),
                    Text = PipelineDocument.Str(root, "text") ?? "",
                    ChangedParts = parts.ToArray(),
                    AutoRescanInSeconds = PipelineDocument.Double(root, "auto_rescan_in_s"),
                    MtimeUtcMs = mtimeUtcMs,
                };
            }
            catch (JsonException e)
            {
                why = e.Message;
                return null;
            }
        }
    }

    /// <summary>The scan RobotHost offers: <c>current.tscan</c>'s bytes, checked whole by Core's decoder, and immutable once made.</summary>
    public sealed class ReconOffer
    {
        private ReconOffer(byte[] bytes, byte[] sha256, string scanId, long capturedUtcMs, long builtUtcMs, bool fromEarlierRun)
        {
            Bytes = bytes;
            Sha256 = sha256;
            Sha256Hex = Convert.ToHexString(sha256).ToLowerInvariant();
            Key = BitConverter.ToUInt64(sha256, 0);
            if (!BitConverter.IsLittleEndian) Key = System.Buffers.Binary.BinaryPrimitives.ReverseEndianness(Key);
            ScanId = scanId;
            CapturedUtcMs = capturedUtcMs;
            BuiltUtcMs = builtUtcMs;
            FromEarlierRun = fromEarlierRun;
            ChunkCount = ReconChunkCodec.ChunkCountFor(bytes.Length);
        }

        public byte[] Bytes { get; }
        public byte[] Sha256 { get; }
        public string Sha256Hex { get; }

        /// <summary>The chunk wire's name for the scan: the sha256's first 8 bytes, little-endian.</summary>
        public ulong Key { get; }
        public string ScanId { get; }
        public long CapturedUtcMs { get; }
        public long BuiltUtcMs { get; }
        public int ChunkCount { get; }

        /// <summary>The scan was already in the folder when this RobotHost started (the OfferFromEarlierRun flag).</summary>
        public bool FromEarlierRun { get; }

        /// <summary>Checks <paramref name="bytes"/> as a whole TSCN v1 scan of at most 32 MiB; null with <paramref name="why"/> when it is not one.</summary>
        public static ReconOffer? TryMake(byte[] bytes, bool fromEarlierRun, out string? why)
        {
            why = null;
            if (bytes.Length > ReconChunkCodec.MaxScanBytes)
            {
                why = $"{bytes.Length} bytes, over the {ReconChunkCodec.MaxScanBytes} the chunk wire carries";
                return null;
            }

            ReconScan scan;
            try
            {
                scan = ReconScanDecoder.Decode(bytes);
            }
            catch (ReconScanFormatException e)
            {
                why = e.Message;
                return null;
            }

            return new ReconOffer(bytes, SHA256.HashData(bytes), scan.ScanId, scan.CapturedUtcUnixMs, scan.BuiltUtcUnixMs, fromEarlierRun);
        }

        /// <summary>An offer of any bytes, unchecked: for the scan port's tests, which need sizes the golden scan does not have.</summary>
        /// <summary>A file this program wrote itself.</summary>
        internal static ReconOffer Unchecked(byte[] bytes, string scanId = "test") =>
            new ReconOffer(bytes, SHA256.HashData(bytes), scanId, 0, 0, false);

        public override string ToString() =>
            string.Create(CultureInfo.InvariantCulture, $"scan '{ScanId}', {Bytes.Length} bytes, sha256 {Sha256Hex.Substring(0, 12)}...");
    }

    /// <summary>What the folder thread last read: published whole, so the main loop and the scan thread never see half an update.</summary>
    public sealed class ReconFolderSnapshot
    {
        public static readonly ReconFolderSnapshot Empty = new ReconFolderSnapshot();

        public PipelineDocument? Pipeline { get; init; }

        /// <summary>pipeline.json exists but is not a v1 pipeline document.</summary>
        public bool PipelineInvalid { get; init; }
        public WatchDocument? Watch { get; init; }
        public ReconOffer? Offer { get; init; }

        /// <summary>Why the last <c>current.tscan</c> was refused (the old offer stays), or null.</summary>
        public string? InvalidScan { get; init; }
        public long InvalidScanMtimeUtcMs { get; init; }
    }
}
