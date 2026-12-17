using System;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.Bridge
{
    /// <summary>
    /// The scan pipeline's state as RobotHost reports it (the 0x8F status, docs/recon-scan-delivery.md section 2). The values
    /// are the wire's, so the network link copies them across unchanged. <see cref="None"/> means no status: no link, or a
    /// RobotHost that serves no scans.
    /// </summary>
    public enum ReconLinkState : byte
    {
        None = 0,
        Idle = 1,
        /// <summary>"New place: scan needed": no scan for where the robot is. The first scan sweeps the arm: a PC step.</summary>
        ScanNeeded = 2,
        /// <summary>The Femtos record (and the arm sweeps, with <see cref="ReconLinkFlags.ArmMoves"/>).</summary>
        Scanning = 3,
        Copying = 4,
        Calibrating = 5,
        Building = 6,
        /// <summary>The PC copies the new scan to the robot.</summary>
        Delivering = 7,
        /// <summary>The scan offered is the new one: the headset fetches it.</summary>
        Delivered = 8,
        Failed = 9,
        /// <summary>The change detector says the scene no longer matches the scan offered.</summary>
        SceneChanged = 10,
    }

    /// <summary>
    /// The status's u16 flag bits (docs/recon-scan-delivery.md section 2): the wire's values, copied across unchanged.
    /// </summary>
    [Flags]
    public enum ReconLinkFlags : ushort
    {
        None = 0,
        /// <summary>The robot's camera video is down while the Femtos record.</summary>
        VideoInterrupted = 1 << 0,
        /// <summary>This run's sweep moves the arm.</summary>
        ArmMoves = 1 << 1,
        /// <summary>Started by the change detector or a request, not by the operator at the PC.</summary>
        AutoTriggered = 1 << 2,
        /// <summary>Automatic re-scans are on.</summary>
        AutoRescan = 1 << 3,
        /// <summary>The scan offered was already on the robot when RobotHost started.</summary>
        OfferFromEarlierRun = 1 << 4,
        /// <summary>A re-scan request would be served now (the PC's pipeline is listening).</summary>
        PipelineListening = 1 << 5,
        /// <summary>A calibration warning: the run went on past a failed check.</summary>
        Warning = 1 << 6,
        /// <summary>The change detector is running (its watch file is fresh). Clear: nothing notices a changed scene.</summary>
        Watching = 1 << 7,
        /// <summary>A session calibration exists, so a Femto-only re-scan can run; clear: a full scan from the PC first.</summary>
        CalibrationReady = 1 << 8,
    }

    /// <summary>
    /// The status's reason codes (docs/recon-scan-delivery.md section 2): the wire's values.
    /// </summary>
    public static class ReconLinkReason
    {
        public const byte None = 0;
        public const byte CaptureFailed = 1;
        public const byte CopyFailed = 2;
        public const byte WristCalibFailed = 3;
        public const byte BuildFailed = 4;
        public const byte DeliverFailed = 5;
        public const byte ScanInvalid = 6;
        public const byte Timeout = 7;
        public const byte Cancelled = 8;
        /// <summary>ScanNeeded: a full scan sweeps the arm, so it waits (up to 3 min) for the headset app to close (PLAN D1).</summary>
        public const byte CloseHeadsetApp = 9;
        /// <summary>SceneChanged: an automatic re-scan starts when the ETA (the countdown) runs out unless AUTO is turned off (PLAN D2).</summary>
        public const byte AutoRescanSoon = 10;
        /// <summary>A sweep was aborted because a headset connected to the robot.</summary>
        public const byte HeadsetConnected = 11;
        /// <summary>ScanNeeded: no session calibration yet, so a full scan from the PC comes first.</summary>
        public const byte NoSessionCalibration = 12;
        public const byte Other = 255;
    }

    /// <summary>The answer to the operator's last request, echoed in the status.</summary>
    public enum ReconRequestOutcome : byte
    {
        None = 0,
        Accepted = 1,
        /// <summary>A scan is already running.</summary>
        Busy = 2,
        /// <summary>No pipeline on the PC is listening, or a re-scan was asked for without a session calibration.</summary>
        Unavailable = 3,
        Refused = 4,
    }

    /// <summary>What the app shows of the pipeline; filled by an <see cref="IReconScanLink"/>.</summary>
    public struct ReconLinkStatus
    {
        /// <summary>
        /// A status arrived recently enough to believe (the wire's "fresh": under 3 s old). When it goes stale the link
        /// keeps the last status's fields, so a <see cref="State"/> other than None with Connected false is "link lost".
        /// </summary>
        public bool Connected;
        public ReconLinkState State;
        public ReconLinkFlags Flags;
        /// <summary>The wire's reason code (0 none); <see cref="ReasonText"/> names it.</summary>
        public byte Reason;
        /// <summary>The stage's elapsed time and the time it still needs, in seconds, aged to now; NaN when unknown.</summary>
        public float ElapsedSeconds, EtaSeconds;
        public ReconRequestOutcome LastOutcome;
        /// <summary>The sequence of the request <see cref="LastOutcome"/> answers (0 none).</summary>
        public uint LastSequence;
        /// <summary>The pipeline's own line for the operator (stage detail, or what changed), up to 62 ASCII characters.</summary>
        public string Text;
        /// <summary>The scan offered: its id and size, empty and 0 for none.</summary>
        public string OfferedScanId;
        public long OfferedBytes;
        /// <summary>The headset's own download of the scan offered, 0 to 1; NaN when none is running.</summary>
        public float FetchProgress;
        /// <summary>The headset's last download of the scan offered failed (its checks, or writing it); it retries, waiting longer each time.</summary>
        public bool FetchFailed;
        /// <summary>
        /// The headset gave up on the scan offered after <see cref="ReconScanNetLink.MaxFetchFailures"/> failed downloads: no
        /// more tries until a different scan is offered (the operator is told to deliver it again from the PC).
        /// </summary>
        public bool FetchGaveUp;
        /// <summary>
        /// Up to four parts of the offered scan (the one the change detector compares against; only the scan drawn when its id
        /// is <see cref="OfferedScanId"/>) the change detector names as changed, by their index in the scan file
        /// (PLAN D6, the status's four index bytes, 0xFF dropped); empty when it names a region only (then
        /// <see cref="Text"/> says where).
        /// </summary>
        public int[] ChangedPartIndices;

        public bool Has(ReconLinkFlags flag) => (Flags & flag) != 0;

        /// <summary>No link: what the app shows while it only polls the local file.</summary>
        public static ReconLinkStatus Disconnected => new ReconLinkStatus
        {
            ElapsedSeconds = float.NaN,
            EtaSeconds = float.NaN,
            FetchProgress = float.NaN,
            Text = "",
            OfferedScanId = "",
            ChangedPartIndices = Array.Empty<int>(),
        };

        /// <summary>The pipeline is working on a scan (Scanning to Delivering).</summary>
        public bool Busy => State >= ReconLinkState.Scanning && State <= ReconLinkState.Delivering;

        /// <summary>The wire's reason codes in words (docs/recon-scan-delivery.md section 2).</summary>
        public static string ReasonText(byte reason) => reason switch
        {
            0 => "",
            1 => "capture failed",
            2 => "copy failed",
            3 => "wrist calibration failed",
            4 => "build failed",
            5 => "delivery failed",
            6 => "the scan file was invalid",
            7 => "timed out",
            8 => "cancelled",
            ReconLinkReason.CloseHeadsetApp => "waiting for the headset app to close",
            ReconLinkReason.AutoRescanSoon => "automatic re-scan soon",
            ReconLinkReason.HeadsetConnected => "stopped: a headset connected during the arm sweep",
            ReconLinkReason.NoSessionCalibration => "no calibration for this session yet",
            _ => "failed",
        };
    }

    /// <summary>
    /// The app's side of the scan pipeline (docs/recon-scan-delivery.md): its status, and the operator's two requests.
    /// Whatever implements it also fetches new scans and writes them where <see cref="ReconSceneBridge"/> polls
    /// (<see cref="ReconScanStore.Install"/>), so the loader needs nothing from it. Without one the app polls the local
    /// file only (<c>just push-galaxy-scene</c>) and shows no pipeline state.
    /// </summary>
    /// <remarks>
    /// The two requests share one sequence and one request in flight (the joint link's side channel): each returns the
    /// sequence it was sent under, or 0 when it was not sent because another request still waits for its answer (or no status
    /// has come). A request's answer is <see cref="ReconLinkStatus.LastOutcome"/> once <see cref="ReconLinkStatus.LastSequence"/>
    /// equals that sequence; <see cref="ReconRequestTimedOut"/> equal to it means the robot never answered.
    /// </remarks>
    public interface IReconScanLink
    {
        ReconLinkStatus Status { get; }

        /// <summary>Asks for a Femto-only re-scan (no arm motion, no calibration): the request's sequence, 0 when not sent.</summary>
        uint RequestRescan();

        /// <summary>
        /// Turns automatic re-scans on or off: the request's sequence, 0 when not sent. RobotHost holds the setting (off at
        /// each start); the app shows <see cref="ReconLinkFlags.AutoRescan"/>, never a local copy. Off during an
        /// AutoRescanSoon countdown cancels it.
        /// </summary>
        uint RequestAutoRescan(bool on);

        /// <summary>The sequence of the last request sent (0: none yet).</summary>
        uint ReconSequence { get; }

        /// <summary>The sequence of the last request the robot never answered (0: none).</summary>
        uint ReconRequestTimedOut { get; }
    }
}
