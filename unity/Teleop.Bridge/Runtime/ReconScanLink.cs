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

    /// <summary>The status's flag bits (docs/recon-scan-delivery.md section 2).</summary>
    [Flags]
    public enum ReconLinkFlags : byte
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
    }

    /// <summary>The answer to the operator's last request, echoed in the status.</summary>
    public enum ReconRequestOutcome : byte
    {
        None = 0,
        Accepted = 1,
        /// <summary>A scan is already running.</summary>
        Busy = 2,
        /// <summary>No pipeline on the PC is listening for requests.</summary>
        Unavailable = 3,
        Refused = 4,
    }

    /// <summary>What the app shows of the pipeline; filled by an <see cref="IReconScanLink"/>.</summary>
    public struct ReconLinkStatus
    {
        /// <summary>A status arrived recently enough to believe (the wire's "fresh": under 3 s old).</summary>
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
        /// <summary>Scan parts the change detector names as changed (none in protocol v1).</summary>
        public string[] ChangedParts;

        public bool Has(ReconLinkFlags flag) => (Flags & flag) != 0;

        /// <summary>No link: what the app shows while it only polls the local file.</summary>
        public static ReconLinkStatus Disconnected => new ReconLinkStatus
        {
            ElapsedSeconds = float.NaN,
            EtaSeconds = float.NaN,
            FetchProgress = float.NaN,
            Text = "",
            OfferedScanId = "",
            ChangedParts = Array.Empty<string>(),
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
            _ => "failed",
        };
    }

    /// <summary>
    /// The app's side of the scan pipeline (docs/recon-scan-delivery.md): its status, and the operator's two requests.
    /// Whatever implements it also fetches new scans and writes them where <see cref="ReconSceneBridge"/> polls
    /// (<see cref="ReconScanStore.Install"/>), so the loader needs nothing from it. Without one the app polls the local
    /// file only (<c>just push-galaxy-scene</c>) and shows no pipeline state.
    /// </summary>
    public interface IReconScanLink
    {
        ReconLinkStatus Status { get; }

        /// <summary>Asks for a Femto-only re-scan (no arm motion, no calibration). Answered in <see cref="ReconLinkStatus.LastOutcome"/>.</summary>
        void RequestRescan();

        /// <summary>Turns automatic re-scans on or off. Seen in <see cref="ReconLinkFlags.AutoRescan"/>.</summary>
        void RequestAutoRescan(bool on);
    }
}
