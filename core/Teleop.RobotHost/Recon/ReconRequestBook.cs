using Teleop.RobotArm.Wire;

namespace Teleop.RobotHost.Recon
{
    /// <summary>
    /// The headset's 0x90 requests (docs/recon-scan-delivery.md section 3): the outcome rules, RobotHost's auto re-scan setting (off at
    /// every start, D2), and de-duplication, since the headset re-sends each request every 0.25 s until the status echoes it. Pure.
    /// </summary>
    public sealed class ReconRequestBook
    {
        private const int Remembered = 8;
        private readonly uint[] _sequences = new uint[Remembered];
        private readonly ReconOutcome[] _outcomes = new ReconOutcome[Remembered];
        private int _next;

        /// <summary>The sequence of the last request answered (0: none), echoed in the status.</summary>
        public uint LastSequence { get; private set; }
        public ReconOutcome LastOutcome { get; private set; }

        /// <summary>Auto re-scan: RobotHost's own setting, which Watch obeys through robothost.json.</summary>
        public bool AutoRescan { get; private set; }

        /// <summary>
        /// Answers a request. <paramref name="fresh"/> is false for a repeated sequence, which gets its first outcome again and is not
        /// logged a second time. <paramref name="logOp"/> is the requests.log op for a fresh accepted request, else null.
        /// <list type="bullet">
        /// <item>Rescan: Busy while a run is under way (Scanning..Delivering); Unavailable unless a pipeline listens and a session
        /// calibration exists (D5); Accepted otherwise.</item>
        /// <item>AutoRescanOff and AutoRescanOn: always Accepted, since the setting lives here.</item>
        /// <item>Any other op: Refused.</item>
        /// </list>
        /// </summary>
        public ReconOutcome Handle(ReconOp op, uint sequence, ReconFlags flags, ReconState shown, out bool fresh, out string? logOp)
        {
            logOp = null;
            for (int i = 0; i < Remembered; i++)
            {
                if (_sequences[i] == sequence && sequence != 0)
                {
                    fresh = false;
                    LastSequence = sequence;
                    LastOutcome = _outcomes[i];
                    return _outcomes[i];
                }
            }

            fresh = true;
            ReconOutcome outcome;
            switch (op)
            {
                case ReconOp.Rescan:
                    if (ReconStatusComposer.IsActive(shown)) outcome = ReconOutcome.Busy;
                    else if ((flags & ReconFlags.PipelineListening) == 0 || (flags & ReconFlags.CalibrationReady) == 0) outcome = ReconOutcome.Unavailable;
                    else
                    {
                        outcome = ReconOutcome.Accepted;
                        logOp = "rescan";
                    }

                    break;
                case ReconOp.AutoRescanOff:
                    AutoRescan = false;
                    outcome = ReconOutcome.Accepted;
                    logOp = "auto-off";
                    break;
                case ReconOp.AutoRescanOn:
                    AutoRescan = true;
                    outcome = ReconOutcome.Accepted;
                    logOp = "auto-on";
                    break;
                default:
                    outcome = ReconOutcome.Refused;
                    break;
            }

            _sequences[_next] = sequence;
            _outcomes[_next] = outcome;
            _next = (_next + 1) % Remembered;
            LastSequence = sequence;
            LastOutcome = outcome;
            return outcome;
        }
    }
}
