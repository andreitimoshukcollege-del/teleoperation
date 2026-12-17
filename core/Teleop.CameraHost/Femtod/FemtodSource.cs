using System.Net.Sockets;

namespace Teleop.CameraHost.Femtod
{
    /// <summary>The <c>--device femtod:&lt;label&gt;</c> settings (docs/adr/0014 amendment 8).</summary>
    internal sealed class FemtodOptions
    {
        public const string DefaultRunDirectory = "/run/teleop-femtod";

        public FemtodOptions(string label, string runDirectory, string? fallbackDevice, double fallbackTimeoutSeconds)
        {
            Label = label;
            RunDirectory = runDirectory;
            FallbackDevice = fallbackDevice;
            FallbackTimeoutSeconds = fallbackTimeoutSeconds;
        }

        public string Label { get; }

        public string RunDirectory { get; }

        /// <summary>The camera's V4L2 node for the fallback (its stable /dev/v4l/by-path name), or null for none.</summary>
        public string? FallbackDevice { get; }

        public double FallbackTimeoutSeconds { get; }

        public string TapPath => Path.Combine(RunDirectory, $"tap-{Label}.sock");

        public string ControlPath => Path.Combine(RunDirectory, "control.sock");

        /// <summary>A label is what the service's config maps a serial to: letters, digits, '-' and '_'.</summary>
        public static bool IsValidLabel(string label) =>
            label.Length > 0 && label.All(c => char.IsAsciiLetterOrDigit(c) || c == '-' || c == '_');
    }

    /// <summary>
    /// The I/O around <see cref="FemtodFallbackPolicy"/> for <see cref="ServeCommand"/>'s loop: it opens the tap or, while
    /// the service is down, the camera through V4L2; asks <c>status</c> when the policy says so; and tells the loop when
    /// to close what it holds because the source changed. Every transition is logged.
    /// </summary>
    internal sealed class FemtodSource
    {
        private readonly FemtodOptions _options;
        private readonly Action<string> _log;
        private readonly int _statusTimeoutMilliseconds;
        private string? _lastTapError;
        private string? _lastStatusError;
        private string? _lastStatusSummary;
        private bool _warnedNoFallback;

        public FemtodSource(FemtodOptions options, Func<long> clock, long ticksPerSecond, Action<string> log,
            int statusTimeoutMilliseconds = 500, double statusIntervalSeconds = FemtodFallbackPolicy.DefaultStatusIntervalSeconds)
        {
            _options = options;
            _log = log;
            _statusTimeoutMilliseconds = statusTimeoutMilliseconds;
            Policy = new FemtodFallbackPolicy(clock, ticksPerSecond, options.FallbackTimeoutSeconds, options.FallbackDevice != null,
                statusIntervalSeconds);
        }

        public FemtodFallbackPolicy Policy { get; }

        public FemtodOptions Options => _options;

        /// <summary>For the stats line.</summary>
        public string SourceName => Policy.Source == FemtodSourceKind.Tap
            ? $"femtod tap {_options.Label}"
            : $"V4L2 fallback {_options.FallbackDevice}";

        public long TapConnects { get; private set; }

        public long TapFrames { get; private set; }

        /// <summary>Frames the service dropped for this sender (gaps in the tap's seq), over every connection.</summary>
        public long TapSequenceGaps { get; private set; }

        public long Fallbacks { get; private set; }

        public long Returns { get; private set; }

        public long StatusAnswers { get; private set; }

        public long StatusFailures { get; private set; }

        /// <summary>
        /// Asks status if it is due and acts on the answer. Returns true when the loop must close the source it holds,
        /// because the sender is switching between the tap and V4L2.
        /// </summary>
        public bool Step()
        {
            if (!Policy.IsStatusDue())
            {
                return false;
            }

            bool answered = FemtodStatusClient.TryStatus(_options.ControlPath, _options.Label, _statusTimeoutMilliseconds,
                out FemtodStatus status, out string error);
            double silent = Policy.SilentSeconds;
            FemtodTransition transition = Policy.OnStatus(answered);
            if (answered)
            {
                StatusAnswers++;
                _lastStatusError = null;
                string summary = status.CameraState == null
                    ? $"{status.Version ?? "femtod"} has no camera '{_options.Label}' (cameras: {status.Cameras})"
                    : $"{status.Version ?? "femtod"} says {_options.Label} is {status.CameraState} (cameras: {status.Cameras})";
                if (transition == FemtodTransition.ReturnToTap)
                {
                    Returns++;
                    _log($"[camera] femtod answers again: {summary}; closing V4L2 and returning to the femtod tap");
                    _lastStatusSummary = summary;
                    _lastTapError = null;
                    return true;
                }

                if (summary != _lastStatusSummary)
                {
                    _log($"[camera] femtod tap silent; {summary}; staying on the tap");
                    _lastStatusSummary = summary;
                }

                return false;
            }

            StatusFailures++;
            _lastStatusSummary = null;
            if (transition == FemtodTransition.FallBackToV4l2)
            {
                Fallbacks++;
                _log($"[camera] falling back to V4L2 {_options.FallbackDevice}: femtod has not answered for {silent:0.0} s " +
                    $"(over {_options.FallbackTimeoutSeconds:0.#} s; {error}); asking status every " +
                    $"{FemtodFallbackPolicy.DefaultStatusIntervalSeconds:0} s to return");
                _lastStatusError = error;
                return true;
            }

            if (Policy.Source == FemtodSourceKind.Tap && !Policy.CanFallBack && Policy.SilentPastTimeout && !_warnedNoFallback)
            {
                _log($"[camera] femtod has not answered for {silent:0.0} s ({error}) and there is no --fallback-device; staying on the tap");
                _warnedNoFallback = true;
            }
            else if (error != _lastStatusError)
            {
                _log(Policy.Source == FemtodSourceKind.Tap
                    ? $"[camera] femtod control socket: {error} (silent {silent:0.0} s; V4L2 fallback after {_options.FallbackTimeoutSeconds:0.#} s)"
                    : $"[camera] femtod still down ({error}); staying on V4L2");
            }

            _lastStatusError = error;
            return false;
        }

        /// <summary>
        /// Opens what the policy names: the tap, or the fallback device through <paramref name="openV4l2"/> (ServeCommand's
        /// own V4L2 open, with its once-per-message error log). Null on failure; the loop retries at its own pace.
        /// </summary>
        public IFrameSource? TryOpen(Func<string, IFrameSource?> openV4l2)
        {
            if (Policy.Source == FemtodSourceKind.V4l2)
            {
                return openV4l2(_options.FallbackDevice!);
            }

            try
            {
                FemtodTapCapture tap = FemtodTapCapture.Connect(_options.TapPath);
                TapConnects++;
                _log($"[camera] femtod tap {_options.TapPath} connected");
                _lastTapError = null;
                return tap;
            }
            catch (SocketException e)
            {
                string error = e.SocketErrorCode switch
                {
                    SocketError.AddressNotAvailable => "missing",
                    SocketError.ConnectionRefused => "nothing listens on it",
                    SocketError.WouldBlock or SocketError.InProgress => "not accepting (backlog full)",
                    _ => e.Message,
                };
                if (error != _lastTapError)
                {
                    _log($"[camera] femtod tap {_options.TapPath}: {error}; retrying every 1 s");
                    _lastTapError = error;
                }

                return null;
            }
        }

        /// <summary>A frame arrived from <paramref name="source"/>.</summary>
        public void FrameArrived(IFrameSource source)
        {
            if (source is FemtodTapCapture tap)
            {
                Policy.OnTapFrame();
                TapFrames++;
                if (tap.Frames == 1)
                {
                    _log($"[camera] femtod tap {_options.Label}: first frame {tap.Width}x{tap.Height}");
                }
            }
        }

        /// <summary>The loop is closing <paramref name="source"/>: keep its counts.</summary>
        public void Closing(IFrameSource source)
        {
            if (source is FemtodTapCapture tap)
            {
                TapSequenceGaps += tap.SequenceGaps;
            }
        }

        /// <summary>Gaps so far, the open connection's included.</summary>
        public long SequenceGapsWith(IFrameSource? open) => TapSequenceGaps + (open is FemtodTapCapture tap ? tap.SequenceGaps : 0);
    }
}
