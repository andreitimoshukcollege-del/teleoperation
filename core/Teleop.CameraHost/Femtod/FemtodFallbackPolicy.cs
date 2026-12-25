namespace Teleop.CameraHost.Femtod
{
    /// <summary>Where a <c>femtod:&lt;label&gt;</c> sender reads its camera.</summary>
    internal enum FemtodSourceKind
    {
        /// <summary>The service's colour tap (the normal case).</summary>
        Tap,

        /// <summary>The camera itself through V4L2, because the service is down.</summary>
        V4l2,
    }

    internal enum FemtodTransition
    {
        None,

        /// <summary>The service has been silent past the fallback timeout: open the camera through V4L2.</summary>
        FallBackToV4l2,

        /// <summary>The service answered while on V4L2: close V4L2 and connect to the tap.</summary>
        ReturnToTap,
    }

    /// <summary>
    /// The V4L2 fallback handshake of docs/femtod-protocol.md §1, as a pure decision with an injected clock, so it can be
    /// tested without sockets. The caller does the I/O: it reports tap frames and status results, asks status when
    /// <see cref="IsStatusDue"/> says so, and acts on the transitions <see cref="OnStatus"/> returns.
    ///
    /// <list type="number">
    /// <item><b>On the tap,</b> the service is heard from whenever a tap frame arrives or <c>status</c> answers. Status is
    /// asked only while the tap is silent: first <see cref="StatusIntervalSeconds"/> after the service was last heard
    /// from, then every interval.</item>
    /// <item><b>Fallback</b> happens only on a status that failed, when the service has not been heard from for longer than
    /// the fallback timeout (default 10 s), and only if a fallback device was given. A status that answers, in any state
    /// (<c>missing</c>, <c>busy</c>, <c>opening</c>, even <c>"ok":false</c>), is never a reason to open V4L2: the service
    /// is up, and if it cannot open the camera neither can V4L2.</item>
    /// <item><b>On V4L2,</b> status is asked every interval. The first answer returns the sender to the tap.</item>
    /// </list>
    ///
    /// "Not heard from" counts from the later of the last answer and the last tap frame, and from the start (or the
    /// return to the tap) before either: while frames flow nobody asks status, so the frames are the evidence that the
    /// service is up.
    /// </summary>
    internal sealed class FemtodFallbackPolicy
    {
        /// <summary>How often status is asked while it is due (§1: every 2 s on V4L2).</summary>
        public const double DefaultStatusIntervalSeconds = 2;

        /// <summary>The protocol's default fallback timeout.</summary>
        public const double DefaultFallbackTimeoutSeconds = 10;

        private readonly Func<long> _clock;
        private readonly long _timeoutTicks;
        private readonly long _intervalTicks;
        private long _lastHeard;
        private long _lastAsked;
        private bool _asked;

        public FemtodFallbackPolicy(Func<long> clock, long ticksPerSecond, double fallbackTimeoutSeconds, bool canFallBack,
            double statusIntervalSeconds = DefaultStatusIntervalSeconds)
        {
            if (!(fallbackTimeoutSeconds > 0) || !(statusIntervalSeconds > 0) || ticksPerSecond <= 0)
            {
                throw new ArgumentOutOfRangeException(nameof(fallbackTimeoutSeconds), "the timeout, the interval and the clock rate must be positive");
            }

            _clock = clock;
            _timeoutTicks = (long)(fallbackTimeoutSeconds * ticksPerSecond);
            _intervalTicks = (long)(statusIntervalSeconds * ticksPerSecond);
            CanFallBack = canFallBack;
            TicksPerSecond = ticksPerSecond;
            _lastHeard = clock();
        }

        public FemtodSourceKind Source { get; private set; } = FemtodSourceKind.Tap;

        /// <summary>False when no fallback device was given: the sender then stays on the tap, however long the service is down.</summary>
        public bool CanFallBack { get; }

        public long TicksPerSecond { get; }

        /// <summary>Seconds since the service was last heard from (a tap frame or a status answer).</summary>
        public double SilentSeconds => (double)(_clock() - _lastHeard) / TicksPerSecond;

        /// <summary>True when the silence is past the fallback timeout (whether or not a fallback device exists).</summary>
        public bool SilentPastTimeout => _clock() - _lastHeard > _timeoutTicks;

        /// <summary>A tap frame arrived: the service is up.</summary>
        public void OnTapFrame()
        {
            if (Source == FemtodSourceKind.Tap)
            {
                _lastHeard = _clock();
            }
        }

        /// <summary>Whether the caller should ask status now.</summary>
        public bool IsStatusDue()
        {
            long now = _clock();
            bool askedRecently = _asked && now - _lastAsked < _intervalTicks;
            if (askedRecently)
            {
                return false;
            }

            return Source == FemtodSourceKind.V4l2 || now - _lastHeard >= _intervalTicks;
        }

        /// <summary>The result of a status the caller asked. Returns what the caller must do.</summary>
        public FemtodTransition OnStatus(bool answered)
        {
            long now = _clock();
            _asked = true;
            _lastAsked = now;
            if (answered)
            {
                _lastHeard = now;
                if (Source == FemtodSourceKind.V4l2)
                {
                    Source = FemtodSourceKind.Tap;
                    return FemtodTransition.ReturnToTap;
                }

                return FemtodTransition.None;
            }

            if (Source == FemtodSourceKind.Tap && CanFallBack && now - _lastHeard > _timeoutTicks)
            {
                Source = FemtodSourceKind.V4l2;
                return FemtodTransition.FallBackToV4l2;
            }

            return FemtodTransition.None;
        }
    }
}
