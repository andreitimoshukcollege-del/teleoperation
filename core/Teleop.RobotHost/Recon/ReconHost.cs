using System;
using Teleop.RobotArm.Wire;

namespace Teleop.RobotHost.Recon
{
    /// <summary>The joint port as the main loop sees it, for the status and robothost.json.</summary>
    public readonly record struct ReconLinkState(bool Subscribed, string? Subscriber, string SubscriberKind, long? KeepaliveAgeMs, string? Observer,
        ArmIdleTracker? Arm = null);

    /// <summary>
    /// The recon parts of RobotHost's main loop (docs/recon-scan-delivery.md): the folder thread, the scan port's thread, the request
    /// book, and the 0x8F status, sent to the joint port's subscriber once a second and on change. Off without <c>--recon-dir</c>.
    /// </summary>
    public sealed class ReconHost : IDisposable
    {
        private readonly ReconFolder _folder;
        private readonly ReconScanServer? _server;
        private readonly ReconRequestBook _book = new ReconRequestBook();
        private readonly Func<long> _utcNowMs;
        private readonly long _ticksPerSecond;
        private readonly Action<string> _log;
        private readonly ReconStatus _status = new ReconStatus();
        private readonly ReconStatus _sent = new ReconStatus();
        private readonly byte[] _buffer = new byte[ReconScanCodec.StatusBytes];
        private long _nextCompose = long.MinValue;
        private long _lastSend = long.MinValue;
        private long _nextHeartbeat = long.MinValue;
        private bool _hasSent;
        private string _shown = "idle", _pipeline = "none";
        private ReconState _loggedState;

        public ReconHost(ReconFolder folder, ReconScanServer? server, long ticksPerSecond, Func<long>? utcNowMs = null, Action<string>? log = null)
        {
            _folder = folder ?? throw new ArgumentNullException(nameof(folder));
            _server = server;
            _ticksPerSecond = ticksPerSecond;
            _utcNowMs = utcNowMs ?? (() => DateTimeOffset.UtcNow.ToUnixTimeMilliseconds());
            _log = log ?? (_ => { });
        }

        /// <summary>The status as last composed.</summary>
        public ReconStatus Status => _status;
        public bool AutoRescan => _book.AutoRescan;
        public int StatusesSent { get; private set; }

        /// <summary>A joint command arrived: the scan port drops to its busy rate.</summary>
        /// <summary>Serves these files too, by their key; false without a scan port.</summary>
        public bool ServeFurther(Func<ulong, ReconOffer?> files)
        {
            if (_server != null) _server.Further = files;
            return _server != null;
        }

        public void OnJointCommand(long ticks) => _server?.MarkCommand(ticks);

        /// <summary>Handles a 0x90 request on the joint port; false for anything else.</summary>
        public bool TryHandleRequest(ReadOnlySpan<byte> datagram, string client, long nowTicks)
        {
            if (!ReconScanCodec.TryDecodeRequest(datagram, out ReconOp op, out uint sequence, out _)) return false;
            Compose();
            ReconOutcome outcome = _book.Handle(op, sequence, _status.Flags, _status.State, out bool fresh, out string? logOp);
            if (fresh)
            {
                _log($"[recon] request {sequence} {(ReconScanCodec.IsKnownOp(op) ? op.ToString() : "op " + (byte)op)} from {client}: {outcome}");
                if (logOp != null) _folder.AppendRequest(sequence, logOp, client);
            }

            _nextCompose = nowTicks; // echo at once
            return true;
        }

        /// <summary>Each loop: composes every 100 ms, sends on change or once a second while subscribed, heartbeats once a second.</summary>
        public void Tick(long nowTicks, ReconLinkState link, Action<byte[], int> send)
        {
            if (nowTicks >= _nextCompose)
            {
                _nextCompose = nowTicks + _ticksPerSecond / 10;
                Compose();
                if (_status.State != _loggedState)
                {
                    _log($"[recon] status {ReconStatusComposer.Name(_status.State)}" + (_status.TextLength > 0 ? $": {_status.Text}" : ""));
                    _loggedState = _status.State;
                }

                bool due = !_hasSent || !_status.SameAs(_sent) || nowTicks - _lastSend >= _ticksPerSecond;
                if (link.Subscribed && due && ReconScanCodec.TryEncodeStatus(_status, nowTicks, _buffer, out int bytes))
                {
                    send(_buffer, bytes);
                    _sent.CopyFrom(_status);
                    _hasSent = true;
                    _lastSend = nowTicks;
                    StatusesSent++;
                }
            }

            if (nowTicks >= _nextHeartbeat)
            {
                _nextHeartbeat = nowTicks + _ticksPerSecond;
                ReconOffer? offer = _folder.Snapshot.Offer;
                _folder.Publish(new ReconHeartbeat(link.Subscribed, link.Subscriber, link.SubscriberKind, link.KeepaliveAgeMs, _book.AutoRescan,
                    link.Observer, offer?.Sha256Hex ?? "", _shown, _pipeline, link.Arm?.Report()));
            }
        }

        private void Compose()
        {
            (_shown, _pipeline) = ReconStatusComposer.Compose(_folder.Snapshot, _utcNowMs(), _book.AutoRescan, _book.LastSequence, _book.LastOutcome,
                (ushort)(_server?.Port ?? 0), _status);
        }

        public void Dispose()
        {
            _server?.Dispose();
            _folder.Dispose();
        }
    }
}
