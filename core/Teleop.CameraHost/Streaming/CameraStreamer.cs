using System.Net;
using Teleop.Core.Camera;

namespace Teleop.CameraHost.Streaming
{
    /// <summary>What <see cref="CameraStreamer.OfferFrame"/> did with one captured frame.</summary>
    internal enum FrameOutcome
    {
        Sent,
        NoSubscriber,
        Paced,
        SendFailed,
        Unsendable,
    }

    /// <summary>
    /// The sender side of docs/adr/0014-camera-frame-downlink.md, without the device or the socket:
    /// keeps track of the subscriber from keepalive datagrams, paces frames to the rate it asked for,
    /// and splits each frame it sends into chunks with Core's <see cref="CameraChunkCodec"/>.
    ///
    /// <para>Two rules the viewer's reassembler depends on (core/Teleop.Core/Camera/CLAUDE.md):</para>
    /// <list type="bullet">
    /// <item>Every chunk of a frame carries the same stamp, <c>sendTicks</c> included: read once,
    /// just before the first chunk is handed over.</item>
    /// <item>Frame ids never restart below where they were: the first id is supplied by the host
    /// (milliseconds since boot, so a restarted sender starts ahead of every id it sent before), and an
    /// id is consumed by every frame that starts sending, even one that fails partway.</item>
    /// </list>
    /// </summary>
    internal sealed class CameraStreamer
    {
        private readonly IDatagramSender _sender;
        private readonly Func<long> _clock;
        private readonly long _ticksPerSecond;
        private readonly SubscriberTracker _subscribers;
        private readonly FramePacer _pacer;
        private readonly SubscriberTracker _observers;
        private readonly FramePacer _observerPacer;
        private readonly CameraChunkCodec _chunkCodec = new CameraChunkCodec();
        private readonly CameraSubscribeCodec _subscribeCodec = new CameraSubscribeCodec();
        private readonly byte[] _datagram = new byte[CameraChunkCodec.MaxDatagramBytes];
        private uint _nextFrameId;

        public CameraStreamer(
            IDatagramSender sender, Func<long> clock, long ticksPerSecond, long subscriberTimeoutTicks, uint firstFrameId)
        {
            _sender = sender ?? throw new ArgumentNullException(nameof(sender));
            _clock = clock ?? throw new ArgumentNullException(nameof(clock));
            _ticksPerSecond = ticksPerSecond;
            _subscribers = new SubscriberTracker(subscriberTimeoutTicks);
            _pacer = new FramePacer(ticksPerSecond);
            _observers = new SubscriberTracker(subscriberTimeoutTicks);
            _observerPacer = new FramePacer(ticksPerSecond);
            _nextFrameId = firstFrameId;
        }

        public long FramesSent { get; private set; }
        public long FramesWithoutSubscriber { get; private set; }
        public long FramesPaced { get; private set; }
        public long FramesFailed { get; private set; }
        public long ChunksSent { get; private set; }
        public long BytesSent { get; private set; }
        public long SubscribesAccepted { get; private set; }
        public long DatagramsIgnored { get; private set; }
        public uint NextFrameId => _nextFrameId;
        public EndPoint? LastSubscriber => _subscribers.LastTarget;

        /// <summary>The observer's counters (ADR 0014 amendment 4); the ones above are the primary's alone.</summary>
        public long ObserverFramesSent { get; private set; }
        public long ObserverFramesFailed { get; private set; }
        public long ObserverBytesSent { get; private set; }
        public long ObserverSubscribesAccepted { get; private set; }
        public EndPoint? LastObserver => _observers.LastTarget;

        /// <summary>Whether the last keepalive <see cref="HandleDatagram"/> accepted was an observer's.</summary>
        public bool LastSubscribeWasObserver { get; private set; }

        /// <summary>The rate an observer is sent: what it asked for, capped at <see cref="CameraSubscribeCodec.ObserverMaxFramesPerSecond"/> (0 asks for the cap).</summary>
        public static ushort ObserverRate(ushort requestedMaxFps) =>
            requestedMaxFps == 0 || requestedMaxFps > CameraSubscribeCodec.ObserverMaxFramesPerSecond
                ? CameraSubscribeCodec.ObserverMaxFramesPerSecond
                : requestedMaxFps;

        /// <summary>
        /// Handles a datagram received on the sender's port. Keepalives update the primary subscriber or,
        /// for an observer's, the observer; anything else is counted and ignored. Returns true when the
        /// target of that keepalive's role changed (<see cref="LastSubscribeWasObserver"/> says which).
        /// An observer's keepalive never touches the primary.
        /// </summary>
        public bool HandleDatagram(ReadOnlySpan<byte> datagram, EndPoint from, long nowTicks)
        {
            if (!_subscribeCodec.TryDecodeWithRole(datagram, out ushort requestedMaxFps, out _, out byte role))
            {
                DatagramsIgnored++;
                return false;
            }

            if (role == CameraSubscribeCodec.RoleObserver)
            {
                LastSubscribeWasObserver = true;
                ObserverSubscribesAccepted++;
                bool observerChanged = _observers.Observe(from, ObserverRate(requestedMaxFps), nowTicks);
                if (observerChanged)
                {
                    _observerPacer.Reset();
                }

                return observerChanged;
            }

            LastSubscribeWasObserver = false;
            SubscribesAccepted++;
            bool changed = _subscribers.Observe(from, requestedMaxFps, nowTicks);
            if (changed)
            {
                _pacer.Reset();
            }

            return changed;
        }

        /// <summary>
        /// Sends the frame to the primary and the observer, each paced to its own rate. Both get the same
        /// chunks (one frame id, one stamp); a frame only one of them takes still consumes an id, so the
        /// other sees a gap in the ids, which the reassembler does not count as a loss. The outcome is the
        /// primary's, exactly as before observers existed.
        /// </summary>
        /// <param name="captureTicks">The driver's stamp in this host's clock, or <c>LatencyTrace.Unset</c> (ADR 0014 §4).</param>
        /// <param name="nowTicks">Used for pacing when the capture stamp is unset, and for the subscriber timeout.</param>
        public FrameOutcome OfferFrame(ReadOnlySpan<byte> jpeg, long captureTicks, ushort width, ushort height, long nowTicks)
        {
            bool primary = _subscribers.TryGetActive(nowTicks, out EndPoint target, out ushort requestedMaxFps);
            bool observer = _observers.TryGetActive(nowTicks, out EndPoint observerTarget, out ushort observerFps);
            long paceTicks = captureTicks == Teleop.Core.Types.LatencyTrace.Unset ? nowTicks : captureTicks;
            bool toPrimary = primary && _pacer.ShouldSend(paceTicks, requestedMaxFps);
            bool toObserver = observer && _observerPacer.ShouldSend(paceTicks, observerFps);
            if (!primary)
            {
                FramesWithoutSubscriber++;
            }
            else if (!toPrimary)
            {
                FramesPaced++;
            }

            if (!toPrimary && !toObserver)
            {
                return primary ? FrameOutcome.Paced : FrameOutcome.NoSubscriber;
            }

            int chunkCount = CameraChunkCodec.ChunkCountFor(jpeg.Length);
            if (chunkCount == 0 || jpeg.Length > CameraChunkCodec.MaxFrameBytes || width == 0 || height == 0)
            {
                if (toPrimary)
                {
                    FramesFailed++;
                }

                if (toObserver)
                {
                    ObserverFramesFailed++;
                }

                return primary ? FrameOutcome.Unsendable : FrameOutcome.NoSubscriber;
            }

            var stamp = new CameraFrameStamp(_nextFrameId, captureTicks, _clock(), _ticksPerSecond, width, height);
            _nextFrameId++;
            bool primaryFailed = false;
            long observerBytes = 0;
            for (int i = 0; i < chunkCount && (toPrimary || toObserver); i++)
            {
                if (!_chunkCodec.TryEncodeChunk(stamp, jpeg, i, _datagram, out int written))
                {
                    primaryFailed = toPrimary;
                    if (toObserver)
                    {
                        ObserverFramesFailed++;
                    }

                    toPrimary = false;
                    toObserver = false;
                    break;
                }

                var datagram = new ReadOnlySpan<byte>(_datagram, 0, written);
                if (toPrimary)
                {
                    if (_sender.TrySend(datagram, target))
                    {
                        ChunksSent++;
                        BytesSent += written;
                    }
                    else
                    {
                        // The rest of this frame would be useless to the viewer, so stop here; the
                        // reassembler counts the partial frame when a newer one completes.
                        toPrimary = false;
                        primaryFailed = true;
                    }
                }

                if (toObserver)
                {
                    if (_sender.TrySend(datagram, observerTarget))
                    {
                        observerBytes += written;
                    }
                    else
                    {
                        toObserver = false;
                        ObserverFramesFailed++;
                    }
                }
            }

            ObserverBytesSent += observerBytes;
            if (toObserver)
            {
                _observerPacer.MarkSent(paceTicks);
                ObserverFramesSent++;
            }

            if (!primary)
            {
                return FrameOutcome.NoSubscriber;
            }

            if (primaryFailed)
            {
                FramesFailed++;
                return FrameOutcome.SendFailed;
            }

            if (!toPrimary)
            {
                return FrameOutcome.Paced;
            }

            _pacer.MarkSent(paceTicks);
            FramesSent++;
            return FrameOutcome.Sent;
        }
    }
}
