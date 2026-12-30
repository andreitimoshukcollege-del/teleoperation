using System;
using System.Net;
using System.Net.Sockets;
using System.Threading;
using Teleop.RobotArm.Wire;

namespace Teleop.RobotHost.Recon
{
    /// <summary>
    /// The scan port (docs/recon-scan-delivery.md section 4): answers each 0x91 fetch with its chunks (0x92), or 0x93 when the key is
    /// neither the current offer nor one of <see cref="Further"/>, to the fetch's source address. Stateless per client. Its own thread, so bursts never delay the 50 Hz joint
    /// stream; a token bucket caps the rate at <c>--recon-max-mbps</c>, and at <c>--recon-busy-mbps</c> while joint commands arrived in
    /// the last 0.5 s (<see cref="MarkCommand"/>, from the main loop).
    /// </summary>
    public sealed class ReconScanServer : IDisposable
    {
        /// <summary>Joint commands within this long make the busy rate apply.</summary>
        public const double BusyWindowSeconds = 0.5;

        private readonly Socket _socket;
        private readonly Func<ReconOffer?> _offer;
        private readonly Func<long> _nowTicks;
        private readonly long _ticksPerSecond;
        private readonly double _maxBytesPerSecond, _busyBytesPerSecond;
        private readonly ReconRateLimiter _limiter;
        private readonly byte[] _receive = new byte[64];
        private readonly byte[] _send = new byte[ReconChunkCodec.MaxDatagramBytes];
        private long _lastCommandTicks = long.MinValue;
        private volatile bool _stop;
        private Thread? _thread;
        private long _chunksSent, _gonesSent, _fetches;

        public ReconScanServer(int port, Func<ReconOffer?> offer, Func<long> nowTicks, long ticksPerSecond, double maxMbps, double busyMbps)
        {
            if (!(maxMbps > 0) || !(busyMbps > 0)) throw new ArgumentOutOfRangeException(nameof(maxMbps), "rates are above 0 Mbit/s");
            _offer = offer ?? throw new ArgumentNullException(nameof(offer));
            _nowTicks = nowTicks ?? throw new ArgumentNullException(nameof(nowTicks));
            _ticksPerSecond = ticksPerSecond;
            _maxBytesPerSecond = maxMbps * 1e6 / 8;
            _busyBytesPerSecond = Math.Min(busyMbps, maxMbps) * 1e6 / 8;
            _limiter = new ReconRateLimiter(ticksPerSecond);
            _socket = new Socket(AddressFamily.InterNetwork, SocketType.Dgram, ProtocolType.Udp);
            _socket.Bind(new IPEndPoint(IPAddress.Any, port));
        }

        /// <summary>Further files by their key (the added things' shapes, docs/adr/0041 section 11), answered like the offer. Called from this server's thread.</summary>
        public Func<ulong, ReconOffer?>? Further { get; set; }

        public int Port => ((IPEndPoint)_socket.LocalEndPoint!).Port;
        /// <summary>Chunk and gone datagrams handed to the socket. Counted before the send, so a client that has received one never
        /// reads a count that does not include it yet.</summary>
        public long ChunksSent => Interlocked.Read(ref _chunksSent);
        public long GonesSent => Interlocked.Read(ref _gonesSent);
        public long Fetches => Interlocked.Read(ref _fetches);

        /// <summary>A joint command arrived (main loop): the busy rate applies for the next <see cref="BusyWindowSeconds"/>.</summary>
        public void MarkCommand(long ticks) => Volatile.Write(ref _lastCommandTicks, ticks);

        /// <summary>The rate in force at <paramref name="nowTicks"/>, in bytes per second.</summary>
        public double BytesPerSecond(long nowTicks)
        {
            long last = Volatile.Read(ref _lastCommandTicks);
            return last != long.MinValue && nowTicks - last <= (long)(BusyWindowSeconds * _ticksPerSecond) ? _busyBytesPerSecond : _maxBytesPerSecond;
        }

        public void Start()
        {
            if (_thread != null) return;
            _thread = new Thread(Run) { IsBackground = true, Name = "recon-scan" };
            _thread.Start();
        }

        private void Run()
        {
            while (!_stop)
            {
                try
                {
                    if (!_socket.Poll(100_000, SelectMode.SelectRead)) continue;
                    EndPoint from = new IPEndPoint(IPAddress.Any, 0);
                    int n = _socket.ReceiveFrom(_receive, ref from);
                    Answer(_receive.AsSpan(0, n), from);
                }
                catch (SocketException)
                {
                    // An ICMP port-unreachable from a client that left surfaces here on some stacks; the next fetch is unaffected.
                }
                catch (ObjectDisposedException)
                {
                    return;
                }
            }
        }

        private void Answer(ReadOnlySpan<byte> datagram, EndPoint from)
        {
            if (!ReconChunkCodec.TryDecodeFetch(datagram, out ulong key, out uint first, out int count)) return;
            Interlocked.Increment(ref _fetches);
            ReconOffer? offer = _offer();
            if (offer == null || offer.Key != key) offer = Further?.Invoke(key);
            if (offer == null)
            {
                if (ReconChunkCodec.TryEncodeGone(key, _send, out int goneBytes))
                {
                    Interlocked.Increment(ref _gonesSent);
                    _socket.SendTo(_send, 0, goneBytes, SocketFlags.None, from);
                }

                return;
            }

            long end = Math.Min((long)first + count, offer.ChunkCount);
            for (long i = first; i < end && !_stop; i++)
            {
                if (!ReconChunkCodec.TryEncodeChunk(key, offer.Bytes, (int)i, _send, out int bytes)) return;
                Pace(bytes);
                Interlocked.Increment(ref _chunksSent);
                _socket.SendTo(_send, 0, bytes, SocketFlags.None, from);
            }
        }

        private void Pace(int bytes)
        {
            while (!_stop)
            {
                long now = _nowTicks();
                long wait = _limiter.TryTake(now, bytes, BytesPerSecond(now));
                if (wait == 0) return;
                int ms = (int)Math.Min(50, Math.Max(1, wait * 1000 / _ticksPerSecond));
                Thread.Sleep(ms);
            }
        }

        public void Dispose()
        {
            _stop = true;
            _thread?.Join(2000);
            _socket.Dispose();
        }
    }
}
