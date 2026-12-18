using System.Net.Sockets;
using Teleop.CameraHost.V4l2;

namespace Teleop.CameraHost.Femtod
{
    /// <summary>
    /// Reads one Femto Bolt's colour from the resident Femto service's tap, <c>&lt;run dir&gt;/tap-&lt;label&gt;.sock</c>
    /// (docs/femtod-protocol.md §3, docs/adr/0014 amendment 8): a stream of 32-byte headers, each followed by the
    /// camera's own MJPEG bytes. It has <see cref="V4l2Capture"/>'s shape, so <see cref="ServeCommand"/>'s loop treats
    /// both alike.
    ///
    /// <para><b>Stamps.</b> A frame whose header has flag bit 0 set comes out with V4L2's CLOCK_MONOTONIC timestamp flag
    /// and its <c>capture_ns</c>, so <see cref="ServeCommand.CaptureTicks"/> turns it into Stopwatch ticks exactly as it
    /// does a V4L2 buffer's stamp. With bit 0 clear (or a <c>capture_ns</c> of 0) it comes out with V4L2's "unknown"
    /// flag, which makes the stamp <c>LatencyTrace.Unset</c>, never a substitute (ADR 0014 §4).</para>
    ///
    /// <para><b>No allocation per frame.</b> The payload goes into one reused buffer, grown only when a larger frame
    /// arrives than any before it. A message may arrive in pieces over several <see cref="TryDequeue"/> calls.</para>
    ///
    /// <para><b>Out of step.</b> A header with bad magic, header_len, fourcc or payload_len means the stream cannot be
    /// trusted from there on: <see cref="TryDequeue"/> throws, and the loop reconnects. So does the service closing the
    /// socket. A gap in <c>seq</c> is a frame the service dropped for this client (its back-pressure, §3), counted in
    /// <see cref="SequenceGaps"/>, never hidden.</para>
    ///
    /// Linux only (a Unix-domain stream socket). Not thread-safe.
    /// </summary>
    internal sealed class FemtodTapCapture : IFrameSource
    {
        /// <summary>The payload buffer's first size: a 1280x720 MJPEG frame is about 100-250 KB.</summary>
        public const int InitialPayloadCapacity = 512 * 1024;

        private readonly Socket _socket;
        private readonly byte[] _header = new byte[TapHeader.Size];
        private byte[] _payload;
        private int _headerFill;
        private int _skipLeft;
        private int _payloadFill;
        private TapHeader _current;
        private bool _frameOut;
        private bool _haveSequence;
        private uint _lastSequence;

        private FemtodTapCapture(Socket socket, string path, int initialPayloadCapacity)
        {
            _socket = socket;
            Path = path;
            _payload = new byte[initialPayloadCapacity];
        }

        /// <summary>Connects to the tap. Throws <see cref="SocketException"/> when it is not there or nobody listens.</summary>
        public static FemtodTapCapture Connect(string path, int initialPayloadCapacity = InitialPayloadCapacity)
        {
            var socket = new Socket(AddressFamily.Unix, SocketType.Stream, ProtocolType.Unspecified);
            try
            {
                // Non-blocking before connect: a service not accepting fails at once (EAGAIN) rather than stalling the loop.
                socket.Blocking = false;
                socket.Connect(new UnixDomainSocketEndPoint(path));
                return new FemtodTapCapture(socket, path, Math.Max(1, initialPayloadCapacity));
            }
            catch
            {
                socket.Dispose();
                throw;
            }
        }

        public string Path { get; }

        public uint Width { get; private set; }

        public uint Height { get; private set; }

        /// <summary>Whole frames read on this connection.</summary>
        public long Frames { get; private set; }

        /// <summary>Frames the service skipped for this client on this connection: the sum of the gaps in <c>seq</c>.</summary>
        public long SequenceGaps { get; private set; }

        /// <summary>The payload buffer's current size (grows only for a larger frame than any before).</summary>
        public int PayloadCapacity => _payload.Length;

        public bool TryDequeue(int timeoutMilliseconds, out CapturedFrame frame)
        {
            if (_frameOut)
            {
                throw new InvalidOperationException("Requeue the previous tap frame before dequeuing the next.");
            }

            long deadline = Environment.TickCount64 + Math.Max(0, timeoutMilliseconds);
            while (true)
            {
                if (Pump())
                {
                    frame = Finish();
                    return true;
                }

                long left = deadline - Environment.TickCount64;
                if (left <= 0)
                {
                    frame = default;
                    return false;
                }

                // Readable also means closed: the next Pump then reads 0 bytes and throws.
                if (!_socket.Poll((int)Math.Min(left, int.MaxValue / 1000) * 1000, SelectMode.SelectRead))
                {
                    frame = default;
                    return false;
                }
            }
        }

        /// <summary>The frame's bytes, valid until the next <see cref="TryDequeue"/>.</summary>
        public ReadOnlySpan<byte> FrameBytes(in CapturedFrame frame) => new ReadOnlySpan<byte>(_payload, 0, frame.BytesUsed);

        public void Requeue(in CapturedFrame frame) => _frameOut = false;

        public void Dispose() => _socket.Dispose();

        /// <summary>Reads whatever has arrived without blocking. True once a whole message is in.</summary>
        private bool Pump()
        {
            while (true)
            {
                if (_headerFill < TapHeader.Size)
                {
                    int n = Receive(_header.AsSpan(_headerFill));
                    if (n < 0)
                    {
                        return false;
                    }

                    _headerFill += n;
                    if (_headerFill < TapHeader.Size)
                    {
                        continue;
                    }

                    TapHeaderError error = TapHeader.TryRead(_header, out _current);
                    if (error != TapHeaderError.None)
                    {
                        throw new InvalidDataException($"femtod tap {Path}: {TapHeader.Describe(error)}; the stream is out of step");
                    }

                    _skipLeft = _current.HeaderLength - TapHeader.Size;
                    _payloadFill = 0;
                    if (_payload.Length < _current.PayloadLength)
                    {
                        _payload = new byte[Grow(_current.PayloadLength)];
                    }
                }
                else if (_skipLeft > 0)
                {
                    // The payload buffer is free until the payload starts; it holds at least one byte.
                    int n = Receive(_payload.AsSpan(0, Math.Min(_skipLeft, _payload.Length)));
                    if (n < 0)
                    {
                        return false;
                    }

                    _skipLeft -= n;
                }
                else
                {
                    int n = Receive(_payload.AsSpan(_payloadFill, _current.PayloadLength - _payloadFill));
                    if (n < 0)
                    {
                        return false;
                    }

                    _payloadFill += n;
                    if (_payloadFill == _current.PayloadLength)
                    {
                        _headerFill = 0;
                        return true;
                    }
                }
            }
        }

        private CapturedFrame Finish()
        {
            TapHeader h = _current;
            if (_haveSequence)
            {
                uint gap = unchecked(h.Sequence - _lastSequence - 1);
                // Half the u32 range or more is the counter going backwards, not frames skipped.
                if (gap != 0 && gap < 0x8000_0000u)
                {
                    SequenceGaps += gap;
                }
            }

            _haveSequence = true;
            _lastSequence = h.Sequence;
            Frames++;
            Width = h.Width;
            Height = h.Height;
            _frameOut = true;

            bool stamped = h.IsMonotonic && h.CaptureNanoseconds > 0;
            return new CapturedFrame(
                0, h.Sequence,
                stamped ? V4l2Native.BufFlagTimestampMonotonic : V4l2Native.BufFlagTimestampUnknown,
                stamped ? h.CaptureNanoseconds : 0,
                h.PayloadLength);
        }

        /// <summary>Bytes read, or -1 when nothing more has arrived. Throws when the service closed the tap.</summary>
        private int Receive(Span<byte> into)
        {
            int n = _socket.Receive(into, SocketFlags.None, out SocketError error);
            if (error == SocketError.WouldBlock)
            {
                return -1;
            }

            if (error != SocketError.Success)
            {
                throw new SocketException((int)error);
            }

            if (n == 0)
            {
                throw new EndOfStreamException($"femtod closed the tap {Path}");
            }

            return n;
        }

        private static int Grow(int needed)
        {
            int size = InitialPayloadCapacity;
            while (size < needed)
            {
                size *= 2;
            }

            return Math.Min(size, TapHeader.MaxPayloadLength);
        }
    }
}
