using System;
using Teleop.Core.Contracts;
using Teleop.Core.Transport;

namespace Teleop.Eval.Beside
{
    /// <summary>
    /// A link through Core's emulated network in both directions, as the app's <c>JointLinkDisturbance</c> does it: what is sent
    /// leaves on the real socket when it comes out of its emulator, what is received is handed on when it comes out of the other. Seed and
    /// seed + 1.
    /// </summary>
    internal sealed class BesideNetwork : ITransport
    {
        private const int Capacity = 512;
        private readonly ITransport _inner;
        private readonly EmulatedTransport _up, _down;
        private readonly byte[] _buffer;

        public BesideNetwork(ITransport inner, INetworkImpairment[] up, INetworkImpairment[] down, ulong seed)
        {
            _inner = inner;
            _buffer = new byte[inner.MaxPayloadBytes];
            _up = new EmulatedTransport(new LoopbackTransport(inner.MaxPayloadBytes, Capacity), up, seed, maxInFlight: Capacity);
            _down = new EmulatedTransport(new LoopbackTransport(inner.MaxPayloadBytes, Capacity), down, seed + 1, maxInFlight: Capacity);
        }

        public int MaxPayloadBytes => _inner.MaxPayloadBytes;

        public bool Send(ReadOnlySpan<byte> payload, long nowTicks) => _up.Send(payload, nowTicks);

        public bool TryReceive(long nowTicks, Span<byte> destination, out int byteCount, out long arrivalTicks)
        {
            while (_up.TryReceive(nowTicks, _buffer, out int n, out _)) _inner.Send(_buffer.AsSpan(0, n), nowTicks);
            while (_inner.TryReceive(nowTicks, _buffer, out int n, out long arrival)) _down.Send(_buffer.AsSpan(0, n), arrival);
            return _down.TryReceive(nowTicks, destination, out byteCount, out arrivalTicks);
        }

        public void Reset()
        {
            _up.Reset();
            _down.Reset();
            _inner.Reset();
        }
    }

    /// <summary>A link that can be made deaf and dumb: while <see cref="Muted"/> nothing leaves, and what comes is read and thrown away.</summary>
    internal sealed class MutedTransport : ITransport
    {
        private readonly ITransport _inner;

        public MutedTransport(ITransport inner) => _inner = inner;

        public bool Muted { get; set; }

        public int MaxPayloadBytes => _inner.MaxPayloadBytes;

        public bool Send(ReadOnlySpan<byte> payload, long nowTicks) => !Muted && _inner.Send(payload, nowTicks);

        public bool TryReceive(long nowTicks, Span<byte> destination, out int byteCount, out long arrivalTicks)
        {
            while (_inner.TryReceive(nowTicks, destination, out byteCount, out arrivalTicks))
            {
                if (!Muted) return true;
            }

            return false;
        }

        public void Reset() => _inner.Reset();
    }
}
