using System;
using System.Security.Cryptography;
using Teleop.Core.Contracts;
using Teleop.RobotArm.Wire;

// C# 9: block-scoped namespace only, like the rest of Teleop.RobotArm.
namespace Teleop.RobotArm.Operator
{
    /// <summary>Where a scan's fetch stands.</summary>
    public enum ReconFetchState : byte
    {
        Idle = 0,
        Fetching = 1,

        /// <summary>Every chunk arrived, and the size, sha256 and magic match the offer: <see cref="ReconScanFetch.Bytes"/> is the scan.</summary>
        Complete = 2,
        Failed = 3,
    }

    /// <summary>Why a fetch failed.</summary>
    public enum ReconFetchFailure : byte
    {
        None = 0,

        /// <summary>No new chunk for <see cref="ReconScanFetch.StallSeconds"/>.</summary>
        Stalled = 1,

        /// <summary>RobotHost no longer offers the scan (0x93): a new offer follows in its status.</summary>
        Gone = 2,

        /// <summary>All chunks arrived and their sha256 is not the offer's.</summary>
        HashMismatch = 3,

        /// <summary>The bytes do not start with the TSCN magic.</summary>
        NotAScan = 4,
    }

    /// <summary>
    /// The headset's side of the scan transfer (docs/recon-scan-delivery.md section 4): fetches an offered scan in chunks over its own
    /// transport (the scan port), and checks it. A state machine of (datagrams, time): the host gives it a transport and calls
    /// <see cref="Step"/> each tick; it writes no file (the Bridge writes <c>current.tscan.tmp</c> and renames it).
    /// <list type="bullet">
    /// <item>Up to <see cref="Window"/> fetches of up to <see cref="ChunksPerFetch"/> chunks in flight. A fetch's slot frees when its chunks
    /// have all come, or once <see cref="RetrySeconds"/> passed since it was sent <i>and</i> since any chunk last arrived; the chunks still
    /// missing are then asked again. A chunk is asked by one fetch at a time. RobotHost paces chunks to its rate cap (2 Mbit/s while the
    /// operator commands, when 4 fetches take 0.6 s to answer), so while chunks keep coming nothing is asked twice.</item>
    /// <item>Chunks for another key are dropped; a 0x93 for this key, or no progress for <see cref="StallSeconds"/>, fails it.</item>
    /// <item>On the last chunk: the sha256 (the BCL's, once per scan) and the TSCN magic.</item>
    /// </list>
    /// <see cref="Start"/> allocates the scan's buffer when it is larger than the last one; <see cref="Step"/> allocates nothing.
    /// </summary>
    public sealed class ReconScanFetch
    {
        public const int Window = 4;
        public const int ChunksPerFetch = 32;
        public const double RetrySeconds = 0.25;
        public const double StallSeconds = 10.0;

        private readonly ITransport _transport;
        private readonly ITimeAuthority _clock;
        private readonly byte[] _receive = new byte[ReconChunkCodec.MaxDatagramBytes];
        private readonly byte[] _send = new byte[ReconChunkCodec.FetchBytes];
        private readonly byte[] _sha = new byte[ReconStatus.Sha256Bytes];
        private readonly byte[] _computed = new byte[ReconStatus.Sha256Bytes];
        private readonly int[] _slotFirst = new int[Window];
        private readonly int[] _slotCount = new int[Window];
        private readonly long[] _slotSent = new long[Window];
        private byte[] _buffer = Array.Empty<byte>();
        private bool[] _have = Array.Empty<bool>();
        private long[] _asked = Array.Empty<long>();
        private int _size;
        private int _chunkCount;
        private int _cursor;
        private long _lastProgress;
        private long _lastChunk;

        public ReconScanFetch(ITransport transport, ITimeAuthority clock)
        {
            _transport = transport ?? throw new ArgumentNullException(nameof(transport));
            _clock = clock ?? throw new ArgumentNullException(nameof(clock));
            if (transport.MaxPayloadBytes < ReconChunkCodec.MaxDatagramBytes)
            {
                throw new ArgumentException($"the scan port needs datagrams of {ReconChunkCodec.MaxDatagramBytes} bytes", nameof(transport));
            }
        }

        public ReconFetchState State { get; private set; }
        public ReconFetchFailure Failure { get; private set; }

        /// <summary>The key of the scan being (or last) fetched.</summary>
        public ulong Key { get; private set; }
        public int Size => _size;
        public int ChunkCount => _chunkCount;
        public int ChunksReceived { get; private set; }

        /// <summary>Fetches sent, retries included.</summary>
        public int FetchesSent { get; private set; }

        /// <summary>Chunks that arrived twice (a retry crossed the first answer).</summary>
        public int DuplicateChunks { get; private set; }

        public double Progress => _chunkCount == 0 ? 0 : ChunksReceived / (double)_chunkCount;

        /// <summary>The sha256 the fetch is checked against.</summary>
        public ReadOnlySpan<byte> Sha256 => _sha;

        /// <summary>The scan, once <see cref="State"/> is <see cref="ReconFetchState.Complete"/>; empty otherwise.</summary>
        public ReadOnlySpan<byte> Bytes => State == ReconFetchState.Complete ? new ReadOnlySpan<byte>(_buffer, 0, _size) : ReadOnlySpan<byte>.Empty;

        /// <summary>Starts fetching the offered scan (its sha256 and size, from a status). False for a size the wire does not carry.</summary>
        public bool Start(ReadOnlySpan<byte> sha256, int size, long now)
        {
            if (sha256.Length != ReconStatus.Sha256Bytes || size <= 0 || size > ReconChunkCodec.MaxScanBytes) return false;
            sha256.CopyTo(_sha);
            Key = System.Buffers.Binary.BinaryPrimitives.ReadUInt64LittleEndian(_sha);
            _size = size;
            _chunkCount = ReconChunkCodec.ChunkCountFor(size);
            if (_buffer.Length < size) _buffer = new byte[size];
            if (_have.Length < _chunkCount)
            {
                _have = new bool[_chunkCount];
                _asked = new long[_chunkCount];
            }

            Array.Clear(_have, 0, _chunkCount);
            for (int i = 0; i < _chunkCount; i++) _asked[i] = long.MinValue;
            for (int s = 0; s < Window; s++) _slotCount[s] = 0;
            _cursor = 0;
            ChunksReceived = 0;
            FetchesSent = 0;
            DuplicateChunks = 0;
            _lastProgress = now;
            _lastChunk = now;
            Failure = ReconFetchFailure.None;
            State = ReconFetchState.Fetching;
            return true;
        }

        /// <summary>Starts fetching what <paramref name="offer"/> offers. False without an offer.</summary>
        public bool Start(ReconStatus offer, long now) => offer != null && offer.HasOffer && Start(offer.Sha256, (int)offer.ScanBytes, now);

        /// <summary>True when this fetch is for the scan with this sha256 (fetching, done or failed).</summary>
        public bool IsFor(ReadOnlySpan<byte> sha256) => State != ReconFetchState.Idle && sha256.SequenceEqual(_sha);

        public void Cancel()
        {
            State = ReconFetchState.Idle;
            Failure = ReconFetchFailure.None;
        }

        /// <summary>Each tick: takes what arrived, then asks for what is due. Datagrams arriving while idle are drained and dropped.</summary>
        public void Step(long now)
        {
            while (_transport.TryReceive(now, _receive, out int count, out _))
            {
                if (State != ReconFetchState.Fetching) continue;
                Take(_receive.AsSpan(0, count), now);
            }

            if (State != ReconFetchState.Fetching) return;
            long tps = _clock.TicksPerSecond;
            if (now - _lastProgress > (long)(StallSeconds * tps))
            {
                Fail(ReconFetchFailure.Stalled);
                return;
            }

            long retry = (long)(RetrySeconds * tps);
            bool quiet = now - _lastChunk >= retry;
            // Every slot that is done or quiet is freed before any is refilled. Freeing and refilling in one pass stopped at the
            // first free slot that found nothing left to ask, so the slots after it, holding the chunks still missing, were
            // never freed and those chunks never asked again: on 2026-12-18 the headset, losing a few chunks whenever a frame
            // ran long, stalled on every scan that way.
            for (int s = 0; s < Window; s++)
            {
                if (_slotCount[s] > 0 && (AllHave(_slotFirst[s], _slotCount[s]) || (quiet && now - _slotSent[s] >= retry)))
                {
                    for (int i = _slotFirst[s]; i < _slotFirst[s] + _slotCount[s]; i++) _asked[i] = long.MinValue;
                    _slotCount[s] = 0;
                }
            }

            for (int s = 0; s < Window; s++)
            {
                if (_slotCount[s] > 0) continue;
                if (!NextRun(out int first, out int n)) break;
                if (!ReconChunkCodec.TryEncodeFetch(Key, (uint)first, n, _send, out int bytes)) break;
                _transport.Send(_send.AsSpan(0, bytes), now);
                FetchesSent++;
                for (int i = first; i < first + n; i++) _asked[i] = now;
                _slotFirst[s] = first;
                _slotCount[s] = n;
                _slotSent[s] = now;
            }
        }

        private void Take(ReadOnlySpan<byte> datagram, long now)
        {
            if (datagram.Length == 0) return;
            if (datagram[0] == ReconChunkCodec.GoneTag)
            {
                if (ReconChunkCodec.TryDecodeGone(datagram, out ulong goneKey) && goneKey == Key) Fail(ReconFetchFailure.Gone);
                return;
            }

            if (!ReconChunkCodec.TryDecodeChunk(datagram, out ulong key, out int index, out int total, out int length)) return;
            if (key != Key || total != _size) return;
            _lastChunk = now;
            if (_have[index])
            {
                DuplicateChunks++;
                return;
            }

            datagram.Slice(ReconChunkCodec.ChunkHeaderBytes, length).CopyTo(_buffer.AsSpan(index * ReconChunkCodec.ChunkPayloadBytes));
            _have[index] = true;
            ChunksReceived++;
            _lastProgress = now;
            if (ChunksReceived == _chunkCount) Finish();
        }

        private void Finish()
        {
            using (SHA256 sha = SHA256.Create())
            {
                if (!sha.TryComputeHash(new ReadOnlySpan<byte>(_buffer, 0, _size), _computed, out int n) || n != ReconStatus.Sha256Bytes ||
                    !_computed.AsSpan().SequenceEqual(_sha))
                {
                    Fail(ReconFetchFailure.HashMismatch);
                    return;
                }
            }

            if (_size < 4 || _buffer[0] != (byte)'T' || _buffer[1] != (byte)'S' || _buffer[2] != (byte)'C' || _buffer[3] != (byte)'N')
            {
                Fail(ReconFetchFailure.NotAScan);
                return;
            }

            State = ReconFetchState.Complete;
        }

        private void Fail(ReconFetchFailure why)
        {
            Failure = why;
            State = ReconFetchState.Failed;
        }

        private bool AllHave(int first, int count)
        {
            for (int i = first; i < first + count; i++) if (!_have[i]) return false;
            return true;
        }

        /// <summary>The next run of chunks from the cursor that are missing and in no fetch in flight.</summary>
        private bool NextRun(out int first, out int n)
        {
            first = -1;
            n = 0;
            for (int scanned = 0; scanned < _chunkCount; scanned++)
            {
                int i = (_cursor + scanned) % _chunkCount;
                if (Due(i))
                {
                    first = i;
                    break;
                }
            }

            if (first < 0) return false;
            n = 1;
            while (n < ChunksPerFetch && first + n < _chunkCount && Due(first + n)) n++;
            _cursor = (first + n) % _chunkCount;
            return true;
        }

        private bool Due(int i) => !_have[i] && _asked[i] == long.MinValue;
    }
}
