using System;
using System.Buffers.Binary;

// C# 9: block-scoped namespace only, like the rest of Teleop.RobotArm.
namespace Teleop.RobotArm.Wire
{
    /// <summary>
    /// The scene scan's transfer on its own UDP port (docs/recon-scan-delivery.md section 4: 6006, 100 more per Isaac twin),
    /// little-endian, every datagram at most <see cref="MaxDatagramBytes"/> (docs/adr/0014's MTU reasoning). A scan is named by its
    /// key: the first 8 bytes of its sha256, read little-endian (<see cref="ReconStatus.Key"/>).
    /// <list type="table">
    /// <item><term>0x91 fetch</term><description>headset → RobotHost, 16 bytes: tag, version, uint16 count (1..64), uint32 first chunk,
    /// 8 bytes key.</description></item>
    /// <item><term>0x92 chunk</term><description>RobotHost → headset, 20 + n bytes: tag, version, uint16 n (the payload's length), uint32
    /// chunk index, 8 bytes key, uint32 the scan's total size, then n bytes. Every chunk is <see cref="ChunkPayloadBytes"/> long but the
    /// last.</description></item>
    /// <item><term>0x93 gone</term><description>RobotHost → headset, 12 bytes: tag, version, uint16 reserved, 8 bytes key: the scan asked
    /// for is no longer offered.</description></item>
    /// </list>
    /// Allocation-free.
    /// </summary>
    public static class ReconChunkCodec
    {
        public const byte FetchTag = 0x91;
        public const byte ChunkTag = 0x92;
        public const byte GoneTag = 0x93;
        public const byte Version = 1;
        public const int FetchBytes = 16;
        public const int GoneBytes = 12;
        public const int ChunkHeaderBytes = 20;
        public const int ChunkPayloadBytes = 1152;
        public const int MaxDatagramBytes = 1200;
        public const int MaxChunksPerFetch = 64;

        /// <summary>The largest scan the wire serves: 32 MiB (a scan is 2-5 MB).</summary>
        public const int MaxScanBytes = 32 * 1024 * 1024;

        public static int ChunkCountFor(int size) => size <= 0 ? 0 : (size + ChunkPayloadBytes - 1) / ChunkPayloadBytes;

        /// <summary>The length of chunk <paramref name="index"/> of a scan of <paramref name="size"/> bytes (0 past the end).</summary>
        public static int ChunkLength(int size, int index)
        {
            if (index < 0 || size <= 0) return 0;
            long start = (long)index * ChunkPayloadBytes;
            if (start >= size) return 0;
            return (int)Math.Min(ChunkPayloadBytes, size - start);
        }

        public static bool TryEncodeFetch(ulong key, uint firstChunk, int count, Span<byte> output, out int written)
        {
            written = 0;
            if (output.Length < FetchBytes || count < 1 || count > MaxChunksPerFetch) return false;
            output[0] = FetchTag;
            output[1] = Version;
            BinaryPrimitives.WriteUInt16LittleEndian(output.Slice(2), (ushort)count);
            BinaryPrimitives.WriteUInt32LittleEndian(output.Slice(4), firstChunk);
            BinaryPrimitives.WriteUInt64LittleEndian(output.Slice(8), key);
            written = FetchBytes;
            return true;
        }

        public static bool TryDecodeFetch(ReadOnlySpan<byte> source, out ulong key, out uint firstChunk, out int count)
        {
            key = 0;
            firstChunk = 0;
            count = 0;
            if (source.Length != FetchBytes || source[0] != FetchTag || source[1] != Version) return false;
            int n = BinaryPrimitives.ReadUInt16LittleEndian(source.Slice(2));
            if (n < 1 || n > MaxChunksPerFetch) return false;
            count = n;
            firstChunk = BinaryPrimitives.ReadUInt32LittleEndian(source.Slice(4));
            key = BinaryPrimitives.ReadUInt64LittleEndian(source.Slice(8));
            return true;
        }

        /// <summary>Chunk <paramref name="index"/> of <paramref name="scan"/> (the whole scan's bytes).</summary>
        public static bool TryEncodeChunk(ulong key, ReadOnlySpan<byte> scan, int index, Span<byte> output, out int written)
        {
            written = 0;
            if (scan.Length > MaxScanBytes) return false;
            int n = ChunkLength(scan.Length, index);
            if (n == 0 || output.Length < ChunkHeaderBytes + n) return false;
            output[0] = ChunkTag;
            output[1] = Version;
            BinaryPrimitives.WriteUInt16LittleEndian(output.Slice(2), (ushort)n);
            BinaryPrimitives.WriteUInt32LittleEndian(output.Slice(4), (uint)index);
            BinaryPrimitives.WriteUInt64LittleEndian(output.Slice(8), key);
            BinaryPrimitives.WriteUInt32LittleEndian(output.Slice(16), (uint)scan.Length);
            scan.Slice(index * ChunkPayloadBytes, n).CopyTo(output.Slice(ChunkHeaderBytes));
            written = ChunkHeaderBytes + n;
            return true;
        }

        /// <summary>A chunk's header; its payload is <c>source.Slice(ChunkHeaderBytes, payloadLength)</c>. Checks the length against the index and size.</summary>
        public static bool TryDecodeChunk(ReadOnlySpan<byte> source, out ulong key, out int index, out int totalSize, out int payloadLength)
        {
            key = 0;
            index = 0;
            totalSize = 0;
            payloadLength = 0;
            if (source.Length < ChunkHeaderBytes || source[0] != ChunkTag || source[1] != Version) return false;
            int n = BinaryPrimitives.ReadUInt16LittleEndian(source.Slice(2));
            uint i = BinaryPrimitives.ReadUInt32LittleEndian(source.Slice(4));
            uint size = BinaryPrimitives.ReadUInt32LittleEndian(source.Slice(16));
            if (size == 0 || size > MaxScanBytes || i >= (uint)ChunkCountFor((int)size)) return false;
            if (n != ChunkLength((int)size, (int)i) || source.Length != ChunkHeaderBytes + n) return false;
            key = BinaryPrimitives.ReadUInt64LittleEndian(source.Slice(8));
            index = (int)i;
            totalSize = (int)size;
            payloadLength = n;
            return true;
        }

        public static bool TryEncodeGone(ulong key, Span<byte> output, out int written)
        {
            written = 0;
            if (output.Length < GoneBytes) return false;
            output[0] = GoneTag;
            output[1] = Version;
            BinaryPrimitives.WriteUInt16LittleEndian(output.Slice(2), 0);
            BinaryPrimitives.WriteUInt64LittleEndian(output.Slice(4), key);
            written = GoneBytes;
            return true;
        }

        public static bool TryDecodeGone(ReadOnlySpan<byte> source, out ulong key)
        {
            key = 0;
            if (source.Length != GoneBytes || source[0] != GoneTag || source[1] != Version) return false;
            key = BinaryPrimitives.ReadUInt64LittleEndian(source.Slice(4));
            return true;
        }
    }
}
