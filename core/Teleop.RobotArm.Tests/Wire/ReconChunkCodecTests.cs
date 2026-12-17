using Teleop.RobotArm.Wire;

namespace Teleop.RobotArm.Tests.Wire
{
    /// <summary>The scan port's chunk wire (docs/recon-scan-delivery.md section 4).</summary>
    public class ReconChunkCodecTests
    {
        [Fact]
        public void AFetch_RoundTrips_AndItsCountIs1To64()
        {
            var b = new byte[ReconChunkCodec.FetchBytes];
            Assert.True(ReconChunkCodec.TryEncodeFetch(0x1122334455667788UL, 300, 32, b, out int n));
            Assert.Equal(16, n);
            Assert.Equal(new byte[] { 0x91, 1, 32, 0, 44, 1, 0, 0, 0x88, 0x77 }, b.AsSpan(0, 10).ToArray());
            Assert.True(ReconChunkCodec.TryDecodeFetch(b, out ulong key, out uint first, out int count));
            Assert.Equal((0x1122334455667788UL, 300u, 32), (key, first, count));

            Assert.False(ReconChunkCodec.TryEncodeFetch(1, 0, 0, b, out _));
            Assert.False(ReconChunkCodec.TryEncodeFetch(1, 0, 65, b, out _));
            byte[] bad = (byte[])b.Clone();
            bad[2] = 65;
            Assert.False(ReconChunkCodec.TryDecodeFetch(bad, out _, out _, out _));
            bad = (byte[])b.Clone();
            bad[1] = 2;
            Assert.False(ReconChunkCodec.TryDecodeFetch(bad, out _, out _, out _));
            Assert.False(ReconChunkCodec.TryDecodeFetch(b.AsSpan(0, 15), out _, out _, out _));
        }

        [Fact]
        public void Chunks_CoverTheScan_TheLastOneShort_AndFitOneDatagram()
        {
            var scan = new byte[2 * ReconChunkCodec.ChunkPayloadBytes + 100];
            for (int i = 0; i < scan.Length; i++) scan[i] = (byte)(i * 31);
            Assert.Equal(3, ReconChunkCodec.ChunkCountFor(scan.Length));
            Assert.Equal(1152, ReconChunkCodec.ChunkLength(scan.Length, 1));
            Assert.Equal(100, ReconChunkCodec.ChunkLength(scan.Length, 2));
            Assert.Equal(0, ReconChunkCodec.ChunkLength(scan.Length, 3));

            var rebuilt = new byte[scan.Length];
            var b = new byte[ReconChunkCodec.MaxDatagramBytes];
            for (int i = 0; i < 3; i++)
            {
                Assert.True(ReconChunkCodec.TryEncodeChunk(77, scan, i, b, out int n));
                Assert.True(n <= ReconChunkCodec.MaxDatagramBytes);
                Assert.True(ReconChunkCodec.TryDecodeChunk(b.AsSpan(0, n), out ulong key, out int index, out int total, out int length));
                Assert.Equal((77UL, i, scan.Length), (key, index, total));
                b.AsSpan(ReconChunkCodec.ChunkHeaderBytes, length).CopyTo(rebuilt.AsSpan(index * ReconChunkCodec.ChunkPayloadBytes));
            }

            Assert.Equal(scan, rebuilt);
            Assert.False(ReconChunkCodec.TryEncodeChunk(77, scan, 3, b, out _));
            Assert.False(ReconChunkCodec.TryEncodeChunk(77, scan, -1, b, out _));
            Assert.False(ReconChunkCodec.TryEncodeChunk(77, scan, 0, new byte[1171], out _));
        }

        [Fact]
        public void AChunkWhoseLengthDisagreesWithItsIndexAndSize_IsRefused()
        {
            var scan = new byte[1500];
            var b = new byte[ReconChunkCodec.MaxDatagramBytes];
            Assert.True(ReconChunkCodec.TryEncodeChunk(5, scan, 1, b, out int n));
            Assert.Equal(20 + 348, n);
            Assert.False(ReconChunkCodec.TryDecodeChunk(b.AsSpan(0, n - 1), out _, out _, out _, out _)); // truncated
            byte[] bad = b.AsSpan(0, n).ToArray();
            bad[4] = 2; // past the end
            Assert.False(ReconChunkCodec.TryDecodeChunk(bad, out _, out _, out _, out _));
            bad = b.AsSpan(0, n).ToArray();
            bad[4] = 0; // a first chunk is a full one
            Assert.False(ReconChunkCodec.TryDecodeChunk(bad, out _, out _, out _, out _));
            bad = b.AsSpan(0, n).ToArray();
            BitConverter.GetBytes((uint)ReconChunkCodec.MaxScanBytes + 1).CopyTo(bad, 16);
            Assert.False(ReconChunkCodec.TryDecodeChunk(bad, out _, out _, out _, out _));
        }

        [Fact]
        public void Gone_RoundTrips()
        {
            var b = new byte[ReconChunkCodec.GoneBytes];
            Assert.True(ReconChunkCodec.TryEncodeGone(0xABCDUL, b, out int n));
            Assert.Equal(12, n);
            Assert.True(ReconChunkCodec.TryDecodeGone(b, out ulong key));
            Assert.Equal(0xABCDUL, key);
            Assert.False(ReconChunkCodec.TryDecodeGone(b.AsSpan(0, 11), out _));
        }

        [Fact]
        public void TheLargestScan_Is32MiB_InChunksTheFetchCanName()
        {
            Assert.Equal(29128, ReconChunkCodec.ChunkCountFor(ReconChunkCodec.MaxScanBytes));
            Assert.Equal(29128u, ReconScanCodec.ChunkCountFor((uint)ReconChunkCodec.MaxScanBytes));
            Assert.Equal(1200, ReconChunkCodec.ChunkHeaderBytes + ReconChunkCodec.ChunkPayloadBytes + 28); // UDP+IPv4 header room
        }
    }
}
