using System.Diagnostics;
using System.Net;
using System.Net.Sockets;
using Teleop.RobotArm.Wire;
using Teleop.RobotHost.Recon;

namespace Teleop.RobotHost.Tests.Recon
{
    /// <summary>The scan port over loopback: chunks for a fetch, gone for a stale key, and the busy rate while teleop commands arrive.</summary>
    public sealed class ReconScanServerTests
    {
        private static readonly long Tps = Stopwatch.Frequency;

        private static ReconOffer MakeOffer(int size)
        {
            var bytes = new byte[size];
            new Random(5).NextBytes(bytes);
            return ReconOffer.Unchecked(bytes);
        }

        private static Socket Client()
        {
            var s = new Socket(AddressFamily.InterNetwork, SocketType.Dgram, ProtocolType.Udp) { ReceiveTimeout = 2000 };
            s.Bind(new IPEndPoint(IPAddress.Loopback, 0));
            return s;
        }

        private static void Fetch(Socket client, int port, ulong key, uint first, int count)
        {
            var buf = new byte[ReconChunkCodec.FetchBytes];
            Assert.True(ReconChunkCodec.TryEncodeFetch(key, first, count, buf, out int n));
            client.SendTo(buf, 0, n, SocketFlags.None, new IPEndPoint(IPAddress.Loopback, port));
        }

        /// <summary>A counter the server thread bumps, read once it reaches <paramref name="expected"/> or 2 s have passed.</summary>
        private static long Settled(Func<long> counter, long expected)
        {
            var sw = Stopwatch.StartNew();
            long v;
            while ((v = counter()) < expected && sw.ElapsedMilliseconds < 2000) Thread.Sleep(1);
            return v;
        }

        [Fact]
        public void AFetch_GetsItsChunks_ClippedToTheScan_AndTheyRebuildIt()
        {
            ReconOffer offer = MakeOffer(5000); // 5 chunks
            using var server = new ReconScanServer(0, () => offer, Stopwatch.GetTimestamp, Tps, 16, 2);
            server.Start();
            using Socket client = Client();
            Fetch(client, server.Port, offer.Key, 2, 64);

            var rebuilt = new byte[offer.Bytes.Length];
            var seen = new HashSet<int>();
            var buf = new byte[ReconChunkCodec.MaxDatagramBytes];
            while (seen.Count < 3)
            {
                int n = client.Receive(buf);
                Assert.True(ReconChunkCodec.TryDecodeChunk(buf.AsSpan(0, n), out ulong key, out int index, out int total, out int len));
                Assert.Equal(offer.Key, key);
                Assert.Equal(5000, total);
                Assert.InRange(index, 2, 4);
                Assert.True(seen.Add(index));
                buf.AsSpan(ReconChunkCodec.ChunkHeaderBytes, len).CopyTo(rebuilt.AsSpan(index * ReconChunkCodec.ChunkPayloadBytes));
            }

            int from = 2 * ReconChunkCodec.ChunkPayloadBytes;
            Assert.Equal(offer.Bytes.AsSpan(from).ToArray(), rebuilt.AsSpan(from).ToArray());
            Assert.Equal(3, Settled(() => server.ChunksSent, 3));
        }

        [Fact]
        public void AFurtherFile_IsServedBesideTheOffer_AndWithoutOne()
        {
            ReconOffer? offer = MakeOffer(2000);
            ReconOffer extra = MakeOffer(700);
            using var server = new ReconScanServer(0, () => offer, Stopwatch.GetTimestamp, Tps, 16, 2) { Further = k => k == extra.Key ? extra : null };
            server.Start();
            using Socket client = Client();
            var buf = new byte[ReconChunkCodec.MaxDatagramBytes];
            for (int turn = 0; turn < 2; turn++, offer = null)
            {
                Fetch(client, server.Port, extra.Key, 0, 1);
                int n = client.Receive(buf);
                Assert.True(ReconChunkCodec.TryDecodeChunk(buf.AsSpan(0, n), out ulong key, out _, out int total, out int length));
                Assert.Equal((extra.Key, 700, 700), (key, total, length));
                Assert.Equal(extra.Bytes, buf.AsSpan(ReconChunkCodec.ChunkHeaderBytes, length).ToArray());
            }
        }

        [Fact]
        public void AStaleKey_OrNoScan_GetsGone()
        {
            ReconOffer? offer = MakeOffer(2000);
            using var server = new ReconScanServer(0, () => offer, Stopwatch.GetTimestamp, Tps, 16, 2);
            server.Start();
            using Socket client = Client();
            var buf = new byte[ReconChunkCodec.MaxDatagramBytes];

            Fetch(client, server.Port, offer.Key ^ 1, 0, 1);
            int n = client.Receive(buf);
            Assert.True(ReconChunkCodec.TryDecodeGone(buf.AsSpan(0, n), out ulong gone));
            Assert.Equal(offer.Key ^ 1, gone);

            ulong key = offer.Key;
            offer = null;
            Fetch(client, server.Port, key, 0, 1);
            n = client.Receive(buf);
            Assert.True(ReconChunkCodec.TryDecodeGone(buf.AsSpan(0, n), out gone));
            Assert.Equal(key, gone);
            Assert.Equal(2, Settled(() => server.GonesSent, 2));
            Assert.Equal(0, server.ChunksSent);
        }

        [Fact]
        public void TheBusyRate_AppliesForHalfASecondAfterEachCommand()
        {
            using var server = new ReconScanServer(0, () => null, () => 0, 1000, 16, 2);
            Assert.Equal(16e6 / 8, server.BytesPerSecond(0));
            server.MarkCommand(100);
            Assert.Equal(2e6 / 8, server.BytesPerSecond(100));
            Assert.Equal(2e6 / 8, server.BytesPerSecond(600));
            Assert.Equal(16e6 / 8, server.BytesPerSecond(601));
        }

        [Fact]
        public void WhileCommandsArrive_TheScanGoesAtTheBusyRate()
        {
            ReconOffer offer = MakeOffer(64 * ReconChunkCodec.ChunkPayloadBytes); // 73.7 kB
            using var server = new ReconScanServer(0, () => offer, Stopwatch.GetTimestamp, Tps, 16, 0.4); // 50 kB/s busy
            server.MarkCommand(long.MaxValue / 2);
            server.Start();
            using Socket client = Client();
            var watch = Stopwatch.StartNew();
            Fetch(client, server.Port, offer.Key, 0, 64);
            var buf = new byte[ReconChunkCodec.MaxDatagramBytes];
            for (int got = 0; got < 64; got++) client.Receive(buf);
            // 16 kB of burst, then 57 kB at 50 kB/s: about 1.15 s; at the full rate it would take under 0.1 s.
            Assert.InRange(watch.Elapsed.TotalSeconds, 0.9, 1.8);
        }
    }
}
