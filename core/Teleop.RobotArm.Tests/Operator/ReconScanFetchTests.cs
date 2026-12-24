using System.Security.Cryptography;
using Teleop.Core.Contracts;
using Teleop.Core.Time;
using Teleop.Core.Transport;
using Teleop.RobotArm.Operator;
using Teleop.RobotArm.Wire;

namespace Teleop.RobotArm.Tests.Operator
{
    /// <summary>The headset's fetch of an offered scan over the scan port (docs/recon-scan-delivery.md section 4).</summary>
    public class ReconScanFetchTests
    {
        private const long Tps = 10_000_000;

        /// <summary>The headset's scan socket, with RobotHost's stateless chunk server behind it: loss, duplicates and delay on demand.</summary>
        private sealed class ScanServer : ITransport
        {
            private readonly Random _random;
            private readonly Queue<(byte[] Bytes, long Arrival)> _incoming = new Queue<(byte[], long)>();
            private readonly byte[] _chunk = new byte[ReconChunkCodec.MaxDatagramBytes];
            public byte[] Scan;
            public ulong Key;
            public double Loss;
            public double Duplicate;
            public long OneWay = Tps / 200;
            public bool Gone;
            public bool Silent;
            public int Fetches;
            public double BytesPerSecond;
            private long _nextFree;
            public int ChunksSent;

            /// <summary>Chunk indices lost the first time they are sent, and only then.</summary>
            public readonly HashSet<int> DropOnce = new HashSet<int>();

            public ScanServer(byte[] scan, int seed)
            {
                Scan = scan;
                Key = KeyOf(scan);
                _random = new Random(seed);
            }

            public int MaxPayloadBytes => ReconChunkCodec.MaxDatagramBytes;

            public void Reset()
            {
            }

            public bool Send(ReadOnlySpan<byte> payload, long nowTicks)
            {
                if (!ReconChunkCodec.TryDecodeFetch(payload, out ulong key, out uint first, out int count)) return true;
                Fetches++;
                if (Silent || _random.NextDouble() < Loss) return true;
                if (Gone || key != Key)
                {
                    var g = new byte[ReconChunkCodec.GoneBytes];
                    ReconChunkCodec.TryEncodeGone(key, g, out _);
                    _incoming.Enqueue((g, nowTicks + 2 * OneWay));
                    return true;
                }

                for (int i = (int)first; i < first + count; i++)
                {
                    if (!ReconChunkCodec.TryEncodeChunk(Key, Scan, i, _chunk, out int n)) break;
                    if (DropOnce.Remove(i)) continue;
                    if (_random.NextDouble() < Loss) continue;
                    byte[] d = _chunk.AsSpan(0, n).ToArray();
                    long arrival = nowTicks + 2 * OneWay;
                    if (BytesPerSecond > 0)
                    {
                        // RobotHost's token bucket: one chunk after another at the cap, fetches queued behind each other.
                        _nextFree = Math.Max(_nextFree, nowTicks) + (long)(n / BytesPerSecond * Tps);
                        arrival = _nextFree + OneWay;
                    }

                    _incoming.Enqueue((d, arrival));
                    ChunksSent++;
                    if (_random.NextDouble() < Duplicate) _incoming.Enqueue((d, arrival));
                }

                return true;
            }

            public bool TryReceive(long nowTicks, Span<byte> destination, out int byteCount, out long arrivalTicks)
            {
                byteCount = 0;
                arrivalTicks = 0;
                if (_incoming.Count == 0 || _incoming.Peek().Arrival > nowTicks) return false;
                (byte[] bytes, long arrival) = _incoming.Dequeue();
                bytes.CopyTo(destination);
                byteCount = bytes.Length;
                arrivalTicks = arrival;
                return true;
            }
        }

        internal static byte[] FakeScan(int size, int seed)
        {
            var b = new byte[size];
            new Random(seed).NextBytes(b);
            b[0] = (byte)'T';
            b[1] = (byte)'S';
            b[2] = (byte)'C';
            b[3] = (byte)'N';
            return b;
        }

        private static byte[] Sha(byte[] b) => SHA256.HashData(b);

        private static ulong KeyOf(byte[] scan) => BitConverter.ToUInt64(Sha(scan), 0);

        /// <summary>Steps every 10 ms until the fetch is no longer fetching or <paramref name="seconds"/> pass; the time it took.</summary>
        private static double Run(ReconScanFetch fetch, ManualClock clock, double seconds)
        {
            long start = clock.NowTicks;
            while (fetch.State == ReconFetchState.Fetching && clock.NowTicks - start < (long)(seconds * Tps))
            {
                clock.SetTicks(clock.NowTicks + Tps / 100);
                fetch.Step(clock.NowTicks);
            }

            return (clock.NowTicks - start) / (double)Tps;
        }

        [Fact]
        public void AScan_ArrivesWhole_AndIsCheckedAgainstItsSha()
        {
            byte[] scan = FakeScan(500_000, 1);
            var server = new ScanServer(scan, 1);
            var clock = new ManualClock(Tps);
            var fetch = new ReconScanFetch(server, clock);
            Assert.True(fetch.Start(Sha(scan), scan.Length, 0));
            Assert.Equal(435, fetch.ChunkCount);
            Run(fetch, clock, 20);
            Assert.Equal(ReconFetchState.Complete, fetch.State);
            Assert.Equal(scan, fetch.Bytes.ToArray());
            Assert.Equal(1.0, fetch.Progress);
            Assert.Equal(0, fetch.DuplicateChunks);
            Assert.Equal(14, fetch.FetchesSent); // 435 chunks in runs of 32, nothing asked twice
        }

        [Fact]
        public void UnderLossAndDuplicates_ItStillArrivesWhole()
        {
            byte[] scan = FakeScan(300_000, 2);
            var server = new ScanServer(scan, 2) { Loss = 0.2, Duplicate = 0.1 };
            var clock = new ManualClock(Tps);
            var fetch = new ReconScanFetch(server, clock);
            Assert.True(fetch.Start(Sha(scan), scan.Length, 0));
            double took = Run(fetch, clock, 60);
            Assert.Equal(ReconFetchState.Complete, fetch.State);
            Assert.Equal(scan, fetch.Bytes.ToArray());
            Assert.True(fetch.DuplicateChunks > 0);
            Assert.True(took < 10, $"took {took} s");
        }

        [Fact]
        public void ChunksLostFromLaterSlots_AreAskedAgain_WhenAnEarlierSlotHasNothingLeftToAsk()
        {
            // 2026-12-18 on the headset: a chunk lost from the second (or a later) fetch in flight was never asked again once the
            // first slot found nothing left to ask, and every scan stalled 10 s later.
            byte[] scan = FakeScan(300_000, 12); // 261 chunks: the first four fetches ask 0-31, 32-63, 64-95 and 96-127
            var server = new ScanServer(scan, 12);
            server.DropOnce.Add(40);
            server.DropOnce.Add(100);
            var clock = new ManualClock(Tps);
            var fetch = new ReconScanFetch(server, clock);
            Assert.True(fetch.Start(Sha(scan), scan.Length, 0));
            double took = Run(fetch, clock, 30);
            Assert.Equal(ReconFetchState.Complete, fetch.State);
            Assert.Equal(scan, fetch.Bytes.ToArray());
            Assert.True(took < 1, $"took {took} s"); // one quiet quarter second, then the two chunks asked again
            Assert.Equal(11, fetch.FetchesSent); // 9 runs, and one fetch for each lost chunk
        }

        [Fact]
        public void AtTheBusyRate_ChunksStillComing_AreNotAskedOver()
        {
            // 2 Mbit/s while the operator commands (docs/recon-scan-delivery.md section 4): 4 fetches of 32 chunks take about 0.6 s.
            byte[] scan = FakeScan(1_000_000, 11);
            var server = new ScanServer(scan, 11) { BytesPerSecond = 2_000_000 / 8.0 };
            var clock = new ManualClock(Tps);
            var fetch = new ReconScanFetch(server, clock);
            fetch.Start(Sha(scan), scan.Length, 0);
            double took = Run(fetch, clock, 30);
            Assert.Equal(ReconFetchState.Complete, fetch.State);
            Assert.InRange(took, 4.0, 5.5); // 1 MB at 250 kB/s, and little more
            Assert.True(server.ChunksSent < fetch.ChunkCount * 1.15, $"{server.ChunksSent} chunks sent for {fetch.ChunkCount}");
            Assert.Equal(0, fetch.DuplicateChunks);
        }

        [Fact]
        public void StartFromAStatus_TakesItsOffer()
        {
            byte[] scan = FakeScan(5000, 3);
            var server = new ScanServer(scan, 3);
            var clock = new ManualClock(Tps);
            var fetch = new ReconScanFetch(server, clock);
            var status = new ReconStatus();
            Assert.False(fetch.Start(status, 0)); // no offer
            status.SetSha256(Sha(scan));
            status.ScanBytes = (uint)scan.Length;
            Assert.True(fetch.Start(status, 0));
            Assert.True(fetch.IsFor(Sha(scan)));
            Run(fetch, clock, 5);
            Assert.Equal(ReconFetchState.Complete, fetch.State);
            Assert.True(fetch.IsFor(Sha(scan)));
            Assert.False(fetch.IsFor(new byte[32]));
            fetch.Cancel();
            Assert.False(fetch.IsFor(Sha(scan)));
            Assert.True(fetch.Bytes.IsEmpty);
        }

        [Fact]
        public void AScanTheHostNoLongerOffers_FailsAsGone()
        {
            byte[] scan = FakeScan(50_000, 4);
            var server = new ScanServer(scan, 4) { Gone = true };
            var clock = new ManualClock(Tps);
            var fetch = new ReconScanFetch(server, clock);
            fetch.Start(Sha(scan), scan.Length, 0);
            Run(fetch, clock, 5);
            Assert.Equal((ReconFetchState.Failed, ReconFetchFailure.Gone), (fetch.State, fetch.Failure));
        }

        [Fact]
        public void ASilentHost_StallsAfter10s_RetryingEveryQuarterSecond()
        {
            byte[] scan = FakeScan(50_000, 5);
            var server = new ScanServer(scan, 5) { Silent = true };
            var clock = new ManualClock(Tps);
            var fetch = new ReconScanFetch(server, clock);
            fetch.Start(Sha(scan), scan.Length, 0);
            double took = Run(fetch, clock, 30);
            Assert.Equal((ReconFetchState.Failed, ReconFetchFailure.Stalled), (fetch.State, fetch.Failure));
            Assert.InRange(took, 10.0, 10.1);
            // 44 chunks: two runs, each re-asked every 0.25 s for 10 s.
            Assert.InRange(fetch.FetchesSent, 2 * 40, 2 * 42);
        }

        [Fact]
        public void BytesThatDoNotMatchTheSha_FailAsAMismatch_AndBytesThatAreNotAScan_AsNotAScan()
        {
            byte[] scan = FakeScan(20_000, 6);
            byte[] other = (byte[])scan.Clone();
            other[100] ^= 1;
            var server = new ScanServer(other, 6) { Key = KeyOf(scan) };
            var clock = new ManualClock(Tps);
            var fetch = new ReconScanFetch(server, clock);
            fetch.Start(Sha(scan), scan.Length, 0);
            Run(fetch, clock, 5);
            Assert.Equal(ReconFetchFailure.HashMismatch, fetch.Failure);
            Assert.True(fetch.Bytes.IsEmpty);

            byte[] notScan = FakeScan(20_000, 7);
            notScan[0] = (byte)'X';
            server = new ScanServer(notScan, 7);
            fetch = new ReconScanFetch(server, clock);
            fetch.Start(Sha(notScan), notScan.Length, clock.NowTicks);
            Run(fetch, clock, 5);
            Assert.Equal(ReconFetchFailure.NotAScan, fetch.Failure);
        }

        [Fact]
        public void ChunksOfAnotherScan_AreIgnored()
        {
            byte[] scan = FakeScan(20_000, 8);
            byte[] other = FakeScan(20_000, 9);
            var server = new ScanServer(other, 8) { Key = KeyOf(other) };
            var clock = new ManualClock(Tps);
            var fetch = new ReconScanFetch(server, clock);
            fetch.Start(Sha(scan), scan.Length, 0);
            Run(fetch, clock, 1);
            // The server answers another key with gone; a chunk of the other scan never counts.
            Assert.Equal(0, fetch.ChunksReceived);
        }

        [Fact]
        public void TheWireRefusesWhatItCannotCarry()
        {
            var clock = new ManualClock(Tps);
            var server = new ScanServer(FakeScan(10, 0), 0);
            var fetch = new ReconScanFetch(server, clock);
            Assert.False(fetch.Start(new byte[32], 0, 0));
            Assert.False(fetch.Start(new byte[32], ReconChunkCodec.MaxScanBytes + 1, 0));
            Assert.False(fetch.Start(new byte[31], 10, 0));
            Assert.Throws<ArgumentException>(() => new ReconScanFetch(new LoopbackTransport(512, 4), clock));
        }

        [Fact]
        public void Fetching_AllocatesNothing()
        {
            byte[] scan = FakeScan(2_000_000, 10);
            var server = new ScanServer(scan, 10) { Silent = true };
            var clock = new ManualClock(Tps);
            var fetch = new ReconScanFetch(server, clock);
            fetch.Start(Sha(scan), scan.Length, 0);
            long t = 0;
            Teleop.Core.Tests.TestSupport.AllocationAssert.Zero(() =>
            {
                t += Tps / 1000;
                fetch.Step(t);
            }, iterations: 500);
        }
    }
}
