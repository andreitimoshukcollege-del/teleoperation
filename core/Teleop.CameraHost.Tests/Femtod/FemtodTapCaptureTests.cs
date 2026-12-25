using System.Diagnostics;
using System.Net.Sockets;
using Teleop.CameraHost.Femtod;
using Teleop.CameraHost.V4l2;
using Teleop.Core.Types;

namespace Teleop.CameraHost.Tests.Femtod
{
    /// <summary>
    /// <see cref="FemtodTapCapture"/> against a fake femtod's tap (docs/femtod-protocol.md §3): the bytes and the stamps
    /// arrive unchanged, an unstamped frame stays unstamped, later header fields are skipped, and a stream out of step is
    /// refused rather than read on.
    /// </summary>
    public sealed class FemtodTapCaptureTests : IDisposable
    {
        private readonly FakeFemtod _femtod = new FakeFemtod();

        public void Dispose() => _femtod.Dispose();

        private (FemtodTapCapture Tap, Socket Server) Open(int initialCapacity = FemtodTapCapture.InitialPayloadCapacity)
        {
            _femtod.ListenTap();
            FemtodTapCapture tap = FemtodTapCapture.Connect(_femtod.TapPath, initialCapacity);
            return (tap, _femtod.AcceptTap());
        }

        private static byte[] Read(FemtodTapCapture tap, out CapturedFrame frame)
        {
            Assert.True(tap.TryDequeue(2000, out frame), "no frame within 2 s");
            byte[] bytes = tap.FrameBytes(frame).ToArray();
            tap.Requeue(frame);
            return bytes;
        }

        [LinuxOnlyFact]
        public void FramesArriveWithTheirBytesSizeSequenceAndStampUnchanged()
        {
            (FemtodTapCapture tap, Socket server) = Open();
            using (tap)
            {
                byte[] a = FakeFemtod.Jpeg(180_000, 1), b = FakeFemtod.Jpeg(4, 2);
                server.Send(FakeFemtod.Message(3, 1280, 720, 7, 123_456_789_012, a));
                server.Send(FakeFemtod.Message(1, 640, 360, 8, 123_490_000_000, b));

                Assert.Equal(a, Read(tap, out CapturedFrame fa));
                Assert.Equal(7u, fa.Sequence);
                Assert.Equal(1280u, tap.Width);
                Assert.Equal(720u, tap.Height);
                Assert.Equal(123_456_789_012L, fa.TimestampNanoseconds);
                // Into Stopwatch ticks exactly as a V4L2 buffer's CLOCK_MONOTONIC stamp (ADR 0014 §4).
                Assert.Equal(123_456_789_012L, ServeCommand.CaptureTicks(fa, 1_000_000_000L));
                Assert.Equal(1_234_567_890L, ServeCommand.CaptureTicks(fa, 10_000_000L));
                Assert.Equal(ExpectedTicks(123_456_789_012L), ServeCommand.CaptureTicks(fa, Stopwatch.Frequency));

                Assert.Equal(b, Read(tap, out CapturedFrame fb));
                Assert.Equal(8u, fb.Sequence);
                Assert.Equal(640u, tap.Width);
                Assert.Equal(360u, tap.Height);
                Assert.Equal(123_490_000_000L, ServeCommand.CaptureTicks(fb, 1_000_000_000L));
                Assert.Equal(2, tap.Frames);
                Assert.Equal(0, tap.SequenceGaps);
            }
        }

        private static long ExpectedTicks(long ns) =>
            Stopwatch.Frequency == 1_000_000_000L ? ns : (long)(ns * (Stopwatch.Frequency / 1e9));

        [LinuxOnlyFact]
        public void AFrameWithoutBit0IsUnset_NeverASubstitute()
        {
            (FemtodTapCapture tap, Socket server) = Open();
            using (tap)
            {
                // Bit 1 alone (device clock) and a non-zero capture_ns: still no CLOCK_MONOTONIC stamp, so unset.
                server.Send(FakeFemtod.Message(2, 1280, 720, 1, 999_000_000, FakeFemtod.Jpeg(100, 3)));
                server.Send(FakeFemtod.Message(0, 1280, 720, 2, 0, FakeFemtod.Jpeg(100, 4)));
                // Bit 0 with capture_ns 0 is not a stamp either.
                server.Send(FakeFemtod.Message(1, 1280, 720, 3, 0, FakeFemtod.Jpeg(100, 5)));
                for (int i = 0; i < 3; i++)
                {
                    Read(tap, out CapturedFrame f);
                    Assert.Equal(LatencyTrace.Unset, ServeCommand.CaptureTicks(f, 1_000_000_000L));
                }
            }
        }

        [LinuxOnlyFact]
        public void ExtraHeaderBytesAreSkipped_AndAMessageMayArriveInPieces()
        {
            (FemtodTapCapture tap, Socket server) = Open(initialCapacity: 8);
            using (tap)
            {
                byte[] a = FakeFemtod.Jpeg(1000, 6), b = FakeFemtod.Jpeg(3000, 7);
                // 40- and 64-byte headers: later fields the reader does not know.
                byte[] wire = FakeFemtod.Message(3, 1280, 720, 10, 5_000_000_000, a, extraHeader: 8)
                    .Concat(FakeFemtod.Message(3, 1280, 720, 11, 5_033_000_000, b, extraHeader: 32)).ToArray();
                // Dribbled out a few bytes at a time, splitting the header, the skip and the payload.
                var sender = new Thread(() =>
                {
                    for (int i = 0; i < wire.Length; i += 7)
                    {
                        server.Send(wire, i, Math.Min(7, wire.Length - i), SocketFlags.None);
                        if (i < 120)
                        {
                            Thread.Sleep(1);
                        }
                    }
                });
                sender.Start();
                Assert.Equal(a, Read(tap, out CapturedFrame fa));
                Assert.Equal(5_000_000_000L, fa.TimestampNanoseconds);
                Assert.Equal(b, Read(tap, out CapturedFrame fb));
                Assert.Equal(11u, fb.Sequence);
                sender.Join();
                // The 8-byte buffer grew for the 3000-byte frame; growth is by whole steps, not per frame.
                Assert.True(tap.PayloadCapacity >= 3000);
            }
        }

        [LinuxOnlyFact]
        public void NoFrameIsATimeout_NotAnError()
        {
            (FemtodTapCapture tap, Socket server) = Open();
            using (tap)
            {
                // Half a header: still nothing whole.
                server.Send(FakeFemtod.Message(3, 1280, 720, 1, 1, FakeFemtod.Jpeg(50, 1)), 0, 20, SocketFlags.None);
                var sw = Stopwatch.StartNew();
                Assert.False(tap.TryDequeue(150, out _));
                Assert.InRange(sw.ElapsedMilliseconds, 100, 2000);
            }
        }

        [LinuxOnlyFact]
        public void GapsInSeqAreCounted_IncludingAcrossTheWrap()
        {
            (FemtodTapCapture tap, Socket server) = Open();
            using (tap)
            {
                foreach (uint seq in new uint[] { 4294967293, 4294967295, 1, 2, 6 })
                {
                    server.Send(FakeFemtod.Message(3, 1280, 720, seq, 1_000_000, FakeFemtod.Jpeg(10, 1)));
                }

                for (int i = 0; i < 5; i++)
                {
                    Read(tap, out _);
                }

                // 4294967294 skipped, 0 skipped, 3..5 skipped.
                Assert.Equal(5, tap.SequenceGaps);
            }
        }

        [LinuxOnlyFact]
        public void BadMagicIsRefused()
        {
            AssertRefused(FakeFemtod.Message(3, 1280, 720, 1, 1, FakeFemtod.Jpeg(10, 1), magic: 0x32505446 /* FTP2 */), "magic");
        }

        [LinuxOnlyFact]
        public void ABadFourccIsRefused()
        {
            AssertRefused(FakeFemtod.Message(3, 1280, 720, 1, 1, FakeFemtod.Jpeg(10, 1), fourcc: 0x56595559 /* YUYV */), "fourcc");
        }

        [LinuxOnlyFact]
        public void AHeaderLengthUnder32IsRefused()
        {
            byte[] m = FakeFemtod.Message(3, 1280, 720, 1, 1, FakeFemtod.Jpeg(10, 1));
            m[4] = 16;
            AssertRefused(m, "header_len");
        }

        [LinuxOnlyFact]
        public void APayloadLengthOfZeroOrOver8MiBIsRefused()
        {
            byte[] m = FakeFemtod.Message(3, 1280, 720, 1, 1, FakeFemtod.Jpeg(10, 1));
            System.Buffers.Binary.BinaryPrimitives.WriteUInt32LittleEndian(m.AsSpan(24), 0);
            AssertRefused(m, "payload_len");
            using var again = new FakeFemtod();
            byte[] big = FakeFemtod.Message(3, 1280, 720, 1, 1, FakeFemtod.Jpeg(10, 1));
            System.Buffers.Binary.BinaryPrimitives.WriteUInt32LittleEndian(big.AsSpan(24), TapHeader.MaxPayloadLength + 1);
            AssertRefused(big, "payload_len", again);
        }

        [LinuxOnlyFact]
        public void TheServiceClosingTheTapIsALoss()
        {
            (FemtodTapCapture tap, Socket server) = Open();
            using (tap)
            {
                server.Send(FakeFemtod.Message(3, 1280, 720, 1, 1, FakeFemtod.Jpeg(10, 1)));
                Read(tap, out _);
                server.Shutdown(SocketShutdown.Both);
                server.Dispose();
                Assert.Throws<EndOfStreamException>(() => tap.TryDequeue(2000, out _));
            }
        }

        [LinuxOnlyFact]
        public void ConnectingToNoServiceThrows()
        {
            Assert.Throws<SocketException>(() => FemtodTapCapture.Connect(_femtod.TapPath));
        }

        /// <summary>
        /// Root CLAUDE.md invariant 8's discipline, here for the sender's per-frame path: a frame read from the tap
        /// allocates nothing once the payload buffer has its size (the same two-clean-windows rule as Core's
        /// <c>AllocationAssert</c>, which this project does not reference).
        /// </summary>
        [LinuxOnlyFact]
        public void ReadingAFrameAllocatesNothing()
        {
            (FemtodTapCapture tap, Socket server) = Open();
            using (tap)
            {
                byte[] message = FakeFemtod.Message(3, 1280, 720, 0, 1_000_000, FakeFemtod.Jpeg(2000, 9));
                var stop = new ManualResetEventSlim(false);
                var writer = new Thread(() =>
                {
                    uint seq = 0;
                    try
                    {
                        while (!stop.IsSet)
                        {
                            System.Buffers.Binary.BinaryPrimitives.WriteUInt32LittleEndian(message.AsSpan(12), seq++);
                            server.Send(message);
                        }
                    }
                    catch (Exception)
                    {
                    }
                }) { IsBackground = true };
                writer.Start();
                long sum = 0;
                void One()
                {
                    if (!tap.TryDequeue(2000, out CapturedFrame f))
                    {
                        throw new TimeoutException("the writer stalled");
                    }

                    sum += tap.FrameBytes(f)[100];
                    tap.Requeue(f);
                }

                // One delegate, made before any window opens.
                Action one = One;
                try
                {
                    const int iterations = 2000;
                    Loop(one, iterations);
                    int clean = 0;
                    var windows = new List<long>();
                    for (int w = 0; w < 5 && clean < 2; w++)
                    {
                        long before = GC.GetAllocatedBytesForCurrentThread();
                        Loop(one, iterations);
                        long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
                        windows.Add(bytes);
                        clean = bytes == 0 ? clean + 1 : 0;
                    }

                    Assert.True(clean == 2, $"bytes allocated per window of {iterations} frames: [{string.Join(", ", windows)}]");
                    Assert.True(sum > 0);
                    Assert.Equal(0, tap.SequenceGaps);
                }
                finally
                {
                    stop.Set();
                    server.Dispose();
                    writer.Join(2000);
                }
            }
        }

        [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.NoInlining)]
        private static void Loop(Action action, int n)
        {
            for (int i = 0; i < n; i++)
            {
                action();
            }
        }

        private void AssertRefused(byte[] message, string why, FakeFemtod? femtod = null)
        {
            femtod ??= _femtod;
            femtod.ListenTap();
            using FemtodTapCapture tap = FemtodTapCapture.Connect(femtod.TapPath);
            Socket server = femtod.AcceptTap();
            server.Send(message);
            var e = Assert.Throws<InvalidDataException>(() => tap.TryDequeue(2000, out _));
            Assert.Contains(why, e.Message);
            Assert.Equal(0, tap.Frames);
        }
    }
}
