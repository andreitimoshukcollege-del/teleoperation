using System.Diagnostics;
using System.Text;
using Teleop.CameraHost.Femtod;
using Teleop.CameraHost.V4l2;

namespace Teleop.CameraHost.Tests.Femtod
{
    /// <summary>
    /// The status client and <see cref="FemtodSource"/> against a fake femtod's control socket and tap
    /// (docs/femtod-protocol.md §1-3), and <see cref="ServeCommand"/>'s loop reconnecting a stalled tap.
    /// </summary>
    public sealed class FemtodSourceTests : IDisposable
    {
        private readonly FakeFemtod _femtod = new FakeFemtod();
        private readonly List<string> _log = new List<string>();

        public void Dispose() => _femtod.Dispose();

        private FemtodSource Source(string? fallback, double timeoutSeconds) =>
            new FemtodSource(new FemtodOptions(_femtod.Label, _femtod.RunDir, fallback, timeoutSeconds),
                Stopwatch.GetTimestamp, Stopwatch.Frequency, line => { lock (_log) { _log.Add(line); } },
                statusTimeoutMilliseconds: 500, statusIntervalSeconds: 0.1);

        [Fact]
        public void TheProtocolsStatusExampleParses()
        {
            // docs/femtod-protocol.md §2's example, trimmed to one line.
            const string line = "{\"ok\":true,\"event\":\"status\",\"version\":\"femtod 1\",\"pid\":1234,\"uptime_s\":3605.2," +
                "\"config\":{\"depth_mode\":\"wfov_binned\",\"depth_fps\":5,\"color_fps\":30,\"color\":\"1280x720\"}," +
                "\"cameras\":[{\"label\":\"left\",\"serial\":\"CL8K14101J3\",\"state\":\"streaming\",\"usb_port\":\"1.4.3\"," +
                "\"motion\":{\"mean_mm\":[1.4,1.5],\"changed_frac\":[0.011,0.012]},\"tap_clients\":1,\"tap_sent\":108000,\"tap_dropped\":12}," +
                "{\"label\":\"right\",\"serial\":\"CL8K14101EY\",\"state\":\"missing\"}],\"job\":null,\"disk_free_gb\":5.9}";
            Assert.True(FemtodStatusClient.TryParse(Encoding.UTF8.GetBytes(line), "right", out FemtodStatus s, out string error), error);
            Assert.True(s.Ok);
            Assert.Equal("femtod 1", s.Version);
            Assert.Equal("missing", s.CameraState);
            Assert.Equal("left=streaming, right=missing", s.Cameras);

            Assert.True(FemtodStatusClient.TryParse(Encoding.UTF8.GetBytes(line), "front", out s, out _));
            Assert.Null(s.CameraState);

            // A failure reply is still an answer.
            Assert.True(FemtodStatusClient.TryParse(Encoding.UTF8.GetBytes("{\"ok\":false,\"error\":\"internal\",\"message\":\"x\"}"), "left", out s, out _));
            Assert.False(s.Ok);

            Assert.False(FemtodStatusClient.TryParse(Encoding.UTF8.GetBytes("hello"), "left", out _, out error));
            Assert.Contains("not JSON", error);
            Assert.False(FemtodStatusClient.TryParse(Encoding.UTF8.GetBytes("{\"event\":\"status\"}"), "left", out _, out _));
        }

        [LinuxOnlyFact]
        public void StatusAsksOneLineAndReadsOneLine()
        {
            _femtod.ServeControl(_ => _femtod.StatusLine("busy"));
            Assert.True(FemtodStatusClient.TryStatus(_femtod.ControlPath, "left", 1000, out FemtodStatus s, out string error), error);
            Assert.Equal("busy", s.CameraState);
            Assert.True(_femtod.Requests.TryDequeue(out string? request));
            Assert.Equal("status", request);
        }

        [LinuxOnlyFact]
        public void StatusFailsFastWhenTheServiceIsDown_AndOnSilenceAfterItsTimeout()
        {
            var sw = Stopwatch.StartNew();
            Assert.False(FemtodStatusClient.TryStatus(_femtod.ControlPath, "left", 1000, out _, out string error));
            Assert.True(sw.ElapsedMilliseconds < 500, $"a missing socket took {sw.ElapsedMilliseconds} ms");
            Assert.Contains("missing", error);

            _femtod.ServeControl(_ => null);
            Assert.False(FemtodStatusClient.TryStatus(_femtod.ControlPath, "left", 1000, out _, out error));
            Assert.Contains("closed without a reply", error);
        }

        [LinuxOnlyFact]
        public void ADownServiceFallsBackToV4l2_ThenReturnsToTheTapWhenItAnswers()
        {
            FemtodSource source = Source("/dev/v4l/by-path/fake-1.4.3-video-index0", timeoutSeconds: 0.4);
            var opened = new List<string>();
            IFrameSource? OpenV4l2(string path)
            {
                opened.Add(path);
                return null; // no camera in a test
            }

            // Down: the tap is missing, status fails; within the timeout nothing falls back.
            Assert.Null(source.TryOpen(OpenV4l2));
            Assert.Empty(opened);
            bool switched = false;
            var sw = Stopwatch.StartNew();
            while (!switched && sw.ElapsedMilliseconds < 3000)
            {
                switched = source.Step();
                Thread.Sleep(10);
            }

            Assert.True(switched, "never fell back");
            Assert.InRange(sw.ElapsedMilliseconds, 400, 3000);
            Assert.Equal(FemtodSourceKind.V4l2, source.Policy.Source);
            Assert.Equal(1, source.Fallbacks);
            Assert.Null(source.TryOpen(OpenV4l2));
            Assert.Equal(new[] { "/dev/v4l/by-path/fake-1.4.3-video-index0" }, opened);
            Assert.Contains(_log, l => l.StartsWith("[camera] falling back to V4L2 /dev/v4l/by-path/fake-1.4.3-video-index0", StringComparison.Ordinal));

            // The service comes back: the next status answers, the sender leaves V4L2 and connects to the tap.
            _femtod.ListenTap();
            _femtod.ServeControl(_ => _femtod.StatusLine("busy"));
            switched = false;
            sw.Restart();
            while (!switched && sw.ElapsedMilliseconds < 3000)
            {
                switched = source.Step();
                Thread.Sleep(10);
            }

            Assert.True(switched, "never returned to the tap");
            Assert.Equal(FemtodSourceKind.Tap, source.Policy.Source);
            Assert.Equal(1, source.Returns);
            Assert.Contains(_log, l => l.StartsWith("[camera] femtod answers again", StringComparison.Ordinal));
            using IFrameSource? tap = source.TryOpen(OpenV4l2);
            Assert.IsType<FemtodTapCapture>(tap);
            Assert.Single(opened);
        }

        [LinuxOnlyFact]
        public void AServiceThatAnswersMissingIsNeverLeftForV4l2()
        {
            _femtod.ServeControl(_ => _femtod.StatusLine("missing"));
            FemtodSource source = Source("/dev/fake", timeoutSeconds: 0.3);
            var sw = Stopwatch.StartNew();
            while (sw.ElapsedMilliseconds < 1200)
            {
                Assert.False(source.Step());
                Thread.Sleep(20);
            }

            Assert.Equal(FemtodSourceKind.Tap, source.Policy.Source);
            Assert.True(source.StatusAnswers >= 3, $"asked {source.StatusAnswers}x");
            Assert.Equal(0, source.Fallbacks);
            // Logged once, not every 100 ms.
            Assert.Single(_log, l => l.Contains("says left is missing", StringComparison.Ordinal));
        }

        /// <summary>
        /// The real loop: a tap that goes silent is dropped after the stall time and connected again, and the frames of
        /// both connections are counted (docs/femtod-protocol.md §3: a reader detects a stall by time).
        /// </summary>
        [LinuxOnlyFact]
        public void AStalledTapIsReconnectedByTheServeLoop()
        {
            _femtod.ServeControl(_ => _femtod.StatusLine("streaming"));
            _femtod.ServeTap((client, n) =>
            {
                for (uint i = 0; i < 3; i++)
                {
                    client.Send(FakeFemtod.Message(3, 1280, 720, (uint)(n * 100) + i, 1_000_000_000L * n + i, FakeFemtod.Jpeg(500, (int)i)));
                }
                // ...then silence, with the socket left open.
            });

            int rc = ServeCommand.Run($"femtod:{_femtod.Label}", 1280, 720, 30, port: 0, subscriberTimeoutSeconds: 3, seconds: 2.2,
                femtodOptions: new FemtodOptions(_femtod.Label, _femtod.RunDir, null, 10), stallSeconds: 0.5);
            Assert.Equal(0, rc);
            Assert.True(_femtod.TapConnections >= 2, $"connected {_femtod.TapConnections}x");
        }
    }
}
