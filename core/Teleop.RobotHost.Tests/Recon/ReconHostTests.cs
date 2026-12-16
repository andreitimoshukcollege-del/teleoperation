using Teleop.RobotArm.Wire;
using Teleop.RobotHost.Recon;

namespace Teleop.RobotHost.Tests.Recon
{
    /// <summary>The main loop's side: the status goes only to a subscriber, echoes a request at once, and the heartbeat follows the link.</summary>
    public sealed class ReconHostTests : IDisposable
    {
        private const long Tps = 1000;
        private readonly string _dir = Path.Combine(Path.GetTempPath(), "recon-host-" + Guid.NewGuid().ToString("N"));
        private long _utc = 1_800_000_000_000;
        private readonly List<byte[]> _sent = new List<byte[]>();

        public void Dispose()
        {
            if (Directory.Exists(_dir)) Directory.Delete(_dir, recursive: true);
        }

        private void Send(byte[] b, int n) => _sent.Add(b.AsSpan(0, n).ToArray());

        private static readonly ReconLinkState Headset = new ReconLinkState(true, "10.0.0.5:40000", "headset", 120, null);
        private static readonly ReconLinkState Nobody = new ReconLinkState(false, null, "none", null, null);

        private ReconStatus Last()
        {
            var s = new ReconStatus();
            Assert.True(ReconScanCodec.TryDecodeStatus(_sent[^1], s, out _));
            return s;
        }

        [Fact]
        public void TheStatus_GoesOnlyToASubscriber_OnceASecondOrOnChange()
        {
            var folder = new ReconFolder(_dir, () => _utc);
            using var host = new ReconHost(folder, null, Tps, () => _utc);
            host.Tick(0, Nobody, Send);
            host.Tick(2000, Nobody, Send);
            Assert.Empty(_sent);

            host.Tick(2100, Headset, Send);
            Assert.Single(_sent);
            Assert.Equal(ReconState.ScanNeeded, Last().State);
            Assert.Equal(0, Last().ScanPort);
            host.Tick(2500, Headset, Send);
            Assert.Single(_sent);
            host.Tick(3100, Headset, Send);
            Assert.Equal(2, _sent.Count);

            File.Copy(ReconFolderTests.GoldenPath, Path.Combine(_dir, ReconFolder.ScanFile));
            folder.PollOnce();
            host.Tick(3200, Headset, Send);
            Assert.Equal(3, _sent.Count);
            Assert.Equal(ReconState.Idle, Last().State);
            Assert.Equal("golden-v1", Last().ScanId);
        }

        [Fact]
        public void ARequest_IsEchoedAtTheNextTick_AndAnAcceptedOneIsLogged()
        {
            var folder = new ReconFolder(_dir, () => _utc);
            using var host = new ReconHost(folder, null, Tps, () => _utc);
            host.Tick(0, Headset, Send);
            var req = new byte[ReconScanCodec.RequestBytes];
            Assert.True(ReconScanCodec.TryEncodeRequest(ReconOp.AutoRescanOn, 31, 5, req, out _));
            Assert.True(host.TryHandleRequest(req, "10.0.0.5:40000", 10));
            Assert.False(host.TryHandleRequest(new byte[] { 0x01, 2, 3 }, "x", 10));
            host.Tick(10, Headset, Send);
            Assert.Equal(2, _sent.Count);
            ReconStatus s = Last();
            Assert.Equal(31u, s.Sequence);
            Assert.Equal(ReconOutcome.Accepted, s.Outcome);
            Assert.True(s.Flags.HasFlag(ReconFlags.AutoRescan));
            Assert.True(host.AutoRescan);

            Assert.True(ReconScanCodec.TryEncodeRequest(ReconOp.Rescan, 32, 5, req, out _));
            host.TryHandleRequest(req, "10.0.0.5:40000", 20);
            host.Tick(20, Headset, Send);
            Assert.Equal(ReconOutcome.Unavailable, Last().Outcome);

            folder.PollOnce();
            Assert.Equal(new[] { $"{_utc} 31 auto-on 10.0.0.5:40000" }, File.ReadAllLines(Path.Combine(_dir, ReconFolder.RequestsFile)));
        }

        [Fact]
        public void TheHeartbeat_CarriesTheLink_AndTheShownState()
        {
            var folder = new ReconFolder(_dir, () => _utc);
            using var host = new ReconHost(folder, null, Tps, () => _utc);
            host.Tick(0, Headset with { Observer = "10.0.0.9:5000" }, Send);
            folder.PollOnce();
            string json = File.ReadAllText(Path.Combine(_dir, ReconFolder.HeartbeatFile));
            Assert.Contains("\"subscribed\":true", json);
            Assert.Contains("\"subscriber_kind\":\"headset\"", json);
            Assert.Contains("\"observer\":\"10.0.0.9:5000\"", json);
            Assert.Contains("\"state\":\"scan_needed\"", json);
            Assert.Contains("\"pipeline_state\":\"none\"", json);
            Assert.Contains("\"auto_rescan\":false", json);
        }
    }
}
