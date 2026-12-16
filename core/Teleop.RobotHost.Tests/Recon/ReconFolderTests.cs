using System.Text.Json;
using Teleop.RobotArm.Wire;
using Teleop.RobotHost.Recon;

namespace Teleop.RobotHost.Tests.Recon
{
    /// <summary>The Jetson folder (docs/recon-scan-delivery.md section 1), through <see cref="ReconFolder.PollOnce"/> on a temporary folder.</summary>
    public sealed class ReconFolderTests : IDisposable
    {
        internal static readonly string GoldenPath = Path.Combine(AppContext.BaseDirectory, "testdata", "recon", "scan-v1.tscan");
        private const string GoldenSha = "cee0bc87be47f4c055dc2bca18bc79331fe284590dc904ef2ba311f11b7bb6f9";

        private readonly string _dir = Path.Combine(Path.GetTempPath(), "recon-folder-" + Guid.NewGuid().ToString("N"));
        private long _now = 1_800_000_000_000;
        private readonly List<string> _log = new List<string>();

        public void Dispose()
        {
            if (Directory.Exists(_dir)) Directory.Delete(_dir, recursive: true);
        }

        private ReconFolder Folder() => new ReconFolder(_dir, () => _now, _log.Add);

        private void Put(string name, byte[] bytes, DateTime? mtime = null)
        {
            Directory.CreateDirectory(_dir);
            string path = Path.Combine(_dir, name);
            File.WriteAllBytes(path, bytes);
            if (mtime.HasValue) File.SetLastWriteTimeUtc(path, mtime.Value);
        }

        private void Put(string name, string text, DateTime? mtime = null) => Put(name, System.Text.Encoding.UTF8.GetBytes(text), mtime);

        [Fact]
        public void AScanAlreadyThereAtStart_IsOffered_AsFromAnEarlierRun()
        {
            Put(ReconFolder.ScanFile, File.ReadAllBytes(GoldenPath));
            using ReconFolder folder = Folder();
            folder.PollOnce();
            ReconOffer offer = folder.Snapshot.Offer!;
            Assert.Equal(GoldenSha, offer.Sha256Hex);
            Assert.Equal("golden-v1", offer.ScanId);
            Assert.True(offer.FromEarlierRun);
            Assert.Equal(3, offer.ChunkCount);
        }

        [Fact]
        public void AScanDeliveredLater_IsNotFromAnEarlierRun_AndABadOne_KeepsTheOldOffer()
        {
            using ReconFolder folder = Folder();
            folder.PollOnce();
            Assert.Null(folder.Snapshot.Offer);

            Put(ReconFolder.ScanFile, File.ReadAllBytes(GoldenPath));
            folder.PollOnce();
            Assert.False(folder.Snapshot.Offer!.FromEarlierRun);

            byte[] bad = File.ReadAllBytes(GoldenPath);
            bad[0] = (byte)'X';
            Put(ReconFolder.ScanFile, bad, DateTime.UtcNow.AddSeconds(5));
            folder.PollOnce();
            Assert.Equal(GoldenSha, folder.Snapshot.Offer!.Sha256Hex);
            Assert.Contains("magic", folder.Snapshot.InvalidScan);
            Assert.Contains(_log, l => l.Contains("refused") && l.Contains("still offering"));

            Put(ReconFolder.ScanFile, File.ReadAllBytes(GoldenPath), DateTime.UtcNow.AddSeconds(10));
            folder.PollOnce();
            Assert.Null(folder.Snapshot.InvalidScan);
        }

        [Fact]
        public void PipelineAndWatch_AreRead_WithTheirMtimes_AndUnknownKeysIgnored()
        {
            var mtime = new DateTime(2027, 1, 1, 0, 0, 0, DateTimeKind.Utc);
            Put(ReconFolder.PipelineFile, "{\"v\": 1, \"state\": \"building\", \"reason_code\": 0, \"text\": \"build: 3/7 parts\", \"elapsed_s\": 41, " +
                "\"eta_s\": 180, \"arm_moves\": false, \"listening\": true, \"calibration_ready\": true, \"future_key\": [1]}", mtime);
            Put(ReconFolder.WatchFile, "{\"v\": 1, \"changed\": true, \"scan_sha256\": \"" + GoldenSha.ToUpperInvariant() + "\", \"text\": \"box moved\", " +
                "\"changed_parts\": [2, 5, 300], \"auto_rescan_in_s\": 5, \"cams\": {\"left\": {\"ok\": true}}}", mtime);
            using ReconFolder folder = Folder();
            folder.PollOnce();
            PipelineDocument p = folder.Snapshot.Pipeline!;
            Assert.Equal(ReconState.Building, p.State);
            Assert.Equal(41, p.ElapsedSeconds);
            Assert.True(p.Listening && p.CalibrationReady);
            Assert.Equal(new DateTimeOffset(mtime).ToUnixTimeMilliseconds(), p.MtimeUtcMs);
            WatchDocument w = folder.Snapshot.Watch!;
            Assert.True(w.Changed);
            Assert.Equal(GoldenSha, w.ScanSha256);
            Assert.Equal(new[] { 2, 5 }, w.ChangedParts);
            Assert.Equal(5.0, w.AutoRescanInSeconds);
        }

        [Theory]
        [InlineData("{\"v\": 2, \"state\": \"idle\"}")]
        [InlineData("{\"v\": 1, \"state\": \"scene_changed\"}")]
        [InlineData("{\"v\": 1}")]
        [InlineData("not json")]
        public void ABadPipelineFile_IsInvalid_NotAState(string text)
        {
            Put(ReconFolder.PipelineFile, text);
            using ReconFolder folder = Folder();
            folder.PollOnce();
            Assert.Null(folder.Snapshot.Pipeline);
            Assert.True(folder.Snapshot.PipelineInvalid);
        }

        [Fact]
        public void RequestsAndTheHeartbeat_AreWritten()
        {
            using ReconFolder folder = Folder();
            folder.AppendRequest(12, "rescan", "10.0.0.5:40000");
            folder.AppendRequest(13, "auto-on", "10.0.0.5:40000");
            folder.Publish(new ReconHeartbeat(true, "10.0.0.5:40000", "headset", 180, true, null, GoldenSha, "scene_changed", "delivered"));
            folder.PollOnce();
            Assert.Equal(new[] { $"{_now} 12 rescan 10.0.0.5:40000", $"{_now} 13 auto-on 10.0.0.5:40000" },
                File.ReadAllLines(Path.Combine(_dir, ReconFolder.RequestsFile)));

            JsonElement hb = JsonDocument.Parse(File.ReadAllText(Path.Combine(_dir, ReconFolder.HeartbeatFile))).RootElement;
            Assert.Equal(1, hb.GetProperty("v").GetInt32());
            Assert.True(hb.GetProperty("subscribed").GetBoolean());
            Assert.Equal("headset", hb.GetProperty("subscriber_kind").GetString());
            Assert.Equal(180, hb.GetProperty("keepalive_age_ms").GetInt64());
            Assert.True(hb.GetProperty("auto_rescan").GetBoolean());
            Assert.Equal(JsonValueKind.Null, hb.GetProperty("observer").ValueKind);
            Assert.Equal("scene_changed", hb.GetProperty("state").GetString());
            Assert.Equal("delivered", hb.GetProperty("pipeline_state").GetString());
            Assert.Equal(_now, hb.GetProperty("started_utc_ms").GetInt64());
            Assert.False(File.Exists(Path.Combine(_dir, ".robothost.json.tmp")));

            folder.PollOnce();
            Assert.Equal(2, File.ReadAllLines(Path.Combine(_dir, ReconFolder.RequestsFile)).Length);
        }

        [Fact]
        public void TheThread_PicksUpADeliveredScan()
        {
            using ReconFolder folder = Folder();
            folder.Start();
            Put(ReconFolder.ScanFile, File.ReadAllBytes(GoldenPath));
            var until = DateTime.UtcNow.AddSeconds(5);
            while (folder.Snapshot.Offer == null && DateTime.UtcNow < until) Thread.Sleep(20);
            Assert.NotNull(folder.Snapshot.Offer);
        }
    }
}
