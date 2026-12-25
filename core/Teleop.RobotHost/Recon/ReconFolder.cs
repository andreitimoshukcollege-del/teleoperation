using System;
using System.Collections.Concurrent;
using System.Globalization;
using System.IO;
using System.Text;
using System.Text.Json;
using System.Threading;

namespace Teleop.RobotHost.Recon
{
    /// <summary>What RobotHost says about itself in robothost.json (docs/recon-scan-delivery.md section 1), made by the main loop.</summary>
    public sealed record ReconHeartbeat(
        bool Subscribed,
        string? Subscriber,
        string SubscriberKind,
        long? KeepaliveAgeMs,
        bool AutoRescan,
        string? Observer,
        string OfferSha256,
        string State,
        string PipelineState,
        ArmIdleReport? Arm = null);

    /// <summary>
    /// The Jetson folder <c>~/recon/</c> (docs/recon-scan-delivery.md section 1), on its own thread so a 30 MB scan's read, decode and
    /// sha256 never stall RobotHost's loop. Once a second, and at once when a request line is queued, it: reads <c>current.tscan</c> when
    /// its length or mtime changed and checks it whole; reads <c>pipeline.json</c> and <c>watch.json</c>; publishes all of it as one
    /// immutable <see cref="ReconFolderSnapshot"/>; appends queued request lines to <c>requests.log</c>; and writes the latest
    /// <see cref="ReconHeartbeat"/> to <c>robothost.json</c> (tmp + rename).
    /// </summary>
    public sealed class ReconFolder : IDisposable
    {
        public const string ScanFile = "current.tscan";
        public const string PipelineFile = "pipeline.json";
        public const string WatchFile = "watch.json";
        public const string HeartbeatFile = "robothost.json";
        public const string RequestsFile = "requests.log";

        private readonly string _dir;
        private readonly Func<long> _utcNowMs;
        private readonly Action<string> _log;
        private readonly long _startedUtcMs;
        private readonly ConcurrentQueue<string> _lines = new ConcurrentQueue<string>();
        private readonly AutoResetEvent _wake = new AutoResetEvent(false);
        private volatile ReconFolderSnapshot _snapshot = ReconFolderSnapshot.Empty;
        private volatile ReconHeartbeat? _heartbeat;
        private volatile bool _stop;
        private Thread? _thread;
        private bool _firstPoll = true;
        private long _scanLength = -1;
        private long _scanMtime = long.MinValue;
        private string? _lastPipelineWhy, _lastWatchWhy;

        public ReconFolder(string dir, Func<long>? utcNowMs = null, Action<string>? log = null)
        {
            _dir = dir ?? throw new ArgumentNullException(nameof(dir));
            _utcNowMs = utcNowMs ?? (() => DateTimeOffset.UtcNow.ToUnixTimeMilliseconds());
            _log = log ?? (_ => { });
            Directory.CreateDirectory(dir);
            _startedUtcMs = _utcNowMs();
        }

        /// <summary>The latest read of the folder; never null.</summary>
        public ReconFolderSnapshot Snapshot => _snapshot;

        /// <summary>Polls completed (for tests and the first offer's wait).</summary>
        public int Polls { get; private set; }

        /// <summary>The heartbeat the next robothost.json carries.</summary>
        public void Publish(ReconHeartbeat heartbeat) => _heartbeat = heartbeat;

        /// <summary>Queues one accepted request for requests.log: <c>&lt;jetson_utc_ms&gt; &lt;seq&gt; &lt;op&gt; &lt;client endpoint&gt;</c>.</summary>
        public void AppendRequest(uint sequence, string op, string client)
        {
            _lines.Enqueue(string.Create(CultureInfo.InvariantCulture, $"{_utcNowMs()} {sequence} {op} {client.Replace(' ', '_')}"));
            _wake.Set();
        }

        public void Start()
        {
            if (_thread != null) return;
            _thread = new Thread(Run) { IsBackground = true, Name = "recon-folder" };
            _thread.Start();
        }

        private void Run()
        {
            while (!_stop)
            {
                try
                {
                    PollOnce();
                }
                catch (Exception e) when (e is IOException || e is UnauthorizedAccessException)
                {
                    _log($"[recon] {_dir}: {e.Message}");
                }

                _wake.WaitOne(1000);
            }
        }

        /// <summary>One pass over the folder. The thread calls it; tests call it directly.</summary>
        public void PollOnce()
        {
            long now = _utcNowMs();
            ReconFolderSnapshot old = _snapshot;
            ReconOffer? offer = old.Offer;
            string? invalid = old.InvalidScan;
            long invalidMtime = old.InvalidScanMtimeUtcMs;

            string scanPath = Path.Combine(_dir, ScanFile);
            var info = new FileInfo(scanPath);
            if (!info.Exists)
            {
                if (offer != null) _log($"[recon] {ScanFile} is gone: no scan offered");
                offer = null;
                _scanLength = -1;
                _scanMtime = long.MinValue;
            }
            else
            {
                long mtime = Mtime(info);
                if (info.Length != _scanLength || mtime != _scanMtime)
                {
                    _scanLength = info.Length;
                    _scanMtime = mtime;
                    byte[] bytes = info.Length <= Teleop.RobotArm.Wire.ReconChunkCodec.MaxScanBytes ? File.ReadAllBytes(scanPath) : Array.Empty<byte>();
                    string? why;
                    ReconOffer? made = bytes.Length == 0 && info.Length > 0
                        ? Refuse($"{info.Length} bytes, over the {Teleop.RobotArm.Wire.ReconChunkCodec.MaxScanBytes} the chunk wire carries", out why)
                        : ReconOffer.TryMake(bytes, _firstPoll, out why);
                    if (made != null)
                    {
                        offer = made;
                        invalid = null;
                        _log($"[recon] offering {made}" + (made.FromEarlierRun ? " (already here at start)" : ""));
                    }
                    else
                    {
                        invalid = why;
                        invalidMtime = mtime;
                        _log($"[recon] {ScanFile} refused ({why}); " + (offer != null ? $"still offering {offer}" : "no scan offered"));
                    }
                }
            }

            PipelineDocument? pipeline = null;
            bool pipelineInvalid = false;
            if (TryRead(PipelineFile, out string? pipelineText, out long pipelineMtime))
            {
                pipeline = PipelineDocument.TryParse(pipelineText!, pipelineMtime, out string? why);
                pipelineInvalid = pipeline == null;
                if (why != _lastPipelineWhy && why != null) _log($"[recon] {PipelineFile} ignored: {why}");
                _lastPipelineWhy = why;
            }

            WatchDocument? watch = null;
            if (TryRead(WatchFile, out string? watchText, out long watchMtime))
            {
                watch = WatchDocument.TryParse(watchText!, watchMtime, out string? why);
                if (why != _lastWatchWhy && why != null) _log($"[recon] {WatchFile} ignored: {why}");
                _lastWatchWhy = why;
            }

            _snapshot = new ReconFolderSnapshot
            {
                Pipeline = pipeline,
                PipelineInvalid = pipelineInvalid,
                Watch = watch,
                Offer = offer,
                InvalidScan = invalid,
                InvalidScanMtimeUtcMs = invalidMtime,
            };
            _firstPoll = false;

            if (!_lines.IsEmpty)
            {
                var sb = new StringBuilder();
                while (_lines.TryDequeue(out string? line)) sb.Append(line).Append('\n');
                File.AppendAllText(Path.Combine(_dir, RequestsFile), sb.ToString());
            }

            ReconHeartbeat? hb = _heartbeat;
            if (hb != null) WriteHeartbeat(hb, now);
            Polls++;
        }

        private static ReconOffer? Refuse(string message, out string? why)
        {
            why = message;
            return null;
        }

        private void WriteHeartbeat(ReconHeartbeat hb, long now)
        {
            using var stream = new MemoryStream();
            using (var w = new Utf8JsonWriter(stream))
            {
                w.WriteStartObject();
                w.WriteNumber("v", 1);
                w.WriteBoolean("subscribed", hb.Subscribed);
                WriteStringOrNull(w, "subscriber", hb.Subscriber);
                w.WriteString("subscriber_kind", hb.SubscriberKind);
                if (hb.KeepaliveAgeMs.HasValue) w.WriteNumber("keepalive_age_ms", hb.KeepaliveAgeMs.Value);
                else w.WriteNull("keepalive_age_ms");
                w.WriteBoolean("auto_rescan", hb.AutoRescan);
                WriteStringOrNull(w, "observer", hb.Observer);
                w.WriteString("offer_sha256", hb.OfferSha256);
                w.WriteString("state", hb.State);
                w.WriteString("pipeline_state", hb.PipelineState);
                w.WriteNumber("started_utc_ms", _startedUtcMs);
                w.WriteNumber("written_utc_ms", now);
                WriteArm(w, hb.Arm);
                w.WriteEndObject();
            }

            string path = Path.Combine(_dir, HeartbeatFile);
            string tmp = Path.Combine(_dir, "." + HeartbeatFile + ".tmp");
            File.WriteAllBytes(tmp, stream.ToArray());
            File.Move(tmp, path, overwrite: true);
        }

        /// <summary>The arm block (section 1): null until RobotHost has read the joints back once.</summary>
        private static void WriteArm(Utf8JsonWriter w, ArmIdleReport? arm)
        {
            if (arm == null)
            {
                w.WriteNull("arm");
                return;
            }

            w.WriteStartObject("arm");
            w.WriteNumber("idle_since_mono_s", Math.Round(arm.IdleSinceMonoS, 6));
            w.WriteNumber("last_sample_mono_s", Math.Round(arm.LastSampleMonoS, 6));
            w.WriteNumber("threshold_rad", arm.ThresholdRad);
            w.WriteStartArray("motors");
            foreach (ArmIdleMotor m in arm.Motors)
            {
                w.WriteStartObject();
                w.WriteNumber("motor", m.MotorId);
                w.WriteBoolean("sensed", m.Sensed);
                WriteFiniteOrNull(w, "last", m.Last);
                WriteFiniteOrNull(w, "min", m.Min);
                WriteFiniteOrNull(w, "max", m.Max);
                w.WriteEndObject();
            }

            w.WriteEndArray();
            w.WriteEndObject();
        }

        // A motor that never gave a finite reading has none to write: Utf8JsonWriter throws on NaN.
        private static void WriteFiniteOrNull(Utf8JsonWriter w, string key, float value)
        {
            if (float.IsNaN(value) || float.IsInfinity(value)) w.WriteNull(key);
            else w.WriteNumber(key, Math.Round(value, 5));
        }

        private static void WriteStringOrNull(Utf8JsonWriter w, string key, string? value)
        {
            if (value != null) w.WriteString(key, value);
            else w.WriteNull(key);
        }

        private bool TryRead(string name, out string? text, out long mtimeUtcMs)
        {
            text = null;
            mtimeUtcMs = 0;
            var info = new FileInfo(Path.Combine(_dir, name));
            if (!info.Exists) return false;
            try
            {
                mtimeUtcMs = Mtime(info);
                text = File.ReadAllText(info.FullName);
                return true;
            }
            catch (FileNotFoundException)
            {
                return false;
            }
        }

        private static long Mtime(FileInfo info) => new DateTimeOffset(info.LastWriteTimeUtc).ToUnixTimeMilliseconds();

        public void Dispose()
        {
            _stop = true;
            _wake.Set();
            _thread?.Join(2000);
            _wake.Dispose();
        }
    }
}
