#nullable enable
using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.IO;
using System.Net.Sockets;
using System.Text;
using System.Text.Json;
using System.Threading;
using Teleop.RobotHost.World;

namespace Teleop.RobotHost.Live
{
    /// <summary>One line of the live scan, as it came.</summary>
    public readonly struct LiveLine
    {
        public LiveLine(string text, long arrivedTicks, long? shiftTicks, int writer)
        {
            Text = text;
            ArrivedTicks = arrivedTicks;
            ShiftTicks = shiftTicks;
            Writer = writer;
        }

        public string Text { get; }
        public long ArrivedTicks { get; }

        /// <summary>This clock minus the reports' (a replay's constant), or null: the line itself says it (<c>picture_time_local</c>).</summary>
        public long? ShiftTicks { get; }

        /// <summary>Which connection it came by, counted up: a new one may be a live scan that started again.</summary>
        public int Writer { get; }
    }

    /// <summary>Where the live scan's reports come from. Never blocks.</summary>
    public interface ILiveReports : IDisposable
    {
        string Description { get; }

        /// <summary>Where the live scan's files of finished new things are: beside the report file, or beside the socket. Null: nowhere.</summary>
        string? Folder => null;

        /// <summary>The simulated world runs: a replay's first line comes at <paramref name="firstTicks"/>.</summary>
        void Start(long firstTicks);

        bool TryTake(long now, out LiveLine line);

        /// <summary>The live scan was connected and has gone.</summary>
        bool Closed => false;
    }

    /// <summary>
    /// <c>--live-reports FILE</c>: a recorded report file at the pace it was written, every line at its <c>report_time</c> shifted by one
    /// constant. The lines keep the file's order: one that was written with an earlier time than the line before comes together with that one.
    /// </summary>
    public sealed class LiveReportFile : ILiveReports
    {
        private readonly List<(string Text, long After)> _lines = new List<(string, long)>();
        private readonly long _firstTicks;
        private long _start;
        private bool _started;
        private int _next;

        public LiveReportFile(string path, long ticksPerSecond)
        {
            Description = path;
            string[] lines;
            try
            {
                lines = File.ReadAllLines(path);
            }
            catch (Exception e) when (e is IOException or UnauthorizedAccessException)
            {
                throw new ScanWorldException($"--live-reports {path} cannot be read: {e.Message}");
            }

            long? first = null;
            long after = 0;
            foreach (string line in lines)
            {
                if (line.Length == 0) continue;
                if (LiveSceneHost.TryNumber(line, "report_time", out long ns))
                {
                    long ticks = LiveSceneHost.TicksOf(ns, ticksPerSecond);
                    first ??= ticks;
                    after = Math.Max(after, ticks - first.Value);
                }

                _lines.Add((line, after)); // one without a time comes with the line before it, and is counted as bad there
            }

            _firstTicks = first ?? throw new ScanWorldException($"--live-reports {path} has no line of the live scan");
        }

        public string Description { get; }
        public string? Folder => Path.GetDirectoryName(Path.GetFullPath(Description));
        public int Count => _lines.Count;

        /// <summary>The scan the first readable line speaks of, or null.</summary>
        public string? ScanSha256
        {
            get
            {
                foreach ((string text, _) in _lines)
                {
                    try
                    {
                        using JsonDocument document = JsonDocument.Parse(text);
                        if (document.RootElement.TryGetProperty("scan_sha256", out JsonElement sha)) return sha.GetString();
                    }
                    catch (Exception e) when (e is JsonException or InvalidOperationException)
                    {
                    }
                }

                return null;
            }
        }

        public void Start(long firstTicks)
        {
            _started = true;
            _start = firstTicks;
        }

        public bool TryTake(long now, out LiveLine line)
        {
            line = default;
            if (!_started || _next == _lines.Count || now - _start < _lines[_next].After) return false;
            line = new LiveLine(_lines[_next++].Text, now, _start - _firstTicks, 1);
            return true;
        }

        public void Dispose()
        {
        }
    }

    /// <summary>
    /// <c>--live-reports unix:PATH</c>: RobotHost listens on a stream socket and the live scan writes a line per report. One writer at a
    /// time; one that goes away and comes back is fine. Its own thread; the main loop takes what has come.
    /// </summary>
    public sealed class LiveReportSocket : ILiveReports
    {
        public const string Prefix = "unix:";
        private const int MaxQueued = 100;
        private const int MaxLineBytes = 8 * 1024 * 1024;
        private readonly string _path;
        private readonly Func<long> _now;
        private readonly Action<string>? _log;
        private readonly Socket _listener;
        private readonly Thread _thread;
        private readonly ConcurrentQueue<LiveLine> _lines = new ConcurrentQueue<LiveLine>();
        private volatile Socket? _writer;
        private volatile bool _stop, _closed;
        private long _lost;

        public LiveReportSocket(string path, Func<long> now, Action<string>? log)
        {
            _path = path;
            _now = now;
            _log = log;
            Description = Prefix + path;
            _listener = new Socket(AddressFamily.Unix, SocketType.Stream, ProtocolType.Unspecified);
            try
            {
                if (File.Exists(path))
                {
                    RequireAbandoned(path);
                    File.Delete(path);
                }

                _listener.Bind(new UnixDomainSocketEndPoint(path));
                _listener.Listen(1);
            }
            catch (Exception e) when (e is SocketException or IOException or UnauthorizedAccessException or ArgumentException)
            {
                _listener.Dispose();
                throw new ScanWorldException($"--live-reports {Description}: {e.Message}");
            }

            _thread = new Thread(Run) { IsBackground = true, Name = "live-reports" };
            _thread.Start();
        }

        public string Description { get; }
        public string? Folder => Path.GetDirectoryName(Path.GetFullPath(Description[Prefix.Length..]));

        /// <summary>Lines thrown away because the main loop did not come for them.</summary>
        public long Lost => Interlocked.Read(ref _lost);

        public bool Closed => _closed;

        public void Start(long firstTicks)
        {
        }

        public bool TryTake(long now, out LiveLine line) => _lines.TryDequeue(out line);

        public void Dispose()
        {
            _stop = true;
            _listener.Dispose();
            _writer?.Dispose();
            _thread.Join(TimeSpan.FromSeconds(2));
            try
            {
                File.Delete(_path);
            }
            catch (Exception e) when (e is IOException or UnauthorizedAccessException)
            {
            }
        }

        // A socket file left by a RobotHost that is gone takes no connection. Anything else at that path is not ours to delete.
        private static void RequireAbandoned(string path)
        {
            if (new FileInfo(path).Length > 0) throw new IOException("there is a file at that path, and it is no socket");
            using var probe = new Socket(AddressFamily.Unix, SocketType.Stream, ProtocolType.Unspecified);
            try
            {
                probe.Connect(new UnixDomainSocketEndPoint(path));
            }
            catch (SocketException e) when (e.SocketErrorCode == SocketError.ConnectionRefused)
            {
                return;
            }

            throw new IOException("another program listens there");
        }

        private void Run()
        {
            for (int writer = 1; !_stop; writer++)
            {
                try
                {
                    using Socket socket = _listener.Accept();
                    _writer = socket;
                    if (_stop) return;
                    _closed = false;
                    _log?.Invoke(writer == 1 ? "[live] the live scan is connected" : $"[live] the live scan is connected again (connection {writer})");
                    ReadLines(socket, writer);
                    _closed = true;
                    if (!_stop) _log?.Invoke("[live] the live scan has gone; waiting for it to come back");
                }
                catch (Exception e) when (e is SocketException or IOException or ObjectDisposedException)
                {
                    if (_stop) return;
                    _closed = _writer != null;
                    _log?.Invoke($"[live] the live scan's connection broke: {e.Message}");
                    Thread.Sleep(100);
                }
            }
        }

        private void ReadLines(Socket socket, int writer)
        {
            var line = new MemoryStream();
            var part = new byte[65536];
            for (int n = socket.Receive(part); n > 0; n = socket.Receive(part))
            {
                int from = 0;
                for (int end = Array.IndexOf(part, (byte)'\n', 0, n); end >= 0; end = Array.IndexOf(part, (byte)'\n', from, n - from))
                {
                    line.Write(part, from, end - from);
                    from = end + 1;
                    if (line.Length > 0) Queue(Encoding.UTF8.GetString(line.GetBuffer(), 0, (int)line.Length), writer);
                    line.SetLength(0);
                    if (from == n) break;
                }

                line.Write(part, from, n - from);
                if (line.Length > MaxLineBytes) throw new IOException("a line longer than 8 MB");
            }
        }

        private void Queue(string text, int writer)
        {
            while (_lines.Count >= MaxQueued && _lines.TryDequeue(out _)) Interlocked.Increment(ref _lost);
            _lines.Enqueue(new LiveLine(text, _now(), null, writer));
        }
    }
}
