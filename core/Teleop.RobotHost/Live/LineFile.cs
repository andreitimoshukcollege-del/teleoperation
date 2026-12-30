#nullable enable
using System;
using System.Collections.Concurrent;
using System.IO;
using System.Threading;

namespace Teleop.RobotHost.Live
{
    /// <summary>A text file another program follows while it grows (<c>--live-starts</c>): begun empty, written by a thread of its own so a slow disk never holds the main loop.</summary>
    public sealed class LineFile : IDisposable
    {
        private readonly BlockingCollection<string> _lines = new BlockingCollection<string>(256);
        private readonly StreamWriter _file;
        private readonly Thread _thread;
        private readonly Action<string>? _log;

        /// <exception cref="IOException">The file cannot be written.</exception>
        public LineFile(string path, Action<string>? log)
        {
            _log = log;
            _file = new StreamWriter(new FileStream(path, FileMode.Create, FileAccess.Write, FileShare.ReadWrite)) { AutoFlush = true, NewLine = "\n" };
            _thread = new Thread(Run) { IsBackground = true, Name = "line-file" };
            _thread.Start();
        }

        /// <summary>Dropped when the disk is 256 lines behind: the next line says the same, newer.</summary>
        public void Write(string line) => _lines.TryAdd(line);

        public void Dispose()
        {
            _lines.CompleteAdding();
            if (_thread.Join(TimeSpan.FromSeconds(5))) _file.Dispose();
        }

        private void Run()
        {
            bool failed = false;
            foreach (string line in _lines.GetConsumingEnumerable())
            {
                if (failed) continue;
                try
                {
                    _file.WriteLine(line);
                }
                catch (IOException e)
                {
                    failed = true;
                    _log?.Invoke($"[live] the starts file cannot be written any more: {e.Message}");
                }
            }
        }
    }
}
