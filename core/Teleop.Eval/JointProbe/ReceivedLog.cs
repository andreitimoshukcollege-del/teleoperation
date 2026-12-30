using System;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Text;

namespace Teleop.Eval.JointProbe
{
    /// <summary>
    /// What RobotHost sent to the one who stands in for the headset, byte for byte and with the time each datagram came, so that a film of
    /// the run draws what the app would have drawn (<c>robot/isaac/scan_film_input.py</c> reads it). A line is
    /// <c>&lt;monotonic ns&gt;|rx|&lt;base64&gt;</c> or <c>&lt;monotonic ns&gt;|motion|0 or 1</c>, the switch of the arm's motion, which
    /// only the headset itself knows. The arm's joint states are left out: the session has them.
    /// </summary>
    internal sealed class ReceivedLog : IDisposable
    {
        /// <summary>The first byte of every message beside the arm's joint states is at least this.</summary>
        public const byte FirstTag = 0x80;

        private readonly TextWriter _to;
        private readonly double _nanosecondsPerTick;

        public ReceivedLog(TextWriter to, long ticksPerSecond)
        {
            _to = to;
            _nanosecondsPerTick = 1e9 / ticksPerSecond;
        }

        public static ReceivedLog Create(string path) => new ReceivedLog(new StreamWriter(path, false, new UTF8Encoding(false)), Stopwatch.Frequency);

        public void Datagram(ReadOnlySpan<byte> d, long arrived)
        {
            if (d.Length > 0 && d[0] >= FirstTag) Line(arrived, "rx", Convert.ToBase64String(d));
        }

        public void Motion(bool on, long now) => Line(now, "motion", on ? "1" : "0");

        private void Line(long ticks, string what, string value) =>
            _to.Write(((long)(ticks * _nanosecondsPerTick)).ToString(CultureInfo.InvariantCulture) + "|" + what + "|" + value + "\n");

        public void Dispose() => _to.Dispose();
    }
}
