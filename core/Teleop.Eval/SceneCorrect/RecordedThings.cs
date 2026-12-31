using System.Globalization;
using Teleop.Core.Contracts;
using Teleop.Core.Types;

namespace Teleop.Eval.SceneCorrect
{
    /// <summary>Where a simulation's things stood and what the arm touched, from a session's robothost.jlog (WO|, WC|, WE|).</summary>
    internal sealed class RecordedThings
    {
        /// <summary>How long after a touch a thing still counts as touched (docs/adr/0041 section 10).</summary>
        public const long TouchTicks = 3 * SceneBench.TicksPerSecond / 10;

        /// <summary>In order of time: id to pose; a thing that is not in it was not on the table.</summary>
        public List<(long Ticks, Dictionary<byte, Pose> Poses)> Places { get; } = new List<(long, Dictionary<byte, Pose>)>();
        public List<(long Ticks, HashSet<byte> Things)> Touches { get; } = new List<(long, HashSet<byte>)>();

        public void Read(string path, long shift)
        {
            foreach (string line in File.ReadLines(path)) Add(line, shift);
            Places.Sort((a, b) => a.Ticks.CompareTo(b.Ticks));
            Touches.Sort((a, b) => a.Ticks.CompareTo(b.Ticks));
        }

        private void Add(string line, long shift)
        {
            if (line.StartsWith("WO|", StringComparison.Ordinal))
            {
                string[] f = line.Split('|');
                var poses = new Dictionary<byte, Pose>();
                foreach (string thing in f[4].Split(';', StringSplitOptions.RemoveEmptyEntries))
                {
                    string[] v = thing.Split(':');
                    float N(int i) => float.Parse(v[i], CultureInfo.InvariantCulture);
                    poses[byte.Parse(v[0], CultureInfo.InvariantCulture)] = new Pose(
                        new System.Numerics.Vector3(N(1), N(2), N(3)), new System.Numerics.Quaternion(N(5), N(6), N(7), N(4)));
                }

                Places.Add((long.Parse(f[2], CultureInfo.InvariantCulture) - shift, poses));
            }
            else if (line.StartsWith("WC|", StringComparison.Ordinal))
            {
                string[] f = line.Split('|');
                Touches.Add((long.Parse(f[2], CultureInfo.InvariantCulture) - shift, f[3].Split(';', StringSplitOptions.RemoveEmptyEntries)
                    .Select(c => byte.Parse(c.Split(':')[2], CultureInfo.InvariantCulture)).ToHashSet()));
            }
            else if (line.StartsWith("WE|", StringComparison.Ordinal))
            {
                string[] f = line.Split('|');
                long t = long.Parse(f[1], CultureInfo.InvariantCulture) - shift;
                Touches.Add((t, new HashSet<byte> { byte.Parse(f[4], CultureInfo.InvariantCulture) }));
                Touches.Add((t + 1, new HashSet<byte>()));
            }
        }

        /// <summary>The last places at or before that moment; the first ones when it is before them all.</summary>
        public Dictionary<byte, Pose> At(long ticks) => Places[Math.Max(0, IndexAt(ticks))].Poses;

        /// <summary>-1 before the first.</summary>
        public int IndexAt(long ticks)
        {
            int low = 0, high = Places.Count;
            while (low < high)
            {
                int mid = (low + high) / 2;
                if (Places[mid].Ticks <= ticks) low = mid + 1;
                else high = mid;
            }

            return low - 1;
        }

        /// <summary>A touch lasts from its line to the next one, and <see cref="TouchTicks"/> longer.</summary>
        public bool TouchedAt(byte id, long ticks)
        {
            for (int i = 0; i < Touches.Count && Touches[i].Ticks <= ticks; i++)
            {
                if (!Touches[i].Things.Contains(id)) continue;
                if (i + 1 == Touches.Count || Touches[i + 1].Ticks > ticks - TouchTicks) return true;
            }

            return false;
        }

        /// <summary>WO| lists a thing that was taken away at its parked place, and older sessions where it last stood: whether it is there, the corrections say.</summary>
        public void LeaveOutWhatIsAway(List<(long Ticks, SceneCorrection Correction)> done)
        {
            var away = new HashSet<byte>();
            int next = 0;
            foreach ((long ticks, Dictionary<byte, Pose> poses) in Places)
            {
                for (; next < done.Count && done[next].Ticks <= ticks; next++)
                {
                    SceneCorrection c = done[next].Correction;
                    if (c.Kind == SceneCorrectionKind.TakeAway) away.Add(c.Id);
                    else if (c.Kind is SceneCorrectionKind.BringBack or SceneCorrectionKind.Place or SceneCorrectionKind.Add) away.Remove(c.Id);
                }

                foreach (byte id in away) poses.Remove(id);
            }
        }
    }
}
