using System.Text.Json;

namespace Teleop.Eval.Beside
{
    /// <summary>
    /// How long the robot's reported arm trails the copy's, as the operator's end received both (docs/metrics.md section 14). It is read from
    /// the hand's own record, which writes the newest joints of both down about nine times a second.
    /// </summary>
    internal static class BesideTrail
    {
        public const double WindowSeconds = 2.0, StepSeconds = 0.005, LeastSeconds = -0.5, MostSeconds = 1.5;

        /// <summary>A window counts when a joint of the copy turns this far in it.</summary>
        public const double MovesDeg = 5.0;

        internal readonly record struct Arms(double T, double[] Robot, double[] Copy);

        /// <summary>One window in which the arm moved: when it began, and the trail; null when the best fit lies at the end of the search and so tells nothing.</summary>
        internal readonly record struct Window(double From, double? Seconds);

        public static List<Arms> Read(string path)
        {
            var all = new List<Arms>();
            foreach (string line in File.ReadLines(path))
            {
                if (!line.StartsWith("{\"k\":\"arms\"", StringComparison.Ordinal)) continue;
                using JsonDocument d = JsonDocument.Parse(line);
                JsonElement e = d.RootElement, robot = e.GetProperty("robot"), copy = e.GetProperty("copy");
                if (robot.ValueKind != JsonValueKind.Array || copy.ValueKind != JsonValueKind.Array) continue;
                all.Add(new Arms(e.GetProperty("t").GetDouble(), robot.EnumerateArray().Select(j => j.GetDouble()).ToArray(), copy.EnumerateArray().Select(j => j.GetDouble()).ToArray()));
            }

            return all;
        }

        public static List<Window> Windows(List<Arms> arms)
        {
            var found = new List<Window>();
            if (arms.Count == 0) return found;
            double first = arms[0].T, last = arms[^1].T;
            for (double from = first + MostSeconds; from + WindowSeconds <= last + LeastSeconds; from += WindowSeconds)
            {
                List<Arms> inside = arms.Where(a => a.T >= from && a.T < from + WindowSeconds).ToList();
                if (inside.Count < 5) continue;
                bool moves = Enumerable.Range(0, inside[0].Copy.Length).Any(j => inside.Max(a => a.Copy[j]) - inside.Min(a => a.Copy[j]) >= MovesDeg * Math.PI / 180.0);
                if (!moves) continue;
                int steps = (int)Math.Round((MostSeconds - LeastSeconds) / StepSeconds), best = 0;
                double least = double.PositiveInfinity;
                for (int k = 0; k <= steps; k++)
                {
                    double sum = 0, by = LeastSeconds + k * StepSeconds;
                    foreach (Arms a in inside)
                    {
                        for (int j = 0; j < a.Robot.Length; j++)
                        {
                            double off = a.Robot[j] - CopyAt(arms, a.T - by, j);
                            sum += off * off;
                        }
                    }

                    if (sum < least) (least, best) = (sum, k);
                }

                found.Add(new Window(from, best == 0 || best == steps ? null : LeastSeconds + best * StepSeconds));
            }

            return found;
        }

        private static double CopyAt(List<Arms> arms, double t, int joint)
        {
            int low = 0, high = arms.Count - 1;
            while (high - low > 1)
            {
                int middle = (low + high) / 2;
                if (arms[middle].T <= t) low = middle;
                else high = middle;
            }

            double part = Math.Clamp((t - arms[low].T) / (arms[high].T - arms[low].T), 0, 1);
            return arms[low].Copy[joint] + part * (arms[high].Copy[joint] - arms[low].Copy[joint]);
        }
    }
}
