using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.Json;
using Teleop.RobotArm.World;

namespace Teleop.Eval.JointProbe
{
    /// <summary>
    /// The rules for a person at the simulated table while the live scan runs beside it (docs/adr/0041), judged from what a headset is
    /// sent and from the session's <c>corrections.jsonl</c>: what the arm pushed and a hand moved stays, and a RESET goes to the real table
    /// as best known, which is the scan with every correction applied so far. Pure functions; <c>scan-film</c> plays the person.
    /// </summary>
    internal static class PersonFirst
    {
        /// <summary>The chain check's own limits: a thing put by hand, and one that is left alone, in mm and degrees; a RESET in mm.</summary>
        public const double StillMm = 2, StillDegrees = 1, ResetMm = 0.5;

        /// <summary>
        /// A pushed thing leans at the gripper until the arm leaves, and lies down when it is let go. That is the end of the push, so (c)
        /// counts from <see cref="LetGoSeconds"/> into the way back. Until then it may go this far; one that is set back goes 30 mm.
        /// </summary>
        public const double LetGoSeconds = 0.5, LetGoMm = 5, LetGoDegrees = 5;

        /// <summary>A correction the host applied to the copy: when, to which thing, and how the thing stands since.</summary>
        internal readonly struct Applied
        {
            public readonly long At;
            public readonly string Kind;
            public readonly ObjectPose Pose;

            public Applied(long at, string kind, in ObjectPose pose) => (At, Kind, Pose) = (at, kind, pose);
        }

        /// <summary>The applied corrections of a <c>corrections.jsonl</c>, oldest first. One without a pose (a mark for the headset only) changes nothing in the copy.</summary>
        public static List<Applied> Read(IEnumerable<string> lines)
        {
            var all = new List<Applied>();
            foreach (string line in lines)
            {
                if (line.Length == 0) continue;
                using JsonDocument one = JsonDocument.Parse(line);
                JsonElement c = one.RootElement;
                if (c.GetProperty("outcome").GetString() != "Applied" || c.GetProperty("got").ValueKind != JsonValueKind.Array) continue;
                float[] p = c.GetProperty("got").EnumerateArray().Select(v => v.GetSingle()).ToArray();
                string kind = c.GetProperty("kind").GetString() ?? "";
                all.Add(new Applied(c.GetProperty("answered_ticks").GetInt64(), kind,
                    new ObjectPose((byte)c.GetProperty("id").GetInt32(), kind == "TakeAway" ? ObjectPose.FlagParked : (byte)0, p[0], p[1], p[2], p[3], p[4], p[5], p[6])));
            }

            return all.OrderBy(a => a.At).ToList();
        }

        /// <summary>Where every thing belongs at <paramref name="until"/>: where the scan has it, or where the last correction applied by then put it (parked: taken away).</summary>
        public static Dictionary<int, ObjectPose> Homes(IEnumerable<ObjectPose> scanned, IEnumerable<Applied> corrections, long until)
        {
            Dictionary<int, ObjectPose> homes = scanned.ToDictionary(p => (int)p.Id);
            foreach (Applied a in corrections) if (a.At <= until) homes[a.Pose.Id] = a.Pose;
            return homes;
        }

        /// <summary>A thing that is gone from one of the two and not from the other is infinitely far.</summary>
        public static double Mm(in ObjectPose a, in ObjectPose b)
        {
            if (a.Parked || b.Parked) return a.Parked && b.Parked ? 0 : double.PositiveInfinity;
            double x = a.X - b.X, y = a.Y - b.Y, z = a.Z - b.Z;
            return 1000 * Math.Sqrt(x * x + y * y + z * z);
        }

        public static double Degrees(in ObjectPose a, in ObjectPose b)
        {
            // from the vector part of a * conj(b): the arc cosine of a 32-bit w cannot tell 0.03 degrees from none
            double w = a.Qw * b.Qw + a.Qx * b.Qx + a.Qy * b.Qy + a.Qz * b.Qz, x = a.Qx * b.Qw - a.Qw * b.Qx - a.Qy * b.Qz + a.Qz * b.Qy;
            double y = a.Qy * b.Qw - a.Qw * b.Qy - a.Qz * b.Qx + a.Qx * b.Qz, z = a.Qz * b.Qw - a.Qw * b.Qz - a.Qx * b.Qy + a.Qy * b.Qx;
            return 2 * Math.Atan2(Math.Sqrt(x * x + y * y + z * z), Math.Abs(w)) * 180 / Math.PI;
        }

        private static string F(double v, string format = "0.0") => double.IsInfinity(v) ? "gone" : v.ToString(format, CultureInfo.InvariantCulture);

        /// <summary>(b): the answer to the hand's one request, and how the thing stands right after it against where the hand let it go: x, y and the turn about the vertical, since the simulator decides the height.</summary>
        public static (bool Ok, string Found) Placed(byte outcome, in ObjectPose asked, ObjectPose? now)
        {
            string said = outcome switch { 0 => "placed", 7 => "busy", 255 => "no answer", _ => "outcome " + outcome.ToString(CultureInfo.InvariantCulture) };
            if (outcome != 0 || now is not { } p) return (false, said);
            if (p.Parked) return (false, said + ", and gone");
            double Yaw(in ObjectPose q) => 2 * Math.Atan2(q.Qz, q.Qw) * 180 / Math.PI;
            double mm = 1000 * Math.Sqrt((p.X - asked.X) * (p.X - asked.X) + (p.Y - asked.Y) * (p.Y - asked.Y)), turn = Math.Abs(Math.IEEERemainder(Yaw(p) - Yaw(asked), 360));
            return (mm <= StillMm && turn <= StillDegrees, $"{said}, {F(mm, "0.00")} mm {F(turn, "0.00")} deg off");
        }

        /// <summary>(c): the furthest a thing went from where the person's change left it. No picture of it at all is a failure.</summary>
        public static (bool Ok, string Found) Stayed(in ObjectPose left, IReadOnlyCollection<ObjectPose> since, double limitMm = StillMm, double limitDegrees = StillDegrees)
        {
            if (since.Count == 0) return (false, "not seen");
            double mm = 0, turn = 0;
            foreach (ObjectPose p in since) (mm, turn) = (Math.Max(mm, Mm(p, left)), Math.Max(turn, Degrees(p, left)));
            return (mm <= limitMm && turn <= limitDegrees, $"went {F(mm, "0.00")} mm {F(turn, "0.00")} deg");
        }

        /// <summary>
        /// (d): the first frame after the RESET. That is the first in which one of the things the person changed is near its home again;
        /// everything must be home in the same one. <paramref name="changed"/> without any that is away from home proves nothing, so it fails.
        /// </summary>
        public static (bool Ok, int Frame, string Found) Reset(byte outcome, IReadOnlyDictionary<int, ObjectPose> before, IReadOnlyList<IReadOnlyDictionary<int, ObjectPose>> after,
            IReadOnlyDictionary<int, ObjectPose> homes, IEnumerable<int> changed)
        {
            string said = outcome switch { 0 => "applied", 7 => "busy", 255 => "no answer", _ => "outcome " + outcome.ToString(CultureInfo.InvariantCulture) };
            bool Near(IReadOnlyDictionary<int, ObjectPose> f, int id) => f.TryGetValue(id, out ObjectPose p) && homes.TryGetValue(id, out ObjectPose h) && Mm(p, h) <= StillMm;
            int[] away = changed.Distinct().Where(id => !Near(before, id)).ToArray();
            if (outcome != 0) return (false, -1, said);
            int at = 0;
            while (at < after.Count && away.Length > 0 && !away.Any(id => Near(after[at], id))) at++;
            if (after.Count == 0 || at == after.Count) return (false, -1, said + ", but nothing came back");
            (double mm, int worst) = homes.Select(h => (after[at].TryGetValue(h.Key, out ObjectPose p) ? Mm(p, h.Value) : h.Value.Parked ? 0 : double.PositiveInfinity, h.Key)).Max();
            string found = $"{said}, worst {(double.IsInfinity(mm) ? "gone or there wrongly" : F(mm, "0.000") + " mm")} (id {worst})";
            return (mm <= ResetMm && away.Length > 0, at, away.Length > 0 ? found : found + ", nothing was away from its home");
        }

        /// <summary>(e): what was applied after the RESET, and how far anything went from its home.</summary>
        public static (bool Ok, string Found) Quiet(IEnumerable<Applied> corrections, long from, long to, IReadOnlyCollection<IReadOnlyDictionary<int, ObjectPose>> since, IReadOnlyDictionary<int, ObjectPose> homes)
        {
            if (since.Count == 0) return (false, "not seen");
            string[] set = corrections.Where(a => a.At > from && a.At <= to).Select(a => $"{a.Kind} of id {a.Pose.Id}").ToArray();
            double mm = since.Max(f => homes.Max(h => f.TryGetValue(h.Key, out ObjectPose p) ? Mm(p, h.Value) : h.Value.Parked ? 0 : double.PositiveInfinity));
            return (set.Length == 0 && mm <= StillMm, (set.Length == 0 ? "nothing set" : "set again: " + string.Join(", ", set)) + $", worst {F(mm, "0.00")} mm from home");
        }
    }
}
