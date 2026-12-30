using System;
using System.Globalization;
using System.Numerics;

// C# 9: block-scoped namespace only, like the rest of Teleop.RobotArm.
namespace Teleop.RobotArm.World
{
    /// <summary>
    /// What the app says about <see cref="ScanReach"/>'s answers before the operator starts (docs/adr/0041): how many of the table's things
    /// the arm can reach, and at which of them a mark stands. Only while the scan is a running simulation and the robot is off. The answers
    /// are for the table as it was scanned: a thing that is elsewhere has no mark, and with one of them elsewhere the count is not said.
    /// </summary>
    public sealed class ScanReachNotice
    {
        /// <summary>A thing within this of its scanned place (m) stands there: the simulation lets things settle by less.</summary>
        public const float InPlaceMetres = 0.015f;

        private ReachOfThing[] _answers = Array.Empty<ReachOfThing>();
        private bool[] _marked = Array.Empty<bool>();
        private string _line = "";

        /// <summary>The count while it is to be said, else empty.</summary>
        public string Text { get; private set; } = "";

        public int Count => _answers.Length;
        public ReachOfThing this[int i] => _answers[i];

        /// <summary>Whether the mark over thing <paramref name="i"/> of the answers is to be seen.</summary>
        public bool Marked(int i) => _marked[i];

        /// <summary>The answers for the scan drawn now; none while they are not known.</summary>
        public void Set(ReachOfThing[]? answers)
        {
            _answers = answers ?? Array.Empty<ReachOfThing>();
            _marked = new bool[_answers.Length];
            Text = "";
            int can = 0;
            foreach (ReachOfThing one in _answers) can += one.Answer == ReachAnswer.Reachable ? 1 : 0;
            _line = _answers.Length == 0 ? "" : string.Format(CultureInfo.InvariantCulture, "SIMULATION: {0}/{1} IN REACH", can, _answers.Length);
        }

        /// <summary>One frame; true when another set of marks is to be drawn.</summary>
        public bool Update(ScanWorldPoses world, bool robotOn)
        {
            bool show = world.Mode == ScanWorldMode.Running && !robotOn, all = show, changed = false;
            for (int i = 0; i < _answers.Length; i++)
            {
                bool here = show && InPlace(world, _answers[i].Index);
                all &= here;
                bool mark = here && _answers[i].Answer == ReachAnswer.Reachable;
                changed |= mark != _marked[i];
                _marked[i] = mark;
            }

            Text = all ? _line : "";
            return changed;
        }

        private static bool InPlace(ScanWorldPoses world, int index)
        {
            ScanPartPlace place = world[index];
            if (place.Hidden) return false;
            if (!place.Moved) return true;
            Vector3 middle = world.MiddleOf(index);
            Vector3 now = Vector3.Transform(middle, new Quaternion(place.Qx, place.Qy, place.Qz, place.Qw)) + new Vector3(place.X, place.Y, place.Z);
            return Vector3.Distance(now, middle) < InPlaceMetres;
        }
    }
}
