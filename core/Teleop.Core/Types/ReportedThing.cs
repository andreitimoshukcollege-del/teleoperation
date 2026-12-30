using System.Numerics;

// C# 9: block-scoped namespace only. File-scoped namespaces (namespace X;) are C# 10
// and will not compile in Unity 2022.3.
namespace Teleop.Core.Types
{
    /// <summary>What the live scan says about one thing in one report.</summary>
    public enum ReportedThingState : byte
    {
        /// <summary>It stands where the scan found it.</summary>
        There = 0,

        /// <summary>It was found at another place.</summary>
        Moved = 1,

        /// <summary>Its place is seen and it isn't there, and it was found nowhere else.</summary>
        Gone = 2,

        /// <summary>Nothing can be said: the arm or another thing is in front of it.</summary>
        Hidden = 3,

        /// <summary>It is seen, but where it stands is not clear.</summary>
        Unsure = 4,

        /// <summary>A thing the scan doesn't know.</summary>
        New = 5,
    }

    /// <summary>
    /// One thing in a report of the live scan (docs/adr/0041 section 9). A report is a measurement and can be wrong: on tables
    /// it had never seen, 5 of 21 moved things were reported at a wrong place or turned the wrong way.
    /// </summary>
    public readonly struct ReportedThing
    {
        public readonly byte Id;
        public readonly ReportedThingState State;

        /// <summary>
        /// Where it is seen now: its own frame in the robot's root frame, like <see cref="CopyThing.Pose"/>. Only for
        /// <see cref="ReportedThingState.There"/>, <see cref="ReportedThingState.Moved"/> and
        /// <see cref="ReportedThingState.New"/>.
        /// </summary>
        public readonly Pose Pose;

        /// <summary>The report's own one-sigma error of the place, in metres. It can be too small.</summary>
        public readonly float ErrorMetres;

        /// <summary>The report's own one-sigma error of the turn, in radians.</summary>
        public readonly float ErrorRadians;

        /// <summary>
        /// The axis of a round thing about which its turn can't be seen, in the thing's own frame; zero = it has none.
        /// </summary>
        public readonly Vector3 FreeAxis;

        /// <summary>How much of it was seen, 0 to 1.</summary>
        public readonly float Seen;

        /// <summary>It was still moving in the last pictures.</summary>
        public readonly bool Moving;

        /// <summary>Other poses that fit as well: where they start in the report's list of other poses, and how many.</summary>
        public readonly int OtherStart;

        public readonly int OtherCount;

        /// <summary>
        /// For a new thing, the missing known things it could be: where they start in the report's list, and how many.
        /// </summary>
        public readonly int CouldBeStart;

        public readonly int CouldBeCount;

        public ReportedThing(byte id, ReportedThingState state, in Pose pose, float errorMetres, float errorRadians,
            Vector3 freeAxis, float seen, bool moving, int otherStart, int otherCount, int couldBeStart, int couldBeCount)
        {
            Id = id;
            State = state;
            Pose = pose;
            ErrorMetres = errorMetres;
            ErrorRadians = errorRadians;
            FreeAxis = freeAxis;
            Seen = seen;
            Moving = moving;
            OtherStart = otherStart;
            OtherCount = otherCount;
            CouldBeStart = couldBeStart;
            CouldBeCount = couldBeCount;
        }
    }
}
