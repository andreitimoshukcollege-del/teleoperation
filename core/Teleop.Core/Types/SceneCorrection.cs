// C# 9: block-scoped namespace only. File-scoped namespaces (namespace X;) are C# 10
// and will not compile in Unity 2022.3.
namespace Teleop.Core.Types
{
    /// <summary>What is to be done with one thing of the copy.</summary>
    public enum SceneCorrectionKind : byte
    {
        /// <summary>Set it to <see cref="SceneCorrection.Pose"/>.</summary>
        Place = 0,

        /// <summary>Switch it off: the real one is gone.</summary>
        TakeAway = 1,

        /// <summary>Switch it on again at <see cref="SceneCorrection.Pose"/>: it is seen again.</summary>
        BringBack = 2,

        /// <summary>Put a new thing in at <see cref="SceneCorrection.Pose"/>.</summary>
        Add = 3,

        /// <summary>The gripper of the copy lets go of it: the real grasp failed.</summary>
        LetGo = 4,

        /// <summary>Change nothing, show the operator where the real one was last seen.</summary>
        Mark = 5,
    }

    /// <summary>Why, for the recording and the operator.</summary>
    public enum SceneCorrectionReason : byte
    {
        /// <summary>The report says it stands elsewhere.</summary>
        SeenElsewhere = 0,

        /// <summary>What it stands on is corrected, and it goes along.</summary>
        CarriedAlong = 1,

        SeenGone = 2,
        SeenAgain = 3,
        SeenNew = 4,

        /// <summary>The copy holds it, the real one lies still.</summary>
        GraspFailed = 5,

        /// <summary>It differs for long, but may not be moved now.</summary>
        DiffersForLong = 6,

        /// <summary>What it stands on is corrected, and it goes along; but a person put it there, and the real one was not seen to
        /// move: its home stays.</summary>
        KeptAlong = 7,
    }

    /// <summary>One decision of an <c>ISceneCorrector</c> (docs/adr/0041 section 9).</summary>
    public readonly struct SceneCorrection
    {
        public readonly byte Id;
        public readonly SceneCorrectionKind Kind;
        public readonly SceneCorrectionReason Reason;

        /// <summary>
        /// Decisions with the same number are carried out in one physics step, all or none, in the order in which they are
        /// given: what is below comes first.
        /// </summary>
        public readonly int Batch;

        /// <summary>The report that tipped the balance.</summary>
        public readonly long ReportNumber;

        /// <summary>The thing's own frame in the robot's root frame. Unused for TakeAway and LetGo.</summary>
        public readonly Pose Pose;

        public SceneCorrection(byte id, SceneCorrectionKind kind, SceneCorrectionReason reason, int batch, long reportNumber,
            in Pose pose)
        {
            Id = id;
            Kind = kind;
            Reason = reason;
            Batch = batch;
            ReportNumber = reportNumber;
            Pose = pose;
        }
    }

    /// <summary>What became of a decision. The copy's host asks the simulation; the corrector can't know its shapes.</summary>
    public enum CorrectionOutcome : byte
    {
        Applied = 0,

        /// <summary>Another thing is in that place.</summary>
        PlaceTaken = 1,

        /// <summary>Nothing is under it there within the few millimetres that seating may bridge.</summary>
        NothingUnder = 2,

        /// <summary>It would tip over there.</summary>
        WouldFall = 3,

        /// <summary>The arm is in that place, or touches the thing.</summary>
        ArmThere = 4,

        /// <summary>Not now: something else is being placed, or the thing moves.</summary>
        Busy = 5,

        /// <summary>No answer, or a fault on the way. Nothing was changed.</summary>
        Failed = 6,
    }
}
