using System.Numerics;

// C# 9: block-scoped namespace only. File-scoped namespaces (namespace X;) are C# 10
// and will not compile in Unity 2022.3.
namespace Teleop.Core.Types
{
    /// <summary>
    /// What happens to a change that a person made in the copy, by the arm or by hand, and to what that knocked on
    /// (docs/adr/0041). What the simulation shifts by itself is put right with either value.
    /// </summary>
    public enum OwnChanges : byte
    {
        /// <summary>For running beside the robot, which makes the same moves: a changed thing is set back to where the real one
        /// is seen, as soon as the reports can know of the change.</summary>
        SetBackToReal = 0,

        /// <summary>For practice, where the robot stands still: the change stays until RESET, or until the real thing itself is
        /// seen away from its last known place, or gone.</summary>
        KeepUntilRealMoves = 1,
    }

    /// <summary>
    /// What a scene corrector is built with (docs/adr/0041 section 10). Everything in it is known before the session starts.
    /// </summary>
    public readonly struct SceneCorrectorConfig
    {
        public readonly long TicksPerSecond;

        /// <summary>The most things the copy can have, new ones included. Buffers are made for this many.</summary>
        public readonly int MaxThings;

        /// <summary>
        /// Upper bound of the time from a change in the copy until the real robot has made the same one. A picture taken
        /// earlier than the last change of a thing plus this plus <see cref="MarginSeconds"/> says nothing about it.
        /// </summary>
        public readonly double CommandDelaySeconds;

        public readonly double MarginSeconds;

        /// <summary>Upward from the table, a unit vector in the robot's root frame.</summary>
        public readonly Vector3 Up;

        public readonly OwnChanges OwnChanges;

        /// <summary>
        /// A new thing that could be a known one which is missing is held back. After this long at rest it is added all the same,
        /// and the missing one stays as it is. Infinite: it is held back until the missing one is found.
        /// </summary>
        public readonly double ClaimedNewWaitSeconds;

        public SceneCorrectorConfig(long ticksPerSecond, int maxThings, double commandDelaySeconds, double marginSeconds, Vector3 up,
            OwnChanges ownChanges = OwnChanges.SetBackToReal, double claimedNewWaitSeconds = double.PositiveInfinity)
        {
            TicksPerSecond = ticksPerSecond;
            MaxThings = maxThings;
            CommandDelaySeconds = commandDelaySeconds;
            MarginSeconds = marginSeconds;
            Up = up;
            OwnChanges = ownChanges;
            ClaimedNewWaitSeconds = claimedNewWaitSeconds;
        }

        /// <summary>The starting values of docs/adr/0041: 500 ms command delay, 0.2 s margin, a level table.</summary>
        public static SceneCorrectorConfig Default(long ticksPerSecond, int maxThings,
            OwnChanges ownChanges = OwnChanges.SetBackToReal, double claimedNewWaitSeconds = double.PositiveInfinity) =>
            new SceneCorrectorConfig(ticksPerSecond, maxThings, 0.5, 0.2, Vector3.UnitZ, ownChanges, claimedNewWaitSeconds);
    }
}
