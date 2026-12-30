using System.Numerics;

// C# 9: block-scoped namespace only. File-scoped namespaces (namespace X;) are C# 10
// and will not compile in Unity 2022.3.
namespace Teleop.Core.Types
{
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

        public SceneCorrectorConfig(long ticksPerSecond, int maxThings, double commandDelaySeconds, double marginSeconds, Vector3 up)
        {
            TicksPerSecond = ticksPerSecond;
            MaxThings = maxThings;
            CommandDelaySeconds = commandDelaySeconds;
            MarginSeconds = marginSeconds;
            Up = up;
        }

        /// <summary>The starting values of docs/adr/0041: 500 ms command delay, 0.2 s margin, a level table.</summary>
        public static SceneCorrectorConfig Default(long ticksPerSecond, int maxThings) =>
            new SceneCorrectorConfig(ticksPerSecond, maxThings, 0.5, 0.2, Vector3.UnitZ);
    }
}
