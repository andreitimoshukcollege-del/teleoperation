// C# 9: block-scoped namespace only. File-scoped namespaces (namespace X;) are C# 10
// and will not compile in Unity 2022.3.
namespace Teleop.Core.Types
{
    /// <summary>
    /// The head of one report of the live scan (docs/adr/0041 section 9). Both times are on the clock of the copy's host.
    /// </summary>
    public readonly struct SceneReport
    {
        /// <summary>Counts up by one with every report of a session. A number counts once.</summary>
        public readonly long Number;

        /// <summary>When the pictures were taken: the older one of the two cameras.</summary>
        public readonly long PictureTicks;

        /// <summary>When the copy's host got the report. Later than the pictures by the search's own time.</summary>
        public readonly long ArrivedTicks;

        /// <summary>A person or a hand is over the table: what it hides or moves is not settled yet.</summary>
        public readonly bool Person;

        public SceneReport(long number, long pictureTicks, long arrivedTicks, bool person)
        {
            Number = number;
            PictureTicks = pictureTicks;
            ArrivedTicks = arrivedTicks;
            Person = person;
        }
    }
}
