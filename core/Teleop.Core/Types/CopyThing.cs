// C# 9: block-scoped namespace only. File-scoped namespaces (namespace X;) are C# 10
// and will not compile in Unity 2022.3.
namespace Teleop.Core.Types
{
    /// <summary>
    /// One thing of the simulated copy at one moment, as the copy's host sees it (docs/adr/0041 section 9). The pose is the
    /// thing's own frame in the robot's root frame, the same one that the world messages carry.
    /// </summary>
    public readonly struct CopyThing
    {
        /// <summary>The thing's number: 1 to 199 from the scan, 200 to 254 for things that came later. Never 0.</summary>
        public readonly byte Id;

        public readonly Pose Pose;

        /// <summary>False: taken away. Its body is switched off and it is shown nowhere, but it can come back.</summary>
        public readonly bool Present;

        /// <summary>A link of the arm touches it now.</summary>
        public readonly bool Touched;

        /// <summary>The gripper carries it, or a hand moves it on the headset.</summary>
        public readonly bool Held;

        /// <summary>It lies still. False while it slides, falls or rolls.</summary>
        public readonly bool AtRest;

        /// <summary>The number of the thing it stands on; 0 = the table, or not known.</summary>
        public readonly byte StandsOn;

        public CopyThing(byte id, in Pose pose, bool present, bool touched, bool held, bool atRest, byte standsOn)
        {
            Id = id;
            Pose = pose;
            Present = present;
            Touched = touched;
            Held = held;
            AtRest = atRest;
            StandsOn = standsOn;
        }
    }
}
