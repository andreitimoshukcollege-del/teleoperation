using System;
using Teleop.Core.Types;
using Teleop.RobotArm.Wire;

// C# 9: block-scoped namespace only, like the rest of Teleop.RobotArm.
namespace Teleop.RobotArm.World
{
    /// <summary>A thing that is far from its real one, for the app to draw the real one's place.</summary>
    public readonly struct RealElsewhere
    {
        public readonly byte Id;

        /// <summary>Where the real one is now: the frame of the world state's poses.</summary>
        public readonly Pose Real;

        /// <summary>When this machine first heard of it, by its own clock.</summary>
        public readonly long Since;

        public RealElsewhere(byte id, in Pose real, long since)
        {
            Id = id;
            Real = real;
            Since = since;
        }
    }

    /// <summary>The large differences between the real and the simulated table (<see cref="LastLookMarksCodec"/>).</summary>
    public sealed partial class LastLookNotice
    {
        /// <summary>Without a message for so long nothing is marked: an old place must not look like the present one.</summary>
        public const double MarksSeconds = 2;

        private RealElsewhere[] _marks = new RealElsewhere[LastLookMarksCodec.MaxMarks], _marksWere = new RealElsewhere[LastLookMarksCodec.MaxMarks];
        private int _markCount;
        private uint _marksSequence;
        private long _marksArrived;
        private bool _marksHeard;

        /// <summary>One message, as it came. An old one that comes late says nothing.</summary>
        public void ApplyMarks(uint sequence, ReadOnlySpan<LastLookMark> marks, long arrival, long ticksPerSecond)
        {
            if (_marksHeard && unchecked((int)(sequence - _marksSequence)) <= 0 && arrival - _marksArrived <= RestartSeconds * ticksPerSecond) return;
            int had = Marks(arrival, ticksPerSecond).Length;
            (_marks, _marksWere) = (_marksWere, _marks);
            _markCount = Math.Min(marks.Length, _marks.Length);
            for (int i = 0; i < _markCount; i++)
            {
                long since = arrival;
                for (int k = 0; k < had; k++)
                {
                    if (_marksWere[k].Id == marks[i].Id) since = _marksWere[k].Since;
                }

                _marks[i] = new RealElsewhere(marks[i].Id, marks[i].Real, since);
            }

            (_marksHeard, _marksSequence, _marksArrived) = (true, sequence, arrival);
        }

        /// <summary>What is far from its real one now; valid until the next <see cref="ApplyMarks"/>.</summary>
        public ReadOnlySpan<RealElsewhere> Marks(long now, long ticksPerSecond) =>
            _marksHeard && now - _marksArrived <= MarksSeconds * ticksPerSecond ? _marks.AsSpan(0, _markCount) : default;
    }
}
